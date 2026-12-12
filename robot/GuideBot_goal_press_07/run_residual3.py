"""Operator-started bounded base alignment, live replan, then arm hover/press."""
from pathlib import Path
from datetime import datetime
from urllib.request import build_opener,ProxyHandler
from concurrent.futures import ThreadPoolExecutor
import os,sys,json,time,threading,subprocess,argparse,math,hashlib,signal,pty,select,fcntl
from stance import choose,bounded_step,P,StanceSearchError
from approach_scene import observe
ROOT=Path(__file__).resolve().parent;BASE='http://100.101.36.77:8765'
G=ROOT.parent/'GuideBot_arm_geometry_01';URDF=ROOT.parent/'GuideBot_elevator_call_01/assets/kinematics/g1_23dof.urdf'

def atomic(path,value):
 tmp=path.with_suffix('.tmp');tmp.write_text(json.dumps(value,ensure_ascii=False));os.replace(str(tmp),str(path))

def conflicts():
 markers={'motion_library_server','target_press','target_press_r2','target_press_quick_r3','base_adjust','right_arm_wall_servo','right_arm_visual_calibration','right_arm_wall_4dof','right_arm_preset_replay','right_arm_preset_replay_quick03','g1_control_mpc_stable.py','start_full_tour.sh','pubcmd','teach_with_name'}
 found=[]
 for d in Path('/proc').iterdir():
  if not d.name.isdigit() or int(d.name)==os.getpid():continue
  try:
   args=[a.decode(errors='replace') for a in (d/'cmdline').read_bytes().split(b'\0') if a]
   if not args:continue
   exe=Path(args[0]).name
   # Check executables/scripts, not compiler arguments or shell source text.
   names=[exe]+([Path(args[1]).name] if len(args)>1 and ('python' in exe or exe in ('bash','sh')) else [])
   if any(n in markers or n.startswith('right_arm_preset_') or n.startswith('right_arm_visual_') for n in names):found.append((d.name,names))
   if any('guidebot-nav-guard' in a for a in args[:3]) and exe not in ('grep','rg'):found.append((d.name,names))
  except FileNotFoundError:pass
  except PermissionError:raise ValueError('无法检查其他控制进程，未开始')
 if found:raise ValueError('其他动作/导航程序尚未退出：'+str(found))

def get(op,path,timeout=.3):return json.load(op.open(BASE+path,timeout=timeout))
def stable_scene(c,timeout=None):
 end=None if timeout is None else time.monotonic()+timeout;last='';report_at=0.
 while end is None or time.monotonic()<end:
  try:return observe(c)
  except (ValueError,OSError) as e:
   if any(k in str(e) for k in ['内参已改变','畸变模型','重新验证标定']):raise
   if str(e)!=last or time.monotonic()-report_at>8:print('[WAIT_SCENE] 保持停车，继续等待：',str(e),flush=True);last=str(e);report_at=time.monotonic()
   time.sleep(.2)
 raise ValueError('等待新墙面坐标超时；未继续移动')

def vision_failures(s,w,now,lastchange,hashchange):
 age=now-float(w.get('updated_at',0))
 checks=[(s.get('ready'),'camera_not_ready'),(s.get('age_s',9)<.25,'camera_frame_stale'),
 (now-lastchange<.3,'camera_sequence_stuck'),(now-hashchange<1.2,'jpeg_unchanged'),
 (w.get('detected'),'target_lost'),(w.get('reference_saved'),'reference_missing'),
 (0<=age<.35,'target_result_stale')]
 if w.get('detected'):
  depth=w.get('depth_m')
  if depth is None:checks.append((False,'depth_missing'))
  elif not isinstance(depth,(int,float)) or not math.isfinite(depth):checks.append((False,'depth_invalid'))
  else:checks.append((.15<depth<1.8,'depth_out_of_range'))
 return [reason for ok,reason in checks if not ok]

def recoverable_visual_stop(code,end,recoveries,travel,rotation,max_travel=.30):
 return (code==2 and end.get('settled') is True and end.get('stop_return')==0
         and not end.get('cancelled',True) and (str(end.get('reason','')).startswith('visual watchdog:') or end.get('reason')=='stopped without useful progress; inspect telemetry')
         and travel<max_travel and rotation<math.radians(10))

def retryable_precheck(code,rejection,started):
 return (not started and code==2 and isinstance(rejection,dict)
         and rejection.get('schema_version')==1 and rejection.get('phase')=='precheck'
         and rejection.get('motor_commands_sent')==0 and rejection.get('retryable') is True)

def stationary_center_timeout(code,end,mode):
 return (mode=='coarse_center' and code==2 and end.get('reason')=='base step timeout (5s)'
         and end.get('settled') is True and end.get('stop_return')==0 and end.get('cancelled') is False
         and abs(float(end.get('actual_yaw_rad',99)))<.005
         and float(end.get('actual_distance_m',99))<.005)

def wait_visual_ready(path,timeout=None):
 deadline=None if timeout is None else time.monotonic()+timeout;since=None;last=None;report_at=time.monotonic()
 while deadline is None or time.monotonic()<deadline:
  now=time.monotonic()
  try:
   value=json.loads(path.read_text());last=value
   healthy=value.get('valid') is True and 0<=now-float(value['time'])<.35
  except (OSError,ValueError,KeyError,TypeError):healthy=False
  if healthy:
   if since is None:since=now
   if now-since>=.4:return
  else:since=None
  if now-report_at>=8:print('[WAIT_VISION] 保持停车，持续等待视觉恢复：'+str(last),flush=True);report_at=now
  time.sleep(.05)
 raise ValueError('视觉恢复等待超时，保持停车；最后状态：'+str(last))

class VisionWatch:
 def __init__(self,path):self.path=path;self.calibration=json.loads((Path.home()/'.local/state/guidebot/camera_body_calibration_01/current.json').read_text());self.stop=threading.Event();self.thread=threading.Thread(target=self.run,daemon=True)
 def run(self):
  op=build_opener(ProxyHandler({}));jpeg_pool=ThreadPoolExecutor(max_workers=1);jpeg_future=None;lastseq=None;lastchange=0.;last_hash=None;hashchange=0.;last_jpeg=0.;previous_valid=None
  while not self.stop.is_set():
   valid=False;reason='';w={};s={};now=time.monotonic()
   try:
    poll_start=time.monotonic();w=get(op,'/api/wall/status',.15);s=get(op,'/api/status',.15);now=time.monotonic()
    if s.get('sequence')!=lastseq:lastseq=s.get('sequence');lastchange=now
    if jpeg_future is not None and jpeg_future.done():
     try:
      h=hashlib.sha256(jpeg_future.result()).hexdigest()
      if h!=last_hash:last_hash=h;hashchange=now
     except Exception:pass
     jpeg_future=None
    if jpeg_future is None and now-last_jpeg>.4:
     jpeg_future=jpeg_pool.submit(lambda:build_opener(ProxyHandler({})).open(BASE+'/snapshot.jpg',timeout=.15).read());last_jpeg=now
    failures=vision_failures(s,w,now,lastchange,hashchange)
    if w.get('version')!='wall_vision_continuous_01':failures.append('start_new_vision_service_required')
    if abs(int(s['sequence'])-int(w['sequence']))>2:failures.append('image_target_unsynchronized')
    valid=not failures;reason=','.join(failures)
   except Exception as e:reason=str(e)
   value=dict(time=time.monotonic(),valid=valid,reason=reason,sequence=lastseq,detected=w.get('detected'),depth_m=w.get('depth_m'),depth_present=w.get('depth_m') is not None,tracking_status=w.get('status'),camera_age_s=s.get('age_s'),search_mode=w.get('search_mode'))
   atomic(self.path,value)
   if previous_valid!=valid:
    with self.path.with_suffix('.history.jsonl').open('a') as history:history.write(json.dumps(value)+'\n')
    previous_valid=valid
   self.stop.wait(.05)
  jpeg_pool.shutdown(wait=False)
 def start(self):self.thread.start()
 def close(self):self.stop.set();self.thread.join(timeout=1)

def arm_handoff(plan_file,folder):
 """One initial RUN covers stance + raise. PRESS remains operator-only."""
 exe=ROOT/'arm_residual3/build/target_press_quick_r3';master,slave=pty.openpty();child=subprocess.Popen([str(exe),str(plan_file)],stdin=slave,stdout=slave,stderr=slave,start_new_session=True);os.close(slave)
 print('[ARM_HANDOFF] 本次RUN授权继续举手；到位后仍需你输入PRESS才试按。r收回，Ctrl+C取消。',flush=True)
 tail=b'';sent_run=False
 try:
  with (folder/'arm.log').open('wb') as log:
   while True:
    ready,_,_=select.select([master,sys.stdin.fileno()],[],[],.1)
    if master in ready:
     try:data=os.read(master,8192)
     except OSError:break
     if not data:break
     log.write(data);log.flush();os.write(sys.stdout.fileno(),data);tail=(tail+data)[-16000:]
     if not sent_run and '输入 RUN 并回车'.encode() in tail:
      os.write(master,b'RUN\n');sent_run=True
    if sys.stdin.fileno() in ready:
     data=os.read(sys.stdin.fileno(),4096)
     if data:os.write(master,data)
     else:os.killpg(child.pid,signal.SIGINT)
    if child.poll() is not None and not ready:break
 except BaseException:
  if child.poll() is None:os.killpg(child.pid,signal.SIGINT)
  child.wait(timeout=12);raise
 finally:
  os.close(master)
  if child.poll() is None:
   os.killpg(child.pid,signal.SIGINT);child.wait(timeout=12)
 return child.returncode

def main():
 a=argparse.ArgumentParser();a.add_argument('--check',action='store_true',help='read state and compute only; never move');a.add_argument('--max-travel',type=float,default=1.0,help='cumulative base path budget in metres, 0.16 to 1.0 (default 1.0)');a.add_argument('--speed',type=float,choices=(.25,.30),default=.25,help='translation speed in m/s (default 0.25)');a.add_argument('--probe',action='store_true',help='read-only DDS/FSM/odometry check');args=a.parse_args()
 if not math.isfinite(args.max_travel) or not .16<=args.max_travel<=1.0:a.error('--max-travel must be between 0.16 and 1.0 metres')
 if args.probe:return subprocess.call([str(ROOT/'build/base_adjust'),'--probe'])
 if not args.check and not sys.stdin.isatty():raise ValueError('必须在现场交互终端运行')
 folder=Path.home()/'.local/state/guidebot/auto_wall_press_continuous_01'/datetime.now().strftime('%Y%m%d_%H%M%S_%f');folder.mkdir(parents=True)
 lock=(folder.parent/'session.lock').open('a');fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
 (Path.home()/'.local/state/guidebot/navigation').mkdir(parents=True,exist_ok=True)
 c=json.loads((Path.home()/'.local/state/guidebot/camera_body_calibration_01/current.json').read_text())
 print('方块视频：'+BASE+'/wall\n手部视频：'+BASE+'/hand-track\n日志：'+str(folder),flush=True)
 if not args.check:
  print(('先自动检查站位；必要时手臂收回状态下低速微调（平移速度%.2f米/秒，每段最多30厘米，累计路径不超过%.0f厘米/10度），重新测量后举手。\n确认脚下平整、周围微调范围无人无障碍且走跑模式已站立；输入RUN开始，q退出。PRESS仍由你现场确认。')%(args.speed,args.max_travel*100),flush=True)
  if input().strip()!='RUN':return 0
  atomic(folder/'operator.json',dict(operator_run=True,confirmed_at=time.monotonic()))
 watch=VisionWatch(folder/'vision.json');travel=0.;rotation=0.;recoveries=0;centering_disabled=False;watch.start()
 try:
  round_id=-1
  while True:
   round_id+=1
   conflicts();print('[MEASURE] 读取当次墙面和收回状态。',flush=True)
   scene=stable_scene(c,timeout=8 if args.check else 20)
   if centering_disabled:scene=dict(scene,skip_camera_centering=True)
   if scene.get('coarse_depth_only'):print('[COARSE_FRAME] 当前帧方块及中心深度有效；远距离起步不要求稳定锁定或整面墙拟合。',flush=True)
   state=json.loads(subprocess.check_output([str(G/'build/read_state_pose')],universal_newlines=True))
   atomic(folder/('scene_%d.json'%round_id),dict(state=state,scene=scene))
   def report(kind,value):
    if kind=='coarse_center':print('[COARSE_CENTER] 先转向%.1f度，使方块靠近画面水平中心；停稳重测后再前进。'%math.degrees(value[2]),flush=True)
    if kind=='coarse_approach':print('[COARSE_APPROACH] 目标超出手臂范围，先前进%.1f厘米；不计算手臂路径，停稳后重新识别。'%(value[0]*100),flush=True)
    if kind=='candidate':print('[SOLVE] 检查站位偏移：'+str([round(float(v),4) for v in value]),flush=True)
   try:result=choose(state,c,scene,URDF,report=report)
   except StanceSearchError as e:
    atomic(folder/('search_%d.json'%round_id),dict(target_torso_m=scene['target_torso_m'],attempts=e.attempts))
    if args.check:raise
    print('[WAIT_PLAN] 暂无可行路径，保持停车，重新测量规划：'+str(e),flush=True);time.sleep(2);continue
   pose=result['adjustment'];atomic(folder/('search_%d.json'%round_id),dict(adjustment=pose,attempts=result['attempts']))
   if not result['hypothetical']:
    plan_file=folder/'arm_plan.json';atomic(plan_file,result['plan']);print('[STANCE_READY] 当前实测位置的完整手臂路径通过；停止底盘微调。',flush=True)
    if args.check:print('[CHECK_ONLY] 未发送任何机器人命令。',flush=True);return 0
    # Native arm executor checks current stationary state and plan age again.
    conflicts();return arm_handoff(plan_file,folder)
   print('[STANCE_PROPOSAL] 附近可行站位：前后%.1f厘米、左右%.1f厘米、转向%.1f度。'%(pose[0]*100,pose[1]*100,math.degrees(pose[2])),flush=True)
   if args.check:print('[CHECK_ONLY] 仅假设站位通过，尚未实际调整或执行。',flush=True);return 0
   step=bounded_step(pose)
   continuous=result.get('mode')=='coarse_approach' and abs(step[1])<1e-6 and abs(step[2])<1e-6 and abs(scene['target_torso_m'][1])<.15 and scene['target_torso_m'][0]>.75
   if continuous:
    step=[min(.90,max(0.,scene['target_torso_m'][0]-.65)),0.,0.]
    print('[CONTINUOUS] 同一进程持续走近；新鲜视觉更新距离；靠近后停车重测。',flush=True)
   distance=math.hypot(*step[:2]);angle=abs(step[2])
   available=args.max_travel-travel-.04
   if rotation+angle>math.radians(10):raise ValueError('累计转向预算不足：已用%.1f度，下一段%.1f度；保持停车，不重置计数。'%(math.degrees(rotation),math.degrees(angle)))
   if distance>0 and distance>available:
    if available<.01:raise ValueError('累计路径预算不足：已用%.1f厘米，上限%.1f厘米，另需4厘米停车余量；保持停车，不再重复规划。'%(travel*100,args.max_travel*100))
    scale=available/distance;step[0]*=scale;step[1]*=scale;distance=available
    print('[BUDGET_TRIM] 本段缩短到%.1f厘米，保留停车余量。'%(distance*100),flush=True)
   wait_visual_ready(folder/'vision.json',timeout=20)
   step_file=folder/('step_%d.json'%round_id)
   atomic(folder/'operator.json',dict(operator_run=True,confirmed_at=time.monotonic()))
   atomic(step_file,dict(dx_m=step[0],dy_m=step[1],yaw_rad=step[2],speed_m_s=args.speed,continuous_approach=continuous));conflicts()
   print(('[BASE_ADJUST] 每段最多30厘米/3度，平移%.2f米/秒，提前停车并等待停稳，使用实际里程计闭环；移动后重新测量。')%args.speed,flush=True)
   base_end=None;precheck_rejection=None;base_started=False
   with (folder/'base.log').open('a') as log:
    child=subprocess.Popen([str(ROOT/'build/base_adjust'),str(step_file),str(folder/'vision.json'),str(folder/'operator.json')],stdout=subprocess.PIPE,stderr=subprocess.STDOUT,universal_newlines=True,bufsize=1)
    try:
     for line in child.stdout:
      print(line,end='',flush=True);log.write(line);log.flush()
      if line.startswith('[BASE_BEGIN] '):base_started=True
      if line.startswith('[BASE_REJECT] '):
       try:precheck_rejection=json.loads(line[len('[BASE_REJECT] '):])
       except ValueError:precheck_rejection={'raw':line.strip()}
      if line.startswith('[BASE_END] '):base_end=json.loads(line[len('[BASE_END] '):])
     code=child.wait()
    except BaseException:
     child.send_signal(signal.SIGINT);child.wait(timeout=5);raise
   if base_end is None:
    if retryable_precheck(code,precheck_rejection,base_started):
     print('[WAIT_PRECHECK] 未发送运动命令，等待启动条件恢复：'+str(precheck_rejection.get('reasons')),flush=True)
     time.sleep(.5);continue
    raise ValueError('底盘启动失败：'+str(precheck_rejection or ('缺少回执，退出码='+str(code))))
   travel+=float(base_end['path_distance_m']);rotation+=abs(float(base_end['actual_yaw_rad']))
   if travel>args.max_travel+.00001:raise ValueError('累计实测路径超过%.0f厘米，已停车，不继续举手'%(args.max_travel*100))
   if stationary_center_timeout(code,base_end,result.get('mode')):
    centering_disabled=True
    print('[CENTER_SKIP] 转向指令未产生有效转动，已确认停稳。本次跳过自动居中，重新识别后按现有方向走近；不提高转速。',flush=True)
    continue
   if recoverable_visual_stop(code,base_end,recoveries,travel,rotation,args.max_travel):
    recoveries+=1
    print('[VISION_RECOVER] 视觉中断或本段未有效接近，已确认停车；持续等待重新识别（第%d次恢复），恢复后重新采图、规划。'%recoveries,flush=True)
    wait_visual_ready(folder/'vision.json',timeout=20)
    recovered=stable_scene(c,timeout=20);atomic(folder/('recovered_scene_%d.json'%round_id),recovered)
    print('[VISION_RECOVERED] 新目标坐标已取得；重新测量当前位置，不沿用走动前的手臂计划。',flush=True)
    continue
   if code:raise ValueError('底盘停止：'+str(base_end.get('reason') or ('子进程异常退出，exit='+str(code)))+'；详见base.log，不继续举手')
   time.sleep(.8)
 finally:watch.close();lock.close()
if __name__=='__main__':
 try:sys.exit(main())
 except KeyboardInterrupt:print('\n[CANCEL] 已请求停止，未继续下一阶段。');sys.exit(130)
 except Exception as e:print('未开始/已停止：'+str(e));sys.exit(1)

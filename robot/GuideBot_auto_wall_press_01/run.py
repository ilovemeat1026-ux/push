"""Operator-started bounded base alignment, live replan, then arm hover/press."""
from pathlib import Path
from datetime import datetime
from urllib.request import build_opener,ProxyHandler
import os,sys,json,time,threading,subprocess,argparse,math,hashlib,signal,pty,select,fcntl
from stance import choose,bounded_step,P,StanceSearchError
from approach_scene import observe
from live_approach import enrich_watch,watch_ready
from verified_stance import choose_verified,movement_request
from panel_orientation import PanelOrientation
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
  try:return observe(c,require_plane=True)
  except (ValueError,OSError) as e:
   if any(k in str(e) for k in ['内参已改变','畸变模型','重新验证标定']):raise
   if str(e)!=last or time.monotonic()-report_at>8:print('[WAIT_SCENE] 保持停车，继续等待：',str(e),flush=True);last=str(e);report_at=time.monotonic()
   time.sleep(.2)
 raise ValueError('8秒内未获得稳定的新墙面坐标；未继续移动')

def vision_failures(s,w,now,lastchange,hashchange):
 age=now-float(w.get('updated_at',0))
 checks=[(s.get('ready'),'camera_not_ready'),(s.get('age_s',9)<.25,'camera_frame_stale'),
 (now-lastchange<.3,'camera_sequence_stuck'),(now-hashchange<1.2,'jpeg_unchanged'),
 (w.get('detected'),'target_lost'),(w.get('reference_saved'),'reference_missing'),
 (0<=age<.35,'target_result_stale'),(.15<float(w.get('depth_m') or 0)<1.8,'depth_out_of_range')]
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
 return (mode=='coarse_center' and code==2 and end.get('reason') in ('base step timeout (5s)','stopped without useful progress; inspect telemetry')
         and end.get('settled') is True and end.get('stop_return')==0 and end.get('cancelled') is False
         and abs(float(end.get('actual_yaw_rad',99)))<.005
         and float(end.get('actual_distance_m',99))<.005)

def wait_visual_ready(path,timeout=None):
 deadline=None if timeout is None else time.monotonic()+timeout;since=None;last=None;report_at=time.monotonic()
 while deadline is None or time.monotonic()<deadline:
  now=time.monotonic()
  try:
   value=json.loads(path.read_text());last=value
   healthy=watch_ready(value,now)
  except (OSError,ValueError,KeyError,TypeError):healthy=False
  if healthy:
   if since is None:since=now
   if now-since>=.4:return
  else:since=None
  if now-report_at>=8:print('[WAIT_VISION] 保持停车，持续等待视觉恢复：'+str(last),flush=True);report_at=now
  time.sleep(.05)
 raise ValueError('停稳后8秒内视觉未连续恢复，保持停车；最后状态：'+str(last))

class VisionWatch:
 def __init__(self,path,calibration=None):self.calibration=calibration;self.path=path;self.stop=threading.Event();self.thread=threading.Thread(target=self.run,daemon=True)
 def run(self):
  op=build_opener(ProxyHandler({}));lastseq=None;lastchange=0.;last_hash=None;hashchange=0.;last_jpeg=0.;previous_valid=None;previous_live=None
  while not self.stop.is_set():
   valid=False;reason='';now=time.monotonic()
   try:
    s=get(op,'/api/status',.15);w=get(op,'/api/wall/status',.15);now=time.monotonic()
    if s.get('sequence')!=lastseq:lastseq=s.get('sequence');lastchange=now
    if now-last_jpeg>.4:
     h=hashlib.sha256(op.open(BASE+'/snapshot.jpg',timeout=.15).read()).hexdigest();last_jpeg=now
     if h!=last_hash:last_hash=h;hashchange=now
    failures=vision_failures(s,w,now,lastchange,hashchange)
    valid=not failures;reason=','.join(failures)
   except Exception as e:reason=str(e)
   value=dict(time=time.monotonic(),valid=valid,reason=reason,sequence=lastseq)
   if self.calibration is not None:
    try:value=enrich_watch(value,w,self.calibration,previous_live);previous_live=value
    except Exception as e:value.update(valid=False,camera_healthy=False,reason='live_geometry_invalid: '+str(e))
   atomic(self.path,value)
   if previous_valid!=valid:
    with self.path.with_suffix('.history.jsonl').open('a') as history:history.write(json.dumps(value)+'\n')
    previous_valid=valid
   self.stop.wait(.05)
 def start(self):self.thread.start()
 def close(self):self.stop.set();self.thread.join(timeout=1)

def arm_handoff(plan_file,folder):
 """One initial RUN covers stance + raise. PRESS remains operator-only."""
 exe=P/'build/target_press_quick_r3';master,slave=pty.openpty();child=subprocess.Popen([str(exe),str(plan_file)],stdin=slave,stdout=slave,stderr=slave,start_new_session=True);os.close(slave)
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
 a=argparse.ArgumentParser();a.add_argument('--check',action='store_true',help='read state and compute only; never move');a.add_argument('--max-travel',type=float,default=2.0,help='cumulative base path budget in metres, 0.16 to 2.0 (default 2.0)');a.add_argument('--speed',type=float,choices=(.25,.30),default=.25,help='translation speed in m/s (default 0.25)');a.add_argument('--turn-speed',type=float,choices=(.30,.35),default=.30,help='turn command cap in rad/s; default 0.30');a.add_argument('--probe',action='store_true',help='read-only DDS/FSM/odometry check');args=a.parse_args()
 if not math.isfinite(args.max_travel) or not .16<=args.max_travel<=2.0:a.error('--max-travel must be between 0.16 and 2.0 metres')
 if args.probe:return subprocess.call([str(ROOT/'build/base_adjust'),'--probe'])
 if not args.check and not sys.stdin.isatty():raise ValueError('必须在现场交互终端运行')
 folder=Path.home()/'.local/state/guidebot/auto_wall_press_01'/datetime.now().strftime('%Y%m%d_%H%M%S_%f');folder.mkdir(parents=True)
 lock=(folder.parent/'session.lock').open('a');fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
 (Path.home()/'.local/state/guidebot/navigation').mkdir(parents=True,exist_ok=True)
 c=json.loads((Path.home()/'.local/state/guidebot/camera_body_calibration_01/current.json').read_text())
 print('[VERSION] verified_stance_20261212_v7_contact_path；选定按钮中心；先验证接近及补偿后按压全路径。',flush=True)
 print('方块视频：'+BASE+'/wall\n手部视频：'+BASE+'/hand-track\n日志：'+str(folder),flush=True)
 profile_path=ROOT/'contact_gap_profile.json'
 if profile_path.exists():
  profile=json.loads(profile_path.read_text());print('[CONTACT_PROFILE] 原装橡胶手；现场观察剩余间隙%.1f毫米，模型间隙补偿%.1f毫米。PRESS后自动撤回；补偿来自现场观察，尚未验证实际接触。'%(profile['observed_gap_m']*1000,profile['clearance_offset_m']*1000),flush=True)
 if not args.check:
  print(('先自动检查站位；必要时手臂收回状态下低速微调（平移速度%.2f米/秒，先验证最终按压站位，再连续前后/横向接近，累计路径不超过%.0f厘米/10度），重新测量后举手。\n确认脚下平整、周围微调范围无人无障碍且走跑模式已站立；输入RUN开始，q退出。PRESS仍由你现场确认。')%(args.speed,args.max_travel*100),flush=True)
  if input().strip()!='RUN':return 0
  atomic(folder/'operator.json',dict(operator_run=True,confirmed_at=time.monotonic()))
 watch=VisionWatch(folder/'vision.json',c);travel=0.;rotation=0.;recoveries=0;centering_disabled=False;watch.start()
 last_failed_scene=None;failed_scene_count=0;no_progress_count=0;panel=PanelOrientation()
 try:
  round_id=-1
  while True:
   round_id+=1
   conflicts();print('[MEASURE] 读取当次墙面和收回状态。',flush=True)
   scene=panel.apply(stable_scene(c,timeout=8 if args.check else None))
   if centering_disabled:scene=dict(scene,skip_camera_centering=True)
   if scene.get('coarse_depth_only'):print('[COARSE_FRAME] 当前帧方块及中心深度有效；远距离起步不要求稳定锁定或整面墙拟合。',flush=True)
   state=json.loads(subprocess.check_output([str(G/'build/read_state_pose')],universal_newlines=True))
   atomic(folder/('scene_%d.json'%round_id),dict(state=state,scene=scene))
   def report(kind,value):
    if kind=='coarse_center':print('[COARSE_CENTER] 先转向%.1f度，使方块靠近画面水平中心；停稳重测后再前进。'%math.degrees(value[2]),flush=True)
    if kind=='coarse_approach':print('[COARSE_APPROACH] 目标超出手臂范围，先前进%.1f厘米；不计算手臂路径，停稳后重新识别。'%(value[0]*100),flush=True)
    if kind=='rejected':print('[SOLVE_REJECT] '+str(value),flush=True)
    if kind=='candidate':print('[SOLVE] 检查站位偏移：'+str([round(float(v),4) for v in value]),flush=True)
   try:
    result=choose_verified(state,c,scene,URDF,report=report,travel_budget=args.max_travel-travel,rotation_budget=math.radians(10)-rotation)
   except StanceSearchError as e:
    atomic(folder/('search_%d.json'%round_id),dict(target_torso_m=scene['target_torso_m'],attempts=e.attempts))
    if args.check:raise
    key=tuple(round(float(v)/.02) for v in scene['target_torso_m'])
    failed_scene_count=failed_scene_count+1 if key==last_failed_scene else 1;last_failed_scene=key
    if failed_scene_count>=2:raise ValueError('相同场景连续两次完整站位规划无解，保持停车；'+str(e))
    print('[WAIT_PLAN] 无已验证最终站位，未授权底盘接近；重测一次：'+str(e),flush=True);time.sleep(2);continue
   pose=result['adjustment'];atomic(folder/('search_%d.json'%round_id),dict(adjustment=pose,attempts=result['attempts']))
   if not result['hypothetical']:
    plan_file=folder/'arm_plan.json';atomic(plan_file,result['plan']);print('[STANCE_READY] 当前实测位置的完整手臂路径通过；停止底盘微调。',flush=True)
    if args.check:print('[CHECK_ONLY] 未发送任何机器人命令。',flush=True);return 0
    # Native arm executor checks current stationary state and plan age again.
    conflicts();return arm_handoff(plan_file,folder)
   failed_scene_count=0;last_failed_scene=None
   atomic(folder/('verified_destination_%d.json'%round_id),result)
   print('[DESTINATION_VERIFIED] 最终站位完整按压路径及±5毫米模型余量通过；移动后必须重新实测验收。',flush=True)
   print('[STANCE_PROPOSAL] 已验证最终站位：前后%.1f厘米、左右%.1f厘米、转向%.1f度。'%(pose[0]*100,pose[1]*100,math.degrees(pose[2])),flush=True)
   if args.check:print('[CHECK_ONLY] 仅假设站位通过，尚未实际调整或执行。',flush=True);return 0
   request=movement_request(result,scene);continuous=request['continuous'];step=request.pop('step');request.pop('continuous')
   distance=math.hypot(*step[:2]);angle=abs(step[2])
   available=args.max_travel-travel-.04
   if rotation+angle>math.radians(10):raise ValueError('累计转向预算不足：已用%.1f度，下一段%.1f度；保持停车，不重置计数。'%(math.degrees(rotation),math.degrees(angle)))
   if distance>available:raise ValueError('剩余路径预算不足以到达已验证站位，保持停车')
   fresh=panel.apply(stable_scene(c,timeout=8))
   if math.dist(fresh['target_torso_m'],scene['target_torso_m'])>.015 or math.dist(fresh['normal_torso'],scene['normal_torso'])>.035:
    print('[PLAN_STALE] 求解期间目标或墙面已变化；不执行旧站位，重新规划。',flush=True);continue
   wait_visual_ready(folder/'vision.json')
   step_file=folder/('step_%d.json'%round_id)
   atomic(folder/'operator.json',dict(operator_run=True,confirmed_at=time.monotonic()))
   atomic(step_file,dict(dx_m=step[0],dy_m=step[1],yaw_rad=step[2],speed_m_s=args.speed,path_limit_m=args.max_travel-travel,turn_speed_rad_s=args.turn_speed if abs(step[2])>.0001 else .30,continuous_approach=continuous,verified_stance=True,odometry_goal=True,**request));conflicts()
   print(('[BASE_ADJUST] 固定里程计目标，上限%.2f米/秒；途中目标丢失不取消本段，按实测位移到站后重新视觉验收。')%args.speed,flush=True)
   print('[TURN_CONFIG] 转向指令上限%.2frad/s；仅使用偏航角速度刹停，保留机身角速度和漂移保护。'%args.turn_speed,flush=True)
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
   panel.rotate(float(base_end['actual_yaw_rad']))
   travel+=float(base_end['path_distance_m']);rotation+=abs(float(base_end['actual_yaw_rad']))
   no_progress_count=no_progress_count+1 if not (base_end.get('progress') or base_end.get('reached')) else 0
   if no_progress_count>=3:raise ValueError('连续三次未产生有效位移，保持停车；检查视觉或步态，未授权抬手')
   if travel>args.max_travel+.00001:raise ValueError('累计实测路径超过%.0f厘米，已停车，不继续举手'%(args.max_travel*100))
   if stationary_center_timeout(code,base_end,result.get('mode')):
    centering_disabled=True
    print('[CENTER_SKIP] 画面居中转向未产生有效进展，已确认停稳。本次跳过自动居中，重新识别后按现有方向走近；不提高转速。',flush=True)
    continue
   if recoverable_visual_stop(code,base_end,recoveries,travel,rotation,args.max_travel):
    recoveries+=1
    print('[VISION_RECOVER] 视觉中断或本段未有效接近，已确认停车；持续等待重新识别（第%d次恢复），恢复后重新采图、规划。'%recoveries,flush=True)
    wait_visual_ready(folder/'vision.json')
    recovered=stable_scene(c);atomic(folder/('recovered_scene_%d.json'%round_id),recovered)
    print('[VISION_RECOVERED] 新目标坐标已取得；重新测量当前位置，不沿用走动前的手臂计划。',flush=True)
    continue
   if code:raise ValueError('底盘停止：'+str(base_end.get('reason') or ('子进程异常退出，exit='+str(code)))+'；详见base.log，不继续举手')
   time.sleep(.8)
 finally:watch.close();lock.close()
if __name__=='__main__':
 try:sys.exit(main())
 except KeyboardInterrupt:print('\n[CANCEL] 已请求停止，未继续下一阶段。');sys.exit(130)
 except Exception as e:print('未开始/已停止：'+str(e));sys.exit(1)

"""Supervised automatic visual hover experiment; no contact command exists."""
import argparse,hashlib,json,os,signal,struct,subprocess,sys,threading,time
from datetime import datetime
from pathlib import Path
import cv2,numpy as np
from vision_runtime import Observer,TelemetryReader
from approach_policy import Approach,SLOTS
from mapping_store import latest,reference_hashes,PERCEPTION_MODEL,working_bundle
from working_pose import bind
from preposition_search import Search
from motion_calibration import summarize_motion as summarize
ROOT=Path(__file__).resolve().parents[1]
DATA=Path.home()/'.local/state/guidebot/wall_servo_05'
VISION=Path.home()/'.local/state/guidebot/hand_tracking_05'
CALIBRATION=Path.home()/'.local/state/guidebot/visual_calibration_vision05'
PRESET=Path.home()/'.local/state/guidebot/arm_preset_01/presets/current.json'

def wall_plane(observer):
 wall=observer.get('/api/wall/status')
 if not wall.get('detected') or wall.get('depth_m') is None:raise ValueError('墙面目标未识别')
 import urllib.request
 req=urllib.request.Request('http://100.101.36.77:8765/api/freeze',data=b'{"scene":"lab"}',headers={'Content-Type':'application/json'})
 shot=json.load(observer.opener.open(req,timeout=2));folder=Path(shot['capture']);camera=json.loads((folder/'camera.json').read_text())
 if abs(int(shot['sequence'])-int(wall['sequence']))>3:raise ValueError('墙面采样不同步')
 for key in ['fx','fy','cx','cy']:
  if abs(camera[key]-observer.camera[key])>.01:raise ValueError('相机内参改变')
 depth=cv2.imread(str(folder/'depth_aligned_u16.png'),-1)
 if depth is None:raise ValueError('墙面深度缺失')
 u,v=wall['target']['center'];z=float(wall['depth_m']);x,y=int(round(u)),int(round(v))
 yy,xx=np.indices(depth.shape);mask=(abs(xx-x)<=55)&(abs(yy-y)<=55)&(depth>0)&(abs(depth*camera['depth_units_m']-z)<.02)
 ys,xs=np.where(mask)
 if len(xs)<150:raise ValueError('墙面有效深度不足')
 take=np.linspace(0,len(xs)-1,min(600,len(xs))).astype(int);xs=xs[take];ys=ys[take];zz=depth[ys,xs]*camera['depth_units_m']
 points=np.column_stack(((xs-camera['cx'])/camera['fx']*zz,(ys-camera['cy'])/camera['fy']*zz,zz))
 center=np.median(points,axis=0);_,_,vectors=np.linalg.svd(points-center,full_matrices=False);normal=vectors[-1]
 residual=abs((points-center)@normal)
 if np.percentile(residual,90)>.0035:raise ValueError('墙面平面拟合不稳定')
 if np.dot(normal,center)>0:normal=-normal
 if abs(normal[2])<.5:raise ValueError('观察墙面角度过斜')
 target=np.array([(u-camera['cx'])/camera['fx']*z,(v-camera['cy'])/camera['fy']*z,z]);target-=normal*((target-center)@normal)
 observer.normal=normal;observer.anchor=target
 return {'normal':normal.tolist(),'target':target.tolist(),'plane_residual_p90_m':float(np.percentile(residual,90)),'capture':str(folder)}

def stable_sample(observer,after):
 with observer.lock:
  state=observer.state
  rows=[r for r in observer.rows if r['phase']=='servo_idle' and r['observed_monotonic']>after and time.monotonic()-r['observed_monotonic']<1.2]
 if state is None or state['phase']!='servo_idle' or time.monotonic()-state['sampled_monotonic']>.25:return None
 unique={r['sequence']:r for r in rows};rows=list(unique.values())[-6:]
 if not rows or time.monotonic()-rows[-1]['observed_monotonic']>.20:return None
 if len(rows)<3 or rows[-1]['observed_monotonic']-rows[0]['observed_monotonic']<.2:
  row=rows[-1]
  if row.get('contact_patch_score',0)<.90 or row.get('depth_support_count',0)<35 or row.get('depth_span_m',float('inf'))>.002000001 or row.get('frame_age_s',1.)>.20:return None
  result=dict(row);result['observation_mode']='single_fresh'
  return result,state
 xyz=np.array([r['relative_xyz_m'] for r in rows]);median=np.median(xyz,axis=0)
 if np.max(np.linalg.norm(xyz-median,axis=1))>.004:return None
 result=dict(rows[-1]);result['observation_mode']='multi_frame';result['finger_xyz_m']=np.median([r['finger_xyz_m'] for r in rows],axis=0).tolist();result['target_xyz_m']=np.median([r['target_xyz_m'] for r in rows],axis=0).tolist()
 return result,state

def main():
 global PRESET
 parser=argparse.ArgumentParser();parser.add_argument('--check',action='store_true');parser.add_argument('--check-vision',action='store_true');args=parser.parse_args();cv2.setNumThreads(1)
 refs=[VISION/'servo/hand_current.json',VISION/'wall_target/current.json']
 services=subprocess.check_output(['pgrep','-af','[p]anel_web.py'],text=True)
 if '/home/lxy/GuideBot_hand_tracking_05/tools/panel_web.py' not in services:raise ValueError('当前不是05相机服务，请先启动05预览')
 source_preset=PRESET
 mapping,mapping_path,working_path=working_bundle(DATA,refs,source_preset)
 if working_path is not None:
  PRESET=working_path
  print('[WORKING_POSE] 复用这轮实际到过的工作姿势，不覆盖原预备动作。',flush=True)
 preset=json.loads(PRESET.read_text())
 if mapping is None:mapping,mapping_path=latest(DATA,refs,PRESET)
 if mapping is None:mapping,mapping_path=latest(CALIBRATION,refs,PRESET)
 print('[MAPPING] '+('复用当前参考匹配的实测映射：'+str(mapping_path) if mapping is not None else '没有匹配当前参考的映射；同次抬手先标定，再接近。'),flush=True)
 folder=DATA/'sessions'/datetime.now().strftime('%Y%m%d_%H%M%S_%f');folder.mkdir(parents=True)
 r,w=os.pipe();os.set_blocking(w,False);observer=Observer(w,folder,refs)
 try:
  observer.startup_check();plane=wall_plane(observer);(folder/'plane.json').write_text(json.dumps(plane,indent=2))
  model=Approach(mapping,preset['command_path_rad'][-1]) if mapping is not None else None;print('墙面/参考预检通过；终点是墙前4厘米，不含接触。',flush=True)
  if args.check_vision:return 0
  binary=ROOT/'build/right_arm_wall_servo'
  if not binary.exists():raise ValueError('请先build_servo.sh')
  version=subprocess.check_output([str(binary),'--version'],text=True).strip()
  if version!='wall-servo-05-integrated-r3':raise ValueError('执行器版本不匹配，尚未运行自动恢复版')
  print('[BUILD] '+version+'：视觉丢失保持姿态，恢复后自动继续。',flush=True)
  print('[VISION_POLICY] adaptive-target-r1：使用当前稳定目标，不锁定启动坐标。',flush=True)
  print('[CAMERA_WATCH] content-r1：同时检查帧时效与原始图像是否冻结。',flush=True)
  if subprocess.run([str(binary),'--check-scheduler']).returncode:raise ValueError('新执行器缺少实时调度权限，请先setcap和--timing-probe')
  if args.check:return 0
  if not sys.stdin.isatty():raise ValueError('必须现场交互终端运行')
  if subprocess.run(['/usr/bin/python3',str(ROOT/'tools/check_arm_conflicts.py')]).returncode:raise ValueError('旧上肢进程仍在运行，请先r收回')
  tr,tw=os.pipe();cr,cw=os.pipe();env=dict(os.environ,GUIDEBOT_CAL_VISION_FD=str(r),GUIDEBOT_CAL_TELEMETRY_FD=str(tw),GUIDEBOT_SERVO_STEP_FD=str(cr))
  if mapping is None:env['GUIDEBOT_NEED_CALIBRATION']='1'
  try:p=subprocess.Popen([str(binary),str(PRESET)],stdin=None,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,pass_fds=(r,tw,cr),env=env)
  except Exception:
   for fd in [tr,tw,cr,cw]:os.close(fd)
   raise
  for fd in [r,tw,cr]:os.close(fd)
  r=-1;os.set_blocking(cw,False);reader=TelemetryReader(tr,observer,folder/'joint_states.jsonl');reader.start()
  observer.thread=threading.Thread(target=observer.run,daemon=True);observer.thread.start()
  def console():
   pending=b''
   with (folder/'console.log').open('wb') as log:
    while True:
     chunk=p.stdout.read1(4096)
     if not chunk:break
     log.write(chunk);log.flush();os.write(1,chunk);pending+=chunk
     lines=pending.split(b'\n');pending=lines.pop()
     for line in lines:
      if line.startswith((b'[SERVO_READY]',b'[CAL_READY]')):observer.arm_ready=True
  pump=threading.Thread(target=console,daemon=True);pump.start()
  search=Search();search_limit_reported=False;calibration_handled=mapping is not None;calibration_ack=None;last_wait_report=0.
  seq=0;waiting=None;after=time.monotonic();finished=False;began=None;center_checked=False;arrival=None;active_seconds=0.;last_tick=time.monotonic()
  def send(kind,dq=(0.,0.,0.)):
   nonlocal seq
   seq+=1;payload=struct.pack('=dQq3d',time.monotonic(),seq,kind,*map(float,dq));count=os.write(cw,payload)
   if count!=48:raise RuntimeError('动作指令写入不完整')
  def save(status,**detail):
   result=dict(status=status,motion_enabled=False,contact_attempted=False,contact_verified=False,**detail);(folder/'result.json').write_text(json.dumps(result,ensure_ascii=False,indent=2));return result
  try:
   with (folder/'steps.jsonl').open('w') as log:
    while p.poll() is None:
     with observer.lock:state=observer.state
     now=time.monotonic();tick_elapsed=now-last_tick;last_tick=now
     if state is None or now-state['sampled_monotonic']>.3:time.sleep(.05);continue
     phase=state['phase']
     if phase in ('cal_ready','cal_raising'):
      if search.request(state,observer.presence,now):
       send(6);print('[SEARCH_RAISE] 相机和方块有效，指端未找到；小步抬高约1.7度，入镜后停止搜索。',flush=True)
      if search.exhausted and not search_limit_reported:
       search_limit_reported=True;print('[SEARCH_LIMIT] 已达到额外10度搜索上限，保持当前姿态；r收回。',flush=True)
     if phase.startswith('cal_') or (len(phase)>2 and phase[0].isdigit() and phase[1]==':'):
      if phase=='cal_complete' and not calibration_handled:
       calibration_handled=True
       try:
        with observer.lock:result=summarize(list(observer.rows))
        if reference_hashes(refs)!=observer.hashes:raise ValueError('标定期间参考文件发生变化，映射无效')
        result.update(reference_sha256=observer.hashes,preset_sha256=hashlib.sha256(PRESET.read_bytes()).hexdigest(),created_at=datetime.now().astimezone().isoformat())
        result['perception_model']=PERCEPTION_MODEL;result['command_center_rad']=list(state['command']);model=Approach(result,result['command_center_rad']);mapping=result
        result=bind(folder,result,source_preset,json.loads(source_preset.read_text()),state['command'],state['measured']);mapping=result
        (folder/'mapping.json').write_text(json.dumps(result,ensure_ascii=False,indent=2))
        send(5);calibration_ack=dict(start=now,last=now);print('[MAPPING_SAVED] 实测映射已核验；保持姿态自动进入接近。',flush=True)
       except (ValueError,KeyError) as exc:
        send(4);save('calibration_rejected',reason=str(exc));print('[MAPPING_REJECTED] '+str(exc)+'；保持姿势，r收回。',flush=True)
      if phase=='cal_complete' and calibration_ack is not None:
       if now-calibration_ack['start']>3:
        send(4);calibration_ack=None;save('mapping_ack_failed');print('[MAPPING_REJECTED] 执行器未确认映射，保持当前姿态，r收回。',flush=True)
       elif now-calibration_ack['last']>.5:
        send(5);calibration_ack['last']=now
      time.sleep(.05);continue
     calibration_ack=None
     if phase=='servo_ready':time.sleep(.05);continue
     if model is None:time.sleep(.05);continue
     if phase in ('servo_paused','servo_waiting_visual'):
      waiting=None;arrival=None;model.previous=None;model.progress=[];after=now
      time.sleep(.05);continue
     if began is None:began=now
     if not center_checked and phase=='servo_idle':
      if np.max(np.abs(np.asarray(state['measured'])[SLOTS]-np.asarray(mapping['joint_center_rad'])))>.04:
       raise ValueError('当前预备姿态实测与标定中心相差超过0.04rad')
      center_checked=True
     if phase=='servo_retracting':time.sleep(.05);continue
     if arrival is not None:
      if phase=='servo_done':
       save('hover_reached',steps=model.steps,observed=arrival['observed']);print('[APPROACH_DONE] 已确认执行器停在墙前悬停位置，未接触。输入r收回。',flush=True);finished=True;arrival=None
      elif now-arrival['sent']>2:raise ValueError('悬停停止指令未获得执行器确认')
      time.sleep(.05);continue
     if phase=='servo_done' or finished:time.sleep(.05);continue
     if phase in ('servo_idle','servo_moving'):active_seconds+=max(0.,tick_elapsed)
     if active_seconds>300:raise ValueError('自动调整有效运行时间超过300秒')
     if waiting is not None:
      if phase=='servo_idle' and np.max(abs(np.asarray(state['command'])-waiting['target']))<1e-5:
       after=waiting['sent'];waiting=None
      elif now-waiting['sent']>8:raise ValueError('动作执行或应答超过8秒')
      else:time.sleep(.05);continue
     sample=stable_sample(observer,after)
     if sample is None:
      if now-last_wait_report>=3:
       last_wait_report=now;view=observer.latest or {}
       print('[WAIT_OBSERVATION] '+(view.get('reason') or '等待至少3个新鲜且一致的真实指尖/目标观测')+'；保持当前姿态。',flush=True)
      time.sleep(.05);continue
     obs,state=sample;point=np.asarray(obs['finger_xyz_m'])-np.asarray(obs['target_xyz_m'])
     model.update_model(point,state['command']);plan=model.plan(obs['finger_xyz_m'],obs['target_xyz_m'],obs['normal_camera'],state['command'],max_step_m=.001 if obs.get('observation_mode')=='single_fresh' else .004)
     log.write(json.dumps(dict(plan,observation_mode=obs.get('observation_mode'),sequence=obs['sequence'],finger=obs['finger_xyz_m'],target=obs['target_xyz_m'],q=state['measured'],command=state['command']),ensure_ascii=False)+'\n');log.flush()
     if plan['done']:
      send(2);arrival={'sent':now,'observed':obs};continue
     target=np.asarray(state['command']).copy();target[SLOTS]+=plan['dq'];send(1,plan['dq']);waiting=dict(target=target,sent=now)
     print('[VISUAL_STEP] 第{}步 {}；横向误差{:.1f}mm，墙面间隙{:.1f}mm。'.format(plan['step'],plan['phase'],plan['tangent_m']*1000,plan['gap_m']*1000),flush=True)
     after=now;time.sleep(.05)
   if not finished:save('not_completed',native_exit_code=p.returncode)
   return p.wait()
  except (ValueError,RuntimeError,OSError) as exc:
   print('[APPROACH_STOP] '+str(exc)+'；保持当前姿态，输入r沿路径收回，q取消。',flush=True);save('stopped',reason=str(exc))
   try:send(4)
   except OSError:pass
   p.wait()
   return 1
  finally:
   if p.poll() is None:p.send_signal(signal.SIGINT);p.wait(timeout=8)
   observer.stop.set();observer.thread.join(timeout=2);reader.join(timeout=2);pump.join(timeout=2);os.close(cw)
 finally:
  if r>=0:os.close(r)
  os.close(w);print('闭环日志：'+str(folder),flush=True)

if __name__=='__main__':
 try:sys.exit(main())
 except KeyboardInterrupt:raise SystemExit('用户取消，已请求释放')
 except (OSError,ValueError,RuntimeError,KeyError) as exc:raise SystemExit('未开始/已停止：'+str(exc))

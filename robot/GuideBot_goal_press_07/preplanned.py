from pathlib import Path
import argparse,json,math,time,subprocess,fcntl,signal,importlib.util
from datetime import datetime
import run_residual3 as support
from goal_plan import select_goal,select_local_goal,world_goal,goal_error
from stance import prepare,approach_range_error
ROOT=Path(__file__).resolve().parent
# Button center depth plus local orientation; no global single-plane gate.
import button_scene as strict

def scene(c):
 deadline=time.monotonic()+20;last=None
 while time.monotonic()<deadline:
  try:return strict.observe(c)
  except (ValueError,OSError) as e:
   if str(e)!=last:print('[WAIT_FULL_SCENE]',str(e),flush=True);last=str(e)
   time.sleep(.2)
 raise ValueError('20秒内未取得完整墙面测量；未继续执行')
def probe():
 p=subprocess.run([str(ROOT/'build/base_adjust'),'--probe'],stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True)
 for line in reversed(p.stdout.splitlines()):
  try:v=json.loads(line)
  except ValueError:continue
  if p.returncode==0 and v.get('state_valid') and all(k in v for k in ['x','y','yaw','waist_rad']):return v
 raise ValueError('底盘只读状态检查未通过：'+p.stdout[-2000:])
def arm_state():return json.loads(subprocess.check_output([str(support.G/'build/read_state_pose')],text=True))

def execute_step(step,folder,watch,budget,arrival_radius=.06):
 support.conflicts();print('[ODOM_GOAL_MODE] 目标已锁定；途中视觉只记录，使用里程计闭环到位。',flush=True)
 support.atomic(folder/'operator.json',dict(operator_run=True,confirmed_at=time.monotonic()))
 request=folder/('move_%d.json'%budget['count']);budget['count']+=1
 support.atomic(request,dict(dx_m=step[0],dy_m=step[1],yaw_rad=step[2],speed_m_s=.25,navigation_goal=True,arrival_radius_m=arrival_radius))
 end=None
 with (folder/'base.log').open('a') as log:
  p=subprocess.Popen([str(ROOT/'build/base_adjust'),str(request),str(folder/'vision.json'),str(folder/'operator.json')],stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True)
  try:
   for line in p.stdout:
    print(line,end='',flush=True);log.write(line);log.flush()
    if line.startswith('[BASE_END] '):end=json.loads(line[len('[BASE_END] '):])
   code=p.wait()
  except BaseException:
   p.send_signal(signal.SIGINT);p.wait(timeout=18);raise
 if end is None:raise ValueError('没有有效停车回执，停止任务')
 budget['travel']+=float(end['actual_distance_m']);budget['rotation']+=abs(float(end['actual_yaw_rad']))
 if budget['travel']>1.0 or budget['rotation']>math.radians(10):raise ValueError('累计路径或转向预算已耗尽；不继续伸手')
 # Only a stationary, ordinary early brake can proceed to a fixed-goal correction.
 if not end.get('settled') or end.get('cancelled') or end.get('stop_return')!=0 or end.get('reason') not in ('','stopped without useful progress; inspect telemetry'):raise ValueError('移动中断，保留原目标但不自动重试：'+str(end.get('reason')))
 if code not in (0,2):raise ValueError('底盘异常退出：'+str(code))
 return end

def main():
 print('[VERSION] goal_press_07_arrival_repair；移动轴速度0.25m/s；6厘米停车复核，完整手臂路径通过才抬手。',flush=True)
 p=argparse.ArgumentParser();p.add_argument('--check',action='store_true');args=p.parse_args()
 folder=Path.home()/'.local/state/guidebot/goal_press_07'/datetime.now().strftime('%Y%m%d_%H%M%S_%f');folder.mkdir(parents=True)
 # Share the existing coordinator lock: old and new versions cannot overlap.
 lockpath=Path.home()/'.local/state/guidebot/auto_wall_press_continuous_01/session.lock';lockpath.parent.mkdir(parents=True,exist_ok=True)
 with lockpath.open('a') as lock:
  fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB);support.conflicts()
  c=json.loads((Path.home()/'.local/state/guidebot/camera_body_calibration_01/current.json').read_text())
  initial=scene(c);state=arm_state();origin=probe()
  def report(k,v):print('[PREPLAN_'+k.upper()+']',v,flush=True)
  chosen=select_goal(state,c,initial,support.URDF,report=report);goal=world_goal(chosen['pose'],origin)
  support.atomic(folder/'goal.json',dict(origin=origin,world_goal=goal,**chosen));print('[GOAL_LOCKED] 已验证完整伸手和按压路径；目标偏移/朝向：',chosen['pose'],'日志：',folder,flush=True)
  if args.check:print('[CHECK_ONLY] 只读测量及规划；未发送运动命令。');return
  print('固定目标站位任务；途中仅跟踪定位，不重新搜索。确认平整、无障碍，输入RUN开始；到位后仍需PRESS确认按压。',flush=True)
  if input().strip()!='RUN':return
  current=probe()
  if math.hypot(current['x']-origin['x'],current['y']-origin['y'])>.01 or abs(goal_error(dict(x=origin['x'],y=origin['y'],yaw=origin['yaw']),current)[2])>math.radians(1):raise ValueError('等待RUN期间机器人已移动；原预测作废，请重新启动')
  watch=support.VisionWatch(folder/'vision.json');watch.start();budget=dict(count=0,travel=0.,rotation=0.)
  try:
   # One native process tracks both translation and orientation to the locked goal.
   err=goal_error(goal,probe())
   if math.hypot(*err[:2])>.06 or abs(err[2])>math.radians(1.5):
    print('[NAVIGATE_FIXED_GOAL] 一次任务跟踪位置和朝向：',err,flush=True)
    execute_step(err,folder,watch,budget)
   err=goal_error(goal,probe())
   if math.hypot(*err[:2])>.06 or abs(err[2])>math.radians(1.5):raise ValueError('到位复核超出6厘米/1.5度；未伸手')
   plan=None
   for repair in range(3):
    print('[ARRIVAL_VERIFY] 第%d次实测路径复核；最多允许两次局部站位修正。'%(repair+1),flush=True)
    support.wait_visual_ready(folder/'vision.json',timeout=20)
    final=scene(c);fresh_state=arm_state()
    support.atomic(folder/('arrival_measurement_%d.json'%repair),dict(scene=final,state=fresh_state))
    try:
     error=approach_range_error(final,.02)
     if error:raise ValueError(error)
     plan=prepare(fresh_state,c,final,support.URDF,raise_m=.02)
     if not plan.get('command_path_rad') or not plan.get('press_path_rad'):raise ValueError('当前路径缺失')
     break
    except ValueError as error:
     support.atomic(folder/('arrival_failure_%d.json'%repair),dict(reason=str(error)))
     print('[ARM_RECHECK_FAILED]',str(error),flush=True)
     if repair==2:raise ValueError('两次站位修正后路径仍失败，未抬手：'+str(error))
    correction=select_local_goal(fresh_state,c,final,support.URDF,report=report)
    correction_origin=probe();correction_goal=world_goal(correction['pose'],correction_origin)
    support.atomic(folder/('repair_goal_%d.json'%repair),dict(origin=correction_origin,world_goal=correction_goal,**correction))
    delta=goal_error(correction_goal,probe())
    if math.hypot(*delta[:2])+.04>1.-budget['travel']:raise ValueError('剩余移动预算不足以执行局部修正')
    print('[LOCAL_REPAIR] 完整路径预测通过，执行8厘米内修正；到位后重新测量。',delta,flush=True)
    execute_step(delta,folder,watch,budget,arrival_radius=.025)
    remainder=goal_error(correction_goal,probe())
    if math.hypot(*remainder[:2])>.025 or abs(remainder[2])>math.radians(1.5):raise ValueError('局部修正未到位，不伸手')
   if plan is None:raise ValueError('未取得完整手臂路径')
   planfile=folder/'arm_plan.json';support.atomic(planfile,plan)
   print('[ARM_READY] 当前实测完整路径复核通过，开始手臂交接；PRESS仍需现场输入。',flush=True)
   support.conflicts();return support.arm_handoff(planfile,folder)
  finally:watch.close()
if __name__=='__main__':
 try:raise SystemExit(main())
 except KeyboardInterrupt:print('[CANCEL] 已取消，不继续下一阶段。');raise SystemExit(130)
 except Exception as e:print('[STOP]',str(e));raise SystemExit(1)

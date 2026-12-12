"""Operator initiated, one 3-degree SDK turn. Never runs a tour or arm motion."""
from pathlib import Path
from datetime import datetime
import argparse,fcntl,json,math,subprocess,sys,time,signal
import run as coordinator

def main():
 a=argparse.ArgumentParser();a.add_argument('--speed',type=float,choices=(.20,.30),default=.30);a.add_argument('--expiry',type=float,choices=(.12,.30),default=.12);a.add_argument('--right',action='store_true');args=a.parse_args()
 if not sys.stdin.isatty():raise ValueError('请在现场交互终端运行')
 root=Path(__file__).resolve().parent;folder=Path.home()/'.local/state/guidebot/turn_diagnostic'/datetime.now().strftime('%Y%m%d_%H%M%S_%f');folder.mkdir(parents=True)
 lockpath=Path.home()/'.local/state/guidebot/auto_wall_press_01/session.lock';lockpath.parent.mkdir(parents=True,exist_ok=True)
 with lockpath.open('a') as owner:
  fcntl.flock(owner,fcntl.LOCK_EX|fcntl.LOCK_NB);coordinator.conflicts()
  print('独立转向诊断：目标转向3度，不前进、不伸手、不切换步态。\n现场确认脚下平整、周围转动空间无障碍，遥控器在手；输入RUN开始，其他输入退出。\n速度%.2frad/s；每条指令有效%.2fs；日志：%s'%(args.speed,args.expiry,folder),flush=True)
  if input().strip()!='RUN':return 0
  coordinator.atomic(folder/'operator.json',dict(operator_run=True,confirmed_at=time.monotonic()))
  coordinator.atomic(folder/'step.json',dict(dx_m=0,dy_m=0,yaw_rad=math.radians(-3 if args.right else 3),turn_speed_rad_s=args.speed,command_duration_s=args.expiry,speed_m_s=.25))
  watch=coordinator.VisionWatch(folder/'vision.json');watch.start();child=None;began=False;end=None
  try:
   coordinator.wait_visual_ready(folder/'vision.json',timeout=8);coordinator.conflicts()
   with (folder/'base.log').open('w') as log:
    child=subprocess.Popen([str(root/'build/base_adjust'),str(folder/'step.json'),str(folder/'vision.json'),str(folder/'operator.json')],stdout=subprocess.PIPE,stderr=subprocess.STDOUT,universal_newlines=True,bufsize=1)
    for line in child.stdout:
     print(line,end='',flush=True);log.write(line);log.flush()
     if line.startswith('[BASE_BEGIN] '):began=True
     if line.startswith('[BASE_END] '):end=json.loads(line[len('[BASE_END] '):])
    code=child.wait()
   if end is not None:print('[TURN_DIAG_RESULT] '+json.dumps(dict(process_return=code,actual_turn_deg=math.degrees(end['actual_yaw_rad']),settled=end.get('settled'),reason=end.get('reason')),ensure_ascii=False),flush=True)
   else:print('[TURN_DIAG_REJECT] 未产生移动回执，详见以上预检原因。',flush=True)
   return code
  finally:
   if child is not None and child.poll() is None:
    child.send_signal(signal.SIGINT);child.wait(timeout=8)
   watch.close()
if __name__=='__main__':
 try:sys.exit(main())
 except KeyboardInterrupt:print('已取消转向诊断。');sys.exit(130)
 except Exception as e:print('诊断未开始/停止：'+str(e));sys.exit(1)

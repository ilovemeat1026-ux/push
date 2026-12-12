from pathlib import Path
from datetime import datetime
import sys,json,os,subprocess,argparse
from planner import prepare,G
from scene import observe
ROOT=Path(__file__).resolve().parent

def main():
 p=argparse.ArgumentParser();p.add_argument('--check',action='store_true');args=p.parse_args()
 accepted=Path.home()/'.local/state/guidebot/camera_body_calibration_01/current.json'
 if not accepted.exists():raise ValueError('没有通过验证的相机到机身转换')
 c=json.loads(accepted.read_text())
 if subprocess.run(['/usr/bin/python3',str(Path.home()/'GuideBot_wall_servo_05/tools/check_arm_conflicts.py')]).returncode:raise ValueError('其他上肢程序未退出')
 state=json.loads(subprocess.check_output([str(G/'build/read_state_pose')],text=True));scene=observe(c);urdf=Path.home()/'GuideBot_elevator_call_01/assets/kinematics/g1_23dof.urdf';plan=prepare(state,c,scene,urdf)
 folder=Path.home()/'.local/state/guidebot/wall_target_reach_01'/datetime.now().strftime('%Y%m%d_%H%M%S_%f');folder.mkdir(parents=True);(folder/'plan.json').write_text(json.dumps(plan,ensure_ascii=False,indent=2))
 print('贴纸机身坐标（米）：'+str(scene['target_torso_m']),flush=True);print('终点手部包围盒估计墙面间隙：%.1f厘米；不接触、不按压。'%(plan['estimated_hand_box_gap_m']*100),flush=True);print('日志：'+str(folder),flush=True)
 if args.check:return
 if not sys.stdin.isatty():raise ValueError('必须在现场终端运行')
 # Require a current target at RUN time; geometry is refreshed by restarting after any base movement.
 print('计划生成后保持站位、墙面和相机不动；若发生移动，请Ctrl+C退出并重新运行。',flush=True)
 child=subprocess.Popen([str(ROOT/'build/target_hover'),str(folder/'plan.json')],stdout=subprocess.PIPE,stderr=subprocess.STDOUT,bufsize=0)
 with (folder/'motion.log').open('wb') as log:
  while True:
   try:data=os.read(child.stdout.fileno(),4096)
   except KeyboardInterrupt:
    import signal
    child.send_signal(signal.SIGINT);continue
   if not data:break
   log.write(data);log.flush();os.write(sys.stdout.fileno(),data)
 return child.wait()
if __name__=='__main__':
 try:sys.exit(main())
 except Exception as e:raise SystemExit('未开始/已停止：'+str(e))

from pathlib import Path
from datetime import datetime
import sys,json,os,subprocess,argparse
from press_planner_r2 import prepare,G
from scene import observe
ROOT=Path(__file__).resolve().parent

def main():
 p=argparse.ArgumentParser();p.add_argument('--check',action='store_true');p.add_argument('--raise-mm',type=float,default=20);args=p.parse_args()
 accepted=Path.home()/'.local/state/guidebot/camera_body_calibration_01/current.json'
 if not accepted.exists():raise ValueError('没有通过验证的相机到机身转换')
 c=json.loads(accepted.read_text())
 if subprocess.run(['/usr/bin/python3',str(Path.home()/'GuideBot_wall_servo_05/tools/check_arm_conflicts.py')]).returncode:raise ValueError('其他上肢程序未退出')
 state=json.loads(subprocess.check_output([str(G/'build/read_state_pose')],text=True));scene=observe(c);urdf=Path.home()/'GuideBot_elevator_call_01/assets/kinematics/g1_23dof.urdf';
 try:plan=prepare(state,c,scene,urdf,raise_m=args.raise_mm/1000)
 except ValueError as e:
  xyz=scene['target_torso_m'];raise ValueError(str(e)+'；当前目标机身坐标：前方%.1f厘米，左侧%.1f厘米，高于躯干原点%.1f厘米。保持收手，调整站位后重新采集规划。'%(xyz[0]*100,xyz[1]*100,xyz[2]*100))
 folder=Path.home()/'.local/state/guidebot/wall_target_press_01_quick_r3'/datetime.now().strftime('%Y%m%d_%H%M%S_%f');folder.mkdir(parents=True);(folder/'plan.json').write_text(json.dumps(plan,ensure_ascii=False,indent=2))
 print('贴纸机身坐标（米）：'+str(scene['target_torso_m']),flush=True);print('终点手部包围盒估计墙面间隙：%.1f厘米；现场输入PRESS才开始短距离试按。'%(plan['estimated_hand_box_gap_m']*100),flush=True);print('上移%.0f毫米；最大前伸%.1f厘米；模型末端间隙%.1f毫米'%(args.raise_mm,plan['press_max_travel_m']*100,plan['predicted_mesh_end_gap_m']*1000),flush=True)
 print('日志：'+str(folder),flush=True)
 if args.check:return
 if not sys.stdin.isatty():raise ValueError('必须在现场终端运行')
 # Require a current target at RUN time; geometry is refreshed by restarting after any base movement.
 print('计划生成后保持站位、墙面和相机不动；若发生移动，请Ctrl+C退出并重新运行。',flush=True)
 child=subprocess.Popen([str(ROOT/'build/target_press_quick_r3'),str(folder/'plan.json')],stdout=subprocess.PIPE,stderr=subprocess.STDOUT,bufsize=0)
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

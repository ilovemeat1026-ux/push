"""Prepare from live read-only state; native executor independently requires operator RUN."""
from pathlib import Path
from datetime import datetime
import sys,json,subprocess,os
import numpy as np
from kinematics import RightArm
ROOT=Path(__file__).resolve().parent
SLOTS=[15,16,17,18,19,22,23,24,25,26]
def prepare(state,model,distance=.02):
 if state['mode_pr']!=0:raise ValueError('当前不是PR模式')
 motors=state['motor_slots'];q=np.array([motors[i]['q'] for i in SLOTS],float)
 if not np.isfinite(q).all():raise ValueError('关节反馈无效')
 for i in SLOTS:
  if motors[i]['mode']!=1:raise ValueError('受控关节未启用')
 plan=model.forward_plan(q[5:],distance,offset=[.20,0,0]);path=[]
 for point in plan['points']:
  pose=q.copy();pose[5:]=point['q_rad'];path.append(pose.tolist())
 return dict(schema_version=1,sdk_joint_indices=SLOTS,command_path_rad=path,planned_end_rad=path[-1],model_plan=plan,original_snapshot=state,contact_motion_enabled=False)
def main():
 import argparse
 parser=argparse.ArgumentParser();parser.add_argument('--check',action='store_true');args=parser.parse_args()
 conflict=Path.home()/'GuideBot_wall_servo_05/tools/check_arm_conflicts.py'
 if subprocess.run(['/usr/bin/python3',str(conflict)]).returncode:raise ValueError('其他上肢控制器正在运行，请先正常退出')
 state=json.loads(subprocess.check_output([str(ROOT/'build/read_state')],text=True))
 model=RightArm(Path.home()/'GuideBot_elevator_call_01/assets/kinematics/g1_23dof.urdf');plan=prepare(state,model)
 folder=Path.home()/'.local/state/guidebot/arm_geometry_01/empty_probes'/datetime.now().strftime('%Y%m%d_%H%M%S_%f');folder.mkdir(parents=True);path=folder/'plan.json';path.write_text(json.dumps(plan,ensure_ascii=False,indent=2))
 print('模型路径已生成：'+str(path),flush=True);print('基于官方虚拟末端[0.20,0,0]米，沿torso_link前方2厘米；非实测手尖，不接触物体。',flush=True)
 if args.check:return 0
 if not sys.stdin.isatty():raise ValueError('必须现场交互终端运行')
 # exec retains the original terminal. Only the native prompt can authorize movement.
 os.execv(str(ROOT/'build/forward_empty'),[str(ROOT/'build/forward_empty'),str(path)])
if __name__=='__main__':
 try:sys.exit(main())
 except (ValueError,KeyError,OSError,subprocess.SubprocessError) as e:raise SystemExit('未启动：'+str(e))

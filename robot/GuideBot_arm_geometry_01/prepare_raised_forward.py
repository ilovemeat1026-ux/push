"""Stage the recorded raised pose, then a bounded 5cm virtual-endpoint path."""
from pathlib import Path
from datetime import datetime
import json,os,sys,subprocess,hashlib
import numpy as np
from kinematics import RightArm
from raised_forward_plan import raised_forward_plan
from prepare_forward import SLOTS,ROOT

def prepare_raised(state,preset,model):
 if state['mode_pr']!=0:raise ValueError('当前不是PR模式')
 q=np.array([state['motor_slots'][i]['q'] for i in SLOTS],float)
 if not np.isfinite(q).all() or any(state['motor_slots'][i]['mode']!=1 for i in SLOTS):raise ValueError('受控关节反馈无效')
 if preset['schema_version']!=1 or preset['sdk_joint_indices']!=SLOTS:raise ValueError('预备动作格式不匹配')
 original=np.array(preset['command_path_rad'],float)
 if original.ndim!=2 or original.shape[1]!=10 or not 2<=len(original)<=100 or not np.isfinite(original).all():raise ValueError('预备路径无效')
 if np.max(np.abs(original[0]-q))>.08:raise ValueError('请先收回手臂；当前姿势与记录起点不一致')
 if np.max(np.abs(np.array(preset['measured_end_rad'])-original[-1]))>.10:raise ValueError('原记录终点缺少跟随验证')
 # No teaching data is overwritten. Keep left arm/yaw/wrist at live startup.
 prelude=np.tile(q,(len(original)+1,1));prelude[1:,[5,6,8]]=original[:,[5,6,8]]
 raised=prelude[-1].copy()
 if not -.999 < raised[5] < -.80 or not .17<=raised[8]<=.25:raise ValueError('这不是已记录的70度抬手预备姿态')
 plan=raised_forward_plan(model,raised[5:]);forward=[]
 for p in plan['points']:
  pose=raised.copy();pose[5:]=p['q_rad'];forward.append(pose.tolist())
 path=prelude.tolist()+forward[1:]
 if any(abs(p[5]-q[5])>np.deg2rad(90) for p in path):raise ValueError('本次路径超过90度相对抬肩范围')
 for pose in path:
  if np.any(np.array(pose[5:])<model.low) or np.any(np.array(pose[5:])>model.high):raise ValueError('路径超过URDF限位')
 return dict(schema_version=2,sdk_joint_indices=SLOTS,command_path_rad=path,raised_index=len(prelude)-1,model_plan=plan,contact_motion_enabled=False,original_snapshot=state)

def main():
 import argparse
 p=argparse.ArgumentParser();p.add_argument('--check',action='store_true');a=p.parse_args()
 checker=Path.home()/'GuideBot_wall_servo_05/tools/check_arm_conflicts.py'
 if subprocess.run(['/usr/bin/python3',str(checker)]).returncode:raise ValueError('其他上肢控制器正在运行，请先正常退出')
 # Include the new binary names in the process check; the native lock is also retained.
 processes=subprocess.check_output(['ps','-eo','pid=,comm='],text=True)
 if any(line.split()[-1] in ('raised_forward','forward_empty') for line in processes.splitlines() if line.split()):raise ValueError('另一个几何测试仍在运行')
 state=json.loads(subprocess.check_output([str(ROOT/'build/read_state')],text=True))
 source=Path.home()/'.local/state/guidebot/arm_preset_01/presets/current.json'
 raw=source.read_bytes();preset=json.loads(raw)
 model=RightArm(Path.home()/'GuideBot_elevator_call_01/assets/kinematics/g1_23dof.urdf')
 plan=prepare_raised(state,preset,model);plan['preset_sha256']=hashlib.sha256(raw).hexdigest()
 folder=Path.home()/'.local/state/guidebot/arm_geometry_01/raised_forward'/datetime.now().strftime('%Y%m%d_%H%M%S_%f');folder.mkdir(parents=True)
 path=folder/'plan.json';path.write_text(json.dumps(plan,ensure_ascii=False,indent=2))
 print('路径已检查：先回放已记录抬手姿态，再沿身体前方前伸5厘米模型路径，随后原路收回。',flush=True)
 print('5厘米基于官方虚拟末端；未标定真实手部接触点。本次仅空载，不接触墙面。',flush=True)
 print('计划与日志目录：'+str(folder),flush=True)
 if a.check:return
 if not sys.stdin.isatty():raise ValueError('请在现场交互终端运行')
 # Preserve stdin and tee the native output to the session log.
 child=subprocess.Popen([str(ROOT/'build/raised_forward'),str(path)],stdout=subprocess.PIPE,stderr=subprocess.STDOUT,bufsize=0)
 with (folder/'motion.log').open('wb') as log:
  while True:
   try:chunk=os.read(child.stdout.fileno(),4096)
   except KeyboardInterrupt:
    import signal
    child.send_signal(signal.SIGINT)
    continue
   if not chunk:break
   log.write(chunk);log.flush();os.write(sys.stdout.fileno(),chunk)
 return child.wait()
if __name__=='__main__':
 try:sys.exit(main())
 except (ValueError,KeyError,OSError,subprocess.SubprocessError) as e:raise SystemExit('未启动：'+str(e))

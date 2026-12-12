"""Independent 20cm raised-hand empty-space test, operator RUN required."""
from pathlib import Path
from datetime import datetime
import json,os,sys,subprocess,hashlib
import numpy as np
from kinematics import RightArm
from prepare_forward import SLOTS,ROOT

from level_reach_plan import prepare_level

def main():
 import argparse
 p=argparse.ArgumentParser();p.add_argument('--check',action='store_true');a=p.parse_args()
 checker=Path.home()/'GuideBot_wall_servo_05/tools/check_arm_conflicts.py'
 if subprocess.run(['/usr/bin/python3',str(checker)]).returncode:raise ValueError('其他上肢控制器正在运行，请先正常退出')
 # Include the new binary names in the process check; the native lock is also retained.
 processes=subprocess.check_output(['ps','-eo','pid=,comm='],text=True)
 if any(line.split()[-1] in ('raised_forward','forward_empty','level_reach20') for line in processes.splitlines() if line.split()):raise ValueError('另一个几何测试仍在运行')
 state=json.loads(subprocess.check_output([str(ROOT/'build/read_state')],text=True))
 model=RightArm(Path.home()/'GuideBot_elevator_call_01/assets/kinematics/g1_23dof.urdf')
 plan=prepare_level(state,model)
 folder=Path.home()/'.local/state/guidebot/arm_geometry_01/level_reach20'/datetime.now().strftime('%Y%m%d_%H%M%S_%f');folder.mkdir(parents=True)
 path=folder/'plan.json';path.write_text(json.dumps(plan,ensure_ascii=False,indent=2))
 print('路径已检查：先屈肘举手至新起点，再水平前伸20厘米，随后原路收回。',flush=True)
 print('20厘米基于官方虚拟末端；未标定真实手部接触点。本次仅空载，不接触墙面。',flush=True)
 print('计划与日志目录：'+str(folder),flush=True)
 if a.check:return
 if not sys.stdin.isatty():raise ValueError('请在现场交互终端运行')
 # Preserve stdin and tee the native output to the session log.
 child=subprocess.Popen([str(ROOT/'build/level_reach20'),str(path)],stdout=subprocess.PIPE,stderr=subprocess.STDOUT,bufsize=0)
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

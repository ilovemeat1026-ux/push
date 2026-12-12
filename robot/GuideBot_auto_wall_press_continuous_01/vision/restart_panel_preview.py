"""Update this project's camera-only service, refusing if a known arm controller is active."""
from pathlib import Path
import os
import signal
import subprocess
import time
ROOT=Path(__file__).resolve().parents[1]
controllers={'right_arm_servo','right_arm_jog','right_elbow_test','right_shoulder_test','right_reach_test','right_reach02_test','motion_library_server','teach_with_name'}
old=[]
for folder in Path('/proc').iterdir():
    if not folder.name.isdigit():continue
    try:args=[p.decode() for p in (folder/'cmdline').read_bytes().split(b'\0') if p]
    except (OSError,UnicodeError):continue
    if args and Path(args[0]).name in controllers:raise SystemExit('手臂控制器在运行，未重启相机。')
    if len(args)==2 and args[1]==str(ROOT/'tools/panel_web.py'):old.append(int(folder.name))
for pid in old:os.kill(pid,signal.SIGTERM)
for _ in range(50):
    if not any(Path('/proc',str(pid)).exists() for pid in old):break
    time.sleep(.1)
else:raise SystemExit('旧相机服务未结束，未启动第二实例。')
with open('/tmp/guidebot_panel_ui.log','ab') as log:
    process=subprocess.Popen(['/usr/bin/python3',str(ROOT/'tools/panel_web.py')],stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
print('camera_only_pid',process.pid)

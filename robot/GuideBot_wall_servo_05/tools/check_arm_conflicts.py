"""Fail closed on known arm/tour processes; never kills another controller."""
from pathlib import Path
import os
import sys
markers=('right_arm_preset_replay_quick03','right_arm_visual_calibration_vision05','right_arm_wall_servo','right_arm_visual_calibration','right_arm_preset_replay_fast','right_arm_preset_record','right_arm_preset_replay','right_arm_wall_4dof','right_arm_wall_130','right_arm_wall_prepare','right_arm_wall_raise','motion_library_server','teach_with_name','record_motion','right_elbow_test','right_shoulder_test','right_reach_test','right_reach02_test','right_arm_jog','right_arm_servo',
         'demo_standing_waist_gesture','pubcmd','start_full_tour.sh')
conflicts=[]
for folder in Path('/proc').iterdir():
    if not folder.name.isdigit() or int(folder.name)==os.getpid():continue
    try:
        raw=(folder/'cmdline').read_bytes().split(b'\0')
        args=[arg.decode(errors='replace') for arg in raw if arg]
        if any(Path(arg).name in markers for arg in args):
            conflicts.append((folder.name,args[0] if args else ''))
    except FileNotFoundError:pass
    except PermissionError:
        print('无法检查进程，未启动手臂测试。',file=sys.stderr);sys.exit(1)
if conflicts:
    print('检测到其他动作/导览进程，未启动；请先正常退出它们：',conflicts,file=sys.stderr)
    sys.exit(1)

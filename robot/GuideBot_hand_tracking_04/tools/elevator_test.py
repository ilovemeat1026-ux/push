"""Single operator entry for lab preparation and later on-site elevator trials."""
import argparse
import os
from datetime import datetime
import json
from pathlib import Path
import subprocess
import urllib.request

ROOT=Path(__file__).resolve().parents[1]
DATA=Path.home()/'.local/state/guidebot/elevator'
OPENER=urllib.request.build_opener(urllib.request.ProxyHandler({}))


def readiness():
    ready={"target_height_m":json.loads((ROOT/"config/elevator_test.json").read_text())["target_button_height_m"]}
    for name in ('right_arm_jog','stream_rgbd'):
        ready[name]=(ROOT/'build'/name).is_file()
    try:
        with OPENER.open('http://100.101.36.77:8765/api/status',timeout=2) as response:status=json.load(response)
        ready.update(camera_ready=status.get('ready',False),camera_fps=status.get('fps',0),references=status.get('references',{}))
    except OSError:ready.update(camera_ready=False,references={})
    poses=list((DATA/'arm_tests').glob('*/hover_*.json'))
    ready['recorded_hover_poses']=len(poses)
    ready['fingertip_height_measured']=False
    profile=DATA/'test_profiles/lab_practice.json'
    if profile.exists():
        p=json.loads(profile.read_text());ready['target_height_m']=p['target_height_m'];ready['fingertip_height_measured']=p.get('measured_fingertip_height_m') is not None
    ready['automatic_visual_servo_ready']=False
    ready['automatic_navigation_press_ready']=False
    return ready


def register_profile():
    folders=list((DATA/'arm_tests').glob('*/hover_*.json'))
    if not folders:raise ValueError('请先在微调保持阶段输入h，记录预备姿态')
    pose=max(folders,key=lambda p:p.stat().st_mtime)
    value=input('目标按钮离地高度，米（默认1.10）：').strip()
    height=float(value or '1.10')
    if not .4<=height<=1.6:raise ValueError('请核对高度单位，应为米')
    value=input('实测当前指端离地高度，米（未量过直接回车，不会自动假定已到目标高度）：').strip()
    measured=None if not value else float(value)
    if measured is not None and not .2<=measured<=1.8:raise ValueError('指端高度无效')
    profile=dict(schema_version=1,purpose='lab_practice',target_height_m=height,measured_fingertip_height_m=measured,
                 finger_candidate='middle_fingertip',hover_pose=str(pose),source='operator_measurement' if measured is not None else 'not_measured',
                 automatic_replay_enabled=False,visual_servo_calibrated=False,created_at=datetime.now().astimezone().isoformat())
    folder=DATA/'test_profiles';folder.mkdir(parents=True,exist_ok=True)
    history=folder/('lab_practice_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'.json')
    history.write_text(json.dumps(profile,ensure_ascii=False,indent=2))
    (folder/'lab_practice.json').write_text(json.dumps(profile,ensure_ascii=False,indent=2))
    print('已记录实验室配置：'+str(history)+'；高度不会直接转换成关节目标。')


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--check',action='store_true')
    parser.add_argument('--scene',choices=['lab','competition'],default='lab')
    args=parser.parse_args()
    if args.check:print(json.dumps(readiness(),ensure_ascii=False,indent=2));return
    current_scene=args.scene
    print('当前场地：'+current_scene)
    print('电梯测试工作台 · 与导览02/05隔离\n现在可在实验室准备，不要求到电梯口。')
    print('相机界面：http://100.101.36.77:8765/（机器人私有网络）')
    print('机械臂只有在选择1且另外输入RUN后才接管。相机和亮灯选项不控制机器人。')
    while True:
        print('\n1 抬手保持/微调/记录姿态/已示教短轨迹试按\n2 保存目标高度与预备姿态配置\n3 采集灭灯样本（到电梯旁后）\n4 采集橙灯亮样本（到电梯旁后）\n5 生成亮灯判断模型\n6 观察亮灯/灭→亮变化30秒\n7 检查当前准备状态\n8 自动视觉流程预检（不运动）\n9 指端准备页面\n10 实验室局部视觉标定（需另输入RUN）\n11 工作高度姿态检查（不运动）\n12 已核定路径分段试抬（需另输入RUN）\n0 退出')
        choice=input('请选择：').strip()
        try:
            if choice=='0':return
            if choice=='1':
                print('空载调姿态：u/d肩，b/s肘，i/o侧向，n/m肩精调，f/v肘精调；每次需回车。')
                print('h记录预备；t只记录末点；g退回预备；只有有效h/t短轨迹+ARM_PRESS确认后，a才试按一次。')
                print('实验室没有按钮时只练抬手、微调、h记录、r收回。不要把输入t当成程序知道已经碰到按钮。')
                env=dict(os.environ);env['GUIDEBOT_ELEVATOR_SCENE']=current_scene
                subprocess.run(['bash',str(ROOT/'test_right_arm_jog.sh')],check=False,env=env)
            elif choice=='2':register_profile()
            elif choice in ('3','4','5','6'):
                scene=input('场地lab/competition（当前'+current_scene+'，回车沿用）：').strip() or current_scene
                if scene not in ('lab','competition'):raise ValueError('场地输入无效')
                current_scene=scene
                mode={'3':'sample-off','4':'sample-on','5':'calibrate','6':'watch'}[choice]
                subprocess.run(['/usr/bin/python3',str(ROOT/'tools/lamp_cli.py'),mode,'--scene',scene],check=False)
            elif choice=='8':subprocess.run(['/usr/bin/python3',str(ROOT/'tools/auto_elevator.py'),'--scene',current_scene],check=False)
            elif choice=='9':print('用机器人画面标记固定指端：http://100.101.36.77:8765/hand')
            elif choice=='10':subprocess.run(['/usr/bin/python3',str(ROOT/'tools/auto_elevator.py'),'--calibrate'],check=False)
            elif choice=='11':subprocess.run(['/usr/bin/python3',str(ROOT/'tools/working_pose.py')],check=False)
            elif choice=='12':subprocess.run(['/usr/bin/python3',str(ROOT/'tools/working_pose.py'),'--test'],check=False)
            elif choice=='7':print(json.dumps(readiness(),ensure_ascii=False,indent=2))
            else:print('请输入菜单中的数字。')
        except (ValueError,OSError) as exc:print('未执行：'+str(exc))

if __name__=='__main__':
    try:main()
    except (EOFError,KeyboardInterrupt):print('\n已退出测试菜单。')

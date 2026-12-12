"""One supervised entry for the complete visual feedback test, simulation and calibration."""
import argparse
from dataclasses import asdict
from datetime import datetime
import hashlib
import json
from pathlib import Path
import sys
import time
import numpy as np
from servo.core import Coordinator,Observation,Phase
from servo.arm import NativeArm
from servo.perception import RGBD,DATA
from servo.calibrate import calibrate

ROOT=Path(__file__).resolve().parents[1]


def preflight(scene):
    hand=DATA/'servo/hand_current.json';jac=DATA/'servo/jacobian_current.json'
    report=dict(scene=scene,hand_reference=hand.is_file(),visual_mapping=jac.is_file(),lamp_model=False,
                native_servo=(ROOT/'build/right_arm_servo').is_file(),missing=[],motion_enabled=False)
    for present,name in ((report['hand_reference'],'实际指端参考'),(report['visual_mapping'],'局部视觉—关节标定'),(report['native_servo'],'原生视觉执行器')):
        if not present:report['missing'].append(name)
    from working_pose import load_approved
    try:load_approved();report['working_pose_plan']=True
    except (ValueError,OSError,KeyError):report['working_pose_plan']=False;report['missing'].append('核定的工作高度姿态路径')
    lamp=None;mapping=None
    if hand.exists() and jac.exists():
        try:
            mapping=json.loads(jac.read_text())
            values=np.asarray(mapping['jacobian_m_per_rad'],float);center=np.asarray(mapping['joint_center_rad'],float)
            radius=float(mapping['local_joint_radius_rad'])
            singular=np.linalg.svd(values,compute_uv=False) if values.shape==(3,3) and np.isfinite(values).all() else np.zeros(3)
            if center.shape!=(3,) or not np.isfinite(center).all() or not .005<=radius<=.08 or singular[-1]<.01 or singular[0]/max(singular[-1],1e-12)>30 or mapping['joint_order']!=[22,23,25]:
                report['missing'].append('有效且未退化的局部视觉标定')
        except (ValueError,KeyError):report['missing'].append('有效的视觉标定文件');mapping=None
        if mapping is not None and mapping['hand_sha256']!=hashlib.sha256(hand.read_bytes()).hexdigest():report['missing'].append('指端参考更改后需重新标定')
    try:
        from lamp_cli import api
        status=api('/api/status');token=status.get('references',{}).get(scene)
        if not status.get('ready'):report['missing'].append('实时RGB-D相机')
        path=DATA/'lamp'/str(token)/'current_model.json'
        if token and path.exists():
            lamp=json.loads(path.read_text());report['lamp_model']=lamp.get('scene')==scene and lamp.get('reference_id')==token
    except (OSError,ValueError,KeyError):report['missing'].append('相机服务或面板参考')
    if not report['lamp_model']:report['missing'].append('当前场地真实灭灯/亮灯样本与模型')
    return report,mapping,lamp


class SimulatedArm:
    def __init__(self):self.tip=np.array([.005,0,.48]);self.J=np.eye(3)*.3;self.done=False;self.trace=[]
    def check_ready(self):pass
    def ready_for_vision(self):return True
    def idle(self):return True
    def step(self,dq,sequence,stamp,press=False):self.tip+=self.J@dq;self.trace.append(dict(dq=np.asarray(dq).tolist(),press=press))
    def hold(self):pass
    def mark_hover(self):pass
    def enable_contact_guard(self):pass
    def retract_and_release(self):self.done=True
    def released(self):return self.done
    def emergency_release(self):self.done=True


def simulate(scenario):
    arm=SimulatedArm();events=[];flow=Coordinator(arm,arm.J,emit=lambda e:events.append(asdict(e)))
    for frame in range(1,500):
        now=frame*.1;lamp='on' if scenario=='already-on' or (scenario=='success' and arm.tip[2]>=.5005) else 'off'
        observation=Observation(frame,now-.01,arm.tip.copy(),np.array([0,0,.5]),np.array([0,0,-1]),lamp,True,True)
        if scenario=='tracking-loss' and flow.phase==Phase.ALIGN:observation.hand_visible=False
        flow.tick(observation,now)
        if flow.phase in (Phase.DONE,Phase.FAILED):break
    return dict(simulated=True,robot_commands_sent=False,scenario=scenario,phase=flow.phase.value,result=flow.result,
                reason=flow.reason,press_distance_m=flow.press_m,events=events,steps=arm.trace)


def run(scene):
    report,mapping,lamp=preflight(scene)
    print(json.dumps(report,ensure_ascii=False,indent=2),flush=True)
    if report['missing']:raise ValueError('前置条件未齐，不启动机器人：'+'、'.join(report['missing']))
    sensor=RGBD(scene,DATA/'servo/hand_current.json',lamp)
    # Confirm the actual target before creating any arm session. The resting hand may be outside view here.
    initially_on=0
    for _ in range(3):
        first=sensor.observe()
        if not first.button_visible:raise ValueError('未看到已登记面板，不启动抬手')
        if first.lamp=='on':initially_on+=1
        elif first.lamp!='off':raise ValueError('初始灯状态不确定，不启动抬手')
        else:
            if first.button is None or first.outward_normal is None:raise ValueError('按钮深度/平面不可用，不启动抬手')
            if not .15<float(first.button[2])<.8:raise ValueError('按钮不在本实验的近距离观察范围，先调整站位，不启动抬手')
    if initially_on==3:
        print(json.dumps(dict(result='already_on',robot_commands_sent=False),ensure_ascii=False));return
    if initially_on:raise ValueError('初始灯状态变化不稳定，不启动抬手')
    folder=DATA/'auto_runs'/datetime.now().strftime('%Y%m%d_%H%M%S_%f');folder.mkdir(parents=True)
    trace=(folder/'events.jsonl').open('w')
    def emit(event):
        record=asdict(event);record['monotonic']=time.monotonic();trace.write(json.dumps(record,ensure_ascii=False)+'\n');trace.flush()
        if event.kind!='joint_step':print(event.phase+' '+event.kind+' '+json.dumps(event.detail,ensure_ascii=False),flush=True)
    print('自动视觉测试：仅在现场确认周围空间、站位和指端参考后启动。原生控制器仍要求人工输入RUN。',flush=True)
    arm=NativeArm(ROOT/'build/right_arm_servo')
    arm.calibration_center=np.asarray(mapping['joint_center_rad']);arm.calibration_radius=mapping['local_joint_radius_rad']
    flow=Coordinator(arm,mapping['jacobian_m_per_rad'],emit=emit)
    try:
        while flow.phase not in (Phase.DONE,Phase.FAILED):
            observation=None
            if flow.phase not in (Phase.PRECHECK,Phase.RAISE,Phase.RETRACT):
                try:observation=sensor.observe()
                except (ValueError,OSError) as exc:print('感知失败：'+str(exc),flush=True)
            flow.tick(observation,time.monotonic());time.sleep(.05)
        result=dict(phase=flow.phase.value,result=flow.result,reason=flow.reason,press_distance_m=flow.press_m,field_validated=False)
        (folder/'result.json').write_text(json.dumps(result,ensure_ascii=False,indent=2))
        print(json.dumps(result,ensure_ascii=False,indent=2));print('日志：'+str(folder))
    finally:
        trace.close();arm.close()


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--scene',choices=['lab','competition'],default='lab')
    mode=parser.add_mutually_exclusive_group()
    mode.add_argument('--run',action='store_true');mode.add_argument('--calibrate',action='store_true')
    mode.add_argument('--simulate',choices=['success','no-light','already-on','tracking-loss'])
    args=parser.parse_args()
    if args.simulate:print(json.dumps(simulate(args.simulate),ensure_ascii=False,indent=2))
    elif args.calibrate:calibrate()
    elif args.run:run(args.scene)
    else:print(json.dumps(preflight(args.scene)[0],ensure_ascii=False,indent=2))

if __name__=='__main__':
    try:main()
    except KeyboardInterrupt:raise SystemExit('用户取消；已请求释放手臂。')
    except (ValueError,OSError,RuntimeError,KeyError) as exc:raise SystemExit(str(exc))

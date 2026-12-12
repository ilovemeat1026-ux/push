"""Measure a LOCAL visual Jacobian with small reversible steps; explicit operator RUN required."""
from datetime import datetime
import hashlib
import json
from pathlib import Path
import time
import numpy as np
from .arm import NativeArm
from .perception import RGBD,DATA

ROOT=Path(__file__).resolve().parents[2]


def wait_idle(arm,timeout=3):
    until=time.monotonic()+timeout
    while time.monotonic()<until:
        if arm.idle():return
        time.sleep(.05)
    raise RuntimeError('joint step did not complete in time')


def mean_sample(sensor,arm,count=3):
    points=[];joints=[];last=None
    for _ in range(count):
        seq,stamp,color,depth,camera=sensor.capture()
        points.append(sensor.hand_position(color,depth,camera));joints.append(arm.joint_state()['q_measured'])
        last=(seq,stamp)
    point=np.asarray(points).mean(axis=0)
    if np.max(np.linalg.norm(np.asarray(points)-point,axis=1))>.003:raise ValueError('finger observations are not stable enough for calibration')
    return point,np.asarray(joints).mean(axis=0),last


def calibrate():
    hand=DATA/'servo/hand_current.json'
    if not hand.exists():raise ValueError('请先在 http://100.101.36.77:8765/hand 保存实际指端参考')
    sensor=RGBD('lab',hand)
    print('只在实验室空旷处标定：每个轴小幅正向0.01rad并返回，不接触按钮。相机固定，指端必须可见。')
    arm=NativeArm(ROOT/'build/right_arm_servo',calibration=True)
    try:
        until=time.monotonic()+60
        while not arm.ready_for_vision():
            if time.monotonic()>until:raise RuntimeError('等待人工RUN/抬手超时')
            time.sleep(.1)
        base,center,_=mean_sample(sensor,arm)
        dpoints=[];djoints=[];evidence=[]
        for axis in range(3):
            before,q0,_=mean_sample(sensor,arm)
            seq,stamp,_,_,_=sensor.capture()
            step=np.zeros(3);step[axis]=.01
            arm.step(step,seq,stamp);wait_idle(arm)
            after,q1,_=mean_sample(sensor,arm)
            dpoints.append(after-before);djoints.append(q1-q0)
            seq,stamp,_,_,_=sensor.capture();arm.step(-step,seq,stamp);wait_idle(arm)
            returned,_,_=mean_sample(sensor,arm)
            if np.linalg.norm(returned-before)>.005:raise ValueError('指端返回重复性不足，未保存标定')
            evidence.append(dict(axis=axis,point_change_m=(after-before).tolist(),measured_joint_change_rad=(q1-q0).tolist(),return_error_m=float(np.linalg.norm(returned-before))))
            print('已完成第'+str(axis+1)+'轴小步及返回',flush=True)
        DQ=np.column_stack(djoints);DP=np.column_stack(dpoints)
        if np.linalg.cond(DQ)>20:raise ValueError('实测关节变化不足或耦合过大，无法标定')
        J=DP@np.linalg.inv(DQ);singular=np.linalg.svd(J,compute_uv=False)
        if singular[-1]<.01 or singular[0]/singular[-1]>30:raise ValueError('视觉映射退化或噪声过大，未启用自动控制')
        report=dict(schema_version=1,jacobian_m_per_rad=J.tolist(),joint_order=[22,23,25],joint_center_rad=center.tolist(),
                    local_joint_radius_rad=.08,hand_sha256=hashlib.sha256(hand.read_bytes()).hexdigest(),
                    camera=sensor.last_camera,evidence=evidence,field_validated=False,
                    created_at=datetime.now().astimezone().isoformat())
        folder=DATA/'servo';folder.mkdir(parents=True,exist_ok=True)
        name='jacobian_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'.json'
        (folder/name).write_text(json.dumps(report,ensure_ascii=False,indent=2))
        (folder/'jacobian_current.json').write_text(json.dumps(report,ensure_ascii=False,indent=2))
        print('已保存局部视觉映射：'+str(folder/name)+'；仍需现场验证，不代表按压成功。')
        arm.retract_and_release();until=time.monotonic()+20
        while not arm.released():
            if time.monotonic()>until:raise RuntimeError('回收超时')
            time.sleep(.1)
    finally:arm.close()

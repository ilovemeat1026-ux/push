"""Reviewable working-pose profiles. Unreviewed offline IK output never drives motors."""
import argparse
import json
from pathlib import Path
import os
import subprocess
import threading
import urllib.request
from datetime import datetime
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
DATA=Path.home()/'.local/state/guidebot/elevator'
APPROVED=DATA/'servo/working_pose_approved.json'
FLAGS=('model_verified_by_operator','tcp_verified_by_operator','collision_path_reviewed','physical_trial_approved')


def load_approved(path=APPROVED):
    path=Path(path)
    if not path.exists():raise ValueError('缺少已核定的工作高度姿态路径；离线示例不会自动启用')
    plan=json.loads(path.read_text())
    for flag in FLAGS:
        if plan.get(flag) is not True:raise ValueError('工作姿态待核定：'+flag)
    if plan.get('sdk_joint_order')!=[22,23,24,25,26]:raise ValueError('工作姿态关节顺序不匹配')
    start=np.asarray(plan['start_right_q_rad'],float);goal=np.asarray(plan['working_pose_q_rad'],float)
    if start.shape!=(5,) or goal.shape!=(5,) or not np.isfinite(start).all() or not np.isfinite(goal).all():raise ValueError('工作姿态数据无效')
    stages=plan.get('stages',[])
    if not 1<=len(stages)<=40:raise ValueError('分段路径数量无效')
    prior=start;total=0
    low=np.array([-2.35,-.6,-.4,.1,-.3]);high=np.array([.6,.4,.4,2.02,.3])
    for stage in stages:
        q=np.asarray(stage['right_q_rad'],float);duration=float(stage['duration_s']);settle=float(stage.get('settle_s',.3))
        if q.shape!=(5,) or not np.isfinite(q).all() or not np.isfinite(duration) or not 1<=duration<=8 or not 0<=settle<=2:raise ValueError('分段姿态/时间无效')
        if (q<low).any() or (q>high).any() or np.max(np.abs(q-prior))>.13 or np.max(np.abs(q-prior))/duration>.061:raise ValueError('分段角度/步长/速度超出范围')
        prior=q;total+=duration+settle
    if total>85 or np.max(np.abs(prior-goal))>1e-5:raise ValueError('工作路径总时长或末点无效')
    return plan


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--test',action='store_true');args=parser.parse_args()
    if not args.test:
        try:
            plan=load_approved();print(json.dumps(dict(working_pose_ready=True,stages=len(plan['stages']),motion_enabled=False),ensure_ascii=False))
        except (ValueError,OSError,KeyError) as exc:print(json.dumps(dict(working_pose_ready=False,reason=str(exc),motion_enabled=False),ensure_ascii=False))
        return
    load_approved()
    checker=ROOT/'tools/check_arm_conflicts.py'
    if subprocess.run(['/usr/bin/python3',str(checker)],check=False).returncode:raise ValueError('其他动作进程仍在运行')
    env=dict(os.environ);env['GUIDEBOT_WORK_POSE_PLAN']=str(APPROVED)
    print('按已核定模型路径分段试抬，原生控制器仍需输入RUN。观察时h记录、r收回、q取消。',flush=True)
    folder=DATA/'working_pose_tests'/datetime.now().strftime('%Y%m%d_%H%M%S_%f');folder.mkdir(parents=True)
    stop=threading.Event()
    def pictures():
        opener=urllib.request.build_opener(urllib.request.ProxyHandler({}));index=0
        while not stop.wait(1):
            try:
                with opener.open('http://100.101.36.77:8765/snapshot.jpg',timeout=1) as response:data=response.read(2_000_000)
                if data.startswith(b'\xff\xd8'):
                    index+=1;(folder/('frame_'+str(index)+'.jpg')).write_bytes(data)
            except OSError:pass
    observer=threading.Thread(target=pictures,daemon=True);observer.start()
    process=subprocess.Popen([str(ROOT/'build/right_arm_servo'),'--working-pose-test'],env=env,stdin=None,stdout=subprocess.PIPE,stderr=subprocess.STDOUT)
    try:
        with (folder/'console.log').open('wb') as log:
            while True:
                try:chunk=os.read(process.stdout.fileno(),4096)
                except KeyboardInterrupt:process.send_signal(2);continue
                if not chunk:break
                log.write(chunk);log.flush();os.write(1,chunk)
        code=process.wait()
    finally:
        stop.set();observer.join(timeout=2);process.stdout.close()
        if process.poll() is None:process.send_signal(2);process.wait()
    print('原生输出和机器人相机照片：'+str(folder))
    raise SystemExit(code)

if __name__=='__main__':
    try:main()
    except (ValueError,OSError,KeyError) as exc:raise SystemExit(str(exc))

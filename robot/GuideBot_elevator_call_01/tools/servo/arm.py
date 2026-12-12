"""Local native arm RPC. Native controller still requires the operator's RUN."""
import json
import os
from pathlib import Path
import socket
import subprocess
import time
import uuid

class NativeArm:
    def __init__(self,binary,calibration=False,log=None):
        from working_pose import load_approved,APPROVED
        load_approved()
        checker=Path(binary).resolve().parents[1]/'tools/check_arm_conflicts.py'
        if subprocess.run(['/usr/bin/python3',str(checker)],check=False).returncode:
            raise RuntimeError('another arm/tour process is active; no motion session created')
        self.endpoint='/tmp/guidebot_elevator_servo_'+str(os.getuid())+'.sock'
        self.client_path='/tmp/guidebot_servo_client_'+str(os.getpid())+'_'+uuid.uuid4().hex[:8]+'.sock'
        self.socket=socket.socket(socket.AF_UNIX,socket.SOCK_DGRAM)
        self.socket.bind(self.client_path);os.chmod(self.client_path,0o600);self.socket.settimeout(.5)
        self.session=None;self.raised_at=time.monotonic();self.request_id=0;self.calibration_center=None;self.calibration_radius=.08
        env=dict(os.environ);env['GUIDEBOT_WORK_POSE_PLAN']=str(APPROVED)
        try:self.process=subprocess.Popen([str(binary),'--servo-calibration' if calibration else '--servo-session'],stdin=None,stdout=None if log is None else log,stderr=subprocess.STDOUT,env=env)
        except OSError:
            self.socket.close();os.unlink(self.client_path);raise

    def rpc(self,method,**data):
        self.request_id+=1;data.update(method=method,request_id=self.request_id)
        if self.session:data['session']=self.session
        self.socket.sendto(json.dumps(data).encode(),self.endpoint)
        until=time.monotonic()+.5
        while True:
            remaining=until-time.monotonic()
            if remaining<=0:raise TimeoutError('native servo reply timeout')
            self.socket.settimeout(remaining)
            answer=json.loads(self.socket.recv(8192))
            if answer.get('request_id')==self.request_id:break
        if not answer.get('ok'):raise RuntimeError(answer.get('error','native servo rejected command'))
        if 'session' in answer:self.session=answer['session']
        return answer
    def check_ready(self):
        if self.process.poll() is not None:raise RuntimeError('native arm process ended before visual servo')
    def ready_for_vision(self):
        self.check_ready()
        try:self.rpc('hello');return True
        except (OSError,RuntimeError):return False
    def idle(self):return bool(self.rpc('state')['idle'])
    def joint_state(self):return self.rpc('state')
    def step(self,dq,sequence,stamp,press=False):
        if self.calibration_center is not None:
            import numpy as np
            state=self.joint_state()
            if np.max(np.abs(np.asarray(state['q_measured'])-self.calibration_center))>self.calibration_radius:
                raise RuntimeError('arm moved outside calibrated local pose region')
        return self.rpc('step',dq=[float(v) for v in dq],frame=int(sequence),observed_monotonic=float(stamp))
    def hold(self):
        if self.session:self.rpc('hold')
    def mark_hover(self):self.rpc('mark_hover')
    def enable_contact_guard(self):self.rpc('contact_guard')
    def retract_and_release(self):
        if self.session:self.rpc('retract')
        elif self.process.poll() is None:self.process.send_signal(2)
    def released(self):
        code=self.process.poll()
        if code is not None and code!=0:raise RuntimeError('native arm exited with a guard failure')
        return code is not None
    def emergency_release(self):
        if self.process.poll() is None:self.process.send_signal(2)
    def close(self):
        self.emergency_release()
        try:self.process.wait(timeout=6)
        except subprocess.TimeoutExpired:raise RuntimeError('native controller did not finish release; operator must inspect')
        finally:
            self.socket.close()
            try:os.unlink(self.client_path)
            except FileNotFoundError:pass

from pathlib import Path
import json,hashlib,os,struct,threading,time,urllib.request
import numpy as np
from image_content_guard import ImageContentGuard
BASE='http://100.101.36.77:8765'

def measured_frame_age(before,after,sequence,elapsed):
    # Bracket the hand request with two capture statuses. Do not infer capture time from average FPS.
    age=float(before.get('age_s',10.));end_age=float(after.get('age_s',10.))
    if not np.isfinite(age) or not np.isfinite(end_age) or not np.isfinite(elapsed) or min(age,end_age,elapsed)<0:
        raise ValueError('无法核验指端图像时效')
    if int(sequence)<int(before['sequence']) or int(sequence)>int(after['sequence']):
        raise ValueError('指端帧未更新')
    upper_age=age+elapsed
    if upper_age>.25 or end_age>.25:raise ValueError('指端实际图像超过0.25秒有效期')
    return upper_age

def check_current_target(wall):
    # A new standing location is allowed. Judge current observations, not displacement from startup.
    if not wall.get('detected') or not wall.get('reference_saved'):
        raise ValueError('保存的贴纸暂未识别，恢复后自动继续')
    if not wall.get('stable'):
        raise ValueError('当前贴纸观测尚未停稳，稳定后自动继续')
    z=wall.get('depth_m')
    if z is None or not np.isfinite(z) or z<=0:
        raise ValueError('当前贴纸深度无效，恢复后自动继续')

class Observer:
    def __init__(self,write_fd,folder,reference_paths):
        self.fd=write_fd;self.folder=folder;self.stop=threading.Event();self.lock=threading.Lock();self.state=None;self.rows=[];self.phase_since=time.monotonic();self.last_phase=None
        self.hashes={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in reference_paths}
        self.camera=json.loads(reference_paths[0].read_text())['camera'];self.opener=urllib.request.build_opener(urllib.request.ProxyHandler({}));self.latest=None;self.thread=None;self.arm_ready=False;self.normal=np.array([0.,0.,-1.]);self.anchor=None;self.image_guard=ImageContentGuard();self.image_probe_at=-1;self.presence=None;self.last_cal_phase=None
    def get(self,path):
        with self.opener.open(BASE+path,timeout=.3) as f:return json.load(f)
    def startup_check(self):
        # The arm is retracted here: a live fingertip is NOT a startup requirement.
        started=time.monotonic();status=self.get('/api/status');wall=self.get('/api/wall/status')
        if time.monotonic()-started>.25 or not status.get('ready') or status.get('age_s',10)>.25:
            raise ValueError('相机更新超时')
        if not wall.get('detected') or not wall.get('reference_saved'):
            raise ValueError('保存的墙面目标丢失')
        z=wall.get('depth_m')
        if z is None or not np.isfinite(z) or z<=0:
            raise ValueError('墙面目标深度无效')
        if abs(int(status['sequence'])-int(wall['sequence']))>3:
            raise ValueError('墙面目标帧未更新')
        for name,sha in self.hashes.items():
            if hashlib.sha256(Path(name).read_bytes()).hexdigest()!=sha:
                raise ValueError('参考文件改变，请重新启动标定')
        return wall['sequence']
    def observe(self):
        now=time.monotonic()
        if now-self.image_probe_at>=.25:
            self.image_probe_at=now
            status=self.get('/api/status')
            with self.opener.open(BASE+'/snapshot.jpg',timeout=.3) as response:raw=response.read(2_000_000)
            self.image_guard.check(raw,status['sequence'],time.monotonic())
        wall=self.get('/api/wall/status')
        started=time.monotonic();before=self.get('/api/status');hand=self.get('/api/hand-track');status=self.get('/api/status')
        if not before.get('ready') or not status.get('ready'):raise ValueError('相机更新超时')
        frame_age=measured_frame_age(before,status,hand['sequence'],time.monotonic()-started)
        if abs(int(hand['sequence'])-int(wall['sequence']))<=2:
            self.presence=dict(time=time.monotonic(),sequence=hand['sequence'],hand_matched=bool(hand.get('matched')),wall_stable=bool(wall.get('stable') and wall.get('detected') and wall.get('reference_saved')))
        if not hand.get('matched') or not wall.get('detected') or not wall.get('reference_saved'):raise ValueError('指端或保存的目标丢失')
        if abs(int(hand['sequence'])-int(wall['sequence']))>2 or abs(int(status['sequence'])-int(hand['sequence']))>3:raise ValueError('指端和目标帧不同步')
        if not hand.get('position_3d_valid'):raise ValueError('指端深度无效：'+hand.get('depth_reason','缺少当前测量'))
        if wall.get('depth_m') is None:raise ValueError('墙面目标深度无效')
        for name,sha in self.hashes.items():
            if hashlib.sha256(Path(name).read_bytes()).hexdigest()!=sha:raise ValueError('参考文件改变，请重新启动标定')
        finger=np.array(hand['position_camera_m'],float);u,v=wall['target']['center'];z=float(wall['depth_m']);c=self.camera
        target=np.array([(u-c['cx'])/c['fx']*z,(v-c['cy'])/c['fy']*z,z])
        if not np.isfinite(finger).all() or not np.isfinite(target).all() or not .12<finger[2]<1.:raise ValueError('三维测量无效')
        if float((finger-target)@self.normal)<.025:raise ValueError('已进入墙前2.5厘米保护区')
        with self.lock:phase=self.state['phase'] if self.state else ''
        if (phase.startswith('cal_') or (len(phase)>2 and phase[0].isdigit() and phase[1]==':')) and float((finger-target)@self.normal)<.10:
            raise ValueError('标定时需要至少10厘米墙面法向间隙')
        check_current_target(wall)
        return dict(sequence=hand['sequence'],wall_sequence=wall['sequence'],frame_age_s=frame_age,contact_patch_score=hand.get('contact_patch_score',0.),depth_support_count=hand.get('depth_support_count',0),depth_span_m=hand.get('depth_span_m',float('inf')),finger_xyz_m=finger.tolist(),target_xyz_m=target.tolist(),relative_xyz_m=(finger-target).tolist(),normal_camera=self.normal.tolist())
    def run(self):
        last_seq=None;last_fresh=0.;last_good=0.;error='等待观测';last_display=0.;last_reason=None;last_detail_print=0.
        with (self.folder/'observations.jsonl').open('a') as log,(self.folder/'vision_checks.jsonl').open('a') as checks:
            while not self.stop.is_set():
                now=time.monotonic();valid=False
                try:
                    row=self.observe()
                    if row['sequence']!=last_seq:last_fresh=time.monotonic();last_seq=row['sequence']
                    if time.monotonic()-last_fresh>.3:raise ValueError('相机帧未更新')
                    if self.arm_ready:
                        with self.lock:sample=self.state
                        if sample is None or not 0<=time.monotonic()-sample.get('sampled_monotonic',0)<.3:
                            raise ValueError('关节采样未更新，暂停闭环许可')
                    last_good=time.monotonic();valid=True;error=''
                    with self.lock:state=self.state
                    if state and 0<=time.monotonic()-state.get('sampled_monotonic',state['received'])<.22 and now-self.phase_since>.65:
                        row.update(phase=state['phase'],q=state['measured'],command=state['command'],observed_monotonic=time.monotonic())
                        with self.lock:
                            if not self.rows or self.rows[-1]['sequence']!=row['sequence']:self.rows.append(row);log.write(json.dumps(row)+'\n');log.flush()
                except Exception as exc:error=str(exc)
                # Brief depth holes may not create a sample. New motion is gated by native heartbeat.
                # Retain at most 0.20s of confirmed valid data; prolonged loss stops the native trial.
                good=valid or (last_good>0 and time.monotonic()-last_good<=.20)
                try:os.write(self.fd,struct.pack('=dQ',time.monotonic(),int(good)))
                except BlockingIOError:pass
                except OSError:break
                self.latest={'valid':valid,'reason':error,'time':time.monotonic()}
                checks.write(json.dumps(dict(self.latest,permit=good,phase=self.state['phase'] if self.state else 'replay'),ensure_ascii=False)+'\n');checks.flush()
                if state_ready(self.state) and error and error!=last_reason and time.monotonic()-last_detail_print>.5:
                    print('[VISION_WAIT] '+error,flush=True);last_detail_print=time.monotonic()
                last_reason=error
                if time.monotonic()-last_display>3 and state_ready(self.state):
                    print('[VISION] '+('指端/目标/深度与间隙检查通过' if good else error),flush=True);last_display=time.monotonic()
                self.stop.wait(.02)
    def update(self,state):
        state=dict(state)
        # A visual wait freezes the calibration position. It does not start a new physical phase.
        incoming=state['phase']
        if len(incoming)>2 and incoming[0].isdigit() and incoming[1]==':':self.last_cal_phase=incoming
        if incoming=='cal_waiting_visual' and self.last_cal_phase:
            state['native_phase']=incoming;state['phase']=self.last_cal_phase
        state['received']=time.monotonic()
        with self.lock:
            if state['phase']!=self.last_phase:self.last_phase=state['phase'];self.phase_since=state['received']
            self.state=state



class TelemetryReader(threading.Thread):
    """Parse the independent native pipe. Raw joint data stays in the session log."""
    def __init__(self,fd,observer,path):
        super().__init__(daemon=True);self.fd=fd;self.observer=observer;self.path=path
    def run(self):
        try:
            with os.fdopen(self.fd,'rb') as stream,self.path.open('wb') as log:
                for line in stream:
                    try:
                        state=json.loads(line)
                        if not (str(state.get('phase','')).startswith('cal_') or (len(str(state.get('phase','')))>2 and str(state['phase'])[0].isdigit() and str(state['phase'])[1]==':') or state.get('phase') in ('servo_ready','servo_moving','servo_idle','servo_done','servo_retracting','servo_paused','servo_waiting_visual')):continue
                        q=np.asarray(state['measured'],float);command=np.asarray(state['command'],float)
                        stamp=float(state['sampled_monotonic'])
                        if q.shape!=(10,) or command.shape!=(10,) or not np.isfinite(q).all() or not np.isfinite(command).all() or not 0<=time.monotonic()-stamp<.3:continue
                        self.observer.update(state);log.write(line);log.flush()
                    except (ValueError,KeyError,TypeError):continue
        except OSError:
            # No fresh native sample => observer revokes the calibration heartbeat.
            pass

def state_ready(state):return state is not None

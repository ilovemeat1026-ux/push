"""Operator-started, isolated calibration recorder using the accepted 04 vision service."""
from pathlib import Path
import argparse,hashlib,json,os,signal,struct,subprocess,sys,threading,time,urllib.request
from datetime import datetime
import numpy as np
from visual_calibration_data import summarize
ROOT=Path(__file__).resolve().parents[1]
DATA=Path.home()/'.local/state/guidebot/visual_calibration_vision05'
VISION=Path.home()/'.local/state/guidebot/hand_tracking_05'
BASE='http://100.101.36.77:8765'

class Observer:
    def __init__(self,write_fd,folder,reference_paths):
        self.fd=write_fd;self.folder=folder;self.stop=threading.Event();self.lock=threading.Lock();self.state=None;self.rows=[];self.phase_since=time.monotonic();self.last_phase=None
        self.hashes={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in reference_paths}
        self.camera=json.loads(reference_paths[0].read_text())['camera'];self.opener=urllib.request.build_opener(urllib.request.ProxyHandler({}));self.latest=None;self.thread=None;self.arm_ready=False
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
        started=time.monotonic();status=self.get('/api/status');hand=self.get('/api/hand-track');wall=self.get('/api/wall/status')
        if time.monotonic()-started>.25 or not status.get('ready') or status.get('age_s',10)>.25:raise ValueError('相机更新超时')
        if not hand.get('matched') or not wall.get('detected') or not wall.get('reference_saved'):raise ValueError('指端或保存的目标丢失')
        if abs(int(hand['sequence'])-int(wall['sequence']))>2 or abs(int(status['sequence'])-int(hand['sequence']))>3:raise ValueError('指端和目标帧不同步')
        if not hand.get('position_3d_valid'):raise ValueError('指端深度无效：'+hand.get('depth_reason','无详细信息'))
        if wall.get('depth_m') is None:raise ValueError('墙面目标深度无效')
        for name,sha in self.hashes.items():
            if hashlib.sha256(Path(name).read_bytes()).hexdigest()!=sha:raise ValueError('参考文件改变，请重新启动标定')
        finger=np.array(hand['position_camera_m'],float);u,v=wall['target']['center'];z=float(wall['depth_m']);c=self.camera
        target=np.array([(u-c['cx'])/c['fx']*z,(v-c['cy'])/c['fy']*z,z])
        if not np.isfinite(finger).all() or not np.isfinite(target).all() or not .12<finger[2]<1.:raise ValueError('三维测量无效')
        if target[2]-finger[2]<.10:raise ValueError('手与目标墙面的深度间隙不足10厘米，禁止小步测试')
        return dict(sequence=hand['sequence'],wall_sequence=wall['sequence'],finger_xyz_m=finger.tolist(),target_xyz_m=target.tolist(),relative_xyz_m=(finger-target).tolist())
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
                            raise ValueError('关节采样未更新，暂停标定许可')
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
                self.stop.wait(.08)
    def update(self,state):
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
                        if state.get('phase') not in ('ready','complete') and ':' not in state.get('phase',''):continue
                        q=np.asarray(state['measured'],float);command=np.asarray(state['command'],float)
                        stamp=float(state['sampled_monotonic'])
                        if q.shape!=(10,) or command.shape!=(10,) or not np.isfinite(q).all() or not np.isfinite(command).all() or not 0<=time.monotonic()-stamp<.3:continue
                        self.observer.update(state);log.write(line);log.flush()
                    except (ValueError,KeyError,TypeError):continue
        except OSError:
            # No fresh native sample => observer revokes the calibration heartbeat.
            pass

def state_ready(state):return state is not None

def main():
    parser=argparse.ArgumentParser();parser.add_argument('--check',action='store_true');args=parser.parse_args()
    refs=[VISION/'servo/hand_current.json',VISION/'wall_target/current.json'];preset=Path.home()/'.local/state/guidebot/arm_preset_01/presets/current.json'
    for path in refs+[preset]:
        if not path.is_file():raise ValueError('缺少文件：'+str(path))
    # Check the active camera really is the preserved 04 service.
    services=subprocess.check_output(['pgrep','-af','[p]anel_web.py'],text=True)
    if '/home/lxy/GuideBot_hand_tracking_05/tools/panel_web.py' not in services:raise ValueError('当前不是05相机服务，请先恢复05预览')
    # Validate saved enrollment using 04's tracker, not a live image of the retracted arm.
    import importlib.util
    import cv2
    cv2.setNumThreads(1)
    module_path=Path('/home/lxy/GuideBot_hand_tracking_05/tools/hand_tracking.py')
    spec=importlib.util.spec_from_file_location('accepted_hand_tracking_05',module_path)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    hand=json.loads(refs[0].read_text());capture=Path(hand['capture']);raw=(capture/'color.png').read_bytes()
    if hashlib.sha256(raw).hexdigest()!=hand['image_sha256']:raise ValueError('保存的指端参考图校验失败')
    image=cv2.imread(str(capture/'color.png'));depth=cv2.imread(str(capture/'depth_aligned_u16.png'),-1)
    if image is None or depth is None:raise ValueError('保存的指端参考图像/深度不可用')
    tracker=module.HandTracker(image,hand,depth)
    if not tracker.locate(image,depth,hand['camera'])['matched']:raise ValueError('保存的指端参考未通过05跟踪自检')
    folder=DATA/'sessions'/datetime.now().strftime('%Y%m%d_%H%M%S_%f');folder.mkdir(parents=True)
    read_fd,write_fd=os.pipe();os.set_blocking(write_fd,False);obs=Observer(write_fd,folder,refs)
    try:
        checks=[]
        for _ in range(8):
            try:obs.startup_check();checks.append(True)
            except Exception as exc:checks.append(False);last_error=str(exc)
            time.sleep(.1)
        if sum(checks)<3:raise ValueError('视觉预检未通过：'+locals().get('last_error','有效观测太少'))
        print('启动预检通过：相机、墙面目标、保存的指端参考有效；实时指端将在抬手后检查。日志：'+str(folder),flush=True)
        binary=ROOT/'build/right_arm_visual_calibration_vision05'
        if not binary.is_file():raise ValueError('请先编译build_visual_calibration.sh')
        if subprocess.run([str(binary),'--check-scheduler']).returncode:
            raise ValueError('调度权限未通过，未创建动作会话；请按上方提示授权，再先做无动作--timing-probe')
        if args.check:return 0
        if not sys.stdin.isatty():raise ValueError('必须在现场交互终端运行')
        if subprocess.run(['/usr/bin/python3',str(ROOT/'tools/check_arm_conflicts.py')]).returncode:raise ValueError('请先在现有回放终端输入r，等已释放后再运行；不能并行接管')
        binary=ROOT/'build/right_arm_visual_calibration_vision05'
        if not binary.is_file():raise ValueError('请先编译build_visual_calibration.sh')
        telemetry_read,telemetry_write=os.pipe()
        env=dict(os.environ);env['GUIDEBOT_CAL_VISION_FD']=str(read_fd);env['GUIDEBOT_CAL_TELEMETRY_FD']=str(telemetry_write)
        try:
            process=subprocess.Popen([str(binary),str(preset)],stdin=None,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,env=env,pass_fds=(read_fd,telemetry_write))
        except Exception:
            os.close(telemetry_read);os.close(telemetry_write);raise
        os.close(telemetry_write)
        reader=TelemetryReader(telemetry_read,obs,folder/'joint_states.jsonl');reader.start()
        os.close(read_fd);read_fd=-1
        obs.thread=threading.Thread(target=obs.run,daemon=True);obs.thread.start();pending=b'';complete=False
        try:
            with (folder/'console.log').open('wb') as log:
                while True:
                    try:chunk=os.read(process.stdout.fileno(),4096)
                    except KeyboardInterrupt:process.send_signal(signal.SIGINT);continue
                    if not chunk:break
                    log.write(chunk);log.flush();os.write(sys.stdout.fileno(),chunk);pending+=chunk
                    lines=pending.split(b'\n');pending=lines.pop()
                    for line in lines:
                        if line.startswith(b'[CAL_READY]'):obs.arm_ready=True
                        if line.startswith(b'[AXIS_REJECTED]'):
                            (folder/'rejected.json').write_text(json.dumps({'reason':line.decode(errors='replace'),'motion_enabled':False},ensure_ascii=False,indent=2))
                        if line.startswith(b'[CAL_COMPLETE]') and not complete:
                            complete=True
                            try:
                                with obs.lock:result=summarize(list(obs.rows))
                                result.update(reference_sha256=obs.hashes,preset_sha256=hashlib.sha256(preset.read_bytes()).hexdigest(),created_at=datetime.now().astimezone().isoformat())
                                (folder/'mapping.json').write_text(json.dumps(result,ensure_ascii=False,indent=2))
                                print('[MAPPING_SAVED] '+str(folder/'mapping.json')+'；尚未启用自动对准或按压。输入r收回。',flush=True)
                            except ValueError as exc:
                                (folder/'rejected.json').write_text(json.dumps({'reason':str(exc),'motion_enabled':False},ensure_ascii=False,indent=2));print('[MAPPING_REJECTED] '+str(exc)+'；记录已保留。输入r收回。',flush=True)
            code=process.wait()
            if not complete:print('本次标定未完成，未生成可用映射。',flush=True)
            return code
        finally:
            if process.poll() is None:process.send_signal(signal.SIGINT);process.wait(timeout=8)
            reader.join(timeout=2)
            obs.stop.set()
            if obs.thread:obs.thread.join(timeout=2)
    finally:
        if read_fd>=0:os.close(read_fd)
        os.close(write_fd)
        print('日志目录：'+str(folder),flush=True)

if __name__=='__main__':
    try:sys.exit(main())
    except (ValueError,RuntimeError,OSError) as exc:print('未开始/已停止：'+str(exc),file=sys.stderr);sys.exit(1)

"""RGB-D annotation service. Camera and visual diagnostics only."""
import argparse
import base64
from datetime import datetime
import hashlib
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import signal
import struct
import subprocess
import threading
import time
import uuid
import cv2
import numpy as np
from visual_reference import depth_at, reference_features, match_panel

ROOT = Path('/home/lxy/GuideBot_hand_tracking_05')
REASONS = {
 'panel_has_too_few_natural_features': '面板特征太少，请把文字、边缘也框进去，或改善反光和距离。',
 'invalid_panel_region': '面板框太小或超出画面，最小边需要40像素。',
 'button_outside_panel': '按钮中心必须在面板框内。',
 'reference_button_depth_missing': '按钮附近深度无效，请调整角度或距离后重新采集。',
 'insufficient_feature_matches': '匹配特征不足', 'current_features_missing': '画面缺少可匹配特征',
 'panel_match_inconsistent': '匹配不一致', 'panel_homography_unavailable': '无法确定面板位置',
 'invalid_panel_projection': '面板投影无效', 'implausible_panel_geometry': '面板形状不合理',
 'panel_not_fully_visible': '面板未完整进入画面',
 'button_region_depth_unavailable': '按钮附近深度无效',
 'natural_panel_features_matched': '已匹配面板，请核对红圈是否落在上行按钮中心',
}


def jpeg(image):
    ok, data = cv2.imencode('.jpg', image, [cv2.IMWRITE_JPEG_QUALITY, 85])
    if not ok: raise ValueError('图像编码失败')
    return data.tobytes()


class PanelState:
    def __init__(self, data_root):
        self.root = Path(data_root)
        self.lock = threading.Condition()
        self.current = None
        self.seq = 0
        self.last_time = 0
        self.error = ''
        self.frozen = {}
        self.references = {}
        self.latest = {}
        self.started = time.monotonic()
        self.fps = 0.
        # Restore only references created within this service's own data directory.
        for path in sorted((self.root/'references').glob('*.json')):
            try:
                ref = json.loads(path.read_text())
                folder = (self.root/'captures'/ref['id']).resolve()
                if Path(ref['capture']).resolve() != folder: continue
                color_path = folder/'color.png'
                if hashlib.sha256(color_path.read_bytes()).hexdigest() != ref['image_sha256']: continue
                color = cv2.imread(str(color_path))
                reference_features(color, ref['panel'], ref['button'])
                self.references[ref['id']] = (ref, color)
                self.latest[ref['scene']] = ref['id']
            except (ValueError, KeyError, OSError):
                continue

    def update(self, color, depth, camera):
        with self.lock:
            self.seq += 1
            self.current = (color.copy(), depth.copy(), dict(camera), self.seq)
            self.last_time = time.monotonic()
            self.lock.notify_all()

    def frame(self):
        with self.lock:
            if self.current is None or time.monotonic()-self.last_time > 3:
                raise ValueError(self.error or '相机尚未就绪或画面已过期，请稍后重试。')
            color, depth, camera, seq = self.current
            return color.copy(), depth.copy(), dict(camera), seq

    def freeze(self, scene):
        if scene not in ('lab', 'competition'): raise ValueError('请选择实验室或比赛现场')
        color, depth, camera, seq = self.frame()
        token = datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'_'+uuid.uuid4().hex[:8]
        folder = self.root/'captures'/token
        folder.mkdir(parents=True)
        camera.update(scene=scene, robot_control=False, frame_sequence=seq,
                      captured_at=datetime.now().astimezone().isoformat())
        if not cv2.imwrite(str(folder/'color.png'), color) or not cv2.imwrite(str(folder/'depth_aligned_u16.png'), depth):
            raise ValueError('采集文件写入失败')
        (folder/'camera.json').write_text(json.dumps(camera, ensure_ascii=False, indent=2))
        with self.lock:
            self.frozen[token] = (folder, camera, color, depth)
            # Bound retained images; files remain saved on disk.
            while len(self.frozen)>20: self.frozen.pop(next(iter(self.frozen)))
        return dict(id=token, capture=str(folder), scene=scene, sequence=seq,
                    image='/frozen/'+token+'.jpg', width=color.shape[1], height=color.shape[0])

    def save(self, payload):
        with self.lock: frozen = self.frozen.get(payload.get('id'))
        if frozen is None: raise ValueError('冻结画面已失效，请重新冻结采集。')
        folder, camera, color, depth = frozen
        panel_raw = payload.get('panel', [])
        button_raw = payload.get('button', [])
        if len(panel_raw)!=4 or len(button_raw)!=2: raise ValueError('请先框选面板，再点击按钮中心。')
        values = np.asarray(list(panel_raw)+list(button_raw), dtype=float)
        if not np.isfinite(values).all(): raise ValueError('标注坐标无效')
        panel = [int(round(v)) for v in panel_raw]
        button = [float(v) for v in button_raw]
        points, _ = reference_features(color, panel, button)
        distance = depth_at(depth, button, camera['depth_units_m'])
        if distance is None: raise ValueError('reference_button_depth_missing')
        token = folder.name
        report = dict(schema_version=1, id=token, scene=camera['scene'], target='outside_up_button',
                      capture=str(folder), panel=panel, button=button, depth_m=distance,
                      image_sha256=hashlib.sha256((folder/'color.png').read_bytes()).hexdigest(),
                      feature_count=len(points), robot_control=False, press_motion_recorded=False)
        path = self.root/'references'/(token+'.json')
        path.parent.mkdir(parents=True, exist_ok=True)
        with path.open('x') as out: json.dump(report, out, ensure_ascii=False, indent=2)
        with self.lock:
            self.references[token] = (report, color)
            self.latest[camera['scene']] = token
        return dict(reference=str(path), id=token, depth_m=distance, feature_count=len(points), scene=camera['scene'])

    def save_hand(self,payload):
        if payload.get('confirmed') is not True:raise ValueError('需要确认实际接触点')
        with self.lock:frozen=self.frozen.get(payload.get('id'))
        if frozen is None:raise ValueError('冻结图已失效')
        folder,camera,color,depth=frozen
        point=np.asarray(payload.get('point',[]),float)
        if point.shape!=(2,) or not np.isfinite(point).all():raise ValueError('指端坐标无效')
        x,y=point;panel=[int(round(x-40)),int(round(y-40)),80,80]
        distance=depth_at(depth,point,camera['depth_units_m'],radius=3)
        if distance is None or not .12<distance<1.:raise ValueError('指端深度无效或不在近距离实验范围')
        report=dict(schema_version=1,capture=str(folder),panel=panel,button=point.tolist(),camera=camera,
                    image_sha256=hashlib.sha256((folder/'color.png').read_bytes()).hexdigest(),
                    depth_m=distance,actual_contact_point_confirmed_by_operator=True,hand_eye_calibrated=False)
        # Validate with the actual tracker BEFORE replacing any saved reference.
        from hand_tracking import HandTracker
        tracker=HandTracker(color,report,depth)
        validation=tracker.locate(color,depth,camera)
        if not validation['matched']:
            raise ValueError('指端参考不能通过跟踪自检：'+validation['reason'])
        report.update(hand_tracker_version=4,hand_feature_count=len(tracker.kp),
                      self_check_inliers=validation['inliers'])
        target=self.root.parent/'servo';target.mkdir(parents=True,exist_ok=True)
        stamp=datetime.now().strftime('%Y%m%d_%H%M%S_%f')
        path=target/('hand_'+stamp+'.json');path.write_text(json.dumps(report,ensure_ascii=False,indent=2))
        (target/'hand_current.json').write_text(json.dumps(report,ensure_ascii=False,indent=2))
        return dict(path=str(path),feature_count=len(tracker.kp),self_check=True,robot_control=False)

    def match(self, token, scene):
        with self.lock: item = self.references.get(token)
        if item is None: raise ValueError('请先保存参考图')
        ref, reference = item
        if scene != ref['scene']: raise ValueError('实验室参考与比赛现场参考不能混用')
        color, depth, camera, seq = self.frame()
        before = time.monotonic()
        report = match_panel(reference, ref['panel'], ref['button'], color, depth,
                             camera['depth_units_m'], ref['depth_m'])
        if report.get('matched'):
            cv2.polylines(color, [np.int32(report['panel_polygon'])], True, (30, 220, 30), 2)
            cv2.circle(color, tuple(np.int32(report['button_pixel'])), 9, (0, 0, 255), 2)
        report.update(sequence=seq, match_ms=round((time.monotonic()-before)*1000, 1),
                      message=REASONS.get(report['reason'], report['reason']),
                      image_b64=base64.b64encode(jpeg(color)).decode())
        return report


def stream_recovering(handler):
    # Display-only error image; it is never inserted into PanelState as a sensor frame.
    color=np.zeros((480,640,3),np.uint8)
    cv2.putText(color,'CAMERA RECOVERING - MOTION MUST HOLD',(15,220),cv2.FONT_HERSHEY_SIMPLEX,.65,(0,190,255),2)
    data=jpeg(color)
    handler.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: '+str(len(data)).encode()+b'\r\n\r\n'+data+b'\r\n')
    time.sleep(.25)


def read_exact(pipe, count):
    chunks = bytearray()
    while len(chunks)<count:
        part = pipe.read(count-len(chunks))
        if not part: raise RuntimeError('相机进程已停止')
        chunks.extend(part)
    return bytes(chunks)


def camera_loop(state, binary, stop, holder):
    from capture_health import CaptureHealth
    events=state.root.parent/'diagnostics/camera_events.jsonl'
    events.parent.mkdir(parents=True,exist_ok=True)
    failures=0
    def record(kind,**detail):
        with events.open('a') as out:
            out.write(json.dumps(dict(time=datetime.now().astimezone().isoformat(),event=kind,**detail),ensure_ascii=False)+'\n')
    while not stop.is_set():
        process=None;watch_stop=threading.Event();watcher=None;progress={'deadline':time.monotonic()+12.,'reason':''}
        try:
            process=subprocess.Popen([str(binary)],stdout=subprocess.PIPE)
            holder.append(process)
            record('capture_started',pid=process.pid)
            def watch():
                while not watch_stop.wait(.1):
                    if stop.is_set() or time.monotonic()>progress['deadline']:
                        if not stop.is_set():progress['reason']='camera_capture_stalled: no new RGB content'
                        if process.poll() is None:process.terminate()
                        return
            watcher=threading.Thread(target=watch,daemon=True);watcher.start()
            health=CaptureHealth();previous=time.monotonic();capture_started=previous;frames=0
            while not stop.is_set():
                size=struct.unpack('<I',read_exact(process.stdout,4))[0]
                if not 0<size<16384:raise RuntimeError('相机数据头无效')
                meta=json.loads(read_exact(process.stdout,size));w,h=meta['width'],meta['height']
                if (w,h)!=(640,480):raise RuntimeError('相机尺寸不符')
                raw=read_exact(process.stdout,w*h*3)
                depth=np.frombuffer(read_exact(process.stdout,w*h*2),dtype='<u2').reshape(h,w)
                now=time.monotonic()
                if not health.accept(raw,now):continue
                progress['deadline']=now+2.
                color=np.frombuffer(raw,np.uint8).reshape(h,w,3)
                state.update(color,depth,meta)
                with state.lock:state.error=''
                frames+=1
                if now-previous>=2:
                    state.fps=round(frames/(now-previous),1);previous=now;frames=0
                if now-capture_started>30:failures=0
        except Exception as exc:
            if not stop.is_set():
                reason=progress['reason'] or str(exc)
                with state.lock:
                    state.error='相机采集异常，正在自动恢复：'+reason
                    state.current=None;state.fps=0.;state.lock.notify_all()
                failures+=1;record('capture_failed',reason=reason,restart_attempt=failures)
                print('Camera recovery:',reason,flush=True)
        finally:
            watch_stop.set()
            if process:
                if process.poll() is None:process.terminate()
                try:process.wait(timeout=4)
                except subprocess.TimeoutExpired:process.kill();process.wait()
                process.stdout.close()
                if process in holder:holder.remove(process)
            if watcher:watcher.join(timeout=1)
        if not stop.is_set():stop.wait(min(10.,float(failures)))


def make_handler(state):
    class Handler(BaseHTTPRequestHandler):
        def reply(self, data, mime='application/json; charset=utf-8', code=200):
            if isinstance(data, dict): data=json.dumps(data,ensure_ascii=False).encode()
            self.send_response(code)
            self.send_header('Content-Type', mime)
            self.send_header('Content-Length', str(len(data)))
            self.send_header('Cache-Control', 'no-store')
            self.send_header('X-Content-Type-Options', 'nosniff')
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            try:
                if self.path=='/':
                    return self.reply((ROOT/'web/index.html').read_bytes(), 'text/html; charset=utf-8')
                if self.path=='/wall':return self.reply((ROOT/'web/wall.html').read_bytes(), 'text/html; charset=utf-8')
                if self.path=='/hand':return self.reply((ROOT/'web/hand.html').read_bytes(), 'text/html; charset=utf-8')
                if self.path=='/hand-track':return self.reply((ROOT/'web/hand_track.html').read_bytes(),'text/html; charset=utf-8')
                if self.path=='/api/hand-track':
                    from hand_tracking_service import current
                    result=current(state)
                    return self.reply({k:v for k,v in result.items() if k!='jpeg'})
                if self.path=='/hand-track/stream':
                    from hand_tracking_service import current
                    self.send_response(200);self.send_header('Content-Type','multipart/x-mixed-replace; boundary=frame');self.send_header('Cache-Control','no-store');self.end_headers()
                    previous=-1
                    while True:
                        with state.lock:state.lock.wait_for(lambda: state.current is None or state.seq!=previous,timeout=3)
                        try:result=current(state)
                        except ValueError:
                            stream_recovering(self);continue
                        if previous==result['sequence']:continue
                        previous=result['sequence'];data=result['jpeg']
                        self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: '+str(len(data)).encode()+b'\r\n\r\n'+data+b'\r\n')
                    return
                if self.path=='/api/status':
                    with state.lock:
                        age = time.monotonic()-state.last_time
                        report = dict(ready=state.current is not None and age<.5, age_s=round(age,2),
                                      fps=state.fps, sequence=state.seq, error=state.error,
                                      references=dict(state.latest), robot_control=False)
                    return self.reply(report)
                if self.path=='/snapshot.jpg': return self.reply(jpeg(state.frame()[0]), 'image/jpeg')
                if self.path.startswith('/frozen/') and self.path.endswith('.jpg'):
                    token=self.path[len('/frozen/'):-4]
                    with state.lock: frozen=state.frozen.get(token)
                    if frozen is None: return self.reply(dict(error='冻结图已失效'),code=404)
                    return self.reply(jpeg(frozen[2]),'image/jpeg')
                if self.path=='/api/wall/status':
                    from wall_target import current_tracking
                    result=current_tracking(state)
                    return self.reply({k:v for k,v in result.items() if k!='jpeg'})
                if self.path=='/wall/stream':
                    from wall_target import current_tracking
                    self.send_response(200)
                    self.send_header('Content-Type','multipart/x-mixed-replace; boundary=frame')
                    self.send_header('Cache-Control','no-store');self.end_headers()
                    previous=-1
                    while True:
                        with state.lock:state.lock.wait_for(lambda: state.current is None or state.seq!=previous,timeout=3)
                        try:result=current_tracking(state)
                        except ValueError:
                            stream_recovering(self);continue
                        if result['sequence']==previous:continue
                        previous=result['sequence'];data=result['jpeg']
                        self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: '+str(len(data)).encode()+b'\r\n\r\n'+data+b'\r\n')
                    return
                if self.path=='/stream':
                    self.send_response(200)
                    self.send_header('Content-Type','multipart/x-mixed-replace; boundary=frame')
                    self.send_header('Cache-Control','no-store'); self.end_headers()
                    seq=-1
                    while True:
                        with state.lock:
                            state.lock.wait_for(lambda: state.current is None or state.seq!=seq,timeout=3)
                        try:color,_,_,seq=state.frame()
                        except ValueError:
                            stream_recovering(self);continue
                        cv2.putText(color,time.strftime('%H:%M:%S'),(12,28),cv2.FONT_HERSHEY_SIMPLEX,.7,(0,255,0),2)
                        data=jpeg(color)
                        self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: '+str(len(data)).encode()+b'\r\n\r\n'+data+b'\r\n')
                    return
                return self.reply(dict(error='未找到页面'),code=404)
            except (BrokenPipeError,ConnectionResetError): pass
            except ValueError as exc:
                if self.path not in ('/stream','/wall/stream','/hand-track/stream'): self.reply(dict(error=str(exc)),code=503)

        def do_POST(self):
            try:
                # Accept only same-origin browser requests (also permits local diagnostic clients).
                origin=self.headers.get('Origin')
                if origin and origin!='http://'+self.headers.get('Host',''):
                    return self.reply(dict(error='请求来源不匹配'),code=403)
                size=int(self.headers.get('Content-Length','0'))
                if not 0<size<=8192: raise ValueError('请求大小无效')
                payload=json.loads(self.rfile.read(size))
                if not isinstance(payload,dict): raise ValueError('请求格式无效')
                if self.path=='/api/freeze': result=state.freeze(payload.get('scene','lab'))
                elif self.path=='/api/save': result=state.save(payload)
                elif self.path=='/api/hand': result=state.save_hand(payload)
                elif self.path=='/api/wall':
                    from wall_target import handle
                    result=handle(state,payload)
                elif self.path=='/api/match': result=state.match(payload.get('id'),payload.get('scene'))
                else: return self.reply(dict(error='未找到操作'),code=404)
                self.reply(result)
            except (ValueError,TypeError,KeyError,OverflowError,FileExistsError) as exc:
                message=REASONS.get(str(exc),str(exc))
                if isinstance(exc,FileExistsError): message='这张参考已经保存，请重新冻结画面建立新参考。'
                self.reply(dict(error=message),code=400)
            except OSError as exc:
                self.reply(dict(error='保存失败：'+str(exc)),code=500)

        def log_message(self,*args): pass
    return Handler


def main():
    cv2.setNumThreads(2)
    parser=argparse.ArgumentParser()
    parser.add_argument('--host',default='100.101.36.77')
    parser.add_argument('--port',type=int,default=8765)
    parser.add_argument('--data-root',type=Path,default=Path.home()/'.local/state/guidebot/elevator/panel_ui')
    args=parser.parse_args()
    state=PanelState(args.data_root)
    server=ThreadingHTTPServer((args.host,args.port),make_handler(state)); server.daemon_threads=True
    stop=threading.Event(); holder=[]
    def shutdown(*_):
        stop.set()
        for process in holder:
            if process.poll() is None: process.terminate()
        threading.Thread(target=server.shutdown,daemon=True).start()
    signal.signal(signal.SIGINT,shutdown); signal.signal(signal.SIGTERM,shutdown)
    worker=threading.Thread(target=camera_loop,args=(state,ROOT/'build/stream_rgbd',stop,holder),daemon=True)
    worker.start()
    def perception_loop():
        from wall_target import current_tracking
        from hand_tracking_service import current
        while not stop.is_set():
            try:
                current_tracking(state)
                current(state)
                state.perception_error=''
            except Exception as exc:
                state.perception_error=str(exc)
            stop.wait(.025)
    perception=threading.Thread(target=perception_loop,daemon=True)
    perception.start()
    print('Panel UI: http://{}:{}/'.format(args.host,args.port),flush=True)
    try: server.serve_forever(poll_interval=.2)
    finally:
        stop.set()
        for process in holder:
            if process.poll() is None: process.terminate()
        worker.join(timeout=6); server.server_close()

if __name__=='__main__': main()

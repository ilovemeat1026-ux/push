#!/usr/bin/env python3
"""Private-network RGB preview; no robot control and no recording."""
import argparse
import signal
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import cv2

PAGE = '''<!doctype html><html lang="zh"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>机器人相机</title><body style="background:#171717;color:#eee;font-family:sans-serif;text-align:center">
<h2>机器人相机 · 实时彩色画面</h2><p>仅预览，不控制机器人。画面停止更新时请检查连接。</p>
<img src="/stream" style="max-width:96%;width:960px"><p>640 × 480 · RGB</p></body></html>'''.encode()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--host', default='100.101.36.77')
    parser.add_argument('--port', type=int, default=8765)
    args = parser.parse_args()
    state = {'jpeg': None, 'seq': 0, 'time': 0., 'error': ''}
    condition = threading.Condition()
    stop = threading.Event()

    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            if self.path == '/':
                self.send_response(200)
                self.send_header('Content-Type', 'text/html; charset=utf-8')
                self.send_header('Cache-Control', 'no-store')
                self.end_headers()
                self.wfile.write(PAGE)
            elif self.path == '/snapshot.jpg':
                with condition:
                    frame = state['jpeg'] if time.monotonic()-state['time'] < 3 else None
                if frame is None:
                    self.send_error(503, 'No fresh camera frame')
                    return
                self.send_response(200)
                self.send_header('Content-Type', 'image/jpeg')
                self.send_header('Cache-Control', 'no-store')
                self.end_headers()
                self.wfile.write(frame)
            elif self.path == '/stream':
                self.send_response(200)
                self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
                self.send_header('Cache-Control', 'no-store')
                self.end_headers()
                seq = -1
                try:
                    while not stop.is_set():
                        with condition:
                            condition.wait_for(lambda: state['seq'] != seq or stop.is_set(), timeout=3)
                            if stop.is_set() or time.monotonic()-state['time'] > 3:
                                break
                            frame, seq = state['jpeg'], state['seq']
                        if frame:
                            self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: ' + str(len(frame)).encode()+b'\r\n\r\n'+frame+b'\r\n')
                except (BrokenPipeError, ConnectionResetError):
                    pass
            else:
                self.send_error(404)

        def log_message(self, *args):
            pass

    # Bind before opening the camera: an occupied port must not take a second stream.
    server = ThreadingHTTPServer((args.host, args.port), Handler)
    server.daemon_threads = True

    def capture():
        camera = cv2.VideoCapture(4, cv2.CAP_V4L2)
        try:
            camera.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
            camera.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
            camera.set(cv2.CAP_PROP_FPS, 15)
            if not camera.isOpened():
                raise RuntimeError('Cannot open RGB camera /dev/video4')
            while not stop.is_set():
                ok, frame = camera.read()
                if not ok:
                    raise RuntimeError('RGB camera read failed')
                cv2.putText(frame, time.strftime('%H:%M:%S'), (12, 28), cv2.FONT_HERSHEY_SIMPLEX, .7, (0, 255, 0), 2)
                ok, jpeg = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 80])
                if ok:
                    with condition:
                        state.update(jpeg=jpeg.tobytes(), seq=state['seq']+1, time=time.monotonic())
                        condition.notify_all()
        except Exception as exc:
            print(str(exc), flush=True)
            stop.set()
            server.shutdown()
        finally:
            camera.release()

    def shutdown(*_):
        stop.set()
        threading.Thread(target=server.shutdown, daemon=True).start()

    signal.signal(signal.SIGTERM, shutdown)
    signal.signal(signal.SIGINT, shutdown)
    worker = threading.Thread(target=capture, daemon=True)
    worker.start()
    print('Camera preview: http://{}:{}/'.format(args.host, args.port), flush=True)
    try:
        server.serve_forever(poll_interval=.2)
    finally:
        stop.set()
        server.server_close()
        worker.join(timeout=5)


if __name__ == '__main__':
    main()

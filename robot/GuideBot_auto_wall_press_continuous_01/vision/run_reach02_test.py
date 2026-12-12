"""Manual terminal runner with logs and optional read-only camera snapshots."""
from datetime import datetime
from pathlib import Path
import os
import signal
import subprocess
import sys
import threading
import time
import urllib.request

ROOT=Path(__file__).resolve().parents[1]

def main():
    folder=Path.home()/'.local/state/guidebot/elevator/arm_tests'/datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    folder.mkdir(parents=True)
    print('本次日志和可用的相机照片保存到：'+str(folder),flush=True)
    stop=threading.Event()
    def capture():
        opener=urllib.request.build_opener(urllib.request.ProxyHandler({}))
        for index in range(3):
            if stop.wait(.7):return
            try:
                with opener.open('http://100.101.36.77:8765/snapshot.jpg',timeout=1) as response:
                    data=response.read(2_000_000)
                if data.startswith(b'\xff\xd8'):
                    (folder/('hold_'+str(index+1)+'.jpg')).write_bytes(data)
            except (OSError,urllib.error.URLError):
                (folder/'camera_note.txt').write_text('相机抓图不可用；不影响空载关节测试，请现场观察。')
                return
    observer=None
    process=subprocess.Popen([str(ROOT/'build/right_reach02_test')],stdin=None,stdout=subprocess.PIPE,stderr=subprocess.STDOUT)
    try:
        with (folder/'console.log').open('wb') as log:
            tail=b''
            while True:
                try:chunk=os.read(process.stdout.fileno(),4096)
                except KeyboardInterrupt:
                    process.send_signal(signal.SIGINT)
                    continue
                if not chunk:break
                log.write(chunk);log.flush();os.write(sys.stdout.fileno(),chunk)
                tail=(tail+chunk)[-8192:]
                if observer is None and b'CAMERA_HOLD' in tail:
                    observer=threading.Thread(target=capture,daemon=True);observer.start()
        return process.wait()
    finally:
        stop.set()
        if observer:observer.join(timeout=2)
        process.stdout.close()
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
            process.wait()
        print('日志目录：'+str(folder),flush=True)

if __name__=='__main__':sys.exit(main())

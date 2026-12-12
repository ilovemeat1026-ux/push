"""Manual terminal runner with logs and optional read-only camera snapshots."""
from datetime import datetime
from pathlib import Path
import os
import json
import signal
import subprocess
import sys
import threading
import time
import urllib.request

ROOT=Path(__file__).resolve().parents[1]

def main():
    folder=Path.home()/'.local/state/guidebot/arm_preset_01/sessions'/datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    folder.mkdir(parents=True)
    print('本次日志和可用的相机照片保存到：'+str(folder),flush=True)
    stop=threading.Event()
    def capture():
        opener=urllib.request.build_opener(urllib.request.ProxyHandler({}))
        index=0
        while not stop.is_set():
            index+=1
            if stop.wait(1):return
            try:
                with opener.open('http://100.101.36.77:8765/snapshot.jpg',timeout=1) as response:
                    data=response.read(2_000_000)
                if data.startswith(b'\xff\xd8'):
                    (folder/('raise_'+str((index-1)%180+1)+'.jpg')).write_bytes(data)
            except (OSError,urllib.error.URLError):
                (folder/'camera_note.txt').write_text('相机抓图不可用；不影响空载关节测试，请现场观察。')
                return
    observer=None
    lamp_process=None
    lamp_log=None
    parse_buffer=b''
    presets=Path.home()/'.local/state/guidebot/arm_preset_01/presets';presets.mkdir(parents=True,exist_ok=True)
    if '--replay' in sys.argv:
        path=Path(sys.argv[2]) if len(sys.argv)>2 else presets/'current.json'
        if not path.is_file():raise ValueError('没有已记录轨迹，请先record_arm_preset.sh')
        binary='right_arm_preset_replay' if os.environ.get('GUIDEBOT_PRESET_REPLAY_MODE')=='slow' else 'right_arm_preset_replay_fast'
        command=[str(ROOT/'build'/binary),str(path)]
    else:command=[str(ROOT/'build/right_arm_preset_record'),'--hold']
    process=subprocess.Popen(command,stdin=None,stdout=subprocess.PIPE,stderr=subprocess.STDOUT)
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
                parse_buffer+=chunk
                lines=parse_buffer.split(b'\n');parse_buffer=lines.pop()
                for line in lines:
                    if line.startswith(b'[TRAJECTORY] '):
                        record=json.loads(line.split(b'[TRAJECTORY] ',1)[1]);record['recorded_at']=datetime.now().astimezone().isoformat()
                        name='preset_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'.json'
                        target=presets/name;target.write_text(json.dumps(record,ensure_ascii=False,indent=2))
                        temp=presets/'current.tmp';temp.write_text(target.read_text());temp.replace(presets/'current.json')
                        print('[PRESET_SAVED] '+str(target),flush=True)
                    if b'[POSE] ' in line:
                        try:
                            record=json.loads(line.split(b'[POSE] ',1)[1])
                            record.update(recorded_at=datetime.now().astimezone().isoformat(),source='operator_mark',automatic_replay_enabled=False)
                            name=record['kind']+'_'+datetime.now().strftime('%H%M%S_%f')+'.json'
                            (folder/name).write_text(json.dumps(record,ensure_ascii=False,indent=2))
                        except (ValueError,KeyError):pass
                    if b'[PRESS_START]' in line and lamp_process is None:
                        lamp_log=(folder/'lamp_watch.log').open('wb')
                        lamp_process=subprocess.Popen(['/usr/bin/python3',str(ROOT/'tools/lamp_cli.py'),'watch','--seconds','15','--scene',os.environ.get('GUIDEBOT_ELEVATOR_SCENE','lab')],stdin=subprocess.DEVNULL,stdout=lamp_log,stderr=subprocess.STDOUT)
                tail=(tail+chunk)[-8192:]
                if observer is None and b'[1/7]' in tail:
                    observer=threading.Thread(target=capture,daemon=True);observer.start()
        return process.wait()
    finally:
        stop.set()
        if observer:observer.join(timeout=2)
        process.stdout.close()
        if lamp_process:
            if lamp_process.poll() is None:
                try:lamp_process.wait(timeout=3)
                except subprocess.TimeoutExpired:lamp_process.terminate();lamp_process.wait()
            lamp_log.close()
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
            process.wait()
        print('日志目录：'+str(folder),flush=True)

if __name__=='__main__':sys.exit(main())

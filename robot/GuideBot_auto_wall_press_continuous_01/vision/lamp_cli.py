"""Collect labeled lamp samples and inspect transitions. No motor control."""
import argparse
from datetime import datetime
import hashlib
import json
from pathlib import Path
import time
import urllib.request
import cv2
import numpy as np
from lamp_state import orange_measure, fit_lamp, classify, LampTransition

API='http://100.101.36.77:8765'
ROOT=Path.home()/'.local/state/guidebot/elevator'
OPENER=urllib.request.build_opener(urllib.request.ProxyHandler({}))


def api(path,payload=None):
    request=urllib.request.Request(API+path,data=None if payload is None else json.dumps(payload).encode(),
                                   headers={'Content-Type':'application/json'})
    with OPENER.open(request,timeout=5) as response:return json.load(response)


def reference(scene):
    status=api('/api/status');token=status.get('references',{}).get(scene)
    if not token:raise ValueError('该场地尚无面板参考，请先在网页标注保存')
    path=ROOT/'panel_ui/references'/(token+'.json');ref=json.loads(path.read_text())
    image_path=Path(ref['capture'])/'color.png'
    if hashlib.sha256(image_path.read_bytes()).hexdigest()!=ref['image_sha256']:raise ValueError('参考图片已变化')
    return ref,cv2.imread(str(image_path))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode',choices=['sample-off','sample-on','calibrate','watch'])
    parser.add_argument('--scene',choices=['lab','competition'],default='lab')
    parser.add_argument('--count',type=int,default=5)
    parser.add_argument('--seconds',type=float,default=30)
    args=parser.parse_args()
    if not 3<=args.count<=20 or not 1<=args.seconds<=120:raise ValueError('采集数量或观察时间超出范围')
    ref,image=reference(args.scene);folder=ROOT/'lamp'/ref['id'];folder.mkdir(parents=True,exist_ok=True)
    if args.mode.startswith('sample-'):
        label=args.mode.split('-')[1]
        print('只采集相机画面；请确认当前按钮确实'+('亮着橙灯' if label=='on' else '未亮灯')+'。',flush=True)
        if input('输入 '+label.upper()+' 回车确认：').strip()!=label.upper():return
        for index in range(args.count):
            shot=api('/api/freeze',{'scene':args.scene});current=cv2.imread(str(Path(shot['capture'])/'color.png'))
            score=orange_measure(image,ref,current)
            score.update(label=label,reference_id=ref['id'],scene=args.scene,capture=shot['capture'],captured_at=datetime.now().astimezone().isoformat())
            dest=folder/(label+'_'+shot['id']+'.json');dest.write_text(json.dumps(score,ensure_ascii=False,indent=2))
            print(str(index+1)+'/'+str(args.count)+' 橙色占比 '+str(round(score['orange_fraction'],3)),flush=True)
            time.sleep(.3)
        print('样本已保存：'+str(folder))
    elif args.mode=='calibrate':
        off=[json.loads(p.read_text()) for p in folder.glob('off_*.json')]
        on=[json.loads(p.read_text()) for p in folder.glob('on_*.json')]
        model=fit_lamp(off,on);model.update(reference_id=ref['id'],scene=args.scene,image_sha256=ref['image_sha256'])
        # Keep calibration history; replace only the pointer to the newest calibrated model.
        stamp=datetime.now().strftime('%Y%m%d_%H%M%S_%f')
        (folder/('model_'+stamp+'.json')).write_text(json.dumps(model,ensure_ascii=False,indent=2))
        (folder/'current_model.json').write_text(json.dumps(model,ensure_ascii=False,indent=2))
        print('亮灯模型已生成，需要继续实测：'+str(folder/'current_model.json'))
    else:
        path=folder/'current_model.json'
        if not path.exists():raise ValueError('请先采集亮/灭样本并生成亮灯模型')
        model=json.loads(path.read_text())
        if model['reference_id']!=ref['id'] or model['scene']!=args.scene or model['image_sha256']!=ref['image_sha256']:
            raise ValueError('亮灯模型与当前场地/参考不一致')
        transition=LampTransition();until=time.monotonic()+args.seconds
        names={'off':'未亮灯','on':'橙灯亮','unknown':'暂不能确认','confirming_on':'正在确认亮灯',
               'already_on':'已连续亮灯（不能认定是本次按亮）','off_to_on_confirmed':'已观察到灭→亮，且连续3帧亮灯'}
        while time.monotonic()<until:
            try:
                with OPENER.open(API+'/snapshot.jpg',timeout=3) as response:raw=response.read(2_000_000)
                current=cv2.imdecode(np.frombuffer(raw,np.uint8),cv2.IMREAD_COLOR)
                measurement=orange_measure(image,ref,current)
                state=classify(model,measurement);event=transition.update(state)
                print(names[event]+'；橙色占比='+str(round(measurement['orange_fraction'],3)),flush=True)
            except (ValueError,OSError) as exc:
                transition.update('unknown');print('暂不能确认：'+str(exc),flush=True)
            time.sleep(.4)

if __name__=='__main__':
    try:main()
    except (ValueError,OSError,KeyError) as exc:raise SystemExit(str(exc))

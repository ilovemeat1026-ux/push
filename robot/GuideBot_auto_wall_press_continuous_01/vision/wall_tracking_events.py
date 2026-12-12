"""Bounded, asynchronous images of real tracking transitions; no robot control."""
import json,threading,time
from pathlib import Path
import cv2

class TrackingEvents:
    def __init__(self,root):
        self.root=Path(root);self.previous=None;self.good=None;self.last_event=-10.;self.count=0;self.worker=None
    def record(self,color,result):
        detected=bool(result['detected']);now=time.monotonic()
        before=self.good
        changed=self.previous is not None and detected!=self.previous
        self.previous=detected
        if detected:self.good=(color.copy(),{k:v for k,v in result.items() if k!='jpeg'})
        if not changed or now-self.last_event<1 or self.count>=100:return
        if self.worker is not None and self.worker.is_alive():return
        self.last_event=now;self.count+=1
        items=[('recovered' if detected else 'lost',color.copy(),{k:v for k,v in result.items() if k!='jpeg'})]
        if not detected and before is not None:items.insert(0,('before_loss',*before))
        folder=self.root/(str(time.time_ns())+'_'+str(result['sequence']))
        def save():
            try:
                folder.mkdir(parents=True,exist_ok=False)
                for name,frame,meta in items:
                    cv2.imwrite(str(folder/(name+'.jpg')),frame)
                    (folder/(name+'.json')).write_text(json.dumps(meta,ensure_ascii=False,indent=2))
            except (OSError,ValueError,cv2.error):pass
        self.worker=threading.Thread(target=save,daemon=True);self.worker.start()

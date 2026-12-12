"""Geometric target association and measured-frame Kalman smoothing. No motion."""
import threading,time
import cv2
import numpy as np
from visual_reference import depth_at


def appearance(color,polygon):
    mask=np.zeros(color.shape[:2],np.uint8)
    cv2.fillConvexPoly(mask,np.asarray(polygon,np.int32),255)
    mask=cv2.erode(mask,np.ones((7,7),np.uint8))
    return np.asarray(cv2.mean(cv2.cvtColor(color,cv2.COLOR_BGR2LAB),mask)[:3])


class CenterFilter:
    def __init__(self):self.x=None;self.P=np.eye(4)*10
    def update(self,point,dt):
        z=np.asarray(point,float)
        if self.x is None:self.x=np.r_[z,0.,0.];return z.copy()
        dt=float(np.clip(dt,.01,.5));F=np.eye(4);F[0,2]=F[1,3]=dt
        G=np.array([[dt*dt/2,0],[0,dt*dt/2],[dt,0],[0,dt]])
        self.x=F@self.x;self.P=F@self.P@F.T+G@G.T*900
        H=np.eye(2,4);R=np.eye(2)*1.5
        K=np.linalg.solve(H@self.P@H.T+R,H@self.P).T
        innovation=z-H@self.x
        # Follow real movement without preserving a long smoothing lag.
        if np.linalg.norm(innovation)>12:self.x=np.r_[z,0.,0.];self.P=np.eye(4)*10;return z.copy()
        self.x+=K@innovation;I=np.eye(4)-K@H
        self.P=I@self.P@I.T+K@R@K.T
        return self.x[:2].copy()


class WallTracker:
    def __init__(self):
        self.lock=threading.Lock();self.seq=None;self.reference_key=None
        self.filter=CenterFilter();self.last=None;self.last_time=0;self.hits=0;self.cache=None

    def process(self,color,depth,camera,sequence,candidates,reference=None,reference_color=None):
        with self.lock:
            key=None if reference is None else reference.get('image_sha256')
            if key!=self.reference_key:
                self.reference_key=key;self.last=None;self.filter=CenterFilter();self.hits=0;self.seq=None
            if self.seq==sequence and self.cache is not None:return self.cache
            now=time.monotonic();gap=now-self.last_time
            if gap>1:self.hits=0;self.filter=CenterFilter()
            anchor=self.last
            if anchor is None and reference is not None:anchor=reference['target']
            scored=[]
            for c in candidates:
                score=0.
                if anchor is not None:
                    delta=np.linalg.norm(np.asarray(c['center'])-anchor['center'])
                    radius=max(30.,np.sqrt(anchor['area_px'])*.8)
                    ratio=c['area_px']/anchor['area_px']
                    if delta>radius or not .55<ratio<1.8:continue
                    score+=delta/radius+abs(np.log(ratio))
                if reference is not None and reference_color is not None:
                    difference=np.linalg.norm(appearance(color,c['polygon'])-appearance(reference_color,reference['target']['polygon']))
                    if difference>45:continue
                    score+=difference/45
                scored.append((score,c))
            scored.sort(key=lambda v:v[0]);chosen=None
            if len(scored)==1 or (len(scored)>1 and scored[1][0]-scored[0][0]>.35):chosen=scored[0][1]
            out=color.copy();distance=None;filtered=None
            if chosen is None:
                self.hits=0;self.filter=CenterFilter()
            else:
                filtered=self.filter.update(chosen['center'],gap);self.hits+=1;self.last=chosen
                distance=depth_at(depth,chosen['center'],camera['depth_units_m'])
                cv2.polylines(out,[np.asarray(chosen['polygon'],np.int32)],True,(0,255,0) if self.hits>=3 else (0,200,255),2)
                cv2.drawMarker(out,tuple(np.rint(filtered).astype(int)),(0,0,255),cv2.MARKER_CROSS,18,2)
            stable=chosen is not None and self.hits>=3
            text=('TRACKING' if stable else 'VERIFYING' if chosen else 'TARGET LOST')+'  frame '+str(sequence)
            cv2.putText(out,text,(12,28),cv2.FONT_HERSHEY_SIMPLEX,.6,(0,255,0) if stable else (0,180,255),2)
            self.seq=sequence;self.last_time=now
            ok,jpg=cv2.imencode('.jpg',out,[cv2.IMWRITE_JPEG_QUALITY,85])
            if not ok:raise ValueError('图像编码失败')
            self.cache=dict(detected=chosen is not None,stable=stable,sequence=sequence,depth_m=distance,
                center_filtered=None if filtered is None else filtered.tolist(),target=chosen,
                reference_saved=reference is not None,robot_control=False,contact_verified=False,jpeg=jpg.tobytes(),
                status='stable' if stable else 'verifying' if chosen else 'lost',candidates=len(candidates),updated_at=now)
            return self.cache

"""Calibrated orange-lamp diagnostics; no robot commands."""
import cv2
import numpy as np
from visual_reference import locate_panel


def tracking_panel(panel,shape):
    x,y,w,h=panel;height,width=shape[:2]
    x0=max(0,int(x-w*.5));y0=max(0,int(y-h*.5))
    x1=min(width,int(x+w*1.5));y1=min(height,int(y+h*1.5))
    return [x0,y0,x1-x0,y1-y0]


def orange_measure(reference,ref,current):
    radius=int(ref.get('lamp_radius_px',max(8,min(ref['panel'][2:])*.18)))
    radius=min(35,max(8,radius))
    panel=tracking_panel(ref['panel'],reference.shape)
    report=locate_panel(reference,panel,ref['button'],current,button_radius=radius,require_full_panel=False)
    if not report['matched']:raise ValueError('面板定位失败：'+report['reason'])
    bx,by=ref['button'];size=2*radius+1
    transform=np.asarray(report['homography'])@np.array([[1,0,bx-radius],[0,1,by-radius],[0,0,1.]])
    corners=np.float32([[0,0],[size-1,0],[size-1,size-1],[0,size-1]]).reshape(-1,1,2)
    xy=cv2.perspectiveTransform(corners,transform).reshape(-1,2)
    if not ((xy[:,0]>=0).all() and (xy[:,0]<current.shape[1]).all() and (xy[:,1]>=0).all() and (xy[:,1]<current.shape[0]).all()):
        raise ValueError('按钮区域超出画面')
    patch=cv2.warpPerspective(current,transform,(size,size),flags=cv2.WARP_INVERSE_MAP|cv2.INTER_LINEAR)
    yy,xx=np.ogrid[:size,:size];mask=(xx-radius)**2+(yy-radius)**2<=(radius*.85)**2
    hsv=cv2.cvtColor(patch,cv2.COLOR_BGR2HSV)
    orange=(hsv[:,:,0]>=3)&(hsv[:,:,0]<=30)&(hsv[:,:,1]>=90)&(hsv[:,:,2]>=70)
    return dict(orange_fraction=float(orange[mask].mean()),mean_brightness=float(hsv[:,:,2][mask].mean()),
                button_pixel=report['button_pixel'],lamp_radius_px=radius,
                inliers=report['inliers'],robot_control=False)


def fit_lamp(off,on):
    if len(off)<3 or len(on)<3:raise ValueError('至少各需要3张已确认的灭灯和亮灯样本')
    dark=np.array([s['orange_fraction'] for s in off],float)
    light=np.array([s['orange_fraction'] for s in on],float)
    if not np.isfinite(dark).all() or not np.isfinite(light).all():raise ValueError('样本无效')
    low=float(dark.max());high=float(light.min());gap=high-low
    if gap<.05:raise ValueError('灭灯与亮灯样本分离不足，请检查橙灯范围、反光或重新采集')
    return dict(schema_version=1,off_threshold=low+gap*.25,on_threshold=high-gap*.25,
                off_samples=len(off),on_samples=len(on),minimum_separation=gap,
                robot_control=False,field_validated=False)


def classify(model,measurement):
    score=measurement['orange_fraction']
    if not np.isfinite(score):return 'unknown'
    if score<=model['off_threshold']:return 'off'
    if score>=model['on_threshold']:return 'on'
    return 'unknown'


class LampTransition:
    def __init__(self):self.seen_off=False;self.on_count=0
    def update(self,state):
        if state=='off':self.seen_off=True;self.on_count=0;return 'off'
        if state!='on':self.on_count=0;return 'unknown'
        self.on_count+=1
        if self.on_count<3:return 'confirming_on'
        return 'off_to_on_confirmed' if self.seen_off else 'already_on'

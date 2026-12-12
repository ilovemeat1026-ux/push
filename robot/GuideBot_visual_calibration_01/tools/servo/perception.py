"""Real RGB-D observations from the existing camera service; no robot motion."""
from datetime import datetime
import hashlib
import json
from pathlib import Path
import time
import urllib.request
import cv2
import numpy as np
from visual_reference import locate_panel,depth_at
from lamp_state import orange_measure,classify,tracking_panel
from .core import Observation

DATA=Path.home()/'.local/state/guidebot/elevator'


def point3d(pixel,depth,camera):
    z=depth_at(depth,pixel,float(camera['depth_units_m']),radius=3)
    if z is None or not .12<z<2.:raise ValueError('point depth missing or outside experimental range')
    x,y=map(float,pixel)
    fx,fy=float(camera['fx']),float(camera['fy']);cx,cy=float(camera['cx']),float(camera['cy'])
    if min(fx,fy)<=0:raise ValueError('camera intrinsics missing')
    # Current installed RealSense profile has zero coefficients. Reject unsupported distortion rather than invent geometry.
    coefficients=np.asarray(camera.get('distortion_coeffs',[0]*5),float)
    if np.max(np.abs(coefficients))>1e-9:raise ValueError('nonzero distortion needs an SDK deprojection adapter')
    return np.array([(x-cx)/fx*z,(y-cy)/fy*z,z])


def panel_normal(polygon,button_pixel,depth,camera):
    mask=np.zeros(depth.shape,np.uint8);cv2.fillConvexPoly(mask,np.int32(polygon),255)
    cv2.circle(mask,tuple(np.int32(button_pixel)),25,0,-1)
    yy,xx=np.where((mask>0)&(depth>0))
    if len(xx)<80:raise ValueError('not enough valid panel depth')
    indices=np.linspace(0,len(xx)-1,min(300,len(xx))).astype(int);xx=xx[indices];yy=yy[indices]
    z=depth[yy,xx]*camera['depth_units_m'];middle=np.median(z);valid=np.abs(z-middle)<.02
    xx=xx[valid];yy=yy[valid];z=z[valid]
    if len(z)<40:raise ValueError('panel depth is not locally coherent')
    points=np.column_stack(((xx-camera['cx'])/camera['fx']*z,(yy-camera['cy'])/camera['fy']*z,z))
    center=points.mean(axis=0);_,_,vectors=np.linalg.svd(points-center,full_matrices=False);normal=vectors[-1]
    if np.sqrt(np.mean(((points-center)@normal)**2))>.004:raise ValueError('panel surface is not planar enough')
    if np.dot(normal,center)>0:normal=-normal
    return normal/np.linalg.norm(normal)


class RGBD:
    def __init__(self,scene,hand_file,lamp_model=None):
        self.scene=scene;self.opener=urllib.request.build_opener(urllib.request.ProxyHandler({}))
        self.hand=json.loads(Path(hand_file).read_text());self.hand_image=self.checked_image(self.hand)
        self.lamp_model=lamp_model;self.reference=None;self.reference_image=None
        if lamp_model is not None:
            self.reference=json.loads((DATA/'panel_ui/references'/(lamp_model['reference_id']+'.json')).read_text())
            self.reference_image=self.checked_image(self.reference)
            if self.reference['scene']!=scene or lamp_model['scene']!=scene:raise ValueError('scene and lamp model mismatch')
        self.sequence=-1;self.last_camera=None;self.last_capture=None

    @staticmethod
    def checked_image(reference):
        path=Path(reference['capture'])/'color.png'
        if hashlib.sha256(path.read_bytes()).hexdigest()!=reference['image_sha256']:raise ValueError('reference image checksum changed')
        image=cv2.imread(str(path))
        if image is None:raise ValueError('reference image unavailable')
        return image

    def capture(self):
        request=urllib.request.Request('http://100.101.36.77:8765/api/freeze',data=json.dumps({'scene':self.scene}).encode(),headers={'Content-Type':'application/json'})
        with self.opener.open(request,timeout=2) as response:shot=json.load(response)
        folder=Path(shot['capture']);camera=json.loads((folder/'camera.json').read_text())
        wall_age=datetime.now().astimezone().timestamp()-datetime.fromisoformat(camera['captured_at']).timestamp()
        if wall_age<0 or wall_age>.5:raise ValueError('RGB-D transfer is too old')
        sequence=int(shot['sequence'])
        if sequence<=self.sequence:raise ValueError('camera frame repeated')
        self.sequence=sequence
        color=cv2.imread(str(folder/'color.png'));depth=cv2.imread(str(folder/'depth_aligned_u16.png'),cv2.IMREAD_UNCHANGED)
        if color is None or depth is None or camera['depth_aligned_to']!='color' or depth.shape!=color.shape[:2]:raise ValueError('RGB-D observation incomplete')
        if camera['width']!=self.hand['camera']['width'] or camera['height']!=self.hand['camera']['height']:
            raise ValueError('camera size changed after hand calibration')
        for key in ('fx','fy','cx','cy'):
            if abs(camera[key]-self.hand['camera'][key])>.05:raise ValueError('camera intrinsics changed after hand calibration')
        self.last_camera=camera;self.last_capture=str(folder)
        return sequence,time.monotonic()-wall_age,color,depth,camera

    def hand_position(self,color,depth,camera):
        hand=locate_panel(self.hand_image,self.hand['panel'],self.hand['button'],color)
        if not hand['matched']:raise ValueError('finger tracking lost: '+hand['reason'])
        return point3d(hand['button_pixel'],depth,camera)

    def observe(self):
        seq,stamp,color,depth,camera=self.capture()
        result=Observation(seq,stamp)
        try:result.hand=self.hand_position(color,depth,camera);result.hand_visible=True
        except ValueError:pass
        try:
            ref=self.reference
            if ref is None:return result
            tracking=tracking_panel(ref['panel'],self.reference_image.shape)
            panel=locate_panel(self.reference_image,tracking,ref['button'],color,button_radius=20,require_full_panel=False)
            if not panel['matched']:return result
            result.button_visible=True
            result.lamp=classify(self.lamp_model,orange_measure(self.reference_image,ref,color))
            result.button=point3d(panel['button_pixel'],depth,camera)
            result.outward_normal=panel_normal(panel['panel_polygon'],panel['button_pixel'],depth,camera)
        except ValueError:pass
        return result

"""Conservative model body-box screening, NOT a certified collision model."""
from pathlib import Path
import json,itertools,numpy as np
from kinematics import rotation
BOUNDS=json.loads((Path(__file__).parent/'model_body_bounds.json').read_text())['bounds']
SIGNS=np.array(list(itertools.product([-1,1],repeat=3)))
def overlaps_oriented_box(T,local_low,local_high,low,high):
 center=(local_low+local_high)/2;half=(local_high-local_low)/2
 a=(SIGNS*half+center)@T[:3,:3].T+T[:3,3];b=SIGNS*((high-low)/2)+(high+low)/2
 axes=[*np.eye(3),*T[:3,:3].T]
 axes.extend(np.cross(x,y) for x in np.eye(3) for y in T[:3,:3].T)
 for axis in axes:
  if np.linalg.norm(axis)<1e-9:continue
  u=a@axis;v=b@axis
  if u.max()<v.min() or v.max()<u.min():return False
 return True

def screen_path(model,path):
 checked=0
 for left,right in zip(path,path[1:]):
  left=np.asarray(left)[5:];right=np.asarray(right)[5:];n=max(1,int(np.ceil(np.max(np.abs(left-right))/.01)))
  for t in np.linspace(0,1,n+1):
   q=left+(right-left)*t;T=np.eye(4);frames=[]
   for origin,axis,angle in zip(model.origins,model.axes,q):
    A=np.eye(4);A[:3,:3]=rotation(axis,angle);T=T@origin@A;frames.append(T.copy())
   # Elbow -> wrist forearm; upper-arm/shoulder attachment intentionally excluded.
   arm=np.linspace(frames[3][:3,3],frames[4][:3,3],25)
   hand=BOUNDS['hand'];hl=np.array(hand['low'])-.015;hh=np.array(hand['high'])+.015
   for name in ['torso','head']:
    body=BOUNDS[name];pad=.02 if name=='torso' else .04
    lo=np.array(body['low'])-pad;hi=np.array(body['high'])+pad
    if overlaps_oriented_box(T,hl,hh,lo,hi):raise ValueError('模型手部接近'+name+'包围盒，拒绝路径：'+str(q.tolist()))
    distance=np.linalg.norm(np.maximum(np.maximum(lo-arm,arm-hi),0),axis=1)
    if distance.min()<.038:raise ValueError('模型前臂接近'+name+'包围盒，拒绝路径：'+str(q.tolist()))
   checked+=1
 return dict(checked_poses=checked,hand_box_extra_m=.015,body_padding_m={'torso':.02,'head':.04},forearm_radius_m=.038,coarse_model_only=True,physical_glove_and_camera_mount_verified=False)

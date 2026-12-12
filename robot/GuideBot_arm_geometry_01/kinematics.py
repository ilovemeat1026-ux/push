"""URDF kinematics in torso_link; model calculation only, no robot I/O."""
import xml.etree.ElementTree as ET
import numpy as np
from scipy.optimize import least_squares
NAMES=['right_shoulder_pitch_joint','right_shoulder_roll_joint','right_shoulder_yaw_joint','right_elbow_joint','right_wrist_roll_joint']
def rotation(axis,angle):
 axis=np.asarray(axis,float);axis=axis/np.linalg.norm(axis);x,y,z=axis;K=np.array([[0,-z,y],[z,0,-x],[-y,x,0]])
 return np.eye(3)+np.sin(angle)*K+(1-np.cos(angle))*(K@K)
def origin_pose(xyz,rpy):
 T=np.eye(4);r,p,y=rpy;T[:3,:3]=rotation([0,0,1],y)@rotation([0,1,0],p)@rotation([1,0,0],r);T[:3,3]=xyz;return T
class RightArm:
 def __init__(self,path):
  root=ET.parse(path).getroot();by={j.find('child').get('link'):j for j in root.findall('joint')};chain=[];link=next(j.find('child').get('link') for j in root.findall('joint') if j.get('name')=='right_wrist_roll_joint');self.end_link=link
  while link!='torso_link':
   if link not in by:raise ValueError('URDF has no torso-to-wrist chain')
   joint=by[link];chain.append(joint);link=joint.find('parent').get('link')
  self.chain=list(reversed(chain));self.origins=[];self.axes=[];self.low=[];self.high=[]
  if [j.get('name') for j in self.chain]!=NAMES:raise ValueError('Unexpected right-arm chain')
  for j in self.chain:
   o=j.find('origin');xyz=np.fromstring(o.get('xyz','0 0 0'),sep=' ');rpy=np.fromstring(o.get('rpy','0 0 0'),sep=' ');self.origins.append(origin_pose(xyz,rpy));self.axes.append(np.fromstring(j.find('axis').get('xyz'),sep=' '));limit=j.find('limit');self.low.append(float(limit.get('lower')));self.high.append(float(limit.get('upper')))
  self.low=np.array(self.low);self.high=np.array(self.high)
 def fk(self,q):
  q=np.asarray(q,float)
  if q.shape!=(5,) or not np.isfinite(q).all():raise ValueError('Five finite model angles required')
  T=np.eye(4)
  for origin,axis,angle in zip(self.origins,self.axes,q):
   A=np.eye(4);A[:3,:3]=rotation(axis,angle);T=T@origin@A
  return T
 def jacobian(self,q):
  T=np.eye(4);origins=[];axes=[]
  for o,a,angle in zip(self.origins,self.axes,q):
   T=T@o;origins.append(T[:3,3].copy());axes.append(T[:3,:3]@a);A=np.eye(4);A[:3,:3]=rotation(a,angle);T=T@A
  return np.column_stack([np.cross(a,T[:3,3]-p) for a,p in zip(axes,origins)])
 def forward_plan(self,q,distance=.02,offset=None):
  q=np.asarray(q,float)
  if q.shape!=(5,) or not np.isfinite(q).all() or np.any(q<self.low) or np.any(q>self.high):raise ValueError('Initial angles outside model limits')
  if not 0<distance<=.02:raise ValueError('Offline probe supports <=2cm')
  offset=np.zeros(3) if offset is None else np.asarray(offset,float)
  if offset.shape!=(3,) or not np.isfinite(offset).all() or np.linalg.norm(offset)>.30:raise ValueError('Invalid virtual endpoint')
  def position(q):
   T=self.fk(q);return T[:3,3]+T[:3,:3]@offset
  initial=position(q);previous=q.copy();points=[]
  # Restrict to the three previously tested axes. Yaw/roll remain fixed.
  slots=[0,1,3];low=np.maximum(self.low[slots],q[slots]-.12);high=np.minimum(self.high[slots],q[slots]+.12)
  for t in np.linspace(0,1,11):
   target=initial+np.array([distance*t,0,0])
   def pose(x):
    result=q.copy();result[slots]=x;return result
   def residual(x):return np.r_[(position(pose(x))-target)*1000,(x-previous[slots])*.05]
   result=least_squares(residual,previous[slots],bounds=(low,high),xtol=1e-12,ftol=1e-12,gtol=1e-12)
   solved=pose(result.x);error=np.linalg.norm(position(solved)-target)
   if error>.001:raise ValueError('Target cannot be reached within tested-axis envelope')
   points.append(dict(q_rad=solved.tolist(),target_torso_m=target.tolist(),model_residual_m=float(error)));previous=solved
  return dict(reference_frame='torso_link',target_frame=self.end_link,virtual_endpoint_offset_m=offset.tolist(),distance_m=distance,model_only=True,tcp_calibrated=False,hardware_mapping_verified=False,motor_commands_sent=0,points=points)

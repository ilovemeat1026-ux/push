"""Estimate floor reference from URDF contact spheres and live leg angles; not a survey."""
import xml.etree.ElementTree as ET
import numpy as np
from kinematics import origin_pose,rotation

def estimate_floor(urdf,state):
 root=ET.parse(urdf).getroot();by={j.find('child').get('link'):j for j in root.findall('joint')}
 motors=state['motor_slots'];names=[side+'_'+axis+'_joint' for side in ['left','right'] for axis in ['hip_pitch','hip_roll','hip_yaw','knee','ankle_pitch','ankle_roll']]+['waist_yaw_joint']
 values={name:float(motors[i]['q']) for i,name in enumerate(names)}
 if any(abs(float(motors[i]['q']))>.03 for i in [13,14]):raise ValueError('腰俯仰/侧摆不符合当前模型')
 rpy=np.array(state.get('imu_rpy',[0,0,0]),float)
 if not np.isfinite(rpy).all() or np.max(np.abs(rpy[:2]))>.10:raise ValueError('机身不够直立，无法估计水平高度')
 gravity_rotation=origin_pose([0,0,0],rpy)[:3,:3]
 def transform(link):
  if link=='pelvis':return np.eye(4)
  j=by[link];o=j.find('origin');xyz=np.fromstring(o.get('xyz','0 0 0'),sep=' ') if o is not None else np.zeros(3);angles=np.fromstring(o.get('rpy','0 0 0'),sep=' ') if o is not None else np.zeros(3);A=np.eye(4)
  if j.get('type')!='fixed':A[:3,:3]=rotation(np.fromstring(j.find('axis').get('xyz'),sep=' '),values[j.get('name')])
  return transform(j.find('parent').get('link'))@origin_pose(xyz,angles)@A
 feet=[]
 for side in ['left','right']:
  link=side+'_ankle_roll_link';T=transform(link)
  for c in root.find("link[@name='"+link+"']").findall('collision'):
   sphere=c.find('geometry/sphere')
   if sphere is None:continue
   v=T@np.r_[np.fromstring(c.find('origin').get('xyz'),sep=' '),1]
   feet.append(float((gravity_rotation@v[:3])[2]-float(sphere.get('radius'))))
 if len(feet)!=8 or not np.isfinite(feet).all() or np.ptp(feet)>.02:raise ValueError('双脚接地模型不一致，不能估计当前离地高度')
 torso=transform('torso_link');height=float((gravity_rotation@torso[:3,3])[2]-np.mean(feet));R=gravity_rotation@torso[:3,:3]
 return dict(torso_floor_height_m=height,torso_rotation_to_gravity=R.tolist(),foot_corner_height_range_m=float(np.ptp(feet)),imu_available='imu_rpy' in state,independently_calibrated=False,assumption='URDF soles on common level ground; IMU orientation approximates pelvis roll/pitch')

"""Plan once in the initial torso frame; execute a fixed odometry goal."""
import math,copy
import numpy as np
from stance import transformed_scene,approach_range_error,prepare

def wrap(x):return math.atan2(math.sin(x),math.cos(x))
def world_goal(pose,origin):
 dx,dy,yaw=pose;a=origin['yaw']+origin['waist_rad'];c,s=math.cos(a),math.sin(a)
 return dict(x=origin['x']+c*dx-s*dy,y=origin['y']+s*dx+c*dy,yaw=wrap(origin['yaw']+yaw))
def goal_error(goal,current):
 a=current['yaw']+current['waist_rad'];c,s=math.cos(a),math.sin(a);x=goal['x']-current['x'];y=goal['y']-current['y']
 return [c*x+s*y,-s*x+c*y,wrap(goal['yaw']-current['yaw'])]
def poses(scene,max_distance):
 t=np.asarray(scene['target_torso_m'],float);n=np.asarray(scene['normal_torso'],float)
 if t.shape!=(3,) or n.shape!=(3,) or not np.isfinite(np.r_[t,n]).all() or abs(np.linalg.norm(n)-1)>.001:raise ValueError('目标或墙面法向无效')
 if scene.get('coarse_depth_only'):raise ValueError('必须先取得真实墙面平面，不能用仅深度粗接近来预测站位')
 if n[0]>-.7 or abs(n[2])>.3:raise ValueError('当前墙面角度不适合本直线站位调整入口')
 heading=math.atan2(-n[1],-n[0]);headings=sorted(set([0.,float(np.clip(heading,-math.radians(8),math.radians(8)))]),key=lambda v:abs(v-heading))
 options=[(0.,0.,0.)]
 for yaw in headings:
  c,s=math.cos(yaw),math.sin(yaw)
  for x in [.495,.475,.515,.455]:
   for y in [.025,-.005,.055]:
    # t - translation = R(yaw) * desired target after turning.
    dx=t[0]-(c*x-s*y);dy=t[1]-(s*x+c*y)
    if math.hypot(dx,dy)>max_distance or abs(dy)>.25:continue
    options.append((float(dx),float(dy),yaw))
 seen=set()
 for p in options:
  key=tuple(round(v,6) for v in p)
  if key in seen:continue
  seen.add(key);h=transformed_scene(scene,*p)
  # Plane clearance along a straight translation is affine: check both ends.
  if min(float(t@(-n)),float((t-np.array([p[0],p[1],0.]))@(-n)))<.32:continue
  yield p,h

def select_goal(state,calibration,scene,urdf,max_distance=.80,report=lambda *a:None):
 attempts=[]
 for pose,h in poses(scene,max_distance):
  report('candidate',pose)
  try:
   error=approach_range_error(h,.02)
   if error:raise ValueError(error)
   plan=prepare(state,calibration,h,urdf,raise_m=.02)
   if not plan.get('command_path_rad') or not plan.get('press_path_rad'):raise ValueError('缺少完整伸手或按压路径')
   checks=[]
   if math.hypot(*pose[:2])>.001 or abs(pose[2])>.001:
    for offset in [( .06,0,0),(-.06,0,0),(0,.06,0),(0,-.06,0),(0,0,math.radians(1.5)),(0,0,-math.radians(1.5))]:
     sample=transformed_scene(h,*offset);error=approach_range_error(sample,.02)
     if error:raise ValueError('停车余量检查：'+error)
     extra=prepare(state,calibration,sample,urdf,raise_m=.02)
     if not extra.get('command_path_rad') or not extra.get('press_path_rad'):raise ValueError('停车余量路径缺失')
     checks.append(list(offset));report('margin',offset)
   return dict(pose=list(pose),predicted_scene=h,predicted_plan=plan,attempts=attempts,margin_samples=checks)
  except ValueError as e:
   attempts.append(dict(pose=list(pose),reason=str(e)));report('rejected',str(e))
 raise ValueError('预规划未找到完整伸手和按压路径；未允许移动。最后原因：'+str(attempts[-1] if attempts else '无候选站位'))


def select_local_goal(state,calibration,scene,urdf,report=lambda *a:None):
 attempts=[]
 # Small translations only, with original yaw retained; do not introduce another turn.
 for dx,dy in [( .08,0),(-.08,0),(0,.08),(0,-.08),(.06,.04),(.06,-.04),(-.06,.04),(-.06,-.04)]:
  h=transformed_scene(scene,dx,dy,0.);report('local_candidate',(dx,dy,0.))
  try:
   t=np.array(scene['target_torso_m']);n=np.array(scene['normal_torso'])
   if min(float(t@(-n)),float((t-[dx,dy,0])@(-n)))<.32:raise ValueError('修正路径距离墙面不足')
   error=approach_range_error(h,.02)
   if error:raise ValueError(error)
   plan=prepare(state,calibration,h,urdf,raise_m=.02)
   if not plan.get('command_path_rad') or not plan.get('press_path_rad'):raise ValueError('修正站位缺少完整路径')
   return dict(pose=[dx,dy,0.],predicted_scene=h,predicted_plan=plan,attempts=attempts)
  except ValueError as e:attempts.append(dict(pose=[dx,dy,0],reason=str(e)));report('local_rejected',str(e))
 raise ValueError('附近8厘米内未找到完整可行路径：'+str(attempts[-1]))

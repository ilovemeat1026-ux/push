"""Offline candidate base poses; every accepted pose must pass the full arm plan."""
from pathlib import Path
import sys,copy,math
import numpy as np
P=Path(__file__).resolve().parent.parent/'GuideBot_wall_target_press_01';sys.path.insert(0,str(P))
from press_contact_planner import prepare

def transformed_scene(scene,dx,dy,yaw):
 c,s=math.cos(yaw),math.sin(yaw);R=np.array([[c,s,0],[-s,c,0],[0,0,1.]])
 out=copy.deepcopy(scene);out['target_torso_m']=(R@(np.array(scene['target_torso_m'])-[dx,dy,0])).tolist();out['normal_torso']=(R@np.array(scene['normal_torso'])).tolist()
 out['hypothetical_base_pose']=[dx,dy,yaw]
 return out

def candidates(scene):
 t=np.array(scene['target_torso_m']);n=np.array(scene['normal_torso']);angle=math.atan2(-n[1],-n[0]);yaw=float(np.clip(angle,-math.radians(8),math.radians(8)))
 # Try minimal translations first. Never assume one nominal stance is reachable.
 lateral=float(np.clip(t[1]-.025,-.20,.20))
 # Right-arm target should be approached in its reachable lateral band.
 poses=[]
 if abs(lateral)>.06:
  poses.extend([(0,lateral,0),(.10,lateral,0),(float(np.clip(t[0]-.495,-.12,.12)),lateral,0)])
 poses.extend([(.02,0,0),(-.02,0,0),(.04,0,0),(0,.02,0),(0,-.02,0),(.02,.02,0),(.02,-.02,0)])
 # Look ahead over the full allowed adjustment range, not just the first few cm.
 nominal_dx=float(np.clip(t[0]-.495,-.12,.12))
 poses.extend([(nominal_dx,0,0),(nominal_dx,float(np.clip(t[1]-.025,-.03,.03)),0)])
 poses.extend([(v,0,0) for v in [.06,.08,.10,.105,.11,.115,.12]])
 if abs(yaw)>math.radians(2):
  poses.extend([(0,0,yaw),(.02,0,yaw),(.04,0,yaw)])
  # Test translation AND heading together; pure-axis searches miss feasible poses.
  # Execution still turns in bounded steps and reobserves before translating.
  poses.extend([(v,0,yaw) for v in [.06,.08,.10,.12]])
  poses.extend([(nominal_dx,float(np.clip(t[1]-.025,-.03,.03)),yaw)])
 # Last options bring targets toward the previously tested central region.
 dx=float(np.clip(t[0]-.48,-.12,.12));dy=float(np.clip(t[1]-.025,-.04,.04));poses.extend([(dx,dy,0),(dx,dy,yaw)])
 # Look ahead to a final reachable stance; native steps remain limited to 12cm.
 far_dx=float(np.clip(t[0]-.495,-.24,.24))
 poses.extend([(far_dx,0,0),(far_dx,0,yaw)])
 poses.extend([(v,0,a) for v in [.14,.16,.18,.20,.22,.24] for a in [0,yaw]])
 seen=set()
 for pose in poses:
  if scene.get('skip_camera_centering',False) and abs(pose[2])>.001:continue
  key=tuple(round(v,5) for v in pose)
  if key in seen or np.linalg.norm(pose[:2])<.001 and abs(pose[2])<.001:continue
  seen.add(key)
  hypothetical=transformed_scene(scene,*pose)
  # Arms-down body must remain outside the wall throughout the small SE(2) move.
  if np.linalg.norm(pose[:2])>.24001 or abs(pose[2])>math.radians(8):continue
  if float(np.array(hypothetical['target_torso_m'])@(-np.array(hypothetical['normal_torso'])))<.32:continue
  yield pose,hypothetical

def approach_range_error(scene,raise_m):
 t=np.asarray(scene['target_torso_m'],float);n=np.asarray(scene['normal_torso'],float)
 if t.shape!=(3,) or n.shape!=(3,) or not np.isfinite(np.r_[t,n]).all() or abs(np.linalg.norm(n)-1)>.001:return '墙面坐标或法向无效'
 # Same target raise and range checks as press_contact_planner -> hover_search_r3.
 up=np.array([0.,0.,raise_m]);up-=n*(up@n);target=t+up
 if n[0]>-.7 or abs(n[2])>.3:return '墙面未正对机器人或不是近似竖直墙面'
 if not .15<target[0]<.57 or abs(target[1])>.3:return '目标不在当前接近测试范围，请收手后调整站位'
 return None

def coarse_approach(scene,calibration=None):
 if scene.get('coarse_depth_only'):
  t=np.asarray(scene['target_torso_m'],float)
  if t.shape!=(3,) or not np.isfinite(t).all() or not .67<t[0]<=2.0 or abs(t[1])>.30:raise ValueError('仅深度粗接近超出使用范围，不能伸手')
  if scene.get('depth_support',0)<30 or not 0<=scene.get('depth_span_m',99)<=.02:raise ValueError('粗接近深度质量不足')
  return dict(adjustment=[min(.30,float(t[0]-.65)),0.,0.],plan=None,attempts=[],hypothetical=True,mode='coarse_approach')
 t=np.asarray(scene['target_torso_m'],float);n=np.asarray(scene['normal_torso'],float)
 if t.shape!=(3,) or n.shape!=(3,) or not np.isfinite(np.r_[t,n]).all():raise ValueError('目标或墙面坐标无效')
 if abs(np.linalg.norm(n)-1)>.001:raise ValueError('墙面法向无效')
 # Only the explicitly far, forward-facing case may move without an arm solution.
 # Near-but-unreachable cases must not creep blindly toward a wall.
 if t[0]<=.57 or t[0]>2.0 or abs(t[1])>.30 or n[0]>-.7 or abs(n[2])>.3:return None
 # Center the observed camera ray horizontally, using calibrated camera rotation.
 # Turn first; translation is always replanned from a fresh observation afterwards.
 if calibration is not None and 'target_camera_m' in scene and not scene.get('skip_camera_centering',False):
  T=np.asarray(calibration['T_torso_from_camera'],float)
  ray=np.asarray(scene['target_camera_m'],float)
  if T.shape!=(4,4) or ray.shape!=(3,) or not np.isfinite(np.r_[T.ravel(),ray]).all():raise ValueError('相机居中标定无效')
  view=T[:3,:3]@ray;optical=T[:3,2]
  error=math.atan2(math.sin(math.atan2(view[1],view[0])-math.atan2(optical[1],optical[0])),math.cos(math.atan2(view[1],view[0])-math.atan2(optical[1],optical[0])))
  if abs(error)>math.radians(3):
   return dict(adjustment=[0.,0.,float(np.clip(error,-math.radians(3),math.radians(3)))],plan=None,attempts=[],hypothetical=True,mode='coarse_center')
 step=min(.30,float(t[0]-.53))
 endpoint=t-np.array([step,0.,0.])
 if min(float(t@(-n)),float(endpoint@(-n)))<.32:return None
 return dict(adjustment=[step,0.,0.],plan=None,attempts=[],hypothetical=True,mode='coarse_approach')

class StanceSearchError(ValueError):
 def __init__(self,message,attempts):super().__init__(message);self.attempts=attempts

def choose(state,calibration,scene,urdf,raise_m=.02,report=lambda *args:None):
 direct=coarse_approach(scene,calibration if calibration else None)
 if direct is not None:
  report(direct['mode'],direct['adjustment']);return direct
 attempts=[]
 for pose,s in [((0.,0.,0.),scene)]+list(candidates(scene)):
  report('candidate',pose)
  try:
   error=approach_range_error(s,raise_m)
   if error:raise ValueError(error)
   plan=prepare(state,calibration,s,urdf,raise_m=raise_m)
   return dict(adjustment=list(pose),plan=plan,attempts=attempts,hypothetical=bool(any(pose)))
  except ValueError as exc:
   attempts.append(dict(adjustment=list(pose),error=str(exc)));report('rejected',str(exc))
 t=scene['target_torso_m']
 raise StanceSearchError(('当前目标：前方%.1f厘米、左侧%.1f厘米；前瞻24厘米/8度内无可行站位。先导航或现场调整到近距离，再使用本微调入口。'%(t[0]*100,t[1]*100))+str(attempts[-1]['error'] if attempts else ''),attempts)

def bounded_step(adjustment):
 dx,dy,yaw=map(float,adjustment)
 if not np.isfinite([dx,dy,yaw]).all():raise ValueError('invalid base adjustment')
 # Sequential heading/translation avoids applying a translation in a stale frame.
 if abs(yaw)>math.radians(1):return [0.,0.,float(np.clip(yaw,-math.radians(3),math.radians(3)))]
 d=math.hypot(dx,dy)
 if d>.30:dx*=.30/d;dy*=.30/d
 return [dx,dy,0.]

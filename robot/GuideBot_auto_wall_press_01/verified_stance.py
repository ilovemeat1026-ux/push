"""Plan a full press before moving; handoff always uses a fresh measured scene."""
import math,time,copy
from collections import Counter
import numpy as np
from stance import transformed_scene,approach_range_error,StanceSearchError
from press_contact_planner import prepare

MAX_TRANSLATION=1.5
MARGIN=.005

def target_raise(scene):
 # This elevator task aims at the selected center, including manual selection.
 return 0.

def validate_scene(scene):
 if scene.get('coarse_depth_only') or scene.get('normal_torso') is None:
  raise ValueError('需要实际墙面法向才能验证最终按压站位；保持停车等待完整测量')
 t=np.asarray(scene['target_torso_m'],float);n=np.asarray(scene['normal_torso'],float)
 if t.shape!=(3,) or n.shape!=(3,) or not np.isfinite(np.r_[t,n]).all() or abs(np.linalg.norm(n)-1)>.001:
  raise ValueError('无效的目标或墙面坐标')
 if not .32<t[0]<=2. or abs(t[1])>.65 or abs(n[2])>.3:
  raise ValueError('目标超出联合站位规划范围：前方0.32～2米、横向±0.65米、近似竖直墙面')
 return t,n

def _generic_candidates(scene,travel_budget=1.5,rotation_budget=math.radians(8)):
 t,n=validate_scene(scene)
 limit=min(MAX_TRANSLATION,max(0.,travel_budget-.06))
 yaw_limit=min(math.radians(8),max(0.,rotation_budget))
 wall_angle=math.atan2(-n[1],-n[0])
 headings=[0.,float(np.clip(wall_angle,-yaw_limit,yaw_limit))]
 headings += [math.radians(v) for v in [4,-4,8,-8,2,-2,6,-6] if abs(math.radians(v))<=yaw_limit+1e-9]
 poses=[];seen=set()
 # Search final right-arm target locations, not unrelated single-axis nudges.
 for yaw in headings:
  if 1e-6<abs(yaw)<=math.radians(1):continue
  c,s=math.cos(yaw),math.sin(yaw)
  for gx in [.50,.48,.46,.52,.44,.54,.42]:
   for gy in [.025,0.,.05,-.025,-.05,.10,-.10,.15,-.15,.20,-.20]:
    dx=float(t[0]-(c*gx-s*gy));dy=float(t[1]-(s*gx+c*gy))
    pose=(dx,dy,float(yaw));key=tuple(round(v,5) for v in pose)
    if key in seen or math.hypot(dx,dy)>limit or abs(dy)>.55 or dx<-.12:continue
    seen.add(key);hyp=transformed_scene(scene,*pose)
    # Translation/turn endpoints and intermediate yaw must maintain body-wall distance.
    safe=True
    for a in np.linspace(0.,yaw,5):
     for u in (0.,1.):
      h=transformed_scene(scene,dx*u,dy*u,float(a))
      if float(np.asarray(h['target_torso_m'])@(-np.asarray(h['normal_torso'])))<.34:safe=False
    if not safe:continue
    score=math.hypot(dx,dy)+.45*abs(yaw)+1.5*abs(yaw-wall_angle)+2.*abs(gx-.50)+2.*abs(gy+(.10 if t[2]<.37 else .15))
    poses.append((score,pose,hyp))
 for _,pose,hyp in sorted(poses,key=lambda r:r[0]):yield pose,hyp

def candidate_poses(scene,travel_budget=1.5,rotation_budget=math.radians(8)):
 t,n=validate_scene(scene)
 # Prefer the actual 2026-12-11 executed arm workspace and wall-relative heading.
 desired_angle=math.atan2(.13113960526305093,.9880039474713455)
 yaw=math.atan2(-n[1],-n[0])-desired_angle
 limit=min(math.radians(8),max(0.,rotation_budget))
 if abs(yaw)<=limit:
  headings=[yaw] if abs(yaw)>math.radians(1) else [0.]
  for gx,gy in [(.4676,-.05),(.4876,.0378),(.4776,.0378),(.4976,.0378),(.4876,.0178),(.4876,.0578),(.4676,.0378),(.5076,.0378)]:
   for a in headings:
    c,ss=math.cos(a),math.sin(a);dx=float(t[0]-(c*gx-ss*gy));dy=float(t[1]-(ss*gx+c*gy))
    if math.hypot(dx,dy)>min(1.5,travel_budget-.06) or abs(dy)>.55 or dx<-.12:continue
    h=transformed_scene(scene,dx,dy,a)
    if float(np.asarray(h['target_torso_m'])@(-np.asarray(h['normal_torso'])))<.34:continue
    yield (dx,dy,a),h
 yield from _generic_candidates(scene,travel_budget,rotation_budget)

def _full_plan(state,c,scene,urdf,raise_m):
 error=approach_range_error(scene,raise_m)
 if error:raise ValueError(error)
 plan=prepare(state,c,scene,urdf,raise_m=raise_m)
 if not plan.get('command_path_rad') or len(plan.get('press_path_rad',[]))<2 or not plan.get('contact_motion_enabled'):
  raise ValueError('完整抬手/按压路径缺失')
 return plan

def choose_verified(state,calibration,scene,urdf,report=lambda *a:None,travel_budget=1.5,rotation_budget=math.radians(8),max_seconds=180.):
 validate_scene(scene);raise_m=target_raise(scene);attempts=[];begin=time.monotonic()
 # Actual position first: no use of a hypothetical plan for handoff.
 try:
  plan=_full_plan(state,calibration,scene,urdf,raise_m)
  return dict(adjustment=[0.,0.,0.],plan=plan,attempts=[],hypothetical=False,mode='measured_verified',raise_m=raise_m)
 except ValueError as exc:attempts.append(dict(adjustment=[0.,0.,0.],error=str(exc)))
 for pose,hyp in candidate_poses(scene,travel_budget,rotation_budget):
  if time.monotonic()-begin>max_seconds:break
  report('candidate',pose)
  try:
   plan=_full_plan(state,calibration,hyp,urdf,raise_m)
   # Reserve 5mm in both horizontal dimensions; this is model tolerance, not calibrated physical accuracy.
   for dx,dy in [(MARGIN,0),(-MARGIN,0),(0,MARGIN),(0,-MARGIN)]:
    _full_plan(state,calibration,transformed_scene(hyp,dx,dy,0.),urdf,raise_m)
   return dict(adjustment=list(pose),plan=plan,attempts=attempts,hypothetical=True,mode='verified_stance',raise_m=raise_m,
      expected_target_torso_m=hyp['target_torso_m'],model_margin_m=MARGIN)
  except ValueError as exc:
   attempts.append(dict(adjustment=list(pose),error=str(exc)));report('rejected',str(exc))
 counts=Counter(a['error'] for a in attempts)
 raise StanceSearchError('完整按压站位未通过；已检查%d个候选；主要原因：%s。未授权底盘靠近。'%(len(attempts),str(counts.most_common(3))),attempts)

def movement_request(result,scene):
 """Turn and remeasure first; translate continuously only towards a verified endpoint."""
 if not result.get('hypothetical') or result.get('mode')!='verified_stance' or not result.get('plan'):
  raise ValueError('移动必须绑定已验证的最终按压站位')
 dx,dy,yaw=result['adjustment']
 if abs(yaw)>math.radians(1):
  return dict(step=[0.,0.,float(np.clip(yaw,-math.radians(3),math.radians(3)))],continuous=False)
 if math.hypot(dx,dy)<.008:raise ValueError('仅毫米级偏移仍无直接解；不反复触发步态，请检查标定或目标')
 # Subdegree final heading cannot be silently dropped from an accepted press plan.
 if abs(yaw)>1e-6:raise ValueError('候选存在尚未执行的朝向偏移，需要重新规划')
 goal=np.asarray(scene['target_torso_m'])-np.array([dx,dy,0.])
 return dict(step=[dx,dy,0.],continuous=True,target_goal_forward_m=float(goal[0]),target_goal_lateral_m=float(goal[1]),
   initial_target_forward_m=float(scene['target_torso_m'][0]),initial_target_lateral_m=float(scene['target_torso_m'][1]))

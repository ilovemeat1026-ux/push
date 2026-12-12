from pathlib import Path
import sys,json,hashlib,numpy as np
from scipy.optimize import least_squares
from scipy.spatial import ConvexHull
H=Path(__file__).resolve().parent.parent/'GuideBot_wall_target_reach_01';sys.path.insert(0,str(H))
from contact_hover_search import prepare as hover_plan,G,RightArm,screen_path,position
from gravity_model import parameters

def _prepare(state,calibration,scene,urdf,raise_m=.02,yaw_pref=.12,transit_elbow=.65):
 if not 0<=raise_m<=.03:raise ValueError('本次上移范围0～3厘米')
 scene=dict(scene);n=np.array(scene['normal_torso']);up=np.array([0.,0.,raise_m]);up-=n*(up@n);scene['original_target_torso_m']=scene['target_torso_m'];scene['target_torso_m']=(np.array(scene['target_torso_m'])+up).tolist();scene['manual_raise_m']=raise_m
 profile_path=Path(__file__).with_name('contact_gap_profile.json');profile=None;offset=0.
 if profile_path.exists():
  profile=json.loads(profile_path.read_text());offset=float(profile['clearance_offset_m'])
  if profile.get('schema_version')!=1 or profile.get('tool')!='original_rubber_hand' or not np.isfinite(offset) or not 0<=offset<=.03:raise ValueError('接触补偿配置无效')
  digest=hashlib.sha256(json.dumps(calibration,sort_keys=True,separators=(',',':')).encode()).hexdigest()
  if digest!=profile['calibration_sha256']:raise ValueError('相机标定已变化，需要重新验证接触补偿')
  if np.dot(n,np.asarray(profile['reference_normal_torso']))<.95:raise ValueError('墙面方向已超出接触补偿适用范围')
  if abs(scene['target_torso_m'][2]-profile['reference_target_torso_m'][2])>.08:raise ValueError('目标高度已超出本次接触补偿适用范围')
 p=hover_plan(state,calibration,scene,urdf,yaw_pref=yaw_pref,transit_elbow=transit_elbow);p["hover_yaw_pref_rad"]=yaw_pref;m=RightArm(urdf);last=np.array(p['command_path_rad'][-1]);q0=last[5:];start=np.array(p['hover_goal_torso_m']);target=np.array(scene['target_torso_m']);axes=[0,1,2,3];lo=np.array([-1.60,-.7,-.35,-.85]);hi=np.array([.4,.15,.23,1.50]);seed=q0[axes].copy()
 mesh=G/'official_mesh/right_wrist_roll_rubber_hand.STL';raw=mesh.read_bytes();verts=np.frombuffer(raw,dtype=np.dtype([('n','<f4',(3,)),('v','<f4',(3,3)),('a','<u2')]),offset=84)['v'].reshape(-1,3);verts=np.unique(verts,axis=0);support=verts[ConvexHull(verts).vertices].astype(float)
 if len(support)>2000:raise ValueError('手部支撑模型过大，未生成试按路径')
 def clearance(q):
  T=m.fk(q);return float(np.min((support@T[:3,:3].T+T[:3,3]-target)@n))+offset
 press=[last.tolist()];travel=0.;gap=clearance(q0)
 # Search only as far as current modeled wall gap requires; never a fixed 10cm stroke.
 search_distance=max(.001,float(np.ceil((gap+.04)*1000)/1000))
 if search_distance>.30:raise ValueError('墙面超出本次有限规划范围，请调整站位；不执行盲目前伸')
 distance=0.;step_m=.001
 while distance<search_distance-1e-9:
  proposed=min(search_distance,distance+step_m);goal=start-n*proposed
  def pose(x):
   q=q0.copy();q[axes]=x;return q
  # Continuation in a local trust region prevents switching inverse-kinematics branches.
  local_lo=np.maximum(lo,seed-.05);local_hi=np.minimum(hi,seed+.05)
  fit=least_squares(lambda x:np.r_[(position(m,pose(x))-goal)*1000,(x-seed)*.1],np.clip(seed,local_lo+1e-9,local_hi-1e-9),bounds=(local_lo,local_hi),max_nfev=150)
  q=pose(fit.x)
  if np.linalg.norm(position(m,q)-goal)>.0005:
   if step_m>.0001251:step_m/=2;continue
   raise ValueError('连续小步试按在当前关节范围内不可达；未跳变到另一逆解')
  distance=proposed
  row=last.copy();row[5:]=q
  before=np.array(press[-1]);count=max(1,int(np.ceil(max(abs(row-before))/.01)))
  if count>6:raise ValueError('试按连续性检查失败，未生成路径')
  done=False
  for t in np.linspace(0,1,count+1)[1:]:
   middle=before+(row-before)*t;middle_gap=clearance(middle[5:])
   if middle_gap<-.003:raise ValueError('试按模型提前穿过墙面，未生成路径')
   press.append(middle.tolist());gap=middle_gap
   if gap<=-.002:done=True;break
  seed=fit.x;travel=float(distance);step_m=min(.001,step_m*2)
  if done:break
 if gap>-.002:raise ValueError('当前姿态无法到达模型墙面接近点，请调整站位；不执行未完成路径')
 if len(press)>512:raise ValueError('接触路径过长，请调整站位')
 screen_path(m,press)
 p.update(schema_version=7,contact_motion_enabled=True,press_path_rad=press,press_max_travel_m=travel,predicted_mesh_end_gap_m=gap,press_expected_model_contact=gap<=0,press_contact_guard=dict(extra_joint_error_rad=.02,torque_change_nm=1.0,mesh_min_gap_m=-.005),support_points=support.tolist(),press_endpoint_policy="modeled_wall_2mm_stroke_or_earlier_resistance",press_search_distance_m=search_distance)
 p['gravity_contact_model']=parameters(urdf,-9.80665*np.array(p['model_plan']['floor_reference']['torso_rotation_to_gravity'])[2])
 p['contact_policy_version']='observed_gap_bounded_surface_stroke_v2'
 p['contact_clearance_offset_m']=offset
 p['contact_gap_profile']=profile
 p['predicted_raw_mesh_end_gap_m']=gap-offset
 return p

_LAST_PREF=.12
def prepare(state,calibration,scene,urdf,raise_m=.02):
 global _LAST_PREF
 errors=[];seen=set()
 for pref in [_LAST_PREF,.12,0.,-.12,-.25,.22]:
  if pref in seen:continue
  seen.add(pref)
  try:
   plan=_prepare(state,calibration,scene,urdf,raise_m,pref);_LAST_PREF=pref;return plan
  except ValueError as e:errors.append((pref,str(e)))
 raise ValueError('接近姿态候选全部失败：'+str(errors))

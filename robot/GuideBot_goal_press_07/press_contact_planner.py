from pathlib import Path
import sys,numpy as np
from scipy.optimize import least_squares
from scipy.spatial import ConvexHull
H=Path(__file__).resolve().parent.parent/'GuideBot_wall_target_reach_01';sys.path.insert(0,str(H))
from hover_search_r3 import prepare as hover_plan,G,RightArm,screen_path,position
from gravity_model import parameters

def prepare(state,calibration,scene,urdf,raise_m=.02):
 if not 0<=raise_m<=.03:raise ValueError('本次上移范围0～3厘米')
 scene=dict(scene);n=np.array(scene['normal_torso']);up=np.array([0.,0.,raise_m]);up-=n*(up@n);scene['original_target_torso_m']=scene['target_torso_m'];scene['target_torso_m']=(np.array(scene['target_torso_m'])+up).tolist();scene['manual_raise_m']=raise_m
 p=hover_plan(state,calibration,scene,urdf);m=RightArm(urdf);last=np.array(p['command_path_rad'][-1]);q0=last[5:];start=np.array(p['hover_goal_torso_m']);target=np.array(scene['target_torso_m']);axes=[0,1,2,3];lo=np.array([-1.60,-.7,-.35,-.85]);hi=np.array([.4,.15,.23,1.50]);seed=q0[axes].copy()
 mesh=G/'official_mesh/right_wrist_roll_rubber_hand.STL';raw=mesh.read_bytes();verts=np.frombuffer(raw,dtype=np.dtype([('n','<f4',(3,)),('v','<f4',(3,3)),('a','<u2')]),offset=84)['v'].reshape(-1,3);verts=np.unique(verts,axis=0);support=verts[ConvexHull(verts).vertices].astype(float)
 if len(support)>2000:raise ValueError('手部支撑模型过大，未生成试按路径')
 def clearance(q):
  T=m.fk(q);return float(np.min((support@T[:3,:3].T+T[:3,3]-target)@n))
 press=[last.tolist()];travel=0.;gap=clearance(q0)
 # Search only as far as current modeled wall gap requires; never a fixed 10cm stroke.
 search_distance=max(.001,float(np.ceil((gap+.04)*1000)/1000))
 if search_distance>.30:raise ValueError('墙面超出本次有限规划范围，请调整站位；不执行盲目前伸')
 for distance in np.arange(.001,search_distance+.0001,.001):
  goal=start-n*distance
  def pose(x):
   q=q0.copy();q[axes]=x;return q
  fit=least_squares(lambda x:np.r_[(position(m,pose(x))-goal)*1000,(x-seed)*.1],seed,bounds=(lo,hi),max_nfev=150)
  q=pose(fit.x)
  if np.linalg.norm(position(m,q)-goal)>.001:raise ValueError('试按路径在当前关节范围内不可达')
  row=last.copy();row[5:]=q
  before=np.array(press[-1]);count=max(1,int(np.ceil(max(abs(row-before))/.01)))
  if count>20:raise ValueError('试按逆解变化过大，未生成路径')
  done=False
  for t in np.linspace(0,1,count+1)[1:]:
   middle=before+(row-before)*t;middle_gap=clearance(middle[5:])
   if middle_gap<-.003:raise ValueError('试按模型提前穿过墙面，未生成路径')
   press.append(middle.tolist());gap=middle_gap
   if gap<=-.002:done=True;break
  seed=fit.x;travel=float(distance)
  if done:break
 if gap>-.002:raise ValueError('当前姿态无法到达模型墙面接近点，请调整站位；不执行未完成路径')
 if len(press)>512:raise ValueError('接触路径过长，请调整站位')
 screen_path(m,press)
 p.update(schema_version=7,contact_motion_enabled=True,press_path_rad=press,press_max_travel_m=travel,predicted_mesh_end_gap_m=gap,press_expected_model_contact=gap<=0,press_contact_guard=dict(extra_joint_error_rad=.02,torque_change_nm=1.0,mesh_min_gap_m=-.005),support_points=support.tolist(),press_endpoint_policy="modeled_wall_2mm_stroke_or_earlier_resistance",press_search_distance_m=search_distance)
 p['gravity_contact_model']=parameters(urdf,-9.80665*np.array(p['model_plan']['floor_reference']['torso_rotation_to_gravity'])[2])
 p['contact_policy_version']='bounded_surface_stroke_v1'
 return p

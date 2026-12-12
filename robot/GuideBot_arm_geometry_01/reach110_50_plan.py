"""20cm horizontal virtual-endpoint reach. Offline only; no hardware interfaces."""
import numpy as np
from scipy.optimize import least_squares
from kinematics import rotation
OFFSET=np.array([.25210291,.03624404,.00813735])
ACTIVE=[0,1,2,3]
LOW=np.array([-1.10,-.70,-.35,-.85])
HIGH=np.array([.35,.15,.23,1.00])

def position(model,q):
 T=model.fk(q);return T[:3,3]+T[:3,:3]@OFFSET

def reach_plan(model,initial,floor,distance=.20):
 q=np.asarray(initial,float)
 if q.shape!=(5,) or not np.isfinite(q).all() or np.any(q<model.low) or np.any(q>model.high):raise ValueError('初始关节数据无效')
 if not np.isclose(distance,.20):raise ValueError('本入口只接受已检查的20厘米目标')
 lo=np.maximum(LOW,model.low[ACTIVE]);hi=np.minimum(HIGH,model.high[ACTIVE])
 # Position in torso coordinates; not a world height or a calibrated physical TCP.
 R=np.array(floor['torso_rotation_to_gravity']);h=floor['torso_floor_height_m']
 start=np.array([.30,-.20,0.]);end=start+np.array([distance,0,0]);previous=np.array([.01,-.29,-.285,-.67]);points=[]
 for target in np.linspace(start,end,81):
  target[2]=(1.10-h-R[2,0]*target[0]-R[2,1]*target[1])/R[2,2]
  def pose(x):
   v=q.copy();v[ACTIVE]=x;return v
  def residual(x):return np.r_[(position(model,pose(x))-target)*1000,(x-previous)*1.]
  fit=least_squares(residual,previous,bounds=(lo,hi),gtol=1e-11,xtol=1e-11,ftol=1e-11)
  solved=pose(fit.x);error=np.linalg.norm(position(model,solved)-target)
  if error>.0005:raise ValueError('20厘米水平路径不可达，未生成动作')
  if points and np.max(np.abs(solved-np.array(points[-1]['q_rad'])))>.08:raise ValueError('逆解不连续，未生成动作')
  points.append(dict(q_rad=solved.tolist(),target_torso_m=target.tolist(),model_residual_m=float(error)));previous=fit.x
 return dict(reference_frame='torso_link',virtual_endpoint_offset_m=OFFSET.tolist(),distance_m=distance,model_only=True,tcp_calibrated=False,estimated_floor_target_m=1.10,final_forward_coordinate_m=.50,endpoint='official_rubber_hand_front_vertex_patch_median_unverified_on_glove',floor_reference=floor,points=points)

def prepare_reach(state,model,urdf):
 slots=[15,16,17,18,19,22,23,24,25,26]
 if state['mode_pr']!=0:raise ValueError('必须为PR模式')
 q=np.array([state['motor_slots'][i]['q'] for i in slots],float)
 if not np.isfinite(q).all() or any(state['motor_slots'][i]['mode']!=1 for i in slots):raise ValueError('关节反馈无效')
 # This entry explicitly starts with the arm at rest, not while another controller holds it.
 if not (.10<q[5]<.40 and -.45<q[6]<-.15 and .60<q[8]<.95 and abs(q[7])<.20 and abs(q[9])<.15):raise ValueError('请先正常收回右臂；当前不是预期垂手起点')
 from floor_reference import estimate_floor
 floor=estimate_floor(urdf,state)
 plan=reach_plan(model,q[5:],floor);fold=q.copy();fold[5:]=plan['points'][0]['q_rad']
 stage=q.copy();stage[[5,6,7]]=fold[[5,6,7]];stage[6]=-.55
 folded_out=stage.copy();folded_out[8]=fold[8]
 path=[q.tolist()]
 # Shoulder/side first, then fold elbow to raise hand. No instant transition to folded pose.
 for target in [stage,folded_out,fold]:
  base=np.array(path[-1]);n=max(1,int(np.ceil(np.max(np.abs(target-base))/.035)))
  path.extend((base+(target-base)*t).tolist() for t in np.linspace(0,1,n+1)[1:])
 raised=len(path)-1
 for p in plan['points'][1:]:
  full=fold.copy();full[5:]=p['q_rad'];path.append(full.tolist())
 arr=np.array(path)
 if np.max(np.abs(np.diff(arr,axis=0)))>.035001:raise ValueError('路径分段过大')
 from reach_clearance import screen_path
 clearance=screen_path(model,path)
 return dict(clearance_screen=clearance,schema_version=4,sdk_joint_indices=slots,command_path_rad=path,raised_index=raised,model_plan=plan,contact_motion_enabled=False,original_snapshot=state)

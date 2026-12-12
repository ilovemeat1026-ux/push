"""Target-driven, whole-hand clearance hover planning. No robot I/O."""
from pathlib import Path
import sys,itertools,numpy as np
from scipy.optimize import least_squares
G=Path(__file__).resolve().parent.parent/'GuideBot_arm_geometry_01';sys.path.insert(0,str(G))
from kinematics import RightArm
from reach110_50_plan import prepare_reach,position
from reach_clearance import screen_path,BOUNDS
SIGNS=np.array(list(itertools.product([-1,1],repeat=3)))
HLO=np.array(BOUNDS['hand']['low'])-.015;HHI=np.array(BOUNDS['hand']['high'])+.015
HAND=SIGNS*((HHI-HLO)/2)+(HHI+HLO)/2

def gap(model,q,target,normal):
 T=model.fk(np.array(q)[-5:]);v=HAND@T[:3,:3].T+T[:3,3];return float(np.min((v-target)@normal))
def prepare(state,calibration,scene,urdf,yaw_pref=.12,transit_elbow=.65):
 if not calibration.get('usable_for_conversion'):raise ValueError('相机到机身转换未通过验证')
 model=RightArm(urdf);base=prepare_reach(state,model,urdf);path=base['command_path_rad'][:base['raised_index']+1];first=np.array(path[-1]);q0=first[5:];axes=[0,1,2,3]
 target=np.array(scene['target_torso_m'],float);normal=np.array(scene['normal_torso'],float)
 if target.shape!=(3,) or normal.shape!=(3,) or not np.isfinite(np.r_[target,normal]).all() or abs(np.linalg.norm(normal)-1)>.001:raise ValueError('墙面坐标或法向无效')
 if normal[0]>-.7 or abs(normal[2])>.3:raise ValueError('墙面未正对机器人或不是近似竖直墙面')
 if not .15<target[0]<.57 or abs(target[1])>.3:raise ValueError('目标不在当前接近测试范围，请收手后调整站位')
 lo=np.array([-1.35,-.70,-.35,-.85]);hi=np.array([.40,.15,.23,1.00]);retreat=.05;seed=np.clip(q0[axes],lo+1e-7,hi-1e-7)
 for _ in range(16):
  if retreat>.16:raise ValueError("当前关节范围内找不到可靠墙前停靠点，请调整站位")
  goal=target+retreat*normal
  def pose(x):
   q=q0.copy();q[axes]=x;return q
  fit=least_squares(lambda x:np.r_[(position(model,pose(x))-goal)*1000,(x[2]-yaw_pref)*1.],seed,bounds=(lo,hi),max_nfev=200,gtol=1e-10)
  q=pose(fit.x)
  if np.linalg.norm(position(model,q)-goal)>.001:
   retreat+=.01;seed=fit.x
   continue
  clearance=gap(model,q,target,normal)
  if clearance>=.0495:break
  retreat+=.051-clearance;seed=fit.x
  if retreat>.16:raise ValueError('手部模型需要过大退让，未生成动作')
 else:raise ValueError('无法得到可靠的墙前间隙')
 full=first.copy();full[5:]=q
 # Lift through a model-checked high pose before moving sideways across the front.
 outward=first.copy();outward[6]=-.65
 opened=outward.copy();opened[8]=transit_elbow
 high=opened.copy();high[5]=-.99
 via=high.copy();via[6]=-.44;via[7]=.10
 for endpoint in [full]:
  start=np.array(path[-1]);steps=max(1,int(np.ceil(max(abs(endpoint-start))/.025)))
  path.extend((start+(endpoint-start)*t).tolist() for t in np.linspace(0,1,steps+1)[1:])
 body=screen_path(model,path);minimum=10.
 for a,b in zip(path,path[1:]):
  a=np.array(a);b=np.array(b);n=max(1,int(np.ceil(max(abs(b-a))/.01)))
  for t in np.linspace(0,1,n+1):minimum=min(minimum,gap(model,a+(b-a)*t,target,normal))
 if minimum<.025:raise ValueError('途中手部包围盒离墙不足2.5厘米，拒绝动作；请收手后调整站位')
 return dict(base,schema_version=6,command_path_rad=path,scene=scene,contact_motion_enabled=False,hover_goal_torso_m=goal.tolist(),estimated_hand_box_gap_m=clearance,min_path_hand_box_gap_m=minimum,body_screen=body,wall_guard=dict(origins=[o.reshape(-1).tolist() for o in model.origins],axes=[a.tolist() for a in model.axes],corners=HAND.tolist()),official_hand_contact_point_unverified=True)

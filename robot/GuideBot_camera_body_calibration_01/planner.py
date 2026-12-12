from pathlib import Path
import sys,numpy as np
from scipy.optimize import least_squares
GEOMETRY=Path(__file__).resolve().parent.parent/'GuideBot_arm_geometry_01'
sys.path.insert(0,str(GEOMETRY))
from kinematics import RightArm
from reach110_50_plan import prepare_reach,position
from reach_clearance import screen_path

def prepare(state,urdf):
 m=RightArm(urdf);base=prepare_reach(state,m,urdf);path=base['command_path_rad'][:base['raised_index']+1];fold=np.array(path[-1]);R=np.array(base['model_plan']['floor_reference']['torso_rotation_to_gravity']);h=base['model_plan']['floor_reference']['torso_floor_height_m']
 # Empty-space poses vary all three position directions and wrist orientation.
 specs=[(.40,-.16,1.12,-.20),(.46,-.17,1.12,-.10),(.40,-.21,1.17,-.26),(.43,-.18,1.07,-.08),(.36,-.20,1.13,-.25),(.45,-.22,1.16,-.22),(.39,-.16,1.18,-.14),(.47,-.18,1.09,-.13),(.40,-.24,1.10,-.30),(.43,-.17,1.18,-.12),(.37,-.19,1.08,-.20),(.46,-.22,1.07,-.26),(.40,-.20,1.15,-.08),(.45,-.16,1.15,-.20),(.38,-.22,1.17,-.26),(.44,-.21,1.10,-.10),(.42,-.19,1.06,-.18),(.41,-.23,1.14,-.29),(.45,-.18,1.18,-.06),(.38,-.17,1.11,-.22)]
 captures=[];prev=fold[5:].copy();axes=[0,1,2,3];lo=np.array([-1.35,-.70,-.35,-.85]);hi=np.array([.35,.15,.23,1.00])
 for x,y,height,yaw in specs:
  y+=.11;yaw=float(np.clip(yaw+.30,-.02,.20));height=1.24+(height-1.12)*.5
  goal=np.array([x,y,(height-h-R[2,0]*x-R[2,1]*y)/R[2,2]])
  def pose(v):
   q=prev.copy();q[axes]=v;return q
  fit=least_squares(lambda v:np.r_[(position(m,pose(v))-goal)*1000,(v[2]-yaw)*8],prev[axes],bounds=(lo,hi),max_nfev=150)
  q=pose(fit.x)
  if np.linalg.norm(position(m,q)-goal)>.001:continue
  full=fold.copy();full[5:]=q;start=np.array(path[-1]);n=max(1,int(np.ceil(max(abs(full-start))/.03)));segment=[(start+(full-start)*t).tolist() for t in np.linspace(0,1,n+1)]
  try:screen_path(m,segment)
  except ValueError:continue
  path.extend(segment[1:]);captures.append(len(path)-1);prev=q
  if len(captures)==16:break
 if len(captures)<14:raise ValueError('可用的多方向空载姿态不足，未生成动作')
 return dict(base,schema_version=5,command_path_rad=path,capture_indices=captures,contact_motion_enabled=False)

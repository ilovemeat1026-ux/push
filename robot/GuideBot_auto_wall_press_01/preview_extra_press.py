"""Offline IK-only 30mm append preview; output is deliberately NOT an executable plan."""
from pathlib import Path
import argparse,json,sys
import numpy as np
from scipy.optimize import least_squares
ROOT=Path(__file__).resolve().parent
sys.path.insert(0,str(ROOT.parent/'GuideBot_wall_target_press_01'))
from press_endpoint_planner_r2 import RightArm,position

def preview(plan,urdf):
 model=RightArm(urdf);q=np.asarray(plan['press_path_rad'][-1][5:],float);target=np.array(plan['scene']['target_torso_m']);normal=np.array(plan['scene']['normal_torso']);support=np.array(plan['support_points']);start=position(model,q);seed=q[:4].copy();rows=[];blocked=[]
 for mm in range(1,31):
  goal=start-normal*(mm/1000.)
  def pose(x):return np.r_[x,q[4]]
  fit=least_squares(lambda x:np.r_[(position(model,pose(x))-goal)*1000,(x-seed)*.1],seed,bounds=([-1.60,-.7,-.35,-.85],[.4,.15,.23,1.50]),max_nfev=150)
  row=pose(fit.x);residual=float(np.linalg.norm(position(model,row)-goal));T=model.fk(row);gap=float(np.min((support@T[:3,:3].T+T[:3,3]-target)@normal))
  rows.append(dict(extra_mm=mm,model_gap_m=gap,ik_residual_m=residual))
  if gap<-.005 and 'wall_model_conflict' not in blocked:blocked.append('wall_model_conflict')
  if residual>.001:
   blocked.append('unreachable');break
  seed=fit.x
 return dict(schema_version='offline_preview_only',requested_extra_mm=30,motor_commands_sent=0,executable=False,blockers=blocked,samples=rows)

def main():
 p=argparse.ArgumentParser();p.add_argument('plan',type=Path);p.add_argument('--out',type=Path,required=True);args=p.parse_args()
 urdf=ROOT.parent/'GuideBot_elevator_call_01/assets/kinematics/g1_23dof.urdf';result=preview(json.loads(args.plan.read_text()),urdf);args.out.write_text(json.dumps(result,ensure_ascii=False,indent=2));print(json.dumps(dict(executable=False,requested_extra_mm=30,blockers=result['blockers'],last_sample=result['samples'][-1],motor_commands_sent=0),ensure_ascii=False))
if __name__=='__main__':main()

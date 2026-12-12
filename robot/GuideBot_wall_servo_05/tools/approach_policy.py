"""Bounded visual approach policy. No SDK, IPC, or contact command."""
import numpy as np
RANGES=np.array([.35,.175,.60])
SLOTS=[5,6,8]
class Approach:
 def __init__(self,mapping,command_center):
  self.center=np.asarray(command_center,float)[SLOTS];self.steps=0;self.previous=None;self.bad_direction=0;self.progress=[]
  evidence=mapping['evidence']
  self.J=np.asarray(mapping['command_jacobian_m_per_rad'],float) if mapping.get('model_type')=='moving_measured_fit' else np.column_stack([np.asarray(e['relative_dp_m'],float)/a for e,a in zip(evidence,[.04,.02,.02])])
  if self.J.shape!=(3,3) or not np.isfinite(self.J).all() or np.linalg.cond(self.J)>40:raise ValueError('原始命令—视觉映射无效')
 def update_model(self,point,command):
  point=np.asarray(point,float);command=np.asarray(command,float)[SLOTS]
  if self.previous is not None:
   old_point,old_command=self.previous;dp=point-old_point;dq=command-old_command
   if np.linalg.norm(dq)>.005 and .0015<np.linalg.norm(dp)<.025:
    residual=dp-self.J@dq;correction=np.outer(residual,dq)/(dq@dq)
    norm=np.linalg.norm(correction);limit=np.linalg.norm(self.J)*.2
    candidate=self.J+correction*min(1.,limit/max(norm,1e-9))
    if np.linalg.cond(candidate)<40:self.J=candidate
  self.previous=(point.copy(),command.copy())
 def plan(self,finger,target,normal,command,max_step_m=.004):
  if not np.isfinite(max_step_m) or not .0005<=max_step_m<=.004:raise ValueError('小步长度无效')
  finger=np.asarray(finger,float);target=np.asarray(target,float);n=np.asarray(normal,float);command=np.asarray(command,float)[SLOTS]
  if any(x.shape!=(3,) or not np.isfinite(x).all() for x in [finger,target,n,command]):raise ValueError('非有限或无效观测')
  n=n/np.linalg.norm(n);gap=float((finger-target)@n)
  if gap<.025:raise ValueError('已进入墙前2.5厘米保护区，停止前推')
  tangent=(np.eye(3)-np.outer(n,n))@(target-finger);distance=float(np.linalg.norm(tangent))
  if distance<=.004 and abs(gap-.04)<=.004:return dict(done=True,tangent_m=distance,gap_m=gap)
  if self.steps>=70:raise ValueError('闭环达到70步上限，尚未到达悬停位置')
  # Resolve tangential alignment first; then approach the 4cm hover surface.
  if distance>.005:
   P=np.eye(3)-np.outer(n,n);error=tangent;J=P@self.J;phase='align'
  else:
   P=np.eye(3);error=target+n*.04-finger;J=self.J;phase='approach'
  self.progress.append((phase,float(np.linalg.norm(error))))
  if len(self.progress)>=9 and all(p==phase for p,e in self.progress[-9:]):
   if min(e for p,e in self.progress[-3:])>self.progress[-9][1]-.002:
    raise ValueError('连续8步没有可靠接近目标，停止继续尝试')
  desired=error*min(1.,max_step_m/max(np.linalg.norm(error),1e-9))
  damping=.012;dq=J.T@np.linalg.solve(J@J.T+np.eye(3)*damping*damping,desired)
  dq*=min(1.,.03/max(np.max(np.abs(dq)),1e-9))
  # Clip at the independently enforced native envelope; do not keep pushing a limit.
  lower=self.center-RANGES;upper=self.center+RANGES;lower[2]=max(lower[2],np.deg2rad(10.))
  dq=np.clip(command+dq,lower,upper)-command
  if np.max(np.abs(dq))<.001:raise ValueError('当前姿势/关节范围无法继续接近，需调整粗站位或预备姿势')
  # Stay outside the wall guard even in the model prediction. Measurement rechecks follow every step.
  predicted=finger+self.J@dq
  if (predicted-target)@n<.03:raise ValueError('预测下一步会侵入墙前保护距离')
  self.steps+=1
  return dict(done=False,dq=dq.tolist(),phase=phase,tangent_m=distance,gap_m=gap,step=self.steps)

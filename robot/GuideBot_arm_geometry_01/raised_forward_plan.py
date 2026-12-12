"""Independent raised-arm model path, no hardware I/O."""
import numpy as np
from scipy.optimize import least_squares
def raised_forward_plan(model,q,distance=.05):
  self=model
  offset=[.20,0,0]
  q=np.asarray(q,float)
  if q.shape!=(5,) or not np.isfinite(q).all() or np.any(q<self.low) or np.any(q>self.high):raise ValueError('Initial angles outside model limits')
  if not 0<distance<=.05:raise ValueError('Raised probe supports <=5cm')
  offset=np.zeros(3) if offset is None else np.asarray(offset,float)
  if offset.shape!=(3,) or not np.isfinite(offset).all() or np.linalg.norm(offset)>.30:raise ValueError('Invalid virtual endpoint')
  def position(q):
   T=self.fk(q);return T[:3,3]+T[:3,:3]@offset
  initial=position(q);previous=q.copy();points=[]
  # Restrict to the three previously tested axes. Yaw/roll remain fixed.
  slots=[0,1,3];envelope=np.array([.45,.08,.50]);low=np.maximum(self.low[slots],q[slots]-envelope);high=np.minimum(self.high[slots],q[slots]+envelope)
  low[2]=max(low[2],np.deg2rad(10));high[2]=min(high[2],np.deg2rad(110))
  for t in np.linspace(0,1,11):
   target=initial+np.array([distance*t,0,0])
   def pose(x):
    result=q.copy();result[slots]=x;return result
   def residual(x):return np.r_[(position(pose(x))-target)*1000,(x-previous[slots])*.05]
   result=least_squares(residual,previous[slots],bounds=(low,high),xtol=1e-12,ftol=1e-12,gtol=1e-12)
   solved=pose(result.x);error=np.linalg.norm(position(solved)-target)
   if error>.001:raise ValueError('Target cannot be reached within tested-axis envelope')
   points.append(dict(q_rad=solved.tolist(),target_torso_m=target.tolist(),model_residual_m=float(error)));previous=solved
  return dict(reference_frame='torso_link',target_frame=self.end_link,virtual_endpoint_offset_m=offset.tolist(),distance_m=distance,model_only=True,tcp_calibrated=False,hardware_mapping_verified=False,motor_commands_sent=0,points=points)

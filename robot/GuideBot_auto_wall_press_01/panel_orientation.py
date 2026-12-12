"""Fixed panel orientation per session, propagated by measured base yaw."""
import math
class PanelOrientation:
 def __init__(self):self.normal=None
 def apply(self,scene):
  out=dict(scene);raw=list(scene['normal_torso']);length=math.sqrt(sum(x*x for x in raw))
  if not all(math.isfinite(x) for x in raw) or abs(length-1)>.001:raise ValueError('面板方向无效')
  if self.normal is None:self.normal=raw
  dot=max(-1.,min(1.,sum(a*b for a,b in zip(raw,self.normal))))
  if math.acos(dot)>math.radians(15):raise ValueError('面板方向相对里程计预测偏差超过15度，需重新确认目标或相机')
  out['measured_normal_torso']=raw;out['normal_torso']=list(self.normal);out['normal_source']='fixed_panel_with_measured_yaw'
  return out
 def rotate(self,yaw):
  if self.normal is None:return
  if not math.isfinite(yaw):raise ValueError('无效实际偏航')
  c,s=math.cos(yaw),math.sin(yaw);x,y,z=self.normal;self.normal=[c*x+s*y,-s*x+c*y,z]

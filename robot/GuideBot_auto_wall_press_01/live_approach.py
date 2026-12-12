"""Pure geometry and bounded straight approach selection; no robot I/O."""
import math
STOP_FORWARD_M=.50

def project_target(w,c):
 z=float(w['depth_m']);u,v=w['target']['center'];k=c['camera'];T=c['T_torso_from_camera']
 a=[(float(u)-k['cx'])/k['fx']*z,(float(v)-k['cy'])/k['fy']*z,z]
 p=[sum(T[i][j]*a[j] for j in range(3))+T[i][3] for i in range(3)]
 if not all(math.isfinite(x) for x in p) or not .15<z<1.8:raise ValueError('invalid live target geometry')
 return p

def continuous_plan(scene):
 t=scene.get('target_torso_m',[])
 if len(t)!=3 or not all(math.isfinite(v) for v in t):raise ValueError('invalid approach target')
 if not .57<t[0]<=2.0 or abs(t[1])>.20:return None
 if not scene.get('coarse_depth_only'):
  n=scene.get('normal_torso')
  if n is None or n[0]>-.7 or abs(n[2])>.3:return None
 return dict(adjustment=[t[0]-STOP_FORWARD_M,0.,0.],plan=None,attempts=[],hypothetical=True,mode='continuous_approach')

def enrich_watch(value,wall,calibration,previous=None):
 # Only short target/depth dropouts may reuse the last point; camera/decoder faults never do.
 allowed={'target_lost','depth_missing','depth_invalid','depth_out_of_range'}
 out=dict(value)
 if value['valid']:
  p=project_target(wall,calibration)
  out.update(target_forward_m=p[0],target_lateral_m=p[1],target_time=float(wall['updated_at']))
  out['camera_healthy']=True
 else:
  reasons=set(value.get('reason','').split(','));out['camera_healthy']=bool(reasons) and reasons<=allowed
  if previous:
   for k in ('target_forward_m','target_lateral_m','target_time'):
    if k in previous:out[k]=previous[k]
 return out

def watch_ready(value,now):
 try:
  if not 0<=now-float(value['time'])<.35:return False
  if value.get('valid') is True:return True
  reasons=set(value.get('reason','').split(','))
  allowed={'target_lost','depth_missing','depth_invalid','depth_out_of_range'}
  return (bool(reasons) and reasons<=allowed and value.get('camera_healthy') is True
    and 0<=now-float(value['target_time'])<.25
    and .32<=float(value['target_forward_m'])<=2.
    and abs(float(value['target_lateral_m']))<=.65)
 except (KeyError,TypeError,ValueError):return False

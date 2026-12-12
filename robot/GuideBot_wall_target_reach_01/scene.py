"""Wall-only RGBD snapshot and plane fit; no hand depth or arm control."""
from pathlib import Path
from urllib.request import build_opener,ProxyHandler,Request
import json,time,numpy as np,cv2
BASE='http://100.101.36.77:8765'
def observe(calibration):
 op=build_opener(ProxyHandler({}))
 def get(p):return json.load(op.open(BASE+p,timeout=.8))
 wall=get('/api/wall/status');status=get('/api/status')
 if not status.get('ready') or status.get('age_s',10)>.25 or not wall.get('detected') or not wall.get('stable') or not wall.get('reference_saved'):raise ValueError('贴纸尚未稳定识别')
 req=Request(BASE+'/api/freeze',data=b'{"scene":"lab"}',headers={'Content-Type':'application/json'})
 snap=json.load(op.open(req,timeout=2));folder=Path(snap['capture']);camera=json.loads((folder/'camera.json').read_text());depth=cv2.imread(str(folder/'depth_aligned_u16.png'),-1)
 if depth is None:raise ValueError('墙面深度图缺失')
 if abs(int(snap['sequence'])-int(wall['sequence']))>2:raise ValueError('贴纸与深度图不同步，请重试')
 for k in ['width','height','fx','fy','cx','cy']:
  if abs(camera[k]-calibration['camera'][k])>.05:raise ValueError('相机内参已改变，需要重新验证标定')
 if any(abs(v)>1e-10 for v in camera.get('distortion_coeffs',[])):raise ValueError('当前畸变模型未适配')
 u,v=wall['target']['center'];x=int(round(u));y=int(round(v));ys,xs=np.mgrid[max(0,y-45):min(depth.shape[0],y+46):2,max(0,x-45):min(depth.shape[1],x+46):2];z=depth[ys,xs]*camera['depth_units_m'];valid=(z>.15)&(z<2.)
 z0=wall.get('depth_m')
 if z0 is None:raise ValueError('贴纸当前墙面距离无效')
 valid &= abs(z-float(z0))<.04
 points=np.column_stack(((xs[valid]-camera['cx'])/camera['fx']*z[valid],(ys[valid]-camera['cy'])/camera['fy']*z[valid],z[valid]))
 if len(points)<150:raise ValueError('墙面有效深度不足')
 rng=np.random.default_rng(17);best=np.zeros(len(points),bool)
 for _ in range(80):
  a,b,c=points[rng.choice(len(points),3,replace=False)];n=np.cross(b-a,c-a);norm=np.linalg.norm(n)
  if norm<1e-9:continue
  n/=norm;mask=abs((points-a)@n)<.004
  if mask.sum()>best.sum():best=mask
 if best.mean()<.65:raise ValueError('贴纸附近不符合单一平面')
 mean=points[best].mean(0);normal=np.linalg.svd(points[best]-mean,full_matrices=False)[2][-1]
 if normal@mean>0:normal=-normal
 residual=float(np.percentile(abs((points[best]-mean)@normal),90))
 if residual>.004:raise ValueError('墙面平面拟合不稳定')
 ray=np.array([(u-camera['cx'])/camera['fx'],(v-camera['cy'])/camera['fy'],1.]);scale=float(normal@mean/(normal@ray));point=ray*scale
 if not .15<scale<2. or abs(scale-z0)>.02:raise ValueError('目标深度与墙面不一致')
 T=np.array(calibration['T_torso_from_camera']);body=(T@np.r_[point,1])[:3];nbody=T[:3,:3]@normal
 return dict(target_camera_m=point.tolist(),target_torso_m=body.tolist(),normal_camera=normal.tolist(),normal_torso=nbody.tolist(),plane_p90_m=residual,plane_support=int(best.sum()),sequence=snap['sequence'],capture=str(folder),measured_monotonic=time.monotonic(),wall_reference_id=wall.get('target'))

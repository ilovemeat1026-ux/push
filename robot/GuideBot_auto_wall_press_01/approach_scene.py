"""Wall-only RGBD snapshot and plane fit; no hand depth or arm control."""
from pathlib import Path
from urllib.request import build_opener,ProxyHandler,Request
import json,time,numpy as np,cv2
BASE='http://100.101.36.77:8765'
def observe(calibration, require_plane=False):
 op=build_opener(ProxyHandler({}))
 def get(p):return json.load(op.open(BASE+p,timeout=.8))
 wall=get('/api/wall/status');status=get('/api/status')
 if not status.get('ready') or status.get('age_s',10)>.25 or not wall.get('detected') or not wall.get('reference_saved'):raise ValueError('当前帧未识别到已确认方块，或相机图像已过期')
 if not 0<=time.monotonic()-float(wall.get('updated_at',0))<.35:raise ValueError('方块结果已过期')
 if not calibration.get('usable_for_conversion'):raise ValueError('相机到机身转换需要重新验证标定')
 req=Request(BASE+'/api/freeze',data=b'{"scene":"lab"}',headers={'Content-Type':'application/json'})
 snap=json.load(op.open(req,timeout=2));folder=Path(snap['capture']);camera=json.loads((folder/'camera.json').read_text());depth=cv2.imread(str(folder/'depth_aligned_u16.png'),-1)
 if depth is None:raise ValueError('墙面深度图缺失')
 if abs(int(snap['sequence'])-int(wall['sequence']))>2:raise ValueError('贴纸与深度图不同步，请重试')
 for k in ['width','height','fx','fy','cx','cy']:
  if abs(camera[k]-calibration['camera'][k])>.05:raise ValueError('相机内参已改变，需要重新验证标定')
 if any(abs(v)>1e-10 for v in camera.get('distortion_coeffs',[])):raise ValueError('当前畸变模型未适配')
 u,v=map(float,wall['target']['center'])
 if not np.isfinite([u,v]).all() or not 3<=u<depth.shape[1]-3 or not 3<=v<depth.shape[0]-3:raise ValueError('方块中心超出有效图像范围')
 x,y=int(round(u)),int(round(v));patch=depth[y-3:y+4,x-3:x+4]*camera['depth_units_m']
 nonzero=patch[patch>0]
 if nonzero.size and not .15<float(np.median(nonzero))<1.8:raise ValueError('实测方块深度%.3f米，超出本粗接近入口0.15～1.80米范围'%float(np.median(nonzero)))
 good=patch[(patch>.15)&(patch<1.8)]
 if good.size<patch.size*.6:raise ValueError('方块中心有效深度不足')
 z=float(np.median(good));span=float(np.percentile(good,90)-np.percentile(good,10))
 if span>.02 or wall.get('depth_m') is None or abs(z-float(wall['depth_m']))>.02:raise ValueError('方块中心深度不一致')
 T=np.asarray(calibration['T_torso_from_camera'],float)
 if T.shape!=(4,4) or not np.isfinite(T).all():raise ValueError('相机变换需要重新验证标定')
 ray=np.array([(u-camera['cx'])/camera['fx'],(v-camera['cy'])/camera['fy'],1.]);point=ray*z;body=(T@np.r_[point,1])[:3]
 # Far-only waypoint: an actual point measurement, NOT an invented wall normal.
 if not require_plane and .67<body[0]<=2.0 and abs(body[1])<=.30:
  return dict(target_camera_m=point.tolist(),target_torso_m=body.tolist(),normal_torso=None,coarse_depth_only=True,depth_support=int(good.size),depth_span_m=span,sequence=snap['sequence'],capture=str(folder),measured_monotonic=time.monotonic(),wall_reference_id=wall['target'])
 if not wall.get('stable'):raise ValueError('已进入近距离，伸手前仍需确认目标位置稳定')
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
 if best.sum()<30:raise ValueError('按钮周围深度不足以估计按压方向')
 mean=points[best].mean(0);normal=np.linalg.svd(points[best]-mean,full_matrices=False)[2][-1]
 if normal@mean>0:normal=-normal
 residual=float(np.percentile(abs((points[best]-mean)@normal),90))
 # Surface inlier fraction and residual are diagnostics, not whole-panel gates.
 # Use measured button-center depth, never project its location onto a fitted surrounding panel.
 center_depth=float(np.median(good));ray=np.array([(u-camera['cx'])/camera['fx'],(v-camera['cy'])/camera['fy'],1.]);point=ray*center_depth
 T=np.array(calibration['T_torso_from_camera']);body=(T@np.r_[point,1])[:3];nbody=T[:3,:3]@normal
 return dict(target_camera_m=point.tolist(),target_torso_m=body.tolist(),normal_camera=normal.tolist(),normal_torso=nbody.tolist(),plane_p90_m=residual,plane_support=int(best.sum()),surface_inlier_fraction=float(best.mean()),target_depth_method="button_center_median",sequence=snap['sequence'],capture=str(folder),measured_monotonic=time.monotonic(),wall_reference_id=wall.get('target'))

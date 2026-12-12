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
 from button_geometry import estimate
 point,normal,residual,support=estimate(depth,camera,wall['target']['center'])
 T=np.array(calibration['T_torso_from_camera']);body=(T@np.r_[point,1])[:3];nbody=T[:3,:3]@normal
 return dict(target_camera_m=point.tolist(),target_torso_m=body.tolist(),normal_camera=normal.tolist(),normal_torso=nbody.tolist(),plane_p90_m=residual,plane_support=support,sequence=snap['sequence'],capture=str(folder),measured_monotonic=time.monotonic(),wall_reference_id=wall.get('target'),geometry_method='button_center_depth_robust_local_orientation',single_plane_required=False)

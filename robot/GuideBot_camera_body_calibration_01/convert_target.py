"""Read-only conversion; does not import or start a motor controller."""
import json,time,sys
from pathlib import Path
from urllib.request import build_opener,ProxyHandler
import numpy as np

def transform(result,point):
 if not result.get('usable_for_conversion'):raise ValueError('标定未通过，不能转换')
 T=np.array(result['T_torso_from_camera'],float);p=np.array(point,float)
 if T.shape!=(4,4) or p.shape!=(3,) or not np.isfinite(T).all() or not np.isfinite(p).all() or p[2]<=0:raise ValueError('坐标或变换无效')
 return (T@np.r_[p,1])[:3]
def main():
 p=Path.home()/'.local/state/guidebot/camera_body_calibration_01/current.json'
 if not p.exists():raise ValueError('尚无通过检查的相机到机身标定，请先运行start_calibration.sh')
 result=json.loads(p.read_text());op=build_opener(ProxyHandler({}));base='http://100.101.36.77:8765'
 def get(path):return json.load(op.open(base+path,timeout=.7))
 wall=get('/api/wall/status');status=get('/api/status')
 if not status.get('ready') or status.get('age_s',10)>.25 or not wall.get('detected') or not wall.get('reference_saved') or not wall.get('stable'):raise ValueError('相机或贴纸当前未稳定识别')
 if abs(int(wall['sequence'])-int(status['sequence']))>2:raise ValueError('贴纸图像未及时更新')
 c=result['camera'];z=wall.get('depth_m')
 if z is None or not np.isfinite(z) or z<=0:raise ValueError('墙面/贴纸深度无效；本操作不需要手部深度')
 if any(abs(v)>1e-10 for v in c.get('distortion_coeffs',[])):raise ValueError('需要先处理相机畸变')
 u,v=wall['target']['center'];point=np.array([(u-c['cx'])/c['fx']*z,(v-c['cy'])/c['fy']*z,z]);body=transform(result,point)
 print(json.dumps(dict(target_camera_m=point.tolist(),target_torso_link_m=body.tolist(),camera_sequence=wall['sequence'],calibration_session=result.get('session'),motion_enabled=False,physical_accuracy_verified=False,note='仅转换坐标；未规划接近或执行按压'),ensure_ascii=False,indent=2))
if __name__=='__main__':
 try:main()
 except Exception as e:raise SystemExit('未转换：'+str(e))

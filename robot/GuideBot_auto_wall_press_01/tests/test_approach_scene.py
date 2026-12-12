import importlib.util,json,tempfile,time,unittest
from pathlib import Path
from unittest.mock import patch
import cv2,numpy as np
SOURCE=Path(__file__).resolve().parents[1]/'approach_scene.py'
class Tests(unittest.TestCase):
 def exercise(self,z=1.,detected=True,stable=False,stale=False,sync=True,valid_depth=True):
  spec=importlib.util.spec_from_file_location('observetest',SOURCE);m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
  with tempfile.TemporaryDirectory() as d:
   root=Path(d);camera=dict(width=64,height=48,fx=100.,fy=100.,cx=32.,cy=24.,depth_units_m=.001,distortion_coeffs=[0]*5);(root/'camera.json').write_text(json.dumps(camera));depth=np.full((48,64),int(z*1000),np.uint16)
   if not valid_depth:depth[:]=0
   cv2.imwrite(str(root/'depth_aligned_u16.png'),depth)
   wall=dict(detected=detected,stable=stable,reference_saved=True,updated_at=time.monotonic()-(1 if stale else 0),sequence=10,depth_m=z,target=dict(center=[32.,24.]))
   values={'/api/wall/status':wall,'/api/status':dict(ready=True,age_s=.01),'/api/freeze':dict(capture=str(root),sequence=10 if sync else 20)}
   class Reply:
    def __init__(self,data):self.data=json.dumps(data).encode()
    def read(self,*a):return self.data
   class Op:
    def open(self,p,**kw):
     url=p if isinstance(p,str) else p.full_url
     return Reply(next(v for k,v in values.items() if url.endswith(k)))
   calibration=dict(usable_for_conversion=True,camera=camera,T_torso_from_camera=[[0,0,1,.08],[-1,0,0,0],[0,-1,0,.4],[0,0,0,1]])
   with patch.object(m,'build_opener',return_value=Op()):return m.observe(calibration)
 def test_far_unstable_frame_with_depth_can_approach(self):
  s=self.exercise();self.assertTrue(s['coarse_depth_only']);self.assertIsNone(s['normal_torso']);self.assertAlmostEqual(s['target_torso_m'][0],1.08)
 def test_near_frame_cannot_bypass_stability_for_arm(self):
  with self.assertRaisesRegex(ValueError,'近距离'):self.exercise(z=.45)
 def test_missing_target_rejected(self):
  with self.assertRaises(ValueError):self.exercise(detected=False)
 def test_stale_target_rejected(self):
  with self.assertRaises(ValueError):self.exercise(stale=True)
 def test_unsynchronized_depth_rejected(self):
  with self.assertRaises(ValueError):self.exercise(sync=False)
 def test_invalid_depth_rejected(self):
  with self.assertRaises(ValueError):self.exercise(valid_depth=False)
 def test_actual_1549mm_depth_can_start_coarse_approach(self):
  result=self.exercise(z=1.549);self.assertTrue(result['coarse_depth_only']);self.assertAlmostEqual(result['target_camera_m'][2],1.549)
 def test_outside_range_has_correct_error_not_missing_depth(self):
  with self.assertRaisesRegex(ValueError,'超出'):self.exercise(z=1.9)
if __name__=='__main__':unittest.main()

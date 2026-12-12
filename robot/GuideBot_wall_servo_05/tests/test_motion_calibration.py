import sys,unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
import numpy as np
from motion_calibration import summarize_motion
from visual_calibration_data import summarize
class MotionFitTests(unittest.TestCase):
 def rows(self):
  rng=np.random.RandomState(4);rows=[];q=np.zeros(10);q[[5,6,8]]=[-.9,-.1,.4]
  J=np.array([[.1,-.3,.02],[.3,0,.2],[.2,-.03,.3]]);seq=0
  for axis in range(3):
   phases=[('base',[0]*10),('moving_out',np.linspace(0,.012,12)),('step',np.linspace(.012,.020,16)),('moving_back',np.linspace(.02,0,12)),('returned',[0]*10)]
   for kind,values in phases:
    for value in values:
     joint=q.copy();joint[[5,6,8][axis]]+=value;point=np.array([.04,0,-.15])+J@(joint[[5,6,8]]-q[[5,6,8]])+rng.normal(0,.00015,3);seq+=1
     rows.append(dict(phase=str(axis)+':'+kind,sequence=seq,q=joint.tolist(),relative_xyz_m=point.tolist()))
  return rows,J
 def test_moving_measured_samples_fit_without_false_stationary_requirement(self):
  rows,J=self.rows()
  with self.assertRaisesRegex(ValueError,'关节未停稳'):summarize(rows)
  result=summarize_motion(rows);np.testing.assert_allclose(result['jacobian_m_per_rad'],J,atol=.012)
  self.assertLess(result['validation']['holdout_p90_m'],.001)
 def test_large_visual_errors_are_not_accepted_as_a_model(self):
  rows,_=self.rows();rng=np.random.RandomState(7)
  for r in rows:r['relative_xyz_m']=(np.asarray(r['relative_xyz_m'])+rng.normal(0,.015,3)).tolist()
  with self.assertRaisesRegex(ValueError,'误差'):summarize_motion(rows)
 def test_duplicate_frames_cannot_manufacture_evidence(self):
  rows,_=self.rows()
  for r in rows:r['sequence']=1
  with self.assertRaisesRegex(ValueError,'48'):summarize_motion(rows)

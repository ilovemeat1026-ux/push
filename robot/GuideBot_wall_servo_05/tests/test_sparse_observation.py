import sys,threading,time,unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
import numpy as np
from run_approach import stable_sample
from vision_runtime import Observer
from approach_policy import Approach
class SparseTests(unittest.TestCase):
 def fake(self):
  class O:pass
  o=O();o.lock=threading.Lock();now=time.monotonic();o.state=dict(phase='servo_idle',sampled_monotonic=now)
  o.rows=[dict(phase='servo_idle',sequence=1,observed_monotonic=now-.01,contact_patch_score=.95,depth_support_count=49,depth_span_m=.001,frame_age_s=.1,relative_xyz_m=[.04,0,-.1],finger_xyz_m=[.04,0,.4],target_xyz_m=[0,0,.5])]
  return o,now
 def test_one_trustworthy_real_frame_can_start_a_microstep(self):
  o,now=self.fake();sample=stable_sample(o,now-1);self.assertIsNotNone(sample);self.assertEqual(sample[0]['observation_mode'],'single_fresh')
 def test_sparse_or_ambiguous_single_frame_is_not_enough(self):
  for key,value in [('contact_patch_score',.8),('depth_support_count',8),('depth_span_m',.004),('frame_age_s',.3)]:
   o,now=self.fake();o.rows[0][key]=value;self.assertIsNone(stable_sample(o,now-1))
 def test_single_frame_cannot_be_reused_for_next_step(self):
  o,now=self.fake();self.assertIsNone(stable_sample(o,now))
 def test_microstep_prediction_is_at_most_one_mm(self):
  J=np.eye(3)*.3;q=np.zeros(10);q[[5,6,8]]=[-.9,-.1,.4]
  evidence=[dict(relative_dp_m=(J[:,i]*a).tolist()) for i,a in enumerate([.04,.02,.02])]
  p=Approach(dict(evidence=evidence),q);result=p.plan([.04,0,.4],[0,0,.5],[0,0,-1],q,max_step_m=.001)
  self.assertLessEqual(np.linalg.norm(J@np.asarray(result['dq'])),.001001)
 def test_visual_pause_does_not_reset_calibration_settle_clock(self):
  o=Observer.__new__(Observer);o.lock=threading.Lock();o.last_phase='0:returned';o.last_cal_phase='0:returned';o.phase_since=123.
  o.update(dict(phase='cal_waiting_visual'))
  self.assertEqual(o.state['phase'],'0:returned');self.assertEqual(o.state['native_phase'],'cal_waiting_visual');self.assertEqual(o.phase_since,123.)

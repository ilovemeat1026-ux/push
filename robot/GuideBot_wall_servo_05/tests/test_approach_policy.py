import sys,unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
import numpy as np
from approach_policy import Approach,SLOTS
class PolicyTests(unittest.TestCase):
 def setup(self):
  J=np.eye(3)*.3;evidence=[{'relative_dp_m':(J[:,i]*a).tolist()} for i,a in enumerate([.04,.02,.02])]
  q=np.zeros(10);q[SLOTS]=[-.9,-.1,.4];return Approach({'evidence':evidence},q),q
 def test_alignment_step_uses_real_error_and_is_bounded(self):
  p,q=self.setup();r=p.plan([.04,0,.4],[0,0,.5],[0,0,-1],q)
  self.assertFalse(r['done']);self.assertLess(r['dq'][0],0);self.assertLessEqual(max(abs(x) for x in r['dq']),.03)
 def test_stops_at_hover_without_contact_command(self):
  p,q=self.setup();r=p.plan([0,0,.46],[0,0,.5],[0,0,-1],q);self.assertTrue(r['done']);self.assertNotIn('dq',r)
 def test_near_wall_is_rejected(self):
  p,q=self.setup()
  with self.assertRaisesRegex(ValueError,'保护区'):p.plan([0,0,.48],[0,0,.5],[0,0,-1],q)
 def test_joint_envelope_exhaustion_rejected(self):
  p,q=self.setup();q[5]+=.35
  with self.assertRaisesRegex(ValueError,'无法继续'):p.plan([-.04,0,.4],[0,0,.5],[0,0,-1],q)
 def test_no_observed_progress_stops(self):
  p,q=self.setup()
  with self.assertRaisesRegex(ValueError,'连续8步'):
   for _ in range(12):p.plan([.04,0,.4],[0,0,.5],[0,0,-1],q)
 def test_nonfinite_is_rejected(self):
  p,q=self.setup()
  with self.assertRaises(ValueError):p.plan([float('nan'),0,.4],[0,0,.5],[0,0,-1],q)
 def test_model_update_is_bounded(self):
  p,q=self.setup();old=p.J.copy();p.update_model([0,0,.4],q);q[5]+=.02;p.update_model([.008,.001,.4],q)
  self.assertLessEqual(np.linalg.norm(p.J-old),np.linalg.norm(old)*.20001)

 def test_complete_hover_loop_on_synthetic_plant(self):
  p,q=self.setup();finger=np.array([.04,0,.4]);target=np.array([0,0,.5]);J=np.eye(3)*.3
  for _ in range(70):
   p.update_model(finger-target,q);r=p.plan(finger,target,[0,0,-1],q)
   if r['done']:break
   dq=np.asarray(r['dq']);q[SLOTS]+=dq;finger+=J@dq
  self.assertTrue(r['done']);self.assertGreaterEqual(target[2]-finger[2],.035)
  self.assertFalse(any(k in r for k in ['contact','press','touch']))

import threading,time
from run_approach import stable_sample
class StaleObservationTests(unittest.TestCase):
 def test_stale_visual_sample_cannot_be_used_for_step(self):
  class Fake:pass
  o=Fake();o.lock=threading.Lock();now=time.monotonic();o.state={'phase':'servo_idle','sampled_monotonic':now}
  o.rows=[{'phase':'servo_idle','sequence':i,'observed_monotonic':now-.8+i*.1,'relative_xyz_m':[0,0,-.1]} for i in range(4)]
  self.assertIsNone(stable_sample(o,now-2))

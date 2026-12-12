import unittest,sys,time
from pathlib import Path
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import verified_stance as v
from live_approach import watch_ready
class Verified(unittest.TestCase):
 def setUp(self):self.s=dict(target_torso_m=[.797,.306,.329],normal_torso=[-1.,0.,0.],wall_reference_id={'method':'manual_template'})
 def test_joint_translation_candidates(self):
  poses=list(v.candidate_poses(self.s));self.assertTrue(any(p[0]>.24 and p[1]>.20 for p,s in poses))
 def test_budget(self):
  import math
  self.assertTrue(all(math.hypot(*p[:2])<=.44 for p,s in v.candidate_poses(self.s,.5)))
 def test_no_unverified_far_move(self):
  with patch.object(v,'_full_plan',side_effect=ValueError('unreachable')):
   with self.assertRaises(v.StanceSearchError):v.choose_verified({}, {},self.s,None,max_seconds=0)
 def test_pose_requires_press_plan_and_margin(self):
  def plan(a,b,s,c,d):
   if s['target_torso_m'][0]>.57:raise ValueError('far')
   return {'press_path_rad':[[0],[1]],'command_path_rad':[[0]],'contact_motion_enabled':True}
  with patch.object(v,'_full_plan',side_effect=plan) as f:
   r=v.choose_verified({}, {},self.s,None)
   self.assertTrue(r['hypothetical']);self.assertGreaterEqual(f.call_count,6)
   request=v.movement_request(r,self.s);self.assertGreater(r['adjustment'][1],.2);self.assertEqual(request['step'][:2],[0.,0.]);self.assertLessEqual(abs(request['step'][2]),.05236)
 def test_direct_measured_plan(self):
  with patch.object(v,'_full_plan',return_value={'ok':True}):
   r=v.choose_verified({}, {},self.s,None);self.assertFalse(r['hypothetical'])
 def test_target_raise(self):
  self.assertEqual(v.target_raise(self.s),0.);self.s['wall_reference_id']['method']='round_button';self.assertEqual(v.target_raise(self.s),0)
 def test_short_dropout_only(self):
  x=dict(time=10.,valid=False,reason='target_lost,depth_out_of_range',camera_healthy=True,target_time=9.9,target_forward_m=1.2,target_lateral_m=.3)
  self.assertTrue(watch_ready(x,10.));self.assertFalse(watch_ready(x,10.2));x['reason']='camera_frame_stale';self.assertFalse(watch_ready(x,10.))
if __name__=='__main__':unittest.main()

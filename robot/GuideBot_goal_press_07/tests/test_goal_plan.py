import unittest,sys,math
from pathlib import Path
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import goal_plan as g
class GoalTests(unittest.TestCase):
 def scene(self):return dict(target_torso_m=[1.,.1,.35],normal_torso=[-1.,0.,0.])
 def test_rotated_frame_roundtrip(self):
  o=dict(x=2.,y=3.,yaw=1.,waist_rad=.1);p=[.4,-.1,.05];goal=g.world_goal(p,o);e=g.goal_error(goal,o)
  for a,b in zip(p,e):self.assertAlmostEqual(a,b)
 def test_absolute_goal_does_not_follow_robot(self):
  o=dict(x=0.,y=0.,yaw=0.,waist_rad=0.);target=g.world_goal([.5,.1,0.],o)
  self.assertAlmostEqual(g.goal_error(target,dict(o,x=.2))[0],.3)
  self.assertEqual(target['x'],.5)
 def test_far_goal_verified_before_return(self):
  calls=[]
  def prepare(*a,**kw):calls.append(a[2]);return dict(command_path_rad=[[0]],press_path_rad=[[0]])
  with patch.object(g,'prepare',side_effect=prepare):v=g.select_goal({}, {}, self.scene(),None)
  self.assertTrue(calls);self.assertGreater(v['pose'][0],.3);self.assertLess(v['predicted_scene']['target_torso_m'][0],.57)
 def test_no_solution_raises_instead_of_coarse_motion(self):
  with patch.object(g,'prepare',side_effect=ValueError('unreachable')):
   with self.assertRaises(ValueError):g.select_goal({}, {}, self.scene(),None)
 def test_missing_press_path_rejected(self):
  with patch.object(g,'prepare',return_value={'command_path_rad':[[0]]}):
   with self.assertRaises(ValueError):g.select_goal({}, {}, self.scene(),None)
 def test_coarse_depth_only_never_authorizes_goal(self):
  with self.assertRaises(ValueError):list(g.poses(dict(self.scene(),coarse_depth_only=True),.8))
 def test_candidates_bound_and_face_target(self):
  for p,s in g.poses(self.scene(),.8):
   self.assertLessEqual(math.hypot(*p[:2]),.8);self.assertLessEqual(abs(p[2]),math.radians(8))
if __name__=='__main__':unittest.main()

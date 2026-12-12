import unittest,sys,math
from pathlib import Path
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import goal_plan as g
class ArrivalTests(unittest.TestCase):
 def scene(self):return dict(target_torso_m=[.54,.025,.35],normal_torso=[-1.,0.,0.])
 def plan(self,*a,**kw):return dict(command_path_rad=[[0]],press_path_rad=[[0]])
 def test_margin_failure_rejects_nominal_solution(self):
  def limited(*a,**kw):
   if a[2]['target_torso_m'][0]>.54:raise ValueError('margin collision')
   return self.plan()
  with patch.object(g,'prepare',side_effect=limited):v=g.select_goal({}, {},dict(self.scene(),target_torso_m=[1.,.025,.35]),None)
  self.assertEqual(len(v['margin_samples']),6);self.assertLess(v['predicted_scene']['target_torso_m'][0],.49)
 def test_local_requires_complete_path(self):
  with patch.object(g,'prepare',return_value={'command_path_rad':[[0]]}):
   with self.assertRaises(ValueError):g.select_local_goal({}, {},self.scene(),None)
 def test_local_bounded_and_verified(self):
  with patch.object(g,'prepare',side_effect=self.plan):v=g.select_local_goal({}, {},self.scene(),None)
  self.assertLessEqual(math.hypot(*v['pose'][:2]),.080001);self.assertEqual(v['pose'][2],0);self.assertTrue(v['predicted_plan']['press_path_rad'])
 def test_no_local_solution_is_finite(self):
  with patch.object(g,'prepare',side_effect=ValueError('near wall')) as f:
   with self.assertRaises(ValueError):g.select_local_goal({}, {},self.scene(),None)
   self.assertLessEqual(f.call_count,8)

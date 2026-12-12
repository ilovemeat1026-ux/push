import ast,copy,math,unittest
from pathlib import Path
import numpy as np
SOURCE=Path(__file__).resolve().parents[1]/'stance.py'
class Tests(unittest.TestCase):
 def setUp(self):
  names=['transformed_scene','candidates','bounded_step'];nodes=[n for n in ast.parse(SOURCE.read_text()).body if isinstance(n,ast.FunctionDef) and n.name in names];self.scope=dict(np=np,math=math,copy=copy);exec(compile(ast.Module(body=nodes,type_ignores=[]),str(SOURCE),'exec'),self.scope)
 def test_oblique_wall_has_combined_forward_and_heading_candidate(self):
  scene=dict(target_torso_m=[.6238758234,.0342393271,.4047242215],normal_torso=[-.9787579692,-.1937499885,-.0670356594]);poses=list(self.scope['candidates'](scene))
  self.assertTrue(any(abs(p[0]-.12)<1e-8 and abs(p[2]-math.radians(8))<1e-8 for p,s in poses))
  for p,s in poses:
   self.assertLessEqual(math.hypot(*p[:2]),.24001);self.assertLessEqual(abs(p[2]),math.radians(8)+1e-9)
 def test_combined_pose_executes_only_bounded_rotation_first(self):
  p=self.scope['bounded_step']([.12,0,math.radians(8)]);self.assertEqual(p[:2],[0.,0.]);self.assertAlmostEqual(p[2],math.radians(3))
 def test_far_goal_is_visible_and_step_within_30cm(self):
  scene=dict(target_torso_m=[.673211528,.0100562,.418214],normal_torso=[-.992964,-.1122885,-.037598])
  poses=list(self.scope['candidates'](scene))
  self.assertTrue(any(abs(p[0]-.18)<1e-8 for p,s in poses))
  self.assertAlmostEqual(self.scope['bounded_step']([.18,0,0])[0],.18)
 def test_lateral_offset_has_nonturning_solution_candidate(self):
  scene=dict(target_torso_m=[.566313522,.198513108,.402792977],normal_torso=[-.86652575,-.496860087,-.047572867],skip_camera_centering=True)
  poses=list(self.scope['candidates'](scene))
  self.assertTrue(any(abs(p[0]-.10)<1e-8 and abs(p[1]-.173513108)<1e-8 and p[2]==0 for p,s in poses))
  self.assertTrue(all(abs(p[2])<.001 for p,s in poses))
if __name__=='__main__':unittest.main()

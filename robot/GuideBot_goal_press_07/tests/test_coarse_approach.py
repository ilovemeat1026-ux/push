import ast,math,copy,unittest
from pathlib import Path
import numpy as np
SOURCE=Path(__file__).resolve().parents[1]/'stance.py'
class Tests(unittest.TestCase):
 def setUp(self):
  names=['coarse_approach','choose','approach_range_error','bounded_step','transformed_scene','candidates']
  nodes=[n for n in ast.parse(SOURCE.read_text()).body if isinstance(n,ast.FunctionDef) and n.name in names or isinstance(n,ast.ClassDef) and n.name=='StanceSearchError']
  self.g=dict(np=np,math=math,copy=copy);exec(compile(ast.Module(body=nodes,type_ignores=[]),str(SOURCE),'exec'),self.g)
 def scene(self,x=1.104963):return dict(target_torso_m=[x,.19997,.4403],normal_torso=[-.9430546445,-.3314321482,-.0282960889])
 def test_actual_far_scene_requests_forward_without_ik(self):
  self.g['prepare']=lambda *a,**kw:self.fail('far target must not run arm IK')
  result=self.g['choose']({}, {},self.scene(),None)
  self.assertEqual(result['mode'],'coarse_approach');self.assertEqual(result['adjustment'],[.30,0.,0.]);self.assertIsNone(result['plan']);self.assertTrue(result['hypothetical'])
 def test_near_target_not_blindly_advanced(self):self.assertIsNone(self.g['coarse_approach'](self.scene(.50)))
 def test_wrong_wall_direction_rejected(self):
  s=self.scene();s['normal_torso']=[0,-1,0];self.assertIsNone(self.g['coarse_approach'](s))
 def test_far_outside_observation_envelope_not_moved(self):self.assertIsNone(self.g['coarse_approach'](self.scene(2.1)))
 def test_nonfinite_rejected(self):
  with self.assertRaises(ValueError):self.g['coarse_approach'](self.scene(float('nan')))
 def test_last_coarse_step_remains_bounded(self):
  r=self.g['coarse_approach'](self.scene(.58));self.assertAlmostEqual(r['adjustment'][0],.05)
if __name__=='__main__':unittest.main()

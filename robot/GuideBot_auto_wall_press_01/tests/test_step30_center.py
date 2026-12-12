import ast,math,copy,unittest
from pathlib import Path
import numpy as np
SOURCE=Path(__file__).resolve().parents[1]/'stance.py'
class Tests(unittest.TestCase):
 def setUp(self):
  nodes=[n for n in ast.parse(SOURCE.read_text()).body if isinstance(n,ast.FunctionDef) and n.name in ['coarse_approach','bounded_step']]
  self.g=dict(np=np,math=math,copy=copy);exec(compile(ast.Module(body=nodes,type_ignores=[]),str(SOURCE),'exec'),self.g)
  self.c={'T_torso_from_camera':[[0,0,1,0],[-1,0,0,0],[0,-1,0,0],[0,0,0,1]]}
 def scene(self,x):return dict(target_torso_m=[1.1,0,.4],normal_torso=[-1,0,0],target_camera_m=[x,0,1])
 def test_left_target_turns_left_before_forward(self):
  r=self.g['coarse_approach'](self.scene(-.1),self.c);self.assertEqual(r['mode'],'coarse_center');self.assertEqual(r['adjustment'][:2],[0.,0.]);self.assertAlmostEqual(r['adjustment'][2],math.radians(3))
 def test_right_target_turns_right(self):
  self.assertAlmostEqual(self.g['coarse_approach'](self.scene(.1),self.c)['adjustment'][2],-math.radians(3))
 def test_centered_target_requests_30cm(self):
  self.assertEqual(self.g['coarse_approach'](self.scene(0),self.c)['adjustment'],[.30,0.,0.])
 def test_translation_vector_is_capped_at_30cm(self):
  v=self.g['bounded_step']([.4,.3,0]);self.assertAlmostEqual(math.hypot(*v[:2]),.30)
 def test_disabled_centering_allows_forward_step(self):
  scene=self.scene(-.1);scene['skip_camera_centering']=True
  result=self.g['coarse_approach'](scene,self.c)
  self.assertEqual(result['mode'],'coarse_approach');self.assertEqual(result['adjustment'],[.30,0.,0.])
 def test_last_remaining_budget_clips_translation(self):
  # Execute production budget block from main; this isolates it from SDK dependencies.
  main=next(n for n in ast.parse((SOURCE.parent/'run.py').read_text()).body if isinstance(n,ast.FunctionDef) and n.name=='main')
  loop=next(n for n in main.body if isinstance(n,ast.Try)).body[1]
  body=loop.body;start=next(i for i,n in enumerate(body) if isinstance(n,ast.Assign) and any(isinstance(t,ast.Name) and t.id=='available' for t in n.targets))
  scope=dict(args=type('Args',(),{'max_travel':1.0})(),travel=.868021409,rotation=.01,angle=0.,distance=.30,step=[.30,0.,0.],math=math,print=lambda *a,**kw:None)
  exec(compile(ast.Module(body=body[start:start+3],type_ignores=[]),'budget','exec'),scope)
  self.assertAlmostEqual(scope['step'][0],1-.868021409-.04)
if __name__=='__main__':unittest.main()

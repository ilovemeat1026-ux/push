import ast,json,math,types,unittest,tempfile
from pathlib import Path
SRC=Path(__file__).resolve().parents[1]/'preplanned.py'
class OdomGoalTests(unittest.TestCase):
 def exercise(self,reason=''):
  requests=[]
  support=types.SimpleNamespace(conflicts=lambda:None,wait_visual_ready=lambda *a,**k:(_ for _ in ()).throw(AssertionError('Movement must not wait for target reacquisition')),atomic=lambda p,v:requests.append(v))
  end=dict(path_distance_m=.9,actual_distance_m=.6,actual_yaw_rad=.05,settled=True,cancelled=False,stop_return=0,reason=reason)
  class Child:
   stdout=['[BASE_END] '+json.dumps(end)+'\n']
   def wait(self):return 0 if not reason else 2
  scope=dict(support=support,ROOT=SRC.parent,math=math,time=__import__('time'),subprocess=types.SimpleNamespace(Popen=lambda *a,**kw:Child(),PIPE=-1,STDOUT=-2),json=json)
  node=next(n for n in ast.parse(SRC.read_text()).body if isinstance(n,ast.FunctionDef) and n.name=='execute_step')
  exec(compile(ast.Module(body=[node],type_ignores=[]),str(SRC),'exec'),scope)
  with tempfile.TemporaryDirectory() as folder:
   scope['execute_step']([.6,-.1,.05],Path(folder),None,dict(count=0,travel=0.,rotation=0.))
  return requests
 def test_locked_goal_proceeds_without_target_visual_wait(self):
  values=self.exercise();self.assertTrue(any(v.get('navigation_goal') is True for v in values))
 def test_state_fault_still_aborts(self):
  with self.assertRaises(ValueError):self.exercise('robot moving-state guard: odometry_stale')

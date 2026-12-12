import ast,json,math,tempfile,unittest,types,argparse,sys,time,io
from pathlib import Path
from unittest.mock import patch
SOURCE=Path(__file__).resolve().parents[1]/'run.py'
nodes=[n for n in ast.parse(SOURCE.read_text()).body if isinstance(n,ast.FunctionDef) and n.name in ('main','recoverable_visual_stop','vision_failures','stationary_center_timeout','retryable_precheck')]
class Tests(unittest.TestCase):
 def exercise(self,reason='visual watchdog: target_lost',settled=True,fail_reacquire=False,planning_moves=1,distance=.10556,center_timeout=False,precheck=False):
  events=[]
  with tempfile.TemporaryDirectory() as d:
   home=Path(d);p=home/'.local/state/guidebot/camera_body_calibration_01/current.json';p.parent.mkdir(parents=True);p.write_text('{}')
   end=dict(path_distance_m=distance,settled=settled,stop_return=0,cancelled=False,reason=reason,actual_yaw_rad=.0000017509,actual_distance_m=.000179249)
   class Child:
    stdout=['[BASE_REJECT] '+json.dumps(dict(schema_version=1,phase='precheck',motor_commands_sent=0,retryable=True,reasons=['vision_not_ready']))+'\n'] if precheck else ['[BASE_END] '+json.dumps(end)+'\n']
    def wait(self):return 2
   def popen(*a,**kw):events.append('move');return Child()
   def observe(c,**kw):events.append('fresh_scene');return {'sequence':events.count('fresh_scene')}
   def choose(*a,**kw):
    events.append('plan');first=events.count('plan')<=planning_moves
    if center_timeout and not first:self.assertTrue(a[2].get('skip_camera_centering'))
    return dict(adjustment=[0,0,.052] if center_timeout and first else [.079 if first else 0,0,0],mode='coarse_center' if center_timeout and first else 'other',hypothetical=first,plan={'fresh_sequence':a[2]['sequence']},attempts=[])
   def wait(*a,**kw):
    events.append('wait_visual')
    if fail_reacquire and events.count('wait_visual')>1:raise ValueError('persistent loss')
   class Watch:
    def __init__(self,*a):pass
    def start(self):pass
    def close(self):events.append('closed')
   def handoff(path,folder):events.append('arm');self.assertGreater(json.loads(path.read_text())['fresh_sequence'],1);return 0
   g=dict(Path=types.SimpleNamespace(home=lambda:home),argparse=argparse,sys=sys,fcntl=types.SimpleNamespace(flock=lambda *a:None,LOCK_EX=1,LOCK_NB=2),json=json,math=math,time=time,ROOT=home,G=home,URDF=home/'robot.urdf',BASE='test',VisionWatch=Watch,conflicts=lambda:None,stable_scene=observe,choose=choose,bounded_step=lambda p:p,wait_visual_ready=wait,atomic=lambda p,v:p.write_text(json.dumps(v)),subprocess=types.SimpleNamespace(PIPE=-1,STDOUT=-2,Popen=popen,check_output=lambda *a,**kw:'{}'),StanceSearchError=RuntimeError,arm_handoff=handoff,datetime=__import__('datetime').datetime)
   exec(compile(ast.Module(body=nodes,type_ignores=[]),str(SOURCE),'exec'),g)
   with patch.object(sys,'argv',['test']),patch.object(sys.stdin,'isatty',return_value=True),patch('builtins.input',return_value='RUN'),patch('sys.stdout',new=io.StringIO()):
    try:result=g['main']()
    except ValueError:result='stopped'
  return result,events
 def test_stopped_visual_loss_recovers_and_replans_before_arm(self):
  result,e=self.exercise();self.assertEqual(result,0);self.assertEqual(e.count('move'),1);self.assertEqual(e.count('plan'),2);self.assertIn('arm',e)
 def test_twelve_visual_recoveries_replan_and_reach_arm(self):
  result,e=self.exercise(planning_moves=12,distance=.001);self.assertEqual(result,0);self.assertEqual(e.count('move'),12);self.assertEqual(e.count('plan'),13);self.assertIn('arm',e)
 def test_visual_wait_survives_twenty_seconds(self):
  tick=[0.];scope={'json':json}
  scope['time']=types.SimpleNamespace(monotonic=lambda:tick[0],sleep=lambda dt:tick.__setitem__(0,tick[0]+dt))
  node=next(n for n in ast.parse(SOURCE.read_text()).body if isinstance(n,ast.FunctionDef) and n.name=='wait_visual_ready')
  exec(compile(ast.Module(body=[node],type_ignores=[]),str(SOURCE),'exec'),scope)
  class Frame:
   def read_text(self):return json.dumps(dict(valid=tick[0]>=20,time=tick[0]))
  with patch('sys.stdout',new=io.StringIO()):scope['wait_visual_ready'](Frame())
  self.assertGreaterEqual(tick[0],20.4)
 def test_visual_wait_can_be_cancelled(self):
  def cancel(dt):raise KeyboardInterrupt()
  scope={'json':json,'time':types.SimpleNamespace(monotonic=lambda:0.,sleep=cancel)}
  node=next(n for n in ast.parse(SOURCE.read_text()).body if isinstance(n,ast.FunctionDef) and n.name=='wait_visual_ready')
  exec(compile(ast.Module(body=[node],type_ignores=[]),str(SOURCE),'exec'),scope)
  class Frame:
   def read_text(self):return json.dumps(dict(valid=False,time=0))
  with self.assertRaises(KeyboardInterrupt):scope['wait_visual_ready'](Frame())
 def test_stopped_without_progress_replans_before_arm(self):
  result,e=self.exercise(reason='stopped without useful progress; inspect telemetry');self.assertEqual(result,0);self.assertEqual(e.count('plan'),2);self.assertIn('arm',e)
 def test_actual_center_timeout_skips_center_then_replans(self):
  result,e=self.exercise(reason='base step timeout (5s)',center_timeout=True);self.assertEqual(result,0);self.assertEqual(e.count('move'),1);self.assertEqual(e.count('plan'),2);self.assertIn('arm',e)
 def test_translation_timeout_is_not_skipped(self):
  result,e=self.exercise(reason='base step timeout (5s)');self.assertEqual(result,'stopped');self.assertNotIn('arm',e)
 def test_unsettled_center_timeout_is_not_skipped(self):
  result,e=self.exercise(reason='base step timeout (5s)',center_timeout=True,settled=False);self.assertEqual(result,'stopped');self.assertNotIn('arm',e)
 def test_vision_precheck_rejection_replans_without_missing_receipt_error(self):
  result,e=self.exercise(precheck=True);self.assertEqual(result,0);self.assertEqual(e.count('plan'),2);self.assertIn('arm',e)
 def test_state_guard_never_recovers_to_arm(self):
  result,e=self.exercise(reason='robot moving-state guard');self.assertEqual(result,'stopped');self.assertNotIn('arm',e)
 def test_unsettled_never_recovers_to_arm(self):
  result,e=self.exercise(settled=False);self.assertEqual(result,'stopped');self.assertNotIn('arm',e)
 def test_persistent_vision_loss_never_moves_again_or_raises_arm(self):
  result,e=self.exercise(fail_reacquire=True);self.assertEqual(result,'stopped');self.assertEqual(e.count('move'),1);self.assertNotIn('arm',e)
if __name__=='__main__':unittest.main()

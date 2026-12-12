import unittest,ast,types,sys,json,math,time,argparse,tempfile,io
from pathlib import Path
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from live_approach import continuous_plan,enrich_watch,project_target
class Geometry(unittest.TestCase):
 def test_far_plan_crosses_old_segment_checkpoints(self):
  p=continuous_plan(dict(target_torso_m=[1.4,.1,.4],coarse_depth_only=True));self.assertAlmostEqual(p['adjustment'][0],.9);self.assertEqual(p['mode'],'continuous_approach')
 def test_no_two_centimetre_transition_at_065m(self):
  p=continuous_plan(dict(target_torso_m=[.673,0,.4],coarse_depth_only=True));self.assertAlmostEqual(p['adjustment'][0],.173)
 def test_near_or_outside_corridor_does_not_bypass_full_plan(self):
  self.assertIsNone(continuous_plan(dict(target_torso_m=[.5,0,.4],coarse_depth_only=True)))
  self.assertIsNone(continuous_plan(dict(target_torso_m=[1.4,.25,.4],coarse_depth_only=True)))
 def test_target_dropout_preserves_timestamp_not_fake_new_detection(self):
  c=dict(camera=dict(fx=100,fy=100,cx=0,cy=0),T_torso_from_camera=[[0,0,1,0],[-1,0,0,0],[0,-1,0,.4],[0,0,0,1]])
  first=enrich_watch(dict(valid=True,time=10,reason=''),dict(depth_m=1.2,target=dict(center=[0,0]),updated_at=9.9),c)
  next=enrich_watch(dict(valid=False,time=10.1,reason='target_lost,depth_out_of_range'),{},c,first)
  self.assertEqual(next['target_time'],9.9);self.assertTrue(next['camera_healthy']);self.assertFalse(next['valid'])
  bad=enrich_watch(dict(valid=False,time=10.1,reason='camera_frame_stale,target_lost'),{},c,first);self.assertFalse(bad['camera_healthy'])
class Coordinator(unittest.TestCase):
 def test_one_native_approach_then_fresh_scene_and_arm_plan(self):
  source=Path(__file__).resolve().parents[1]/'run.py';names={'main','recoverable_visual_stop','stationary_center_timeout','retryable_precheck'};nodes=[n for n in ast.parse(source.read_text()).body if isinstance(n,ast.FunctionDef) and n.name in names];events=[];requests=[];count=[0]
  with tempfile.TemporaryDirectory() as d:
   home=Path(d);cal=home/'.local/state/guidebot/camera_body_calibration_01/current.json';cal.parent.mkdir(parents=True);cal.write_text('{}')
   def scene(*a,**kw):
    count[0]+=1;events.append('scene');return dict(sequence=count[0],target_torso_m=[1.2 if count[0]==1 else .50,0,.4],coarse_depth_only=True)
   def choose(*a,**kw):
    self.assertGreater(count[0],1);events.append('full_arm_plan');return dict(adjustment=[0,0,0],attempts=[],hypothetical=False,plan={})
   class Watch:
    def __init__(self,*a):pass
    def start(self):pass
    def close(self):pass
   class Child:
    stdout=['[BASE_END] '+json.dumps(dict(path_distance_m=.7,actual_yaw_rad=0,settled=True,stop_return=0,cancelled=False,reason='',reached=True,progress=True))+'\n']
    def wait(self):return 0
   def popen(args,**kw):requests.append(json.loads(Path(args[1]).read_text()));events.append('continuous_move');return Child()
   def handoff(*a):events.append('arm');return 0
   g=dict(Path=types.SimpleNamespace(home=lambda:home),argparse=argparse,sys=sys,fcntl=types.SimpleNamespace(flock=lambda *a:None,LOCK_EX=1,LOCK_NB=2),json=json,math=math,time=types.SimpleNamespace(monotonic=time.monotonic,sleep=lambda *a:None),ROOT=home,G=home,URDF=home/'robot.urdf',BASE='test',VisionWatch=Watch,conflicts=lambda:None,stable_scene=scene,choose=choose,continuous_plan=continuous_plan,bounded_step=lambda p:self.fail('continuous approach must bypass bounded segments'),wait_visual_ready=lambda *a:None,atomic=lambda p,v:p.write_text(json.dumps(v)),subprocess=types.SimpleNamespace(PIPE=-1,STDOUT=-2,Popen=popen,check_output=lambda *a,**kw:'{}'),StanceSearchError=RuntimeError,arm_handoff=handoff,datetime=__import__('datetime').datetime)
   exec(compile(ast.Module(body=nodes,type_ignores=[]),str(source),'exec'),g)
   with patch.object(sys,'argv',['test']),patch.object(sys.stdin,'isatty',return_value=True),patch('builtins.input',return_value='RUN'),patch('sys.stdout',new=io.StringIO()):self.assertEqual(g['main'](),0)
   self.assertEqual(len(requests),1);self.assertTrue(requests[0]['continuous_approach']);self.assertAlmostEqual(requests[0]['dx_m'],.7);self.assertEqual(events,['scene','continuous_move','scene','full_arm_plan','arm'])

import unittest,sys,math
from pathlib import Path
from unittest.mock import patch
R=Path(__file__).resolve().parents[1];sys.path.insert(0,str(R));sys.path.insert(0,str(R/'vision'))
from live_target import project_target
from wall_tracking import WallTracker
class LiveTests(unittest.TestCase):
 def test_projection_and_invalid_depth(self):
  c=dict(camera=dict(fx=100,fy=100,cx=0,cy=0),T_torso_from_camera=[[0,0,1,.1],[1,0,0,0],[0,1,0,0],[0,0,0,1]])
  self.assertAlmostEqual(project_target(dict(depth_m=.8,target=dict(center=[0,0])),c)[0],.9)
  for z in [float('nan'),float('inf'),0,2]:
   with self.assertRaises(ValueError):project_target(dict(depth_m=z,target=dict(center=[0,0])),c)
 def choose(self,depth,recent=False):
  t=WallTracker();ref=dict(image_sha256='x',depth_m=1.,target=dict(center=[10,10],area_px=100,polygon=[]));t.last_time=3.;t.reference_key=t.reference_id(ref);t.current_depth=object();t.current_depth_units=.001
  if recent:t.last=ref['target'];t.last_detection_time=2.9
  c=dict(center=[10,10],area_px=200,polygon=[])
  with patch('wall_tracking.target_depth',return_value=(depth,{})):return t.select_candidate([c],ref)
 def test_perspective_scale_reacquisition(self):self.assertIsNotNone(self.choose(.7))
 def test_inconsistent_size_rejected(self):self.assertIsNone(self.choose(1.))
 def test_missing_depth_rejected(self):self.assertIsNone(self.choose(None))
 def test_recent_frame_scale_gate_retained(self):self.assertIsNone(self.choose(.7,True))

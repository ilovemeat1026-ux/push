import unittest,math,ast,types
from pathlib import Path
import test_recovery
SOURCE=Path(__file__).resolve().parents[1]/'run.py'
class Center(unittest.TestCase):
 def test_no_progress_center_replans_instead_of_turning_forever(self):
  harness=test_recovery.Tests();result,events=harness.exercise(reason='stopped without useful progress; inspect telemetry',center_timeout=True)
  self.assertEqual(result,0);self.assertEqual(events.count('move'),1);self.assertIn('arm',events)
 def test_wrong_direction_or_drifting_center_is_not_skipped(self):
  n=next(n for n in ast.parse(SOURCE.read_text()).body if isinstance(n,ast.FunctionDef) and n.name=='stationary_center_timeout');g={};exec(compile(ast.Module(body=[n],type_ignores=[]),str(SOURCE),'exec'),g)
  end=dict(reason='stopped without useful progress; inspect telemetry',settled=True,stop_return=0,cancelled=False,actual_yaw_rad=0,actual_distance_m=.001)
  self.assertTrue(g['stationary_center_timeout'](2,end,'coarse_center'))
  self.assertFalse(g['stationary_center_timeout'](2,end,'other'))
  end['settled']=False;self.assertFalse(g['stationary_center_timeout'](2,end,'coarse_center'))
  end['settled']=True;end['actual_distance_m']=.05;self.assertFalse(g['stationary_center_timeout'](2,end,'coarse_center'))

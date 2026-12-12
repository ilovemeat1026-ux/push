import sys,unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from vision_runtime import check_current_target
class CurrentTargetTests(unittest.TestCase):
 def test_stable_target_allowed_at_different_standing_locations(self):
  for depth,center in [(.3,[200,150]),(.5,[400,300]),(.7,[320,240])]:
   check_current_target({'detected':True,'reference_saved':True,'stable':True,'depth_m':depth,'target':{'center':center}})
 def test_unstable_target_waits(self):
  with self.assertRaisesRegex(ValueError,'稳定后自动继续'):check_current_target({'detected':True,'reference_saved':True,'stable':False,'depth_m':.4})
 def test_missing_target_waits(self):
  with self.assertRaisesRegex(ValueError,'恢复后自动继续'):check_current_target({'detected':False,'reference_saved':True,'stable':False})
 def test_invalid_depth_not_accepted(self):
  for depth in [None,float('nan'),0]:
   with self.assertRaises(ValueError):check_current_target({'detected':True,'reference_saved':True,'stable':True,'depth_m':depth})

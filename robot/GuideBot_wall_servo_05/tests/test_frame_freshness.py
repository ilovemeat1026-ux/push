import sys,unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from vision_runtime import measured_frame_age
class FreshnessTests(unittest.TestCase):
 def test_capture_time_bound_independent_of_fps(self):
  self.assertAlmostEqual(measured_frame_age({'age_s':.03,'sequence':10},{'age_s':.02,'sequence':11},11,.12),.15)
 def test_old_hand_result_rejected(self):
  with self.assertRaisesRegex(ValueError,'未更新'):measured_frame_age({'age_s':.03,'sequence':11},{'age_s':.02,'sequence':11},10,.1)
 def test_stale_request_rejected(self):
  with self.assertRaisesRegex(ValueError,'有效期'):measured_frame_age({'age_s':.06,'sequence':10},{'age_s':.02,'sequence':12},11,.21)
 def test_impossible_future_sequence_rejected(self):
  with self.assertRaises(ValueError):measured_frame_age({'age_s':.03,'sequence':10},{'age_s':.02,'sequence':11},12,.1)
 def test_stale_end_capture_rejected(self):
  with self.assertRaises(ValueError):measured_frame_age({'age_s':.03,'sequence':10},{'age_s':.3,'sequence':10},10,.1)

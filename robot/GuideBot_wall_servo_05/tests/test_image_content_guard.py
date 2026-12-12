import sys,unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from image_content_guard import ImageContentGuard
class ImageGuardTests(unittest.TestCase):
 def test_advancing_counter_frozen_content_rejected(self):
  g=ImageContentGuard();raw=b'\xff\xd8same-frame';g.check(raw,1,0)
  g.check(raw,2,.3);g.check(raw,3,.6)
  with self.assertRaisesRegex(ValueError,'内容冻结'):g.check(raw,4,1.01)
 def test_new_content_restores_liveness(self):
  g=ImageContentGuard();raw=b'\xff\xd8same-frame';g.check(raw,1,0);g.check(raw,2,.3);g.check(raw,3,.6)
  with self.assertRaises(ValueError):g.check(raw,4,1.01)
  g.check(b'\xff\xd8new-frame',5,1.1)
 def test_repeated_poll_of_same_frame_not_counter_liveness(self):
  g=ImageContentGuard()
  for t in [0,.5,1,2]:g.check(b'\xff\xd8frame',1,t)
  self.assertEqual(g.repeats,0)
 def test_content_changes_not_rejected(self):
  g=ImageContentGuard()
  for i in range(10):g.check(b'\xff\xd8'+bytes([i]),i,i*.3)

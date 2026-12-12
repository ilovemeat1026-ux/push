import sys,unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from preposition_search import Search
class SearchTests(unittest.TestCase):
 def state(self,q=-.9,phase='cal_ready'):return dict(command=[0]*5+[q]+[0]*4,phase=phase)
 def presence(self,t,matched=False,wall=True):return dict(time=t,sequence=int(t*10),hand_matched=matched,wall_stable=wall)
 def test_missing_hand_can_raise_without_finger_depth(self):
  s=Search()
  for t in (1.,1.2):self.assertFalse(s.request(self.state(),self.presence(t),t))
  self.assertTrue(s.request(self.state(),self.presence(1.5),1.5))
  self.assertFalse(s.request(self.state(),self.presence(1.6),1.6))
 def test_visible_hand_with_missing_depth_never_triggers_search(self):
  s=Search()
  for t in (1.,1.2,1.5,2.):self.assertFalse(s.request(self.state(),self.presence(t,True),t))
 def test_stale_camera_or_missing_wall_cannot_trigger_raise(self):
  for p in (self.presence(0),self.presence(1,wall=False)):
   s=Search()
   for t in (1.,1.5,2.):self.assertFalse(s.request(self.state(),p,t))
 def test_no_additional_raise_after_limit(self):
  s=Search();s.origin=-.9
  for t in (1.,1.2,1.5):self.assertFalse(s.request(self.state(-1.075),self.presence(t),t))
  self.assertTrue(s.exhausted)
 def test_unacknowledged_raise_stops_instead_of_repeated_commands(self):
  s=Search();s.pending=(-.93,1.)
  with self.assertRaises(ValueError):s.request(self.state(),self.presence(8.),8.)

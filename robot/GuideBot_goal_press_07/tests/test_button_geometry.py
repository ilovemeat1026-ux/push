import unittest,sys
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from button_geometry import estimate
class GeometryTests(unittest.TestCase):
 def camera(self):return dict(depth_units_m=.001,fx=600.,fy=600.,cx=40.,cy=40.)
 def test_button_recess_does_not_require_single_plane(self):
  d=np.full((81,81),1000,dtype=np.uint16);d[35:46,35:46]=990
  point,n,_,support=estimate(d,self.camera(),[40,40]);self.assertAlmostEqual(point[2],.99);self.assertLess(n[2],-.8);self.assertGreater(support,30)
 def test_no_depth_is_not_fabricated(self):
  with self.assertRaises(ValueError):estimate(np.zeros((81,81),dtype=np.uint16),self.camera(),[40,40])
 def test_normal_faces_camera(self):
  _,n,_,_=estimate(np.full((81,81),1000,dtype=np.uint16),self.camera(),[40,40]);self.assertLess(n[2],-.99)

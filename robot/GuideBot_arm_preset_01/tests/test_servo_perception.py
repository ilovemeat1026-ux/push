import sys
from pathlib import Path
import unittest
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from servo.perception import point3d,panel_normal
class ServoPerceptionTests(unittest.TestCase):
    def setUp(self):
        self.camera={'fx':600.,'fy':600.,'cx':320.,'cy':240.,'depth_units_m':.001,'distortion_coeffs':[0]*5}
        self.depth=np.full((480,640),500,np.uint16)
    def test_metric_point_and_plane_normal(self):
        point=point3d([326,240],self.depth,self.camera)
        np.testing.assert_allclose(point,[.005,0,.5])
        normal=panel_normal([[220,140],[420,140],[420,340],[220,340]],[320,240],self.depth,self.camera)
        self.assertLess(normal[2],-.99)
    def test_missing_depth_and_unsupported_distortion_stop_geometry(self):
        with self.assertRaises(ValueError):point3d([320,240],np.zeros_like(self.depth),self.camera)
        self.camera['distortion_coeffs']=[.1,0,0,0,0]
        with self.assertRaises(ValueError):point3d([320,240],self.depth,self.camera)
if __name__=='__main__':unittest.main()

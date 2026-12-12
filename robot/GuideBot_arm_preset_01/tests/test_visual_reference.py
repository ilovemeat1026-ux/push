import sys
from pathlib import Path
import unittest
import cv2
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from visual_reference import depth_at,reference_features,match_panel

class VisualReferenceTests(unittest.TestCase):
    def panel(self):
        image=np.full((480,640,3),180,dtype=np.uint8)
        rng=np.random.RandomState(7)
        image[90:390,180:420]=rng.randint(20,240,(300,240,3),dtype=np.uint8)
        cv2.rectangle(image,(180,90),(419,389),(10,10,10),3)
        return image,[180,90,240,300],[300.,220.]
    def test_projected_button_tracks_known_camera_image_shift(self):
        image,panel,button=self.panel()
        warp=np.float32([[1.,.01,12.],[.005,1.,-7.],[0.,0.,1.]])
        live=cv2.warpPerspective(image,warp,(640,480))
        result=match_panel(image,panel,button,live,np.full((480,640),900,np.uint16),.001,.92)
        self.assertTrue(result['matched'],result)
        expected=cv2.perspectiveTransform(np.float32([button]).reshape(1,1,2),warp).ravel()
        self.assertLess(np.linalg.norm(np.asarray(result['button_pixel'])-expected),2.)
        self.assertAlmostEqual(result['depth_error_m'],-.02)
        self.assertFalse(result['robot_control']);self.assertFalse(result['press_verified'])
    def test_featureless_panel_and_wrong_goal_are_rejected(self):
        image,panel,button=self.panel()
        with self.assertRaisesRegex(ValueError,'few_natural_features'):
            reference_features(np.zeros_like(image),panel,button)
        with self.assertRaisesRegex(ValueError,'outside_panel'):reference_features(image,panel,[20,20])
    def test_wrong_panel_and_missing_depth_cannot_be_accepted(self):
        image,panel,button=self.panel()
        result=match_panel(image,panel,button,np.zeros_like(image),np.ones((480,640),np.uint16),.001,.9)
        self.assertFalse(result['matched'])
        result=match_panel(image,panel,button,image,np.zeros((480,640),np.uint16),.001,.9)
        self.assertFalse(result['matched']);self.assertEqual(result['reason'],'button_region_depth_unavailable')
        self.assertIsNone(depth_at(np.ones((480,640)),[-1,100],.001))

if __name__=='__main__':unittest.main()

import sys,unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
import cv2,numpy as np
from hand_tracking import HandTracker

class HandTrackingTests(unittest.TestCase):
    def setup_case(self):
        rng=np.random.RandomState(7);texture=rng.randint(5,40,(85,85)).astype(np.uint8)
        def frame(dx=0,dy=0,bg=220):
            a=np.full((240,320,3),bg,np.uint8);a[80+dy:165+dy,120+dx:205+dx]=texture[:,:,None]
            d=np.full((240,320),3000,np.uint16);d[80+dy:165+dy,120+dx:205+dx]=310
            return a,d
        image,depth=frame();ref={'button':[155.,115.],'panel':[120,80,80,80],'depth_m':.31,'camera':{'depth_units_m':.001}}
        return frame,image,depth,ref
    def test_background_change_and_real_translation(self):
        f,im,d,ref=self.setup_case();tracker=HandTracker(im,ref,d);now,dep=f(6,-4,150);r=tracker.locate(now,dep,ref['camera'])
        self.assertTrue(r['matched']);np.testing.assert_allclose(r['button_pixel'],[161,111],atol=1.)
        now,dep=f(8,-2,170);r=tracker.locate(now,dep,ref['camera']);self.assertTrue(r['matched']);np.testing.assert_allclose(r['button_pixel'],[163,113],atol=1.)
    def test_hand_removed_is_lost(self):
        f,im,d,ref=self.setup_case();tracker=HandTracker(im,ref,d)
        self.assertTrue(tracker.locate(im,d,ref['camera'])['matched'])
        blank=np.full(im.shape,220,np.uint8);r=tracker.locate(blank,np.full(d.shape,3000,np.uint16),ref['camera']);self.assertFalse(r['matched']);self.assertNotIn('button_pixel',r)
    def test_background_features_do_not_rescue_textureless_hand(self):
        f,im,d,ref=self.setup_case();im[80:165,120:205]=20
        with self.assertRaises(ValueError):HandTracker(im,ref,d)
    def test_depth_missing_does_not_invent_range(self):
        f,im,d,ref=self.setup_case();tracker=HandTracker(im,ref,d);r=tracker.locate(im,np.zeros(d.shape,np.uint16),ref['camera'])
        self.assertTrue(r['matched']);self.assertNotIn('depth_m',r)
    def test_periodic_reference_anchor(self):
        f,im,d,ref=self.setup_case();tracker=HandTracker(im,ref,d);methods=[]
        for i in range(25):
            r=tracker.locate(im,d,ref['camera']);self.assertTrue(r['matched']);methods.append(r['method'])
        self.assertGreaterEqual(methods.count('foreground_relocalize'),3)

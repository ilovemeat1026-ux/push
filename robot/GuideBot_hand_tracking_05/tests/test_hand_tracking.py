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
        self.assertFalse(r['matched']);self.assertNotIn('depth_m',r)
    def test_periodic_reference_anchor(self):
        f,im,d,ref=self.setup_case();tracker=HandTracker(im,ref,d);methods=[]
        for i in range(25):
            r=tracker.locate(im,d,ref['camera']);self.assertTrue(r['matched']);methods.append(r['method'])
        self.assertGreaterEqual(methods.count('foreground_relocalize')+methods.count('flow_texture_verified'),3)

class DarkBackgroundTests(unittest.TestCase):
    setup_case=HandTrackingTests.setup_case
    def test_dark_background_with_brighter_hand_is_not_brightness_vetoed(self):
        f,im,d,ref=self.setup_case();tracker=HandTracker(im,ref,d)
        current,dep=f(6,-4,35);current[76:161,126:211]=np.clip(current[76:161,126:211].astype(int)+40,0,255).astype(np.uint8)
        r=tracker.locate(current,dep,ref['camera']);self.assertTrue(r['matched']);np.testing.assert_allclose(r['button_pixel'],[161,111],atol=1.5)
    def test_dark_background_without_hand_does_not_match(self):
        f,im,d,ref=self.setup_case();tracker=HandTracker(im,ref,d)
        current=np.full(im.shape,30,np.uint8);dep=np.full(d.shape,3000,np.uint16)
        self.assertFalse(tracker.locate(current,dep,ref['camera'])['matched'])
    def test_unknown_dark_depth_far_from_hand_not_foreground(self):
        f,im,d,ref=self.setup_case();tracker=HandTracker(im,ref,d);current,dep=f();current[20:60,20:60]=10;dep[20:60,20:60]=0
        _,mask=tracker.foreground(current,dep,ref['camera']);self.assertEqual(int(mask[35,35]),0)

class ContinuityTests(unittest.TestCase):
    setup_case=HandTrackingTests.setup_case
    def test_periodic_feature_reacquisition_not_required_if_texture_verified(self):
        f,im,d,ref=self.setup_case();tracker=HandTracker(im,ref,d)
        self.assertTrue(tracker.locate(im,d,ref['camera'])['matched'])
        class RejectFeatures:
            def detectAndCompute(self,*args):raise AssertionError('validated optical flow must not be interrupted for feature reacquisition')
        tracker.orb=RejectFeatures()
        methods=[]
        for i in range(35):
            result=tracker.locate(im,d,ref['camera']);self.assertTrue(result['matched']);methods.append(result['method'])
        self.assertGreaterEqual(methods.count('flow_texture_verified'),3)
    def test_reference_texture_rejects_uniform_patch(self):
        f,im,d,ref=self.setup_case();tracker=HandTracker(im,ref,d)
        self.assertIsNone(tracker.texture_quality(np.full(im.shape[:2],20,np.uint8),np.eye(3)))

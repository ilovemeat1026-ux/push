import sys,unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
import cv2,numpy as np
from wall_target import squares
from wall_tracking import WallTracker,CenterFilter,StabilityWindow

class TrackingTests(unittest.TestCase):
    def image(self,shift=0):
        a=np.full((240,320,3),220,np.uint8);cv2.rectangle(a,(100+shift,80),(160+shift,140),(60,70,80),-1);return a
    def test_geometry_rejects_rectangle_and_blank(self):
        self.assertEqual(len(squares(self.image())),1)
        a=np.full((240,320,3),220,np.uint8);self.assertFalse(squares(a))
        cv2.rectangle(a,(70,70),(230,100),(30,30,30),-1);self.assertFalse(squares(a))
    def test_duplicate_frames_do_not_confirm_and_loss_is_not_prediction(self):
        tracker=WallTracker();image=self.image();depth=np.full((240,320),400,np.uint16);cam={'depth_units_m':.001}
        for _ in range(5):r=tracker.process(image,depth,cam,1,squares(image),now=100.1);self.assertFalse(r['stable'])
        
        for i in range(2,9):r=tracker.process(image,depth,cam,i,squares(image),now=100+i*.1)
        self.assertTrue(r['stable'])
        r=tracker.process(image,depth,cam,9,[],now=100.9);self.assertFalse(r['detected']);self.assertIsNone(r['center_filtered'])
    def test_association_rejects_jump(self):
        tracker=WallTracker();depth=np.full((240,320),400,np.uint16);cam={'depth_units_m':.001};a=self.image()
        tracker.process(a,depth,cam,1,squares(a));b=self.image(110)
        self.assertFalse(tracker.process(b,depth,cam,2,squares(b))['detected'])
    def test_filter_reduces_static_jitter(self):
        f=CenterFilter();raw=[];smooth=[]
        for i in range(100):
            point=[100+(-1)**i*2,100];raw.append(point[0]);smooth.append(f.update(point,.1)[0])
        self.assertLess(np.std(smooth[20:]),np.std(raw[20:])*.7)
    def test_motion_is_tracked_but_not_locked(self):
        window=StabilityWindow()
        for i in range(10):r=window.update(i*.1,[100+i*2,100],.4)
        self.assertFalse(r['stable'])
        self.assertGreater(r['speed_px_s'],5)
    def test_depth_change_and_missing_depth_prevent_lock(self):
        window=StabilityWindow()
        for i in range(10):r=window.update(i*.1,[100,100],.4+i*.005)
        self.assertFalse(r['stable'])
        self.assertEqual(r['lock_reason'],'depth_changing')
        self.assertFalse(window.update(1.,[100,100],None)['stable'])
    def test_static_target_locks_only_after_dwell(self):
        window=StabilityWindow()
        for i in range(4):self.assertFalse(window.update(i*.1,[100,100],.4)['stable'])
        self.assertTrue(window.update(.45,[100,100],.4)['stable'])
        window.reset();self.assertFalse(window.update(.5,[100,100],.4)['stable'])
    def test_roi_expands_after_loss_then_reacquires(self):
        from wall_target import roi_squares
        tracker=WallTracker();image=self.image();depth=np.full((240,320),400,np.uint16);cam={'depth_units_m':.001}
        target=squares(image)[0];ref={'target':target,'image_sha256':'test'}
        for i in range(7):
            roi=tracker.search_region(image.shape,ref)
            tracker.process(image,depth,cam,i,roi_squares(image,roi),ref,now=100+i*.1)
        self.assertTrue(tracker.cache['stable'])
        roi=tracker.search_region(image.shape,ref);self.assertIsNotNone(roi)
        self.assertEqual(len(roi_squares(image,roi)),1)
        for i in range(7,13):tracker.process(image,depth,cam,i,[],ref,now=100+i*.1)
        self.assertIsNone(tracker.search_region(image.shape,ref));self.assertFalse(tracker.cache['stable'])
        r=tracker.process(image,depth,cam,13,squares(image),ref,now=101.3)
        self.assertTrue(r['detected']);self.assertFalse(r['stable'])
if __name__=='__main__':unittest.main()

class Revision02Tests(unittest.TestCase):
    image=TrackingTests.image
    def test_low_contrast_square_has_detection_path(self):
        a=np.full((240,320,3),130,np.uint8);cv2.rectangle(a,(100,80),(160,140),(119,119,119),-1)
        found=squares(a);self.assertEqual(len(found),1)
    def test_large_occlusion_not_replaced_with_box(self):
        a=self.image();cv2.rectangle(a,(120,80),(160,115),(220,220,220),-1)
        self.assertFalse(squares(a))
    def test_single_miss_invalidates_then_two_observations_reconfirm(self):
        tracker=WallTracker();im=self.image();depth=np.full((240,320),400,np.uint16);cam={'depth_units_m':.001}
        for i in range(8):r=tracker.process(im,depth,cam,i,squares(im),now=100+i*.1)
        self.assertTrue(r['stable'])
        r=tracker.process(im,depth,cam,8,[],now=100.8);self.assertFalse(r['detected']);self.assertFalse(r['stable'])
        r=tracker.process(im,depth,cam,9,squares(im),now=100.9);self.assertFalse(r['stable'])
        r=tracker.process(im,depth,cam,10,squares(im),now=101.);self.assertTrue(r['stable'])

class FallbackTests(unittest.TestCase):
    image=TrackingTests.image
    def test_roi_candidate_rejected_by_association_gets_full_frame_retry(self):
        import tempfile,threading
        from types import SimpleNamespace
        from unittest.mock import patch
        from wall_target import current_tracking
        im=self.image();target=squares(im)[0];tracker=WallTracker();tracker.last=target
        wrong=squares(self.image(110))
        with tempfile.TemporaryDirectory() as root:
            state=SimpleNamespace(root=Path(root)/'panel_ui',lock=threading.Condition(),wall_tracker=tracker,wall_processing_lock=threading.Lock(),wall_reference_cache=(None,None,None))
            state.frame=lambda:(im,np.full((240,320),400,np.uint16),{'depth_units_m':.001},1)
            with patch('wall_target.roi_squares',return_value=wrong):result=current_tracking(state)
        self.assertTrue(result['detected']);self.assertEqual(result['search_mode'],'full_fallback')
    def test_initial_reference_can_recover_small_camera_reposition(self):
        im=self.image();depth=np.full((240,320),400,np.uint16);cam={'depth_units_m':.001}
        ref={'target':squares(im)[0],'image_sha256':'test'}
        moved=self.image(65);r=WallTracker().process(moved,depth,cam,1,squares(moved),ref,now=100)
        self.assertTrue(r['detected']);self.assertFalse(r['stable'])

import sys,unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
import cv2,numpy as np
from wall_target import squares
from wall_tracking import WallTracker,CenterFilter

class TrackingTests(unittest.TestCase):
    def image(self,shift=0):
        a=np.full((240,320,3),220,np.uint8);cv2.rectangle(a,(100+shift,80),(160+shift,140),(60,70,80),-1);return a
    def test_geometry_rejects_rectangle_and_blank(self):
        self.assertEqual(len(squares(self.image())),1)
        a=np.full((240,320,3),220,np.uint8);self.assertFalse(squares(a))
        cv2.rectangle(a,(70,70),(230,100),(30,30,30),-1);self.assertFalse(squares(a))
    def test_duplicate_frames_do_not_confirm_and_loss_is_not_prediction(self):
        tracker=WallTracker();image=self.image();depth=np.full((240,320),400,np.uint16);cam={'depth_units_m':.001}
        for _ in range(5):r=tracker.process(image,depth,cam,1,squares(image));self.assertFalse(r['stable'])
        tracker.process(image,depth,cam,2,squares(image));r=tracker.process(image,depth,cam,3,squares(image));self.assertTrue(r['stable'])
        r=tracker.process(image,depth,cam,4,[]);self.assertFalse(r['detected']);self.assertIsNone(r['center_filtered'])
    def test_association_rejects_jump(self):
        tracker=WallTracker();depth=np.full((240,320),400,np.uint16);cam={'depth_units_m':.001};a=self.image()
        tracker.process(a,depth,cam,1,squares(a));b=self.image(110)
        self.assertFalse(tracker.process(b,depth,cam,2,squares(b))['detected'])
    def test_filter_reduces_static_jitter(self):
        f=CenterFilter();raw=[];smooth=[]
        for i in range(100):
            point=[100+(-1)**i*2,100];raw.append(point[0]);smooth.append(f.update(point,.1)[0])
        self.assertLess(np.std(smooth[20:]),np.std(raw[20:])*.7)
if __name__=='__main__':unittest.main()

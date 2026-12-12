import sys
from pathlib import Path
import unittest
import cv2
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from lamp_state import orange_measure,fit_lamp,classify,LampTransition

class LampTests(unittest.TestCase):
    def test_button_appearance_change_preserves_location_using_surroundings(self):
        rng=np.random.RandomState(9)
        image=np.full((480,640,3),170,np.uint8)
        image[90:390,180:420]=rng.randint(20,240,(300,240,3),dtype=np.uint8)
        ref={'panel':[180,90,240,300],'button':[300,220],'lamp_radius_px':18}
        cv2.circle(image,(300,220),24,(45,45,45),-1)
        lit=image.copy();cv2.circle(lit,(300,220),24,(0,140,255),-1)
        warp=np.float32([[1,0,9],[0,1,-4],[0,0,1]])
        off=orange_measure(image,ref,image)
        on=orange_measure(image,ref,cv2.warpPerspective(lit,warp,(640,480)))
        self.assertLess(off['orange_fraction'],.01)
        self.assertGreater(on['orange_fraction'],.9)
        self.assertLess(np.linalg.norm(np.array(on['button_pixel'])-[309,216]),2)
        model=fit_lamp([off]*3,[on]*3)
        self.assertEqual(classify(model,off),'off');self.assertEqual(classify(model,on),'on')
    def test_overlapping_or_insufficient_calibration_rejected(self):
        with self.assertRaises(ValueError):fit_lamp([{'orange_fraction':.1}]*2,[{'orange_fraction':.9}]*3)
        with self.assertRaises(ValueError):fit_lamp([{'orange_fraction':.2}]*3,[{'orange_fraction':.21}]*3)
    def test_transition_requires_off_then_three_consecutive_on(self):
        transition=LampTransition()
        self.assertEqual(transition.update('off'),'off')
        self.assertEqual(transition.update('on'),'confirming_on')
        self.assertEqual(transition.update('unknown'),'unknown')
        self.assertEqual(transition.update('on'),'confirming_on')
        transition.update('on');self.assertEqual(transition.update('on'),'off_to_on_confirmed')
        already=LampTransition();already.update('on');already.update('on')
        self.assertEqual(already.update('on'),'already_on')

if __name__=='__main__':unittest.main()

import sys,unittest,tempfile,json
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
import cv2,numpy as np
from panel_web import PanelState
from hand_tracking import HandTracker

class EnrollmentTests(unittest.TestCase):
    def scene(self,textured=True):
        im=np.full((240,320,3),200,np.uint8);dep=np.full((240,320),2000,np.uint16)
        patch=np.random.RandomState(13).randint(10,110,(100,110)).astype(np.uint8) if textured else np.full((100,110),20,np.uint8)
        im[80:180,120:230]=patch[:,:,None];dep[80:180,120:230]=300
        # Contact tip itself is dark/smooth; usable texture is farther along finger.
        im[105:140,120:155]=15
        return im,dep,{'depth_units_m':.001}
    def test_saved_reference_passes_actual_tracker(self):
        with tempfile.TemporaryDirectory() as tmp:
            s=PanelState(Path(tmp)/'panel_ui');folder=Path(tmp)/'capture';folder.mkdir()
            im,d,c=self.scene();cv2.imwrite(str(folder/'color.png'),im)
            s.frozen['sample']=(folder,c,im,d)
            out=s.save_hand({'confirmed':True,'id':'sample','point':[130.,120.]})
            self.assertTrue(out['self_check']);ref=json.loads(Path(out['path']).read_text())
            self.assertEqual(ref['button'],[130.,120.])
            self.assertTrue(HandTracker(im,ref,d).locate(im,d,c)['matched'])
    def test_failed_enrollment_preserves_last_reference(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp);s=PanelState(root/'panel_ui');folder=root/'capture';folder.mkdir()
            target=root/'servo';target.mkdir();(target/'hand_current.json').write_text('previous')
            im,d,c=self.scene(False);cv2.imwrite(str(folder/'color.png'),im);s.frozen['sample']=(folder,c,im,d)
            with self.assertRaises(ValueError):s.save_hand({'confirmed':True,'id':'sample','point':[130.,120.]})
            self.assertEqual((target/'hand_current.json').read_text(),'previous')

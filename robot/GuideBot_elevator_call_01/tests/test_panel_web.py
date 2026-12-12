import json
from pathlib import Path
import sys
import tempfile
import threading
import unittest
import urllib.request
import urllib.error
import cv2
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from panel_web import PanelState, make_handler
from http.server import ThreadingHTTPServer

class PanelWebTests(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory()
        self.state=PanelState(self.temp.name)
        self.color=np.full((480,640,3),180,np.uint8)
        self.color[90:390,180:420]=np.random.RandomState(7).randint(20,240,(300,240,3),dtype=np.uint8)
        self.depth=np.full((480,640),900,np.uint16)
        self.meta=dict(depth_units_m=.001,depth_aligned_to='color',width=640,height=480)
        self.state.update(self.color,self.depth,self.meta)
    def tearDown(self):self.temp.cleanup()
    def test_freeze_keeps_corresponding_color_and_depth_when_live_changes(self):
        shot=self.state.freeze('lab')
        self.state.update(np.zeros_like(self.color),self.depth*2,self.meta)
        saved=self.state.save(dict(id=shot['id'],panel=[180,90,240,300],button=[300,220]))
        self.assertAlmostEqual(saved['depth_m'],.9)
        restored=PanelState(self.temp.name)
        self.assertEqual(restored.latest['lab'],saved['id'])
        with self.assertRaises(FileExistsError):self.state.save(dict(id=shot['id'],panel=[180,90,240,300],button=[300,220]))
        with self.assertRaisesRegex(ValueError,'不能混用'):self.state.match(saved['id'],'competition')
        warp=np.float32([[1,0,10],[0,1,-5],[0,0,1]])
        self.state.update(cv2.warpPerspective(self.color,warp,(640,480)),self.depth,self.meta)
        report=self.state.match(saved['id'],'lab')
        self.assertTrue(report['matched'],report)
        self.assertLess(np.linalg.norm(np.array(report['button_pixel'])-[310,215]),2)
        self.assertFalse(report['robot_control'])
    def test_invalid_selection_missing_depth_and_stale_frame_rejected(self):
        shot=self.state.freeze('lab')
        with self.assertRaisesRegex(ValueError,'outside_panel'):
            self.state.save(dict(id=shot['id'],panel=[180,90,240,300],button=[10,10]))
        self.state.update(self.color,np.zeros_like(self.depth),self.meta)
        shot=self.state.freeze('lab')
        with self.assertRaisesRegex(ValueError,'depth_missing'):
            self.state.save(dict(id=shot['id'],panel=[180,90,240,300],button=[300,220]))
        self.state.last_time-=4
        with self.assertRaises(ValueError):self.state.freeze('lab')
    def test_hand_preparation_requires_explicit_contact_point_and_valid_roi(self):
        state=PanelState(Path(self.temp.name)/'panel_ui')
        state.update(self.color,self.depth,self.meta)
        shot=state.freeze('lab')
        with self.assertRaises(ValueError):state.save_hand(dict(id=shot['id'],point=[300,220]))
        with self.assertRaises(ValueError):state.save_hand(dict(id=shot['id'],point=[10,10],confirmed=True))
        saved=state.save_hand(dict(id=shot['id'],point=[300,220],confirmed=True))
        record=json.loads(Path(saved['path']).read_text())
        self.assertTrue(record['actual_contact_point_confirmed_by_operator'])
        self.assertFalse(record['hand_eye_calibrated'])

    def test_http_freeze_save_and_reject_foreign_origin(self):
        server=ThreadingHTTPServer(('127.0.0.1',0),make_handler(self.state))
        worker=threading.Thread(target=server.serve_forever,daemon=True);worker.start()
        url='http://127.0.0.1:'+str(server.server_port)
        def post(path,body,origin=None):
            headers={'Content-Type':'application/json'}
            if origin:headers['Origin']=origin
            request=urllib.request.Request(url+path,data=json.dumps(body).encode(),headers=headers)
            with urllib.request.urlopen(request,timeout=5) as response:return json.load(response)
        try:
            shot=post('/api/freeze',{'scene':'lab'})
            with urllib.request.urlopen(url+shot['image']) as response:self.assertEqual(response.headers['Content-Type'],'image/jpeg')
            saved=post('/api/save',dict(id=shot['id'],panel=[180,90,240,300],button=[300,220]))
            self.assertTrue(Path(saved['reference']).is_file())
            with self.assertRaises(urllib.error.HTTPError) as exc:post('/api/freeze',{'scene':'lab'},'http://foreign.example')
            self.assertEqual(exc.exception.code,403)
        finally:server.shutdown();server.server_close();worker.join()

if __name__=='__main__':unittest.main()

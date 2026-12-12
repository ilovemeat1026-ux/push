import sys,unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
import numpy as np
from visual_calibration_data import summarize,SLOTS
class CalibrationTests(unittest.TestCase):
 def rows(self):
  rows=[];seq=0;J=np.array([[.2,.01,.02],[.02,.3,.01],[.01,.01,.15]])
  for axis in range(3):
   for kind in ['base','step','returned']:
    for i in range(10):
     q=np.zeros(10);q[SLOTS[axis]]=.02 if kind=='step' else 0.;seq+=1
     rows.append(dict(phase=str(axis)+':'+kind,sequence=seq,q=q.tolist(),relative_xyz_m=(J@q[SLOTS]).tolist()))
  return rows,J
 def test_recovers_measured_mapping(self):
  rows,J=self.rows();result=summarize(rows);np.testing.assert_allclose(result['jacobian_m_per_rad'],J);self.assertFalse(result['motion_enabled'])
 def test_duplicate_frames_do_not_count(self):
  rows,_=self.rows()
  for r in rows:r['sequence']=1
  with self.assertRaisesRegex(ValueError,'独立帧不足'):summarize(rows)
 def test_no_measured_joint_motion_rejected(self):
  rows,_=self.rows()
  for r in rows:r['q']=[0.]*10
  with self.assertRaisesRegex(ValueError,'实测关节'):summarize(rows)
 def test_return_error_rejected(self):
  rows,_=self.rows()
  for r in rows:
   if r['phase']=='1:returned':r['relative_xyz_m']=[.01,0,0]
  with self.assertRaisesRegex(ValueError,'返回重复性'):summarize(rows)
 def test_degenerate_mapping_rejected(self):
  rows,_=self.rows()
  for r in rows:r['relative_xyz_m'][2]=0
  with self.assertRaisesRegex(ValueError,'映射退化'):summarize(rows)
 def test_nan_rejected(self):
  rows,_=self.rows();rows[0]['q'][0]=float('nan')
  with self.assertRaises(ValueError):summarize(rows)

from run_visual_calibration import Observer
import time
class ObservationGateTests(unittest.TestCase):
 def observer(self):
  o=Observer.__new__(Observer);o.hashes={};o.camera={'cx':320,'cy':240,'fx':600,'fy':600}
  responses={'/api/status':{'ready':True,'age_s':.05,'sequence':10},'/api/hand-track':{'matched':True,'position_3d_valid':True,'sequence':10,'position_camera_m':[.02,.02,.3]},'/api/wall/status':{'detected':True,'reference_saved':True,'sequence':10,'depth_m':.5,'target':{'center':[350,250]}}}
  o.get=lambda name:responses[name];return o,responses
 def test_observation_has_real_3d_and_margin(self):
  o,_=self.observer();r=o.observe();self.assertEqual(r['sequence'],10)
 def test_depth_loss_does_not_create_sample(self):
  o,res=self.observer();res['/api/hand-track']['position_3d_valid']=False
  with self.assertRaisesRegex(ValueError,'深度无效'):o.observe()
 def test_stale_camera_rejected(self):
  o,res=self.observer();res['/api/status']['age_s']=.6
  with self.assertRaisesRegex(ValueError,'超时'):o.observe()
 def test_desynchronized_frames_rejected(self):
  o,res=self.observer();res['/api/wall/status']['sequence']=5
  with self.assertRaisesRegex(ValueError,'不同步'):o.observe()
 def test_close_wall_rejected(self):
  o,res=self.observer();res['/api/wall/status']['depth_m']=.38
  with self.assertRaisesRegex(ValueError,'间隙不足'):o.observe()
 def test_unsaved_target_rejected(self):
  o,res=self.observer();res['/api/wall/status']['reference_saved']=False
  with self.assertRaisesRegex(ValueError,'目标丢失'):o.observe()

class StartupGateTests(ObservationGateTests):
 def test_retracted_hand_allows_startup_but_not_calibration(self):
  o,res=self.observer();res['/api/hand-track']={'matched':False,'sequence':10}
  self.assertEqual(o.startup_check(),10)
  with self.assertRaisesRegex(ValueError,'指端或保存的目标丢失'):o.observe()
 def test_startup_never_requests_live_hand(self):
  o,res=self.observer();res.pop('/api/hand-track')
  self.assertEqual(o.startup_check(),10)
 def test_startup_rejects_unsaved_wall(self):
  o,res=self.observer();res['/api/wall/status']['reference_saved']=False
  with self.assertRaisesRegex(ValueError,'墙面目标丢失'):o.startup_check()
 def test_startup_rejects_stale_wall_frame(self):
  o,res=self.observer();res['/api/wall/status']['sequence']=2
  with self.assertRaisesRegex(ValueError,'未更新'):o.startup_check()

from run_visual_calibration import TelemetryReader
import os,tempfile,json
class TelemetryTransportTests(unittest.TestCase):
 def test_pipe_records_without_terminal_output(self):
  with tempfile.TemporaryDirectory() as tmp:
   class Sink:
    def __init__(self):self.states=[]
    def update(self,s):self.states.append(s)
   sink=Sink();r,w=os.pipe();reader=TelemetryReader(r,sink,Path(tmp)/'states.jsonl');reader.start()
   state={'phase':'ready','measured':[0.]*10,'command':[0.]*10,'sampled_monotonic':time.monotonic()}
   os.write(w,(json.dumps(state)+'\n').encode());os.close(w);reader.join(timeout=1)
   self.assertFalse(reader.is_alive());self.assertEqual(len(sink.states),1)
   self.assertEqual(json.loads((Path(tmp)/'states.jsonl').read_text())['phase'],'ready')
 def test_stale_native_state_never_accepted(self):
  with tempfile.TemporaryDirectory() as tmp:
   class Sink:
    def update(self,s):raise AssertionError('stale report accepted')
   r,w=os.pipe();reader=TelemetryReader(r,Sink(),Path(tmp)/'states.jsonl');reader.start()
   state={'phase':'ready','measured':[0.]*10,'command':[0.]*10,'sampled_monotonic':time.monotonic()-1}
   os.write(w,(json.dumps(state)+'\n').encode());os.close(w);reader.join(timeout=1)
   self.assertFalse(reader.is_alive());self.assertEqual((Path(tmp)/'states.jsonl').read_text(),'')

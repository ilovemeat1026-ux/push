import unittest,sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
import numpy as np
from visual_calibration_data import summarize,SLOTS
from approach_policy import Approach
class IntegratedTest(unittest.TestCase):
 def test_measured_calibration_then_repeated_hover_steps(self):
  q=np.zeros(10);q[SLOTS]=[-.9,-.1,.4];relative=np.array([.04,0,-.1]);J=np.eye(3)*.3;rows=[];seq=0
  for axis,amplitude in enumerate([.04,.02,.02]):
   for phase in ('base','step','returned'):
    dq=np.zeros(3)
    if phase=='step':dq[axis]=amplitude
    measured=q.copy();measured[SLOTS]+=dq
    for _ in range(8):
     seq+=1;rows.append(dict(phase=str(axis)+':'+phase,sequence=seq,relative_xyz_m=(relative+J@dq).tolist(),q=measured.tolist()))
  mapping=summarize(rows);policy=Approach(mapping,q)
  finger=np.array([.04,0,.4]);target=np.array([0,0,.5]);result={}
  for _ in range(70):
   policy.update_model(finger-target,q);result=policy.plan(finger,target,[0,0,-1],q)
   if result['done']:break
   delta=np.array(result['dq']);q[SLOTS]+=delta;finger+=J@delta
   self.assertGreaterEqual(target[2]-finger[2],.03)
  self.assertTrue(result['done']);self.assertAlmostEqual(target[2]-finger[2],.04,delta=.004)

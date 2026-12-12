import json
from pathlib import Path
import sys
import tempfile
import unittest
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from raise_plan import Kinematics,SDK_NAMES,RIGHT,solve,stage_path
from working_pose import load_approved,FLAGS
ROOT=Path(__file__).resolve().parents[1]

class RaisePlanTests(unittest.TestCase):
    def setUp(self):
        self.sample=json.loads((ROOT/'evidence/standing/20261208_readonly_posture.json').read_text())
        self.q=dict(zip(SDK_NAMES,self.sample['q_rad']))
    def test_fast_arm_chain_matches_full_urdf_for_both_models(self):
        for variant in ('23','29'):
            model=Kinematics(ROOT/'assets/kinematics'/('g1_'+variant+'dof.urdf'));base,_=model.ground_root(self.q,self.sample['rpy'])
            right=np.array([self.q[name] for name in RIGHT]);right[0]=-.9;right[3]=1.2
            values=dict(self.q);values.update(zip(RIGHT,right))
            child=model.joints['right_wrist_roll_joint']['child']
            full=model.frames(values,base)[child]
            point,axis,_,_=model.right_chain(self.q,base)(right,np.zeros(3))
            np.testing.assert_allclose(point,full[:3,3],atol=1e-10);np.testing.assert_allclose(axis,full[:3,0],atol=1e-10)
    def test_height_solution_and_path_are_model_preview_only(self):
        model=Kinematics(ROOT/'assets/kinematics/g1_23dof.urdf');base,_=model.ground_root(self.q,self.sample['rpy'])
        target=np.array([.48,-.18,1.10]);tcp=np.array([.18,0,0])
        result,pose=solve(model,self.q,base,target,tcp)
        self.assertLess(np.linalg.norm(result['point']-target),.005)
        self.assertLess(abs(result['axis'][2]),.05)
        start=np.array([self.q[name] for name in RIGHT]);stages=stage_path(start,result['q'],pose,tcp)
        previous=start
        for stage in stages:
            q=np.asarray(stage['right_q_rad']);self.assertLessEqual(np.max(abs(q-previous)),.1200001)
            self.assertLessEqual(np.max(abs(q-previous))/stage['duration_s'],.0600001);previous=q
        self.assertGreater(len(stages),10)
    def test_preview_is_rejected_until_actual_geometry_and_path_reviewed(self):
        file=ROOT/'evidence/raise_previews/g1_23_example_110cm.json';plan=json.loads(file.read_text())
        with tempfile.TemporaryDirectory() as folder:
            target=Path(folder)/'plan.json';target.write_text(json.dumps(plan))
            with self.assertRaises(ValueError):load_approved(target)
            for key in FLAGS:plan[key]=True
            target.write_text(json.dumps(plan));self.assertGreater(len(load_approved(target)['stages']),0)
            plan['stages'][0]['duration_s']=.1;target.write_text(json.dumps(plan))
            with self.assertRaises(ValueError):load_approved(target)
if __name__=='__main__':unittest.main()

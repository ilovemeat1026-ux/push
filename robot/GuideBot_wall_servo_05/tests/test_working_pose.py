import sys,unittest,tempfile,json
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
import numpy as np
from working_pose import derive
class WorkingTests(unittest.TestCase):
 def test_derives_slow_shoulder_section_without_mutating_original(self):
  q=np.zeros(10);q[5]=-.9;q[8]=.2;source=dict(command_path_rad=[q.tolist(),q.tolist()],measured_end_rad=q.tolist());target=q.copy();target[5]-=.12;actual=target.copy();actual[5]+=.08
  result=derive(source,target,actual);self.assertEqual(len(source['command_path_rad']),2)
  added=np.asarray(result['command_path_rad']);self.assertLessEqual(np.max(np.abs(np.diff(added[:,5]))),.0050001);np.testing.assert_allclose(added[-1],target)
 def test_other_joint_changes_and_excess_raise_are_rejected(self):
  q=np.zeros(10);source=dict(command_path_rad=[q.tolist(),q.tolist()])
  for slot,change in ((6,.02),(5,-.2)):
   bad=q.copy();bad[slot]+=change
   with self.assertRaises(ValueError):derive(source,bad,bad)

class BundleTests(unittest.TestCase):
 def test_bundle_reuses_only_current_refs_source_and_actual_working_pose(self):
  from working_pose import bind
  from mapping_store import working_bundle,reference_hashes,PERCEPTION_MODEL
  with tempfile.TemporaryDirectory() as d:
   root=Path(d);folder=root/'sessions'/'1';folder.mkdir(parents=True);source=root/'source.json';refs=[root/'hand',root/'wall']
   q=np.zeros(10);q[5]=-.9;q[8]=.2;original=dict(command_path_rad=[q.tolist(),q.tolist()],measured_end_rad=q.tolist());source.write_text(json.dumps(original))
   for r in refs:r.write_text('same')
   target=q.copy();target[5]-=.12
   mapping=dict(perception_model=PERCEPTION_MODEL,reference_sha256=reference_hashes(refs),sdk_joint_indices=[22,23,25],jacobian_m_per_rad=(np.eye(3)*.3).tolist(),joint_center_rad=target[[5,6,8]].tolist())
   result=bind(folder,mapping,source,original,target,target);(folder/'mapping.json').write_text(json.dumps(result))
   found,_,preset=working_bundle(root,refs,source);self.assertIsNotNone(found);self.assertEqual(preset,folder/'working_preset.json')
   refs[0].write_text('changed');self.assertEqual(working_bundle(root,refs,source),(None,None,None))

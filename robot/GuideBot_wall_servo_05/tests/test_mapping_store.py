import unittest,tempfile,json,sys,hashlib
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from mapping_store import latest,compatible,reference_hashes,PERCEPTION_MODEL
class MappingTests(unittest.TestCase):
 def test_changed_reference_or_preset_cannot_reuse_map(self):
  with tempfile.TemporaryDirectory() as d:
   p=Path(d);refs=[p/'hand',p/'wall'];preset=p/'preset'
   for f in refs+[preset]:f.write_text('original')
   m=dict(perception_model=PERCEPTION_MODEL,reference_sha256=reference_hashes(refs),preset_sha256=hashlib.sha256(preset.read_bytes()).hexdigest(),sdk_joint_indices=[22,23,25],jacobian_m_per_rad=[[.3,0,0],[0,.3,0],[0,0,.3]],joint_center_rad=[-.9,-.1,.2])
   self.assertTrue(compatible(m,refs,preset));refs[0].write_text('new contact');self.assertFalse(compatible(m,refs,preset));refs[0].write_text('original');preset.write_text('changed');self.assertFalse(compatible(m,refs,preset))
 def test_missing_or_corrupt_mapping_requests_real_calibration(self):
  with tempfile.TemporaryDirectory() as d:
   p=Path(d);f=p/'sessions'/'1';f.mkdir(parents=True);(f/'mapping.json').write_text('bad json')
   self.assertEqual(latest(p,[],p/'missing'),(None,None))

"""Offline replay of the last actual press. Never initializes robot DDS."""
import json,sys,importlib.util,copy,unittest,tempfile,subprocess
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
PRESS=ROOT.parent/('GuideBot_wall_target_press_contact_candidate_v2' if ROOT.name.endswith('candidate_v2') else 'GuideBot_wall_target_press_01')
sys.path.insert(0,str(ROOT));sys.path.insert(0,str(PRESS))
spec=importlib.util.spec_from_file_location('contact_candidate',ROOT/'press_contact_planner.py');planner=importlib.util.module_from_spec(spec);spec.loader.exec_module(planner)
spec=importlib.util.spec_from_file_location('stance_candidate',ROOT/'stance.py');stance=importlib.util.module_from_spec(spec);spec.loader.exec_module(stance);stance.prepare=planner.prepare
CASE=Path('/home/lxy/.local/state/guidebot/auto_wall_press_01/20261211_194203_851631/scene_0.json')
CAL=Path.home()/'.local/state/guidebot/camera_body_calibration_01/current.json'
URDF=Path('/home/lxy/GuideBot_elevator_call_01/assets/kinematics/g1_23dof.urdf')
class Replay(unittest.TestCase):
 def test_profile_explains_reported_gap(self):
  p=json.loads((ROOT/'contact_gap_profile.json').read_text());self.assertAlmostEqual(p['reference_model_gap_m']+p['clearance_offset_m'],.02);self.assertLessEqual(p['clearance_offset_m'],.03)
 def test_native_no_dds_self_test(self):
  subprocess.run([str(PRESS/'build/target_press_quick_r3'),'--self-test'],check=True)
 def test_changed_calibration_rejected(self):
  c=json.loads(CAL.read_text());c['T_torso_from_camera'][0][3]+=.001;case=json.loads(CASE.read_text())
  with self.assertRaisesRegex(ValueError,'标定已变化'):planner.prepare(case['state'],c,case['scene'],URDF)
 def test_legacy_plan_uses_zero_correction(self):
  old=CASE.parent/'arm_plan.json';r=subprocess.run([str(PRESS/'build/target_press_quick_r3'),'--verify-contact-plan',str(old)],capture_output=True,text=True)
  self.assertEqual(r.returncode,0,r.stderr);self.assertEqual(json.loads(r.stdout)['clearance_offset_m'],0)
 def test_excessive_correction_rejected_by_native(self):
  p=json.loads((CASE.parent/'arm_plan.json').read_text());p['contact_clearance_offset_m']=.03001
  with tempfile.NamedTemporaryFile(mode='w',suffix='.json') as f:
   json.dump(p,f);f.flush();r=subprocess.run([str(PRESS/'build/target_press_quick_r3'),'--verify-contact-plan',f.name],capture_output=True,text=True);self.assertNotEqual(r.returncode,0);self.assertIn('correction',r.stderr)
 def test_full_stance_plan_and_native_contact_validation(self):
  case=json.loads(CASE.read_text());cal=json.loads(CAL.read_text());result=stance.choose(case['state'],cal,case['scene'],URDF)
  p=result['plan'];self.assertGreater(p['contact_clearance_offset_m'],.02);self.assertLessEqual(p['predicted_mesh_end_gap_m'],-.002);self.assertGreaterEqual(p['predicted_mesh_end_gap_m'],-.003)
  file=ROOT/'offline_contact_plan.json';file.write_text(json.dumps(p));r=subprocess.run([str(PRESS/'build/target_press_quick_r3'),'--verify-contact-plan',str(file)],capture_output=True,text=True);print('REPLAY',json.dumps(dict(adjustment=result['adjustment'],press_travel_m=p['press_max_travel_m'],corrected_gap=p['predicted_mesh_end_gap_m'],raw_gap=p['predicted_raw_mesh_end_gap_m'],native=r.stdout)));self.assertEqual(r.returncode,0,r.stderr)
if __name__=='__main__':unittest.main(verbosity=2)

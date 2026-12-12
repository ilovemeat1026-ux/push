import hashlib, importlib.util, json, tempfile, unittest
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
def load(name):
    spec=importlib.util.spec_from_file_location(name,ROOT/'scripts'/(name+'.py'))
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module);return module
prepare=load('prepare_workspace');calibration=load('restore_calibration')
class WorkspaceTests(unittest.TestCase):
    def test_paths_relocated_without_changing_runtime_state_home(self):
        source="Path('/home/lxy/GuideBot_arm_geometry_01'); Path.home()/'GuideBot_wall_servo_05/tools/check_arm_conflicts.py'; Path.home()/'.local/state'; '/home/lxy/.local/state'; '100.101.36.77'"
        result=prepare.relocate(source,Path('/tmp/robot_ws'),'127.0.0.1',Path('/opt/sdk'),Path('/home/tester'))
        self.assertNotIn('/home/lxy',result);self.assertIn('/tmp/robot_ws/GuideBot_wall_servo_05',result)
        self.assertIn("Path.home()/'.local/state'",result);self.assertIn('/home/tester/.local/state',result)
    def test_refuses_existing_workspace(self):
        with tempfile.TemporaryDirectory() as folder:
            p=Path(folder);(p/'existing.txt').write_text('keep')
            with self.assertRaises(ValueError):prepare.prepare(p)
            self.assertEqual((p/'existing.txt').read_text(),'keep')
    def test_dry_run_does_not_create_destination(self):
        with tempfile.TemporaryDirectory() as folder:
            p=Path(folder)/'new';prepare.prepare(p,dry_run=True);self.assertFalse(p.exists())
    def test_calibration_restored_exactly_and_never_overwritten(self):
        with tempfile.TemporaryDirectory() as folder:
            p=Path(folder)/'cal.json';calibration.restore(p)
            self.assertEqual(p.read_bytes(),(ROOT/'config/robot/calibration_snapshot.json').read_bytes())
            with self.assertRaises(FileExistsError):calibration.restore(p)
if __name__=='__main__':unittest.main()

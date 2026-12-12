import ast,unittest
from pathlib import Path
SOURCE=Path(__file__).resolve().parents[1]/'run.py'
class Tests(unittest.TestCase):
 def setUp(self):
  n=next(n for n in ast.parse(SOURCE.read_text()).body if isinstance(n,ast.FunctionDef) and n.name=='retryable_precheck');g={};exec(compile(ast.Module(body=[n],type_ignores=[]),str(SOURCE),'exec'),g);self.check=g['retryable_precheck'];self.r=dict(schema_version=1,phase='precheck',motor_commands_sent=0,retryable=True)
 def test_confirmed_no_command_can_wait(self):self.assertTrue(self.check(2,self.r,False))
 def test_started_process_never_retries_as_precheck(self):self.assertFalse(self.check(2,self.r,True))
 def test_unknown_or_crashed_child_is_not_ignored(self):self.assertFalse(self.check(-6,self.r,False));self.assertFalse(self.check(2,None,False))
 def test_hard_rejection_stops(self):self.r['retryable']=False;self.assertFalse(self.check(2,self.r,False))
 def test_nonzero_commands_not_precheck(self):self.r['motor_commands_sent']=1;self.assertFalse(self.check(2,self.r,False))

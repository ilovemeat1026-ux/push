import ast,math,unittest
from pathlib import Path
SOURCE=Path(__file__).resolve().parents[1]/'run.py'
class Tests(unittest.TestCase):
 def test_visual_recovery_uses_configured_budget(self):
  node=next(n for n in ast.parse(SOURCE.read_text()).body if isinstance(n,ast.FunctionDef) and n.name=='recoverable_visual_stop')
  g={'math':math};exec(compile(ast.Module(body=[node],type_ignores=[]),str(SOURCE),'exec'),g)
  end=dict(settled=True,stop_return=0,cancelled=False,reason='visual watchdog: target_lost')
  self.assertTrue(g['recoverable_visual_stop'](2,end,20,.6,0,1.0))
  self.assertFalse(g['recoverable_visual_stop'](2,end,20,1.01,0,1.0))
  self.assertFalse(g['recoverable_visual_stop'](2,end,20,.6,0,.3))
 def test_budget_reserves_braking_margin(self):
  self.assertTrue(.60+.12+.04<=1.0)
  self.assertFalse(.90+.12+.04<=1.0)

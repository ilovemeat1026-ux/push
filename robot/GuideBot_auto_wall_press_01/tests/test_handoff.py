"""Real local PTYs and fake arm child only; no SDK or robot connectivity."""
import ast,json,os,pty,select,signal,subprocess,sys,tempfile,time,unittest
from pathlib import Path
SOURCE=Path(__file__).resolve().parents[1]/'run.py'
CHILD=r'''#!/usr/bin/env python3
import sys,os,time,json,signal
from pathlib import Path
out=Path(sys.argv[1]).parent
(out/'child.pid').write_text(str(os.getpid()))
def stop(*a):
 (out/'cancelled').write_text('yes');raise SystemExit(0)
signal.signal(signal.SIGINT,stop)
request=json.loads(Path(sys.argv[1]).read_text())
if request.get('exit_early'):
 print('rejected',flush=True);raise SystemExit(7)
prompt='输入 RUN 并回车：\n'.encode()
os.write(1,prompt[:7]);time.sleep(.02);os.write(1,prompt[7:])
first=sys.stdin.readline().strip()
(out/'received_run').write_text(first)
print('输入 RUN 并回车：',flush=True)
print('[PRESS_READY]',flush=True)
second=sys.stdin.readline().strip()
(out/'received_press').write_text(second)
raise SystemExit(0 if first=='RUN' and second=='PRESS' else 9)
'''
RUNNER=r'''
import ast,os,sys,signal,json,pty,select,subprocess,time
from pathlib import Path
src=Path(sys.argv[1]);folder=Path(sys.argv[2]);P=folder/'fixture'
node=next(n for n in ast.parse(src.read_text()).body if isinstance(n,ast.FunctionDef) and n.name=='arm_handoff')
exec(compile(ast.Module(body=[node],type_ignores=[]),str(src),'exec'),globals())
try:result=arm_handoff(folder/'plan.json',folder)
except KeyboardInterrupt:result=130
(folder/'result.json').write_text(json.dumps(result))
'''
class HandoffTests(unittest.TestCase):
 def exercise(self,exit_early=False,cancel=False):
  with tempfile.TemporaryDirectory() as d:
   folder=Path(d);exe=folder/'fixture/build/target_press_quick_r3';exe.parent.mkdir(parents=True);exe.write_text(CHILD);exe.chmod(0o755)
   (folder/'plan.json').write_text(json.dumps(dict(exit_early=exit_early)))
   runner=folder/'runner.py';runner.write_text(RUNNER)
   master,slave=pty.openpty();child=subprocess.Popen([sys.executable,str(runner),str(SOURCE),str(folder)],stdin=slave,stdout=slave,stderr=slave,start_new_session=True);os.close(slave)
   output=b'';sent=False;deadline=time.monotonic()+6
   try:
    while time.monotonic()<deadline and child.poll() is None:
     ready,_,_=select.select([master],[],[],.05)
     if ready:
      try:data=os.read(master,8192)
      except OSError:break
      output+=data
     if b'[PRESS_READY]' in output and not sent:
      self.assertFalse((folder/'received_press').exists(),'PRESS was sent without an operator')
      if cancel:child.send_signal(signal.SIGINT)
      else:os.write(master,b'PRESS\n')
      sent=True
    child.wait(timeout=3)
    self.assertTrue((folder/'result.json').exists(),output.decode(errors='replace'))
    result=json.loads((folder/'result.json').read_text())
    if exit_early:self.assertEqual(result,7)
    elif cancel:
     self.assertEqual(result,130);self.assertTrue((folder/'cancelled').exists())
    else:
     self.assertEqual(result,0,output.decode(errors='replace'));self.assertEqual((folder/'received_run').read_text(),'RUN');self.assertEqual((folder/'received_press').read_text(),'PRESS')
    if (folder/'child.pid').exists():
     pid=int((folder/'child.pid').read_text())
     with self.assertRaises(ProcessLookupError):os.kill(pid,0)
   finally:
    if child.poll() is None:child.kill();child.wait()
    os.close(master)
 def test_fragmented_and_repeated_run_prompt_and_manual_press(self):self.exercise()
 def test_arm_rejection_is_propagated(self):self.exercise(exit_early=True)
 def test_cancel_reaches_child_and_reaps_it(self):self.exercise(cancel=True)
if __name__=='__main__':unittest.main()

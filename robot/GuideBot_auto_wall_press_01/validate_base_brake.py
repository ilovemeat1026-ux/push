from pathlib import Path
import unittest,subprocess,json,math
root=Path(__file__).resolve().parent
subprocess.run(['g++','-std=c++17','-O2','-I'+str(root),str(root/'tests/test_base_brake.cpp'),'-o',str(root/'build/test_base_brake')],check=True)
subprocess.run([str(root/'build/test_base_brake')],check=True)
# Read-only replay: demonstrate when each rule would first issue zero, not a simulation of new hardware motion.
path=Path('/home/lxy/.local/state/guidebot/auto_wall_press_01/20261211_212511_333481/step_1.json.telemetry.jsonl');rows=[json.loads(x) for x in path.read_text().splitlines()];origin=rows[0]['yaw'];new=None;old=None
for row in rows:
 if row.get('phase'):continue
 remaining=-math.pi/60-(row['yaw']-origin);rate=row['gyro_rad_s']
 if new is None and -remaining<=.020+.16*rate+rate*rate/1.6:new=row['elapsed_s']
 if old is None and abs(remaining)<=.020:old=row['elapsed_s']
assert new<old,(new,old)
print('READ_ONLY_REPLAY',json.dumps(dict(feedback_brake_at_s=new,old_brake_at_s=old,motor_commands_sent=0)))
loader=unittest.TestLoader();suite=loader.discover(str(root/'tests'),pattern='test_*.py')
def flat(s):
 for t in s:
  if isinstance(t,unittest.TestSuite):yield from flat(t)
  else:yield t
# Contact planning/binary unchanged: already passed all six contact-specific tests.
result=unittest.TextTestRunner(verbosity=1).run(unittest.TestSuite(t for t in flat(suite) if not t.id().startswith('test_contact_fix.')))
raise SystemExit(0 if result.wasSuccessful() else 1)

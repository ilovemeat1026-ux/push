import sys
from pathlib import Path
import unittest
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from servo.core import Coordinator,Observation,Phase,Limits

class FakeArm:
    def __init__(self):self.tip=np.array([.005,0.,.48]);self.J=np.eye(3)*.3;self.steps=[];self.has_released=False;self.held=0;self.hover=None
    def check_ready(self):pass
    def ready_for_vision(self):return True
    def idle(self):return True
    def step(self,dq,sequence,stamp,press=False):self.steps.append((np.asarray(dq),press));self.tip+=self.J@dq
    def hold(self):self.held+=1
    def mark_hover(self):self.hover=self.tip.copy()
    def enable_contact_guard(self):pass
    def retract_and_release(self):self.has_released=True
    def released(self):return self.has_released
    def emergency_release(self):self.has_released=True

class AutoServoTests(unittest.TestCase):
    def obs(self,arm,index,lamp='off'):
        now=index*.1
        return Observation(index,now-.01,arm.tip.copy(),np.array([0,0,.5]),np.array([0,0,-1]),lamp,True,True),now
    def test_full_feedback_alignment_press_light_stop_and_retract(self):
        arm=FakeArm();c=Coordinator(arm,arm.J)
        for i in range(1,160):
            o,now=self.obs(arm,i,'on' if arm.tip[2]>=.5005 else 'off');c.tick(o,now)
            if c.phase in (Phase.DONE,Phase.FAILED):break
        self.assertEqual(c.phase,Phase.DONE)
        self.assertEqual(c.result,'off_to_on_confirmed');self.assertTrue(arm.released())
        self.assertTrue(any(press for _,press in arm.steps));self.assertLessEqual(c.press_m,.006001)
        self.assertTrue(all(np.max(np.abs(dq))<=.005001 for dq,_ in arm.steps))
    def test_no_light_retracts_at_bound_instead_of_pressing_forever(self):
        arm=FakeArm();c=Coordinator(arm,arm.J)
        for i in range(1,160):
            o,now=self.obs(arm,i);c.tick(o,now)
            if c.phase in (Phase.DONE,Phase.FAILED):break
        self.assertEqual(c.phase,Phase.FAILED);self.assertEqual(c.reason,'press_distance_or_time_limit')
        self.assertTrue(arm.released());self.assertLessEqual(c.press_m,.006001)
    def test_tracking_loss_and_stale_frames_stop_motion(self):
        for kind in ('lost','stale'):
            arm=FakeArm();c=Coordinator(arm,arm.J)
            for i in (1,2):o,now=self.obs(arm,i);c.tick(o,now)
            o,now=self.obs(arm,3)
            if kind=='lost':o.hand_visible=False
            else:o.monotonic=now-2
            c.tick(o,now);c.tick(None,now+.1)
            self.assertEqual(c.phase,Phase.FAILED);self.assertEqual(len(arm.steps),0);self.assertTrue(arm.released())
    def test_already_lit_does_not_press(self):
        arm=FakeArm();c=Coordinator(arm,arm.J)
        for i in range(1,10):
            o,now=self.obs(arm,i,'on');c.tick(o,now)
            if c.phase==Phase.DONE:break
        self.assertEqual(c.result,'already_on');self.assertFalse(arm.steps)
    def test_first_on_frame_stops_forward_motion(self):
        arm=FakeArm();c=Coordinator(arm,arm.J);c.phase=Phase.PRESS;c.phase_at=0;c.saw_off=True
        o,now=self.obs(arm,1,'on');c.tick(o,now)
        self.assertEqual(c.phase,Phase.VERIFY);self.assertFalse(arm.steps);self.assertEqual(arm.held,1)
    def test_missing_preconditions_never_creates_native_arm(self):
        from unittest.mock import patch
        from auto_elevator import run
        with patch('auto_elevator.preflight',return_value=({'missing':['hand calibration']},None,None)),patch('auto_elevator.NativeArm') as native:
            with self.assertRaises(ValueError):run('lab')
            native.assert_not_called()

    def test_lamp_confirmation_can_finish_after_tip_occlusion(self):
        arm=FakeArm();c=Coordinator(arm,arm.J);c.phase=Phase.PRESS;c.phase_at=0;c.saw_off=True
        for i in range(1,5):
            o,now=self.obs(arm,i,'on');o.hand=None;o.hand_visible=False;o.button=None;o.outward_normal=None
            c.tick(o,now)
        self.assertEqual(c.phase,Phase.DONE);self.assertEqual(c.result,'off_to_on_confirmed')
        self.assertFalse(arm.steps)
    def test_orange_without_tracked_button_cannot_confirm(self):
        arm=FakeArm();c=Coordinator(arm,arm.J);c.phase=Phase.PRESS;c.phase_at=0
        o,now=self.obs(arm,1,'on');o.button_visible=False;c.tick(o,now);c.tick(None,now+.1)
        self.assertEqual(c.phase,Phase.FAILED);self.assertNotEqual(c.result,'off_to_on_confirmed')

    def test_initial_lamp_on_never_creates_arm_session(self):
        from unittest.mock import patch,MagicMock
        from auto_elevator import run
        sensor=MagicMock();sensor.observe.return_value=Observation(1,0,lamp='on',button_visible=True)
        with patch('auto_elevator.preflight',return_value=({'missing':[]},{},{})),patch('auto_elevator.RGBD',return_value=sensor),patch('auto_elevator.NativeArm') as native:
            run('lab');native.assert_not_called()
    def test_target_missing_never_creates_arm_session(self):
        from unittest.mock import patch,MagicMock
        from auto_elevator import run
        sensor=MagicMock();sensor.observe.return_value=Observation(1,0)
        with patch('auto_elevator.preflight',return_value=({'missing':[]},{},{})),patch('auto_elevator.RGBD',return_value=sensor),patch('auto_elevator.NativeArm') as native:
            with self.assertRaises(ValueError):run('lab')
            native.assert_not_called()

    def test_bad_jacobian_cannot_enable_motion(self):
        with self.assertRaises(ValueError):Coordinator(FakeArm(),np.zeros((3,3)))

if __name__=='__main__':unittest.main()

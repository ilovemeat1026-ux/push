"""Image/depth feedback coordinator. All motion passes through a bounded arm adapter."""
from dataclasses import dataclass,field
from enum import Enum
import math
import numpy as np


class Phase(str,Enum):
    PRECHECK='precheck'
    RAISE='raise'
    LOCATE='locate'
    ALIGN='align'
    PRESS='press'
    VERIFY='verify'
    RETRACT='retract'
    DONE='done'
    FAILED='failed'


@dataclass
class Observation:
    sequence:int
    monotonic:float
    hand:object=None
    button:object=None
    outward_normal:object=None
    lamp:str='unknown'
    hand_visible:bool=False
    button_visible:bool=False
    source:str='rgbd'


@dataclass
class Limits:
    hover_m:float=.003
    lateral_tolerance_m:float=.0015
    depth_tolerance_m:float=.001
    align_step_m:float=.0015
    press_step_m:float=.0005
    maximum_press_m:float=.006
    maximum_press_s:float=8.
    maximum_align_s:float=45.
    maximum_raise_s:float=60.
    maximum_frame_age_s:float=.5
    maximum_joint_step_rad:float=.005
    maximum_cartesian_error_m:float=.10
    stable_frames:int=3
    verify_frames:int=3
    verify_timeout_s:float=4.


@dataclass
class Event:
    phase:str
    kind:str
    detail:dict=field(default_factory=dict)


class Coordinator:
    def __init__(self,arm,jacobian,limits=None,emit=None):
        self.arm=arm;self.limits=limits or Limits();self.emit=emit or (lambda event:None)
        self.J=np.asarray(jacobian,float)
        if self.J.shape!=(3,3) or not np.isfinite(self.J).all():raise ValueError('missing or invalid local visual Jacobian')
        singular=np.linalg.svd(self.J,compute_uv=False)
        if singular[-1]<.01 or singular[0]/singular[-1]>30:raise ValueError('visual Jacobian is singular or poorly conditioned')
        self.phase=Phase.PRECHECK;self.phase_at=None;self.last_sequence=-1
        self.stable=0;self.on_frames=0;self.saw_off=False;self.press_m=0.
        self.hover_saved=False;self.result=None;self.reason=None;self.retract_started=False

    def transition(self,phase,now,**detail):
        self.phase=phase;self.phase_at=now;self.emit(Event(phase.value,'transition',detail))

    def fail(self,reason,now):
        try:self.arm.hold()
        except (OSError,RuntimeError):pass
        self.reason=reason;self.result='failed';self.emit(Event(self.phase.value,'failure',{'reason':reason}))
        self.transition(Phase.RETRACT,now)

    def request_step(self,delta,observation,press=False):
        delta=np.asarray(delta,float)
        dq=np.linalg.solve(self.J,delta)
        maximum=np.max(np.abs(dq))
        if maximum>self.limits.maximum_joint_step_rad:
            dq*=self.limits.maximum_joint_step_rad/maximum
        if not np.isfinite(dq).all():raise ValueError('nonfinite visual joint correction')
        actual=self.J@dq
        self.arm.step(dq,observation.sequence,observation.monotonic,press=press)
        self.emit(Event(self.phase.value,'joint_step',{'dq_rad':dq.tolist(),'predicted_tip_m':actual.tolist()}))
        return float(np.linalg.norm(actual))

    def tick(self,observation,now):
        if self.phase in (Phase.DONE,Phase.FAILED):return self.phase
        try:
            if self.phase==Phase.PRECHECK:
                self.arm.check_ready()
                self.transition(Phase.RAISE,now);return self.phase
            if self.phase==Phase.RAISE:
                if self.arm.ready_for_vision():self.transition(Phase.LOCATE,now)
                elif now-self.phase_at>self.limits.maximum_raise_s:self.fail("raise_timeout",now)
                return self.phase
            if self.phase==Phase.RETRACT:
                if not self.retract_started:
                    self.arm.retract_and_release();self.retract_started=True
                if self.arm.released():self.transition(Phase.FAILED if self.result=='failed' else Phase.DONE,now,result=self.result,reason=self.reason)
                return self.phase
            if observation is None or observation.source!='rgbd':
                self.fail('no_rgbd_observation',now);return self.phase
            age=now-observation.monotonic
            if not math.isfinite(age) or age<0 or age>self.limits.maximum_frame_age_s:
                self.fail('stale_rgbd_observation',now);return self.phase
            if observation.sequence<=self.last_sequence:
                self.fail('repeated_or_reordered_frame',now);return self.phase
            self.last_sequence=observation.sequence
            if not observation.button_visible:
                self.fail('button_tracking_lost',now);return self.phase
            # First orange-on observation stops further forward motion; confirm while holding.
            if observation.lamp=='on':
                if self.phase!=Phase.VERIFY:
                    self.arm.hold();self.on_frames=0;self.transition(Phase.VERIFY,now)
                self.on_frames+=1
                if self.on_frames>=self.limits.verify_frames:
                    self.result='off_to_on_confirmed' if self.saw_off else 'already_on'
                    self.transition(Phase.RETRACT,now)
                return self.phase
            if observation.lamp=='off':self.saw_off=True
            if self.phase==Phase.VERIFY:
                self.arm.hold();self.on_frames=0
                if now-self.phase_at>self.limits.verify_timeout_s:self.fail('lamp_confirmation_timeout',now)
                return self.phase
            if not observation.hand_visible or not observation.button_visible:
                self.fail('hand_or_button_tracking_lost',now);return self.phase
            hand=np.asarray(observation.hand,float);button=np.asarray(observation.button,float)
            normal=np.asarray(observation.outward_normal,float)
            if any(v.shape!=(3,) or not np.isfinite(v).all() for v in (hand,button,normal)) or np.linalg.norm(normal)<.9:
                self.fail('invalid_tip_button_geometry',now);return self.phase
            normal=normal/np.linalg.norm(normal)
            if self.phase==Phase.LOCATE:
                self.stable=0;self.transition(Phase.ALIGN,now)
            if not self.arm.idle():return self.phase
            if self.phase==Phase.ALIGN:
                error=button+normal*self.limits.hover_m-hand
                if np.linalg.norm(error)>self.limits.maximum_cartesian_error_m:
                    self.fail('target_outside_local_servo_region',now);return self.phase
                if now-self.phase_at>self.limits.maximum_align_s:
                    self.fail('alignment_timeout',now);return self.phase
                lateral=error-normal*np.dot(error,normal)
                if np.linalg.norm(lateral)<=self.limits.lateral_tolerance_m and abs(np.dot(error,normal))<=self.limits.depth_tolerance_m:
                    self.arm.hold();self.stable+=1
                    if self.stable>=self.limits.stable_frames:
                        if not self.saw_off:self.fail('lamp_state_not_confirmed_off',now)
                        else:
                            self.arm.mark_hover();self.hover_saved=True;self.arm.enable_contact_guard()
                            self.transition(Phase.PRESS,now)
                    return self.phase
                self.stable=0
                distance=np.linalg.norm(error);delta=error*min(1.,self.limits.align_step_m/max(distance,1e-9))
                self.request_step(delta,observation)
            elif self.phase==Phase.PRESS:
                if observation.lamp!='off':
                    self.fail('lamp_unknown_during_press',now);return self.phase
                lateral=(button-hand)-normal*np.dot(button-hand,normal)
                if np.linalg.norm(lateral)>self.limits.lateral_tolerance_m*2:
                    self.fail('lateral_alignment_lost',now);return self.phase
                if now-self.phase_at>=self.limits.maximum_press_s or self.press_m>=self.limits.maximum_press_m-1e-9:
                    self.fail('press_distance_or_time_limit',now);return self.phase
                distance=min(self.limits.press_step_m,self.limits.maximum_press_m-self.press_m)
                self.press_m+=self.request_step(-normal*distance,observation,press=True)
        except (ValueError,RuntimeError,OSError) as exc:
            if self.phase==Phase.RETRACT:
                try:self.arm.emergency_release()
                except (OSError,RuntimeError):pass
                self.result='failed';self.reason='retreat_failed: '+str(exc);self.transition(Phase.FAILED,now)
            else:
                try:self.arm.hold()
                except (OSError,RuntimeError):pass
                self.fail('adapter_or_geometry_error: '+str(exc),now)
        return self.phase

import unittest
from pathlib import Path
import numpy as np
from kinematics import RightArm,rotation,origin_pose
MODEL=Path(__file__).parents[1]/'GuideBot_elevator_call_01/assets/kinematics'
class Tests(unittest.TestCase):
 def test_rotation_convention(self):np.testing.assert_allclose(rotation([0,0,1],np.pi/2)@[1,0,0],[0,1,0],atol=1e-12)
 def test_identical_common_chain_in_official_models(self):
  a=RightArm(MODEL/'g1_23dof.urdf');b=RightArm(MODEL/'g1_29dof.urdf');q=[-.9,-.1,.09,.3,0];np.testing.assert_allclose(a.fk(q),b.fk(q))
 def test_geometric_jacobian_matches_numeric_derivative(self):
  m=RightArm(MODEL/'g1_29dof.urdf');q=np.array([-.9,-.1,.09,.3,0]);numeric=[]
  for i in range(5):
   step=np.eye(5)[i]*1e-6;numeric.append((m.fk(q+step)[:3,3]-m.fk(q-step)[:3,3])/2e-6)
  np.testing.assert_allclose(m.jacobian(q),np.array(numeric).T,atol=1e-8)
 def test_planned_path_is_model_only_and_keeps_untested_axes_fixed(self):
  m=RightArm(MODEL/'g1_29dof.urdf');q=np.array([0,-.1,.09,0,0]);plan=m.forward_plan(q,.02)
  self.assertEqual(plan['motor_commands_sent'],0)
  for p in plan['points']:np.testing.assert_allclose(np.asarray(p['q_rad'])[[2,4]],q[[2,4]])
  np.testing.assert_allclose(m.fk(plan['points'][-1]['q_rad'])[:3,3]-m.fk(q)[:3,3],[.02,0,0],atol=.001)
 def test_poorly_reachable_pose_fails_without_expanding_joint_limits(self):
  m=RightArm(MODEL/'g1_29dof.urdf')
  with self.assertRaises(ValueError):m.forward_plan([-.9,-.1,.09,.3,0],.02)
 def test_bad_or_unbounded_probe_rejected(self):
  m=RightArm(MODEL/'g1_29dof.urdf')
  for d in (0,.1,-.01):
   with self.assertRaises(ValueError):m.forward_plan([-.9,-.1,0,.3,0],d)

class EmptyProbeTests(unittest.TestCase):
 def state(self):
  q=[0.0]*35
  for i,v in zip([15,16,17,18,19,22,23,24,25,26],[.25,.28,-.08,.77,0,.255,-.295,.085,.771,.004]):q[i]=v
  return dict(mode_pr=0,motor_slots=[dict(q=v,dq=0,mode=1) for v in q],motor_commands_sent=0)
 def test_live_plan_keeps_left_arm_and_unselected_right_axes(self):
  from prepare_forward import prepare
  state=self.state();m=RightArm(MODEL/'g1_23dof.urdf');plan=prepare(state,m)
  first=np.array(plan['command_path_rad'][0])
  for point in plan['command_path_rad']:
   delta=np.array(point)-first
   self.assertLessEqual(np.max(abs(delta)),.120001);np.testing.assert_allclose(delta[[0,1,2,3,4,7,9]],0,atol=1e-12)
  self.assertFalse(plan['contact_motion_enabled']);self.assertEqual(plan['model_plan']['virtual_endpoint_offset_m'],[.2,0,0])
 def test_disabled_axis_and_nonpr_state_rejected(self):
  from prepare_forward import prepare
  m=RightArm(MODEL/'g1_23dof.urdf');state=self.state();state['mode_pr']=1
  with self.assertRaises(ValueError):prepare(state,m)
  state=self.state();state['motor_slots'][22]['mode']=0
  with self.assertRaises(ValueError):prepare(state,m)

from press_endpoint_planner_r2 import prepare as original_prepare,G
from gravity_model import parameters
import numpy as np
def prepare(state,calibration,scene,urdf,raise_m=.02):
 p=original_prepare(state,calibration,scene,urdf,raise_m)
 R=np.array(p['model_plan']['floor_reference']['torso_rotation_to_gravity'])
 p['gravity_contact_model']=parameters(urdf,-9.80665*R[2])
 p['contact_policy_version']='r2-offline-candidate'
 return p

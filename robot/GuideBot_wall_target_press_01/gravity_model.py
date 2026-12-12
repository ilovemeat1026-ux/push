"""URDF gravity estimates for diagnostics/contact discrimination, never feedforward commands."""
import xml.etree.ElementTree as ET
import numpy as np
from press_planner import RightArm
from kinematics import rotation

def parameters(urdf,gravity=(0,0,-9.80665)):
 root=ET.parse(urdf).getroot();m=RightArm(urdf);masses=[];centers=[]
 for j in m.chain:
  link=root.find("link[@name='"+j.find('child').get('link')+"']");inertial=link.find('inertial')
  masses.append(float(inertial.find('mass').get('value')));centers.append(np.fromstring(inertial.find('origin').get('xyz'),sep=' ').tolist())
 return dict(masses_kg=masses,centers_m=centers,gravity_torso_m_s2=list(gravity))

def required_torque(model,q,params):
 T=np.eye(4);origins=[];axes=[];out=np.zeros(5);g=np.array(params['gravity_torso_m_s2'])
 for k,(o,a,angle,mass,com) in enumerate(zip(model.origins,model.axes,q,params['masses_kg'],params['centers_m'])):
  T=T@o;origins.append(T[:3,3].copy());axes.append(T[:3,:3]@a);r=np.eye(4);r[:3,:3]=rotation(a,angle);T=T@r;p=(T@np.r_[com,1])[:3];F=mass*g
  for j in range(k+1):out[j]-=axes[j]@np.cross(p-origins[j],F)
 return out

def potential_energy(model,q,params):
 T=np.eye(4);energy=0.;g=np.array(params['gravity_torso_m_s2'])
 for o,a,angle,mass,com in zip(model.origins,model.axes,q,params['masses_kg'],params['centers_m']):
  r=np.eye(4);r[:3,:3]=rotation(a,angle);T=T@o@r;energy-=mass*g@(T@np.r_[com,1])[:3]
 return energy

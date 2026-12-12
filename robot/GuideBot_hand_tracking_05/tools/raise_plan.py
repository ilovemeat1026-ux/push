"""Offline URDF height/orientation planning. Does not import SDK or control hardware."""
import argparse
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
SDK_NAMES=['left_hip_pitch','left_hip_roll','left_hip_yaw','left_knee','left_ankle_pitch','left_ankle_roll',
           'right_hip_pitch','right_hip_roll','right_hip_yaw','right_knee','right_ankle_pitch','right_ankle_roll',
           'waist_yaw','waist_roll','waist_pitch','left_shoulder_pitch','left_shoulder_roll','left_shoulder_yaw','left_elbow',
           'left_wrist_roll','left_wrist_pitch','left_wrist_yaw','right_shoulder_pitch','right_shoulder_roll','right_shoulder_yaw',
           'right_elbow','right_wrist_roll','right_wrist_pitch','right_wrist_yaw']
RIGHT=SDK_NAMES[22:27]


def numbers(text,default='0 0 0'):return np.fromstring(text or default,sep=' ')

def rotation(axis,angle):
    axis=np.asarray(axis,float);axis=axis/np.linalg.norm(axis)
    x,y,z=axis;K=np.array([[0,-z,y],[z,0,-x],[-y,x,0.]])
    return np.eye(3)+np.sin(angle)*K+(1-np.cos(angle))*(K@K)

def rpy_matrix(angles):
    r,p,y=angles
    return rotation([0,0,1],y)@rotation([0,1,0],p)@rotation([1,0,0],r)

def transform(xyz,angles):
    T=np.eye(4);T[:3,:3]=rpy_matrix(angles);T[:3,3]=xyz;return T


class Kinematics:
    def __init__(self,path):
        self.path=Path(path);self.tree=ET.parse(path).getroot();self.joints={}
        for j in self.tree.findall('joint'):
            origin=j.find('origin');axis=j.find('axis');limit=j.find('limit')
            self.joints[j.attrib['name']]=dict(type=j.attrib['type'],parent=j.find('parent').attrib['link'],child=j.find('child').attrib['link'],
                origin=transform(numbers(None if origin is None else origin.get('xyz')),numbers(None if origin is None else origin.get('rpy'))),
                axis=numbers('1 0 0' if axis is None else axis.get('xyz')),
                limits=None if limit is None else [float(limit.get('lower','-3.14')),float(limit.get('upper','3.14'))])
        self.links={link.attrib['name']:link for link in self.tree.findall('link')}
        children={j['child'] for j in self.joints.values()};self.root=next(name for name in self.links if name not in children)

    def frames(self,q,root=None):
        frames={self.root:np.eye(4) if root is None else root}
        pending=list(self.joints.items())
        while pending:
            remaining=[]
            for name,j in pending:
                if j['parent'] not in frames:remaining.append((name,j));continue
                T=frames[j['parent']]@j['origin']
                if j['type'] in ('revolute','continuous'):
                    R=np.eye(4);R[:3,:3]=rotation(j['axis'],q.get(name.removesuffix('_joint') if hasattr(name,'removesuffix') else name[:-6],0))
                    T=T@R
                frames[j['child']]=T
            if len(remaining)==len(pending):raise ValueError('URDF joint tree disconnected')
            pending=remaining
        return frames

    def ground_root(self,q,rpy):
        # Heading-relative frame: keep observed roll/pitch, set yaw=0. Floor support is only a model estimate.
        root=transform([0,0,0],[rpy[0],rpy[1],0]);frames=self.frames(q,root)
        minima=[]
        for name in ('left_ankle_roll_link','right_ankle_roll_link'):
            lower=[]
            for collision in self.links[name].findall('collision'):
                sphere=collision.find('geometry/sphere');origin=collision.find('origin')
                if sphere is None:continue
                p=np.r_[numbers(None if origin is None else origin.get('xyz')),1]
                lower.append((frames[name]@p)[2]-float(sphere.get('radius')))
            if not lower:raise ValueError('model foot support geometry unavailable')
            minima.append(min(lower))
        if abs(minima[0]-minima[1])>.025:raise ValueError('two-foot support model is inconsistent; no height plan')
        root[2,3]=-min(minima)
        return root,dict(pelvis_height_estimate_m=float(root[2,3]),foot_height_disagreement_m=float(abs(minima[0]-minima[1])),
                         stance_model_only=True,imu_frame_assumption='pelvis roll/pitch')

    def right_chain(self,q,root):
        torso=self.frames(q,root)['torso_link']
        chain=[self.joints[name+'_joint'] for name in RIGHT]
        def pose(right,tcp):
            T=torso.copy();elbow=None
            for index,j in enumerate(chain):
                T=T@j['origin'];R=np.eye(4);R[:3,:3]=rotation(j['axis'],right[index]);T=T@R
                if index==3:elbow=T[:3,3].copy()
            point=T[:3,:3]@tcp+T[:3,3]
            return point,T[:3,0],elbow,T[:3,3].copy()
        return pose


def solve(model,q,root,target,tcp):
    pose=model.right_chain(q,root);start=np.array([q[name] for name in RIGHT]);bounds=np.array([model.joints[name+'_joint']['limits'] for name in RIGHT])
    bounds[0]=[max(bounds[0,0],-2.35),min(bounds[0,1],-.4)]
    bounds[1]=[max(bounds[1,0],-.5),min(bounds[1,1],.1)]
    bounds[2]=[max(bounds[2,0],-.35),min(bounds[2,1],.35)]
    bounds[3]=[max(bounds[3,0],.1),min(bounds[3,1],2.0)]
    best=None
    seeds=[start.copy()]
    for shoulder,elbow in [(-1.5,1.5),(-1.8,1.8),(-2.,1.9),(-1.2,.8)]:
        seed=start.copy();seed[0]=shoulder;seed[1]=-.15;seed[2]=.05;seed[3]=elbow;seeds.append(seed)
    def residual(right):
        point,axis,_,_=pose(right,tcp)
        # Three position constraints plus forearm horizontal. Wrist roll stays fixed until real TCP is known.
        return np.r_[point-target,.15*axis[2]]
    for seed in seeds:
        right=seed.copy()
        for _ in range(180):
            error=residual(right)
            J=np.column_stack([(residual(right+np.eye(5)[i]*1e-5)-error)/1e-5 for i in range(4)])
            step=-J.T@np.linalg.solve(J@J.T+np.eye(4)*1e-6,error)
            step=np.clip(step,-.08,.08);right[:4]=np.clip(right[:4]+step,bounds[:4,0]+.02,bounds[:4,1]-.02)
            if np.linalg.norm(error)<.0002:break
        point,axis,elbow,wrist=pose(right,tcp);position_error=np.linalg.norm(point-target)
        score=position_error+.1*abs(axis[2])+.002*np.linalg.norm(right-start)
        item=dict(q=right,point=point,axis=axis,elbow=elbow,wrist=wrist,error=position_error,score=score)
        if best is None or score<best['score']:best=item
    if best['error']>.005 or abs(best['axis'][2])>.05 or best['axis'][0]<.8:
        raise ValueError('target not solved with forward, near-horizontal contact direction')
    return best,pose


def stage_path(start,target,pose,tcp):
    count=int(np.ceil(np.max(np.abs(target-start))/.12));stages=[];prior=start.copy()
    for i in range(1,count+1):
        q=start+(target-start)*i/count;point,axis,elbow,wrist=pose(q,tcp)
        duration=max(1.5,float(np.max(np.abs(q-prior))/.06))
        stages.append(dict(right_q_rad=q.tolist(),duration_s=duration,settle_s=.3,
                           predicted_tcp_xyz_m=point.tolist(),predicted_wrist_xyz_m=wrist.tolist(),forearm_forward_axis=axis.tolist()))
        prior=q
    return stages


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--snapshot',type=Path,required=True)
    parser.add_argument('--model',choices=['23','29'],required=True)
    parser.add_argument('--height-m',type=float,default=1.10)
    parser.add_argument('--forward-m',type=float,default=.48)
    parser.add_argument('--lateral-m',type=float,default=-.18)
    parser.add_argument('--tcp-xyz',type=float,nargs=3,required=True)
    parser.add_argument('--out',type=Path,required=True)
    args=parser.parse_args()
    sample=json.loads(args.snapshot.read_text());angles=np.asarray(sample['q_rad'],float)
    if angles.shape!=(29,) or not np.isfinite(angles).all() or sample.get('mode_pr')!=0:raise ValueError('need valid PR-mode 29-index read-only state')
    if not .7<=args.height_m<=1.4 or not .2<=args.forward_m<=.55 or not -.35<=args.lateral_m<=-.08:raise ValueError('requested preview target outside planning range')
    tcp=np.asarray(args.tcp_xyz,float)
    if not np.isfinite(tcp).all() or np.linalg.norm(tcp)>.3:raise ValueError('invalid TCP offset assumption')
    path=ROOT/'assets/kinematics'/('g1_'+args.model+'dof.urdf');model=Kinematics(path);q=dict(zip(SDK_NAMES,angles))
    root,stance=model.ground_root(q,np.asarray(sample['rpy']))
    target=np.array([args.forward_m,args.lateral_m,args.height_m]);solution,pose=solve(model,q,root,target,tcp)
    start=np.array([q[name] for name in RIGHT]);stages=stage_path(start,solution['q'],pose,tcp)
    report=dict(schema_version=1,kind='offline_working_pose_preview',model=args.model,model_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
                source_snapshot=str(args.snapshot.resolve()),stance_q_rad=angles[:12].tolist(),sdk_joint_order=[22,23,24,25,26],start_right_q_rad=start.tolist(),working_pose_q_rad=solution['q'].tolist(),
                target_xyz_m=target.tolist(),predicted_tcp_xyz_m=solution['point'].tolist(),prediction_error_m=float(solution['error']),
                assumed_tcp_offset_m=tcp.tolist(),stance_estimate=stance,stages=stages,
                model_verified_by_operator=False,tcp_verified_by_operator=False,collision_path_reviewed=False,physical_trial_approved=False,
                warning='Model/TCP/floor estimates are not on-robot validation. No SDK imported; do not execute this preview.')
    args.out.parent.mkdir(parents=True,exist_ok=True)
    with args.out.open('x') as stream:json.dump(report,stream,ensure_ascii=False,indent=2)
    print(json.dumps(dict(plan=str(args.out),model=args.model,target_height_m=args.height_m,
                         right_joint_degrees=np.degrees(solution['q']).round(2).tolist(),stages=len(stages),motion_enabled=False),ensure_ascii=False))

if __name__=='__main__':
    try:main()
    except (ValueError,OSError,KeyError) as exc:raise SystemExit(str(exc))

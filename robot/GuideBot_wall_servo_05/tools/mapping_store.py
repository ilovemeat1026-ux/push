"""A map is reusable only with the exact current finger, target and preset."""
import hashlib,json
from pathlib import Path
import numpy as np

PERCEPTION_MODEL='05-fixed-contact-patch-r1'

def reference_hashes(refs):return {str(p):hashlib.sha256(Path(p).read_bytes()).hexdigest() for p in refs}
def compatible(mapping,refs,preset):
    try:
        if mapping.get('perception_model')!=PERCEPTION_MODEL:return False
        if mapping['reference_sha256']!=reference_hashes(refs):return False
        if mapping['preset_sha256']!=hashlib.sha256(Path(preset).read_bytes()).hexdigest():return False
        if mapping['sdk_joint_indices']!=[22,23,25]:return False
        if 'command_center_rad' in mapping:
            origin=np.asarray(json.loads(Path(preset).read_text())['command_path_rad'][-1],float)
            if np.max(np.abs(np.asarray(mapping['command_center_rad'],float)-origin))>1e-6:return False
        J=np.asarray(mapping['jacobian_m_per_rad'],float);q=np.asarray(mapping['joint_center_rad'],float)
        return J.shape==(3,3) and q.shape==(3,) and np.isfinite(J).all() and np.isfinite(q).all() and np.linalg.cond(J)<=30
    except (KeyError,TypeError,ValueError,OSError,np.linalg.LinAlgError):return False

def latest(data,refs,preset):
    paths=sorted(Path(data).glob('sessions/*/mapping.json'),reverse=True)
    for p in paths:
        try:mapping=json.loads(p.read_text())
        except (ValueError,OSError):continue
        if compatible(mapping,refs,preset):return mapping,p
    return None,None

def working_bundle(data,refs,source_preset):
    root=Path(data).resolve();source_hash=hashlib.sha256(Path(source_preset).read_bytes()).hexdigest()
    original=json.loads(Path(source_preset).read_text());prefix=np.asarray(original['command_path_rad'],float)
    for file in sorted(root.glob('sessions/*/mapping.json'),reverse=True):
        try:
            m=json.loads(file.read_text());p=Path(m['working_preset_path']).resolve()
            if root not in p.parents or m.get('source_preset_sha256')!=source_hash:continue
            derived=json.loads(p.read_text());points=np.asarray(derived['command_path_rad'],float)
            if len(points)<len(prefix) or not np.array_equal(points[:len(prefix)],prefix):continue
            added=points[len(prefix):]
            if len(added) and (np.max(np.abs(added[:,[i for i in range(10) if i!=5]]-prefix[-1,[i for i in range(10) if i!=5]]))>1e-6 or np.max(np.abs(added[:,5]-prefix[-1,5]))>.175001):continue
            if compatible(m,refs,p):return m,file,p
        except (OSError,KeyError,ValueError,TypeError):continue
    return None,None,None

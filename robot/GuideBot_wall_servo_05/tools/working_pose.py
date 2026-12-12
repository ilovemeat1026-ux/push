"""Keep original presets untouched; derive only a shoulder extension already measured in this run."""
import copy,json,hashlib
from pathlib import Path
import numpy as np

def derive(original,command,measured):
    target=np.asarray(command,float);actual=np.asarray(measured,float);origin=np.asarray(original['command_path_rad'][-1],float)
    if target.shape!=(10,) or actual.shape!=(10,) or not np.isfinite(target).all() or not np.isfinite(actual).all():raise ValueError('工作姿势数据无效')
    change=target-origin
    if np.max(np.abs(change[[i for i in range(10) if i!=5]]))>1e-6 or abs(change[5])>.175001:raise ValueError('工作姿势超出已执行的小步抬肩范围')
    if np.max(np.abs(actual-target))>.100001:raise ValueError('工作姿势未得到实际跟随确认')
    result=copy.deepcopy(original);steps=max(1,int(np.ceil(abs(change[5])/.005)))
    if abs(change[5])>1e-6:
        # Small segments retain the native 0.35s minimum, limiting this new section to <=0.015rad/s.
        for i in range(1,steps+1):result['command_path_rad'].append((origin+change*i/steps).tolist())
    result['measured_end_rad']=actual.tolist();result['derivation']='original path plus measured bounded shoulder working pose'
    return result

def bind(folder,mapping,source_path,source_data,command,measured):
    folder=Path(folder);path=folder/'working_preset.json';derived=derive(source_data,command,measured)
    path.write_text(json.dumps(derived,ensure_ascii=False,indent=2))
    result=dict(mapping,source_preset_sha256=hashlib.sha256(Path(source_path).read_bytes()).hexdigest(),preset_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),working_preset_path=str(path),command_center_rad=list(command))
    return result

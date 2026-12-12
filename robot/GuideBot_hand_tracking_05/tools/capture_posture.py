"""Capture SDK joint state only. Never publishes or switches control mode."""
from datetime import datetime
import json
from pathlib import Path
import subprocess
import numpy as np
ROOT=Path(__file__).resolve().parents[1]

def main():
    binary=ROOT/'build/read_posture'
    if not binary.exists():raise ValueError('请先运行build_posture_probe.sh')
    result=subprocess.run([str(binary)],stdout=subprocess.PIPE,stderr=subprocess.PIPE,timeout=8,check=True)
    sample=json.loads(result.stdout.decode())
    q=np.asarray(sample['q_rad'],float);rpy=np.asarray(sample['rpy'],float)
    if q.shape!=(29,) or rpy.shape!=(3,) or not np.isfinite(q).all() or not np.isfinite(rpy).all() or not sample.get('read_only'):
        raise ValueError('姿态数据无效，未保存模型输入')
    folder=Path.home()/'.local/state/guidebot/elevator/postures';folder.mkdir(parents=True,exist_ok=True)
    path=folder/(datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'.json')
    path.write_text(json.dumps(sample,ensure_ascii=False,indent=2));print(str(path))
if __name__=='__main__':
    try:main()
    except (ValueError,OSError,subprocess.SubprocessError) as exc:raise SystemExit(str(exc))

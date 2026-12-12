"""Short camera-only capture; does not open any robot motion interface."""
import argparse
from datetime import datetime
import json
from pathlib import Path
import subprocess
import sys
import cv2

ROOT=Path(__file__).resolve().parents[1]

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path)
    parser.add_argument('--scene',choices=['lab','competition'],default='lab')
    args=parser.parse_args()
    destination=args.output or Path.home()/'.local/state/guidebot/elevator/captures'/datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    destination.mkdir(parents=True,exist_ok=True)
    if any(destination.iterdir()):raise RuntimeError('采集目录不是空目录，未启动摄像头')
    binary=ROOT/'build/capture_rgbd'
    if not binary.is_file():raise RuntimeError('缺少采集程序，请先运行 build_camera.sh')
    subprocess.run([str(binary),str(destination)],check=True,timeout=25)
    color=cv2.imread(str(destination/'color.ppm'))
    depth=cv2.imread(str(destination/'depth_aligned.pgm'),cv2.IMREAD_UNCHANGED)
    if color is None or depth is None or color.shape[:2]!=depth.shape:raise RuntimeError('采集结果缺失或未对齐')
    if not cv2.imwrite(str(destination/'color.png'),color) or not cv2.imwrite(str(destination/'depth_aligned_u16.png'),depth):
        raise RuntimeError('PNG保存失败')
    meta=json.loads((destination/'camera.json').read_text())
    meta.update(scene=args.scene,captured_at=datetime.now().astimezone().isoformat(),robot_control=False)
    (destination/'camera.json').write_text(json.dumps(meta,ensure_ascii=False,indent=2))
    print(json.dumps(dict(capture=str(destination),scene=args.scene,color='color.png',depth='depth_aligned_u16.png',robot_control=False),ensure_ascii=False))

if __name__=='__main__':
    try:main()
    except (RuntimeError,subprocess.SubprocessError) as error:
        print(str(error),file=sys.stderr);raise SystemExit(2)

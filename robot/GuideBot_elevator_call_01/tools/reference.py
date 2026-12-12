"""Create or check a lab/field reference using the panel itself, without fiducial tags."""
import argparse
import hashlib
import json
from pathlib import Path
import cv2
import numpy as np
from visual_reference import depth_at,reference_features,match_panel


def observation(folder):
    folder=Path(folder).resolve()
    camera=json.loads((folder/'camera.json').read_text())
    color=cv2.imread(str(folder/'color.png'))
    depth=cv2.imread(str(folder/'depth_aligned_u16.png'),cv2.IMREAD_UNCHANGED)
    if color is None or depth is None or camera.get('depth_aligned_to')!='color' or depth.shape!=color.shape[:2]:
        raise ValueError('invalid RGB-D observation')
    return folder,camera,color,depth


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    sub=parser.add_subparsers(dest='mode',required=True)
    create=sub.add_parser('create');create.add_argument('--capture',required=True)
    create.add_argument('--panel',type=int,nargs=4,required=True,metavar=('X','Y','W','H'))
    create.add_argument('--button',type=float,nargs=2,required=True,metavar=('X','Y'))
    create.add_argument('--out',required=True,type=Path)
    check=sub.add_parser('check');check.add_argument('--reference',required=True,type=Path)
    check.add_argument('--capture',required=True);check.add_argument('--out',type=Path)
    args=parser.parse_args()
    folder,camera,color,depth=observation(args.capture)
    if args.mode=='create':
        if args.out.exists():raise ValueError('refusing to overwrite existing reference')
        reference_features(color,args.panel,args.button)
        distance=depth_at(depth,args.button,camera['depth_units_m'])
        if distance is None:raise ValueError('reference button depth missing')
        report=dict(schema_version=1,scene=camera.get('scene','unknown'),target='outside_up_button',
            capture=str(folder),panel=args.panel,button=args.button,depth_m=distance,
            image_sha256=hashlib.sha256((folder/'color.png').read_bytes()).hexdigest(),
            robot_control=False,press_motion_recorded=False)
        args.out.parent.mkdir(parents=True,exist_ok=True)
        args.out.write_text(json.dumps(report,ensure_ascii=False,indent=2))
    else:
        ref=json.loads(args.reference.read_text());ref_folder=Path(ref['capture'])
        if hashlib.sha256((ref_folder/'color.png').read_bytes()).hexdigest()!=ref['image_sha256']:
            raise ValueError('reference image changed')
        if ref['scene']!=camera.get('scene'):raise ValueError('lab and competition reference must be kept separate')
        reference=cv2.imread(str(ref_folder/'color.png'))
        report=match_panel(reference,ref['panel'],ref['button'],color,depth,camera['depth_units_m'],ref['depth_m'])
        if args.out:
            args.out.parent.mkdir(parents=True,exist_ok=True)
            args.out.write_text(json.dumps(report,ensure_ascii=False,indent=2))
            preview=color.copy()
            if report.get('matched'):
                cv2.polylines(preview,[np.int32(report['panel_polygon'])],True,(0,255,0),2)
                cv2.circle(preview,tuple(np.int32(report['button_pixel'])),8,(0,0,255),2)
            cv2.imwrite(str(args.out.with_suffix('.png')),preview)
    print(json.dumps(report,ensure_ascii=False))

if __name__=='__main__':main()

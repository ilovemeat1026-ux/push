#!/usr/bin/env python3
"""Explicitly restore the original robot calibration; never overwrite an existing calibration."""
import argparse, hashlib, json
from pathlib import Path
REPO = Path(__file__).resolve().parents[1]
def restore(destination):
    source = REPO / 'config/robot/calibration_snapshot.json'
    raw = source.read_bytes()
    data = json.loads(raw)
    profile = json.loads((REPO / 'robot/GuideBot_auto_wall_press_01/contact_gap_profile.json').read_text())
    digest = hashlib.sha256(json.dumps(data, sort_keys=True, separators=(',', ':')).encode()).hexdigest()
    if digest != profile['calibration_sha256']:
        raise ValueError('snapshot and contact-profile calibration hashes differ')
    destination = Path(destination).expanduser()
    destination.parent.mkdir(parents=True, exist_ok=True)
    with destination.open('xb') as out:
        out.write(raw)
    return str(destination)
if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--original-robot-same-camera-mount', action='store_true', required=True)
    parser.add_argument('--dest', type=Path, default=Path.home()/'.local/state/guidebot/camera_body_calibration_01/current.json')
    args = parser.parse_args()
    print(restore(args.dest))

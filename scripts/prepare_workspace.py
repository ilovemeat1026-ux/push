#!/usr/bin/env python3
"""Create a relocatable source workspace without touching robot services or existing files."""
import argparse, hashlib, json, re, shutil
from pathlib import Path
REPO = Path(__file__).resolve().parents[1]
TEXT = {'.py', '.sh', '.cpp', '.hpp', '.h', '.html', '.js', '.css', '.md'}

def relocate(text, destination, camera_host, sdk_root, user_home):
    text = text.replace('/home/lxy/.local', str(user_home / '.local'))
    text = text.replace('/home/lxy', str(destination))
    text = text.replace('100.101.36.77', camera_host)
    text = text.replace('/opt/unitree_robotics/unitree_sdk2', str(sdk_root))
    pattern = r'''Path\.home\(\)\s*/\s*(['"])(GuideBot_[^'"]+)\1'''
    return re.sub(pattern, lambda m: 'Path(' + repr(str(destination / m.group(2))) + ')', text)

def prepare(destination, camera_host='127.0.0.1', sdk_root=Path('/opt/unitree_robotics/unitree_sdk2'), dry_run=False):
    destination = Path(destination).expanduser().resolve()
    if not re.fullmatch(r'/[A-Za-z0-9_./-]+', str(destination)) or not re.fullmatch(r'/[A-Za-z0-9_./-]+', str(sdk_root)):
        raise ValueError('workspace and SDK paths must use simple absolute paths without spaces or shell syntax')
    if not re.fullmatch(r'[A-Za-z0-9.-]+', camera_host):
        raise ValueError('camera host must be an IPv4 address or hostname without scheme or port')
    if destination == REPO or REPO in destination.parents or destination in REPO.parents:
        raise ValueError('workspace must be outside the source repository and its ancestors')
    if destination.exists() and (not destination.is_dir() or any(destination.iterdir())):
        raise ValueError('destination is nonempty; existing robot files will not be overwritten')
    roots = sorted(p for p in (REPO / 'robot').iterdir() if p.is_dir())
    if dry_run:
        return {'destination': str(destination), 'directories': [p.name for p in roots], 'dry_run': True}
    destination.mkdir(parents=True, exist_ok=True)
    for source in roots:
        shutil.copytree(source, destination / source.name)
    hashes = {}
    for root in roots:
        for path in (destination / root.name).rglob('*'):
            if not path.is_file():
                continue
            if path.suffix in TEXT:
                try:
                    original = path.read_text()
                except UnicodeError:
                    continue
                updated = relocate(original, destination, camera_host, Path(sdk_root), Path.home())
                if updated != original:
                    path.write_text(updated)
            hashes[str(path.relative_to(destination))] = hashlib.sha256(path.read_bytes()).hexdigest()
    manifest = {'source_repository': str(REPO), 'camera_host': camera_host, 'sdk_root': str(sdk_root), 'files': hashes}
    (destination / 'workspace_manifest.json').write_text(json.dumps(manifest, indent=2) + '\n')
    return {'destination': str(destination), 'directories': len(roots), 'files': len(hashes), 'motion_started': False}

if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--dest', required=True, type=Path)
    parser.add_argument('--camera-host', default='127.0.0.1')
    parser.add_argument('--sdk-root', type=Path, default=Path('/opt/unitree_robotics/unitree_sdk2'))
    parser.add_argument('--dry-run', action='store_true')
    args = parser.parse_args()
    try:
        print(json.dumps(prepare(args.dest, args.camera_host, args.sdk_root, args.dry_run), ensure_ascii=False, indent=2))
    except ValueError as error:
        parser.error(str(error))

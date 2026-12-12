#!/usr/bin/env python3
"""Offline source-integrity and syntax checks; never imports control code or initializes DDS."""
import ast, hashlib, json, re, subprocess
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]
def main():
    manifest = json.loads((ROOT/'docs/source_snapshot.json').read_text())
    for item in manifest['files']:
        path = ROOT/item['path']
        if not path.is_file() or hashlib.sha256(path.read_bytes()).hexdigest()!=item['sha256']:
            raise RuntimeError('snapshot mismatch: '+item['path'])
    count = 0
    for folder in ['robot', 'scripts', 'tests']:
        for path in (ROOT/folder).rglob('*.py'):
            ast.parse(path.read_text(), filename=str(path));count += 1
    for path in (ROOT/'scripts').glob('*.sh'):
        subprocess.run(['bash','-n',str(path)],check=True)
    print('Verified %d source files; parsed %d Python files; shell syntax passed; no robot I/O.'%(len(manifest['files']),count))
if __name__=='__main__':main()

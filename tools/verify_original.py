#!/usr/bin/env python3
"""Read-only comparison with the original source snapshot captured before copying."""
import argparse
import hashlib
import json
from pathlib import Path
parser = argparse.ArgumentParser()
parser.add_argument('--original', default='/home/lin/mimic-arm')
args = parser.parse_args()
manifest = Path(__file__).resolve().parents[1] / 'docs/original_source_sha256.json'
expected = json.loads(manifest.read_text())
changed = []
for relative, digest in expected.items():
    path = Path(args.original) / relative
    if not path.is_file() or hashlib.sha256(path.read_bytes()).hexdigest() != digest:
        changed.append(relative)
if changed:
    print('Original files changed since snapshot (this tool does not restore them):')
    print('\n'.join(changed))
    raise SystemExit(1)
print(f'PASS: {len(expected)} original files match the pre-copy snapshot')

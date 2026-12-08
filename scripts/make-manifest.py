#!/usr/bin/env python3
"""Generate a deterministic SHA-256 manifest for the Constantine source tree."""
from pathlib import Path
import hashlib
ROOT=Path(__file__).resolve().parents[1]
MANIFEST=ROOT/'SOURCE-MANIFEST.sha256'
EXCLUDED={'target','.git','linux-l2-a-logs','linux-l2-b-logs'}
EXCLUDED_FILES={'aera-linux-l2-a.iso','aera-linux-l2-b.iso','OVMF_VARS_LINUX_L2_A.fd','OVMF_VARS_LINUX_L2_B.fd','replay-error.log'}
files=[]
for path in ROOT.rglob('*'):
    if not path.is_file() or path==MANIFEST:
        continue
    rel=path.relative_to(ROOT)
    if any(part in EXCLUDED for part in rel.parts) or path.name in EXCLUDED_FILES:
        continue
    files.append(path)
rows=[]
for path in sorted(files,key=lambda item:item.relative_to(ROOT).as_posix()):
    digest=hashlib.sha256(path.read_bytes()).hexdigest()
    rows.append(f'{digest}  {path.relative_to(ROOT).as_posix()}')
MANIFEST.write_text('\n'.join(rows)+'\n')
print(f'Wrote {MANIFEST.name}: {len(rows)} files')

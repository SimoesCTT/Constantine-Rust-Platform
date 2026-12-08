#!/usr/bin/env python3
"""Verify all SHA-256 entries in the Constantine source manifest."""
from pathlib import Path
import hashlib, sys
ROOT=Path(__file__).resolve().parents[1]
MANIFEST=ROOT/'SOURCE-MANIFEST.sha256'
if not MANIFEST.exists():
    print('SOURCE MANIFEST MISSING')
    sys.exit(1)
errors=[]
for line in MANIFEST.read_text().splitlines():
    if not line.strip(): continue
    try: expected, rel=line.split('  ',1)
    except ValueError: errors.append(f'malformed manifest row: {line}');continue
    path=ROOT/rel
    if not path.is_file(): errors.append(f'missing source file: {rel}');continue
    actual=hashlib.sha256(path.read_bytes()).hexdigest()
    if actual!=expected: errors.append(f'checksum mismatch: {rel}')
if errors:
    print('SOURCE MANIFEST CHECK FAILED')
    for error in errors: print(' -',error)
    sys.exit(1)
print(f'SOURCE MANIFEST CHECK PASS: {len(MANIFEST.read_text().splitlines())} files verified')

#!/usr/bin/env python3
"""Generate or check the per-crate authored Rust #[test] inventory."""
from pathlib import Path
import argparse
import sys
ROOT=Path(__file__).resolve().parents[1]
OUTPUT=ROOT/'docs/TEST_INVENTORY.md'
crates=[]
total=0
for crate in sorted((ROOT/'crates').iterdir(),key=lambda p:p.name):
    if not crate.is_dir(): continue
    source_files=sorted((crate/'src').rglob('*.rs'))
    count=sum(path.read_text().count('#[test]') for path in source_files)
    crates.append((crate.name,count))
    total+=count
lines=[
    '# Constantine authored Rust test inventory',
    '',
    '> This table counts source `#[test]` attributes. It is an authored-test inventory, not an execution report. Rust test/build execution must be performed with Cargo on a Rust-equipped host.',
    '',
    '| Crate | Authored test cases |',
    '|---|---:|',
]
lines.extend(f'| `{name}` | {count} |' for name,count in crates)
lines.extend(['| **Total** | **'+str(total)+'** |',''])
expected='\n'.join(lines)
parser=argparse.ArgumentParser()
parser.add_argument('--check',action='store_true',help='fail if the generated document is stale')
args=parser.parse_args()
if args.check:
    if not OUTPUT.exists() or OUTPUT.read_text()!=expected:
        print('TEST INVENTORY CHECK FAILED: docs/TEST_INVENTORY.md is stale')
        sys.exit(1)
    print(f'TEST INVENTORY CHECK PASS: {len(crates)} crates, {total} authored test cases')
else:
    OUTPUT.write_text(expected)
    print(f'Wrote docs/TEST_INVENTORY.md: {len(crates)} crates, {total} authored test cases')

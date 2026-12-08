#!/usr/bin/env python3
"""Create/check a manifest inventory of ROS package.xml files in Modules.zip."""
from pathlib import Path
from zipfile import ZipFile
from xml.etree import ElementTree as ET
import argparse, sys
ROOT=Path(__file__).resolve().parents[1]
ARCHIVE=ROOT/'legacy-source/Modules.zip'
OUTPUT=ROOT/'docs/LEGACY_PACKAGE_INVENTORY.md'
DEP_TAGS={'depend','build_depend','buildtool_depend','exec_depend','run_depend','test_depend','build_export_depend','buildtool_export_depend','doc_depend'}
LICENSE_PREFIXES=('license','copying','notice')
rows=[]
with ZipFile(ARCHIVE) as archive:
    entries=set(archive.namelist())
    manifests=sorted(name for name in entries if name.endswith('/package.xml'))
    for manifest in manifests:
        try: root=ET.fromstring(archive.read(manifest))
        except ET.ParseError as error:
            print(f'XML parse failed: {manifest}: {error}');sys.exit(1)
        def value(tag):
            node=root.find(tag)
            return (node.text or '').strip() if node is not None else ''
        package_name=value('name') or '(missing name)'
        version=value('version') or '(missing version)'
        license_text=value('license') or '(missing declaration)'
        package_dir=manifest.rsplit('/',1)[0]
        local_licenses=[]
        for item in entries:
            if not item.startswith(package_dir+'/'): continue
            remainder=item[len(package_dir)+1:]
            if '/' in remainder: continue
            if remainder.lower().startswith(LICENSE_PREFIXES): local_licenses.append(remainder)
        dependencies=sorted({(node.text or '').strip() for node in root if node.tag in DEP_TAGS and (node.text or '').strip()})
        rows.append((manifest,package_name,version,license_text,', '.join(sorted(local_licenses)) or 'none at package root',dependencies))
needs_review=[]
for row in rows:
    license_text=row[3].strip().casefold()
    if license_text in {'todo','(missing declaration)','aomv','unknown','none'}:
        needs_review.append(row[1])
local_license_packages=sum(row[4]!='none at package root' for row in rows)
lines=[
    '# Legacy Modules.zip package inventory',
    '',
    '> Generated from each `package.xml` in the supplied `legacy-source/Modules.zip`. License values are transcribed exactly as declared; this is not a legal conclusion. Package-root license-file detection does not resolve shared or dependency licenses.',
    '',
    f'- Package manifests found: **{len(rows)}**',
    f'- Packages with a package-root LICENSE/COPYING/NOTICE file: **{local_license_packages}**',
    f'- License declarations flagged for review (missing/TODO/Aomv/unknown): **{len(needs_review)}**',
    '',
    '| Package path | Manifest name | Version | Declared license | Package-root license files | Dependencies |',
    '|---|---|---|---|---|---:|',
]
for manifest,name,version,license_text,license_files,deps in rows:
    lines.append(f'| `{manifest}` | `{name}` | `{version}` | {license_text.replace("|","\\|")} | {license_files.replace("|","\\|")} | {len(deps)} |')
lines.extend(['','## License-review candidates','','- '+', '.join(f'`{name}`' for name in needs_review) if needs_review else '- None based on the simple declaration filter.',''])
expected='\n'.join(lines)
parser=argparse.ArgumentParser()
parser.add_argument('--check',action='store_true')
args=parser.parse_args()
if args.check:
    if not OUTPUT.exists() or OUTPUT.read_text()!=expected:
        print('LEGACY PACKAGE INVENTORY CHECK FAILED: document stale')
        sys.exit(1)
    print(f'LEGACY PACKAGE INVENTORY CHECK PASS: {len(rows)} package manifests; {len(needs_review)} license declarations flagged')
else:
    OUTPUT.write_text(expected)
    print(f'Wrote {OUTPUT.relative_to(ROOT)}: {len(rows)} packages; {len(needs_review)} license declarations flagged')

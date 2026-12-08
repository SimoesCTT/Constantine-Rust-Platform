#!/usr/bin/env python3
"""Verify preserved source archives and their extracted reference tree."""
from pathlib import Path
import hashlib, stat, sys, tomllib, zipfile
ROOT=Path(__file__).resolve().parents[1]
errors=[]
for archive_name, source_path in [('Modules.zip',ROOT/'legacy-source/Modules.zip'),('Scripts.zip',ROOT/'legacy-source/Scripts.zip')]:
    if not source_path.exists(): errors.append(f'missing legacy archive: {archive_name}')
if not errors:
    z=zipfile.ZipFile(ROOT/'legacy-source/Scripts.zip')
    count=0
    executable_count=0
    for info in z.infolist():
        if info.filename.endswith('/'): continue
        rel=info.filename.removeprefix('Scripts/')
        dst=ROOT/'reference-scripts'/rel
        if not dst.exists(): errors.append(f'missing extracted script: {rel}'); continue
        if dst.read_bytes()!=z.read(info.filename): errors.append(f'byte mismatch: {rel}')
        mode=(info.external_attr>>16)&0xffff
        if mode&0o111: executable_count+=1
        count+=1
    if count!=99: errors.append(f'expected 99 script archive files, got {count}')
    if executable_count!=98: errors.append(f'expected 98 executable script entries in source archive, got {executable_count}')
# Validate local workspace lockfile against all declared members.
root_manifest=tomllib.loads((ROOT/'Cargo.toml').read_text())
lock=tomllib.loads((ROOT/'Cargo.lock').read_text())
root_version=root_manifest['workspace']['package']['version']
expected={Path(m).name for m in root_manifest['workspace']['members']}
actual={p['name'] for p in lock.get('package',[])}
if not expected.issubset(actual): errors.append(f'Cargo.lock workspace packages missing={expected-actual}')
for pkg in lock.get('package',[]):
    if pkg['name'] in expected and pkg['version']!=root_version: errors.append(f'{pkg["name"]}: lock version {pkg["version"]} != workspace version {root_version}')
# Ensure each root member's direct local path dependencies are recorded in its lock entry.
lock_by_name={pkg['name']:pkg for pkg in lock.get('package',[])}
for member in root_manifest['workspace']['members']:
    member_path=ROOT/member
    manifest=tomllib.loads((member_path/'Cargo.toml').read_text())
    package_name=manifest['package']['name']
    lock_package=lock_by_name.get(package_name)
    if lock_package is None:
        errors.append(f'{package_name}: no lock package entry')
        continue
    lock_deps=set(lock_package.get('dependencies',[]))
    for section in ('dependencies','dev-dependencies','build-dependencies'):
        for dep_name,spec in manifest.get(section,{}).items():
            if isinstance(spec,dict) and 'path' in spec:
                target_manifest=tomllib.loads((member_path/spec['path']/'Cargo.toml').read_text())
                canonical=spec.get('package',target_manifest['package']['name'])
                if canonical not in lock_deps:
                    errors.append(f'{package_name}: local path dependency {canonical} absent from lock entry')
# The vendored AERA kernel workspace remains nested/isolated from Constantine's Cargo workspace.
aera_root=ROOT/'vendor/aera-kernel'
if not (aera_root/'Cargo.toml').exists(): errors.append('missing vendored AERA workspace manifest')
else:
    aera_manifest=tomllib.loads((aera_root/'Cargo.toml').read_text())
    aera_members=set(aera_manifest.get('workspace',{}).get('members',[]))
    if aera_members!={'kernel','abi','quantum','linux-abi'}: errors.append(f'vendored AERA workspace member set mismatch: {aera_members}')
    if not (aera_root/'kernel/src/syscall.rs').exists(): errors.append('missing vendored AERA syscall source')
    if not (aera_root/'abi/src/lib.rs').exists(): errors.append('missing vendored AERA ABI source')
    if not (aera_root/'aera-nmi-r7.iso').exists(): errors.append('missing AERA baseline UEFI ISO input')
    if not (aera_root/'OVMF_VARS_R7.fd').exists(): errors.append('missing AERA baseline OVMF VARS input')
    if (aera_root/'firmware').exists(): errors.append('FerriFirm/firmware subtree should not be vendored into Constantine')
# AERA excerpt checksums are pinned locally for package integrity.
for line in (ROOT/'docs/AERA_SOURCE_SHA256SUMS.txt').read_text().splitlines():
    if not line.strip() or line.startswith('#'): continue
    digest, rel=line.split('  ',1)
    p=ROOT/rel
    if not p.exists() or hashlib.sha256(p.read_bytes()).hexdigest()!=digest: errors.append(f'AERA reference checksum mismatch: {rel}')
if errors:
    print('PACKAGE CHECK FAILED')
    for e in errors: print(' -',e)
    sys.exit(1)
print(f'PACKAGE CHECK PASS: embedded Modules/Scripts archives exist, {count} script files match byte-for-byte; source archive marks {executable_count} executable, Cargo.lock matches {len(expected)} workspace crates, AERA excerpt hashes match, vendored AERA workspace sources and baseline inputs are present.')

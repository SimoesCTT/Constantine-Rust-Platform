#!/usr/bin/env python3
"""Offline structural checks for the Constantine workspace (not a Rust compiler)."""
from pathlib import Path
import re, sys, tomllib
ROOT=Path(__file__).resolve().parents[1]
manifest=tomllib.loads((ROOT/'Cargo.toml').read_text())
members=manifest['workspace']['members']
errors=[]
for member in members:
    crate=ROOT/member
    cm=crate/'Cargo.toml'
    if not cm.exists(): errors.append(f'missing workspace member manifest: {member}');continue
    data=tomllib.loads(cm.read_text())
    for section in ('dependencies','dev-dependencies','build-dependencies'):
        for name,dep in data.get(section,{}).items():
            if isinstance(dep,dict) and 'path' in dep:
                if not (crate/dep['path']/'Cargo.toml').exists(): errors.append(f'{member}: unresolved path dependency {name} -> {dep["path"]}')
            elif isinstance(dep,dict) and 'workspace' in dep:
                continue
            elif name == 'libm' and dep == '0.2':
                continue
            else:
                errors.append(f'{member}: external/unrecognized dependency {name} (only libm 0.2 is allowed for no_std math)')
    rs=list((crate/'src').glob('*.rs'))
    if not rs: errors.append(f'{member}: no Rust source files')
    lib_root=crate/'src/lib.rs'
    if lib_root.exists():
        first=next((line.strip() for line in lib_root.read_text().splitlines() if line.strip()),'')
        if first!='#![no_std]': errors.append(f'{member}: library root must declare #![no_std]')
    # Basic delimiter scan, skipping strings/comments. This is not syntax/type checking.
    for f in rs:
        src=f.read_text(); stack=[]; i=0; state='code'; block_depth=0
        if src.startswith('\\\n'): errors.append(f'{f.relative_to(ROOT)}: stray leading backslash before Rust source')
        pairs={')':'(',']':'[','}':'{'}
        while i<len(src):
            c=src[i]; n=src[i+1] if i+1<len(src) else ''
            if state=='line_comment':
                if c=='\n': state='code'
                i+=1;continue
            if state=='block_comment':
                if c=='/' and n=='*': block_depth+=1;i+=2;continue
                if c=='*' and n=='/': block_depth-=1;i+=2;state='code' if block_depth==0 else 'block_comment';continue
                i+=1;continue
            if state=='string':
                if c=='\\': i+=2;continue
                if c=='"': state='code'
                i+=1;continue
            if c=='/' and n=='/':state='line_comment';i+=2;continue
            if c=='/' and n=='*':state='block_comment';block_depth=1;i+=2;continue
            if c=='"':state='string';i+=1;continue
            # Character literal, distinguish from lifetime token such as 'a or 'static.
            if c=="'" and i+2<len(src):
                if src[i+1]=='\\' and i+3<len(src) and src[i+3]=="'": i+=4;continue
                if src[i+2]=="'": i+=3;continue
            if c in '([{': stack.append((c,i))
            elif c in ')]}':
                if not stack or stack[-1][0]!=pairs[c]: errors.append(f'{f.relative_to(ROOT)}: unmatched {c} at byte {i}');break
                stack.pop()
            i+=1
        if stack: errors.append(f'{f.relative_to(ROOT)}: unclosed delimiters {stack[-3:]}')
        if 'todo!(' in src or 'unimplemented!(' in src: errors.append(f'{f.relative_to(ROOT)}: unfinished macro stub found')
# Guard the shared telemetry CSV schema against header/formatter column drift.
telemetry_src=(ROOT/'crates/constantine-telemetry/src/lib.rs').read_text()
header_match=re.search(r'writer\s*\.\s*write_str\s*\(\s*"([^"\n]*)"\s*\)',telemetry_src)
format_match=re.search(r'write!\s*\(\s*writer\s*,\s*"([^"\n]*)"',telemetry_src)
if not header_match or not format_match:
    errors.append('telemetry CSV header/row formatter source could not be located')
else:
    header_columns=header_match.group(1).split(',')
    row_placeholders=format_match.group(1).count('{}')
    if len(header_columns)!=26: errors.append(f'telemetry CSV header has {len(header_columns)} columns, expected 26')
    if row_placeholders!=26: errors.append(f'telemetry CSV row has {row_placeholders} placeholders, expected 26')
if not re.search(r'fields\s*\.\s*len\s*\(\s*\)\s*!=\s*26', (ROOT/'crates/constantine-runtime/src/main.rs').read_text()):
    errors.append('runtime CSV replay parser column-count guard missing')

# Ensure the included reference archive and copied scripts are present.
if not (ROOT/'legacy-source/Modules.zip').exists(): errors.append('missing preserved Modules.zip')
if not (ROOT/'reference-aera/kernel-ipc.rs').exists(): errors.append('missing AERA IPC reference excerpt')
if not (ROOT/'reference-scripts').exists(): errors.append('missing reference scripts tree')
if errors:
    print('STATIC CHECK FAILED')
    for e in errors: print(' -',e)
    sys.exit(1)
print(f'STATIC CHECK PASS: {len(members)} workspace crates, path dependencies and libm 0.2 resolved, Rust delimiters balanced, source archive references present.')
print('Note: this is a structural check, not cargo compilation or runtime qualification.')

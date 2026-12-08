# AERA D29 — Change record

Date: 2026-11-26
Base: exact `AERA-D28-R1.zip` development package (SHA-256 `2249efe9d487e4cb2a289354f96928c0ea7bbb7a59c3be02f2559068682cabc0`).

## Scope

D29-A implements the object-bound capability-handle foundation for T12 and audits/fixes the warning categories reported by the D28 Fedora build. It does not claim completed IPC or a graphical desktop.

## Changed paths

- `kernel/src/capability.rs` — generation-tagged object capabilities, ranked locking, attenuation, descendant revocation, expanded self-test.
- `kernel/src/main.rs` — capability PASS marker, BootStack field naming, optional ISO9660 dead-code boundary.
- `kernel/src/kernel_threads.rs` — explicit code-pointer casts.
- `kernel/src/ahci.rs` — intentionally retained received-FIS page field naming.
- `kernel/src/copperlist.rs` — remove unused error variants/accessor.
- `kernel/src/fat32.rs` — remove duplicate cached geometry fields and unused whole-cluster helper.
- `kernel/src/gpt.rs` — exercise partition GUID fields in parser test.
- `kernel/src/kernel_sync.rs` — read retained diagnostic strings in error probes.
- `kernel/src/ownership.rs` — remove unused pool introspection APIs.
- `kernel/src/pci.rs` — log decoded BAR attributes.
- `kernel/src/thelevel.rs` — exercise buffer length/emptiness/memory-return methods in self-test.
- `kernel/src/thelevel_resources.rs` — document narrow allowances for the generic backend transition contract not yet connected to VirtIO.
- `kernel/src/usermode.rs` — remove unused syscall-number aliases.
- `kernel/src/vfs.rs` — document the future write/flush interface and error outcomes.
- `kernel/src/virtio_gpu.rs` — remove unused persistent transport fields and replace the subtle GPU pattern with a high-contrast AERA diagnostic surface.
- `kernel/Cargo.toml`, `abi/Cargo.toml` — inherit workspace license metadata.
- `AERA-README.md`, `doc/D29-CAPABILITY-HANDLES.md` — preserve history and record scope/verification boundary.

## Exclusions

- No Git operation.
- D25/D26 and D27 acceptance code/evidence are not intentionally modified.
- ABI definitions and syscall numbering are unchanged.
- `SendIpc`/`RecvIpc` and Ring-3 IPC blocking/wakeup are not implemented in D29-A.

## Validation

The user's 2026-11-26 Fedora/QEMU D29 serial log contains the capability contract PASS marker, GPU resource tests, display-submission marker, and full D24-D27/Ring-3 regression sequence through permanent idle. The log was captured while QEMU remained at the expected idle state. The separate build transcript and explicit `verify-d29.sh` output were not supplied, so those two evidence items remain unconfirmed. The authoring environment has no Rust/QEMU toolchain.

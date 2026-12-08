# D24-B R13 — R12 compiler correction

## Evidence from the R12 attempt

The Fedora build reported five `E0133` errors in `kernel/src/smp.rs`. All five
were calls to the unsafe `crate::serial::debugcon_byte()` function without an
`unsafe` block:

- three `F` failure markers (AP idle-stack/online failure, common AP failure,
  and null AP handoff info);
- the `B` and `b` markers bracketing the BSP's `goto_address` publication.

The build also reported two `unnecessary_unsafe` warnings: a nested unsafe
block around `cli; hlt` within an already unsafe outer scope in `main.rs`, and
an unnecessary unsafe wrapper around `__cpuid(1)` in `gdt.rs`.

The ISO was absent because the build had failed before ISO creation. QEMU
therefore did not boot and the log contains no R12 PCI/AP runtime evidence.

## R13 changes

- Wrap all five `debugcon_byte()` calls in explicit `unsafe` blocks.
- Remove the redundant inner `unsafe` around the `cli; hlt` loop in
  `main.rs`; it remains within the surrounding unsafe scope.
- Remove the redundant `unsafe` wrapper around `__cpuid(1)` in `gdt.rs`.
- Preserve the PCI no-readback path, `P/R/W/w/S` debugcon sequence, AP
  publication ordering (`B`, atomic store, fences, `b`), AP `A/R` entry
  markers, and failure-only `F` marker behaviour.

## Validation status

Source-level edits and ZIP integrity are checked when this package is built.
This environment has no `cargo`, `rustc`, or QEMU executable, so no compile or
runtime success is claimed. On Fedora, run `./scripts/mkiso.sh`; only after it
succeeds should `./run-qemu.sh` be run. A successful ISO build is not by itself
D24-B acceptance.

D24-B still requires one two-vCPU boot that passes all previous regressions,
GPU queue/recovery/presentation and checkerboard output, AP entry and Online
publication on its private guarded idle stack, BSP-only scheduling, and
permanent BSP idle.

# AERA Linux ABI L2-B — FIX5 clean-up and acceptance gate

Date: 2026-11-28

## Baseline evidence from FIX4

The supplied FIX4 QEMU serial log showed:

- GDT slots arranged with user data at selector `0x1B` and user code at
  selector `0x23`.
- Loaded-GDT and live-TSS validation passing.
- Ring-3 return frames using `CS=0x23` and `SS=0x1B`.
- L2-A mmap/munmap/mprotect/brk/TLS regression passing.
- L2-B failed-`execve` preservation and successful image replacement passing.
- The execve child exiting and being reaped; subsequent input-broker
  lifecycle activity continued without an exception in the supplied log.

The serial/debugcon attachments did not contain the build wrapper's final
`AERA Linux ABI L2-B ACCEPTED in QEMU.` line. Therefore this evidence is
kernel-side runtime success, not a complete wrapper acceptance result.

## FIX5 source changes

1. Removed the bounded `[IRET-FIX3]` selected-frame trace and its assembly
   callback. This removes diagnostic serial traffic without changing the
   exception dispatch or interrupt-return frame.
2. Removed verbose `[GDT-D23N-TRACE]` descriptor/selector dumps.
3. Retained descriptor-image validation, GDTR verification, active kernel
   selector checks, TSS selector checks and live TSS descriptor validation.
4. Added one stable `[GDT] descriptor and selector validation PASS` marker
   after the validators complete on the bootstrap CPU.
5. Changed `build-linux-l2-b.sh` to require that stable validation marker
   rather than a temporary diagnostic trace.
6. Retained the FIX4 SYSRET selector layout and the unit test that verifies
   the STAR-derived user CS/SS values.

## Required Fedora 45 acceptance

From the extracted project root:

```bash
bash build-linux-l2-b.sh
```

The script performs formatting, workspace tests, the bare-metal release
build, ISO reconstruction and the finite QEMU run. Acceptance requires the
GDT validation marker, L2-A regression marker, L2-B failed-execve/image-
replacement marker, the kernel execve replacement marker and managed Linux
process-exit marker, followed by the script's final acceptance line.

## Scope and status

This archive is source-only. It has not been compiled, tested with Cargo, or
run in QEMU in the preparation environment. L2-B remains pending the clean
FIX5 Fedora 45 acceptance run. The embedded executable registry and empty
`argv`/`envp` limitations documented in `LINUX-L2-B-BUILD.md` remain unchanged.

# Linux ABI L2-B FIX4 regression note

## FIX3 evidence and root cause

The FIX3 serial trace captured a selected Ring-3 return frame with:

- `CS=0x1b`
- `SS=0x13`
- `RSP=0x801fd0`
- `RIP=0x400142`
- interrupt vector `0x20` (timer)

The following exception was `#GP(0x10)` at `iretq`. The kernel GDT trace
showed slot 3 was user code (`0x18`, RPL3 selector `0x1b`) and slot 4 was
user data (`0x20`, RPL3 selector `0x23`).

The source configured `IA32_STAR` upper selector base as `0x08`. In 64-bit
mode, SYSRET derives `SS=(STAR[63:48]+8)|3` and
`CS=(STAR[63:48]+16)|3`. Therefore this configuration produced
`SS=0x13` and `CS=0x1b`: the CS matched the code descriptor, but SS selected
the kernel-data descriptor with RPL3. The old unit test encoded the same
incorrect selector arithmetic by treating `+16` as SS and `+24` as CS.

This explains why the timer interrupt later saved `SS=0x13` and why IRETQ
raised `#GP(0x10)`. It is a SYSRET/GDT selector-layout mismatch, not a timer
scheduler frame overwrite.

## FIX4 correction

FIX4 aligns the GDT and STAR layout with architectural SYSRET selector
derivation while retaining valid Ring-3 code/data descriptors:

- GDT slot 3 (`0x18|3 = 0x1b`) is now user data.
- GDT slot 4 (`0x20|3 = 0x23`) is now user code.
- `IA32_STAR[63:48]` is now `0x10`.
- SYSRET therefore loads `SS=0x1b` and `CS=0x23`.
- Native IRET-created process contexts use `CS=0x23`, `SS=0x1b`.
- Ring-3 syscall-entry validation and privilege-transition assertions were
  updated to the corrected selectors.
- The GDT descriptor validator and expected descriptor trace were updated.
- The bounded FIX3 `[IRET-FIX3]` trace remains enabled for confirmation.

The kernel SYSCALL entry selectors remain `CS=0x08`, `SS=0x10`. Scheduler
benchmark policy and process lifecycle behavior are unchanged.

## Verification status

Source-level consistency checks and archive integrity checks were performed
when preparing this package. This environment did not compile the kernel or
run QEMU. L2-B remains unaccepted until the Fedora 45 build script completes
and the child emits its success marker followed by the final acceptance line.

From the extracted project root:

```bash
bash build-linux-l2-b.sh
```

Preserve `linux-l2-b-logs/serial.log` and `linux-l2-b-logs/debugcon.log` if
any check fails. Confirm the first FIX3 trace after the Linux syscall return
shows `CS=0x23` and `SS=0x1b`.


## Superseded by FIX5

The FIX3 return-frame and FIX4 GDT trace hooks described above were temporary
diagnostics. FIX5 removes those hooks while retaining the corrected selector
layout, GDT/TSS runtime validation and SYSRET selector regression test. Use
`LINUX-L2-B-FIX5-REGRESSION.md` and `build-linux-l2-b.sh` for the current
clean acceptance procedure.

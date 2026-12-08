# D23-D — Per-CPU interrupt extended-state scratch

## Objective

Remove the shared interrupt XSAVE scratch image and shared resume selector so
that interrupt-entry extended-state handling is owned by the executing CPU.
Keep the existing Ring-3 process and kernel-thread FPU images unchanged.

## CPU-local layout

`CpuLocal` embeds four 4096-byte, 64-byte-aligned `FpuState` scratch images,
a CPU-local `fpu_restore_ptr`, and an assembly-maintained scratch nesting
counter. The `repr(C, align(64))` offsets are checked at compile time and used
as named constants by the IDT and process-resume assembly.

The common entry increments the scratch depth before XSAVE/FXSAVE, computes
`CpuLocal + scratch_offset + (depth - 1) * 4096`, and saves into that slot. The
selected image is restored before the depth is decremented. A fifth nested
entry enters a fatal halt path rather than corrupting an outer image. Rust
copies the active slot into the current process or kernel-thread state. The
resume pointer is published to the current CPU's atomic selector and loaded
from `GS:[restore_offset]` by both common ISR return and `aera_resume_frame`.

## D23-D first-run regression and correction

The first QEMU run passed the four-slot structural self-test but failed the
existing D22-C kernel-worker timer-preemption/XSTATE test. Inspection found a
mode-selection bug in the common ISR assembly: after calculating the scratch
slot address, `RAX` held the slot offset. At nesting level one that offset is
zero, so `test rax, rax` incorrectly selected FXSAVE even when the global
XSAVE-enabled flag required XSAVE; the restore path still selected XRSTOR.

The corrected entry reloads `AERA_XSAVE_ENABLED` after computing the scratch
address and branches on that feature flag. This preserves the zero-offset
first slot while keeping the save and restore formats consistent. The user's
subsequent Fedora 45/QEMU run `qemu-20261125-131530.log` passes both the
four-slot structural diagnostic and the D22-C timer-preemption/XSTATE
regression.

## Tests and diagnostics

The boot self-test checks that all four slots have the expected addresses,
64-byte alignment, 4096-byte spacing, and a zero baseline depth. It checks the
restore selector's alignment and round-trips a known aligned state pointer,
then restores the kernel-state baseline.

Expected line:

```text
[FPU] PASS: Per-CPU nested interrupt XSAVE slots and GS-relative restore selector verified (4 levels).
```

## Boundaries

- Only the BSP is online; QEMU remains `-smp 1`.
- The XSAVE/XCR0 policy remains boot-wide and immutable. AP feature discovery,
  policy negotiation, and per-CPU XCR0 configuration are not implemented.
- Four nested common entries have distinct scratch slots. This does not by
  itself make all NMI handlers, kernel services, or interrupt stacks generally
  NMI-safe.
- Scheduler, process manager, timer and device/resource registries are not yet
  fully per-CPU or SMP-safe.
- The first runtime attempt exposed an XSAVE/FXSAVE mode-selection regression;
  the follow-up source correction is runtime verified by the user's complete
  Fedora 45/QEMU run `qemu-20261125-131530.log`. D22-B through D22-F and D23-A
  through D23-C, plus VM, GPU, APIC, Ring-3 scheduler and idle regressions, pass.
  The run reaches permanent idle with zero timer-preemption failures. The
  assistant did not independently compile or boot the source.

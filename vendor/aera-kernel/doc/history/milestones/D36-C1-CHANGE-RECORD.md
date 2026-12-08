# D36-C1 Change Record — Ring-3 Input ABI and Broker Bring-up

## Baseline

D36-B R1 is retained as the source baseline. Its keyboard IRQ1 and PS/2 mouse
IRQ12 producers, bounded queues, packet decoder, IRQ tracing and all unrelated
AERA subsystems are carried forward. No D36-B hardware acceptance is withdrawn.

## Changes

- Added ABI syscall 15 (`ReadInputEvents`) and a fixed-width 24-byte `InputEvent`.
- Added a bounded kernel reader (maximum 32 records per call). The complete
  output range is validated before dequeue; the caller must hold a PID-bound
  `Device/READ` capability for the aggregate input object.
- Added `grant_input_reader` for a designated kernel-created broker process.
- Added a dedicated Ring-3 broker process using the existing AddressSpace and
  ProcessManager construction path. It receives only its opaque input-read
  handle in a kernel-populated launch page, polls syscall 15, and prints a
  readiness marker and an event marker. Its event buffer is on a separate
  writable, non-executable user page; its code page is read-only/executable.
- The broker is created alongside the existing ELF and managed Ring-3
  regression processes. It does not alter the scheduler's BSP-only Ring-3
  policy, GS contract, AP work queues, IPC implementation, graphics, storage,
  TheLevel or CopperList paths.

## Runtime contract

A Fedora 45 release build and QEMU run must show the existing regression suite
passing, `[INPUT-BROKER]` creation, `AERA INPUT READY`, and `AERA INPUT EVENT`
after actual keyboard and mouse activity. Verify unauthorized syscall 15
returns `EPERM`, invalid output memory returns `EFAULT` without consuming queued
input, and simultaneous keyboard/mouse activity reaches the broker. These are
runtime gates, not claimed results of this source package.

## Verification performed in this package

The source-contract verifier checks the ABI layout, syscall dispatch, full
buffer validation before queue consumption, holder-bound capability check,
separate broker data page, capability handoff, broker launch, and retained
keyboard/mouse producers. Rust compilation and QEMU execution were unavailable
in the authoring environment and remain explicitly pending on Fedora 45.

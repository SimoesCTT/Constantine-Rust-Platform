# D24-N — asynchronous AP interrupt-state preservation

## Objective

Prove that the common interrupt entry/return path preserves the AP callback's
live architectural extended state when a real asynchronous fixed IPI arrives
while the callback is executing. The AP remains outside the scheduler.

## Delivery protocol

- Dedicated fixed xAPIC vector: `0xF9`.
- The AP callback runs on its private guarded idle stack and opens a sequence-
  tagged interruptible window.
- A small assembly-only routine saves the complete XSTATE image, publishes the
  window, executes `STI`, waits with a finite bound for the matching AP handler
  acknowledgement, executes `CLI`, and saves XSTATE again.
- The BSP waits for the exact open sequence, sends one fixed IPI to the AP, and
  requires the matching acknowledgement before accepting the work item.

## Interrupt handler contract

The D24-N handler performs no allocation, logging, locking, device operations,
or explicit SIMD work. The common assembly entry has already saved the AP's
GPRs and extended state into its CPU-local interrupt scratch slot. The Rust
handler verifies:

- logical CPU 1 is Online and the live APIC ID matches its CPU-local record;
- the D24-L work mailbox remains in `AP_WORK_RUNNING`;
- the sequence-tagged interrupt window is open;
- interrupt nesting depth is exactly one; and
- the active scratch image is exactly per-CPU slot zero, and the restore
  selector points to that same image; and
- the interrupt gate has cleared IF on handler entry.

It then publishes the exact sequence acknowledgement, increments the receipt
counter, sends one LAPIC EOI, and exits interrupt-depth accounting. The common
assembly epilogue restores the scratch image and returns with the interrupted
IF state through `IRETQ`.

## Architectural-state proof

The assembly window uses GPRs only between its before/after XSAVE (or FXSAVE)
operations. It compares all 4096 bytes after the asynchronous interrupt has
returned. The AP callback's deliberately clobbered x87, SSE, MXCSR and
policy-enabled AVX state is the live payload. The test therefore measures the
actual interrupt-entry/return preservation path rather than relying on the
Rust caller/callee SIMD ABI.

Independent 64-byte-aligned before/after images are reserved per CPU and
included in the storage ownership audit alongside the D24-M original/verify
images and interrupt scratch slots.

## Acceptance conditions

- 64 callback windows opened and 64 targeted fixed IPIs received.
- Exact monotonic sequence acknowledgements; no unexpected or duplicate
  deliveries; no timeout or state mismatch.
- 64 full 4096-byte before/after XSTATE comparisons pass.
- AP identity, interrupt depth, scratch/restore selector and EOI path validate.
- The callback resumes with IF clear and interrupt depth zero; no interrupt
  window remains open after completion.
- D24-M callback boundary, arithmetic, RSP and stack-guard checks remain green.
- D24-A through D24-M regression remains green; scheduler stays BSP-only.
- Kernel reaches permanent BSP idle with zero timer-preemption failures.

## Boundaries

This is one targeted AP fixed-IPI vector and one bounded interruptible callback
window. It does not establish nested NMI safety, arbitrary device IRQ routing to
APs, general interrupt registration, AP timer scheduling, multi-AP interrupt
stress, or general SMP scheduling. The test does not migrate processes or run
the AP scheduler.

## Build and runtime status

Source implemented against the accepted D24-M baseline. The authoring
container does not include `rustc`/`cargo`; compilation and runtime acceptance
must be established on Fedora 45. Rebuild the ISO with `./scripts/mkiso.sh`, run
the two-vCPU QEMU configuration, and execute `./scripts/verify-d24-n.sh` against
the matching serial and debugcon logs. Do not mark D24-N accepted until those
checks pass.

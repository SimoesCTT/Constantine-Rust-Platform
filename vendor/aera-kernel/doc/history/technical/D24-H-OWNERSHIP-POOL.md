# D24-H — cross-core ownership-pool serialization

## Goal

Remove the explicit single-core assumption from the fixed-capacity physical-frame
ownership record pool. Its record array, free-list head and free count must be
protected as one invariant by the production IRQ-save spin lock.

## Implementation

- Encapsulate all 16,384 records plus `free_head` and `free_count` in one `Pool`.
- Protect the pool with `IrqSpinLock<Pool>` at rank 20.
- Keep the existing caller contract: ownership API operations require local
  interrupts disabled. The lock additionally disables local maskable interrupts
  and serializes accesses from other online CPUs.
- `allocate`, `frame`, `next`, `set_next`, `release`, and `available` all take
  the same lock. `set_next` validates both records under one guard; it must not
  call the public `frame` function while holding the guard (recursive locking).
- Expose a narrow test-only guard that holds the actual pool lock without
  exposing pool contents.

## Cross-core test

A dedicated fixed IPI vector `0xF4` is installed in each CPU's IDT. The BSP
runs 64 rounds. In each round it holds the ownership pool lock, sends the IPI,
and waits for the AP to publish an intent marker immediately before calling
the normal ownership API. The AP then allocates a synthetic page-aligned frame,
reads it back through the normal lookup API, releases the record, and publishes
one acknowledgement. The BSP releases the lock only after observing the intent
marker, then checks the exact acknowledgement delta and unchanged free count.

The AP path runs only in the bounded interrupt handler. It does not enter the
scheduler, process table, TheLevel resource table, or device code.

## Explicit boundaries

This milestone serializes the ownership-record pool only. It does **not** make
TheLevel's resource table, PMM free-frame allocator, process/scheduler tables,
wait queues, or device registries generally SMP-safe. It does not enable AP
kernel threads, Ring-3 execution, migration, work stealing, or general SMP
scheduling.

## Runtime acceptance

Require all of the following in one two-vCPU Fedora/QEMU run:

- `[SMP-D24H] PASS` with exactly 64 forced BSP/AP contention rounds.
- D24-A through D24-G regression PASS markers.
- No `[SMP-D24H] FATAL`, AP startup/IPI failure, or ownership failure.
- `[SCHED] Timer preemption failures: 0`.
- Existing Ring-3, TheLevel, CopperList, VirtIO-GPU, kernel-thread and sync tests pass.
- `[SCHED] Entering permanent kernel idle context.`

The QEMU run is the runtime evidence; source inspection alone is not acceptance.


## Runtime acceptance evidence

**Accepted — 2026-11-26 06:20:19.** The user's two-vCPU Fedora/QEMU run
`qemu-20261126-062019.log` contains the exact `[SMP-D24H] PASS` marker for
64 forced BSP/AP ownership-pool contention rounds. The same boot passed
D24-D/E/F/G, the graphics and resource-lifecycle tests, kernel-thread and
synchronization tests, Ring-3 scheduling, recorded zero timer-preemption
failures, and reached permanent BSP idle. D24-I extends this accepted base
with separate PMM locking and a new vector-`0xF5` test; it is not yet runtime
accepted.

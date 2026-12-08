# D24-F — Cross-core IRQ-save spin-lock validation

**Status:** runtime accepted (user-provided Fedora/QEMU log, 2026-11-26).  
**Base:** accepted D24-E runtime archive.  
**CPU configuration:** two vCPUs, one BSP and one AP.  
**Scheduler boundary:** BSP-only; AP remains an interruptible private-idle CPU.

## Objective

D24-F validates the existing `IrqSpinLock` as a cross-core mutual-exclusion
primitive before ordinary AP kernel work is considered. Earlier D22
synchronization tests exercise mutexes, semaphores, condition variables and
wait queues on the BSP scheduler. They do not prove that a lock is contended
and acquired by two different CPUs.

## Implementation

- Adds fixed xAPIC vector `0xF3`, dedicated to the D24-F lock test.
- Uses the production `crate::sync::IrqSpinLock<u64>` implementation and its
  CPU-local preemption-depth and lock-rank bookkeeping.
- BSP acquires the shared lock and retains ownership while sending the AP IPI.
- AP publishes an atomic `waiting` marker immediately before calling the same
  `lock_irqsave()` API. BSP waits for this marker while still owning the lock;
  this ensures the AP has reached the contended acquisition path.
- BSP releases the lock. AP then acquires it, increments the protected counter
  exactly once, releases it, and publishes an acknowledgement.
- Repeats for 64 ordered rounds. Every wait is bounded. The test checks the
  exact acknowledgement delta, protected counter progression, unexpected
  deliveries and AP-side acquisition failures.
- AP acknowledges the LAPIC interrupt before entering the potentially
  contended lock path, so the BSP can continue and release the lock.

## Acceptance marker

The same two-vCPU QEMU boot must contain:

`[SMP-D24F] PASS: 64 forced BSP/AP cross-core lock-contention rounds serialized; AP acquired the shared IRQ-save lock only after BSP release; exact protected updates and acknowledgements; BSP-only scheduler retained.`

The complete D24-A through D24-E regression must also pass in that boot,
including the D24-D 64-round bidirectional IPI test, D24-E stale-translation
shootdown, graphics/CopperList presentation and recovery, scheduler tests,
zero timer-preemption failures, and permanent BSP idle.

## Explicit limits

D24-F does **not** establish general SMP safety for all kernel services. It
does not enable AP scheduling, process migration, shared run queues, work
stealing, multiple APs, cross-core wait-queue wakeups, or SMP-safe ownership
for process tables and device registries. It does not prove lock fairness,
priority inheritance, NMI safety, or arbitrary nested-lock graph correctness.
Those require separate audits and tests. The AP executes only the dedicated
lock-test interrupt handler and otherwise remains in its private idle loop.

## Runtime evidence

Accepted from the user-provided two-vCPU QEMU run `qemu-20261126-055417.log`:
D24-D, D24-E and D24-F markers were present, the full regression passed, timer
preemption failures were zero, and the BSP entered permanent idle. The separate
debugcon log `debugcon-20261126-055417.log` contained the expected AP markers.

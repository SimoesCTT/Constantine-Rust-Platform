# D23-F — Per-CPU timer and scheduler-quantum accounting

**Status: RUNTIME VERIFIED — user-provided Fedora 45/QEMU run 2026-11-26 19:29:08.**

D23-F moves scheduler accounting that is inherently local to the executing
logical processor into its `CpuLocal` record. The global PIT tick counter stays
as the boot-wide monotonic clock because process sleep deadlines, kernel-thread
deadlines and condition-variable timeouts currently use one clock domain.

## Changes

- `CpuLocal.scheduler_ticks` counts IRQ0 deliveries observed by that CPU.
- `CpuLocal.scheduler_quantum_elapsed` owns round-robin quantum progress; the
  five-tick quantum is no longer held in a module-global atomic.
- `CpuLocal.scheduler_preemptions` and
  `CpuLocal.scheduler_preemption_failures` own local scheduling outcomes.
- `timer::ticks()` remains the monotonic global PIT clock. On the current
  one-vCPU configuration each IRQ increments both the global clock and the
  current CPU's local tick count.
- `timer::quantum_expired`, `reset_quantum`, `record_preemption`, and
  `record_preemption_failure` now use the GS-selected `CpuLocal` record.
- The boot probe checks the local tick mirror against the global clock and
  verifies the quantum counter remains below its configured bound.
- The final scheduler report prints the logical CPU ID, local tick count,
  quantum progress, preemptions and failures. The scheduler acceptance check
  independently compares these local values with the BSP totals.

## Invariants and boundaries

- The global monotonic PIT clock remains authoritative for all current absolute
  deadlines. D23-F does not create per-CPU clocks or change deadline semantics.
- The local quantum is shared by all scheduling domains on one CPU, matching
  the previous single global quantum behavior. Kernel-worker quantum policy is
  not changed by this milestone.
- IRQ0 is an interrupt gate and the current handler is not concurrently
  re-entered by another CPU. Atomic operations are retained for diagnostics
  and future migration, not as an SMP proof.
- The single-CPU equality checks (`local ticks == global ticks`, local
  preemptions == reported preemptions) must be replaced by aggregation before
  APs are brought online. They are intentionally correct only with `-smp 1`.
- The PIT clock, APIC route, process table, kernel-thread table, scheduler,
  wait queues and device registries are not yet SMP-ready.

## Acceptance diagnostics

Expected early diagnostic:

```text
[CPU] PASS: Per-CPU PIT tick mirror and bounded scheduler quantum accounting verified.
```

Expected final diagnostics:

```text
[CPU] Scheduler accounting: logical_id=0, ticks=..., quantum_progress=.../5, preemptions=..., failures=...
[CPU] PASS: Per-CPU scheduler ticks, quantum state and preemption counters match the BSP scheduler totals.
```

The user's 2026-11-26 19:29:08 four-vCPU run contains both the early per-CPU
PIT mirror PASS diagnostic and the final per-CPU scheduler accounting match.
The same run records 1,304 timer-driven process switches and zero timer-
preemption failures, followed by the Ring-3 sleep/wakeup and idle regressions.
The process scheduler itself remains BSP-only.

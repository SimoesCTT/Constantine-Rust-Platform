# D37-C-R4 — Per-CPU idle transitions and tick attribution

## Scope

This revision hardens the AP per-CPU scheduler's idle handoff and separates
per-CPU PIT tick attribution into active-execution and idle-residency buckets.
It preserves the existing total scheduler tick counter and the BSP-only
Ring-3/legacy kernel-thread scheduling boundary.

## Idle state protocol

1. An AP drains its local run queue with interrupts disabled.
2. `percpu_scheduler::prepare_idle_sleep()` verifies the owning CPU and
   interrupt-disabled context, then publishes `CpuLocal.idle_sleeping = true`
   with Release ordering.
3. The AP immediately executes `sti; hlt`. The x86 STI shadow ensures a
   pending interrupt is recognized only after the HLT instruction, closing
   the queue-check-to-sleep lost-wakeup window.
4. The common interrupt dispatcher atomically swaps the sleeping flag to
   false with AcqRel ordering before vector-specific IPI/timer/device handling.
   Only the interrupt that observes `true` records an idle wakeup.
5. The AP drains newly published work and republishes sleeping immediately
   before its next `sti; hlt`.

The BSP permanent idle frame uses the same CPU-local state protocol. When a
device IRQ resumes the same idle frame, the common dispatcher re-publishes the
sleeping state before IRET. If the timer dispatcher selects a Ring-3 process,
the idle flag remains clear.

## Tick accounting

`timer::on_timer_interrupt(woke_from_idle)` retains the monotonic global PIT
clock and the per-CPU total scheduler tick count. It additionally increments
exactly one per-CPU bucket:

- `scheduler_idle_ticks`: the delivered timer interrupt was the first IRQ
  that observed the CPU asleep.
- `scheduler_active_ticks`: the timer interrupt arrived while the CPU was
  not marked asleep.

`cpu::scheduler_time_accounting()` returns `(total, active, idle)`. The
existing `scheduler_accounting()` tuple and its BSP regression comparisons
remain unchanged. These counters classify delivered PIT ticks; they do not
claim cycle-accurate residency or infer elapsed time between interrupts.

## Files

- `kernel/src/percpu_scheduler.rs`: owner-checked idle publication API.
- `kernel/src/smp.rs`: AP queue-empty → Release publication → `sti; hlt`.
- `kernel/src/cpu.rs`: per-CPU sleeping state and total/active/idle tick buckets.
- `kernel/src/idt.rs`: AcqRel sleeping-state consumption before vector dispatch;
  BSP idle-frame re-publication after non-timer wakeups.
- `kernel/src/timer.rs`: attributes each PIT tick using the wake state captured
  at interrupt entry.
- `kernel/src/process.rs`: BSP permanent idle and idle-frame transitions.

`kernel/src/scheduler.rs` in this workspace is the small CTT temporal-layer
scheduler; it does not own AP run queues or CPU tick accounting. The actual
per-CPU accounting structures live in `cpu.rs` and the interrupt tick source
in `timer.rs`, so this revision intentionally does not alter the unrelated
CTT scheduler.

## Verification boundary

The source-level verifier checks the state publication/consumption ordering,
both BSP/AP transitions, timer attribution, and preservation of existing
scheduler counters. Cargo compilation and QEMU execution must be run on the
Fedora 45 host. Runtime acceptance should verify D24/D25/D26/D27, D37-C input
lifecycle, idle wakeups, and the total = active + idle tick invariant on CPUs
that receive timer interrupts. This package does not claim broker
restart/replacement acceptance.

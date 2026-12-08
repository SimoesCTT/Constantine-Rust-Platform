# D23-G — Per-CPU idle stack and idle-transition accounting

**Status: RUNTIME VERIFIED — user-provided Fedora 45/QEMU run 2026-11-26 19:29:08.**

## Changes

- Each fixed `CpuLocal` record owns one statically reserved 16 KiB idle stack.
  The stack object is 16-byte aligned and is never reclaimed.
- `CpuLocal::idle_stack_bounds()` and `idle_stack_top()` expose only the
  owning stack's address range/top. The process scheduler obtains the stack
  through `cpu::current()`, which is GS-selected after D23-B.
- The former global `IDLE_STACK` is removed. `build_idle_frame()` writes its
  synthetic interrupt frame at the current CPU's idle-stack top.
- Idle-entry and idle-wakeup counters move from module-global process state
  into `CpuLocal.idle_entries` and `CpuLocal.idle_wakeups`.
- `cpu::idle_stack_self_test()` checks all eight reserved stack ranges for
  exact 16 KiB size, 16-byte alignment and pairwise non-overlap. It does not
  pretend uninitialized CPU slots are online.
- `idle_sleep_summary()` reports the current CPU's counters. On the current
  one-vCPU configuration this preserves the established output semantics.

## Invariants

- The idle stack belongs to one logical CPU and is not a process or kernel
  worker stack. It survives process exit and sleep transitions.
- TSS.RSP0 and `CpuLocal.kernel_stack_top` are still updated together by the
  existing `gdt::set_ring0_stack_top()` path before returning a selected frame.
- The idle stack is only used by its owning CPU. This change is a storage
  ownership migration, not proof of cross-CPU scheduler or interrupt safety.
- Pairwise stack-range checks cover all fixed CPU slots, including offline
  reservations, before any AP can be started.

## Runtime acceptance

Expected boot diagnostic:

```text
[CPU] PASS: Per-CPU 16 KiB idle stacks are distinct, aligned and guard-protected; low/high canary detection verified.
```

The final scheduler report must still show at least one idle entry and one
IRQ wakeup; `[SCHED] PASS: No-runnable-process idle context and IRQ wakeup
verified.` must remain present. All D22-B through D22-F and D23-A through
D23-F regressions must pass.

## Boundaries

The original D23-G change was a per-CPU storage/idle-accounting foundation,
not an AP scheduler. Its runtime diagnostic is present in the user's
2026-11-26 19:29:08 four-vCPU run: each per-CPU 16 KiB idle stack is distinct,
aligned and guard-protected, and low/high canary detection passes. Later D25/D26
runs exercise the AP-owned idle stacks, but the Ring-3 process scheduler and
legacy kernel-thread scheduler remain BSP-only.

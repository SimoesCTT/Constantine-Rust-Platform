# D24-G — Strict per-CPU lock-stack enforcement

**Status: RUNTIME VERIFIED — user-provided Fedora 45/QEMU run 2026-11-26 19:29:08.**
**Base:** runtime-accepted D24-F archive and QEMU evidence.
**CPU configuration:** two vCPUs, one BSP and one AP.
**Scheduler boundary:** BSP-only; AP remains an interruptible private-idle CPU.

## Objective

D24-F established actual BSP/AP contention on the production `IrqSpinLock`.
D24-G strengthens the lock-order bookkeeping: the previous single `held_lock_rank`
value could be restored out of order if an outer guard was explicitly dropped
while a higher-ranked inner guard remained live.

## Implementation

- Adds a bounded 16-entry lock stack to every `CpuLocal` record.
- Each entry records both the lock object's address and its rank.
- Acquisition rejects rank zero, rank inversion, stack overflow, invalid depth,
  and divergence between the rank summary and stack top.
- `try_release()` rejects non-LIFO release without consuming the guard; after
  inner guards are released, the outer guard can be released normally.
- Ordinary guard destruction uses the same check and halts on an invariant
  violation rather than silently corrupting lock-order state.
- The boot self-test exercises a deliberately attempted out-of-order release,
  verifies rejection, releases the inner lock, retries the outer release, and
  checks that the per-CPU stack and rank return to their initial state.

## Acceptance

The user's archived 19:29:08 four-vCPU log contains the exact acceptance marker below. The D25/D26 regression verifier passed against the same serial/debugcon pair.

The boot log must contain:

`[SYNC-D24G] PASS: bounded per-CPU lock stack, lock identity/rank tracking, strict LIFO release, out-of-order rejection and recovery verified.`

The integrated four-vCPU 19:29:08 run contains the D24-G marker alongside the
D24-A through D24-N and D25/D26 regression markers, zero timer-preemption
failures, and permanent kernel idle. The lock-stack test does not enable AP
process or kernel-thread scheduling.

## Explicit limits

D24-G does not enable AP scheduling or make wait queues, process tables, device
registries, or sleeping synchronization generally SMP-safe. It does not prove
NMI safety, fairness, priority inheritance, or arbitrary lock-graph correctness.

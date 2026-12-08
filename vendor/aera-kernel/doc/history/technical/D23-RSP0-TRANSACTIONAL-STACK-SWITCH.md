# D23-L — Transactional TSS.RSP0 stack switching

D23-L makes the per-CPU privilege-stack pointer update a checked transaction.

## Commit protocol

`gdt::set_ring0_stack_top()` now:

1. Rejects zero and non-16-byte-aligned candidates before touching state.
2. Snapshots RFLAGS and disables local maskable interrupts.
3. Validates the current RSP0/IST1/idle canaries and the old TSS.RSP0 ↔
   `CpuLocal.kernel_stack_top` tuple while interrupts remain disabled.
4. Writes the candidate to the packed TSS.RSP0 field and publishes the same
   value to the CPU-local active-stack mirror.
5. Reads both values back and rejects a failed readback, restoring the previous
   pair before returning.
6. Runs the runtime stack policy against the committed pair; on rejection it
   restores the previous pair.
7. Restores the caller's original IF state on every ordinary return path.

This is a single-CPU local transaction, not an SMP atomic primitive. The
scheduler remains responsible for holding its own lock and publishing the
matching execution owner as part of the context transition.

## Self-test

`stack_switch_transaction_self_test()` verifies that zero and unaligned
candidates are rejected without changing either half of the active tuple. It
then republishes the current valid top to exercise the successful TSS write,
CPU-local publication, readback and post-commit validation path.

Expected diagnostic:

```text
[CPU] PASS: TSS.RSP0 stack switches commit with interrupts masked, read back both TSS and CPU-local state, and reject invalid candidates without changing the active tuple.
```

## Constraints

- The candidate stack must already be mapped, writable and correctly aligned;
  this routine does not prove its allocation lifetime or full address range.
- Software canaries remain detection sentinels, not hardware guard pages.
- No AP startup, remote stack publication, per-CPU run queues, IPI protocol,
  remote TLB shootdown or SMP support is added. Keep QEMU at `-smp 1`.
- Build and QEMU verification must be performed on the Fedora host.

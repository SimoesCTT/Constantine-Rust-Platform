# D24-L — controlled AP work dispatch

## Objective

Move the AP beyond interrupt-only test participation without enabling general SMP scheduling. The AP receives a fixed IPI wakeup, returns from the interrupt handler, and then executes one bounded work item on its own guarded idle stack. The BSP remains the only scheduler CPU.

## Design

- Dedicated xAPIC fixed vector `0xF8`.
- One serialized, single-slot mailbox with monotonically increasing sequence, seed, step, result and explicit `IDLE -> QUEUED -> RUNNING -> COMPLETE` state transitions.
- The IPI handler validates AP logical identity, lifecycle and CPUID APIC identity, records the wakeup and sends EOI. It does not execute the job, allocate, lock, log, access devices or enter the scheduler.
- The AP idle loop claims a queued item after the interrupt has returned. It verifies logical CPU 1, APIC identity, online lifecycle, exact next sequence and interrupt depth zero. It disables maskable interrupts during the bounded operation.
- The worker computes a 1,024-term wrapping arithmetic progression. The BSP checks the result using the independent closed-form arithmetic-series formula.
- 64 sequential jobs; bounded IPI and completion waits; exact wakeup/execution/acknowledgement counters; mailbox serialization; CPU identity and zero interrupt-depth checks. A timeout poisons the mailbox rather than reusing a potentially outstanding request.

## Safety boundary

This is a deliberately narrow AP execution primitive, not general AP kernel readiness. The AP still does not run processes, scheduler queues, kernel threads, device drivers, TheLevel operations, CopperList operations, arbitrary callbacks, or general RPC. There is no work stealing, migration, multi-AP queue, dynamic allocation, or user work. The single AP continues to return to its private `sti; hlt` idle loop after each bounded item.

## Runtime acceptance

Pending Fedora 45 compilation and two-vCPU QEMU validation. Required marker: `[SMP-D24L] PASS`. The full regression must also retain D24-A through D24-K, zero timer-preemption failures and permanent BSP idle. The serial log proves graphics submission/completion, not the visible QEMU framebuffer; visual confirmation remains a separate check.

## Fedora 45 validation

From the extracted project root:

```bash
cargo build --release -p aera-kernel --target x86_64-unknown-none
./scripts/mkiso.sh
./run-qemu.sh
```

Then verify the exact run pair:

```bash
./scripts/verify-d24-l.sh logs/qemu-YOUR_TIMESTAMP.log logs/debugcon-YOUR_TIMESTAMP.log
```

D24-L is not runtime-accepted until the build succeeds, the exact `[SMP-D24L] PASS` marker appears, the verifier passes, the boot reaches permanent kernel idle, and the QEMU graphics test pattern is visually confirmed.

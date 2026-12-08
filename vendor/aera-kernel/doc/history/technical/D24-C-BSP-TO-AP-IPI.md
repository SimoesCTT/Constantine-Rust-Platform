# D24-C — BSP-to-AP fixed IPI foundation

**Status:** Fixed-IPI receive path is retained and exercised by later D24-D through D24-N runtime tests. The standalone two-vCPU D24-C acceptance log is not included in this source snapshot.

## 1. Purpose

D24-C proves that the BSP can deliver one fixed xAPIC inter-processor interrupt
(IPI) to the already-online AP and receive an atomic acknowledgement. It is the
first interruptible AP milestone, not general SMP scheduling.

The accepted D24-B architecture remains intact: BSP is the sole scheduler CPU;
AP logical CPU 1 owns its private GDT, TSS, GS base, shared-IDT register state,
and guarded 16 KiB idle stack. The AP does not run processes or kernel threads.

## 2. Vector and delivery contract

- Vector: `0xF1` (decimal 241), installed as a ring-0 interrupt gate in the
  shared IDT before the AP is released.
- Delivery: xAPIC fixed-delivery mode, physical destination, edge-triggered,
  no shorthand, destination APIC ID in the high ICR register.
- The BSP accepts only an 8-bit destination APIC ID and a legal fixed vector.
- ICR delivery-pending is polled before and after submission with a finite
  spin bound. The AP acknowledgement has a separate finite BSP wait bound.
- x2APIC mode remains explicitly unsupported.

## 3. AP interrupt path

The AP idle loop enters `sti; hlt`. The existing shared interrupt assembly
saves GPRs and the AP's extended state into that CPU's private XSAVE scratch
slot. `exception_dispatch` recognizes the dedicated D24-C vector and the local-APIC
spurious vector before the generic parked-AP fatal guard. The D24-C handler enters and balances the executing CPU's per-CPU
interrupt-depth accounting, selects that CPU's just-saved local interrupt
XSAVE scratch slot as the restore image (the AP is not a scheduler-owned
kernel-thread context), sends local-APIC EOI, validates that logical CPU 1 is
Online and that the executing APIC ID matches its CPU-local record, then
atomically increments the AP acknowledgement counter. An IPI received by any
other CPU increments an unexpected-delivery counter. The AP's spurious vector
`0xFF` has a separate no-EOI return path with the same per-CPU accounting and
FPU restore contract.

No logging, allocation, locks, timer work, process dispatch, or scheduler
operation occurs in this interrupt handler. The normal ISR epilogue restores
the AP's saved extended state and returns to its idle loop.

All other AP exceptions and interrupt vectors remain fatal. This single
vector exception is deliberately narrow.

## 4. BSP self-test

After `smp::start()` publishes the AP Online and `smp::self_test()` completes,
the BSP reads AP logical CPU 1's validated APIC ID, snapshots the acknowledgement
counter, sends one fixed IPI, and waits for exactly one new acknowledgement.
A timeout, counter change other than exactly +1, or unexpected-delivery count
change fails the boot. The success line is:

```text
[SMP-D24C] PASS: BSP fixed IPI delivered to AP logical CPU 1; AP acknowledged vector 0xf1; scheduler remains BSP-only.
```

The line is only the IPI subtest. Integrated D24-C acceptance also requires
every D24-B regression marker, visible GPU test pattern, zero scheduler
preemption failures, and permanent BSP idle in the same run.

## 5. Interrupt and ownership invariants

- The AP has interrupts enabled only after it has completed its private-stack
  switch, HHDM NX handoff, and Online publication.
- PIT IRQ0 remains routed to the BSP by the IOAPIC. AP local timer and unused
  LVT sources remain masked.
- The AP never joins scheduler queues and never enters process or kernel-thread
  dispatch.
- The IPI handler uses only CPU-local interrupt scratch and atomic counters;
  it does not acquire shared locks or write the serial console.
- The BSP waits are bounded. A stuck ICR or missing AP acknowledgement is a
  reported failure rather than an infinite wait.
- This does not yet provide AP-to-BSP IPI, broadcast IPI, TLB shootdown,
  reschedule IPI, timer migration, multiple APs, CPU hotplug, or SMP-safe
  shared-device ownership.

## 6. Fedora build and runtime validation

From the project root:

```bash
cargo build --release -p aera-kernel --target x86_64-unknown-none
./scripts/mkiso.sh
./run-qemu.sh
```

The run must use exactly two vCPUs. Preserve the matching serial and debugcon
logs. Run:

```bash
./scripts/verify-d24-c.sh logs/qemu-YYYYMMDD-HHMMSS.log logs/debugcon-YYYYMMDD-HHMMSS.log
```

The later D24-D through D24-N tests exercise the same fixed-IPI receive path
as a prerequisite to their bidirectional IPI, TLB, ownership and AP execution
checks. The latest archived four-vCPU run passes those later regression
markers. This snapshot does not contain a separate two-vCPU log for the
standalone `[SMP-D24C] PASS` marker, so D24-C is not independently labelled
runtime verified here.


## D24-D continuation

D24-D retains this D24-C receive path and adds a reciprocal AP-to-BSP echo interrupt for each BSP request. See `doc/D24-D-BIDIRECTIONAL-IPI.md` for the round-trip protocol and current validation status.

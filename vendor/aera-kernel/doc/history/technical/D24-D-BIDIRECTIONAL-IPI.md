# D24-D — Bidirectional fixed-IPI round-trip

## Objective

Prove controlled interrupt delivery in both directions between the BSP and
one online AP, without admitting the AP to the scheduler.

## Protocol

- Keep the D24-C fixed xAPIC vector `0xF1`.
- BSP submits one physical-destination fixed IPI to AP logical CPU 1.
- The shared handler validates the executing CPU's logical ID, lifecycle and
  CPUID APIC ID against that CPU's CPU-local record.
- AP acknowledges the incoming request and submits exactly one fixed IPI to
  the BSP. The BSP acknowledges the response. The BSP does not echo, so the
  exchange cannot form an interrupt ping-pong.
- Per-CPU receive counters and AP outbound counters are checked for 64
  sequential transactions. Each transaction has a bounded acknowledgement
  wait; excess counts, unexpected CPU identity and outbound send failure fail
  the test.
- The test runs after PIT initialization and the IRQ-delivery probe. The BSP
  enters the test with IF normally clear during early boot, so the test saves
  RFLAGS, enables maskable interrupts for the bounded round-trip window, and
  restores the original IF state on every normal return path. This is required
  for the BSP to receive the AP's reciprocal IPI.

## Interrupt-context constraints

The handler performs no allocation, logging, lock acquisition, scheduler
operation, process work or device work. It uses the established common ISR
save/restore path, performs Local APIC EOI, updates atomics and (on the AP)
submits the reciprocal IPI. The AP remains in its interruptible private idle
loop; no scheduling or migration is enabled.

## Acceptance

The kernel emits:

`[SMP-D24D] PASS: 64 ordered BSP->AP requests and AP->BSP echo IPIs acknowledged exactly once per CPU; no unexpected deliveries; scheduler remains BSP-only.`

This marker alone is not full milestone acceptance. The same two-vCPU run
must retain the D24-B AP lifecycle audit, all existing memory/process/thread/
Ring-3/synchronization tests, TheLevel and CopperList tests, VirtIO-GPU
presentation and recovery checks, zero preemption failures, and permanent BSP
idle. A successful source edit is not a successful build or runtime test.

## Current status

R1 correction: the first runtime attempt exposed that the BSP entered the
round-trip test with IF clear, so it could send the AP request but could not
service the AP's echo IPI. The test is now scheduled after PIT initialization
and the IRQ-delivery probe, temporarily enables BSP maskable interrupts while
waiting, and restores the incoming IF state. Timeout diagnostics now identify
whether the AP request acknowledgement or BSP echo acknowledgement is
missing. This correction is source-packaged but still requires a fresh build
and QEMU runtime validation on the user's Fedora environment.

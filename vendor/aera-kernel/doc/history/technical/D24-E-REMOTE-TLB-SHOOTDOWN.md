# D24-E — Targeted remote TLB shootdown

## Objective

Introduce the first real cross-CPU memory-coherency operation after the
validated D24-D bidirectional IPI foundation. The BSP can synchronously
invalidate one page translation in the single online AP without admitting the
AP to the scheduler.

## Vector and mailbox

- D24-D retains fixed xAPIC vector `0xF1` for bidirectional acknowledgement.
- D24-E uses fixed xAPIC vector `0xF2`; it has a dedicated ISR stub and shared
  immutable IDT gate installed before AP release.
- The BSP publishes one canonical, page-aligned virtual address, a probe flag,
  and a monotonically increasing sequence before sending a physical-destination
  fixed IPI to logical CPU 1.
- The AP validates logical CPU 1, Online lifecycle, and CPUID APIC ID against
  its CPU-local record. It executes `INVLPG` for the requested address and
  publishes the exact request sequence.
- The BSP serializes requests, checks one-and-only-one AP receipt, and uses a
  bounded acknowledgement wait. A send failure, timeout, unexpected delivery,
  or sequence mismatch poisons the channel; mailbox storage is not reused
  after an ambiguous delivery.
- The interrupt path performs no allocation, logging, locking, scheduling,
  process work or device work. It uses the established per-CPU interrupt/FPU
  scratch protocol and sends Local APIC EOI.

## VM integration

The supervisor 4 KiB map, protect and unmap operations perform their local
`INVLPG` and then call the synchronous remote invalidation primitive. Before
the AP reaches Online, the remote operation is a no-op. The HHDM huge-page
demotion path also invalidates the target alias on the AP after the local
full flush. The operation is restricted to the shared kernel root currently
used by the BSP and parked AP.

The current primitive does not cover user address-space roots, PCID-specific
translations, multiple APs, range batching, or concurrent page-table mutation.
Callers must update page tables before requesting the shootdown and must not
free a removed frame until the remote acknowledgement has completed.

## Self-test

The boot-time test uses two allocated physical frames with distinct 64-bit
markers and one reserved kernel virtual address:

1. Map frame A and ask the AP to invalidate/read the VA, thereby populating
   its TLB with frame A and confirming marker A.
2. Replace the PTE with frame B while invalidating only the BSP's local TLB.
3. Ask the AP to read the VA without invalidating. It must still observe
   marker A, proving that its TLB contains the stale translation.
4. Send the D24-E IPI. The AP executes `INVLPG`, reads the VA, and must observe
   marker B.
5. Unmap the VA. The regular unmap path waits for the AP invalidation before
   either frame is returned to the physical allocator.

The test checks exactly five ordered AP requests: map invalidation, initial
frame-A probe, stale frame-A read, frame-B shootdown/probe, and final unmap
invalidation.

The kernel emits:

`[SMP-D24E] PASS: AP stale translation was invalidated by the targeted BSP->AP TLB IPI; replacement frame observed; BSP-only scheduler retained.`

## Acceptance

The same two-vCPU QEMU run must contain the D24-E marker, D24-A topology,
D24-B AP lifecycle and private-stack audit, D24-D 64-round-trip marker,
all prior memory/process/thread/Ring-3/synchronization tests, TheLevel and
CopperList tests, VirtIO-GPU presentation and recovery, zero preemption
failures, and permanent BSP idle. Confirm the display pattern visually.
Source inspection and archive integrity are not a substitute for a Fedora
build and QEMU runtime result.

## Explicit boundary

D24-E does not enable AP scheduling, user address-space shootdown, multi-AP
broadcast, work stealing, process migration, or general SMP-safe ownership.
The AP remains parked on its private interruptible idle loop and the BSP
remains the sole scheduler CPU.

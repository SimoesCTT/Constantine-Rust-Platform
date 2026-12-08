# D24-K — Cross-core address-space invalidation and lifetime barrier

**Status: RUNTIME VERIFIED — R1 accepted in user-provided Fedora 45/QEMU runs; latest regression evidence 2026-11-26 19:29:08.**
**Base:** accepted D24-J archive and runtime.
**Scheduler:** BSP-only. The AP is parked outside the two controlled fixed-IPI phases.

## Why this milestone exists

D24-J established serialized ownership of the private address-space object and its page-table tree. That does not, by itself, make it safe to free a frame after changing a PTE: a second CPU can retain a translation in its TLB. D24-K tests the missing ordering edge: update the PTE, invalidate the remote translation, receive the acknowledgement, and only then reclaim the retired physical frame.

## Protocol

Dedicated xAPIC vector `0xF7` is registered as a separate D24-K handler. Its mailbox is serialized and sequence-numbered. The AP validates its logical CPU identity, APIC ID, lifecycle, request sequence, root alignment and user-VA range. The handler is bounded and performs no allocation, logging, lock acquisition, scheduler access or device work.

Each of 64 rounds uses one private `AddressSpace` and user VA `0x00400000`:

1. BSP asks the AP to enter phase 1. The AP loads the private PML4 into CR3, reads the user VA, checks the expected frame contents, and returns to its parked idle loop **without restoring CR3**. This deliberately keeps the AP's non-global user translation resident. The private address space shares the permanent kernel half, so the AP's idle code, stack, GS data, IDT and handler remain mapped.
2. BSP acquires the production rank-5 `ADDRESS_SPACE_LOCK`, allocates a replacement frame, writes its marker, and replaces the real user PTE. The retired frame remains allocated and owned.
3. While still holding the address-space lock, BSP sends phase 2. The AP receives vector `0xF7`, verifies it is still on the target CR3, executes `INVLPG` for the user VA, reads the new frame, restores the permanent kernel CR3, and only then publishes the acknowledgement. The AP handler does not acquire the address-space lock, so this wait cannot deadlock on that lock.
4. BSP observes the exact acknowledgement and replacement value. Only then does it remove the retired frame from the address-space ownership list and call the production PMM release path.
5. BSP immediately allocates one frame and requires the allocator's next LIFO result to be exactly the just-retired frame. It returns that frame to the PMM and releases the address-space lock.

Frame contents alternate between two distinct 64-bit markers. In phase 2 the AP first reads the VA without invalidating and must still observe the retired frame's marker; it then executes `INVLPG` and must observe the replacement marker. This proves both that a stale translation really existed and that the invalidation changed the translation before reclamation. Every round checks two exact acknowledgements. Failure, unexpected delivery, timeout, out-of-sequence acknowledgement, wrong translation, wrong CR3 restoration or incorrect PMM reuse is fatal.

## Locking and ordering

- Address-space ownership: rank 5, IRQ-save.
- Physical-frame allocator: rank 10, IRQ-save.
- BSP holds rank 5 while replacing the PTE, waiting for the AP's invalidation acknowledgement, and reclaiming the retired frame (which acquires rank 10).
- AP handler never takes rank 5 or rank 10. This is essential: it must not wait on a lock held by the BSP that is waiting for its IPI acknowledgement.
- PTE mutation precedes a Release publication of the request sequence. The AP reads the sequence with Acquire, invalidates, reads the replacement and restores CR3 before publishing its acknowledgement with Release. BSP waits with Acquire before reclaiming.

## Explicit safety boundary

This is a controlled two-vCPU proof for one private address space and one user page with PCID disabled. It does not implement or prove general active-CPU masks, arbitrary multi-address-space shootdown, PCID tagging/generation management, multi-page batching, process migration, work stealing, or general AP kernel execution. The AP is never admitted to the scheduler and does not execute a Ring-3 process. The D24-K handler is a narrow test protocol, not a general SMP RPC mechanism. Direct VM helpers outside the `AddressSpace` abstraction remain outside the claim.

## Initial runtime failure and R1 correction

The first two-vCPU run (`qemu-20261126-112305.log`) passed the preceding D24-A through D24-J markers, then emitted `[SMP-D24] FATAL: exception/interrupt entered on a parked AP` followed by the D24-K acknowledgement timeout. Source inspection identified the direct cause: `idt::init()` installed the `0xF7` gate, but `exception_dispatch()` routed only through `0xF6` before falling through to the generic parked-AP fatal path. Thus the D24-K handler was never called.

R1 added an explicit `SMP_ADDRESS_SPACE_TLB_IPI_VECTOR` dispatch to
`handle_address_space_tlb_interrupt()` immediately after the D24-J dispatch and
before the parked-AP fallback. No TLB protocol, page-table mutation,
reclamation, or D24-J code was changed. The R1 run `qemu-20261126-113924.log`
contains the exact D24-K acceptance marker; the latest 19:29:08 four-vCPU run
also retains that marker in the full D24/D25/D26 regression sequence.

## Acceptance marker

```text
[SMP-D24K] PASS: 64 AP-resident user-translation rounds; stale translation observed before targeted remote INVLPG; replacement observed before old-frame reclamation; exact PMM reuse; AP restored kernel CR3; BSP-only scheduler retained.
```

The full QEMU log must also retain D24-A through D24-J acceptance markers, memory and address-space regression, graphics/resource lifecycle, kernel-thread and synchronization tests, Ring-3 scheduler checks, zero timer-preemption failures and permanent BSP idle. Confirm the graphics pattern visually; logs alone cannot establish what appeared in the QEMU window.

## Fedora 45 test

From the extracted project root:

```bash
cargo build --release -p aera-kernel --target x86_64-unknown-none
./scripts/mkiso.sh
./run-qemu.sh
```

Then run:

```bash
./scripts/verify-d24-k.sh logs/qemu-YOUR_TIMESTAMP.log logs/debugcon-YOUR_TIMESTAMP.log
```

D24-K runtime acceptance was established by the R1 run `qemu-20261126-113924.log`, which contains the exact marker and reaches permanent BSP idle with zero timer-preemption failures. The full regression is also covered by the D24-L verifier on subsequent runs. A visual QEMU display check remains separate.

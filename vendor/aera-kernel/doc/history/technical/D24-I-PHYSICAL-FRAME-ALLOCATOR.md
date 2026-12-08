# D24-I — Physical-frame allocator cross-core serialization

**Status:** runtime accepted on Fedora 45/QEMU (2026-11-26); stable-Rust borrow-check correction applied and compiled; D24-I verifier passed. Visual confirmation of the graphics test pattern remains a separate user-side check.  
**Scope:** physical-frame allocator metadata and its allocation/release API only.  
**Scheduler:** BSP-only; AP remains in its private idle loop except for the tested IPI handler.

## Problem

Before D24-I, `memory.rs` held a `static mut FrameAllocator`. Allocation mutated the current usable-range cursor and range index; release mutated the free-frame stack and count. Batch release validated and committed multiple frames against that shared mutable state without cross-core exclusion. The implementation explicitly described itself as single-core and unsynchronized.

## Implementation

- The complete `FrameAllocator` now lives in `IrqSpinLock<FrameAllocator>` at rank 10.
- Initialization constructs a private `FrameAllocator` from the Limine map, then publishes the complete image while holding the lock. No other CPU can observe a partially initialized range table.
- `allocate_frame`, `free_frames` (and therefore `free_frame`), and the D24-I availability snapshot use the same lock.
- Batch release validates every address, range membership, duplicate-in-batch condition, existing free-stack membership and capacity before committing any element. The validation and commit remain in one critical section.
- `range_overlaps_usable_ram` remains a read-only query over the Limine memory map, not the mutable allocator state; it does not acquire the PMM lock.
- Rank 10 places the PMM lock below the D24-H ownership pool's rank 20 and kernel-thread table's rank 30. This is a local ordering choice, not proof that every call path in the kernel has a globally valid lock graph.

## D24-I cross-core test

A dedicated fixed xAPIC IPI vector `0xF5` invokes the AP-side test handler. The BSP runs 64 rounds. For each round:

1. BSP snapshots total available frames and acquires the real PMM lock.
2. BSP sends vector `0xF5` to the online AP.
3. AP first calls the lock's non-blocking acquisition path and must observe the exact "Lock is already held" result. If it acquires the lock, the round fails rather than being counted as contention.
4. Only after that failed acquisition does AP publish its waiting marker. BSP observes the marker and releases the lock.
5. AP allocates two distinct, page-aligned physical frames.
6. AP releases both with one atomic `free_frames` batch.
7. AP allocates twice again and checks exact LIFO reuse (`second`, then `first`).
8. AP releases the two frames and acknowledges exactly once.
9. BSP verifies the total available-frame count equals the pre-round snapshot.

All waits are bounded. The test rejects wrong CPU identity, unexpected delivery, failed AP operations, acknowledgement mismatch and allocator-count drift.

## Acceptance marker

```text
[SMP-D24I] PASS: 64 forced BSP/AP physical-frame allocator contention rounds serialized; two-frame allocation, atomic batch release, exact LIFO reuse and available-frame count restoration verified; BSP-only scheduler retained.
```

The integrated run must also retain D24-D, D24-E, D24-F, D24-G and D24-H PASS markers; the memory/address-space, TheLevel/CopperList, VirtIO-GPU, kernel-thread, synchronization and Ring-3 regressions; zero timer-preemption failures; and permanent BSP idle. Confirm the graphics test pattern visually.

## Explicit non-claims

D24-I does not prove all page-table operations safe under concurrent mutation, does not add AP scheduling, and does not enable unrestricted SMP kernel execution. Higher-level ownership, resource, process and device structures retain their own synchronization requirements. This milestone proves only the allocator metadata and tested API paths are serialized by the production lock.

## Fedora 45 test

From the extracted AERA project root:

```bash
cargo build --release -p aera-kernel --target x86_64-unknown-none
./scripts/mkiso.sh
./run-qemu.sh
```

Then run:

```bash
./scripts/verify-d24-i.sh logs/qemu-YOUR_TIMESTAMP.log logs/debugcon-YOUR_TIMESTAMP.log
```

A compile-time borrow-check issue in the batch-release commit loop was corrected by copying `free_count` to a local scalar before indexing `free_frames`, then writing the incremented count back. This preserves the single-lock validation/commit transaction and does not change allocator semantics.

The archive's source/package checks do not replace the user's Cargo build and QEMU runtime validation.


## Runtime acceptance evidence

Accepted from the user's two-vCPU run `qemu-20261126-063531.log` and independent debug console `debugcon-20261126-063531.log`. The exact D24-I acceptance marker is present. The run also records D24-D, D24-E, D24-F, D24-H, D24-G lock-stack, memory/address-space, TheLevel/CopperList, VirtIO-GPU, kernel-thread, synchronization and Ring-3 scheduler PASS markers; timer-preemption failures are zero; execution reaches permanent kernel idle.

The supplied `scripts/verify-d24-i.sh` was run against those two logs and returned `[D24-I-VERIFY] PASS`. Its final reminder remains applicable: the log confirms graphics submission/presentation protocol completion, but a human visual check of the QEMU display is not established by text logs alone.

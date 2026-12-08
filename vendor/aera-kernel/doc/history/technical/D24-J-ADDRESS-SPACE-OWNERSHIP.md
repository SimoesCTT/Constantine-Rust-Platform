# D24-J — Address-space and page-table ownership serialization

**Status:** runtime accepted from the two-vCPU Fedora/QEMU run `qemu-20261126-101348.log`.  
**Scope:** private `AddressSpace` objects and their lower-half page-table trees.  
**Scheduler:** BSP-only; the AP remains parked in its private idle loop except for the tested fixed-IPI handler.

## Objective

D24-I serialized physical-frame allocator metadata. D24-J adds the next ownership boundary: operations that create, activate, deactivate, mutate, release or destroy a private address space must not race with a second CPU inspecting that address space's page-table tree.

This is a focused ownership boundary for `AddressSpace`; it is not a blanket lock around every kernel VM operation.

## Production lock

`kernel/src/address_space.rs` defines one static `ADDRESS_SPACE_LOCK: IrqSpinLock<()>` at rank 5. The following public operations acquire it:

- `AddressSpace::create_kernel`
- `AddressSpace::activate` and `deactivate`
- `AddressSpace::map_zeroed_user_page`
- `AddressSpace::unmap_user_page`
- `AddressSpace::release_user_page`
- `AddressSpace::destroy`

The internal release path calls the already-locked unmap implementation rather than recursively acquiring the same lock. Page-table and ownership-list edits remain within the same critical section. Calls into the PMM use rank 10, preserving increasing lock order. The rank-20 ownership pool remains higher in the established ordering but is not acquired by these `AddressSpace` paths.

## D24-J cross-core test

A dedicated fixed xAPIC vector `0xF6` dispatches the AP-side test handler. The BSP creates a real private address space. For each of 64 rounds, while holding the production lock, the BSP constructs the actual lower-half page-table path and installs a real user PTE at `0x00400000` with RW/NX permissions. The root, virtual address and expected physical frame are published through atomics.

For each round:

1. BSP acquires the production address-space ownership lock and maps the user page through the already-locked production mutation path.
2. BSP sends vector `0xF6` to the online AP.
3. AP calls `try_lock_irqsave` and must observe the exact `Lock is already held` result. Acquiring it successfully is a test failure.
4. AP publishes its waiting marker only after proving contention.
5. BSP releases the lock.
6. AP acquires the same production lock and uses the read-only page-table inspector to verify the real PTE's physical frame and user/RW/NX permissions.
7. AP acknowledges exactly once; BSP checks bounded completion and exact counters.
8. BSP reacquires the production lock and removes/releases the mapping through the normal already-locked release path before the next round.

After 64 successful rounds, BSP clears the published test descriptor and destroys the now-empty private address space. The test uses the actual production lock and page-table tree, not a synthetic counter lock.

## Lock ordering and safety boundary

- Address-space lock: rank 5.
- Physical-frame allocator: rank 10.
- Physical-frame ownership record pool: rank 20.

The ordering is local to the paths listed above and is not a proof of a complete kernel-wide lock graph. Direct VM/page-table helpers outside the `AddressSpace` abstraction are not automatically covered by this lock.

The AP does not activate the tested user address space and does not execute a process. It only inspects the page-table tree from the fixed-IPI handler after acquiring the ownership lock. No AP scheduler, migration, work stealing, shared run queue or unrestricted SMP kernel execution is enabled. D24-E remains the separately tested remote TLB shootdown primitive for its existing shared-kernel mapping scenario; D24-J does not claim general user-address-space shootdown support.

## Acceptance marker

```text
[SMP-D24J] PASS: 64 forced BSP/AP address-space lock-contention rounds serialized; AP inspected the real private user PTE only after BSP release; exact acknowledgements; BSP-only scheduler retained.
```

The integrated run must also retain D24-D/E/F/G/H/I PASS markers, memory/address-space and graphics regressions, kernel-thread/synchronization and Ring-3 scheduler checks, zero timer-preemption failures, and permanent BSP idle. Confirm the graphics test pattern visually; text logs alone cannot prove what appeared on the QEMU display.

## Fedora 45 test

From the extracted project root:

```bash
cargo build --release -p aera-kernel --target x86_64-unknown-none
./scripts/mkiso.sh
./run-qemu.sh
```

Then run:

```bash
./scripts/verify-d24-j.sh logs/qemu-YOUR_TIMESTAMP.log logs/debugcon-YOUR_TIMESTAMP.log
```

D24-J runtime was accepted from the supplied QEMU log: the exact marker, full prior regression, zero timer-preemption failures and permanent BSP idle were present. The project verifier remains available for subsequent D24-K regression runs.

# D28 — IPC and capability enforcement (T12)

**Status:** D28 development baseline created; source audit complete; T12 kernel
implementation is not yet started or accepted.

**Baseline:** the exact user-supplied `AERA-D27-FOR-REVIEW.zip` snapshot. D27
source and ABI files are carried forward unchanged. D28 documentation records
the accepted D27/T11 runtime evidence and defines the next implementation
contract. The only non-documentation change in this initial D28 package is a
non-destructive QEMU log-retention correction in `run-qemu.sh`.

## 1. Purpose

D28 opens T12, the next core OS workstream: kernel-mediated inter-process
communication (IPC) with enforceable, object-bound capabilities. The exit
criterion remains the roadmap contract: processes communicate through a tested
kernel-mediated interface with enforced authority and cleanup.

This document is an implementation plan and source audit, not a claim that IPC,
capability delegation, or Ring-3 blocking is already implemented.

## 2. D27 baseline acceptance

The accepted D27 run is:

- `logs/qemu-20261126-204111.log`
- `logs/debugcon-20261126-204111.log`

The following command was executed against those exact files and returned PASS
for all included gates:

```bash
bash scripts/verify-d27.sh \
  logs/qemu-20261126-204111.log \
  logs/debugcon-20261126-204111.log
```

The run records four configured vCPUs, D27 enabled, a real SATA/AHCI disk,
GPT discovery, FAT32 mount with 130,299 clusters, both file reads, full long
filename enumeration, 16 D27 stress waves, 417 callbacks, 48 cyclic queued
migrations, queue/table saturation rejection and recovery, and permanent kernel
idle. QEMU is intentionally left running at permanent idle. This is the
regression baseline for D28.

## 3. Source audit — observed implementation

### 3.1 ABI

`abi/src/lib.rs` currently defines:

- `Syscall::SendIpc = 1` and `Syscall::RecvIpc = 2`.
- `IpcType::{Notify, Request, Response, DeviceIo}`.
- `CapRights` bits for `READ`, `WRITE`, `EXECUTE`, `GRANT`, `DEVICE_IO`, and
  `GRAPHICS_SUBMIT`.
- `Capability { cap_id, rights, owner_pid }` with a C representation.
- `IpcMessage { sender_pid, receiver_pid, msg_type, arg1, arg2 }` with a C
  representation.

The ABI unit tests pin syscall numbers, errno values and shared-structure
layouts. D28 must preserve these existing values and layouts unless a separately
reviewed ABI-version change is deliberately approved. A process-supplied
`sender_pid` must never be trusted as authority; the kernel must derive sender
identity from the current process context.

### 3.2 Existing mailbox source

`kernel/src/ipc.rs` contains a fixed 16-slot `IpcMailbox` with a 16-byte payload.
It scans for the first free slot, copies up to 16 bytes, and selects a message
for a receiver when `current_layer >= target_layer`. It is a simple primitive,
not a complete endpoint model. `kernel/src/main.rs` does not declare `mod ipc;`,
so this file is not currently part of the compiled kernel module tree. It is not
Ring-3 integrated and has no endpoint capability validation, sender identity
stamping, process lifetime handling, or scheduler integration.

### 3.3 Existing capability registry

`kernel/src/capability.rs` currently has a fixed 64-entry static registry. Each
entry contains a monotonically increasing `id`, `owner_pid`, a rights bitmask
and an active flag. `grant` issues an owner-bound rights record; `allows`
checks whether the owner has the requested rights; `revoke_owner` removes all
records for a PID. `self_test` covers owner isolation, rights checks, owner
revocation and monotonic ID progression on slot reuse.

The current implementation does not expose an object-bound handle table to
Ring-3, does not implement delegation, does not provide per-handle revocation,
and does not encode endpoint/object type. Its table operations use volatile
access to global mutable storage; there is no local lock in this module. D28
must not assume this is a general SMP-safe capability service merely because
D24-D27 established selected cross-core lock and scheduler paths.

Process creation currently grants `GRAPHICS_SUBMIT`; process teardown calls
`revoke_owner`. Existing graphics syscall and backend authorization use
`capability::allows(owner_pid, GRAPHICS_SUBMIT)`. D28 must preserve this working
graphics authorization path while introducing stronger object-scoped checks.

### 3.4 Syscall and scheduler integration

`kernel/src/syscall.rs` dispatches the existing implemented calls, but the
`SendIpc` and `RecvIpc` ABI values are not currently included in its syscall
constants or dispatch arms. They therefore fall through to the existing
not-implemented path.

`kernel/src/process.rs` has a fixed-capacity Ring-3 process table and process
states including `Blocked`; it already implements timer-based process sleep and
wake. `kernel/src/kernel_threads.rs` has `KernelWaitQueue`, but those wait queues
park kernel threads in the separate kernel-thread scheduler. They are not a
Ring-3 process wait mechanism. D28 must not wire Ring-3 IPC blocking to the
kernel-thread wait queue by mistake.

D27's AP work queues are bounded cooperative kernel-work queues. The Ring-3
process scheduler and legacy kernel-thread scheduler remain BSP-only. D28 IPC
must initially respect that boundary and must not introduce AP process
scheduling or assume that process tables, capability tables, or IPC endpoint
registries are already generally SMP-safe.

## 4. D28 implementation sequence

### D28-A — capability object and handle foundation

1. Define kernel-private object identity and object type. User-visible handles
   are opaque integers, never pointers or physical addresses.
2. Use generation-tagged slots so a freed slot cannot make an old handle valid
   again after reuse.
3. Bind each handle to a holder process, target object, rights mask and object
   type. Validate all four on every operation.
4. Define delegation: the delegator must possess `GRANT`; delegated rights must
   be a subset of the delegator's rights; delegation cannot amplify authority.
5. Define revocation semantics, including delegated descendants and endpoint
   closure. Revoked or stale generations must fail closed.
6. Integrate process-exit cleanup without breaking the existing graphics
   capability path.
7. Add fixed-capacity, allocation-free unit/self-tests for invalid owners,
   invalid rights, stale handles, generation rollover policy, rights
   attenuation, unauthorized delegation, revocation and slot reuse.

### D28-B — kernel-owned IPC endpoints

1. Define endpoint creation, ownership, close and lifetime rules.
2. Associate endpoint access with capability handles and explicit rights.
3. Use bounded queues with documented message-size and queue-capacity limits.
4. Copy and validate user messages at the syscall boundary; do not retain raw
   user pointers in kernel queues.
5. Stamp sender identity from the current process. Validate destination and
   message type; reject malformed, oversized, forged or unauthorized requests.
6. Define behavior for full queues, empty queues, closed endpoints and process
   exit while messages are queued.
7. Add tests for FIFO ordering, queue saturation, recovery after dequeue,
   cross-process authorization and cleanup.

### D28-C — Ring-3 syscall integration

1. Implement the existing `SendIpc` and `RecvIpc` syscall numbers without
   renumbering the ABI.
2. Validate user ranges and structure alignment/size before reading or writing
   user memory. Copy message records into kernel-owned storage before enqueue.
3. Return stable `Errno` results for invalid handles, permission failures,
   invalid pointers, oversized messages, closed endpoints and full/empty queues.
4. Add Ring-3 producer/consumer tests using distinct process identities.
5. Verify that a process cannot forge a sender PID, read another endpoint,
   receive another process's messages, or use a stale capability.

### D28-D — Ring-3 blocking and wakeup

1. Extend the Ring-3 process scheduler's own blocked/wakeup state for IPC.
2. Close the enqueue/dequeue-to-block race with a sequence or equivalent
   predicate protocol under the process scheduler's synchronization boundary.
3. Wake the correct blocked receiver when a message arrives and the correct
   blocked sender when queue capacity becomes available.
4. Define process-exit behavior for blocked senders/receivers and closed peers.
5. Add deterministic tests for no lost wakeups, no duplicate delivery, timeout
   behavior if included, and cleanup after termination.
6. Do not use `KernelWaitQueue` as a shortcut: it belongs to kernel-thread
   scheduling, not the Ring-3 process scheduler.

## 5. Security and correctness invariants

- Authority is checked by the kernel on every endpoint operation.
- A handle is meaningful only for its holder, generation, object and rights.
- Delegation can only attenuate rights; it cannot create new authority.
- User-provided PID fields are untrusted and never determine sender identity.
- User pointers are validated and copied; kernel queues never store user
  pointers or user-controlled kernel addresses.
- Queue capacity and message size are bounded and overflow-safe.
- Endpoint close and process exit invalidate authority and resolve waiters.
- Revocation and slot reuse cannot resurrect stale handles.
- Lock ordering follows the existing ranked-lock discipline. No sleeping wait,
  scheduler switch or user-memory access occurs while holding an unrelated
  global spin lock.
- D25/D26 and D27 source, tests and acceptance records remain unchanged.

## 6. Acceptance matrix

| Area | Positive test | Negative/recovery test |
|---|---|---|
| Capability handles | Valid holder/object/rights succeeds | Wrong holder, wrong type, stale generation rejected |
| Delegation | Subset rights delegated | Missing GRANT and rights amplification rejected |
| Revocation | Revoked handle becomes unusable | Descendant handles and slot reuse cannot revive authority |
| Endpoint ownership | Owner creates, sends and receives | Foreign process without authority rejected |
| Message integrity | FIFO delivery with kernel-stamped sender | Forged PID, malformed type, oversized message and bad pointer rejected |
| Bounded queues | Queue drains and accepts later messages | Full queue rejected or blocks according to specified mode; no overwrite |
| Process lifetime | Normal close and exit cleanup | Blocked peer and queued messages handled deterministically |
| Scheduler | Correct process wakes on matching event | No lost wakeups, duplicate delivery or wrong-process wake |
| Regression | D24-D27 and T11 gates remain PASS | No regression in SMP, graphics, storage or Ring-3 scheduling |

D28 is not accepted by source inspection alone. Acceptance requires a Fedora
45 release build, QEMU execution, explicit positive and negative IPC/capability
markers, the full D27 regression verifier, and permanent kernel idle. QEMU is
expected to remain running at idle.

## 7. Documentation and evidence policy

For every D28 substage, record the exact source paths changed, public ABI
changes (if any), invariants, capacity limits, lock ordering, test commands,
positive and negative results, failure/recovery behavior and remaining limits.
Preserve timestamped QEMU serial and debugcon logs. Do not overwrite prior
milestone evidence. Do not mark a stage complete until the user's Fedora/QEMU
run and the relevant verifier support that claim.

The inherited `SHA256SUMS` file is retained from the D27 snapshot and has not
been regenerated for this D28 documentation/script update. It is not a D28
integrity manifest. Hash generation is intentionally deferred during active
engineering, as requested.

## 8. Initial D28 package change boundary

This initial D28 package changes only:

- `AERA-README.md` — accepted D27/T11 status and D28 roadmap pointer.
- `doc/D27-MULTI-AP-STRESS.md` — actual D27 acceptance evidence.
- `doc/T11-A-AHCI-QEMU-DISK.md` — actual T11-A acceptance evidence and correct
  permanent-idle verification procedure.
- `doc/D28-IPC-CAPABILITY-PLAN.md` — this source audit and implementation plan.
- `run-qemu.sh` — stops deleting previous timestamped QEMU/debugcon logs.

No kernel or ABI source file is modified in this initial handoff. The D27 source
baseline remains intact; D28 IPC implementation begins as the next controlled
source change after this baseline is placed in the user's D28 working folder.

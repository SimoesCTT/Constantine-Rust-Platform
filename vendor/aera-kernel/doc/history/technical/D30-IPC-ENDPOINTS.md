# D30-A — Kernel-owned IPC endpoint foundation

**Status:** source implementation and boot-time contract test added; Fedora 45 release build, QEMU run, and verifier acceptance pending. D30-A is the endpoint-object and bounded-queue stage only. It does not claim Ring-3 IPC syscall integration or process blocking/wakeup.

## Implemented

- Compiled the previously dormant `kernel/src/ipc.rs` module into the kernel.
- Replaced the old unreferenced 16-slot mailbox primitive with a kernel-owned endpoint registry: 16 endpoints, each with a 16-message FIFO queue.
- Each endpoint is represented by a kernel-private, monotonically allocated object identity and an opaque D29 generation-tagged capability handle. The object identity is never returned to Ring-3.
- Endpoint creators receive `READ | WRITE | GRANT`. `ipc::delegate` delegates only rights accepted by the D29 capability table; delegated rights are attenuated and remain descendants of the owner's root handle.
- Send requires `WRITE`; receive requires `READ`. Capability validation is held across the endpoint operation using `capability::with_validated`, acquiring rank-15 capability lock before rank-16 endpoint lock. This prevents revocation/close from racing between authority validation and queue mutation.
- Messages are fixed-size records (`sender_pid`, `IpcType`, two 64-bit arguments). Sender identity is stamped from the kernel's `sender_pid` argument; there is no caller-supplied sender field and no retained user pointer.
- Message types are validated against the four existing ABI values (`Notify`, `Request`, `Response`, `DeviceIo`). Invalid values are rejected.
- Full queues return `QueueFull` without overwriting messages. Empty receive returns `Ok(None)`. FIFO dequeue and circular wrap are implemented.
- Explicit close runs under the rank-15 capability lock, acquires the rank-16 endpoint lock, verifies the creator, clears/retires the endpoint, and then revokes the root capability plus all delegated descendants before releasing the capability lock. A failed endpoint close leaves the capability tree untouched.
- Process teardown closes endpoints owned by the exiting process before `capability::revoke_owner` invalidates its capability tree. Teardown propagates endpoint-lock failure rather than silently continuing.
- No ABI structure, ABI version, syscall number, process scheduling policy, or AP scheduling behavior was changed.

## Capacity and lock contract

| Resource | Limit |
|---|---:|
| Endpoint objects | 16 |
| Messages per endpoint | 16 |
| Message record | 32 bytes (sender PID, message type, and two `u64` arguments) |
| Dynamic allocation | None |
| Capability lock | Rank 15 |
| Endpoint registry lock | Rank 16 |

The message type is one of the existing four ABI enum values. The queue is a bounded ring; no message overwrite or implicit truncation occurs. The capability lock is acquired before the endpoint lock when an operation must be atomic with authorization. No endpoint path calls back into the capability table while holding the endpoint lock.

## Boot-time contract test

`ipc::self_test()` runs before normal kernel initialization and exercises:

- Endpoint creation and distinct READ/WRITE delegation.
- Send denied to a READ-only recipient and receive denied to a WRITE-only recipient.
- Invalid message type rejection and holder isolation.
- FIFO ordering and kernel-stamped sender PID across all 16 queue slots.
- Saturation rejection on message 17 without overwriting queued data.
- Queue recovery and circular wrap after dequeue.
- Empty queue behavior.
- Owner close, descendant capability revocation, and stale-handle rejection.
- Process-exit endpoint cleanup and subsequent capability-tree cleanup.

The expected serial marker is:

```text
[IPC-ENDPOINT] PASS: Capability-bound endpoints, attenuated READ/WRITE delegation, kernel sender identity, FIFO, bounded saturation, queue wrap, close and process-exit cleanup verified.
```

## Explicitly not implemented in D30-A

- Ring-3 `SendIpc` and `RecvIpc` syscall dispatch. The existing ABI syscall numbers remain reserved and currently unimplemented.
- Copying `abi::IpcMessage` to/from user memory or syscall-level pointer/alignment validation.
- Blocking send/receive, process wait queues, wakeups, timeout semantics, or lost-wakeup handling.
- Peer-disconnect notification semantics beyond a closed endpoint returning `EndpointClosed` to kernel callers.
- General SMP process-table or Ring-3 scheduler support. The existing BSP-only Ring-3 scheduler boundary remains unchanged.

These are separate D30-B/D30-C gates and must not be inferred from the endpoint self-test.

## Fedora verification

After rebuilding and running the normal project workflow, execute:

```bash
./scripts/verify-d30.sh logs/qemu-YYYYMMDD-HHMMSS.log
```

The verifier checks the D30-A marker, D29 capability/display markers, D24-D27 regressions, T11 storage, Ring-3 TheLevel/CopperList and scheduler tests, and permanent idle. QEMU is expected to remain running at permanent idle; it need not exit.

**Verification boundary:** this authoring environment has no Rust toolchain or QEMU executable. Source-level work and static checks do not establish a successful Fedora compile or runtime test. D30-A remains pending until the user's Fedora run emits the marker and the verifier passes.

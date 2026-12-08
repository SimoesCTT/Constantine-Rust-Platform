# D31 — Ring-3 IPC syscall integration

**Status:** implementation and an in-kernel-scheduled Ring-3 probe added; Fedora 45 release build and QEMU acceptance pending. This milestone is the non-blocking syscall layer over the D30-A endpoint foundation.

## Scope

D31 connects the existing ABI syscall numbers `SendIpc = 1` and `RecvIpc = 2` to the D30-A capability-bound endpoint registry. No syscall numbers are changed and the ABI version remains 3.

- `SendIpc`: `RDI=endpoint`, `RSI=message_type`, `RDX=arg0`, `R10=arg1`. The kernel obtains the sender PID from the current process context and requires the endpoint capability's WRITE right.
- `RecvIpc`: `RDI=endpoint`, `RSI=IpcMessage*`. The kernel requires READ authority and copies one message to the caller's output record.
- Receive is deliberately non-blocking. An empty queue returns `Errno::WouldBlock`.
- The complete `IpcMessage` output range is checked page-by-page for user and writable permissions before the queue is touched. A bad output pointer returns `Errno::Fault` without consuming the queued message.
- The kernel fills both sender and receiver PID fields. There is no sender PID syscall argument; extra register values are ignored.
- Capability validation remains inside `ipc::send` / `ipc::receive`, held atomically across the endpoint queue operation. Existing D29/D30 object identity, holder isolation, rights attenuation, queue bounds and cleanup remain in force.

## Ring-3 contract probe

The managed second Ring-3 test process receives a kernel-created endpoint capability in a read-only test-code data slot. Its test routine exercises the actual `int 0x80` path:

1. Receive from an empty endpoint and require `WouldBlock`.
2. Send a Request with two known payload values while placing a forged PID in an unused argument register.
3. Attempt receive into a mapped but read-only user page and require `Fault`.
4. Receive into its writable user stack and verify sender PID, receiver PID, message type and both payload values.
5. Continue into the existing graphics test sequence.

The exit summary requires exactly one successful send, one successful receive, one empty-queue `WouldBlock`, and one rejected copy-out. The overall syscall count is adjusted for these four additional Ring-3 calls.

Expected marker:

```text
[IPC-SYSCALL] PASS: Ring-3 SendIpc/RecvIpc, kernel-stamped sender/receiver identity, empty-queue WouldBlock, and fault-safe copy-out verified.
```

## Error mapping

| Condition | Result |
|---|---:|
| Invalid/closed endpoint handle | `BadFileDescriptor` |
| Missing READ/WRITE authority | `Permission` |
| Invalid message type | `InvalidArgument` |
| Empty receive or full send queue | `WouldBlock` |
| Invalid/non-writable receive destination | `Fault` |
| No current process | `NoSuchProcess` |

## Explicit limits

- Blocking receive, wait queues, sender wakeups, timeout/cancellation semantics and lost-wakeup handling are not implemented in D31.
- Endpoint creation and delegation remain kernel APIs; this milestone does not add new public create/delegate syscall numbers. A kernel service or later ABI milestone must provision/delegate endpoint capabilities to user processes.
- The Ring-3 process scheduler remains BSP-only; D31 does not change AP process scheduling.
- The endpoint remains a bounded fixed-size FIFO (16 messages) with no dynamic allocation.

## D30 warning follow-up

The deprecated `AtomicU64::fetch_update` call in `kernel/src/ipc.rs` is replaced by the toolchain-recommended `try_update`, retaining the checked increment and exhaustion condition. No endpoint allocation policy changes.

## Fedora 45 verification

Use the existing workflow:

```bash
./scripts/mkiso.sh
./run-qemu.sh
```

After capturing the serial log, run:

```bash
./scripts/verify-d31.sh logs/qemu-YYYYMMDD-HHMMSS.log
```

QEMU is expected to remain running at `[SCHED] Entering permanent kernel idle context.` The verifier does not require QEMU to exit.

**Verification boundary:** this authoring environment has no Cargo, rustc, rustfmt or QEMU executable. Static source checks and package integrity do not establish a successful Rust compile or runtime test. Fedora 45 build, the D31 Ring-3 marker and the full regression verifier remain required.

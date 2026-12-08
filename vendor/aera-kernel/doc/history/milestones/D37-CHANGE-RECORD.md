# D37-A Change Record — Quiet Syscall Diagnostics

Date: 2026-11-27

## Change

Removed the unconditional `[SYSCALL] nr=... result=...` print from the common
syscall return path in `kernel/src/syscall.rs`.

## Reason

The D36-C1 QEMU serial log contained 1,722 `SYS_READ_INPUT_EVENTS` empty-result
records (`result=0`). Those records describe expected broker polling, not
failures, and obscured useful hardware, scheduler, IPC and graphics evidence.

## Preserved

- Explicit subsystem PASS/FAIL and error diagnostics.
- Existing IPC, scheduler, input and graphics aggregate counters.
- Syscall return values and dispatch behavior; no ABI or authorization change.
- D36-B hardware input implementation and D36-C1 event delivery path.

## Scope boundary

D37-A is diagnostic cleanup only. It does not implement IPC event fan-out,
client subscriptions, client backpressure, or capability revocation tests.
Those remain D37 work, not claimed complete here.


# D37-B1 — Full-Event Broker-to-Client IPC Vertical Slice

Date: 2026-11-27

## Implemented in source

- Extended the IPC wire message by one payload word (ABI v4) so a complete
  24-byte `InputEvent` is carried as sequence + two packed 64-bit payload words.
  Existing two-word IPC senders remain source-compatible through `ipc::send`.
- Added `PublishInputBatch` syscall 16. It accepts only a validated readable
  event-buffer range and publishes through the caller's holder-bound IPC
  endpoint WRITE capability; sender identity is stamped by the kernel.
- Added a Ring-3 input client with only a delegated endpoint READ capability.
  It blocks in `RecvIpcWait` and prints `AERA INPUT CLIENT EVENT` after each
  delivered message. It receives no InputDevice capability.
- The broker retains its READ-only InputDevice capability and now also holds
  its owner endpoint capability. It drains syscall 15 and submits the resulting
  complete batch through syscall 16.
- Endpoint queues remain bounded (16 messages). Queue-full events are counted
  and a single diagnostic is emitted on first saturation, not per dropped event.
- Existing process-exit endpoint closure and capability-tree revocation provide
  broker teardown cleanup; client exit revokes its delegated endpoint handle.
  The broker currently has no dynamic subscriber registry; after client exit it
  may continue publishing until the bounded endpoint fills. Automatic
  unsubscribe/last-reader shutdown remains part of the next D37 slice.

## Deliberate scope boundary

This is a one-broker / one-client vertical slice, not yet multi-client fan-out.
There is no client subscription API or dynamic subscription table yet. The
per-client queue requirement is currently represented by the existing bounded
endpoint queue for this single client. Multi-client endpoint registration,
independent per-client drop accounting, and explicit runtime unauthorized-client
negative tests remain open.

## Verification status

Source changes and static contract checks are prepared in this package. A Rust
release build and fresh QEMU execution are still required on Fedora 45. Do not
mark D37-B1 runtime accepted until the log shows both `AERA INPUT EVENT` and
`AERA INPUT CLIENT EVENT`, and the full regression suite passes.


## D37-B2 — multi-client input fan-out (2026-11-27)

- Added a fixed-capacity four-entry input subscriber registry.
- Each client owns a separate bounded IPC endpoint queue; registration validates the broker's master WRITE|GRANT capability and delegates only READ to the client.
- `PublishInputBatch` now fans each complete InputEvent out to all active subscribers. Queue-full/drop accounting is per subscriber, and saturation is isolated.
- Process teardown unregisters a terminating client and closes its queue; broker teardown closes every subscriber endpoint.
- The boot test harness creates two clients. An in-kernel test exercises unauthorized publish, duplicate registration, FIFO delivery, independent queue saturation, per-client counters, unsubscribe and remaining-client delivery.
- Last-subscriber broker shutdown/idle signaling is not yet wired into broker bytecode.
- Source implementation only; Cargo build and QEMU runtime acceptance pending.

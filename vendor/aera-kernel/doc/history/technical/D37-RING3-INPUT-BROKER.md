# D37 — Ring-3 Input Service

D36-B is the accepted hardware producer baseline. D36-C1 adds syscall 15 and a
capability-gated Ring-3 broker; the supplied 2026-11-27 QEMU log demonstrates
positive event delivery to that broker. D37 turns this single consumer into a
brokered service for independent Ring-3 clients.

## Required D37 work

1. Broker-owned IPC endpoint with WRITE held by the broker and attenuated READ
   capabilities held only by subscribed clients.
2. A stable event transport that preserves the complete `abi::InputEvent`
   payload. Existing IPC messages carry only two `u64` arguments (16 bytes),
   while `InputEvent` is 24 bytes; do not silently truncate fields. Evaluate a
   versioned IPC payload extension or a broker-owned shared event ring with
   read-only client mappings and IPC notifications.
3. Bounded per-client delivery, explicit queue-full/drop accounting and no
   allocation or IPC work in IRQ context.
4. Subscription teardown and endpoint/capability descendant revocation when
   clients exit.
5. Runtime proof that an authorized client receives broker-forwarded events
   and an unauthorized client cannot read hardware queues or impersonate the
   broker.

## Non-negotiable boundaries

- IRQ1/IRQ12 remain bounded producers; no IPC, allocation, formatting or
  broker scheduling in interrupt context.
- D23 GS ownership contract remains unchanged; no SWAPGS changes.
- Ring-3 and legacy kernel-thread schedulers remain BSP-only.
- The Husk remains behind Ring-3 capability proxies and must not access kernel
  syscalls or shared memory directly.
- Preserve D27, D35-R5, TheLevel, CopperList, graphics, IPC and D36-B tests.

## D37-A delivered slice

The common syscall return path is now silent for successful and empty calls.
This removes expected polling noise without changing syscall semantics. Full
IPC fan-out is not yet implemented or claimed.


## D37-B1 implementation note — 2026-11-27

A first complete-event delivery slice is now present in source. `InputEvent`
remains 24 bytes. IPC carries that record as three 64-bit words: sequence, the
first eight event bytes, and the remaining event bytes. The user ABI `IpcMessage`
is now 48 bytes and `ABI_VERSION` is 4. Legacy two-word IPC sends map the new
third word to zero.

The Ring-3 broker calls syscall 16 (`PublishInputBatch`) after syscall 15. The
kernel validates the broker's event-buffer range and uses the broker's
holder-bound endpoint WRITE capability to publish each event. A separately
created Ring-3 client has only a delegated READ endpoint capability and blocks
with `RecvIpcWait`. The existing 16-message endpoint queue supplies bounded
backpressure; overflow is counted. Existing process teardown closes broker-owned
endpoints and revokes capability descendants. Client process exit revokes its
READ handle, but the current one-client slice does not yet remove a dynamic
subscription from the broker; automatic unsubscribe/last-reader shutdown is
explicitly deferred.

This first slice has one client. It does not yet provide a multi-client
subscription registry, independent per-client queues, or complete negative
runtime tests. The Husk remains outside this path and must continue to use
Ring-3 capability proxies; it receives no direct syscall or shared-memory path.

# D37-C — Input subscription lifecycle acceptance

## Scope

D37-C hardens the D37-B2 fan-out registry against subscriber churn and stale
fan-out snapshots. It preserves ABI v4, the 24-byte `InputEvent`, syscall 15
(read) and syscall 16 (publish), per-client private bounded IPC queues, and the
Ring-3 broker/client boundary.

## Implemented source contracts

- Every registration receives a monotonic 64-bit generation identity.
- Fan-out snapshots carry that identity; delivery/drop accounting and stale
  endpoint cleanup update/remove only the exact generation captured.
- Client process teardown removes all of that PID's subscriptions, not merely
  the first match, and closes each private endpoint to revoke delegated READ.
- Broker teardown removes every subscription owned by that broker and closes
  all private endpoints. Its master endpoint is then closed by normal owner
  cleanup, invalidating all remaining descendants.
- A replacement broker can register a client again with a fresh endpoint and
  capability; old handles must remain invalid.
- With no subscribers, syscall 16's delivered count is zero. The broker can
  observe this idle condition; broker bytecode currently remains a polling
  process and does not yet self-terminate or block on a subscriber-change event.

## In-kernel D37-C regression

The boot-time IPC contract test extends D37-B2 with eight register/publish/
receive/unregister cycles on the same client PID, stale-handle rejection after
each cycle, stale-generation non-aliasing after fresh registration, active
subscriber invalidation on broker exit, and replacement-broker delivery.
The PASS marker is emitted only after all deterministic checks succeed.

## Acceptance gates

1. `python3 scripts/verify-d37c-input-lifecycle.py` passes all source checks.
2. Existing D37-B2, D37-B1 and D36-C1 source verifiers still pass.
3. `cargo clean && cargo build --release -p aera-kernel --target x86_64-unknown-none` succeeds on Fedora 45.
4. QEMU emits `[INPUT-IPC] PASS: D37-C ...` and retains both client markers.
5. No panic, triple fault, stale-capability acceptance, queue corruption, or
   regression in D27, TheLevel, CopperList, graphics, IPC endpoint, and input
   acceptance markers.
6. A runtime process-exit probe must terminate a client while input is being
   published, then verify the remaining client continues receiving events.
   A broker-exit/restart probe must verify all old client handles are rejected.

Static source checks are not a substitute for the Fedora build or QEMU gates.

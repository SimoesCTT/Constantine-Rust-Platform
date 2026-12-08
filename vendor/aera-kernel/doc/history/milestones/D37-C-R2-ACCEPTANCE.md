# D37-C-R2 acceptance

## Implemented in source

- Actual process teardown calls client-subscription cleanup and broker-subscription cleanup before owner endpoint closure and capability revocation.
- Teardown emits `[INPUT-LIFECYCLE] PID <pid> teardown: client_subscriptions_removed=<n>, broker_subscriptions_removed=<n>` when input lifecycle resources were present.
- Client and broker cleanup are explicitly tested for idempotence.
- D37-C generation-safe fan-out, stale-handle rejection, queue isolation/backpressure and replacement-broker tests remain in place.

## Verification levels

| Level | Result |
|---|---|
| Source/static checks | Run with the D37-C-R2 verifier |
| Rust compile | Not run in the authoring environment; run on Fedora 45 |
| QEMU process teardown | Pending user runtime evidence |
| Physical hardware | Not claimed by this revision |

## Required QEMU evidence

1. Existing `[INPUT-IPC] PASS: D37-C ...` and `[IPC-ENDPOINT] PASS`.
2. At least one `[INPUT-LIFECYCLE]` line with a non-zero client or broker cleanup count, tied to a real process-exit PID.
3. `[PROCESS] PID ... exited and was reaped` for that PID.
4. No `PANIC`, triple fault, invalid-lock, queue-corruption, or per-syscall trace spam.
5. Preserve D36-B input, D27, TheLevel, CopperList, graphics and D24/D25 regression markers.

A run that only prints the in-kernel `[INPUT-IPC] PASS` and ordinary live-client event markers does not pass the process-exit gate.

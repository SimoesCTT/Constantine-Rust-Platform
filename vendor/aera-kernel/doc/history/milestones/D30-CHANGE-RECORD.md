# AERA D30-A — IPC endpoint foundation change record

Date: 2026-11-26  
Base: D29-R1 source tree after the user's Fedora/QEMU run; D29 package SHA-256 `46b7e3e053a284d41d57d0fae0d84fb76bd58d436f176d30ec254c5178aa2d32`.

## Scope

D30-A implements kernel-owned IPC endpoint objects and bounded FIFO queues, backed by D29 object-bound capabilities. It does not implement Ring-3 syscall dispatch or blocking/wakeup.

## Changed paths

- `kernel/src/ipc.rs` — replaces dormant mailbox with endpoint registry, capability delegation, bounded FIFO send/receive, close/exit cleanup and boot self-test.
- `kernel/src/capability.rs` — adds `with_validated` for atomic capability validation plus higher-ranked endpoint operations, and a kernel-private object-identity lookup for endpoint lifecycle operations.
- `kernel/src/main.rs` — compiles `mod ipc` and runs the D30-A boot-time contract test.
- `kernel/src/process.rs` — closes process-owned IPC endpoints during address-space teardown before capability-tree revocation; propagates cleanup failure.
- `scripts/verify-d30.sh` — checks D30-A, D29, D24-D27, T11, Ring-3 regressions and permanent idle.
- `doc/D30-IPC-ENDPOINTS.md` — scope, limits, lock order, capacities, tests and verification procedure.
- `doc/D29-CAPABILITY-HANDLES.md`, `D29-CHANGE-RECORD.md`, `AERA-README.md` — update milestone state and continuation notes without removing history.
- `D30-CHANGE-RECORD.md`, `SHA256SUMS` — milestone record and regenerated package manifest.

## Invariants

- Endpoint authority is object-bound and checked on every send/receive.
- Capability rank 15 precedes endpoint registry rank 16; no endpoint operation calls back into the capability table while holding rank 16.
- Validation remains locked across queue mutation, so revocation cannot race between authorization and enqueue/dequeue.
- Sender identity is supplied from kernel process context, never accepted from message contents.
- Queue storage is fixed-size; no user pointer is retained; no overwrite on saturation.
- Endpoint owner close invalidates the full delegated capability tree.
- Process exit closes owned endpoints before owner capability revocation.
- Existing ABI version, syscall numbers, and `IpcMessage` layout are unchanged.
- D25/D26/D27 source, tests, verifiers, documentation and acceptance logs remain byte-for-byte unchanged.

## Explicit exclusions

No Ring-3 `SendIpc`/`RecvIpc` dispatch, user-pointer copy/validation, process blocking/wakeup, timeout handling, or AP process scheduling is included. Those remain separate acceptance gates.

## Validation boundary

Static source inspection, shell syntax checks, frozen-file byte comparisons, package integrity and SHA-256 manifest verification are performed in this environment. No Rust toolchain or QEMU executable is available here; no Cargo build or QEMU run is claimed. Fedora 45 release build, D30-A serial marker and `scripts/verify-d30.sh` remain mandatory.

# AERA D31 — Ring-3 IPC syscall integration

Date: 2026-11-26  
Base: D30-R1 source after the user's Fedora/QEMU D30-A run. D30-R1 package SHA-256: `4a00046a1483675c53ac6c838e42125bd091e1c6ba9dfd882f1352a621516dc4`.

## Scope delivered

- Connects existing ABI `SendIpc` (1) and `RecvIpc` (2) to D30-A endpoint operations.
- Adds Ring-3 user wrappers for both calls without changing ABI version 3, syscall numbers or `IpcMessage` layout.
- Derives sender PID and receiver PID from kernel process context.
- Validates the entire receive destination for user + writable permissions before dequeuing.
- Returns `WouldBlock` for empty receive and full queue; `Fault` for invalid/non-writable output memory.
- Adds an actual Ring-3 `int 0x80` probe for empty receive, send, forged unused sender argument, read-only destination rejection and successful copy-out.
- Adds IPC syscall counters and a PASS marker gated on exact expected totals.
- Replaces deprecated `AtomicU64::fetch_update` with `try_update` in the IPC object ID allocator, preserving checked increment and exhaustion behavior.

## Changed paths

- `abi/src/lib.rs` — Ring-3 `send_ipc` / `recv_ipc` wrappers and stable message-type assertions.
- `kernel/src/ipc.rs` — deprecated atomic API replacement only.
- `kernel/src/syscall.rs` — syscall dispatch, user-writable range validation, error mapping and counters.
- `kernel/src/usermode.rs` — endpoint provisioning for the dedicated test process and Ring-3 IPC probe bytes; graphics probe moved from offset `0x300` to `0x400` to make room.
- `kernel/src/process.rs` — IPC syscall acceptance totals and marker.
- `doc/D31-RING3-IPC-SYSCALLS.md`, `D31-CHANGE-RECORD.md`, `AERA-README.md` — milestone documentation.
- `scripts/verify-d31.sh`, `SHA256SUMS` — verifier and regenerated manifest.

## Invariants retained

- D25, D26 and D27 frozen source, tests, verifiers, documentation, logs and acceptance evidence remain unchanged from D30-R1.
- D29 object-bound capabilities and D30 endpoint rights/queue locking remain the authorization boundary.
- User pointers are never retained. Receive validates writable pages before dequeue and uses an unaligned fixed-size copy-out.
- User mode cannot select or forge the sender PID.
- No blocking/wakeup, ABI version change, syscall renumbering, AP scheduler change, or endpoint create/delegate syscall is introduced.
- Existing graphics, TheLevel, storage, SMP and scheduler paths are retained.

## Validation performed here

- Source-level inspection of D30 ABI, syscall dispatcher, endpoint code, process lifecycle, address-space mappings and Ring-3 test layout.
- The embedded Ring-3 IPC probe was assembled with GNU `as` and checked as a 232-byte x86-64 code fragment; it fits between `0x400300` and the relocated graphics test at `0x400400`.
- Shell syntax and source-level verifier checks; protected D25-D27 paths compared byte-for-byte against D30-R1.
- ZIP integrity and internal SHA-256 manifest checks after packaging.

No Rust toolchain or QEMU executable is available in this authoring environment. No Cargo build or QEMU runtime success is claimed. Fedora 45 release build and `verify-d31.sh` are mandatory before D31 acceptance.

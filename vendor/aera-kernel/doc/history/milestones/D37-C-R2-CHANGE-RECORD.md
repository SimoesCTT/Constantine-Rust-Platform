# D37-C-R2 — Process-exit lifecycle observability and idempotent cleanup

Date: 2026-11-27

## Scope

D37-C-R2 hardens the process-teardown boundary for Ring-3 input subscriptions. It does not change ABI v4, syscall numbers, the 24-byte `InputEvent`, the 48-byte `IpcMessage`, the D23 GS contract, scheduler topology, or the Husk isolation model.

## Changes

- `ProcessControlBlock::destroy_address_space` records the number of client subscriptions and broker-owned subscriptions removed for the exiting PID.
- When either count is non-zero, teardown emits one `[INPUT-LIFECYCLE]` line containing the PID and both cleanup counts. This is runtime evidence emitted from the actual process destruction path, not from the standalone IPC self-test.
- D37-C lifecycle self-test now verifies repeated client cleanup and repeated broker cleanup are idempotent (`1` removal on first call, `0` on second).
- Existing generation checks, per-client queue isolation, stale delegated-handle rejection, broker cleanup and replacement-broker delivery tests are retained.

## Acceptance boundary

Static verification proves source contracts only. The user must run the Fedora 45 bare-metal build and QEMU run. Runtime acceptance must show the new `[INPUT-LIFECYCLE]` line for real exiting client/broker PIDs, plus the existing input/IPC, D27, TheLevel, CopperList, graphics and SMP regression markers. The D37-C boot harness still creates long-lived Ring-3 clients; this revision makes teardown observable and idempotent but does not claim to autonomously force those clients to exit. A separate runtime process-exit trigger remains open.

## Compatibility

No C code or C library dependency introduced. No file permission changes. No checksum artifacts generated.

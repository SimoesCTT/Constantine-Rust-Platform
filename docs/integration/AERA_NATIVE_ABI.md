# AERA native ABI integration findings

## Source snapshot inspected

The ABI references in this document are from the supplied `AERA-Linux-L2-B-D37CR7-BUILD-FIX5/AERA-NMI-TESTFIX` source tree. They must be revalidated against the actual AERA build target before deployment.

## IPC syscall surface

| ABI item | Snapshot value / shape | Constantine support |
|---|---|---|
| `SendIpc` | syscall number 1; RDI endpoint, RSI type, RDX payload word 0, R10 payload word 1 | `constantine-aera-syscall::send_ipc` |
| `RecvIpc` | syscall number 2; RDI endpoint, RSI pointer to `abi::IpcMessage` | `recv_ipc` and checked `recv_bridge` |
| `RecvIpcWait` | syscall number 14; endpoint and receive-record pointer; wait/retry path | `recv_ipc_wait` and checked `recv_bridge_wait` |
| `IpcMessage` | `repr(C)` six 64-bit fields: sender PID, receiver PID, raw message type, three payload words (48 bytes, 8-byte alignment) | `RawIpcMessage` mirror with raw type safe conversion |
| IPC type values | Notify=1, Request=2, Response=3, DeviceIo=4 | checked `IpcTypeCode::from_raw` |

The direct SendIpc syscall forwards only two payload words. Its internal `ipc::send` path passes a third word as zero; receive ABI structure still contains that third word. Constantine's envelope accordingly uses a packed first word (magic16/version8/opcode8/correlation32), second word scalar data, and requires the third receive word to be zero.

## Capability and process-lifecycle gap

The inspected kernel IPC module has internal endpoint `create`, `delegate`, and `close` functions, but the public syscall dispatch shown in `kernel/src/syscall.rs` does not expose endpoint creation/delegation/close syscalls. The ABI enum contains `SpawnProcess=6`, but that number is not handled in the inspected syscall dispatch and therefore falls through to `NoSys`. No endpoint handles can be presumed available to an ordinary Constantine process without a separately defined bootstrap/provisioning path.

This is the principal blocker to calling Constantine a live native AERA service. The bridge adapter can send and receive once an authorized endpoint handle is provisioned; it cannot provision its own endpoint or launch its own service under the inspected public syscall surface.

## Typed setpoint transport

Constantine's version-1 setpoint schema is a fixed 44-byte little-endian record. To stay within the two-word SendIpc payload, the bridge emits seven ordered fragments. Each fragment has the same Request/SubmitSetpoint envelope and correlation ID; its second word packs the fragment index in the high byte and seven data bytes in the lower 56 bits. Reassembly validates count, order, correlation, padding, schema version, mode and finite numeric values.

The bridge now provides a bounded fixed-slot assembler keyed by kernel-stamped sender PID plus correlation ID, with interleaved groups, duplicate handling, and caller-driven expiration. The native receiver loop must still choose and enforce the timeout cadence, prevent correlation-ID reuse while a group is active, and account for endpoint queue backpressure; these are not kernel syscall implementations.

## Kernel-side integration required before native service qualification

- Define and version an authorized endpoint/bootstrap capability provisioning flow (or public create/delegate/close syscall API) without bypassing kernel capability checks.
- Define the process launch path for Constantine services; do not assume the currently unhandled `SpawnProcess` enum value is operational.
- Define service-to-service endpoint assignment, rights attenuation, restart and teardown behavior.
- Implement receiver fragment assembly with timeout, incomplete-group cleanup and queue-pressure policy.
- Run ABI tests and QEMU integration against the exact AERA kernel build; only then assess hardware-facing operation.

No AERA kernel or FerriFirm source has been modified by this Constantine package.

## Next milestone implementation: endpoint capability syscalls

The vendored AERA snapshot now adds native ABI numbers 17–19:

- `CreateIpcEndpoint`: returns a process-owned endpoint capability with READ|WRITE|GRANT.
- `DelegateIpcEndpoint`: grants selected, known rights to a currently live target PID. The syscall validates rights bit encoding and process liveness; the capability subsystem enforces GRANT and rights attenuation.
- `CloseIpcEndpoint`: creator-only endpoint close, revoking delegated descendant handles and waking blocked waiters according to the existing `ipc::close` implementation.

ABI wrappers were added for user-mode use. This extension is source-level implemented in the vendored kernel and ABI; it is not compiled or QEMU-tested in this environment. It is a Constantine project integration patch, not a claim that the original AERA upstream snapshot already exposed these calls.

# Constantine ↔ AERA user-space IPC bridge (design contract)

## Evidence from the supplied AERA source

The selected source files under `reference-aera/` were taken from the supplied AERA-Linux-L2-B-D37CR7-BUILD-FIX5/AERA-NMI-TESTFIX source tree. In the inspected IPC implementation:

- endpoints are kernel-owned and capability-protected;
- endpoint FIFO capacity is 16 messages, maximum endpoint table size is 16, and endpoint wait lists have a fixed capacity of 8;
- a received message contains kernel-stamped sender PID, message type and three `u64` arguments;
- raw message types are decoded as Notify=1, Request=2, Response=3, DeviceIo=4;
- capability delegation is intended to attenuate rights rather than amplify them.

These are details of that supplied snapshot; they are not assumed to be a permanent ABI promise.

## Bridge design and implemented codec boundary

The robotics services remain user-space; the kernel is not to run planner, estimator or controller algorithms. In the supplied AERA snapshot, the ABI defines `SendIpc=1`, `RecvIpc=2`, and blocking `RecvIpcWait=14`. `SendIpc` arguments map to RDI (endpoint), RSI (message type), RDX (payload word 0), and R10 (payload word 1). Thus the direct syscall sends two payload words; the kernel receive record has a third word that is zero for this path.

`constantine-aera-syscall` provides a pure-Rust no_std x86_64 `int 0x80` wrapper for those calls and a checked decoder for the ABI receive record. `constantine-aera-bridge` provides a compact header (magic16, version8, opcode8, correlation ID32) in payload word 0 and an opaque scalar in payload word 1. It preserves kernel-stamped sender PID for a service-side peer allowlist; kernel capability checks remain authoritative.

The 44-byte version-1 control-setpoint payload is explicitly little-endian and validated for mode/version/reserved bytes/finiteness. Because AERA SendIpc only transports two words, the bridge serializes it into seven ordered fragments, each carrying an 8-bit index and seven payload bytes in the second word. The fixed-slot reassembler keys groups by kernel-stamped sender PID plus correlation ID, checks fragment count, sequence and final-fragment padding, accepts interleaved requests and provides caller-driven expiration. A transport trait and typed sender bind this framing to the syscall adapter.

`constantine-aera-service` now provides the no_std service-side message dispatcher: peer PID allowlisting, Ping/GetHealth responses, sender+correlation keyed fragment assembly with an explicit expiry hook, and active setpoint routing through `SafeCommandRouter` before calling the backend. Emergency stop latches locally, requests an independent backend stop, and commands neutral. The remote protocol has no stop-latch clear operation; manual acknowledgement is exposed as a local service method.

This is an ABI-specific source-level integration component, but not yet a launched AERA process. The inspected syscall dispatcher exposes send/receive calls but does not expose IPC endpoint creation, capability delegation/close, or process spawning through the listed dispatch; `SpawnProcess` appears in the ABI enum but falls through to `NoSys` in this snapshot. Therefore endpoint handles and service process launch require a kernel-side/bootstrap capability provisioner, not a guessed userspace syscall. The host simulation does not invoke `int 0x80`; receiver-loop expiry cadence, QEMU runtime validation and hardware integration remain to be completed. Do not treat this ABI snapshot as compatible with a different AERA revision without rechecking it.

## Required before live/native bridge integration

1. Re-verify the active AERA ABI revision against the source snapshot used to implement the wrappers.
2. Define receiver-side fragment-group timeout, incomplete-group discard, endpoint backpressure and retry policy.
3. Integrate native process startup and assign narrowly attenuated endpoint capabilities to the bridge process.
4. Define service restart, endpoint teardown, backpressure and timeout behavior.
5. Keep E-stop and actuator watchdog independent of the software IPC bridge.
6. Add ABI-level tests and QEMU tests against AERA before considering this integration complete.

No kernel source or FerriFirm source is changed by the Constantine package.

The bridge validates message-type/opcode pairings: requests/responses for query/setpoint operations, Notify for E-stop/telemetry events, and DeviceIo for the device-command opcode. The host CLI's `aera-ipc-demo` exercises envelope and setpoint-fragment encode/reassembly only; it does not invoke the syscall adapter.

The bridge-local `ReceivedIpcMessage` mirror is not `repr(C)`. The syscall crate separately defines `RawIpcMessage` with the supplied ABI's C layout and decodes its raw message-type field safely. The 16-slot FIFO remains a mock of queue storage/backpressure only; it does not emulate capability tables, wait lists, wakeups or endpoint teardown. Generic rights attenuation remains an advisory helper and does not encode actual AERA CapRights bits or replace kernel GRANT enforcement.

# D33 — QRE bounded circuit execution engine

## Goal

Advance D32's single-operation quantum-state library into a deterministic,
fixed-capacity circuit execution core. Keep it `no_std`, allocation-free, and
outside Ring 0. Define the future service boundary without claiming that a
Ring-3 service or kernel integration exists yet.

## D33 QRE additions

- `Unitary2`: caller-supplied 2×2 complex matrices validated for finite entries,
  unit column norms, and orthogonal columns within a fixed tolerance.
- `StateVector::apply_unitary`: applies a validated single-qubit unitary to every
  target-bit amplitude pair. A preflight pass rejects non-finite outputs before
  modifying the state.
- `Circuit`: fixed-capacity ordered gate list, maximum 256 operations, with
  Hadamard, Pauli-X, CNOT, and validated single-qubit unitary instructions.
- Circuit construction validates qubit indices and CNOT control/target identity.
- Circuit execution rejects a state/circuit qubit-count mismatch before running
  the first instruction.
- `StateVector::measure`: samples a computational-basis result using the
  deterministic simulation PRNG and collapses/renormalizes the state.
- `Measurement` reports the sampled basis index and its pre-collapse probability.

## Resource bounds

- Maximum state size remains 10 qubits / 1,024 complex amplitudes / 16 KiB for
  the amplitude array.
- Each circuit stores at most 256 fixed-size instructions; no heap allocation.
- This is still an exponential state-vector simulator. The 10-qubit cap is a
  deliberate safety ceiling, not a performance claim.
- Deterministic sampling is for repeatable simulation/tests, not cryptographic
  randomness or a substitute for physical quantum measurement.

## Kernel and service boundary

D33 deliberately does **not** link `aera-qre` into the kernel. The kernel must
not run general QRE circuits from Ring 0, interrupt handlers, or scheduler
callbacks. A later user-mode QRE service should receive bounded jobs through
capability-checked IPC, own its working state, and enforce limits on qubit count,
operation count, memory, execution time, cancellation, and output size. The
kernel remains responsible for isolation, process scheduling, capability
validation, and safe message/buffer transfer.

TheLevel may later provide explicitly owned/pinned buffers for larger result
transfer, and CopperList may visualize circuit/state output. Neither is part of
D33. Ring 4 (The Husk) may host untrusted research clients only through Ring-3
capability proxies; it is a software containment domain, not a hardware CPU
privilege ring.

A sensible integration sequence is:

1. **D34 — IPC blocking/wakeup:** finish race-safe endpoint wait queues,
   sender-to-receiver wakeup, endpoint-close/process-exit cancellation, and
   lost-wakeup tests. This is kernel infrastructure useful to more than QRE.
2. **D35 — Ring-3 QRE service:** run the QRE engine as an ordinary isolated
   process. Submit bounded jobs through capability-protected IPC; return results
   through validated user buffers or explicitly owned TheLevel buffers.
3. **Later — visualization and hardware adapters:** CopperList presentation
   and any actual quantum-hardware provider remain separate optional layers.

This ordering avoids adding quantum-specific syscalls or putting numerical
simulation in Ring 0. D34/D35 are roadmap proposals, not implemented features.

## Scientific boundary

The circuit executor simulates ordinary finite-dimensional quantum-state
mathematics on a classical CPU. The two-boundary API continues to calculate
conditional probabilities under specified initial and final boundary
conditions. This does not show that future events physically alter the past,
does not permit controllable backward-in-time signalling, and does not execute
on quantum hardware.

## Tests added

- Valid phase unitary preserves state norm and changes complex phase.
- Non-unitary matrix rejected.
- Circuit execution matches the equivalent manually applied gate sequence.
- Circuit operation capacity and state/circuit dimension mismatch enforced.
- Measurement collapses to one basis state with unit norm and reports the
  pre-collapse probability.
- Born probabilities and projection probabilities are normalized even when
  callers provide a non-unit-normalized state vector.
- Hadamard overflow is detected in a preflight pass without partially mutating
  the state vector.
- Invalid target indices rejected during circuit construction.

## Acceptance gates

1. `cargo test -p aera-qre` passes all D32 and D33 tests.
2. `cargo check -p aera-qre --no-default-features` passes.
3. `bash ./scripts/verify-d33.sh` passes source-contract checks.
4. `./scripts/mkiso.sh` and `./run-qemu.sh` retain the D31+ platform regressions.
5. Run `bash ./scripts/verify-d33.sh <matching-serial-log>` against the actual
   D33 QEMU run. Permanent kernel idle is the expected terminal state.
6. Do not describe D33 QRE as a kernel service, quantum hardware backend, or
   experimentally demonstrated retrocausal computer.

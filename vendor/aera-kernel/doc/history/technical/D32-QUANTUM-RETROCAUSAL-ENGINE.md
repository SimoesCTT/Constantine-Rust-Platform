# D32 — AERA Quantum / Retrocausal Engine (QRE)

## Goal

Establish a small, deterministic, pure-Rust quantum simulation foundation that
can later run as a capability-isolated Ring-3 service. Keep numerical workloads
out of interrupt handlers and kernel scheduling paths.

## Implemented in D32

- Workspace crate `aera-qre`, `#![no_std]`, no dependencies and no allocator.
- Fixed state-vector capacity: 10 qubits / 1,024 amplitudes / 16 KiB amplitude
  storage. Requests above the bound fail explicitly.
- Complex amplitudes, basis states, normalization and basis probabilities.
- Hadamard, Pauli-X and CNOT gates.
- Computational-basis projection with probability and renormalization.
- Deterministic xorshift64* sampling for reproducible simulation only (not
  cryptographic randomness).
- Two-boundary conditional probability for a sequence of intermediate
  computational-basis projectors. Caller supplies the forward-evolved initial
  state and backward-evolved final boundary state.
- Unit tests for Bell-state correlations, normalization, post-selection,
  impossible post-selection rejection, capacity limits and deterministic RNG.

## Two-boundary model

For intermediate basis projector `P_m`, the unnormalized weight is

`|<f| U2 P_m U1 |i>|^2`.

The normalized conditional probability is the weight for `m` divided by the
sum of weights over all intermediate basis outcomes. The API computes the
factorized basis-projector form from `U1|i>` and `U2†|f>` amplitude vectors.
The final state is a boundary condition in the mathematical model; it is not a
signal sent into the past.

## Explicit limits

- This is classical numerical simulation of quantum-state mathematics, not
  quantum hardware execution.
- No claim of experimentally established physical retrocausality is made.
- Conditioning on a future measurement outcome is not a mechanism for
  controllable backward-in-time signalling.
- State-vector memory grows exponentially: `2^n` complex values. D32 caps `n`
  at 10 to keep the footprint bounded and predictable.
- Sampling uses a deterministic simulation PRNG and is not suitable for
  security, cryptography, or physical quantum randomness.
- D32 does not add a kernel syscall, Ring-3 service, scheduler hook, IPC message
  type, TheLevel allocator integration, or CopperList renderer.

## Build and tests (Fedora 45)

From the AERA root:

```bash
cargo test -p aera-qre
cargo check -p aera-qre --no-default-features
./scripts/verify-d32.sh
./scripts/mkiso.sh
./run-qemu.sh
```

The QRE tests are host-side library tests. The canonical ISO/QEMU flow remains
unchanged and the kernel boot is not expected to print a QRE PASS marker. The
D32 verifier accepts the serial log path as an optional argument to re-check
D31 and prior runtime regressions; it separately checks the QRE source contract.

## Acceptance gates

1. `cargo test -p aera-qre` passes all unit tests.
2. `cargo check -p aera-qre --no-default-features` passes.
3. `./scripts/verify-d32.sh` passes source checks and, when supplied, the D31
   serial regression checks.
4. `./scripts/mkiso.sh` completes without regressing the kernel.
5. `./run-qemu.sh` reaches permanent idle; D31 IPC and prior regression markers
   remain present; timer preemption failures remain zero.
6. Do not describe D32 as physical retrocausal computation or quantum-hardware
   support based on these tests.


## D32-R2 compiler correction

R1 called `f64::sqrt`, which is not available in this `no_std` build.
R2 uses an IEEE-754 bit-seeded Newton iteration with eight fixed iterations.
The QRE code only invokes it after rejecting non-finite and <= 1e-12 norm
or projection values. A unit test covers the normalization range and
representative values. This remains dependency-free and allocation-free.

The QEMU boot regression is not a QRE execution test: QRE is a standalone
workspace crate and is not linked into Ring 0 or the boot image. Run the
crate's host tests and `no-default-features` check separately.

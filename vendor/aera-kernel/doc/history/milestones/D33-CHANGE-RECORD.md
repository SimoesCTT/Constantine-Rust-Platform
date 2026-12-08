# D33-R1 change record — QRE bounded circuit engine

**Baseline:** AERA-D32-R2

## Scope

Advance the standalone QRE numerical library while preserving the AERA kernel
boot path. D33 is a QRE library/circuit-engine milestone and service-boundary
design milestone. It does not implement Ring-3 service execution or add QRE to
Ring 0.

## Changes

- Added validated caller-supplied 2×2 complex unitary matrices.
- Added single-qubit unitary application with finite-result preflight.
- Added a fixed-capacity circuit executor with a 256-instruction ceiling.
- Added circuit operations for Hadamard, Pauli-X, CNOT, and validated unitary
  gates; construction validates qubit indices and dimension constraints.
- Added computational-basis measurement with deterministic simulation sampling
  and state collapse.
- Corrected Born probability/projection reporting for scaled, non-normalized
  input vectors; zero/non-finite total norms are rejected.
- Added Hadamard overflow preflight to prevent partial state mutation on a
  non-finite result.
- Added tests for unitary validation, phase preservation, circuit equivalence,
  capacity/dimension bounds, measurement collapse, and invalid targets.
- Added `doc/D33-QRE-CIRCUIT-ENGINE.md`, `scripts/verify-d33.sh`, and this record.
- Updated the full AERA README by appending D32-R2 evidence status and D33 scope.

## Preserved boundaries

- D25-D27 accepted/frozen source, tests, verifiers, documentation, logs, and
  evidence are carried forward unchanged.
- D28-D32 implementation is carried forward except for the new QRE additions
  and appended milestone documentation.
- D31 IPC implementation and ABI are unchanged.
- `kernel/Cargo.toml`, `kernel/src/main.rs`, syscall dispatch, scheduler,
  interrupts, TheLevel, and CopperList are not changed by D33.
- QRE remains a standalone workspace crate, not a kernel dependency.
- No Git operations performed. No file permissions restricted.

## Verification performed in authoring environment

- Source-level inspection and static contract checks only.
- Python numerical cross-checks for the phase-gate and Bell/circuit examples.
- ZIP integrity and source-manifest checks.

The authoring environment does not provide Cargo/rustc/QEMU/xorriso. Therefore
no Rust compilation, Cargo tests, ISO build, or QEMU execution is claimed here.
Fedora 45 acceptance remains mandatory.

## Acceptance commands

```bash
cargo test -p aera-qre
cargo check -p aera-qre --no-default-features
bash ./scripts/verify-d33.sh
./scripts/mkiso.sh
./run-qemu.sh
# Then, using the exact serial log produced by this D33 run:
bash ./scripts/verify-d33.sh logs/qemu-<matching-run-timestamp>.log
```

## Architectural decision

Do not run QRE calculations in Ring 0. A future D34 stage should complete race-safe IPC blocking/wakeup; a D35 stage
can then introduce a capability-protected Ring-3 QRE service using IPC and
bounded request/result buffers. Kernel responsibilities should remain scheduling, isolation,
capability enforcement, cancellation/lifecycle and memory ownership. TheLevel
and CopperList integrations are future work.

## Scientific scope

D33 remains classical simulation of quantum-state mathematics and two-boundary
conditional probabilities. It does not prove physical retrocausality,
backward signalling, or quantum-hardware execution.

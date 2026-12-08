# D32-R1 change record — Quantum / Retrocausal Engine foundation

**Baseline:** AERA-D31-R1

**Scope:** Add an isolated pure-Rust quantum-state simulation library and its
verification/documentation. Do not alter the D31 IPC implementation or the
accepted D25-D27 implementation, tests, verifiers, evidence, or acceptance
markers.

## Changes

- Added `quantum/` workspace crate `aera-qre` (`no_std`, no dependencies,
  allocation-free).
- Added fixed-capacity state vectors (maximum 10 qubits / 1,024 complex
  amplitudes), complex arithmetic, normalization and probability APIs.
- Added Hadamard, Pauli-X, CNOT, computational-basis projection and deterministic
  seeded sampling.
- Added a two-boundary conditional-probability solver over intermediate
  computational-basis projectors.
- Added six Rust unit tests covering Bell-state correlations, normalization,
  post-selection, impossible post-selection, bounds and reproducible sampling.
- Added `doc/D32-QUANTUM-RETROCAUSAL-ENGINE.md`, updated the full
  `AERA-README.md`, and added `scripts/verify-d32.sh`.
- Added `aera-qre` to the Cargo workspace and lockfile. It is deliberately not
  a kernel dependency and is not imported into `kernel/src/main.rs`.

## Preserved boundaries

- D25-D27 frozen implementation/test/verifier/evidence files are unchanged.
- D31 Ring-3 IPC implementation and its verifier/evidence are unchanged.
- No Git operations were performed.
- No file permissions were restricted.
- No kernel syscall, IPC ABI, scheduler, interrupt, TheLevel, or CopperList
  implementation was changed.

## Verification performed while authoring

- `bash -n scripts/verify-d32.sh` — passed.
- `./scripts/verify-d32.sh` — passed source-contract checks.
- Independent numerical reference check for Bell-state amplitudes,
  normalization and the documented two-boundary example — passed.
- `sha256sum -c SHA256SUMS` — passed for all 150 manifested source files.
- ZIP integrity check (`unzip -t`) — passed.

## Not performed / acceptance still required

The authoring environment has no `cargo`, `rustc`, or `rustfmt`. Therefore the
Rust unit tests and compiler checks have **not** been run here. The Fedora 45
checks remain mandatory:

```bash
cargo test -p aera-qre
cargo check -p aera-qre --no-default-features
./scripts/verify-d32.sh
./scripts/mkiso.sh
./run-qemu.sh
```

Then run both `./scripts/verify-d31.sh <serial-log>` and
`./scripts/verify-d32.sh <serial-log>` against the captured QEMU serial log.
D32 is source-implemented, not runtime-accepted, until these gates pass.

## Scientific scope

The two-boundary solver implements conditional probabilities under initial and
final boundary conditions. It does not demonstrate physical retrocausality,
controllable backward signalling, or quantum-hardware execution.

\n## D32-R2 corrective update — no_std square root\n\n
The user's Fedora 45 run exposed a real compile failure in R1: `f64::sqrt`
is unavailable in this `no_std` context. R2 replaces that call with a
dependency-free IEEE-754 bit-seeded Newton iteration and adds a dedicated
numerical test covering the supported normalization/projection range.
The QRE remains allocation-free and `no_std`; no kernel, ABI, IPC, scheduler,
or frozen D25-D27 implementation was changed.

R1's source-contract verifier passing did not establish Rust compilation.
R2 must still pass the user's `cargo test -p aera-qre` and
`cargo check -p aera-qre --no-default-features` on Fedora before QRE host
verification can be marked accepted.

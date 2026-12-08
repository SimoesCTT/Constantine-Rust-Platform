# Validation plan and status

## Constantine 0.5.0 validation scope

The current source inventory contains **186 authored Rust test cases across 20 workspace crates**. The inventory is generated from `#[test]` attributes and is not itself proof of execution.

The 0.5.0 spatial test coverage includes:

- Fixed-capacity point-cloud admission and non-finite point rejection.
- Range/intensity filtering and deterministic voxel-centroid aggregation.
- Sorted-index nearest-neighbour and radius queries.
- Quaternion point transformation.
- 3D ray integration, free/occupied cell semantics and unknown-space rejection.
- Dynamic-obstacle association, bounded velocity estimates and stale-track expiry.
- Translation-only scan matching with residual gating (legacy).
- 6-DoF point-to-point ICP synthetic rigid-transform recovery and invalid-input gates (2 newly authored tests).
- IMU translational prediction and scan-position correction bounds.
- 3D A* obstacle bypass, unknown-space rejection, obstacle inflation and path validation.

The existing suite continues to cover safety routing, E-stop latch semantics, sensor heartbeat freshness, telemetry serialization/replay, simulation, swarm behavior, trajectory constraints, AERA bridge/bootstrap/service fault injection, and gyro-bias calibration.

## Run all workspace checks

On the openSUSE Rust development host, from the extracted project root:

```bash
CARGO_TARGET_DIR=/tmp/constantine-050-target ./scripts/verify.sh
```

The fail-fast sequence checks the source manifest, generated test inventory, legacy package inventory, numerical smoke scenarios, static structure, package integrity, formatting, full workspace tests, targeted fault injection, release build, nested AERA verification, deterministic CLI scenarios, CSV export/replay, paced replay and 25-cycle telemetry replay stress.

## Evidence status

- Constantine 0.4.0 is the user-confirmed starting baseline.
- Constantine 0.5.0 source, tests, runtime spatial demo, manifests and package metadata are prepared in this archive.
- **0.5.0 Cargo compilation, test execution and full verification are pending execution on the user's openSUSE Distrobox.**
- Hardware-in-the-loop, physical LiDAR/IMU/wheel encoders, physical actuator output, real-time scheduling guarantees, field performance and safety certification are not established by simulation.
- The scan matcher is translation-only and assumes ordered point correspondences; it is not rotational ICP or globally consistent SLAM.
- The inertial translation predictor requires acceleration already rotated into the world frame by an external attitude estimator.
- Sensor adapter traits are contracts; no concrete board/device drivers are supplied.

## Release qualification boundary

A passing `scripts/verify.sh` qualifies the software source and deterministic simulation checks included in this repository. It does not qualify a particular robot, sensor, actuator, vehicle dynamics model, runtime deadline, or deployment environment.


## 0.9.0 integrated autonomy validation

The `constantine-autonomy` crate adds tests for invalid configuration, startup
interlock acknowledgement, IMU timestamp and finite-value validation, LiDAR
filter/map integration, nonmonotonic frame rejection, quaternion validation,
dynamic-obstacle tracking, sensor heartbeat freshness, occupancy path
validation, and E-stop persistence. These tests are authored but are not
reported as executed until `cargo test --workspace` completes successfully on
the target toolchain.

The full `scripts/verify.sh` remains the release gate. Structural and archive
checks are not substitutes for Cargo compilation, test execution, deterministic
runtime checks, or hardware-in-the-loop qualification.

## 6-DoF ICP development increment validation status

The spatial crate now includes tests for small rigid-transform recovery
(translation plus rotation), residual and convergence reporting, and rejection
of invalid configuration / insufficient correspondences. The implementation
uses fixed-capacity nearest-neighbour pairing and Horn quaternion fitting.

**Not executed in this environment:** Cargo compile/tests. Run:

```bash
cargo test -p constantine-spatial
CARGO_TARGET_DIR=/tmp/constantine-050-target ./scripts/verify.sh
```

Passing these host-side checks would validate the software test suite only;
real sensor streams, hardware timing, HIL and field qualification remain
separate requirements.


## 0.9.0 sensor heartbeat registry and replay CLI development increment

- `SensorHeartbeatSet` provides fixed-capacity monitor storage for IMU, LiDAR,
  GNSS and wheel odometry, with per-sensor monotonic timestamp admission and
  a single-clock health snapshot.
- Authored checks cover independent streams, regression rejection and invalid
  timeout fail-closed behavior.
- CSV replay now defaults to a summary instead of printing every telemetry row;
  `replay-csv <path> --verbose` enables detailed per-frame output.
- **Not yet host-verified:** run `cargo fmt --all -- --check`,
  `cargo test --workspace`, and `cargo build --workspace --release` on the
  openSUSE development host. The changes do not add real hardware drivers.


## 0.9.1 development — Seeded ICP pose prior

The spatial registration API now accepts an initial source-to-reference pose
prior through `match_scan_icp_seeded`; the legacy `match_scan_icp` retains an
identity prior. Regression tests exercise refinement from a known valid prior
and fail-closed rejection of an invalid zero quaternion. Host verification
should include the spatial crate tests and full workspace checks. Real
sequential sensor data, noise/overlap characterization, HIL and field
qualification remain outstanding.

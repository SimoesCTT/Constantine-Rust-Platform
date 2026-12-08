# Constantine Rust Robotics Platform 0.9.3-development


## 0.9.0 integrated autonomy release

The 0.9.0 workspace consolidates the 0.5–0.9 roadmap into one integrated,
bounded Rust software stack. The new `constantine-autonomy` crate coordinates
LiDAR frame preprocessing and occupancy integration, caller-supplied IMU/world
acceleration localization, dynamic-obstacle updates, 3D path planning, sensor
heartbeat health, and the existing fail-closed command router.

The 0.5 spatial primitives remain in `constantine-spatial`. The 0.9 supervisor
composes them rather than duplicating them. Sensor adapters remain contracts:
no board-specific LiDAR/IMU/GNSS/wheel drivers or actuator implementation are
included. The existing translational LiDAR-inertial estimator remains distinct from the new
6-DoF point-to-point ICP scan-registration primitive described below. Hardware-in-the-loop
and field qualification remain outstanding.


## Release 0.5.0 — Integrated 3D robotics stack foundation

This release builds a bounded, Rust-native spatial pipeline on the verified 0.4.0 baseline:

- Fixed-capacity LiDAR point-cloud frames with timestamped sensor-frame points.
- Range/intensity filtering, deterministic voxel-centroid downsampling and a bounded x-sorted spatial query index.
- Quaternion pose transforms and a fixed-capacity 3D occupancy volume with ray-based free/occupied updates.
- Dynamic-obstacle nearest-neighbour tracking with bounded velocity estimates, stale-track expiry and predicted swept-volume integration into the local occupancy map.
- Translation-only centroid registration (legacy) and an IMU-predicted, LiDAR-corrected translational odometry foundation.
- Additive fixed-capacity 6-DoF point-to-point ICP using nearest-neighbour correspondence search and Horn quaternion rigid-transform fitting.
- Six-connected 3D A* with unknown-space rejection, configurable obstacle inflation and path collision validation.
- LiDAR point and wheel-odometry adapter traits, retaining the existing fail-closed actuator command router.
- A deterministic `spatial-demo` runtime scenario, included in repeatability verification.

All spatial buffers are statically bounded by caller-selected capacities. The new spatial library is `no_std` and uses the existing `libm` dependency for portable math.

## Qualification boundary

This is an integrated software foundation, not a completed production SLAM or autonomous vehicle product. The legacy centroid matcher estimates translation only and assumes ordered point correspondences. The added ICP estimates a rigid 6-DoF transform with nearest-neighbour pairs and point-to-point residuals; it is a local optimizer, not point-to-plane ICP, tightly coupled LiDAR-inertial SLAM, or loop closure. The inertial predictor requires acceleration already rotated into the world frame. Sensor traits are interfaces, not physical device drivers. The occupancy volume and obstacle tracker are bounded local representations, not a persistent global semantic map. Simulation verification does not establish hardware timing, sensor calibration, actuator safety certification, or field performance.

Run `CARGO_TARGET_DIR=/tmp/constantine-050-target ./scripts/verify.sh` on the openSUSE Rust development environment. The release is not marked runtime-verified until the complete Cargo tests, release build, nested AERA checks, deterministic scenario suite and telemetry stress suite pass there.


## 6-DoF point-to-point ICP addition (development increment)

`constantine-spatial::match_scan_icp` is a bounded, allocation-free iterative
closest-point registration API. It maps a source cloud into a reference cloud's
frame, estimates rotation and translation with Horn's quaternion method, gates
nearest-neighbour pairs by distance, enforces a minimum correspondence count,
and reports RMS residual, iteration count and convergence status. The API is
deterministic with fixed-capacity pair buffers. ICP remains a local optimizer
requiring initial overlap and non-degenerate geometry.

Two regression tests were authored for a synthetic small rigid transform and
invalid/insufficient input. **Cargo execution has not been verified in this
environment; run the spatial crate tests and full workspace verification on the
openSUSE development host before treating this increment as build-verified.**


## Seeded 6-DoF ICP pose prior (development increment)

`constantine-spatial::match_scan_icp_seeded` accepts a caller-provided
source-to-reference initial pose, such as a prior from odometry, before
bounded point-to-point ICP refinement. The existing `match_scan_icp` API
continues to start from identity. The seed is checked for finite translation
and a normalized quaternion. This is a registration initialization aid, not
tightly coupled LiDAR-inertial SLAM or hardware qualification.

## Sensor heartbeat registry and telemetry replay (development increment)

The health crate exposes a fixed-size `SensorHeartbeatSet` for IMU, LiDAR,
GNSS and wheel odometry. It rejects non-monotonic timestamps independently per
sensor and computes freshness using a shared monotonic clock value. The runtime
CSV replay command validates chronological telemetry and prints summary counts
by default. Use `replay-csv <path> --verbose` for frame-by-frame diagnostics.
This increment is source-prepared and still requires Cargo verification on the
openSUSE host; it does not connect physical sensors or actuators.
\n\n## Reciprocal ICP increment (0.9.2 development)\n\nThe spatial matcher now exposes opt-in reciprocal nearest-neighbor APIs, both identity-initialized and seeded by a caller-provided pose prior. A candidate correspondence is retained only when the reference-side nearest transformed source is the same source point, limiting many-to-one matches. Existing `match_scan_icp` and `match_scan_icp_seeded` behavior and signatures remain unchanged. This is still bounded point-to-point local registration; runtime verification is pending on the user's host.\n
## Reciprocal ICP regression increment (0.9.3 development)

Added an adversarial test that injects a duplicated source sample against a six-point reference and verifies reciprocal matching discards the many-to-one pair while the original nearest-neighbor path is preserved. This is regression coverage, not a claim of robust ICP under arbitrary outliers. Host validation remains pending.


## ICP outlier-gating regression (0.9.4 development)

A synthetic regression adds a far-away unmatched point to each scan and verifies that the existing maximum-correspondence-distance gate keeps these samples out of both standard and reciprocal ICP fits. The test checks the retained inlier count, convergence and residual. This is a regression test of the existing gate, not a new robust trimming algorithm; noise-rich real scans still require validation.

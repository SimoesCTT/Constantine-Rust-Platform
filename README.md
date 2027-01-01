# Constantine — a pure-Rust robotics platform


<!-- payhip-funnel -->
> **▶ Get Linux Constantine ready to use:** [Buy on Payhip — instant download](https://payhip.com/b/A96nj?utm_source=github&utm_medium=readme&utm_campaign=Constantine-Rust-Platform) · Support: amexsimoes@gmail.com
> Prefer building from source? This repo has you covered — see the install/build docs below.
<!-- /payhip-funnel -->

![Constantine banner](assets/banner.svg)

[![CI](https://github.com/SimoesCTT/Constantine-Rust-Platform/actions/workflows/ci.yml/badge.svg)](https://github.com/SimoesCTT/Constantine-Rust-Platform/actions/workflows/ci.yml)
![Rust](https://img.shields.io/badge/Rust-no__std%20core-orange)
![Version](https://img.shields.io/badge/version-0.9.4--development-blue)
![Licence](https://img.shields.io/badge/licence-source--available-lightgrey)

**Bounded, fail-closed robotics in pure Rust.** Constantine is a 20-crate,
mostly `no_std` workspace: fixed-capacity LiDAR frames, voxel downsampling, a
3D occupancy volume, dynamic-obstacle tracking, 6-DoF point-to-point ICP
(including seeded and reciprocal variants), six-connected 3D A* path
planning, a sensor heartbeat registry, CSV telemetry replay, and a
fail-closed command router — plus bridge crates toward
[AERA OS](https://github.com/SimoesCTT/aera).

## Status — read this first

Constantine is an **integrated software foundation, not production SLAM or
autonomy**. There are no board-specific LiDAR/IMU/GNSS/wheel drivers, no
actuator implementation, and no hardware-in-the-loop or field qualification.
ICP here is a bounded local point-to-point optimizer. Loop-closure
*detection* against a bounded keyframe store (pose-gated and
place-descriptor candidate retrieval), and bounded pose-graph
optimization over keyframe poses are implemented (see below), but there
is no map merging or tightly-coupled
LiDAR-inertial odometry. Sensor adapters are contracts, not drivers.

Verified 2027-01-01: `cargo test --workspace` — **207 tests passed, 0
failed**; `cargo build --workspace --release` clean; source-manifest, static,
package, test-inventory, and legacy-inventory checks pass.

## Quick start

```sh
cargo test --workspace
cargo build --workspace --release
./scripts/verify.sh   # full verification sequence
```

## Licence

Source-available under the [Constantine Source-Available Licence
1.0](LICENSE): individuals may use, modify, and redistribute it, including on
Linux. Linux distributions (including Fedora and Copr) may not package or
redistribute Constantine or derivatives without prior written permission.
See [LICENSING.md](LICENSING.md) for why. Legacy/reference/vendored material
keeps its own terms.

## More from SimoesCTT

- [UniC](https://github.com/SimoesCTT/UniC) — pure-Rust compiler, seven back ends
- [ferrilint](https://github.com/SimoesCTT/ferrilint) — RPM/spec/CPIO/ELF security auditor
- [AERA OS](https://github.com/SimoesCTT/aera) — bare-metal Rust operating system
- [ferrifirm](https://github.com/SimoesCTT/ferrifirm) — bare-metal x86-64 Rust firmware

---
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

Run `./scripts/verify.sh` for the full verification sequence (manifest, inventories, tests, release build, deterministic scenarios, telemetry replay/stress). Host workspace tests and release build verified 2026-12-14 (189 tests passed); hardware-in-the-loop and field qualification remain outstanding.


## 6-DoF point-to-point ICP addition (development increment)

`constantine-spatial::match_scan_icp` is a bounded, allocation-free iterative
closest-point registration API. It maps a source cloud into a reference cloud's
frame, estimates rotation and translation with Horn's quaternion method, gates
nearest-neighbour pairs by distance, enforces a minimum correspondence count,
and reports RMS residual, iteration count and convergence status. The API is
deterministic with fixed-capacity pair buffers. ICP remains a local optimizer
requiring initial overlap and non-degenerate geometry.

Two regression tests were authored for a synthetic small rigid transform and
invalid/insufficient input. Verified 2026-12-14 as part of the full workspace run (189 tests passed).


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
Verified 2026-12-14 in the full workspace run; it does not connect physical sensors or actuators.


## Reciprocal ICP increment (0.9.2 development)

The spatial matcher now exposes opt-in reciprocal nearest-neighbor APIs, both identity-initialized and seeded by a caller-provided pose prior. A candidate correspondence is retained only when the reference-side nearest transformed source is the same source point, limiting many-to-one matches. Existing `match_scan_icp` and `match_scan_icp_seeded` behavior and signatures remain unchanged. This is still bounded point-to-point local registration; verified 2026-12-14 in the full workspace run.

## Reciprocal ICP regression increment (0.9.3 development)

Added an adversarial test that injects a duplicated source sample against a six-point reference and verifies reciprocal matching discards the many-to-one pair while the original nearest-neighbor path is preserved. This is regression coverage, not a claim of robust ICP under arbitrary outliers. Verified 2026-12-14 in the full workspace run.


## ICP outlier-gating regression (0.9.4 development)

A synthetic regression adds a far-away unmatched point to each scan and verifies that the existing maximum-correspondence-distance gate keeps these samples out of both standard and reciprocal ICP fits. The test checks the retained inlier count, convergence and residual. This is a regression test of the existing gate, not a new robust trimming algorithm; noise-rich real scans still require validation.

## Loop-closure detection (0.9.4 development)

`constantine-spatial::KeyframeStore` is a fixed-capacity, fail-closed store
of keyframe scans with their estimated poses (monotonic ids and timestamps;
a full store errors instead of silently evicting). `detect_loop_closure`
checks a current scan against stored keyframes behind three gates —
temporal exclusion (minimum keyframe-index gap, so recent scans never
self-close), estimated-pose distance, and verification by reciprocal seeded
ICP seeded from the relative estimated pose. A closure is reported only
when registration converges, explains at least the configured fraction of
the current scan, and its correction stays within the pose-uncertainty
bound; among verified candidates the lowest RMS residual wins. The result
carries the measured current-to-keyframe relative pose for the pose-graph
layer below. This is detection plus a relative-pose measurement: no map
merging or global SLAM is claimed, and this pose-gated path never
verifies candidates outside its distance gate (the place-recognition
path below covers drifted revisits). Verified
2026-12-17 in the full workspace run (194 tests passed), including revisit
detection with correction recovery, temporal exclusion, dissimilar-scan
rejection, pose-distance gating, and bounded store validation.

## Pose-graph optimization (0.9.4 development)

`constantine-spatial::PoseGraph` is a fixed-capacity, allocation-free pose
graph over keyframe poses. Edges carry measured relative poses with a
normalized confidence weight — odometry between consecutive keyframes, and
verified loop closures via `add_loop_closure_edge`, which inverts the
closure's current-to-keyframe measurement into an edge. `optimize` relaxes
the graph Jacobi-style: each sweep moves every node a step fraction toward
the confidence-weighted average of the poses its incident edges imply, so
contradictory measurements settle at a compromise with reported residual
cost instead of the last edge winning. Node 0 is the anchor and never
moves; a node with no edge path to the anchor fails closed rather than
keeping its drifted pose. A Huber robust kernel
(`PoseGraphConfig::robust_threshold`, default 1.0 on the combined
translation/rotation residual norm, `0.0` disables it) down-weights any
edge whose residual exceeds the threshold, so a false loop closure pulls
with bounded force instead of dragging the graph to a least-squares
compromise; down-weighted edges are counted in the result for inspection.
It bounds distortion, it does not eliminate it — closures should still be
gated before they are added, as `detect_loop_closure` does. This
distributes drift across keyframes; it is not map merging or global SLAM.
Verified 2027-01-01 in the full workspace run (207 tests passed),
including square-loop drift distribution with a fixed anchor,
orientation-drift correction, loop-closure edge inversion,
unanchored/invalid-input rejection, compromise settling on inconsistent
edges, a false closure bounded where plain least squares is dragged most
of the way to it, and a genuine far-drifted loop still closing fully.

## Place-recognition loop closure (0.9.4 development)

Each stored keyframe now also carries a `PlaceDescriptor`: a normalized
12-sector azimuth by 4-ring radial occupancy histogram of its scan.
`detect_loop_closure_by_place` retrieves candidates by descriptor
similarity — rotationally invariant over whole-sector shifts, so a
revisit facing a different heading still matches, and the winning shift
seeds the verifying reciprocal ICP with a coarse yaw. There is no
estimated-pose-distance gate on this path, so a revisit whose pose
estimate has drifted far beyond the pose-gated path's bound can still
close; the physical revisit must be within the configured correction
bound of the keyframe sensor origin. The descriptor is deliberately
coarse — height-blind and density-sensitive, and different places with
similar radial layouts can collide — so it only proposes candidates and
ICP verification still decides. This is candidate retrieval plus the
same relative-pose measurement: no map merging or global SLAM. Verified
2026-12-27 in the full workspace run (204 tests passed), including
descriptor rotation invariance, a 100 m-drifted rotated revisit closing
where the pose-gated path cannot, dissimilar-scan rejection, temporal
exclusion, and config/input validation.

## Install

### Build from source

```sh
git clone https://github.com/SimoesCTT/Constantine-Rust-Platform.git
cd Constantine-Rust-Platform
cargo build --workspace --release --locked
cargo test --workspace --locked
```

### Packages

Author-published Linux packages (dnf/zypper repository) are being set up at
<https://github.com/SimoesCTT/packages>. These are published by the author
directly; Linux distributions (including Fedora/Copr and openSUSE) may not
package or redistribute this software without prior written permission, per
the licence in `LICENSE` (see `LICENSING.md` where present). Individual use
is permitted under that licence.

# Constantine roadmap and release boundaries

## Delivered in source: Constantine 0.9.0 — integrated 0.5–0.9 sweep

The 0.5–0.9 roadmap is consolidated into one release. The implementation is
split between reusable spatial primitives and a new integrated autonomy
coordinator.

### 0.5 — 3D perception foundation (`constantine-spatial`)
- [x] Fixed-capacity timestamped LiDAR point clouds.
- [x] Range/intensity filtering and deterministic voxel-centroid downsampling.
- [x] Bounded nearest-neighbour and radius spatial queries.
- [x] Quaternion point transform and bounded 3D occupancy volume.
- [x] Ray-based free/occupied updates and unknown-space rejection.
- [x] Bounded dynamic-obstacle tracking and conservative predicted occupancy.

### 0.6 — localization foundation
- [x] Monotonic timestamp-checked inertial translational prediction.
- [x] Bounded translation-only scan registration and gated position correction.
- [x] Explicit API contract: acceleration must be world-frame and gravity compensated.
- [ ] Full 6-DoF tightly coupled LiDAR-inertial odometry and loop closure.

### 0.7 — world model and dynamic obstacles
- [x] Local bounded occupancy volume.
- [x] Timestamped nearest-neighbour obstacle association, velocity estimate and stale expiry.
- [x] Conservative short-horizon swept occupancy insertion.
- [ ] Probabilistic tracking, semantic classes and persistent global map.

### 0.8 — collision-aware 3D planning
- [x] Deterministic six-connected 3D A*.
- [x] Unknown/occupied voxel rejection and configurable obstacle inflation.
- [x] Post-plan path collision validation.
- [ ] Any-angle/spline optimization and dynamic kinodynamic planning.

### 0.9 — integrated autonomy supervisor
- [x] New `constantine-autonomy` crate composes perception, mapping, localization, obstacle updates and 3D planning.
- [x] Four sensor heartbeat monitors and health snapshot integration.
- [x] Existing fail-closed command router and manual startup-stop acknowledgement; sensor-health admission gates.
- [x] Fixed-capacity storage; no new external dependencies.
- [x] Fifteen integration tests covering configuration, timestamps, sensor flow, obstacles, planning and stop behavior.
- [ ] Hardware-specific drivers, HIL testing, timing characterization and field qualification.

## Release qualification status

The source package has structural, manifest, inventory and package checks available.
The full Cargo test/build and runtime verification must be run on the target
openSUSE development environment. A source feature marked `[x]` means its code
and tests are present; it does not imply the test has executed or that hardware
has been qualified.

## Explicit technical limitations

- The current scan matcher is translation-only and assumes ordered point
  correspondences; it does not estimate rotation.
- The inertial predictor consumes world-frame, gravity-compensated acceleration.
- The autonomy coordinator accepts detections from an external detector; it
  does not perform semantic object recognition.
- Sensor traits are integration boundaries, not physical device drivers.
- The software E-stop router is not a substitute for an independent hardware
  emergency-stop circuit, watchdog, or safety certification.

## 6-DoF ICP development increment

`constantine-spatial::match_scan_icp` maps source points into a reference frame
with an iterative point-to-point ICP loop. It uses fixed-capacity arrays and
no heap allocation. It reports its convergence state rather than treating
iteration-limit exhaustion as convergence. This does not complete the tightly
coupled LIO or SLAM pipeline, and it is not point-to-plane ICP.

The new synthetic rigid-transform and invalid-input tests are authored. They
remain unexecuted until Cargo verification runs on the openSUSE host.


## 0.9.1 development — Seeded 6-DoF ICP pose prior

- [x] Add a caller-provided initial source-to-reference pose for point-to-point ICP.
- [x] Preserve the identity-seeded legacy API.
- [x] Fail closed on non-finite translation or non-unit/non-finite quaternion seed.
- [x] Add regression coverage for seeded convergence and invalid pose rejection.
- [ ] Validate against real sequential LiDAR/IMU streams and characterize convergence under sensor noise and low-overlap conditions.

This increment improves the registration initialization contract. It is not a tightly
coupled LiDAR-inertial estimator, loop closure, or field-qualified SLAM system.

## 0.9.3 development — Reciprocal ICP duplicate-match regression

- [x] Add deterministic adversarial duplicate correspondence test for reciprocal ICP.
- [ ] Run full workspace format, tests, and release build on the openSUSE host.
- [ ] Broaden ICP robustness only after validating degeneracy and outlier behavior.


## 0.9.4 development — ICP distant-outlier regression

- [x] Add deterministic test with one unmatched distant point in each cloud.
- [x] Assert correspondence-distance gating excludes both outliers in standard and reciprocal ICP.
- [x] Assert six inlier correspondences, convergence and low RMS residual.
- [ ] Run workspace formatting, tests and optimized build on the openSUSE development host.
- [ ] Follow-on robustness work: assess spatial degeneracy and noisy/outlier-rich scan conditions before adding robust estimator policy.

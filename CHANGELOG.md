# Changelog

## 0.9.4-development — pose-graph robust kernel

- Added a Huber robust kernel to `constantine-spatial::PoseGraph`:
  `PoseGraphConfig::robust_threshold` (default 1.0, `0.0` disables)
  down-weights any edge whose combined translation/rotation residual
  norm exceeds the threshold by `threshold / residual` each sweep
  (iteratively reweighted least squares), so a false loop closure pulls
  with bounded force instead of dragging the graph to a least-squares
  compromise. Consistent edges regain full weight as their residual
  falls, so a genuine far-drifted closure still closes fully.
  `PoseGraphResult::robust_downweighted_edges` counts edges still above
  the threshold at the end, for inspection; reported cost stays the raw
  weighted squared residual. Distortion is bounded, not eliminated —
  closures should still be gated before adding. No map merging or
  global SLAM.
- Three new tests (false closure bounded vs plain least squares dragged
  to it, genuine loop still closing, invalid-threshold rejection).
  Verified 2027-01-01: `cargo test --workspace` 207 passed, 0 failed;
  `cargo build --workspace --release` clean. HIL/field qualification
  remain outstanding.

## 0.9.4-development — place-recognition loop closure

- Added `constantine-spatial::PlaceDescriptor`: normalized 12-sector
  azimuth by 4-ring radial occupancy histogram per scan, stored with each
  keyframe. `best_alignment` is rotationally invariant over whole-sector
  shifts and reports the winning shift as a coarse yaw estimate.
- Added `KeyframeStore::detect_loop_closure_by_place`: candidates are
  retrieved by descriptor similarity with no estimated-pose-distance
  gate, so a revisit whose pose estimate has drifted beyond the
  pose-gated path's bound can still close. Verification is unchanged in
  kind — reciprocal ICP (seeded with the descriptor yaw), convergence,
  inlier-ratio, and correction-bound acceptance; a descriptor collision
  alone never reports a closure. The descriptor is height-blind and
  density-sensitive; candidate retrieval plus relative-pose measurement
  only — no map merging or global SLAM.
- Five new tests (descriptor rotation invariance/separation, 100 m-drifted
  rotated revisit, dissimilar rejection, temporal exclusion,
  config/input validation). Verified 2026-12-27: `cargo test --workspace`
  204 passed, 0 failed; `cargo build --workspace --release` clean.
  HIL/field qualification remain outstanding.

## 0.9.4-development — pose-graph optimization

- Added `constantine-spatial::PoseGraph`: fixed-capacity, allocation-free
  pose graph over keyframe poses with confidence-weighted relative-pose
  edges. `add_loop_closure_edge` turns a verified `LoopClosure` into an
  edge (inverting its current-to-keyframe measurement).
- `optimize` relaxes Jacobi-style — each node moves a step fraction toward
  the confidence-weighted average of the poses its incident edges imply —
  so contradictory measurements settle at a compromise with reported
  residual cost. Node 0 is the anchor; nodes with no edge path to it fail
  closed. No robust kernel: false closures must be gated before adding.
  Drift distribution only — no map merging, place-recognition descriptor,
  or global SLAM.
- Five new tests (square-loop drift distribution with fixed anchor,
  orientation-drift correction, loop-closure edge inversion,
  unanchored/invalid-input rejection, compromise settling on inconsistent
  edges). Verified 2026-12-22: `cargo test --workspace` 199 passed,
  0 failed; `cargo build --workspace --release` clean. HIL/field
  qualification remain outstanding.

## 0.9.4-development — loop-closure detection

- Added `constantine-spatial::KeyframeStore`: fixed-capacity, fail-closed
  keyframe scan store with monotonic ids/timestamps and pose validation
  (full store errors; no silent eviction).
- Added `detect_loop_closure`: temporal-exclusion, estimated-pose-distance,
  and reciprocal seeded-ICP verification gates, with convergence, inlier
  ratio, and correction-magnitude acceptance checks; lowest-RMS verified
  candidate wins and the measured current-to-keyframe relative pose is
  reported. Detection plus relative-pose measurement only — no pose-graph
  optimization, map merging, place-recognition descriptor, or global SLAM.
- Five new tests (revisit detection with correction recovery, temporal
  exclusion, dissimilar-scan rejection, pose-distance gate, bounded-store
  validation). Verified 2026-12-17: `cargo test --workspace` 194 passed,
  0 failed; `cargo build --workspace --release` clean. HIL/field
  qualification remain outstanding.

## 0.9.4-development — licence switch, verification, presentation

- Relicensed from the private all-rights-reserved notice to the Constantine
  Source-Available Licence 1.0 (individuals may use/modify/redistribute,
  including on Linux; Linux distributions including Fedora/Copr need prior
  written permission). See `LICENSING.md`. Legacy/reference/vendored material
  keeps its own terms.
- Unified versioning at 0.9.4-development (workspace crates now all inherit
  the workspace version; README/VERSION/workspace agree).
- Verified on host 2026-12-14: `cargo test --workspace` 189 passed, 0 failed;
  `cargo build --workspace --release` clean; manifest/static/package/
  test-inventory/legacy-inventory checks pass. Earlier "verification pending"
  notes are superseded by this run; HIL/field qualification remain outstanding.
- README rewritten with accurate status/qualification boundary, banner,
  badges, and cross-links; literal escape sequences fixed.
- Added CONTRIBUTING.md, SECURITY.md, issue templates, and assets/banner.svg.
- Removed a stray terminal-output file (`tatus -sb`) that was committed by
  accident.

## 0.9.4-development — ICP distant-outlier regression

- Added a synthetic scan regression containing a distant unmatched source point and a distant unmatched reference point.
- Asserts that both standard and reciprocal ICP honor the correspondence radius, preserve the six inlier matches, converge, and report low residuals.
- This adds regression coverage for the existing correspondence-distance gate; it does not implement statistical outlier trimming, robust kernels, or degeneracy detection.
- Verification status: source changes packaged; run `cargo fmt --all -- --check`, `cargo test --workspace`, and `cargo build --workspace --release` on the openSUSE host.

## 0.9.3-development — Reciprocal ICP duplicate-match regression

- Added an adversarial synthetic scan test where two source samples map to the same target; reciprocal ICP must eliminate the non-reciprocal duplicate while legacy nearest-neighbor ICP remains unchanged.
- This increment adds regression coverage only; ICP remains a bounded point-to-point local optimizer and no robust outlier trimming, point-to-plane ICP, SLAM, hardware qualification, or field validation is claimed.
- Verification status: source changes packaged; run `cargo fmt --all -- --check`, `cargo test --workspace`, and `cargo build --workspace --release` on the openSUSE development host.

## 0.9.2-development — Reciprocal nearest-neighbor ICP

- Added opt-in `match_scan_icp_reciprocal` and `match_scan_icp_reciprocal_seeded` entry points while retaining the legacy and seeded ICP APIs unchanged.
- Reciprocal filtering accepts a pair only when the selected reference point's nearest transformed source point is the same source point, reducing many-to-one correspondence matches in clutter.
- Added regression assertions using a synthetic six-DoF scan pair; the reciprocal result retains all eight one-to-one pairs and converges.
- This remains bounded, allocation-free point-to-point ICP; no point-to-plane, full LIO/SLAM, hardware qualification, or field testing is claimed.

# Changelog

## 0.9.0 — Sensor heartbeat registry and summary-first CSV replay (development increment)

- Added a fixed-size `SensorHeartbeatSet` registry for IMU, LiDAR, GNSS and wheel odometry; each sensor has an independent strictly monotonic timestamp stream and snapshots use a shared clock domain.
- Added regression tests for independent sensor sequences, timestamp regression rejection and zero-timeout fail-closed behavior.
- Changed `replay-csv` to emit a compact validation summary by default; `replay-csv <path> --verbose` retains per-frame diagnostics.
- Summary reports total rows, accepted/rejected command counts, first/last timestamps and source path.
- Verification status: source edits prepared; Cargo format, test and release build execution still require the user's openSUSE host. No physical sensors or hardware drivers are claimed.

## 0.9.0 — Integrated autonomy stack

### 6-DoF ICP development increment (source changes against 0.9.0)

- Added bounded allocation-free point-to-point ICP to `constantine-spatial`.
- Added nearest-neighbour correspondence gating and Horn quaternion rigid-transform estimation for translation plus rotation.
- Added minimum-correspondence, RMS residual, transform-update convergence and iteration-limit reporting.
- Added two authored regression tests for synthetic rigid-transform recovery and invalid/insufficient inputs.
- Updated the authored Rust test inventory to 183 tests across 20 crates.
- Qualification note: Cargo compile/test execution is pending on the openSUSE host. This increment does not implement point-to-plane ICP, tightly coupled LIO, loop closure, concrete hardware drivers, HIL or field qualification.

## 0.5.0 — Integrated 3D Robotics Stack Foundation

- Added `constantine-spatial`, a `no_std` bounded-capacity subsystem for LiDAR point-cloud frames, range/intensity filtering, voxel-centroid downsampling and x-sorted spatial queries.
- Added quaternion point transforms, a 3D occupancy volume with ray integration, dynamic obstacle tracks with bounded velocity/stale expiry and predicted swept-volume insertion, and translation-only scan registration.
- Added an IMU-predicted translational odometry foundation with gated scan-position correction.
- Added deterministic six-connected 3D A* with unknown-space rejection, obstacle inflation and path collision validation.
- Added LiDAR point-stream and wheel-odometry adapter contracts without inventing board-specific drivers.
- Added `spatial-demo` and included it in byte-for-byte deterministic scenario verification.
- Qualification boundary: no hardware drivers, rotational ICP, globally consistent SLAM, hardware-in-the-loop testing or field qualification is claimed. Host Cargo verification remains required.

## 0.4.0 — IMU Stationary Gyro-Bias Calibration

- Added a constant-memory stationary gyro calibration API using Welford online mean and variance.
- Calibration requires a bounded sample count, strictly increasing timestamps, gyro-magnitude stillness checks, and accelerometer gravity-window checks; axis variance is gated before results are accepted.
- Added calibration result metadata (sample count, timestamp span, per-axis standard deviation) and a reset lifecycle.
- Added calibrated gyro-bias injection into the complementary attitude filter so bias is removed before angular-rate integration.
- Added regression tests for bias recovery, completion behavior, motion rejection, timestamp monotonicity, and bias-compensated yaw integration.
- This is a sensor-estimation capability increment; it does not replace vehicle-specific estimator validation or hardware qualification. Full Cargo and openSUSE verification must be run by the project host.

## 0.3.3 — Timestamp-Paced Telemetry Replay

- Added `replay-csv-paced <path> <speed-multiplier>` to replay telemetry using the recorded state-timestamp deltas.
- Speed multiplier is validated as finite and bounded (0.001x through 1000x); 1.0x follows recorded timestamp intervals.
- Retains strict schema parsing and strictly increasing timestamp admission; emits a completion marker with rows and accepted-command count.
- Added unit tests for accepted/rejected replay speed bounds and CI/full-verification smoke coverage at accelerated playback.
- This remains offline telemetry playback; it does not issue actuator commands or constitute hardware qualification.

## 0.3.2 — Telemetry Replay Stress Validation

- Added a bounded repeated-cycle stress runner that repeatedly exports deterministic simulation telemetry to CSV and replays it through the strict chronological validator.
- Checks every cycle for a nonempty schema-correct CSV, successful replay completion, positive row count, and stable row count across iterations.
- Integrated a 25-cycle run into full verification and CI; supports a configurable positive iteration count capped at 1000.
- This validates repeated simulation export/replay workflow behavior; it is not a persistent-process soak test or hardware runtime qualification.

## 0.3.1 — Telemetry Replay Input Robustness

- Expanded runtime CSV replay parser regression coverage for non-finite numeric fields (`NaN`, `inf`), malformed Boolean fields, and invalid timestamp values.
- Preserved the existing strict 26-column schema, recognized command-mode codes, and chronological replay enforcement.
- This is source/test coverage hardening; host-side `cargo test`, release build, and full verification must be run on openSUSE before claiming execution verification.

## 0.3.0 — Fault Injection & Recovery Validation

- Added bootstrap fault-injection regressions for endpoint creation failure, zero child PID, zero delegated endpoint handle, and cleanup failure preserving the primary error.
- Added service actuator-application failure regression: the service must latch the stop, attempt emergency-stop notification and neutral output, avoid reporting an applied setpoint, and emit no success response.
- Added a dedicated targeted test runner for the bootstrap and service recovery paths; wired it into full verification and CI.
- Expanded the authored Constantine Rust test inventory from 138 to 143 cases.
- Full Cargo test/build and nested AERA kernel verification must be executed on the user's openSUSE environment before this milestone is marked runtime-verified.

## 0.2.9 — Deterministic Scenario Repeatability\n\n- Added `scripts/golden-scenarios.py` to run the UGV, quintic trajectory, four-agent swarm, and AERA IPC codec CLI scenarios twice in release mode.\n- Enforced byte-for-byte stdout repeatability and required acceptance markers; emits SHA-256 fingerprints for the observed scenario outputs.\n- Integrated the runner into `scripts/verify.sh` and GitHub Actions CI.\n- Updated roadmap and validation docs with the milestone scope and qualification boundary.\n- Runtime execution remains to be confirmed by the user on the openSUSE 16 Distrobox.\n\n## 0.2.8 — no_std Floating-Point Math Build Fix

- Replaced unavailable core float math methods in no_std crates with `libm` operations for square root, atan2, sine, cosine, and angle wrapping.
- Added `libm = "0.2"` to the affected crates: control, safety, swarm simulation, estimation, navigation, simulation, and swarm.
- Removed the unused Quaternion import from the safety crate's production module and retained it in test scope.
- Addressed the ambiguous float expression by explicitly typing the scalar as `f32`.
- This source correction has not been Cargo-compiled in this artifact environment; users should run the workspace build and tests to verify target/toolchain integration.

# Changelog

## 0.2.7 — AERA Native Service Bootstrap

- Added `constantine-aera-bootstrap`, a no_std orchestration crate for starting resident static ELF services.
- Added syscall adapter wrappers for AERA process spawn and IPC endpoint create/delegate/close (syscalls 6 and 17–19).
- Bootstrap policy validates image bounds and requested capability rights, excludes delegated GRANT, orders endpoint creation → spawn → rights attenuation, and closes owner endpoints on failure.
- Added mock-backed authored tests for ordering, validation, and cleanup behavior. Tests are authored but not executed here because Cargo/Rust are unavailable in this environment.
- Documented limitation: no AERA process terminate/reap syscall is present in the current patched ABI, so a child spawned before delegation failure may remain alive.


- Implemented the previously declared AERA `SpawnProcess=6` syscall as a source-level static ELF64 process creation API, bounded to a 1 MiB image.
- Validates the full caller-provided readable image range and size (zero length is InvalidArgument, oversize is TooBig) before invoking the existing ELF loader; routes process creation through the existing process manager and tears down the loaded address space on creation/manager failures.
- Added the user ABI `spawn_process` wrapper and a separate incremental patch against Constantine 0.2.5's nested AERA source. Patch dry-run/application reproduced both changed ABI/syscall files byte-for-byte.
- This supports static ELF64 image bytes only: no dynamic linker, file/VFS lookup, argv/envp builder, endpoint auto-provisioning, or spawned-service startup supervision is claimed. Cargo compilation, QEMU runtime, and actual ELF launch tests remain pending.

## 0.2.5 — AERA IPC endpoint capability lifecycle extension

- Added AERA ABI syscall numbers 17–19 for endpoint create, attenuated delegate to a live process PID, and creator-owned close/revocation.
- Added `int 0x80` user ABI wrappers and kernel dispatch handlers, including rights-bit validation, recipient liveness checking, capability subsystem GRANT/attenuation enforcement, and close-time delegated descendant revocation using the existing endpoint implementation.
- Added `process::is_live_pid` for target validation and documented this as a Constantine-owned vendored kernel extension, not upstream AERA functionality. Also delivered a standalone unified patch against the exact original AERA source snapshot; dry-run/application reproduced the three changed files byte-for-byte.
- Constantine workspace inventory remains 133 authored Rust test cases; vendored AERA contains 57 `#[test]` source test cases, including SpawnProcess zero/oversize/exact-limit validation. Rust builds/test execution and QEMU acceptance remain pending in a Rust-equipped target environment.

## 0.2.4 — native AERA IPC foundation

- Added a fixed 44-byte version-1 typed control-setpoint payload codec to `constantine-aera-bridge`, with explicit little-endian serialization, stable mode codes, reserved-byte validation and finite-value rejection; added seven ordered 7-byte IPC fragments to fit AERA native two-word SendIpc.
- Added round-trip and malformed-payload regression tests and connected the typed fragment codec to the `aera-ipc-demo` simulation command; workspace inventory now records 133 authored test cases.
- Added `constantine-aera-syscall`, a pure-Rust no_std x86_64 `int 0x80` adapter for the snapshot-specific SendIpc, RecvIpc and RecvIpcWait calls, plus checked decoding of the kernel receive record. Added a source-grounded ABI gap report: endpoint capability provisioning and process spawn are not exposed in the inspected syscall dispatch. This is ABI-specific and still requires runtime/QEMU integration.
- Bumped workspace release metadata to 0.2.4. Rust compilation/test execution and AERA runtime/hardware qualification remain unverified in this packaging environment.

# Changelog

## 0.2.2 — configurable dynamics, trajectory generation and protocol v2

- Added a validated embedded UGV profile that configures controller gains, linear/angular velocity limits, actuator acceleration limits, freshness thresholds, control period and waypoint tolerance.
- Added acceleration-limited differential-drive simulation state and final neutral-command braking.
- Added explicit yaw-rate setpoint field, independent safety cap and incompatible protocol v2 wire layout (41-byte setpoint payload).
- Added a no_std quintic XYZ trajectory generator and runtime trajectory sampling demo, with CI/verification smoke scenario.
- Expanded edge-case and boundary-condition tests to 69 authored cases.
- Retained all supplied source archives and updated architecture, integration, validation and release-boundary documentation.
- Validation in this packaging environment remains structural/package checks, shell syntax checks and independent numerical smoke checks; Rust compilation/test execution and hardware qualification are still pending.

## 0.2.0 — Rust robotics core expansion

- Expanded workspace from bootstrap value contracts into eight crates.
- Added fixed-capacity grid A*, obstacle repulsion helper, bounded PID, differential-drive UGV and bounded UAV position-to-velocity helpers.
- Added bounded swarm position/velocity consensus and formation-offset math.
- Added protocol framing, CRC-32, and fixed-layout setpoint payload codec.
- Added deterministic differential-drive plant and an integrated UGV demo wired through the safety gate.
- Expanded fail-closed validation with state and command freshness checks, future timestamp checks, finite/unit quaternion validation, vector velocity bounds and explicit latched emergency stop reset acknowledgement.
- Preserved the Modules.zip archive and Scripts.zip archive, extracted reference scripts with executable modes, and curated AERA IPC/capability source excerpts.
- Added generated package and script manifests, checksum records, offline structural checker, and fail-fast workspace verification scripts.
- Validation evidence is accurately qualified: static structural checks were executed in the packaging environment; cargo compilation and hardware integration remain pending a Rust-enabled build host and actual robotics hardware/simulation dependencies.

## 0.2.1 — IMU estimation baseline

- Added `constantine-estimation`: no_std IMU complementary attitude baseline with timestamp, timestep, config, and gravity-magnitude validation.
- Added tests for level initialization, gyro yaw integration, non-monotonic timestamp non-mutation, gravity-window rejection, and invalid config.
- Added estimator scope and limitations to architecture/validation documentation.

- Added `constantine-adapters` traits and fail-closed command router with explicit stop-latch semantics and unit tests.
- Routed the deterministic UGV demo through the shared command-router API instead of duplicating the latch/gate checks.
- Added bounded allocation-free telemetry FIFO with overwrite/drop accounting and connected it to the UGV simulation demo.
- Runtime now embeds and validates the UGV TOML simulation profile; its speed/turn limits, gains, timing, freshness limits, and waypoint tolerance feed the controller and safety router.
- Added profile-parser tests for embedded values and mandatory stop-latch/manual-ack configuration; expanded test inventory to 47 authored cases.
- Hardened protocol regression coverage for malformed envelopes, invalid modes, payload/buffer bounds, and the standard CRC-32 check vector; 54 authored tests total.
- Added A* output-capacity/disconnected-goal, truncated-frame, invalid safety-limit, and future-state edge-case tests; 59 authored cases total.
- Upgraded the differential-drive plant to acceleration-limited velocity dynamics and state-reported velocity/yaw-rate; actuator acceleration limits are configured by the embedded profile. Test inventory: 61 authored cases.
- Simulation CLI now applies a final neutral setpoint and bounded deceleration loop so the demo concludes at rest; added plant deceleration test (62 authored tests).
- Added explicit yaw-rate field to setpoint schema and protocol payload; safety gate enforces independent yaw-rate limit. Test inventory: 63 authored cases.
- Incremented frame protocol VERSION to 2 for the incompatible 41-byte setpoint payload change.
- Updated README to state the v2 protocol incompatibility and separate linear/yaw-rate safety limits.
- Added `constantine-trajectory`: deterministic XYZ quintic polynomial segment generation/sampling from endpoint position, velocity and acceleration constraints, with boundary and input tests. Test inventory: 68 authored cases.
- Added nonzero quintic boundary-condition regression coverage; test inventory now 69 authored cases.
- Connected the quintic trajectory crate to a `trajectory-demo` runtime command and added the trajectory smoke scenario to CI and `scripts/verify.sh`.
- Quintic trajectory construction now checks coefficient finiteness up front; added an overflow-duration regression. Test inventory: 70 authored cases.
- Added conservative supercover line-of-sight and greedy path simplification to grid navigation; connected the simplified route to the UGV demo.
- Added conservative supercover path simplification tests for diagonal visibility, occupied cells, corner-cut prevention and waypoint reduction; total authored tests now 74.
- UGV simulation now fails fast on waypoint convergence timeout and validates the final stopped endpoint against configured tolerance.
- Added bounded planar wheel-odometry dead reckoning to `constantine-estimation`, with forward/curved-motion and timestamp/dt edge tests; authored test count 78.
- Added `constantine-health` heartbeat monitors and required-sensor health snapshots; active setpoints now require a passing sensor-health profile in the safety router. Added seven health/router tests; 85 authored cases total.
- Added snapshot aggregation directly from per-sensor heartbeat monitors on a shared monotonic clock; health test inventory increased to 86 authored cases.
- Wired runtime simulation ticks through an odometry heartbeat monitor and shared-clock sensor-health snapshot aggregation (the simulation requirements mask only requires odometry).
- Added allocation-free CSV serialization of telemetry state/setpoint records with header and default-row regression tests; authored test count now 88.
- Added `demo-csv <output.csv>` runtime export for timestamped telemetry; CI and workspace verification smoke-test CSV file generation.
- Added `replay-csv <input.csv>` offline chronological telemetry replay/validation, with typed CSV row reconstruction and schema/mode rejection tests; CI and verify scripts smoke-test export→replay. Test inventory: 91 authored cases.
- Added `constantine-aera-bridge` scalar envelope codec mapped to the inspected AERA IPC type values; clearly separated codec contract from pending syscall/endpoint integration. Seven codec tests; 98 authored tests total.
- AERA scalar envelope now validates message-type/opcode combinations and includes a DeviceIo opcode mapping; authored test inventory now 99.
- Added reserved-bit rejection and decode-side IPC-type/opcode mismatch coverage to the AERA envelope codec; test inventory now 100 authored cases.
- Added a source-grounded local received-message mirror that retains sender PID and rejects zero sender identities before envelope decoding; test inventory now 102.
- Added sender-PID allowlist helper to the AERA received-message mirror; kernel capability enforcement remains authoritative.
- Added a source-derived 16-slot AERA endpoint FIFO mock with backpressure, FIFO, wraparound and zero-capacity tests; authored test inventory now 106.
- Added generic rights-attenuation helper that rejects empty/amplifying delegation requests without assuming AERA CapRights bit assignments; authored test inventory now 109.
- Added deterministic source SHA-256 manifest generation/verification and wired pristine-tree manifest verification into CI and `scripts/verify.sh`.
- Verification/CI now regenerate and re-verify the source manifest after rustfmt, so repeated local verification runs keep the manifest synchronized.
- Added generated per-crate authored test inventory and wired stale-inventory checking into CI and the verification script.
- Added generated per-package ROS manifest/license/dependency inventory from Modules.zip and CI/verify stale-inventory checks; 34 packages inventoried and 21 declarations flagged by the review filter.
- Raised the demonstration waypoint/end-point tolerance from 0.12 to 0.15 grid units to provide a modest numerical margin after the bounded final-braking phase; configuration parser test updated.

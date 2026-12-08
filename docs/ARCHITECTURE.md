# Constantine Architecture

## Runtime flow implemented

```mermaid
flowchart LR
  Grid[Occupancy grid] --> AStar[Fixed-capacity A*]
  AStar --> Waypoints[Waypoint sequence]
  State[Simulated UGV state] --> Controller[Bounded differential-drive controller]
  Waypoints --> Controller
  Controller --> Router[Fail-closed command router]
  Router --> Plant[Deterministic UGV plant]
  Plant --> State
  Plant --> Telemetry[Bounded telemetry FIFO]
```

## Rust crate boundaries

- `constantine-types` is `no_std` and owns shared value contracts. Coordinate frames and physical units are explicitly documented on the data structures.
- `constantine-safety` is a separate `no_std` policy gate. Its input is a validated vehicle state and proposed setpoint; rejection is the default for invalid/stale/future commands or unbounded values. The emergency-stop latch is distinct from ordinary setpoint validation.
- `constantine-navigation` keeps the grid and A* working arrays fixed-capacity. It returns explicit errors for blocked endpoints, unreachable paths, and caller output capacity limits.
- `constantine-control` bounds output values and returns zero on invalid scalar inputs. Its current UGV controller is a simple simulation controller, not a production-grade dynamic model or certified controller.
- `constantine-swarm` includes one-step consensus and formation-offset math only. Network discovery, distributed membership, clock synchronization, collision guarantees, and fleet-level safety are not implemented in this package.
- `constantine-swarm-simulation` implements bounded linear kinematic formation stepping for deterministic software scenarios. It checks closest approach for each agent pair across each tick, not just endpoint distance; this remains a simplified model and is not a collision guarantee for real vehicles.
- `constantine-protocol` supplies a small frame encode/decode primitive; transport driver, authenticated sessions, replay protection, and device-specific message registry are not implemented.
- `constantine-simulation` models a planar differential-drive vehicle with acceleration-limited velocity dynamics and midpoint-yaw integration. It still does not model wheel slip, latency, sensor noise, tire dynamics, or environment physics.
- `constantine-estimation` is an IMU complementary attitude baseline with strict sample/timing validation; it is not a LiDAR/GNSS fusion stack.
- `constantine-adapters` defines the sensor/actuator boundary and fail-closed command routing; no physical driver implementation is included.
- `constantine-telemetry` provides bounded FIFO retention and overwrite accounting.
- `constantine-runtime` is a host CLI that connects planner/controller/router/plant/telemetry into a repeatable test scenario.

## Intended platform layers (not yet hardware-integrated)

1. Hardware interfaces: sensor ingestion and actuator interfaces (LiDAR, IMU, GNSS, wheel odometry, camera, MAVLink/PX4 and UGV motor driver).
2. State estimation: LiDAR-inertial and visual fusion; the supplied FAST-LIO implementation remains reference C++/ROS code.
3. World model: occupancy, point cloud and dynamic obstacle layers.
4. Navigation: global search, local collision avoidance, trajectory generation.
5. Vehicle control: UAV attitude/rate/position loops and UGV dynamics/control.
6. Swarm layer: formation, peer-state exchange, task allocation and fleet-safe conflict resolution.
7. Runtime/transport: lifecycle, bounded queues, logging, telemetry and operator API.
8. OS bridge: Linux/ROS host adapter and the snapshot-specific AERA x86_64 native IPC adapter, each outside robotics algorithm/kernel context.

This division keeps timing-critical robot logic out of a microkernel and isolates OS-specific IPC from core algorithms.


## Attitude estimation baseline

`constantine-estimation` provides a deterministic IMU complementary attitude filter. It uses accelerometer gravity direction for roll/pitch correction and integrates gyro yaw. It rejects invalid configuration, non-finite samples, timestamps that do not advance, out-of-range timestep, and acceleration magnitude outside a configured gravity window. It is explicitly a baseline: no sensor calibration, gyro bias estimation, covariance model, GNSS fusion, LiDAR odometry, or flight qualification is provided.


## Hardware adapter boundary

`constantine-adapters` introduces traits for IMU sources and actuator sinks, plus a fail-closed software command router. The router starts latched, allows disarm commands while latched, latches an explicit emergency-stop command, and requires explicit acknowledgement before accepting motion commands. No actual board or actuator implementation is included. The physical actuator path must retain independent hardware stop mechanisms and be validated for its exact vehicle.

For the component inventory observed in the provided ROS Modules source archive and the proposed migration boundaries, see `LEGACY_MODULES_INTEGRATION_MAP.md`.


## Telemetry retention

`constantine-telemetry` offers a static-capacity FIFO ring for state/setpoint records. It overwrites the oldest retained row on capacity exhaustion and increments a dropped-record counter; deployments must choose capacity and external persistence according to their observability needs.


## Simulation configuration

The UGV demo embeds `configs/ugv-simulation.toml` at compile time and parses/validates its velocity bounds, actuator acceleration limits, freshness limits, controller gains, control period, and waypoint tolerance at runtime. The profile requires the stop latch to engage at startup and manual acknowledgement to clear it. Profile edits require rebuilding the executable.


## Angular-rate command contract

The shared setpoint and framed protocol now carry an explicit body-Z yaw-rate command (rad/s), in addition to yaw angle. The safety gate validates the yaw-rate magnitude against a separate configured limit before the command router accepts motion. The wire payload length is now 41 bytes (timestamp, mode, XYZ position, XYZ velocity, yaw angle, yaw rate) and the frame version is v2. This is intentionally incompatible with prior v1 payloads; interoperability requires matching Constantine protocol versions.


## Quintic trajectory segment

`constantine-trajectory` constructs XYZ quintic polynomial segments from endpoint position, velocity, and acceleration conditions over a finite duration. It samples position, velocity, and acceleration with range checks. It does not perform collision checking, route selection, time allocation across waypoints, or vehicle envelope enforcement.


## Grid path simplification

The occupancy-grid navigator includes conservative supercover line-of-sight checks and greedy path simplification. Diagonal corner crossings are refused unless both side cells are free. The UGV demo now feeds the simplified waypoint list into its controller. This is still a 2D grid method, not a 3D dynamic-obstacle planner.


## Grid path simplification

The occupancy-grid navigator includes conservative supercover line-of-sight checks and greedy path simplification. Diagonal corner crossings are refused unless both side cells are free. The UGV demo now feeds the simplified waypoint list into its controller. This is still a 2D grid method, not a 3D dynamic-obstacle planner.


The estimation crate also contains a bounded planar wheel-odometry dead-reckoning integrator driven by forward velocity and yaw rate. It is a baseline without wheel-slip or bias estimation.


## Sensor health and command admission

`constantine-health` provides monotonic sensor heartbeat freshness checks and a per-vehicle required-sensor mask. `SafeCommandRouter` requires an explicit health snapshot and requirements profile for active setpoints; stale or never-seen required sensors reject motion. Emergency-stop commands still latch regardless of health state, and disarm remains allowed while latched. The `simulation_fresh()` fixture is explicitly simulation-only. Hardware adapters must build snapshots from real sensor heartbeats and independent actuator watchdogs remain required.

The health snapshot can be built from IMU, LiDAR, GNSS and wheel-odometry monitors using one shared monotonic clock via `SensorHealthSnapshot::from_monitors`.

The deterministic UGV CLI creates real heartbeat monitors for its simulated odometry source and aggregates the health snapshot on each active/braking tick; IMU/LiDAR/GNSS statuses remain unseen and are not required by the UGV simulation profile.

The telemetry crate exposes no-allocation CSV header/record formatting into a caller-provided `core::fmt::Write` target; storage persistence and replay are left to the runtime/adapter layer.

The host runtime provides `demo-csv <output.csv>` to persist retained telemetry records after the UGV scenario passes endpoint checks. This is CSV export, not yet a timestamped replay engine.

The host runtime provides `demo-csv <output.csv>` to persist retained telemetry records after the UGV scenario passes endpoint checks. This is CSV export, not yet a timestamped replay engine.

`replay-csv <input.csv>` validates the emitted CSV schema, reconstructs typed telemetry rows, requires strictly increasing state timestamps, and emits a chronological terminal replay. It is offline/unpaced; real-time paced replay remains future work.


## AERA native IPC contract and typed setpoint fragments

`constantine-aera-bridge` implements the envelope and typed payload protocol; `constantine-aera-syscall` implements the inspected AERA x86_64 `int 0x80` entry points. In the supplied kernel/ABI snapshot, `SendIpc=1`, `RecvIpc=2`, and blocking `RecvIpcWait=14`. The syscall argument register mapping is RDI, RSI, RDX, R10, R8, R9. `SendIpc` takes endpoint, message type, and exactly two payload words. The receive `repr(C)` record has sender PID, receiver PID, message type, and three payload words; the third payload word is zero on the direct SendIpc path. These are snapshot-specific contracts, not guarantees for later AERA revisions.

The Constantine envelope packs a 16-bit magic, 8-bit version, 8-bit opcode and 32-bit correlation ID into the first payload word. The second payload word carries a scalar; the third receive word is reserved and must be zero. Message type/opcode combinations and kernel-stamped sender PID are validated in the bridge layer. The syscall adapter decodes raw message-type values without assuming the received raw enum is valid.

Version-1 control setpoints serialize to 44 bytes: timestamp u64, mode u8, payload version u8, two reserved zero bytes, six XYZ position/velocity f32 values, yaw f32 and yaw-rate f32. As the native syscall carries only two payload words, the payload is split into seven ordered messages. Each second word encodes an 8-bit fragment index plus seven data bytes; all fragments share the same request opcode and correlation ID. The fixed-slot assembler keys by sender PID plus correlation ID, accepts interleaved requests, validates count/index/padding and duplicate fragments, and exposes caller-driven timeout expiration; schema decoding rejects malformed envelopes, unsupported versions/modes and non-finite values.

The bridge includes a transport trait and typed setpoint sender implemented by the AERA syscall adapter. `constantine-aera-service` adds a no_std peer allowlist, Ping/GetHealth response dispatch, bounded sender+correlation-keyed fragment assembly, a timer-driven expiration hook, and safety-router admission before backend setpoint output. The service keeps the emergency-stop latch local/operator-acknowledged and calls a backend E-stop hook on stop or actuator failure. The host runtime exercises codec paths only and deliberately does not invoke AERA `int 0x80` calls.

A Constantine-owned source patch to the vendored AERA workspace now exposes endpoint capability lifecycle syscalls: ABI numbers 17–19 create, delegate (to a validated live PID with attenuation), and close creator-owned endpoints. User ABI wrappers and kernel dispatch handlers are added; the existing kernel capability table authoritatively enforces GRANT and rights attenuation, while close revokes delegated descendants and handles waiter wakeups. This extension is distinct from the unmodified AERA source archive baseline. The source patch also implements ABI `SpawnProcess=6` for a caller-supplied static ELF64 byte image (1 MiB maximum), with user-span validation, existing ELF loader/process-manager integration, and address-space cleanup on failure. It does not support dynamic ELF, VFS path lookup, argv/envp, or bootstrap orchestration. Service-loop scheduling, compilation, QEMU target execution and hardware integration are still unqualified. Source grounding: vendored `vendor/aera-kernel/kernel/src/syscall.rs`, `kernel/src/process.rs`, `kernel/src/ipc.rs`, `kernel/src/capability.rs`, and `abi/src/lib.rs`.


The release source package carries a deterministic SHA-256 manifest; build artifacts and `.git` are excluded. The independent Python UGV/swarm numerical smokes are equation-level checks, not Rust runtime or hardware qualification.


## 3D spatial subsystem (0.5.0)

`constantine-spatial` is a `no_std`, caller-capacity-bounded spatial foundation. It owns point-cloud frames and preprocessing, an x-sorted spatial query index, quaternion point transforms, a local 3D occupancy volume, bounded dynamic obstacle tracks, translation-only scan matching, an IMU-predicted translational odometry state, and six-connected 3D A* with collision inflation and path validation. Unknown voxels are non-traversable.

The subsystem deliberately does not claim full rotational ICP, globally consistent SLAM, semantic mapping, sensor drivers, or hardware qualification. The runtime `spatial-demo` exercises the deterministic software pipeline only.


## 0.9 integrated autonomy composition

`constantine-autonomy` is the composition layer above the existing crates. It
owns a bounded local voxel map, a bounded dynamic-obstacle tracker, a
translational LiDAR-inertial state estimator, heartbeat monitors for IMU,
LiDAR, GNSS and wheel odometry, and the existing fail-closed command router.

The caller supplies timestamped point-cloud frames and a unit orientation
quaternion. The supervisor filters points, transforms them into the local
world frame, integrates sensor rays into the occupancy map, and exposes
timestamped obstacle-detection updates. Obstacle detections are supplied by an
external perception front end; semantic detection is not implemented here.
Planning first expires stale tracks, applies active predicted obstacles to a temporary map snapshot (so moving obstacles do not permanently contaminate static occupancy), delegates to the existing 3D A*, and validates the returned path again.

The IMU API accepts acceleration already rotated into the world frame and
gravity-compensated. This is a deliberate interface contract, not a claim that
the current crate implements complete attitude/gravity estimation. Motion
commands continue through the existing stop-latched router and sensor-health
requirements. Startup remains inhibited until a valid manual acknowledgement.

All map, cloud, tracker and path storage is statically bounded by const
capacities. Concrete sensor/actuator drivers and independent hardware safety
circuits are outside this crate.

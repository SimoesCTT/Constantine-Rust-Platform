use constantine_adapters::{RouteOutcome, SafeCommandRouter};
use constantine_aera_bridge::{BridgeEnvelope, BridgeOpcode, IpcTypeCode, SetpointWire};
use constantine_control::{Twist2, UgvControllerGains, ugv_velocity_controller_with_gains};
use constantine_health::{HeartbeatMonitor, SensorHealthSnapshot, SensorRequirements};
use constantine_navigation::{Cell, OccupancyGrid};
use constantine_safety::SafetyLimits;
use constantine_simulation::SimUgv;
use constantine_spatial::{
    CellState, DynamicObstacleTracker, FilterConfig, LidarInertialOdometry, PointCloud,
    PoseTransform, VoxelCoord, VoxelMap, match_scan_translation, plan_3d, preprocess,
    validate_path,
};
use constantine_swarm_simulation::FormationSimulation;
use constantine_telemetry::{TelemetryRecord, TelemetryRing, write_csv_header, write_csv_record};
use constantine_trajectory::QuinticTrajectory3;
use constantine_types::Vec3;
use constantine_types::{
    ControlMode, ControlSetpoint, Pose3, Quaternion, TimestampNs, VehicleState,
};

const SIM_PROFILE: &str = include_str!("../../../configs/ugv-simulation.toml");

#[derive(Clone, Copy, Debug, PartialEq)]
struct DemoConfig {
    max_linear_velocity_m_s: f32,
    max_angular_velocity_rad_s: f32,
    max_linear_acceleration_m_s2: f32,
    max_angular_acceleration_rad_s2: f32,
    max_command_age_ns: u64,
    max_state_age_ns: u64,
    linear_gain: f32,
    heading_gain: f32,
    yaw_hold_gain: f32,
    waypoint_tolerance_m: f32,
    control_period_s: f32,
}

fn config_value(text: &str, key: &str) -> Option<String> {
    text.lines()
        .filter_map(|line| line.split('#').next())
        .find_map(|line| {
            let line = line.trim();
            if line.starts_with('[') {
                return None;
            }
            let (name, value) = line.split_once('=')?;
            (name.trim() == key).then(|| value.trim().to_string())
        })
}

fn parse_demo_config(text: &str) -> Result<DemoConfig, String> {
    let parse_f32 = |key: &str| -> Result<f32, String> {
        let raw = config_value(text, key).ok_or_else(|| format!("missing config key: {key}"))?;
        raw.parse::<f32>()
            .map_err(|_| format!("invalid float config key: {key}"))
    };
    let parse_u64 = |key: &str| -> Result<u64, String> {
        let raw = config_value(text, key).ok_or_else(|| format!("missing config key: {key}"))?;
        raw.parse::<u64>()
            .map_err(|_| format!("invalid integer config key: {key}"))
    };
    let safety_latched =
        config_value(text, "emergency_stop_latched_on_start").as_deref() == Some("true");
    let manual_ack = config_value(text, "manual_ack_required_to_clear").as_deref() == Some("true");
    if !safety_latched || !manual_ack {
        return Err(
            "simulation profile must require startup stop latch and manual acknowledgement".into(),
        );
    }
    let cfg = DemoConfig {
        max_linear_velocity_m_s: parse_f32("max_linear_velocity_m_s")?,
        max_angular_velocity_rad_s: parse_f32("max_angular_velocity_rad_s")?,
        max_linear_acceleration_m_s2: parse_f32("max_linear_acceleration_m_s2")?,
        max_angular_acceleration_rad_s2: parse_f32("max_angular_acceleration_rad_s2")?,
        max_command_age_ns: parse_u64("max_command_age_ns")?,
        max_state_age_ns: parse_u64("max_state_age_ns")?,
        linear_gain: parse_f32("linear_gain")?,
        heading_gain: parse_f32("heading_gain")?,
        yaw_hold_gain: parse_f32("yaw_hold_gain")?,
        waypoint_tolerance_m: parse_f32("waypoint_tolerance_m")?,
        control_period_s: parse_f32("control_period_s")?,
    };
    if !cfg.max_linear_velocity_m_s.is_finite()
        || cfg.max_linear_velocity_m_s <= 0.0
        || !cfg.max_angular_velocity_rad_s.is_finite()
        || cfg.max_angular_velocity_rad_s <= 0.0
        || !cfg.max_linear_acceleration_m_s2.is_finite()
        || cfg.max_linear_acceleration_m_s2 <= 0.0
        || !cfg.max_angular_acceleration_rad_s2.is_finite()
        || cfg.max_angular_acceleration_rad_s2 <= 0.0
        || cfg.max_command_age_ns == 0
        || cfg.max_state_age_ns == 0
        || !cfg.linear_gain.is_finite()
        || cfg.linear_gain < 0.0
        || !cfg.heading_gain.is_finite()
        || cfg.heading_gain < 0.0
        || !cfg.yaw_hold_gain.is_finite()
        || cfg.yaw_hold_gain < 0.0
        || !cfg.waypoint_tolerance_m.is_finite()
        || cfg.waypoint_tolerance_m <= 0.0
        || !cfg.control_period_s.is_finite()
        || cfg.control_period_s <= 0.0
    {
        return Err("simulation profile contains out-of-range values".into());
    }
    Ok(cfg)
}

fn main() {
    let arg = std::env::args()
        .nth(1)
        .unwrap_or_else(|| "demo".to_string());
    match arg.as_str() {
        "demo" => run_demo(),
        "demo-csv" => {
            let path = std::env::args().nth(2).unwrap_or_else(|| {
                eprintln!("Usage: constantine-runtime demo-csv <output.csv>");
                std::process::exit(2)
            });
            run_demo_with_export(Some(&path));
        }
        "replay-csv" => {
            let path = std::env::args().nth(2).unwrap_or_else(|| {
                eprintln!("Usage: constantine-runtime replay-csv <input.csv>");
                std::process::exit(2)
            });
            let verbose = std::env::args().nth(3).as_deref() == Some("--verbose");
            run_replay_csv(&path, verbose);
        }
        "replay-csv-paced" => {
            let path = std::env::args().nth(2).unwrap_or_else(|| {
                eprintln!(
                    "Usage: constantine-runtime replay-csv-paced <input.csv> <speed-multiplier>"
                );
                std::process::exit(2)
            });
            let speed_text = std::env::args().nth(3).unwrap_or_else(|| {
                eprintln!(
                    "Usage: constantine-runtime replay-csv-paced <input.csv> <speed-multiplier>"
                );
                std::process::exit(2)
            });
            let speed = parse_replay_speed(&speed_text).unwrap_or_else(|error| {
                eprintln!("Invalid replay speed: {error}");
                std::process::exit(2)
            });
            run_replay_csv_paced(&path, speed);
        }
        "aera-ipc-demo" => run_aera_ipc_demo(),
        "trajectory-demo" => run_trajectory_demo(),
        "swarm-demo" => run_swarm_demo(),
        "spatial-demo" => run_spatial_demo(),
        "self-check" => {
            println!("Constantine self-check: workspace crates are linked.");
            println!("Use `cargo test --workspace` to execute crate validation.");
        }
        "help" | "--help" | "-h" => {
            println!(
                "Constantine runtime\n\nCommands:\n  demo        Run deterministic UGV navigation demonstration\n  demo-csv <path>  Run demo and export timestamped telemetry CSV\n  replay-csv <path> [--verbose]  Validate CSV telemetry (summary by default; frames with --verbose)\n  aera-ipc-demo  Exercise the scalar AERA envelope codec (no syscall)\n  trajectory-demo  Sample an XYZ quintic trajectory segment\n  swarm-demo  Run bounded four-agent formation simulation\n  spatial-demo  Run bounded 3D perception/map/planning demonstration\n  self-check  Verify application links against system crates\n  help        Print this message\n\nThis executable is simulation-only. It does not connect to vehicle hardware."
            );
        }
        _ => {
            eprintln!("Unknown command: {arg}. Use `constantine-runtime help`.");
            std::process::exit(2);
        }
    }
}

fn run_spatial_demo() {
    use constantine_types::{LidarPoint, Quaternion};

    let mut raw = PointCloud::<8>::new(TimestampNs(1_000_000_000));
    for (x, y, z) in [
        (5.45, 4.45, 1.45),
        (5.55, 4.45, 1.45),
        (5.45, 4.55, 1.45),
        (5.55, 4.55, 1.45),
        (7.0, 2.0, 1.0),
        (7.1, 2.0, 1.0),
    ] {
        if raw
            .push(LidarPoint {
                position_m: Vec3::new(x, y, z),
                intensity: 1.0,
            })
            .is_err()
        {
            eprintln!("spatial demo point-cloud capacity failure");
            std::process::exit(1);
        }
    }
    let (cloud, stats) = preprocess::<8, 8>(
        &raw,
        FilterConfig {
            min_range_m: 0.1,
            max_range_m: 30.0,
            min_intensity: 0.1,
            voxel_size_m: 0.25,
        },
    )
    .unwrap_or_else(|e| {
        eprintln!("spatial preprocessing failed: {e:?}");
        std::process::exit(1)
    });

    let mut map = VoxelMap::<384>::new(Vec3::ZERO, 1.0, [12, 8, 4]).unwrap_or_else(|e| {
        eprintln!("spatial map creation failed: {e:?}");
        std::process::exit(1)
    });
    for z in 0..4 {
        for y in 0..8 {
            for x in 0..12 {
                let _ = map.set(VoxelCoord { x, y, z }, CellState::Free);
            }
        }
    }
    let pose = PoseTransform {
        translation_m: Vec3::ZERO,
        orientation: Quaternion::IDENTITY,
    };
    let integrated = map
        .integrate_cloud(Vec3::new(1.5, 4.5, 1.5), &cloud, pose)
        .unwrap_or_else(|e| {
            eprintln!("spatial map integration failed: {e:?}");
            std::process::exit(1)
        });

    let mut tracker = DynamicObstacleTracker::<16>::new(1.5, 2_000_000_000, 8.0).unwrap();
    let detections: [Vec3; 2] = [Vec3::new(5.5, 4.5, 1.5), Vec3::new(7.0, 2.0, 1.0)];
    let tracked = tracker
        .update(TimestampNs(1_000_000_000), &detections, 0.25)
        .unwrap_or_else(|e| {
            eprintln!("dynamic obstacle tracking failed: {e:?}");
            std::process::exit(1)
        });
    let dynamic_cells = map
        .mark_dynamic_obstacles(tracker.tracks(), 0.5)
        .unwrap_or_else(|e| {
            eprintln!("dynamic obstacle map integration failed: {e:?}");
            std::process::exit(1)
        });

    let mut moved_scan = PointCloud::<8>::new(TimestampNs(1_020_000_000));
    for point in cloud.points() {
        moved_scan
            .push(LidarPoint {
                position_m: Vec3::new(
                    point.position_m.x + 0.01,
                    point.position_m.y,
                    point.position_m.z,
                ),
                intensity: point.intensity,
            })
            .unwrap_or_else(|e| {
                eprintln!("moved scan construction failed: {e:?}");
                std::process::exit(1)
            });
    }
    let scan_match = match_scan_translation(&cloud, &moved_scan, 3, 0.1).unwrap_or_else(|e| {
        eprintln!("scan registration failed: {e:?}");
        std::process::exit(1)
    });
    let mut lio = LidarInertialOdometry::new(
        TimestampNs(1_000_000_000),
        Vec3::new(1.5, 4.5, 1.5),
        0.1,
        0.35,
        1.0,
    )
    .unwrap();
    lio.predict_imu(TimestampNs(1_020_000_000), Vec3::ZERO)
        .unwrap_or_else(|e| {
            eprintln!("inertial prediction failed: {e:?}");
            std::process::exit(1)
        });
    let scan_position = Vec3::new(
        1.5 + scan_match.translation_m.x,
        4.5 + scan_match.translation_m.y,
        1.5 + scan_match.translation_m.z,
    );
    lio.correct_scan(TimestampNs(1_020_000_000), scan_position)
        .unwrap_or_else(|e| {
            eprintln!("LiDAR odometry correction failed: {e:?}");
            std::process::exit(1)
        });

    let path = plan_3d(
        &map,
        VoxelCoord { x: 1, y: 4, z: 1 },
        VoxelCoord { x: 10, y: 4, z: 1 },
        0,
    )
    .unwrap_or_else(|e| {
        eprintln!("3D route planning failed: {e:?}");
        std::process::exit(1)
    });
    if !validate_path(&map, &path, 0) {
        eprintln!("3D path collision validation failed");
        std::process::exit(1);
    }
    println!("CONSTANTINE SPATIAL DEMO PASS");
    println!(
        "point-cloud input={} filtered={} merged={}",
        stats.input_points, stats.output_points, stats.merged_points
    );
    println!(
        "3D map integrated_rays={} dynamic_tracks={} predicted_dynamic_cells={} scan_rms={:.6}m lio_scan_corrections={}",
        integrated,
        tracked,
        dynamic_cells,
        scan_match.rms_residual_m,
        lio.current().scan_corrections
    );
    println!("collision-aware 3D path cells={} validated=true", path.len);
    println!(
        "SIMULATION ONLY: no physical LiDAR, IMU, localization or actuator hardware was accessed"
    );
}

fn run_aera_ipc_demo() {
    let request = BridgeEnvelope {
        message_type: IpcTypeCode::Request,
        opcode: BridgeOpcode::GetHealth,
        correlation_id: 42,
        scalar: 0,
    };
    let args = match request.encode() {
        Ok(a) => a,
        Err(e) => {
            eprintln!("AERA request encoding failed: {e:?}");
            std::process::exit(1)
        }
    };
    if BridgeEnvelope::decode(args) != Ok(request) {
        eprintln!("AERA request codec round-trip failed");
        std::process::exit(1);
    }
    println!("AERA IPC codec demo — scalar envelope only; no kernel syscall");
    println!(
        "Request type={} arg0={:#018x} arg1={} arg2={}",
        args.message_type as u8, args.arg0, args.arg1, args.arg2
    );
    let stop = BridgeEnvelope {
        message_type: IpcTypeCode::Notify,
        opcode: BridgeOpcode::EmergencyStop,
        correlation_id: 43,
        scalar: 1,
    };
    let stop_args = match stop.encode() {
        Ok(a) => a,
        Err(e) => {
            eprintln!("AERA E-stop envelope encoding failed: {e:?}");
            std::process::exit(1)
        }
    };
    if BridgeEnvelope::decode(stop_args) != Ok(stop) {
        eprintln!("AERA E-stop codec round-trip failed");
        std::process::exit(1);
    }
    println!(
        "E-stop notification type={} arg0={:#018x} arg1={} arg2={}",
        stop_args.message_type as u8, stop_args.arg0, stop_args.arg1, stop_args.arg2
    );
    let typed = constantine_types::ControlSetpoint {
        timestamp: TimestampNs(123_456_789),
        mode: ControlMode::Velocity,
        position_m: Vec3::new(1.0, 2.0, 0.5),
        velocity_m_s: Vec3::new(0.25, 0.0, -0.1),
        yaw_rad: 0.75,
        yaw_rate_rad_s: 0.2,
    };
    let fragments = match SetpointWire::from_setpoint(typed).encode_fragments(123) {
        Ok(messages) => messages,
        Err(e) => {
            eprintln!("Typed AERA setpoint fragmentation failed: {e:?}");
            std::process::exit(1)
        }
    };
    let decoded = match SetpointWire::decode_fragments(&fragments) {
        Ok(value) => value.to_setpoint(),
        Err(e) => {
            eprintln!("Typed AERA setpoint reassembly failed: {e:?}");
            std::process::exit(1)
        }
    };
    if decoded != typed {
        eprintln!("Typed AERA setpoint payload round-trip mismatch");
        std::process::exit(1);
    }
    println!(
        "Typed setpoint payload=44 bytes across {} native two-word IPC messages; finite-value checks PASS",
        fragments.len()
    );
    println!(
        "PASS: AERA envelope and typed-fragment codec checks completed (simulation only; no syscall invoked).\n"
    );
}

fn parse_csv_telemetry_record(line: &str) -> Result<TelemetryRecord, String> {
    let fields: Vec<&str> = line.split(',').collect();
    if fields.len() != 26 {
        return Err(format!("CSV row has {} columns, expected 26", fields.len()));
    }
    let parse_u64 = |index: usize, name: &str| {
        fields[index]
            .parse::<u64>()
            .map_err(|_| format!("invalid {name}"))
    };
    let parse_f32 = |index: usize, name: &str| -> Result<f32, String> {
        let value = fields[index]
            .parse::<f32>()
            .map_err(|_| format!("invalid {name}"))?;
        if !value.is_finite() {
            return Err(format!("non-finite {name}"));
        }
        Ok(value)
    };
    let state_timestamp = parse_u64(0, "state timestamp")?;
    let command_timestamp = parse_u64(1, "command timestamp")?;
    let state_valid = fields[2]
        .parse::<bool>()
        .map_err(|_| "invalid state-valid flag".to_string())?;
    let mode = match fields[16]
        .parse::<u8>()
        .map_err(|_| "invalid command mode".to_string())?
    {
        0 => ControlMode::Disarmed,
        1 => ControlMode::Position,
        2 => ControlMode::Velocity,
        3 => ControlMode::Attitude,
        4 => ControlMode::EmergencyStop,
        _ => return Err("unsupported command mode code".to_string()),
    };
    let state = VehicleState {
        timestamp: TimestampNs(state_timestamp),
        pose: Pose3 {
            position_m: Vec3::new(
                parse_f32(3, "position x")?,
                parse_f32(4, "position y")?,
                parse_f32(5, "position z")?,
            ),
            orientation: Quaternion {
                x: parse_f32(6, "orientation x")?,
                y: parse_f32(7, "orientation y")?,
                z: parse_f32(8, "orientation z")?,
                w: parse_f32(9, "orientation w")?,
            },
        },
        linear_velocity_m_s: Vec3::new(
            parse_f32(10, "linear velocity x")?,
            parse_f32(11, "linear velocity y")?,
            parse_f32(12, "linear velocity z")?,
        ),
        angular_velocity_rad_s: Vec3::new(
            parse_f32(13, "angular velocity x")?,
            parse_f32(14, "angular velocity y")?,
            parse_f32(15, "angular velocity z")?,
        ),
        state_valid,
    };
    let command = ControlSetpoint {
        timestamp: TimestampNs(command_timestamp),
        mode,
        position_m: Vec3::new(
            parse_f32(17, "command position x")?,
            parse_f32(18, "command position y")?,
            parse_f32(19, "command position z")?,
        ),
        velocity_m_s: Vec3::new(
            parse_f32(20, "command velocity x")?,
            parse_f32(21, "command velocity y")?,
            parse_f32(22, "command velocity z")?,
        ),
        yaw_rad: parse_f32(23, "command yaw")?,
        yaw_rate_rad_s: parse_f32(24, "command yaw rate")?,
    };
    let command_accepted = fields[25]
        .parse::<bool>()
        .map_err(|_| "invalid command-accepted flag".to_string())?;
    Ok(TelemetryRecord {
        state,
        command,
        command_accepted,
    })
}

fn run_replay_csv(path: &str, verbose: bool) {
    let content = match std::fs::read_to_string(path) {
        Ok(s) => s,
        Err(e) => {
            eprintln!("CSV read failed for {path}: {e}");
            std::process::exit(1)
        }
    };
    let mut expected_header = String::new();
    if write_csv_header(&mut expected_header).is_err() {
        eprintln!("CSV header generation failed");
        std::process::exit(1);
    }
    let mut lines = content.lines();
    if lines.next() != Some(expected_header.trim_end()) {
        eprintln!("CSV header does not match Constantine telemetry schema");
        std::process::exit(1);
    }
    let mut previous_timestamp = None;
    let mut rows = 0_u64;
    let mut accepted = 0_u64;
    for (index, line) in lines.enumerate() {
        let record = match parse_csv_telemetry_record(line) {
            Ok(r) => r,
            Err(e) => {
                eprintln!("CSV replay row {} invalid: {e}", index + 2);
                std::process::exit(1)
            }
        };
        let timestamp = record.state.timestamp.0;
        if let Some(previous) = previous_timestamp {
            if timestamp <= previous {
                eprintln!(
                    "CSV replay timestamps are not strictly increasing at row {}",
                    index + 2
                );
                std::process::exit(1);
            }
        }
        previous_timestamp = Some(timestamp);
        if record.command_accepted {
            accepted += 1;
        }
        if verbose {
            println!(
                "REPLAY frame={} timestamp_ns={} position=({:.3},{:.3},{:.3}) velocity=({:.3},{:.3},{:.3}) accepted={}",
                rows,
                timestamp,
                record.state.pose.position_m.x,
                record.state.pose.position_m.y,
                record.state.pose.position_m.z,
                record.state.linear_velocity_m_s.x,
                record.state.linear_velocity_m_s.y,
                record.state.linear_velocity_m_s.z,
                record.command_accepted
            );
        }
        rows += 1;
    }
    if rows == 0 {
        eprintln!("CSV replay contains no telemetry records");
        std::process::exit(1);
    }
    let rejected = rows.saturating_sub(accepted);
    let first_timestamp = content
        .lines()
        .nth(1)
        .and_then(|line| parse_csv_telemetry_record(line).ok())
        .map(|record| record.state.timestamp.0);
    let last_timestamp = previous_timestamp;
    println!(
        "PASS: chronological CSV replay validated; rows={rows}; accepted_commands={accepted}; rejected_commands={rejected}; first_timestamp_ns={}; last_timestamp_ns={}; detail={}; source={path}",
        first_timestamp.unwrap_or(0),
        last_timestamp.unwrap_or(0),
        if verbose { "per-frame" } else { "summary-only" }
    );
}

fn parse_replay_speed(text: &str) -> Result<f64, String> {
    let speed = text
        .parse::<f64>()
        .map_err(|_| "expected a numeric multiplier".to_string())?;
    if !speed.is_finite() || !(0.001..=1000.0).contains(&speed) {
        return Err("speed must be finite and between 0.001 and 1000 inclusive".to_string());
    }
    Ok(speed)
}

fn run_replay_csv_paced(path: &str, speed: f64) {
    let content = match std::fs::read_to_string(path) {
        Ok(s) => s,
        Err(e) => {
            eprintln!("CSV read failed for {path}: {e}");
            std::process::exit(1)
        }
    };
    let mut expected_header = String::new();
    if write_csv_header(&mut expected_header).is_err() {
        eprintln!("CSV header generation failed");
        std::process::exit(1)
    }
    let mut lines = content.lines();
    if lines.next() != Some(expected_header.trim_end()) {
        eprintln!("CSV header does not match Constantine telemetry schema");
        std::process::exit(1)
    }
    let mut previous_timestamp: Option<u64> = None;
    let mut rows = 0_u64;
    let mut accepted = 0_u64;
    println!("Paced CSV replay started; speed_multiplier={speed:.3}");
    for (index, line) in lines.enumerate() {
        let record = match parse_csv_telemetry_record(line) {
            Ok(r) => r,
            Err(e) => {
                eprintln!("CSV replay row {} invalid: {e}", index + 2);
                std::process::exit(1)
            }
        };
        let timestamp = record.state.timestamp.0;
        if let Some(previous) = previous_timestamp {
            if timestamp <= previous {
                eprintln!(
                    "CSV replay timestamps are not strictly increasing at row {}",
                    index + 2
                );
                std::process::exit(1)
            }
            let elapsed_ns = timestamp - previous;
            let delay_seconds = (elapsed_ns as f64 / 1_000_000_000.0) / speed;
            std::thread::sleep(std::time::Duration::from_secs_f64(delay_seconds));
        }
        previous_timestamp = Some(timestamp);
        if record.command_accepted {
            accepted += 1;
        }
        println!(
            "REPLAY frame={} timestamp_ns={} position=({:.3},{:.3},{:.3}) velocity=({:.3},{:.3},{:.3}) accepted={}",
            rows,
            timestamp,
            record.state.pose.position_m.x,
            record.state.pose.position_m.y,
            record.state.pose.position_m.z,
            record.state.linear_velocity_m_s.x,
            record.state.linear_velocity_m_s.y,
            record.state.linear_velocity_m_s.z,
            record.command_accepted
        );
        rows += 1;
    }
    if rows == 0 {
        eprintln!("CSV replay contains no telemetry records");
        std::process::exit(1)
    }
    println!(
        "PASS: paced chronological CSV replay completed; rows={rows}; accepted_commands={accepted}; speed_multiplier={speed:.3}; source={path}"
    );
}

fn run_swarm_demo() {
    let offsets = [
        Vec3::ZERO,
        Vec3::new(-1.0, 0.0, 0.0),
        Vec3::new(0.0, -1.0, 0.0),
        Vec3::new(-1.0, -1.0, 0.0),
    ];
    let mut sim =
        match FormationSimulation::new(offsets, offsets, Vec3::new(4.0, 3.0, 1.0), 1.0, 0.75) {
            Ok(s) => s,
            Err(e) => {
                eprintln!("Swarm scenario initialization failed: {e:?}");
                std::process::exit(1)
            }
        };
    println!("Constantine four-agent formation demo — deterministic kinematic simulation only");
    for step in 0..500 {
        if let Err(e) = sim.step(0.02) {
            eprintln!("Swarm step failed at {step}: {e:?}");
            std::process::exit(1);
        }
        if step % 50 == 0 {
            let leader = sim.agents()[0].position_m;
            println!(
                "t={:.2}s leader=({:.2},{:.2},{:.2}) max_speed=1.0m/s",
                sim.elapsed_s(),
                leader.x,
                leader.y,
                leader.z
            );
        }
    }
    if !sim.all_converged(0.03) {
        eprintln!(
            "Formation convergence check failed; leader_error={:.3}m",
            sim.leader_distance_to_target_m()
        );
        std::process::exit(1);
    }
    for i in 0..sim.count() {
        println!(
            "agent={i} position=({:.3},{:.3},{:.3}) formation_error={:.4}m",
            sim.agents()[i].position_m.x,
            sim.agents()[i].position_m.y,
            sim.agents()[i].position_m.z,
            sim.formation_error_m(i).unwrap_or(f32::NAN)
        );
    }
    println!(
        "PASS: bounded formation simulation converged; collision separation monitored each step."
    );
}

fn run_trajectory_demo() {
    let target = Vec3::new(2.0, -1.0, 3.0);
    let trajectory = match QuinticTrajectory3::new(
        Vec3::ZERO,
        Vec3::ZERO,
        Vec3::ZERO,
        target,
        Vec3::ZERO,
        Vec3::ZERO,
        2.0,
    ) {
        Ok(t) => t,
        Err(e) => {
            eprintln!("Trajectory construction failed: {e:?}");
            std::process::exit(1)
        }
    };
    println!("Constantine quintic XYZ trajectory demo — software sample only");
    for t in [0.0_f32, 0.5, 1.0, 1.5, 2.0] {
        match trajectory.sample(t) {
            Ok(s) => println!(
                "t={t:.2}s p=({:.3},{:.3},{:.3}) v=({:.3},{:.3},{:.3}) a=({:.3},{:.3},{:.3})",
                s.position_m.x,
                s.position_m.y,
                s.position_m.z,
                s.velocity_m_s.x,
                s.velocity_m_s.y,
                s.velocity_m_s.z,
                s.acceleration_m_s2.x,
                s.acceleration_m_s2.y,
                s.acceleration_m_s2.z
            ),
            Err(e) => {
                eprintln!("Trajectory sampling failed: {e:?}");
                std::process::exit(1)
            }
        }
    }
    let end = trajectory
        .sample(trajectory.duration_s())
        .unwrap_or_else(|e| {
            eprintln!("Endpoint sample failed: {e:?}");
            std::process::exit(1)
        });
    let position_error = (end.position_m.x - target.x).abs()
        + (end.position_m.y - target.y).abs()
        + (end.position_m.z - target.z).abs();
    let velocity_norm = (end.velocity_m_s.x * end.velocity_m_s.x
        + end.velocity_m_s.y * end.velocity_m_s.y
        + end.velocity_m_s.z * end.velocity_m_s.z)
        .sqrt();
    if position_error > 1.0e-3 || velocity_norm > 1.0e-3 {
        eprintln!("Trajectory endpoint contract failed");
        std::process::exit(1);
    }
    println!("PASS: quintic trajectory endpoint constraints reproduced.");
}

fn run_demo() {
    run_demo_with_export(None);
}

fn run_demo_with_export(export_path: Option<&str>) {
    let cfg = match parse_demo_config(SIM_PROFILE) {
        Ok(c) => c,
        Err(e) => {
            eprintln!("Simulation config invalid: {e}");
            std::process::exit(1);
        }
    };
    const W: usize = 16;
    const H: usize = 12;
    let mut map = OccupancyGrid::<W, H>::new();
    for y in 2..10 {
        if y != 6 {
            let _ = map.set(Cell::new(7, y), true);
        }
    }
    let start = Cell::new(1, 1);
    let goal = Cell::new(14, 10);
    let (path, n) = match map.astar::<{ W * H }>(start, goal) {
        Ok(p) => p,
        Err(e) => {
            eprintln!("Planner failed: {e:?}");
            std::process::exit(1)
        }
    };
    let (smoothed, smooth_n) = match map.smooth_path(&path, n) {
        Ok(p) => p,
        Err(e) => {
            eprintln!("Path smoothing failed: {e:?}");
            std::process::exit(1)
        }
    };
    println!("Constantine deterministic UGV demo — simulation only (embedded TOML profile)");
    println!(
        "Grid {W}x{H}; A* nodes={n}; line-of-sight waypoints={smooth_n}; start=({},{}); goal=({},{})",
        start.x, start.y, goal.x, goal.y
    );
    let mut vehicle = SimUgv::new(start.x as f32, start.y as f32, 0.0);
    if !vehicle.set_acceleration_limits(
        cfg.max_linear_acceleration_m_s2,
        cfg.max_angular_acceleration_rad_s2,
    ) {
        eprintln!("Simulation acceleration limits invalid");
        std::process::exit(1);
    }
    let mut telemetry = TelemetryRing::<1024>::new();
    let imu_heartbeat = HeartbeatMonitor::new(cfg.max_state_age_ns);
    let lidar_heartbeat = HeartbeatMonitor::new(cfg.max_state_age_ns);
    let gnss_heartbeat = HeartbeatMonitor::new(cfg.max_state_age_ns);
    let mut odometry_heartbeat = HeartbeatMonitor::new(cfg.max_state_age_ns);
    let mut command_router = SafeCommandRouter::new();
    // Simulation operator acknowledgement only; real systems require a deliberate
    // vehicle-specific safety reset flow before any actuator can be enabled.
    if command_router.acknowledge_stop(true, true).is_err() {
        eprintln!("Safety latch acknowledgement failed");
        std::process::exit(1);
    }
    let dt = cfg.control_period_s;
    let mut steps = 0_u32;
    for waypoint in smoothed.iter().take(smooth_n).skip(1) {
        let target = Vec3::new(waypoint.x as f32, waypoint.y as f32, 0.0);
        let mut reached = false;
        for _ in 0..1000 {
            let cmd = ugv_velocity_controller_with_gains(
                target,
                Vec3::new(vehicle.x, vehicle.y, 0.0),
                0.0,
                vehicle.yaw,
                cfg.max_linear_velocity_m_s,
                cfg.max_angular_velocity_rad_s,
                UgvControllerGains {
                    linear: cfg.linear_gain,
                    heading: cfg.heading_gain,
                    yaw_hold: cfg.yaw_hold_gain,
                },
            );
            let state = vehicle.state();
            let setpoint = ControlSetpoint {
                timestamp: TimestampNs(state.timestamp.0),
                mode: ControlMode::Velocity,
                velocity_m_s: Vec3::new(cmd.linear_m_s, 0.0, 0.0),
                yaw_rad: 0.0,
                yaw_rate_rad_s: cmd.angular_rad_s,
                ..ControlSetpoint::default()
            };
            if odometry_heartbeat.record(state.timestamp.0).is_err() {
                eprintln!("Odometry heartbeat rejected");
                std::process::exit(1);
            }
            let sensor_health = SensorHealthSnapshot::from_monitors(
                state.timestamp.0,
                &imu_heartbeat,
                &lidar_heartbeat,
                &gnss_heartbeat,
                &odometry_heartbeat,
            );
            match command_router.route(
                &state,
                setpoint,
                state.timestamp.0,
                SafetyLimits {
                    max_abs_velocity_m_s: cfg.max_linear_velocity_m_s,
                    max_abs_yaw_rate_rad_s: cfg.max_angular_velocity_rad_s,
                    max_command_age_ns: cfg.max_command_age_ns,
                    max_state_age_ns: cfg.max_state_age_ns,
                },
                sensor_health,
                SensorRequirements::simulation(),
            ) {
                Ok(RouteOutcome::Accepted(_)) => {}
                _ => {
                    eprintln!("Safety router refused simulated command");
                    std::process::exit(1);
                }
            }
            if !vehicle.step(cmd, dt) {
                eprintln!("Plant step invalid");
                std::process::exit(1);
            }
            if telemetry
                .push(TelemetryRecord {
                    state: vehicle.state(),
                    command: setpoint,
                    command_accepted: true,
                })
                .is_err()
            {
                eprintln!("Telemetry ring unavailable");
                std::process::exit(1);
            }
            steps += 1;
            let dx = target.x - vehicle.x;
            let dy = target.y - vehicle.y;
            if (dx * dx + dy * dy).sqrt() < cfg.waypoint_tolerance_m {
                reached = true;
                break;
            }
        }
        if !reached {
            eprintln!(
                "Waypoint convergence timeout at ({:.2},{:.2})",
                target.x, target.y
            );
            std::process::exit(1);
        }
    }
    // End the demo with a controlled stop rather than leaving nonzero simulated
    // velocity at the final waypoint.
    for _ in 0..100 {
        if vehicle.linear_velocity_m_s.abs() < 1.0e-3
            && vehicle.angular_velocity_rad_s.abs() < 1.0e-3
        {
            break;
        }
        let state = vehicle.state();
        let neutral = ControlSetpoint {
            timestamp: TimestampNs(state.timestamp.0),
            mode: ControlMode::Velocity,
            velocity_m_s: Vec3::ZERO,
            yaw_rad: 0.0,
            yaw_rate_rad_s: 0.0,
            ..ControlSetpoint::default()
        };
        if odometry_heartbeat.record(state.timestamp.0).is_err() {
            eprintln!("Odometry heartbeat rejected during braking");
            std::process::exit(1);
        }
        let sensor_health = SensorHealthSnapshot::from_monitors(
            state.timestamp.0,
            &imu_heartbeat,
            &lidar_heartbeat,
            &gnss_heartbeat,
            &odometry_heartbeat,
        );
        match command_router.route(
            &state,
            neutral,
            state.timestamp.0,
            SafetyLimits {
                max_abs_velocity_m_s: cfg.max_linear_velocity_m_s,
                max_abs_yaw_rate_rad_s: cfg.max_angular_velocity_rad_s,
                max_command_age_ns: cfg.max_command_age_ns,
                max_state_age_ns: cfg.max_state_age_ns,
            },
            sensor_health,
            SensorRequirements::simulation(),
        ) {
            Ok(RouteOutcome::Accepted(_)) => {}
            _ => {
                eprintln!("Safety router refused final neutral command");
                std::process::exit(1);
            }
        }
        if !vehicle.step(
            Twist2 {
                linear_m_s: 0.0,
                angular_rad_s: 0.0,
            },
            dt,
        ) {
            eprintln!("Plant final deceleration step invalid");
            std::process::exit(1);
        }
        if telemetry
            .push(TelemetryRecord {
                state: vehicle.state(),
                command: neutral,
                command_accepted: true,
            })
            .is_err()
        {
            eprintln!("Telemetry ring unavailable during final stop");
            std::process::exit(1);
        }
        steps += 1;
    }
    let dx = goal.x as f32 - vehicle.x;
    let dy = goal.y as f32 - vehicle.y;
    let error = (dx * dx + dy * dy).sqrt();
    println!(
        "steps={steps}; final=({:.3},{:.3}); endpoint error={:.3} grid units; stopped speed={:.4} m/s",
        vehicle.x,
        vehicle.y,
        error,
        vehicle.linear_velocity_m_s.abs()
    );
    println!(
        "telemetry retained={}; overwritten={}",
        telemetry.len(),
        telemetry.dropped()
    );
    if error > cfg.waypoint_tolerance_m {
        eprintln!("Demo endpoint exceeds configured waypoint tolerance");
        std::process::exit(1);
    }
    if let Some(path) = export_path {
        let mut csv = String::new();
        if write_csv_header(&mut csv).is_err() {
            eprintln!("CSV header formatting failed");
            std::process::exit(1);
        }
        for index in 0..telemetry.len() {
            let Some(record) = telemetry.get(index) else {
                eprintln!("Telemetry ring row missing during CSV export");
                std::process::exit(1);
            };
            if write_csv_record(&mut csv, record).is_err() {
                eprintln!("CSV row formatting failed");
                std::process::exit(1);
            }
        }
        if let Err(e) = std::fs::write(path, csv) {
            eprintln!("CSV export failed for {path}: {e}");
            std::process::exit(1);
        }
        println!("CSV telemetry exported: {path}; rows={}", telemetry.len());
    }
    println!("PASS: path search and bounded differential-drive plant completed.");
}

#[cfg(test)]
mod config_tests {
    use super::*;

    #[test]
    fn replay_speed_accepts_bounded_finite_multipliers() {
        assert_eq!(parse_replay_speed("1").unwrap(), 1.0);
        assert_eq!(parse_replay_speed("0.001").unwrap(), 0.001);
        assert_eq!(parse_replay_speed("1000").unwrap(), 1000.0);
    }

    #[test]
    fn replay_speed_rejects_nonfinite_nonpositive_and_out_of_range_values() {
        for input in ["NaN", "inf", "0", "-1", "0.0009", "1001", "fast"] {
            assert!(parse_replay_speed(input).is_err(), "accepted {input}");
        }
    }

    #[test]
    fn embedded_profile_parses_and_enforces_acknowledgement() {
        let cfg = parse_demo_config(SIM_PROFILE).unwrap();
        assert!((cfg.max_linear_velocity_m_s - 0.6).abs() < 1.0e-6);
        assert!((cfg.control_period_s - 0.05).abs() < 1.0e-6);
        assert_eq!(cfg.max_command_age_ns, 100_000_000);
        assert!((cfg.max_linear_acceleration_m_s2 - 1.5).abs() < 1.0e-6);
        assert!((cfg.waypoint_tolerance_m - 0.15).abs() < 1.0e-6);
    }

    #[test]
    fn profile_without_manual_ack_is_rejected() {
        let altered = SIM_PROFILE.replace(
            "manual_ack_required_to_clear = true",
            "manual_ack_required_to_clear = false",
        );
        assert!(parse_demo_config(&altered).is_err());
    }

    #[test]
    fn csv_record_parser_roundtrips_typed_telemetry() {
        let original = TelemetryRecord {
            state: VehicleState {
                timestamp: TimestampNs(100),
                state_valid: true,
                pose: Pose3 {
                    position_m: Vec3::new(1.0, 2.0, 3.0),
                    orientation: Quaternion::IDENTITY,
                },
                linear_velocity_m_s: Vec3::new(0.1, 0.2, 0.3),
                angular_velocity_rad_s: Vec3::new(0.0, 0.0, 0.4),
            },
            command: ControlSetpoint {
                timestamp: TimestampNs(99),
                mode: ControlMode::Velocity,
                velocity_m_s: Vec3::new(0.5, 0.0, 0.0),
                yaw_rad: 0.2,
                yaw_rate_rad_s: 0.3,
                ..ControlSetpoint::default()
            },
            command_accepted: true,
        };
        let mut row = String::new();
        write_csv_record(&mut row, original).unwrap();
        assert_eq!(
            parse_csv_telemetry_record(row.trim_end()).unwrap(),
            original
        );
    }

    #[test]
    fn csv_record_parser_rejects_wrong_column_count() {
        assert!(parse_csv_telemetry_record("1,2,3").is_err());
    }

    #[test]
    fn csv_record_parser_rejects_unknown_mode() {
        let original = TelemetryRecord {
            state: VehicleState::default(),
            command: ControlSetpoint::default(),
            command_accepted: false,
        };
        let mut row = String::new();
        write_csv_record(&mut row, original).unwrap();
        let mut fields: Vec<&str> = row.trim_end().split(',').collect();
        fields[16] = "9";
        assert!(parse_csv_telemetry_record(&fields.join(",")).is_err());
    }

    #[test]
    fn csv_record_parser_rejects_non_finite_numeric_values() {
        let original = TelemetryRecord {
            state: VehicleState::default(),
            command: ControlSetpoint::default(),
            command_accepted: false,
        };
        let mut row = String::new();
        write_csv_record(&mut row, original).unwrap();
        let mut fields: Vec<&str> = row.trim_end().split(',').collect();
        fields[3] = "NaN";
        assert!(parse_csv_telemetry_record(&fields.join(",")).is_err());
        fields[3] = "inf";
        assert!(parse_csv_telemetry_record(&fields.join(",")).is_err());
    }

    #[test]
    fn csv_record_parser_rejects_invalid_boolean_fields() {
        let original = TelemetryRecord {
            state: VehicleState::default(),
            command: ControlSetpoint::default(),
            command_accepted: false,
        };
        let mut row = String::new();
        write_csv_record(&mut row, original).unwrap();
        let mut fields: Vec<&str> = row.trim_end().split(',').collect();
        fields[2] = "yes";
        assert!(parse_csv_telemetry_record(&fields.join(",")).is_err());
        fields[2] = "false";
        fields[25] = "maybe";
        assert!(parse_csv_telemetry_record(&fields.join(",")).is_err());
    }

    #[test]
    fn csv_record_parser_rejects_invalid_timestamp_fields() {
        let original = TelemetryRecord {
            state: VehicleState::default(),
            command: ControlSetpoint::default(),
            command_accepted: false,
        };
        let mut row = String::new();
        write_csv_record(&mut row, original).unwrap();
        let mut fields: Vec<&str> = row.trim_end().split(',').collect();
        fields[0] = "-1";
        assert!(parse_csv_telemetry_record(&fields.join(",")).is_err());
        fields[0] = "1";
        fields[1] = "not-a-timestamp";
        assert!(parse_csv_telemetry_record(&fields.join(",")).is_err());
    }
}

#![no_std]
//! Integrated, bounded autonomy supervisor for the Constantine 0.9 stack.
//!
//! This crate composes the existing spatial, localization, health and safety
//! primitives. It deliberately does not claim globally consistent 6-DoF SLAM,
//! semantic perception, board-specific drivers, or hard-real-time guarantees.
//! Acceleration passed to `ingest_imu` must already be gravity-compensated and
//! expressed in the world frame. Orientation is supplied by the caller.

use constantine_adapters::{RouteOutcome, RouterError, SafeCommandRouter};
use constantine_health::{
    HeartbeatError, HeartbeatMonitor, SensorHealthSnapshot, SensorRequirements,
};
use constantine_safety::SafetyLimits;
use constantine_spatial::{
    DynamicObstacleTracker, FilterConfig, FilterStats, LidarInertialOdometry, ObstacleTrack,
    PointCloud, PoseTransform, SpatialError, VoxelCoord, VoxelMap, VoxelPath, plan_3d, preprocess,
    validate_path,
};
use constantine_types::{ControlSetpoint, Quaternion, TimestampNs, Vec3, VehicleState};

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum AutonomyError {
    InvalidConfiguration,
    Spatial(SpatialError),
    NonMonotonicTimestamp,
    SensorHeartbeat(HeartbeatError),
    SensorNotReady,
    UnsafePath,
}

impl From<SpatialError> for AutonomyError {
    fn from(value: SpatialError) -> Self {
        Self::Spatial(value)
    }
}
impl From<HeartbeatError> for AutonomyError {
    fn from(value: HeartbeatError) -> Self {
        Self::SensorHeartbeat(value)
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AutonomyConfig {
    pub lidar_filter: FilterConfig,
    pub imu_timeout_ns: u64,
    pub lidar_timeout_ns: u64,
    pub gnss_timeout_ns: u64,
    pub wheel_timeout_ns: u64,
    pub max_imu_dt_s: f32,
    pub scan_correction_gain: f32,
    pub max_scan_correction_m: f32,
    pub obstacle_association_m: f32,
    pub obstacle_stale_ns: u64,
    pub obstacle_max_speed_m_s: f32,
    pub dynamic_prediction_horizon_s: f32,
    pub path_inflation_cells: usize,
}

impl Default for AutonomyConfig {
    fn default() -> Self {
        Self {
            lidar_filter: FilterConfig::default(),
            imu_timeout_ns: 100_000_000,
            lidar_timeout_ns: 500_000_000,
            gnss_timeout_ns: 2_000_000_000,
            wheel_timeout_ns: 250_000_000,
            max_imu_dt_s: 0.05,
            scan_correction_gain: 0.25,
            max_scan_correction_m: 1.0,
            obstacle_association_m: 1.0,
            obstacle_stale_ns: 1_000_000_000,
            obstacle_max_speed_m_s: 8.0,
            dynamic_prediction_horizon_s: 0.5,
            path_inflation_cells: 1,
        }
    }
}

impl AutonomyConfig {
    pub fn validate(self) -> Result<Self, AutonomyError> {
        let f = self.lidar_filter;
        if !f.min_range_m.is_finite()
            || !f.max_range_m.is_finite()
            || !f.min_intensity.is_finite()
            || !f.voxel_size_m.is_finite()
            || f.min_range_m < 0.0
            || f.max_range_m <= f.min_range_m
            || f.voxel_size_m <= 0.0
            || self.imu_timeout_ns == 0
            || self.lidar_timeout_ns == 0
            || self.gnss_timeout_ns == 0
            || self.wheel_timeout_ns == 0
            || !self.max_imu_dt_s.is_finite()
            || self.max_imu_dt_s <= 0.0
            || !self.scan_correction_gain.is_finite()
            || !(0.0..=1.0).contains(&self.scan_correction_gain)
            || !self.max_scan_correction_m.is_finite()
            || self.max_scan_correction_m <= 0.0
            || !self.obstacle_association_m.is_finite()
            || self.obstacle_association_m <= 0.0
            || self.obstacle_stale_ns == 0
            || !self.obstacle_max_speed_m_s.is_finite()
            || self.obstacle_max_speed_m_s <= 0.0
            || !self.dynamic_prediction_horizon_s.is_finite()
            || self.dynamic_prediction_horizon_s < 0.0
        {
            return Err(AutonomyError::InvalidConfiguration);
        }
        Ok(self)
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FrameReport {
    pub timestamp: TimestampNs,
    pub filter: FilterStats,
    pub integrated_points: usize,
    pub pose: PoseTransform,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct AutonomyStatus {
    pub timestamp: TimestampNs,
    pub position_m: Vec3,
    pub velocity_m_s: Vec3,
    pub scan_corrections: u32,
    pub active_obstacles: usize,
    pub stop_latched: bool,
    pub lidar_frames: u64,
    pub imu_samples: u64,
}

/// The single integrated autonomy coordinator. All large storage remains
/// statically bounded by the caller-selected const capacities.
pub struct AutonomyStack<const MAP_CELLS: usize, const TRACKS: usize> {
    config: AutonomyConfig,
    map: VoxelMap<MAP_CELLS>,
    obstacles: DynamicObstacleTracker<TRACKS>,
    localization: LidarInertialOdometry,
    imu_heartbeat: HeartbeatMonitor,
    lidar_heartbeat: HeartbeatMonitor,
    gnss_heartbeat: HeartbeatMonitor,
    wheel_heartbeat: HeartbeatMonitor,
    command_router: SafeCommandRouter,
    last_lidar_ns: Option<u64>,
    imu_samples: u64,
    lidar_frames: u64,
}

impl<const MAP_CELLS: usize, const TRACKS: usize> AutonomyStack<MAP_CELLS, TRACKS> {
    pub fn new(
        map_origin_m: Vec3,
        map_resolution_m: f32,
        map_dims: [usize; 3],
        initial_timestamp: TimestampNs,
        initial_position_m: Vec3,
        config: AutonomyConfig,
    ) -> Result<Self, AutonomyError> {
        let config = config.validate()?;
        Ok(Self {
            config,
            map: VoxelMap::new(map_origin_m, map_resolution_m, map_dims)?,
            obstacles: DynamicObstacleTracker::new(
                config.obstacle_association_m,
                config.obstacle_stale_ns,
                config.obstacle_max_speed_m_s,
            )?,
            localization: LidarInertialOdometry::new(
                initial_timestamp,
                initial_position_m,
                config.max_imu_dt_s,
                config.scan_correction_gain,
                config.max_scan_correction_m,
            )?,
            imu_heartbeat: HeartbeatMonitor::new(config.imu_timeout_ns),
            lidar_heartbeat: HeartbeatMonitor::new(config.lidar_timeout_ns),
            gnss_heartbeat: HeartbeatMonitor::new(config.gnss_timeout_ns),
            wheel_heartbeat: HeartbeatMonitor::new(config.wheel_timeout_ns),
            command_router: SafeCommandRouter::new(),
            last_lidar_ns: None,
            imu_samples: 0,
            lidar_frames: 0,
        })
    }

    pub fn acknowledge_startup_stop(
        &mut self,
        state_valid: bool,
        manual_acknowledgement: bool,
    ) -> Result<(), RouterError> {
        self.command_router
            .acknowledge_stop(state_valid, manual_acknowledgement)
    }

    pub fn engage_emergency_stop(&mut self) {
        self.command_router.engage_stop();
    }

    pub const fn stop_is_latched(&self) -> bool {
        self.command_router.stop_is_engaged()
    }

    /// Acceleration must be world-frame and gravity compensated. The caller
    /// must not feed raw body-frame accelerometer values into this integrator.
    pub fn ingest_imu(
        &mut self,
        timestamp: TimestampNs,
        acceleration_world_m_s2: Vec3,
    ) -> Result<(), AutonomyError> {
        self.localization
            .predict_imu(timestamp, acceleration_world_m_s2)?;
        self.imu_heartbeat.record(timestamp.0)?;
        self.imu_samples = self.imu_samples.saturating_add(1);
        Ok(())
    }

    /// Ingest a timestamped LiDAR frame. The supplied orientation must be a
    /// calibrated, unit quaternion from the caller's attitude estimator.
    pub fn ingest_lidar<const RAW: usize, const FILTERED: usize>(
        &mut self,
        cloud: &PointCloud<RAW>,
        orientation_world_from_sensor: Quaternion,
    ) -> Result<FrameReport, AutonomyError> {
        let timestamp = cloud.timestamp();
        if let Some(last) = self.last_lidar_ns {
            if timestamp.0 <= last {
                return Err(AutonomyError::NonMonotonicTimestamp);
            }
        }
        let qn = orientation_world_from_sensor.norm_squared();
        if !orientation_world_from_sensor.is_finite()
            || !qn.is_finite()
            || (qn - 1.0).abs() > 1.0e-3
        {
            return Err(AutonomyError::InvalidConfiguration);
        }
        let (filtered, stats) = preprocess::<RAW, FILTERED>(cloud, self.config.lidar_filter)?;
        let position = self.localization.current().position_m;
        let pose = PoseTransform {
            translation_m: position,
            orientation: orientation_world_from_sensor,
        };
        let integrated = self.map.integrate_cloud(position, &filtered, pose)?;
        self.lidar_heartbeat.record(timestamp.0)?;
        self.last_lidar_ns = Some(timestamp.0);
        self.lidar_frames = self.lidar_frames.saturating_add(1);
        Ok(FrameReport {
            timestamp,
            filter: stats,
            integrated_points: integrated,
            pose,
        })
    }

    /// Feed detections from a real or simulated object detector. This crate
    /// does not infer semantic object classes from raw points.
    pub fn update_obstacles(
        &mut self,
        timestamp: TimestampNs,
        detections_world_m: &[Vec3],
        radius_m: f32,
    ) -> Result<usize, AutonomyError> {
        self.obstacles
            .update(timestamp, detections_world_m, radius_m)?;
        self.obstacles.expire(timestamp);
        Ok(self
            .obstacles
            .tracks()
            .iter()
            .filter(|track| track.active)
            .count())
    }

    pub fn record_gnss_heartbeat(&mut self, timestamp: TimestampNs) -> Result<(), AutonomyError> {
        self.gnss_heartbeat.record(timestamp.0)?;
        Ok(())
    }

    pub fn record_wheel_odometry_heartbeat(
        &mut self,
        timestamp: TimestampNs,
    ) -> Result<(), AutonomyError> {
        self.wheel_heartbeat.record(timestamp.0)?;
        Ok(())
    }

    pub fn sensor_health(&self, now: TimestampNs) -> SensorHealthSnapshot {
        SensorHealthSnapshot::from_monitors(
            now.0,
            &self.imu_heartbeat,
            &self.lidar_heartbeat,
            &self.gnss_heartbeat,
            &self.wheel_heartbeat,
        )
    }

    pub fn plan(
        &mut self,
        now: TimestampNs,
        start: VoxelCoord,
        goal: VoxelCoord,
    ) -> Result<VoxelPath<MAP_CELLS>, AutonomyError> {
        self.obstacles.expire(now);
        // Apply dynamic tracks to a temporary map snapshot. This prevents
        // predicted moving-obstacle cells from becoming permanent static
        // occupancy after a track expires or moves away.
        let mut planning_map = self.map;
        planning_map.mark_dynamic_obstacles(
            self.obstacles.tracks(),
            self.config.dynamic_prediction_horizon_s,
        )?;
        let path = plan_3d(&planning_map, start, goal, self.config.path_inflation_cells)?;
        if !validate_path(&planning_map, &path, self.config.path_inflation_cells) {
            return Err(AutonomyError::UnsafePath);
        }
        Ok(path)
    }

    pub fn route_command(
        &mut self,
        state: &VehicleState,
        command: ControlSetpoint,
        now: TimestampNs,
        limits: SafetyLimits,
        requirements: SensorRequirements,
    ) -> Result<RouteOutcome, RouterError> {
        let health = self.sensor_health(now);
        self.command_router
            .route(state, command, now.0, limits, health, requirements)
    }

    pub fn map(&self) -> &VoxelMap<MAP_CELLS> {
        &self.map
    }
    pub fn map_mut(&mut self) -> &mut VoxelMap<MAP_CELLS> {
        &mut self.map
    }
    pub fn obstacle_tracks(&self) -> &[ObstacleTrack] {
        self.obstacles.tracks()
    }

    pub fn status(&self, now: TimestampNs) -> AutonomyStatus {
        let state = self.localization.current();
        let active = self.obstacles.tracks().iter().filter(|t| t.active).count();
        AutonomyStatus {
            timestamp: now,
            position_m: state.position_m,
            velocity_m_s: state.velocity_m_s,
            scan_corrections: state.scan_corrections,
            active_obstacles: active,
            stop_latched: self.stop_is_latched(),
            lidar_frames: self.lidar_frames,
            imu_samples: self.imu_samples,
        }
    }

    pub fn config(&self) -> AutonomyConfig {
        self.config
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use constantine_spatial::{CellState, FilterConfig};
    use constantine_types::{ControlMode, LidarPoint, Pose3};

    fn point(x: f32, y: f32, z: f32) -> LidarPoint {
        LidarPoint {
            position_m: Vec3::new(x, y, z),
            intensity: 1.0,
        }
    }

    fn stack() -> AutonomyStack<125, 4> {
        let config = AutonomyConfig {
            lidar_filter: FilterConfig {
                min_range_m: 0.01,
                max_range_m: 20.0,
                min_intensity: 0.0,
                voxel_size_m: 0.01,
            },
            path_inflation_cells: 0,
            ..AutonomyConfig::default()
        };
        AutonomyStack::new(
            Vec3::ZERO,
            1.0,
            [5, 5, 5],
            TimestampNs(1_000_000_000),
            Vec3::new(0.5, 0.5, 0.5),
            config,
        )
        .unwrap()
    }

    #[test]
    fn config_rejects_zero_timeout_and_invalid_filter() {
        assert_eq!(
            AutonomyConfig {
                imu_timeout_ns: 0,
                ..AutonomyConfig::default()
            }
            .validate(),
            Err(AutonomyError::InvalidConfiguration)
        );
        assert_eq!(
            AutonomyConfig {
                lidar_filter: FilterConfig {
                    voxel_size_m: 0.0,
                    ..FilterConfig::default()
                },
                ..AutonomyConfig::default()
            }
            .validate(),
            Err(AutonomyError::InvalidConfiguration)
        );
    }

    #[test]
    fn startup_is_fail_closed_and_requires_manual_ack() {
        let mut s = stack();
        assert!(s.stop_is_latched());
        assert!(s.acknowledge_startup_stop(true, false).is_err());
        assert!(s.stop_is_latched());
        s.acknowledge_startup_stop(true, true).unwrap();
        assert!(!s.stop_is_latched());
    }

    #[test]
    fn imu_timestamp_and_acceleration_are_validated() {
        let mut s = stack();
        assert!(
            s.ingest_imu(TimestampNs(1_020_000_000), Vec3::new(1.0, 0.0, 0.0))
                .is_ok()
        );
        assert_eq!(
            s.ingest_imu(TimestampNs(1_010_000_000), Vec3::ZERO),
            Err(AutonomyError::Spatial(SpatialError::NonMonotonicTimestamp))
        );
        assert_eq!(
            s.ingest_imu(TimestampNs(1_040_000_000), Vec3::new(f32::NAN, 0.0, 0.0)),
            Err(AutonomyError::Spatial(SpatialError::InvalidPoint))
        );
    }

    #[test]
    fn lidar_frame_is_filtered_integrated_and_timestamped() {
        let mut s = stack();
        let mut cloud = PointCloud::<3>::new(TimestampNs(1_100_000_000));
        cloud.push(point(2.5, 0.5, 0.5)).unwrap();
        cloud.push(point(3.5, 0.5, 0.5)).unwrap();
        cloud.push(point(0.0, 0.0, 0.0)).unwrap();
        let report = s
            .ingest_lidar::<3, 3>(&cloud, Quaternion::IDENTITY)
            .unwrap();
        assert_eq!(report.filter.input_points, 3);
        assert_eq!(report.filter.output_points, 2);
        assert_eq!(report.integrated_points, 2);
        assert_eq!(s.status(TimestampNs(1_100_000_000)).lidar_frames, 1);
    }

    #[test]
    fn lidar_rejects_nonmonotonic_frames() {
        let mut s = stack();
        let a = PointCloud::<1>::new(TimestampNs(10));
        s.ingest_lidar::<1, 1>(&a, Quaternion::IDENTITY).unwrap();
        let b = PointCloud::<1>::new(TimestampNs(10));
        assert_eq!(
            s.ingest_lidar::<1, 1>(&b, Quaternion::IDENTITY),
            Err(AutonomyError::NonMonotonicTimestamp)
        );
    }

    #[test]
    fn lidar_rejects_nonunit_orientation() {
        let mut s = stack();
        let cloud = PointCloud::<1>::new(TimestampNs(10));
        let bad = Quaternion {
            x: 0.0,
            y: 0.0,
            z: 0.0,
            w: 2.0,
        };
        assert_eq!(
            s.ingest_lidar::<1, 1>(&cloud, bad),
            Err(AutonomyError::InvalidConfiguration)
        );
    }

    #[test]
    fn obstacle_updates_are_timestamped_and_bounded() {
        let mut s = stack();
        s.update_obstacles(TimestampNs(10), &[Vec3::new(2.0, 2.0, 2.0)], 0.3)
            .unwrap();
        s.update_obstacles(TimestampNs(20), &[Vec3::new(2.5, 2.0, 2.0)], 0.3)
            .unwrap();
        assert_eq!(s.status(TimestampNs(20)).active_obstacles, 1);
        assert!(s.obstacle_tracks()[0].velocity_m_s.x > 0.0);
    }

    #[test]
    fn obstacle_updates_reject_time_reversal() {
        let mut s = stack();
        s.update_obstacles(TimestampNs(20), &[], 0.3).unwrap();
        assert_eq!(
            s.update_obstacles(TimestampNs(19), &[], 0.3),
            Err(AutonomyError::Spatial(SpatialError::NonMonotonicTimestamp))
        );
    }

    #[test]
    fn sensor_health_starts_unavailable_and_becomes_fresh() {
        let mut s = stack();
        let before = s.sensor_health(TimestampNs(100));
        assert!(!before.all_fresh());
        s.ingest_imu(TimestampNs(1_020_000_000), Vec3::ZERO)
            .unwrap();
        let cloud = PointCloud::<1>::new(TimestampNs(1_030_000_000));
        s.ingest_lidar::<1, 1>(&cloud, Quaternion::IDENTITY)
            .unwrap();
        s.record_gnss_heartbeat(TimestampNs(1_040_000_000)).unwrap();
        s.record_wheel_odometry_heartbeat(TimestampNs(1_050_000_000))
            .unwrap();
        let health = s.sensor_health(TimestampNs(1_060_000_000));
        assert!(health.all_fresh());
    }

    #[test]
    fn emergency_stop_remains_latched_after_sensor_updates() {
        let mut s = stack();
        s.acknowledge_startup_stop(true, true).unwrap();
        s.engage_emergency_stop();
        s.ingest_imu(TimestampNs(1_020_000_000), Vec3::ZERO)
            .unwrap();
        assert!(s.stop_is_latched());
    }

    #[test]
    fn map_planning_rejects_unknown_space_and_accepts_free_corridor() {
        let mut s = stack();
        for z in 0..5 {
            for y in 0..5 {
                for x in 0..5 {
                    s.map_mut()
                        .set(VoxelCoord { x, y, z }, CellState::Free)
                        .unwrap();
                }
            }
        }
        let path = s
            .plan(
                TimestampNs(1_100),
                VoxelCoord { x: 0, y: 0, z: 0 },
                VoxelCoord { x: 4, y: 0, z: 0 },
            )
            .unwrap();
        assert_eq!(path.len, 5);
        s.map_mut()
            .set(VoxelCoord { x: 2, y: 0, z: 0 }, CellState::Occupied)
            .unwrap();
        let detour = s
            .plan(
                TimestampNs(1_100),
                VoxelCoord { x: 0, y: 0, z: 0 },
                VoxelCoord { x: 4, y: 0, z: 0 },
            )
            .unwrap();
        assert!(detour.len > 5);
        assert!(!detour.cells[..detour.len].contains(&VoxelCoord { x: 2, y: 0, z: 0 }));
    }

    #[test]
    fn dynamic_obstacles_are_overlaid_for_planning_without_mutating_static_map() {
        let mut s = stack();
        for z in 0..5 {
            for y in 0..5 {
                for x in 0..5 {
                    s.map_mut()
                        .set(VoxelCoord { x, y, z }, CellState::Free)
                        .unwrap();
                }
            }
        }
        let before = s.map().state(VoxelCoord { x: 2, y: 0, z: 0 });
        s.update_obstacles(TimestampNs(10), &[Vec3::new(2.5, 0.5, 0.5)], 0.3)
            .unwrap();
        let path = s
            .plan(
                TimestampNs(20),
                VoxelCoord { x: 0, y: 0, z: 0 },
                VoxelCoord { x: 4, y: 0, z: 0 },
            )
            .unwrap();
        assert!(path.len > 5);
        assert_eq!(s.map().state(VoxelCoord { x: 2, y: 0, z: 0 }), before);
    }

    #[test]
    fn stale_dynamic_tracks_expire_before_planning() {
        let mut s = stack();
        for z in 0..5 {
            for y in 0..5 {
                for x in 0..5 {
                    s.map_mut()
                        .set(VoxelCoord { x, y, z }, CellState::Free)
                        .unwrap();
                }
            }
        }
        s.update_obstacles(TimestampNs(10), &[Vec3::new(2.5, 0.5, 0.5)], 0.3)
            .unwrap();
        assert_eq!(s.status(TimestampNs(10)).active_obstacles, 1);
        let path = s
            .plan(
                TimestampNs(2_000_000_000),
                VoxelCoord { x: 0, y: 0, z: 0 },
                VoxelCoord { x: 4, y: 0, z: 0 },
            )
            .unwrap();
        assert_eq!(s.status(TimestampNs(2_000_000_000)).active_obstacles, 0);
        assert_eq!(path.len, 5);
    }

    #[test]
    fn command_gate_rejects_missing_required_sensor_heartbeats() {
        let mut s = stack();
        s.acknowledge_startup_stop(true, true).unwrap();
        let state = VehicleState {
            timestamp: TimestampNs(1_000),
            pose: Pose3 {
                orientation: Quaternion::IDENTITY,
                ..Pose3::default()
            },
            state_valid: true,
            ..VehicleState::default()
        };
        let command = ControlSetpoint {
            mode: ControlMode::Velocity,
            ..ControlSetpoint::default()
        };
        assert_eq!(
            s.route_command(
                &state,
                command,
                TimestampNs(2_000),
                SafetyLimits::default(),
                SensorRequirements::all_required(),
            ),
            Err(RouterError::SensorHealthRejected),
        );
    }

    #[test]
    fn command_gate_stays_closed_without_acknowledgement() {
        let mut s = stack();
        let state = VehicleState {
            timestamp: TimestampNs(1_000),
            pose: Pose3 {
                orientation: Quaternion::IDENTITY,
                ..Pose3::default()
            },
            state_valid: true,
            ..VehicleState::default()
        };
        let command = ControlSetpoint {
            mode: ControlMode::Velocity,
            ..ControlSetpoint::default()
        };
        let result = s.route_command(
            &state,
            command,
            TimestampNs(2_000),
            SafetyLimits::default(),
            SensorRequirements::simulation(),
        );
        assert_eq!(result, Err(RouterError::MotionInhibited));
    }
}

#![no_std]
//! Hardware boundary contracts and fail-closed setpoint routing.
//!
//! This crate intentionally contains no board drivers or actuator bindings.
//! A concrete adapter must be vehicle-specific, reviewed, and tested against
//! its hardware safety envelope before deployment.

use constantine_health::{SensorHealthSnapshot, SensorRequirements};
use constantine_safety::{EmergencyStopLatch, RejectReason, SafetyLimits, validate_setpoint};
use constantine_types::{
    ControlMode, ControlSetpoint, ImuSample, LidarPoint, TimestampNs, VehicleState, WheelOdometry,
};

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum AdapterError {
    SensorUnavailable,
    SensorInvalid,
    ActuatorUnavailable,
    ActuatorRejected,
}

/// Sensor abstraction boundary. Implementations must document units,
/// timestamp clock domain, calibration, and failure behavior.
pub trait ImuSource {
    fn read_imu(&mut self) -> Result<ImuSample, AdapterError>;
}

/// Streaming LiDAR boundary. Each returned point must carry a timestamp in
/// the adapter's documented monotonic clock domain. Drivers should batch
/// points into bounded frames above this low-level contract.
pub trait LidarPointSource {
    fn read_lidar_point(&mut self) -> Result<Option<(TimestampNs, LidarPoint)>, AdapterError>;
}

/// Wheel-odometry boundary for UGV adapters. Units are meters, radians,
/// meters/second and radians/second as defined by `WheelOdometry`.
pub trait WheelOdometrySource {
    fn read_wheel_odometry(&mut self) -> Result<WheelOdometry, AdapterError>;
}

/// Output boundary for vehicle-specific actuator interfaces.
/// Implementations should fail closed and provide an independent hardware
/// emergency-stop mechanism where the platform supports one.
pub trait ActuatorSink {
    fn apply_setpoint(&mut self, setpoint: ControlSetpoint) -> Result<(), AdapterError>;
    fn command_neutral(&mut self) -> Result<(), AdapterError>;
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum RouteOutcome {
    Disarmed,
    EmergencyStopLatched,
    Accepted(ControlSetpoint),
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum RouterError {
    MotionInhibited,
    SafetyRejected(RejectReason),
    SensorHealthRejected,
}

/// A software safety gate placed before any concrete actuator adapter.
/// Latch is engaged on construction; active commands are rejected until a
/// manual acknowledgement clears it using a valid state.
pub struct SafeCommandRouter {
    latch: EmergencyStopLatch,
}

impl SafeCommandRouter {
    pub const fn new() -> Self {
        Self {
            latch: EmergencyStopLatch::new(),
        }
    }

    pub const fn stop_is_engaged(&self) -> bool {
        self.latch.is_engaged()
    }

    pub fn engage_stop(&mut self) {
        self.latch.engage();
    }

    pub fn acknowledge_stop(
        &mut self,
        state_valid: bool,
        manual_ack: bool,
    ) -> Result<(), RouterError> {
        self.latch
            .clear_with_ack(state_valid, manual_ack)
            .map_err(RouterError::SafetyRejected)
    }

    pub fn route(
        &mut self,
        state: &VehicleState,
        command: ControlSetpoint,
        now_ns: u64,
        limits: SafetyLimits,
        sensor_health: SensorHealthSnapshot,
        sensor_requirements: SensorRequirements,
    ) -> Result<RouteOutcome, RouterError> {
        match command.mode {
            ControlMode::EmergencyStop => {
                self.latch.engage();
                Ok(RouteOutcome::EmergencyStopLatched)
            }
            ControlMode::Disarmed => Ok(RouteOutcome::Disarmed),
            _ => {
                self.latch
                    .permit_motion()
                    .map_err(|_| RouterError::MotionInhibited)?;
                if !sensor_requirements.satisfied_by(sensor_health) {
                    return Err(RouterError::SensorHealthRejected);
                }
                validate_setpoint(state, &command, now_ns, limits)
                    .map_err(RouterError::SafetyRejected)?;
                Ok(RouteOutcome::Accepted(command))
            }
        }
    }
}

impl Default for SafeCommandRouter {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use constantine_types::{Pose3, Quaternion, TimestampNs, Vec3};

    fn valid_state() -> VehicleState {
        VehicleState {
            timestamp: TimestampNs(1_000),
            pose: Pose3 {
                orientation: Quaternion::IDENTITY,
                ..Pose3::default()
            },
            state_valid: true,
            ..VehicleState::default()
        }
    }

    fn health() -> SensorHealthSnapshot {
        SensorHealthSnapshot::simulation_fresh()
    }
    fn requirements() -> SensorRequirements {
        SensorRequirements::simulation()
    }

    fn command(mode: ControlMode) -> ControlSetpoint {
        ControlSetpoint {
            timestamp: TimestampNs(1_000),
            mode,
            velocity_m_s: Vec3::new(0.5, 0.0, 0.0),
            ..ControlSetpoint::default()
        }
    }

    #[test]
    fn router_starts_inhibited() {
        let mut r = SafeCommandRouter::new();
        assert!(r.stop_is_engaged());
        assert_eq!(
            r.route(
                &valid_state(),
                command(ControlMode::Velocity),
                2_000,
                SafetyLimits::default(),
                health(),
                requirements()
            ),
            Err(RouterError::MotionInhibited)
        );
    }

    #[test]
    fn explicit_ack_enables_valid_command() {
        let mut r = SafeCommandRouter::new();
        assert_eq!(r.acknowledge_stop(true, true), Ok(()));
        assert_eq!(
            r.route(
                &valid_state(),
                command(ControlMode::Velocity),
                2_000,
                SafetyLimits::default(),
                health(),
                requirements()
            ),
            Ok(RouteOutcome::Accepted(command(ControlMode::Velocity)))
        );
    }

    #[test]
    fn emergency_stop_latches_and_blocks() {
        let mut r = SafeCommandRouter::new();
        r.acknowledge_stop(true, true).unwrap();
        assert_eq!(
            r.route(
                &valid_state(),
                command(ControlMode::EmergencyStop),
                2_000,
                SafetyLimits::default(),
                health(),
                requirements()
            ),
            Ok(RouteOutcome::EmergencyStopLatched)
        );
        assert!(r.stop_is_engaged());
        assert_eq!(
            r.route(
                &valid_state(),
                command(ControlMode::Velocity),
                2_000,
                SafetyLimits::default(),
                health(),
                requirements()
            ),
            Err(RouterError::MotionInhibited)
        );
    }

    #[test]
    fn disarmed_command_is_allowed_while_latched() {
        let mut r = SafeCommandRouter::new();
        assert_eq!(
            r.route(
                &valid_state(),
                command(ControlMode::Disarmed),
                2_000,
                SafetyLimits::default(),
                health(),
                requirements()
            ),
            Ok(RouteOutcome::Disarmed)
        );
        assert!(r.stop_is_engaged());
    }

    #[test]
    fn active_command_rejected_when_required_sensor_is_stale() {
        let mut r = SafeCommandRouter::new();
        r.acknowledge_stop(true, true).unwrap();
        let unhealthy = SensorHealthSnapshot {
            imu: constantine_health::HeartbeatStatus::Fresh,
            lidar: constantine_health::HeartbeatStatus::Fresh,
            gnss: constantine_health::HeartbeatStatus::Fresh,
            wheel_odometry: constantine_health::HeartbeatStatus::Stale,
        };
        assert_eq!(
            r.route(
                &valid_state(),
                command(ControlMode::Velocity),
                2_000,
                SafetyLimits::default(),
                unhealthy,
                requirements()
            ),
            Err(RouterError::SensorHealthRejected)
        );
    }
}

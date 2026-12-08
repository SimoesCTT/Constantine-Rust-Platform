#![no_std]
//! Small fail-closed validation primitives. This is not a complete flight safety system.

use constantine_types::{ControlMode, ControlSetpoint, VehicleState};

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum RejectReason {
    InvalidState,
    NonFiniteCommand,
    EmergencyStop,
    UnsupportedMode,
    UnsupportedYawRate,
    CommandTooOld,
    CommandFromFuture,
    InvalidLimits,
    InvalidStateValues,
    StateTooOld,
    StateFromFuture,
}

/// Gate configuration. Units are explicit; production must derive limits from
/// the specific vehicle, environment and certified operating envelope.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SafetyLimits {
    pub max_abs_velocity_m_s: f32,
    pub max_abs_yaw_rate_rad_s: f32,
    pub max_command_age_ns: u64,
    pub max_state_age_ns: u64,
}

impl Default for SafetyLimits {
    fn default() -> Self {
        Self {
            max_abs_velocity_m_s: 3.0,
            max_abs_yaw_rate_rad_s: 2.0,
            max_command_age_ns: 100_000_000,
            max_state_age_ns: 200_000_000,
        }
    }
}

pub fn validate_setpoint(
    state: &VehicleState,
    command: &ControlSetpoint,
    now: u64,
    limits: SafetyLimits,
) -> Result<(), RejectReason> {
    if !state.state_valid {
        return Err(RejectReason::InvalidState);
    }
    if !limits.max_abs_velocity_m_s.is_finite()
        || limits.max_abs_velocity_m_s <= 0.0
        || !limits.max_abs_yaw_rate_rad_s.is_finite()
        || limits.max_abs_yaw_rate_rad_s <= 0.0
    {
        return Err(RejectReason::InvalidLimits);
    }
    if state.timestamp.0 > now {
        return Err(RejectReason::StateFromFuture);
    }
    if now - state.timestamp.0 > limits.max_state_age_ns {
        return Err(RejectReason::StateTooOld);
    }
    if !state.pose.position_m.is_finite()
        || !state.pose.orientation.is_finite()
        || !state.linear_velocity_m_s.is_finite()
        || !state.angular_velocity_rad_s.is_finite()
        || (state.pose.orientation.norm_squared() - 1.0).abs() > 0.05
    {
        return Err(RejectReason::InvalidStateValues);
    }
    if command.mode == ControlMode::EmergencyStop {
        return Err(RejectReason::EmergencyStop);
    }
    if command.mode == ControlMode::Disarmed {
        return Ok(());
    }
    if !command.position_m.is_finite()
        || !command.velocity_m_s.is_finite()
        || !command.yaw_rad.is_finite()
        || !command.yaw_rate_rad_s.is_finite()
    {
        return Err(RejectReason::NonFiniteCommand);
    }
    if command.timestamp.0 > now {
        return Err(RejectReason::CommandFromFuture);
    }
    if now - command.timestamp.0 > limits.max_command_age_ns {
        return Err(RejectReason::CommandTooOld);
    }
    let v = command.velocity_m_s;
    let speed = libm::sqrtf(v.x * v.x + v.y * v.y + v.z * v.z);
    if !speed.is_finite() {
        return Err(RejectReason::NonFiniteCommand);
    }
    if speed > limits.max_abs_velocity_m_s {
        return Err(RejectReason::UnsupportedMode);
    }
    if command.yaw_rate_rad_s.abs() > limits.max_abs_yaw_rate_rad_s {
        return Err(RejectReason::UnsupportedYawRate);
    }
    Ok(())
}

/// Explicit emergency-stop latch. The latch starts engaged; clearing requires a
/// caller-provided manual acknowledgement and a currently valid state.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct EmergencyStopLatch {
    engaged: bool,
}
impl EmergencyStopLatch {
    pub const fn new() -> Self {
        Self { engaged: true }
    }
    pub const fn is_engaged(&self) -> bool {
        self.engaged
    }
    pub fn engage(&mut self) {
        self.engaged = true;
    }
    pub fn clear_with_ack(
        &mut self,
        state_valid: bool,
        manual_ack: bool,
    ) -> Result<(), RejectReason> {
        if !state_valid {
            return Err(RejectReason::InvalidState);
        }
        if !manual_ack {
            return Err(RejectReason::EmergencyStop);
        }
        self.engaged = false;
        Ok(())
    }
    pub fn permit_motion(&self) -> Result<(), RejectReason> {
        if self.engaged {
            Err(RejectReason::EmergencyStop)
        } else {
            Ok(())
        }
    }
}
impl Default for EmergencyStopLatch {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use constantine_types::{Quaternion, TimestampNs, Vec3};

    fn state() -> VehicleState {
        VehicleState {
            state_valid: true,
            pose: constantine_types::Pose3 {
                orientation: Quaternion::IDENTITY,
                ..constantine_types::Pose3::default()
            },
            ..VehicleState::default()
        }
    }
    fn command() -> ControlSetpoint {
        ControlSetpoint {
            timestamp: TimestampNs(1_000),
            mode: ControlMode::Velocity,
            velocity_m_s: Vec3::new(1.0, 0.0, 0.0),
            ..ControlSetpoint::default()
        }
    }

    #[test]
    fn accepts_valid_fresh_command() {
        assert_eq!(
            validate_setpoint(
                &state(),
                &command(),
                2_000,
                SafetyLimits {
                    max_abs_velocity_m_s: 2.0,
                    max_abs_yaw_rate_rad_s: 2.0,
                    max_command_age_ns: 2_000,
                    max_state_age_ns: 2_000
                }
            ),
            Ok(())
        );
    }

    #[test]
    fn rejects_invalid_state() {
        let mut s = state();
        s.state_valid = false;
        assert_eq!(
            validate_setpoint(&s, &command(), 2_000, SafetyLimits::default()),
            Err(RejectReason::InvalidState)
        );
    }

    #[test]
    fn rejects_stale_command() {
        let fresh_state = VehicleState {
            timestamp: TimestampNs(500_000_000),
            ..state()
        };
        assert_eq!(
            validate_setpoint(
                &fresh_state,
                &command(),
                500_000_000,
                SafetyLimits::default()
            ),
            Err(RejectReason::CommandTooOld)
        );
    }

    #[test]
    fn rejects_velocity_outside_limit() {
        let mut c = command();
        c.velocity_m_s.x = 4.0;
        assert_eq!(
            validate_setpoint(&state(), &c, 2_000, SafetyLimits::default()),
            Err(RejectReason::UnsupportedMode)
        );
    }

    #[test]
    fn emergency_stop_is_rejected_from_normal_command_path() {
        let mut c = command();
        c.mode = ControlMode::EmergencyStop;
        assert_eq!(
            validate_setpoint(&state(), &c, 2_000, SafetyLimits::default()),
            Err(RejectReason::EmergencyStop)
        );
    }
    #[test]
    fn rejects_future_timestamp() {
        assert_eq!(
            validate_setpoint(&state(), &command(), 0, SafetyLimits::default()),
            Err(RejectReason::CommandFromFuture)
        );
    }
    #[test]
    fn stop_latch_requires_ack() {
        let mut latch = EmergencyStopLatch::new();
        assert_eq!(latch.permit_motion(), Err(RejectReason::EmergencyStop));
        assert_eq!(
            latch.clear_with_ack(true, false),
            Err(RejectReason::EmergencyStop)
        );
        assert_eq!(latch.clear_with_ack(true, true), Ok(()));
        assert_eq!(latch.permit_motion(), Ok(()));
    }
    #[test]
    fn rejects_non_unit_orientation() {
        let mut s = state();
        s.pose.orientation.w = 0.0;
        assert_eq!(
            validate_setpoint(&s, &command(), 2_000, SafetyLimits::default()),
            Err(RejectReason::InvalidStateValues)
        );
    }

    #[test]
    fn rejects_stale_state() {
        assert_eq!(
            validate_setpoint(&state(), &command(), 500_000_000, SafetyLimits::default()),
            Err(RejectReason::StateTooOld)
        );
    }

    #[test]
    fn rejects_overflowing_velocity_norm() {
        let mut c = command();
        c.velocity_m_s = Vec3::new(f32::MAX, f32::MAX, 0.0);
        assert_eq!(
            validate_setpoint(&state(), &c, 2_000, SafetyLimits::default()),
            Err(RejectReason::NonFiniteCommand)
        );
    }

    #[test]
    fn rejects_zero_velocity_limit() {
        assert_eq!(
            validate_setpoint(
                &state(),
                &command(),
                2_000,
                SafetyLimits {
                    max_abs_velocity_m_s: 0.0,
                    max_abs_yaw_rate_rad_s: 2.0,
                    max_command_age_ns: 2_000,
                    max_state_age_ns: 2_000
                }
            ),
            Err(RejectReason::InvalidLimits)
        );
    }

    #[test]
    fn rejects_state_timestamp_from_future() {
        let future = VehicleState {
            timestamp: TimestampNs(3_000),
            ..state()
        };
        assert_eq!(
            validate_setpoint(&future, &command(), 2_000, SafetyLimits::default()),
            Err(RejectReason::StateFromFuture)
        );
    }

    #[test]
    fn rejects_yaw_rate_outside_limit() {
        let mut c = command();
        c.yaw_rate_rad_s = 2.5;
        assert_eq!(
            validate_setpoint(&state(), &c, 2_000, SafetyLimits::default()),
            Err(RejectReason::UnsupportedYawRate)
        );
    }
}

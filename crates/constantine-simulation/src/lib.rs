#![no_std]
//! Deterministic differential-drive UGV plant with acceleration-limited actuators.
use constantine_control::Twist2;
use constantine_types::{Pose3, Quaternion, TimestampNs, Vec3, VehicleState};

#[inline]
fn wrap_angle(angle: f32) -> f32 {
    let pi = core::f32::consts::PI;
    let tau = 2.0_f32 * pi;
    let remainder = libm::fmodf(angle + pi, tau);
    (if remainder < 0.0 {
        remainder + tau
    } else {
        remainder
    }) - pi
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SimUgv {
    pub x: f32,
    pub y: f32,
    pub yaw: f32,
    pub timestamp_ns: u64,
    pub linear_velocity_m_s: f32,
    pub angular_velocity_rad_s: f32,
    pub max_linear_acceleration_m_s2: f32,
    pub max_angular_acceleration_rad_s2: f32,
}

impl SimUgv {
    pub const fn new(x: f32, y: f32, yaw: f32) -> Self {
        Self {
            x,
            y,
            yaw,
            timestamp_ns: 0,
            linear_velocity_m_s: 0.0,
            angular_velocity_rad_s: 0.0,
            max_linear_acceleration_m_s2: 1.5,
            max_angular_acceleration_rad_s2: 3.0,
        }
    }

    /// Configure positive finite actuator acceleration limits.
    pub fn set_acceleration_limits(&mut self, linear_m_s2: f32, angular_rad_s2: f32) -> bool {
        if !linear_m_s2.is_finite()
            || linear_m_s2 <= 0.0
            || !angular_rad_s2.is_finite()
            || angular_rad_s2 <= 0.0
        {
            return false;
        }
        self.max_linear_acceleration_m_s2 = linear_m_s2;
        self.max_angular_acceleration_rad_s2 = angular_rad_s2;
        true
    }

    /// Advance the plant. Commanded velocities are slew-limited by acceleration
    /// bounds; pose integration uses midpoint yaw for a smoother curved step.
    pub fn step(&mut self, cmd: Twist2, dt: f32) -> bool {
        if !dt.is_finite()
            || dt <= 0.0
            || !cmd.linear_m_s.is_finite()
            || !cmd.angular_rad_s.is_finite()
            || !self.x.is_finite()
            || !self.y.is_finite()
            || !self.yaw.is_finite()
            || !self.linear_velocity_m_s.is_finite()
            || !self.angular_velocity_rad_s.is_finite()
            || !self.max_linear_acceleration_m_s2.is_finite()
            || self.max_linear_acceleration_m_s2 <= 0.0
            || !self.max_angular_acceleration_rad_s2.is_finite()
            || self.max_angular_acceleration_rad_s2 <= 0.0
        {
            return false;
        }

        let linear_delta = self.max_linear_acceleration_m_s2 * dt;
        let angular_delta = self.max_angular_acceleration_rad_s2 * dt;
        let linear_velocity = self.linear_velocity_m_s
            + (cmd.linear_m_s - self.linear_velocity_m_s).clamp(-linear_delta, linear_delta);
        let angular_velocity = self.angular_velocity_rad_s
            + (cmd.angular_rad_s - self.angular_velocity_rad_s)
                .clamp(-angular_delta, angular_delta);
        let mid_yaw = self.yaw + 0.5 * angular_velocity * dt;
        let raw_yaw = self.yaw + angular_velocity * dt;
        if !linear_velocity.is_finite()
            || !angular_velocity.is_finite()
            || !mid_yaw.is_finite()
            || !raw_yaw.is_finite()
        {
            return false;
        }
        let yaw = wrap_angle(raw_yaw);
        let x = self.x + linear_velocity * libm::cosf(mid_yaw) * dt;
        let y = self.y + linear_velocity * libm::sinf(mid_yaw) * dt;
        if !x.is_finite() || !y.is_finite() || !yaw.is_finite() {
            return false;
        }

        self.x = x;
        self.y = y;
        self.yaw = yaw;
        self.linear_velocity_m_s = linear_velocity;
        self.angular_velocity_rad_s = angular_velocity;
        self.timestamp_ns = self
            .timestamp_ns
            .saturating_add((dt * 1_000_000_000.0) as u64);
        true
    }

    pub fn state(&self) -> VehicleState {
        let half_yaw = self.yaw * 0.5;
        let q = Quaternion {
            x: 0.0,
            y: 0.0,
            z: libm::sinf(half_yaw),
            w: libm::cosf(half_yaw),
        };
        VehicleState {
            timestamp: TimestampNs(self.timestamp_ns),
            pose: Pose3 {
                position_m: Vec3::new(self.x, self.y, 0.0),
                orientation: q,
            },
            linear_velocity_m_s: Vec3::new(
                self.linear_velocity_m_s * libm::cosf(self.yaw),
                self.linear_velocity_m_s * libm::sinf(self.yaw),
                0.0,
            ),
            angular_velocity_rad_s: Vec3::new(0.0, 0.0, self.angular_velocity_rad_s),
            state_valid: true,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn forward_motion() {
        let mut s = SimUgv::new(0.0, 0.0, 0.0);
        assert!(s.step(
            Twist2 {
                linear_m_s: 1.0,
                angular_rad_s: 0.0
            },
            1.0
        ));
        assert!((s.x - 1.0).abs() < 1.0e-6);
        assert_eq!(s.y, 0.0);
    }

    #[test]
    fn invalid_step_does_not_advance() {
        let mut s = SimUgv::new(0.0, 0.0, 0.0);
        assert!(!s.step(
            Twist2 {
                linear_m_s: 1.0,
                angular_rad_s: 0.0
            },
            f32::NAN
        ));
        assert_eq!(s.timestamp_ns, 0);
    }

    #[test]
    fn velocity_change_is_acceleration_limited() {
        let mut s = SimUgv::new(0.0, 0.0, 0.0);
        assert!(s.step(
            Twist2 {
                linear_m_s: 10.0,
                angular_rad_s: 0.0
            },
            0.1
        ));
        assert!((s.linear_velocity_m_s - 0.15).abs() < 1.0e-6);
    }

    #[test]
    fn state_reports_simulated_velocity() {
        let mut s = SimUgv::new(0.0, 0.0, 0.0);
        assert!(s.step(
            Twist2 {
                linear_m_s: 1.0,
                angular_rad_s: 0.5
            },
            0.1
        ));
        let state = s.state();
        assert!(
            (state.linear_velocity_m_s.x - s.linear_velocity_m_s * libm::cosf(s.yaw)).abs()
                < 1.0e-6
        );
        assert!((state.angular_velocity_rad_s.z - s.angular_velocity_rad_s).abs() < 1.0e-6);
    }

    #[test]
    fn zero_command_decelerates_current_motion() {
        let mut s = SimUgv::new(0.0, 0.0, 0.0);
        assert!(s.step(
            Twist2 {
                linear_m_s: 1.0,
                angular_rad_s: 0.5
            },
            0.2
        ));
        let before_linear = s.linear_velocity_m_s;
        let before_angular = s.angular_velocity_rad_s;
        assert!(s.step(
            Twist2 {
                linear_m_s: 0.0,
                angular_rad_s: 0.0
            },
            0.1
        ));
        assert!(s.linear_velocity_m_s < before_linear);
        assert!(s.angular_velocity_rad_s.abs() < before_angular.abs());
    }
}

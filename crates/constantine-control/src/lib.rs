#![no_std]
//! Basic bounded feedback controllers. Limits must be vehicle-specific.
use constantine_types::Vec3;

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
pub struct PidConfig {
    pub kp: f32,
    pub ki: f32,
    pub kd: f32,
    pub integral_limit: f32,
    pub output_limit: f32,
}
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pid {
    cfg: PidConfig,
    integral: f32,
    previous_error: f32,
    initialized: bool,
}
impl Pid {
    pub const fn new(cfg: PidConfig) -> Self {
        Self {
            cfg,
            integral: 0.0,
            previous_error: 0.0,
            initialized: false,
        }
    }
    pub fn reset(&mut self) {
        self.integral = 0.0;
        self.previous_error = 0.0;
        self.initialized = false;
    }
    pub fn update(&mut self, target: f32, measurement: f32, dt: f32) -> f32 {
        if !target.is_finite()
            || !measurement.is_finite()
            || !dt.is_finite()
            || dt <= 0.0
            || !self.cfg.kp.is_finite()
            || !self.cfg.ki.is_finite()
            || !self.cfg.kd.is_finite()
            || !self.cfg.integral_limit.is_finite()
            || self.cfg.integral_limit < 0.0
            || !self.cfg.output_limit.is_finite()
            || self.cfg.output_limit < 0.0
        {
            return 0.0;
        }
        let e = target - measurement;
        if !e.is_finite() {
            return 0.0;
        }
        let next_integral =
            (self.integral + e * dt).clamp(-self.cfg.integral_limit, self.cfg.integral_limit);
        let d = if self.initialized {
            (e - self.previous_error) / dt
        } else {
            0.0
        };
        let raw_output = self.cfg.kp * e + self.cfg.ki * next_integral + self.cfg.kd * d;
        // Arithmetic overflow (including 0 * infinity) must not leak NaN into
        // a downstream actuator command. Keep controller state unchanged.
        if !next_integral.is_finite() || !d.is_finite() || !raw_output.is_finite() {
            return 0.0;
        }
        self.integral = next_integral;
        self.previous_error = e;
        self.initialized = true;
        raw_output.clamp(-self.cfg.output_limit, self.cfg.output_limit)
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Twist2 {
    pub linear_m_s: f32,
    pub angular_rad_s: f32,
}
/// Differential-drive UGV waypoint controller. This is a simulation controller.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct UgvControllerGains {
    pub linear: f32,
    pub heading: f32,
    pub yaw_hold: f32,
}

/// Default-gain differential-drive UGV waypoint controller.
pub fn ugv_velocity_controller(
    target_xy: Vec3,
    current_xy: Vec3,
    target_yaw: f32,
    current_yaw: f32,
    max_linear: f32,
    max_angular: f32,
) -> Twist2 {
    ugv_velocity_controller_with_gains(
        target_xy,
        current_xy,
        target_yaw,
        current_yaw,
        max_linear,
        max_angular,
        UgvControllerGains {
            linear: 0.7,
            heading: 1.8,
            yaw_hold: 0.4,
        },
    )
}

/// Gain-configurable differential-drive controller used by runtime profiles.
pub fn ugv_velocity_controller_with_gains(
    target_xy: Vec3,
    current_xy: Vec3,
    target_yaw: f32,
    current_yaw: f32,
    max_linear: f32,
    max_angular: f32,
    gains: UgvControllerGains,
) -> Twist2 {
    let zero = Twist2 {
        linear_m_s: 0.0,
        angular_rad_s: 0.0,
    };
    if !target_xy.is_finite()
        || !current_xy.is_finite()
        || !target_yaw.is_finite()
        || !current_yaw.is_finite()
        || !max_linear.is_finite()
        || !max_angular.is_finite()
        || max_linear <= 0.0
        || max_angular <= 0.0
        || !gains.linear.is_finite()
        || gains.linear < 0.0
        || !gains.heading.is_finite()
        || gains.heading < 0.0
        || !gains.yaw_hold.is_finite()
        || gains.yaw_hold < 0.0
    {
        return zero;
    }
    let dx = target_xy.x - current_xy.x;
    let dy = target_xy.y - current_xy.y;
    let distance = libm::sqrtf(dx * dx + dy * dy);
    let desired = libm::atan2f(dy, dx);
    let err = wrap_angle(desired - current_yaw);
    let yaw_err = wrap_angle(target_yaw - current_yaw);
    if !distance.is_finite() || !err.is_finite() || !yaw_err.is_finite() {
        return zero;
    }
    let angular = (gains.heading * err + gains.yaw_hold * yaw_err).clamp(-max_angular, max_angular);
    let linear = (gains.linear * distance * libm::cosf(err).max(0.0)).clamp(0.0, max_linear);
    Twist2 {
        linear_m_s: linear,
        angular_rad_s: angular,
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Velocity3Command {
    pub linear_m_s: Vec3,
    pub yaw_rate_rad_s: f32,
}
/// Bounded proportional UAV position-to-velocity helper for simulation/adapters.
/// It is not a flight-qualified attitude or rate controller.
pub fn uav_position_controller(
    target: Vec3,
    current: Vec3,
    target_yaw: f32,
    current_yaw: f32,
    max_speed_m_s: f32,
    max_yaw_rate_rad_s: f32,
) -> Velocity3Command {
    let zero = Velocity3Command {
        linear_m_s: Vec3::ZERO,
        yaw_rate_rad_s: 0.0,
    };
    if !target.is_finite()
        || !current.is_finite()
        || !target_yaw.is_finite()
        || !current_yaw.is_finite()
        || !max_speed_m_s.is_finite()
        || !max_yaw_rate_rad_s.is_finite()
        || max_speed_m_s <= 0.0
        || max_yaw_rate_rad_s <= 0.0
    {
        return zero;
    }
    let mut v = Vec3::new(
        target.x - current.x,
        target.y - current.y,
        target.z - current.z,
    );
    let norm = libm::sqrtf(v.x * v.x + v.y * v.y + v.z * v.z);
    if !norm.is_finite() {
        return zero;
    }
    if norm > 1.0e-6 {
        let s = norm.min(max_speed_m_s) / norm;
        v.x *= s;
        v.y *= s;
        v.z *= s;
    } else {
        v = Vec3::ZERO;
    }
    let yaw = wrap_angle(target_yaw - current_yaw);
    if !yaw.is_finite() {
        return zero;
    }
    Velocity3Command {
        linear_m_s: v,
        yaw_rate_rad_s: (1.5_f32 * yaw).clamp(-max_yaw_rate_rad_s, max_yaw_rate_rad_s),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn pid_caps_output() {
        let mut p = Pid::new(PidConfig {
            kp: 10.0,
            ki: 0.0,
            kd: 0.0,
            integral_limit: 2.0,
            output_limit: 1.0,
        });
        assert_eq!(p.update(5.0, 0.0, 0.1), 1.0);
    }
    #[test]
    fn invalid_dt_fails_zero() {
        let mut p = Pid::new(PidConfig {
            kp: 1.0,
            ki: 0.0,
            kd: 0.0,
            integral_limit: 1.0,
            output_limit: 2.0,
        });
        assert_eq!(p.update(1.0, 0.0, 0.0), 0.0);
    }
    #[test]
    fn pid_arithmetic_overflow_fails_zero_without_state_mutation() {
        let mut p = Pid::new(PidConfig {
            kp: 1.0e30,
            ki: 0.0,
            kd: 0.0,
            integral_limit: 1.0e30,
            output_limit: 10.0,
        });
        assert_eq!(p.update(1.0e30, 0.0, 1.0e-30), 0.0);
        assert!(!p.initialized);
        assert_eq!(p.integral, 0.0);
    }
    #[test]
    fn ugv_speed_is_capped() {
        let v = ugv_velocity_controller(Vec3::new(100.0, 0.0, 0.0), Vec3::ZERO, 0.0, 0.0, 1.0, 1.0);
        assert!(v.linear_m_s <= 1.0 && v.angular_rad_s.abs() <= 1.0);
    }
    #[test]
    fn configurable_ugv_gain_is_applied_and_invalid_gain_fails_closed() {
        let target = Vec3::new(2.0, 0.0, 0.0);
        let custom = ugv_velocity_controller_with_gains(
            target,
            Vec3::ZERO,
            0.0,
            0.0,
            1.0,
            1.0,
            UgvControllerGains {
                linear: 0.0,
                heading: 0.0,
                yaw_hold: 0.0,
            },
        );
        assert_eq!(custom.linear_m_s, 0.0);
        let invalid = ugv_velocity_controller_with_gains(
            target,
            Vec3::ZERO,
            0.0,
            0.0,
            1.0,
            1.0,
            UgvControllerGains {
                linear: f32::NAN,
                heading: 1.0,
                yaw_hold: 1.0,
            },
        );
        assert_eq!(invalid.linear_m_s, 0.0);
        assert_eq!(invalid.angular_rad_s, 0.0);
    }
    #[test]
    fn uav_velocity_norm_is_capped() {
        let c =
            uav_position_controller(Vec3::new(10.0, 10.0, 10.0), Vec3::ZERO, 1.0, 0.0, 2.0, 0.5);
        let n = libm::sqrtf(
            c.linear_m_s.x * c.linear_m_s.x
                + c.linear_m_s.y * c.linear_m_s.y
                + c.linear_m_s.z * c.linear_m_s.z,
        );
        assert!(n <= 2.0 + 1e-6);
        assert!(c.yaw_rate_rad_s.abs() <= 0.5);
    }
    #[test]
    fn uav_invalid_input_returns_zero() {
        let c = uav_position_controller(
            Vec3::new(f32::NAN, 0.0, 0.0),
            Vec3::ZERO,
            0.0,
            0.0,
            2.0,
            0.5,
        );
        assert_eq!(c.linear_m_s, Vec3::ZERO);
    }
}

#![no_std]
//! Foundational data contracts shared by Constantine modules.

/// Monotonic or sensor-domain timestamp, expressed in nanoseconds.
/// The chosen clock domain must be documented by the producer.
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq, Ord, PartialOrd)]
pub struct TimestampNs(pub u64);

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Vec3 {
    pub x: f32,
    pub y: f32,
    pub z: f32,
}

impl Vec3 {
    pub const ZERO: Self = Self {
        x: 0.0,
        y: 0.0,
        z: 0.0,
    };

    pub const fn new(x: f32, y: f32, z: f32) -> Self {
        Self { x, y, z }
    }

    pub fn is_finite(self) -> bool {
        self.x.is_finite() && self.y.is_finite() && self.z.is_finite()
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Quaternion {
    pub x: f32,
    pub y: f32,
    pub z: f32,
    pub w: f32,
}

impl Quaternion {
    pub const IDENTITY: Self = Self {
        x: 0.0,
        y: 0.0,
        z: 0.0,
        w: 1.0,
    };

    pub fn is_finite(self) -> bool {
        self.x.is_finite() && self.y.is_finite() && self.z.is_finite() && self.w.is_finite()
    }

    pub fn norm_squared(self) -> f32 {
        self.x * self.x + self.y * self.y + self.z * self.z + self.w * self.w
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Pose3 {
    /// Position in meters, in the declared reference frame.
    pub position_m: Vec3,
    /// Orientation as a quaternion.
    pub orientation: Quaternion,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ImuSample {
    pub timestamp: TimestampNs,
    /// Angular velocity in radians per second.
    pub angular_velocity_rad_s: Vec3,
    /// Linear acceleration in meters per second squared.
    pub linear_acceleration_m_s2: Vec3,
}

impl ImuSample {
    pub fn is_finite(self) -> bool {
        self.angular_velocity_rad_s.is_finite() && self.linear_acceleration_m_s2.is_finite()
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct VehicleState {
    pub timestamp: TimestampNs,
    pub pose: Pose3,
    pub linear_velocity_m_s: Vec3,
    pub angular_velocity_rad_s: Vec3,
    pub state_valid: bool,
}

/// One LiDAR point with intensity; XYZ is expressed in the sensor frame.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LidarPoint {
    pub position_m: Vec3,
    pub intensity: f32,
}
impl LidarPoint {
    pub fn is_finite(self) -> bool {
        self.position_m.is_finite() && self.intensity.is_finite()
    }
}

/// GNSS fix fields use SI units and latitude/longitude in degrees.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct GnssFix {
    pub timestamp: TimestampNs,
    pub latitude_deg: f64,
    pub longitude_deg: f64,
    pub altitude_m: f32,
    pub horizontal_accuracy_m: f32,
    pub valid: bool,
}
impl GnssFix {
    pub fn is_finite(self) -> bool {
        self.latitude_deg.is_finite()
            && self.longitude_deg.is_finite()
            && self.altitude_m.is_finite()
            && self.horizontal_accuracy_m.is_finite()
            && self.latitude_deg.abs() <= 90.0
            && self.longitude_deg.abs() <= 180.0
            && self.horizontal_accuracy_m >= 0.0
    }
}

/// Planar wheel odometry, body-forward velocity and yaw rate.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct WheelOdometry {
    pub timestamp: TimestampNs,
    pub position_xy_m: Vec3,
    pub yaw_rad: f32,
    pub forward_velocity_m_s: f32,
    pub yaw_rate_rad_s: f32,
}
impl WheelOdometry {
    pub fn is_finite(self) -> bool {
        self.position_xy_m.is_finite()
            && self.yaw_rad.is_finite()
            && self.forward_velocity_m_s.is_finite()
            && self.yaw_rate_rad_s.is_finite()
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum VehicleClass {
    Uav,
    Ugv,
    SwarmMember,
}
impl Default for VehicleClass {
    fn default() -> Self {
        Self::Uav
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ControlMode {
    Disarmed,
    Position,
    Velocity,
    Attitude,
    EmergencyStop,
}

impl Default for ControlMode {
    fn default() -> Self {
        Self::Disarmed
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ControlSetpoint {
    pub timestamp: TimestampNs,
    pub mode: ControlMode,
    pub position_m: Vec3,
    pub velocity_m_s: Vec3,
    pub yaw_rad: f32,
    /// Angular velocity command about the body Z axis, in radians per second.
    pub yaw_rate_rad_s: f32,
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn zero_vector_is_finite() {
        assert!(Vec3::ZERO.is_finite());
    }
    #[test]
    fn identity_quaternion_has_unit_norm() {
        assert_eq!(Quaternion::IDENTITY.norm_squared(), 1.0);
    }
    #[test]
    fn gnss_validates_coordinate_ranges() {
        let fix = GnssFix {
            latitude_deg: 1.0,
            longitude_deg: 103.0,
            altitude_m: 4.0,
            horizontal_accuracy_m: 2.0,
            valid: true,
            ..GnssFix::default()
        };
        assert!(fix.is_finite());
        let bad = GnssFix {
            latitude_deg: 91.0,
            ..fix
        };
        assert!(!bad.is_finite());
    }
}

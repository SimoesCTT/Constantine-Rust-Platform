#![no_std]
//! Small deterministic IMU attitude estimator.
//!
//! This complementary filter estimates roll/pitch from accelerometer gravity
//! and integrates yaw from gyro. It is a baseline estimator, not a substitute
//! for calibrated, vehicle-specific production state estimation (e.g. LiDAR
//! odometry, GNSS fusion, bias estimation, or an EKF).

use constantine_types::{ImuSample, Quaternion, TimestampNs, Vec3, WheelOdometry};

#[inline]
fn wrap_angle_core(a: f32) -> f32 {
    let pi = core::f32::consts::PI;
    let tau = 2.0_f32 * pi;
    let remainder = libm::fmodf(a + pi, tau);
    (if remainder < 0.0 {
        remainder + tau
    } else {
        remainder
    }) - pi
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FilterConfig {
    /// Accelerometer correction blend in [0, 1]. Higher values trust gyro
    /// integration more for roll/pitch during each update.
    pub gyro_weight: f32,
    pub min_dt_s: f32,
    pub max_dt_s: f32,
    pub min_accel_m_s2: f32,
    pub max_accel_m_s2: f32,
}

impl Default for FilterConfig {
    fn default() -> Self {
        Self {
            gyro_weight: 0.98,
            min_dt_s: 0.001,
            max_dt_s: 0.100,
            min_accel_m_s2: 7.0,
            max_accel_m_s2: 12.5,
        }
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum EstimateError {
    InvalidConfig,
    InvalidSample,
    NonMonotonicTimestamp,
    DtOutOfRange,
    AccelerationMagnitudeOutOfRange,
    InvalidInitialState,
    CalibrationIncomplete,
    MotionDetected,
    CalibrationVarianceTooHigh,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AttitudeEstimate {
    pub timestamp: TimestampNs,
    pub roll_rad: f32,
    pub pitch_rad: f32,
    pub yaw_rad: f32,
    pub orientation: Quaternion,
}

pub struct ComplementaryAttitudeFilter {
    config: FilterConfig,
    estimate: Option<AttitudeEstimate>,
    gyro_bias_rad_s: Vec3,
}

impl ComplementaryAttitudeFilter {
    pub const fn new(config: FilterConfig) -> Self {
        Self {
            config,
            estimate: None,
            gyro_bias_rad_s: Vec3::ZERO,
        }
    }

    pub fn reset(&mut self) {
        self.estimate = None;
    }

    /// Set a previously measured gyro bias. The bias is subtracted before
    /// angular-rate integration; invalid values are rejected.
    pub fn set_gyro_bias(&mut self, bias_rad_s: Vec3) -> Result<(), EstimateError> {
        if !bias_rad_s.is_finite() {
            return Err(EstimateError::InvalidSample);
        }
        self.gyro_bias_rad_s = bias_rad_s;
        Ok(())
    }

    pub fn gyro_bias(&self) -> Vec3 {
        self.gyro_bias_rad_s
    }

    pub fn current(&self) -> Option<AttitudeEstimate> {
        self.estimate
    }

    pub fn update(&mut self, sample: ImuSample) -> Result<AttitudeEstimate, EstimateError> {
        if !valid_config(self.config) {
            return Err(EstimateError::InvalidConfig);
        }
        if !sample.is_finite() {
            return Err(EstimateError::InvalidSample);
        }

        let accel = sample.linear_acceleration_m_s2;
        let accel_norm = libm::sqrtf(accel.x * accel.x + accel.y * accel.y + accel.z * accel.z);
        if !accel_norm.is_finite()
            || accel_norm < self.config.min_accel_m_s2
            || accel_norm > self.config.max_accel_m_s2
        {
            return Err(EstimateError::AccelerationMagnitudeOutOfRange);
        }

        let measured_roll = libm::atan2f(accel.y, accel.z);
        let measured_pitch =
            libm::atan2f(-accel.x, libm::sqrtf(accel.y * accel.y + accel.z * accel.z));

        let next = match self.estimate {
            None => {
                let q = quaternion_from_euler(measured_roll, measured_pitch, 0.0);
                AttitudeEstimate {
                    timestamp: sample.timestamp,
                    roll_rad: measured_roll,
                    pitch_rad: measured_pitch,
                    yaw_rad: 0.0,
                    orientation: q,
                }
            }
            Some(previous) => {
                if sample.timestamp.0 <= previous.timestamp.0 {
                    return Err(EstimateError::NonMonotonicTimestamp);
                }
                let dt = (sample.timestamp.0 - previous.timestamp.0) as f32 * 1.0e-9;
                if !dt.is_finite() || dt < self.config.min_dt_s || dt > self.config.max_dt_s {
                    return Err(EstimateError::DtOutOfRange);
                }

                let raw_gyro = sample.angular_velocity_rad_s;
                let gyro = Vec3::new(
                    raw_gyro.x - self.gyro_bias_rad_s.x,
                    raw_gyro.y - self.gyro_bias_rad_s.y,
                    raw_gyro.z - self.gyro_bias_rad_s.z,
                );
                let gyro_roll = wrap_angle(previous.roll_rad + gyro.x * dt);
                let gyro_pitch = wrap_angle(previous.pitch_rad + gyro.y * dt);
                let gyro_yaw = wrap_angle(previous.yaw_rad + gyro.z * dt);
                let w = self.config.gyro_weight;
                let roll =
                    wrap_angle(gyro_roll + (1.0 - w) * wrap_angle(measured_roll - gyro_roll));
                let pitch =
                    wrap_angle(gyro_pitch + (1.0 - w) * wrap_angle(measured_pitch - gyro_pitch));
                let orientation = quaternion_from_euler(roll, pitch, gyro_yaw);
                AttitudeEstimate {
                    timestamp: sample.timestamp,
                    roll_rad: roll,
                    pitch_rad: pitch,
                    yaw_rad: gyro_yaw,
                    orientation,
                }
            }
        };

        if !next.orientation.is_finite() || !next.orientation.norm_squared().is_finite() {
            return Err(EstimateError::InvalidSample);
        }
        self.estimate = Some(next);
        Ok(next)
    }
}

fn valid_config(c: FilterConfig) -> bool {
    c.gyro_weight.is_finite()
        && (0.0..=1.0).contains(&c.gyro_weight)
        && c.min_dt_s.is_finite()
        && c.max_dt_s.is_finite()
        && c.min_dt_s > 0.0
        && c.max_dt_s >= c.min_dt_s
        && c.min_accel_m_s2.is_finite()
        && c.max_accel_m_s2.is_finite()
        && c.min_accel_m_s2 >= 0.0
        && c.max_accel_m_s2 > c.min_accel_m_s2
}

fn wrap_angle(a: f32) -> f32 {
    wrap_angle_core(a)
}

fn quaternion_from_euler(roll: f32, pitch: f32, yaw: f32) -> Quaternion {
    let (sr, cr) = (libm::sinf(roll * 0.5), libm::cosf(roll * 0.5));
    let (sp, cp) = (libm::sinf(pitch * 0.5), libm::cosf(pitch * 0.5));
    let (sy, cy) = (libm::sinf(yaw * 0.5), libm::cosf(yaw * 0.5));
    Quaternion {
        x: sr * cp * cy - cr * sp * sy,
        y: cr * sp * cy + sr * cp * sy,
        z: cr * cp * sy - sr * sp * cy,
        w: cr * cp * cy + sr * sp * sy,
    }
}

/// Stationary IMU gyro-bias calibration using bounded sample accumulation.
///
/// Calibration only accepts samples whose gyro magnitude and accelerometer
/// magnitude remain inside configured stationary windows. The calibrator uses
/// Welford's online variance algorithm, so it needs constant memory.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GyroCalibrationConfig {
    pub required_samples: u32,
    pub max_gyro_magnitude_rad_s: f32,
    pub min_accel_magnitude_m_s2: f32,
    pub max_accel_magnitude_m_s2: f32,
    pub max_axis_stddev_rad_s: f32,
}

impl Default for GyroCalibrationConfig {
    fn default() -> Self {
        Self {
            required_samples: 500,
            max_gyro_magnitude_rad_s: 0.12,
            min_accel_magnitude_m_s2: 8.5,
            max_accel_magnitude_m_s2: 10.8,
            max_axis_stddev_rad_s: 0.015,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GyroCalibrationResult {
    pub bias_rad_s: Vec3,
    pub sample_count: u32,
    pub axis_stddev_rad_s: Vec3,
    pub first_timestamp: TimestampNs,
    pub last_timestamp: TimestampNs,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GyroBiasCalibrator {
    config: GyroCalibrationConfig,
    count: u32,
    mean: Vec3,
    m2: Vec3,
    first_timestamp: Option<TimestampNs>,
    last_timestamp: Option<TimestampNs>,
    result: Option<GyroCalibrationResult>,
}

impl GyroBiasCalibrator {
    pub const fn new(config: GyroCalibrationConfig) -> Self {
        Self {
            config,
            count: 0,
            mean: Vec3::ZERO,
            m2: Vec3::ZERO,
            first_timestamp: None,
            last_timestamp: None,
            result: None,
        }
    }

    pub fn reset(&mut self) {
        self.count = 0;
        self.mean = Vec3::ZERO;
        self.m2 = Vec3::ZERO;
        self.first_timestamp = None;
        self.last_timestamp = None;
        self.result = None;
    }

    pub fn sample_count(&self) -> u32 {
        self.count
    }

    pub fn result(&self) -> Option<GyroCalibrationResult> {
        self.result
    }

    pub fn push(
        &mut self,
        sample: ImuSample,
    ) -> Result<Option<GyroCalibrationResult>, EstimateError> {
        if !valid_calibration_config(self.config) {
            return Err(EstimateError::InvalidConfig);
        }
        if !sample.is_finite() {
            return Err(EstimateError::InvalidSample);
        }
        if let Some(result) = self.result {
            return Ok(Some(result));
        }
        if let Some(last) = self.last_timestamp {
            if sample.timestamp.0 <= last.0 {
                return Err(EstimateError::NonMonotonicTimestamp);
            }
        }

        let gyro = sample.angular_velocity_rad_s;
        let accel = sample.linear_acceleration_m_s2;
        let gyro_norm = libm::sqrtf(gyro.x * gyro.x + gyro.y * gyro.y + gyro.z * gyro.z);
        let accel_norm = libm::sqrtf(accel.x * accel.x + accel.y * accel.y + accel.z * accel.z);
        if !gyro_norm.is_finite() || gyro_norm > self.config.max_gyro_magnitude_rad_s {
            return Err(EstimateError::MotionDetected);
        }
        if !accel_norm.is_finite()
            || accel_norm < self.config.min_accel_magnitude_m_s2
            || accel_norm > self.config.max_accel_magnitude_m_s2
        {
            return Err(EstimateError::MotionDetected);
        }

        let next_count = self.count + 1;
        let n = next_count as f32;
        let dx = gyro.x - self.mean.x;
        let dy = gyro.y - self.mean.y;
        let dz = gyro.z - self.mean.z;
        let next_mean = Vec3::new(
            self.mean.x + dx / n,
            self.mean.y + dy / n,
            self.mean.z + dz / n,
        );
        let next_m2 = Vec3::new(
            self.m2.x + dx * (gyro.x - next_mean.x),
            self.m2.y + dy * (gyro.y - next_mean.y),
            self.m2.z + dz * (gyro.z - next_mean.z),
        );
        if !next_mean.is_finite() || !next_m2.is_finite() {
            return Err(EstimateError::InvalidSample);
        }

        self.count = next_count;
        self.mean = next_mean;
        self.m2 = next_m2;
        if self.first_timestamp.is_none() {
            self.first_timestamp = Some(sample.timestamp);
        }
        self.last_timestamp = Some(sample.timestamp);

        if self.count < self.config.required_samples {
            return Ok(None);
        }
        let denom = (self.count - 1) as f32;
        let stddev = Vec3::new(
            libm::sqrtf(self.m2.x / denom),
            libm::sqrtf(self.m2.y / denom),
            libm::sqrtf(self.m2.z / denom),
        );
        if !stddev.is_finite()
            || stddev.x > self.config.max_axis_stddev_rad_s
            || stddev.y > self.config.max_axis_stddev_rad_s
            || stddev.z > self.config.max_axis_stddev_rad_s
        {
            // Bound accumulation at the configured sample target. A rejected
            // window is discarded so a fresh stationary window can be tried.
            self.reset();
            return Err(EstimateError::CalibrationVarianceTooHigh);
        }
        let result = GyroCalibrationResult {
            bias_rad_s: self.mean,
            sample_count: self.count,
            axis_stddev_rad_s: stddev,
            first_timestamp: self.first_timestamp.unwrap(),
            last_timestamp: self.last_timestamp.unwrap(),
        };
        self.result = Some(result);
        Ok(Some(result))
    }
}

fn valid_calibration_config(c: GyroCalibrationConfig) -> bool {
    (2..=100_000).contains(&c.required_samples)
        && c.max_gyro_magnitude_rad_s.is_finite()
        && c.max_gyro_magnitude_rad_s > 0.0
        && c.min_accel_magnitude_m_s2.is_finite()
        && c.max_accel_magnitude_m_s2.is_finite()
        && c.min_accel_magnitude_m_s2 > 0.0
        && c.max_accel_magnitude_m_s2 > c.min_accel_magnitude_m_s2
        && c.max_axis_stddev_rad_s.is_finite()
        && c.max_axis_stddev_rad_s >= 0.0
}

/// Planar dead-reckoning integrator driven by forward wheel speed and yaw rate.
/// This is a baseline odometry model; it does not estimate wheel slip or bias.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PlanarOdometryIntegrator {
    position_xy_m: Vec3,
    yaw_rad: f32,
    timestamp_ns: u64,
    max_dt_s: f32,
    forward_velocity_m_s: f32,
    yaw_rate_rad_s: f32,
}

impl PlanarOdometryIntegrator {
    pub fn new(
        position_xy_m: Vec3,
        yaw_rad: f32,
        timestamp_ns: u64,
        max_dt_s: f32,
    ) -> Result<Self, EstimateError> {
        if !position_xy_m.is_finite() || !yaw_rad.is_finite() {
            return Err(EstimateError::InvalidInitialState);
        }
        if !max_dt_s.is_finite() || max_dt_s <= 0.0 {
            return Err(EstimateError::InvalidConfig);
        }
        Ok(Self {
            position_xy_m,
            yaw_rad: wrap_angle(yaw_rad),
            timestamp_ns,
            max_dt_s,
            forward_velocity_m_s: 0.0,
            yaw_rate_rad_s: 0.0,
        })
    }

    pub fn update(
        &mut self,
        timestamp_ns: u64,
        forward_velocity_m_s: f32,
        yaw_rate_rad_s: f32,
    ) -> Result<WheelOdometry, EstimateError> {
        if !forward_velocity_m_s.is_finite() || !yaw_rate_rad_s.is_finite() {
            return Err(EstimateError::InvalidSample);
        }
        if timestamp_ns <= self.timestamp_ns {
            return Err(EstimateError::NonMonotonicTimestamp);
        }
        let dt = (timestamp_ns - self.timestamp_ns) as f32 * 1.0e-9;
        if !dt.is_finite() || dt <= 0.0 || dt > self.max_dt_s {
            return Err(EstimateError::DtOutOfRange);
        }
        let midpoint_yaw = self.yaw_rad + 0.5 * yaw_rate_rad_s * dt;
        let next_yaw = wrap_angle(self.yaw_rad + yaw_rate_rad_s * dt);
        let next_x = self.position_xy_m.x + forward_velocity_m_s * libm::cosf(midpoint_yaw) * dt;
        let next_y = self.position_xy_m.y + forward_velocity_m_s * libm::sinf(midpoint_yaw) * dt;
        if !midpoint_yaw.is_finite()
            || !next_yaw.is_finite()
            || !next_x.is_finite()
            || !next_y.is_finite()
        {
            return Err(EstimateError::InvalidSample);
        }
        self.position_xy_m.x = next_x;
        self.position_xy_m.y = next_y;
        self.yaw_rad = next_yaw;
        self.timestamp_ns = timestamp_ns;
        self.forward_velocity_m_s = forward_velocity_m_s;
        self.yaw_rate_rad_s = yaw_rate_rad_s;
        Ok(WheelOdometry {
            timestamp: TimestampNs(timestamp_ns),
            position_xy_m: self.position_xy_m,
            yaw_rad: self.yaw_rad,
            forward_velocity_m_s,
            yaw_rate_rad_s,
        })
    }

    pub fn current(&self) -> WheelOdometry {
        WheelOdometry {
            timestamp: TimestampNs(self.timestamp_ns),
            position_xy_m: self.position_xy_m,
            yaw_rad: self.yaw_rad,
            forward_velocity_m_s: self.forward_velocity_m_s,
            yaw_rate_rad_s: self.yaw_rate_rad_s,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use constantine_types::Vec3;

    fn sample(t: u64, gyro: Vec3, accel: Vec3) -> ImuSample {
        ImuSample {
            timestamp: TimestampNs(t),
            angular_velocity_rad_s: gyro,
            linear_acceleration_m_s2: accel,
        }
    }

    #[test]
    fn level_initialization_returns_identity() {
        let mut f = ComplementaryAttitudeFilter::new(FilterConfig::default());
        let e = f
            .update(sample(1_000_000, Vec3::ZERO, Vec3::new(0.0, 0.0, 9.81)))
            .unwrap();
        assert!((e.orientation.norm_squared() - 1.0).abs() < 1.0e-6);
        assert!(e.roll_rad.abs() < 1.0e-6);
        assert!(e.pitch_rad.abs() < 1.0e-6);
    }

    #[test]
    fn gyro_yaw_integrates() {
        let mut f = ComplementaryAttitudeFilter::new(FilterConfig::default());
        f.update(sample(1_000_000, Vec3::ZERO, Vec3::new(0.0, 0.0, 9.81)))
            .unwrap();
        let e = f
            .update(sample(
                21_000_000,
                Vec3::new(0.0, 0.0, 1.0),
                Vec3::new(0.0, 0.0, 9.81),
            ))
            .unwrap();
        assert!((e.yaw_rad - 0.02).abs() < 1.0e-5);
    }

    #[test]
    fn rejects_nonmonotonic_timestamp_without_mutating_state() {
        let mut f = ComplementaryAttitudeFilter::new(FilterConfig::default());
        let first = f
            .update(sample(10_000_000, Vec3::ZERO, Vec3::new(0.0, 0.0, 9.81)))
            .unwrap();
        assert_eq!(
            f.update(sample(9_000_000, Vec3::ZERO, Vec3::new(0.0, 0.0, 9.81))),
            Err(EstimateError::NonMonotonicTimestamp)
        );
        assert_eq!(f.current(), Some(first));
    }

    #[test]
    fn rejects_acceleration_outside_gravity_window() {
        let mut f = ComplementaryAttitudeFilter::new(FilterConfig::default());
        assert_eq!(
            f.update(sample(1, Vec3::ZERO, Vec3::ZERO)),
            Err(EstimateError::AccelerationMagnitudeOutOfRange)
        );
    }

    #[test]
    fn rejects_invalid_config() {
        let mut f = ComplementaryAttitudeFilter::new(FilterConfig {
            gyro_weight: 2.0,
            ..FilterConfig::default()
        });
        assert_eq!(
            f.update(sample(1, Vec3::ZERO, Vec3::new(0.0, 0.0, 9.81))),
            Err(EstimateError::InvalidConfig)
        );
    }

    #[test]
    fn planar_odometry_integrates_forward_motion() {
        let mut o = PlanarOdometryIntegrator::new(Vec3::ZERO, 0.0, 0, 0.2).unwrap();
        let sample = o.update(100_000_000, 1.0, 0.0).unwrap();
        assert!((sample.position_xy_m.x - 0.1).abs() < 1.0e-6);
        assert!(sample.position_xy_m.y.abs() < 1.0e-6);
        assert!((o.current().forward_velocity_m_s - 1.0).abs() < 1.0e-6);
        assert_eq!(o.current().yaw_rate_rad_s, 0.0);
    }

    #[test]
    fn planar_odometry_integrates_curved_motion() {
        let mut o = PlanarOdometryIntegrator::new(Vec3::ZERO, 0.0, 0, 0.2).unwrap();
        let sample = o.update(100_000_000, 1.0, 1.0).unwrap();
        assert!(sample.position_xy_m.x > 0.09);
        assert!(sample.position_xy_m.y > 0.004);
        assert!((sample.yaw_rad - 0.1).abs() < 1.0e-6);
    }

    #[test]
    fn planar_odometry_rejects_nonmonotonic_timestamp_without_mutation() {
        let mut o = PlanarOdometryIntegrator::new(Vec3::ZERO, 0.0, 10, 0.2).unwrap();
        let first = o.current();
        assert_eq!(
            o.update(10, 1.0, 0.0),
            Err(EstimateError::NonMonotonicTimestamp)
        );
        assert_eq!(o.current(), first);
    }

    #[test]
    fn planar_odometry_rejects_large_dt() {
        let mut o = PlanarOdometryIntegrator::new(Vec3::ZERO, 0.0, 0, 0.05).unwrap();
        assert_eq!(
            o.update(100_000_000, 1.0, 0.0),
            Err(EstimateError::DtOutOfRange)
        );
    }

    #[test]
    fn gyro_calibrator_recovers_stationary_bias_and_stops_at_target() {
        let cfg = GyroCalibrationConfig {
            required_samples: 4,
            ..GyroCalibrationConfig::default()
        };
        let mut c = GyroBiasCalibrator::new(cfg);
        let bias = Vec3::new(0.02, -0.01, 0.03);
        for i in 0..3 {
            assert_eq!(
                c.push(sample(
                    1_000_000 + i * 10_000_000,
                    bias,
                    Vec3::new(0.0, 0.0, 9.81)
                ))
                .unwrap(),
                None
            );
        }
        let result = c
            .push(sample(31_000_000, bias, Vec3::new(0.0, 0.0, 9.81)))
            .unwrap()
            .unwrap();
        assert_eq!(result.sample_count, 4);
        assert!((result.bias_rad_s.x - bias.x).abs() < 1.0e-6);
        assert!((result.bias_rad_s.y - bias.y).abs() < 1.0e-6);
        assert!((result.bias_rad_s.z - bias.z).abs() < 1.0e-6);
        assert_eq!(c.result(), Some(result));
        assert_eq!(
            c.push(sample(41_000_000, Vec3::ZERO, Vec3::new(0.0, 0.0, 9.81)))
                .unwrap(),
            Some(result)
        );
    }

    #[test]
    fn gyro_calibrator_rejects_motion_without_consuming_sample() {
        let mut c = GyroBiasCalibrator::new(GyroCalibrationConfig::default());
        assert_eq!(
            c.push(sample(
                1,
                Vec3::new(0.2, 0.0, 0.0),
                Vec3::new(0.0, 0.0, 9.81)
            )),
            Err(EstimateError::MotionDetected)
        );
        assert_eq!(c.sample_count(), 0);
    }

    #[test]
    fn gyro_calibrator_rejects_nonmonotonic_timestamp() {
        let mut c = GyroBiasCalibrator::new(GyroCalibrationConfig {
            required_samples: 4,
            ..GyroCalibrationConfig::default()
        });
        let s = sample(10, Vec3::ZERO, Vec3::new(0.0, 0.0, 9.81));
        c.push(s).unwrap();
        assert_eq!(c.push(s), Err(EstimateError::NonMonotonicTimestamp));
        assert_eq!(c.sample_count(), 1);
    }

    #[test]
    fn attitude_filter_subtracts_calibrated_gyro_bias() {
        let mut f = ComplementaryAttitudeFilter::new(FilterConfig::default());
        let bias = Vec3::new(0.0, 0.0, 0.03);
        f.set_gyro_bias(bias).unwrap();
        f.update(sample(1_000_000, bias, Vec3::new(0.0, 0.0, 9.81)))
            .unwrap();
        let e = f
            .update(sample(21_000_000, bias, Vec3::new(0.0, 0.0, 9.81)))
            .unwrap();
        assert!(e.yaw_rad.abs() < 1.0e-6);
        assert_eq!(f.gyro_bias(), bias);
    }

    #[test]
    fn gyro_calibrator_discards_high_variance_window() {
        let mut c = GyroBiasCalibrator::new(GyroCalibrationConfig {
            required_samples: 4,
            max_axis_stddev_rad_s: 0.005,
            ..GyroCalibrationConfig::default()
        });
        for (i, rate) in [0.04, -0.04, 0.04, -0.04].iter().enumerate() {
            let result = c.push(sample(
                1 + i as u64 * 10_000_000,
                Vec3::new(*rate, 0.0, 0.0),
                Vec3::new(0.0, 0.0, 9.81),
            ));
            if i < 3 {
                assert_eq!(result.unwrap(), None);
            } else {
                assert_eq!(result, Err(EstimateError::CalibrationVarianceTooHigh));
            }
        }
        assert_eq!(c.sample_count(), 0);
        assert_eq!(c.result(), None);
    }
}

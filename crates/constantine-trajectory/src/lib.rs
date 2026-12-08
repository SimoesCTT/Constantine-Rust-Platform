#![no_std]
//! Deterministic quintic polynomial trajectory segments for XYZ motion.
//! Collision checking, segment chaining, and vehicle-specific limits belong to
//! higher layers; this crate only constructs and samples bounded-time segments.

use constantine_types::Vec3;

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum TrajectoryError {
    InvalidDuration,
    InvalidSampleTime,
    NonFiniteBoundary,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TrajectorySample {
    pub position_m: Vec3,
    pub velocity_m_s: Vec3,
    pub acceleration_m_s2: Vec3,
}

#[derive(Clone, Copy, Debug, PartialEq)]
struct QuinticAxis {
    c0: f32,
    c1: f32,
    c2: f32,
    c3: f32,
    c4: f32,
    c5: f32,
}

impl QuinticAxis {
    fn from_boundaries(p0: f32, v0: f32, a0: f32, p1: f32, v1: f32, a1: f32, t: f32) -> Self {
        let t2 = t * t;
        let t3 = t2 * t;
        let t4 = t3 * t;
        let t5 = t4 * t;
        let dp = p1 - (p0 + v0 * t + 0.5 * a0 * t2);
        let dv = v1 - (v0 + a0 * t);
        let da = a1 - a0;
        Self {
            c0: p0,
            c1: v0,
            c2: 0.5 * a0,
            c3: 10.0 * dp / t3 - 4.0 * dv / t2 + 0.5 * da / t,
            c4: -15.0 * dp / t4 + 7.0 * dv / t3 - da / t2,
            c5: 6.0 * dp / t5 - 3.0 * dv / t4 + 0.5 * da / t3,
        }
    }

    fn is_finite(self) -> bool {
        self.c0.is_finite()
            && self.c1.is_finite()
            && self.c2.is_finite()
            && self.c3.is_finite()
            && self.c4.is_finite()
            && self.c5.is_finite()
    }

    fn sample(self, t: f32) -> (f32, f32, f32) {
        let t2 = t * t;
        let t3 = t2 * t;
        let t4 = t3 * t;
        let position =
            self.c0 + self.c1 * t + self.c2 * t2 + self.c3 * t3 + self.c4 * t4 + self.c5 * t4 * t;
        let velocity = self.c1
            + 2.0 * self.c2 * t
            + 3.0 * self.c3 * t2
            + 4.0 * self.c4 * t3
            + 5.0 * self.c5 * t4;
        let acceleration =
            2.0 * self.c2 + 6.0 * self.c3 * t + 12.0 * self.c4 * t2 + 20.0 * self.c5 * t3;
        (position, velocity, acceleration)
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct QuinticTrajectory3 {
    duration_s: f32,
    x: QuinticAxis,
    y: QuinticAxis,
    z: QuinticAxis,
}

impl QuinticTrajectory3 {
    pub fn new(
        start_position_m: Vec3,
        start_velocity_m_s: Vec3,
        start_acceleration_m_s2: Vec3,
        end_position_m: Vec3,
        end_velocity_m_s: Vec3,
        end_acceleration_m_s2: Vec3,
        duration_s: f32,
    ) -> Result<Self, TrajectoryError> {
        if !duration_s.is_finite() || duration_s <= 0.0 {
            return Err(TrajectoryError::InvalidDuration);
        }
        if !start_position_m.is_finite()
            || !start_velocity_m_s.is_finite()
            || !start_acceleration_m_s2.is_finite()
            || !end_position_m.is_finite()
            || !end_velocity_m_s.is_finite()
            || !end_acceleration_m_s2.is_finite()
        {
            return Err(TrajectoryError::NonFiniteBoundary);
        }
        let t = duration_s;
        let x = QuinticAxis::from_boundaries(
            start_position_m.x,
            start_velocity_m_s.x,
            start_acceleration_m_s2.x,
            end_position_m.x,
            end_velocity_m_s.x,
            end_acceleration_m_s2.x,
            t,
        );
        let y = QuinticAxis::from_boundaries(
            start_position_m.y,
            start_velocity_m_s.y,
            start_acceleration_m_s2.y,
            end_position_m.y,
            end_velocity_m_s.y,
            end_acceleration_m_s2.y,
            t,
        );
        let z = QuinticAxis::from_boundaries(
            start_position_m.z,
            start_velocity_m_s.z,
            start_acceleration_m_s2.z,
            end_position_m.z,
            end_velocity_m_s.z,
            end_acceleration_m_s2.z,
            t,
        );
        if !x.is_finite() || !y.is_finite() || !z.is_finite() {
            return Err(TrajectoryError::NonFiniteBoundary);
        }
        Ok(Self {
            duration_s,
            x,
            y,
            z,
        })
    }

    pub const fn duration_s(&self) -> f32 {
        self.duration_s
    }

    pub fn sample(&self, time_s: f32) -> Result<TrajectorySample, TrajectoryError> {
        if !time_s.is_finite() || time_s < 0.0 || time_s > self.duration_s {
            return Err(TrajectoryError::InvalidSampleTime);
        }
        let (px, vx, ax) = self.x.sample(time_s);
        let (py, vy, ay) = self.y.sample(time_s);
        let (pz, vz, az) = self.z.sample(time_s);
        let sample = TrajectorySample {
            position_m: Vec3::new(px, py, pz),
            velocity_m_s: Vec3::new(vx, vy, vz),
            acceleration_m_s2: Vec3::new(ax, ay, az),
        };
        if !sample.position_m.is_finite()
            || !sample.velocity_m_s.is_finite()
            || !sample.acceleration_m_s2.is_finite()
        {
            return Err(TrajectoryError::NonFiniteBoundary);
        }
        Ok(sample)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn trajectory() -> QuinticTrajectory3 {
        QuinticTrajectory3::new(
            Vec3::ZERO,
            Vec3::ZERO,
            Vec3::ZERO,
            Vec3::new(2.0, -1.0, 3.0),
            Vec3::ZERO,
            Vec3::ZERO,
            2.0,
        )
        .unwrap()
    }

    #[test]
    fn satisfies_start_boundary() {
        let s = trajectory().sample(0.0).unwrap();
        assert_eq!(s.position_m, Vec3::ZERO);
        assert_eq!(s.velocity_m_s, Vec3::ZERO);
        assert_eq!(s.acceleration_m_s2, Vec3::ZERO);
    }

    #[test]
    fn satisfies_end_boundary() {
        let s = trajectory().sample(2.0).unwrap();
        assert!((s.position_m.x - 2.0).abs() < 1.0e-4);
        assert!((s.position_m.y + 1.0).abs() < 1.0e-4);
        assert!((s.position_m.z - 3.0).abs() < 1.0e-4);
        assert!(
            s.velocity_m_s.x.abs() < 1.0e-4
                && s.velocity_m_s.y.abs() < 1.0e-4
                && s.velocity_m_s.z.abs() < 1.0e-4
        );
        assert!(
            s.acceleration_m_s2.x.abs() < 1.0e-3
                && s.acceleration_m_s2.y.abs() < 1.0e-3
                && s.acceleration_m_s2.z.abs() < 1.0e-3
        );
    }

    #[test]
    fn midpoint_sample_is_finite() {
        let s = trajectory().sample(1.0).unwrap();
        assert!(
            s.position_m.is_finite()
                && s.velocity_m_s.is_finite()
                && s.acceleration_m_s2.is_finite()
        );
    }

    #[test]
    fn rejects_invalid_duration_and_sample_time() {
        assert_eq!(
            QuinticTrajectory3::new(
                Vec3::ZERO,
                Vec3::ZERO,
                Vec3::ZERO,
                Vec3::ZERO,
                Vec3::ZERO,
                Vec3::ZERO,
                0.0
            ),
            Err(TrajectoryError::InvalidDuration)
        );
        assert_eq!(
            trajectory().sample(2.1),
            Err(TrajectoryError::InvalidSampleTime)
        );
        assert_eq!(
            trajectory().sample(f32::NAN),
            Err(TrajectoryError::InvalidSampleTime)
        );
    }

    #[test]
    fn rejects_nonfinite_boundary() {
        assert_eq!(
            QuinticTrajectory3::new(
                Vec3::new(f32::NAN, 0.0, 0.0),
                Vec3::ZERO,
                Vec3::ZERO,
                Vec3::ZERO,
                Vec3::ZERO,
                Vec3::ZERO,
                1.0
            ),
            Err(TrajectoryError::NonFiniteBoundary)
        );
    }

    #[test]
    fn reproduces_nonzero_endpoint_velocity_and_acceleration() {
        let p0 = Vec3::new(1.0, -2.0, 0.5);
        let v0 = Vec3::new(0.2, -0.1, 0.3);
        let a0 = Vec3::new(0.1, 0.2, -0.1);
        let p1 = Vec3::new(4.0, 1.0, -3.0);
        let v1 = Vec3::new(-0.4, 0.5, 0.2);
        let a1 = Vec3::new(0.3, -0.2, 0.4);
        let tr = QuinticTrajectory3::new(p0, v0, a0, p1, v1, a1, 1.75).unwrap();
        let start = tr.sample(0.0).unwrap();
        let end = tr.sample(1.75).unwrap();
        assert!((start.position_m.x - p0.x).abs() < 1.0e-5);
        assert!((start.velocity_m_s.y - v0.y).abs() < 1.0e-5);
        assert!((start.acceleration_m_s2.z - a0.z).abs() < 1.0e-5);
        assert!((end.position_m.z - p1.z).abs() < 1.0e-4);
        assert!((end.velocity_m_s.x - v1.x).abs() < 1.0e-4);
        assert!((end.acceleration_m_s2.y - a1.y).abs() < 1.0e-3);
    }

    #[test]
    fn rejects_duration_that_overflows_coefficients() {
        assert_eq!(
            QuinticTrajectory3::new(
                Vec3::ZERO,
                Vec3::ZERO,
                Vec3::ZERO,
                Vec3::new(1.0, 0.0, 0.0),
                Vec3::ZERO,
                Vec3::ZERO,
                f32::MIN_POSITIVE
            ),
            Err(TrajectoryError::NonFiniteBoundary)
        );
    }
}

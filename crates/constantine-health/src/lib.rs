#![no_std]
//! Sensor heartbeat freshness monitors and fail-closed health snapshots.

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum HeartbeatStatus {
    NeverSeen,
    Fresh,
    Stale,
    FutureTimestamp,
    InvalidTimeout,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum HeartbeatError {
    InvalidTimeout,
    NonMonotonicTimestamp,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct HeartbeatMonitor {
    timeout_ns: u64,
    last_seen_ns: Option<u64>,
}

impl HeartbeatMonitor {
    pub const fn new(timeout_ns: u64) -> Self {
        Self {
            timeout_ns,
            last_seen_ns: None,
        }
    }

    pub const fn last_seen_ns(&self) -> Option<u64> {
        self.last_seen_ns
    }

    pub fn record(&mut self, timestamp_ns: u64) -> Result<(), HeartbeatError> {
        if self.timeout_ns == 0 {
            return Err(HeartbeatError::InvalidTimeout);
        }
        if let Some(last) = self.last_seen_ns {
            if timestamp_ns <= last {
                return Err(HeartbeatError::NonMonotonicTimestamp);
            }
        }
        self.last_seen_ns = Some(timestamp_ns);
        Ok(())
    }

    pub fn status(&self, now_ns: u64) -> HeartbeatStatus {
        if self.timeout_ns == 0 {
            return HeartbeatStatus::InvalidTimeout;
        }
        let Some(last) = self.last_seen_ns else {
            return HeartbeatStatus::NeverSeen;
        };
        if last > now_ns {
            return HeartbeatStatus::FutureTimestamp;
        }
        if now_ns - last > self.timeout_ns {
            HeartbeatStatus::Stale
        } else {
            HeartbeatStatus::Fresh
        }
    }

    pub fn age_ns(&self, now_ns: u64) -> Option<u64> {
        let last = self.last_seen_ns?;
        if last > now_ns {
            None
        } else {
            Some(now_ns - last)
        }
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct SensorHealthSnapshot {
    pub imu: HeartbeatStatus,
    pub lidar: HeartbeatStatus,
    pub gnss: HeartbeatStatus,
    pub wheel_odometry: HeartbeatStatus,
}

impl SensorHealthSnapshot {
    /// Explicit simulation fixture; never use as a hardware sensor report.
    pub const fn simulation_fresh() -> Self {
        Self {
            imu: HeartbeatStatus::Fresh,
            lidar: HeartbeatStatus::Fresh,
            gnss: HeartbeatStatus::Fresh,
            wheel_odometry: HeartbeatStatus::Fresh,
        }
    }

    /// Build a snapshot from the current heartbeat monitors using one shared
    /// monotonic `now_ns` clock domain.
    pub fn from_monitors(
        now_ns: u64,
        imu: &HeartbeatMonitor,
        lidar: &HeartbeatMonitor,
        gnss: &HeartbeatMonitor,
        wheel_odometry: &HeartbeatMonitor,
    ) -> Self {
        Self {
            imu: imu.status(now_ns),
            lidar: lidar.status(now_ns),
            gnss: gnss.status(now_ns),
            wheel_odometry: wheel_odometry.status(now_ns),
        }
    }

    pub const fn all_fresh(&self) -> bool {
        matches!(self.imu, HeartbeatStatus::Fresh)
            && matches!(self.lidar, HeartbeatStatus::Fresh)
            && matches!(self.gnss, HeartbeatStatus::Fresh)
            && matches!(self.wheel_odometry, HeartbeatStatus::Fresh)
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct SensorRequirements {
    pub imu: bool,
    pub lidar: bool,
    pub gnss: bool,
    pub wheel_odometry: bool,
}

impl SensorRequirements {
    /// Fail-closed generic default: all listed sensor classes are required.
    pub const fn all_required() -> Self {
        Self {
            imu: true,
            lidar: true,
            gnss: true,
            wheel_odometry: true,
        }
    }

    /// Requirement profile for the deterministic UGV simulation fixture.
    pub const fn simulation() -> Self {
        Self {
            imu: false,
            lidar: false,
            gnss: false,
            wheel_odometry: true,
        }
    }

    pub const fn satisfied_by(&self, health: SensorHealthSnapshot) -> bool {
        (!self.imu || matches!(health.imu, HeartbeatStatus::Fresh))
            && (!self.lidar || matches!(health.lidar, HeartbeatStatus::Fresh))
            && (!self.gnss || matches!(health.gnss, HeartbeatStatus::Fresh))
            && (!self.wheel_odometry || matches!(health.wheel_odometry, HeartbeatStatus::Fresh))
    }
}

impl Default for SensorRequirements {
    fn default() -> Self {
        Self::all_required()
    }
}

/// Stable sensor identity used by the bounded heartbeat registry.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SensorKind {
    Imu,
    Lidar,
    Gnss,
    WheelOdometry,
}

/// Fixed-size heartbeat registry for a vehicle sensor set. Each sensor retains
/// its own monotonic timestamp sequence; snapshots use one shared clock domain.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct SensorHeartbeatSet {
    imu: HeartbeatMonitor,
    lidar: HeartbeatMonitor,
    gnss: HeartbeatMonitor,
    wheel_odometry: HeartbeatMonitor,
}

impl SensorHeartbeatSet {
    pub const fn new(timeout_ns: u64) -> Self {
        Self {
            imu: HeartbeatMonitor::new(timeout_ns),
            lidar: HeartbeatMonitor::new(timeout_ns),
            gnss: HeartbeatMonitor::new(timeout_ns),
            wheel_odometry: HeartbeatMonitor::new(timeout_ns),
        }
    }

    pub fn record(&mut self, sensor: SensorKind, timestamp_ns: u64) -> Result<(), HeartbeatError> {
        match sensor {
            SensorKind::Imu => self.imu.record(timestamp_ns),
            SensorKind::Lidar => self.lidar.record(timestamp_ns),
            SensorKind::Gnss => self.gnss.record(timestamp_ns),
            SensorKind::WheelOdometry => self.wheel_odometry.record(timestamp_ns),
        }
    }

    pub fn snapshot(&self, now_ns: u64) -> SensorHealthSnapshot {
        SensorHealthSnapshot::from_monitors(
            now_ns,
            &self.imu,
            &self.lidar,
            &self.gnss,
            &self.wheel_odometry,
        )
    }

    pub fn all_required_fresh(&self, now_ns: u64) -> bool {
        self.snapshot(now_ns).all_fresh()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn monitor_starts_never_seen() {
        assert_eq!(
            HeartbeatMonitor::new(10).status(100),
            HeartbeatStatus::NeverSeen
        );
    }

    #[test]
    fn freshness_boundary_is_inclusive_and_then_stale() {
        let mut m = HeartbeatMonitor::new(10);
        m.record(100).unwrap();
        assert_eq!(m.status(110), HeartbeatStatus::Fresh);
        assert_eq!(m.status(111), HeartbeatStatus::Stale);
        assert_eq!(m.age_ns(110), Some(10));
    }

    #[test]
    fn future_heartbeat_is_not_fresh() {
        let mut m = HeartbeatMonitor::new(10);
        m.record(101).unwrap();
        assert_eq!(m.status(100), HeartbeatStatus::FutureTimestamp);
        assert_eq!(m.age_ns(100), None);
    }

    #[test]
    fn rejects_nonmonotonic_timestamp_without_mutation() {
        let mut m = HeartbeatMonitor::new(10);
        m.record(100).unwrap();
        assert_eq!(m.record(100), Err(HeartbeatError::NonMonotonicTimestamp));
        assert_eq!(m.record(99), Err(HeartbeatError::NonMonotonicTimestamp));
        assert_eq!(m.last_seen_ns(), Some(100));
    }

    #[test]
    fn zero_timeout_fails_closed() {
        let mut m = HeartbeatMonitor::new(0);
        assert_eq!(m.status(1), HeartbeatStatus::InvalidTimeout);
        assert_eq!(m.record(1), Err(HeartbeatError::InvalidTimeout));
    }

    #[test]
    fn requirements_only_permit_required_fresh_sensors() {
        let h = SensorHealthSnapshot {
            imu: HeartbeatStatus::Stale,
            lidar: HeartbeatStatus::NeverSeen,
            gnss: HeartbeatStatus::NeverSeen,
            wheel_odometry: HeartbeatStatus::Fresh,
        };
        assert!(SensorRequirements::simulation().satisfied_by(h));
        assert!(!SensorRequirements::all_required().satisfied_by(h));
    }

    #[test]
    fn snapshot_aggregates_monitor_statuses_at_shared_clock() {
        let mut imu = HeartbeatMonitor::new(10);
        imu.record(100).unwrap();
        let mut lidar = HeartbeatMonitor::new(10);
        lidar.record(89).unwrap();
        let mut gnss = HeartbeatMonitor::new(10);
        gnss.record(105).unwrap();
        let mut odom = HeartbeatMonitor::new(10);
        odom.record(100).unwrap();
        let h = SensorHealthSnapshot::from_monitors(110, &imu, &lidar, &gnss, &odom);
        assert_eq!(h.imu, HeartbeatStatus::Fresh);
        assert_eq!(h.lidar, HeartbeatStatus::Stale);
        assert_eq!(h.gnss, HeartbeatStatus::Fresh);
        assert_eq!(h.wheel_odometry, HeartbeatStatus::Fresh);
    }

    #[test]
    fn sensor_registry_tracks_independent_clock_sequences_and_staleness() {
        let mut sensors = SensorHeartbeatSet::new(30);
        assert_eq!(sensors.snapshot(100).imu, HeartbeatStatus::NeverSeen);
        sensors.record(SensorKind::Imu, 90).unwrap();
        sensors.record(SensorKind::Lidar, 95).unwrap();
        sensors.record(SensorKind::Gnss, 80).unwrap();
        sensors.record(SensorKind::WheelOdometry, 99).unwrap();
        let snapshot = sensors.snapshot(100);
        assert_eq!(snapshot.imu, HeartbeatStatus::Fresh);
        assert_eq!(snapshot.lidar, HeartbeatStatus::Fresh);
        assert_eq!(snapshot.gnss, HeartbeatStatus::Fresh);
        assert_eq!(snapshot.wheel_odometry, HeartbeatStatus::Fresh);
        assert!(snapshot.all_fresh());
        assert_eq!(sensors.snapshot(101).gnss, HeartbeatStatus::Fresh);
        assert_eq!(sensors.snapshot(101).imu, HeartbeatStatus::Fresh);
        assert_eq!(sensors.snapshot(101).lidar, HeartbeatStatus::Fresh);
        assert_eq!(sensors.snapshot(101).wheel_odometry, HeartbeatStatus::Fresh);
        assert_eq!(sensors.snapshot(121).gnss, HeartbeatStatus::Stale);
        assert!(!sensors.all_required_fresh(121));
    }

    #[test]
    fn sensor_registry_rejects_timestamp_regression_per_sensor() {
        let mut sensors = SensorHeartbeatSet::new(50);
        sensors.record(SensorKind::Imu, 100).unwrap();
        assert_eq!(
            sensors.record(SensorKind::Imu, 99),
            Err(HeartbeatError::NonMonotonicTimestamp)
        );
        // A separate sensor has an independent sequence.
        assert_eq!(sensors.record(SensorKind::Lidar, 1), Ok(()));
    }

    #[test]
    fn sensor_registry_zero_timeout_fails_closed() {
        let mut sensors = SensorHeartbeatSet::new(0);
        assert_eq!(
            sensors.record(SensorKind::Gnss, 10),
            Err(HeartbeatError::InvalidTimeout)
        );
        assert!(!sensors.all_required_fresh(10));
    }
}

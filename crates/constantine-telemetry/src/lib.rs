#![no_std]

#[cfg(test)]
extern crate std;
/// Fixed-capacity telemetry history for deterministic runtimes.
use constantine_types::{ControlMode, ControlSetpoint, VehicleState};
use core::fmt::{self, Write};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TelemetryRecord {
    pub state: VehicleState,
    pub command: ControlSetpoint,
    /// True only when the software command router approved this sample.
    pub command_accepted: bool,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum RingError {
    ZeroCapacity,
}

/// FIFO ring that overwrites the oldest record when full.
/// Storage is static and allocation-free. `dropped` counts overwritten rows.
pub struct TelemetryRing<const N: usize> {
    records: [Option<TelemetryRecord>; N],
    next: usize,
    len: usize,
    dropped: u64,
}

impl<const N: usize> TelemetryRing<N> {
    pub const fn new() -> Self {
        Self {
            records: [None; N],
            next: 0,
            len: 0,
            dropped: 0,
        }
    }

    pub const fn capacity(&self) -> usize {
        N
    }
    pub const fn len(&self) -> usize {
        self.len
    }
    pub const fn is_empty(&self) -> bool {
        self.len == 0
    }
    pub const fn dropped(&self) -> u64 {
        self.dropped
    }

    pub fn push(&mut self, record: TelemetryRecord) -> Result<(), RingError> {
        if N == 0 {
            return Err(RingError::ZeroCapacity);
        }
        if self.len == N {
            self.dropped = self.dropped.saturating_add(1);
        } else {
            self.len += 1;
        }
        self.records[self.next] = Some(record);
        self.next = (self.next + 1) % N;
        Ok(())
    }

    /// Get a record by FIFO order, where index zero is the oldest retained.
    pub fn get(&self, index: usize) -> Option<TelemetryRecord> {
        if index >= self.len || N == 0 {
            return None;
        }
        let oldest = (self.next + N - self.len) % N;
        self.records[(oldest + index) % N]
    }

    pub fn clear(&mut self) {
        self.records = [None; N];
        self.next = 0;
        self.len = 0;
        self.dropped = 0;
    }
}

impl<const N: usize> Default for TelemetryRing<N> {
    fn default() -> Self {
        Self::new()
    }
}

/// Write a stable CSV header to a caller-provided formatter/writer.
pub fn write_csv_header<W: Write>(writer: &mut W) -> fmt::Result {
    writer.write_str("state_timestamp_ns,command_timestamp_ns,state_valid,position_x_m,position_y_m,position_z_m,orientation_x,orientation_y,orientation_z,orientation_w,linear_velocity_x_m_s,linear_velocity_y_m_s,linear_velocity_z_m_s,angular_velocity_x_rad_s,angular_velocity_y_rad_s,angular_velocity_z_rad_s,command_mode,command_position_x_m,command_position_y_m,command_position_z_m,command_velocity_x_m_s,command_velocity_y_m_s,command_velocity_z_m_s,command_yaw_rad,command_yaw_rate_rad_s,command_accepted\n")
}

/// Write one telemetry record as a CSV row. No allocation is performed by this
/// function; the caller controls the writer/storage policy.
pub fn write_csv_record<W: Write>(writer: &mut W, record: TelemetryRecord) -> fmt::Result {
    let s = record.state;
    let c = record.command;
    let mode = match c.mode {
        ControlMode::Disarmed => 0,
        ControlMode::Position => 1,
        ControlMode::Velocity => 2,
        ControlMode::Attitude => 3,
        ControlMode::EmergencyStop => 4,
    };
    write!(
        writer,
        "{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{}\n",
        s.timestamp.0,
        c.timestamp.0,
        s.state_valid,
        s.pose.position_m.x,
        s.pose.position_m.y,
        s.pose.position_m.z,
        s.pose.orientation.x,
        s.pose.orientation.y,
        s.pose.orientation.z,
        s.pose.orientation.w,
        s.linear_velocity_m_s.x,
        s.linear_velocity_m_s.y,
        s.linear_velocity_m_s.z,
        s.angular_velocity_rad_s.x,
        s.angular_velocity_rad_s.y,
        s.angular_velocity_rad_s.z,
        mode,
        c.position_m.x,
        c.position_m.y,
        c.position_m.z,
        c.velocity_m_s.x,
        c.velocity_m_s.y,
        c.velocity_m_s.z,
        c.yaw_rad,
        c.yaw_rate_rad_s,
        record.command_accepted
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use constantine_types::{TimestampNs, Vec3};

    fn record(t: u64) -> TelemetryRecord {
        TelemetryRecord {
            state: VehicleState {
                timestamp: TimestampNs(t),
                state_valid: true,
                ..VehicleState::default()
            },
            command: ControlSetpoint {
                timestamp: TimestampNs(t),
                velocity_m_s: Vec3::new(t as f32, 0.0, 0.0),
                ..ControlSetpoint::default()
            },
            command_accepted: true,
        }
    }

    #[test]
    fn preserves_fifo_until_full() {
        let mut r = TelemetryRing::<3>::new();
        r.push(record(1)).unwrap();
        r.push(record(2)).unwrap();
        r.push(record(3)).unwrap();
        assert_eq!(r.len(), 3);
        assert_eq!(r.get(0).unwrap().state.timestamp.0, 1);
        assert_eq!(r.get(2).unwrap().state.timestamp.0, 3);
        assert_eq!(r.dropped(), 0);
    }

    #[test]
    fn overwrites_oldest_and_tracks_drops() {
        let mut r = TelemetryRing::<2>::new();
        r.push(record(10)).unwrap();
        r.push(record(20)).unwrap();
        r.push(record(30)).unwrap();
        assert_eq!(r.get(0).unwrap().state.timestamp.0, 20);
        assert_eq!(r.get(1).unwrap().state.timestamp.0, 30);
        assert_eq!(r.dropped(), 1);
    }

    #[test]
    fn zero_capacity_fails_without_panicking() {
        let mut r = TelemetryRing::<0>::new();
        assert_eq!(r.push(record(1)), Err(RingError::ZeroCapacity));
        assert_eq!(r.get(0), None);
    }

    #[test]
    fn clear_resets_rows_and_drop_count() {
        let mut r = TelemetryRing::<1>::new();
        r.push(record(1)).unwrap();
        r.push(record(2)).unwrap();
        r.clear();
        assert!(r.is_empty());
        assert_eq!(r.dropped(), 0);
    }

    #[test]
    fn csv_header_and_record_include_command_and_state_fields() {
        use std::string::String;
        let mut output = String::new();
        write_csv_header(&mut output).unwrap();
        let record = TelemetryRecord {
            state: VehicleState {
                timestamp: TimestampNs(7),
                state_valid: true,
                pose: constantine_types::Pose3 {
                    position_m: Vec3::new(1.0, 2.0, 3.0),
                    ..constantine_types::Pose3::default()
                },
                ..VehicleState::default()
            },
            command: ControlSetpoint {
                timestamp: TimestampNs(6),
                mode: ControlMode::Velocity,
                velocity_m_s: Vec3::new(0.5, 0.0, 0.0),
                yaw_rate_rad_s: 0.2,
                ..ControlSetpoint::default()
            },
            command_accepted: true,
        };
        write_csv_record(&mut output, record).unwrap();
        assert!(output.starts_with("state_timestamp_ns,command_timestamp_ns,state_valid"));
        assert_eq!(output.lines().next().unwrap().split(',').count(), 26);
        assert_eq!(output.lines().count(), 2);
        assert!(output.contains("7,6,true,1,2,3"));
        assert!(output.ends_with(",0.2,true\n"));
    }

    #[test]
    fn csv_write_handles_empty_record_values() {
        use std::string::String;
        let mut output = String::new();
        write_csv_record(
            &mut output,
            TelemetryRecord {
                state: VehicleState::default(),
                command: ControlSetpoint::default(),
                command_accepted: false,
            },
        )
        .unwrap();
        assert!(output.contains(",0,false\n"));
    }
}

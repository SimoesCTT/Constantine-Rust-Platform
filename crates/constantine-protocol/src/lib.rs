#![no_std]
//! Small framed binary protocol primitives for byte-stream adapters.
use constantine_types::{ControlMode, ControlSetpoint, TimestampNs, Vec3};

/// Frame layout: magic(2), version(1), kind(1), length(2 LE), payload, CRC32(4 LE).
pub const MAGIC: [u8; 2] = [0xC7, 0xA5];
pub const VERSION: u8 = 2;
pub const HEADER_LEN: usize = 6;
pub const CRC_LEN: usize = 4;
pub const MAX_PAYLOAD: usize = 512;
pub const MESSAGE_SETPOINT: u8 = 0x10;
pub const MESSAGE_STATE: u8 = 0x11;
pub const MESSAGE_SAFETY_STATUS: u8 = 0x12;
pub const MESSAGE_TELEMETRY: u8 = 0x13;
pub const SETPOINT_PAYLOAD_LEN: usize = 41;

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum FrameError {
    BufferTooSmall,
    PayloadTooLarge,
    BadMagic,
    BadVersion,
    LengthMismatch,
    BadCrc,
    InvalidField,
    InvalidMode,
}

pub fn crc32(data: &[u8]) -> u32 {
    let mut crc = 0xFFFF_FFFFu32;
    for b in data {
        crc ^= *b as u32;
        for _ in 0..8 {
            crc = if crc & 1 != 0 {
                (crc >> 1) ^ 0xEDB8_8320
            } else {
                crc >> 1
            };
        }
    }
    !crc
}

pub fn encode(kind: u8, payload: &[u8], out: &mut [u8]) -> Result<usize, FrameError> {
    if payload.len() > MAX_PAYLOAD {
        return Err(FrameError::PayloadTooLarge);
    }
    let total = HEADER_LEN + payload.len() + CRC_LEN;
    if out.len() < total {
        return Err(FrameError::BufferTooSmall);
    }
    out[0] = MAGIC[0];
    out[1] = MAGIC[1];
    out[2] = VERSION;
    out[3] = kind;
    let len = payload.len() as u16;
    out[4] = len as u8;
    out[5] = (len >> 8) as u8;
    out[HEADER_LEN..HEADER_LEN + payload.len()].copy_from_slice(payload);
    let c = crc32(&out[..HEADER_LEN + payload.len()]);
    out[HEADER_LEN + payload.len()..total].copy_from_slice(&c.to_le_bytes());
    Ok(total)
}

pub fn decode<'a>(frame: &'a [u8]) -> Result<(u8, &'a [u8]), FrameError> {
    if frame.len() < HEADER_LEN + CRC_LEN {
        return Err(FrameError::BufferTooSmall);
    }
    if frame[0..2] != MAGIC {
        return Err(FrameError::BadMagic);
    }
    if frame[2] != VERSION {
        return Err(FrameError::BadVersion);
    }
    let len = u16::from_le_bytes([frame[4], frame[5]]) as usize;
    if len > MAX_PAYLOAD {
        return Err(FrameError::PayloadTooLarge);
    }
    let total = HEADER_LEN + len + CRC_LEN;
    if frame.len() != total {
        return Err(FrameError::LengthMismatch);
    }
    let expected = u32::from_le_bytes(
        frame[total - 4..total]
            .try_into()
            .map_err(|_| FrameError::LengthMismatch)?,
    );
    if crc32(&frame[..total - 4]) != expected {
        return Err(FrameError::BadCrc);
    }
    Ok((frame[3], &frame[HEADER_LEN..HEADER_LEN + len]))
}

/// Serialize shared ControlSetpoint into a fixed little-endian payload.
/// The frame envelope and CRC are added by `encode`.
pub fn encode_setpoint_payload(
    command: &ControlSetpoint,
    out: &mut [u8; SETPOINT_PAYLOAD_LEN],
) -> Result<(), FrameError> {
    if !command.position_m.is_finite()
        || !command.velocity_m_s.is_finite()
        || !command.yaw_rad.is_finite()
        || !command.yaw_rate_rad_s.is_finite()
    {
        return Err(FrameError::InvalidField);
    }
    let mode = match command.mode {
        ControlMode::Disarmed => 0,
        ControlMode::Position => 1,
        ControlMode::Velocity => 2,
        ControlMode::Attitude => 3,
        ControlMode::EmergencyStop => 4,
    };
    out[..8].copy_from_slice(&command.timestamp.0.to_le_bytes());
    out[8] = mode;
    let vals = [
        command.position_m.x,
        command.position_m.y,
        command.position_m.z,
        command.velocity_m_s.x,
        command.velocity_m_s.y,
        command.velocity_m_s.z,
        command.yaw_rad,
        command.yaw_rate_rad_s,
    ];
    for (i, v) in vals.iter().enumerate() {
        out[9 + i * 4..13 + i * 4].copy_from_slice(&v.to_le_bytes());
    }
    Ok(())
}

pub fn decode_setpoint_payload(payload: &[u8]) -> Result<ControlSetpoint, FrameError> {
    if payload.len() != SETPOINT_PAYLOAD_LEN {
        return Err(FrameError::LengthMismatch);
    }
    let timestamp = TimestampNs(u64::from_le_bytes(
        payload[..8]
            .try_into()
            .map_err(|_| FrameError::LengthMismatch)?,
    ));
    let mode = match payload[8] {
        0 => ControlMode::Disarmed,
        1 => ControlMode::Position,
        2 => ControlMode::Velocity,
        3 => ControlMode::Attitude,
        4 => ControlMode::EmergencyStop,
        _ => return Err(FrameError::InvalidMode),
    };
    let mut vals = [0.0_f32; 8];
    for (i, v) in vals.iter_mut().enumerate() {
        *v = f32::from_le_bytes(
            payload[9 + i * 4..13 + i * 4]
                .try_into()
                .map_err(|_| FrameError::LengthMismatch)?,
        );
        if !v.is_finite() {
            return Err(FrameError::InvalidField);
        }
    }
    Ok(ControlSetpoint {
        timestamp,
        mode,
        position_m: Vec3::new(vals[0], vals[1], vals[2]),
        velocity_m_s: Vec3::new(vals[3], vals[4], vals[5]),
        yaw_rad: vals[6],
        yaw_rate_rad_s: vals[7],
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn frame_roundtrip() {
        let p = b"hello";
        let mut b = [0u8; 64];
        let n = encode(7, p, &mut b).unwrap();
        let (k, v) = decode(&b[..n]).unwrap();
        assert_eq!(k, 7);
        assert_eq!(v, p);
    }
    #[test]
    fn detects_corruption() {
        let mut b = [0u8; 64];
        let n = encode(2, b"x", &mut b).unwrap();
        b[6] ^= 1;
        assert_eq!(decode(&b[..n]), Err(FrameError::BadCrc));
    }
    #[test]
    fn setpoint_payload_roundtrip() {
        let c = ControlSetpoint {
            timestamp: TimestampNs(42),
            mode: ControlMode::Velocity,
            position_m: Vec3::new(1.0, 2.0, 3.0),
            velocity_m_s: Vec3::new(0.5, 0.0, -0.5),
            yaw_rad: 1.2,
            yaw_rate_rad_s: 0.35,
        };
        let mut b = [0u8; SETPOINT_PAYLOAD_LEN];
        encode_setpoint_payload(&c, &mut b).unwrap();
        assert_eq!(decode_setpoint_payload(&b).unwrap(), c);
    }
    #[test]
    fn setpoint_rejects_nan() {
        let c = ControlSetpoint {
            velocity_m_s: Vec3::new(f32::NAN, 0.0, 0.0),
            ..ControlSetpoint::default()
        };
        let mut b = [0u8; SETPOINT_PAYLOAD_LEN];
        assert_eq!(
            encode_setpoint_payload(&c, &mut b),
            Err(FrameError::InvalidField)
        );
    }
    #[test]
    fn rejects_payload_over_protocol_limit() {
        let payload = [0u8; MAX_PAYLOAD + 1];
        let mut out = [0u8; MAX_PAYLOAD + 16];
        assert_eq!(
            encode(1, &payload, &mut out),
            Err(FrameError::PayloadTooLarge)
        );
    }
    #[test]
    fn rejects_short_output_buffer() {
        let mut out = [0u8; 14];
        assert_eq!(
            encode(1, b"hello", &mut out),
            Err(FrameError::BufferTooSmall)
        );
    }
    #[test]
    fn rejects_bad_magic() {
        let mut out = [0u8; 10];
        let n = encode(1, &[], &mut out).unwrap();
        out[0] ^= 0x01;
        assert_eq!(decode(&out[..n]), Err(FrameError::BadMagic));
    }
    #[test]
    fn rejects_bad_version() {
        let mut out = [0u8; 10];
        let n = encode(1, &[], &mut out).unwrap();
        out[2] = VERSION + 1;
        assert_eq!(decode(&out[..n]), Err(FrameError::BadVersion));
    }
    #[test]
    fn rejects_length_mismatch() {
        let mut out = [0u8; 10];
        let n = encode(1, &[], &mut out).unwrap();
        out[4] = 1;
        assert_eq!(decode(&out[..n]), Err(FrameError::LengthMismatch));
    }
    #[test]
    fn rejects_invalid_setpoint_mode() {
        let mut payload = [0u8; SETPOINT_PAYLOAD_LEN];
        payload[8] = 5;
        assert_eq!(
            decode_setpoint_payload(&payload),
            Err(FrameError::InvalidMode)
        );
    }
    #[test]
    fn crc32_matches_standard_check_value() {
        assert_eq!(crc32(b"123456789"), 0xCBF4_3926);
    }

    #[test]
    fn rejects_truncated_frame() {
        assert_eq!(
            decode(&[MAGIC[0], MAGIC[1], VERSION, 1]),
            Err(FrameError::BufferTooSmall)
        );
    }
}

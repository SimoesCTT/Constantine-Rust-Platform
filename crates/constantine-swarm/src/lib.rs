#![no_std]
//! Conservative distributed swarm helpers: bounded consensus and formation offsets.
use constantine_types::Vec3;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NeighborState {
    pub position: Vec3,
    pub velocity: Vec3,
    pub valid: bool,
}
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SwarmError {
    InvalidSelf,
    InvalidNeighbor,
    NoNeighbors,
    NonFinite,
    InvalidGain,
}

/// Single-step position consensus. Invalid neighbors are rejected, not silently skipped.
pub fn consensus_step<const N: usize>(
    self_position: Vec3,
    neighbors: &[NeighborState; N],
    gain: f32,
    max_step_m: f32,
) -> Result<Vec3, SwarmError> {
    if !self_position.is_finite() {
        return Err(SwarmError::InvalidSelf);
    }
    if !gain.is_finite() || gain < 0.0 || !max_step_m.is_finite() || max_step_m <= 0.0 {
        return Err(SwarmError::InvalidGain);
    }
    if N == 0 {
        return Err(SwarmError::NoNeighbors);
    }
    let mut sum = Vec3::ZERO;
    for n in neighbors {
        if !n.valid {
            return Err(SwarmError::InvalidNeighbor);
        }
        if !n.position.is_finite() {
            return Err(SwarmError::NonFinite);
        }
        sum.x += n.position.x - self_position.x;
        sum.y += n.position.y - self_position.y;
        sum.z += n.position.z - self_position.z;
    }
    bounded_average(sum, N, gain, max_step_m)
}

/// Velocity consensus term (neighbor average minus this vehicle's velocity), bounded in norm.
pub fn velocity_consensus_step<const N: usize>(
    self_velocity: Vec3,
    neighbors: &[NeighborState; N],
    gain: f32,
    max_delta_m_s: f32,
) -> Result<Vec3, SwarmError> {
    if !self_velocity.is_finite() {
        return Err(SwarmError::InvalidSelf);
    }
    if !gain.is_finite() || gain < 0.0 || !max_delta_m_s.is_finite() || max_delta_m_s <= 0.0 {
        return Err(SwarmError::InvalidGain);
    }
    if N == 0 {
        return Err(SwarmError::NoNeighbors);
    }
    let mut sum = Vec3::ZERO;
    for n in neighbors {
        if !n.valid {
            return Err(SwarmError::InvalidNeighbor);
        }
        if !n.velocity.is_finite() {
            return Err(SwarmError::NonFinite);
        }
        sum.x += n.velocity.x - self_velocity.x;
        sum.y += n.velocity.y - self_velocity.y;
        sum.z += n.velocity.z - self_velocity.z;
    }
    bounded_average(sum, N, gain, max_delta_m_s)
}

fn bounded_average(sum: Vec3, n: usize, gain: f32, max_norm: f32) -> Result<Vec3, SwarmError> {
    let inv = 1.0 / n as f32;
    let mut out = Vec3::new(sum.x * inv * gain, sum.y * inv * gain, sum.z * inv * gain);
    let norm = libm::sqrtf(out.x * out.x + out.y * out.y + out.z * out.z);
    if !norm.is_finite() {
        return Err(SwarmError::NonFinite);
    }
    if norm > max_norm {
        let s = max_norm / norm;
        out.x *= s;
        out.y *= s;
        out.z *= s;
    }
    Ok(out)
}

/// Offset a leader position by a formation vector, both expressed in the same frame.
pub fn formation_position(leader: Vec3, offset: Vec3) -> Result<Vec3, SwarmError> {
    if !leader.is_finite() || !offset.is_finite() {
        return Err(SwarmError::NonFinite);
    }
    let out = Vec3::new(
        leader.x + offset.x,
        leader.y + offset.y,
        leader.z + offset.z,
    );
    if !out.is_finite() {
        return Err(SwarmError::NonFinite);
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn consensus_bounded() {
        let ns = [NeighborState {
            position: Vec3::new(10.0, 0.0, 0.0),
            velocity: Vec3::ZERO,
            valid: true,
        }];
        let v = consensus_step(Vec3::ZERO, &ns, 1.0, 0.5).unwrap();
        assert!((v.x - 0.5).abs() < 1e-6);
    }
    #[test]
    fn invalid_peer_fails_closed() {
        let ns = [NeighborState {
            position: Vec3::ZERO,
            velocity: Vec3::ZERO,
            valid: false,
        }];
        assert_eq!(
            consensus_step(Vec3::ZERO, &ns, 1.0, 0.5),
            Err(SwarmError::InvalidNeighbor)
        );
    }
    #[test]
    fn velocity_consensus_bounded() {
        let ns = [NeighborState {
            position: Vec3::ZERO,
            velocity: Vec3::new(5.0, 0.0, 0.0),
            valid: true,
        }];
        let v = velocity_consensus_step(Vec3::ZERO, &ns, 1.0, 0.25).unwrap();
        assert!((v.x - 0.25).abs() < 1e-6);
    }
    #[test]
    fn zero_neighbors_rejected() {
        let ns: [NeighborState; 0] = [];
        assert_eq!(
            consensus_step(Vec3::ZERO, &ns, 1.0, 0.5),
            Err(SwarmError::NoNeighbors)
        );
    }
}

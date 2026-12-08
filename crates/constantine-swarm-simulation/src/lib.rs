#![no_std]
//! Deterministic, bounded kinematic formation simulation for N agents.
//! This is a software test model, not a flight dynamics or collision-certified simulator.

use constantine_types::Vec3;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Agent {
    pub position_m: Vec3,
    pub velocity_m_s: Vec3,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SwarmSimError {
    InvalidConfiguration,
    InvalidState,
    InvalidTimeStep,
    InvalidTarget,
    CollisionRisk,
    NotConverged,
}

pub struct FormationSimulation<const N: usize> {
    agents: [Agent; N],
    offsets_m: [Vec3; N],
    leader_target_m: Vec3,
    max_speed_m_s: f32,
    min_separation_m: f32,
    elapsed_s: f32,
}

impl<const N: usize> FormationSimulation<N> {
    pub fn new(
        initial_positions_m: [Vec3; N],
        offsets_m: [Vec3; N],
        leader_target_m: Vec3,
        max_speed_m_s: f32,
        min_separation_m: f32,
    ) -> Result<Self, SwarmSimError> {
        if N == 0
            || !leader_target_m.is_finite()
            || !max_speed_m_s.is_finite()
            || max_speed_m_s <= 0.0
            || !min_separation_m.is_finite()
            || min_separation_m <= 0.0
            || initial_positions_m.iter().any(|p| !p.is_finite())
            || offsets_m.iter().any(|p| !p.is_finite())
        {
            return Err(SwarmSimError::InvalidConfiguration);
        }
        let agents = core::array::from_fn(|i| Agent {
            position_m: initial_positions_m[i],
            velocity_m_s: Vec3::ZERO,
        });
        let simulation = Self {
            agents,
            offsets_m,
            leader_target_m,
            max_speed_m_s,
            min_separation_m,
            elapsed_s: 0.0,
        };
        simulation.check_swept_separation(&simulation.agents, &simulation.agents)?;
        Ok(simulation)
    }

    pub const fn count(&self) -> usize {
        N
    }
    pub const fn elapsed_s(&self) -> f32 {
        self.elapsed_s
    }
    pub const fn agents(&self) -> &[Agent; N] {
        &self.agents
    }

    pub fn set_leader_target(&mut self, target_m: Vec3) -> Result<(), SwarmSimError> {
        if !target_m.is_finite() {
            return Err(SwarmSimError::InvalidTarget);
        }
        self.leader_target_m = target_m;
        Ok(())
    }

    /// Integrate a bounded position-tracking step. All agent updates are computed
    /// from the previous snapshot, avoiding order-dependent update behavior.
    pub fn step(&mut self, dt_s: f32) -> Result<(), SwarmSimError> {
        if !dt_s.is_finite() || dt_s <= 0.0 || dt_s > 0.25 {
            return Err(SwarmSimError::InvalidTimeStep);
        }
        let leader = self.agents[0].position_m;
        let leader_next = move_toward(leader, self.leader_target_m, self.max_speed_m_s * dt_s)?;
        let mut next = self.agents;
        next[0].position_m = leader_next;
        next[0].velocity_m_s = difference_scaled(leader_next, leader, 1.0 / dt_s);

        for i in 1..N {
            let goal = add(leader_next, self.offsets_m[i])?;
            let current = self.agents[i].position_m;
            let next_position = move_toward(current, goal, self.max_speed_m_s * dt_s)?;
            next[i].position_m = next_position;
            next[i].velocity_m_s = difference_scaled(next_position, current, 1.0 / dt_s);
        }
        self.check_swept_separation(&self.agents, &next)?;
        self.agents = next;
        self.elapsed_s += dt_s;
        if !self.elapsed_s.is_finite() {
            return Err(SwarmSimError::InvalidState);
        }
        Ok(())
    }

    pub fn formation_error_m(&self, agent_index: usize) -> Option<f32> {
        if agent_index >= N {
            return None;
        }
        let desired = add(self.agents[0].position_m, self.offsets_m[agent_index]).ok()?;
        Some(distance(self.agents[agent_index].position_m, desired))
    }

    pub fn leader_distance_to_target_m(&self) -> f32 {
        distance(self.agents[0].position_m, self.leader_target_m)
    }

    pub fn all_converged(&self, tolerance_m: f32) -> bool {
        if !tolerance_m.is_finite()
            || tolerance_m <= 0.0
            || self.leader_distance_to_target_m() > tolerance_m
        {
            return false;
        }
        (0..N).all(|i| self.formation_error_m(i).is_some_and(|e| e <= tolerance_m))
    }

    /// Check closest approach over the full linear segment of each pair's
    /// movement, not merely endpoint distances. This catches agents crossing
    /// between simulation ticks. It remains a kinematic approximation.
    fn check_swept_separation(
        &self,
        before: &[Agent; N],
        after: &[Agent; N],
    ) -> Result<(), SwarmSimError> {
        for i in 0..N {
            for j in (i + 1)..N {
                let relative_start = subtract(before[i].position_m, before[j].position_m);
                let movement_i = subtract(after[i].position_m, before[i].position_m);
                let movement_j = subtract(after[j].position_m, before[j].position_m);
                let relative_delta = subtract(movement_i, movement_j);
                let denom = dot(relative_delta, relative_delta);
                let closest_t = if denom > 0.0 {
                    (-dot(relative_start, relative_delta) / denom).clamp(0.0, 1.0)
                } else {
                    0.0
                };
                let closest = add(relative_start, scale(relative_delta, closest_t))?;
                if length(closest) < self.min_separation_m {
                    return Err(SwarmSimError::CollisionRisk);
                }
            }
        }
        Ok(())
    }
}

fn move_toward(current: Vec3, target: Vec3, max_distance: f32) -> Result<Vec3, SwarmSimError> {
    let delta = subtract(target, current);
    let norm = length(delta);
    if !norm.is_finite() || !max_distance.is_finite() {
        return Err(SwarmSimError::InvalidState);
    }
    if norm <= max_distance || norm == 0.0 {
        return Ok(target);
    }
    let out = add(current, scale(delta, max_distance / norm))?;
    Ok(out)
}
fn add(a: Vec3, b: Vec3) -> Result<Vec3, SwarmSimError> {
    let v = Vec3::new(a.x + b.x, a.y + b.y, a.z + b.z);
    if v.is_finite() {
        Ok(v)
    } else {
        Err(SwarmSimError::InvalidState)
    }
}
fn subtract(a: Vec3, b: Vec3) -> Vec3 {
    Vec3::new(a.x - b.x, a.y - b.y, a.z - b.z)
}
fn scale(v: Vec3, s: f32) -> Vec3 {
    Vec3::new(v.x * s, v.y * s, v.z * s)
}
fn difference_scaled(a: Vec3, b: Vec3, s: f32) -> Vec3 {
    scale(subtract(a, b), s)
}
fn dot(a: Vec3, b: Vec3) -> f32 {
    a.x * b.x + a.y * b.y + a.z * b.z
}
fn length(v: Vec3) -> f32 {
    libm::sqrtf(v.x * v.x + v.y * v.y + v.z * v.z)
}
fn distance(a: Vec3, b: Vec3) -> f32 {
    length(subtract(a, b))
}

#[cfg(test)]
mod tests {
    use super::*;
    fn scenario() -> FormationSimulation<4> {
        let offsets = [
            Vec3::ZERO,
            Vec3::new(-1.0, 0.0, 0.0),
            Vec3::new(0.0, -1.0, 0.0),
            Vec3::new(-1.0, -1.0, 0.0),
        ];
        FormationSimulation::new(offsets, offsets, Vec3::new(4.0, 3.0, 1.0), 1.0, 0.75).unwrap()
    }
    #[test]
    fn formation_converges_with_bounded_speed() {
        let mut sim = scenario();
        for _ in 0..500 {
            sim.step(0.02).unwrap();
        }
        assert!(sim.all_converged(0.03));
        for agent in sim.agents() {
            let speed = length(agent.velocity_m_s);
            assert!(speed <= 1.0 + 1.0e-5);
        }
    }
    #[test]
    fn refuses_unsafe_initial_separation() {
        let p = [Vec3::ZERO, Vec3::new(0.1, 0.0, 0.0)];
        let offsets = [Vec3::ZERO, Vec3::new(-1.0, 0.0, 0.0)];
        assert_eq!(
            FormationSimulation::new(p, offsets, Vec3::new(2.0, 0.0, 0.0), 1.0, 0.5).err(),
            Some(SwarmSimError::CollisionRisk)
        );
    }
    #[test]
    fn rejects_large_timestep() {
        let mut sim = scenario();
        assert_eq!(sim.step(1.0), Err(SwarmSimError::InvalidTimeStep));
    }
    #[test]
    fn swept_collision_detects_agents_crossing_between_endpoints() {
        let positions = [Vec3::new(-1.0, 0.0, 0.0), Vec3::new(1.0, 0.0, 0.0)];
        let offsets = [Vec3::ZERO, Vec3::new(-2.0, 0.0, 0.0)];
        let mut sim =
            FormationSimulation::new(positions, offsets, Vec3::new(1.0, 0.0, 0.0), 10.0, 0.25)
                .unwrap();
        // The leader heads right and follower heads left; each can have safe
        // endpoint distance while their straight-line paths intersect.
        sim.set_leader_target(Vec3::new(1.0, 0.0, 0.0)).unwrap();
        assert_eq!(sim.step(0.2), Err(SwarmSimError::CollisionRisk));
    }

    #[test]
    fn target_must_be_finite() {
        let mut sim = scenario();
        assert_eq!(
            sim.set_leader_target(Vec3::new(f32::NAN, 0.0, 0.0)),
            Err(SwarmSimError::InvalidTarget)
        );
    }
}

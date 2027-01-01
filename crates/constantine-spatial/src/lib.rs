#![no_std]
//! Bounded 3D perception, mapping, localization and collision-aware planning.
//!
//! All storage is caller-bounded through const capacities. The scan matcher
//! is translation-only (orientation comes from an external estimator); this
//! crate is a deterministic robotics foundation, not a qualified SLAM stack.

use constantine_types::{LidarPoint, Pose3, Quaternion, TimestampNs, Vec3};

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SpatialError {
    InvalidConfiguration,
    InvalidPoint,
    CapacityExceeded,
    NonMonotonicTimestamp,
    InsufficientPoints,
    InvalidCoordinate,
    NoPath,
    InvalidMap,
}

#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub struct VoxelKey {
    pub x: i32,
    pub y: i32,
    pub z: i32,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PointCloud<const N: usize> {
    timestamp: TimestampNs,
    points: [LidarPoint; N],
    len: usize,
}

impl<const N: usize> PointCloud<N> {
    pub const fn new(timestamp: TimestampNs) -> Self {
        Self {
            timestamp,
            points: [LidarPoint {
                position_m: Vec3::ZERO,
                intensity: 0.0,
            }; N],
            len: 0,
        }
    }

    pub const fn timestamp(&self) -> TimestampNs {
        self.timestamp
    }
    pub const fn len(&self) -> usize {
        self.len
    }
    pub const fn is_empty(&self) -> bool {
        self.len == 0
    }
    pub fn points(&self) -> &[LidarPoint] {
        &self.points[..self.len]
    }

    pub fn push(&mut self, point: LidarPoint) -> Result<(), SpatialError> {
        if !point.is_finite() {
            return Err(SpatialError::InvalidPoint);
        }
        if self.len == N {
            return Err(SpatialError::CapacityExceeded);
        }
        self.points[self.len] = point;
        self.len += 1;
        Ok(())
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FilterConfig {
    pub min_range_m: f32,
    pub max_range_m: f32,
    pub min_intensity: f32,
    pub voxel_size_m: f32,
}

impl Default for FilterConfig {
    fn default() -> Self {
        Self {
            min_range_m: 0.15,
            max_range_m: 80.0,
            min_intensity: 0.0,
            voxel_size_m: 0.10,
        }
    }
}

#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub struct FilterStats {
    pub input_points: usize,
    pub rejected_nonfinite: usize,
    pub rejected_range: usize,
    pub rejected_intensity: usize,
    pub output_points: usize,
    pub merged_points: usize,
}

fn voxel_key(p: Vec3, size: f32) -> VoxelKey {
    VoxelKey {
        x: libm::floorf(p.x / size) as i32,
        y: libm::floorf(p.y / size) as i32,
        z: libm::floorf(p.z / size) as i32,
    }
}

/// Range/intensity filtering and deterministic voxel-centroid downsampling.
/// Duplicate voxels are merged without heap allocation.
pub fn preprocess<const IN: usize, const OUT: usize>(
    input: &PointCloud<IN>,
    config: FilterConfig,
) -> Result<(PointCloud<OUT>, FilterStats), SpatialError> {
    if !config.min_range_m.is_finite()
        || !config.max_range_m.is_finite()
        || !config.min_intensity.is_finite()
        || !config.voxel_size_m.is_finite()
        || config.min_range_m < 0.0
        || config.max_range_m <= config.min_range_m
        || config.voxel_size_m <= 0.0
    {
        return Err(SpatialError::InvalidConfiguration);
    }

    let mut output = PointCloud::<OUT>::new(input.timestamp());
    let mut counts = [0_u32; OUT];
    let mut stats = FilterStats {
        input_points: input.len(),
        ..FilterStats::default()
    };

    for point in input.points() {
        if !point.is_finite() {
            stats.rejected_nonfinite += 1;
            continue;
        }
        let p = point.position_m;
        let range = libm::sqrtf(p.x * p.x + p.y * p.y + p.z * p.z);
        if !range.is_finite() || range < config.min_range_m || range > config.max_range_m {
            stats.rejected_range += 1;
            continue;
        }
        if point.intensity < config.min_intensity {
            stats.rejected_intensity += 1;
            continue;
        }
        let key = voxel_key(p, config.voxel_size_m);
        let mut found = None;
        for i in 0..output.len {
            if voxel_key(output.points[i].position_m, config.voxel_size_m) == key {
                found = Some(i);
                break;
            }
        }
        if let Some(i) = found {
            let n = counts[i] as f32;
            let next = n + 1.0;
            let old = output.points[i];
            output.points[i] = LidarPoint {
                position_m: Vec3::new(
                    old.position_m.x + (p.x - old.position_m.x) / next,
                    old.position_m.y + (p.y - old.position_m.y) / next,
                    old.position_m.z + (p.z - old.position_m.z) / next,
                ),
                intensity: old.intensity + (point.intensity - old.intensity) / next,
            };
            counts[i] += 1;
            stats.merged_points += 1;
        } else {
            if output.len == OUT {
                return Err(SpatialError::CapacityExceeded);
            }
            output.push(*point)?;
            counts[output.len - 1] = 1;
        }
    }
    stats.output_points = output.len();
    Ok((output, stats))
}

/// Fixed-capacity x-sorted index. Queries prune points outside the requested
/// x interval and then perform exact Euclidean distance checks.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BoundedSpatialIndex<const N: usize> {
    points: [LidarPoint; N],
    order: [usize; N],
    len: usize,
}

impl<const N: usize> BoundedSpatialIndex<N> {
    pub const fn new() -> Self {
        Self {
            points: [LidarPoint {
                position_m: Vec3::ZERO,
                intensity: 0.0,
            }; N],
            order: [0; N],
            len: 0,
        }
    }

    pub fn build<const C: usize>(cloud: &PointCloud<C>) -> Result<Self, SpatialError> {
        if cloud.len() > N {
            return Err(SpatialError::CapacityExceeded);
        }
        let mut index = Self::new();
        for (i, point) in cloud.points().iter().enumerate() {
            index.points[i] = *point;
            index.order[i] = i;
            let mut j = i;
            while j > 0 && index.points[index.order[j - 1]].position_m.x > point.position_m.x {
                index.order[j] = index.order[j - 1];
                j -= 1;
            }
            index.order[j] = i;
        }
        index.len = cloud.len();
        Ok(index)
    }

    pub const fn len(&self) -> usize {
        self.len
    }

    pub fn nearest(&self, query: Vec3, max_distance_m: f32) -> Option<(usize, f32)> {
        if !query.is_finite() || !max_distance_m.is_finite() || max_distance_m < 0.0 {
            return None;
        }
        let max2 = max_distance_m * max_distance_m;
        if !max2.is_finite() {
            return None;
        }
        let mut best: Option<(usize, f32)> = None;
        for slot in 0..self.len {
            let i = self.order[slot];
            let p = self.points[i].position_m;
            if p.x < query.x - max_distance_m {
                continue;
            }
            if p.x > query.x + max_distance_m {
                break;
            }
            let dx = p.x - query.x;
            let dy = p.y - query.y;
            let dz = p.z - query.z;
            let d2 = dx * dx + dy * dy + dz * dz;
            if d2.is_finite() && d2 <= max2 && best.map(|b| d2 < b.1).unwrap_or(true) {
                best = Some((i, d2));
            }
        }
        best
    }

    pub fn within_radius(
        &self,
        query: Vec3,
        radius_m: f32,
        out: &mut [usize],
    ) -> Result<usize, SpatialError> {
        if !query.is_finite() || !radius_m.is_finite() || radius_m < 0.0 {
            return Err(SpatialError::InvalidConfiguration);
        }
        let r2 = radius_m * radius_m;
        if !r2.is_finite() {
            return Err(SpatialError::InvalidConfiguration);
        }
        let mut count = 0;
        for slot in 0..self.len {
            let i = self.order[slot];
            let p = self.points[i].position_m;
            if p.x < query.x - radius_m {
                continue;
            }
            if p.x > query.x + radius_m {
                break;
            }
            let dx = p.x - query.x;
            let dy = p.y - query.y;
            let dz = p.z - query.z;
            let d2 = dx * dx + dy * dy + dz * dz;
            if d2.is_finite() && d2 <= r2 {
                if count == out.len() {
                    return Err(SpatialError::CapacityExceeded);
                }
                out[count] = i;
                count += 1;
            }
        }
        Ok(count)
    }
}

impl<const N: usize> Default for BoundedSpatialIndex<N> {
    fn default() -> Self {
        Self::new()
    }
}

#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub struct VoxelCoord {
    pub x: usize,
    pub y: usize,
    pub z: usize,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum CellState {
    Unknown,
    Free,
    Occupied,
}

/// Bounded 3D occupancy volume. Unknown cells are treated as blocked by the
/// planner; callers must explicitly observe free space before traversing it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct VoxelMap<const N: usize> {
    origin_m: Vec3,
    resolution_m: f32,
    dims: [usize; 3],
    cells: [i8; N],
}

impl<const N: usize> VoxelMap<N> {
    pub fn new(origin_m: Vec3, resolution_m: f32, dims: [usize; 3]) -> Result<Self, SpatialError> {
        let cells = dims[0]
            .checked_mul(dims[1])
            .and_then(|v| v.checked_mul(dims[2]));
        if !origin_m.is_finite()
            || !resolution_m.is_finite()
            || resolution_m <= 0.0
            || dims.iter().any(|d| *d == 0)
            || cells.map(|v| v > N).unwrap_or(true)
        {
            return Err(SpatialError::InvalidMap);
        }
        Ok(Self {
            origin_m,
            resolution_m,
            dims,
            cells: [-1; N],
        })
    }

    pub const fn dims(&self) -> [usize; 3] {
        self.dims
    }
    pub const fn resolution_m(&self) -> f32 {
        self.resolution_m
    }

    fn flat_index(&self, c: VoxelCoord) -> Option<usize> {
        if c.x >= self.dims[0] || c.y >= self.dims[1] || c.z >= self.dims[2] {
            return None;
        }
        Some((c.z * self.dims[1] + c.y) * self.dims[0] + c.x)
    }

    pub fn world_to_cell(&self, p: Vec3) -> Option<VoxelCoord> {
        if !p.is_finite() {
            return None;
        }
        let x = libm::floorf((p.x - self.origin_m.x) / self.resolution_m);
        let y = libm::floorf((p.y - self.origin_m.y) / self.resolution_m);
        let z = libm::floorf((p.z - self.origin_m.z) / self.resolution_m);
        if x < 0.0
            || y < 0.0
            || z < 0.0
            || x >= self.dims[0] as f32
            || y >= self.dims[1] as f32
            || z >= self.dims[2] as f32
        {
            return None;
        }
        Some(VoxelCoord {
            x: x as usize,
            y: y as usize,
            z: z as usize,
        })
    }

    pub fn cell_center(&self, c: VoxelCoord) -> Option<Vec3> {
        self.flat_index(c)?;
        Some(Vec3::new(
            self.origin_m.x + (c.x as f32 + 0.5) * self.resolution_m,
            self.origin_m.y + (c.y as f32 + 0.5) * self.resolution_m,
            self.origin_m.z + (c.z as f32 + 0.5) * self.resolution_m,
        ))
    }

    pub fn set(&mut self, c: VoxelCoord, state: CellState) -> Result<(), SpatialError> {
        let i = self.flat_index(c).ok_or(SpatialError::InvalidCoordinate)?;
        self.cells[i] = match state {
            CellState::Unknown => -1,
            CellState::Free => 0,
            CellState::Occupied => 1,
        };
        Ok(())
    }

    pub fn state(&self, c: VoxelCoord) -> Option<CellState> {
        let i = self.flat_index(c)?;
        Some(match self.cells[i] {
            -1 => CellState::Unknown,
            0 => CellState::Free,
            _ => CellState::Occupied,
        })
    }

    pub fn is_traversable(&self, c: VoxelCoord, inflation_cells: usize) -> bool {
        if self.state(c) != Some(CellState::Free) {
            return false;
        }
        if inflation_cells > self.dims[0].max(self.dims[1]).max(self.dims[2]) {
            return false;
        }
        let r = inflation_cells as isize;
        for dz in -r..=r {
            for dy in -r..=r {
                for dx in -r..=r {
                    let x = c.x as isize + dx;
                    let y = c.y as isize + dy;
                    let z = c.z as isize + dz;
                    if x < 0 || y < 0 || z < 0 {
                        continue;
                    }
                    let n = VoxelCoord {
                        x: x as usize,
                        y: y as usize,
                        z: z as usize,
                    };
                    if let Some(s) = self.state(n) {
                        if s != CellState::Free {
                            return false;
                        }
                    }
                }
            }
        }
        true
    }

    /// Integrate one ray: intermediate cells become free and the endpoint occupied.
    pub fn integrate_ray(&mut self, origin: Vec3, endpoint: Vec3) -> Result<(), SpatialError> {
        if !origin.is_finite() || !endpoint.is_finite() {
            return Err(SpatialError::InvalidPoint);
        }
        let Some(end) = self.world_to_cell(endpoint) else {
            return Err(SpatialError::InvalidCoordinate);
        };
        let start = self.world_to_cell(origin);
        let steps_f = libm::sqrtf(
            (endpoint.x - origin.x) * (endpoint.x - origin.x)
                + (endpoint.y - origin.y) * (endpoint.y - origin.y)
                + (endpoint.z - origin.z) * (endpoint.z - origin.z),
        ) / self.resolution_m
            * 2.0;
        if !steps_f.is_finite() {
            return Err(SpatialError::InvalidPoint);
        }
        let steps = (steps_f as usize).max(1).min(100_000);
        for i in 0..steps {
            let t = i as f32 / steps as f32;
            let p = Vec3::new(
                origin.x + (endpoint.x - origin.x) * t,
                origin.y + (endpoint.y - origin.y) * t,
                origin.z + (endpoint.z - origin.z) * t,
            );
            if let Some(c) = self.world_to_cell(p) {
                if c != end {
                    let _ = self.set(c, CellState::Free);
                }
            }
        }
        self.set(end, CellState::Occupied)?;
        if start.is_none() { /* rays may originate outside the local map */ }
        Ok(())
    }

    /// Mark current and short-horizon predicted dynamic-obstacle volumes as occupied.
    /// The swept samples are conservative local planning obstacles, not a
    /// probabilistic prediction model.
    pub fn mark_dynamic_obstacles(
        &mut self,
        tracks: &[ObstacleTrack],
        prediction_horizon_s: f32,
    ) -> Result<usize, SpatialError> {
        if !prediction_horizon_s.is_finite() || prediction_horizon_s < 0.0 {
            return Err(SpatialError::InvalidConfiguration);
        }
        let mut marked = 0;
        for track in tracks {
            if !track.active {
                continue;
            }
            if !track.position_m.is_finite()
                || !track.velocity_m_s.is_finite()
                || !track.radius_m.is_finite()
                || track.radius_m <= 0.0
            {
                return Err(SpatialError::InvalidPoint);
            }
            let speed = libm::sqrtf(
                track.velocity_m_s.x * track.velocity_m_s.x
                    + track.velocity_m_s.y * track.velocity_m_s.y
                    + track.velocity_m_s.z * track.velocity_m_s.z,
            );
            if !speed.is_finite() {
                return Err(SpatialError::InvalidPoint);
            }
            let radius = track.radius_m + speed * prediction_horizon_s / 4.0;
            let expanded_radius = radius + self.resolution_m * 0.866_025_4;
            if !radius.is_finite() || !expanded_radius.is_finite() {
                return Err(SpatialError::InvalidPoint);
            }
            let expanded_radius_sq = expanded_radius * expanded_radius;
            if !expanded_radius_sq.is_finite() {
                return Err(SpatialError::InvalidPoint);
            }
            let radius_cells = (libm::ceilf(radius / self.resolution_m) as usize)
                .min(self.dims[0].max(self.dims[1]).max(self.dims[2]));
            for sample in 0..=4 {
                let t = prediction_horizon_s * sample as f32 / 4.0;
                let center = Vec3::new(
                    track.position_m.x + track.velocity_m_s.x * t,
                    track.position_m.y + track.velocity_m_s.y * t,
                    track.position_m.z + track.velocity_m_s.z * t,
                );
                let Some(c) = self.world_to_cell(center) else {
                    continue;
                };
                let r = radius_cells as isize;
                for dz in -r..=r {
                    for dy in -r..=r {
                        for dx in -r..=r {
                            let Some(x) = c.x.checked_add_signed(dx) else {
                                continue;
                            };
                            let Some(y) = c.y.checked_add_signed(dy) else {
                                continue;
                            };
                            let Some(z) = c.z.checked_add_signed(dz) else {
                                continue;
                            };
                            let candidate = VoxelCoord { x, y, z };
                            let Some(cell_center) = self.cell_center(candidate) else {
                                continue;
                            };
                            let ox = cell_center.x - center.x;
                            let oy = cell_center.y - center.y;
                            let oz = cell_center.z - center.z;
                            if ox * ox + oy * oy + oz * oz <= expanded_radius_sq {
                                self.set(candidate, CellState::Occupied)?;
                                marked += 1;
                            }
                        }
                    }
                }
            }
        }
        Ok(marked)
    }

    pub fn integrate_cloud<const C: usize>(
        &mut self,
        sensor_origin_world: Vec3,
        cloud: &PointCloud<C>,
        pose: PoseTransform,
    ) -> Result<usize, SpatialError> {
        let q = pose.orientation;
        let qn = q.norm_squared();
        if !sensor_origin_world.is_finite()
            || !pose.translation_m.is_finite()
            || !q.is_finite()
            || !qn.is_finite()
            || (qn - 1.0).abs() > 1.0e-3
        {
            return Err(SpatialError::InvalidConfiguration);
        }
        let mut integrated = 0;
        for point in cloud.points() {
            let world = pose.transform(point.position_m);
            if self.world_to_cell(world).is_some() {
                self.integrate_ray(sensor_origin_world, world)?;
                integrated += 1;
            }
        }
        Ok(integrated)
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PoseTransform {
    pub translation_m: Vec3,
    pub orientation: Quaternion,
}

impl PoseTransform {
    pub fn transform(&self, p: Vec3) -> Vec3 {
        let q = self.orientation;
        let tx = 2.0 * (q.y * p.z - q.z * p.y);
        let ty = 2.0 * (q.z * p.x - q.x * p.z);
        let tz = 2.0 * (q.x * p.y - q.y * p.x);
        Vec3::new(
            p.x + q.w * tx + (q.y * tz - q.z * ty) + self.translation_m.x,
            p.y + q.w * ty + (q.z * tx - q.x * tz) + self.translation_m.y,
            p.z + q.w * tz + (q.x * ty - q.y * tx) + self.translation_m.z,
        )
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ObstacleTrack {
    pub position_m: Vec3,
    pub velocity_m_s: Vec3,
    pub radius_m: f32,
    pub last_seen: TimestampNs,
    pub hits: u32,
    pub active: bool,
}

/// Nearest-neighbour obstacle tracker with bounded tracks and stale expiry.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DynamicObstacleTracker<const M: usize> {
    tracks: [ObstacleTrack; M],
    association_distance_m: f32,
    stale_after_ns: u64,
    max_speed_m_s: f32,
    last_update_ns: Option<TimestampNs>,
}

impl<const M: usize> DynamicObstacleTracker<M> {
    pub fn new(
        association_distance_m: f32,
        stale_after_ns: u64,
        max_speed_m_s: f32,
    ) -> Result<Self, SpatialError> {
        if !association_distance_m.is_finite()
            || association_distance_m <= 0.0
            || stale_after_ns == 0
            || !max_speed_m_s.is_finite()
            || max_speed_m_s <= 0.0
        {
            return Err(SpatialError::InvalidConfiguration);
        }
        Ok(Self {
            tracks: [ObstacleTrack::default(); M],
            association_distance_m,
            stale_after_ns,
            max_speed_m_s,
            last_update_ns: None,
        })
    }

    pub fn tracks(&self) -> &[ObstacleTrack] {
        &self.tracks
    }

    pub fn update(
        &mut self,
        timestamp: TimestampNs,
        detections: &[Vec3],
        radius_m: f32,
    ) -> Result<usize, SpatialError> {
        if !radius_m.is_finite() || radius_m <= 0.0 || detections.iter().any(|p| !p.is_finite()) {
            return Err(SpatialError::InvalidPoint);
        }
        if let Some(last) = self.last_update_ns {
            if timestamp.0 <= last.0 {
                return Err(SpatialError::NonMonotonicTimestamp);
            }
        }
        for t in &mut self.tracks {
            if t.active
                && (timestamp.0 <= t.last_seen.0
                    || timestamp.0 - t.last_seen.0 > self.stale_after_ns)
            {
                if timestamp.0 <= t.last_seen.0 {
                    return Err(SpatialError::NonMonotonicTimestamp);
                }
                *t = ObstacleTrack::default();
            }
        }
        let mut updated = 0;
        for detection in detections {
            let mut best = None;
            for (i, t) in self.tracks.iter().enumerate() {
                if !t.active || t.last_seen.0 == timestamp.0 {
                    continue;
                }
                let dt = (timestamp.0 - t.last_seen.0) as f32 * 1.0e-9;
                let predicted_x = t.position_m.x + t.velocity_m_s.x * dt;
                let predicted_y = t.position_m.y + t.velocity_m_s.y * dt;
                let predicted_z = t.position_m.z + t.velocity_m_s.z * dt;
                let dx = detection.x - predicted_x;
                let dy = detection.y - predicted_y;
                let dz = detection.z - predicted_z;
                let d2 = dx * dx + dy * dy + dz * dz;
                if dt > 0.0
                    && d2 <= self.association_distance_m * self.association_distance_m
                    && best.map(|b: (usize, f32)| d2 < b.1).unwrap_or(true)
                {
                    best = Some((i, d2));
                }
            }
            let slot = if let Some((i, _)) = best {
                i
            } else if let Some(i) = self.tracks.iter().position(|t| !t.active) {
                i
            } else {
                continue;
            };
            let old = self.tracks[slot];
            let velocity = if old.active {
                let dt = (timestamp.0 - old.last_seen.0) as f32 * 1.0e-9;
                Vec3::new(
                    (detection.x - old.position_m.x) / dt,
                    (detection.y - old.position_m.y) / dt,
                    (detection.z - old.position_m.z) / dt,
                )
            } else {
                Vec3::ZERO
            };
            let speed = libm::sqrtf(
                velocity.x * velocity.x + velocity.y * velocity.y + velocity.z * velocity.z,
            );
            if !speed.is_finite() {
                return Err(SpatialError::InvalidPoint);
            }
            let velocity = if speed > self.max_speed_m_s {
                let s = self.max_speed_m_s / speed;
                Vec3::new(velocity.x * s, velocity.y * s, velocity.z * s)
            } else {
                velocity
            };
            self.tracks[slot] = ObstacleTrack {
                position_m: *detection,
                velocity_m_s: velocity,
                radius_m,
                last_seen: timestamp,
                hits: old.hits.saturating_add(1),
                active: true,
            };
            updated += 1;
        }
        self.last_update_ns = Some(timestamp);
        Ok(updated)
    }

    pub fn expire(&mut self, now: TimestampNs) {
        for t in &mut self.tracks {
            if t.active && now.0 >= t.last_seen.0 && now.0 - t.last_seen.0 > self.stale_after_ns {
                *t = ObstacleTrack::default();
            }
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ScanMatch {
    /// Translation of current cloud relative to reference cloud.
    pub translation_m: Vec3,
    pub rms_residual_m: f32,
    pub correspondences: usize,
}

/// Deterministic centroid-translation scan registration. Point order is assumed
/// to represent correspondence; no rotation is estimated.
pub fn match_scan_translation<const N: usize>(
    reference: &PointCloud<N>,
    current: &PointCloud<N>,
    min_points: usize,
    max_rms_m: f32,
) -> Result<ScanMatch, SpatialError> {
    if min_points == 0 || !max_rms_m.is_finite() || max_rms_m < 0.0 {
        return Err(SpatialError::InvalidConfiguration);
    }
    if current.timestamp().0 <= reference.timestamp().0 {
        return Err(SpatialError::NonMonotonicTimestamp);
    }
    if reference.len() != current.len() {
        return Err(SpatialError::InsufficientPoints);
    }
    let count = reference.len();
    if count < min_points {
        return Err(SpatialError::InsufficientPoints);
    }
    let mut a = Vec3::ZERO;
    let mut b = Vec3::ZERO;
    for i in 0..count {
        a.x += reference.points[i].position_m.x;
        a.y += reference.points[i].position_m.y;
        a.z += reference.points[i].position_m.z;
        b.x += current.points[i].position_m.x;
        b.y += current.points[i].position_m.y;
        b.z += current.points[i].position_m.z;
    }
    let n = count as f32;
    a.x /= n;
    a.y /= n;
    a.z /= n;
    b.x /= n;
    b.y /= n;
    b.z /= n;
    let delta = Vec3::new(b.x - a.x, b.y - a.y, b.z - a.z);
    let mut sum = 0.0;
    for i in 0..count {
        let p = reference.points[i].position_m;
        let q = current.points[i].position_m;
        let dx = (q.x - p.x) - delta.x;
        let dy = (q.y - p.y) - delta.y;
        let dz = (q.z - p.z) - delta.z;
        sum += dx * dx + dy * dy + dz * dz;
    }
    let rms = libm::sqrtf(sum / n);
    if !delta.is_finite() || !rms.is_finite() || rms > max_rms_m {
        return Err(SpatialError::InvalidPoint);
    }
    Ok(ScanMatch {
        translation_m: delta,
        rms_residual_m: rms,
        correspondences: count,
    })
}

/// Bounded iterative closest-point configuration. ICP estimates a rigid 6-DoF
/// transform that maps points from `source` into the `reference` frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct IcpConfig {
    /// Maximum Euclidean distance for accepting a nearest-neighbor pair.
    pub max_correspondence_distance_m: f32,
    /// Minimum accepted pairs per iteration.
    pub min_correspondences: usize,
    /// Maximum ICP refinement iterations.
    pub max_iterations: usize,
    /// Stop when translation and rotation updates are both below this tolerance.
    pub transform_tolerance: f32,
    /// Reject a final registration whose pair RMS exceeds this threshold.
    pub max_rms_residual_m: f32,
}

impl Default for IcpConfig {
    fn default() -> Self {
        Self {
            max_correspondence_distance_m: 1.0,
            min_correspondences: 6,
            max_iterations: 20,
            transform_tolerance: 1.0e-4,
            max_rms_residual_m: 0.25,
        }
    }
}

/// Rigid registration result mapping source-frame points into the reference frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct IcpResult {
    pub source_to_reference: Pose3,
    pub rms_residual_m: f32,
    pub correspondences: usize,
    pub iterations: usize,
    pub converged: bool,
}

#[inline]
fn vec_add(a: Vec3, b: Vec3) -> Vec3 {
    Vec3::new(a.x + b.x, a.y + b.y, a.z + b.z)
}
#[inline]
fn vec_sub(a: Vec3, b: Vec3) -> Vec3 {
    Vec3::new(a.x - b.x, a.y - b.y, a.z - b.z)
}
#[inline]
fn vec_scale(a: Vec3, s: f32) -> Vec3 {
    Vec3::new(a.x * s, a.y * s, a.z * s)
}
#[inline]
fn vec_dot(a: Vec3, b: Vec3) -> f32 {
    a.x * b.x + a.y * b.y + a.z * b.z
}
#[inline]
fn vec_norm(a: Vec3) -> f32 {
    libm::sqrtf(vec_dot(a, a))
}
#[inline]
fn quaternion_normalized(q: Quaternion) -> Option<Quaternion> {
    let n2 = q.norm_squared();
    if !q.is_finite() || !n2.is_finite() || n2 <= 1.0e-12 {
        return None;
    }
    let inv = 1.0 / libm::sqrtf(n2);
    Some(Quaternion {
        x: q.x * inv,
        y: q.y * inv,
        z: q.z * inv,
        w: q.w * inv,
    })
}
#[inline]
fn quaternion_rotate(q: Quaternion, v: Vec3) -> Vec3 {
    // q*v*q^-1, using the vector form for unit q.
    let u = Vec3::new(q.x, q.y, q.z);
    let uv = Vec3::new(
        u.y * v.z - u.z * v.y,
        u.z * v.x - u.x * v.z,
        u.x * v.y - u.y * v.x,
    );
    let uuv = Vec3::new(
        u.y * uv.z - u.z * uv.y,
        u.z * uv.x - u.x * uv.z,
        u.x * uv.y - u.y * uv.x,
    );
    vec_add(v, vec_add(vec_scale(uv, 2.0 * q.w), vec_scale(uuv, 2.0)))
}
#[inline]
fn pose_transform(pose: Pose3, p: Vec3) -> Vec3 {
    vec_add(quaternion_rotate(pose.orientation, p), pose.position_m)
}
#[inline]
fn quaternion_multiply(a: Quaternion, b: Quaternion) -> Quaternion {
    Quaternion {
        w: a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
        x: a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        y: a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
        z: a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
    }
}

/// Solve the point-to-point rigid transform with Horn's quaternion method.
/// Input arrays are bounded by the source-cloud capacity; no heap is used.
fn rigid_transform_from_pairs<const K: usize>(
    source: &[Vec3; K],
    target: &[Vec3; K],
    count: usize,
) -> Option<Pose3> {
    if count < 3 || count > K {
        return None;
    }
    let mut cs = Vec3::ZERO;
    let mut ct = Vec3::ZERO;
    for i in 0..count {
        cs = vec_add(cs, source[i]);
        ct = vec_add(ct, target[i]);
    }
    let inv_n = 1.0 / count as f32;
    cs = vec_scale(cs, inv_n);
    ct = vec_scale(ct, inv_n);

    // Cross-covariance S = sum((source-cs) * (target-ct)^T).
    let mut s = [[0.0_f32; 3]; 3];
    for i in 0..count {
        let p = vec_sub(source[i], cs);
        let q = vec_sub(target[i], ct);
        let pv = [p.x, p.y, p.z];
        let qv = [q.x, q.y, q.z];
        for r in 0..3 {
            for c in 0..3 {
                s[r][c] += pv[r] * qv[c];
            }
        }
    }
    let (sxx, sxy, sxz) = (s[0][0], s[0][1], s[0][2]);
    let (syx, syy, syz) = (s[1][0], s[1][1], s[1][2]);
    let (szx, szy, szz) = (s[2][0], s[2][1], s[2][2]);
    // Horn's symmetric 4x4 matrix, quaternion order [w,x,y,z].
    let n = [
        [sxx + syy + szz, syz - szy, szx - sxz, sxy - syx],
        [syz - szy, sxx - syy - szz, sxy + syx, szx + sxz],
        [szx - sxz, sxy + syx, -sxx + syy - szz, syz + szy],
        [sxy - syx, szx + sxz, syz + szy, -sxx - syy + szz],
    ];
    // Power iteration on the shifted matrix keeps the iteration stable when
    // the dominant eigenvalue is negative; adding a trace-scaled shift leaves
    // eigenvectors unchanged. Fixed iteration count is deterministic.
    let scale = libm::sqrtf(n.iter().flatten().map(|v| *v * *v).sum::<f32>()).max(1.0);
    let mut qv = [1.0_f32, 0.0, 0.0, 0.0];
    for _ in 0..64 {
        let mut next = [0.0_f32; 4];
        for r in 0..4 {
            for c in 0..4 {
                next[r] += (n[r][c] + if r == c { scale } else { 0.0 }) * qv[c];
            }
        }
        let norm = libm::sqrtf(next.iter().map(|v| v * v).sum::<f32>());
        if !norm.is_finite() || norm <= 1.0e-12 {
            return None;
        }
        for v in &mut next {
            *v /= norm;
        }
        qv = next;
    }
    let rotation = quaternion_normalized(Quaternion {
        w: qv[0],
        x: qv[1],
        y: qv[2],
        z: qv[3],
    })?;
    let translation = vec_sub(ct, quaternion_rotate(rotation, cs));
    if !translation.is_finite() {
        return None;
    }
    Some(Pose3 {
        position_m: translation,
        orientation: rotation,
    })
}

/// Fixed-capacity nearest-neighbor point-to-point ICP.
///
/// Each iteration finds nearest reference points for the currently transformed
/// source cloud, estimates an incremental rigid transform with Horn's method,
/// and composes it into the source-to-reference pose. It is deterministic and
/// allocation-free, but is a local optimizer: good initial overlap and suitable
/// geometry are required. It does not claim point-to-plane ICP or SLAM.
pub fn match_scan_icp<const R: usize, const S: usize>(
    reference: &PointCloud<R>,
    source: &PointCloud<S>,
    config: IcpConfig,
) -> Result<IcpResult, SpatialError> {
    match_scan_icp_seeded(
        reference,
        source,
        config,
        Pose3 {
            position_m: Vec3::ZERO,
            orientation: Quaternion::IDENTITY,
        },
    )
}

/// Bounded point-to-point ICP initialized from a caller-provided pose prior.
/// The prior maps `source` coordinates into the `reference` frame. Supplying
/// an IMU/odometry prediction can improve convergence when scans have limited
/// overlap or appreciable inter-frame motion. The prior is validated but is
/// not treated as a measurement or a guarantee of convergence.
pub fn match_scan_icp_seeded<const R: usize, const S: usize>(
    reference: &PointCloud<R>,
    source: &PointCloud<S>,
    config: IcpConfig,
    initial_guess: Pose3,
) -> Result<IcpResult, SpatialError> {
    match_scan_icp_seeded_impl(reference, source, config, initial_guess, false)
}

/// Seeded ICP with reciprocal nearest-neighbor correspondence filtering.
/// A source point is retained only when its nearest reference point also
/// selects that same source point as its nearest transformed source neighbor.
/// This reduces many-to-one matches in clutter, at the cost of fewer pairs.
pub fn match_scan_icp_reciprocal<const R: usize, const S: usize>(
    reference: &PointCloud<R>,
    source: &PointCloud<S>,
    config: IcpConfig,
) -> Result<IcpResult, SpatialError> {
    match_scan_icp_seeded_impl(
        reference,
        source,
        config,
        Pose3 {
            position_m: Vec3::ZERO,
            orientation: Quaternion::IDENTITY,
        },
        true,
    )
}

/// Reciprocal nearest-neighbor ICP initialized from a caller-provided pose prior.
pub fn match_scan_icp_reciprocal_seeded<const R: usize, const S: usize>(
    reference: &PointCloud<R>,
    source: &PointCloud<S>,
    config: IcpConfig,
    initial_guess: Pose3,
) -> Result<IcpResult, SpatialError> {
    match_scan_icp_seeded_impl(reference, source, config, initial_guess, true)
}

/// Azimuth sectors in a [`PlaceDescriptor`] (30 degrees each).
pub const PLACE_DESCRIPTOR_SECTORS: usize = 12;
/// Radial rings in a [`PlaceDescriptor`]: 0-3 m, 3-8 m, 8-20 m, beyond 20 m.
pub const PLACE_DESCRIPTOR_RINGS: usize = 4;

/// Coarse place-recognition descriptor for one scan: a normalized
/// azimuth-sector by radial-ring occupancy histogram in the sensor frame.
/// It exists to retrieve loop-closure candidates when the estimated pose
/// has drifted too far for the pose-distance gate in
/// [`KeyframeStore::detect_loop_closure`] to ever verify them.
///
/// The descriptor is deliberately coarse. It is height-blind and
/// density-sensitive (bins hold the fraction of scan points, so a denser
/// scan of the same place shifts the histogram), and two different places
/// with similar radial layouts can collide. It therefore only *proposes*
/// candidates; [`KeyframeStore::detect_loop_closure_by_place`] still
/// requires reciprocal ICP verification before reporting a closure.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PlaceDescriptor {
    bins: [f32; PLACE_DESCRIPTOR_SECTORS * PLACE_DESCRIPTOR_RINGS],
}

/// Best rotational alignment of two descriptors: the L1 histogram distance
/// (0 for identical layouts, at most 2) minimized over whole-sector
/// azimuth shifts, and the winning shift. A shift of `s` means sector `i`
/// of the queried descriptor matches sector `i - s` of the reference, i.e.
/// the queried scan's geometry is rotated `s` sectors (30 degrees each)
/// counterclockwise relative to the reference in the sensor frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PlaceDescriptorMatch {
    pub distance: f32,
    pub sector_shift: usize,
}

/// Compute the place descriptor of a scan. An empty cloud yields an
/// all-zero descriptor, which is distance 0 from another empty cloud;
/// callers must gate on point count (the detection methods do).
pub fn place_descriptor<const P: usize>(cloud: &PointCloud<P>) -> PlaceDescriptor {
    let mut bins = [0.0_f32; PLACE_DESCRIPTOR_SECTORS * PLACE_DESCRIPTOR_RINGS];
    let mut counted = 0_usize;
    for point in cloud.points() {
        let p = point.position_m;
        let range = libm::sqrtf(p.x * p.x + p.y * p.y);
        // Azimuth is undefined at the sensor origin (and below any real
        // LiDAR's minimum range); such points carry no place layout.
        if range < 0.05 {
            continue;
        }
        counted += 1;
        let ring = if range < 3.0 {
            0
        } else if range < 8.0 {
            1
        } else if range < 20.0 {
            2
        } else {
            3
        };
        // atan2 in (-pi, pi]; fold to [0, 2pi) and quantize to sectors.
        let mut azimuth = libm::atan2f(p.y, p.x);
        if azimuth < 0.0 {
            azimuth += 2.0 * core::f32::consts::PI;
        }
        let sector = ((azimuth / (2.0 * core::f32::consts::PI))
            * PLACE_DESCRIPTOR_SECTORS as f32) as usize;
        let sector = sector.min(PLACE_DESCRIPTOR_SECTORS - 1);
        bins[sector * PLACE_DESCRIPTOR_RINGS + ring] += 1.0;
    }
    if counted == 0 {
        return PlaceDescriptor { bins };
    }
    let inv = 1.0 / counted as f32;
    for bin in &mut bins {
        *bin *= inv;
    }
    PlaceDescriptor { bins }
}

impl PlaceDescriptor {
    /// Normalized histogram bins, sector-major: `sector * RINGS + ring`.
    pub fn bins(&self) -> &[f32; PLACE_DESCRIPTOR_SECTORS * PLACE_DESCRIPTOR_RINGS] {
        &self.bins
    }

    /// Rotationally invariant distance to `reference`: the minimum L1
    /// histogram distance over all whole-sector azimuth shifts, with the
    /// winning shift (ties keep the smallest shift). The shift doubles as
    /// a coarse yaw estimate for seeding registration.
    pub fn best_alignment(&self, reference: &PlaceDescriptor) -> PlaceDescriptorMatch {
        let mut best = PlaceDescriptorMatch {
            distance: f32::MAX,
            sector_shift: 0,
        };
        for shift in 0..PLACE_DESCRIPTOR_SECTORS {
            let mut distance = 0.0_f32;
            for sector in 0..PLACE_DESCRIPTOR_SECTORS {
                let reference_sector =
                    (sector + PLACE_DESCRIPTOR_SECTORS - shift) % PLACE_DESCRIPTOR_SECTORS;
                for ring in 0..PLACE_DESCRIPTOR_RINGS {
                    distance += (self.bins[sector * PLACE_DESCRIPTOR_RINGS + ring]
                        - reference.bins[reference_sector * PLACE_DESCRIPTOR_RINGS + ring])
                        .abs();
                }
            }
            if distance < best.distance {
                best = PlaceDescriptorMatch {
                    distance,
                    sector_shift: shift,
                };
            }
        }
        best
    }
}

/// Place-recognition loop-closure gates. Unlike [`LoopClosureConfig`]
/// there is no estimated-pose-distance gate: candidates are retrieved by
/// descriptor similarity however far the pose estimate has drifted, then
/// verified by reciprocal ICP seeded with the descriptor's coarse yaw.
/// The physical revisit must still lie within `max_correction_m` of the
/// keyframe sensor origin for registration to verify it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PlaceRecognitionConfig {
    /// Minimum keyframe-index gap between the current scan and a candidate.
    pub min_keyframe_separation: usize,
    /// Maximum descriptor L1 distance (0..=2) for a candidate.
    pub max_descriptor_distance: f32,
    /// Maximum accepted registration translation (m) from the keyframe
    /// sensor origin.
    pub max_correction_m: f32,
    /// Minimum fraction of current-scan points in accepted correspondences.
    pub min_inlier_ratio: f32,
    /// Registration settings used to verify each candidate.
    pub icp: IcpConfig,
}

impl Default for PlaceRecognitionConfig {
    fn default() -> Self {
        Self {
            min_keyframe_separation: 10,
            max_descriptor_distance: 0.35,
            max_correction_m: 5.0,
            min_inlier_ratio: 0.5,
            icp: IcpConfig::default(),
        }
    }
}

fn validate_icp_config(icp: IcpConfig) -> Result<(), SpatialError> {
    if icp.min_correspondences < 3
        || icp.max_iterations == 0
        || !icp.max_correspondence_distance_m.is_finite()
        || icp.max_correspondence_distance_m <= 0.0
        || !icp.transform_tolerance.is_finite()
        || icp.transform_tolerance <= 0.0
        || !icp.max_rms_residual_m.is_finite()
        || icp.max_rms_residual_m < 0.0
    {
        return Err(SpatialError::InvalidConfiguration);
    }
    Ok(())
}

/// Loop-closure detection gates. A candidate keyframe must be old enough
/// (temporal exclusion, so a vehicle never "closes" against its own recent
/// scans), near enough in estimated pose to be a plausible revisit, and the
/// verifying registration must explain enough of the current scan.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LoopClosureConfig {
    /// Minimum keyframe-index gap between the current scan and a candidate.
    pub min_keyframe_separation: usize,
    /// Maximum estimated-pose distance (m) for a candidate, and also the
    /// maximum accepted correction translation (m): a registration that has
    /// to move the scan further than the pose uncertainty is not trusted.
    pub max_candidate_distance_m: f32,
    /// Minimum fraction of current-scan points in accepted correspondences.
    pub min_inlier_ratio: f32,
    /// Registration settings used to verify each candidate.
    pub icp: IcpConfig,
}

impl Default for LoopClosureConfig {
    fn default() -> Self {
        Self {
            min_keyframe_separation: 10,
            max_candidate_distance_m: 5.0,
            min_inlier_ratio: 0.5,
            icp: IcpConfig::default(),
        }
    }
}

/// A verified loop closure: the current scan re-observes `keyframe_id`.
/// `current_to_keyframe` maps current sensor-frame points into the keyframe
/// sensor frame; composing it with the keyframe pose gives a drift-corrected
/// current pose estimate for a pose-graph layer above this crate.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LoopClosure {
    pub keyframe_id: u64,
    pub current_id: u64,
    pub current_to_keyframe: Pose3,
    pub rms_residual_m: f32,
    pub correspondences: usize,
    pub inlier_ratio: f32,
    pub estimated_pose_distance_m: f32,
}

#[derive(Clone, Copy, Debug, PartialEq)]
struct Keyframe<const P: usize> {
    id: u64,
    pose: Pose3,
    cloud: PointCloud<P>,
    descriptor: PlaceDescriptor,
}

fn validate_pose(pose: Pose3) -> Result<(), SpatialError> {
    let norm_squared = pose.orientation.norm_squared();
    if !pose.position_m.is_finite()
        || !pose.orientation.is_finite()
        || !norm_squared.is_finite()
        || (norm_squared - 1.0).abs() > 1.0e-3
    {
        return Err(SpatialError::InvalidConfiguration);
    }
    Ok(())
}

/// Fixed-capacity keyframe store for loop-closure detection. Storage is
/// caller-bounded and fail-closed: inserting into a full store is an error,
/// never a silent eviction, so a caller decides its own retention policy.
/// Keyframe ids are assigned monotonically from 0 in insertion order, and
/// scan timestamps must be strictly increasing.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct KeyframeStore<const K: usize, const P: usize> {
    entries: [Option<Keyframe<P>>; K],
    len: usize,
    next_id: u64,
}

impl<const K: usize, const P: usize> KeyframeStore<K, P> {
    pub const fn new() -> Self {
        Self {
            entries: [None; K],
            len: 0,
            next_id: 0,
        }
    }

    pub const fn len(&self) -> usize {
        self.len
    }

    pub const fn is_empty(&self) -> bool {
        self.len == 0
    }

    /// Id the next inserted (or currently queried) scan will carry.
    pub const fn next_id(&self) -> u64 {
        self.next_id
    }

    /// Store a keyframe scan with its estimated world pose. Returns the
    /// assigned keyframe id.
    pub fn insert(
        &mut self,
        pose: Pose3,
        cloud: PointCloud<P>,
    ) -> Result<u64, SpatialError> {
        validate_pose(pose)?;
        if cloud.is_empty() {
            return Err(SpatialError::InsufficientPoints);
        }
        if self.len > 0 {
            if let Some(previous) = self.entries[self.len - 1] {
                if cloud.timestamp().0 <= previous.cloud.timestamp().0 {
                    return Err(SpatialError::NonMonotonicTimestamp);
                }
            }
        }
        if self.len == K {
            return Err(SpatialError::CapacityExceeded);
        }
        let id = self.next_id;
        let descriptor = place_descriptor(&cloud);
        self.entries[self.len] = Some(Keyframe {
            id,
            pose,
            cloud,
            descriptor,
        });
        self.len += 1;
        self.next_id += 1;
        Ok(id)
    }

    /// Check whether the current scan closes a loop against a stored
    /// keyframe. Candidates passing the temporal-exclusion and pose-distance
    /// gates are verified with reciprocal seeded ICP, seeded from the
    /// relative estimated pose; a closure is reported only when the
    /// registration converges, explains at least `min_inlier_ratio` of the
    /// current scan, and its correction stays within the pose-uncertainty
    /// bound. Among verified candidates the lowest RMS residual wins
    /// (ties keep the older keyframe). `Ok(None)` means no candidate
    /// verified; it is not evidence that the vehicle has not revisited a
    /// place outside the configured gates.
    ///
    /// This is detection plus a relative-pose measurement only: feed the
    /// result to [`PoseGraph::add_loop_closure_edge`] to distribute the
    /// correction across keyframe poses. There is no map merging or
    /// global SLAM here.
    pub fn detect_loop_closure(
        &self,
        current_pose: Pose3,
        current_cloud: &PointCloud<P>,
        config: LoopClosureConfig,
    ) -> Result<Option<LoopClosure>, SpatialError> {
        if config.min_keyframe_separation == 0
            || !config.max_candidate_distance_m.is_finite()
            || config.max_candidate_distance_m <= 0.0
            || !config.min_inlier_ratio.is_finite()
            || config.min_inlier_ratio <= 0.0
            || config.min_inlier_ratio > 1.0
        {
            return Err(SpatialError::InvalidConfiguration);
        }
        validate_icp_config(config.icp)?;
        validate_pose(current_pose)?;
        if current_cloud.len() < config.icp.min_correspondences {
            return Err(SpatialError::InsufficientPoints);
        }
        if self.len > 0 {
            if let Some(latest) = self.entries[self.len - 1] {
                if current_cloud.timestamp().0 <= latest.cloud.timestamp().0 {
                    return Err(SpatialError::NonMonotonicTimestamp);
                }
            }
        }

        let current_id = self.next_id;
        let mut best: Option<LoopClosure> = None;
        for entry in self.entries[..self.len].iter() {
            let keyframe = match entry {
                Some(keyframe) => keyframe,
                None => continue,
            };
            if current_id - keyframe.id < config.min_keyframe_separation as u64 {
                continue;
            }
            let pose_delta = vec_sub(current_pose.position_m, keyframe.pose.position_m);
            let pose_distance = vec_norm(pose_delta);
            if !pose_distance.is_finite() || pose_distance > config.max_candidate_distance_m {
                continue;
            }
            // Seed: relative estimated pose, mapping current sensor points
            // into the keyframe sensor frame.
            let inverse_keyframe_rotation = Quaternion {
                x: -keyframe.pose.orientation.x,
                y: -keyframe.pose.orientation.y,
                z: -keyframe.pose.orientation.z,
                w: keyframe.pose.orientation.w,
            };
            let seed = Pose3 {
                position_m: quaternion_rotate(inverse_keyframe_rotation, pose_delta),
                orientation: quaternion_normalized(quaternion_multiply(
                    inverse_keyframe_rotation,
                    current_pose.orientation,
                ))
                .ok_or(SpatialError::InvalidConfiguration)?,
            };
            let result = match match_scan_icp_reciprocal_seeded(
                &keyframe.cloud,
                current_cloud,
                config.icp,
                seed,
            ) {
                Ok(result) => result,
                Err(_) => continue,
            };
            let inlier_ratio =
                result.correspondences as f32 / current_cloud.len() as f32;
            if !result.converged
                || inlier_ratio < config.min_inlier_ratio
                || vec_norm(result.source_to_reference.position_m)
                    > config.max_candidate_distance_m
            {
                continue;
            }
            let closure = LoopClosure {
                keyframe_id: keyframe.id,
                current_id,
                current_to_keyframe: result.source_to_reference,
                rms_residual_m: result.rms_residual_m,
                correspondences: result.correspondences,
                inlier_ratio,
                estimated_pose_distance_m: pose_distance,
            };
            if best
                .map(|previous| closure.rms_residual_m < previous.rms_residual_m)
                .unwrap_or(true)
            {
                best = Some(closure);
            }
        }
        Ok(best)
    }

    /// Check whether the current scan closes a loop against a stored
    /// keyframe, retrieving candidates by place descriptor instead of
    /// estimated-pose distance. This is the path for a revisit whose pose
    /// estimate has drifted beyond [`LoopClosureConfig`]'s distance gate:
    /// `current_pose` is used only to report `estimated_pose_distance_m`,
    /// never to gate or seed. Candidates behind the temporal-exclusion
    /// gate whose descriptor distance is within
    /// `config.max_descriptor_distance` are verified with reciprocal ICP
    /// seeded by the descriptor's coarse yaw alignment (zero translation:
    /// the physical revisit must be within `config.max_correction_m` of
    /// the keyframe sensor origin). A closure is reported only when
    /// registration converges, explains at least `min_inlier_ratio` of the
    /// current scan, and stays within the correction bound; among verified
    /// candidates the lowest RMS residual wins (ties keep the older
    /// keyframe). `Ok(None)` means no candidate verified; a descriptor
    /// collision alone never reports a closure.
    pub fn detect_loop_closure_by_place(
        &self,
        current_pose: Pose3,
        current_cloud: &PointCloud<P>,
        config: PlaceRecognitionConfig,
    ) -> Result<Option<LoopClosure>, SpatialError> {
        if config.min_keyframe_separation == 0
            || !config.max_descriptor_distance.is_finite()
            || config.max_descriptor_distance <= 0.0
            || config.max_descriptor_distance > 2.0
            || !config.max_correction_m.is_finite()
            || config.max_correction_m <= 0.0
            || !config.min_inlier_ratio.is_finite()
            || config.min_inlier_ratio <= 0.0
            || config.min_inlier_ratio > 1.0
        {
            return Err(SpatialError::InvalidConfiguration);
        }
        validate_icp_config(config.icp)?;
        validate_pose(current_pose)?;
        if current_cloud.len() < config.icp.min_correspondences {
            return Err(SpatialError::InsufficientPoints);
        }
        if self.len > 0 {
            if let Some(latest) = self.entries[self.len - 1] {
                if current_cloud.timestamp().0 <= latest.cloud.timestamp().0 {
                    return Err(SpatialError::NonMonotonicTimestamp);
                }
            }
        }

        let current_id = self.next_id;
        let current_descriptor = place_descriptor(current_cloud);
        let mut best: Option<LoopClosure> = None;
        for entry in self.entries[..self.len].iter() {
            let keyframe = match entry {
                Some(keyframe) => keyframe,
                None => continue,
            };
            if current_id - keyframe.id < config.min_keyframe_separation as u64 {
                continue;
            }
            let alignment = current_descriptor.best_alignment(&keyframe.descriptor);
            if !alignment.distance.is_finite()
                || alignment.distance > config.max_descriptor_distance
            {
                continue;
            }
            // Seed: undo the descriptor's sector rotation. A shift of s
            // means current geometry is rotated s sectors counterclockwise
            // from the keyframe's, so mapping current points into the
            // keyframe frame starts from a yaw of -s sectors.
            let half_yaw = -(alignment.sector_shift as f32) * core::f32::consts::PI
                / PLACE_DESCRIPTOR_SECTORS as f32;
            let seed = Pose3 {
                position_m: Vec3::ZERO,
                orientation: Quaternion {
                    x: 0.0,
                    y: 0.0,
                    z: libm::sinf(half_yaw),
                    w: libm::cosf(half_yaw),
                },
            };
            let result = match match_scan_icp_reciprocal_seeded(
                &keyframe.cloud,
                current_cloud,
                config.icp,
                seed,
            ) {
                Ok(result) => result,
                Err(_) => continue,
            };
            let inlier_ratio = result.correspondences as f32 / current_cloud.len() as f32;
            if !result.converged
                || inlier_ratio < config.min_inlier_ratio
                || vec_norm(result.source_to_reference.position_m) > config.max_correction_m
            {
                continue;
            }
            let closure = LoopClosure {
                keyframe_id: keyframe.id,
                current_id,
                current_to_keyframe: result.source_to_reference,
                rms_residual_m: result.rms_residual_m,
                correspondences: result.correspondences,
                inlier_ratio,
                estimated_pose_distance_m: vec_norm(vec_sub(
                    current_pose.position_m,
                    keyframe.pose.position_m,
                )),
            };
            if best
                .map(|previous| closure.rms_residual_m < previous.rms_residual_m)
                .unwrap_or(true)
            {
                best = Some(closure);
            }
        }
        Ok(best)
    }
}

impl<const K: usize, const P: usize> Default for KeyframeStore<K, P> {
    fn default() -> Self {
        Self::new()
    }
}

fn pose_compose(a: Pose3, b: Pose3) -> Pose3 {
    Pose3 {
        position_m: vec_add(a.position_m, quaternion_rotate(a.orientation, b.position_m)),
        orientation: quaternion_normalized(quaternion_multiply(a.orientation, b.orientation))
            .unwrap_or(a.orientation),
    }
}

fn pose_inverse(pose: Pose3) -> Pose3 {
    let inverse_orientation = Quaternion {
        x: -pose.orientation.x,
        y: -pose.orientation.y,
        z: -pose.orientation.z,
        w: pose.orientation.w,
    };
    Pose3 {
        position_m: vec_scale(
            quaternion_rotate(inverse_orientation, pose.position_m),
            -1.0,
        ),
        orientation: inverse_orientation,
    }
}

/// Smallest rotation angle (radians) between two orientations.
fn orientation_angle_between(a: Quaternion, b: Quaternion) -> f32 {
    let relative = quaternion_multiply(
        Quaternion {
            x: -a.x,
            y: -a.y,
            z: -a.z,
            w: a.w,
        },
        b,
    );
    2.0 * libm::acosf(relative.w.abs().min(1.0))
}

/// Move `from` a fraction `alpha` of the way toward `to`: linear in
/// position, normalized-linear (nlerp, sign-aligned) in orientation. Exact
/// for the small corrections pose-graph relaxation makes; it is not a
/// constant-angular-velocity slerp for large rotations.
fn pose_lerp(from: Pose3, to: Pose3, alpha: f32) -> Pose3 {
    let sign = if from.orientation.x * to.orientation.x
        + from.orientation.y * to.orientation.y
        + from.orientation.z * to.orientation.z
        + from.orientation.w * to.orientation.w
        < 0.0
    {
        -1.0
    } else {
        1.0
    };
    let blended = Quaternion {
        x: from.orientation.x + alpha * (sign * to.orientation.x - from.orientation.x),
        y: from.orientation.y + alpha * (sign * to.orientation.y - from.orientation.y),
        z: from.orientation.z + alpha * (sign * to.orientation.z - from.orientation.z),
        w: from.orientation.w + alpha * (sign * to.orientation.w - from.orientation.w),
    };
    Pose3 {
        position_m: vec_add(
            from.position_m,
            vec_scale(vec_sub(to.position_m, from.position_m), alpha),
        ),
        orientation: quaternion_normalized(blended).unwrap_or(from.orientation),
    }
}

/// One relative-pose constraint: `relative` is the measured pose of node
/// `to` expressed in node `from`'s frame, i.e. `T_from^-1 * T_to`.
/// `weight` is a normalized confidence in `(0, 1]`, used relative to the
/// other edges incident on a node: 1.0 is a fully trusted measurement
/// (typical odometry), lower values pull less against competing edges (a
/// loop closure verified by ICP might use its inlier ratio).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PoseGraphEdge {
    pub from: usize,
    pub to: usize,
    pub relative: Pose3,
    pub weight: f32,
}

/// Pose-graph relaxation settings.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PoseGraphConfig {
    pub max_iterations: usize,
    /// Fraction of the way each node moves toward the weighted average of
    /// the poses its incident edges imply, per sweep, in `(0, 1]`.
    pub step: f32,
    /// Convergence threshold applied to both the largest position
    /// correction (m) and the largest orientation correction (rad) in a
    /// sweep.
    pub tolerance: f32,
    /// Huber robust-kernel threshold on an edge's combined residual norm
    /// `sqrt(translation_m^2 + rotation_rad^2)`. An edge whose residual
    /// exceeds the threshold is down-weighted by `threshold / residual`
    /// for that sweep (iteratively reweighted least squares), so a false
    /// loop closure pulls with bounded force instead of dragging the
    /// graph to a least-squares compromise with it. Consistent edges are
    /// unaffected once their residual falls below the threshold, so a
    /// genuine closure still closes fully. `0.0` disables the kernel and
    /// restores plain least-squares relaxation.
    pub robust_threshold: f32,
}

impl Default for PoseGraphConfig {
    fn default() -> Self {
        Self {
            max_iterations: 200,
            step: 1.0,
            tolerance: 1.0e-5,
            robust_threshold: 1.0,
        }
    }
}

/// Outcome of [`PoseGraph::optimize`]. Cost is the raw weighted sum over
/// edges of squared translation residual (m^2) plus squared rotation
/// residual (rad^2), before any robust down-weighting; it is a
/// diagnostic, not a calibrated likelihood. A large final cost together
/// with down-weighted edges points at a rejected outlier measurement.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PoseGraphResult {
    pub iterations: usize,
    pub converged: bool,
    pub initial_cost: f32,
    pub final_cost: f32,
    pub max_correction_m: f32,
    pub max_correction_rad: f32,
    /// Edges whose final residual exceeds the robust threshold and were
    /// therefore down-weighted in the last sweep (0 when the kernel is
    /// disabled). These are candidate false closures to inspect, not
    /// proof of falsity: a genuine closure the graph has not yet
    /// absorbed also counts until its residual falls.
    pub robust_downweighted_edges: usize,
}

/// Bounded pose graph over keyframe poses, optimized by deterministic
/// relaxation (Jacobi style): each sweep computes, for every node, the
/// confidence-weighted average of the poses its incident edges imply, then
/// moves every node a `step` fraction toward that average. Averaging —
/// rather than satisfying edges one at a time — means contradictory
/// measurements settle at a compromise instead of the last edge winning.
/// Node 0 is
/// the anchor and never moves, fixing the gauge; every other node must be
/// connected to it through edges or optimization fails closed with
/// [`SpatialError::InvalidMap`] instead of leaving an unanchored component
/// to drift. Storage is caller-bounded and fail-closed like
/// [`KeyframeStore`]; there is no heap allocation. A Huber robust kernel
/// (see [`PoseGraphConfig::robust_threshold`]) bounds the pull of any
/// single edge, so a false loop closure distorts the graph far less than
/// under plain least squares — but it still distorts it, so closures
/// should still be gated before adding them (as `detect_loop_closure`
/// does). This distributes
/// drift across the graph; it is not map merging or global SLAM.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PoseGraph<const N: usize, const E: usize> {
    poses: [Option<Pose3>; N],
    node_len: usize,
    edges: [Option<PoseGraphEdge>; E],
    edge_len: usize,
}

impl<const N: usize, const E: usize> PoseGraph<N, E> {
    pub const fn new() -> Self {
        Self {
            poses: [None; N],
            node_len: 0,
            edges: [None; E],
            edge_len: 0,
        }
    }

    pub const fn node_count(&self) -> usize {
        self.node_len
    }

    pub const fn edge_count(&self) -> usize {
        self.edge_len
    }

    pub fn pose(&self, node: usize) -> Option<Pose3> {
        self.poses.get(node).copied().flatten()
    }

    pub fn edge(&self, index: usize) -> Option<PoseGraphEdge> {
        self.edges.get(index).copied().flatten()
    }

    /// Add a node with its estimated world pose. Returns the node index;
    /// node 0 is the anchor during optimization.
    pub fn add_node(&mut self, pose: Pose3) -> Result<usize, SpatialError> {
        validate_pose(pose)?;
        if self.node_len == N {
            return Err(SpatialError::CapacityExceeded);
        }
        let index = self.node_len;
        self.poses[index] = Some(pose);
        self.node_len += 1;
        Ok(index)
    }

    /// Add a relative-pose constraint between two existing nodes.
    /// Duplicate edges are allowed (independent measurements of the same
    /// pair); self-edges are not.
    pub fn add_edge(
        &mut self,
        from: usize,
        to: usize,
        relative: Pose3,
        weight: f32,
    ) -> Result<(), SpatialError> {
        if from >= self.node_len || to >= self.node_len || from == to {
            return Err(SpatialError::InvalidMap);
        }
        validate_pose(relative)?;
        if !weight.is_finite() || weight <= 0.0 || weight > 1.0 {
            return Err(SpatialError::InvalidConfiguration);
        }
        if self.edge_len == E {
            return Err(SpatialError::CapacityExceeded);
        }
        self.edges[self.edge_len] = Some(PoseGraphEdge {
            from,
            to,
            relative,
            weight,
        });
        self.edge_len += 1;
        Ok(())
    }

    /// Add a verified loop closure as an edge from the keyframe node to
    /// the current node. The closure measures `current_to_keyframe`, so
    /// the edge's relative pose (current expressed in the keyframe frame)
    /// is its inverse.
    pub fn add_loop_closure_edge(
        &mut self,
        keyframe_node: usize,
        current_node: usize,
        closure: &LoopClosure,
        weight: f32,
    ) -> Result<(), SpatialError> {
        if !closure.rms_residual_m.is_finite()
            || closure.rms_residual_m < 0.0
            || !closure.inlier_ratio.is_finite()
            || closure.inlier_ratio <= 0.0
            || closure.inlier_ratio > 1.0
        {
            return Err(SpatialError::InvalidConfiguration);
        }
        validate_pose(closure.current_to_keyframe)?;
        self.add_edge(
            keyframe_node,
            current_node,
            pose_inverse(closure.current_to_keyframe),
            weight,
        )
    }

    /// Combined residual norm of one edge at the current poses:
    /// `sqrt(translation_m^2 + rotation_rad^2)`.
    fn edge_residual(&self, edge: &PoseGraphEdge) -> Option<f32> {
        let from_pose = self.pose(edge.from)?;
        let to_pose = self.pose(edge.to)?;
        let predicted = pose_compose(pose_inverse(from_pose), to_pose);
        let translation = vec_sub(predicted.position_m, edge.relative.position_m);
        let rotation =
            orientation_angle_between(edge.relative.orientation, predicted.orientation);
        Some(libm::sqrtf(
            vec_dot(translation, translation) + rotation * rotation,
        ))
    }

    fn cost(&self) -> f32 {
        let mut total = 0.0_f32;
        for edge in self.edges[..self.edge_len].iter().flatten() {
            if let Some(residual) = self.edge_residual(edge) {
                total += edge.weight * residual * residual;
            }
        }
        total
    }

    /// Relax the graph toward consistency with its edges, in place.
    /// `converged` means corrections fell below tolerance, not that the
    /// cost reached zero: mutually inconsistent measurements converge to
    /// a compromise with residual cost, which `final_cost` reports. When
    /// the iteration budget runs out first, `converged` is false with
    /// the cost actually reached.
    pub fn optimize(
        &mut self,
        config: PoseGraphConfig,
    ) -> Result<PoseGraphResult, SpatialError> {
        if config.max_iterations == 0
            || !config.step.is_finite()
            || config.step <= 0.0
            || config.step > 1.0
            || !config.tolerance.is_finite()
            || config.tolerance <= 0.0
            || !config.robust_threshold.is_finite()
            || config.robust_threshold < 0.0
        {
            return Err(SpatialError::InvalidConfiguration);
        }
        if self.node_len < 2 || self.edge_len == 0 {
            return Err(SpatialError::InvalidMap);
        }
        // Every node must reach the anchor (node 0) through edges; an
        // unconnected component has gauge freedom and must not silently
        // keep its drifted poses.
        let mut visited = [false; N];
        let mut stack = [0_usize; N];
        let mut stack_len = 1_usize;
        visited[0] = true;
        while stack_len > 0 {
            stack_len -= 1;
            let node = stack[stack_len];
            for edge in self.edges[..self.edge_len].iter().flatten() {
                let neighbour = if edge.from == node {
                    edge.to
                } else if edge.to == node {
                    edge.from
                } else {
                    continue;
                };
                if !visited[neighbour] {
                    visited[neighbour] = true;
                    stack[stack_len] = neighbour;
                    stack_len += 1;
                }
            }
        }
        if visited[..self.node_len].iter().any(|seen| !seen) {
            return Err(SpatialError::InvalidMap);
        }

        let initial_cost = self.cost();
        let mut result = PoseGraphResult {
            iterations: 0,
            converged: false,
            initial_cost,
            final_cost: initial_cost,
            max_correction_m: 0.0,
            max_correction_rad: 0.0,
            robust_downweighted_edges: 0,
        };
        for iteration in 1..=config.max_iterations {
            // Accumulate the poses incident edges imply for each node,
            // from the sweep-start snapshot, then apply all moves at
            // once so edge order cannot bias the result.
            let mut target_position = [Vec3::ZERO; N];
            let mut target_orientation = [[0.0_f32; 4]; N];
            let mut weight_sum = [0.0_f32; N];
            for index in 0..self.edge_len {
                let Some(edge) = self.edges[index] else {
                    continue;
                };
                let (Some(from_pose), Some(to_pose)) =
                    (self.pose(edge.from), self.pose(edge.to))
                else {
                    continue;
                };
                // Huber IRLS weight from the sweep-start residual: an
                // outlier edge (false closure) keeps only a bounded pull.
                let residual = self.edge_residual(&edge).unwrap_or(0.0);
                let effective_weight = if config.robust_threshold > 0.0
                    && residual > config.robust_threshold
                {
                    edge.weight * config.robust_threshold / residual
                } else {
                    edge.weight
                };
                let implied = [
                    (edge.to, to_pose, pose_compose(from_pose, edge.relative)),
                    (
                        edge.from,
                        from_pose,
                        pose_compose(to_pose, pose_inverse(edge.relative)),
                    ),
                ];
                for (node, current, target) in implied {
                    if node == 0 {
                        continue;
                    }
                    target_position[node] = vec_add(
                        target_position[node],
                        vec_scale(target.position_m, effective_weight),
                    );
                    let sign = if current.orientation.x * target.orientation.x
                        + current.orientation.y * target.orientation.y
                        + current.orientation.z * target.orientation.z
                        + current.orientation.w * target.orientation.w
                        < 0.0
                    {
                        -1.0
                    } else {
                        1.0
                    };
                    let components = [
                        target.orientation.x,
                        target.orientation.y,
                        target.orientation.z,
                        target.orientation.w,
                    ];
                    for (slot, component) in
                        target_orientation[node].iter_mut().zip(components)
                    {
                        *slot += sign * effective_weight * component;
                    }
                    weight_sum[node] += effective_weight;
                }
            }
            let mut max_correction_m = 0.0_f32;
            let mut max_correction_rad = 0.0_f32;
            for node in 1..self.node_len {
                if weight_sum[node] <= 0.0 {
                    continue;
                }
                let Some(current) = self.pose(node) else {
                    continue;
                };
                let averaged = Pose3 {
                    position_m: vec_scale(
                        target_position[node],
                        1.0 / weight_sum[node],
                    ),
                    orientation: quaternion_normalized(Quaternion {
                        x: target_orientation[node][0],
                        y: target_orientation[node][1],
                        z: target_orientation[node][2],
                        w: target_orientation[node][3],
                    })
                    .unwrap_or(current.orientation),
                };
                let moved = pose_lerp(current, averaged, config.step);
                let distance = vec_norm(vec_sub(moved.position_m, current.position_m));
                if distance > max_correction_m {
                    max_correction_m = distance;
                }
                let turned =
                    orientation_angle_between(current.orientation, moved.orientation);
                if turned > max_correction_rad {
                    max_correction_rad = turned;
                }
                self.poses[node] = Some(moved);
            }
            result.iterations = iteration;
            result.max_correction_m = max_correction_m;
            result.max_correction_rad = max_correction_rad;
            if max_correction_m < config.tolerance
                && max_correction_rad < config.tolerance
            {
                result.converged = true;
                break;
            }
        }
        result.final_cost = self.cost();
        if config.robust_threshold > 0.0 {
            result.robust_downweighted_edges = self.edges[..self.edge_len]
                .iter()
                .flatten()
                .filter(|edge| {
                    self.edge_residual(edge)
                        .is_some_and(|residual| residual > config.robust_threshold)
                })
                .count();
        }
        if !result.final_cost.is_finite() {
            return Err(SpatialError::InvalidMap);
        }
        Ok(result)
    }
}

impl<const N: usize, const E: usize> Default for PoseGraph<N, E> {
    fn default() -> Self {
        Self::new()
    }
}

fn match_scan_icp_seeded_impl<const R: usize, const S: usize>(
    reference: &PointCloud<R>,
    source: &PointCloud<S>,
    config: IcpConfig,
    initial_guess: Pose3,
    reciprocal: bool,
) -> Result<IcpResult, SpatialError> {
    if config.min_correspondences < 3
        || config.max_iterations == 0
        || !config.max_correspondence_distance_m.is_finite()
        || config.max_correspondence_distance_m <= 0.0
        || !config.transform_tolerance.is_finite()
        || config.transform_tolerance <= 0.0
        || !config.max_rms_residual_m.is_finite()
        || config.max_rms_residual_m < 0.0
    {
        return Err(SpatialError::InvalidConfiguration);
    }
    let initial_norm_squared = initial_guess.orientation.norm_squared();
    if !initial_guess.position_m.is_finite()
        || !initial_guess.orientation.is_finite()
        || !initial_norm_squared.is_finite()
        || (initial_norm_squared - 1.0).abs() > 1.0e-3
    {
        return Err(SpatialError::InvalidConfiguration);
    }
    if source.timestamp().0 <= reference.timestamp().0 {
        return Err(SpatialError::NonMonotonicTimestamp);
    }
    if reference.len() < config.min_correspondences || source.len() < config.min_correspondences {
        return Err(SpatialError::InsufficientPoints);
    }

    let max_d2 = config.max_correspondence_distance_m * config.max_correspondence_distance_m;
    let mut pose = initial_guess;
    let mut final_rms = f32::INFINITY;
    let mut final_count = 0usize;
    let mut converged = false;
    let mut iterations = 0usize;

    for iteration in 0..config.max_iterations {
        let mut paired_source = [Vec3::ZERO; S];
        let mut paired_target = [Vec3::ZERO; S];
        let mut count = 0usize;
        for (source_index, point) in source.points().iter().enumerate() {
            let transformed = pose_transform(pose, point.position_m);
            let mut best: Option<(usize, f32)> = None;
            for (target_index, target_point) in reference.points().iter().enumerate() {
                let delta = vec_sub(target_point.position_m, transformed);
                let d2 = vec_dot(delta, delta);
                if d2.is_finite() && d2 <= max_d2 && best.map(|b| d2 < b.1).unwrap_or(true) {
                    best = Some((target_index, d2));
                }
            }
            if let Some((target_index, _)) = best {
                if reciprocal {
                    let target = reference.points()[target_index].position_m;
                    let mut reverse_best: Option<(usize, f32)> = None;
                    for (reverse_index, reverse_point) in source.points().iter().enumerate() {
                        let reverse_transformed = pose_transform(pose, reverse_point.position_m);
                        let delta = vec_sub(reverse_transformed, target);
                        let d2 = vec_dot(delta, delta);
                        if d2.is_finite() && reverse_best.map(|b| d2 < b.1).unwrap_or(true) {
                            reverse_best = Some((reverse_index, d2));
                        }
                    }
                    if reverse_best.map(|b| b.0) != Some(source_index) {
                        continue;
                    }
                }
                if count == S {
                    return Err(SpatialError::CapacityExceeded);
                }
                paired_source[count] = transformed;
                paired_target[count] = reference.points()[target_index].position_m;
                count += 1;
            }
        }
        if count < config.min_correspondences {
            return Err(SpatialError::InsufficientPoints);
        }
        let incremental = rigid_transform_from_pairs(&paired_source, &paired_target, count)
            .ok_or(SpatialError::InvalidPoint)?;
        let update_translation = vec_norm(incremental.position_m);
        let update_rotation = 2.0 * libm::acosf(incremental.orientation.w.abs().min(1.0));
        pose.position_m = vec_add(
            quaternion_rotate(incremental.orientation, pose.position_m),
            incremental.position_m,
        );
        pose.orientation = quaternion_normalized(quaternion_multiply(
            incremental.orientation,
            pose.orientation,
        ))
        .ok_or(SpatialError::InvalidPoint)?;

        let mut residual_sum = 0.0_f32;
        for i in 0..count {
            // The pairs are the compressed accepted correspondences from this
            // iteration. Apply only the incremental fit to those source points.
            let transformed_pair = pose_transform(incremental, paired_source[i]);
            let delta = vec_sub(transformed_pair, paired_target[i]);
            residual_sum += vec_dot(delta, delta);
        }
        final_rms = libm::sqrtf(residual_sum / count as f32);
        final_count = count;
        iterations = iteration + 1;
        if !final_rms.is_finite() {
            return Err(SpatialError::InvalidPoint);
        }
        if update_translation <= config.transform_tolerance
            && update_rotation <= config.transform_tolerance
        {
            converged = true;
            break;
        }
    }
    if final_rms > config.max_rms_residual_m {
        return Err(SpatialError::InvalidPoint);
    }
    Ok(IcpResult {
        source_to_reference: pose,
        rms_residual_m: final_rms,
        correspondences: final_count,
        iterations,
        converged,
    })
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LioState {
    pub timestamp: TimestampNs,
    pub position_m: Vec3,
    pub velocity_m_s: Vec3,
    pub scan_corrections: u32,
}

/// IMU-predicted translational state with gated LiDAR scan-translation correction.
/// Acceleration must already be rotated into the world frame and gravity-compensated
/// by the attitude/sensor-fusion layer.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LidarInertialOdometry {
    state: LioState,
    max_dt_s: f32,
    scan_gain: f32,
    max_scan_correction_m: f32,
}

impl LidarInertialOdometry {
    pub fn new(
        timestamp: TimestampNs,
        position_m: Vec3,
        max_dt_s: f32,
        scan_gain: f32,
        max_scan_correction_m: f32,
    ) -> Result<Self, SpatialError> {
        if !position_m.is_finite()
            || !max_dt_s.is_finite()
            || max_dt_s <= 0.0
            || !scan_gain.is_finite()
            || !(0.0..=1.0).contains(&scan_gain)
            || !max_scan_correction_m.is_finite()
            || max_scan_correction_m <= 0.0
        {
            return Err(SpatialError::InvalidConfiguration);
        }
        Ok(Self {
            state: LioState {
                timestamp,
                position_m,
                velocity_m_s: Vec3::ZERO,
                scan_corrections: 0,
            },
            max_dt_s,
            scan_gain,
            max_scan_correction_m,
        })
    }

    pub const fn current(&self) -> LioState {
        self.state
    }

    pub fn predict_imu(
        &mut self,
        timestamp: TimestampNs,
        acceleration_world_m_s2: Vec3,
    ) -> Result<LioState, SpatialError> {
        if !acceleration_world_m_s2.is_finite() {
            return Err(SpatialError::InvalidPoint);
        }
        if timestamp.0 <= self.state.timestamp.0 {
            return Err(SpatialError::NonMonotonicTimestamp);
        }
        let dt = (timestamp.0 - self.state.timestamp.0) as f32 * 1.0e-9;
        if !dt.is_finite() || dt <= 0.0 || dt > self.max_dt_s {
            return Err(SpatialError::InvalidConfiguration);
        }
        let a = acceleration_world_m_s2;
        let p = self.state.position_m;
        let v = self.state.velocity_m_s;
        let next_p = Vec3::new(
            p.x + v.x * dt + 0.5 * a.x * dt * dt,
            p.y + v.y * dt + 0.5 * a.y * dt * dt,
            p.z + v.z * dt + 0.5 * a.z * dt * dt,
        );
        let next_v = Vec3::new(v.x + a.x * dt, v.y + a.y * dt, v.z + a.z * dt);
        if !next_p.is_finite() || !next_v.is_finite() {
            return Err(SpatialError::InvalidPoint);
        }
        self.state.position_m = next_p;
        self.state.velocity_m_s = next_v;
        self.state.timestamp = timestamp;
        Ok(self.state)
    }

    /// Correct predicted position using an absolute scan-matched world position; large jumps are rejected.
    pub fn correct_scan(
        &mut self,
        timestamp: TimestampNs,
        scan_position_world_m: Vec3,
    ) -> Result<LioState, SpatialError> {
        if !scan_position_world_m.is_finite() {
            return Err(SpatialError::InvalidPoint);
        }
        if timestamp.0 != self.state.timestamp.0 {
            return Err(SpatialError::NonMonotonicTimestamp);
        }
        let dx = scan_position_world_m.x - self.state.position_m.x;
        let dy = scan_position_world_m.y - self.state.position_m.y;
        let dz = scan_position_world_m.z - self.state.position_m.z;
        let norm = libm::sqrtf(dx * dx + dy * dy + dz * dz);
        if !norm.is_finite() || norm > self.max_scan_correction_m {
            return Err(SpatialError::InvalidPoint);
        }
        self.state.position_m = Vec3::new(
            self.state.position_m.x + dx * self.scan_gain,
            self.state.position_m.y + dy * self.scan_gain,
            self.state.position_m.z + dz * self.scan_gain,
        );
        self.state.scan_corrections = self.state.scan_corrections.saturating_add(1);
        Ok(self.state)
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct VoxelPath<const N: usize> {
    pub cells: [VoxelCoord; N],
    pub len: usize,
}

/// Six-connected deterministic A* on the 3D occupancy volume. Unknown and
/// occupied cells, plus the requested inflation neighbourhood, are blocked.
pub fn plan_3d<const N: usize>(
    map: &VoxelMap<N>,
    start: VoxelCoord,
    goal: VoxelCoord,
    inflation_cells: usize,
) -> Result<VoxelPath<N>, SpatialError> {
    let start_i = map
        .flat_index(start)
        .ok_or(SpatialError::InvalidCoordinate)?;
    let goal_i = map
        .flat_index(goal)
        .ok_or(SpatialError::InvalidCoordinate)?;
    if !map.is_traversable(start, inflation_cells) || !map.is_traversable(goal, inflation_cells) {
        return Err(SpatialError::NoPath);
    }
    let mut g = [u32::MAX; N];
    let mut parent = [usize::MAX; N];
    let mut open = [false; N];
    let mut closed = [false; N];
    g[start_i] = 0;
    open[start_i] = true;
    let mut found = false;
    let total = map.dims[0] * map.dims[1] * map.dims[2];
    for _ in 0..total {
        let mut current = None;
        let mut best = u32::MAX;
        for i in 0..total {
            if open[i] {
                let c = decode_index(map, i);
                let h = manhattan(c, goal);
                let f = g[i].saturating_add(h as u32);
                if f < best {
                    best = f;
                    current = Some(i);
                }
            }
        }
        let Some(ci) = current else {
            break;
        };
        if ci == goal_i {
            found = true;
            break;
        }
        open[ci] = false;
        closed[ci] = true;
        let c = decode_index(map, ci);
        let neighbours = [
            offset(c, -1, 0, 0),
            offset(c, 1, 0, 0),
            offset(c, 0, -1, 0),
            offset(c, 0, 1, 0),
            offset(c, 0, 0, -1),
            offset(c, 0, 0, 1),
        ];
        for next in neighbours.into_iter().flatten() {
            if !map.is_traversable(next, inflation_cells) {
                continue;
            }
            let ni = map.flat_index(next).unwrap();
            if closed[ni] {
                continue;
            }
            let tentative = g[ci].saturating_add(1);
            if tentative < g[ni] {
                g[ni] = tentative;
                parent[ni] = ci;
                open[ni] = true;
            }
        }
    }
    if !found {
        return Err(SpatialError::NoPath);
    }
    let mut path = VoxelPath {
        cells: [VoxelCoord::default(); N],
        len: 0,
    };
    let mut cursor = goal_i;
    loop {
        if path.len == N {
            return Err(SpatialError::CapacityExceeded);
        }
        path.cells[path.len] = decode_index(map, cursor);
        path.len += 1;
        if cursor == start_i {
            break;
        }
        cursor = parent[cursor];
        if cursor == usize::MAX {
            return Err(SpatialError::NoPath);
        }
    }
    path.cells[..path.len].reverse();
    Ok(path)
}

fn decode_index<const N: usize>(map: &VoxelMap<N>, i: usize) -> VoxelCoord {
    let x = i % map.dims[0];
    let yz = i / map.dims[0];
    let y = yz % map.dims[1];
    let z = yz / map.dims[1];
    VoxelCoord { x, y, z }
}
fn manhattan(a: VoxelCoord, b: VoxelCoord) -> usize {
    a.x.abs_diff(b.x) + a.y.abs_diff(b.y) + a.z.abs_diff(b.z)
}
fn offset(c: VoxelCoord, dx: isize, dy: isize, dz: isize) -> Option<VoxelCoord> {
    let x = c.x.checked_add_signed(dx)?;
    let y = c.y.checked_add_signed(dy)?;
    let z = c.z.checked_add_signed(dz)?;
    Some(VoxelCoord { x, y, z })
}

/// Sample each path segment at half-cell intervals and reject any blocked voxel.
pub fn validate_path<const N: usize>(
    map: &VoxelMap<N>,
    path: &VoxelPath<N>,
    inflation_cells: usize,
) -> bool {
    if path.len == 0 || path.len > N {
        return false;
    }
    for i in 0..path.len {
        if !map.is_traversable(path.cells[i], inflation_cells) {
            return false;
        }
        if i > 0 {
            let a = path.cells[i - 1];
            let b = path.cells[i];
            let steps = manhattan(a, b) * 2;
            for s in 0..=steps {
                let t = if steps == 0 {
                    0.0
                } else {
                    s as f32 / steps as f32
                };
                let c = VoxelCoord {
                    x: libm::roundf(a.x as f32 + (b.x as f32 - a.x as f32) * t) as usize,
                    y: libm::roundf(a.y as f32 + (b.y as f32 - a.y as f32) * t) as usize,
                    z: libm::roundf(a.z as f32 + (b.z as f32 - a.z as f32) * t) as usize,
                };
                if !map.is_traversable(c, inflation_cells) {
                    return false;
                }
            }
        }
    }
    true
}

#[cfg(test)]
mod tests {
    use super::*;

    fn point(x: f32, y: f32, z: f32) -> LidarPoint {
        LidarPoint {
            position_m: Vec3::new(x, y, z),
            intensity: 1.0,
        }
    }

    #[test]
    fn point_cloud_is_fixed_capacity_and_rejects_nonfinite() {
        let mut c = PointCloud::<1>::new(TimestampNs(1));
        assert_eq!(c.push(point(1.0, 0.0, 0.0)), Ok(()));
        assert_eq!(
            c.push(point(2.0, 0.0, 0.0)),
            Err(SpatialError::CapacityExceeded)
        );
        assert_eq!(
            c.push(point(f32::NAN, 0.0, 0.0)),
            Err(SpatialError::InvalidPoint)
        );
    }

    #[test]
    fn preprocessing_filters_and_merges_voxels() {
        let mut c = PointCloud::<4>::new(TimestampNs(5));
        c.push(point(1.01, 0.0, 0.0)).unwrap();
        c.push(point(1.04, 0.0, 0.0)).unwrap();
        c.push(point(0.01, 0.0, 0.0)).unwrap();
        c.push(point(2.0, 0.0, 0.0)).unwrap();
        let (out, s) = preprocess::<4, 4>(
            &c,
            FilterConfig {
                min_range_m: 0.1,
                max_range_m: 10.0,
                min_intensity: 0.0,
                voxel_size_m: 0.1,
            },
        )
        .unwrap();
        assert_eq!(out.len(), 2);
        assert_eq!(s.merged_points, 1);
        assert_eq!(s.rejected_range, 1);
        assert!((out.points()[0].position_m.x - 1.025).abs() < 1e-5);
    }

    #[test]
    fn spatial_index_returns_nearest_and_radius_matches() {
        let mut c = PointCloud::<3>::new(TimestampNs(1));
        c.push(point(3.0, 0.0, 0.0)).unwrap();
        c.push(point(1.0, 0.0, 0.0)).unwrap();
        c.push(point(2.0, 0.0, 0.0)).unwrap();
        let index = BoundedSpatialIndex::<3>::build(&c).unwrap();
        let nearest = index.nearest(Vec3::new(1.2, 0.0, 0.0), 1.0).unwrap();
        assert_eq!(nearest.0, 1);
        assert!((nearest.1 - 0.04).abs() < 1e-5);
        let mut hits = [0usize; 3];
        assert_eq!(
            index.within_radius(Vec3::new(2.0, 0.0, 0.0), 1.01, &mut hits),
            Ok(3)
        );
    }

    #[test]
    fn quaternion_transform_rotates_and_translates() {
        let q = Quaternion {
            x: 0.0,
            y: 0.0,
            z: core::f32::consts::FRAC_1_SQRT_2,
            w: core::f32::consts::FRAC_1_SQRT_2,
        };
        let p = PoseTransform {
            translation_m: Vec3::new(1.0, 2.0, 0.0),
            orientation: q,
        }
        .transform(Vec3::new(1.0, 0.0, 0.0));
        assert!((p.x - 1.0).abs() < 1e-5 && (p.y - 3.0).abs() < 1e-5);
    }

    #[test]
    fn voxel_ray_marks_free_space_and_occupied_endpoint() {
        let mut m = VoxelMap::<128>::new(Vec3::ZERO, 1.0, [8, 4, 4]).unwrap();
        m.integrate_ray(Vec3::new(0.5, 0.5, 0.5), Vec3::new(4.5, 0.5, 0.5))
            .unwrap();
        assert_eq!(
            m.state(VoxelCoord { x: 1, y: 0, z: 0 }),
            Some(CellState::Free)
        );
        assert_eq!(
            m.state(VoxelCoord { x: 4, y: 0, z: 0 }),
            Some(CellState::Occupied)
        );
    }

    #[test]
    fn unknown_cells_are_not_traversable() {
        let m = VoxelMap::<64>::new(Vec3::ZERO, 1.0, [4, 4, 4]).unwrap();
        assert!(!m.is_traversable(VoxelCoord { x: 1, y: 1, z: 1 }, 0));
    }

    #[test]
    fn dynamic_tracker_estimates_velocity_and_expires() {
        let mut t = DynamicObstacleTracker::<2>::new(2.0, 1_000_000_000, 5.0).unwrap();
        t.update(TimestampNs(1_000_000_000), &[Vec3::new(1.0, 0.0, 0.0)], 0.2)
            .unwrap();
        t.update(TimestampNs(2_000_000_000), &[Vec3::new(2.0, 0.0, 0.0)], 0.2)
            .unwrap();
        assert!((t.tracks()[0].velocity_m_s.x - 1.0).abs() < 1e-5);
        t.expire(TimestampNs(3_000_000_001));
        assert!(!t.tracks()[0].active);
        t.update(TimestampNs(4_000_000_000), &[Vec3::new(4.0, 0.0, 0.0)], 0.2)
            .unwrap();
        assert_eq!(t.tracks()[0].hits, 1);
    }

    #[test]
    fn dynamic_tracker_rejects_nonmonotonic_frame_timestamps() {
        let mut tracker = DynamicObstacleTracker::<1>::new(1.0, 1_000_000_000, 3.0).unwrap();
        tracker
            .update(TimestampNs(20), &[Vec3::new(1.0, 0.0, 0.0)], 0.2)
            .unwrap();
        assert_eq!(
            tracker.update(TimestampNs(19), &[], 0.2),
            Err(SpatialError::NonMonotonicTimestamp)
        );
    }

    #[test]
    fn predicted_dynamic_obstacles_are_inserted_into_the_occupancy_map() {
        let mut tracker = DynamicObstacleTracker::<2>::new(2.0, 2_000_000_000, 5.0).unwrap();
        tracker
            .update(TimestampNs(1_000_000_000), &[Vec3::new(2.0, 2.0, 1.0)], 0.3)
            .unwrap();
        tracker
            .update(TimestampNs(2_000_000_000), &[Vec3::new(3.0, 2.0, 1.0)], 0.3)
            .unwrap();
        let mut map = VoxelMap::<125>::new(Vec3::ZERO, 1.0, [5, 5, 5]).unwrap();
        for z in 0..5 {
            for y in 0..5 {
                for x in 0..5 {
                    map.set(VoxelCoord { x, y, z }, CellState::Free).unwrap();
                }
            }
        }
        assert!(map.mark_dynamic_obstacles(tracker.tracks(), 0.5).unwrap() > 0);
        assert_eq!(
            map.state(VoxelCoord { x: 3, y: 2, z: 1 }),
            Some(CellState::Occupied)
        );
    }

    #[test]
    fn scan_match_recovers_translation_with_low_residual() {
        let mut a = PointCloud::<4>::new(TimestampNs(1));
        let mut b = PointCloud::<4>::new(TimestampNs(2));
        for (x, y, z) in [
            (0.0, 0.0, 0.0),
            (1.0, 0.0, 0.0),
            (0.0, 1.0, 0.0),
            (0.0, 0.0, 1.0),
        ] {
            a.push(point(x, y, z)).unwrap();
            b.push(point(x + 0.5, y - 0.25, z + 0.1)).unwrap();
        }
        let m = match_scan_translation(&a, &b, 3, 0.001).unwrap();
        assert!((m.translation_m.x - 0.5).abs() < 1e-5);
        assert!(m.rms_residual_m < 1e-5);
    }

    #[test]
    fn lio_prediction_and_scan_correction_are_gated() {
        let mut l =
            LidarInertialOdometry::new(TimestampNs(1_000_000_000), Vec3::ZERO, 0.1, 0.5, 2.0)
                .unwrap();
        l.predict_imu(TimestampNs(1_020_000_000), Vec3::new(1.0, 0.0, 0.0))
            .unwrap();
        let s = l
            .correct_scan(TimestampNs(1_020_000_000), Vec3::new(0.1, 0.0, 0.0))
            .unwrap();
        assert!(s.position_m.x > 0.05);
        assert_eq!(s.scan_corrections, 1);
        assert_eq!(
            l.correct_scan(TimestampNs(1_020_000_000), Vec3::new(10.0, 0.0, 0.0)),
            Err(SpatialError::InvalidPoint)
        );
    }

    #[test]
    fn planner_routes_around_3d_obstacle_and_validates_path() {
        let mut m = VoxelMap::<125>::new(Vec3::ZERO, 1.0, [5, 5, 5]).unwrap();
        for z in 0..5 {
            for y in 0..5 {
                for x in 0..5 {
                    m.set(VoxelCoord { x, y, z }, CellState::Free).unwrap();
                }
            }
        }
        m.set(VoxelCoord { x: 2, y: 2, z: 0 }, CellState::Occupied)
            .unwrap();
        let path = plan_3d(
            &m,
            VoxelCoord { x: 0, y: 2, z: 0 },
            VoxelCoord { x: 4, y: 2, z: 0 },
            0,
        )
        .unwrap();
        assert!(validate_path(&m, &path, 0));
        assert!(path.len > 5);
    }

    #[test]
    fn planner_rejects_unknown_and_inflated_collision_cells() {
        let mut m = VoxelMap::<27>::new(Vec3::ZERO, 1.0, [3, 3, 3]).unwrap();
        for z in 0..3 {
            for y in 0..3 {
                for x in 0..3 {
                    m.set(VoxelCoord { x, y, z }, CellState::Free).unwrap();
                }
            }
        }
        m.set(VoxelCoord { x: 1, y: 1, z: 1 }, CellState::Occupied)
            .unwrap();
        assert_eq!(
            plan_3d(
                &m,
                VoxelCoord { x: 0, y: 1, z: 1 },
                VoxelCoord { x: 2, y: 1, z: 1 },
                1
            ),
            Err(SpatialError::NoPath)
        );
    }

    #[test]
    fn icp_recovers_small_six_dof_transform() {
        let mut reference = PointCloud::<12>::new(TimestampNs(10));
        let mut source = PointCloud::<12>::new(TimestampNs(20));
        let truth = Pose3 {
            position_m: Vec3::new(0.15, -0.10, 0.05),
            orientation: Quaternion {
                x: 0.0,
                y: 0.0,
                z: libm::sinf(0.06),
                w: libm::cosf(0.06),
            },
        };
        let reference_points = [
            (0.0, 0.0, 0.0),
            (1.0, 0.0, 0.1),
            (0.0, 1.2, 0.2),
            (0.2, 0.1, 1.1),
            (1.3, 0.8, 0.4),
            (0.4, 1.5, 1.0),
            (1.8, 0.2, 1.3),
            (0.7, 1.1, 1.7),
            (2.0, 1.4, 0.2),
            (1.2, 2.1, 1.4),
            (2.2, 0.7, 2.0),
            (0.3, 2.3, 0.8),
        ];
        let inverse_rotation = Quaternion {
            x: -truth.orientation.x,
            y: -truth.orientation.y,
            z: -truth.orientation.z,
            w: truth.orientation.w,
        };
        for (x, y, z) in reference_points {
            let target = Vec3::new(x, y, z);
            reference.push(point(x, y, z)).unwrap();
            let source_point =
                quaternion_rotate(inverse_rotation, vec_sub(target, truth.position_m));
            source
                .push(LidarPoint {
                    position_m: source_point,
                    intensity: 1.0,
                })
                .unwrap();
        }
        let result = match_scan_icp(
            &reference,
            &source,
            IcpConfig {
                max_correspondence_distance_m: 0.8,
                min_correspondences: 8,
                max_iterations: 40,
                transform_tolerance: 1.0e-5,
                max_rms_residual_m: 0.15,
            },
        )
        .unwrap();
        assert!(result.converged, "ICP did not converge: {:?}", result);
        assert!(
            result.rms_residual_m < 0.02,
            "residual: {}",
            result.rms_residual_m
        );
        assert!((result.source_to_reference.position_m.x - truth.position_m.x).abs() < 0.03);
        assert!((result.source_to_reference.position_m.y - truth.position_m.y).abs() < 0.03);
        assert!((result.source_to_reference.position_m.z - truth.position_m.z).abs() < 0.03);
        let q = result.source_to_reference.orientation;
        let dot = q.x * truth.orientation.x
            + q.y * truth.orientation.y
            + q.z * truth.orientation.z
            + q.w * truth.orientation.w;
        assert!(dot.abs() > 0.995, "orientation mismatch: {:?}", q);
    }

    #[test]
    fn seeded_icp_refines_pose_prior_and_rejects_invalid_prior() {
        let mut reference = PointCloud::<8>::new(TimestampNs(10));
        let mut source = PointCloud::<8>::new(TimestampNs(20));
        let truth = Pose3 {
            position_m: Vec3::new(0.12, -0.08, 0.04),
            orientation: Quaternion {
                x: 0.0,
                y: 0.0,
                z: libm::sinf(0.04),
                w: libm::cosf(0.04),
            },
        };
        let targets = [
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(1.0, 0.0, 0.2),
            Vec3::new(0.0, 1.1, 0.1),
            Vec3::new(0.2, 0.3, 1.0),
            Vec3::new(1.4, 0.7, 0.5),
            Vec3::new(0.5, 1.6, 1.2),
            Vec3::new(1.8, 0.4, 1.4),
            Vec3::new(0.8, 1.3, 1.8),
        ];
        let inverse_rotation = Quaternion {
            x: -truth.orientation.x,
            y: -truth.orientation.y,
            z: -truth.orientation.z,
            w: truth.orientation.w,
        };
        for target in targets {
            reference.push(point(target.x, target.y, target.z)).unwrap();
            let source_point =
                quaternion_rotate(inverse_rotation, vec_sub(target, truth.position_m));
            source
                .push(point(source_point.x, source_point.y, source_point.z))
                .unwrap();
        }

        let result = match_scan_icp_seeded(
            &reference,
            &source,
            IcpConfig {
                max_correspondence_distance_m: 0.2,
                min_correspondences: 6,
                max_iterations: 5,
                transform_tolerance: 1.0e-4,
                max_rms_residual_m: 0.01,
            },
            truth,
        )
        .unwrap();
        assert!(
            result.converged,
            "seeded ICP did not converge: {:?}",
            result
        );
        assert!(result.rms_residual_m < 0.001);
        assert!((result.source_to_reference.position_m.x - truth.position_m.x).abs() < 0.002);
        assert!((result.source_to_reference.position_m.y - truth.position_m.y).abs() < 0.002);
        assert!((result.source_to_reference.position_m.z - truth.position_m.z).abs() < 0.002);

        let reciprocal_result = match_scan_icp_reciprocal_seeded(
            &reference,
            &source,
            IcpConfig {
                max_correspondence_distance_m: 0.2,
                min_correspondences: 6,
                max_iterations: 5,
                transform_tolerance: 1.0e-4,
                max_rms_residual_m: 0.01,
            },
            truth,
        )
        .unwrap();
        assert!(reciprocal_result.converged);
        assert!(reciprocal_result.rms_residual_m < 0.001);
        assert_eq!(reciprocal_result.correspondences, 8);

        let invalid_prior = Pose3 {
            position_m: Vec3::ZERO,
            orientation: Quaternion {
                x: 0.0,
                y: 0.0,
                z: 0.0,
                w: 0.0,
            },
        };
        assert_eq!(
            match_scan_icp_seeded(&reference, &source, IcpConfig::default(), invalid_prior),
            Err(SpatialError::InvalidConfiguration),
        );
    }

    #[test]
    fn reciprocal_icp_rejects_duplicate_source_to_single_target_matches() {
        let mut reference = PointCloud::<6>::new(TimestampNs(10));
        let mut source = PointCloud::<7>::new(TimestampNs(20));
        let points = [
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(1.0, 0.0, 0.1),
            Vec3::new(0.0, 1.2, 0.2),
            Vec3::new(0.2, 0.1, 1.1),
            Vec3::new(1.3, 0.8, 0.4),
            Vec3::new(0.4, 1.5, 1.0),
        ];
        for p in points {
            reference.push(point(p.x, p.y, p.z)).unwrap();
            source.push(point(p.x, p.y, p.z)).unwrap();
        }
        // An additional source point duplicates an existing target. Standard
        // nearest-neighbor matching can count it; reciprocal matching should
        // retain only the source that is the target's reverse nearest neighbor.
        source.push(point(0.0, 0.0, 0.0)).unwrap();
        let config = IcpConfig {
            max_correspondence_distance_m: 0.05,
            min_correspondences: 6,
            max_iterations: 8,
            transform_tolerance: 1.0e-5,
            max_rms_residual_m: 0.01,
        };
        let plain = match_scan_icp(&reference, &source, config).unwrap();
        let reciprocal = match_scan_icp_reciprocal(&reference, &source, config).unwrap();
        assert_eq!(plain.correspondences, 7);
        assert_eq!(reciprocal.correspondences, 6);
        assert!(reciprocal.rms_residual_m < 0.001);
    }

    #[test]
    fn icp_rejects_distant_source_and_reference_outliers() {
        let mut reference = PointCloud::<8>::new(TimestampNs(10));
        let mut source = PointCloud::<8>::new(TimestampNs(20));
        let inliers = [
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(1.0, 0.0, 0.1),
            Vec3::new(0.0, 1.2, 0.2),
            Vec3::new(0.2, 0.1, 1.1),
            Vec3::new(1.3, 0.8, 0.4),
            Vec3::new(0.4, 1.5, 1.0),
        ];
        for p in inliers {
            reference.push(point(p.x, p.y, p.z)).unwrap();
            source.push(point(p.x, p.y, p.z)).unwrap();
        }
        // These points are deliberately outside the configured correspondence
        // radius and must not contaminate the rigid fit or RMS residual.
        reference.push(point(20.0, -15.0, 9.0)).unwrap();
        source.push(point(-18.0, 12.0, 25.0)).unwrap();

        let config = IcpConfig {
            max_correspondence_distance_m: 0.05,
            min_correspondences: 6,
            max_iterations: 8,
            transform_tolerance: 1.0e-5,
            max_rms_residual_m: 0.01,
        };
        let plain = match_scan_icp(&reference, &source, config).unwrap();
        let reciprocal = match_scan_icp_reciprocal(&reference, &source, config).unwrap();
        assert_eq!(plain.correspondences, 6);
        assert_eq!(reciprocal.correspondences, 6);
        assert!(plain.rms_residual_m < 0.001);
        assert!(reciprocal.rms_residual_m < 0.001);
        assert!(plain.converged);
        assert!(reciprocal.converged);
    }

    #[test]
    fn icp_rejects_invalid_config_and_insufficient_correspondences() {
        let reference = PointCloud::<4>::new(TimestampNs(1));
        let source = PointCloud::<4>::new(TimestampNs(2));
        assert_eq!(
            match_scan_icp(
                &reference,
                &source,
                IcpConfig {
                    max_iterations: 0,
                    ..IcpConfig::default()
                }
            ),
            Err(SpatialError::InvalidConfiguration)
        );
        assert_eq!(
            match_scan_icp(
                &reference,
                &source,
                IcpConfig {
                    min_correspondences: 3,
                    ..IcpConfig::default()
                }
            ),
            Err(SpatialError::InsufficientPoints)
        );
    }

    fn asymmetric_cloud(
        timestamp: u64,
        shift: Vec3,
        scale: f32,
    ) -> PointCloud<12> {
        let base = [
            (0.0, 0.0, 0.0),
            (1.0, 0.0, 0.1),
            (0.0, 1.2, 0.2),
            (0.2, 0.1, 1.1),
            (1.3, 0.8, 0.4),
            (0.4, 1.5, 1.0),
            (1.8, 0.2, 1.3),
            (0.7, 1.1, 1.7),
            (2.0, 1.4, 0.2),
            (1.2, 2.1, 1.4),
            (2.2, 0.7, 2.0),
            (0.3, 2.3, 0.8),
        ];
        let mut cloud = PointCloud::<12>::new(TimestampNs(timestamp));
        for (x, y, z) in base {
            cloud
                .push(point(
                    x * scale + shift.x,
                    y * scale + shift.y,
                    z * scale + shift.z,
                ))
                .unwrap();
        }
        cloud
    }

    fn pose_at(x: f32, y: f32, z: f32) -> Pose3 {
        Pose3 {
            position_m: Vec3::new(x, y, z),
            orientation: Quaternion::IDENTITY,
        }
    }

    fn loop_config() -> LoopClosureConfig {
        LoopClosureConfig {
            min_keyframe_separation: 3,
            max_candidate_distance_m: 5.0,
            min_inlier_ratio: 0.5,
            icp: IcpConfig {
                max_correspondence_distance_m: 0.8,
                min_correspondences: 8,
                max_iterations: 40,
                transform_tolerance: 1.0e-5,
                max_rms_residual_m: 0.15,
            },
        }
    }

    fn revisited_store() -> KeyframeStore<8, 12> {
        let mut store = KeyframeStore::<8, 12>::new();
        store
            .insert(pose_at(0.0, 0.0, 0.0), asymmetric_cloud(10, Vec3::ZERO, 1.0))
            .unwrap();
        for (i, x) in [20.0_f32, 40.0, 60.0].iter().enumerate() {
            store
                .insert(
                    pose_at(*x, 0.0, 0.0),
                    asymmetric_cloud(20 + 10 * i as u64, Vec3::new(3.0, 0.0, 0.0), 1.5),
                )
                .unwrap();
        }
        store
    }

    #[test]
    fn loop_closure_detects_revisit_and_measures_correction() {
        let store = revisited_store();
        // Back near the first keyframe with a drifted pose estimate; the
        // scan is the keyframe geometry shifted by (0.2, -0.1, 0.05), so
        // the measured correction must be approximately its negation.
        let current = asymmetric_cloud(50, Vec3::new(0.2, -0.1, 0.05), 1.0);
        let closure = store
            .detect_loop_closure(pose_at(0.1, 0.0, 0.0), &current, loop_config())
            .unwrap()
            .expect("revisit must close against keyframe 0");
        assert_eq!(closure.keyframe_id, 0);
        assert_eq!(closure.current_id, 4);
        assert!(closure.rms_residual_m < 0.02, "rms {}", closure.rms_residual_m);
        assert!(closure.inlier_ratio > 0.9);
        assert!((closure.current_to_keyframe.position_m.x + 0.2).abs() < 0.03);
        assert!((closure.current_to_keyframe.position_m.y - 0.1).abs() < 0.03);
        assert!((closure.current_to_keyframe.position_m.z + 0.05).abs() < 0.03);
    }

    #[test]
    fn loop_closure_temporal_exclusion_blocks_recent_keyframes() {
        let store = revisited_store();
        let current = asymmetric_cloud(50, Vec3::new(0.2, -0.1, 0.05), 1.0);
        let config = LoopClosureConfig {
            min_keyframe_separation: 10,
            ..loop_config()
        };
        assert_eq!(
            store.detect_loop_closure(pose_at(0.1, 0.0, 0.0), &current, config),
            Ok(None)
        );
    }

    #[test]
    fn loop_closure_rejects_dissimilar_scan_at_same_place() {
        let store = revisited_store();
        // Same estimated place, unrelated geometry: verification must fail
        // rather than report a false closure.
        let current = asymmetric_cloud(50, Vec3::new(10.0, 10.0, 10.0), 3.0);
        assert_eq!(
            store.detect_loop_closure(pose_at(0.1, 0.0, 0.0), &current, loop_config()),
            Ok(None)
        );
    }

    #[test]
    fn loop_closure_pose_distance_gate_blocks_far_candidates() {
        let store = revisited_store();
        // Identical geometry, but the estimated pose is nowhere near any
        // keyframe, so no candidate is even verified.
        let current = asymmetric_cloud(50, Vec3::new(0.2, -0.1, 0.05), 1.0);
        assert_eq!(
            store.detect_loop_closure(pose_at(100.0, 0.0, 0.0), &current, loop_config()),
            Ok(None)
        );
    }

    #[test]
    fn keyframe_store_is_bounded_and_validates_input() {
        let mut store = KeyframeStore::<2, 12>::new();
        assert_eq!(
            store.insert(pose_at(0.0, 0.0, 0.0), asymmetric_cloud(10, Vec3::ZERO, 1.0)),
            Ok(0)
        );
        assert_eq!(
            store.insert(pose_at(1.0, 0.0, 0.0), asymmetric_cloud(10, Vec3::ZERO, 1.0)),
            Err(SpatialError::NonMonotonicTimestamp)
        );
        assert_eq!(
            store.insert(pose_at(1.0, 0.0, 0.0), asymmetric_cloud(20, Vec3::ZERO, 1.0)),
            Ok(1)
        );
        assert_eq!(
            store.insert(pose_at(2.0, 0.0, 0.0), asymmetric_cloud(30, Vec3::ZERO, 1.0)),
            Err(SpatialError::CapacityExceeded)
        );

        let mut fresh = KeyframeStore::<2, 12>::new();
        assert_eq!(
            fresh.insert(
                pose_at(f32::NAN, 0.0, 0.0),
                asymmetric_cloud(10, Vec3::ZERO, 1.0)
            ),
            Err(SpatialError::InvalidConfiguration)
        );
        let unnormalized = Pose3 {
            position_m: Vec3::ZERO,
            orientation: Quaternion {
                x: 0.0,
                y: 0.0,
                z: 0.0,
                w: 2.0,
            },
        };
        assert_eq!(
            fresh.insert(unnormalized, asymmetric_cloud(10, Vec3::ZERO, 1.0)),
            Err(SpatialError::InvalidConfiguration)
        );
        assert_eq!(
            fresh.insert(pose_at(0.0, 0.0, 0.0), PointCloud::<12>::new(TimestampNs(10))),
            Err(SpatialError::InsufficientPoints)
        );
        assert!(fresh.is_empty());
    }

    fn place_config() -> PlaceRecognitionConfig {
        PlaceRecognitionConfig {
            min_keyframe_separation: 3,
            max_descriptor_distance: 0.35,
            max_correction_m: 5.0,
            min_inlier_ratio: 0.5,
            icp: loop_config().icp,
        }
    }

    /// The asymmetric geometry rotated +90 degrees about the sensor origin
    /// (three descriptor sectors), then shifted: a revisit facing a
    /// different heading.
    fn rotated_cloud(timestamp: u64, shift: Vec3) -> PointCloud<12> {
        let base = asymmetric_cloud(timestamp, Vec3::ZERO, 1.0);
        let mut cloud = PointCloud::<12>::new(TimestampNs(timestamp));
        for p in base.points() {
            cloud
                .push(point(
                    -p.position_m.y + shift.x,
                    p.position_m.x + shift.y,
                    p.position_m.z + shift.z,
                ))
                .unwrap();
        }
        cloud
    }

    #[test]
    fn place_descriptor_is_rotation_invariant_and_separates_places() {
        let reference = place_descriptor(&asymmetric_cloud(10, Vec3::ZERO, 1.0));
        let rotated = place_descriptor(&rotated_cloud(20, Vec3::ZERO));
        let alignment = rotated.best_alignment(&reference);
        assert!(
            alignment.distance < 0.01,
            "rotated distance {}",
            alignment.distance
        );
        assert_eq!(alignment.sector_shift, 3);

        // Unrelated geometry (scaled and far away) stays well outside the
        // default candidate threshold at every shift.
        let elsewhere = place_descriptor(&asymmetric_cloud(
            30,
            Vec3::new(10.0, 10.0, 10.0),
            3.0,
        ));
        assert!(elsewhere.best_alignment(&reference).distance > 0.35);
    }

    #[test]
    fn place_recognition_finds_revisit_beyond_pose_distance_gate() {
        let store = revisited_store();
        // Same place as keyframe 0, facing +90 degrees, but the estimated
        // pose has drifted 100 m away: the pose-gated path cannot verify
        // any candidate, the descriptor path must.
        let current = rotated_cloud(50, Vec3::new(0.1, -0.05, 0.02));
        assert_eq!(
            store.detect_loop_closure(pose_at(100.0, 0.0, 0.0), &current, loop_config()),
            Ok(None)
        );
        let closure = store
            .detect_loop_closure_by_place(pose_at(100.0, 0.0, 0.0), &current, place_config())
            .unwrap()
            .expect("descriptor candidate must verify against keyframe 0");
        assert_eq!(closure.keyframe_id, 0);
        assert_eq!(closure.current_id, 4);
        assert!(closure.rms_residual_m < 0.02, "rms {}", closure.rms_residual_m);
        assert!(closure.inlier_ratio > 0.9);
        assert!((closure.estimated_pose_distance_m - 100.0).abs() < 0.01);
    }

    #[test]
    fn place_recognition_rejects_dissimilar_scan() {
        let store = revisited_store();
        let current = asymmetric_cloud(50, Vec3::new(10.0, 10.0, 10.0), 3.0);
        assert_eq!(
            store.detect_loop_closure_by_place(
                pose_at(100.0, 0.0, 0.0),
                &current,
                place_config()
            ),
            Ok(None)
        );
    }

    #[test]
    fn place_recognition_temporal_exclusion_blocks_recent_keyframes() {
        let store = revisited_store();
        let current = rotated_cloud(50, Vec3::new(0.1, -0.05, 0.02));
        let config = PlaceRecognitionConfig {
            min_keyframe_separation: 10,
            ..place_config()
        };
        assert_eq!(
            store.detect_loop_closure_by_place(pose_at(100.0, 0.0, 0.0), &current, config),
            Ok(None)
        );
    }

    #[test]
    fn place_recognition_validates_config_and_input() {
        let store = revisited_store();
        let current = rotated_cloud(50, Vec3::ZERO);
        for config in [
            PlaceRecognitionConfig {
                min_keyframe_separation: 0,
                ..place_config()
            },
            PlaceRecognitionConfig {
                max_descriptor_distance: 2.5,
                ..place_config()
            },
            PlaceRecognitionConfig {
                max_correction_m: 0.0,
                ..place_config()
            },
            PlaceRecognitionConfig {
                min_inlier_ratio: 1.5,
                ..place_config()
            },
        ] {
            assert_eq!(
                store.detect_loop_closure_by_place(pose_at(0.0, 0.0, 0.0), &current, config),
                Err(SpatialError::InvalidConfiguration)
            );
        }
        assert_eq!(
            store.detect_loop_closure_by_place(
                pose_at(0.0, 0.0, 0.0),
                &PointCloud::<12>::new(TimestampNs(50)),
                place_config()
            ),
            Err(SpatialError::InsufficientPoints)
        );
    }

    fn pose_yaw(x: f32, y: f32, yaw_rad: f32) -> Pose3 {
        Pose3 {
            position_m: Vec3::new(x, y, 0.0),
            orientation: Quaternion {
                x: 0.0,
                y: 0.0,
                z: libm::sinf(0.5 * yaw_rad),
                w: libm::cosf(0.5 * yaw_rad),
            },
        }
    }

    #[test]
    fn pose_graph_distributes_loop_drift_and_keeps_anchor() {
        // True square (0,0)->(1,0)->(1,1)->(0,1); estimates drift along
        // the way, worst at the last node. Odometry edges carry the true
        // relative poses and the closing edge 0->3 pins the loop.
        let mut graph = PoseGraph::<4, 4>::new();
        graph.add_node(pose_at(0.0, 0.0, 0.0)).unwrap();
        graph.add_node(pose_at(1.05, 0.02, 0.0)).unwrap();
        graph.add_node(pose_at(1.10, 1.03, 0.0)).unwrap();
        graph.add_node(pose_at(0.40, 1.05, 0.0)).unwrap();
        graph.add_edge(0, 1, pose_at(1.0, 0.0, 0.0), 1.0).unwrap();
        graph.add_edge(1, 2, pose_at(0.0, 1.0, 0.0), 1.0).unwrap();
        graph.add_edge(2, 3, pose_at(-1.0, 0.0, 0.0), 1.0).unwrap();
        graph.add_edge(0, 3, pose_at(0.0, 1.0, 0.0), 1.0).unwrap();

        let result = graph.optimize(PoseGraphConfig::default()).unwrap();
        assert!(result.converged, "result {result:?}");
        assert!(result.initial_cost > 0.1, "cost {}", result.initial_cost);
        assert!(result.final_cost < 1.0e-6, "cost {}", result.final_cost);
        // Anchor never moves; drift is distributed back to the true square.
        assert_eq!(graph.pose(0), Some(pose_at(0.0, 0.0, 0.0)));
        for (node, (x, y)) in [(1, (1.0, 0.0)), (2, (1.0, 1.0)), (3, (0.0, 1.0))] {
            let pose = graph.pose(node).unwrap();
            assert!(
                (pose.position_m.x - x).abs() < 0.01
                    && (pose.position_m.y - y).abs() < 0.01,
                "node {node} at {:?}",
                pose.position_m
            );
        }
    }

    #[test]
    fn pose_graph_corrects_orientation_drift() {
        let mut graph = PoseGraph::<2, 1>::new();
        graph.add_node(pose_at(0.0, 0.0, 0.0)).unwrap();
        graph.add_node(pose_yaw(1.2, 0.1, 0.3)).unwrap();
        graph.add_edge(0, 1, pose_at(1.0, 0.0, 0.0), 1.0).unwrap();

        let result = graph.optimize(PoseGraphConfig::default()).unwrap();
        assert!(result.converged, "result {result:?}");
        let pose = graph.pose(1).unwrap();
        assert!((pose.position_m.x - 1.0).abs() < 0.01);
        assert!(pose.position_m.y.abs() < 0.01);
        assert!(
            orientation_angle_between(Quaternion::IDENTITY, pose.orientation) < 0.01,
            "orientation {:?}",
            pose.orientation
        );
    }

    #[test]
    fn pose_graph_loop_closure_edge_inverts_measurement() {
        // Current scan sits at x=1 in the keyframe frame, so the measured
        // current-to-keyframe transform translates by (-1, 0); the graph
        // edge must carry its inverse.
        let closure = LoopClosure {
            keyframe_id: 0,
            current_id: 5,
            current_to_keyframe: pose_at(-1.0, 0.0, 0.0),
            rms_residual_m: 0.01,
            correspondences: 10,
            inlier_ratio: 0.9,
            estimated_pose_distance_m: 0.2,
        };
        let mut graph = PoseGraph::<2, 1>::new();
        graph.add_node(pose_at(0.0, 0.0, 0.0)).unwrap();
        graph.add_node(pose_at(1.3, 0.0, 0.0)).unwrap();
        graph.add_loop_closure_edge(0, 1, &closure, 0.9).unwrap();
        let edge = graph.edge(0).unwrap();
        assert!((edge.relative.position_m.x - 1.0).abs() < 1.0e-6);

        let result = graph.optimize(PoseGraphConfig::default()).unwrap();
        assert!(result.converged, "result {result:?}");
        assert!((graph.pose(1).unwrap().position_m.x - 1.0).abs() < 0.01);

        let bad = LoopClosure {
            inlier_ratio: 1.5,
            ..closure
        };
        let mut other = PoseGraph::<2, 1>::new();
        other.add_node(pose_at(0.0, 0.0, 0.0)).unwrap();
        other.add_node(pose_at(1.0, 0.0, 0.0)).unwrap();
        assert_eq!(
            other.add_loop_closure_edge(0, 1, &bad, 0.9),
            Err(SpatialError::InvalidConfiguration)
        );
    }

    #[test]
    fn pose_graph_fails_closed_on_unanchored_or_invalid_input() {
        // Node 2 has no path to the anchor: optimization must refuse
        // rather than leave its drifted pose in place.
        let mut graph = PoseGraph::<3, 2>::new();
        graph.add_node(pose_at(0.0, 0.0, 0.0)).unwrap();
        graph.add_node(pose_at(1.0, 0.0, 0.0)).unwrap();
        graph.add_node(pose_at(5.0, 5.0, 0.0)).unwrap();
        graph.add_edge(0, 1, pose_at(1.0, 0.0, 0.0), 1.0).unwrap();
        assert_eq!(
            graph.optimize(PoseGraphConfig::default()),
            Err(SpatialError::InvalidMap)
        );
        assert_eq!(
            graph.add_edge(1, 1, pose_at(0.0, 0.0, 0.0), 1.0),
            Err(SpatialError::InvalidMap)
        );
        assert_eq!(
            graph.add_edge(0, 9, pose_at(0.0, 0.0, 0.0), 1.0),
            Err(SpatialError::InvalidMap)
        );
        assert_eq!(
            graph.add_edge(0, 1, pose_at(1.0, 0.0, 0.0), 0.0),
            Err(SpatialError::InvalidConfiguration)
        );
        assert_eq!(
            graph.add_edge(0, 1, pose_at(1.0, 0.0, 0.0), 1.5),
            Err(SpatialError::InvalidConfiguration)
        );
        assert_eq!(
            graph.add_node(pose_at(f32::NAN, 0.0, 0.0)),
            Err(SpatialError::InvalidConfiguration)
        );

        let mut tiny = PoseGraph::<1, 1>::new();
        tiny.add_node(pose_at(0.0, 0.0, 0.0)).unwrap();
        assert_eq!(
            tiny.add_node(pose_at(1.0, 0.0, 0.0)),
            Err(SpatialError::CapacityExceeded)
        );
        assert_eq!(
            tiny.optimize(PoseGraphConfig::default()),
            Err(SpatialError::InvalidMap)
        );
    }

    #[test]
    fn pose_graph_settles_at_compromise_on_inconsistent_edges() {
        // Two contradictory measurements of the same pair cannot both be
        // satisfied; the optimizer must settle between them and report
        // the residual cost instead of letting one edge win.
        let mut graph = PoseGraph::<2, 2>::new();
        graph.add_node(pose_at(0.0, 0.0, 0.0)).unwrap();
        graph.add_node(pose_at(1.0, 0.0, 0.0)).unwrap();
        graph.add_edge(0, 1, pose_at(1.0, 0.0, 0.0), 1.0).unwrap();
        graph.add_edge(0, 1, pose_at(2.0, 0.0, 0.0), 1.0).unwrap();

        let result = graph.optimize(PoseGraphConfig::default()).unwrap();
        assert!(result.converged, "result {result:?}");
        assert!(
            (result.final_cost - 0.5).abs() < 0.01,
            "cost {}",
            result.final_cost
        );
        assert!(result.final_cost < result.initial_cost);
        let x = graph.pose(1).unwrap().position_m.x;
        assert!((x - 1.5).abs() < 0.01, "x {x}");
    }

    #[test]
    fn pose_graph_robust_kernel_bounds_false_closure() {
        // True line (0,0)->(1,0)->(2,0) with trusted odometry, plus a
        // false closure claiming node 2 sits 12 m from the anchor. Plain
        // least squares (kernel disabled) is dragged most of the way to
        // the false measurement; the Huber kernel bounds its pull.
        let build = || {
            let mut graph = PoseGraph::<3, 3>::new();
            graph.add_node(pose_at(0.0, 0.0, 0.0)).unwrap();
            graph.add_node(pose_at(1.0, 0.0, 0.0)).unwrap();
            graph.add_node(pose_at(2.0, 0.0, 0.0)).unwrap();
            graph.add_edge(0, 1, pose_at(1.0, 0.0, 0.0), 1.0).unwrap();
            graph.add_edge(1, 2, pose_at(1.0, 0.0, 0.0), 1.0).unwrap();
            graph.add_edge(0, 2, pose_at(12.0, 0.0, 0.0), 1.0).unwrap();
            graph
        };

        let mut plain = build();
        let plain_result = plain
            .optimize(PoseGraphConfig {
                robust_threshold: 0.0,
                ..PoseGraphConfig::default()
            })
            .unwrap();
        assert!(plain_result.converged, "result {plain_result:?}");
        assert_eq!(plain_result.robust_downweighted_edges, 0);
        let plain_x = plain.pose(2).unwrap().position_m.x;
        assert!(plain_x > 6.0, "least squares dragged to x {plain_x}");

        let mut robust = build();
        let robust_result = robust
            .optimize(PoseGraphConfig {
                robust_threshold: 0.5,
                ..PoseGraphConfig::default()
            })
            .unwrap();
        assert!(robust_result.converged, "result {robust_result:?}");
        // The false edge is reported as down-weighted, not silently used.
        assert_eq!(robust_result.robust_downweighted_edges, 1);
        let robust_x = robust.pose(2).unwrap().position_m.x;
        assert!(
            robust_x > 2.0 && robust_x < 3.0,
            "robust graph distorted to x {robust_x}"
        );
        let mid_x = robust.pose(1).unwrap().position_m.x;
        assert!(mid_x > 1.0 && mid_x < 1.6, "mid node at x {mid_x}");
        assert_eq!(robust.pose(0), Some(pose_at(0.0, 0.0, 0.0)));
    }

    #[test]
    fn pose_graph_robust_kernel_still_closes_genuine_loop() {
        // A genuine closure whose initial residual is far above the
        // threshold must not be rejected outright: as the graph absorbs
        // it the residual falls below the threshold and full weight
        // returns, so the loop still closes to the true square.
        let mut graph = PoseGraph::<4, 4>::new();
        graph.add_node(pose_at(0.0, 0.0, 0.0)).unwrap();
        graph.add_node(pose_at(1.0, 0.0, 0.0)).unwrap();
        graph.add_node(pose_at(1.0, 1.0, 0.0)).unwrap();
        graph.add_node(pose_at(5.0, 1.0, 0.0)).unwrap();
        graph.add_edge(0, 1, pose_at(1.0, 0.0, 0.0), 1.0).unwrap();
        graph.add_edge(1, 2, pose_at(0.0, 1.0, 0.0), 1.0).unwrap();
        graph.add_edge(2, 3, pose_at(-1.0, 0.0, 0.0), 1.0).unwrap();
        graph.add_edge(0, 3, pose_at(0.0, 1.0, 0.0), 1.0).unwrap();

        let result = graph
            .optimize(PoseGraphConfig {
                robust_threshold: 0.5,
                ..PoseGraphConfig::default()
            })
            .unwrap();
        assert!(result.converged, "result {result:?}");
        assert_eq!(result.robust_downweighted_edges, 0);
        assert!(result.final_cost < 1.0e-6, "cost {}", result.final_cost);
        let pose = graph.pose(3).unwrap();
        assert!(
            pose.position_m.x.abs() < 0.01 && (pose.position_m.y - 1.0).abs() < 0.01,
            "node 3 at {:?}",
            pose.position_m
        );
    }

    #[test]
    fn pose_graph_rejects_invalid_robust_threshold() {
        let mut graph = PoseGraph::<2, 1>::new();
        graph.add_node(pose_at(0.0, 0.0, 0.0)).unwrap();
        graph.add_node(pose_at(1.0, 0.0, 0.0)).unwrap();
        graph.add_edge(0, 1, pose_at(1.0, 0.0, 0.0), 1.0).unwrap();
        for bad in [-1.0, f32::NAN, f32::INFINITY] {
            assert_eq!(
                graph.optimize(PoseGraphConfig {
                    robust_threshold: bad,
                    ..PoseGraphConfig::default()
                }),
                Err(SpatialError::InvalidConfiguration),
                "threshold {bad}"
            );
        }
        // Rejected configs leave the graph untouched and still usable.
        let result = graph.optimize(PoseGraphConfig::default()).unwrap();
        assert!(result.converged, "result {result:?}");
        assert_eq!(result.robust_downweighted_edges, 0);
    }
}

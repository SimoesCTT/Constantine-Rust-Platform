#![no_std]
//! Grid-based path search and potential-field helpers. Coordinates are grid cells.
use constantine_types::Vec3;

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Cell {
    pub x: i32,
    pub y: i32,
}
impl Cell {
    pub const fn new(x: i32, y: i32) -> Self {
        Self { x, y }
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum NavError {
    InvalidDimensions,
    OutOfBounds,
    BlockedEndpoint,
    NoPath,
    CapacityExceeded,
}

/// Fixed-size occupancy grid to keep core navigation alloc-free and deterministic.
/// Cell value 0 means free, nonzero means occupied.
pub struct OccupancyGrid<const W: usize, const H: usize> {
    cells: [[u8; W]; H],
}
impl<const W: usize, const H: usize> OccupancyGrid<W, H> {
    pub const fn new() -> Self {
        Self { cells: [[0; W]; H] }
    }
    pub fn set(&mut self, c: Cell, occupied: bool) -> Result<(), NavError> {
        if c.x < 0 || c.y < 0 || c.x as usize >= W || c.y as usize >= H {
            return Err(NavError::OutOfBounds);
        }
        self.cells[c.y as usize][c.x as usize] = if occupied { 1 } else { 0 };
        Ok(())
    }
    pub fn is_free(&self, c: Cell) -> bool {
        c.x >= 0
            && c.y >= 0
            && (c.x as usize) < W
            && (c.y as usize) < H
            && self.cells[c.y as usize][c.x as usize] == 0
    }
    pub fn astar<const N: usize>(
        &self,
        start: Cell,
        goal: Cell,
    ) -> Result<([Cell; N], usize), NavError> {
        if W == 0 || H == 0 {
            return Err(NavError::InvalidDimensions);
        }
        if !self.is_free(start) || !self.is_free(goal) {
            return Err(NavError::BlockedEndpoint);
        }
        let mut open = [[false; W]; H];
        let mut closed = [[false; W]; H];
        let mut g = [[i32::MAX; W]; H];
        let mut parent = [[Cell::new(-1, -1); W]; H];
        let heuristic = |a: Cell, b: Cell| (a.x - b.x).abs() + (a.y - b.y).abs();
        open[start.y as usize][start.x as usize] = true;
        g[start.y as usize][start.x as usize] = 0;
        let mut found = false;
        for _ in 0..(W * H) {
            let mut best = Cell::new(-1, -1);
            let mut best_f = i32::MAX;
            for y in 0..H {
                for x in 0..W {
                    if open[y][x] {
                        let c = Cell::new(x as i32, y as i32);
                        let f = g[y][x].saturating_add(heuristic(c, goal));
                        if f < best_f {
                            best = c;
                            best_f = f;
                        }
                    }
                }
            }
            if best.x < 0 {
                break;
            }
            if best == goal {
                found = true;
                break;
            }
            let bx = best.x as usize;
            let by = best.y as usize;
            open[by][bx] = false;
            closed[by][bx] = true;
            let neighbors = [
                Cell::new(best.x + 1, best.y),
                Cell::new(best.x - 1, best.y),
                Cell::new(best.x, best.y + 1),
                Cell::new(best.x, best.y - 1),
            ];
            for n in neighbors {
                if !self.is_free(n) {
                    continue;
                }
                let nx = n.x as usize;
                let ny = n.y as usize;
                if closed[ny][nx] {
                    continue;
                }
                let tentative = g[by][bx].saturating_add(1);
                if tentative < g[ny][nx] {
                    g[ny][nx] = tentative;
                    parent[ny][nx] = best;
                    open[ny][nx] = true;
                }
            }
        }
        if !found {
            return Err(NavError::NoPath);
        }
        let mut rev = [Cell::new(0, 0); N];
        let mut len = 0usize;
        let mut cur = goal;
        loop {
            if len >= N {
                return Err(NavError::CapacityExceeded);
            }
            rev[len] = cur;
            len += 1;
            if cur == start {
                break;
            }
            cur = parent[cur.y as usize][cur.x as usize];
            if cur.x < 0 {
                return Err(NavError::NoPath);
            }
        }
        let mut path = [Cell::new(0, 0); N];
        for i in 0..len {
            path[i] = rev[len - 1 - i];
        }
        Ok((path, len))
    }

    /// Conservative supercover line-of-sight test between cell centers. At a
    /// diagonal corner crossing, both adjacent side cells must be free to avoid
    /// squeezing through occupied corners.
    pub fn line_is_free(&self, start: Cell, end: Cell) -> bool {
        if !self.is_free(start) || !self.is_free(end) {
            return false;
        }
        let mut x = start.x;
        let mut y = start.y;
        let nx = (end.x as i64 - start.x as i64).abs();
        let ny = (end.y as i64 - start.y as i64).abs();
        let sx = (end.x - start.x).signum();
        let sy = (end.y - start.y).signum();
        let mut ix = 0_i64;
        let mut iy = 0_i64;
        while ix < nx || iy < ny {
            let decision = (1 + 2 * ix) * ny - (1 + 2 * iy) * nx;
            if decision == 0 {
                if !self.is_free(Cell::new(x + sx, y)) || !self.is_free(Cell::new(x, y + sy)) {
                    return false;
                }
                x += sx;
                y += sy;
                ix += 1;
                iy += 1;
            } else if decision < 0 {
                x += sx;
                ix += 1;
            } else {
                y += sy;
                iy += 1;
            }
            if !self.is_free(Cell::new(x, y)) {
                return false;
            }
        }
        true
    }

    /// Greedy line-of-sight path simplification. Input/output use fixed arrays;
    /// only free, visible shortcuts are accepted.
    pub fn smooth_path<const N: usize>(
        &self,
        path: &[Cell; N],
        len: usize,
    ) -> Result<([Cell; N], usize), NavError> {
        if len == 0 {
            return Err(NavError::NoPath);
        }
        if len > N {
            return Err(NavError::CapacityExceeded);
        }
        for cell in path.iter().take(len) {
            if !self.is_free(*cell) {
                return Err(NavError::BlockedEndpoint);
            }
        }
        let mut output = [Cell::new(0, 0); N];
        output[0] = path[0];
        let mut output_len = 1_usize;
        let mut anchor = 0_usize;
        while anchor + 1 < len {
            let mut farthest = anchor + 1;
            for candidate in (anchor + 1)..len {
                if self.line_is_free(path[anchor], path[candidate]) {
                    farthest = candidate;
                }
            }
            if output_len >= N {
                return Err(NavError::CapacityExceeded);
            }
            output[output_len] = path[farthest];
            output_len += 1;
            anchor = farthest;
        }
        Ok((output, output_len))
    }
}
impl<const W: usize, const H: usize> Default for OccupancyGrid<W, H> {
    fn default() -> Self {
        Self::new()
    }
}

/// Repulsive potential contribution from a nearby obstacle; zero outside radius.
pub fn obstacle_repulsion(position: Vec3, obstacle: Vec3, influence_m: f32, gain: f32) -> Vec3 {
    let dx = position.x - obstacle.x;
    let dy = position.y - obstacle.y;
    let dz = position.z - obstacle.z;
    let d2 = dx * dx + dy * dy + dz * dz;
    if !d2.is_finite() || d2 <= 1.0e-8 || influence_m <= 0.0 || gain <= 0.0 {
        return Vec3::ZERO;
    }
    let d = libm::sqrtf(d2);
    if d >= influence_m {
        return Vec3::ZERO;
    }
    let scale = gain * (1.0 / d - 1.0 / influence_m) / (d * d * d);
    Vec3::new(dx * scale, dy * scale, dz * scale)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn astar_routes_around_block() {
        let mut g = OccupancyGrid::<5, 5>::new();
        g.set(Cell::new(2, 1), true).unwrap();
        g.set(Cell::new(2, 2), true).unwrap();
        g.set(Cell::new(2, 3), true).unwrap();
        let (p, n) = g.astar::<25>(Cell::new(0, 2), Cell::new(4, 2)).unwrap();
        assert!(n > 5);
        assert_eq!(p[0], Cell::new(0, 2));
        assert_eq!(p[n - 1], Cell::new(4, 2));
        let (sm, m) = g.smooth_path(&p, n).unwrap();
        assert!(m < n);
        for i in 0..m - 1 {
            assert!(g.line_is_free(sm[i], sm[i + 1]));
        }
    }
    #[test]
    fn blocked_start_rejected() {
        let mut g = OccupancyGrid::<3, 3>::new();
        g.set(Cell::new(0, 0), true).unwrap();
        assert_eq!(
            g.astar::<9>(Cell::new(0, 0), Cell::new(2, 2)),
            Err(NavError::BlockedEndpoint)
        );
    }
    #[test]
    fn repulsion_finite() {
        let f = obstacle_repulsion(Vec3::new(1.0, 0.0, 0.0), Vec3::ZERO, 2.0, 1.0);
        assert!(f.is_finite() && f.x > 0.0);
    }

    #[test]
    fn astar_reports_insufficient_output_capacity() {
        let g = OccupancyGrid::<3, 1>::new();
        assert_eq!(
            g.astar::<2>(Cell::new(0, 0), Cell::new(2, 0)),
            Err(NavError::CapacityExceeded)
        );
    }
    #[test]
    fn astar_reports_disconnected_goal() {
        let mut g = OccupancyGrid::<3, 3>::new();
        for y in 0..3 {
            g.set(Cell::new(1, y), true).unwrap();
        }
        assert_eq!(
            g.astar::<9>(Cell::new(0, 1), Cell::new(2, 1)),
            Err(NavError::NoPath)
        );
    }

    #[test]
    fn line_of_sight_open_diagonal() {
        let g = OccupancyGrid::<5, 5>::new();
        assert!(g.line_is_free(Cell::new(0, 0), Cell::new(4, 4)));
    }
    #[test]
    fn line_of_sight_blocks_occupied_cell() {
        let mut g = OccupancyGrid::<5, 1>::new();
        g.set(Cell::new(2, 0), true).unwrap();
        assert!(!g.line_is_free(Cell::new(0, 0), Cell::new(4, 0)));
    }
    #[test]
    fn line_of_sight_rejects_corner_cut() {
        let mut g = OccupancyGrid::<2, 2>::new();
        g.set(Cell::new(1, 0), true).unwrap();
        assert!(!g.line_is_free(Cell::new(0, 0), Cell::new(1, 1)));
    }
    #[test]
    fn smooth_path_shortens_open_grid_astar() {
        let g = OccupancyGrid::<5, 5>::new();
        let (p, n) = g.astar::<25>(Cell::new(0, 0), Cell::new(4, 4)).unwrap();
        let (sm, m) = g.smooth_path(&p, n).unwrap();
        assert!(m < n);
        assert_eq!(m, 2);
        assert_eq!(sm[0], Cell::new(0, 0));
        assert_eq!(sm[1], Cell::new(4, 4));
    }
}

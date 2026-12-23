//! Coarse occupancy grid derived from the height field (Phase 17).
//!
//! Uniform voxel stand-in; adaptive refinement lives in
//! [`crate::cam::octree::AdaptiveOctree`] (Phase 24). Cells are axis-aligned;
//! a cell is occupied when its center lies inside remaining stock
//! (`HeightField` SDF ≤ 0). Discardable — rebuild from the height field anytime.

#[cfg(test)]
use crate::cam::geometry_prep::SpatialVolume;
use crate::cam::heightfield::HeightField;
use crate::cam::rest_volume3d::RestVolume3D;
use crate::geometry::bounding_box::Aabb;
use glam::{DVec3, dvec3};

#[derive(Debug, Clone)]
pub struct OccupancyGrid {
    pub aabb: Aabb,
    pub nx: usize,
    pub ny: usize,
    pub nz: usize,
    /// Row-major `ix + iy*nx + iz*nx*ny`.
    occupied: Vec<bool>,
}

impl OccupancyGrid {
    /// Sample `HeightField` SDF onto an `n³` grid (clamped 8…32).
    pub fn from_heightfield(hf: &HeightField, resolution: usize) -> Self {
        let n = resolution.clamp(8, 32);
        // World domain so tilted CutFrame HFs still sample via signed_distance.
        let aabb = hf.world_aabb();
        let mut occupied = vec![false; n * n * n];
        let size = aabb.size();
        for iz in 0..n {
            for iy in 0..n {
                for ix in 0..n {
                    let p = dvec3(
                        aabb.min.x + (ix as f64 + 0.5) * size.x / n as f64,
                        aabb.min.y + (iy as f64 + 0.5) * size.y / n as f64,
                        aabb.min.z + (iz as f64 + 0.5) * size.z / n as f64,
                    );
                    occupied[Self::index(n, n, ix, iy, iz)] = hf.signed_distance(p) <= 0.0;
                }
            }
        }
        Self {
            aabb,
            nx: n,
            ny: n,
            nz: n,
            occupied,
        }
    }

    /// Sample Phase-10 [`RestVolume3D`] onto an `n³` display grid (clamped 8…32).
    pub fn from_rest_volume3d(vol: &RestVolume3D, resolution: usize) -> Self {
        let n = resolution.clamp(8, 32);
        let aabb = vol.bounds;
        let mut occupied = vec![false; n * n * n];
        let size = aabb.size();
        for iz in 0..n {
            for iy in 0..n {
                for ix in 0..n {
                    let p = dvec3(
                        aabb.min.x + (ix as f64 + 0.5) * size.x / n as f64,
                        aabb.min.y + (iy as f64 + 0.5) * size.y / n as f64,
                        aabb.min.z + (iz as f64 + 0.5) * size.z / n as f64,
                    );
                    occupied[Self::index(n, n, ix, iy, iz)] = vol.contains_world(p);
                }
            }
        }
        Self {
            aabb,
            nx: n,
            ny: n,
            nz: n,
            occupied,
        }
    }

    fn index(nx: usize, ny: usize, ix: usize, iy: usize, iz: usize) -> usize {
        ix + iy * nx + iz * nx * ny
    }

    fn idx(&self, ix: usize, iy: usize, iz: usize) -> usize {
        Self::index(self.nx, self.ny, ix, iy, iz)
    }

    pub fn is_occupied(&self, ix: usize, iy: usize, iz: usize) -> bool {
        self.occupied
            .get(self.idx(ix, iy, iz))
            .copied()
            .unwrap_or(false)
    }

    pub fn occupied_count(&self) -> usize {
        self.occupied.iter().filter(|&&o| o).count()
    }

    pub fn occupancy_fraction(&self) -> f64 {
        if self.occupied.is_empty() {
            return 0.0;
        }
        self.occupied_count() as f64 / self.occupied.len() as f64
    }

    pub fn cell_aabb(&self, ix: usize, iy: usize, iz: usize) -> Aabb {
        let sx = self.aabb.size().x / self.nx as f64;
        let sy = self.aabb.size().y / self.ny as f64;
        let sz = self.aabb.size().z / self.nz as f64;
        let min = dvec3(
            self.aabb.min.x + ix as f64 * sx,
            self.aabb.min.y + iy as f64 * sy,
            self.aabb.min.z + iz as f64 * sz,
        );
        Aabb {
            min,
            max: min + dvec3(sx, sy, sz),
        }
    }

    fn has_empty_neighbor(&self, ix: usize, iy: usize, iz: usize) -> bool {
        let dirs = [
            (-1isize, 0, 0),
            (1, 0, 0),
            (0, -1, 0),
            (0, 1, 0),
            (0, 0, -1),
            (0, 0, 1),
        ];
        for (dx, dy, dz) in dirs {
            let jx = ix as isize + dx;
            let jy = iy as isize + dy;
            let jz = iz as isize + dz;
            if jx < 0
                || jy < 0
                || jz < 0
                || jx >= self.nx as isize
                || jy >= self.ny as isize
                || jz >= self.nz as isize
            {
                return true;
            }
            if !self.is_occupied(jx as usize, jy as usize, jz as usize) {
                return true;
            }
        }
        false
    }

    /// Wireframe edges for surface voxels only (cap for overlay performance).
    pub fn surface_wire_segments(&self, max_cells: usize) -> Vec<(DVec3, DVec3)> {
        let mut segs = Vec::new();
        let mut drawn = 0usize;
        for iz in 0..self.nz {
            for iy in 0..self.ny {
                for ix in 0..self.nx {
                    if !self.is_occupied(ix, iy, iz) {
                        continue;
                    }
                    if !self.has_empty_neighbor(ix, iy, iz) {
                        continue;
                    }
                    let bb = self.cell_aabb(ix, iy, iz);
                    push_aabb_edges(&mut segs, &bb);
                    drawn += 1;
                    if drawn >= max_cells {
                        return segs;
                    }
                }
            }
        }
        segs
    }
}

fn push_aabb_edges(segs: &mut Vec<(DVec3, DVec3)>, bb: &Aabb) {
    let c = [
        dvec3(bb.min.x, bb.min.y, bb.min.z),
        dvec3(bb.max.x, bb.min.y, bb.min.z),
        dvec3(bb.max.x, bb.max.y, bb.min.z),
        dvec3(bb.min.x, bb.max.y, bb.min.z),
        dvec3(bb.min.x, bb.min.y, bb.max.z),
        dvec3(bb.max.x, bb.min.y, bb.max.z),
        dvec3(bb.max.x, bb.max.y, bb.max.z),
        dvec3(bb.min.x, bb.max.y, bb.max.z),
    ];
    for (i, j) in [
        (0, 1),
        (1, 2),
        (2, 3),
        (3, 0),
        (4, 5),
        (5, 6),
        (6, 7),
        (7, 4),
        (0, 4),
        (1, 5),
        (2, 6),
        (3, 7),
    ] {
        segs.push((c[i], c[j]));
    }
}

#[cfg(test)]
impl SpatialVolume for OccupancyGrid {
    fn contains(&self, point: DVec3) -> bool {
        let size = self.aabb.size();
        if size.x < 1e-12 || size.y < 1e-12 || size.z < 1e-12 {
            return false;
        }
        if point.x < self.aabb.min.x
            || point.x > self.aabb.max.x
            || point.y < self.aabb.min.y
            || point.y > self.aabb.max.y
            || point.z < self.aabb.min.z
            || point.z > self.aabb.max.z
        {
            return false;
        }
        let ix = ((point.x - self.aabb.min.x) / size.x * self.nx as f64).floor() as isize;
        let iy = ((point.y - self.aabb.min.y) / size.y * self.ny as f64).floor() as isize;
        let iz = ((point.z - self.aabb.min.z) / size.z * self.nz as f64).floor() as isize;
        let ix = ix.clamp(0, self.nx as isize - 1) as usize;
        let iy = iy.clamp(0, self.ny as isize - 1) as usize;
        let iz = iz.clamp(0, self.nz as isize - 1) as usize;
        self.is_occupied(ix, iy, iz)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cam::stock::StockBox;
    use glam::dvec3;

    #[test]
    fn full_stock_mostly_occupied() {
        let stock = StockBox::from_aabb(
            Aabb {
                min: dvec3(0.0, 0.0, 0.0),
                max: dvec3(10.0, 10.0, 10.0),
            },
            0.0,
        );
        let hf = HeightField::from_stock(&stock, 16);
        let grid = OccupancyGrid::from_heightfield(&hf, 12);
        assert!(grid.occupancy_fraction() > 0.9);
        assert!(grid.contains(dvec3(5.0, 5.0, 5.0)));
        assert!(!grid.contains(dvec3(5.0, 5.0, 15.0)));
        let wires = grid.surface_wire_segments(500);
        assert!(!wires.is_empty());
    }
}

//! The stock as an obstacle in its real shape (2026-12-23): the material
//! columns or voxels of a stock that is not a plain solid — the part as an
//! earlier setup left it — instead of the box around it. A tool above the
//! milled part is clear even where a thin rim far off (the allowance under
//! the part, stood up) makes the box reach higher.
//!
//! Safe side: each column interval or voxel counts as its whole cell, so a
//! contact is never missed; a tool within a cell of the material may count
//! as touching it.

use super::fixture_body::Obstacle;
use crate::cam::stock::{StockBox, StockShape};
use crate::geometry::bounding_box::Aabb;
use glam::DVec3;

/// A stock whose shape is columns or voxels, as an obstacle.
#[derive(Debug)]
pub struct StockBody(pub StockBox);

impl StockBody {
    /// The stock's real shape where the box around it would say too much
    /// (`None`: the shape is a solid its box describes well enough).
    pub fn of(stock: &StockBox) -> Option<Self> {
        matches!(stock.shape, StockShape::Columns { .. } | StockShape::Occupancy { .. } | StockShape::Blocks(_)).then(|| Self(stock.clone()))
    }
}

/// Box around a finite cylinder.
fn cylinder_bounds(origin: DVec3, axis: DVec3, length: f64, radius: f64) -> Aabb {
    let a = axis.try_normalize().unwrap_or(DVec3::Z);
    let end = origin + a * length.max(0.0);
    let r = DVec3::splat(radius.max(0.0));
    Aabb { min: origin.min(end) - r, max: origin.max(end) + r }
}

/// Index range of the cells along one axis that `lo..hi` touches.
fn cell_range(lo: f64, hi: f64, min: f64, size: f64, n: usize) -> Option<(usize, usize)> {
    if size <= 0.0 || n == 0 {
        return None;
    }
    let f = |v: f64| ((v - min) / size * n as f64).floor();
    let (a, b) = (f(lo).max(0.0), f(hi).min(n as f64 - 1.0));
    (a <= b).then_some((a as usize, b as usize))
}

impl Obstacle for StockBody {
    #[cfg(test)]
    fn bounds(&self) -> Aabb {
        self.0.aabb
    }

    fn cylinder_contact(&self, origin: DVec3, axis: DVec3, length: f64, radius: f64) -> Option<Aabb> {
        let cb = cylinder_bounds(origin, axis, length, radius);
        let hit = |cell: Aabb| super::heuristics::cylinder_hits_aabb(origin, axis, length, radius, &cell).then_some(cell);
        match &self.0.shape {
            StockShape::Columns { bounds, nx, ny, cols } => {
                let s = bounds.size();
                let (x0, x1) = cell_range(cb.min.x, cb.max.x, bounds.min.x, s.x, *nx)?;
                let (y0, y1) = cell_range(cb.min.y, cb.max.y, bounds.min.y, s.y, *ny)?;
                let (cx, cy) = (s.x / *nx as f64, s.y / *ny as f64);
                for iy in y0..=y1 {
                    for ix in x0..=x1 {
                        for iv in &cols[ix + iy * nx] {
                            let (lo, hi) = (iv[0].max(cb.min.z), iv[1].min(cb.max.z));
                            if lo > hi {
                                continue;
                            }
                            let min = DVec3::new(bounds.min.x + ix as f64 * cx, bounds.min.y + iy as f64 * cy, iv[0]);
                            let cell = Aabb { min, max: DVec3::new(min.x + cx, min.y + cy, iv[1]) };
                            if let Some(c) = hit(cell) {
                                return Some(c);
                            }
                        }
                    }
                }
                None
            }
            StockShape::Occupancy { bounds, nx, ny, nz, occupied } => {
                let s = bounds.size();
                let (x0, x1) = cell_range(cb.min.x, cb.max.x, bounds.min.x, s.x, *nx)?;
                let (y0, y1) = cell_range(cb.min.y, cb.max.y, bounds.min.y, s.y, *ny)?;
                let (z0, z1) = cell_range(cb.min.z, cb.max.z, bounds.min.z, s.z, *nz)?;
                let c = DVec3::new(s.x / *nx as f64, s.y / *ny as f64, s.z / *nz as f64);
                for iz in z0..=z1 {
                    for iy in y0..=y1 {
                        for ix in x0..=x1 {
                            if !occupied[ix + iy * nx + iz * nx * ny] {
                                continue;
                            }
                            let min = bounds.min + DVec3::new(ix as f64, iy as f64, iz as f64) * c;
                            if let Some(h) = hit(Aabb { min, max: min + c }) {
                                return Some(h);
                            }
                        }
                    }
                }
                None
            }
            StockShape::Blocks(b) => b.iter().find_map(|b| hit(b.stock.aabb)),
            _ => super::heuristics::cylinder_hits_aabb(origin, axis, length, radius, &self.0.aabb).then_some(self.0.aabb),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::dvec3;

    /// A 2 mm rim standing 1 mm above a part that fills the rest: a shaft
    /// right above the part is clear, the same shaft over the rim is not;
    /// the box around both would call both a hit.
    #[test]
    fn a_shaft_above_the_milled_part_is_clear_of_a_rim_far_off() {
        let bounds = Aabb { min: dvec3(0.0, 0.0, 0.0), max: dvec3(40.0, 27.0, 142.0) };
        let (nx, ny) = (80, 54);
        let mut cols = vec![vec![[0.0, 141.0]]; nx * ny];
        for iy in 0..4 {
            for ix in 0..nx {
                cols[ix + iy * nx] = vec![[0.0, 142.0]];
            }
        }
        let stock = StockBox::from_columns(bounds, nx, ny, cols).unwrap();
        let body = StockBody::of(&stock).expect("columns");
        // Shaft Ø6.4 from 1 mm above the part, 20 mm long, 17 mm from the rim.
        assert!(body.cylinder_contact(dvec3(20.0, 22.0, 142.0), DVec3::Z, 20.0, 3.2).is_none());
        assert!(super::super::heuristics::cylinder_hits_aabb(dvec3(20.0, 22.0, 142.0), DVec3::Z, 20.0, 3.2, &stock.aabb));
        // Over the rim, and dipping into the part: hits.
        assert!(body.cylinder_contact(dvec3(20.0, 1.0, 141.5), DVec3::Z, 20.0, 3.2).is_some());
        assert!(body.cylinder_contact(dvec3(20.0, 22.0, 140.5), DVec3::Z, 20.0, 3.2).is_some());
        // Sideways through the part: hits.
        assert!(body.cylinder_contact(dvec3(-5.0, 20.0, 100.0), DVec3::X, 50.0, 3.0).is_some());
        // A plain box stock stays its box.
        assert!(StockBody::of(&StockBox::from_aabb(bounds, 0.0)).is_none());
    }

    /// Two raw blocks: a holder down in the air between them is clear, over
    /// a block it is not, and the tip above neither meets the box round both.
    #[test]
    fn the_air_between_raw_blocks_is_free() {
        let at = |x: f64| crate::cam::stock::StockBlock {
            bodies: vec![],
            stock: StockBox::from_aabb(Aabb { min: dvec3(x, 0.0, 0.0), max: dvec3(x + 50.0, 50.0, 20.0) }, 0.0),
        };
        let stock = StockBox::from_blocks(vec![at(0.0), at(90.0)]).unwrap();
        let body = StockBody::of(&stock).expect("blocks");
        assert!(body.cylinder_contact(dvec3(70.0, 25.0, 5.0), DVec3::Z, 50.0, 19.0).is_none());
        assert!(body.cylinder_contact(dvec3(70.0, 25.0, 5.0), DVec3::Z, 50.0, 21.0).is_some());
        assert_eq!(stock.ray_solid_interval(dvec3(70.0, 25.0, 0.0), DVec3::Z), None);
        assert_eq!(stock.ray_solid_interval(dvec3(100.0, 25.0, 0.0), DVec3::Z), Some((0.0, 20.0)));
        // From the side: the first to the last material.
        assert_eq!(stock.ray_solid_interval(dvec3(0.0, 25.0, 5.0), DVec3::X), Some((0.0, 140.0)));
        let field = crate::cam::heightfield::HeightField::from_stock(&stock, 128);
        assert_eq!((field.sample_z(25.0, 25.0), field.sample_z(70.0, 25.0), field.sample_z(115.0, 25.0)), (Some(20.0), Some(0.0), Some(20.0)));
        // Cut down to a window: only what stands in it.
        let w = stock.window(Aabb { min: dvec3(40.0, 0.0, 0.0), max: dvec3(80.0, 50.0, 20.0) });
        assert!(w.contains_world(dvec3(45.0, 25.0, 5.0)) && !w.contains_world(dvec3(60.0, 25.0, 5.0)));
        let mut low = stock.clone();
        low.lowered(3.0);
        assert_eq!((low.aabb.min.z, low.of_body(crate::scene::object_id::BodyId(9)).aabb.min.z), (-3.0, -3.0));
        assert!(low.contains_world(dvec3(100.0, 25.0, -2.0)) && !low.contains_world(dvec3(70.0, 25.0, -2.0)));
    }
}

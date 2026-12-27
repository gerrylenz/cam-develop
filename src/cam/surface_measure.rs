//! How close the milled surface comes to the model, in figures: what still
//! stands above it (or is missing), measured on the simulation's own rest
//! material along the rays its target/actual colours use. No material model
//! of its own, and nothing plans or checks by it.

use crate::cam::rest_dexel_mesh::{PartDexels, vertical_hits};
use crate::cam::rest_volume3d::RestVolume3D;
use glam::DVec3;

/// Shares of the surface are told for these distances [mm].
pub const LIMITS_MM: [f64; 4] = [0.05, 0.1, 0.2, 0.5];
/// Flatter to the ray than this (|n · ray|): the height along the ray says
/// nothing about the distance. About 80° for vertical rays.
pub const STEEP_COS: f64 = 0.17;
/// Share of the surface that is closer to the model than the figure told.
const MOST: f64 = 0.9;
/// Missing material is a gouge from here on (as the colours).
const GOUGE_MM: f64 = crate::cam::session::REST_COMPARE_TOL_MM;

/// The surface at one ray.
#[derive(Debug, Clone, Copy)]
pub struct Sample {
    /// Material above the surface, square to it [mm]; missing: negative.
    pub over: f64,
    /// Surface this ray stands for [mm²].
    pub area: f64,
    pub at: DVec3,
}

/// The figures of one surface.
#[derive(Debug, Clone, PartialEq)]
pub struct SurfaceFigures {
    /// Measured surface [mm²].
    pub area: f64,
    /// Surface too steep to measure [mm²].
    pub steep: f64,
    /// Share (0…1) with at most [`LIMITS_MM`] standing on it.
    pub within: [f64; 4],
    /// 90 % of the surface have at most this standing on it [mm].
    pub most: f64,
    /// The most that stands anywhere [mm], and where.
    pub max: f64,
    pub max_at: DVec3,
    /// Surface with missing material beyond the tolerance [mm²], and the
    /// deepest place [mm].
    pub gouged: f64,
    pub deepest: f64,
}

impl SurfaceFigures {
    /// `None` without a sample.
    pub fn of(mut samples: Vec<Sample>, steep: f64) -> Option<Self> {
        samples.retain(|s| s.over.is_finite() && s.area.is_finite() && s.area > 0.0);
        samples.sort_by(|a, b| a.over.total_cmp(&b.over));
        let area: f64 = samples.iter().map(|s| s.area).sum();
        let (first, last) = (samples.first()?, samples.last()?);
        let within = LIMITS_MM.map(|l| samples.iter().take_while(|s| s.over <= l).map(|s| s.area).sum::<f64>() / area + 0.0);
        let mut sum = 0.0;
        let most = samples
            .iter()
            .find(|s| {
                sum += s.area;
                sum >= MOST * area
            })
            .map_or(last.over, |s| s.over);
        Some(Self {
            area,
            // (An empty sum is −0, as above.)
            steep: steep + 0.0,
            within,
            most: most.max(0.0),
            max: last.over.max(0.0),
            max_at: last.at,
            gouged: samples.iter().take_while(|s| s.over < -GOUGE_MM).map(|s| s.area).sum::<f64>() + 0.0,
            deepest: (-first.over).max(0.0),
        })
    }
}

/// `rest` against the part on the surface `faces` (world triangles), seen
/// from above or, with `from_below`, from below. `None`: nothing of it is
/// seen from there.
pub fn measure(rest: &RestVolume3D, part: &PartDexels, faces: &[[DVec3; 3]], from_below: bool) -> Option<SurfaceFigures> {
    let (fnx, fny) = rest.dexel_dims();
    if (part.fnx, part.fny) != (fnx, fny) {
        return None;
    }
    let (dx, dy) = rest.dexel_cell_size();
    let (x0, y0) = (rest.bounds.min.x, rest.bounds.min.y);
    // The middle ray of each cell keeps what the coarse cells still call
    // material, up to a cell high: it says nothing about a surface.
    let k = rest.display_rays_per_cell();
    let kept = |fx: usize, fy: usize| k >= 3 && fx % k == k / 2 && fy % k == k / 2;
    let own = vertical_hits((x0, y0), dx, dy, fnx, fny, faces);
    let mut samples = Vec::new();
    for (i, own) in own.iter().enumerate() {
        let (fx, fy) = (i % fnx, i / fnx);
        if own.is_empty() || kept(fx, fy) {
            continue;
        }
        let Some((z, level)) = part.end(i, from_below) else { continue };
        // Its outermost place here must belong to the surface asked for.
        if (level as f64) < STEEP_COS || !own.iter().any(|h| (h.0 - z).abs() < 1e-6) {
            continue;
        }
        let ray = rest.dexel_ray(fx, fy);
        let up = match (from_below, ray.first(), ray.last()) {
            (false, _, Some(l)) => l[1] - z,
            (true, Some(f), _) => z - f[0],
            // Cut away altogether: the part's whole thickness is missing.
            _ => -part.thickness(i),
        };
        let at = DVec3::new(x0 + (fx as f64 + 0.5) * dx, y0 + (fy as f64 + 0.5) * dy, z);
        samples.push(Sample { over: up * level as f64, area: dx * dy / level as f64, at });
    }
    SurfaceFigures::of(samples, steep_area(faces, |_| DVec3::Z))
}

/// Area of the triangles too steep for the ray through their middle.
pub fn steep_area(tris: &[[DVec3; 3]], ray: impl Fn(DVec3) -> DVec3) -> f64 {
    tris.iter()
        .filter_map(|[a, b, c]| {
            let n = (*b - *a).cross(*c - *a);
            let len = n.length();
            (len > 1e-14 && (n.dot(ray((*a + *b + *c) / 3.0)) / len).abs() < STEEP_COS).then_some(0.5 * len)
        })
        .sum()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cam::rest_dexel_mesh::{part_dexels, relief_dexels};
    use crate::cam::stock::StockBox;
    use crate::geometry::bounding_box::Aabb;

    fn sample(over: f64, area: f64) -> Sample {
        Sample { over, area, at: DVec3::new(over, 0.0, 0.0) }
    }

    #[test]
    fn shares_count_by_area() {
        let f = SurfaceFigures::of(vec![sample(0.3, 1.0), sample(0.02, 5.0), sample(0.08, 3.0), sample(-0.2, 1.0)], 7.0).unwrap();
        assert!((f.within[0] - 0.6).abs() < 1e-12 && (f.within[1] - 0.9).abs() < 1e-12 && f.within[3] == 1.0, "{f:?}");
        assert!((f.most, f.max, f.deepest, f.gouged, f.steep) == (0.08, 0.3, 0.2, 1.0, 7.0), "{f:?}");
        assert_eq!(f.max_at.x, 0.3);
        assert!(SurfaceFigures::of(Vec::new(), 1.0).is_none());
    }

    fn quad(p: [DVec3; 4]) -> [[DVec3; 3]; 2] {
        [[p[0], p[1], p[2]], [p[0], p[2], p[3]]]
    }

    /// An untouched block over a slope of 45°: the height counts square to
    /// the slope, its area is the slope's own, and a wall is told as steep.
    #[test]
    fn a_slope_is_measured_square_to_it() {
        let v = DVec3::new;
        let stock = StockBox::from_aabb(Aabb { min: v(0.0, 0.0, 0.0), max: v(20.0, 20.0, 10.0) }, 0.0);
        let rest = RestVolume3D::from_stock(&stock, 2.0);
        // Rises to 5 over 5 mm, from x = 5; level at 5 beyond; the wall at 20.
        let slope = quad([v(5.0, 0.0, 0.0), v(10.0, 0.0, 5.0), v(10.0, 20.0, 5.0), v(5.0, 20.0, 0.0)]);
        let level = quad([v(10.0, 0.0, 5.0), v(20.0, 0.0, 5.0), v(20.0, 20.0, 5.0), v(10.0, 20.0, 5.0)]);
        let wall = quad([v(20.0, 0.0, 0.0), v(20.0, 20.0, 0.0), v(20.0, 20.0, 5.0), v(20.0, 0.0, 5.0)]);
        let all: Vec<_> = [slope, level, wall].concat();
        let part = relief_dexels(&rest, &all);
        let f = measure(&rest, &part, &level, false).unwrap();
        assert!((f.area - 200.0).abs() < 6.0 && (f.max - 5.0).abs() < 1e-6 && (f.most - 5.0).abs() < 1e-6 && f.within == [0.0; 4] && f.within[0].is_sign_positive(), "{f:?}");
        let f = measure(&rest, &part, &slope, false).unwrap();
        assert!((f.area - 5.0 * 2f64.sqrt() * 20.0).abs() < 8.0, "{f:?}");
        assert!((f.max - 10.0 / 2f64.sqrt()).abs() < 0.2, "{f:?}");
        let f = measure(&rest, &part, &all, false).unwrap();
        assert!((f.steep - 100.0).abs() < 1e-9, "{f:?}");
        assert!(measure(&rest, &part, &wall, false).is_none());
    }

    /// From below the lower side counts, and only that; what the cutter took
    /// out of the part is missing material.
    #[test]
    fn from_below_and_a_cut_too_deep() {
        let v = DVec3::new;
        let stock = StockBox::from_aabb(Aabb { min: v(0.0, 0.0, 0.0), max: v(20.0, 20.0, 10.0) }, 0.0);
        let mut rest = RestVolume3D::from_stock(&stock, 2.0);
        // A closed plate 3…9 as large as the stock.
        let (lo, hi) = (v(0.0, 0.0, 3.0), v(20.0, 20.0, 9.0));
        let bottom = quad([lo, v(hi.x, lo.y, lo.z), v(hi.x, hi.y, lo.z), v(lo.x, hi.y, lo.z)]);
        let top = quad([v(lo.x, lo.y, hi.z), v(hi.x, lo.y, hi.z), hi, v(lo.x, hi.y, hi.z)]);
        let part = part_dexels(&rest, &[bottom, top].concat());
        let f = measure(&rest, &part, &bottom, true).unwrap();
        assert!((f.max - 3.0).abs() < 1e-6 && f.gouged == 0.0, "{f:?}");
        assert!(measure(&rest, &part, &bottom, false).is_none());
        rest.carve_flat_cylinder(v(10.0, 10.0, 7.0), DVec3::Z, 4.0, 10.0);
        let f = measure(&rest, &part, &top, false).unwrap();
        assert!((f.deepest - 2.0).abs() < 1e-6 && (f.gouged - std::f64::consts::PI * 16.0).abs() < 3.0, "{f:?}");
        assert!((f.max - 1.0).abs() < 1e-6, "{f:?}");
    }

    /// Rows of a ball mill on a level plate: the ridges between them are as
    /// high as the ball leaves them, and the shares those of a circle's arc.
    #[test]
    fn the_ridges_of_a_ball_mill_come_out_as_reckoned() {
        use crate::cam::toolpath::{MotionType, Toolpath, ToolpathPoint};
        let v = DVec3::new;
        let stock = StockBox::from_aabb(Aabb { min: v(0.0, 0.0, 0.0), max: v(40.0, 40.0, 10.0) }, 0.0);
        let mut rest = RestVolume3D::from_stock(&stock, 2.0);
        let (r, apart, z) = (3.0, 1.5, 6.0);
        let mut points = Vec::new();
        for k in 0..=30 {
            let y = -2.0 + k as f64 * apart;
            for x in if k % 2 == 0 { [-5.0, 45.0] } else { [45.0, -5.0] } {
                points.push(ToolpathPoint::xyz(v(x, y, z), MotionType::Feed));
            }
        }
        let path = Toolpath::new(crate::scene::object_id::ToolpathId(1), "rows", points);
        rest.apply_toolpath_append(&path, 1.0, r, DVec3::Z, crate::cam::heightfield::RemovalProfile::BallNose, 12.0);
        let top = quad([v(0.0, 0.0, z), v(40.0, 0.0, z), v(40.0, 40.0, z), v(0.0, 40.0, z)]);
        let f = measure(&rest, &relief_dexels(&rest, &top), &top, false).unwrap();
        let high = |d: f64| r - (r * r - d * d).sqrt();
        let share = |h: f64| (r * r - (r - h) * (r - h)).sqrt() / (0.5 * apart);
        assert!((f.max - high(0.5 * apart)).abs() < 0.01, "{} {f:?}", high(0.5 * apart));
        assert!((f.within[0] - share(0.05)).abs() < 0.05, "{} {f:?}", share(0.05));
        assert!((f.most - high(0.9 * 0.5 * apart)).abs() < 0.01 && f.within[1] == 1.0 && f.gouged == 0.0, "{f:?}");
    }
}

//! Ball mill for the finishing of a relief by how fine the relief is
//! (accepted 2026-12-16): what each ball leaves standing on the mesh — the
//! valleys it is too wide for — is measured, and a smaller ball is taken
//! only where it brings the part noticeably closer to the model.

use crate::geometry::portable::PlaneLength;
use crate::cam::threed_finishing::top_map::{TopMap, profile_height};
use crate::cad::relief::ReliefMesh;
use crate::scene::object_id::BodyId;
use glam::DVec3;
use std::collections::HashMap;
use std::sync::Arc;

/// Places measured per ball radius: the finer the ball, the finer the grid
/// (the work stays the same: a small ball looks at fewer cells).
const PLACES_PER_RADIUS: f64 = 5.0;
/// Share of the surface that must be closer to the model than the figure.
const SHARE: f64 = 0.9;

/// What a finishing ball may leave by that measure [mm]: the hair of a
/// carved head shows with 0.35, is gone with 0.65. There is no bend in the
/// figure to find a ball by: it falls evenly with the diameter, while half
/// the diameter takes at least twice the time.
const MAX_LEFT_MM: f64 = 0.4;

/// The smallest ball goes over the rest only when it leaves this much less
/// [mm].
const WORTH_MM: f64 = 0.05;

/// Places measured on a surface of a part at most (a large one: coarser).
const MAX_PLACES: f64 = 160_000.0;
/// On a surface of a part a smaller ball is worth its way when it takes
/// material from at least this much of it [mm²].
const WORTH_AREA_MM2: f64 = 3.0;
/// The largest of the smaller balls that takes this share of what the
/// smallest would.
const REST_SHARE: f64 = 0.9;
/// Steeper than this (cosine of the slope) a height says nothing: walls.
const STEEP_COS: f64 = 0.17;

/// The parts' triangles and maps by body and tool axis, read once each.
pub(crate) struct PartMaps<'a> {
    breps: &'a HashMap<BodyId, std::path::PathBuf>,
    read: std::cell::RefCell<HashMap<(BodyId, [u64; 3]), Option<std::rc::Rc<PartMap>>>>,
}

struct PartMap {
    /// Triangles per face, in the tool's frame.
    faces: Vec<Vec<[DVec3; 3]>>,
    map: TopMap,
}

/// Ball mill for the 3D rest finishing of a surface ([`PartMaps::rest_ball`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct RestBall {
    pub diameter: f64,
    /// Where the ball before leaves material this one takes [mm²].
    pub area: f64,
    /// The most it leaves there [mm].
    pub height: f64,
}

impl<'a> PartMaps<'a> {
    pub fn new(breps: &'a HashMap<BodyId, std::path::PathBuf>) -> Self {
        Self { breps, read: Default::default() }
    }

    fn of(&self, body: BodyId, axis: DVec3) -> Option<std::rc::Rc<PartMap>> {
        let key = (body, axis.to_array().map(f64::to_bits));
        self.read
            .borrow_mut()
            .entry(key)
            .or_insert_with(|| {
                let frame = crate::cam::cut_frame::CutFrame::from_approach(DVec3::ZERO, axis);
                let mut faces = crate::cam::threed_finishing::top_map::brep_triangles(self.breps.get(&body)?)?;
                faces.iter_mut().flatten().flatten().for_each(|p| *p = frame.local(*p));
                let all: Vec<_> = faces.iter().flatten().copied().collect();
                Some(std::rc::Rc::new(PartMap { map: TopMap::from_triangles(&all)?, faces }))
            })
            .clone()
    }

    /// The smaller ball that goes over what the ball Ø `before` leaves on the
    /// faces of `feat` (inner corners and hollows narrower than it), the tool
    /// along `axis`. `None`: nothing worth it, or the surface is not known.
    pub fn rest_ball(&self, feat: &crate::cam::feature::CamFeature, axis: DVec3, before: f64, smaller: Vec<f64>) -> Option<RestBall> {
        if smaller.is_empty() {
            return None;
        }
        let locals = feat.face_locals()?;
        let part = self.of(feat.body_id, axis)?;
        let region: Vec<_> = locals.iter().map(|&i| part.faces.get(i as usize)).collect::<Option<Vec<_>>>()?.into_iter().flatten().copied().collect();
        rest_ball(&part.map, &region, before, smaller)
    }

    /// [`relief_edges`] on the faces of `feat`, the tool along `axis`.
    pub fn edges(&self, feat: &crate::cam::feature::CamFeature, axis: DVec3, d: f64) -> Option<f64> {
        let locals = feat.face_locals()?;
        let part = self.of(feat.body_id, axis)?;
        let region: Vec<_> = locals.iter().map(|&i| part.faces.get(i as usize)).collect::<Option<Vec<_>>>()?.into_iter().flatten().copied().collect();
        Some(crate::cam::toolpath_gen::inner_edge_length(&part.map, Some(&part.map.same_cells(&region)), d)).filter(|l| *l >= WORTH_EDGE_MM)
    }
}

/// Kehlen nachfahren is worth its own operation from this length of inner
/// edges on [mm].
const WORTH_EDGE_MM: f64 = 20.0;

/// The inner edges of a relief (tool along +Z) for a ball Ø `d` [mm], when
/// they are worth a pass.
pub(crate) fn relief_edges(tris: &[[DVec3; 3]], d: f64) -> Option<f64> {
    let map = TopMap::from_triangles(tris)?;
    Some(crate::cam::toolpath_gen::inner_edge_length(&map, None, d)).filter(|l| *l >= WORTH_EDGE_MM)
}

/// See [`PartMaps::rest_ball`]: `map` of the whole part, `region` its faces.
fn rest_ball(map: &TopMap, region: &[[DVec3; 3]], before: f64, mut smaller: Vec<f64>) -> Option<RestBall> {
    smaller.sort_by(|a, b| b.total_cmp(a));
    smaller.dedup_by(|a, b| (*a - *b).abs() < 1e-6);
    let smallest = *smaller.last()?;
    let (lo, hi) = region.iter().flatten().fold((DVec3::INFINITY, DVec3::NEG_INFINITY), |(l, h), p| (l.min(*p), h.max(*p)));
    if region.is_empty() || !(hi.x > lo.x && hi.y > lo.y) {
        return None;
    }
    // The tips that reach the surface stand up to a radius beside it.
    let r = 0.5 * before;
    let (x0, y0, x1, y1) = (lo.x - r, lo.y - r, hi.x + r, hi.y + r);
    let step = (0.5 * smallest / PLACES_PER_RADIUS).max(((x1 - x0) * (y1 - y0) / MAX_PLACES).sqrt()).max(0.05);
    let grid = Grid::new((x0, y0, x1, y1), step);
    let own = map.same_cells(region);
    // Places on the surface as seen from above, with the slope's cosine
    // (heights count at right angles to the surface).
    let on = |x: f64, y: f64| own.height(x, y).filter(|z| map.height(x, y).is_some_and(|t| t - z < 0.05));
    let places: Vec<Option<f64>> = (0..grid.nx * grid.ny)
        .map(|k| {
            let (x, y) = grid.at(k % grid.nx, k / grid.nx);
            let z = on(x, y)?;
            let along = |dx: f64, dy: f64| match (own.height(x - dx, y - dy), own.height(x + dx, y + dy)) {
                (Some(a), Some(b)) => (b - a) / (2.0 * step),
                (Some(a), None) => (z - a) / step,
                (None, Some(b)) => (b - z) / step,
                (None, None) => 0.0,
            };
            let (gx, gy) = (along(step, 0.0), along(0.0, step));
            Some(1.0 / (1.0 + gx * gx + gy * gy).sqrt()).filter(|c| *c > STEEP_COS)
        })
        .collect();
    let left = |d: f64| grid.left_by_ball(map, 0.5 * d);
    let big = left(before);
    let min = crate::cam::toolpath_gen::REST_MIN_MM;
    // Volume and area a ball takes of what the one before leaves, and how high it stands.
    let takes = |d: f64| {
        let small = left(d);
        let mut sum = (0.0, 0.0, 0.0_f64);
        for ((c, a), b) in places.iter().zip(&big).zip(&small) {
            let (Some(c), Some(a), Some(b)) = (c, a, b) else { continue };
            let (a, b) = (a * c, b * c);
            if a.is_finite() && a > min && a - b > 0.5 * min {
                sum = (sum.0 + (a - b) * step * step / c, sum.1 + step * step / c, sum.2.max(a));
            }
        }
        sum
    };
    let most = takes(smallest);
    if most.1 < WORTH_AREA_MM2 {
        return None;
    }
    let (diameter, (_, area, height)) =
        smaller.into_iter().filter(|d| *d > smallest).map(|d| (d, takes(d))).find(|(_, t)| t.0 >= REST_SHARE * most.0 && t.1 >= WORTH_AREA_MM2).unwrap_or((smallest, most));
    Some(RestBall { diameter, area, height })
}

/// Relief meshes by body.
pub type Reliefs = HashMap<BodyId, Arc<ReliefMesh>>;

/// The relief meshes of `doc`.
pub fn reliefs_of(doc: &crate::cad::geometry::CadDocument) -> Reliefs {
    doc.bodies.iter().filter_map(|b| Some((b.id, b.relief.clone()?))).collect()
}

/// Ball mill for a relief ([`choose_ball`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BallChoice {
    pub diameter: f64,
    /// What it leaves on the model [mm]: 90 % of the surface has less.
    pub left: f64,
    /// The smallest ball and what that would leave, if noticeably less: it
    /// goes over what the other one left.
    pub finest: Option<(f64, f64)>,
}

/// The largest of `diameters` that leaves at most [`MAX_LEFT_MM`] on the
/// relief `tris` (tool along +Z), else the smallest. `None`: no surface or
/// no diameter.
pub fn choose_ball(tris: &[[DVec3; 3]], mut diameters: Vec<f64>) -> Option<BallChoice> {
    diameters.sort_by(|a, b| b.total_cmp(a));
    diameters.dedup_by(|a, b| (*a - *b).abs() < 1e-6);
    let map = TopMap::from_triangles(tris)?;
    let smallest = *diameters.last()?;
    let mut found = (0.0, f64::INFINITY);
    for d in diameters {
        found = (d, left_by_ball(&map, 0.5 * d));
        if found.1 <= MAX_LEFT_MM {
            break;
        }
    }
    let (diameter, left) = found;
    let finest = (smallest < diameter).then(|| (smallest, left_by_ball(&map, 0.5 * smallest)));
    Some(BallChoice { diameter, left, finest: finest.filter(|f| left - f.1 >= WORTH_MM) })
}

fn left_by_ball(map: &TopMap, r: f64) -> f64 {
    let (x0, y0, x1, y1, _) = map.extent();
    let grid = Grid::new((x0, y0, x1, y1), (r / PLACES_PER_RADIUS).max(1e-3));
    let mut left: Vec<f64> = grid.left_by_ball(map, r).into_iter().flatten().filter(|v| v.is_finite()).collect();
    if left.is_empty() {
        return 0.0;
    }
    left.sort_by(f64::total_cmp);
    left[((left.len() - 1) as f64 * SHARE) as usize]
}

/// Places over a map, `step` [mm] apart.
struct Grid {
    x0: f64,
    y0: f64,
    step: f64,
    nx: usize,
    ny: usize,
}

impl Grid {
    fn new((x0, y0, x1, y1): (f64, f64, f64, f64), step: f64) -> Self {
        Self { x0, y0, step, nx: ((x1 - x0) / step).ceil() as usize, ny: ((y1 - y0) / step).ceil() as usize }
    }

    fn at(&self, i: usize, j: usize) -> (f64, f64) {
        (self.x0 + (i as f64 + 0.5) * self.step, self.y0 + (j as f64 + 0.5) * self.step)
    }

    /// What a ball of radius `r` leaves over the part at each place [mm],
    /// along the tool; `None` beside the part.
    fn left_by_ball(&self, map: &TopMap, r: f64) -> Vec<Option<f64>> {
    let (nx, ny, step) = (self.nx, self.ny, self.step);
    let at = |i: usize, j: usize| self.at(i, j);
    let below = -1.0 - r - map.top().map_or(0.0, f64::abs) * 2.0 - 1e4;
    // Rows in parallel.
    let rows = |f: &(dyn Fn(usize) -> Vec<Option<f64>> + Sync)| -> Vec<Option<f64>> {
        let threads = std::thread::available_parallelism().map_or(4, |n| n.get()).max(1);
        let mut out: Vec<Vec<Option<f64>>> = vec![Vec::new(); ny];
        std::thread::scope(|s| {
            let size = ny.div_ceil(threads).max(1);
            for (c, chunk) in out.chunks_mut(size).enumerate() {
                s.spawn(move || {
                    for (k, row) in chunk.iter_mut().enumerate() {
                        *row = f(c * size + k);
                    }
                });
            }
        });
        out.into_iter().flatten().collect()
    };
    // The tip dropped on the part, then the lowest the ball gets over each
    // place from any tip around it.
    let tips = rows(&|j| (0..nx).map(|i| map.penetration(at(i, j).0, at(i, j).1, below, r, r, 0.0).map(|t| below + t)).collect());
    let n = (r / step).floor() as isize;
    let disc: Vec<(isize, isize, f64)> = (-n..=n)
        .flat_map(|dj| (-n..=n).map(move |di| (di, dj)))
        .filter_map(|(di, dj)| {
            let d = (di as f64).plane_len(dj as f64) * step;
            (d <= r).then(|| (di, dj, profile_height(d, r, r)))
        })
        .collect();
    rows(&|j| {
        (0..nx)
            .map(|i| {
                let part = map.height(at(i, j).0, at(i, j).1)?;
                let cut = disc
                    .iter()
                    .filter_map(|(di, dj, h)| {
                        let (a, b) = (i as isize + di, j as isize + dj);
                        let inside = a >= 0 && b >= 0 && a < nx as isize && b < ny as isize;
                        inside.then(|| tips[b as usize * nx + a as usize]).flatten().map(|t| t + h)
                    })
                    .fold(f64::INFINITY, f64::min);
                Some((cut - part).max(0.0))
            })
            .collect()
    })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Grooves across X (`depth` deep, one every `pitch` mm) on 40 × 20 mm.
    fn grooves(pitch: f64, depth: f64) -> Vec<[DVec3; 3]> {
        let h = |x: f64| 5.0 + 0.5 * depth * (x * std::f64::consts::TAU / pitch).cos();
        (0..400)
            .flat_map(|i| {
                let (a, b) = (i as f64 * 0.1, (i + 1) as f64 * 0.1);
                let p = |x: f64, y: f64| DVec3::new(x, y, h(x));
                [[p(a, 0.0), p(b, 0.0), p(b, 20.0)], [p(a, 0.0), p(b, 20.0), p(a, 20.0)]]
            })
            .collect()
    }

    /// A groove 4 mm wide with a round bottom in a level surface: the ball Ø8
    /// leaves it, Ø3 takes it as well as Ø2 does. A level surface or a hollow
    /// the large ball fits into needs none.
    #[test]
    fn a_narrow_groove_wants_a_smaller_ball() {
        let surface = |h: &dyn Fn(f64) -> f64| -> Vec<[DVec3; 3]> {
            (0..400)
                .flat_map(|i| {
                    let (a, b) = (i as f64 * 0.1, (i + 1) as f64 * 0.1);
                    let p = |x: f64, y: f64| DVec3::new(x, y, h(x));
                    [[p(a, 0.0), p(b, 0.0), p(b, 20.0)], [p(a, 0.0), p(b, 20.0), p(a, 20.0)]]
                })
                .collect()
        };
        let of = |h: &dyn Fn(f64) -> f64| {
            let s = surface(h);
            rest_ball(&TopMap::from_triangles(&s).unwrap(), &s, 8.0, vec![2.0, 3.0, 6.0])
        };
        let groove = of(&|x| 5.0 - (4.0 - (x - 20.0) * (x - 20.0)).max(0.0).sqrt()).expect("a rest");
        assert_eq!(groove.diameter, 3.0, "{groove:?}");
        assert!(groove.area > 50.0 && groove.area < 180.0 && groove.height > 0.8 && groove.height < 2.1, "{groove:?}");
        assert_eq!(of(&|_| 5.0), None);
        assert_eq!(of(&|x| 5.0 + (x - 20.0) * (x - 20.0) / 60.0), None);
    }

    #[test]
    fn the_ball_follows_how_fine_the_relief_is() {
        let balls = || vec![2.0, 4.0, 8.0, 8.0, 3.0];
        // Wide waves: the large ball reaches everywhere, no rest worth a smaller one.
        let c = choose_ball(&grooves(40.0, 2.0), balls()).unwrap();
        assert_eq!((c.diameter, c.finest), (8.0, None), "{c:?}");
        assert!(c.left < 0.05, "{c:?}");
        // Narrow grooves: a smaller one, the smallest over its rest.
        let c = choose_ball(&grooves(5.0, 1.5), balls()).unwrap();
        assert!(c.diameter < 8.0 && c.diameter > 2.0 && c.left <= MAX_LEFT_MM, "{c:?}");
        assert!(c.finest.is_some_and(|(d, left)| d == 2.0 && left < c.left), "{c:?}");
        // Finer than every ball: the smallest.
        let c = choose_ball(&grooves(1.0, 2.0), balls()).unwrap();
        assert_eq!(c.diameter, 2.0, "{c:?}");
        assert!(c.left > MAX_LEFT_MM, "{c:?}");
    }
}

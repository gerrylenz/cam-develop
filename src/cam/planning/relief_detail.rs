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
    let step = (r / PLACES_PER_RADIUS).max(1e-3);
    let below = -1.0 - r - map.top().map_or(0.0, f64::abs) * 2.0 - 1e4;
    let (nx, ny) = (((x1 - x0) / step).ceil() as usize, ((y1 - y0) / step).ceil() as usize);
    let at = |i: usize, j: usize| (x0 + (i as f64 + 0.5) * step, y0 + (j as f64 + 0.5) * step);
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
    let left = rows(&|j| {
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
    });
    let mut left: Vec<f64> = left.into_iter().flatten().filter(|v| v.is_finite()).collect();
    if left.is_empty() {
        return 0.0;
    }
    left.sort_by(f64::total_cmp);
    left[((left.len() - 1) as f64 * SHARE) as usize]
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

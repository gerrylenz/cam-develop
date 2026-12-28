//! Open pocket sides (accepted 2026-12-05).
//!
//! A pocket side without a wall — at the part's edge, or towards a deeper
//! neighbouring pocket — is open: the tool may run over it. The pocket path
//! offsets its outline inward by the tool radius; without this it stopped one
//! radius before an open side and left a strip with round corners where the
//! part has sharp ones. Here every open side is moved outward by
//! Dc/2 + [`OPEN_SIDE_OVERRUN_MM`], at most as far as there is air behind it,
//! so the tool centre runs over the edge. Collision (14.28), engagement and
//! rest material checks judge the longer path as every other one.
//!
//! Entry from outside (accepted 2026-12-05): through an open side the tool
//! can start each layer beside the pocket — down through air, then
//! horizontally in — instead of a helix inside. Here the corridor in front of
//! each open side is probed against the part ([`OpenSideEntry::max_d`]); the
//! session picks the entry point from the material state just before the
//! path ([`OpenSideEntry::d`]), the generator uses it.

use crate::geometry::portable::PlaneLength;
use crate::geometry::tolerances::PART_AXIAL_TOL_MM;
use glam::DVec3;
use serde::{Deserialize, Serialize};

/// Overrun of the tool edge beyond an open side [mm].
pub const OPEN_SIDE_OVERRUN_MM: f64 = 1.0;
/// Distance of the probe points outside the outline [mm].
const PROBE_OUT_MM: f64 = 0.5;
/// Positions along a side where it is probed (share of its length).
const PROBE_ALONG: [f64; 5] = [0.03, 0.25, 0.5, 0.75, 0.97];
/// Step of the air reach probe behind an open side [mm].
const REACH_STEP_MM: f64 = 1.0;

/// Corridor in front of an open side for the entry from outside, at most
/// this far beyond the tool centre's least distance (radius + safety
/// distance) [mm].
pub const ENTRY_EXTRA_MAX_MM: f64 = 30.0;

/// Entry from outside through one open side of a pocket.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct OpenSideEntry {
    /// Middle of the open side on the pocket outline (world, floor height).
    pub mid: DVec3,
    /// Outward unit normal of the side (world, XY).
    pub out: DVec3,
    /// Half the length of the side [mm].
    pub half_len: f64,
    /// The tool centre may stand up to this far beyond the side [mm]: the
    /// corridor (tool width, up to the tool's far edge) is air in the part
    /// over the whole pocket height.
    pub max_d: f64,
    /// Chosen distance of the tool centre beyond the side [mm] (session,
    /// from the material state before the path); `None` = not usable.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub d: Option<f64>,
}

impl OpenSideEntry {
    /// Tool centre of the entry (world, floor height), when chosen.
    pub fn point(&self) -> Option<DVec3> {
        self.d.map(|d| self.mid + self.out * d)
    }
}

/// The open pocket sides for a path: outline over the open sides and the
/// entry corridors.
#[derive(Debug, Clone)]
#[cfg_attr(not(test), allow(dead_code))]
pub struct OpenSides {
    /// Outline with the open sides moved outward (closed ring).
    pub outline: Vec<DVec3>,
    /// Number of open sides.
    pub open: usize,
    /// Entry corridors (open sides wide and free enough).
    pub entries: Vec<OpenSideEntry>,
}

/// Probe heights of a pocket from `floor` to `top`. The lowest is where the
/// check against the finished part begins: a step on the floor lower than the
/// next one (0.5 mm) is a wall too, a path over it was made and refused.
fn probe_heights(floor: f64, top: f64) -> Vec<f64> {
    let depth = (top - floor).max(0.0);
    let mut out = if depth > 1.0 {
        vec![floor + 0.5, floor + 0.5 * depth, top - 0.5]
    } else {
        vec![floor + 0.5 * depth]
    };
    if out[0] > floor + PART_AXIAL_TOL_MM {
        out.insert(0, floor + PART_AXIAL_TOL_MM);
    }
    out
}

/// Entry corridors in front of the open sides (`ext[i] > 0`) of the CCW
/// `ring`: a side at least one tool Ø (+1 mm) long, the corridor of tool
/// width in front of its middle probed outward in 1 mm steps (5 lateral
/// positions × 4 heights) up to `max_centre_d` + `tool_r`. Material, `On`
/// or `Unknown` ends the corridor. Only corridors where the tool can stand
/// fully beyond the side (+1 mm) are kept.
pub fn entry_corridors(
    ring: &[DVec3],
    ext: &[f64],
    floor: f64,
    top: f64,
    tool_r: f64,
    max_centre_d: f64,
    is_air: &mut dyn FnMut(&[DVec3]) -> Vec<bool>,
) -> Vec<OpenSideEntry> {
    let n = ring.len();
    let heights = probe_heights(floor, top);
    let mut out = Vec::new();
    for i in 0..n.min(ext.len()) {
        if ext[i] <= 1e-9 {
            continue;
        }
        let (a, b) = (ring[i], ring[(i + 1) % n]);
        let Some((nx, ny)) = outward(a, b) else {
            continue;
        };
        let len = (b - a).truncate().length();
        if len < 2.0 * tool_r + 1.0 {
            continue;
        }
        let (tx, ty) = ((b.x - a.x) / len, (b.y - a.y) / len);
        let mid = DVec3::new(0.5 * (a.x + b.x), 0.5 * (a.y + b.y), floor);
        let lat_max = tool_r.min(0.5 * len - 0.25);
        let lats: Vec<f64> = (0..5).map(|k| -lat_max + 0.5 * lat_max * k as f64).collect();
        let need = max_centre_d + tool_r;
        // Step by step outward, no further than the first material.
        let mut reach = 0.0;
        let mut q = PROBE_OUT_MM;
        while q <= need + 1e-9 {
            let pts: Vec<DVec3> = lats
                .iter()
                .flat_map(|&l| heights.iter().map(move |&z| DVec3::new(mid.x + nx * q + tx * l, mid.y + ny * q + ty * l, z)))
                .collect();
            if !is_air(&pts).iter().all(|x| *x) {
                break;
            }
            reach = q;
            q += REACH_STEP_MM;
        }
        let max_d = (reach - tool_r).min(max_centre_d);
        if max_d >= tool_r + 1.0 {
            out.push(OpenSideEntry {
                mid,
                out: DVec3::new(nx, ny, 0.0),
                half_len: 0.5 * len,
                max_d,
                d: None,
            });
        }
    }
    out
}

/// Ring without the closing duplicate, counter-clockwise, as (x, y), with the
/// z of each point.
fn ccw_ring(poly: &[DVec3]) -> Option<Vec<DVec3>> {
    let mut p: Vec<DVec3> = poly.to_vec();
    if p.len() >= 2 && (p[0] - p[p.len() - 1]).truncate().length() < 1e-9 {
        p.pop();
    }
    if p.len() < 3 {
        return None;
    }
    let n = p.len();
    let area: f64 = (0..n).map(|i| p[i].x * p[(i + 1) % n].y - p[(i + 1) % n].x * p[i].y).sum::<f64>() * 0.5;
    if area.abs() < 1e-6 {
        return None;
    }
    if area < 0.0 {
        p.reverse();
    }
    Some(p)
}

/// Outward unit normal of the CCW side a → b (in XY).
fn outward(a: DVec3, b: DVec3) -> Option<(f64, f64)> {
    let (dx, dy) = (b.x - a.x, b.y - a.y);
    let l = dx.plane_len(dy);
    (l > 1e-9).then(|| (dy / l, -dx / l))
}

/// Probe points `d` outside the side a → b (outward `(nx, ny)`).
fn side_probes(heights: &[f64], a: DVec3, b: DVec3, (nx, ny): (f64, f64), d: f64) -> Vec<DVec3> {
    let mut pts = Vec::new();
    for t in PROBE_ALONG {
        let x = a.x + (b.x - a.x) * t + nx * d;
        let y = a.y + (b.y - a.y) * t + ny * d;
        for &z in heights {
            pts.push(DVec3::new(x, y, z));
        }
    }
    pts
}

/// How far each side of the ring (CCW, side i = point i → i+1) may be moved
/// outward: 0 for a side with material behind it (wall), else the air reach
/// behind it up to `want` [mm]. `is_air(points)` classifies probe points
/// (true = no part material). Heights: at the floor, just above it, half way
/// and just below the top of the pocket (`floor`, `top` along +Z).
pub fn open_side_reach(
    ring: &[DVec3],
    floor: f64,
    top: f64,
    want: f64,
    is_air: &mut dyn FnMut(&[DVec3]) -> Vec<bool>,
) -> Vec<f64> {
    let n = ring.len();
    let heights = probe_heights(floor, top);
    let probes = |a: DVec3, b: DVec3, nrm: (f64, f64), d: f64| side_probes(&heights, a, b, nrm, d);
    let mut out = vec![0.0; n];
    for i in 0..n {
        let (a, b) = (ring[i], ring[(i + 1) % n]);
        let Some(nrm) = outward(a, b) else {
            continue;
        };
        if !is_air(&probes(a, b, nrm, PROBE_OUT_MM)).iter().all(|x| *x) {
            continue;
        }
        // Air reach: probe outward in steps until material or `want`.
        let mut reach = PROBE_OUT_MM;
        let mut d = REACH_STEP_MM;
        loop {
            let dd = d.min(want);
            if !is_air(&probes(a, b, nrm, dd)).iter().all(|x| *x) {
                break;
            }
            reach = dd;
            if dd >= want - 1e-9 {
                break;
            }
            d += REACH_STEP_MM;
        }
        out[i] = reach.min(want);
    }
    out
}

/// The ring with side i moved outward by `ext[i]` (neighbouring sides
/// lengthened to meet it). Returns `None` when no side moves.
pub fn extend_sides(ring: &[DVec3], ext: &[f64]) -> Option<Vec<DVec3>> {
    let n = ring.len();
    if n < 3 || ext.len() != n || ext.iter().all(|e| *e <= 1e-9) {
        return None;
    }
    let mut out = Vec::with_capacity(n + 2);
    for i in 0..n {
        // Vertex i joins side i-1 (prev → i) and side i (i → next).
        let (prev, v, next) = (ring[(i + n - 1) % n], ring[i], ring[(i + 1) % n]);
        let (Some(n1), Some(n2)) = (outward(prev, v), outward(v, next)) else {
            out.push(v);
            continue;
        };
        let (d1, d2) = (ext[(i + n - 1) % n], ext[i]);
        // (x − v)·n1 = d1, (x − v)·n2 = d2.
        let det = n1.0 * n2.1 - n1.1 * n2.0;
        if det.abs() < 1e-6 {
            // Collinear sides: one step if their moves differ.
            out.push(DVec3::new(v.x + n1.0 * d1, v.y + n1.1 * d1, v.z));
            if (d1 - d2).abs() > 1e-9 {
                out.push(DVec3::new(v.x + n2.0 * d2, v.y + n2.1 * d2, v.z));
            }
            continue;
        }
        let ox = (d1 * n2.1 - d2 * n1.1) / det;
        let oy = (n1.0 * d2 - n2.0 * d1) / det;
        out.push(DVec3::new(v.x + ox, v.y + oy, v.z));
    }
    out.push(out[0]);
    Some(out)
}

/// Outline of a vertical pocket (`approach` ≈ +Z) for its path: open sides
/// moved outward by `tool_r` + overrun, at most to the air behind them; with
/// `entry_max_d` also the entry corridors (tool centre at most that far
/// beyond a side). `None`: nothing open (or not applicable) — the outline
/// stays.
pub fn pocket_open_sides(
    outline: &[DVec3],
    depth: f64,
    approach: DVec3,
    tool_r: f64,
    entry_max_d: Option<f64>,
    is_air: &mut dyn FnMut(&[DVec3]) -> Vec<bool>,
) -> Option<OpenSides> {
    if approach.normalize_or_zero().z < 0.999 || depth <= 0.0 || tool_r <= 0.0 {
        return None;
    }
    let ring = ccw_ring(outline)?;
    let floor = ring.iter().map(|p| p.z).sum::<f64>() / ring.len() as f64;
    let ext = open_side_reach(&ring, floor, floor + depth, tool_r + OPEN_SIDE_OVERRUN_MM, is_air);
    let open = ext.iter().filter(|e| **e > 1e-9).count();
    let outline = extend_sides(&ring, &ext)?;
    let entries = match entry_max_d {
        Some(m) => entry_corridors(&ring, &ext, floor, floor + depth, tool_r, m, is_air),
        None => Vec::new(),
    };
    Some(OpenSides { outline, open, entries })
}

/// [`pocket_open_sides`] without entry corridors: (outline, open sides).
#[cfg(test)]
pub fn pocket_outline_over_open_sides(
    outline: &[DVec3],
    depth: f64,
    approach: DVec3,
    tool_r: f64,
    is_air: &mut dyn FnMut(&[DVec3]) -> Vec<bool>,
) -> Option<(Vec<DVec3>, usize)> {
    pocket_open_sides(outline, depth, approach, tool_r, None, is_air).map(|o| (o.outline, o.open))
}

/// Auto-Plan (accepted 2026-12-05): is the entry from outside certain for
/// a vertical pocket and a tool of Ø `dc` already at planning time? Some
/// open side's corridor (part air, see [`entry_corridors`]) reaches beside
/// the stock box far enough for radius + `clearance` — the stock beside it
/// can only be less. Spannmittel are not known here (the path falls back to
/// the helix then).
pub fn outside_entry_beside_stock(
    pocket: &crate::cam::feature::CamFeature,
    dc: f64,
    clearance: f64,
    stock: &crate::geometry::bounding_box::Aabb,
    is_air: &mut dyn FnMut(&[DVec3]) -> Vec<bool>,
) -> bool {
    let r = 0.5 * dc;
    let max_d = r + clearance + ENTRY_EXTRA_MAX_MM;
    let depth = pocket.dimensions.depth;
    if pocket.orientation.normalize_or_zero().z < 0.999 || depth <= 0.0 || r <= 0.0 {
        return false;
    }
    let Some(ring) = ccw_ring(&pocket.boundary_polyline) else {
        return false;
    };
    let n = ring.len();
    let floor = ring.iter().map(|p| p.z).sum::<f64>() / n as f64;
    let heights = probe_heights(floor, floor + depth);
    (0..n).any(|i| {
        let (a, b) = (ring[i], ring[(i + 1) % n]);
        let Some((nx, ny)) = outward(a, b) else {
            return false;
        };
        // Distance from the side's middle outward to the stock box edge.
        let exit = |p: f64, u: f64, lo: f64, hi: f64| {
            if u > 1e-9 {
                (hi - p) / u
            } else if u < -1e-9 {
                (lo - p) / u
            } else {
                f64::INFINITY
            }
        };
        let t = exit(0.5 * (a.x + b.x), nx, stock.min.x, stock.max.x)
            .min(exit(0.5 * (a.y + b.y), ny, stock.min.y, stock.max.y))
            .max(0.0);
        // Most sides lie too far inside the stock for any corridor: no
        // question to the kernel then (on a 780 mm part these questions took
        // three quarters of the auto plan).
        let beside = |reach: f64| t.is_finite() && t + r + clearance <= reach + 1e-9;
        if !beside(max_d) || !is_air(&side_probes(&heights, a, b, (nx, ny), PROBE_OUT_MM)).iter().all(|x| *x) {
            return false;
        }
        let mut ext = vec![0.0; n];
        ext[i] = PROBE_OUT_MM;
        entry_corridors(&ring, &ext, floor, floor + depth, r, max_d, is_air).iter().any(|e| beside(e.max_d))
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rect(x0: f64, y0: f64, x1: f64, y1: f64, z: f64) -> Vec<DVec3> {
        vec![
            DVec3::new(x0, y0, z),
            DVec3::new(x1, y0, z),
            DVec3::new(x1, y1, z),
            DVec3::new(x0, y1, z),
            DVec3::new(x0, y0, z),
        ]
    }

    /// Open on −Y (part edge at y = 0): only that side moves, by r + 1;
    /// the other sides are walls (material outside the rectangle, y ≥ 0).
    #[test]
    fn open_side_moves_out_by_radius_plus_overrun() {
        let outline = rect(170.0, 0.0, 205.0, 20.0, 19.0);
        let mut air = |pts: &[DVec3]| -> Vec<bool> {
            pts.iter()
                .map(|p| p.y < 0.0 || (p.x > 170.0 && p.x < 205.0 && p.y < 20.0))
                .collect()
        };
        let (r, open) = pocket_outline_over_open_sides(&outline, 8.0, DVec3::Z, 6.0, &mut air).unwrap();
        assert_eq!(open, 1);
        let ymin = r.iter().map(|p| p.y).fold(f64::INFINITY, f64::min);
        let ymax = r.iter().map(|p| p.y).fold(f64::NEG_INFINITY, f64::max);
        let xmin = r.iter().map(|p| p.x).fold(f64::INFINITY, f64::min);
        assert!((ymin + 7.0).abs() < 1e-9, "{r:?}");
        assert!((ymax - 20.0).abs() < 1e-9 && (xmin - 170.0).abs() < 1e-9, "{r:?}");
        assert!(r.iter().all(|p| (p.z - 19.0).abs() < 1e-9));
    }

    /// Corridor in front of the open −Y side: all air → up to the cap (probe
    /// grid: 29.5 of 30 mm); a post 15 mm in front → the tool must stay clear
    /// of it; a side shorter than the tool → no corridor.
    #[test]
    fn entry_corridor_in_front_of_an_open_side() {
        let outline = rect(170.0, 0.0, 205.0, 20.0, 19.0);
        let pocket = |p: &DVec3| p.x > 170.0 && p.x < 205.0 && p.y > 0.0 && p.y < 20.0;
        let mut air = |pts: &[DVec3]| -> Vec<bool> { pts.iter().map(|p| p.y < 0.0 || pocket(p)).collect() };
        let o = pocket_open_sides(&outline, 8.0, DVec3::Z, 6.0, Some(30.0), &mut air).unwrap();
        assert_eq!(o.entries.len(), 1);
        let e = &o.entries[0];
        assert!((e.max_d - 29.5).abs() < 1e-9, "{e:?}");
        assert!((e.mid - DVec3::new(187.5, 0.0, 19.0)).length() < 1e-9 && (e.out + DVec3::Y).length() < 1e-9, "{e:?}");
        assert!((e.half_len - 17.5).abs() < 1e-9 && e.point().is_none());
        // Material from y < −15 on: tool edge must stay in front of it.
        let mut post = |pts: &[DVec3]| -> Vec<bool> {
            pts.iter().map(|p| (p.y < 0.0 && p.y > -15.0) || pocket(p)).collect()
        };
        let o = pocket_open_sides(&outline, 8.0, DVec3::Z, 6.0, Some(30.0), &mut post).unwrap();
        assert_eq!(o.entries.len(), 1);
        assert!((o.entries[0].max_d - 8.5).abs() < 1e-9, "{:?}", o.entries[0]);
        // A 10 mm wide open side is narrower than Ø12 + 1: no corridor.
        let narrow = rect(0.0, 0.0, 10.0, 20.0, 0.0);
        let mut air2 = |pts: &[DVec3]| -> Vec<bool> {
            pts.iter().map(|p| p.y < 0.0 || (p.x > 0.0 && p.x < 10.0 && p.y > 0.0 && p.y < 20.0)).collect()
        };
        let o = pocket_open_sides(&narrow, 5.0, DVec3::Z, 6.0, Some(30.0), &mut air2).unwrap();
        assert_eq!(o.open, 1);
        assert!(o.entries.is_empty());
    }

    /// Air behind the open side only 3 mm deep (material at y < −3): the
    /// side moves only that far; a closed pocket does not change.
    #[test]
    fn open_side_stops_at_material_and_closed_pocket_stays() {
        let outline = rect(0.0, 0.0, 30.0, 20.0, 0.0);
        let mut shallow = |pts: &[DVec3]| -> Vec<bool> {
            pts.iter().map(|p| (p.y < 0.0 && p.y > -3.0) || (p.x > 0.0 && p.x < 30.0 && p.y > 0.0 && p.y < 20.0)).collect()
        };
        let (r, _) = pocket_outline_over_open_sides(&outline, 5.0, DVec3::Z, 5.0, &mut shallow).unwrap();
        let ymin = r.iter().map(|p| p.y).fold(f64::INFINITY, f64::min);
        assert!((ymin + 2.0).abs() < 1e-9, "{ymin}");
        let mut closed = |pts: &[DVec3]| -> Vec<bool> {
            pts.iter().map(|p| p.x > 0.0 && p.x < 30.0 && p.y > 0.0 && p.y < 20.0).collect()
        };
        assert!(pocket_outline_over_open_sides(&outline, 5.0, DVec3::Z, 5.0, &mut closed).is_none());
        // Tilted pocket: not handled.
        assert!(pocket_outline_over_open_sides(&outline, 5.0, DVec3::X, 5.0, &mut shallow).is_none());
    }
}

//! 4-axis wrapping: the mantle of a cylinder about the rotary axis unrolled
//! into a plane and rolled up again.
//!
//! Unrolled coordinates of a point p (part frame): `u` along the axis, `v`
//! the arc length at the reference radius `r_ref` (v = r_ref · φ, φ the
//! angle about the axis from `e1` towards `e2`), and the distance `rho` from
//! the axis. A 2D path planned in (u, v) is rolled up at a radius; the tool
//! stands radial (its axis through the rotary axis), so each point's rotary
//! angle turns its radial direction up to the spindle.
//!
//! Angles: θ follows the right-hand rule about the axis direction `dir`
//! (the machine's `axis_machine`, as the 3+1 rotary positions); after the
//! turn by θ the radial direction of the point stands on machine +Z.

use crate::geometry::portable::PlaneLength;
use crate::geometry::polygon;
use glam::{DQuat, DVec3};

/// The rotary axis in the part frame (as the part is mounted at θ = 0).
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct WrapAxis {
    /// A point on the axis.
    pub point: DVec3,
    /// Unit direction (the machine's `axis_machine`).
    pub dir: DVec3,
    /// Unit, square to `dir`: φ = 0.
    pub e1: DVec3,
    /// `dir × e1`: φ = 90°.
    pub e2: DVec3,
    /// Spindle direction (machine +Z, part frame at θ = 0), square to `dir`.
    pub up: DVec3,
}

impl WrapAxis {
    /// Axis through `point` along `dir`; φ = 0 points to the spindle `up`
    /// (machine +Z) at θ = 0. `None` when `up` is not square to the axis.
    pub fn new(point: DVec3, dir: DVec3, up: DVec3) -> Option<Self> {
        let d = dir.normalize_or_zero();
        let u = up.normalize_or_zero();
        if d.length_squared() < 0.5 || u.length_squared() < 0.5 || d.dot(u).abs() > 1e-6 {
            return None;
        }
        let e1 = u;
        let e2 = d.cross(e1);
        Some(Self { point, dir: d, e1, e2, up: u })
    }

    /// (u, φ [rad, −π…π], ρ) of a part point.
    pub fn cylindrical(&self, p: DVec3) -> (f64, f64, f64) {
        let d = p - self.point;
        let u = d.dot(self.dir);
        let r = d - self.dir * u;
        (u, r.dot(self.e2).atan2(r.dot(self.e1)), r.length())
    }

    /// Part point at (u, φ, ρ).
    pub fn point_at(&self, u: f64, phi: f64, rho: f64) -> DVec3 {
        self.point + self.dir * u + self.radial(phi) * rho
    }

    /// Unit radial direction at φ.
    pub fn radial(&self, phi: f64) -> DVec3 {
        self.e1 * phi.cos() + self.e2 * phi.sin()
    }

    /// Rotary angle [deg] that turns the radial direction at φ up to the
    /// spindle: R(dir, θ) · radial(φ) = up, i.e. θ = −φ.
    pub fn angle_for(&self, phi: f64) -> f64 {
        -phi.to_degrees()
    }

    /// Tool axis in the part frame (pointing out of the material) at the
    /// rotary angle θ [deg]: the spindle turned back, R(dir, −θ) · up.
    pub fn tool_axis_at(&self, theta_deg: f64) -> DVec3 {
        DQuat::from_axis_angle(self.dir, -theta_deg.to_radians()) * self.up
    }
}

/// Points of the segment from `a` to `b` in unrolled (u, v) so that the
/// rolled-up chord at radius `rho` stays within `tol` of the true helix:
/// φ steps of at most 2·acos(1 − tol/ρ). Includes `b`, not `a`.
pub fn densify_unrolled(a: (f64, f64), b: (f64, f64), r_ref: f64, rho: f64, tol: f64) -> Vec<(f64, f64)> {
    let dphi = ((b.1 - a.1) / r_ref.max(1e-9)).abs();
    let max_step = if rho > tol { 2.0 * (1.0 - tol / rho).clamp(-1.0, 1.0).acos() } else { std::f64::consts::PI };
    let n = (dphi / max_step.max(1e-6)).ceil().max(1.0) as usize;
    (1..=n)
        .map(|k| {
            let t = k as f64 / n as f64;
            (a.0 + (b.0 - a.0) * t, a.1 + (b.1 - a.1) * t)
        })
        .collect()
}

/// What a wrapped job needs beyond the 3-axis job: the feature unrolled,
/// the machine's rotary axis in the part frame and how far the stock
/// reaches from it (rapids run outside).
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct WrapJob {
    pub geom: crate::cam::feature::WrapGeom,
    pub axis: WrapAxis,
    /// Largest distance of the stock from the axis [mm] (0: unknown).
    pub stock_radius: f64,
    /// Travel of the rotary axis [deg], axis convention (θ, before
    /// `reversed`); `None`: endless.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub limits_deg: Option<(f64, f64)>,
    /// Where the stock really is about the axis (a block's faces lie
    /// closer than its corners): layers start at the material over the
    /// feature, chains run only where material stands over the layer.
    /// `None`: the stock round about the axis or unknown.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub material: Option<MaterialMap>,
    /// Mantel abtragen: the stock's stretch along the axis [mm] (the tool
    /// runs over a free end as far as stock stands there).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stock_span: Option<(f64, f64)>,
    /// An earlier Mantel abtragen cut the stock over the feature down to
    /// this radius [mm]: the layers start there.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cleared: Option<ClearedMantle>,
    /// Profil drehfräsen: the material the profile operations before left.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub turned: Option<crate::cam::turning::TurnedStock>,
    /// Rundum 3D: chuck and jaws beside the cut, kept off the holder (set
    /// by the engine for that strategy only).
    #[serde(skip)]
    pub room: Option<crate::cam::holder_room::Obstacles>,
    /// Radius of the bore when the stock is a tube about the axis [mm]
    /// (0: solid or unknown).
    #[serde(default)]
    pub bore: f64,
}

/// The mantle an earlier operation cut over a feature.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct ClearedMantle {
    pub radius: f64,
    pub op: crate::scene::object_id::OperationId,
}

impl WrapJob {
    /// Rapids run outside this radius [mm]: the whole stock, the mantle.
    pub fn clear_radius(&self) -> f64 {
        self.stock_radius.max(self.geom.outer_radius)
    }

    /// Sideways rapids of `kind` may run outside this radius [mm]: V-Carving
    /// abgewickelt hops over a mantle cut all round before (its first and
    /// last moves still outside the stock), all else [`Self::clear_radius`].
    pub fn rapid_radius(&self, kind: crate::cam::operations::OperationKind, tool_radius: f64) -> f64 {
        if matches!(kind, crate::cam::operations::OperationKind::WrappedVCarving | crate::cam::operations::OperationKind::WrappedEngraving) && self.cleared.is_some() {
            self.layer_top(tool_radius)
        } else {
            self.clear_radius()
        }
    }

    /// The first layer starts at this radius [mm]: the highest material
    /// within the tool's reach of the feature (all round for a full-round
    /// feature), at least the mantle, at most [`Self::clear_radius`].
    pub fn layer_top(&self, tool_radius: f64) -> f64 {
        let (outer, top) = (self.geom.outer_radius, self.clear_radius());
        if let Some(c) = self.cleared {
            return c.radius.clamp(outer, top);
        }
        let Some(m) = self.material.as_ref() else { return top };
        let Ok(rings) = rings_on_axis(&self.geom, &self.axis) else { return top };
        let pts = || rings.iter().flatten();
        let (u0, u1) = pts().fold((f64::INFINITY, f64::NEG_INFINITY), |a, p| (a.0.min(p.0), a.1.max(p.0)));
        let (p0, p1) = pts().fold((f64::INFINITY, f64::NEG_INFINITY), |a, p| (a.0.min(p.1), a.1.max(p.1)));
        if !(u0.is_finite() && p0.is_finite()) {
            return top;
        }
        let reach = tool_radius + MATERIAL_MARGIN;
        let dphi = reach / self.geom.floor_radius.max(1.0);
        let (pa, pb) = if self.geom.full_round { (0.0, std::f64::consts::TAU) } else { (p0 - dphi, p1 + dphi) };
        m.max_in(u0 - reach, u1 + reach, pa, pb).clamp(outer, top)
    }
}

/// Extra reach [mm] about the tool when looking for material (the map's
/// cells are 1 mm × 1°).
const MATERIAL_MARGIN: f64 = 0.5;

/// The stock's reach from the rotary axis over a band along it: on a grid
/// of u (axis position) × φ (angle), the radius at which a ray from the
/// axis straight out leaves the stock (0: no stock there).
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct MaterialMap {
    /// u of the first row [mm].
    pub u0: f64,
    /// Row spacing [mm].
    pub du: f64,
    pub nu: usize,
    /// Cells around (φ = j · 2π / nphi).
    pub nphi: usize,
    /// Radius per cell, row by row [mm].
    pub r: Vec<f32>,
}

impl MaterialMap {
    /// Map over the feature's axial extent ± `margin` [mm]; `exit(origin,
    /// dir)` the distance at which a ray leaves the stock (`None`: misses).
    pub fn for_feature(
        geom: &crate::cam::feature::WrapGeom,
        w: &WrapAxis,
        margin: f64,
        exit: impl Fn(DVec3, DVec3) -> Option<f64>,
    ) -> Option<Self> {
        let rings = rings_on_axis(geom, w).ok()?;
        let (lo, hi) = rings.iter().flatten().fold((f64::INFINITY, f64::NEG_INFINITY), |a, p| (a.0.min(p.0), a.1.max(p.0)));
        if !(lo.is_finite() && hi >= lo) {
            return None;
        }
        let (du, nphi) = (1.0, 360usize);
        let u0 = lo - margin;
        let nu = ((hi + margin - u0) / du).ceil() as usize + 1;
        let mut r = Vec::with_capacity(nu * nphi);
        for i in 0..nu {
            let u = u0 + i as f64 * du;
            for j in 0..nphi {
                let phi = j as f64 * std::f64::consts::TAU / nphi as f64;
                r.push(exit(w.point_at(u, phi, 0.0), w.radial(phi)).unwrap_or(0.0).max(0.0) as f32);
            }
        }
        Some(Self { u0, du, nu, nphi, r })
    }

    /// Highest stock radius over u ∈ [ua, ub], φ ∈ [pa, pb] [rad, any
    /// turn] (cells touching the range count; u beyond the map: its edge).
    pub fn max_in(&self, ua: f64, ub: f64, pa: f64, pb: f64) -> f64 {
        if self.nu == 0 || self.nphi == 0 {
            return 0.0;
        }
        let last = self.nu as i64 - 1;
        let i0 = (((ua - self.u0) / self.du).floor() as i64).clamp(0, last) as usize;
        let i1 = (((ub - self.u0) / self.du).ceil() as i64).clamp(0, last) as usize;
        let step = std::f64::consts::TAU / self.nphi as f64;
        let (j0, j1) = ((pa / step).floor() as i64, (pb / step).ceil() as i64);
        let n = self.nphi as i64;
        let js: Vec<usize> = if j1 - j0 + 1 >= n { (0..self.nphi).collect() } else { (j0..=j1).map(|j| j.rem_euclid(n) as usize).collect() };
        let mut best = 0.0f32;
        for i in i0..=i1 {
            let row = &self.r[i * self.nphi..(i + 1) * self.nphi];
            for &j in &js {
                best = best.max(row[j]);
            }
        }
        best as f64
    }
}

/// The parts of a layer's chains (in (u, v = ρ·φ)) under which material
/// stands above `rho`, each run longer by `pad` [mm] at both ends; a
/// closed ring is opened at a gap. Chains with material all along stay
/// as they are.
fn chains_over_material(chains: Vec<Vec<P>>, m: &MaterialMap, rho: f64, reach: f64, pad: f64) -> Vec<Vec<P>> {
    let mut out = Vec::new();
    for c in chains {
        // Points at most 1 mm apart (a straight run in (u, v) is the same
        // helix however finely it is split).
        let mut pts: Vec<P> = vec![c[0]];
        for s in c.windows(2) {
            let l = (s[1].0 - s[0].0).plane_len(s[1].1 - s[0].1);
            let k = l.ceil().max(1.0) as usize;
            for t in 1..=k {
                let t = t as f64 / k as f64;
                pts.push((s[0].0 + t * (s[1].0 - s[0].0), s[0].1 + t * (s[1].1 - s[0].1)));
            }
        }
        let has = |p: &P| m.max_in(p.0 - reach, p.0 + reach, (p.1 - reach) / rho, (p.1 + reach) / rho) > rho;
        let mut keep: Vec<bool> = pts.iter().map(has).collect();
        if keep.iter().all(|k| *k) {
            out.push(c);
            continue;
        }
        if !keep.iter().any(|k| *k) {
            continue;
        }
        let first = pts[0];
        let last = *pts.last().unwrap();
        let closed = (first.0 - last.0).plane_len(first.1 - last.1) < 1e-6 && pts.len() > 2;
        if closed {
            pts.pop();
            keep.pop();
        }
        let n = pts.len();
        let dist = |a: usize, b: usize| (pts[a].0 - pts[b].0).plane_len(pts[a].1 - pts[b].1);
        // Widen each kept point by `pad` along the chain (around for a ring).
        let mut wide = keep.clone();
        for i in (0..n).filter(|&i| keep[i]) {
            for dir in [1i64, -1] {
                let (mut j, mut acc) = (i, 0.0);
                loop {
                    let nj = j as i64 + dir;
                    let nj = if closed { nj.rem_euclid(n as i64) as usize } else if nj < 0 || nj >= n as i64 { break } else { nj as usize };
                    if nj == i {
                        break;
                    }
                    acc += dist(j, nj);
                    if acc > pad {
                        break;
                    }
                    wide[nj] = true;
                    j = nj;
                }
            }
        }
        if wide.iter().all(|k| *k) {
            out.push(c);
            continue;
        }
        // A ring starts at a gap and closes on itself.
        let order: Vec<usize> = if closed {
            let g = wide.iter().position(|k| !*k).unwrap();
            (0..=n).map(|k| (g + k) % n).collect()
        } else {
            (0..n).collect()
        };
        let mut run: Vec<P> = Vec::new();
        for &i in &order {
            if wide[i] {
                run.push(pts[i]);
            } else if !run.is_empty() {
                if run.len() >= 2 {
                    out.push(std::mem::take(&mut run));
                }
                run.clear();
            }
        }
        if run.len() >= 2 {
            out.push(run);
        }
    }
    out
}

/// Cutting data of a wrapped path.
#[derive(Debug, Clone, Copy)]
pub struct WrapCut {
    pub tool_radius: f64,
    pub stepover: f64,
    pub stepdown: f64,
    /// Material over the feature reaches up to this radius [mm] (the
    /// mantle, or the stock over it, [`WrapJob::layer_top`]): the first
    /// layer starts there.
    pub top_radius: f64,
    /// The stock reaches up to this radius [mm] ([`WrapJob::clear_radius`];
    /// below `top_radius`: that).
    pub clear_radius: f64,
    /// Rapids run this far outside `clear_radius` [mm].
    pub safe: f64,
    pub feed: f64,
    pub plunge_feed: f64,
    /// Radial drop per mm of ramp (pendulum entry, never a radial plunge).
    pub ramp_slope: f64,
    /// Largest chord sag against the true helix [mm].
    pub chord_tol: f64,
    /// Travel of the rotary axis as φ range [rad] the tool centre may take
    /// (from the axis limits, see [`phi_window_of_limits`]); `None`: the
    /// axis turns endlessly.
    pub phi_window: Option<(f64, f64)>,
}

/// φ range [rad] of the tool centre within the rotary axis' travel
/// `limits_deg` (axis convention, as [`WrapAxis::angle_for`]: θ = −φ).
pub fn phi_window_of_limits(limits_deg: Option<(f64, f64)>) -> Option<(f64, f64)> {
    limits_deg.map(|(lo, hi)| (-hi.to_radians(), -lo.to_radians()))
}

/// Why no wrapped path could be made.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum WrapError {
    /// The feature's axis is not the rotary axis.
    OtherAxis,
    /// The tool does not fit into the outline anywhere.
    ToolTooWide,
    /// A chain needs more turn [deg] than the rotary axis travels.
    AxisTravel(f64),
    /// Rohrende fräsen: the cutter would come too near to the jaws.
    InJaws,
    InvalidGeometry,
}

type P = (f64, f64);

/// The rings (u, φ) of a feature with several outlines side by side, one set
/// for each (its holes with it), on a short way; else all as they are.
pub(crate) fn letters(rings: Vec<Vec<P>>, full_round: bool, r: f64, endless: bool) -> Vec<Vec<Vec<P>>> {
    use crate::cam::toolpath_gen::engraving::{characters, on_a_short_way};
    let flat: Vec<Vec<P>> = rings.iter().map(|g| g.iter().map(|p| (p.0, p.1 * r)).collect()).collect();
    let chars = if full_round {
        Vec::new()
    } else if flat.iter().any(|g| crate::cam::line_font::is_line(g)) {
        // Single lines have no areas: each for itself.
        flat.into_iter().map(|g| vec![g]).collect()
    } else {
        characters(&flat)
    };
    if chars.len() < 2 {
        return vec![rings];
    }
    on_a_short_way(chars, (0.0, 0.0), endless.then_some(r * std::f64::consts::TAU))
        .into_iter()
        .map(|c| c.into_iter().map(|g| g.into_iter().map(|p| (p.0, p.1 / r)).collect()).collect())
        .collect()
}

/// The feature's unrolled rings in the rotary axis' (u, φ): same line, the
/// axis direction possibly reversed (u and φ both change sign: half a turn
/// in the plane, the rings keep their orientation).
pub(crate) fn rings_on_axis(geom: &crate::cam::feature::WrapGeom, w: &WrapAxis) -> Result<Vec<Vec<P>>, WrapError> {
    let s = geom.axis_dir.dot(w.dir);
    let off = geom.axis_point - w.point;
    if (s.abs() - 1.0).abs() > 1e-6 || (off - w.dir * off.dot(w.dir)).length() > 1e-3 {
        return Err(WrapError::OtherAxis);
    }
    let s = s.signum();
    let u0 = off.dot(w.dir);
    let delta = geom.e1.dot(w.e2).atan2(geom.e1.dot(w.e1));
    Ok(geom
        .rings
        .iter()
        .map(|r| r.iter().map(|&(u, phi)| (u0 + s * u, delta + s * phi)).collect())
        .collect())
}

/// Outline at layer radius `rho` in (u, v = ρ·φ); a full-round feature is
/// repeated every 2π and cut to one turn plus `overlap` [mm] at both ends
/// (its seam no wall), the seam at `seam` [rad] (`None`: where its rings
/// start).
fn layer_outline(rings: &[Vec<P>], full_round: bool, rho: f64, overlap: f64, seam: Option<f64>) -> Vec<Vec<P>> {
    let scaled = |k: f64| -> Vec<Vec<P>> {
        rings.iter().map(|r| r.iter().map(|&(u, phi)| (u, rho * (phi + k * std::f64::consts::TAU))).collect()).collect()
    };
    if !full_round {
        return scaled(0.0);
    }
    let tau = std::f64::consts::TAU;
    let (u0, u1, p0, p1) = rings
        .iter()
        .flatten()
        .fold((f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY), |a, p| {
            (a.0.min(p.0), a.1.max(p.0), a.2.min(p.1), a.3.max(p.1))
        });
    if !(p0.is_finite() && p1.is_finite()) {
        return Vec::new();
    }
    let start = seam.unwrap_or(p0);
    // Every turn that touches the band: the rings may lie any number of
    // turns away from the seam (recognized from 360° on, the axis from −180°).
    let lap = overlap / rho;
    let first = ((start - lap - p1) / tau).floor() as i64;
    let last = ((start + tau + lap - p0) / tau).ceil() as i64;
    let all: Vec<Vec<P>> = (first..=last).flat_map(|k| scaled(k as f64)).collect();
    let merged = crate::cam::toolpath_gen::adaptive::offset(&all, 0.0, false);
    let v0 = rho * start;
    let v1 = v0 + rho * std::f64::consts::TAU;
    let band = vec![vec![
        (u0 - 1.0, v0 - overlap),
        (u1 + 1.0, v0 - overlap),
        (u1 + 1.0, v1 + overlap),
        (u0 - 1.0, v1 + overlap),
    ]];
    crate::cam::toolpath_gen::adaptive::intersect(&merged, &band)
}

/// How a tool fits the outline of a wrapped feature at its floor (the
/// narrowest layer).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum WrapFit {
    /// Nowhere: no path.
    No,
    /// Wide places only: narrow strokes stay uncut.
    Part,
    /// Everywhere but the inner corners.
    All,
}

/// Whether a tool of radius `r` gets into the outline of `job` and through
/// all its strokes. The outline's size says nothing about that: a letter
/// 9 mm wide has strokes of 2 mm (2026-12-24).
pub fn wrap_fit(job: &WrapJob, r: f64) -> WrapFit {
    use crate::cam::toolpath_gen::adaptive::{difference, offset};
    /// What stays is a stroke, no corner, when a circle of this share of
    /// the tool radius goes into it (a corner of 40° still counts as one) …
    const STROKE: f64 = 0.45;
    /// … or when it is more than this share of the outline.
    const LEFT: f64 = 0.15;
    /// A tool as wide as the groove fits it.
    const SLACK: f64 = 0.98;
    let Ok(rings) = rings_on_axis(&job.geom, &job.axis) else { return WrapFit::No };
    let outline = layer_outline(&rings, job.geom.full_round, job.geom.floor_radius, 0.5 * r, phi_window_of_limits(job.limits_deg).map(|w| w.0));
    if layer_chains(&outline, r, r).is_empty() {
        return WrapFit::No;
    }
    let area = |x: &[Vec<P>]| x.iter().map(|r| polygon::signed_area(r)).sum::<f64>().abs();
    // Rings merged and oriented as the difference gives them.
    let whole = offset(&outline, 0.0, true);
    let reached = offset(&offset(&whole, -SLACK * r, true), SLACK * r, true);
    let left = difference(&whole, &reached);
    let stroke = offset(&left, -STROKE * r, true).iter().any(|x| x.len() >= 3 && polygon::signed_area(x).abs() > 1e-6);
    if stroke || area(&left) > LEFT * area(&whole) { WrapFit::Part } else { WrapFit::All }
}

/// The widest place of the outline of `job` at its floor [mm]: no wider
/// tool has a path there.
pub fn widest_stroke(job: &WrapJob) -> f64 {
    use crate::cam::toolpath_gen::engraving::{axis_distances, characters};
    let Ok(rings) = rings_on_axis(&job.geom, &job.axis) else { return 0.0 };
    let outline = layer_outline(&rings, job.geom.full_round, job.geom.floor_radius, 0.0, None);
    2.0 * characters(&outline).iter().flat_map(|c| axis_distances(c)).fold(0.0, f64::max)
}

/// The width of the strokes of a wrapped feature [mm]: a quarter of its area
/// lies in narrower places (thin strokes, the ends). At the floor for radial
/// walls, at the mantle for sloping ones.
pub fn stroke_width(geom: &crate::cam::feature::WrapGeom) -> f64 {
    use std::hash::{Hash, Hasher};
    // Long lettering takes a while and is asked about often: the last ones kept.
    static KNOWN: std::sync::Mutex<Vec<(u64, f64)>> = std::sync::Mutex::new(Vec::new());
    let r = if geom.flanks { geom.outer_radius } else { geom.floor_radius };
    let mut h = std::collections::hash_map::DefaultHasher::new();
    r.to_bits().hash(&mut h);
    for ring in &geom.rings {
        ring.len().hash(&mut h);
        ring.iter().for_each(|p| (p.0.to_bits(), p.1.to_bits()).hash(&mut h));
    }
    let key = h.finish();
    let known = || KNOWN.lock().unwrap_or_else(|e| e.into_inner());
    if let Some(w) = known().iter().find(|k| k.0 == key) {
        return w.1;
    }
    let w = measure_strokes(geom, r);
    let mut k = known();
    if k.len() >= 256 {
        k.remove(0);
    }
    k.push((key, w));
    w
}

fn measure_strokes(geom: &crate::cam::feature::WrapGeom, r: f64) -> f64 {
    use crate::cam::toolpath_gen::engraving::{characters, edge_dist, mean_width, plain_centre_lines};
    let flat: Vec<Vec<P>> = geom.rings.iter().map(|g| g.iter().map(|p| (p.0, p.1 * r)).collect()).collect();
    // Along the line: half width, area it stands for.
    let mut d: Vec<(f64, f64)> = Vec::new();
    for c in characters(&flat) {
        for l in plain_centre_lines(&c, 0.0, 2.0 * mean_width(&c)) {
            for s in l.windows(2) {
                let h = edge_dist(&c, (0.5 * (s[0].0 + s[1].0), 0.5 * (s[0].1 + s[1].1)));
                d.push((h, h * (s[1].0 - s[0].0).plane_len(s[1].1 - s[0].1)));
            }
        }
    }
    d.sort_by(|a, b| a.0.total_cmp(&b.0));
    let quarter = 0.25 * d.iter().map(|x| x.1).sum::<f64>();
    let mut sum = 0.0;
    2.0 * d
        .iter()
        .find(|x| {
            sum += x.1;
            sum >= quarter
        })
        .map_or(0.0, |x| x.0)
}

/// How near the centre of a tool that does not fit, cutting `groove` wide,
/// comes to the outline [mm] (a little under half the stroke: its width
/// varies by the tessellation).
pub fn anyway_line(geom: &crate::cam::feature::WrapGeom, groove: f64) -> f64 {
    (0.45 * stroke_width(geom)).min(0.5 * groove)
}

/// A pointed tool is fed in along the V, at any steepness.
pub fn fed_along_the_v(kind: crate::cam::operations::OperationKind, tool: &crate::cam::tool::CuttingToolSpec) -> bool {
    use crate::cam::operations::OperationKind as K;
    kind == K::WrappedVCarving || (kind == K::WrappedEngraving && tool.engraving_cone().is_some_and(|c| c.1 > 1e-6))
}

/// Cut chains of one layer in (u, v): every character's centre line and,
/// when the tool is narrower, rings at r, r + ae, … inside the outline.
fn layer_chains(outline: &[Vec<P>], r: f64, ae: f64) -> Vec<Vec<P>> {
    use crate::cam::toolpath_gen::engraving::{centre_lines, characters};
    let mut chains: Vec<Vec<P>> = Vec::new();
    for ch in characters(outline) {
        let (lo, hi) = ch[0].iter().fold(((f64::INFINITY, f64::INFINITY), (f64::NEG_INFINITY, f64::NEG_INFINITY)), |a, p| {
            ((a.0.0.min(p.0), a.0.1.min(p.1)), (a.1.0.max(p.0), a.1.1.max(p.1)))
        });
        let width = (hi.0 - lo.0).min(hi.1 - lo.1).max(2.0 * r);
        chains.extend(centre_lines(&ch, r, width));
        let mut d = r;
        for _ in 0..500 {
            let off: Vec<Vec<P>> = crate::cam::toolpath_gen::adaptive::offset(&ch, -d, true)
                .into_iter()
                .filter(|x| x.len() >= 3 && polygon::signed_area(x).abs() > 1e-6)
                .collect();
            if off.is_empty() {
                break;
            }
            for mut ring in off {
                ring.push(ring[0]);
                chains.push(ring);
            }
            d += ae;
        }
    }
    chains.retain(|c| c.len() >= 2);
    chains
}

pub(crate) struct Emit<'a> {
    pub(crate) w: &'a WrapAxis,
    pub(crate) cut: &'a WrapCut,
    pub(crate) out: Vec<crate::cam::toolpath::ToolpathPoint>,
    /// Last point: (u, φ, ρ).
    pub(crate) at: Option<(f64, f64, f64)>,
}

impl Emit<'_> {
    pub(crate) fn push(&mut self, u: f64, phi: f64, rho: f64, rapid: bool, role: crate::cam::toolpath::MoveRole, feed: f64) {
        use crate::cam::toolpath::{MotionType, ToolpathPoint};
        let motion = if rapid { MotionType::Rapid } else { MotionType::Feed };
        let mut p = ToolpathPoint::xyz(self.w.point_at(u, phi, rho), motion)
            .with_rotary(Some(self.w.angle_for(phi)))
            .with_role(role);
        if !rapid {
            p.feed_rate = Some(feed);
        }
        self.out.push(p);
        self.at = Some((u, phi, rho));
    }

    /// A move to (u, φ, ρ), densified so every chord stays on the helix.
    pub(crate) fn move_to(&mut self, u: f64, phi: f64, rho: f64, rapid: bool, role: crate::cam::toolpath::MoveRole, feed: f64) {
        let Some((u0, p0, r0)) = self.at else {
            self.push(u, phi, rho, rapid, role, feed);
            return;
        };
        let rr = r0.max(rho);
        let steps = densify_unrolled((u0, rr * p0), (u, rr * phi), rr, rr, self.cut.chord_tol);
        let n = steps.len() as f64;
        for (k, (su, sv)) in steps.into_iter().enumerate() {
            let t = (k + 1) as f64 / n;
            self.push(su, sv / rr, r0 + (rho - r0) * t, rapid, role, feed);
        }
    }

    /// Up to the safe radius (along the tool axis), over to φ, u.
    pub(crate) fn traverse(&mut self, u: f64, phi: f64, safe_r: f64) {
        use crate::cam::toolpath::MoveRole;
        if let Some((u0, p0, r0)) = self.at {
            if r0 < safe_r - 1e-9 {
                self.push(u0, p0, safe_r, true, MoveRole::RapidTraverse, 0.0);
            }
        }
        self.move_to(u, phi, safe_r, true, MoveRole::RapidTraverse, 0.0);
    }
}

/// The 4-axis simultaneous path of a wrapped feature about the rotary axis
/// `w`: layers from the mantle down to the floor; in each, the outline
/// unrolled at the layer radius, cut along centre lines and rings at the
/// tool radius (a radial wall stays clear: the tool axis is radial, its
/// distance from a plane through the axis grows above the tip); each chain
/// entered by a pendulum ramp; rapids at `outer + safe` turning about the
/// axis. With a `material` map a chain is cut only where stock stands over
/// its layer (a block about a shaft: its corners first, then deeper).
/// Points in the part frame, each with its rotary angle.
pub fn wrap_toolpath(
    geom: &crate::cam::feature::WrapGeom,
    w: &WrapAxis,
    cut: &WrapCut,
    material: Option<&MaterialMap>,
) -> Result<Vec<crate::cam::toolpath::ToolpathPoint>, WrapError> {
    use crate::cam::toolpath::MoveRole;
    let rings = rings_on_axis(geom, w)?;
    let (outer, floor) = (geom.outer_radius, geom.floor_radius);
    if !(floor > cut.tool_radius && outer > floor) || cut.stepdown <= 0.0 || cut.stepover <= 0.0 {
        return Err(WrapError::InvalidGeometry);
    }
    let top = cut.top_radius.max(outer);
    let n = ((top - floor) / cut.stepdown - 1e-6).ceil().max(1.0) as usize;
    let safe_r = top.max(cut.clear_radius) + cut.safe.max(1.0);
    let mut e = Emit { w, cut, out: Vec::new(), at: None };
    let mut any = false;
    // Letter by letter, each down to its floor, on a short way.
    for rings in letters(rings, geom.full_round, outer, cut.phi_window.is_none()) {
        for k in 1..=n {
            let rho = if k == n { floor } else { top - k as f64 * (top - floor) / n as f64 };
            let rho_prev = if k == 1 { top } else { top - (k - 1) as f64 * (top - floor) / n as f64 };
            // All round: the outline overlaps itself at the seam by half the
            // tool radius (the tool reaches across it from both sides; the
            // tool centres stay within one turn).
            let outline = layer_outline(&rings, geom.full_round, rho, 0.5 * cut.tool_radius, cut.phi_window.map(|w| w.0));
            let mut chains = layer_chains(&outline, cut.tool_radius, cut.stepover);
            if chains.is_empty() {
                continue;
            }
            if let Some(m) = material {
                let over = chains_over_material(chains.clone(), m, rho, cut.tool_radius + MATERIAL_MARGIN, cut.tool_radius);
                // A layer without material keeps its chains (no layer deeper
                // than a stepdown below the last).
                if !over.is_empty() {
                    chains = over;
                }
            }
            any = true;
            cut_layer(&mut e, chains, rho, rho_prev, safe_r, false)?;
        }
    }
    if !any {
        return Err(WrapError::ToolTooWide);
    }
    if let Some((u, phi, _)) = e.at {
        e.push(u, phi, safe_r, true, MoveRole::RapidTraverse, 0.0);
    }
    Ok(e.out)
}

/// V-Carving abgewickelt: the outline unrolled at the mantle (u, v = R·φ,
/// R the outer radius) planned as the flat V-Carving does — per character
/// layers ≤ stepdown, the centre lines with the cone's depth at every point
/// and, where wider than the cone reaches at `max_depth`, rings of a flat
/// floor — and rolled up again: a point `d` deep lies at ρ = R − d, the
/// pointed tool radial. The cone meets the outline a little below the
/// surface (the mantle falls away beside the tool by e²/2R): the groove
/// comes out a hair narrower, never wider. Each piece is reached outside
/// the stock, rapid down to 0.5 mm over the material and fed in along the
/// V (a pointed tool, as the flat V-Carving). `hop`: where an earlier
/// operation cut the mantle all round over the feature, the tool hops
/// between pieces at this radius instead of going out of the whole stock
/// (the first way in and the last way out still do). Returns the points
/// and the deepest cut.
pub fn wrap_vcarve_toolpath(
    geom: &crate::cam::feature::WrapGeom,
    w: &WrapAxis,
    cut: &WrapCut,
    cone: crate::cam::toolpath_gen::vcarve::VCone,
    max_depth: f64,
    ring_step: f64,
    hop: Option<f64>,
) -> Result<(Vec<crate::cam::toolpath::ToolpathPoint>, f64), WrapError> {
    wrap_point_toolpath(geom, w, cut, cone, max_depth, Some(ring_step), hop)
}

/// As [`wrap_vcarve_toolpath`]; `ring_step` `None`: once along the centre
/// lines only, wide places are not cleared (Gravieren abgewickelt).
pub(crate) fn wrap_point_toolpath(
    geom: &crate::cam::feature::WrapGeom,
    w: &WrapAxis,
    cut: &WrapCut,
    cone: crate::cam::toolpath_gen::vcarve::VCone,
    max_depth: f64,
    ring_step: Option<f64>,
    hop: Option<f64>,
) -> Result<(Vec<crate::cam::toolpath::ToolpathPoint>, f64), WrapError> {
    use crate::cam::toolpath::MoveRole;
    use crate::cam::toolpath_gen::engraving::{characters, edge_dist, inside, on_a_short_way};
    let tau = std::f64::consts::TAU;
    let rings = rings_on_axis(geom, w)?;
    let outer = geom.outer_radius;
    if !(outer > cone.tr) || max_depth <= 1e-3 || cut.stepdown <= 0.0 || ring_step.is_some_and(|s| s <= 0.0) {
        return Err(WrapError::InvalidGeometry);
    }
    let top = cut.top_radius.max(outer);
    let safe_r = top.max(cut.clear_radius) + cut.safe.max(1.0);
    let over = top + 0.5;
    let hop_r = hop.map_or(safe_r, |h| h.clamp(over + 0.5, safe_r));
    // Out over the whole stock before the first way in, else hop.
    let out_r = |e: &Emit| if e.at.is_some() { hop_r } else { safe_r };
    // All round: planned past the seam by more than the cone is wide (the
    // band's ends are no walls to rise to), the path cut to one turn.
    let start = cut.phi_window.map(|w| w.0).unwrap_or_else(|| rings.iter().flatten().map(|p| p.1).fold(f64::INFINITY, f64::min));
    let turn = geom.full_round.then(|| (outer * start, outer * (start + tau)));
    let outline = layer_outline(&rings, geom.full_round, outer, cone.radius_at(max_depth).max(cone.tr) + 1.0, Some(start));
    let mut e = Emit { w, cut, out: Vec::new(), at: None };
    let mut deepest: f64 = 0.0;
    let lap = cut.phi_window.is_none().then_some(outer * tau);
    for ch in on_a_short_way(characters(&outline), (0.0, 0.0), lap) {
        let (lo, hi) = ch[0].iter().fold(((f64::INFINITY, f64::INFINITY), (f64::NEG_INFINITY, f64::NEG_INFINITY)), |a, p| {
            ((a.0.0.min(p.0), a.0.1.min(p.1)), (a.1.0.max(p.0), a.1.1.max(p.1)))
        });
        let mut width = (hi.0 - lo.0).min(hi.1 - lo.1).max(2.0 * cone.tr);
        let (mut lo, mut hi) = (lo, hi);
        if let Some((v0, v1)) = turn {
            if hi.1 <= v0 || lo.1 >= v1 {
                continue;
            }
            // A net of lines is as wide as its strokes, not as its box.
            let area: f64 = ch.iter().map(|r| polygon::signed_area(r)).sum();
            let edge: f64 = ch.iter().flat_map(|r| (0..r.len()).map(move |i| (r[i], r[(i + 1) % r.len()]))).map(|(a, b)| (b.0 - a.0).plane_len(b.1 - a.1)).sum();
            width = width.min(2.0 * area.abs() / edge.max(1e-9));
        }
        let mut layers = crate::cam::toolpath_gen::vcarve::plan_layers(&ch, cone, max_depth, cut.stepdown, ring_step, width, top - outer);
        if let Some((v0, v1)) = turn.filter(|t| lo.1 < t.0 || hi.1 > t.1) {
            for l in &mut layers {
                let flat = std::mem::take(&mut l.rings).into_iter().map(|r| r.into_iter().map(|p| (p, l.depth)).collect());
                l.pieces = flat.chain(std::mem::take(&mut l.pieces)).flat_map(|p: Vec<(P, f64)>| within_turn(&p, v0, v1)).collect();
            }
            (lo.1, hi.1) = (lo.1.max(v0), hi.1.min(v1));
        }
        layers.retain(|l| !(l.rings.is_empty() && l.pieces.is_empty()));
        if layers.is_empty() {
            continue;
        }
        // The character one turn on where the axis travel asks (or nearest
        // to where the axis stands): one shift for all its layers.
        let (p_lo, p_hi) = (lo.1 / outer, hi.1 / outer);
        let want = e.at.map(|(_, phi, _)| phi).or(cut.phi_window.map(|(a, b)| 0.5 * (a + b))).unwrap_or(0.5 * (p_lo + p_hi));
        let mut k = ((want - 0.5 * (p_lo + p_hi)) / tau).round();
        if let Some((wa, wb)) = cut.phi_window {
            let (k_min, k_max) = (((wa - p_lo) / tau - 1e-9).ceil(), ((wb - p_hi) / tau + 1e-9).floor());
            if k_min > k_max {
                return Err(WrapError::AxisTravel((p_hi - p_lo).to_degrees()));
            }
            k = k.clamp(k_min, k_max);
        }
        let shift = k * tau;
        let phi_of = |v: f64| v / outer + shift;
        for layer in &layers {
            let rho = outer - layer.depth;
            deepest = deepest.max(layer.depth);
            // Flat floor: rings, linked at depth where the link keeps the
            // cone off the walls.
            let r_need = cone.radius_at(layer.depth).max(cone.tr);
            let mut at: Option<P> = None;
            for ring in &layer.rings {
                let mut ring = ring.clone();
                if let Some(a) = at {
                    ring.pop();
                    let d = |q: &P| (q.0 - a.0).plane_len(q.1 - a.1);
                    let i = (0..ring.len()).min_by(|&i, &j| d(&ring[i]).total_cmp(&d(&ring[j]))).unwrap_or(0);
                    ring.rotate_left(i);
                    ring.push(ring[0]);
                }
                let start = ring[0];
                let linked = at.is_some_and(|a| {
                    let l = (start.0 - a.0).plane_len(start.1 - a.1);
                    let n = (l / 0.1).ceil().max(1.0) as usize;
                    (0..=n).all(|j| {
                        let t = j as f64 / n as f64;
                        let q = (a.0 + t * (start.0 - a.0), a.1 + t * (start.1 - a.1));
                        inside(&ch, q) && edge_dist(&ch, q) >= r_need
                    })
                });
                if linked {
                    e.move_to(start.0, phi_of(start.1), rho, false, MoveRole::Cut, cut.feed);
                } else {
                    let r_out = out_r(&e);
                    e.traverse(start.0, phi_of(start.1), r_out);
                    e.move_to(start.0, phi_of(start.1), over, true, MoveRole::Approach, 0.0);
                    e.move_to(start.0, phi_of(start.1), rho, false, MoveRole::Plunge, cut.plunge_feed);
                }
                for q in ring.iter().skip(1) {
                    e.move_to(q.0, phi_of(q.1), rho, false, MoveRole::Cut, cut.feed);
                }
                at = ring.last().copied();
            }
            // Centre line: each piece from its nearer end; a near one linked
            // inside the character along the V, else reached from outside.
            let mut pieces = layer.pieces.clone();
            let mut tip: Option<P> = at;
            let mut cur = at.or(e.at.map(|(u, phi, _)| (u, (phi - shift) * outer))).unwrap_or((0.0, 0.0));
            while !pieces.is_empty() {
                let d = |q: P| (q.0 - cur.0).plane_len(q.1 - cur.1);
                let (i, rev) = pieces
                    .iter()
                    .enumerate()
                    .flat_map(|(i, p)| [((i, false), d(p[0].0)), ((i, true), d(p.last().unwrap().0))])
                    .min_by(|a, b| a.1.total_cmp(&b.1))
                    .map(|x| x.0)
                    .unwrap();
                let mut piece = pieces.swap_remove(i);
                if rev {
                    piece.reverse();
                }
                let (p0, d0) = piece[0];
                // The centre line alone: no short cut beside it, only on from
                // the very end of the piece before.
                let near = |a: &P| ring_step.is_some() || (a.0 - p0.0).plane_len(a.1 - p0.1) < ON_THE_LINE_MM;
                match tip.filter(near).and_then(|a| vcarve_link(&ch, cone, a, p0, layer.depth)) {
                    Some(link) => {
                        for (q, dq) in link {
                            e.move_to(q.0, phi_of(q.1), outer - dq, false, MoveRole::Cut, cut.feed);
                        }
                        e.move_to(p0.0, phi_of(p0.1), outer - d0, false, MoveRole::Cut, cut.feed);
                    }
                    None => {
                        let r_out = out_r(&e);
                        e.traverse(p0.0, phi_of(p0.1), r_out);
                        e.move_to(p0.0, phi_of(p0.1), over, true, MoveRole::Approach, 0.0);
                        e.move_to(p0.0, phi_of(p0.1), outer - d0, false, MoveRole::Plunge, cut.plunge_feed);
                    }
                }
                for &(q, dq) in piece.iter().skip(1) {
                    e.move_to(q.0, phi_of(q.1), outer - dq, false, MoveRole::Cut, cut.feed);
                }
                cur = piece.last().unwrap().0;
                tip = Some(cur);
            }
        }
    }
    let Some((u, phi, _)) = e.at else {
        return Err(WrapError::ToolTooWide);
    };
    e.push(u, phi, safe_r, true, MoveRole::RapidTraverse, 0.0);
    Ok((e.out, deepest))
}

/// Gravieren abgewickelt with a cutter that is no point: once along the
/// centre lines where the outline is at least `line` away, `depth` below the
/// mantle, in layers from the material down, each entered by a ramp.
/// `follow`: on the outlines themselves (the lines of a drawing), once round.
pub fn wrap_line_toolpath(
    geom: &crate::cam::feature::WrapGeom,
    w: &WrapAxis,
    cut: &WrapCut,
    line: f64,
    depth: f64,
    material: Option<&MaterialMap>,
    follow: bool,
) -> Result<Vec<crate::cam::toolpath::ToolpathPoint>, WrapError> {
    use crate::cam::toolpath::MoveRole;
    use crate::cam::toolpath_gen::engraving::{characters, mean_width, plain_centre_lines};
    let rings = rings_on_axis(geom, w)?;
    let (outer, floor) = (geom.outer_radius, geom.outer_radius - depth);
    if !(depth > 1e-3 && line > 0.0 && floor > line) || cut.stepdown <= 0.0 {
        return Err(WrapError::InvalidGeometry);
    }
    let top = cut.top_radius.max(outer);
    let n = ((top - floor) / cut.stepdown - 1e-6).ceil().max(1.0) as usize;
    let safe_r = top.max(cut.clear_radius) + cut.safe.max(1.0);
    let mut e = Emit { w, cut, out: Vec::new(), at: None };
    // All round: planned past the seam (the lines stop short of the
    // outline's ends) and cut to one turn.
    let start = cut.phi_window.map(|w| w.0).unwrap_or_else(|| rings.iter().flatten().map(|p| p.1).fold(f64::INFINITY, f64::min));
    let lap = if follow { 0.0 } else { 2.0 * (line + stroke_width(geom)) };
    let length = |c: &Vec<P>| c.windows(2).map(|s| (s[1].0 - s[0].0).plane_len(s[1].1 - s[0].1)).sum::<f64>();
    for rings in letters(rings, geom.full_round, outer, cut.phi_window.is_none()) {
        for k in 1..=n {
            let at = |k: usize| if k == n { floor } else { top - k as f64 * (top - floor) / n as f64 };
            let rho = at(k);
            // Deeper than the model the groove stays as at the model's floor.
            let plan = rho.max(geom.floor_radius);
            let outline = layer_outline(&rings, geom.full_round, plan, lap, Some(start));
            let mut chains: Vec<Vec<P>> = if follow {
                outline.iter().filter(|r| r.len() >= 2).map(|r| crate::cam::line_font::along(r)).collect()
            } else {
                characters(&outline).iter().flat_map(|ch| plain_centre_lines(ch, line, mean_width(ch))).collect()
            };
            if geom.full_round {
                let (v0, v1) = (plan * start, plan * (start + std::f64::consts::TAU));
                chains = chains
                    .iter()
                    .flat_map(|c| within_turn(&c.iter().map(|p| (*p, 0.0)).collect::<Vec<_>>(), v0, v1))
                    .map(|c| c.into_iter().map(|p| p.0).collect())
                    .collect();
            }
            if rho < plan {
                chains.iter_mut().flatten().for_each(|p| p.1 *= rho / plan);
            }
            chains.retain(|c| c.len() >= 2 && length(c) > 0.05);
            if chains.is_empty() {
                continue;
            }
            if let Some(m) = material {
                let over = chains_over_material(chains.clone(), m, rho, cut.tool_radius + MATERIAL_MARGIN, cut.tool_radius);
                if !over.is_empty() {
                    chains = over;
                }
            }
            cut_layer(&mut e, chains, rho, at(k - 1), safe_r, false)?;
        }
    }
    let Some((u, phi, _)) = e.at else {
        return Err(WrapError::ToolTooWide);
    };
    e.push(u, phi, safe_r, true, MoveRole::RapidTraverse, 0.0);
    Ok(e.out)
}

/// The stretches of a piece (points with their depths) between `v0` and
/// `v1`, cut there.
fn within_turn(piece: &[(P, f64)], v0: f64, v1: f64) -> Vec<Vec<(P, f64)>> {
    let mut out: Vec<Vec<(P, f64)>> = Vec::new();
    let mut cur: Vec<(P, f64)> = Vec::new();
    for w in piece.windows(2) {
        let (a, b) = (w[0], w[1]);
        let dv = b.0.1 - a.0.1;
        let (mut t0, mut t1) = (0.0f64, 1.0f64);
        if dv.abs() < 1e-12 {
            if a.0.1 < v0 || a.0.1 > v1 {
                (t0, t1) = (1.0, 0.0);
            }
        } else {
            let (x, y) = ((v0 - a.0.1) / dv, (v1 - a.0.1) / dv);
            (t0, t1) = (t0.max(x.min(y)), t1.min(x.max(y)));
        }
        if t0 >= t1 {
            out.extend((cur.len() >= 2).then(|| std::mem::take(&mut cur)));
            cur.clear();
            continue;
        }
        let at = |t: f64| ((a.0.0 + t * (b.0.0 - a.0.0), a.0.1 + t * dv), a.1 + t * (b.1 - a.1));
        if cur.is_empty() {
            cur.push(at(t0));
        }
        cur.push(at(t1));
        if t1 < 1.0 {
            out.push(std::mem::take(&mut cur));
        }
    }
    out.extend((cur.len() >= 2).then_some(cur));
    out
}

/// Two ends of centre lines this near are one place [mm].
const ON_THE_LINE_MM: f64 = 0.05;
/// Longest link between two pieces of centre line fed inside a character
/// [mm]; farther, the tool goes out and over.
const VCARVE_LINK_MM: f64 = 5.0;
/// Sample pitch of such a link [mm].
const VCARVE_LINK_STEP_MM: f64 = 0.05;

/// The straight link from `a` to `b` (unrolled, both included) fed inside
/// the character `ch`: every sample as deep as the cone may go a step
/// nearer to the outline (so the chord between two samples stays off the
/// walls too), at most the layer's `depth` (the layer before cleared the V
/// down to a stepdown above). `None` when farther than
/// [`VCARVE_LINK_MM`] or leaving the character.
fn vcarve_link(ch: &[Vec<P>], cone: crate::cam::toolpath_gen::vcarve::VCone, a: P, b: P, depth: f64) -> Option<Vec<(P, f64)>> {
    use crate::cam::toolpath_gen::engraving::{edge_dist, inside};
    let l = (b.0 - a.0).plane_len(b.1 - a.1);
    if l > VCARVE_LINK_MM {
        return None;
    }
    let n = (l / VCARVE_LINK_STEP_MM).ceil().max(1.0) as usize;
    let step = l / n as f64;
    let mut out = Vec::with_capacity(n + 1);
    // Both ends included: up from the piece before and down into the next
    // radially, on one spot (the chords between samples are safe, from a
    // sample to an exact one they need not be).
    for j in 0..=n {
        let t = j as f64 / n as f64;
        let q = (a.0 + t * (b.0 - a.0), a.1 + t * (b.1 - a.1));
        if !inside(ch, q) {
            return None;
        }
        out.push((q, cone.depth_at(edge_dist(ch, q) - step).min(depth)));
    }
    Some(out)
}

/// One layer at `rho` (the one above at `rho_prev`): its chains in (u,
/// v = ρ·φ), each reached outside the stock and entered by a ramp.
/// `one_way` (an endless axis): the chains run as given (v rising), start
/// the turn after the current angle and are entered by a helix down before
/// their start — the axis never turns back.
pub(crate) fn cut_layer(e: &mut Emit, mut chains: Vec<Vec<P>>, rho: f64, rho_prev: f64, safe_r: f64, one_way: bool) -> Result<(), WrapError> {
    use crate::cam::toolpath::MoveRole;
    let tau = std::f64::consts::TAU;
    let cut = e.cut;
    let slope = cut.ramp_slope.clamp(0.01, 1.0);
    // Nearest next chain (either end), from where the tool is.
    let mut cur = e.at.map(|(u, phi, _)| (u, phi * rho)).unwrap_or(chains[0][0]);
    while !chains.is_empty() {
        let (i, rev) = chains
            .iter()
            .enumerate()
            .flat_map(|(i, c)| [(i, false, c[0]), (i, true, *c.last().unwrap())])
            .filter(|x| !(one_way && x.1))
            .map(|(i, rev, p)| ((i, rev), (p.0 - cur.0).plane_len(p.1 - cur.1)))
            .min_by(|a, b| a.1.partial_cmp(&b.1).unwrap_or(std::cmp::Ordering::Equal))
            .map(|x| x.0)
            .unwrap();
        let mut c = chains.swap_remove(i);
        if rev {
            c.reverse();
        }
        cur = *c.last().unwrap();
        // The same place one turn on: inside the axis travel, and there
        // starting nearest to the current angle.
        let (lo, hi) = c.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |a, p| (a.0.min(p.1 / rho), a.1.max(p.1 / rho)));
        let want = e
            .at
            .map(|(_, phi, _)| phi)
            .or(cut.phi_window.map(|(a, b)| 0.5 * (a + b) - 0.5 * (hi - lo)))
            .unwrap_or(lo);
        let mut k = ((want - c[0].1 / rho) / tau).round();
        // Down along a helix before the start, as far as the slope asks.
        let lead = (rho_prev + 0.5 - rho) / slope;
        if one_way {
            if let Some((_, phi, _)) = e.at {
                k = ((phi - (c[0].1 - lead) / rho) / tau - 1e-9).ceil();
            }
        }
        if let Some((wa, wb)) = cut.phi_window {
            let (k_min, k_max) = (((wa - lo) / tau - 1e-9).ceil(), ((wb - hi) / tau + 1e-9).floor());
            if k_min > k_max {
                return Err(WrapError::AxisTravel((hi - lo).to_degrees()));
            }
            k = k.clamp(k_min, k_max);
        }
        let shift = k * tau * rho;
        let c: Vec<P> = c.iter().map(|&(u, v)| (u, v + shift)).collect();
        let (u0, v0) = c[0];
        if one_way {
            let from = v0 - lead;
            e.traverse(u0, from / rho, safe_r);
            e.move_to(u0, from / rho, rho_prev + 0.5, true, MoveRole::Approach, 0.0);
            e.move_to(u0, v0 / rho, rho, false, MoveRole::Plunge, cut.plunge_feed);
            for q in c.iter().skip(1) {
                e.move_to(q.0, q.1 / rho, rho, false, MoveRole::Cut, cut.feed);
            }
            continue;
        }
        e.traverse(u0, v0 / rho, safe_r);
        e.move_to(u0, v0 / rho, rho_prev + 0.5, true, MoveRole::Approach, 0.0);
        // Pendulum ramp along the first ≤ 10 mm of the chain, out and
        // back until down at ρ.
        let mut lead: Vec<P> = vec![c[0]];
        let mut len = 0.0;
        for s in c.windows(2) {
            let l = (s[1].0 - s[0].0).plane_len(s[1].1 - s[0].1);
            if len + l >= 10.0 {
                let t = (10.0 - len) / l;
                lead.push((s[0].0 + t * (s[1].0 - s[0].0), s[0].1 + t * (s[1].1 - s[0].1)));
                len = 10.0;
                break;
            }
            len += l;
            lead.push(s[1]);
        }
        let drop = rho_prev + 0.5 - rho;
        if len < 1e-3 {
            e.move_to(u0, v0 / rho, rho, false, MoveRole::Plunge, cut.plunge_feed);
        } else {
            let passes = (drop / slope / (2.0 * len)).ceil().max(1.0) as usize;
            let per = drop / (2.0 * passes as f64 * len);
            let mut r_now = rho_prev + 0.5;
            for _ in 0..passes {
                let back: Vec<P> = lead.iter().rev().skip(1).copied().collect();
                let out: Vec<P> = lead.iter().skip(1).copied().collect();
                let mut prev = lead[0];
                for q in out.into_iter().chain(back) {
                    r_now -= per * (q.0 - prev.0).plane_len(q.1 - prev.1);
                    e.move_to(q.0, q.1 / rho, r_now.max(rho), false, MoveRole::Plunge, cut.plunge_feed);
                    prev = q;
                }
            }
        }
        for q in c.iter().skip(1) {
            e.move_to(q.0, q.1 / rho, rho, false, MoveRole::Cut, cut.feed);
        }
    }
    Ok(())
}

/// Mantel abtragen: the stock over the cylinder `geom.floor_radius` from the
/// stock down in layers. Passes all round, stepped along the axis; where the
/// stock is no bar about the axis the layers above the last take only the
/// parts that stand out (a block's corners), along the axis, stepped in
/// angle. The last layer always goes all round.
pub fn mantle_toolpath(job: &WrapJob, cut: &WrapCut) -> Result<Vec<crate::cam::toolpath::ToolpathPoint>, WrapError> {
    use crate::cam::toolpath::MoveRole;
    let (w, r, floor) = (&job.axis, cut.tool_radius, job.geom.floor_radius);
    let top = cut.top_radius;
    if !(floor > r && top > floor + 1e-6) || cut.stepdown <= 0.0 || cut.stepover <= 0.0 {
        return Err(WrapError::InvalidGeometry);
    }
    let us = mantle_stations(job, r, cut.stepover)?;
    let tau = std::f64::consts::TAU;
    let start = cut.phi_window.map_or(0.0, |x| x.0);
    let n = ((top - floor) / cut.stepdown - 1e-6).ceil().max(1.0) as usize;
    let safe_r = top.max(cut.clear_radius) + cut.safe.max(1.0);
    let mut e = Emit { w, cut, out: Vec::new(), at: None };
    for k in 1..=n {
        let rho = if k == n { floor } else { top - k as f64 * (top - floor) / n as f64 };
        let rho_prev = top - (k - 1) as f64 * (top - floor) / n as f64;
        let sectors = job.material.as_ref().filter(|_| k < n).and_then(|m| standing_sectors(m, &us, r, rho, start, cut.stepover));
        // Endless axis, all round (accepted 2026-12-11): one way only, as on
        // a lathe — a ring at the first station, a helix of one turn from
        // each station to the next, a ring at the last; from the end nearer
        // the tool.
        let one_way = cut.phi_window.is_none() && sectors.is_none();
        if one_way {
            let back = e.at.is_some_and(|(u, _, _)| (u - us[us.len() - 1]).abs() < (u - us[0]).abs());
            let order: Vec<f64> = if back { us.iter().rev().copied().collect() } else { us.clone() };
            let turn = tau * rho;
            let mut c: Vec<P> = vec![(order[0], 0.0)];
            c.extend(order.iter().enumerate().map(|(i, u)| (*u, (i + 1) as f64 * turn)));
            c.push((order[order.len() - 1], (order.len() + 1) as f64 * turn));
            cut_layer(&mut e, vec![c], rho, rho_prev, safe_r, true)?;
            continue;
        }
        let chains = match sectors {
            Some(s) => s
                .iter()
                .map(|phis| {
                    phis.iter()
                        .enumerate()
                        .flat_map(|(i, phi)| {
                            let (a, b) = (us[0], us[us.len() - 1]);
                            let (a, b) = if i % 2 == 0 { (a, b) } else { (b, a) };
                            [(a, rho * phi), (b, rho * phi)]
                        })
                        .collect()
                })
                .collect(),
            None => vec![
                us.iter()
                    .enumerate()
                    .flat_map(|(i, u)| {
                        let (a, b) = (rho * start, rho * (start + tau));
                        let (a, b) = if i % 2 == 0 { (a, b) } else { (b, a) };
                        [(*u, a), (*u, b)]
                    })
                    .collect::<Vec<P>>(),
            ],
        };
        cut_layer(&mut e, chains, rho, rho_prev, safe_r, false)?;
    }
    if let Some((u, phi, _)) = e.at {
        e.push(u, phi, safe_r, true, MoveRole::RapidTraverse, 0.0);
    }
    Ok(e.out)
}

/// Tool centres along the axis, from a free end on: the tool's edge at a
/// shoulder or the jaws, over the stock's end at a free end.
fn mantle_stations(job: &WrapJob, r: f64, ae: f64) -> Result<Vec<f64>, WrapError> {
    const OVER: f64 = 0.5;
    let rings = rings_on_axis(&job.geom, &job.axis)?;
    let (mut a, mut b) = rings.iter().flatten().fold((f64::INFINITY, f64::NEG_INFINITY), |x, p| (x.0.min(p.0), x.1.max(p.0)));
    let mut free = job.geom.mantle.ok_or(WrapError::InvalidGeometry)?;
    if job.geom.axis_dir.dot(job.axis.dir) < 0.0 {
        free = (free.1, free.0);
    }
    if !(a.is_finite() && b > a) {
        return Err(WrapError::InvalidGeometry);
    }
    let stock = job.stock_span.unwrap_or((a, b));
    if free.0 {
        a = a.min(stock.0) - OVER;
    }
    if free.1 {
        b = b.max(stock.1) + OVER;
    }
    let (lo, hi) = (a + r, b - r);
    let mut us = if lo <= hi + 1e-9 {
        let k = ((hi - lo) / ae - 1e-9).ceil().max(0.0) as usize;
        (0..=k).map(|i| lo + (hi - lo) * i as f64 / k.max(1) as f64).collect()
    } else {
        // Shorter than the tool is wide: over a free end.
        match free {
            (false, true) => vec![lo],
            (true, false) => vec![hi],
            (true, true) => vec![0.5 * (a + b)],
            (false, false) => return Err(WrapError::ToolTooWide),
        }
    };
    if free.1 {
        us.reverse();
    }
    Ok(us)
}

/// Angles of the passes along the axis under which stock stands above `rho`
/// (one list for each stretch), within one turn from `start`. `None`: it
/// stands all round.
fn standing_sectors(m: &MaterialMap, us: &[f64], r: f64, rho: f64, start: f64, ae: f64) -> Option<Vec<Vec<f64>>> {
    let tau = std::f64::consts::TAU;
    if us.len() < 2 {
        return None;
    }
    // A pass along the axis leaves a flat: 0.1 mm at its edges.
    let step = ae.min(2.0 * (2.0 * rho * 0.1).sqrt());
    let n = (tau * rho / step).ceil().max(8.0) as usize;
    let (lo, hi) = us.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |a, u| (a.0.min(*u), a.1.max(*u)));
    // The stock within the pass's own strip and half a step to each side
    // (the next strip takes the rest).
    let half = 0.5 * step / rho;
    let mut out: Vec<Vec<f64>> = Vec::new();
    let mut open = false;
    let mut all = true;
    for i in 0..=n {
        let phi = start + tau * i as f64 / n as f64;
        if m.max_in(lo - r, hi + r, phi - half, phi + half) > rho {
            if !open {
                out.push(Vec::new());
            }
            out.last_mut().unwrap().push(phi);
            open = true;
        } else {
            open = false;
            all = false;
        }
    }
    (!all && !out.is_empty()).then_some(out)
}

/// Check of a wrapped path, as the 3-axis engagement guard for its own
/// kind of motion (the height field cannot follow a turning tool axis):
/// every point carries an angle whose tool axis is radial; no feed below
/// `floor`; layers no deeper than `stepdown` below the deepest cut before;
/// a feed goes deeper only as an entry ramp no steeper than `slope`; a
/// rapid moves sideways only outside `clear` (the stock; `top` where
/// higher) and descends only into what earlier layers cleared (down to
/// 0.5 mm above it), the first layer starting at `top`; `slope` infinite:
/// feeds go deeper at any steepness (a pointed tool). `None`: passed.
pub fn check_wrapped_path(
    tp: &crate::cam::toolpath::Toolpath,
    floor: f64,
    top: f64,
    clear: f64,
    stepdown: f64,
    slope: f64,
) -> Option<String> {
    use crate::cam::toolpath::{MotionType, MoveRole};
    let Some(w) = tp.rotary.as_ref() else {
        return Some(t!("wrap.check.no_axis").into());
    };
    const Q: f64 = 1e-3;
    let at = |p: DVec3| format!("({:.2}, {:.2}, {:.2})", p.x, p.y, p.z);
    let mut deepest = top;
    let mut prev: Option<(f64, f64, f64)> = None;
    for (i, p) in tp.points.iter().enumerate() {
        let Some(axis) = tp.tool_axis_at(i) else {
            return Some(t!("wrap.check.no_angle", at = at(p.position)));
        };
        let (u, phi, rho) = w.cylindrical(p.position);
        // Released points: angle to 0.001°, coordinates to 0.0001 mm.
        if rho > 1e-9 && (axis - w.radial(phi)).length() > 5e-5 {
            return Some(t!("wrap.check.not_radial", at = at(p.position)));
        }
        if let Some((u0, phi0, r0)) = prev {
            let dphi = (phi - phi0 + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU) - std::f64::consts::PI;
            let lateral = (u - u0).plane_len(0.5 * (rho + r0) * dphi);
            match p.motion {
                // Released points are rounded (0.0001 mm, 0.001°): a radial
                // move keeps a sideways rest of that size.
                MotionType::Rapid => {
                    let outside = top.max(clear) + 0.5 - Q;
                    if lateral > Q && (rho < outside || r0 < outside) {
                        return Some(t!("wrap.check.rapid_in_stock", at = at(p.position)));
                    }
                    if rho < deepest + 0.5 - Q {
                        return Some(t!("wrap.check.rapid_in_stock", at = at(p.position)));
                    }
                }
                MotionType::Feed => {
                    if rho < floor - Q {
                        return Some(t!("wrap.check.below_floor", at = at(p.position)));
                    }
                    if rho < deepest - stepdown - Q {
                        return Some(t!(
                            "wrap.check.over_stepdown",
                            depth = format!("{:.2}", deepest - rho),
                            limit = format!("{stepdown:.2}"),
                            at = at(p.position)
                        ));
                    }
                    // An infinite slope: a pointed tool fed in along the V
                    // (V-Carving abgewickelt), at any steepness.
                    if slope.is_finite() && rho < r0 - Q && (p.role != MoveRole::Plunge || r0 - rho > slope * lateral * 1.05 + Q) {
                        return Some(t!("wrap.check.plunge", at = at(p.position)));
                    }
                }
            }
        }
        if p.motion == MotionType::Feed && rho < deepest {
            // The level reached counts once the ramp is down.
            if p.role != MoveRole::Plunge {
                deepest = rho;
            }
        }
        prev = Some((u, phi, rho));
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;

    fn axis() -> WrapAxis {
        WrapAxis::new(DVec3::new(0.0, 0.0, 80.0), DVec3::X, DVec3::Z).unwrap()
    }

    #[test]
    fn unroll_and_roll_up_again() {
        let w = axis();
        let p = w.point_at(12.0, 1.0, 25.0);
        let (u, phi, rho) = w.cylindrical(p);
        assert!((u - 12.0).abs() < 1e-12 && (phi - 1.0).abs() < 1e-12 && (rho - 25.0).abs() < 1e-12);
    }

    /// The angle of a point turns its radial direction to the spindle, and
    /// the tool axis there is that radial direction.
    #[test]
    fn angle_brings_the_point_under_the_spindle() {
        let w = axis();
        for phi in [-2.5, -0.7, 0.0, 0.4, 1.9, 3.0] {
            let theta = w.angle_for(phi);
            let turned = DQuat::from_axis_angle(w.dir, theta.to_radians()) * w.radial(phi);
            assert!((turned - DVec3::Z).length() < 1e-12, "{phi}: {turned}");
            assert!((w.tool_axis_at(theta) - w.radial(phi)).length() < 1e-12);
        }
        // Same convention as the 3+1 export frame (offset_frame_on_axis).
        let base = crate::cam::wcs::WcsFrame::default();
        let p = w.point_at(5.0, 0.9, 25.0);
        let f = crate::cam::nc_program::offset_frame_on_axis(&base, w.dir, w.point, w.angle_for(0.9));
        let m = f.world_to_wcs(p);
        assert!((m - DVec3::new(5.0, 0.0, 105.0)).length() < 1e-9, "{m}");
    }

    #[test]
    fn densified_chords_stay_on_the_helix() {
        let pts = densify_unrolled((0.0, 0.0), (10.0, 25.0 * 2.0), 25.0, 25.0, 0.002);
        let step = pts[0].1 / 25.0;
        let sag = 25.0 * (1.0 - (step / 2.0).cos());
        assert!(sag <= 0.002 + 1e-12, "{sag}");
        assert!((pts.last().unwrap().0 - 10.0).abs() < 1e-12);
    }
    fn pocket_geom() -> crate::cam::feature::WrapGeom {
        let (a, b) = (30f64.to_radians(), 150f64.to_radians());
        crate::cam::feature::WrapGeom {
            axis_point: DVec3::new(0.0, 0.0, 80.0),
            axis_dir: DVec3::X,
            e1: DVec3::Z,
            floor_radius: 23.5,
            outer_radius: 25.0,
            full_round: false,
            rings: vec![vec![(-10.0, a), (10.0, a), (10.0, b), (-10.0, b)]],
            mantle: None,
            profile: None,
            flanks: false,
            flank_deg: None,
            tube_end: Vec::new(),
        }
    }

    fn cut() -> WrapCut {
        WrapCut {
            tool_radius: 3.0,
            stepover: 2.5,
            stepdown: 1.0,
            top_radius: 0.0,
            clear_radius: 0.0,
            safe: 5.0,
            feed: 600.0,
            plunge_feed: 200.0,
            ramp_slope: 0.1,
            chord_tol: 0.002,
            phi_window: None,
        }
    }

    /// Several letters in one feature: each is cut down to its floor before
    /// the next, and the next is the nearest one, also across the seam of an
    /// axis that turns endlessly.
    #[test]
    fn letters_of_one_feature_are_cut_on_a_short_way() {
        let g0 = pocket_geom();
        let mid = |r: &[P]| r.iter().map(|p| p.1).sum::<f64>() / r.len() as f64;
        let base = g0.rings[0].clone();
        let m0 = mid(&base);
        let at = |deg: f64| -> Vec<P> { base.iter().map(|p| (p.0, 0.25 * (p.1 - m0) + deg.to_radians())).collect() };
        for (window, want) in [(None, [0.0, 300.0, 200.0, 100.0]), (Some((0.0 - 1.0, 2.0 * std::f64::consts::PI)), [0.0, 100.0, 200.0, 300.0])] {
            let got: Vec<f64> = letters(vec![at(0.0), at(200.0), at(100.0), at(300.0)], false, g0.outer_radius, window.is_none())
                .iter()
                .map(|c| mid(&c[0]).to_degrees().round())
                .collect();
            let back: Vec<f64> = [want[0], want[3], want[2], want[1]].to_vec();
            assert!(got == want || (window.is_none() && got == back), "{window:?}: {got:?}");
        }
        let mut g = g0.clone();
        g.rings = vec![at(50.0), at(250.0), at(150.0)];
        let pts = wrap_toolpath(&g, &axis(), &cut(), None).unwrap();
        // Which letter each cut at the floor belongs to: no letter twice.
        let w = axis();
        let mut seen: Vec<i64> = Vec::new();
        for p in pts.iter().filter(|p| p.motion == crate::cam::toolpath::MotionType::Feed) {
            let deg = w.cylindrical(p.position).1.to_degrees().rem_euclid(360.0);
            let n = (deg / 100.0).floor() as i64;
            if seen.last() != Some(&n) {
                seen.push(n);
            }
        }
        assert_eq!(seen.len(), 3, "{seen:?}");
    }

    /// 2026-12-10: the part clamped at its other end, i.e. the rotary axis
    /// against the recognized axis: the same pocket is cut at the same place
    /// (it was refused as too narrow: its outline counted as a hole).
    #[test]
    fn pocket_is_cut_on_a_reversed_axis() {
        let g = pocket_geom();
        let back = WrapAxis::new(g.axis_point, -DVec3::X, DVec3::Z).unwrap();
        let floor = |w: &WrapAxis| {
            let pts = wrap_toolpath(&g, w, &cut(), None).unwrap_or_else(|e| panic!("{e:?}"));
            pts.iter()
                .map(|p| axis().cylindrical(p.position))
                .filter(|c| (c.2 - g.floor_radius).abs() < 1e-6)
                .fold([f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY], |a, (u, phi, _)| {
                    [a[0].min(u), a[1].max(u), a[2].min(phi), a[3].max(phi)]
                })
        };
        let (a, b) = (floor(&axis()), floor(&back));
        assert!((a[0] + 7.0).abs() < 0.01 && (a[1] - 7.0).abs() < 0.01, "{a:?}");
        assert!(a.iter().zip(&b).all(|(x, y)| (x - y).abs() < 1e-3), "{a:?} / {b:?}");
    }

    /// Every point: tool axis radial, tip inside the cylinder ring between
    /// floor and safe radius, never closer to a wall than the tool radius;
    /// the floor cleared (every floor point within r of a floor-level move).
    #[test]
    fn wrapped_pocket_stays_inside_and_clears_the_floor() {
        let w = axis();
        let g = pocket_geom();
        let c = cut();
        let pts = wrap_toolpath(&g, &w, &c, None).unwrap();
        assert!(pts.iter().all(|p| p.rotary_deg.is_some()));
        let mut tp = crate::cam::toolpath::Toolpath::new(crate::scene::object_id::ToolpathId(1), "w", pts.clone());
        tp.rotary = Some(w);
        assert_eq!(check_wrapped_path(&tp, 23.5, 25.0, 25.0, 1.0, 0.1), None);
        // A plunge straight down is caught.
        let mut bad = tp.clone();
        let k = bad.points.iter().position(|p| p.role == crate::cam::toolpath::MoveRole::Plunge).unwrap();
        bad.points[k].position = bad.points[k - 1].position - w.radial(w.cylindrical(bad.points[k - 1].position).1) * 1.0;
        bad.points[k].rotary_deg = bad.points[k - 1].rotary_deg;
        assert!(check_wrapped_path(&bad, 23.5, 25.0, 25.0, 1.0, 0.1).is_some());
        let (a, b) = (30f64.to_radians(), 150f64.to_radians());
        let mut floor_segs: Vec<((f64, f64), (f64, f64))> = Vec::new();
        let mut last: Option<(f64, f64)> = None;
        for p in &pts {
            let (u, phi, rho) = w.cylindrical(p.position);
            let axis_dir = w.tool_axis_at(p.rotary_deg.unwrap());
            assert!((axis_dir - w.radial(phi)).length() < 1e-9, "tool axis not radial");
            assert!(rho >= 23.5 - 1e-6 && rho <= 30.0 + 1e-6, "{rho}");
            if p.motion == crate::cam::toolpath::MotionType::Feed {
                // Walls: u within ±(10 − r), φ arc-length at least r from a, b.
                assert!(u.abs() <= 7.0 + 1e-6, "u {u}");
                let pr = phi.rem_euclid(std::f64::consts::TAU);
                assert!((pr - a) * rho >= 3.0 - 1e-3 && (b - pr) * rho >= 3.0 - 1e-3, "φ {} at ρ {rho}", pr.to_degrees());
                if (rho - 23.5).abs() < 1e-9 {
                    if let Some(l) = last {
                        floor_segs.push((l, (u, rho * pr)));
                    }
                    last = Some((u, rho * pr));
                    continue;
                }
            }
            last = None;
        }
        let seg = |p: (f64, f64), a: (f64, f64), b: (f64, f64)| {
            let (dx, dy) = (b.0 - a.0, b.1 - a.1);
            let l2 = dx * dx + dy * dy;
            let t = if l2 > 0.0 { (((p.0 - a.0) * dx + (p.1 - a.1) * dy) / l2).clamp(0.0, 1.0) } else { 0.0 };
            (p.0 - a.0 - t * dx).plane_len(p.1 - a.1 - t * dy)
        };
        // Floor reachable by a radius-3 tool: inset by r; sample it.
        let mut worst: f64 = 0.0;
        for i in 0..=20 {
            for j in 0..=40 {
                let u = -7.0 + 14.0 * i as f64 / 20.0;
                let v = 23.5 * a + 3.0 + (23.5 * (b - a) - 6.0) * j as f64 / 40.0;
                let d = floor_segs.iter().map(|q| seg((u, v), q.0, q.1)).fold(f64::INFINITY, f64::min);
                worst = worst.max(d);
            }
        }
        assert!(worst <= 3.0, "floor left uncut: {worst}");
    }

    /// The tool's body (a flat end mill, its axis radial) against the radial
    /// side walls: no wall point from the floor up comes inside it. The arc
    /// r/ρ is on the safe side: at the tip's height the wall stands
    /// ρ·tan(r/ρ) ≥ r beside the tool axis.
    #[test]
    fn tool_body_stays_off_the_radial_walls() {
        let w = axis();
        let g = pocket_geom();
        for r in [1.5, 3.0, 6.0] {
            let pts = wrap_toolpath(&g, &w, &WrapCut { tool_radius: r, ..cut() }, None).unwrap();
            let mut gap = f64::INFINITY;
            for s in pts.windows(2).filter(|s| s[1].motion == crate::cam::toolpath::MotionType::Feed) {
                for t in [0.5, 1.0] {
                    let tip = s[0].position.lerp(s[1].position, t);
                    let (a0, a1) = (s[0].rotary_deg.unwrap(), s[1].rotary_deg.unwrap());
                    let dir = w.tool_axis_at(a0 + (a1 - a0) * t);
                    let u = w.cylindrical(tip).0;
                    for wall in [30f64, 150.0] {
                        for k in 0..=400 {
                            let d = w.point_at(u, wall.to_radians(), 23.5 + 0.01 * k as f64) - tip;
                            let h = d.dot(dir);
                            if h >= 0.0 {
                                gap = gap.min((d - dir * h).length() - r);
                            }
                        }
                    }
                }
            }
            let expect = 23.5 * (r / 23.5f64).tan() - r;
            println!("r {r}: gap {gap:.4} mm, calculated {expect:.4}");
            assert!(gap > -0.003, "r {r}: {gap} mm into the wall");
            assert!((gap - expect).abs() < 0.01, "r {r}: gap {gap}, calculated {expect}");
        }
    }

    /// A ring groove all round: one turn plus overlap, the angle continuous
    /// (no unwinding), and the groove cleared across the seam.
    #[test]
    fn ring_groove_is_cut_all_round() {
        let w = axis();
        let tau = std::f64::consts::TAU;
        let g = crate::cam::feature::WrapGeom {
            rings: vec![vec![(-35.0, 0.0), (-30.0, 0.0), (-30.0, tau), (-35.0, tau)]],
            floor_radius: 23.0,
            full_round: true,
            ..pocket_geom()
        };
        let c = WrapCut { tool_radius: 2.0, stepover: 1.5, top_radius: 26.0, ..cut() };
        let pts = wrap_toolpath(&g, &w, &c, None).unwrap();
        let mut tp = crate::cam::toolpath::Toolpath::new(crate::scene::object_id::ToolpathId(1), "w", pts.clone());
        tp.rotary = Some(w);
        assert_eq!(check_wrapped_path(&tp, 23.0, 26.0, 26.0, 1.0, 0.1), None);
        // Axis limits ±180°: every angle inside them.
        let lim = WrapCut { phi_window: phi_window_of_limits(Some((-180.0, 180.0))), ..c };
        let pts = wrap_toolpath(&g, &w, &lim, None).unwrap();
        assert!(pts.iter().all(|p| p.rotary_deg.unwrap().abs() <= 180.0 + 1e-9));
        // ±90°: a ring groove cannot be turned round.
        let short = WrapCut { phi_window: phi_window_of_limits(Some((-90.0, 90.0))), ..c };
        assert!(matches!(wrap_toolpath(&g, &w, &short, None), Err(WrapError::AxisTravel(_))));
        // Over a round bar of Ø52: the first layer starts at its radius.
        let first = pts.iter().find(|p| p.role == crate::cam::toolpath::MoveRole::Cut).unwrap();
        let r1 = w.cylindrical(first.position).2;
        assert!(r1 < 26.0 && r1 >= 25.0 - 1e-9, "{r1}");
        let mut floor_phi: Vec<f64> = Vec::new();
        for win in pts.windows(2) {
            let (a, b) = (win[0].rotary_deg.unwrap(), win[1].rotary_deg.unwrap());
            assert!((a - b).abs() < 5.0, "jump {a} → {b}");
            let (_, phi, rho) = w.cylindrical(win[1].position);
            if win[1].motion == crate::cam::toolpath::MotionType::Feed && (rho - 23.0).abs() < 1e-9 {
                floor_phi.push(phi.rem_euclid(tau).to_degrees());
            }
        }
        floor_phi.sort_by(|a, b| a.partial_cmp(b).unwrap());
        let gap = floor_phi.windows(2).map(|x| x[1] - x[0]).fold(floor_phi[0] + 360.0 - floor_phi[floor_phi.len() - 1], f64::max);
        // At the seam the tool centres stop r/2 short from either side (the
        // cutter reaches across): a gap of r/ρ, the rest densified.
        let seam = (2.0f64 / 23.0).to_degrees();
        assert!(gap < seam + 0.5, "floor gap {gap}° (seam {seam}°)");
    }

    /// A ring groove in a shaft in a square block (faces 27 mm from the
    /// axis, corners 38.2 mm): layers start at the corners, every cut runs
    /// under stock (no cutting in the air beside the faces), the path keeps
    /// its rules and the floor is cut all round.
    #[test]
    fn ring_groove_in_a_block_cuts_only_where_the_block_is() {
        let w = axis();
        let tau = std::f64::consts::TAU;
        let g = crate::cam::feature::WrapGeom {
            rings: vec![vec![(-35.0, 0.0), (-30.0, 0.0), (-30.0, tau), (-35.0, tau)]],
            floor_radius: 23.0,
            full_round: true,
            ..pocket_geom()
        };
        let half = 27.0;
        // Ray out of the block |y|, |z − 80| ≤ 27 (axis X through z = 80).
        let exit = |o: DVec3, d: DVec3| {
            let t = |oc: f64, dc: f64| if dc.abs() < 1e-12 { f64::INFINITY } else { (half * dc.signum() - oc) / dc };
            Some(t(o.y, d.y).min(t(o.z - 80.0, d.z)))
        };
        let map = MaterialMap::for_feature(&g, &w, 30.0, exit).unwrap();
        let job = WrapJob { geom: g.clone(), axis: w, stock_radius: half * 2f64.sqrt(), limits_deg: None, material: Some(map.clone()), stock_span: None, cleared: None, turned: None, room: None, bore: 0.0 };
        let r = 2.0;
        let top = job.layer_top(r);
        assert!((top - half * 2f64.sqrt()).abs() < 0.05, "top {top}");
        let c = WrapCut { tool_radius: r, stepover: 1.5, top_radius: top, clear_radius: job.clear_radius(), ..cut() };
        let pts = wrap_toolpath(&g, &w, &c, Some(&map)).unwrap();
        let mut tp = crate::cam::toolpath::Toolpath::new(crate::scene::object_id::ToolpathId(1), "w", pts.clone());
        tp.rotary = Some(w);
        assert_eq!(check_wrapped_path(&tp, 23.0, top, job.clear_radius(), 1.0, 0.1), None);
        // Block radius at φ (part frame: e1 = +Z, e2 = X × Z = −Y).
        let block = |phi: f64| half / phi.cos().abs().max(phi.sin().abs());
        let cut_len = |pts: &[crate::cam::toolpath::ToolpathPoint]| {
            pts.windows(2).filter(|x| x[1].role == crate::cam::toolpath::MoveRole::Cut).map(|x| (x[1].position - x[0].position).length()).sum::<f64>()
        };
        for p in pts.iter().filter(|p| p.role == crate::cam::toolpath::MoveRole::Cut) {
            let (_, phi, rho) = w.cylindrical(p.position);
            // Stock within reach of the tool (the run is widened by r at its
            // ends, one more mm for the map's cells).
            let reach = (2.0 * r + 1.5) / rho + 2f64.to_radians();
            let near = (0..=40).map(|k| block(phi - reach + 2.0 * reach * k as f64 / 40.0)).fold(0.0, f64::max);
            assert!(near > rho - 1e-6, "cut in the air at φ {:.1}°, ρ {rho:.2} (block {near:.2})", phi.to_degrees());
        }
        // Without the map every layer runs all round.
        let full = wrap_toolpath(&g, &w, &c, None).unwrap();
        let (a, b) = (cut_len(&pts), cut_len(&full));
        assert!(a < 0.6 * b, "cut {a:.0} mm of {b:.0} mm");
        // The floor all round.
        let mut floor_phi: Vec<f64> = pts
            .iter()
            .filter(|p| p.motion == crate::cam::toolpath::MotionType::Feed)
            .map(|p| w.cylindrical(p.position))
            .filter(|q| (q.2 - 23.0).abs() < 1e-9)
            .map(|q| q.1.rem_euclid(tau).to_degrees())
            .collect();
        floor_phi.sort_by(|a, b| a.partial_cmp(b).unwrap());
        let gap = floor_phi.windows(2).map(|x| x[1] - x[0]).fold(floor_phi[0] + 360.0 - floor_phi[floor_phi.len() - 1], f64::max);
        assert!(gap < (r / 23.0).to_degrees() + 0.5, "floor gap {gap}°");
    }

    /// The ring groove is cut all round wherever its outline was recognized
    /// (2026-12-10: from 360° on, the axis from −180°: only half was cut),
    /// also with a tool as wide as the groove.
    #[test]
    fn ring_groove_is_cut_all_round_from_any_turn() {
        let w = axis();
        let tau = std::f64::consts::TAU;
        for turn in [-3.0, -1.0, -0.5, 0.0, 0.5, 1.0, 2.0] {
            for r in [2.0, 2.5] {
                let (a, b) = (turn * tau, (turn + 1.0) * tau);
                let g = crate::cam::feature::WrapGeom {
                    rings: vec![vec![(-35.0, a), (-30.0, a), (-30.0, b), (-35.0, b)]],
                    floor_radius: 23.0,
                    full_round: true,
                    ..pocket_geom()
                };
                for win in [None, phi_window_of_limits(Some((-180.0, 180.0)))] {
                    let c = WrapCut { tool_radius: r, stepover: 1.5, phi_window: win, ..cut() };
                    let pts = wrap_toolpath(&g, &w, &c, None).unwrap();
                    let mut deg: Vec<f64> = pts
                        .iter()
                        .filter(|p| p.motion == crate::cam::toolpath::MotionType::Feed)
                        .map(|p| w.cylindrical(p.position))
                        .filter(|q| (q.2 - 23.0).abs() < 1e-9)
                        .map(|q| q.1.rem_euclid(tau).to_degrees())
                        .collect();
                    deg.sort_by(|a, b| a.partial_cmp(b).unwrap());
                    let gap = deg.windows(2).map(|x| x[1] - x[0]).fold(deg[0] + 360.0 - deg[deg.len() - 1], f64::max);
                    // The tool reaches r to both sides of its centre.
                    assert!(gap < (2.0 * r / 23.0f64).to_degrees(), "turn {turn}, r {r}, {win:?}: gap {gap}°");
                }
            }
        }
    }

    /// Mantel abtragen: the stock over the cylinder gone all round and over
    /// its whole length, nothing cut below it, the shoulder not touched, the
    /// path's rules kept, inside the axis travel. A block: its corners first,
    /// far less cutting than all round. An endless axis (no limits) turns
    /// one way only on a bar.
    #[test]
    fn mantle_is_cut_all_round_down_to_the_cylinder() {
        use crate::cam::toolpath::MotionType;
        let w = axis();
        let tau = std::f64::consts::TAU;
        let half = 27.0;
        let exit = |o: DVec3, d: DVec3| {
            let t = |oc: f64, dc: f64| if dc.abs() < 1e-12 { f64::INFINITY } else { (half * dc.signum() - oc) / dc };
            Some(t(o.y, d.y).min(t(o.z - 80.0, d.z)))
        };
        let r = 6.0;
        for flip in [1.0, -1.0] {
            // Shoulder at x −20, free end at x 50, stock to 52.
            let geom = crate::cam::feature::WrapGeom {
                axis_dir: DVec3::X * flip,
                floor_radius: 25.0,
                outer_radius: 25.0,
                full_round: true,
                rings: vec![if flip > 0.0 { vec![(-20.0, 0.0), (50.0, 0.0), (50.0, tau), (-20.0, tau)] } else { vec![(-50.0, 0.0), (20.0, 0.0), (20.0, tau), (-50.0, tau)] }],
                profile: None,
                mantle: Some(if flip > 0.0 { (false, true) } else { (true, false) }),
                ..pocket_geom()
            };
            let map = MaterialMap::for_feature(&geom, &w, 30.0, exit).unwrap();
            for limits in [Some((-180.0, 180.0)), None] {
                let mut len = Vec::new();
                for material in [Some(map.clone()), None] {
                    let bar = material.is_none();
                    let job = WrapJob {
                        geom: geom.clone(),
                        axis: w,
                        stock_radius: half * 2f64.sqrt(),
                        limits_deg: limits,
                        material,
                        stock_span: Some((-52.0, 52.0)),
                        cleared: None,
                        turned: None,
                        room: None, bore: 0.0,
                    };
                    let top = job.layer_top(r);
                    let c = WrapCut { tool_radius: r, stepover: 4.8, top_radius: top, clear_radius: job.clear_radius(), phi_window: phi_window_of_limits(job.limits_deg), ..cut() };
                    let pts = mantle_toolpath(&job, &c).unwrap();
                    let mut tp = crate::cam::toolpath::Toolpath::new(crate::scene::object_id::ToolpathId(1), "m", pts.clone());
                    tp.rotary = Some(w);
                    assert_eq!(check_wrapped_path(&tp, 25.0, top, job.clear_radius(), c.stepdown, c.ramp_slope), None);
                    let th: Vec<f64> = pts.iter().filter_map(|p| p.rotary_deg).collect();
                    let (up, down) = th.windows(2).fold((false, false), |a, w| (a.0 || w[1] > w[0] + 1e-9, a.1 || w[1] < w[0] - 1e-9));
                    if limits.is_none() && bar {
                        assert!(!(up && down), "flip {flip}: turns back");
                    } else {
                        assert!(up && down, "flip {flip} limits {limits:?}");
                    }
                    for p in &pts {
                        assert!(limits.is_none() || p.rotary_deg.is_some_and(|a| a.abs() <= 180.0 + 1e-6), "{:?}", p.rotary_deg);
                        let (u, _, rho) = w.cylindrical(p.position);
                        assert!(u >= -20.0 + r - 1e-6 && rho >= 25.0 - 1e-6, "u {u}, rho {rho}");
                    }
                    // Last layer: every place of the cylinder under the tool.
                    let last: Vec<(f64, f64)> = pts
                        .iter()
                        .filter(|p| p.motion == MotionType::Feed)
                        .map(|p| w.cylindrical(p.position))
                        .filter(|q| (q.2 - 25.0).abs() < 1e-9)
                        .map(|q| (q.0, q.1.rem_euclid(tau)))
                        .collect();
                    for i in 0..=72 {
                        for j in 0..72 {
                            let (u, phi) = (-20.0 + i as f64, j as f64 * tau / 72.0);
                            let hit = last.iter().any(|q| {
                                let d = (q.1 - phi + 0.5 * tau).rem_euclid(tau) - 0.5 * tau;
                                (q.0 - u).plane_len(25.0 * d) <= r + 0.05
                            });
                            assert!(hit, "x {u}, {:.0}° left standing", phi.to_degrees());
                        }
                    }
                    len.push(tp.total_length());
                }
                assert!(len[0] < 0.6 * len[1], "block {:.0} mm, all round {:.0} mm", len[0], len[1]);
            }
        }
    }

    /// A ring of a layer touching stock on part of its way is opened at a
    /// gap: one run over the stock, across the ring's start.
    #[test]
    fn a_ring_is_cut_only_under_material() {
        // Stock up to 30 mm for φ in [0°, 45°), else 20 mm; layer at 25.
        let nphi = 360;
        let rr: Vec<f32> = (0..9).flat_map(|_| (0..nphi).map(|j| if j < 45 { 30.0 } else { 20.0 })).collect();
        let m = MaterialMap { u0: -4.0, du: 1.0, nu: 9, nphi, r: rr };
        let rho = 25.0;
        let v1 = rho * std::f64::consts::PI;
        // Closed rectangle u ∈ [−2, 2], v ∈ [0, ρπ], starting at (−2, 0).
        let ring: Vec<P> = vec![(-2.0, 0.0), (2.0, 0.0), (2.0, v1), (-2.0, v1), (-2.0, 0.0)];
        let out = chains_over_material(vec![ring], &m, rho, 1.0, 2.0);
        assert_eq!(out.len(), 1, "{out:?}");
        // One run: up one long side, across v = 0, up the other, each to
        // about 45° (+ reach and pad).
        let deg = |p: &P| (p.1 / rho).to_degrees();
        let run = &out[0];
        let (a, b) = (deg(&run[0]), deg(run.last().unwrap()));
        assert!(a > 45.0 && a < 55.0 && b > 45.0 && b < 55.0, "{a}° … {b}°");
        assert!(out.iter().any(|run| run.iter().any(|p| p.0 > 1.9) && run.iter().any(|p| p.0 < -1.9)), "{out:?}");
    }

    #[test]
    fn too_wide_a_tool_is_refused() {
        let w = axis();
        let g = crate::cam::feature::WrapGeom {
            rings: vec![vec![(25.0, 0.0), (28.0, 0.0), (28.0, 3.0), (25.0, 3.0)]],
            ..pocket_geom()
        };
        assert_eq!(wrap_toolpath(&g, &w, &cut(), None).unwrap_err(), WrapError::ToolTooWide);
    }

    /// V-Carving abgewickelt: a 2 mm stroke and a 10 mm field in a Ø40
    /// mantle, 60° point. The path passes the wrapped check (radial, rapids
    /// outside, layers ≤ stepdown, the point fed in along the V); no feed
    /// lies deeper than the cone allows at its unrolled point (it would cut
    /// into the walls); the stroke goes as deep as its half width asks, the
    /// field only to the floor, there in rings.
    #[test]
    fn wrapped_vcarve_follows_the_width_inside_the_walls() {
        use crate::cam::toolpath_gen::engraving::edge_dist;
        use crate::cam::toolpath_gen::vcarve::VCone;
        let w = axis();
        let cone = VCone { tr: 0.1, k: 30f64.to_radians().tan() };
        let r = 20.0;
        for (half_phi, floor, want) in [(1.0 / r, 18.0, cone.depth_at(1.0)), (5.0 / r, 19.0, 1.0)] {
            let (a, b) = (0.5 - half_phi, 0.5 + half_phi);
            let g = crate::cam::feature::WrapGeom {
                floor_radius: floor,
                outer_radius: r,
                rings: vec![vec![(-10.0, a), (10.0, a), (10.0, b), (-10.0, b)]],
                ..pocket_geom()
            };
            let c = WrapCut { top_radius: r, clear_radius: r, ..cut() };
            let (pts, deepest) = wrap_vcarve_toolpath(&g, &w, &c, cone, r - floor, 0.2, None).unwrap();
            assert!((deepest - want).abs() < 0.01, "{deepest} vs {want}");
            let mut tp = crate::cam::toolpath::Toolpath::new(crate::scene::object_id::ToolpathId(1), "v", pts.clone());
            tp.rotary = Some(w);
            assert_eq!(check_wrapped_path(&tp, floor, r, r, c.stepdown, f64::INFINITY), None);
            // With a ramp slope the point's way in is refused.
            assert!(check_wrapped_path(&tp, floor, r, r, c.stepdown, 0.1).is_some());
            let unrolled = vec![g.rings[0].iter().map(|&(u, phi)| (u, r * phi)).collect::<Vec<P>>()];
            let mut lowest = r;
            let mut rings_at_floor = 0;
            for p in pts.iter().filter(|p| p.motion == crate::cam::toolpath::MotionType::Feed) {
                let (u, phi, rho) = w.cylindrical(p.position);
                let allowed = cone.depth_at(edge_dist(&unrolled, (u, r * phi)));
                assert!(r - rho <= allowed + 2e-3, "({u:.3}, {phi:.4}) {:.4} deep, {allowed:.4} allowed", r - rho);
                lowest = lowest.min(rho);
                if (rho - floor).abs() < 1e-9 && p.role == crate::cam::toolpath::MoveRole::Cut {
                    rings_at_floor += 1;
                }
            }
            assert!((r - lowest - want).abs() < 0.01, "{lowest}");
            // The corner branches and the centre line linked inside, not
            // each reached from outside (a branch from one corner to the
            // next would run along the outline: from outside).
            let entries = pts.windows(2).filter(|q| q[1].role == crate::cam::toolpath::MoveRole::Plunge && q[0].role != crate::cam::toolpath::MoveRole::Plunge).count();
            let layers = (want / c.stepdown - 1e-9).ceil() as usize;
            assert!(entries <= 2 * layers, "{entries} entries in {layers} layers ({floor})");
            // Over a mantle cut before, under 3 mm of stock beside it: the
            // pieces hop 1 mm over it, only the first way in and the last
            // way out go over the stock.
            let stock = WrapCut { clear_radius: r + 3.0, ..c };
            let (hops, _) = wrap_vcarve_toolpath(&g, &w, &stock, cone, r - floor, 0.2, Some(r + 1.0)).unwrap();
            let mut tp = crate::cam::toolpath::Toolpath::new(crate::scene::object_id::ToolpathId(1), "v", hops.clone());
            tp.rotary = Some(w);
            assert_eq!(check_wrapped_path(&tp, floor, r, r, c.stepdown, f64::INFINITY), None);
            assert!(check_wrapped_path(&tp, floor, r, r + 3.0, c.stepdown, f64::INFINITY).is_some());
            let rho = |p: &crate::cam::toolpath::ToolpathPoint| w.cylindrical(p.position).2;
            let n = hops.len();
            assert!(rho(&hops[0]) > r + 3.0 && rho(&hops[n - 1]) > r + 3.0);
            assert_eq!(hops.iter().filter(|p| rho(p) > r + 1.0 + 1e-6).count(), 2, "a hop over the stock");
            // The field's floor in rings, the stroke none.
            assert_eq!(rings_at_floor > 0, floor > 18.5, "{rings_at_floor}");
        }
    }

    /// Gravieren abgewickelt: once along the centre line at one depth, also in
    /// a field ten times as wide; less only near the ends, where the outline
    /// is nearer than the cone is wide. An end mill the same, by a ramp.
    #[test]
    fn wrapped_engraving_runs_once_along_the_centre_line() {
        use crate::cam::toolpath::{MotionType, MoveRole};
        use crate::cam::toolpath_gen::vcarve::VCone;
        let w = axis();
        let r = 20.0;
        let cone = VCone { tr: 0.1, k: 45f64.to_radians().tan() };
        for half in [1.0, 5.0] {
            let (a, b) = (0.5 - half / r, 0.5 + half / r);
            let g = crate::cam::feature::WrapGeom {
                floor_radius: r - 1.0,
                outer_radius: r,
                rings: vec![vec![(-20.0, a), (20.0, a), (20.0, b), (-20.0, b)]],
                ..pocket_geom()
            };
            assert!((stroke_width(&g) - 2.0 * half * (r - 1.0) / r).abs() < 0.25 * half, "{}", stroke_width(&g));
            let c = WrapCut { top_radius: r, clear_radius: r, tool_radius: 0.5, ..cut() };
            let point = wrap_point_toolpath(&g, &w, &c, cone, 0.3, None, None).unwrap();
            assert!((point.1 - 0.3).abs() < 1e-9);
            let mill = wrap_line_toolpath(&g, &w, &c, 0.5, 0.3, None, false).unwrap();
            for (pts, slope) in [(point.0, f64::INFINITY), (mill, c.ramp_slope)] {
                let mut tp = crate::cam::toolpath::Toolpath::new(crate::scene::object_id::ToolpathId(1), "g", pts.clone());
                tp.rotary = Some(w);
                assert_eq!(check_wrapped_path(&tp, r - 0.3, r, r, c.stepdown, slope), None);
                let at: Vec<_> = pts.iter().map(|p| w.cylindrical(p.position)).collect();
                let cuts: f64 = (1..pts.len())
                    .filter(|&i| pts[i].motion == MotionType::Feed && pts[i].role == MoveRole::Cut)
                    .map(|i| (at[i].0 - at[i - 1].0).plane_len(r * (at[i].1 - at[i - 1].1)))
                    .sum();
                // One line, no branches towards the corners.
                assert!(cuts > 39.0 - 2.0 * half && cuts < 41.0, "{cuts} mm of line, half width {half}");
                // Along the middle: at the full depth, on the line.
                for (p, q) in pts.iter().zip(&at).filter(|(p, q)| p.role == MoveRole::Cut && q.0.abs() < 14.0) {
                    assert!((r - q.2 - 0.3).abs() < 1e-6 && (r * (q.1 - 0.5)).abs() < 0.3 * half, "{:?} {q:?}", p.position);
                }
            }
        }
        // All round in a 360° window: closed at the seam, once.
        let tau = std::f64::consts::TAU;
        let g = crate::cam::feature::WrapGeom {
            floor_radius: r - 1.0,
            outer_radius: r,
            full_round: true,
            rings: vec![vec![(-1.0, 0.0), (1.0, 0.0), (1.0, tau), (-1.0, tau)]],
            ..pocket_geom()
        };
        let c = WrapCut { top_radius: r, clear_radius: r, tool_radius: 0.5, phi_window: Some((0.0, tau)), ..cut() };
        let pts = wrap_line_toolpath(&g, &w, &c, 0.5, 0.3, None, false).unwrap();
        let degs: Vec<f64> = pts.iter().filter(|p| p.role == MoveRole::Cut).filter_map(|p| p.rotary_deg).collect();
        let (lo, hi) = degs.iter().fold((f64::MAX, f64::MIN), |m, d| (m.0.min(*d), m.1.max(*d)));
        assert!(hi - lo > 359.0 && hi - lo <= 360.0 + 1e-6, "{lo}…{hi}");
    }

    /// 2026-12-21: a V line all round (a ground line) with a stroke
    /// standing on it across the seam: cut to its full depth once round,
    /// the seam too, inside a 360° axis window, never outside the walls.
    #[test]
    fn a_wrapped_v_line_all_round_is_cut_over_its_seam() {
        use crate::cam::toolpath_gen::vcarve::VCone;
        let w = axis();
        let (r, tau) = (20.0, std::f64::consts::TAU);
        let cone = VCone { tr: 0.0, k: 1.0 };
        // Line u −1…1; the stroke 2 wide up to u = 8 about φ = 0, cut open there.
        let h = 1.0 / r;
        let g = crate::cam::feature::WrapGeom {
            floor_radius: r - 1.0,
            outer_radius: r,
            full_round: true,
            rings: vec![vec![(-1.0, 0.0), (8.0, 0.0), (8.0, h), (1.0, h), (1.0, tau - h), (8.0, tau - h), (8.0, tau), (-1.0, tau)]
                .into_iter()
                .rev()
                .collect()],
            ..pocket_geom()
        };
        let pi = std::f64::consts::PI;
        for window in [None, Some((-pi, pi)), Some((0.0, tau))] {
            let c = WrapCut { top_radius: r, clear_radius: r, phi_window: window, ..cut() };
            let g = crate::cam::feature::WrapGeom { rings: g.rings.iter().map(|x| if crate::geometry::polygon::signed_area(x) < 0.0 { x.iter().rev().copied().collect() } else { x.clone() }).collect(), ..g.clone() };
            let (pts, deepest) = wrap_vcarve_toolpath(&g, &w, &c, cone, 1.0, 0.1, None).unwrap();
            assert!((deepest - 1.0).abs() < 0.01, "{deepest}");
            let feeds: Vec<(f64, f64, f64)> =
                pts.iter().filter(|p| p.motion == crate::cam::toolpath::MotionType::Feed).map(|p| w.cylindrical(p.position)).collect();
            // Every degree of the line and the length of the stroke at depth.
            for k in 0..360 {
                let phi = (k as f64 + 0.5).to_radians();
                let near = feeds.iter().filter(|q| q.0.abs() < 0.6 && ((q.1 - phi + pi).rem_euclid(tau) - pi).abs() < 0.03).map(|q| r - q.2).fold(0.0, f64::max);
                assert!(near > 0.9, "{k}° only {near:.2} deep ({window:?})");
            }
            for u in [2.0, 4.0, 6.0] {
                let near = feeds.iter().filter(|q| (q.0 - u).abs() < 0.3 && ((q.1 + pi).rem_euclid(tau) - pi).abs() < 0.01).map(|q| r - q.2).fold(0.0, f64::max);
                assert!(near > 0.9, "stroke at {u}: {near:.2} ({window:?})");
            }
            // Walls: the line's, or the stroke's about the seam.
            for &(u, phi, rho) in &feeds {
                let s = r * ((phi + pi).rem_euclid(tau) - pi).abs();
                let line = 1.0 - u.abs();
                let stroke = if u > 0.0 { (1.0 - s).min(8.0 - u) } else { 0.0 };
                // At the foot both open into each other: as far as the
                // two corners between them.
                let foot = if u.abs() < 1.0 && s < 1.0 { (u + 1.0).min((1.0 - u).plane_len(1.0 - s)) } else { 0.0 };
                assert!(r - rho <= line.max(stroke).max(foot).max(0.0) + 0.01, "u {u:.3} s {s:.3} {:.3} deep", r - rho);
            }
            if let Some((a, b)) = window {
                let degs: Vec<f64> = pts.iter().filter_map(|p| p.rotary_deg).collect();
                let (lo, hi) = degs.iter().fold((f64::MAX, f64::MIN), |m, d| (m.0.min(*d), m.1.max(*d)));
                assert!(hi - lo <= (b - a).to_degrees() + 0.01, "{lo}…{hi}");
            }
        }
    }
}

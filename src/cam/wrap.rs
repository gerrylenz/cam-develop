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

    /// Unroll at `r_ref`: (u, v = r_ref · φ) with φ continued from
    /// `phi_near` (no jump at ±π along a run of points).
    pub fn unroll_near(&self, p: DVec3, r_ref: f64, phi_near: f64) -> (f64, f64) {
        let (u, phi, _) = self.cylindrical(p);
        let tau = std::f64::consts::TAU;
        let k = ((phi_near - phi) / tau).round();
        (u, r_ref * (phi + k * tau))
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
            let l = (s[1].0 - s[0].0).hypot(s[1].1 - s[0].1);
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
        let closed = (first.0 - last.0).hypot(first.1 - last.1) < 1e-6 && pts.len() > 2;
        if closed {
            pts.pop();
            keep.pop();
        }
        let n = pts.len();
        let dist = |a: usize, b: usize| (pts[a].0 - pts[b].0).hypot(pts[a].1 - pts[b].1);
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
    InvalidGeometry,
}

type P = (f64, f64);

fn ring_area(r: &[P]) -> f64 {
    let n = r.len();
    (0..n).map(|i| r[i].0 * r[(i + 1) % n].1 - r[(i + 1) % n].0 * r[i].1).sum::<f64>() * 0.5
}

/// The feature's unrolled rings in the rotary axis' (u, φ): same line, the
/// axis direction possibly reversed (u and φ both change sign: half a turn
/// in the plane, the rings keep their orientation).
fn rings_on_axis(geom: &crate::cam::feature::WrapGeom, w: &WrapAxis) -> Result<Vec<Vec<P>>, WrapError> {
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
                .filter(|x| x.len() >= 3 && ring_area(x).abs() > 1e-6)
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
    if !any {
        return Err(WrapError::ToolTooWide);
    }
    if let Some((u, phi, _)) = e.at {
        e.push(u, phi, safe_r, true, MoveRole::RapidTraverse, 0.0);
    }
    Ok(e.out)
}

/// One layer at `rho` (the one above at `rho_prev`): its chains in (u,
/// v = ρ·φ), each reached outside the stock and entered by a ramp.
/// `one_way` (an endless axis): the chains run as given (v rising), start
/// the turn after the current angle and are entered by a helix down before
/// their start — the axis never turns back.
fn cut_layer(e: &mut Emit, mut chains: Vec<Vec<P>>, rho: f64, rho_prev: f64, safe_r: f64, one_way: bool) -> Result<(), WrapError> {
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
            .map(|(i, rev, p)| ((i, rev), (p.0 - cur.0).hypot(p.1 - cur.1)))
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
            let l = (s[1].0 - s[0].0).hypot(s[1].1 - s[0].1);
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
                    r_now -= per * (q.0 - prev.0).hypot(q.1 - prev.1);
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
/// 0.5 mm above it), the first layer starting at `top`. `None`: passed.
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
            let lateral = (u - u0).hypot(0.5 * (rho + r0) * dphi);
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
                    if rho < r0 - Q && (p.role != MoveRole::Plunge || r0 - rho > slope * lateral * 1.05 + Q) {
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
        // Continued across ±π.
        let q = w.point_at(0.0, 3.1, 25.0);
        let (_, v) = w.unroll_near(q, 25.0, -3.1);
        assert!((v - 25.0 * (3.1 - std::f64::consts::TAU)).abs() < 1e-9, "{v}");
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
            (p.0 - a.0 - t * dx).hypot(p.1 - a.1 - t * dy)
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
        let job = WrapJob { geom: g.clone(), axis: w, stock_radius: half * 2f64.sqrt(), limits_deg: None, material: Some(map.clone()), stock_span: None, cleared: None, turned: None };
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
                                (q.0 - u).hypot(25.0 * d) <= r + 0.05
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
}

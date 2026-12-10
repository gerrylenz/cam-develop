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
}

/// Cutting data of a wrapped path.
#[derive(Debug, Clone, Copy)]
pub struct WrapCut {
    pub tool_radius: f64,
    pub stepover: f64,
    pub stepdown: f64,
    /// Material reaches up to this radius [mm] (the mantle, or a round bar
    /// over it): the first layer starts there.
    pub top_radius: f64,
    /// Rapids run this far outside `top_radius` [mm].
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
/// axis direction possibly reversed (a mirror: rings re-oriented).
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
        .map(|r| {
            let mut out: Vec<P> = r.iter().map(|&(u, phi)| (u0 + s * u, delta + s * phi)).collect();
            if s < 0.0 {
                out.reverse();
            }
            out
        })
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
    let mut all = scaled(-1.0);
    all.extend(scaled(0.0));
    all.extend(scaled(1.0));
    let merged = crate::cam::toolpath_gen::adaptive::offset(&all, 0.0, false);
    let base = scaled(0.0);
    let (u0, u1, v0) = base.iter().flatten().fold((f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY), |a, p| {
        (a.0.min(p.0), a.1.max(p.0), a.2.min(p.1))
    });
    let v0 = seam.map_or(v0, |s| rho * s);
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

struct Emit<'a> {
    w: &'a WrapAxis,
    cut: &'a WrapCut,
    out: Vec<crate::cam::toolpath::ToolpathPoint>,
    /// Last point: (u, φ, ρ).
    at: Option<(f64, f64, f64)>,
}

impl Emit<'_> {
    fn push(&mut self, u: f64, phi: f64, rho: f64, rapid: bool, role: crate::cam::toolpath::MoveRole, feed: f64) {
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
    fn move_to(&mut self, u: f64, phi: f64, rho: f64, rapid: bool, role: crate::cam::toolpath::MoveRole, feed: f64) {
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
    fn traverse(&mut self, u: f64, phi: f64, safe_r: f64) {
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
/// axis. Points in the part frame, each with its rotary angle.
pub fn wrap_toolpath(
    geom: &crate::cam::feature::WrapGeom,
    w: &WrapAxis,
    cut: &WrapCut,
) -> Result<Vec<crate::cam::toolpath::ToolpathPoint>, WrapError> {
    use crate::cam::toolpath::MoveRole;
    let tau = std::f64::consts::TAU;
    let rings = rings_on_axis(geom, w)?;
    let (outer, floor) = (geom.outer_radius, geom.floor_radius);
    if !(floor > cut.tool_radius && outer > floor) || cut.stepdown <= 0.0 || cut.stepover <= 0.0 {
        return Err(WrapError::InvalidGeometry);
    }
    let top = cut.top_radius.max(outer);
    let n = ((top - floor) / cut.stepdown - 1e-6).ceil().max(1.0) as usize;
    let safe_r = top + cut.safe.max(1.0);
    let slope = cut.ramp_slope.clamp(0.01, 1.0);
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
        any = true;
        // Nearest next chain (either end), from where the tool is.
        let mut cur = e.at.map(|(u, phi, _)| (u, phi * rho)).unwrap_or(chains[0][0]);
        while !chains.is_empty() {
            let (i, rev) = chains
                .iter()
                .enumerate()
                .flat_map(|(i, c)| [(i, false, c[0]), (i, true, *c.last().unwrap())])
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
    }
    if !any {
        return Err(WrapError::ToolTooWide);
    }
    if let Some((u, phi, _)) = e.at {
        e.push(u, phi, safe_r, true, MoveRole::RapidTraverse, 0.0);
    }
    Ok(e.out)
}

/// Check of a wrapped path, as the 3-axis engagement guard for its own
/// kind of motion (the height field cannot follow a turning tool axis):
/// every point carries an angle whose tool axis is radial; no feed below
/// `floor`; layers no deeper than `stepdown` below the deepest cut before;
/// a feed goes deeper only as an entry ramp no steeper than `slope`; a
/// rapid moves sideways only outside `top` and descends only into what
/// earlier layers cleared (down to 0.5 mm above it). `None`: passed.
pub fn check_wrapped_path(
    tp: &crate::cam::toolpath::Toolpath,
    floor: f64,
    top: f64,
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
                    if lateral > Q && (rho < top + 0.5 - Q || r0 < top + 0.5 - Q) {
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
        }
    }

    fn cut() -> WrapCut {
        WrapCut {
            tool_radius: 3.0,
            stepover: 2.5,
            stepdown: 1.0,
            top_radius: 0.0,
            safe: 5.0,
            feed: 600.0,
            plunge_feed: 200.0,
            ramp_slope: 0.1,
            chord_tol: 0.002,
            phi_window: None,
        }
    }

    /// Every point: tool axis radial, tip inside the cylinder ring between
    /// floor and safe radius, never closer to a wall than the tool radius;
    /// the floor cleared (every floor point within r of a floor-level move).
    #[test]
    fn wrapped_pocket_stays_inside_and_clears_the_floor() {
        let w = axis();
        let g = pocket_geom();
        let c = cut();
        let pts = wrap_toolpath(&g, &w, &c).unwrap();
        assert!(pts.iter().all(|p| p.rotary_deg.is_some()));
        let mut tp = crate::cam::toolpath::Toolpath::new(crate::scene::object_id::ToolpathId(1), "w", pts.clone());
        tp.rotary = Some(w);
        assert_eq!(check_wrapped_path(&tp, 23.5, 25.0, 1.0, 0.1), None);
        // A plunge straight down is caught.
        let mut bad = tp.clone();
        let k = bad.points.iter().position(|p| p.role == crate::cam::toolpath::MoveRole::Plunge).unwrap();
        bad.points[k].position = bad.points[k - 1].position - w.radial(w.cylindrical(bad.points[k - 1].position).1) * 1.0;
        bad.points[k].rotary_deg = bad.points[k - 1].rotary_deg;
        assert!(check_wrapped_path(&bad, 23.5, 25.0, 1.0, 0.1).is_some());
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
        let pts = wrap_toolpath(&g, &w, &c).unwrap();
        let mut tp = crate::cam::toolpath::Toolpath::new(crate::scene::object_id::ToolpathId(1), "w", pts.clone());
        tp.rotary = Some(w);
        assert_eq!(check_wrapped_path(&tp, 23.0, 26.0, 1.0, 0.1), None);
        // Axis limits ±180°: every angle inside them.
        let lim = WrapCut { phi_window: phi_window_of_limits(Some((-180.0, 180.0))), ..c };
        let pts = wrap_toolpath(&g, &w, &lim).unwrap();
        assert!(pts.iter().all(|p| p.rotary_deg.unwrap().abs() <= 180.0 + 1e-9));
        // ±90°: a ring groove cannot be turned round.
        let short = WrapCut { phi_window: phi_window_of_limits(Some((-90.0, 90.0))), ..c };
        assert!(matches!(wrap_toolpath(&g, &w, &short), Err(WrapError::AxisTravel(_))));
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

    #[test]
    fn too_wide_a_tool_is_refused() {
        let w = axis();
        let g = crate::cam::feature::WrapGeom {
            rings: vec![vec![(25.0, 0.0), (28.0, 0.0), (28.0, 3.0), (25.0, 3.0)]],
            ..pocket_geom()
        };
        assert_eq!(wrap_toolpath(&g, &w, &cut()).unwrap_err(), WrapError::ToolTooWide);
    }
}

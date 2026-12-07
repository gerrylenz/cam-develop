//! Radial engagement along a milling path — a warning, never a refusal.
//!
//! The cutting data (Q, hex) are computed with the operation's stepover. This
//! module measures the stepover the path really takes: on a fine local height
//! field (stock minus every path accepted before, then this path step by
//! step) the area removed per lateral advance is the effective radial width
//! ae (engagement measured as cut area per step).
//!
//! Formulas (Sandvik Coromant, „Milling formulas and definitions“, side
//! milling): engagement angle φ = arccos(1 − 2·ae/Dc);
//! hex = fz·2·√(ae/Dc − (ae/Dc)²) for ae < Dc/2, otherwise hex = fz.
//!
//! Entries (descending moves) are not judged here — the M36/M81 entry guard
//! does that. Flat end mills only; other profiles get no report.

use crate::cam::cut_frame::CutFrame;
use crate::cam::heightfield::HeightField;
use crate::cam::stock::StockBox;
use crate::cam::toolpath::{MotionType, Toolpath};
use glam::DVec3;

/// Language key of the prefix of the operation notes this measurement writes
/// (replaced per run); match notes with `crate::i18n::starts_with_key`.
pub const NOTE_PREFIX_KEY: &str = "engagement.note_prefix";

/// An accepted earlier path: its removal is material state.
#[derive(Debug, Clone)]
pub struct PriorCut {
    pub path: Toolpath,
    pub radius: f64,
    pub axis: DVec3,
}

/// Over this factor of the planned stepover (plus one grid cell) a stretch
/// counts as overloaded.
pub const OVERLOAD_FACTOR: f64 = 1.25;
/// From this share of the diameter on, the cut is (nearly) a full slot.
pub const SLOT_SHARE: f64 = 0.9;
/// A cell counts as cut when its height drops by more than this [mm].
const CUT_TOL_MM: f64 = 0.02;
/// Largest grid of the fine field (cells).
const MAX_CELLS: usize = 4_000_000;

#[derive(Debug, Clone, PartialEq)]
pub struct EngagementReport {
    pub tool_d: f64,
    /// Stepover the cutting data assume [mm]; 0 = none planned (contour):
    /// then only a full slot is warned.
    pub planned_ae: f64,
    /// Limit for „overloaded“ [mm].
    pub limit_ae: f64,
    /// Largest effective radial width [mm], where and at which depth.
    pub max_ae: f64,
    pub max_at: DVec3,
    pub max_ap: f64,
    /// Median of ae over the cutting length (weighted by length) [mm].
    pub median_ae: f64,
    /// Path length above the limit and in (nearly) full slot [mm].
    pub over_len: f64,
    pub slot_len: f64,
    pub first_over_at: Option<DVec3>,
    /// Lateral cutting length measured [mm].
    pub checked_len: f64,
    /// Grid cell [mm] (resolution of ae).
    pub cell_mm: f64,
    /// Earlier paths with another tool axis were taken from the coarse field.
    pub approximate: bool,
}

/// Engagement angle [°] of a radial width (side milling, Sandvik).
pub fn angle_deg(ae: f64, d: f64) -> f64 {
    if d <= 1e-9 {
        return 0.0;
    }
    (1.0 - 2.0 * (ae / d).clamp(0.0, 1.0)).acos().to_degrees()
}

/// Maximum chip thickness [mm] at radial width `ae` (Sandvik).
pub fn hex_at(fz: f64, ae: f64, d: f64) -> f64 {
    let r = (ae / d.max(1e-9)).clamp(0.0, 1.0);
    if r < 0.5 {
        fz * 2.0 * (r - r * r).sqrt()
    } else {
        fz
    }
}

impl EngagementReport {
    pub fn overloaded(&self) -> bool {
        self.over_len > 0.0 || self.slot_len > 0.0
    }

    /// One line per finding; empty when the path stays within the limit.
    pub fn warnings_de(&self, fz: Option<f64>) -> Vec<String> {
        let mut out = Vec::new();
        let d = self.tool_d;
        let p = self.first_over_at.unwrap_or(self.max_at);
        if self.over_len > 0.0 {
            let mut s = t!(
                "engagement.over",
                phi = format!("{:.0}", angle_deg(self.max_ae, d)),
                ae = format!("{:.2}", self.max_ae),
                ap = format!("{:.2}", self.max_ap),
                plan_phi = format!("{:.0}", angle_deg(self.planned_ae, d)),
                plan_ae = format!("{:.2}", self.planned_ae),
                len = format!("{:.0}", self.over_len),
                x = format!("{:.1}", p.x),
                y = format!("{:.1}", p.y),
                z = format!("{:.1}", p.z)
            );
            if let Some(fz) = fz {
                s.push_str(&t!(
                    "engagement.hex",
                    hex = format!("{:.4}", hex_at(fz, self.max_ae, d)),
                    plan = format!("{:.4}", hex_at(fz, self.planned_ae, d))
                ));
            }
            out.push(s);
        }
        if self.slot_len > 0.0 {
            out.push(t!(
                "engagement.full_slot",
                share = format!("{:.0}", SLOT_SHARE * 100.0),
                len = format!("{:.0}", self.slot_len),
                ap = format!("{:.2}", self.max_ap),
                x = format!("{:.1}", p.x),
                y = format!("{:.1}", p.y),
                z = format!("{:.1}", p.z)
            ));
        }
        out
    }
}

/// Fine height grid in cut-frame coordinates (no material = −∞).
struct Grid {
    u0: f64,
    v0: f64,
    h: f64,
    nx: usize,
    ny: usize,
    z: Vec<f32>,
}

impl Grid {
    fn center(&self, ix: usize, iy: usize) -> (f64, f64) {
        (
            self.u0 + (ix as f64 + 0.5) * self.h,
            self.v0 + (iy as f64 + 0.5) * self.h,
        )
    }

    /// Flat end swept from `a` to `b` (field coords, tip Z linear along the
    /// move). Returns the area whose height dropped more than the tolerance
    /// and the largest drop. `a_done`: the disc at `a` is already cut at
    /// `a.z` — a level move then only has to visit the new crescent.
    fn cut(&mut self, a: DVec3, b: DVec3, r: f64, a_done: bool) -> (f64, f64) {
        let (dx, dy) = (b.x - a.x, b.y - a.y);
        let l2 = dx * dx + dy * dy;
        let level = (b.z - a.z).abs() < 1e-9;
        let skip_a = a_done && level;
        let r2 = r * r;
        let cell_a = self.h * self.h;
        let (mut area, mut depth) = (0.0, 0.0_f64);
        let lo_v = a.y.min(b.y) - r;
        let hi_v = a.y.max(b.y) + r;
        let iy0 = (((lo_v - self.v0) / self.h - 0.5).ceil().max(0.0)) as usize;
        let iy1 = ((((hi_v - self.v0) / self.h - 0.5).floor() + 1.0).max(0.0) as usize).min(self.ny);
        let l = l2.sqrt();
        let (nx_, ny_) = if l > 1e-12 { (-dy / l * r, dx / l * r) } else { (0.0, 0.0) };
        // Rectangle of the sweep (a±n, b±n) as edges for the row cut.
        let quad = [
            (a.x + nx_, a.y + ny_),
            (b.x + nx_, b.y + ny_),
            (b.x - nx_, b.y - ny_),
            (a.x - nx_, a.y - ny_),
        ];
        for iy in iy0..iy1 {
            let v = self.v0 + (iy as f64 + 0.5) * self.h;
            // Row interval of the capsule (convex: hull of disc a, disc b, rectangle).
            let (mut u_lo, mut u_hi) = (f64::INFINITY, f64::NEG_INFINITY);
            let disc = |c: DVec3| {
                let e = r2 - (v - c.y) * (v - c.y);
                if e >= 0.0 {
                    let w = e.sqrt();
                    return Some((c.x - w, c.x + w));
                }
                None
            };
            let da = disc(a);
            for iv in [da, disc(b)].into_iter().flatten() {
                u_lo = u_lo.min(iv.0);
                u_hi = u_hi.max(iv.1);
            }
            if l > 1e-12 {
                for k in 0..4 {
                    let (p, q) = (quad[k], quad[(k + 1) % 4]);
                    if (p.1 - v) * (q.1 - v) <= 0.0 && (q.1 - p.1).abs() > 1e-15 {
                        let u = p.0 + (q.0 - p.0) * (v - p.1) / (q.1 - p.1);
                        u_lo = u_lo.min(u);
                        u_hi = u_hi.max(u);
                    }
                }
            }
            if u_lo > u_hi {
                continue;
            }
            let span = |u0: f64, u1: f64| -> (usize, usize) {
                let i0 = (((u0 - self.u0) / self.h - 0.5).ceil().max(0.0)) as usize;
                let i1 = ((((u1 - self.u0) / self.h - 0.5).floor() + 1.0).max(0.0) as usize).min(self.nx);
                (i0, i1.max(i0))
            };
            let spans: [(usize, usize); 2] = match (skip_a, da) {
                (true, Some((a0, a1))) => {
                    let (s0, e0) = span(u_lo, a0);
                    let (s1, e1) = span(a1, u_hi);
                    [(s0, e0), (s1, e1)]
                }
                _ => [span(u_lo, u_hi), (0, 0)],
            };
            for (i0, i1) in spans {
                for ix in i0..i1 {
                    let cu = self.u0 + (ix as f64 + 0.5) * self.h;
                    let t = if l2 > 1e-18 {
                        (((cu - a.x) * dx + (v - a.y) * dy) / l2).clamp(0.0, 1.0)
                    } else {
                        0.0
                    };
                    let (px, py) = (a.x + dx * t - cu, a.y + dy * t - v);
                    if px * px + py * py > r2 {
                        continue;
                    }
                    let zt = (a.z + (b.z - a.z) * t) as f32;
                    let c = &mut self.z[iy * self.nx + ix];
                    if *c > zt {
                        let drop = (*c - zt) as f64;
                        *c = zt;
                        if drop > CUT_TOL_MM {
                            area += cell_a;
                            depth = depth.max(drop);
                        }
                    }
                }
            }
        }
        (area, depth)
    }

    fn replay(&mut self, frame: &CutFrame, path: &Toolpath, r: f64) {
        let mut prev: Option<DVec3> = None;
        let mut chain = false;
        for p in &path.points {
            let q = frame.local(p.position);
            match (prev, p.motion) {
                (Some(a), MotionType::Feed) => {
                    if !chain {
                        self.cut(a, a, r, false);
                    }
                    self.cut(a, q, r, true);
                    chain = true;
                }
                _ => chain = false,
            }
            prev = Some(q);
        }
    }
}

/// Measure the radial engagement of `tp` (flat end mill of radius `r`).
///
/// `stock` is the planning stock, `priors` the paths accepted before,
/// `coarse` the cumulative guard field in `frame` (used where a prior path has
/// another tool axis). `None` without cutting feed or stock in reach.
pub fn measure(
    tp: &Toolpath,
    frame: &CutFrame,
    stock: &StockBox,
    priors: &[PriorCut],
    coarse: Option<&HeightField>,
    r: f64,
    planned_ae: f64,
) -> Option<EngagementReport> {
    if r <= 1e-6 || tp.points.len() < 2 {
        return None;
    }
    let d = 2.0 * r;
    // Domain: the path's feeds plus the tool, clipped to the stock.
    let (mut lo, mut hi) = (DVec3::splat(f64::INFINITY), DVec3::splat(f64::NEG_INFINITY));
    for w in tp.points.windows(2) {
        if w[1].motion == MotionType::Feed {
            for p in [w[0].position, w[1].position] {
                let l = frame.local(p);
                lo = lo.min(l);
                hi = hi.max(l);
            }
        }
    }
    if !lo.x.is_finite() {
        return None;
    }
    let (mut s_lo, mut s_hi) = (DVec3::splat(f64::INFINITY), DVec3::splat(f64::NEG_INFINITY));
    for c in stock.solid_corners() {
        let l = frame.local(c);
        s_lo = s_lo.min(l);
        s_hi = s_hi.max(l);
    }
    let mut h = (d / 32.0).clamp(0.1, 0.5);
    let u0 = (lo.x - r - 2.0 * h).max(s_lo.x - h);
    let v0 = (lo.y - r - 2.0 * h).max(s_lo.y - h);
    let u1 = (hi.x + r + 2.0 * h).min(s_hi.x + h);
    let v1 = (hi.y + r + 2.0 * h).min(s_hi.y + h);
    if u1 <= u0 || v1 <= v0 {
        return None;
    }
    while ((u1 - u0) / h).ceil() * ((v1 - v0) / h).ceil() > MAX_CELLS as f64 {
        h *= 1.25;
    }
    let nx = ((u1 - u0) / h).ceil() as usize;
    let ny = ((v1 - v0) / h).ceil() as usize;
    let mut g = Grid {
        u0,
        v0,
        h,
        nx,
        ny,
        z: vec![f32::NEG_INFINITY; nx * ny],
    };
    let steps = 64usize;
    for iy in 0..ny {
        for ix in 0..nx {
            let (u, v) = g.center(ix, iy);
            let o = frame.world(DVec3::new(u, v, 0.0));
            if let Some((t0, t1)) = stock.sample_column_interval(o, frame.z, s_lo.z, s_hi.z, steps)
            {
                g.z[iy * nx + ix] = t0.max(t1) as f32;
            }
        }
    }
    let mut approximate = false;
    for p in priors {
        if p.axis.normalize_or_zero().dot(frame.z) > 0.9999 {
            g.replay(frame, &p.path, p.radius);
        } else {
            approximate = true;
        }
    }
    if approximate {
        if let Some(c) = coarse {
            for iy in 0..ny {
                for ix in 0..nx {
                    let (u, v) = g.center(ix, iy);
                    if let Some(z) = c.sample_z_bilinear(u, v) {
                        let cell = &mut g.z[iy * nx + ix];
                        *cell = cell.min(z as f32);
                    }
                }
            }
        }
    }

    // Sliding window of lateral advance: (length, area, depth, end point).
    let window = (d / 6.0).max(4.0 * h);
    let sub = window / 4.0;
    let limit_ae = planned_ae * OVERLOAD_FACTOR + h;
    let slot_ae = SLOT_SHARE * d;
    let mut win: std::collections::VecDeque<(f64, f64, f64)> = Default::default();
    let mut rep = EngagementReport {
        tool_d: d,
        planned_ae,
        limit_ae,
        max_ae: 0.0,
        max_at: tp.points[0].position,
        max_ap: 0.0,
        median_ae: 0.0,
        over_len: 0.0,
        slot_len: 0.0,
        first_over_at: None,
        checked_len: 0.0,
        cell_mm: h,
        approximate,
    };
    let (mut acc_l, mut acc_a, mut acc_d) = (0.0, 0.0, 0.0_f64);
    let mut samples: Vec<(f64, f64)> = Vec::new();
    let mut chain = false;
    for w in tp.points.windows(2) {
        let (a, b) = (frame.local(w[0].position), frame.local(w[1].position));
        if w[1].motion != MotionType::Feed {
            chain = false;
            continue;
        }
        if !chain {
            // The tool stands here after its entry: that material is the entry's.
            g.cut(a, a, r, false);
            win.clear();
            (acc_l, acc_a, acc_d) = (0.0, 0.0, 0.0);
            chain = true;
        }
        let lat = (b.x - a.x).hypot(b.y - a.y);
        let n = (lat / sub).ceil().max(1.0) as usize;
        // Moves of an entry (helix / ramp incl. the helix's flat closing
        // turn, tagged by the generator) are judged by the entry guard.
        let entry = w[1].role == crate::cam::toolpath::MoveRole::Plunge;
        for k in 0..n {
            let pa = a + (b - a) * (k as f64 / n as f64);
            let pb = a + (b - a) * ((k + 1) as f64 / n as f64);
            let (area, depth) = g.cut(pa, pb, r, true);
            if entry || pb.z < pa.z - 1e-3 {
                // Descent: an entry, judged by the entry guard.
                win.clear();
                (acc_l, acc_a, acc_d) = (0.0, 0.0, 0.0);
                continue;
            }
            acc_l += lat / n as f64;
            acc_a += area;
            acc_d = acc_d.max(depth);
            if acc_l < sub {
                continue;
            }
            win.push_back((acc_l, acc_a, acc_d));
            let step_l = acc_l;
            (acc_l, acc_a, acc_d) = (0.0, 0.0, 0.0);
            while win.len() > 1 && win.iter().skip(1).map(|e| e.0).sum::<f64>() >= window {
                win.pop_front();
            }
            let wl: f64 = win.iter().map(|e| e.0).sum();
            if wl + 1e-9 < window {
                continue;
            }
            let ae = win.iter().map(|e| e.1).sum::<f64>() / wl;
            let ap = win.iter().map(|e| e.2).fold(0.0, f64::max);
            if ap > 0.0 {
                rep.checked_len += step_l;
                samples.push((ae.min(d), step_l));
            }
            let at = w[0].position + (w[1].position - w[0].position) * ((k + 1) as f64 / n as f64);
            if ae > rep.max_ae {
                (rep.max_ae, rep.max_at, rep.max_ap) = (ae.min(d), at, ap);
            }
            if planned_ae > 1e-6 && ae > limit_ae {
                rep.over_len += step_l;
                rep.first_over_at.get_or_insert(at);
            }
            if ae >= slot_ae {
                rep.slot_len += step_l;
                rep.first_over_at.get_or_insert(at);
            }
        }
    }
    samples.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut walked = 0.0;
    for (ae, l) in samples {
        walked += l;
        if walked >= rep.checked_len * 0.5 {
            rep.median_ae = ae;
            break;
        }
    }
    Some(rep)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cam::toolpath::ToolpathPoint;
    use crate::geometry::bounding_box::Aabb;
    use glam::dvec3;

    fn stock() -> StockBox {
        StockBox::from_aabb(
            Aabb {
                min: dvec3(0.0, 0.0, 0.0),
                max: dvec3(100.0, 60.0, 20.0),
            },
            0.0,
        )
    }

    fn line(y: f64, z: f64) -> Toolpath {
        let pts = vec![
            ToolpathPoint::xyz(dvec3(-10.0, y, z), MotionType::Rapid),
            ToolpathPoint::xyz(dvec3(110.0, y, z), MotionType::Feed),
        ];
        Toolpath::new(crate::scene::object_id::ToolpathId(1), "t", pts)
    }

    /// The flat closing turn of a helix entry runs all around in its own
    /// bore (φ 180°): it belongs to the entry (judged by the entry guard),
    /// not to the radial engagement of the cut.
    #[test]
    fn helix_closing_turn_is_no_full_slot() {
        let f = CutFrame::from_approach(DVec3::ZERO, DVec3::Z);
        let (cx, cy, hr) = (50.0, 30.0, 3.0);
        let turn = |z0: f64, z1: f64, role: crate::cam::toolpath::MoveRole| {
            (1..=48).map(move |k| {
                let a = k as f64 / 24.0 * std::f64::consts::TAU;
                let t = k as f64 / 48.0;
                ToolpathPoint::xyz(dvec3(cx + hr * a.cos(), cy + hr * a.sin(), z0 + (z1 - z0) * t), MotionType::Feed)
                    .with_role(role)
            })
        };
        let build = |role| {
            let mut pts = vec![ToolpathPoint::xyz(dvec3(cx + hr, cy, 21.0), MotionType::Rapid)];
            pts.extend(turn(20.0, 19.4, crate::cam::toolpath::MoveRole::Plunge));
            pts.extend(turn(19.4, 19.4, role));
            Toolpath::new(crate::scene::object_id::ToolpathId(1), "h", pts)
        };
        let tagged = measure(&build(crate::cam::toolpath::MoveRole::Plunge), &f, &stock(), &[], None, 6.0, 3.0).unwrap();
        assert_eq!(tagged.slot_len, 0.0, "{tagged:?}");
        // Untagged, the same turn is measured as the full slot it is.
        let cut = measure(&build(crate::cam::toolpath::MoveRole::Unspecified), &f, &stock(), &[], None, 6.0, 3.0).unwrap();
        assert!(cut.slot_len > 0.0, "{cut:?}");
    }

    /// The adaptive core cuts the area per distance ≈ factor · Dc, i.e. its
    /// step-over factor is a share of the diameter.
    #[test]
    fn adaptive_engagement_is_factor_times_diameter() {
        use crate::cam::toolpath_gen::adaptive as ad;
        let f = CutFrame::from_approach(DVec3::ZERO, DVec3::Z);
        let s = stock();
        let rect = vec![(0.0, 0.0), (100.0, 0.0), (100.0, 60.0), (0.0, 60.0)];
        for factor in [0.2, 0.4] {
            let p = ad::AdaptiveParams {
                tool_diameter: 6.0,
                helix_ramp_diameter: 4.0,
                step_over_factor: factor,
                tolerance: 0.1,
                stock_to_leave: 0.0,
                force_inside_out: true,
                finishing_profile: false,
                keep_tool_down_ratio: 3.0,
                op_type: 0,
                use_entry_hint: false,
                entry_hint_x: 0.0,
                entry_hint_y: 0.0,
            };
            let out = ad::run(&p, &[rect.clone()], &[rect.clone()]).unwrap();
            let mut pts = Vec::new();
            for r in &out {
                // Helix hole (Ø helix + tool) is cleared before the first cut.
                for k in 0..=72 {
                    let a = k as f64 / 72.0 * std::f64::consts::TAU;
                    let m = if k == 0 {
                        MotionType::Rapid
                    } else {
                        MotionType::Feed
                    };
                    pts.push(ToolpathPoint::xyz(
                        dvec3(r.helix_x + 2.0 * a.cos(), r.helix_y + 2.0 * a.sin(), 18.0),
                        m,
                    ));
                }
                for path in &r.paths {
                    for (i, c) in path.xy.chunks(2).enumerate() {
                        let m = if i == 0 || path.motion != ad::MT_CUTTING {
                            MotionType::Rapid
                        } else {
                            MotionType::Feed
                        };
                        pts.push(ToolpathPoint::xyz(dvec3(c[0], c[1], 18.0), m));
                    }
                }
            }
            let tp = Toolpath::new(crate::scene::object_id::ToolpathId(1), "a", pts);
            let r = measure(&tp, &f, &s, &[], None, 3.0, factor * 6.0).unwrap();
            eprintln!(
                "factor {factor}: median ae {:.2} max {:.2} over {:.0}/{:.0}",
                r.median_ae, r.max_ae, r.over_len, r.checked_len
            );
            assert!(
                (r.median_ae - factor * 6.0).abs() < 0.2 * factor * 6.0 + 0.2,
                "{r:?}"
            );
        }
    }

    /// The own adaptive core, measured by this check: a 100 × 60 pocket
    /// with Ø12 at ae 1.2 (helix entry, finishing ring) — no overload.
    #[test]
    fn rust_core_pocket_is_within_the_engagement_limit() {
        use crate::cam::toolpath_gen::adaptive as ad;
        let f = CutFrame::from_approach(DVec3::ZERO, DVec3::Z);
        let s = stock();
        let rect = vec![(0.0, 0.0), (100.0, 0.0), (100.0, 60.0), (0.0, 60.0)];
        let p = ad::AdaptiveParams { tool_diameter: 12.0, helix_ramp_diameter: 7.2, step_over_factor: 0.1, tolerance: 0.1, stock_to_leave: 0.0, force_inside_out: true, finishing_profile: true, keep_tool_down_ratio: 3.0, op_type: 0, use_entry_hint: false, entry_hint_x: 0.0, entry_hint_y: 0.0 };
        let out = crate::cam::toolpath_gen::adaptive_core::run(&p, &[rect.clone()], &[rect.clone()]).unwrap();
        let mut pts = Vec::new();
        for r in &out {
            for k in 0..=72 {
                let a = k as f64 / 72.0 * std::f64::consts::TAU;
                let m = if k == 0 { MotionType::Rapid } else { MotionType::Feed };
                pts.push(ToolpathPoint::xyz(dvec3(r.helix_x + 3.6 * a.cos(), r.helix_y + 3.6 * a.sin(), 18.0), m).with_role(crate::cam::toolpath::MoveRole::Plunge));
            }
            for path in &r.paths {
                for (i, c) in path.xy.chunks(2).enumerate() {
                    let m = if (i == 0 && path.motion == ad::MT_LINK_NOT_CLEAR) || path.motion == ad::MT_LINK_NOT_CLEAR { MotionType::Rapid } else { MotionType::Feed };
                    pts.push(ToolpathPoint::xyz(dvec3(c[0], c[1], 18.0), m));
                }
            }
        }
        let tp = Toolpath::new(crate::scene::object_id::ToolpathId(1), "a", pts);
        let r = measure(&tp, &f, &s, &[], None, 6.0, 1.2).unwrap();
        assert!(r.over_len == 0.0 && (r.median_ae - 1.2).abs() < 0.25, "{r:?}");
    }

    #[test]
    fn side_cut_and_slot_angles() {
        let f = CutFrame::from_approach(DVec3::ZERO, DVec3::Z);
        let s = stock();
        // Ø12 centred 3 mm outside the edge y = 60: ae = 3 → φ = 60°.
        let r = measure(&line(63.0, 18.0), &f, &s, &[], None, 6.0, 3.0).unwrap();
        assert!((r.max_ae - 3.0).abs() < 0.3, "ae {}", r.max_ae);
        assert!((angle_deg(r.max_ae, 12.0) - 60.0).abs() < 5.0);
        assert!(!r.overloaded(), "{r:?}");
        // Same planned ae, but a slot through the middle: 180°, warned.
        let r = measure(&line(30.0, 18.0), &f, &s, &[], None, 6.0, 3.0).unwrap();
        assert!(
            r.max_ae > 11.5 && r.overloaded() && r.slot_len > 90.0,
            "{r:?}"
        );
        let w = r.warnings_de(Some(0.05));
        assert_eq!(w.len(), 2, "{w:?}");
        assert!(
            w[0].contains("φ 180°") && w[0].contains("hex 0.0500"),
            "{w:?}"
        );
        // After a slot beside it (prior), the next pass at 3 mm offset has ae 3.
        let prior = PriorCut {
            path: line(30.0, 18.0),
            radius: 6.0,
            axis: DVec3::Z,
        };
        let r = measure(&line(33.0, 18.0), &f, &s, &[prior], None, 6.0, 3.0).unwrap();
        assert!((r.max_ae - 3.0).abs() < 0.3 && !r.overloaded(), "{r:?}");
    }
}


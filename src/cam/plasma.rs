//! Plasma cutting (accepted 2026-12-11): a plate cut out along its contours
//! with a plasma torch, written for LinuxCNC QtPlasmaC.
//!
//! - The contours are the plate's B-Rep cut at half its thickness (exact,
//!   splines included). A contour at even nesting depth is an outline, at odd
//!   depth a hole.
//! - Kerf: the path runs half the kerf beside the contour on the scrap side
//!   (outlines outside, holes inside). Outlines are cut clockwise, holes
//!   counter-clockwise — the part on the right of the torch, where the arc
//!   cuts square.
//! - The torch pierces in the scrap and runs onto the contour on a quarter
//!   arc (lead-in); outlines leave on a short arc (lead-out).
//! - Holes up to [`PlasmaSettings::hole_diameter`] are cut slower
//!   ([`PlasmaSettings::hole_speed_pct`]), without lead-out: the torch goes
//!   off where the circle closes and runs on [`PlasmaSettings::overcut`]
//!   with the torch off (over cut, no notch when the slug drops).
//! - Order: the deepest contours first — holes before the outline around
//!   them, so the part stays in the sheet until its last cut.
//!
//! In the path the torch is a flat tool of kerf diameter going through the
//! plate, so playback and simulation show the kerf. The QtPlasmaC writer
//! ([`qtplasmac_program`]) drops Z: the control probes the plate and sets
//! pierce and cut height from the material.

use crate::cam::toolpath::{MotionType, MoveRole, Toolpath, ToolpathPoint};
use glam::{DVec2, DVec3};
use serde::{Deserialize, Serialize};
use std::f64::consts::FRAC_PI_2;

/// What the machine does: mill or cut with a plasma torch.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum MachineProcess {
    #[default]
    Milling,
    Plasma,
}

impl MachineProcess {
    pub fn label(self) -> &'static str {
        match self {
            Self::Milling => t!("plasma.process_milling"),
            Self::Plasma => t!("plasma.process_plasma"),
        }
    }
    /// On the process tile.
    pub fn label_short(self) -> &'static str {
        match self {
            Self::Milling => t!("plasma.short_milling"),
            Self::Plasma => t!("plasma.short_plasma"),
        }
    }
}

/// One line of the cut chart: the values for a material and thickness.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PlasmaMaterial {
    pub name: String,
    /// Sheet thickness [mm].
    pub thickness: f64,
    /// Kerf width [mm].
    pub kerf: f64,
    /// Cut feed [mm/min].
    pub feed: f64,
    /// Pierce height [mm].
    pub pierce_height: f64,
    /// Pierce delay [s].
    pub pierce_delay: f64,
    /// Cut height [mm].
    pub cut_height: f64,
    /// Cut current [A] (0 = not given).
    #[serde(default)]
    pub amps: f64,
}

impl PlasmaMaterial {
    /// The example from the QtPlasmaC manual (magic comment): mild steel
    /// 5 mm at 40 A. Only a start — the torch's cut chart decides.
    pub fn example() -> Self {
        Self {
            name: t!("plasma.example_material").into(),
            thickness: 5.0,
            kerf: 1.0,
            feed: 3000.0,
            pierce_height: 3.1,
            pierce_delay: 0.1,
            cut_height: 0.75,
            amps: 40.0,
        }
    }
}

/// Plasma settings of the machine.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct PlasmaSettings {
    pub materials: Vec<PlasmaMaterial>,
    /// Material the plan cuts with (index into `materials`).
    pub active: usize,
    /// Lead-in arc radius [mm].
    pub lead_in: f64,
    /// Lead-out arc radius of outlines [mm]; 0 = none.
    pub lead_out: f64,
    /// Holes up to this Ø [mm] are cut as small holes (QtPlasmaC default 32).
    pub hole_diameter: f64,
    /// Feed of small holes [% of the cut feed] (QtPlasmaC default 60).
    pub hole_speed_pct: f64,
    /// Over cut of small holes with the torch off [mm] (QtPlasmaC default 4).
    pub overcut: f64,
    /// Torch body Ø and length (shield cap to the holder) [mm].
    #[serde(default = "default_torch_d")]
    pub torch_d: f64,
    #[serde(default = "default_torch_len")]
    pub torch_len: f64,
}

fn default_torch_d() -> f64 {
    32.0
}
fn default_torch_len() -> f64 {
    180.0
}

impl Default for PlasmaSettings {
    fn default() -> Self {
        Self {
            materials: vec![PlasmaMaterial::example()],
            active: 0,
            lead_in: 4.0,
            lead_out: 2.0,
            hole_diameter: 32.0,
            hole_speed_pct: 60.0,
            overcut: 4.0,
            torch_d: default_torch_d(),
            torch_len: default_torch_len(),
        }
    }
}

impl PlasmaSettings {
    pub fn material(&self) -> Option<&PlasmaMaterial> {
        self.materials.get(self.active).or(self.materials.first())
    }

    /// Tip of the torch path → nozzle: the arc through the sheet of the
    /// active material plus its cut height [mm].
    pub fn arc_length(&self) -> f64 {
        self.material().map_or(6.0, |m| m.thickness + m.cut_height) + THROUGH_MM
    }

    /// The torch as holder steps from the nozzle upwards: nozzle and shield
    /// cap (cones), the body, the clamp and the lifter of the height
    /// control above it.
    pub fn torch_segments(&self) -> Vec<crate::cam::tool::HolderSegment> {
        let seg = |height: f64, lower_diameter: f64, upper_diameter: f64| crate::cam::tool::HolderSegment {
            height,
            lower_diameter,
            upper_diameter,
        };
        let d = if self.torch_d.is_finite() && self.torch_d > 5.0 { self.torch_d } else { default_torch_d() };
        let len = if self.torch_len.is_finite() && self.torch_len > 40.0 { self.torch_len } else { default_torch_len() };
        vec![
            seg(8.0, d * 0.3, d * 0.6),
            seg(16.0, d * 0.6, d * 0.85),
            seg(len - 24.0, d, d),
            seg(50.0, d + 30.0, d + 30.0),
            seg(160.0, d + 14.0, d + 14.0),
        ]
    }
}

/// A closed contour of the plate (XY, closed: last = first), outline or hole.
#[derive(Debug, Clone)]
pub struct PlateContour {
    pub points: Vec<DVec2>,
    /// Nesting depth: even = outline, odd = hole.
    pub depth: usize,
}

impl PlateContour {
    pub fn is_hole(&self) -> bool {
        self.depth % 2 == 1
    }
    /// Ø of a hole: the larger side of its bounding box.
    fn size(&self) -> f64 {
        let (lo, hi) = bounds(&self.points);
        (hi - lo).max_element()
    }
}

/// One cut: pierce, then the torch on along `cut`, then off along `overcut`.
#[derive(Debug, Clone)]
pub struct PlasmaCut {
    pub pierce: DVec2,
    /// From the pierce point: lead-in, contour, lead-out.
    pub cut: Vec<DVec2>,
    /// Torch off, still moving (over cut of small holes).
    pub overcut: Vec<DVec2>,
    /// Feed [mm/min].
    pub feed: f64,
    #[cfg_attr(not(test), allow(dead_code))]
    pub hole: bool,
    /// A small hole (slower, THC off).
    #[cfg_attr(not(test), allow(dead_code))]
    pub small_hole: bool,
}

/// The contours of a plate from the polylines of its section at half
/// thickness: chained into closed loops, nesting depth from containment.
pub fn plate_contours(polylines: &[Vec<DVec2>]) -> Vec<PlateContour> {
    let loops = chain_loops(polylines, 0.05);
    let n = loops.len();
    let areas: Vec<f64> = loops.iter().map(|l| signed_area(l).abs()).collect();
    let depth: Vec<usize> = (0..n)
        .map(|i| {
            let p = loops[i][0];
            (0..n).filter(|&j| j != i && areas[j] > areas[i] && contains(&loops[j], p)).count()
        })
        .collect();
    loops.into_iter().zip(depth).map(|(points, depth)| PlateContour { points, depth }).collect()
}

/// Polylines chained end to end into closed loops (ends within `tol`).
fn chain_loops(polylines: &[Vec<DVec2>], tol: f64) -> Vec<Vec<DVec2>> {
    let mut open: Vec<Vec<DVec2>> = Vec::new();
    let mut loops = Vec::new();
    for p in polylines.iter().filter(|p| p.len() >= 2) {
        if p.len() >= 4 && p[0].distance(*p.last().unwrap()) <= tol {
            let mut l = p.clone();
            *l.last_mut().unwrap() = l[0];
            loops.push(l);
        } else {
            open.push(p.clone());
        }
    }
    while let Some(mut chain) = open.pop() {
        loop {
            if chain.len() >= 4 && chain[0].distance(*chain.last().unwrap()) <= tol {
                *chain.last_mut().unwrap() = chain[0];
                loops.push(chain);
                break;
            }
            let tip = *chain.last().unwrap();
            let Some((k, rev)) = open.iter().enumerate().find_map(|(k, q)| {
                if q[0].distance(tip) <= tol {
                    Some((k, false))
                } else if q.last().unwrap().distance(tip) <= tol {
                    Some((k, true))
                } else {
                    None
                }
            }) else {
                break; // open chain: no contour
            };
            let mut q = open.swap_remove(k);
            if rev {
                q.reverse();
            }
            chain.extend(q.into_iter().skip(1));
        }
    }
    loops
}

/// The cuts for the contours: kerf, direction, leads, small holes, order.
/// Returns the cuts and notes (contours that could not be cut).
pub fn plan_cuts(contours: &[PlateContour], s: &PlasmaSettings, m: &PlasmaMaterial) -> (Vec<PlasmaCut>, Vec<String>) {
    let mut notes = Vec::new();
    let half = m.kerf * 0.5;
    let mut order: Vec<&PlateContour> = contours.iter().collect();
    // Deepest first; within a depth, larger depth before … then by position.
    order.sort_by(|a, b| b.depth.cmp(&a.depth));
    let mut cuts = Vec::new();
    let mut here = DVec2::ZERO;
    let mut i = 0;
    while i < order.len() {
        let d = order[i].depth;
        let mut group: Vec<&PlateContour> = order[i..].iter().take_while(|c| c.depth == d).copied().collect();
        i += group.len();
        // Nearest next contour from the last pierce.
        while !group.is_empty() {
            let k = (0..group.len())
                .min_by(|&a, &b| dist_to(&group[a].points, here).total_cmp(&dist_to(&group[b].points, here)))
                .unwrap();
            let c = group.swap_remove(k);
            match plan_one(c, s, m, half) {
                Ok(cut) => {
                    here = cut.pierce;
                    cuts.push(cut);
                }
                Err(e) => notes.push(e),
            }
        }
    }
    (cuts, notes)
}

fn plan_one(c: &PlateContour, s: &PlasmaSettings, m: &PlasmaMaterial, half: f64) -> Result<PlasmaCut, String> {
    let hole = c.is_hole();
    let size = c.size();
    // CCW ring: outlines grow by half the kerf, holes shrink.
    let mut ring: Vec<(f64, f64)> = c.points[..c.points.len() - 1].iter().map(|p| (p.x, p.y)).collect();
    if signed_area_xy(&ring) < 0.0 {
        ring.reverse();
    }
    let delta = if hole { -half } else { half };
    let rings = crate::cam::toolpath_gen::adaptive::offset(&[ring], delta, true);
    let Some(mut path) = rings
        .into_iter()
        .max_by(|a, b| signed_area_xy(a).abs().total_cmp(&signed_area_xy(b).abs()))
        .filter(|r| r.len() >= 3)
        .map(|r| r.into_iter().map(|(x, y)| DVec2::new(x, y)).collect::<Vec<_>>())
    else {
        return Err(t!("plasma.hole_too_small", d = format!("{size:.2}"), kerf = format!("{:.2}", m.kerf)).into());
    };
    // Outlines clockwise, holes counter-clockwise: scrap on the left.
    let ccw = signed_area(&path) > 0.0;
    if hole != ccw {
        path.reverse();
    }
    // Start: middle of the longest segment (lead-in on a straight piece).
    let n = path.len();
    let k = (0..n).max_by(|&a, &b| path[a].distance(path[(a + 1) % n]).total_cmp(&path[b].distance(path[(b + 1) % n]))).unwrap();
    let start = (path[k] + path[(k + 1) % n]) * 0.5;
    let mut contour = vec![start];
    contour.extend((1..=n).map(|j| path[(k + j) % n]));
    contour.push(start);
    contour.dedup_by(|a, b| a.distance(*b) < 1e-9);

    let tangent = (contour[1] - start).normalize_or_zero();
    let small = hole && size <= s.hole_diameter + 1e-9 && is_round(&c.points);
    // Lead-in radius: in a hole the pierce point must stay well inside it.
    let poly = &contour;
    let mut r = s.lead_in.max(0.0);
    if hole {
        r = r.min(size * 0.25);
        while r > 0.2 && !lead_in_fits(poly, start, tangent, r, m.kerf) {
            r *= 0.7;
        }
        if r <= 0.2 {
            r = 0.0;
        }
    }
    let lead_in = if r > 0.0 { quarter_arc_in(start, tangent, r) } else { vec![start] };
    let pierce = lead_in[0];
    let mut cut: Vec<DVec2> = lead_in;
    cut.extend(contour.iter().skip(1));
    let mut overcut = Vec::new();
    if small {
        overcut = along(&contour, s.overcut.max(0.0).min(perimeter(&contour) * 0.5));
    } else if s.lead_out > 0.0 {
        let end_t = (start - contour[contour.len() - 2]).normalize_or_zero();
        cut.extend(quarter_arc_out(start, end_t, if hole { s.lead_out.min(size * 0.25) } else { s.lead_out }).into_iter().skip(1));
    }
    let feed = if small { m.feed * s.hole_speed_pct.clamp(10.0, 100.0) / 100.0 } else { m.feed };
    Ok(PlasmaCut { pierce, cut, overcut, feed, hole, small_hole: small })
}

/// A round hole: every point within 3 % of the mean distance from the centre.
fn is_round(p: &[DVec2]) -> bool {
    let c = p.iter().copied().sum::<DVec2>() / p.len() as f64;
    let r: Vec<f64> = p.iter().map(|q| q.distance(c)).collect();
    let mean = r.iter().sum::<f64>() / r.len() as f64;
    p.len() >= 8 && r.iter().all(|x| (x - mean).abs() <= 0.03 * mean)
}

/// The pierce point of a lead-in arc lies inside the hole, kerf clear of its edge.
fn lead_in_fits(poly: &[DVec2], start: DVec2, t: DVec2, r: f64, kerf: f64) -> bool {
    let p = quarter_arc_in(start, t, r)[0];
    contains(poly, p) && dist_to(poly, p) >= kerf
}

/// Quarter arc of radius `r` on the left of the travel, ending at `start`
/// heading along `t` (lead-in from the scrap side).
fn quarter_arc_in(start: DVec2, t: DVec2, r: f64) -> Vec<DVec2> {
    let left = t.perp();
    let c = start + left * r;
    // A left turn about `c` (counter-clockwise): a quarter back from `start`
    // is `c − t·r`, behind the start on the scrap side.
    let v0 = start - c;
    (0..=8)
        .map(|i| {
            let a = FRAC_PI_2 * (1.0 - i as f64 / 8.0);
            c + DVec2::from_angle(-a).rotate(v0)
        })
        .collect()
}

/// Quarter arc leaving `start` along `t`, turning to the left (into the scrap).
fn quarter_arc_out(start: DVec2, t: DVec2, r: f64) -> Vec<DVec2> {
    let left = t.perp();
    let c = start + left * r;
    let v0 = start - c;
    (0..=8).map(|i| c + DVec2::from_angle(FRAC_PI_2 * i as f64 / 8.0).rotate(v0)).collect()
}

/// The first `len` of the closed path from its start.
fn along(path: &[DVec2], len: f64) -> Vec<DVec2> {
    let mut out = vec![path[0]];
    let mut left = len;
    for w in path.windows(2) {
        let d = w[0].distance(w[1]);
        if d >= left {
            out.push(w[0] + (w[1] - w[0]) * (left / d.max(1e-12)));
            break;
        }
        out.push(w[1]);
        left -= d;
    }
    out
}

fn perimeter(p: &[DVec2]) -> f64 {
    p.windows(2).map(|w| w[0].distance(w[1])).sum()
}

fn bounds(p: &[DVec2]) -> (DVec2, DVec2) {
    p.iter().fold((DVec2::splat(f64::INFINITY), DVec2::splat(f64::NEG_INFINITY)), |(lo, hi), q| (lo.min(*q), hi.max(*q)))
}

fn signed_area(p: &[DVec2]) -> f64 {
    let n = p.len();
    (0..n).map(|i| p[i].perp_dot(p[(i + 1) % n])).sum::<f64>() * 0.5
}

fn signed_area_xy(p: &[(f64, f64)]) -> f64 {
    let n = p.len();
    (0..n).map(|i| p[i].0 * p[(i + 1) % n].1 - p[(i + 1) % n].0 * p[i].1).sum::<f64>() * 0.5
}

fn contains(poly: &[DVec2], p: DVec2) -> bool {
    let mut inside = false;
    let n = poly.len();
    for i in 0..n {
        let (a, b) = (poly[i], poly[(i + 1) % n]);
        if (a.y > p.y) != (b.y > p.y) && p.x < a.x + (p.y - a.y) / (b.y - a.y) * (b.x - a.x) {
            inside = !inside;
        }
    }
    inside
}

fn dist_to(poly: &[DVec2], p: DVec2) -> f64 {
    poly.windows(2)
        .map(|w| {
            let d = w[1] - w[0];
            let t = ((p - w[0]).dot(d) / d.length_squared().max(1e-18)).clamp(0.0, 1.0);
            p.distance(w[0] + d * t)
        })
        .fold(f64::INFINITY, f64::min)
}

/// Heights of the path in the part frame.
#[derive(Debug, Clone, Copy)]
pub struct PlasmaHeights {
    /// Plate top [mm].
    #[allow(dead_code)]
    pub top: f64,
    /// The torch "tip" while cutting: below the plate underside, so the
    /// simulation cuts through.
    pub cut_z: f64,
    /// Travel height.
    pub clearance: f64,
}

/// The cuts as a toolpath: the torch a flat tool of kerf Ø through the plate.
/// Roles: `Plunge` = pierce (torch on at its end), `Cut` = torch on,
/// `Link` = over cut with the torch off, `Retract` = up (torch off).
pub fn cuts_toolpath(id: crate::scene::object_id::ToolpathId, name: &str, cuts: &[PlasmaCut], h: PlasmaHeights) -> Toolpath {
    let mut pts = Vec::new();
    let at = |p: DVec2, z: f64| DVec3::new(p.x, p.y, z);
    for c in cuts {
        pts.push(ToolpathPoint::xyz(at(c.pierce, h.clearance), MotionType::Rapid).with_role(MoveRole::RapidTraverse));
        pts.push(ToolpathPoint::xyz(at(c.pierce, h.cut_z), MotionType::Feed).with_role(MoveRole::Plunge).with_rates(Some(c.feed), None));
        for p in c.cut.iter().skip(1) {
            pts.push(ToolpathPoint::xyz(at(*p, h.cut_z), MotionType::Feed).with_role(MoveRole::Cut).with_rates(Some(c.feed), None));
        }
        for p in c.overcut.iter().skip(1) {
            pts.push(ToolpathPoint::xyz(at(*p, h.cut_z), MotionType::Feed).with_role(MoveRole::Link).with_rates(Some(c.feed), None));
        }
        let last = c.overcut.last().or(c.cut.last()).copied().unwrap_or(c.pierce);
        pts.push(ToolpathPoint::xyz(at(last, h.clearance), MotionType::Rapid).with_role(MoveRole::Retract));
    }
    Toolpath::new(id, name, pts)
}

/// The program for QtPlasmaC from plasma toolpaths (world points, written
/// in the program frame by `to_program`): no Z, torch on at each pierce,
/// small holes with reduced velocity and THC off, the material as a magic
/// comment.
pub fn qtplasmac_program(paths: &[&Toolpath], m: &PlasmaMaterial, to_program: impl Fn(DVec3) -> DVec3, title: &str) -> String {
    let mut o = String::new();
    let f = |v: f64| format!("{v:.3}");
    let xy = |p: DVec3| {
        let q = to_program(p);
        format!("X{} Y{}", f(q.x), f(q.y))
    };
    o += &format!("({})\n", sanitize(title));
    o += &format!("(cam-develop Plasma · QtPlasmaC · {})\n", sanitize(&m.name));
    o += &format!(
        "(o=0, nu=1000000, na={}, ph={}, pd={}, ch={}, fr={}, kw={}{})\n",
        sanitize(&m.name).replace(',', " "),
        f(m.pierce_height),
        f(m.pierce_delay),
        f(m.cut_height),
        f(m.feed),
        f(m.kerf),
        if m.amps > 0.0 { format!(", ca={}", f(m.amps)) } else { String::new() }
    );
    o += "G21 G40 G49 G64 P0.1 G80 G90 G92.1 G94 G97\n";
    o += "M68 E3 Q0\n";
    o += "F#<_hal[plasmac.cut-feed-rate]>\n";
    let mut torch = false;
    let mut slow = false;
    let pts: Vec<&ToolpathPoint> = paths.iter().flat_map(|tp| tp.points.iter()).collect();
    for (i, p) in pts.iter().enumerate() {
        match p.role {
            MoveRole::Plunge => {
                // Pierce here: velocity of the cut that follows.
                let pct = p.feed_rate.map(|fr| (fr / m.feed * 100.0).round()).unwrap_or(100.0);
                let want_slow = pct < 99.5;
                if want_slow && !slow {
                    o += &format!("M67 E3 Q{pct:.0}\nM62 P2\n");
                    slow = true;
                } else if !want_slow && slow {
                    o += "M67 E3 Q0\nM63 P2\n";
                    slow = false;
                }
                o += "M3 $0 S1\n";
                torch = true;
            }
            MoveRole::Cut => o += &format!("G1 {}\n", xy(p.position)),
            MoveRole::Link => {
                if torch {
                    o += "M5 $0\n";
                    torch = false;
                }
                o += &format!("G1 {}\n", xy(p.position));
            }
            MoveRole::Retract => {
                if torch {
                    o += "M5 $0\n";
                    torch = false;
                }
            }
            _ if p.motion == MotionType::Rapid => {
                let same = i > 0 && pts[i - 1].position.truncate().distance(p.position.truncate()) < 1e-9;
                if !same {
                    o += &format!("G0 {}\n", xy(p.position));
                }
            }
            _ => o += &format!("G1 {}\n", xy(p.position)),
        }
    }
    if torch {
        o += "M5 $0\n";
    }
    if slow {
        o += "M63 P2\n";
    }
    o += "M68 E3 Q0\nM5 $-1\nM2\n";
    o
}

fn sanitize(s: &str) -> String {
    s.chars().map(|c| if c == '(' || c == ')' || c.is_control() { ' ' } else { c }).collect()
}

/// Below the plate underside the torch "tip" runs in the path [mm]: the
/// simulation cuts through.
pub const THROUGH_MM: f64 = 0.2;

/// The plasma path of an operation: the plate from its B-Rep, the kerf the
/// torch's Ø, the rest from the machine's plasma settings.
pub fn job_toolpath(job: &crate::cam::toolpath_job::ToolpathJobSpec, id: crate::scene::object_id::ToolpathId) -> Result<Toolpath, String> {
    let s = job.plasma.clone().unwrap_or_default();
    let mut m = s.material().cloned().unwrap_or_else(PlasmaMaterial::example);
    if job.tool.diameter > 0.0 {
        m.kerf = job.tool.diameter;
    }
    if job.feed_rate > 0.0 {
        m.feed = job.feed_rate;
    }
    let brep = job.brep_path.as_ref().ok_or_else(|| t!("plasma.no_brep").to_string())?;
    let (lo, hi) = crate::cad::occt_cyl::brep_certified_aabb(brep).ok_or_else(|| t!("plasma.no_brep").to_string())?;
    let polys = section_polylines(brep, (lo.z + hi.z) * 0.5)?;
    let contours = plate_contours(&polys);
    if contours.is_empty() {
        return Err(t!("plasma.no_contour").into());
    }
    let (cuts, notes) = plan_cuts(&contours, &s, &m);
    if cuts.is_empty() {
        return Err(notes.first().cloned().unwrap_or_else(|| t!("plasma.no_contour").into()));
    }
    let top = job.stock_aabb.map(|b| b.max.z).unwrap_or(hi.z).max(hi.z);
    let h = PlasmaHeights { top, cut_z: lo.z - THROUGH_MM, clearance: top + job.clearance.max(1.0) };
    let mut tp = cuts_toolpath(id, &format!("{} · {}", t!("operations.kind.plasma"), m.name), &cuts, h);
    tp.notes = notes;
    let thick = hi.z - lo.z;
    if (thick - m.thickness).abs() > 0.3 {
        tp.notes.push(t!("plasma.thickness_differs", part = format!("{thick:.2}"), mat = format!("{:.2}", m.thickness), name = m.name.clone()).into());
    }
    Ok(tp)
}

/// The section polylines of a B-Rep at height `z` (XY).
pub fn section_polylines(brep: &std::path::Path, z: f64) -> Result<Vec<Vec<DVec2>>, String> {
    let polys = crate::cad::occt_cyl::brep_plane_section(brep, DVec3::new(0.0, 0.0, z), DVec3::Z, 0.01)
        .map_err(|e| format!("{e:?}"))?;
    Ok(polys.into_iter().map(|p| p.points.iter().map(|q| q.truncate()).collect()).collect())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Vec<DVec2> {
        vec![DVec2::new(x0, y0), DVec2::new(x1, y0), DVec2::new(x1, y1), DVec2::new(x0, y1), DVec2::new(x0, y0)]
    }
    fn circle(c: DVec2, r: f64) -> Vec<DVec2> {
        (0..=72).map(|i| c + r * DVec2::from_angle(i as f64 * 5f64.to_radians())).collect()
    }
    fn plate() -> Vec<PlateContour> {
        // Outline split into two polylines (as a section delivers edges).
        let o = rect(0.0, 0.0, 120.0, 80.0);
        let polys = vec![o[..3].to_vec(), o[2..].to_vec(), circle(DVec2::new(30.0, 40.0), 5.0), rect(70.0, 25.0, 100.0, 55.0)];
        plate_contours(&polys)
    }

    #[test]
    fn contours_are_chained_and_nested() {
        let c = plate();
        assert_eq!(c.len(), 3);
        assert_eq!(c.iter().filter(|c| c.is_hole()).count(), 2);
    }

    #[test]
    fn holes_first_kerf_outside_and_inside_directions_and_leads() {
        let s = PlasmaSettings::default();
        let m = PlasmaMaterial::example();
        let (cuts, notes) = plan_cuts(&plate(), &s, &m);
        assert!(notes.is_empty(), "{notes:?}");
        assert_eq!(cuts.len(), 3);
        assert!(cuts[0].hole && cuts[1].hole && !cuts[2].hole, "holes before the outline");
        // Ø10 hole: small (slower, over cut, no lead-out), path 0.5 inside.
        let small = cuts.iter().find(|c| c.small_hole).unwrap();
        assert!((small.feed - 1800.0).abs() < 1e-9);
        assert!(!small.overcut.is_empty());
        let r = small.cut[9..].iter().map(|p| p.distance(DVec2::new(30.0, 40.0))).fold(0.0, f64::max);
        assert!((r - 4.5).abs() < 0.02, "hole path radius {r}");
        // The 30×30 cut-out is a hole but not round: full feed, lead-out.
        assert_eq!(cuts.iter().filter(|c| c.small_hole).count(), 1);
        let square = cuts.iter().find(|c| c.hole && !c.small_hole).unwrap();
        assert!(square.overcut.is_empty() && (square.feed - 3000.0).abs() < 1e-9);
        // Outline: 0.5 outside, clockwise, pierce outside the part.
        let outer = &cuts[2];
        let ring = &outer.cut[9..outer.cut.len() - 8];
        assert!(signed_area(ring) < 0.0, "outline clockwise");
        let (lo, hi) = bounds(ring);
        assert!((lo - DVec2::splat(-0.5)).abs().max_element() < 1e-6 && (hi - DVec2::new(120.5, 80.5)).abs().max_element() < 1e-6, "{lo} {hi}");
        let p = outer.pierce;
        assert!(p.x < 0.0 || p.y < 0.0 || p.x > 120.0 || p.y > 80.0, "pierce in the scrap: {p}");
        // Holes counter-clockwise, pierce inside the hole.
        for h in cuts.iter().filter(|c| c.hole) {
            assert!(signed_area(&h.cut[9..]) > 0.0 || h.cut.len() < 12);
        }
        assert!(small.pierce.distance(DVec2::new(30.0, 40.0)) < 4.5 - 1.0);
    }

    #[test]
    fn program_has_no_z_torch_per_cut_and_slow_holes() {
        let s = PlasmaSettings::default();
        let m = PlasmaMaterial::example();
        let (cuts, _) = plan_cuts(&plate(), &s, &m);
        let tp = cuts_toolpath(crate::scene::object_id::ToolpathId(1), "Plasma", &cuts, PlasmaHeights { top: 5.0, cut_z: -0.5, clearance: 15.0 });
        let g = qtplasmac_program(&[&tp], &m, |p| p, "Test");
        assert!(!g.contains('Z'), "{g}");
        assert_eq!(g.matches("M3 $0 S1").count(), 3);
        assert_eq!(g.matches("M5 $0\n").count(), 3);
        assert!(g.contains("M67 E3 Q60\nM62 P2\nM3 $0 S1"), "{g}");
        assert!(g.contains("M67 E3 Q0\nM63 P2\nM3 $0 S1"), "back to full speed: {g}");
        assert!(g.contains("(o=0, nu=1000000"));
        assert!(g.trim_end().ends_with("M2"));
        // Torch off before the over cut of a small hole.
        let off = g.find("M5 $0").unwrap();
        assert!(g[off..].lines().nth(1).unwrap().starts_with("G1 "), "over cut after torch off");
    }

    #[test]
    fn hole_smaller_than_the_kerf_is_reported() {
        let polys = vec![rect(0.0, 0.0, 50.0, 50.0), circle(DVec2::new(25.0, 25.0), 0.4)];
        let (cuts, notes) = plan_cuts(&plate_contours(&polys), &PlasmaSettings::default(), &PlasmaMaterial::example());
        assert_eq!(cuts.len(), 1);
        assert_eq!(notes.len(), 1);
    }
}

//! Rohrende fräsen (4-axis simultaneous, 2026-12-30): the free end of a
//! round tube — straight, mitred or of any shape — cut off the raw tube with
//! an end mill standing radial, the tube turning under it.
//!
//! The end's edge is read from the B-Rep at several radii through the wall
//! ([`TubeEdge`]). The cutter's centre runs beyond it in the scrap, as near
//! as the cutter may come without touching the part at any of these radii: a
//! radial cutter cannot make an end that slants through the wall, so a little
//! stays there — the tube is nowhere shorter than drawn. Down in levels
//! through the wall, each entered by a ramp along the edge.

use crate::cam::toolpath::{MotionType, MoveRole, Toolpath, ToolpathPoint};
use crate::cam::wrap::{Emit, WrapCut, WrapError, WrapJob, cut_layer, rings_on_axis};
use crate::geometry::portable::PlaneLength;
use std::f64::consts::TAU;

/// The edge of a tube's end at one radius: once round, unrolled about the
/// axis of the feature ([`crate::cam::feature::WrapGeom`]).
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct TubeEdge {
    /// Distance from the axis [mm].
    pub radius: f64,
    /// (u along the axis, φ [rad]); the last point is the first a turn on.
    pub points: Vec<(f64, f64)>,
}

/// The tip goes this far below the inner wall [mm].
pub const THROUGH_MM: f64 = 0.3;
/// A wall thinner than this swings and tears under a cutter [mm].
pub const THIN_WALL_MM: f64 = 1.5;
/// The cutter keeps this far from the jaws [mm].
const JAW_GAP_MM: f64 = 2.0;
/// Pitch the edge and the stations round the tube are taken at [mm].
const PITCH_MM: f64 = 0.05;
/// The centre line is thinned out by this much [mm].
const THIN_MM: f64 = 0.001;
/// The released path (rounded, thinned, chords) may come this much nearer [mm].
const NEAR_MM: f64 = 0.01;

/// Where the centre of one cutter runs. Outward: along the axis away from
/// the chuck; `psi`: round the tube so that the part lies on the right of a
/// cutter moving on (climb milling with a clockwise spindle).
#[derive(Debug, Clone)]
pub struct TubePlan {
    /// +1: outward is the direction of the job's axis.
    side: f64,
    /// Nearest outward place of the centre at evenly spaced `psi`.
    near: Vec<f64>,
    /// The centre line (psi, outward), the last point the first a turn on.
    line: Vec<(f64, f64)>,
    /// Distance of the tip from the axis at the last level [mm].
    pub floor: f64,
    /// What stays on the outer / inner edge beyond the drawn end [mm].
    pub left: (f64, f64),
}

impl TubePlan {
    /// `Err`: the end is not once round, the cutter does not fit or comes
    /// too near to the jaws.
    pub fn new(job: &WrapJob, tool_radius: f64) -> Result<Self, WrapError> {
        let r = tool_radius;
        let edges = &job.geom.tube_end;
        let (Some(inner), Some(outer)) = (edges.first(), edges.last()) else { return Err(WrapError::InvalidGeometry) };
        let (r_in, r_out) = (inner.radius, outer.radius);
        if !(r > 0.0 && r_in > 0.0 && r_out > r_in && r.is_finite() && r_out.is_finite()) {
            return Err(WrapError::InvalidGeometry);
        }
        let mut geom = job.geom.clone();
        geom.rings = edges.iter().map(|e| e.points.clone()).collect();
        let on_axis = rings_on_axis(&geom, &job.axis)?;
        let side = geom.axis_dir.dot(job.axis.dir).signum();
        // Every edge as points close together: (psi, outward).
        let mut fine: Vec<(f64, Vec<(f64, f64)>)> = Vec::with_capacity(edges.len());
        for (e, ring) in edges.iter().zip(&on_axis) {
            let (Some(a), Some(b)) = (ring.first(), ring.last()) else { return Err(WrapError::InvalidGeometry) };
            // Once round and closed; anything else is no end of a tube.
            if ring.iter().any(|p| !(p.0.is_finite() && p.1.is_finite())) || ((b.1 - a.1).abs() - TAU).abs() > 1e-3 || (b.0 - a.0).abs() > 0.1 {
                return Err(WrapError::InvalidGeometry);
            }
            let mut pts = Vec::new();
            for s in ring.windows(2) {
                let (p, q) = ((side * s[0].1, side * s[0].0), (side * s[1].1, side * s[1].0));
                let n = ((q.0 - p.0) * e.radius).plane_len(q.1 - p.1) / PITCH_MM;
                let n = n.ceil().max(1.0) as usize;
                pts.extend((0..n).map(|k| {
                    let t = k as f64 / n as f64;
                    (p.0 + t * (q.0 - p.0), p.1 + t * (q.1 - p.1))
                }));
            }
            fine.push((e.radius, pts));
        }
        let n = ((TAU * r_out / PITCH_MM).ceil() as usize).clamp(720, 40_000);
        let step = TAU / n as f64;
        // Stations a cutter centred there reaches the point (psi, ·) at `rho`
        // from: station, distance across the cutter.
        let reached = |psi: f64, rho: f64| {
            let wide = (r / rho).min(1.0).asin();
            let (a, b) = (((psi - wide) / step).ceil() as i64, ((psi + wide) / step).floor() as i64);
            (a..=b).filter_map(move |i| {
                let across = rho * (i as f64 * step - psi).sin();
                (across.abs() < r).then(|| (i.rem_euclid(n as i64) as usize, across))
            })
        };
        let mut near = vec![f64::NEG_INFINITY; n];
        for (rho, pts) in &fine {
            for (psi, at) in pts {
                for (i, across) in reached(*psi, *rho) {
                    near[i] = near[i].max(at + (r * r - across * across).sqrt());
                }
            }
        }
        if near.iter().any(|c| !c.is_finite()) {
            return Err(WrapError::InvalidGeometry);
        }
        // Where the line is steep (a step in the end) a chord between two
        // stations would cut its corner: the farther one counts for both.
        let steep = |i: usize| (near[(i + 1) % n] - near[i]).abs() > r_out * step;
        let line: Vec<f64> = (0..n)
            .map(|i| {
                let prev = (i + n - 1) % n;
                let mut c = near[i];
                if steep(i) {
                    c = c.max(near[(i + 1) % n]);
                }
                if steep(prev) {
                    c = c.max(near[prev]);
                }
                c
            })
            .collect();
        // Start where the most scrap stands beyond.
        let first = (0..n).min_by(|a, b| line[*a].total_cmp(&line[*b])).unwrap_or(0);
        let full: Vec<(f64, f64)> = (0..=n).map(|k| ((first + k) as f64 * step, line[(first + k) % n])).collect();
        let line = thinned(&full, r_out);
        let jaw = (job.geom.axis_point - job.axis.point).dot(job.axis.dir) * side;
        if line.iter().any(|p| p.1 - r < jaw + JAW_GAP_MM) {
            return Err(WrapError::InJaws);
        }
        // Along the axis the flank stands `r` beside the middle of the tube:
        // the inner wall lies lower there.
        let along = line.windows(2).map(|s| (s[1].1 - s[0].1).abs() / ((s[1].0 - s[0].0) * r_in).plane_len(s[1].1 - s[0].1).max(1e-12)).fold(0.0, f64::max);
        let floor = (r_in * r_in - (r * along).powi(2)).max(0.0).sqrt() - THROUGH_MM;
        if floor < 0.5 {
            return Err(WrapError::ToolTooWide);
        }
        let stays = |(rho, pts): &(f64, Vec<(f64, f64)>)| {
            pts.iter()
                .step_by(5)
                .map(|(psi, at)| reached(*psi, *rho).map(|(i, across)| (near[i] - at).plane_len(across) - r).fold(f64::INFINITY, f64::min).max(0.0))
                .fold(0.0, f64::max)
        };
        let left = (fine.last().map_or(0.0, stays), fine.first().map_or(0.0, stays));
        Ok(Self { side, near, line, floor, left })
    }

    /// The deepest tips at both ends of the way along the job's axis
    /// (place, distance from it), for the holder's room.
    pub fn tips(&self) -> Vec<(f64, f64)> {
        let (lo, hi) = self.line.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |a, p| (a.0.min(p.1), a.1.max(p.1)));
        vec![(self.side * lo, self.floor), (self.side * hi, self.floor)]
    }

    /// Outward place of the centre line at any `psi`.
    fn at(&self, psi: f64) -> f64 {
        let start = self.line[0].0;
        let x = start + (psi - start).rem_euclid(TAU);
        let i = self.line.partition_point(|p| p.0 <= x).clamp(1, self.line.len() - 1);
        let (a, b) = (self.line[i - 1], self.line[i]);
        a.1 + (b.1 - a.1) * ((x - a.0) / (b.0 - a.0).max(1e-12)).clamp(0.0, 1.0)
    }

    /// The centre line from `from` on to `to` > `from`, both included.
    fn stretch(&self, from: f64, to: f64) -> Vec<(f64, f64)> {
        let start = self.line[0].0;
        let mut out = vec![(from, self.at(from))];
        for k in ((from - start) / TAU).floor() as i64..=((to - start) / TAU).floor() as i64 {
            let on = |p: &(f64, f64)| (p.0 + k as f64 * TAU, p.1);
            out.extend(self.line[..self.line.len() - 1].iter().map(on).filter(|p| p.0 > from + 1e-9 && p.0 < to - 1e-9));
        }
        out.push((to, self.at(to)));
        out
    }

    /// Nearest outward place allowed at `psi` (the lower of two stations).
    fn nearest(&self, psi: f64) -> f64 {
        let n = self.near.len();
        let i = (psi.rem_euclid(TAU) / TAU * n as f64).floor() as usize % n;
        self.near[i].min(self.near[(i + 1) % n])
    }
}

/// `line` (psi, outward) without the points within [`THIN_MM`] of the chord.
fn thinned(line: &[(f64, f64)], radius: f64) -> Vec<(f64, f64)> {
    let mut keep = vec![false; line.len()];
    let last = line.len() - 1;
    (keep[0], keep[last]) = (true, true);
    let mut open = vec![(0, last)];
    while let Some((a, b)) = open.pop() {
        let (p, q) = (line[a], line[b]);
        let (dx, dy) = ((q.0 - p.0) * radius, q.1 - p.1);
        let len = dx.plane_len(dy).max(1e-12);
        let off = |i: usize| ((line[i].0 - p.0) * radius * dy - (line[i].1 - p.1) * dx).abs() / len;
        if let Some(i) = (a + 1..b).max_by(|i, j| off(*i).total_cmp(&off(*j))).filter(|i| off(*i) > THIN_MM) {
            keep[i] = true;
            open.extend([(a, i), (i, b)]);
        }
    }
    line.iter().zip(keep).filter(|k| k.1).map(|k| *k.0).collect()
}

/// The levels' distances from the axis, `top` first: the stock over the tube,
/// then the wall in two or more, none deeper than `stepdown`.
pub fn levels(top: f64, outer: f64, floor: f64, stepdown: f64) -> Vec<f64> {
    let mut out = vec![top];
    let mut down = |to: f64, least: f64| {
        let from = out[out.len() - 1];
        let n = ((from - to) / stepdown - 1e-6).ceil().max(least) as usize;
        out.extend((1..=n).map(|k| if k == n { to } else { from + (to - from) * k as f64 / n as f64 }));
    };
    if top > outer + 1e-6 {
        down(outer, 1.0);
    }
    down(floor, 2.0);
    out
}

/// The path: an endless axis turns one way only, ramping down along the
/// edge into each level and once round at its depth; with limits each level
/// goes round the other way than the one before.
pub fn tube_end_toolpath(job: &WrapJob, cut: &WrapCut, plan: &TubePlan) -> Result<Vec<ToolpathPoint>, WrapError> {
    let (top, floor) = (cut.top_radius.max(job.geom.outer_radius), plan.floor);
    if cut.stepdown <= 0.0 || !(top > floor) {
        return Err(WrapError::InvalidGeometry);
    }
    let level = levels(top, job.geom.outer_radius, floor, cut.stepdown);
    let n = level.len() - 1;
    let safe_r = top.max(cut.clear_radius) + cut.safe.max(1.0);
    let mut e = Emit { w: &job.axis, cut, out: Vec::new(), at: None };
    if let Some((from, _)) = cut.phi_window {
        // One turn from the lower end of the travel.
        let from = if plan.side > 0.0 { from } else { -from - TAU };
        let turn = plan.stretch(from, from + TAU);
        for k in 1..=n {
            let rho = level[k];
            let chain = turn.iter().map(|p| (plan.side * p.1, plan.side * p.0 * rho)).collect();
            cut_layer(&mut e, vec![chain], rho, level[k - 1], safe_r, false)?;
        }
    } else {
        let slope = cut.ramp_slope.clamp(0.01, 1.0);
        let mut psi = plan.line[0].0;
        let mut rho = top + 0.5;
        let (u, phi) = (plan.side * plan.line[0].1, plan.side * psi);
        e.traverse(u, phi, safe_r);
        e.move_to(u, phi, rho, true, MoveRole::Approach, 0.0);
        for k in 1..=n {
            // Down along the edge, no steeper than the cutter may.
            let to = level[k];
            let lead = ((rho - to) / slope / to).max(1e-3);
            let ramp = plan.stretch(psi, psi + lead);
            let from = rho;
            for p in &ramp[1..] {
                rho = from + (to - from) * (p.0 - psi) / lead;
                e.move_to(plan.side * p.1, plan.side * p.0, rho, false, MoveRole::Plunge, cut.plunge_feed);
            }
            psi += lead;
            rho = to;
            for p in &plan.stretch(psi, psi + TAU)[1..] {
                e.move_to(plan.side * p.1, plan.side * p.0, rho, false, MoveRole::Cut, cut.feed);
            }
            psi += TAU;
        }
    }
    if let Some((u, phi, _)) = e.at {
        e.push(u, phi, safe_r, true, MoveRole::RapidTraverse, 0.0);
    }
    Ok(e.out)
}

/// The cutter's flank keeps off the part all along `tp` (on top of
/// [`crate::cam::wrap::check_wrapped_path`]): every feed, also between its
/// points, stays on the scrap's side of the nearest place. `None`: passed.
pub fn check_tube_end(tp: &Toolpath, job: &WrapJob, plan: &TubePlan) -> Option<String> {
    let mut prev: Option<(f64, f64)> = None;
    for p in &tp.points {
        let (u, phi, _) = job.axis.cylindrical(p.position);
        let (psi, out) = (plan.side * phi, plan.side * u);
        if p.motion == MotionType::Feed {
            let (a, oa) = prev.unwrap_or((psi, out));
            let turn = (psi - a + 0.5 * TAU).rem_euclid(TAU) - 0.5 * TAU;
            let n = (turn.abs() * job.geom.outer_radius).plane_len(out - oa) / 0.1;
            let n = n.ceil().max(1.0) as usize;
            for k in 0..=n {
                let t = k as f64 / n as f64;
                // (NaN fails.)
                if !(oa + t * (out - oa) >= plan.nearest(a + t * turn) - NEAR_MM) {
                    let q = p.position;
                    return Some(t!("tube_end.check_part", at = format!("({:.2}, {:.2}, {:.2})", q.x, q.y, q.z)).into());
                }
            }
        }
        prev = Some((psi, out));
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cam::wrap::{WrapAxis, check_wrapped_path};
    use glam::DVec3;

    const R_OUT: f64 = 25.0;
    const R_IN: f64 = 24.5;

    /// A tube along +X, its end at `u(φ, ρ)`, jaws at u 0; `dir`: the axis
    /// the machine turns about.
    fn job(end: impl Fn(f64, f64) -> f64, dir: f64) -> WrapJob {
        let edge = |radius: f64| TubeEdge { radius, points: (0..=720).map(|i| i as f64 * TAU / 720.0).map(|f| (end(f, radius), f)).collect() };
        let geom = crate::cam::feature::WrapGeom {
            axis_point: DVec3::ZERO,
            axis_dir: DVec3::X,
            e1: DVec3::Z,
            floor_radius: R_IN - THROUGH_MM,
            outer_radius: R_OUT,
            full_round: true,
            rings: vec![vec![(60.0, 0.0), (160.0, 0.0), (160.0, TAU), (60.0, TAU)]],
            mantle: Some((false, true)),
            profile: None,
            flanks: false,
            flank_deg: None,
            tube_end: (0..5).map(|k| edge(R_IN + (R_OUT - R_IN) * k as f64 / 4.0)).collect(),
        };
        WrapJob {
            geom,
            axis: WrapAxis::new(DVec3::X * 7.0, DVec3::X * dir, DVec3::Z).unwrap(),
            stock_radius: R_OUT,
            limits_deg: None,
            material: None,
            stock_span: None,
            cleared: None,
            turned: None,
            room: None, bore: 0.0,
        }
    }

    fn cut(r: f64, window: Option<(f64, f64)>) -> WrapCut {
        WrapCut {
            tool_radius: r,
            stepover: r,
            stepdown: 0.3,
            top_radius: R_OUT,
            clear_radius: R_OUT,
            safe: 5.0,
            feed: 400.0,
            plunge_feed: 200.0,
            ramp_slope: 0.05,
            chord_tol: 0.002,
            phi_window: window,
        }
    }

    fn path(j: &WrapJob, r: f64, window: Option<(f64, f64)>) -> (Toolpath, TubePlan) {
        let plan = TubePlan::new(j, r).unwrap();
        let mut tp = Toolpath::new(crate::scene::object_id::ToolpathId(1), "t", tube_end_toolpath(j, &cut(r, window), &plan).unwrap());
        tp.rotary = Some(j.axis);
        (tp, plan)
    }

    fn mitre(f: f64, rho: f64) -> f64 {
        100.0 + rho * f.cos()
    }
    /// A step of 20 mm over a quarter of the tube.
    fn stepped(f: f64, _: f64) -> f64 {
        let d = f.to_degrees();
        100.0 - 20.0 * ((d - 90.0).clamp(0.0, 1.0) - (d - 180.0).clamp(0.0, 1.0))
    }

    /// A tongue of 60° standing out 20 mm.
    fn tongue(f: f64, _: f64) -> f64 {
        if (f.to_degrees() - 90.0).abs() < 30.0 { 100.0 } else { 80.0 }
    }

    /// Straight, mitred and stepped ends, the machine's axis either way,
    /// endless and with limits: the path passes the wrapped path's rules,
    /// nowhere takes the part (measured against the end itself, not the
    /// plan's own table), and goes once round at the last level.
    #[test]
    fn the_cutter_keeps_off_the_part_at_every_radius() {
        let ends: [(&str, fn(f64, f64) -> f64); 3] = [("straight", |_, _| 100.0), ("mitre", mitre), ("step", stepped)];
        for (name, end) in ends {
            for dir in [1.0, -1.0] {
                for limits in [None, Some((-180.0, 180.0)), Some((-30.0, 400.0))] {
                    let r = 3.0;
                    let mut j = job(end, dir);
                    j.limits_deg = limits;
                    let (tp, plan) = path(&j, r, crate::cam::wrap::phi_window_of_limits(limits));
                    let what = format!("{name} {dir} {limits:?}");
                    assert_eq!(check_wrapped_path(&tp, plan.floor, R_OUT, R_OUT, 0.3, 0.05), None, "{what}");
                    assert_eq!(check_tube_end(&tp, &j, &plan), None, "{what}");
                    if let Some((a, b)) = limits {
                        assert!(tp.points.iter().all(|p| p.rotary_deg.is_some_and(|d| d >= a - 1e-6 && d <= b + 1e-6)), "{what}");
                    }
                    let mut turned = 0.0;
                    let mut last: Option<f64> = None;
                    for p in tp.points.iter().filter(|p| p.motion == MotionType::Feed) {
                        let deg = p.rotary_deg.unwrap();
                        let c = p.position;
                        let up = DVec3::new(0.0, c.y, c.z).normalize();
                        let across = DVec3::X.cross(up);
                        for rho in [R_IN, 24.75, R_OUT] {
                            for k in -20..=20 {
                                let s = r * k as f64 / 20.0;
                                let q = up * (rho * rho - s * s).sqrt() + across * s;
                                let f = q.dot(DVec3::X.cross(DVec3::Z)).atan2(q.z).rem_euclid(TAU);
                                let flank = c.x - (r * r - s * s).sqrt();
                                assert!(flank > end(f, rho) - 0.02, "{what}: {flank} < {} at {f}", end(f, rho));
                            }
                        }
                        if ((c.y).plane_len(c.z) - plan.floor).abs() < 1e-3 {
                            turned += last.map_or(0.0, |l| (deg - l).abs());
                            last = Some(deg);
                        }
                    }
                    assert!(turned > 359.0, "{what}: {turned}");
                }
            }
        }
    }

    /// An endless axis never turns back, and the part is on the cutter's
    /// right (climb milling).
    #[test]
    fn an_endless_axis_turns_one_way() {
        for dir in [1.0, -1.0] {
            let j = job(mitre, dir);
            let (tp, _) = path(&j, 3.0, None);
            let feeds: Vec<_> = tp.points.iter().filter(|p| p.motion == MotionType::Feed).collect();
            for w in feeds.windows(2) {
                let (a, b) = (w[0].position, w[1].position);
                let up = DVec3::new(0.0, a.y, a.z).normalize();
                let on = (b - a).reject_from_normalized(DVec3::X);
                // Seen from outside (against `up`) the right of `on`.
                assert!(on.length() < 1e-9 || on.cross(up).x < 0.0, "{dir}: {a} {b}");
            }
        }
    }

    /// A straight end comes out as drawn; a mitre keeps what a radial cutter
    /// cannot reach, no more than the wall is thick.
    #[test]
    fn what_stays_is_known() {
        let p = TubePlan::new(&job(|_, _| 100.0, 1.0), 3.0).unwrap();
        assert!(p.left.0 < 0.01 && p.left.1 < 0.01, "{:?}", p.left);
        let p = TubePlan::new(&job(mitre, 1.0), 3.0).unwrap();
        assert!(p.left.0 > 0.2 && p.left.0 < 0.51 && p.left.1 > 0.2 && p.left.1 < 0.51, "{:?}", p.left);
    }

    /// Too near to the jaws, wider than the tube, an edge that is not once
    /// round: no path.
    #[test]
    fn wrong_cases_give_no_path() {
        assert_eq!(TubePlan::new(&job(|_, _| 4.0, 1.0), 3.0).err(), None);
        assert_eq!(TubePlan::new(&job(|_, _| 1.0, 1.0), 3.0).err(), Some(WrapError::InJaws));
        assert_eq!(TubePlan::new(&job(tongue, 1.0), 30.0).err(), Some(WrapError::ToolTooWide));
        let mut j = job(mitre, 1.0);
        j.geom.tube_end[2].points.truncate(500);
        assert_eq!(TubePlan::new(&j, 3.0).err(), Some(WrapError::InvalidGeometry));
        let mut j = job(mitre, 1.0);
        j.geom.tube_end.clear();
        assert_eq!(TubePlan::new(&j, 3.0).err(), Some(WrapError::InvalidGeometry));
    }

    /// The check finds a cutter moved into the part.
    #[test]
    fn a_path_moved_into_the_part_is_refused() {
        let j = job(mitre, 1.0);
        let (mut tp, plan) = path(&j, 3.0, None);
        for p in &mut tp.points {
            p.position.x -= 0.05;
        }
        assert!(check_tube_end(&tp, &j, &plan).is_some());
    }
}

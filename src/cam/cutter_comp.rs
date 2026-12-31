//! Cutter radius compensation at the control for the wear only (G41/G42 as
//! `G41.1` / `G42.1` of LinuxCNC): the path stays the checked tool centre
//! path; what the operator enters beside the machine shifts it square to the
//! finished edge by that much. 0 is the path as it was checked. Positive:
//! away from the part (it gets larger), negative: towards it.
//!
//! The export only adds lines round the released moves. Compensation goes on
//! with the rapid across to a cut and off before the next one: LinuxCNC
//! wants a straight move longer than the correction for it, and that move
//! lies above stock and fixtures. Which side it is, and that the shifted
//! path still exists for the largest correction either way, is read from the
//! released moves themselves; where it does not, there is no program.
//!
//! A Fanuc or Haas gets the same runs as `G41 D…` / `G42 D…`: the correction
//! is then the wear in the offset table of the control, the program holds no
//! value ([`for_table`]).

use crate::cam::toolpath::{MotionType, ToolpathPoint};
use glam::{DVec2, DVec3};

/// Largest correction per side [mm]: more is a typing error, or a job for a
/// new path.
pub const MAX_MM: f64 = 0.2;
/// How far the tool centre may lie from „one radius off the edge“ and still
/// finish it [mm].
const EDGE_TOL_MM: f64 = 0.02;
/// Name of the value in the program.
pub const PARAM: &str = "#<korrektur>";

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Side {
    /// Shifted to the left of the travel (`G41.1`).
    Left,
    Right,
}

impl Side {
    /// The line that switches it on. `D` is a diameter; a negative one
    /// changes the side (LinuxCNC, `convert_cutter_compensation_on`).
    pub fn line(self) -> String {
        format!("{} D[2*{PARAM}]", if self == Side::Left { "G41.1" } else { "G42.1" })
    }
}

/// The moves `from..to` (indices of the released moves) run compensated.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Run {
    pub from: usize,
    pub to: usize,
    pub side: Side,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Plan {
    /// Correction per side written into the program [mm].
    pub value: f64,
    pub runs: Vec<Run>,
}

/// The value line of the program.
pub fn value_line(v: f64) -> String {
    format!("{PARAM}={:.4}", v + 0.0)
}

/// `o900` is numbered through in a program of several operations.
pub const GUARD_LABEL: &str = "o900";

pub fn guard_condition() -> String {
    format!(" if [ABS[{PARAM}] GT {MAX_MM:.4}]")
}

/// Value and guard at the start of the operation: out of range the program
/// ends before the first move.
pub fn head(v: f64) -> String {
    use crate::cam::export_fidelity::comment_text;
    format!(
        "({})\n{}\n{GUARD_LABEL}{}\n(MSG, {})\nM2\n{GUARD_LABEL} endif\n",
        comment_text(&t!("cutter_comp.head", max = format!("{MAX_MM:.1}"))),
        value_line(v),
        guard_condition(),
        comment_text(&t!("cutter_comp.too_large", max = format!("{MAX_MM:.1}")))
    )
}

fn xy(p: &ToolpathPoint) -> DVec2 {
    DVec2::new(p.position.x, p.position.y)
}

/// Nearest point of the closed outline.
fn nearest(p: DVec2, edge: &[DVec2]) -> DVec2 {
    let mut best = (f64::INFINITY, p);
    for i in 0..edge.len() {
        let (a, b) = (edge[i], edge[(i + 1) % edge.len()]);
        let ab = b - a;
        let q = a + ab * ((p - a).dot(ab) / ab.length_squared().max(1e-18)).clamp(0.0, 1.0);
        let d = p.distance(q);
        if d < best.0 {
            best = (d, q);
        }
    }
    best.1
}

/// Which of the released moves `points` (program coordinates, tool along Z)
/// finish the outline `edge` with a tool of radius `r`, and on which side.
pub fn plan(points: &[ToolpathPoint], edge: &[DVec3], r: f64, value: f64) -> Result<Plan, String> {
    if !value.is_finite() || value.abs() > MAX_MM + 1e-9 {
        return Err(t!("cutter_comp.too_large", max = format!("{MAX_MM:.1}")).into());
    }
    let edge: Vec<DVec2> = edge.iter().map(|p| DVec2::new(p.x, p.y)).collect();
    if edge.len() < 3 || r <= 0.0 || points.iter().any(|p| p.rotary_deg.is_some()) {
        return Err(t!("cutter_comp.no_edge").into());
    }
    let across = |i: usize| i > 0 && points[i].motion == MotionType::Rapid && xy(&points[i]).distance(xy(&points[i - 1])) > 1e-6;
    let mut cuts: Vec<usize> = (1..points.len()).filter(|&i| across(i)).collect();
    let first = cuts.first().copied().unwrap_or(points.len());
    // (start, end); `None`: before the first rapid across, never compensated.
    let mut parts = vec![(None, 0, first)];
    cuts.push(points.len());
    parts.extend(cuts.windows(2).map(|w| (Some(w[0]), w[0], w[1])));
    let mut runs = Vec::new();
    for (start, from, to) in parts {
        let (mut left, mut right) = (0usize, 0usize);
        for i in from.max(1)..to {
            let (a, b) = (xy(&points[i - 1]), xy(&points[i]));
            if points[i].motion != MotionType::Feed || a.distance(b) <= 1e-6 {
                continue;
            }
            let m = 0.5 * (a + b);
            let q = nearest(m, &edge);
            if m.distance(q) > r + EDGE_TOL_MM {
                continue;
            }
            // On which side of the travel the edge lies.
            if (b - a).perp_dot(q - m) > 0.0 { left += 1 } else { right += 1 }
        }
        if left + right == 0 {
            continue;
        }
        let Some(start) = start else { return Err(t!("cutter_comp.no_entry").into()) };
        if left > 0 && right > 0 {
            return Err(t!("cutter_comp.both_ways").into());
        }
        // Corners of the run in the plane, the way across first.
        let mut c = vec![xy(&points[start - 1])];
        for p in &points[start..to] {
            if xy(p).distance(*c.last().unwrap_or(&DVec2::ZERO)) > 1e-6 {
                c.push(xy(p));
            }
        }
        if c.len() < 3 || c[0].distance(c[1]) < 2.0 * MAX_MM {
            return Err(t!("cutter_comp.no_entry").into());
        }
        // What a corner takes off each of its two moves on the inner side:
        // the correction may go either way, every corner is an inner one.
        let trim: Vec<f64> = (0..c.len())
            .map(|k| {
                if k == 0 || k + 1 == c.len() {
                    return 0.0;
                }
                let turn: f64 = (c[k] - c[k - 1]).angle_between(c[k + 1] - c[k]).abs();
                if turn > 0.75 * std::f64::consts::PI { f64::INFINITY } else { MAX_MM * (0.5 * turn).tan() }
            })
            .collect();
        if trim.iter().any(|t| !t.is_finite()) {
            return Err(t!("cutter_comp.turns_back").into());
        }
        if (0..c.len() - 1).any(|k| trim[k] + trim[k + 1] >= c[k].distance(c[k + 1])) {
            return Err(t!("cutter_comp.too_narrow", max = format!("{MAX_MM:.1}")).into());
        }
        runs.push(Run { from: start, to, side: if left > 0 { Side::Right } else { Side::Left } });
    }
    if runs.is_empty() {
        return Err(t!("cutter_comp.no_edge").into());
    }
    Ok(Plan { value, runs })
}

/// Length of the straight way in on which the compensation goes on [mm].
const ENTRY_MM: f64 = 2.0;

/// Every cut reached by a rapid across (and the first) gets a way in at the
/// height of that rapid, in line with the first feed move across: there the
/// compensation goes on without a corner. `axis`: tool axis.
pub fn straight_entries(points: &mut Vec<ToolpathPoint>, axis: DVec3) {
    let flat = |v: DVec3| v - axis * v.dot(axis);
    let mut out: Vec<ToolpathPoint> = Vec::with_capacity(points.len() + 8);
    for i in 0..points.len() {
        let p = &points[i];
        let across = p.motion == MotionType::Rapid && (i == 0 || flat(p.position - points[i - 1].position).length() > 1e-6);
        // The first move across after it, if that is a feed.
        let next = points[i + 1..].iter().find(|q| flat(q.position - p.position).length() > 1e-6).filter(|q| q.motion == MotionType::Feed);
        if let (true, Some(q)) = (across, next) {
            let mut e = p.clone();
            e.position -= flat(q.position - p.position).normalize_or_zero() * ENTRY_MM;
            out.push(e);
        }
        out.push(p.clone());
    }
    *points = out;
}

/// `text` without the lines the compensation adds.
pub fn without(text: &str, plan: &Plan) -> String {
    let head = head(plan.value);
    let mut out = String::with_capacity(text.len());
    for l in text.replacen(&head, "", 1).split_inclusive('\n') {
        let t = l.trim();
        if t != "G40" && t != Side::Left.line() && t != Side::Right.line() {
            out.push_str(l);
        }
    }
    out
}

/// Turn [rad] of the path across a pair of moves along the tool that a
/// control with little look-ahead still takes for straight on.
const STRAIGHT_ON_RAD: f64 = 0.18;

/// May a control that reads only a few blocks ahead run the compensation? Two
/// or more moves along the tool in a row hide the next corner from a Fanuc or
/// Haas: it then stands square to the move before, which is right only where
/// the path goes straight on.
pub fn fits_short_look_ahead(points: &[ToolpathPoint], plan: &Plan) -> bool {
    plan.runs.iter().all(|r| {
        let (mut before, mut still) = (None::<DVec2>, 0usize);
        for i in r.from.max(1)..r.to {
            let d = xy(&points[i]) - xy(&points[i - 1]);
            if d.length() <= 1e-6 {
                still += 1;
                continue;
            }
            if still >= 2 && before.is_some_and(|b| b.angle_between(d).abs() > STRAIGHT_ON_RAD) {
                return false;
            }
            (before, still) = (Some(d), 0);
        }
        true
    })
}

/// The checked program for a control that keeps the correction in its offset
/// table: value and guard give way to notes for the operator. A value set in
/// the operation has no place there and is refused.
pub fn for_table(text: &str) -> Result<String, String> {
    use crate::cam::export_fidelity::comment_text;
    let bad = |l: &str| t!("cutter_comp.line", line = l.trim()).to_string();
    let mut out: Vec<String> = Vec::new();
    let mut lines = text.lines();
    while let Some(l) = lines.next() {
        let Some(v) = l.strip_prefix(PARAM).and_then(|r| r.strip_prefix('=')) else {
            out.push(l.into());
            continue;
        };
        if v.trim().parse::<f64>().map_err(|_| bad(l))?.abs() > 1e-9 {
            return Err(t!("cutter_comp.table_value").into());
        }
        // The note above it and the guard below it: `if`, message, `M2`, `endif`.
        if !out.pop().is_some_and(|c| c.starts_with('(')) {
            return Err(bad(l));
        }
        let guard: Vec<&str> = lines.by_ref().take(4).collect();
        if guard.len() != 4 || !guard[0].ends_with(&guard_condition()) || !guard[1].starts_with("(MSG,") || guard[2].trim() != "M2" || !guard[3].ends_with(" endif") {
            return Err(bad(l));
        }
        let max = format!("{MAX_MM:.1}");
        let geometry = t!("cutter_comp.table_geometry", max = max);
        for n in [t!("cutter_comp.table_sign"), t!("cutter_comp.table_only_wear"), geometry.as_str(), t!("cutter_comp.table_diameter")] {
            out.push(format!("(MSG, {})", comment_text(n)));
        }
    }
    Ok(out.join("\n") + "\n")
}

/// Circle as an outline (a bore).
pub fn circle(c: DVec3, r: f64) -> Vec<DVec3> {
    (0..720).map(|i| (i as f64 * std::f64::consts::PI / 360.0).sin_cos()).map(|(s, k)| c + DVec3::new(r * k, r * s, 0.0)).collect()
}

#[cfg(test)]
#[path = "cutter_comp_tests.rs"]
mod tests;

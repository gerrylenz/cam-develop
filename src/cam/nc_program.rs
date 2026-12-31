//! LinuxCNC program of several operations (positioned 3+1 included).
//!
//! Every operation is first released on its own exactly as a single
//! export (prepared path, safety permit, written moves re-read and
//! compared, LinuxCNC frame). The program joins these sections and only
//! adds, between them: spindle and coolant off, a retract in machine
//! coordinates (`G53 G0 Z…`), and — where the rotary position changes —
//! release, `G0 A…`, clamp. Order after LinuxCNC/PathPilot practice: the
//! rotary axis turns only with the spindle stopped and the tool at the top
//! of its travel, never while cutting.
//!
//! Work offsets of positioned setups:
//! - without a known rotary centre: every setup keeps its own offset
//!   (G55 …), touched off after the rotary move;
//! - with the centre of the axis known (in the base offset G54): one offset
//!   serves every rotary position — the coordinates of a setup turned by θ
//!   are written in the base offset as the part stands after the turn, a
//!   rigid frame (see [`offset_frame_on_axis`]).
//!
//! [`verify_program`] re-reads the whole program independently: every
//! section's moves equal its released moves, the rotary axis only moves at
//! the retract with the spindle off and stays inside its limits, each
//! section runs in its offset, rotary position and (M6) tool.

use crate::cam::machine_kinematics::RotaryAxisName;
use crate::cam::toolpath::{MotionType, ToolpathPoint};
use crate::cam::wcs::{WcsFrame, WcsSlot};
use glam::{DQuat, DVec3};
use std::fmt::Write as _;

/// Marker comment at the start of each section.
pub const SECTION_MARK: &str = "(CAMbene section ";

/// One released operation.
#[derive(Debug, Clone)]
pub struct ProgramSection {
    pub title: String,
    /// Framed one-tool program of the single export (ends with `M2`).
    pub text: String,
    /// The released moves in program coordinates.
    pub wcs_points: Vec<ToolpathPoint>,
    pub slot: Option<WcsSlot>,
    /// Rotary position the section runs in (machine with a rotary axis);
    /// a simultaneous section: its first angle.
    pub rotary: Option<f64>,
    /// 4-axis simultaneous: the axis turns while cutting (its angles are on
    /// `wcs_points`); it is taken to the first angle at the retract and not
    /// clamped.
    pub simultaneous: bool,
    /// T number (checked with M6).
    pub tool: Option<u32>,
    /// The tool itself: a section right after one with the same tool gets
    /// no tool change (`None`: always one).
    pub tool_key: Option<u64>,
    /// Radius compensation for the wear, as released.
    pub comp: Option<crate::cam::cutter_comp::Plan>,
    /// The tool is measured on the sensor after its change, this way.
    pub measure: Option<crate::cam::tool_sensor::Block>,
}

/// Machine data of the program frame.
#[derive(Debug, Clone)]
pub struct ProgramFrame {
    pub retract_g53_z: f64,
    pub rotary_axis: Option<RotaryAxisName>,
    /// Travel in the turn θ [deg] (not in the control's angle); `None`: endless.
    pub travel_theta: Option<(f64, f64)>,
    /// Program angle = −θ (axis turns against the right-hand rule).
    pub reversed: bool,
    pub clamp: String,
    pub unclamp: String,
    pub m6: bool,
}

/// Frame of a setup turned by `angle_deg` about the rotary axis, written in
/// the base offset `base`: `axis_machine` is the axis direction in the base
/// frame, `center_wcs` a point on it in base coordinates. A point p of the
/// part (world, as modelled) stands at c + R(θ)(p − c) after the turn; its
/// program coordinates in the base offset are Bᵀ(c + R(θ)(p − c) − o) — the
/// frame with orientation R(−θ)·B and origin c + R(−θ)(o − c).
pub fn offset_frame_on_axis(base: &WcsFrame, axis_machine: DVec3, center_wcs: DVec3, angle_deg: f64) -> WcsFrame {
    let u = (base.orientation * axis_machine).normalize();
    let c = base.wcs_to_world(center_wcs);
    let back = DQuat::from_axis_angle(u, -angle_deg.to_radians());
    WcsFrame { origin: c + back * (base.origin - c), orientation: (back * base.orientation).normalize() }
}

impl ProgramFrame {
    /// The control's angle for the turn θ, and the other way round.
    fn program_angle(&self, theta: f64) -> f64 {
        if self.reversed { -theta } else { theta }
    }

    fn a_word(&self, theta: f64) -> Option<String> {
        let name = self.rotary_axis?;
        Some(format!("{}{:.3}", name.label(), self.program_angle(theta) + 0.0))
    }

    fn retract(&self) -> String {
        format!("G53 G0 Z{:.4}\n", self.retract_g53_z)
    }
}

/// Angle a section is taken to: on an endless axis (no limits) a positioned
/// section's angle plus the whole turns that bring it nearest to `a_now`
/// (the same orientation, the shortest way); otherwise `theta` itself.
fn endless_target(frame: &ProgramFrame, s: &ProgramSection, theta: f64, a_now: Option<f64>) -> f64 {
    match a_now {
        Some(a) if frame.travel_theta.is_none() && !s.simultaneous => theta + 360.0 * ((a - theta) / 360.0).round(),
        _ => theta,
    }
}

/// `a` and `b` name the same orientation (whole turns apart).
fn same_turn(a: f64, b: f64) -> bool {
    let d = (a - b) / 360.0;
    (d - d.round()).abs() * 360.0 <= 1e-6
}

/// Join released sections into one program.
pub fn compose_program(sections: &[ProgramSection], frame: &ProgramFrame) -> Result<String, String> {
    if sections.is_empty() {
        return Err(t!("nc.no_operation").into());
    }
    let mut out = String::new();
    let _ = writeln!(out, "( CAMbene program: {} operations, LinuxCNC )", sections.len());
    let mut a_now: Option<f64> = None;
    // The axis is clamped (after a positioned move); unknown at the start.
    let mut clamped = false;
    let outside = |theta: f64| -> Result<(), String> {
        if let Some((lo, hi)) = frame.travel_theta {
            if theta < lo - 1e-9 || theta > hi + 1e-9 {
                // Named as the control counts: as the limits were entered.
                let (lo, hi) = if frame.reversed { (-hi, -lo) } else { (lo, hi) };
                return Err(t!(
                    "nc.rotary_outside_limits",
                    theta = format!("{:.3}", frame.program_angle(theta) + 0.0),
                    lo = format!("{lo:.1}"),
                    hi = format!("{hi:.1}")
                ));
            }
        }
        Ok(())
    };
    for (i, s) in sections.iter().enumerate() {
        let _ = writeln!(out, "{SECTION_MARK}{}: {} )", i + 1, crate::cam::export_fidelity::comment_text(&s.title));
        if i > 0 {
            out.push_str("M5\nM9\n");
            out.push_str(&frame.retract());
        }
        if let Some(theta) = s.rotary {
            // Simultaneous: every angle of the section inside the limits.
            if s.simultaneous {
                for a in s.wcs_points.iter().filter_map(|p| p.rotary_deg) {
                    outside(a)?;
                }
            }
            outside(theta)?;
            // An endless axis (no limits) takes a positioned angle the
            // shortest way: the equivalent angle nearest to where it stands.
            let theta = endless_target(frame, s, theta, a_now);
            let moves = a_now.is_none_or(|a| (a - theta).abs() > 1e-9);
            // A simultaneous section needs the axis released.
            if moves || (s.simultaneous && clamped) || (!s.simultaneous && !clamped) {
                let word = frame.a_word(theta).ok_or(t!("nc.rotary_no_axis"))?;
                if i == 0 {
                    out.push_str("M5\nM9\n");
                    out.push_str(&frame.retract());
                }
                if !frame.unclamp.trim().is_empty() {
                    let _ = writeln!(out, "{}", frame.unclamp.trim());
                }
                let _ = writeln!(out, "G0 {word}");
                if !s.simultaneous && !frame.clamp.trim().is_empty() {
                    let _ = writeln!(out, "{}", frame.clamp.trim());
                }
                clamped = !s.simultaneous;
            }
            // After a simultaneous section the axis stands at its last angle.
            a_now = if s.simultaneous {
                s.wcs_points.iter().rev().find_map(|p| p.rotary_deg).or(Some(theta))
            } else {
                Some(theta)
            };
        }
        let body = s.text.trim_end();
        let body = body.strip_suffix("M2").ok_or(t!("nc.section_no_m2"))?;
        // The same tool as the section before: it stays in the spindle.
        let same = i > 0 && s.tool_key.is_some() && sections[i - 1].tool_key == s.tool_key;
        let body = if same { without_tool_change(body) } else { body.to_string() };
        out.push_str(body.trim_end());
        out.push('\n');
    }
    out.push_str("M5\nM9\n");
    out.push_str(&frame.retract());
    out.push_str("M2\n");
    Ok(number_safe_lifts(&out))
}

/// `body` without the tool change the post writes after the `G64` line
/// (its comment, `T… M6` and `G43 H…`, or the message and `M0` of a change
/// by hand); a note says that the tool stays.
fn without_tool_change(body: &str) -> String {
    let lines: Vec<&str> = body.lines().collect();
    let Some(g64) = lines.iter().position(|l| l.starts_with("G64")) else {
        return body.to_string();
    };
    let change = |l: &str| l == "M0" || (l.starts_with('T') && l.ends_with("M6"));
    let mut k = g64 + 1;
    let mut end = k;
    if lines.get(k).is_some_and(|l| l.starts_with('(')) && lines.get(k + 1).is_some_and(|l| change(l)) {
        k += 1;
    }
    if lines.get(k).is_some_and(|l| change(l)) {
        end = k + 1;
        if lines[k].ends_with("M6") && lines.get(end).is_some_and(|l| l.starts_with("G43 H")) {
            end += 1;
        }
        // Measured already.
        if lines.get(end) == Some(&crate::cam::tool_sensor::START) {
            end += crate::cam::tool_sensor::Block::read(&lines[end..]).map_or(0, |(_, n)| n);
        }
    }
    if end == g64 + 1 {
        return body.to_string();
    }
    let mut out: Vec<String> = lines[..=g64].iter().map(|l| l.to_string()).collect();
    out.push(format!("( {} )", t!("nc.tool_stays")));
    out.extend(lines[end..].iter().map(|l| l.to_string()));
    out.join("\n")
}

/// Every section brings its first lift as `o100 if … o100 endif`; in one
/// program each block needs its own label (LinuxCNC: the same O-number for
/// more than one block in a scope is undefined), so they count up from 100.
fn number_safe_lifts(text: &str) -> String {
    let mut out = String::with_capacity(text.len() + 64);
    let (mut n, mut guard) = (100, 900);
    let mut open = false;
    for line in text.split_inclusive('\n') {
        if let Some(rest) = line.strip_prefix("o100 if [#5422 LT ") {
            out.push_str(&format!("o{n} if [#5422 LT {rest}"));
            open = true;
        } else if open && line.trim_end() == "o100 endif" {
            out.push_str(&format!("o{n} endif\n"));
            open = false;
            n += 1;
        } else if let Some(rest) = line.strip_prefix(crate::cam::cutter_comp::GUARD_LABEL).filter(|r| r.starts_with(" if [ABS[")) {
            out.push_str(&format!("o{guard}{rest}"));
        } else if line.trim_end() == format!("{} endif", crate::cam::cutter_comp::GUARD_LABEL) {
            out.push_str(&format!("o{guard} endif\n"));
            guard += 1;
        } else {
            out.push_str(line);
        }
    }
    out
}

#[derive(Default)]
struct Parsed {
    points: Vec<ToolpathPoint>,
    /// Per point: `Some((lo, hi))` for a move of a drilling cycle (lo = hi: its depth
    /// within `drill_cycle::DEPTH_TOL_MM`, or — the control's rapid back
    /// into the hole — anywhere in the range); `None`: exact.
    cycle: Vec<Option<(f64, f64)>>,
    /// Per point: the arc that ends there (`G2` / `G3`).
    arcs: Vec<Option<crate::cam::arc_fit::Arc>>,
    slot: Option<WcsSlot>,
    a: Option<f64>,
    tool: Option<u32>,
    /// Value line and guard of the compensation as written; the runs, by
    /// the number of points before them.
    comp_value: Option<f64>,
    comp_guard: bool,
    comp: Vec<crate::cam::cutter_comp::Run>,
    comp_on: Option<(usize, crate::cam::cutter_comp::Side)>,
    /// The tool measured on the sensor.
    measure: Option<crate::cam::tool_sensor::Block>,
}

fn word(token: &str, letter: char) -> Option<f64> {
    token.strip_prefix(letter)?.parse().ok()
}

/// Re-read `text` independently and check it against the sections.
pub fn verify_program(text: &str, sections: &[ProgramSection], frame: &ProgramFrame) -> Result<(), String> {
    let mut parsed: Vec<Parsed> = Vec::new();
    let (mut x, mut y, mut z) = (0.0_f64, 0.0_f64, 0.0_f64);
    let mut motion = MotionType::Rapid;
    let (mut spindle_on, mut retracted, mut in_if) = (false, false, false);
    let mut a_now: Option<f64> = None;
    let mut slot: Option<WcsSlot> = None;
    let mut tool: Option<u32> = None;
    // A drilling cycle stays modal until G80 / G0 / G1: a bare XYZ line
    // would drill again.
    let mut cycle_on = false;
    // Lines left of the compensation's guard.
    let mut guard_lines = 0usize;
    // Lines left of the measuring on the tool length sensor.
    let mut sensor_lines = 0usize;
    let a_letter = frame.rotary_axis.map(|n| n.label().chars().next().unwrap_or('A'));
    for (no, raw) in text.lines().enumerate() {
        let line_no = no + 1;
        let err = |m: String| t!("nc.line_error", line = line_no, m = m);
        if raw.trim_start().starts_with(SECTION_MARK) {
            parsed.push(Parsed::default());
            continue;
        }
        if sensor_lines > 0 {
            sensor_lines -= 1;
            continue;
        }
        // The tool length sensor: word for word, right after the stop, the
        // spindle off, before the section's first move.
        if raw.trim() == crate::cam::tool_sensor::START {
            let rest: Vec<&str> = text.lines().skip(no).collect();
            let stopped = no > 0 && text.lines().nth(no - 1).is_some_and(|l| l.trim() == "M0");
            let block = crate::cam::tool_sensor::Block::read(&rest).filter(|_| stopped && !spindle_on);
            match (block, parsed.last_mut().filter(|p| p.points.is_empty() && p.measure.is_none())) {
                (Some((b, n)), Some(p)) => {
                    p.measure = Some(b);
                    sensor_lines = n - 1;
                    retracted = true;
                }
                _ => return Err(err(t!("tool_sensor.line").into())),
            }
            continue;
        }
        // Radius compensation: its own lines, each word for word.
        {
            use crate::cam::cutter_comp as cc;
            let l = raw.trim();
            if let Some(v) = l.strip_prefix(cc::PARAM) {
                let v = v.strip_prefix('=').and_then(|v| v.parse::<f64>().ok()).filter(|v| v.abs() <= cc::MAX_MM + 1e-9);
                let (Some(v), Some(p)) = (v, parsed.last_mut().filter(|p| p.comp_value.is_none() && p.points.is_empty())) else {
                    return Err(err(t!("cutter_comp.line", line = l)));
                };
                p.comp_value = Some(v);
                continue;
            }
            if l.starts_with('o') && l.ends_with(&cc::guard_condition()) {
                let label = l.split_whitespace().next().unwrap_or("");
                let rest: Vec<&str> = text.lines().skip(no + 1).take(3).map(str::trim).collect();
                let ok = rest.len() == 3 && rest[0].starts_with("(MSG, ") && rest[1] == "M2" && rest[2] == format!("{label} endif");
                match parsed.last_mut().filter(|p| ok && p.comp_value.is_some() && !p.comp_guard && p.points.is_empty()) {
                    Some(p) => p.comp_guard = true,
                    None => return Err(err(t!("cutter_comp.line", line = l))),
                }
                guard_lines = 3;
                continue;
            }
            if guard_lines > 0 {
                guard_lines -= 1;
                continue;
            }
            let side = [cc::Side::Left, cc::Side::Right].into_iter().find(|s| l == s.line());
            if side.is_some() || l == "G40" {
                let p = parsed.last_mut().filter(|p| p.comp_guard && !p.points.is_empty() && p.comp_on.is_some() != side.is_some());
                let Some(p) = p else { return Err(err(t!("cutter_comp.line", line = l))) };
                match side {
                    Some(s) => p.comp_on = Some((p.points.len(), s)),
                    None => {
                        if let Some((from, side)) = p.comp_on.take() {
                            p.comp.push(cc::Run { from, to: p.points.len(), side });
                        }
                    }
                }
                continue;
            }
        }
        let lower = raw.trim().to_ascii_lowercase();
        if lower.starts_with('o') {
            if lower.contains(" if ") {
                in_if = true;
            } else if lower.contains("endif") {
                in_if = false;
            }
            continue;
        }
        let mut l = raw.to_string();
        while let (Some(a), Some(b)) = (l.find('('), l.find(')')) {
            if b <= a {
                break;
            }
            l.replace_range(a..=b, " ");
        }
        let l = l.to_ascii_uppercase();
        let toks: Vec<&str> = l.split_whitespace().collect();
        if toks.is_empty() {
            continue;
        }
        if in_if {
            // The conditional first-approach lift: only `G0 Z…` above the work.
            if !(toks.len() == 2 && toks[0] == "G0" && toks[1].starts_with('Z')) {
                return Err(err(t!("nc.unexpected_approach_line", line = raw.trim())));
            }
            continue;
        }
        let mut g53 = false;
        // G33.1 rigid tapping: in, and back to the start height.
        let mut tap = false;
        // G2 (false) / G3 (true) with I J; modal arcs are not written.
        let mut arc: Option<bool> = None;
        let (mut i_word, mut j_word) = (None, None);
        // G81 / G83 drilling cycle (G98 only), its R and Q words.
        let mut cycle: Option<u32> = None;
        let (mut r_word, mut q_word) = (None, None);
        let (mut nx, mut ny, mut nz, mut xyz) = (x, y, z, false);
        let mut a_word = None;
        let mut h_word = None;
        for t in &toks {
            if let Some(g) = word(t, 'G') {
                if (g - 33.1).abs() < 1e-9 {
                    tap = true;
                    continue;
                }
                match g as u32 {
                    0 => {
                        motion = MotionType::Rapid;
                        cycle_on = false;
                    }
                    1 => {
                        motion = MotionType::Feed;
                        cycle_on = false;
                    }
                    80 => cycle_on = false,
                    81 | 83 => cycle = Some(g as u32),
                    99 => return Err(err(t!("nc.g_not_allowed", g = 99))),
                    53 => g53 = true,
                    2 | 3 => {
                        motion = MotionType::Feed;
                        cycle_on = false;
                        arc = Some(g as u32 == 3);
                    }
                    20 | 91 | 61 | 41 | 42 => return Err(err(t!("nc.g_not_allowed", g = g as u32))),
                    // G59.1 is not G59.
                    54..=59 => slot = Some(WcsSlot::from_g(g).ok_or_else(|| err(t!("nc.g_not_allowed", g = g)))?),
                    _ => {}
                }
            } else if let Some(v) = word(t, 'X') {
                nx = v;
                xyz = true;
            } else if let Some(v) = word(t, 'Y') {
                ny = v;
                xyz = true;
            } else if let Some(v) = word(t, 'Z') {
                nz = v;
                xyz = true;
            } else if let Some(v) = word(t, 'I') {
                i_word = Some(v);
            } else if let Some(v) = word(t, 'J') {
                j_word = Some(v);
            } else if let Some(v) = word(t, 'R') {
                r_word = Some(v);
            } else if let Some(v) = word(t, 'Q') {
                q_word = Some(v);
            } else if let Some(v) = word(t, 'T') {
                tool = Some(v as u32);
            } else if let Some(v) = word(t, 'H') {
                h_word = Some(v as u32);
            } else if let Some(v) = word(t, 'M') {
                match v as u32 {
                    3 | 4 => spindle_on = true,
                    5 => spindle_on = false,
                    _ => {}
                }
            } else if let Some(c) = t.chars().next().filter(|c| matches!(c, 'A' | 'B' | 'C')) {
                if Some(c) != a_letter {
                    return Err(err(t!("nc.not_rotary_axis", c = c)));
                }
                a_word = word(t, c);
            }
        }
        if let Some(h) = h_word {
            if Some(h) != tool {
                return Err(err(t!("nc.h_mismatch", h = h, tool = format!("{tool:?}"))));
            }
        }
        if g53 {
            // Machine coordinates: only the retract along Z.
            if motion != MotionType::Rapid || toks.iter().any(|t| t.starts_with('X') || t.starts_with('Y')) || a_word.is_some() {
                return Err(err(t!("nc.g53_only_retract").into()));
            }
            retracted = true;
            continue;
        }
        // 4-axis simultaneous: A with the linear axes, in a simultaneous
        // section only (checked against its released angles below).
        let sim_section = parsed.len().checked_sub(1).and_then(|k| sections.get(k)).is_some_and(|s| s.simultaneous);
        let mut point_a: Option<f64> = None;
        if let (Some(a), true) = (a_word, xyz) {
            if !sim_section || g53 || arc.is_some() || cycle.is_some() || tap {
                return Err(err(t!("nc.rotary_move_unsafe").into()));
            }
            let theta = frame.program_angle(a);
            if let Some((lo, hi)) = frame.travel_theta {
                if theta < lo - 1e-9 || theta > hi + 1e-9 {
                    return Err(err(t!("nc.rotary_outside", theta = format!("{a:.3}"))));
                }
            }
            a_now = Some(theta);
            point_a = Some(theta);
        } else if let Some(a) = a_word {
            if xyz || motion != MotionType::Rapid || spindle_on || !retracted {
                return Err(err(t!("nc.rotary_move_unsafe").into()));
            }
            let theta = frame.program_angle(a);
            // No limits: endless axis, every angle allowed.
            if let Some((lo, hi)) = frame.travel_theta {
                if theta < lo - 1e-9 || theta > hi + 1e-9 {
                    return Err(err(t!("nc.rotary_outside", theta = format!("{a:.3}"))));
                }
            }
            a_now = Some(theta);
            continue;
        }
        if xyz {
            let cur = parsed.last_mut().ok_or_else(|| err(t!("nc.move_before_section").into()))?;
            if cur.points.is_empty() {
                cur.slot = slot;
                cur.a = a_now;
                cur.tool = tool;
            }
            if let Some(ccw) = arc {
                let (Some(i), Some(j)) = (i_word, j_word) else {
                    return Err(err(t!("nc.arcs").into()));
                };
                let a = crate::cam::arc_fit::Arc {
                    start: DVec3::new(x, y, z),
                    end: DVec3::new(nx, ny, nz),
                    center: (x + i, y + j),
                    ccw,
                };
                (x, y, z) = (nx, ny, nz);
                retracted = false;
                cur.points.push(ToolpathPoint::xyz(a.end, MotionType::Feed));
                cur.cycle.push(None);
                cur.arcs.push(Some(a));
                continue;
            }
            if let Some(g) = cycle {
                // At the start point on the hole axis, the expanded moves.
                let r = r_word.ok_or_else(|| err(t!("nc.bad_drill_cycle").into()))?;
                let q = if g == 83 { Some(q_word.ok_or_else(|| err(t!("nc.bad_drill_cycle").into()))?) } else { None };
                let c = crate::cam::drill_cycle::DrillCycle { x: nx, y: ny, r, bottom: nz, q };
                let moves = c.expand(z).filter(|_| (nx - x).abs() <= 1e-9 && (ny - y).abs() <= 1e-9 && spindle_on);
                let moves = moves.ok_or_else(|| err(t!("nc.bad_drill_cycle").into()))?;
                for m in moves {
                    cur.points.push(ToolpathPoint::xyz(m.p, m.motion));
                    cur.cycle.push(Some(m.free.unwrap_or((m.p.z, m.p.z))));
                    cur.arcs.push(None);
                }
                cycle_on = true;
                retracted = false;
                continue;
            }
            if cycle_on && !toks.iter().any(|t| matches!(*t, "G0" | "G1")) {
                return Err(err(t!("nc.bad_drill_cycle").into()));
            }
            if tap {
                // Feed in along Z only, from above, and back.
                if (nx - x).abs() > 1e-9 || (ny - y).abs() > 1e-9 || nz >= z || !spindle_on {
                    return Err(err(t!("nc.bad_rigid_tap").into()));
                }
                cur.points.push(ToolpathPoint::xyz(DVec3::new(nx, ny, nz), MotionType::Feed));
                cur.points.push(ToolpathPoint::xyz(DVec3::new(x, y, z), MotionType::Feed));
                cur.cycle.extend([None, None]);
                cur.arcs.extend([None, None]);
                retracted = false;
                continue;
            }
            (x, y, z) = (nx, ny, nz);
            retracted = false;
            cur.points.push(ToolpathPoint::xyz(DVec3::new(x, y, z), motion).with_rotary(point_a));
            cur.cycle.push(None);
            cur.arcs.push(None);
        }
    }
    if parsed.len() != sections.len() {
        return Err(t!("nc.section_count", n = parsed.len(), expected = sections.len()));
    }
    for (i, (p, s)) in parsed.iter().zip(sections).enumerate() {
        let n = i + 1;
        // The frame's first approach (XY at the approach height) comes first.
        let ok_approach = !p.points.is_empty()
            && p.points[0].motion == MotionType::Rapid
            && s.wcs_points.first().is_some_and(|f| {
                (p.points[0].position.x - f.position.x).abs() < 1e-12 && (p.points[0].position.y - f.position.y).abs() < 1e-12
            });
        if !ok_approach {
            return Err(t!("nc.section_moves_differ", n = n));
        }
        // Released moves taken so far (an arc takes several).
        let mut j = 0usize;
        // First released move of each point of the program.
        let mut first = vec![0usize; p.points.len() + 1];
        for k in 1..p.points.len() {
            first[k] = j;
            let (a, c) = (&p.points[k], &p.cycle[k]);
            if let Some(arc) = p.arcs[k] {
                // The run of feeds up to the arc's end point, from the
                // point before it.
                let Some(len) = s.wcs_points[j..].iter().position(|b| (b.position - arc.end).length() <= 1e-12) else {
                    return Err(t!("nc.section_move_differs", n = n));
                };
                let run = &s.wcs_points[j..=j + len];
                let mut pts = vec![arc.start];
                pts.extend(run.iter().map(|b| b.position));
                let from_prev = j > 0 && (s.wcs_points[j - 1].position - arc.start).length() <= 1e-12;
                if !from_prev || run.iter().any(|b| b.motion != MotionType::Feed) || !arc.covers(&pts) {
                    return Err(t!("nc.section_move_differs", n = n));
                }
                j += len + 1;
                continue;
            }
            let Some(b) = s.wcs_points.get(j) else {
                return Err(t!("nc.section_moves_differ", n = n));
            };
            j += 1;
            let same = match c {
                None => (a.position - b.position).length() <= 1e-12,
                // Drilling cycle: on the axis exactly, the depth as the
                // control computes it, the rapid back within the drilled part.
                Some((lo, hi)) => {
                    let tol = crate::cam::drill_cycle::DEPTH_TOL_MM;
                    (a.position.x - b.position.x).abs() <= 1e-12
                        && (a.position.y - b.position.y).abs() <= 1e-12
                        && if hi > lo {
                            b.position.z > lo + 1e-9 && b.position.z <= hi + 1e-9
                        } else {
                            (b.position.z - lo).abs() <= tol
                        }
                }
            };
            // The angle of a simultaneous move as released; none elsewhere.
            let same_a = match (a.rotary_deg, b.rotary_deg) {
                (None, None) => true,
                (Some(x), Some(y)) => (x - y).abs() <= 1e-9,
                _ => false,
            };
            if a.motion != b.motion || !same || !same_a {
                return Err(t!("nc.section_move_differs", n = n));
            }
        }
        if j != s.wcs_points.len() {
            return Err(t!("nc.section_moves_differ", n = n));
        }
        first[p.points.len()] = j;
        let runs: Vec<_> = p.comp.iter().map(|r| crate::cam::cutter_comp::Run { from: first[r.from], to: first[r.to], side: r.side }).collect();
        let same_comp = match &s.comp {
            None => p.comp_value.is_none() && runs.is_empty(),
            Some(c) => p.comp_value.is_some_and(|v| (v - c.value).abs() <= 5e-5 + 1e-12) && p.comp_guard && runs == c.runs,
        };
        if !same_comp || p.comp_on.is_some() {
            return Err(t!("cutter_comp.section", n = n));
        }
        // Every tool measured, unless it stays from the section before.
        let stays = i > 0 && s.tool_key.is_some() && sections[i - 1].tool_key == s.tool_key;
        if p.measure != s.measure.filter(|_| !stays) {
            return Err(t!("tool_sensor.section", n = n));
        }
        if s.slot.is_some() && p.slot != s.slot {
            return Err(t!("nc.section_offset", n = n, got = format!("{:?}", p.slot), want = format!("{:?}", s.slot)));
        }
        let endless = frame.travel_theta.is_none() && !s.simultaneous;
        match (s.rotary, p.a) {
            (Some(t), Some(a)) if (t - a).abs() <= 1e-9 => {}
            // Endless axis: a positioned angle may stand whole turns away.
            (Some(t), Some(a)) if endless && same_turn(t, a) => {}
            (None, _) => {}
            _ => {
                return Err(t!("nc.section_rotary", n = n, got = format!("{:?}", p.a), want = format!("{:?}", s.rotary)))
            }
        }
        if frame.m6 && s.tool.is_some() && p.tool != s.tool {
            return Err(t!("nc.section_tool", n = n, got = format!("{:?}", p.tool), want = format!("{:?}", s.tool)));
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn section(title: &str, x0: f64, slot: WcsSlot, rotary: Option<f64>, tool: u32, m6: bool) -> ProgramSection {
        let pts = vec![
            ToolpathPoint::xyz(DVec3::new(x0, 0.0, 5.0), MotionType::Rapid),
            ToolpathPoint::xyz(DVec3::new(x0, 0.0, -1.0), MotionType::Feed),
            ToolpathPoint::xyz(DVec3::new(x0 + 10.0, 0.0, -1.0), MotionType::Feed),
        ];
        let change = if m6 { format!("T{tool} M6\nG43 H{tool}\n") } else { "M0\n".into() };
        let text = format!(
            "( CAMbene export: {title} )\nG21 (mm)\nG90 (absolute)\nG17 (XY)\n{}\nG64 P0.0100 Q0\n{change}o100 if [#5422 LT 20.0000]\n  G0 Z20.0000\no100 endif\nG0 X{x0:.4} Y0.0000\nS10000\nM3\nG0 X{x0:.4} Y0.0000 Z5.0000\nG1 X{x0:.4} Y0.0000 Z-1.0000 F500.000\nG1 X{:.4} Y0.0000 Z-1.0000\nM5\nM2\n",
            slot.label(),
            x0 + 10.0
        );
        ProgramSection { title: title.into(), text, wcs_points: pts, slot: Some(slot), rotary, simultaneous: false, tool: Some(tool), tool_key: Some(tool as u64), comp: None, measure: None }
    }

    fn frame(m6: bool) -> ProgramFrame {
        ProgramFrame {
            retract_g53_z: 0.0,
            rotary_axis: Some(RotaryAxisName::A),
            travel_theta: Some((-120.0, 120.0)),
            reversed: false,
            clamp: "M64 P0".into(),
            unclamp: "M65 P0".into(),
            m6,
        }
    }

    /// 2026-12-31: with a tool length sensor every changed tool is measured,
    /// one that stays is not; a measuring missing, changed or elsewhere is
    /// refused.
    #[test]
    fn every_changed_tool_is_measured() {
        let f = frame(false);
        let sensor = crate::cam::tool_sensor::ToolSensor { on: true, x: 400.0, y: 10.0, ..Default::default() };
        let b = sensor.block(0.0, 6.0, 0.0, None).unwrap();
        let secs = [(1, 0.0), (1, 5.0), (2, 9.0)].map(|(tool, x)| {
            let mut s = section("A", x, WcsSlot::G54, Some(0.0), tool, false);
            s.text = s.text.replace("M0\n", &format!("(MSG, T{tool})\nM0\n{}", b.text()));
            s.measure = Some(b);
            s
        });
        let text = compose_program(&secs, &f).unwrap();
        verify_program(&text, &secs, &f).unwrap_or_else(|e| panic!("{e}\n{text}"));
        assert_eq!((text.matches("M0\n").count(), text.matches(&b.text()).count()), (2, 2), "{text}");
        crate::cam::nc_post::events::parse(&text, &f.clamp, &f.unclamp).unwrap_or_else(|e| panic!("{e}"));
        let refused = |t: String| assert!(verify_program(&t, &secs, &f).is_err(), "{t}");
        refused(text.replacen(&b.text(), "", 1));
        refused(text.replacen("X400.0000", "X401.0000", 1));
        refused(text.replacen("M0\n", "", 1));
        refused(text.replacen("G91\n", "", 1));
        let i = text.rfind("S10000").unwrap();
        refused(format!("{}M0\n{}{}", &text[..i], b.text(), &text[i..]));
        // One the sections do not ask for.
        let plain = secs.clone().map(|s| ProgramSection { measure: None, ..s });
        assert!(verify_program(&text, &plain, &f).is_err());
    }

    #[test]
    fn two_setups_two_tools_with_rotary_moves_at_the_retract() {
        for m6 in [false, true] {
            let f = frame(m6);
            let secs = [section("Planen", 0.0, WcsSlot::G54, Some(0.0), 1, m6), section("Fase", 5.0, WcsSlot::G55, Some(90.0), 2, m6)];
            let text = compose_program(&secs, &f).unwrap();
            verify_program(&text, &secs, &f).unwrap_or_else(|e| panic!("{e}\n{text}"));
            // Retract, release, turn, clamp — in this order before section 2.
            let i = text.find("G0 A90.000").unwrap();
            let before = &text[..i];
            assert!(before.ends_with("M5\nM9\nG53 G0 Z0.0000\nM65 P0\n"), "{text}");
            assert!(text[i..].starts_with("G0 A90.000\nM64 P0\n"));
            assert!(text.ends_with("M5\nM9\nG53 G0 Z0.0000\nM2\n"));
            assert_eq!(text.matches("M2\n").count(), 1);
            if m6 {
                assert!(text.contains("T2 M6\nG43 H2\n"));
            }
            // Each section's first lift with its own O-label.
            assert_eq!(text.matches("o100 if [#5422 LT ").count(), 1, "{text}");
            assert!(text.contains("o100 endif\n") && text.contains("o101 if [#5422 LT ") && text.contains("o101 endif\n"), "{text}");
            // The posts read the numbered lifts as such.
            let events = crate::cam::nc_post::events::parse(&text, &f.clamp, &f.unclamp).unwrap_or_else(|e| panic!("{e}"));
            assert_eq!(events.iter().filter(|e| matches!(e, crate::cam::nc_post::events::Event::SafeLift { .. })).count(), 2);
        }
    }

    /// 2026-12-22: a section right after one with the same tool changes no
    /// tool (no `T… M6`, no stop by hand); a note says it stays. The next
    /// tool is changed again; the program reads back with its tools.
    #[test]
    fn the_same_tool_in_a_row_is_changed_once() {
        for m6 in [false, true] {
            let f = frame(m6);
            let mut secs = vec![
                section("Zentrieren 1", 0.0, WcsSlot::G54, Some(0.0), 6, m6),
                section("Zentrieren 2", 20.0, WcsSlot::G54, Some(0.0), 6, m6),
                section("Bohren", 40.0, WcsSlot::G54, Some(0.0), 4, m6),
            ];
            // As the post writes it: the tool's comment before the change.
            for s in &mut secs {
                let t = s.tool.unwrap();
                let (from, to) = if m6 { (format!("T{t} M6\n"), format!("(T{t} Werkzeug)\nT{t} M6\n")) } else { ("M0\n".to_string(), format!("(MSG, T{t} einspannen)\nM0\n")) };
                s.text = s.text.replacen(&from, &to, 1);
            }
            let text = compose_program(&secs, &f).unwrap();
            verify_program(&text, &secs, &f).unwrap_or_else(|e| panic!("{e}\n{text}"));
            let changes = if m6 { text.matches(" M6\n").count() } else { text.matches("\nM0\n").count() };
            assert_eq!(changes, 2, "{text}");
            assert_eq!(text.matches(t!("nc.tool_stays")).count(), 1, "{text}");
            if m6 {
                assert_eq!(text.matches("G43 H6\n").count(), 1, "{text}");
                assert!(text.contains("(T4 Werkzeug)\nT4 M6\nG43 H4\n") && !text.contains("(T6 Werkzeug)\nG64"), "{text}");
            } else {
                assert_eq!(text.matches("(MSG, T6").count(), 1, "{text}");
            }
            // Another tool key with the same T number still changes.
            secs[1].tool_key = Some(99);
            let again = compose_program(&secs, &f).unwrap();
            assert!(!again.contains(t!("nc.tool_stays")), "{again}");
        }
    }

    /// 4-axis simultaneous section between positioned ones (accepted
    /// 2026-12-09): turned to its first angle at the retract and released
    /// (not clamped), A on its moves as released; the next positioned
    /// section clamps again. A on a move of a positioned section, or an
    /// angle differing from the released one, is refused.
    #[test]
    fn simultaneous_section_runs_released_between_positioned_ones() {
        let f = frame(true);
        let a = section("Planen", 0.0, WcsSlot::G54, Some(90.0), 1, true);
        let pts = vec![
            ToolpathPoint::xyz(DVec3::new(0.0, 0.0, 30.0), MotionType::Rapid).with_rotary(Some(0.0)),
            ToolpathPoint::xyz(DVec3::new(0.0, 0.0, 25.0), MotionType::Feed).with_rotary(Some(0.0)),
            ToolpathPoint::xyz(DVec3::new(1.0, 0.0, 25.0), MotionType::Feed).with_rotary(Some(30.0)),
            ToolpathPoint::xyz(DVec3::new(2.0, 0.0, 25.0), MotionType::Feed).with_rotary(Some(60.0)),
        ];
        let text = "( CAMbene export: Wickeln )\nG21 (mm)\nG90 (absolute)\nG17 (XY)\nG54\nG64 P0.0100 Q0\nT2 M6\nG43 H2\no100 if [#5422 LT 40.0000]\n  G0 Z40.0000\no100 endif\nG0 X0.0000 Y0.0000 A0.000\nS10000\nM3\nG0 X0.0000 Y0.0000 Z30.0000 A0.000\nG1 X0.0000 Y0.0000 Z25.0000 A0.000 F500.000\nG93\nG1 X1.0000 Y0.0000 Z25.0000 A30.000 F38.1\nG1 X2.0000 Y0.0000 Z25.0000 A60.000 F38.1\nG94\nM5\nM2\n".to_string();
        let b = ProgramSection { title: "Wickeln".into(), text, wcs_points: pts, slot: Some(WcsSlot::G54), rotary: Some(0.0), simultaneous: true, tool: Some(2), tool_key: Some(2), comp: None, measure: None };
        let c = section("Fase", 5.0, WcsSlot::G54, Some(60.0), 3, true);
        let secs = [a, b, c];
        let prog = compose_program(&secs, &f).unwrap();
        verify_program(&prog, &secs, &f).unwrap_or_else(|e| panic!("{e}\n{prog}"));
        // Before the simultaneous section: released, turned, not clamped.
        let i = prog.find("G0 A0.000\n").unwrap();
        assert!(prog[..i].ends_with("M65 P0\n"), "{prog}");
        assert!(!prog[i..].starts_with("G0 A0.000\nM64"), "{prog}");
        // After it: the positioned section clamps at 60°.
        let k = prog.find("G0 A60.000\nM64 P0\n").expect("clamped again");
        assert!(k > i);
        // An angle that differs from the released one.
        let bad = prog.replacen("A30.000 F38.1", "A31.000 F38.1", 1);
        assert!(verify_program(&bad, &secs, &f).is_err());
        // A on a move of a positioned section.
        let bad = prog.replacen("G1 X15.0000 Y0.0000 Z-1.0000", "G1 X15.0000 Y0.0000 Z-1.0000 A60", 1);
        assert_ne!(bad, prog);
        assert!(verify_program(&bad, &secs, &f).is_err());
        // An angle of the section outside the limits.
        let mut far = secs.clone();
        far[1].wcs_points[3].rotary_deg = Some(130.0);
        assert!(compose_program(&far, &f).is_err());
    }

    /// A control that counts the other way (A = −θ) with a travel of 0…180°:
    /// θ −90° is A90 and inside, θ 90° is A-90 and refused — for positioned
    /// and simultaneous sections, when written and when read back.
    #[test]
    fn a_reversed_axis_keeps_to_the_travel_of_the_control() {
        let axis = crate::cam::machine_kinematics::RotaryAxis {
            name: RotaryAxisName::A,
            axis_machine: DVec3::X,
            limits_deg: Some((0.0, 180.0)),
            center_wcs: None,
            reversed: true,
            chuck: None,
        };
        assert_eq!(axis.travel_theta(), Some((-180.0, 0.0)));
        let f = ProgramFrame { travel_theta: axis.travel_theta(), reversed: true, ..frame(true) };
        let turning = |deg: f64| {
            let pts = vec![
                ToolpathPoint::xyz(DVec3::new(0.0, 0.0, 30.0), MotionType::Rapid).with_rotary(Some(0.0)),
                ToolpathPoint::xyz(DVec3::new(0.0, 0.0, 25.0), MotionType::Feed).with_rotary(Some(0.0)),
                ToolpathPoint::xyz(DVec3::new(1.0, 0.0, 25.0), MotionType::Feed).with_rotary(Some(deg)),
            ];
            let text = format!("( CAMbene export: Wickeln )\nG21 (mm)\nG90 (absolute)\nG17 (XY)\nG54\nG64 P0.0100 Q0\nT2 M6\nG43 H2\no100 if [#5422 LT 40.0000]\n  G0 Z40.0000\no100 endif\nG0 X0.0000 Y0.0000 A0.000\nS10000\nM3\nG0 X0.0000 Y0.0000 Z30.0000 A0.000\nG1 X0.0000 Y0.0000 Z25.0000 A0.000 F500.000\nG93\nG1 X1.0000 Y0.0000 Z25.0000 A{:.3} F38.1\nG94\nM5\nM2\n", -deg);
            ProgramSection { title: "Wickeln".into(), text, wcs_points: pts, slot: Some(WcsSlot::G54), rotary: Some(0.0), simultaneous: true, tool: Some(2), tool_key: Some(2), comp: None, measure: None }
        };
        let at = |deg: f64| section("Fase", 5.0, WcsSlot::G54, Some(deg), 1, true);
        for (inside, word) in [([at(-90.0)], "G0 A90.000\n"), ([turning(-170.0)], " A170.000 F38.1")] {
            let prog = compose_program(&inside, &f).unwrap_or_else(|e| panic!("{e}"));
            assert!(prog.contains(word), "{prog}");
            verify_program(&prog, &inside, &f).unwrap_or_else(|e| panic!("{e}\n{prog}"));
        }
        for (outside, says) in [([at(90.0)], "-90.000"), ([turning(170.0)], "-170.000")] {
            let e = compose_program(&outside, &f).unwrap_err();
            assert!(e.contains(says) && e.contains("0.0") && e.contains("180.0"), "{e}");
            // Written without the limits, read back with them: refused too.
            let prog = compose_program(&outside, &ProgramFrame { travel_theta: None, ..f.clone() }).unwrap();
            let e = verify_program(&prog, &outside, &f).unwrap_err();
            assert!(e.contains(says), "{e}");
        }
    }

    /// An axis without limits is endless (accepted 2026-12-11): a positioned
    /// section runs without travel limits and is taken there the shortest
    /// way, whole turns from its released angle; the read-back accepts that.
    #[test]
    fn endless_axis_positions_the_shortest_way() {
        let f = ProgramFrame { travel_theta: None, ..frame(true) };
        let a = section("Planen", 0.0, WcsSlot::G54, Some(-170.0), 1, true);
        let pts = vec![
            ToolpathPoint::xyz(DVec3::new(0.0, 0.0, 30.0), MotionType::Rapid).with_rotary(Some(0.0)),
            ToolpathPoint::xyz(DVec3::new(0.0, 0.0, 25.0), MotionType::Feed).with_rotary(Some(0.0)),
            ToolpathPoint::xyz(DVec3::new(1.0, 0.0, 25.0), MotionType::Feed).with_rotary(Some(200.0)),
            ToolpathPoint::xyz(DVec3::new(2.0, 0.0, 25.0), MotionType::Feed).with_rotary(Some(400.0)),
        ];
        let text = "( CAMbene export: Drehen )\nG21 (mm)\nG90 (absolute)\nG17 (XY)\nG54\nG64 P0.0100 Q0\nT2 M6\nG43 H2\no100 if [#5422 LT 40.0000]\n  G0 Z40.0000\no100 endif\nG0 X0.0000 Y0.0000 A0.000\nS10000\nM3\nG0 X0.0000 Y0.0000 Z30.0000 A0.000\nG1 X0.0000 Y0.0000 Z25.0000 A0.000 F500.000\nG93\nG1 X1.0000 Y0.0000 Z25.0000 A200.000 F38.1\nG1 X2.0000 Y0.0000 Z25.0000 A400.000 F38.1\nG94\nM5\nM2\n".to_string();
        let b = ProgramSection { title: "Drehen".into(), text, wcs_points: pts, slot: Some(WcsSlot::G54), rotary: Some(0.0), simultaneous: true, tool: Some(2), tool_key: Some(2), comp: None, measure: None };
        let c = section("Fase", 5.0, WcsSlot::G54, Some(60.0), 3, true);
        let secs = [a, b, c];
        let prog = compose_program(&secs, &f).unwrap_or_else(|e| panic!("{e}"));
        verify_program(&prog, &secs, &f).unwrap_or_else(|e| panic!("{e}\n{prog}"));
        // The first position as released; after 400° the axis goes on to
        // 420° (= 60°) instead of turning back.
        assert!(prog.contains("G0 A-170.000\nM64 P0\n"), "{prog}");
        assert!(prog.contains("G0 A420.000\nM64 P0\n"), "{prog}");
        assert!(!prog.contains("G0 A60.000"), "{prog}");
        // Not whole turns away: refused.
        let bad = prog.replacen("G0 A420.000", "G0 A421.000", 1);
        assert!(verify_program(&bad, &secs, &f).is_err());
    }

    #[test]
    fn verification_refuses_unsafe_programs() {
        let f = frame(true);
        let secs = [section("Planen", 0.0, WcsSlot::G54, Some(0.0), 1, true), section("Fase", 5.0, WcsSlot::G55, Some(90.0), 2, true)];
        let text = compose_program(&secs, &f).unwrap();
        // The rotary axis moving without the retract.
        let bad = text.replacen("G53 G0 Z0.0000\nM65 P0\nG0 A90.000", "M65 P0\nG0 A90.000", 1);
        assert!(verify_program(&bad, &secs, &f).unwrap_err().contains("Rückzug"));
        // … while cutting.
        let bad = text.replacen("G1 X15.0000 Y0.0000 Z-1.0000", "G1 X15.0000 Y0.0000 Z-1.0000 A10", 1);
        assert!(verify_program(&bad, &secs, &f).is_err());
        // A move that differs from the released one.
        let bad = text.replacen("Z-1.0000 F500.000", "Z-1.5000 F500.000", 1);
        assert!(verify_program(&bad, &secs, &f).unwrap_err().contains("weicht"));
        // Wrong length offset.
        let bad = text.replacen("G43 H2", "G43 H1", 1);
        assert!(verify_program(&bad, &secs, &f).unwrap_err().contains("G43"));
        // Angle outside the limits.
        let mut far = secs.clone();
        far[1].rotary = Some(150.0);
        assert!(compose_program(&far, &f).unwrap_err().contains("Achsgrenzen"));
    }

    #[test]
    fn arcs_are_read_back_against_the_released_moves() {
        // Half a circle about (10, 0), r 4, CCW from (14, 0) at Z −1 in 60 moves.
        let mut pts = vec![
            ToolpathPoint::xyz(DVec3::new(14.0, 0.0, 5.0), MotionType::Rapid),
            ToolpathPoint::xyz(DVec3::new(14.0, 0.0, -1.0), MotionType::Feed),
        ];
        for i in 1..=60 {
            let a = std::f64::consts::PI * i as f64 / 60.0;
            let r4 = |v: f64| (v * 1e4).round() / 1e4;
            pts.push(ToolpathPoint::xyz(DVec3::new(r4(10.0 + 4.0 * a.cos()), r4(4.0 * a.sin()), -1.0), MotionType::Feed));
        }
        let mut sec = section("Kreis", 0.0, WcsSlot::G54, Some(0.0), 1, true);
        sec.text = sec.text.replace(
            "G0 X0.0000 Y0.0000\nS10000\nM3\nG0 X0.0000 Y0.0000 Z5.0000\nG1 X0.0000 Y0.0000 Z-1.0000 F500.000\nG1 X10.0000 Y0.0000 Z-1.0000\n",
            "G0 X14.0000 Y0.0000\nS10000\nM3\nG0 X14.0000 Y0.0000 Z5.0000\nG1 X14.0000 Y0.0000 Z-1.0000 F500.000\nG3 X6.0000 Y0.0000 Z-1.0000 I-4.0000 J0.0000\n",
        );
        assert!(sec.text.contains("G3 X6"), "{}", sec.text);
        sec.wcs_points = pts;
        let secs = [sec];
        let f = frame(true);
        let text = compose_program(&secs, &f).unwrap();
        verify_program(&text, &secs, &f).unwrap();
        // The other direction, another centre, a helix instead of the
        // plane arc: no longer the released moves.
        for bad in [
            text.replacen("G3 X6", "G2 X6", 1),
            text.replacen("I-4.0000 J0.0000", "I-4.0000 J0.5000", 1),
            text.replacen("G3 X6.0000 Y0.0000 Z-1.0000", "G3 X6.0000 Y0.0000 Z-1.5000", 1),
        ] {
            assert_ne!(bad, text);
            assert!(verify_program(&bad, &secs, &f).is_err(), "{bad}");
        }
    }

    #[test]
    fn one_offset_on_the_axis_turns_the_coordinates() {
        // Base offset at (10, 20, 30), A about X through (0, 40, 5) in base
        // coordinates; a setup turned by 90°.
        let base = WcsFrame { origin: DVec3::new(10.0, 20.0, 30.0), orientation: DQuat::IDENTITY };
        let f = offset_frame_on_axis(&base, DVec3::X, DVec3::new(0.0, 40.0, 5.0), 90.0);
        let c = base.wcs_to_world(DVec3::new(0.0, 40.0, 5.0));
        let turn = DQuat::from_axis_angle(DVec3::X, 90f64.to_radians());
        for p in [DVec3::new(15.0, 25.0, 35.0), DVec3::new(-3.0, 70.0, 12.0)] {
            // Where the point stands after the turn, read in the base offset.
            let want = base.world_to_wcs(c + turn * (p - c));
            assert!((f.world_to_wcs(p) - want).length() < 1e-9);
        }
        // Points on the axis do not move.
        assert!((f.world_to_wcs(c) - base.world_to_wcs(c)).length() < 1e-9);
        f.validate_rigid().unwrap();
    }

    /// Radius compensation: exactly as released. On elsewhere, on the other
    /// side, not off again, another value or limit: refused.
    #[test]
    fn compensation_only_as_released() {
        use crate::cam::cutter_comp::{head, Plan, Run, Side};
        let f = frame(false);
        let mut s = section("Kontur", 0.0, WcsSlot::G54, None, 1, false);
        let plan = Plan { value: 0.02, runs: vec![Run { from: 0, to: 3, side: Side::Left }] };
        let first = "G0 X0.0000 Y0.0000 Z5.0000\n";
        s.text = s.text.replacen("G17 (XY)\n", &format!("G17 (XY)\n{}", head(0.02)), 1);
        s.text = s.text.replacen(first, &format!("{}\n{first}", Side::Left.line()), 1).replacen("M5\nM2\n", "G40\nM5\nM2\n", 1);
        s.comp = Some(plan.clone());
        let secs = [s];
        let text = compose_program(&secs, &f).unwrap();
        verify_program(&text, &secs, &f).unwrap_or_else(|e| panic!("{e}\n{text}"));
        let on = format!("{}\n", Side::Left.line());
        let last = "G1 X10.0000 Y0.0000 Z-1.0000\n";
        assert!(text.contains(&format!("{on}{first}")) && text.contains(&format!("{last}G40\n")), "{text}");
        for (what, bad) in [
            ("side", text.replace("G41.1", "G42.1")),
            ("radius", text.replace("D[2*#<korrektur>]", "D[20*#<korrektur>]")),
            ("missing", text.replace(&on, "")),
            ("later", text.replace(&format!("{on}{first}"), &format!("{first}{on}"))),
            ("not off", text.replace(&format!("{last}G40\n"), last)),
            ("off early", text.replace(&format!("{last}G40\n"), &format!("G40\n{last}"))),
            ("value", text.replace("=0.0200", "=0.0300")),
            ("limit", text.replace("GT 0.2000", "GT 2.0000")),
            ("no stop", text.replacen("\nM2\no", "\no", 1)),
            ("twice", text.replace(&on, &format!("#<korrektur>=0.0200\n{on}"))),
        ] {
            assert_ne!(bad, text, "{what}");
            assert!(verify_program(&bad, &secs, &f).is_err(), "{what}:\n{bad}");
        }
        // Not released with it: refused, too.
        let mut plain = secs.to_vec();
        plain[0].comp = None;
        assert!(verify_program(&text, &plain, &f).is_err());
        let mut other = secs.to_vec();
        other[0].comp = Some(Plan { runs: vec![Run { to: 2, ..plan.runs[0] }], ..plan });
        assert!(verify_program(&text, &other, &f).is_err());
    }
}

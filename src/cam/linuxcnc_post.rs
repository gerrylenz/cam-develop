//! LinuxCNC program frame around a checked export text.
//!
//! Tool change by the machine's setting:
//! - manual (default): no T/M6/G43/G49 — the length state is the one the tool
//!   was touched off with; the program stops (M0) with a message before the
//!   spindle starts;
//! - M6: `T… M6` and `G43 H…` (lengths from the control's tool table); the
//!   `G43` can be left out when the control's M6 applies the length itself;
//!   by hand with a tool length sensor: the program measures the tool after
//!   the stop (see `tool_sensor`);
//! - `G64 P… Q0`: path blending limited to the tolerance, no segment merging
//!   (without P LinuxCNC may round corners without limit);
//! - dwell after the spindle start;
//! - first approach: up to `safe_z` if the tool is lower (`#5422` = current Z in
//!   the active offset), then XY, then Z;
//! - tapping (a tap's in / `M4` / out / `M3`): with a spindle encoder one
//!   `G33.1 … K pitch` (LinuxCNC rigid tapping: in synchronised with the
//!   spindle, reversal and return to the start height included); with a
//!   floating tap holder the moves stay, overrides off (`M49` … `M48`) and
//!   no dwell at the reversal (the holder would stretch while the feed
//!   stands);
//! - drilling cycles (machine setting): a drill's rapid to R, pecks with
//!   rapids to R and back, feed to the bottom and rapid back to the start
//!   height become `G98 G81` / `G98 G83 … R… Q…` and `G80`, when they are
//!   exactly the cycle (see `drill_cycle`); otherwise the moves stay;
//! - arcs (machine setting): runs of feed moves on a circle or helix
//!   become `G2` / `G3 … I J` within the tolerances of `arc_fit`.

use crate::cam::export_fidelity::{PLANE_LINE, comment_text};

/// Allowed blending deviation [mm].
pub const PATH_TOLERANCE_MM: f64 = 0.01;
/// Clearance of the first approach above stock and fixtures [mm].
pub const APPROACH_CLEARANCE_MM: f64 = 5.0;

#[derive(Debug, Clone)]
pub struct LinuxCncPost {
    pub tool_label: String,
    /// Height of the first XY move in program coordinates [mm].
    pub safe_z: f64,
    pub spindle_start_s: f64,
    pub tool_change: crate::cam::tool_library::ToolChangeMode,
    /// With M6: write `G43 H…` after the change.
    pub g43: bool,
    /// T number of the tool (needed for M6).
    pub tool_number: Option<u32>,
    /// A tap: how the machine taps, and the tap's pitch [mm].
    pub tapping: Option<(crate::cam::tapping::TappingMode, f64)>,
    /// A drill on a machine set to drilling cycles: write G81 / G83.
    pub drill_cycles: bool,
    /// Write runs on a circle or helix as G2 / G3.
    pub arcs: bool,
    /// Radius compensation for the wear round these moves.
    pub comp: Option<crate::cam::cutter_comp::Plan>,
    /// Change by hand: measure the tool on the sensor after the stop; the
    /// text says which way a wide cutter's edge has to point.
    pub measure: Option<(crate::cam::tool_sensor::Block, Option<&'static str>)>,
}

/// Largest number of moves one arc replaces (bounds the search).
const ARC_MAX_MOVES: usize = 2000;

/// The longest arc from `start` over the feed lines from `i` on: the arc,
/// the lines it takes, the F word of its first line.
fn arc_at<'a>(lines: &[&'a str], i: usize, start: glam::DVec3) -> Option<(crate::cam::arc_fit::Arc, usize, Option<&'a str>)> {
    use crate::cam::toolpath::MotionType;
    let mut pts = vec![start];
    let mut f = None;
    let mut best = None;
    for (k, line) in lines[i..].iter().enumerate().take(ARC_MAX_MOVES) {
        let Some((MotionType::Feed, p, fw)) = move_of(line.trim()) else {
            break;
        };
        if fw.is_some() {
            if k > 0 {
                break;
            }
            f = fw;
        }
        pts.push(p);
        if pts.len() > crate::cam::arc_fit::MIN_MOVES {
            match crate::cam::arc_fit::Arc::fit(&pts) {
                Some(a) => best = Some((a, k + 1)),
                // Longer runs of it would cover these points too.
                None if best.is_some() => break,
                None => {}
            }
        }
        if best.is_none() && pts.len() > crate::cam::arc_fit::MIN_MOVES + 1 {
            break;
        }
    }
    best.map(|(a, n)| (a, n, f))
}

/// A `G0` / `G1` line `X Y Z [F]`: motion, position, F word.
fn move_of(body: &str) -> Option<(crate::cam::toolpath::MotionType, glam::DVec3, Option<&str>)> {
    use crate::cam::toolpath::MotionType;
    let mut w = body.split_whitespace();
    let m = match w.next()? {
        "G0" => MotionType::Rapid,
        "G1" => MotionType::Feed,
        _ => return None,
    };
    let num = |t: Option<&str>, c: char| t?.strip_prefix(c)?.parse::<f64>().ok();
    let (x, y, z) = (num(w.next(), 'X')?, num(w.next(), 'Y')?, num(w.next(), 'Z')?);
    let f = match w.next() {
        None => None,
        Some(t) if t.starts_with('F') && m == MotionType::Feed => Some(t),
        Some(_) => return None,
    };
    w.next().is_none().then_some((m, glam::DVec3::new(x, y, z), f))
}

/// The drilling cycle starting at line `i` (the rapid to R) from `start`:
/// the cycle, the lines it takes, its F word.
fn cycle_at<'a>(lines: &[&'a str], i: usize, start: glam::DVec3) -> Option<(crate::cam::drill_cycle::DrillCycle, usize, Option<&'a str>)> {
    use crate::cam::toolpath::MotionType;
    let mut moves = Vec::new();
    let mut f = None;
    for (k, line) in lines[i..].iter().enumerate() {
        let (m, p, fw) = move_of(line.trim())?;
        if (p.x - start.x).abs() > 1e-9 || (p.y - start.y).abs() > 1e-9 {
            return None;
        }
        if let Some(fw) = fw {
            // One feed for the whole cycle: on its first feed only.
            if f.is_some() || moves.iter().any(|(_, m)| *m == MotionType::Feed) {
                return None;
            }
            f = Some(fw);
        }
        moves.push((p, m));
        if k > 0 && m == MotionType::Rapid && (p.z - start.z).abs() <= 1e-9 {
            let c = crate::cam::drill_cycle::DrillCycle::recognize(start.x, start.y, start.z, &moves)?;
            return Some((c, k + 1, f));
        }
    }
    None
}

/// The word of `letter` in a line, as written.
fn word_of<'a>(body: &'a str, letter: char) -> Option<&'a str> {
    body.split_whitespace().find_map(|w| w.strip_prefix(letter))
}

/// Z word of a `G0`/`G1` line.
fn z_of(body: &str) -> Option<f64> {
    body.split_whitespace().find_map(|w| w.strip_prefix('Z')?.parse().ok())
}

/// The Z word's value text of a line, as written.
fn z_of_word(body: &str) -> String {
    body.split_whitespace().find_map(|w| w.strip_prefix('Z')).unwrap_or("").to_string()
}

/// X and Y words of a `G1` line.
fn xy_of(body: &str) -> Option<(&str, &str)> {
    let mut w = body.split_whitespace();
    (w.next()? == "G1").then_some(())?;
    let (x, y) = (w.next()?, w.next()?);
    (x.starts_with('X') && y.starts_with('Y')).then_some((x, y))
}

impl LinuxCncPost {
    /// `text` must be a one-tool program of `format_prepared_export`.
    pub fn apply(&self, text: &str) -> Result<String, String> {
        if !self.safe_z.is_finite()
            || !(self.spindle_start_s.is_finite() && self.spindle_start_s >= 0.0)
        {
            return Err(t!("post.bad_safe_z").into());
        }
        let mut out = String::with_capacity(text.len() + 512);
        let (mut header, mut tool_seen, mut moved) = (false, false, false);
        let lines: Vec<&str> = text.split_inclusive('\n').collect();
        let mut skip = 0usize;
        let mut last_z: Option<f64> = None;
        let mut last_pos: Option<glam::DVec3> = None;
        let (mut last_s, mut last_f): (Option<f64>, Option<f64>) = (None, None);
        let mut last_spindle = "";
        // Number of the released move on each line, and the compensation.
        let is_move = |l: &str| l.starts_with("G0 ") || l.starts_with("G1 ");
        let mut n_moves = 0usize;
        let nth: Vec<Option<usize>> = lines
            .iter()
            .map(|l| {
                is_move(l.trim()).then(|| {
                    n_moves += 1;
                    n_moves - 1
                })
            })
            .collect();
        let runs = self.comp.as_ref().map_or(&[][..], |c| &c.runs[..]);
        let mut comp_on = false;
        for (i, line) in lines.iter().copied().enumerate() {
            if skip > 0 {
                skip -= 1;
                continue;
            }
            let body = line.trim();
            let at_move = nth[i].or((body == "M2").then_some(n_moves));
            if let Some(m) = at_move {
                if comp_on && runs.iter().any(|r| r.to == m) {
                    out.push_str("G40\n");
                    comp_on = false;
                }
                if let Some(r) = runs.iter().find(|r| r.from == m) {
                    if comp_on || !moved {
                        return Err(t!("cutter_comp.no_entry").into());
                    }
                    out.push_str(&format!("{}\n", r.side.line()));
                    comp_on = true;
                }
            }
            // Modal S and F as written (a tap's feed must be S × pitch).
            if !body.starts_with('(') {
                for w in body.split_whitespace() {
                    if let Some(v) = w.strip_prefix('S').and_then(|v| v.parse().ok()) {
                        last_s = Some(v);
                    } else if let Some(v) = w.strip_prefix('F').and_then(|v| v.parse().ok()) {
                        last_f = Some(v);
                    }
                }
            }
            if let Some((mode, pitch)) = self.tapping.filter(|_| moved) {
                use crate::cam::tapping::TappingMode;
                let at = |k: usize| lines.get(i + k).map_or("", |l| l.trim());
                if body == "M4" {
                    return Err(t!("post.tap_pattern").into());
                }
                if at(1) == "M4" {
                    // in / M4 / out to the start height / M3, on one axis.
                    let (Some(xy), Some(zb), Some(z_start)) = (xy_of(body), z_of(body), last_z) else {
                        return Err(t!("post.tap_pattern").into());
                    };
                    let back = at(2);
                    if xy_of(back) != Some(xy)
                        || z_of(back).is_none_or(|z| (z - z_start).abs() > 1e-9)
                        || at(3) != "M3"
                        || z_start <= zb
                    {
                        return Err(t!("post.tap_pattern").into());
                    }
                    // Feed per revolution = the tap's pitch.
                    match (last_s, last_f) {
                        (Some(s), Some(f)) if s > 0.0 && (f / s - pitch).abs() <= 1e-3 => {}
                        _ => {
                            return Err(t!(
                                "post.tap_feed",
                                f = last_f.map_or("–".into(), |f| format!("{f:.1}")),
                                s = last_s.map_or("–".into(), |s| format!("{s:.0}")),
                                p = format!("{pitch:.4}")
                            ))
                        }
                    }
                    let f = body.split_whitespace().find(|w| w.starts_with('F'));
                    match mode {
                        TappingMode::Unset => return Err(t!("post.tapping_unset").into()),
                        TappingMode::Rigid => {
                            if let Some(f) = f {
                                out.push_str(&format!("{f}\n"));
                            }
                            out.push_str(&format!("G33.1 {} {} Z{} K{pitch:.4}\n", xy.0, xy.1, &z_of_word(body)));
                        }
                        TappingMode::Floating => {
                            out.push_str("M49\n");
                            out.push_str(line);
                            out.push_str(lines[i + 1]);
                            out.push_str(lines[i + 2]);
                            out.push_str(lines[i + 3]);
                            out.push_str("M48\n");
                            if self.spindle_start_s > 0.0 {
                                out.push_str(&format!("G4 P{:.1}\n", self.spindle_start_s));
                            }
                        }
                    }
                    last_spindle = "M3";
                    skip = 3;
                    continue;
                }
            }
            // Arc: a run of feeds on a circle / helix from the current point.
            if self.arcs && moved && body.starts_with("G1 ") {
                if let Some((a, n, f)) = last_pos.and_then(|s| arc_at(&lines, i, s)) {
                    let end = lines[i + n - 1].trim();
                    let (xw, yw, zw) = (word_of(end, 'X').unwrap_or(""), word_of(end, 'Y').unwrap_or(""), word_of(end, 'Z').unwrap_or(""));
                    let (ci, cj) = (a.center.0 - a.start.x, a.center.1 - a.start.y);
                    out.push_str(&format!(
                        "{} X{xw} Y{yw} Z{zw} I{:.4} J{:.4}{}\n",
                        if a.ccw { "G3" } else { "G2" },
                        ci + 0.0,
                        cj + 0.0,
                        f.map_or(String::new(), |f| format!(" {f}"))
                    ));
                    last_pos = Some(a.end);
                    last_z = Some(a.end.z);
                    skip = n - 1;
                    continue;
                }
            }
            // Drilling cycle: from the start point above R on the hole axis.
            if self.drill_cycles && moved && body.starts_with("G0 ") {
                if let Some((c, n, f)) = last_pos.and_then(|s| cycle_at(&lines, i, s).map(|r| (r, s))).map(|(r, _)| r) {
                    let first = lines[i].trim();
                    let bottom = lines[i..i + n]
                        .iter()
                        .rev()
                        .find(|l| l.trim().starts_with("G1"))
                        .and_then(|l| word_of(l.trim(), 'Z'))
                        .unwrap_or("");
                    let (xw, yw, rw) = (word_of(first, 'X').unwrap_or(""), word_of(first, 'Y').unwrap_or(""), word_of(first, 'Z').unwrap_or(""));
                    if let Some(f) = f {
                        out.push_str(&format!("{f}\n"));
                    }
                    match c.q {
                        None => out.push_str(&format!("G98 G81 X{xw} Y{yw} Z{bottom} R{rw}\n")),
                        Some(q) => out.push_str(&format!("G98 G83 X{xw} Y{yw} Z{bottom} R{rw} Q{q:.4}\n")),
                    }
                    out.push_str("G80\n");
                    skip = n - 1;
                    continue;
                }
            }
            if body.starts_with("G0") || body.starts_with("G1") {
                if let Some(z) = z_of(body) {
                    last_z = Some(z);
                }
                match move_of(body) {
                    Some((_, p, _)) => last_pos = Some(p),
                    // A move with a rotary word (4-axis simultaneous): its
                    // tip relative to the program frame is not this XYZ
                    // alone — no arc or cycle starts from it.
                    None if ['A', 'B', 'C'].iter().any(|c| word_of(body, *c).is_some()) => last_pos = None,
                    None => {}
                }
            }
            // True for the checked text, not for the program frame.
            if body.starts_with("( no G2/G3, no G64") {
                if self.arcs {
                    out.push_str("( arcs G2/G3 within 0.007 mm of the checked path; path blending limited by G64 P )\n");
                } else {
                    out.push_str("( no G2/G3; path blending limited by G64 P )\n");
                }
                continue;
            }
            if body.starts_with('T') && body.ends_with("M6") {
                if tool_seen || moved {
                    return Err(t!("post.tool_change_in_path").into());
                }
                tool_seen = true;
                continue;
            }
            if !moved && (body.starts_with("G0 X") || body.starts_with("G1 X")) {
                moved = true;
                let mut w = body.split_whitespace().skip(1);
                let (Some(x), Some(y)) = (w.next(), w.next()) else {
                    return Err(t!("post.first_block_no_xy").into());
                };
                if !y.starts_with('Y') {
                    return Err(t!("post.first_block_no_xy").into());
                }
                // 4-axis simultaneous: the first block's angle is taken up
                // at the safe height with the XY approach.
                let a = body
                    .split_whitespace()
                    .find(|t| t.starts_with('A') || t.starts_with('B'))
                    .map(|t| format!(" {t}"))
                    .unwrap_or_default();
                let z = self.safe_z;
                out.push_str(&format!(
                    "o100 if [#5422 LT {z:.4}]\n  G0 Z{z:.4}\no100 endif\nG0 {x} {y}{a}\n"
                ));
            }
            out.push_str(line);
            if let Some(c) = self.comp.as_ref().filter(|_| body == "G94 G40 G80") {
                out.push_str(&crate::cam::cutter_comp::head(c.value));
            }
            if line == PLANE_LINE {
                header = true;
                out.push_str(&format!("G64 P{PATH_TOLERANCE_MM:.4} Q0\n"));
                match self.tool_change {
                    crate::cam::tool_library::ToolChangeMode::ManualTouchOff => {
                        let tool = comment_text(&self.tool_label);
                        let msg = match &self.measure {
                            None => t!("post.manual_change_msg", tool = tool),
                            Some((_, None)) => t!("post.sensor_change_msg", tool = tool),
                            Some((_, Some(edge))) => t!("post.sensor_change_edge_msg", tool = tool, edge = edge),
                        };
                        out.push_str(&format!("(MSG, {})\nM0\n", comment_text(&msg)));
                        if let Some((b, _)) = &self.measure {
                            out.push_str(&b.text());
                        }
                    }
                    crate::cam::tool_library::ToolChangeMode::M6ToolTable => {
                        let Some(n) = self.tool_number else {
                            return Err(t!("post.m6_needs_t").into());
                        };
                        out.push_str(&format!("({})\nT{n} M6\n", comment_text(&self.tool_label)));
                        if self.g43 {
                            out.push_str(&format!("G43 H{n}\n"));
                        }
                    }
                }
            }
            if matches!(body, "M3" | "M4") && self.spindle_start_s > 0.0 && last_spindle != body {
                out.push_str(&format!("G4 P{:.1}\n", self.spindle_start_s));
            }
            if matches!(body, "M3" | "M4" | "M5") {
                last_spindle = if body == "M5" { "" } else { body };
            }
        }
        if comp_on {
            return Err(t!("post.no_header").into());
        }
        if !header || !moved {
            return Err(t!("post.no_header").into());
        }
        Ok(out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cam::tapping::TappingMode;

    fn post(mode: TappingMode, pitch: f64) -> LinuxCncPost {
        LinuxCncPost {
            tool_label: "GB M8".into(),
            safe_z: 20.0,
            spindle_start_s: 2.0,
            tool_change: crate::cam::tool_library::ToolChangeMode::ManualTouchOff,
            g43: true,
            tool_number: Some(162),
            tapping: Some((mode, pitch)),
            drill_cycles: false,
            arcs: false,
            comp: None,
            measure: None,
        }
    }

    /// One tapping move as `format_prepared_export` writes it.
    fn text(f: f64) -> String {
        format!(
            "( CAMbene export: t )\nG21 (mm)\nG90 (absolute)\n{PLANE_LINE}G94 G40 G80\nS320\nM3\nG0 X10.0000 Y5.0000 Z10.0000\nG0 X10.0000 Y5.0000 Z2.0000\nG1 X10.0000 Y5.0000 Z-15.0000 F{f:.3}\nM4\nG1 X10.0000 Y5.0000 Z2.0000\nM3\nG0 X10.0000 Y5.0000 Z10.0000\nM5\nM2\n"
        )
    }

    #[test]
    fn rigid_tapping_is_one_g33_1() {
        let out = post(TappingMode::Rigid, 1.25).apply(&text(400.0)).unwrap();
        assert!(out.contains("F400.000\nG33.1 X10.0000 Y5.0000 Z-15.0000 K1.2500\nG0 X10.0000 Y5.0000 Z10.0000\n"), "{out}");
        assert!(!out.lines().any(|l| l == "M4"), "{out}");
        // Only the spindle start dwells.
        assert_eq!(out.matches("G4 P2.0").count(), 1, "{out}");
    }

    #[test]
    fn floating_tapping_keeps_the_moves_without_dwell_at_the_reversal() {
        let out = post(TappingMode::Floating, 1.25).apply(&text(400.0)).unwrap();
        assert!(
            out.contains("M49\nG1 X10.0000 Y5.0000 Z-15.0000 F400.000\nM4\nG1 X10.0000 Y5.0000 Z2.0000\nM3\nM48\nG4 P2.0\n"),
            "{out}"
        );
        assert_eq!(out.matches("G4 P2.0").count(), 2, "{out}");
    }

    /// 2026-12-18: with M6 the `G43 H…` is optional (a control whose M6
    /// remap sets the length itself).
    #[test]
    fn m6_writes_g43_only_when_asked() {
        use crate::cam::tool_library::ToolChangeMode;
        let m6 = LinuxCncPost { tapping: None, tool_change: ToolChangeMode::M6ToolTable, ..post(TappingMode::Rigid, 1.0) };
        let with = m6.apply(&text(320.0)).unwrap();
        assert!(with.contains("T162 M6\nG43 H162\n"), "{with}");
        let without = LinuxCncPost { g43: false, ..m6 }.apply(&text(320.0)).unwrap();
        assert!(without.contains("T162 M6\n") && !without.contains("G43"), "{without}");
    }

    #[test]
    fn tapping_refused_when_feed_pitch_or_setting_do_not_fit() {
        // F/S = 1.0 for a 1.25 tap: the path is not for this tap.
        assert!(post(TappingMode::Rigid, 1.25).apply(&text(320.0)).is_err());
        assert!(post(TappingMode::Unset, 1.25).apply(&text(400.0)).is_err());
        // An M4 that is no tapping reversal.
        let odd = text(400.0).replace("M3\nG0 X10.0000 Y5.0000 Z10.0000\nM5", "M3\nG0 X10.0000 Y5.0000 Z10.0000\nM4\nM5");
        assert!(post(TappingMode::Floating, 1.25).apply(&odd).is_err());
        // Not a tap: the moves stay, every spindle start dwells (as before).
        let plain = LinuxCncPost { tapping: None, ..post(TappingMode::Rigid, 1.25) };
        assert!(plain.apply(&text(400.0)).unwrap().contains("\nM4\nG4 P2.0\nG1 X10.0000 Y5.0000 Z2.0000\n"));
    }

    fn drill_text(moves: &str) -> String {
        format!("( CAMbene export: d )\nG21 (mm)\nG90 (absolute)\n{PLANE_LINE}G94 G40 G80\nS3000\nM3\nG0 X10.0000 Y5.0000 Z10.0000\n{moves}M5\nM2\n")
    }

    fn driller() -> LinuxCncPost {
        LinuxCncPost { tapping: None, drill_cycles: true, ..post(TappingMode::Rigid, 1.0) }
    }

    #[test]
    fn drilling_becomes_g81_or_g83() {
        let g81 = drill_text("G0 X10.0000 Y5.0000 Z0.5000\nG1 X10.0000 Y5.0000 Z-8.0000 F120.000\nG0 X10.0000 Y5.0000 Z10.0000\n");
        let out = driller().apply(&g81).unwrap();
        assert!(out.contains("F120.000\nG98 G81 X10.0000 Y5.0000 Z-8.0000 R0.5000\nG80\nM5\n"), "{out}");
        // Pecks of 3 from R 0.5: −2.5, −5.5, then −8.
        let g83 = drill_text(
            "G0 X10.0000 Y5.0000 Z0.5000\nG1 X10.0000 Y5.0000 Z-2.5000 F120.000\nG0 X10.0000 Y5.0000 Z0.5000\nG0 X10.0000 Y5.0000 Z-2.3000\n\
             G1 X10.0000 Y5.0000 Z-5.5000\nG0 X10.0000 Y5.0000 Z0.5000\nG0 X10.0000 Y5.0000 Z-5.3000\nG1 X10.0000 Y5.0000 Z-8.0000\nG0 X10.0000 Y5.0000 Z10.0000\n",
        );
        let out = driller().apply(&g83).unwrap();
        assert!(out.contains("G98 G83 X10.0000 Y5.0000 Z-8.0000 R0.5000 Q3.0000\nG80\n"), "{out}");
        assert!(!out.contains("G1 "), "{out}");
        // Setting off: the moves stay.
        let off = LinuxCncPost { drill_cycles: false, ..driller() }.apply(&g83).unwrap();
        assert!(!off.contains("G83") && off.contains("G1 X10.0000 Y5.0000 Z-5.5000\n"), "{off}");
        // Not exactly a cycle (retract only to Z0.3): the moves stay.
        let odd = g83.replacen("G0 X10.0000 Y5.0000 Z0.5000\nG0 X10.0000 Y5.0000 Z-2.3000", "G0 X10.0000 Y5.0000 Z0.3000\nG0 X10.0000 Y5.0000 Z-2.3000", 1);
        let out = driller().apply(&odd).unwrap();
        assert!(!out.contains("G83") && out.contains("Z0.3000"), "{out}");
    }

    /// Moves on a circle (centre (10, 5), r 4) from the current position.
    fn circle_moves(a0: f64, a1: f64, n: usize, z0: f64, z1: f64) -> String {
        (1..=n)
            .map(|i| {
                let t = i as f64 / n as f64;
                let a = a0 + (a1 - a0) * t;
                let f = if i == 1 { " F300.000" } else { "" };
                format!("G1 X{:.4} Y{:.4} Z{:.4}{f}\n", 10.0 + 4.0 * a.cos(), 5.0 + 4.0 * a.sin(), z0 + (z1 - z0) * t)
            })
            .collect()
    }

    #[test]
    fn circles_become_g2_g3() {
        let arcer = LinuxCncPost { tapping: None, arcs: true, ..post(TappingMode::Rigid, 1.0) };
        // Half a helix turn CCW from (14, 5, -1) down to -2, 120 moves.
        let pre = "G0 X14.0000 Y5.0000 Z10.0000\nG0 X14.0000 Y5.0000 Z-1.0000\n";
        let ccw = drill_text(&format!("{pre}{}G0 X6.0000 Y5.0000 Z10.0000\n", circle_moves(0.0, std::f64::consts::PI, 120, -1.0, -2.0)));
        let out = arcer.apply(&ccw).unwrap();
        assert!(out.contains("G3 X6.0000 Y5.0000 Z-2.0000 I-4.0000 J0.0000 F300.000\n"), "{out}");
        assert!(!out.contains("G1 "), "{out}");
        // The other way round: G2.
        let cw = drill_text(&format!("{pre}{}", circle_moves(0.0, -std::f64::consts::PI, 120, -1.0, -1.0)));
        assert!(arcer.apply(&cw).unwrap().contains("G2 X6.0000 Y5.0000 Z-1.0000 I-4.0000 J0.0000 F300.000\n"));
        // Setting off, or chords too coarse for an arc (sagitta 0.15 mm): lines.
        assert!(!LinuxCncPost { arcs: false, ..arcer.clone() }.apply(&ccw).unwrap().contains("G3"));
        let coarse = drill_text(&format!("{pre}{}", circle_moves(0.0, std::f64::consts::PI, 6, -1.0, -1.0)));
        assert!(!arcer.apply(&coarse).unwrap().contains("G3"));
    }
}


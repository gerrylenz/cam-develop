//! The checked program as events for a post script.
//!
//! The export first builds the program in its own checked form (LinuxCNC
//! words, see `linuxcnc_post` and `nc_program`). Every line of that form is
//! one of a known set; this module turns them into events, each with the
//! line it came from (`raw`). A line of any other form is an error: the
//! checked form and this list must change together.

use serde::Serialize;

/// One event of the program, in order.
#[derive(Debug, Clone, PartialEq, Serialize)]
#[serde(tag = "type", rename_all = "camelCase")]
pub enum Event {
    /// `( … )`: a note for the operator (no effect).
    Comment { text: String, raw: String },
    /// Start of an operation in a program (`(CAMbene section n: … )`).
    Section { index: usize, title: String, raw: String },
    /// Start of a released path (`( CAMbene export: … )`).
    Operation { name: String, raw: String },
    /// `(MSG, …)` not followed by a tool-change stop.
    Message { text: String, raw: String },
    /// `G21`, or `G20` in a program converted to inches.
    Units { unit: String, raw: String },
    /// `G90`.
    Absolute { raw: String },
    /// `G17`.
    Plane { plane: String, raw: String },
    /// `G41.1 D[2*#<korrektur>]` / `G42.1 …` (`side`: left / right), `G40`
    /// (`side` absent): radius compensation for the wear.
    CutterComp { side: Option<String>, raw: String },
    /// `G94 G40 G80`: feed per minute, no compensation, no cycle.
    Modes { raw: String },
    /// `G54` … `G59.3` (index 1 … 9).
    WorkOffset { code: String, index: u32, raw: String },
    /// `G64 P… Q0`: path blending within `tolerance`.
    Blending { tolerance: f64, raw: String },
    /// Tool change: by hand (`(MSG, …)` + `M0`: `message`) or `T… M6`.
    ToolChange { manual: bool, number: Option<u32>, message: Option<String>, raw: String },
    /// `G43 H…`.
    LengthOffset { h: u32, raw: String },
    /// `S…`.
    SpindleSpeed { rpm: f64, raw: String },
    /// `M3` / `M4` / `M5`.
    Spindle { on: bool, dir: Option<String>, raw: String },
    /// `G4 P…` [s].
    Dwell { seconds: f64, raw: String },
    /// `M7` (mist), `M8` (flood), `M9` (off).
    Coolant { mode: String, raw: String },
    /// The first lift of a path: up to `z` if the tool is lower (LinuxCNC:
    /// `o<n> if [#5422 LT z] G0 Z… o<n> endif`). Going down to `z` is safe
    /// too: it is above stock and fixtures.
    SafeLift { z: f64, raw: String },
    /// `G0` with the words as written (`x`/`y`/`z` absent: not written;
    /// `z_expr`: Z as an expression, QtPlasmaC's tube mode).
    Rapid { x: Option<f64>, y: Option<f64>, z: Option<f64>, z_expr: Option<String>, a: Option<f64>, s: Option<f64>, raw: String },
    /// `G1`.
    Linear { x: Option<f64>, y: Option<f64>, z: Option<f64>, z_expr: Option<String>, a: Option<f64>, s: Option<f64>, f: Option<f64>, raw: String },
    /// `G2` (cw) / `G3`; `i`, `j` from the start point.
    Arc { cw: bool, x: f64, y: f64, z: f64, i: f64, j: f64, f: Option<f64>, raw: String },
    /// `F…` alone (before a drilling cycle).
    Feed { f: f64, raw: String },
    /// `G98 G81` / `G98 G83`: back to the start height.
    Drill { x: f64, y: f64, z: f64, r: f64, q: Option<f64>, raw: String },
    /// `G80`.
    CycleOff { raw: String },
    /// `G33.1 … K`: rigid tapping, in and back to the start height.
    RigidTap { x: f64, y: f64, z: f64, pitch: f64, raw: String },
    /// `M49` (off) / `M48` (on): feed and speed overrides.
    Overrides { on: bool, raw: String },
    /// `G93` (inverse time) / `G94`.
    FeedMode { inverse: bool, raw: String },
    /// `G53 G0 Z…`: machine Z (`z_expr`: an expression of the control,
    /// QtPlasmaC's tube mode).
    MachineRetract { z: Option<f64>, z_expr: Option<String>, raw: String },
    /// `G0 A…` alone: the rotary axis to a position.
    Rotary { axis: String, angle: f64, raw: String },
    /// The machine's clamp / release codes of the rotary axis.
    Clamp { code: String, raw: String },
    Unclamp { code: String, raw: String },
    /// `M0` / `M1`.
    Stop { optional: bool, raw: String },
    /// `M2`.
    End { raw: String },
    // Plasma (QtPlasmaC).
    /// `G21 G40 G49 G64 P0.1 G80 G90 G92.1 G94 G97` (P0.05 for the laser).
    PlasmaModes { raw: String },
    /// `M67 E3 Q…` (with the motion: `sync`) / `M68 E3 Q…`: velocity [% of
    /// the cut feed, 0 = full].
    Velocity { percent: f64, sync: bool, raw: String },
    /// `F#<_hal[plasmac.cut-feed-rate]>`: the cut feed of the material.
    CutFeed { raw: String },
    /// `M62`/`M63 P2` (with the motion) or `M64`/`M65 P2`: height control
    /// off / on.
    Thc { off: bool, sync: bool, raw: String },
    /// `M3 $0 S1` / `M5 $0`.
    Torch { on: bool, raw: String },
    /// `M5 $-1`: every torch and spindle off.
    AllOff { raw: String },
    /// `#<name>=value`.
    Parameter { name: String, value: String, raw: String },
    /// `o… if [ … ]` / `o… endif` (not the first lift); also the whole
    /// measuring on the tool length sensor (its lines, `tool_sensor`): lines
    /// only LinuxCNC runs, written as they are.
    Condition { raw: String },
    /// `G38.2 Z… F…`: probe down to `z`.
    Probe { z: f64, f: f64, raw: String },
}

fn num(w: &str, letter: char) -> Option<f64> {
    let v = w.strip_prefix(letter)?;
    // `F[12.345]`: a bracketed number.
    let v = v.strip_prefix('[').and_then(|v| v.strip_suffix(']')).unwrap_or(v);
    v.parse::<f64>().ok().filter(|v| v.is_finite())
}

/// Words of a motion line after its G word: X Y Z A/B/C S F.
struct Words {
    x: Option<f64>,
    y: Option<f64>,
    z: Option<f64>,
    a: Option<f64>,
    s: Option<f64>,
    f: Option<f64>,
    i: Option<f64>,
    j: Option<f64>,
}

fn words<'a>(it: impl Iterator<Item = &'a str>, allowed: &str) -> Option<Words> {
    let mut w = Words { x: None, y: None, z: None, a: None, s: None, f: None, i: None, j: None };
    for t in it {
        let c = t.chars().next()?;
        if !allowed.contains(c) {
            return None;
        }
        let v = Some(num(t, c)?);
        let slot = match c {
            'X' => &mut w.x,
            'Y' => &mut w.y,
            'Z' => &mut w.z,
            'A' | 'B' | 'C' => &mut w.a,
            'S' => &mut w.s,
            'F' => &mut w.f,
            'I' => &mut w.i,
            'J' => &mut w.j,
            _ => return None,
        };
        if slot.is_some() {
            return None;
        }
        *slot = v;
    }
    Some(w)
}

/// The events of the checked program `text`; `clamp` / `unclamp`: the
/// machine's codes of the rotary axis (lines of their own).
pub fn parse(text: &str, clamp: &str, unclamp: &str) -> Result<Vec<Event>, String> {
    let lines: Vec<&str> = text.lines().collect();
    let mut out = Vec::with_capacity(lines.len());
    let mut i = 0;
    // A tool change by hand is the stop before the section's first move.
    let mut moved = false;
    let bad = |no: usize, l: &str| t!("nc_post.canonical_line", line = no + 1, text = l.trim());
    while i < lines.len() {
        let raw = lines[i];
        let l = raw.trim();
        let r = raw.to_string();
        i += 1;
        if l.is_empty() {
            return Err(bad(i - 1, raw));
        }
        if !clamp.trim().is_empty() && l == clamp.trim() {
            out.push(Event::Clamp { code: l.into(), raw: r });
            continue;
        }
        if !unclamp.trim().is_empty() && l == unclamp.trim() {
            out.push(Event::Unclamp { code: l.into(), raw: r });
            continue;
        }
        if let Some(rest) = l.strip_prefix("(MSG,") {
            let text = rest.trim_end_matches(')').trim().to_string();
            if !moved && lines.get(i).map(|n| n.trim()) == Some("M0") {
                i += 1;
                out.push(Event::ToolChange { manual: true, number: None, message: Some(text), raw: format!("{r}\nM0") });
            } else {
                out.push(Event::Message { text, raw: r });
            }
            continue;
        }
        if let Some(rest) = l.strip_prefix(crate::cam::nc_program::SECTION_MARK.trim_end()) {
            let rest = rest.trim().trim_end_matches(')').trim();
            let (n, title) = rest.split_once(':').ok_or_else(|| bad(i - 1, raw))?;
            let index = n.trim().parse().map_err(|_| bad(i - 1, raw))?;
            moved = false;
            out.push(Event::Section { index, title: title.trim().into(), raw: r });
            continue;
        }
        if let Some(name) = l.strip_prefix("( CAMbene export:") {
            moved = false;
            out.push(Event::Operation { name: name.trim_end_matches(')').trim().into(), raw: r });
            continue;
        }
        if l == crate::cam::tool_sensor::START {
            let (_, n) = crate::cam::tool_sensor::Block::read(&lines[i - 1..]).ok_or_else(|| bad(i - 1, raw))?;
            out.push(Event::Condition { raw: lines[i - 1..i - 1 + n].join("\n") });
            i += n - 1;
            continue;
        }
        if l.starts_with('(') && l.ends_with(')') && !l[1..l.len() - 1].contains(['(', ')']) {
            out.push(Event::Comment { text: l[1..l.len() - 1].trim().into(), raw: r });
            continue;
        }
        // A parameter (QtPlasmaC).
        if let Some((name, value)) = l.strip_prefix("#<").and_then(|r| r.split_once(">=")) {
            out.push(Event::Parameter { name: name.into(), value: value.into(), raw: r });
            continue;
        }
        // The conditional first lift: `o<n> if [#5422 LT z]`, one label per
        // section (compose_program numbers them).
        let lift_label = l
            .strip_prefix('o')
            .and_then(|r| r.split_once(" if [#5422 LT "))
            .filter(|(n, _)| !n.is_empty() && n.bytes().all(|b| b.is_ascii_digit()));
        if l.starts_with('o') && lift_label.is_none() && (l.contains(" if [") || l.ends_with(" endif")) {
            out.push(Event::Condition { raw: r });
            continue;
        }
        if let Some((label, cond)) = lift_label {
            let z: f64 = cond.trim_end_matches(']').parse().map_err(|_| bad(i - 1, raw))?;
            let (Some(lift), Some(end)) = (lines.get(i), lines.get(i + 1)) else {
                return Err(bad(i - 1, raw));
            };
            if lift.trim().strip_prefix("G0 Z").and_then(|v| v.parse::<f64>().ok()) != Some(z) || end.trim() != format!("o{label} endif") {
                return Err(bad(i - 1, raw));
            }
            i += 2;
            out.push(Event::SafeLift { z, raw: format!("{r}\n{lift}\n{end}") });
            continue;
        }
        let ev = match l {
            "G21 (mm)" => Event::Units { unit: "mm".into(), raw: r },
            "G20 (inch)" => Event::Units { unit: "inch".into(), raw: r },
            "G90 (absolute)" => Event::Absolute { raw: r },
            "G17 (XY)" => Event::Plane { plane: "XY".into(), raw: r },
            "G94 G40 G80" => Event::Modes { raw: r },
            "G40" => Event::CutterComp { side: None, raw: r },
            _ if l == crate::cam::cutter_comp::Side::Left.line() => Event::CutterComp { side: Some("left".into()), raw: r },
            _ if l == crate::cam::cutter_comp::Side::Right.line() => Event::CutterComp { side: Some("right".into()), raw: r },
            "G80" => Event::CycleOff { raw: r },
            "G93" => Event::FeedMode { inverse: true, raw: r },
            "G94" => Event::FeedMode { inverse: false, raw: r },
            "M3" => Event::Spindle { on: true, dir: Some("cw".into()), raw: r },
            "M4" => Event::Spindle { on: true, dir: Some("ccw".into()), raw: r },
            "M5" => Event::Spindle { on: false, dir: None, raw: r },
            "M7" => Event::Coolant { mode: "mist".into(), raw: r },
            "M8" => Event::Coolant { mode: "flood".into(), raw: r },
            "M9" => Event::Coolant { mode: "off".into(), raw: r },
            "M48" => Event::Overrides { on: true, raw: r },
            "M49" => Event::Overrides { on: false, raw: r },
            "M0" => Event::Stop { optional: false, raw: r },
            "M1" => Event::Stop { optional: true, raw: r },
            "M2" => Event::End { raw: r },
            // P0.05: the laser.
            "G21 G40 G49 G64 P0.1 G80 G90 G92.1 G94 G97" | "G21 G40 G49 G64 P0.05 G80 G90 G92.1 G94 G97" => Event::PlasmaModes { raw: r },
            "F#<_hal[plasmac.cut-feed-rate]>" => Event::CutFeed { raw: r },
            "M62 P2" => Event::Thc { off: true, sync: true, raw: r },
            "M63 P2" => Event::Thc { off: false, sync: true, raw: r },
            "M64 P2" => Event::Thc { off: true, sync: false, raw: r },
            "M65 P2" => Event::Thc { off: false, sync: false, raw: r },
            "M3 $0 S1" => Event::Torch { on: true, raw: r },
            "M5 $0" => Event::Torch { on: false, raw: r },
            "M5 $-1" => Event::AllOff { raw: r },
            _ => {
                let toks: Vec<&str> = l.split_whitespace().collect();
                let parsed = match toks.as_slice() {
                    [g] if crate::cam::wcs::WcsSlot::ALL.iter().any(|s| s.label() == *g) => {
                        let index = crate::cam::wcs::WcsSlot::ALL.iter().position(|s| s.label() == *g).ok_or_else(|| bad(i - 1, raw))? as u32 + 1;
                        Some(Event::WorkOffset { code: g.to_string(), index, raw: r.clone() })
                    }
                    ["G64", p, "Q0"] => num(p, 'P').map(|tolerance| Event::Blending { tolerance, raw: r.clone() }),
                    [t, "M6"] => num(t, 'T').map(|n| Event::ToolChange { manual: false, number: Some(n as u32), message: None, raw: r.clone() }),
                    ["G43", h] => num(h, 'H').map(|h| Event::LengthOffset { h: h as u32, raw: r.clone() }),
                    [s] if s.starts_with('S') => num(s, 'S').map(|rpm| Event::SpindleSpeed { rpm, raw: r.clone() }),
                    [f] if f.starts_with('F') => num(f, 'F').map(|f| Event::Feed { f, raw: r.clone() }),
                    ["G4", p] => num(p, 'P').map(|seconds| Event::Dwell { seconds, raw: r.clone() }),
                    ["G53", "G0", z] if z.starts_with("Z[") => Some(Event::MachineRetract { z: None, z_expr: Some(z[1..].into()), raw: r.clone() }),
                    ["G53", "G0", z] => num(z, 'Z').map(|z| Event::MachineRetract { z: Some(z), z_expr: None, raw: r.clone() }),
                    [m @ ("M67" | "M68"), "E3", q] => num(q, 'Q').map(|percent| Event::Velocity { percent, sync: *m == "M67", raw: r.clone() }),
                    ["G38.2", z, f] => match (num(z, 'Z'), num(f, 'F')) {
                        (Some(z), Some(f)) => Some(Event::Probe { z, f, raw: r.clone() }),
                        _ => None,
                    },
                    ["G0", z] if z.starts_with("Z[") => {
                        Some(Event::Rapid { x: None, y: None, z: None, z_expr: Some(z[1..].into()), a: None, s: None, raw: r.clone() })
                    }
                    ["G1", z, f] if z.starts_with("Z[") => num(f, 'F').map(|f| Event::Linear {
                        x: None,
                        y: None,
                        z: None,
                        z_expr: Some(z[1..].into()),
                        a: None,
                        s: None,
                        f: Some(f),
                        raw: r.clone(),
                    }),
                    // A cut whose Z follows the surface (a square tube's
                    // corners in the tube mode): X, Y, A and F with it.
                    ["G1", rest @ ..] if rest.len() > 2 && rest.iter().filter(|t| t.starts_with("Z[")).count() == 1 => {
                        let z = rest.iter().find(|t| t.starts_with("Z[")).map(|z| z[1..].to_string());
                        words(rest.iter().copied().filter(|t| !t.starts_with("Z[")), "XYABCSF")
                            .map(|w| Event::Linear { x: w.x, y: w.y, z: None, z_expr: z, a: w.a, s: w.s, f: w.f, raw: r.clone() })
                    }
                    ["G0", a] if a.starts_with(['A', 'B', 'C']) => {
                        let axis = a[..1].to_string();
                        num(a, a.chars().next().unwrap_or('A')).map(|angle| Event::Rotary { axis, angle, raw: r.clone() })
                    }
                    ["G0", rest @ ..] => words(rest.iter().copied(), "XYZABCS")
                        .map(|w| Event::Rapid { x: w.x, y: w.y, z: w.z, z_expr: None, a: w.a, s: w.s, raw: r.clone() }),
                    ["G1", rest @ ..] => words(rest.iter().copied(), "XYZABCSF")
                        .map(|w| Event::Linear { x: w.x, y: w.y, z: w.z, z_expr: None, a: w.a, s: w.s, f: w.f, raw: r.clone() }),
                    [g @ ("G2" | "G3"), rest @ ..] => words(rest.iter().copied(), "XYZIJF").and_then(|w| {
                        Some(Event::Arc { cw: *g == "G2", x: w.x?, y: w.y?, z: w.z?, i: w.i?, j: w.j?, f: w.f, raw: r.clone() })
                    }),
                    ["G98", c @ ("G81" | "G83"), x, y, z, rr, rest @ ..] => {
                        let q = match (c, rest) {
                            (&"G81", []) => None,
                            (&"G83", [q]) => Some(num(q, 'Q')),
                            _ => Some(None),
                        };
                        match (num(x, 'X'), num(y, 'Y'), num(z, 'Z'), num(rr, 'R'), q) {
                            (Some(x), Some(y), Some(z), Some(rv), None) => Some(Event::Drill { x, y, z, r: rv, q: None, raw: r.clone() }),
                            (Some(x), Some(y), Some(z), Some(rv), Some(Some(q))) => Some(Event::Drill { x, y, z, r: rv, q: Some(q), raw: r.clone() }),
                            _ => None,
                        }
                    }
                    ["G33.1", x, y, z, k] => match (num(x, 'X'), num(y, 'Y'), num(z, 'Z'), num(k, 'K')) {
                        (Some(x), Some(y), Some(z), Some(pitch)) => Some(Event::RigidTap { x, y, z, pitch, raw: r.clone() }),
                        _ => None,
                    },
                    _ => None,
                };
                parsed.ok_or_else(|| bad(i - 1, raw))?
            }
        };
        if matches!(ev, Event::Rapid { .. } | Event::Linear { .. } | Event::Arc { .. } | Event::Drill { .. } | Event::RigidTap { .. }) {
            moved = true;
        }
        out.push(ev);
    }
    Ok(out)
}

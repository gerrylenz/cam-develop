//! Reads an NC program back as what the machine does, to compare the output
//! of a post script with the checked program.
//!
//! It understands the common RS-274 words of the controls the scripts are
//! for: `G0`–`G3` (I J K or R; `G90.1` / `G91.1`), `G4`, `G17`, `G20`/`G21`,
//! `G33.1`, `G40`, `G43 H`, `G49`, `G53`, `G54`–`G59`, `G61`/`G64`, `G80`,
//! `G81`/`G83` (`G98`/`G99`), `G90`/`G91`, `G93`/`G94`, `M0`–`M9`, `M30`,
//! `M48`/`M49`, `T`, `S`, `F`, `N` numbers, `%` and `O` lines, `( … )` and
//! `;` comments, and the LinuxCNC first lift
//! (`o… if [#5422 LT z] G0 Z z o… endif`). The rotary axis' clamp codes are
//! lines of their own. For QtPlasmaC also `$`, `M62`–`M68`, `G38.2`,
//! `G92.1`, `G97`; lines with parameters, expressions or other conditions
//! are compared as written. Anything else is refused: the comparison cannot
//! vouch for a word it does not know.
//!
//! The result is a list of effects (moves, cycles, taps, dwells, stops,
//! tool changes, retracts, turns of the rotary axis), each with the state it
//! runs in (work offset, tool, length offset, spindle, coolant, overrides,
//! feed mode and feed). Two programs do the same when their lists match.

use glam::DVec3;

/// Deviation allowed between the checked program and a script's output:
/// a script may round to 3 decimals [mm, °].
pub const POS_TOL: f64 = 5e-4 + 1e-9;
/// Feeds: a script may write whole mm/min.
pub const FEED_TOL: f64 = 0.5 + 1e-9;
/// Inverse-time feeds [1/min]: relative.
pub const INV_FEED_REL: f64 = 1e-3;

#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct State {
    pub wcs: u32,
    pub tool: Option<u32>,
    pub length: Option<u32>,
    /// 0 off, 3 cw, 4 ccw.
    pub spindle: u8,
    pub rpm: Option<f64>,
    pub mist: bool,
    pub flood: bool,
    pub overrides: bool,
    pub inverse: bool,
    pub feed: Option<f64>,
    /// QtPlasmaC's `$` (torch / spindle number).
    pub dollar: Option<i64>,
}

#[derive(Debug, Clone, PartialEq)]
pub enum Kind {
    /// A straight move; an axis not known yet is `None` (start of a program).
    Move { rapid: bool, x: Option<f64>, y: Option<f64>, z: Option<f64>, a: Option<f64> },
    Arc { end: DVec3, center: (f64, f64), ccw: bool },
    Cycle { x: f64, y: f64, bottom: f64, r: f64, q: Option<f64>, back: f64 },
    Tap { x: f64, y: f64, z: f64, pitch: f64 },
    Dwell(f64),
    Stop,
    ToolChange(Option<u32>),
    MachineZ(f64),
    Rotary(f64),
    Clamp(bool),
    End,
    /// `G38.2`: probe down to `z`.
    Probe { z: f64, f: Option<f64> },
    /// `M62`–`M65 P`, `M67`/`M68 E Q`: outputs.
    Io(String),
    /// A line with parameters, expressions or conditions (QtPlasmaC): compared
    /// as written.
    Raw(String),
}

#[derive(Debug, Clone, PartialEq)]
pub struct Effect {
    pub line: usize,
    pub kind: Kind,
    pub state: State,
}

/// What a program does, or the line it cannot be read at.
pub fn read(text: &str, clamp: &str, unclamp: &str, rotary_letter: char) -> Result<Vec<Effect>, String> {
    let mut out = Vec::new();
    let mut st = State { wcs: 1, overrides: true, ..State::default() };
    let (mut x, mut y, mut z, mut a): (Option<f64>, Option<f64>, Option<f64>, Option<f64>) = (None, None, None, None);
    let mut mm = true;
    let mut absolute = true;
    let mut arc_inc = true;
    let mut motion: Option<u32> = None;
    let mut cycle: Option<u32> = None;
    let mut retract_r = false;
    let mut cycle_q: Option<f64> = None;
    let mut cycle_r: Option<f64> = None;
    let mut cycle_z: Option<f64> = None;
    let mut start_z: Option<f64> = None;
    let mut lift: Option<f64> = None;
    let lines: Vec<&str> = text.lines().collect();
    let mut k = 0;
    while k < lines.len() {
        let no = k + 1;
        let raw = lines[k];
        k += 1;
        let err = |m: &str| t!("nc_post.read_error", line = no, text = raw.trim(), m = m);
        let l = raw.trim();
        if l.is_empty() || l.starts_with('%') {
            continue;
        }
        if !clamp.trim().is_empty() && l == clamp.trim() {
            out.push(Effect { line: no, kind: Kind::Clamp(true), state: st });
            continue;
        }
        if !unclamp.trim().is_empty() && l == unclamp.trim() {
            out.push(Effect { line: no, kind: Kind::Clamp(false), state: st });
            continue;
        }
        // The LinuxCNC first lift: o<n> if [#5422 LT z] / G0 Z z / o<n> endif.
        let low = l.to_ascii_lowercase();
        if low.starts_with('o') && low.contains(" if ") && low.contains("[#5422 lt ") {
            let z_lift = low
                .split_once("[#5422 lt ")
                .and_then(|(_, r)| r.strip_suffix(']'))
                .and_then(|v| v.trim().parse::<f64>().ok())
                .ok_or_else(|| err(t!("nc_post.read_condition")))?;
            if lift.is_some() {
                return Err(err(t!("nc_post.read_condition")));
            }
            lift = Some(z_lift);
            continue;
        }
        if low.starts_with('o') && low.ends_with("endif") && lift.is_some() {
            lift = None;
            continue;
        }
        // Other conditions (QtPlasmaC): as written.
        if low.starts_with('o') && low[1..].starts_with(|c: char| c.is_ascii_digit()) && (low.contains(" if ") || low.ends_with("endif")) {
            if lift.is_some() {
                return Err(err(t!("nc_post.read_condition")));
            }
            out.push(Effect { line: no, kind: Kind::Raw(low.split_whitespace().collect()), state: st });
            continue;
        }
        // Comments.
        let mut code = String::with_capacity(l.len());
        let mut depth = 0usize;
        for c in l.chars() {
            match c {
                ';' if depth == 0 => break,
                '(' => depth += 1,
                ')' if depth > 0 => {
                    depth -= 1;
                    code.push(' ');
                }
                _ if depth == 0 => code.push(c.to_ascii_uppercase()),
                _ => {}
            }
        }
        // `[12.5]`: a bracketed number.
        let mut code = code;
        while let Some(a) = code.find('[') {
            let Some(b) = code[a..].find(']').map(|b| a + b) else { break };
            let inner = code[a + 1..b].trim();
            if inner.parse::<f64>().is_err() {
                break;
            }
            code = format!("{}{}{}", &code[..a], inner, &code[b + 1..]);
        }
        // Parameters and expressions (QtPlasmaC): the line as written.
        if code.contains(['#', '[']) {
            if lift.is_some() {
                return Err(err(t!("nc_post.read_condition")));
            }
            let flat: String = code.split_whitespace().collect();
            if flat.contains('Z') {
                z = None;
            }
            if flat.starts_with('F') || flat.contains("F#") {
                st.feed = None;
            }
            out.push(Effect { line: no, kind: Kind::Raw(flat), state: st });
            continue;
        }
        // Words: letter + number (spaces inside a word allowed: "G 1").
        let mut words: Vec<(char, f64, String)> = Vec::new();
        let chars: Vec<char> = code.chars().filter(|c| !c.is_whitespace()).collect();
        let mut p = 0;
        while p < chars.len() {
            let c = chars[p];
            if !(c.is_ascii_alphabetic() || c == '$') {
                return Err(err(t!("nc_post.read_word")));
            }
            p += 1;
            let s = p;
            while p < chars.len() && (chars[p].is_ascii_digit() || matches!(chars[p], '.' | '-' | '+')) {
                p += 1;
            }
            let txt: String = chars[s..p].iter().collect();
            let v: f64 = txt.parse().map_err(|_| err(t!("nc_post.read_word")))?;
            if !v.is_finite() {
                return Err(err(t!("nc_post.read_word")));
            }
            words.push((c, v, txt));
        }
        if words.is_empty() {
            continue;
        }
        if words[0].0 == 'O' {
            // Program number.
            if words.len() == 1 {
                continue;
            }
            return Err(err(t!("nc_post.read_word")));
        }
        if let Some(zl) = lift {
            // Inside the conditional: only the lift itself.
            let ok = words.len() == 2 && words[0].0 == 'G' && words[0].1 == 0.0 && words[1].0 == 'Z' && (words[1].1 - zl).abs() <= 1e-9;
            if !ok || !mm || !absolute {
                return Err(err(t!("nc_post.read_condition")));
            }
            z = Some(zl);
            out.push(Effect { line: no, kind: Kind::Move { rapid: true, x, y, z, a }, state: st });
            continue;
        }
        let scale = if mm { 1.0 } else { 25.4 };
        let mut new_motion: Option<u32> = None;
        let mut g53 = false;
        let mut tap = false;
        let mut dwell = false;
        let mut nonmodal_seen = false;
        let (mut wx, mut wy, mut wz, mut wa) = (None, None, None, None);
        let (mut wi, mut wj, mut wr, mut wq, mut wk, mut wp) = (None, None, None, None, None, None);
        let mut m6 = false;
        let mut probe = false;
        let mut io: Option<u32> = None;
        let mut we = None;
        let mut stops = Vec::new();
        for (c, v, txt) in &words {
            let v = *v;
            match c {
                'N' => {}
                'G' => {
                    let g = txt.as_str();
                    let gi = (v * 10.0).round() as i64;
                    match gi {
                        0 | 10 | 20 | 30 => new_motion = Some((gi / 10) as u32),
                        40 => dwell = true,
                        170 | 400 | 490 | 610 | 640 | 940 => {
                            if gi == 490 {
                                st.length = None;
                            }
                            if gi == 940 {
                                st.inverse = false;
                            }
                        }
                        200 => mm = false,
                        210 => mm = true,
                        331 => tap = true,
                        382 => probe = true,
                        921 | 970 => {}
                        430 => {}
                        530 => g53 = true,
                        540..=590 if gi % 10 == 0 => st.wcs = (gi / 10 - 53) as u32,
                        800 => {
                            cycle = None;
                            motion = None;
                        }
                        810 | 830 => {
                            new_motion = Some((gi / 10) as u32);
                        }
                        900 => absolute = true,
                        910 => absolute = false,
                        901 => arc_inc = false,
                        911 => arc_inc = true,
                        930 => st.inverse = true,
                        980 => retract_r = false,
                        990 => retract_r = true,
                        _ => return Err(err(&t!("nc_post.read_g", g = g))),
                    }
                    if gi == 430 {
                        nonmodal_seen = true;
                    }
                }
                'M' => match v as u32 {
                    0 | 1 => stops.push(v as u32),
                    2 | 30 => stops.push(2),
                    3 => st.spindle = 3,
                    4 => st.spindle = 4,
                    5 => st.spindle = 0,
                    6 => m6 = true,
                    7 => st.mist = true,
                    8 => st.flood = true,
                    9 => {
                        st.mist = false;
                        st.flood = false;
                    }
                    48 => st.overrides = true,
                    49 => st.overrides = false,
                    62..=65 | 67 | 68 => io = Some(v as u32),
                    _ => return Err(err(&t!("nc_post.read_m", m = txt.as_str()))),
                },
                'T' => st.tool = Some(v as u32),
                'S' => st.rpm = Some(v),
                'F' => st.feed = Some(if st.inverse { v } else { v * scale }),
                'H' => {
                    if !words.iter().any(|(c, v, _)| *c == 'G' && (*v - 43.0).abs() < 1e-9) {
                        return Err(err(t!("nc_post.read_word")));
                    }
                    st.length = Some(v as u32);
                }
                'X' => wx = Some(v * scale),
                'Y' => wy = Some(v * scale),
                'Z' => wz = Some(v * scale),
                'I' => wi = Some(v * scale),
                'J' => wj = Some(v * scale),
                'R' => wr = Some(v * scale),
                'Q' => wq = Some(v * scale),
                'K' => wk = Some(v * scale),
                'P' => wp = Some(v),
                'E' => we = Some(v),
                '$' => st.dollar = Some(v as i64),
                c if *c == rotary_letter => wa = Some(v),
                _ => return Err(err(t!("nc_post.read_word"))),
            }
        }
        let _ = nonmodal_seen;
        if let Some(m) = io {
            let w = |c: &str, v: Option<f64>| v.map_or(String::new(), |v| format!(" {c}{v}"));
            out.push(Effect { line: no, kind: Kind::Io(format!("M{m}{}{}{}", w("P", wp), w("E", we), w("Q", wq))), state: st });
            continue;
        }
        if probe {
            let zv = wz.ok_or_else(|| err(t!("nc_post.read_word")))?;
            out.push(Effect { line: no, kind: Kind::Probe { z: zv, f: st.feed }, state: st });
            z = None;
            continue;
        }
        if m6 {
            out.push(Effect { line: no, kind: Kind::ToolChange(st.tool), state: st });
        }
        if dwell {
            let s = wp.ok_or_else(|| err(t!("nc_post.read_word")))?;
            out.push(Effect { line: no, kind: Kind::Dwell(s), state: st });
            for s in stops.drain(..) {
                out.push(Effect { line: no, kind: if s == 2 { Kind::End } else { Kind::Stop }, state: st });
            }
            continue;
        }
        let has_axes = wx.is_some() || wy.is_some() || wz.is_some() || wa.is_some();
        if g53 {
            // Machine coordinates: only a rapid along Z.
            let ok = new_motion.or(motion) == Some(0) && wx.is_none() && wy.is_none() && wa.is_none();
            let zv = wz.filter(|_| ok).ok_or_else(|| err(t!("nc_post.read_g53")))?;
            out.push(Effect { line: no, kind: Kind::MachineZ(zv), state: st });
            z = None;
            if new_motion.is_some() {
                motion = new_motion;
            }
            continue;
        }
        let inc = |cur: Option<f64>, w: Option<f64>| -> Result<Option<f64>, String> {
            match (w, absolute) {
                (None, _) => Ok(cur),
                (Some(v), true) => Ok(Some(v)),
                (Some(v), false) => cur.map(|c| Some(c + v)).ok_or_else(|| err(t!("nc_post.read_incremental"))),
            }
        };
        if tap {
            let (Some(x0), Some(y0), Some(z0)) = (x, y, z) else {
                return Err(err(t!("nc_post.read_word")));
            };
            let (tx, ty, tz) = (inc(x, wx)?.unwrap_or(x0), inc(y, wy)?.unwrap_or(y0), inc(z, wz)?.unwrap_or(z0));
            let pitch = wk.ok_or_else(|| err(t!("nc_post.read_word")))?;
            out.push(Effect { line: no, kind: Kind::Tap { x: tx, y: ty, z: tz, pitch }, state: st });
            // Back at the start height.
            (x, y) = (Some(tx), Some(ty));
            continue;
        }
        if let Some(m) = new_motion {
            if matches!(m, 81 | 83) {
                cycle = Some(m);
                start_z = z;
                cycle_q = None;
            } else {
                cycle = None;
            }
            motion = Some(m);
        }
        if let Some(c) = cycle.filter(|_| has_axes || new_motion.is_some()) {
            if let Some(rv) = wr {
                cycle_r = Some(rv);
            }
            if let Some(qv) = wq {
                cycle_q = Some(qv);
            }
            if wz.is_some() {
                cycle_z = wz;
            }
            if !absolute {
                return Err(err(t!("nc_post.read_incremental")));
            }
            let (Some(rv), Some(bottom), Some(sz)) = (cycle_r, cycle_z, start_z.or(z)) else {
                return Err(err(t!("nc_post.read_cycle")));
            };
            let (cx, cy) = (wx.or(x), wy.or(y));
            let (Some(cx), Some(cy)) = (cx, cy) else {
                return Err(err(t!("nc_post.read_cycle")));
            };
            let q = if c == 83 { Some(cycle_q.ok_or_else(|| err(t!("nc_post.read_cycle")))?) } else { None };
            let back = if retract_r { rv } else { sz.max(rv) };
            out.push(Effect { line: no, kind: Kind::Cycle { x: cx, y: cy, bottom, r: rv, q, back }, state: st });
            (x, y, z) = (Some(cx), Some(cy), Some(back));
            for s in stops.drain(..) {
                out.push(Effect { line: no, kind: if s == 2 { Kind::End } else { Kind::Stop }, state: st });
            }
            continue;
        }
        if has_axes {
            let m = motion.ok_or_else(|| err(t!("nc_post.read_no_motion")))?;
            let (nx, ny, nz) = (inc(x, wx)?, inc(y, wy)?, inc(z, wz)?);
            let na = match (wa, absolute) {
                (None, _) => a,
                (Some(v), true) => Some(v),
                (Some(v), false) => a.map(|c| c + v),
            };
            match m {
                0 | 1 => {
                    // A rotary word alone, rapid: the axis to a position.
                    if wa.is_some() && wx.is_none() && wy.is_none() && wz.is_none() && m == 0 {
                        out.push(Effect { line: no, kind: Kind::Rotary(na.unwrap_or(0.0)), state: st });
                    } else {
                        out.push(Effect { line: no, kind: Kind::Move { rapid: m == 0, x: nx, y: ny, z: nz, a: if wa.is_some() { na } else { None } }, state: st });
                    }
                }
                2 | 3 => {
                    let (Some(sx), Some(sy), Some(ex), Some(ey), Some(ez)) = (x, y, nx, ny, nz) else {
                        return Err(err(t!("nc_post.read_arc")));
                    };
                    let center = match (wi, wj, wr) {
                        (Some(i), Some(j), None) if arc_inc => (sx + i, sy + j),
                        (Some(i), Some(j), None) => (i, j),
                        (None, None, Some(r)) => arc_center_r((sx, sy), (ex, ey), r, m == 3).ok_or_else(|| err(t!("nc_post.read_arc")))?,
                        _ => return Err(err(t!("nc_post.read_arc"))),
                    };
                    out.push(Effect { line: no, kind: Kind::Arc { end: DVec3::new(ex, ey, ez), center, ccw: m == 3 }, state: st });
                }
                _ => return Err(err(t!("nc_post.read_no_motion"))),
            }
            (x, y, z) = (nx, ny, nz);
            if wa.is_some() {
                a = na;
            }
        }
        for s in stops {
            out.push(Effect { line: no, kind: if s == 2 { Kind::End } else { Kind::Stop }, state: st });
        }
    }
    if lift.is_some() {
        return Err(t!("nc_post.read_condition").to_string());
    }
    Ok(out)
}

/// Centre of an arc given by its radius (`r` < 0: more than half a turn).
fn arc_center_r(s: (f64, f64), e: (f64, f64), r: f64, ccw: bool) -> Option<(f64, f64)> {
    let (dx, dy) = (e.0 - s.0, e.1 - s.1);
    let d = dx.hypot(dy);
    if d < 1e-9 || d > 2.0 * r.abs() + 1e-6 {
        return None;
    }
    let h = (r * r - d * d / 4.0).max(0.0).sqrt();
    let (mx, my) = (s.0 + dx / 2.0, s.1 + dy / 2.0);
    let (ux, uy) = (-dy / d, dx / d);
    // Left of the chord for a short ccw arc.
    let sign = if (r > 0.0) == ccw { 1.0 } else { -1.0 };
    Some((mx + sign * h * ux, my + sign * h * uy))
}

fn close(a: f64, b: f64, tol: f64) -> bool {
    (a - b).abs() <= tol
}

fn close_opt(a: Option<f64>, b: Option<f64>, tol: f64) -> bool {
    match (a, b) {
        (None, None) => true,
        (Some(a), Some(b)) => close(a, b, tol),
        _ => false,
    }
}

fn same_state(a: &State, b: &State, motion: bool) -> bool {
    let feed = match (a.feed, b.feed) {
        _ if !motion => true,
        (None, None) => true,
        (Some(x), Some(y)) if a.inverse => (x - y).abs() <= INV_FEED_REL * x.abs().max(1.0),
        (Some(x), Some(y)) => close(x, y, FEED_TOL),
        _ => false,
    };
    a.wcs == b.wcs
        && a.tool == b.tool
        && a.length == b.length
        && a.spindle == b.spindle
        && close_opt(a.rpm, b.rpm, 0.5 + 1e-9)
        && a.mist == b.mist
        && a.flood == b.flood
        && a.overrides == b.overrides
        && a.inverse == b.inverse
        && a.dollar == b.dollar
        && feed
}

fn same_kind(a: &Kind, b: &Kind) -> bool {
    let p = |x: f64, y: f64| close(x, y, POS_TOL);
    let po = |x: Option<f64>, y: Option<f64>| close_opt(x, y, POS_TOL);
    match (a, b) {
        (Kind::Move { rapid: r1, x: x1, y: y1, z: z1, a: a1 }, Kind::Move { rapid: r2, x: x2, y: y2, z: z2, a: a2 }) => {
            r1 == r2 && po(*x1, *x2) && po(*y1, *y2) && po(*z1, *z2) && po(*a1, *a2)
        }
        (Kind::Arc { end: e1, center: c1, ccw: w1 }, Kind::Arc { end: e2, center: c2, ccw: w2 }) => {
            w1 == w2 && p(e1.x, e2.x) && p(e1.y, e2.y) && p(e1.z, e2.z) && close(c1.0, c2.0, 2e-3) && close(c1.1, c2.1, 2e-3)
        }
        (Kind::Cycle { x: x1, y: y1, bottom: b1, r: r1, q: q1, back: k1 }, Kind::Cycle { x: x2, y: y2, bottom: b2, r: r2, q: q2, back: k2 }) => {
            p(*x1, *x2) && p(*y1, *y2) && p(*b1, *b2) && p(*r1, *r2) && po(*q1, *q2) && p(*k1, *k2)
        }
        (Kind::Tap { x: x1, y: y1, z: z1, pitch: p1 }, Kind::Tap { x: x2, y: y2, z: z2, pitch: p2 }) => {
            p(*x1, *x2) && p(*y1, *y2) && p(*z1, *z2) && close(*p1, *p2, 1e-6)
        }
        (Kind::Dwell(a), Kind::Dwell(b)) => close(*a, *b, 0.05 + 1e-9),
        (Kind::MachineZ(a), Kind::MachineZ(b)) => p(*a, *b),
        (Kind::Rotary(a), Kind::Rotary(b)) => p(*a, *b),
        (Kind::Probe { z: z1, f: f1 }, Kind::Probe { z: z2, f: f2 }) => p(*z1, *z2) && close_opt(*f1, *f2, FEED_TOL),
        _ => a == b,
    }
}

/// `None` when `got` does the same as `want`; else the line of `got` (or
/// 0) where they part.
pub fn compare(want: &[Effect], got: &[Effect]) -> Option<usize> {
    for (w, g) in want.iter().zip(got) {
        let motion = matches!(w.kind, Kind::Move { .. } | Kind::Arc { .. } | Kind::Cycle { .. } | Kind::Tap { .. });
        if !same_kind(&w.kind, &g.kind) || !same_state(&w.state, &g.state, motion) {
            return Some(g.line);
        }
    }
    if want.len() != got.len() {
        return Some(got.get(want.len()).or(got.last()).map_or(0, |e| e.line));
    }
    None
}

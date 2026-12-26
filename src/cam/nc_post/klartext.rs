//! Reads a Heidenhain Klartext program back as what the machine does, to
//! compare it with the checked program (see [`super::reader`]).
//!
//! Only the blocks `heidenhain.js` writes are known, as the TNC manuals
//! describe them (TNC 640 Klartext 01/2021, cycles 10/2017; iTNC 530 cycles):
//! the program frame, `BLK FORM`, `TOOL CALL`, `TOOL DEF`, `L`, `CC` with
//! `C` or `CP`, the cycles 9, 32, 200, 207 and 247, `STOP` and single M
//! functions. Every other block, an incremental or polar word where none is
//! expected, a radius compensation, Q parameters and a program in inches are
//! refused: the comparison cannot vouch for them.

use super::reader::{Effect, Kind, POS_TOL, State};
use glam::DVec3;

/// A fixed cycle waiting for its call.
#[derive(Clone, Copy)]
enum Cycle {
    /// Cycle 200, heights in the work offset.
    Drill { bottom: f64, r: f64, q: Option<f64>, back: f64, feed: f64 },
    /// Cycle 207.
    Tap { bottom: f64, start: f64, pitch: f64 },
}

/// The blocks of `text`: line of the first one, its words without number
/// and comments. A line ending in `~` goes on in the next.
fn blocks(text: &str) -> Result<Vec<(usize, String)>, String> {
    let mut out: Vec<(usize, String)> = Vec::new();
    let mut open = false;
    for (k, raw) in text.lines().enumerate() {
        let l = raw.trim();
        let err = |m: &str| t!("nc_post.read_error", line = k + 1, text = l, m = m);
        let (l, goes_on) = match l.strip_suffix('~') {
            Some(l) => (l, true),
            None => (l, false),
        };
        let code = l.split(';').next().unwrap_or("").trim().to_ascii_uppercase();
        if open {
            let b = out.last_mut().ok_or_else(|| err(t!("nc_post.read_word")))?;
            b.1.push(' ');
            b.1.push_str(&code);
        } else {
            // Numbered one by one from 0.
            let (n, rest) = code.split_once(' ').unwrap_or((code.as_str(), ""));
            if n.parse::<usize>().ok() != Some(out.len()) {
                return Err(err(t!("nc_post.read_block_number")));
            }
            out.push((k + 1, rest.trim().to_string()));
        }
        open = goes_on;
    }
    if open {
        return Err(t!("nc_post.read_no_end").to_string());
    }
    Ok(out)
}

fn number(s: &str) -> Option<f64> {
    let digits = s.strip_prefix(['+', '-']).unwrap_or(s);
    (!digits.is_empty() && digits.bytes().all(|b| b.is_ascii_digit() || b == b'.')).then(|| s.parse::<f64>().ok()).flatten().filter(|v| v.is_finite())
}

/// `Q200=+2 Q201=-15 …` of a cycle, exactly the parameters `names` (behind
/// the cycle's own name); each once.
fn parameters<const N: usize>(words: &[&str], names: [u32; N]) -> Option<[f64; N]> {
    let first = words.iter().position(|w| w.contains('='))?;
    if words[..first].iter().any(|w| w.starts_with('Q') || number(w).is_some()) {
        return None;
    }
    let mut v: [Option<f64>; N] = [None; N];
    for w in &words[first..] {
        let (q, value) = w.strip_prefix('Q')?.split_once('=')?;
        let q: u32 = q.parse().ok()?;
        let slot = &mut v[names.iter().position(|n| *n == q)?];
        if slot.is_some() {
            return None;
        }
        *slot = Some(number(value)?);
    }
    let mut out = [0.0; N];
    for (o, v) in out.iter_mut().zip(v) {
        *o = v?;
    }
    Some(out)
}

/// Words of a path block.
#[derive(Default)]
struct Path {
    x: Option<f64>,
    y: Option<f64>,
    z: Option<f64>,
    ipa: Option<f64>,
    iz: Option<f64>,
    /// `DR+`.
    ccw: Option<bool>,
    fmax: bool,
    f: Option<f64>,
    m91: bool,
    m99: bool,
}

fn path(words: &[&str]) -> Option<Path> {
    let mut p = Path::default();
    let once = |slot: &mut Option<f64>, v: &str| -> Option<()> {
        if slot.is_some() {
            return None;
        }
        *slot = Some(number(v)?);
        Some(())
    };
    let flag = |b: &mut bool| !std::mem::replace(b, true);
    let mut r0 = false;
    for w in words {
        match *w {
            "R0" => flag(&mut r0).then_some(())?,
            "FMAX" => flag(&mut p.fmax).then_some(())?,
            "M91" => flag(&mut p.m91).then_some(())?,
            "M99" => flag(&mut p.m99).then_some(())?,
            "DR+" | "DR-" if p.ccw.is_none() => p.ccw = Some(*w == "DR+"),
            _ => {
                if let Some(v) = w.strip_prefix("IPA") {
                    once(&mut p.ipa, v)?;
                } else if let Some(v) = w.strip_prefix("IZ") {
                    once(&mut p.iz, v)?;
                } else if let Some(v) = w.strip_prefix('X') {
                    once(&mut p.x, v)?;
                } else if let Some(v) = w.strip_prefix('Y') {
                    once(&mut p.y, v)?;
                } else if let Some(v) = w.strip_prefix('Z') {
                    once(&mut p.z, v)?;
                } else {
                    once(&mut p.f, w.strip_prefix('F')?)?;
                }
            }
        }
    }
    // A feed of 0 is none; FMAX counts for its block alone.
    (!(p.fmax && p.f.is_some()) && p.f.is_none_or(|f| f > 0.0)).then_some(p)
}

/// What a Klartext program does, or the line it cannot be read at.
pub fn read(text: &str) -> Result<Vec<Effect>, String> {
    let blocks = blocks(text)?;
    let shown: Vec<&str> = text.lines().collect();
    let mut out: Vec<Effect> = Vec::new();
    let mut st = State { wcs: 1, overrides: true, ..State::default() };
    let (mut x, mut y, mut z): (Option<f64>, Option<f64>, Option<f64>) = (None, None, None);
    // A preset chosen: before it no coordinate of the workpiece means
    // anything.
    let mut preset = false;
    let mut pole: Option<(f64, f64)> = None;
    let mut cycle: Option<Cycle> = None;
    // `CYCL DEF 9.0` / `32.0` waiting for its second block.
    let mut half: Option<&str> = None;
    let mut name: Option<String> = None;
    let (mut ended, mut closed) = (false, false);
    for (no, code) in &blocks {
        let no = *no;
        let err = |m: &str| t!("nc_post.read_error", line = no, text = shown.get(no - 1).map_or("", |l| l.trim()), m = m);
        let word = || err(t!("nc_post.read_word"));
        let words: Vec<&str> = code.split_whitespace().collect();
        if name.is_none() {
            let ["BEGIN", "PGM", n, "MM"] = words[..] else { return Err(err(t!("nc_post.read_frame"))) };
            name = Some(n.to_string());
            continue;
        }
        if words.is_empty() {
            continue;
        }
        if closed {
            return Err(err(t!("nc_post.read_frame")));
        }
        if let ["END", "PGM", n, "MM"] = words[..] {
            if !ended || name.as_deref() != Some(n) {
                return Err(err(t!("nc_post.read_frame")));
            }
            closed = true;
            continue;
        }
        if ended {
            return Err(err(t!("nc_post.read_frame")));
        }
        if let Some(h) = half.take() {
            match (h, &words[..]) {
                ("9.0", ["CYCL", "DEF", "9.1", "DWELL", s]) => {
                    let s = number(s).filter(|s| *s >= 0.0).ok_or_else(word)?;
                    out.push(Effect { line: no, kind: Kind::Dwell(s), state: st });
                }
                // How the path is run, no move of its own.
                ("32.0", ["CYCL", "DEF", "32.1", t]) => {
                    t.strip_prefix('T').and_then(number).filter(|t| *t > 0.0).ok_or_else(word)?;
                }
                _ => return Err(err(t!("nc_post.read_cycle"))),
            }
            continue;
        }
        match &words[..] {
            // The blank of the control's test graphics.
            ["BLK", "FORM", "0.1", "Z", rest @ ..] | ["BLK", "FORM", "0.2", rest @ ..] if out.is_empty() => {
                let p = path(rest).ok_or_else(word)?;
                if rest.len() != 3 || p.x.is_none() || p.y.is_none() || p.z.is_none() {
                    return Err(word());
                }
            }
            // Only brings the next tool into position.
            ["TOOL", "DEF", n] => {
                n.parse::<u32>().map_err(|_| word())?;
            }
            // The speed alone.
            ["TOOL", "CALL", s] if s.starts_with('S') => st.rpm = Some(number(&s[1..]).ok_or_else(word)?),
            // A tool change, with the length from the tool table; the spindle
            // stands after it.
            ["TOOL", "CALL", n, "Z", s @ ..] => {
                let n: u32 = n.parse().map_err(|_| word())?;
                // Without S the speed set before goes on.
                let s = match s {
                    [] => st.rpm,
                    [s] => Some(s.strip_prefix('S').and_then(number).ok_or_else(word)?),
                    _ => return Err(word()),
                };
                st.tool = Some(n);
                out.push(Effect { line: no, kind: Kind::ToolChange(Some(n)), state: st });
                st.length = Some(n);
                st.rpm = s;
                st.spindle = 0;
                st.feed = None;
                cycle = None;
            }
            ["CYCL", "DEF", c @ ("9.0" | "32.0"), ..] => {
                half = Some(c);
                cycle = None;
            }
            ["CYCL", "DEF", "247", rest @ ..] => {
                let [n] = parameters(rest, [339]).ok_or_else(word)?;
                if n.fract() != 0.0 || !(1.0..=6.0).contains(&n) {
                    return Err(word());
                }
                st.wcs = n as u32;
                preset = true;
                cycle = None;
            }
            ["CYCL", "DEF", "200", rest @ ..] => {
                let [clear, depth, feed, peck, top_s, surface, second, bottom_s] =
                    parameters(rest, [200, 201, 206, 202, 210, 203, 204, 211]).ok_or_else(|| err(t!("nc_post.read_cycle")))?;
                // A positive depth would send the tool down in rapid.
                if clear <= 0.0 || depth >= 0.0 || feed <= 0.0 || peck <= 0.0 || top_s != 0.0 || bottom_s != 0.0 || second < clear {
                    return Err(err(t!("nc_post.read_cycle")));
                }
                // The TNC counts the pecks from the surface, G83 from R: the
                // first one ends Q200 + Q202 below R, the later ones are Q202
                // deep, never deeper than that.
                let q = (peck < -depth - 1e-9).then_some(peck + clear);
                cycle = Some(Cycle::Drill { bottom: surface + depth, r: surface + clear, q, back: surface + second, feed });
            }
            ["CYCL", "DEF", "207", rest @ ..] => {
                let [clear, depth, pitch, surface, second] = parameters(rest, [200, 201, 239, 203, 204]).ok_or_else(|| err(t!("nc_post.read_cycle")))?;
                // Back to the height it started from, not above it.
                if clear <= 0.0 || depth >= 0.0 || pitch <= 0.0 || (second - clear).abs() > 1e-9 {
                    return Err(err(t!("nc_post.read_cycle")));
                }
                cycle = Some(Cycle::Tap { bottom: surface + depth, start: surface + clear, pitch });
            }
            ["STOP"] | ["M0"] | ["M1"] => out.push(Effect { line: no, kind: Kind::Stop, state: st }),
            ["M3"] => st.spindle = 3,
            ["M4"] => st.spindle = 4,
            ["M5"] => st.spindle = 0,
            ["M7"] => st.mist = true,
            ["M8"] => st.flood = true,
            ["M9"] => (st.mist, st.flood) = (false, false),
            ["M30"] => {
                out.push(Effect { line: no, kind: Kind::End, state: st });
                ended = true;
            }
            ["CC", rest @ ..] => {
                let p = path(rest).ok_or_else(word)?;
                let (2, Some(cx), Some(cy)) = (rest.len(), p.x, p.y) else { return Err(err(t!("nc_post.read_arc"))) };
                pole = Some((cx, cy));
            }
            ["L", rest @ ..] => {
                let p = path(rest).ok_or_else(word)?;
                if p.ipa.is_some() || p.iz.is_some() || p.ccw.is_some() {
                    return Err(word());
                }
                if p.m91 {
                    // The machine datum: only a rapid along Z.
                    let (true, false, None, None, Some(zm)) = (p.fmax, p.m99, p.x, p.y, p.z) else {
                        return Err(err(t!("nc_post.read_m91")));
                    };
                    out.push(Effect { line: no, kind: Kind::MachineZ(zm), state: st });
                    z = None;
                    continue;
                }
                if !preset {
                    return Err(err(t!("nc_post.read_no_preset")));
                }
                if p.m99 {
                    let (Some(c), true, Some(cx), Some(cy), None, Some(z0)) = (cycle, p.fmax, p.x, p.y, p.z, z) else {
                        return Err(err(t!("nc_post.read_cycle")));
                    };
                    match c {
                        Cycle::Drill { bottom, r, q, back, feed } => {
                            // From below it would first go down or up unseen.
                            if z0 < r - POS_TOL {
                                return Err(err(t!("nc_post.read_cycle")));
                            }
                            out.push(Effect { line: no, kind: Kind::Cycle { x: cx, y: cy, bottom, r, q, back }, state: State { feed: Some(feed), ..st } });
                            z = Some(back);
                        }
                        Cycle::Tap { bottom, start, pitch } => {
                            let rpm = st.rpm.filter(|s| *s > 0.0 && st.spindle == 3 && (start - z0).abs() <= POS_TOL).ok_or_else(|| err(t!("nc_post.read_tap")))?;
                            out.push(Effect { line: no, kind: Kind::Tap { x: cx, y: cy, z: bottom, pitch }, state: State { feed: Some(pitch * rpm), ..st } });
                            // Some controls leave the spindle standing.
                            st.spindle = 0;
                        }
                    }
                    (x, y) = (Some(cx), Some(cy));
                    st.feed = None;
                    continue;
                }
                if p.x.is_none() && p.y.is_none() && p.z.is_none() {
                    return Err(err(t!("nc_post.read_no_motion")));
                }
                if !p.fmax {
                    st.feed = Some(p.f.or(st.feed).ok_or_else(|| err(t!("nc_post.read_no_feed")))?);
                }
                (x, y, z) = (p.x.or(x), p.y.or(y), p.z.or(z));
                out.push(Effect { line: no, kind: Kind::Move { rapid: p.fmax, x, y, z, a: None }, state: st });
            }
            [c @ ("C" | "CP"), rest @ ..] => {
                let p = path(rest).ok_or_else(word)?;
                let arc = || err(t!("nc_post.read_arc"));
                let (Some(ccw), Some((cx, cy)), Some(sx), Some(sy), Some(sz), false, false, false, true) = (p.ccw, pole, x, y, z, p.fmax, p.m91, p.m99, preset) else {
                    return Err(arc());
                };
                st.feed = Some(p.f.or(st.feed).ok_or_else(|| err(t!("nc_post.read_no_feed")))?);
                let (ds, as_) = ((sx - cx).hypot(sy - cy), (sy - cy).atan2(sx - cx));
                let (end, sweep) = if *c == "C" {
                    let (Some(ex), Some(ey), None, None, None) = (p.x, p.y, p.z, p.ipa, p.iz) else { return Err(arc()) };
                    // The control refuses an end point off the circle.
                    if ((ex - cx).hypot(ey - cy) - ds).abs() > 0.016 {
                        return Err(arc());
                    }
                    let turn = (ey - cy).atan2(ex - cx) - as_;
                    let t = if ccw { turn } else { -turn }.rem_euclid(std::f64::consts::TAU);
                    (DVec3::new(ex, ey, sz), if t == 0.0 { std::f64::consts::TAU } else { t })
                } else {
                    // The angle carries the sign of the direction, or the
                    // tool may take a wrong path.
                    let (None, None, None, Some(ipa), Some(iz)) = (p.x, p.y, p.z, p.ipa, p.iz) else { return Err(arc()) };
                    if ipa == 0.0 || (ipa > 0.0) != ccw {
                        return Err(arc());
                    }
                    let a = as_ + ipa.to_radians();
                    (DVec3::new(cx + ds * a.cos(), cy + ds * a.sin(), sz + iz), ipa.to_radians().abs())
                };
                out.push(Effect { line: no, kind: Kind::Arc { end, center: (cx, cy), ccw, sweep }, state: st });
                (x, y, z) = (Some(end.x), Some(end.y), Some(end.z));
            }
            _ => return Err(word()),
        }
    }
    if !closed {
        return Err(t!("nc_post.read_no_end").to_string());
    }
    Ok(out)
}

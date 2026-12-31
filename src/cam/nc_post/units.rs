//! The checked program in inches (`G20`).
//!
//! The program is built and checked in mm. For a machine set to inches it is
//! rewritten word by word before the post script gets it: lengths and feeds
//! divided by 25.4, everything else (angles, times, speeds, inverse-time
//! feeds, comments) as it is. What the script writes is read back in mm and
//! compared with the checked mm program, so a slip here stops the export.

use serde::{Deserialize, Serialize};

pub const MM_PER_INCH: f64 = 25.4;

/// Unit of the numbers in the NC program.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum NcUnit {
    /// `G21`.
    #[default]
    Mm,
    /// `G20`.
    Inch,
}

impl NcUnit {
    pub fn label(self) -> &'static str {
        match self {
            Self::Mm => t!("nc_post.unit_mm"),
            Self::Inch => t!("nc_post.unit_inch"),
        }
    }
}

/// Decimals of a position: 0.00001" = 0.00025 mm. The usual four would be
/// off by up to 0.0013 mm.
const POS: usize = 5;
/// Peck depth: the control adds it up.
const PECK: usize = 6;
/// Thread pitch: over the depth of a thread.
const PITCH: usize = 8;
const FEED: usize = 4;

/// `mm` in inches with `d` decimals, no "-0".
fn inch(mm: f64, d: usize) -> String {
    let s = format!("{:.d$}", mm / MM_PER_INCH);
    match s.strip_prefix('-') {
        Some(r) if r.bytes().all(|b| matches!(b, b'0' | b'.')) => r.to_string(),
        _ => s,
    }
}

/// A comment of the checked program: its numbers stay in mm, and say so where
/// the program's own unit was meant.
fn note(l: &str) -> String {
    if l.starts_with("( G21 mm,") {
        return l.replacen("G21 mm", "checked in mm, written in G20 inch", 1);
    }
    if l.starts_with("( WCS origin X") {
        return l.replacen("origin", "origin in mm", 1);
    }
    if l.starts_with("( feed contract:") {
        return l.replacen(';', " mm/min;", 1);
    }
    l.to_string()
}

/// The checked mm program `text` in inches. Codes of the rotary clamp stay
/// as they are; a line this cannot convert is an error.
pub fn to_inches(text: &str, clamp: &str, unclamp: &str) -> Result<String, String> {
    let own = |l: &str| [clamp, unclamp].iter().any(|c| !c.trim().is_empty() && l == c.trim());
    let mut out = String::with_capacity(text.len() + text.len() / 8);
    let mut inverse = false;
    let mut sensor = false;
    for (i, raw) in text.lines().enumerate() {
        let l = raw.trim_start();
        let bad = || t!("nc_post.canonical_line", line = i + 1, text = l.trim());
        out.push_str(&raw[..raw.len() - l.len()]);
        let l = l.trim_end();
        let value = |v: &str| v.parse::<f64>().ok().filter(|v| v.is_finite()).ok_or_else(bad);
        if sensor || l == crate::cam::tool_sensor::START {
            // The sensor is measured in mm (`G21` of its own), then back.
            sensor = l != crate::cam::tool_sensor::END;
            out.push_str(l);
            if !sensor {
                out.push_str("\nG20 (inch)");
            }
        } else if l.starts_with('(') {
            out.push_str(&note(l));
        } else if own(l) {
            out.push_str(l);
        } else if l == "G21 (mm)" {
            out.push_str("G20 (inch)");
        } else if let Some((head, z)) = l.split_once("[#5422 LT ") {
            // The first lift: the condition compares with the Z it lifts to.
            out.push_str(&format!("{head}[#5422 LT {}]", inch(value(z.strip_suffix(']').ok_or_else(bad)?)?, POS)));
        } else if l.starts_with('o') && l.ends_with(" endif") {
            out.push_str(l);
        } else {
            match l {
                "G93" => inverse = true,
                "G94" => inverse = false,
                _ => {}
            }
            let code = l.split('(').next().unwrap_or("");
            if code.contains(['#', '[', '$']) || code.split_whitespace().any(|w| w == "G21") {
                return Err(bad());
            }
            // The words before a comment; `P` is a length with G64 only.
            let blending = code.trim_start().starts_with("G64");
            let words = code
                .split_whitespace()
                .map(|w| {
                    let (c, v) = w.split_at(w.chars().next().map_or(0, char::len_utf8));
                    let d = match c {
                        "X" | "Y" | "Z" | "I" | "J" | "R" => POS,
                        "Q" if !blending => PECK,
                        "K" => PITCH,
                        "F" if !inverse => FEED,
                        // Rounded down: never more than the tolerance checked.
                        "P" if blending => {
                            let scale = 10f64.powi(POS as i32);
                            return Ok(format!("P{:.POS$}", (value(v)? / MM_PER_INCH * scale).floor() / scale));
                        }
                        _ => return Ok(w.to_string()),
                    };
                    Ok(format!("{c}{}", inch(value(v)?, d)))
                })
                .collect::<Result<Vec<_>, String>>()?;
            out.push_str(&words.join(" "));
            if let Some(c) = l.find('(') {
                out.push(' ');
                out.push_str(&l[c..]);
            }
        }
        out.push('\n');
    }
    Ok(out)
}

//! LinuxCNC program frame around a checked export text.
//!
//! Tool change by the machine's setting:
//! - manual (default): no T/M6/G43/G49 — the length state is the one the tool
//!   was touched off with; the program stops (M0) with a message before the
//!   spindle starts;
//! - M6: `T… M6` and `G43 H…` (lengths from the control's tool table);
//! - `G64 P… Q0`: path blending limited to the tolerance, no segment merging
//!   (without P LinuxCNC may round corners without limit);
//! - dwell after the spindle start;
//! - first approach: up to `safe_z` if the tool is lower (`#5422` = current Z in
//!   the active offset), then XY, then Z.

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
    /// T number of the tool (needed for M6).
    pub tool_number: Option<u32>,
}

impl LinuxCncPost {
    /// `text` must be a one-tool program of `format_prepared_export`.
    pub fn apply(&self, text: &str) -> Result<String, String> {
        if !self.safe_z.is_finite()
            || !(self.spindle_start_s.is_finite() && self.spindle_start_s >= 0.0)
        {
            return Err("LinuxCNC: ungültige Anfahrhöhe oder Hochlaufzeit".into());
        }
        let mut out = String::with_capacity(text.len() + 512);
        let (mut header, mut tool_seen, mut moved) = (false, false, false);
        for line in text.split_inclusive('\n') {
            let body = line.trim();
            // True for the checked text, not for the program frame.
            if body.starts_with("( no G2/G3, no G64") {
                out.push_str("( no G2/G3; path blending limited by G64 P )\n");
                continue;
            }
            if body.starts_with('T') && body.ends_with("M6") {
                if tool_seen || moved {
                    return Err("LinuxCNC: Werkzeugwechsel in der Bahn".into());
                }
                tool_seen = true;
                continue;
            }
            if !moved && (body.starts_with("G0 X") || body.starts_with("G1 X")) {
                moved = true;
                let mut w = body.split_whitespace().skip(1);
                let (Some(x), Some(y)) = (w.next(), w.next()) else {
                    return Err("LinuxCNC: erster Satz ohne X/Y".into());
                };
                if !y.starts_with('Y') {
                    return Err("LinuxCNC: erster Satz ohne X/Y".into());
                }
                let z = self.safe_z;
                out.push_str(&format!(
                    "o100 if [#5422 LT {z:.4}]\n  G0 Z{z:.4}\no100 endif\nG0 {x} {y}\n"
                ));
            }
            out.push_str(line);
            if line == PLANE_LINE {
                header = true;
                out.push_str(&format!("G64 P{PATH_TOLERANCE_MM:.4} Q0\n"));
                match self.tool_change {
                    crate::cam::tool_library::ToolChangeMode::ManualTouchOff => out.push_str(&format!(
                        "(MSG, {}: eingespannt und Z angetastet? Weiter mit Resume)\nM0\n",
                        comment_text(&self.tool_label)
                    )),
                    crate::cam::tool_library::ToolChangeMode::M6ToolTable => {
                        let Some(n) = self.tool_number else {
                            return Err("LinuxCNC: Werkzeugwechsel mit M6 braucht eine T-Nummer".into());
                        };
                        out.push_str(&format!("({})\nT{n} M6\nG43 H{n}\n", comment_text(&self.tool_label)));
                    }
                }
            }
            if matches!(body, "M3" | "M4") && self.spindle_start_s > 0.0 {
                out.push_str(&format!("G4 P{:.1}\n", self.spindle_start_s));
            }
        }
        if !header || !moved {
            return Err("LinuxCNC: Kopf oder erste Bewegung nicht gefunden".into());
        }
        Ok(out)
    }
}

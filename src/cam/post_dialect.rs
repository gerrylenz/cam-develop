//! NC dialects of other controls: Grbl 1.1, grblHAL, FluidNC, Mach3, Mach4.
//!
//! The program is always built, released and re-read as a LinuxCNC program
//! first (`linuxcnc_post`, `nc_program`). A dialect then rewrites only the
//! frame around the checked moves; every motion block stays as it was:
//! - the conditional first lift (`o100 if [#5422 LT z]`, LinuxCNC only)
//!   becomes the plain `G0 Z…` it guards (the approach height is above
//!   stock and fixtures, so going down to it is safe too);
//! - `G64 P… Q0`: dropped (Grbl family: no blending word) or a bare `G64`
//!   (Mach3/4: no tolerance word);
//! - `G91.1` after the plane line: arc centres incremental, stated, never
//!   assumed (Mach3 has a setting for it);
//! - `(MSG, …)`: a plain comment on Mach3/4;
//! - `M2` → `M30`;
//! - printable ASCII only (`→` as `->`, anything else `?`);
//! - Grbl 1.1 and FluidNC read at most 80 bytes a line: a comment is cut,
//!   any other longer line is refused.
//! What a control cannot do is refused by name, never dropped: M6 on Grbl
//! and FluidNC, `G43 H…` on the Grbl family, tapping (`G33.1`, `M48`/`M49`),
//! 4-axis simultaneous (`G93`) and, on the Grbl family, any rotary word.
//! Drilling cycles are switched off before the program is built when the
//! control has none (the moves then stay `G0` / `G1`).
//!
//! [`translate`] re-reads its result: every word must be one the control
//! knows, and the blocks without comments must equal the checked program's,
//! except for the frame lines named above.

use serde::{Deserialize, Serialize};

/// The control the NC program is written for.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Controller {
    #[default]
    LinuxCnc,
    Grbl,
    GrblHal,
    FluidNc,
    Mach3,
    Mach4,
}

impl Controller {
    pub const ALL: [Controller; 6] = [Self::LinuxCnc, Self::Grbl, Self::GrblHal, Self::FluidNc, Self::Mach3, Self::Mach4];

    /// Name of the control (not translated).
    pub fn label(self) -> &'static str {
        match self {
            Self::LinuxCnc => "LinuxCNC",
            Self::Grbl => "Grbl 1.1",
            Self::GrblHal => "grblHAL",
            Self::FluidNc => "FluidNC",
            Self::Mach3 => "Mach3",
            Self::Mach4 => "Mach4",
        }
    }

    fn grbl_family(self) -> bool {
        matches!(self, Self::Grbl | Self::GrblHal | Self::FluidNc)
    }

    /// `T… M6`.
    pub fn has_m6(self) -> bool {
        !matches!(self, Self::Grbl | Self::FluidNc)
    }

    /// `G43 H…` after M6.
    pub fn has_g43(self) -> bool {
        !self.grbl_family()
    }

    /// `G81` / `G83` drilling cycles.
    pub fn has_cycles(self) -> bool {
        !matches!(self, Self::Grbl | Self::FluidNc)
    }

    /// A positioned rotary axis (`G0 A…` with clamp codes).
    pub fn has_rotary(self) -> bool {
        !self.grbl_family()
    }

    /// 4-axis simultaneous moves (`G93`).
    pub fn has_simultaneous(self) -> bool {
        self == Self::LinuxCnc
    }

    /// Tapping (`G33.1`, floating holder with `M48`/`M49`).
    pub fn has_tapping(self) -> bool {
        self == Self::LinuxCnc
    }

    /// Longest line the control reads (terminator not counted).
    pub fn max_line(self) -> Option<usize> {
        matches!(self, Self::Grbl | Self::FluidNc).then_some(79)
    }

    /// `(MSG, …)` shows a message.
    fn shows_msg(self) -> bool {
        !matches!(self, Self::Mach3 | Self::Mach4)
    }

    fn allowed_g(self, g: &str) -> bool {
        const BASE: [&str; 20] = [
            "0", "1", "2", "3", "4", "17", "21", "40", "53", "54", "55", "56", "57", "58", "59", "80", "90", "91.1", "94", "98",
        ];
        let g = g.trim_start_matches('0');
        let g = if g.is_empty() || g.starts_with('.') { "0" } else { g };
        if g == "98" {
            return self.has_cycles();
        }
        if BASE.contains(&g) {
            return true;
        }
        match g {
            "81" | "83" => self.has_cycles(),
            "43" | "49" | "64" => matches!(self, Self::Mach3 | Self::Mach4),
            _ => false,
        }
    }

    fn allowed_m(self, m: u32) -> bool {
        match m {
            0 | 1 | 3 | 5 | 7 | 8 | 9 | 30 => true,
            6 => self.has_m6(),
            _ => false,
        }
    }

    fn allowed_letter(self, c: char) -> bool {
        match c {
            'G' | 'M' | 'X' | 'Y' | 'Z' | 'I' | 'J' | 'K' | 'F' | 'S' | 'P' => true,
            'R' | 'Q' => self.has_cycles(),
            'T' => self.has_m6(),
            'H' => self.has_g43(),
            'A' | 'B' | 'C' => self.has_rotary(),
            _ => false,
        }
    }
}

/// The control and the user's clamp codes of the rotary axis (written as
/// entered, exempt from the word check).
#[derive(Debug, Clone)]
pub struct Dialect<'a> {
    pub controller: Controller,
    pub clamp: &'a str,
    pub unclamp: &'a str,
}

/// The words of a line without its `( … )` comments.
fn code_of(line: &str) -> String {
    let mut out = String::with_capacity(line.len());
    let mut depth = 0usize;
    for c in line.chars() {
        match c {
            '(' => depth += 1,
            ')' if depth > 0 => {
                depth -= 1;
                out.push(' ');
            }
            _ if depth == 0 => out.push(c),
            _ => {}
        }
    }
    out
}

fn tokens(line: &str) -> Vec<String> {
    code_of(line).split_whitespace().map(|t| t.to_ascii_uppercase()).collect()
}

/// A LinuxCNC `o…` control line.
fn is_o_line(line: &str) -> bool {
    let t = line.trim_start();
    t.starts_with('o') && t[1..].starts_with(|c: char| c.is_ascii_digit())
}

/// The blocks of a program as the control executes them, without
/// comments and the frame lines a dialect may rewrite: `o…` lines, `G64`,
/// `G91.1`; `M2` read as `M30`.
fn blocks(text: &str) -> Vec<(usize, String)> {
    let mut out = Vec::new();
    for (no, line) in text.lines().enumerate() {
        if is_o_line(line) {
            continue;
        }
        let toks = tokens(line);
        if toks.iter().any(|t| t == "G64") {
            continue;
        }
        let toks: Vec<&str> = toks.iter().map(|t| if t == "M2" { "M30" } else { t.as_str() }).filter(|t| *t != "G91.1").collect();
        if !toks.is_empty() {
            out.push((no + 1, toks.join(" ")));
        }
    }
    out
}

/// The checked LinuxCNC program `text` for the control of `d`.
pub fn translate(text: &str, d: &Dialect) -> Result<String, String> {
    let c = d.controller;
    if c == Controller::LinuxCnc {
        return Ok(text.to_string());
    }
    let name = c.label();
    let mut out = String::with_capacity(text.len() + 64);
    for raw in text.lines() {
        let body = raw.trim();
        if is_o_line(raw) {
            continue;
        }
        let toks = tokens(body);
        let user = !body.is_empty() && (body == d.clamp.trim() || body == d.unclamp.trim());
        for t in toks.iter().filter(|_| !user) {
            let why = match t.as_str() {
                "G33.1" | "M48" | "M49" | "M4" => Some(t!("post_dialect.no_tapping", c = name)),
                "G93" => Some(t!("post_dialect.no_simultaneous", c = name)),
                "M6" if !c.has_m6() => Some(t!("post_dialect.no_m6", c = name)),
                "G81" | "G83" | "G98" if !c.has_cycles() => Some(t!("post_dialect.no_cycles", c = name)),
                _ if t.starts_with("G43") && !c.has_g43() => Some(t!("post_dialect.no_g43", c = name)),
                _ if t.starts_with(['A', 'B', 'C']) && !c.has_rotary() => Some(t!("post_dialect.no_rotary", c = name)),
                _ => None,
            };
            if let Some(why) = why {
                return Err(why);
            }
        }
        let line: String = if toks.iter().any(|t| t == "G64") {
            if c.grbl_family() {
                continue;
            }
            "G64".into()
        } else if body == "M2" {
            "M30".into()
        } else if let Some(m) = body.strip_prefix("(MSG,").filter(|_| !c.shows_msg()) {
            format!("({})", m.trim_start().trim_end_matches(')').trim_end())
        } else if body.starts_with("( cam-develop program:") {
            body.replace("LinuxCNC", name)
        } else if body.contains("path blending limited by G64 P") {
            body.replace(
                "path blending limited by G64 P",
                if c.grbl_family() { "no path blending word" } else { "G64 without tolerance" },
            )
        } else {
            // Trimmed: the lift inside the LinuxCNC conditional is indented.
            body.to_string()
        };
        // Printable ASCII only (the Grbl family reads bytes, not characters).
        let line: String = line
            .chars()
            .map(|ch| match ch {
                '→' => "->".to_string(),
                ch if ch.is_ascii_graphic() || ch == ' ' => ch.to_string(),
                _ => "?".to_string(),
            })
            .collect();
        let line = match c.max_line() {
            Some(max) if line.len() > max && line.starts_with('(') && tokens(&line).is_empty() => {
                let mut cut: String = line.chars().take(max - 1).collect();
                cut = cut.trim_end().trim_end_matches(')').to_string();
                format!("{cut})")
            }
            _ => line,
        };
        out.push_str(&line);
        out.push('\n');
        if format!("{body}\n") == crate::cam::export_fidelity::PLANE_LINE {
            out.push_str("G91.1\n");
        }
    }
    check(text, &out, d)?;
    Ok(out)
}

/// Re-read `out` (the translation of the checked `src`).
fn check(src: &str, out: &str, d: &Dialect) -> Result<(), String> {
    let c = d.controller;
    let name = c.label();
    for (no, line) in out.lines().enumerate() {
        let line_no = no + 1;
        if let Some(max) = c.max_line() {
            if line.len() > max {
                return Err(t!("post_dialect.line_too_long", c = name, line = line_no, n = line.len(), max = max));
            }
        }
        let body = line.trim();
        if !body.is_empty() && (body == d.clamp.trim() || body == d.unclamp.trim()) {
            continue;
        }
        if body.starts_with('%') || is_o_line(line) {
            return Err(t!("post_dialect.word_not_allowed", c = name, line = line_no, w = body));
        }
        for t in tokens(line) {
            let mut ch = t.chars();
            let letter = ch.next().unwrap_or(' ');
            let num = ch.as_str();
            let ok = c.allowed_letter(letter)
                && num.parse::<f64>().is_ok_and(f64::is_finite)
                && match letter {
                    'G' => c.allowed_g(num),
                    'M' => num.parse::<u32>().is_ok_and(|m| c.allowed_m(m)),
                    _ => true,
                };
            if !ok {
                return Err(t!("post_dialect.word_not_allowed", c = name, line = line_no, w = t));
            }
        }
    }
    let (a, b) = (blocks(src), blocks(out));
    for (x, y) in a.iter().zip(&b) {
        if x.1 != y.1 {
            return Err(t!("post_dialect.moves_differ", c = name, line = y.0));
        }
    }
    if a.len() != b.len() {
        let line = b.get(a.len()).or(b.last()).map_or(0, |l| l.0);
        return Err(t!("post_dialect.moves_differ", c = name, line = line));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A checked two-section LinuxCNC program as `compose_program` writes it.
    fn program(m6: bool) -> String {
        let change = if m6 { "(T3 Schaftfraeser 6)\nT3 M6\nG43 H3\n" } else { "(MSG, T3 Schaftfraeser 6: eingespannt und Z angetastet? Weiter mit Resume)\nM0\n" };
        format!(
            "(Datei: teil.step, Export 2026-12-19 10:00)\n\
             ( cam-develop program: 1 operations, LinuxCNC )\n\
             (cam-develop section 1: Tasche )\n\
             ( cam-develop export: Tasche )\n\
             ( no G2/G3; path blending limited by G64 P )\n\
             G21 (mm)\nG90 (absolute)\nG17 (XY)\nG54\nG64 P0.0100 Q0\n{change}\
             G94 G40 G80\nS12000\nM3\nG4 P5.0\nM8\n\
             o100 if [#5422 LT 20.0000]\n  G0 Z20.0000\no100 endif\nG0 X10.0000 Y5.0000\n\
             G0 X10.0000 Y5.0000 Z20.0000\nG1 X10.0000 Y5.0000 Z-1.0000 F300.000\n\
             G3 X6.0000 Y5.0000 Z-1.0000 I-2.0000 J0.0000\nG0 X6.0000 Y5.0000 Z20.0000\nM5\nM9\nG53 G0 Z0.0000\nM2\n"
        )
    }

    fn dialect(c: Controller) -> Dialect<'static> {
        Dialect { controller: c, clamp: "M64 P0", unclamp: "M65 P0" }
    }

    #[test]
    fn linuxcnc_stays_as_it_is() {
        let p = program(true);
        assert_eq!(translate(&p, &dialect(Controller::LinuxCnc)).unwrap(), p);
    }

    #[test]
    fn grbl_gets_a_plain_lift_no_blending_and_m30() {
        let out = translate(&program(false), &dialect(Controller::Grbl)).unwrap();
        assert!(out.contains("G17 (XY)\nG91.1\nG54\n(MSG, T3"), "{out}");
        assert!(out.contains("G4 P5.0\nM8\nG0 Z20.0000\nG0 X10.0000 Y5.0000\n"), "{out}");
        assert!(!out.contains("G64") && !out.contains("#5422") && !out.contains("o100"), "{out}");
        assert!(out.ends_with("G53 G0 Z0.0000\nM30\n"), "{out}");
        assert!(out.contains("1 operations, Grbl 1.1 )") && out.contains("no path blending word"), "{out}");
        assert!(out.lines().all(|l| l.len() <= 79), "{out}");
        assert!(out.contains("(MSG, T3"), "{out}");
    }

    #[test]
    fn grbl_refuses_m6_and_rotary_grblhal_refuses_g43() {
        let e = translate(&program(true), &dialect(Controller::Grbl)).unwrap_err();
        assert!(e.contains("M6"), "{e}");
        let e = translate(&program(true), &dialect(Controller::GrblHal)).unwrap_err();
        assert!(e.contains("G43"), "{e}");
        let ok = translate(&program(true).replace("G43 H3\n", ""), &dialect(Controller::GrblHal)).unwrap();
        assert!(ok.contains("T3 M6\n"), "{ok}");
        let turned = program(false).replace("M2\n", "M65 P0\nG0 A90.000\nM64 P0\nM2\n");
        assert!(translate(&turned, &dialect(Controller::FluidNc)).is_err());
        let mach = translate(&turned, &dialect(Controller::Mach3)).unwrap();
        assert!(mach.contains("M65 P0\nG0 A90.000\nM64 P0\nM30\n"), "{mach}");
    }

    #[test]
    fn mach_keeps_g43_writes_bare_g64_and_plain_messages() {
        for c in [Controller::Mach3, Controller::Mach4] {
            let out = translate(&program(true), &dialect(c)).unwrap();
            assert!(out.contains("G54\nG64\n(T3 Schaftfraeser 6)\nT3 M6\nG43 H3\n"), "{out}");
            let manual = translate(&program(false), &dialect(c)).unwrap();
            assert!(manual.contains("\n(T3 Schaftfraeser 6: eingespannt") && !manual.contains("MSG"), "{manual}");
        }
    }

    #[test]
    fn tapping_simultaneous_and_cycles_are_refused_by_name() {
        let tap = program(false).replace("G1 X10.0000 Y5.0000 Z-1.0000 F300.000\n", "G33.1 X10.0000 Y5.0000 Z-15.0000 K1.2500\n");
        assert!(translate(&tap, &dialect(Controller::Mach4)).is_err());
        let sim = program(false).replace("G94 G40 G80\n", "G94 G40 G80\nG93\n");
        assert!(translate(&sim, &dialect(Controller::GrblHal)).is_err());
        let cyc = program(false).replace("G1 X10.0000 Y5.0000 Z-1.0000 F300.000\n", "F120.000\nG98 G81 X10.0000 Y5.0000 Z-8.0000 R0.5000\nG80\n");
        assert!(translate(&cyc, &dialect(Controller::Grbl)).is_err());
        assert!(translate(&cyc, &dialect(Controller::GrblHal)).unwrap().contains("G98 G81 X10.0000 Y5.0000 Z-8.0000 R0.5000\n"));
    }

    #[test]
    fn grbl_cuts_long_comments_and_refuses_long_blocks() {
        let long = format!("({}→)\n", "x".repeat(120));
        let out = translate(&format!("{long}{}", program(false)), &dialect(Controller::Grbl)).unwrap();
        assert!(out.lines().next().unwrap().len() <= 79 && out.starts_with("(xxx"), "{out}");
        let block = program(false).replace("G1 X10.0000 Y5.0000 Z-1.0000 F300.000\n", &format!("G1 X10.0000 Y5.0000 Z-1.0000 F300.000 ({})\n", "y".repeat(60)));
        // A comment behind words is not cut: the block is refused.
        assert!(translate(&block, &dialect(Controller::Grbl)).is_err());
    }

    #[test]
    fn the_re_read_finds_a_changed_move() {
        let d = dialect(Controller::Mach3);
        let src = program(false);
        let out = translate(&src, &d).unwrap();
        assert!(check(&src, &out, &d).is_ok());
        let bad = out.replace("Z-1.0000 F300.000", "Z-1.1000 F300.000");
        assert!(check(&src, &bad, &d).is_err());
        let dropped = out.replace("G53 G0 Z0.0000\n", "");
        assert!(check(&src, &dropped, &d).is_err());
    }
}

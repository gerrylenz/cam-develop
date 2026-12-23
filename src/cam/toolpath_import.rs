//! Lightweight toolpath file import (G-code subset + XYZ tables).
//!
//! Supported:
//! - `X Y Z` or `X,Y,Z` coordinate lines (feed by default)
//! - G0/G00 (rapid) and G1/G01 (feed) with modal X/Y/Z
//! - G2/G3 arcs in XY (I/J or R), tessellated to chords (Phase 22)
//! - Modal **F** (feed units/min) and **S** (spindle rpm) — Phase 33
//! - Modal **T** (tool number); M6 ignored as marker — Phase 35
//! - **M3/M4/M5** spindle CW / CCW / off — Phase 38
//! - **M7/M8/M9** coolant mist / flood / off — Phase 39
//! - **M0/M1** program stops (attached to next XYZ point) — Phase 42
//! - **G20** (inches) / **G21** (mm), modal: X Y Z I J R and F come out in mm
//! - Comments: `# …`, `(…)`, `; …`

use crate::cam::toolpath::{
    CoolantState, MotionType, ProgramStop, SpindleState, Toolpath, ToolpathPoint,
};
use crate::cam::toolpath_arc::{center_from_radius_xy, tessellate_arc_xy};
use crate::scene::object_id::ToolpathId;
use glam::dvec3;
use std::fs;
use std::path::Path;

/// Default chord tolerance for arc tessellation [model units].
pub const ARC_CHORD_TOL: f64 = 0.1;

const MM_PER_INCH: f64 = 25.4;

#[derive(Debug)]
pub enum ToolpathImportError {
    Io(std::io::Error),
    Empty(String),
    Parse { line: usize, msg: String },
    Other(String),
}

impl std::fmt::Display for ToolpathImportError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Io(e) => f.write_str(&t!("path_import.err.io", e = e)),
            Self::Empty(p) => f.write_str(&t!("path_import.err.empty", path = p)),
            Self::Parse { line, msg } => f.write_str(&t!("path_import.err.parse", line = line, msg = msg)),
            Self::Other(m) => f.write_str(m),
        }
    }
}

impl std::error::Error for ToolpathImportError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Io(e) => Some(e),
            _ => None,
        }
    }
}

impl From<std::io::Error> for ToolpathImportError {
    fn from(e: std::io::Error) -> Self {
        Self::Io(e)
    }
}

pub fn load_toolpath_file(path: &Path, id: ToolpathId) -> Result<Toolpath, ToolpathImportError> {
    let text = fs::read_to_string(path)?;
    let (points, inches) = parse_program(&text, ARC_CHORD_TOL)?;
    if points.is_empty() {
        return Err(ToolpathImportError::Empty(path.display().to_string()));
    }
    let name = path
        .file_stem()
        .map(|s| s.to_string_lossy().into_owned())
        .unwrap_or_else(|| t!("path_import.default_name").into());
    let mut tp = Toolpath::new(id, name, points).with_source(path.to_path_buf());
    if inches {
        tp.notes.push(t!("path_import.from_inch").into());
    }
    Ok(tp)
}

#[cfg(test)]
pub fn parse_toolpath_text(text: &str) -> Result<Vec<ToolpathPoint>, ToolpathImportError> {
    parse_toolpath_text_with_tol(text, ARC_CHORD_TOL)
}

#[cfg(test)]
pub fn parse_toolpath_text_with_tol(
    text: &str,
    chord_tol: f64,
) -> Result<Vec<ToolpathPoint>, ToolpathImportError> {
    parse_program(text, chord_tol).map(|(points, _)| points)
}

/// The points of the program in mm, and whether it switched to inches (G20).
fn parse_program(text: &str, chord_tol: f64) -> Result<(Vec<ToolpathPoint>, bool), ToolpathImportError> {
    // mm per unit of the program.
    let mut unit = 1.0_f64;
    let mut inches = false;
    let mut points = Vec::new();
    let mut x = 0.0_f64;
    let mut y = 0.0_f64;
    let mut z = 0.0_f64;
    let mut have_pos = false;
    let mut motion = MotionType::Feed;
    let mut feed_rate: Option<f64> = None;
    let mut spindle_rpm: Option<f64> = None;
    let mut tool_number: Option<u32> = None;
    let mut spindle = SpindleState::Off;
    let mut coolant = CoolantState::Off;
    let mut pending_stop = ProgramStop::None;

    for (idx, raw) in text.lines().enumerate() {
        let line_no = idx + 1;
        let line = strip_comment(raw).trim().to_string();
        if line.is_empty() {
            continue;
        }

        let upper = line.to_ascii_uppercase();
        if looks_like_gcode(&upper) {
            let mut line_motion = motion;
            let mut g_arc: Option<bool> = None; // Some(true)=G2 CW, Some(false)=G3 CCW
            let mut nx = x;
            let mut ny = y;
            let mut nz = z;
            let mut i_off = None::<f64>;
            let mut j_off = None::<f64>;
            let mut r_word = None::<f64>;
            let mut xyz_changed = false;
            // The units hold for the whole line, wherever the word stands.
            for token in upper.split_whitespace() {
                match token.strip_prefix('G').and_then(|n| n.parse::<f64>().ok()) {
                    Some(20.0) => {
                        unit = MM_PER_INCH;
                        inches = true;
                    }
                    Some(21.0) => unit = 1.0,
                    _ => {}
                }
            }
            let length = |token: &str, axis: char| parse_axis(token, axis).map(|v| v * unit);

            for token in upper.split_whitespace() {
                if token.starts_with('G') {
                    match parse_g_word(token) {
                        Some(0) => {
                            line_motion = MotionType::Rapid;
                            g_arc = None;
                        }
                        Some(1) => {
                            line_motion = MotionType::Feed;
                            g_arc = None;
                        }
                        Some(2) => {
                            line_motion = MotionType::Feed;
                            g_arc = Some(true);
                        }
                        Some(3) => {
                            line_motion = MotionType::Feed;
                            g_arc = Some(false);
                        }
                        Some(_) => {}
                        None => {
                            return Err(ToolpathImportError::Parse {
                                line: line_no,
                                msg: t!("path_import.bad_g_word", token = token),
                            });
                        }
                    }
                } else if let Some(v) = length(token, 'X') {
                    nx = v;
                    xyz_changed = true;
                    have_pos = true;
                } else if let Some(v) = length(token, 'Y') {
                    ny = v;
                    xyz_changed = true;
                    have_pos = true;
                } else if let Some(v) = length(token, 'Z') {
                    nz = v;
                    xyz_changed = true;
                    have_pos = true;
                } else if let Some(v) = length(token, 'I') {
                    i_off = Some(v);
                } else if let Some(v) = length(token, 'J') {
                    j_off = Some(v);
                } else if let Some(v) = length(token, 'R') {
                    r_word = Some(v);
                } else if let Some(v) = length(token, 'F') {
                    feed_rate = Some(v);
                } else if let Some(v) = parse_axis(token, 'S') {
                    spindle_rpm = Some(v);
                } else if let Some(v) = parse_axis(token, 'T') {
                    if v >= 0.0 && v < u32::MAX as f64 {
                        tool_number = Some(v as u32);
                    }
                } else if token.starts_with('M') {
                    match parse_m_word(token) {
                        Some(0) => pending_stop = ProgramStop::Mandatory,
                        Some(1) => pending_stop = ProgramStop::Optional,
                        Some(3) => spindle = SpindleState::Cw,
                        Some(4) => spindle = SpindleState::Ccw,
                        Some(5) => spindle = SpindleState::Off,
                        Some(6) => {} // tool change marker
                        Some(7) => coolant = coolant.with_m7(),
                        Some(8) => coolant = coolant.with_m8(),
                        Some(9) => coolant = CoolantState::Off,
                        Some(_) | None => {}
                    }
                }
                // Ignore K for now.
            }

            motion = line_motion;

            if let Some(clockwise) = g_arc {
                if !have_pos {
                    return Err(ToolpathImportError::Parse {
                        line: line_no,
                        msg: t!("path_import.arc_no_start").into(),
                    });
                }
                let start = dvec3(x, y, z);
                let end = dvec3(nx, ny, nz);
                let center = if let (Some(i), Some(j)) = (i_off, j_off) {
                    dvec3(start.x + i, start.y + j, start.z)
                } else if let Some(r) = r_word {
                    center_from_radius_xy(start, end, r, clockwise).ok_or(
                        ToolpathImportError::Parse {
                            line: line_no,
                            msg: t!("path_import.bad_arc_radius", r = r),
                        },
                    )?
                } else if let Some(i) = i_off {
                    dvec3(start.x + i, start.y + j_off.unwrap_or(0.0), start.z)
                } else if let Some(j) = j_off {
                    dvec3(start.x + i_off.unwrap_or(0.0), start.y + j, start.z)
                } else {
                    return Err(ToolpathImportError::Parse {
                        line: line_no,
                        msg: t!("path_import.arc_needs_ijr").into(),
                    });
                };

                let arc_pts = tessellate_arc_xy(start, end, center, clockwise, chord_tol);
                for p in arc_pts {
                    let stop = std::mem::take(&mut pending_stop);
                    points.push(
                        ToolpathPoint::xyz(p, MotionType::Feed)
                            .with_rates(feed_rate, spindle_rpm)
                            .with_tool(tool_number)
                            .with_spindle(spindle)
                            .with_coolant(coolant)
                            .with_stop(stop),
                    );
                }
                x = nx;
                y = ny;
                z = nz;
            } else if xyz_changed && have_pos {
                x = nx;
                y = ny;
                z = nz;
                let stop = std::mem::take(&mut pending_stop);
                points.push(
                    ToolpathPoint::xyz(dvec3(x, y, z), line_motion)
                        .with_rates(feed_rate, spindle_rpm)
                        .with_tool(tool_number)
                        .with_spindle(spindle)
                        .with_coolant(coolant)
                        .with_stop(stop),
                );
            }
            continue;
        }

        if let Some((px, py, pz)) = parse_xyz_triplet(&line) {
            x = px * unit;
            y = py * unit;
            z = pz * unit;
            have_pos = true;
            let stop = std::mem::take(&mut pending_stop);
            points.push(
                ToolpathPoint::xyz(dvec3(x, y, z), motion)
                    .with_rates(feed_rate, spindle_rpm)
                    .with_tool(tool_number)
                    .with_spindle(spindle)
                    .with_coolant(coolant)
                    .with_stop(stop),
            );
            continue;
        }

        return Err(ToolpathImportError::Parse {
            line: line_no,
            msg: t!("path_import.not_recognized", line = line),
        });
    }

    Ok((points, inches))
}

fn strip_comment(line: &str) -> String {
    let mut s = line.to_string();
    // Parentheses first so ';' inside `( … ; … )` is not treated as EOL comment.
    while let (Some(a), Some(b)) = (s.find('('), s.find(')')) {
        if b > a {
            s.replace_range(a..=b, " ");
        } else {
            break;
        }
    }
    if let Some(i) = s.find('#') {
        s.truncate(i);
    }
    if let Some(i) = s.find(';') {
        s.truncate(i);
    }
    s
}

fn looks_like_gcode(upper: &str) -> bool {
    upper.split_whitespace().any(|t| {
        t.starts_with('G')
            || t.starts_with('X')
            || t.starts_with('Y')
            || t.starts_with('Z')
            || t.starts_with('I')
            || t.starts_with('J')
            || t.starts_with('K')
            || t.starts_with('R')
            || t.starts_with('F')
            || t.starts_with('S')
            || t.starts_with('T')
            || t.starts_with('M')
    }) && upper.chars().any(|c| c.is_ascii_alphabetic())
}

fn parse_g_word(token: &str) -> Option<u32> {
    let rest = token.trim_start_matches('G');
    let n: f64 = rest.parse().ok()?;
    Some(n as u32)
}

fn parse_m_word(token: &str) -> Option<u32> {
    let rest = token.trim_start_matches('M');
    let n: f64 = rest.parse().ok()?;
    Some(n as u32)
}

fn parse_axis(token: &str, axis: char) -> Option<f64> {
    if !token.starts_with(axis) {
        return None;
    }
    token[1..].parse().ok()
}

fn parse_xyz_triplet(line: &str) -> Option<(f64, f64, f64)> {
    let sep = if line.contains(',') { ',' } else { ' ' };
    let parts: Vec<&str> = if sep == ',' {
        line.split(',')
            .map(str::trim)
            .filter(|s| !s.is_empty())
            .collect()
    } else {
        line.split_whitespace().collect()
    };
    if parts.len() != 3 {
        return None;
    }
    Some((
        parts[0].parse().ok()?,
        parts[1].parse().ok()?,
        parts[2].parse().ok()?,
    ))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The same program in inches and in mm gives the same path: lines, arcs
    /// by I/J and by R, feeds, G20 behind the coordinates, G21 in between.
    #[test]
    fn inches_come_out_in_mm() {
        let mm = "\
G21 G90
S3000 M3
G0 X25.4 Y0 Z12.7
G1 Z-2.54 F254
G3 X0 Y25.4 I-25.4 J0
G2 X25.4 Y25.4 R25.4 F508
G1 X50.8
50.8 0 0
";
        let inch = "\
G0 X1 Y0 Z0.5 G20 S3000 M3
G1 Z-0.1 F10
G3 X0 Y1 I-1 J0
G2 X1 Y1 R1 F20
G21 G1 X50.8
G20
2 0 0
";
        let (a, a_in) = parse_program(mm, ARC_CHORD_TOL).unwrap();
        let (b, b_in) = parse_program(inch, ARC_CHORD_TOL).unwrap();
        assert!(!a_in && b_in);
        assert!(a.len() > 10, "arcs in chords");
        assert_eq!(a.len(), b.len());
        for (p, q) in a.iter().zip(&b) {
            assert!((p.position - q.position).length() < 1e-9, "{:?} {:?}", p.position, q.position);
            assert_eq!(p.motion, q.motion);
            assert_eq!(p.spindle_rpm, q.spindle_rpm);
            match (p.feed_rate, q.feed_rate) {
                (Some(f), Some(g)) => assert!((f - g).abs() < 1e-9, "{f} {g}"),
                (f, g) => assert_eq!(f, g),
            }
        }
    }

    /// A file in inches says so in the path's notes, one in mm does not.
    #[test]
    fn an_inch_file_is_noted() {
        let dir = tempfile::tempdir().unwrap();
        for (unit, x, noted) in [("G20", 25.4, true), ("G21", 1.0, false)] {
            let p = dir.path().join(format!("{unit}.nc"));
            std::fs::write(&p, format!("{unit}\nG0 X0 Y0 Z1\nG1 X1 F5\n")).unwrap();
            let tp = load_toolpath_file(&p, ToolpathId(1)).unwrap();
            assert!((tp.points[1].position.x - x).abs() < 1e-9);
            assert_eq!(!tp.notes.is_empty(), noted, "{unit}");
        }
    }

    #[test]
    fn parses_xyz_table() {
        let pts = parse_toolpath_text("0 0 10\n10 0 10\n10 10 5\n").unwrap();
        assert_eq!(pts.len(), 3);
        assert_eq!(pts[2].motion, MotionType::Feed);
    }

    #[test]
    fn parses_gcode_modal() {
        let text = "\
G0 X0 Y0 Z20
G1 Z0 F100
G1 X50
G0 Z20
";
        let pts = parse_toolpath_text(text).unwrap();
        assert_eq!(pts.len(), 4);
        assert_eq!(pts[0].motion, MotionType::Rapid);
        assert_eq!(pts[1].motion, MotionType::Feed);
        assert_eq!(pts[2].motion, MotionType::Feed);
        assert_eq!(pts[3].motion, MotionType::Rapid);
        assert!((pts[2].position.x - 50.0).abs() < 1e-9);
        assert!((pts[2].position.z - 0.0).abs() < 1e-9);
        assert_eq!(pts[1].feed_rate, Some(100.0));
        assert_eq!(pts[2].feed_rate, Some(100.0));
    }

    #[test]
    fn program_stop_navigation() {
        let text = "\
G0 X0 Y0 Z10
M0
G1 Z0 F100
G1 X10
M1
G0 Z10
";
        let pts = parse_toolpath_text(text).unwrap();
        let tp = crate::cam::toolpath::Toolpath::new(ToolpathId(3), "s", pts);
        let stops = tp.program_stop_indices();
        assert_eq!(stops.len(), 2);
        assert_eq!(tp.next_program_stop_after(0), Some(stops[0]));
        assert_eq!(tp.next_program_stop_after(stops[0]), Some(stops[1]));
        assert_eq!(tp.prev_program_stop_before(stops[1]), Some(stops[0]));
    }

    #[test]
    fn parses_program_stop_m0() {
        let text = "\
G0 X0 Y0 Z10
G1 Z0 F100
M0
G0 Z10
G1 X20
";
        let pts = parse_toolpath_text(text).unwrap();
        assert_eq!(pts.len(), 4);
        assert_eq!(pts[2].program_stop, ProgramStop::Mandatory);
        assert!((pts[2].position.z - 10.0).abs() < 1e-9);
        assert_eq!(pts[3].program_stop, ProgramStop::None);
    }

    #[test]
    fn parses_coolant_m7_m8_m9() {
        let text = "\
M3 S2000
M8
G0 X0 Y0 Z5
G1 Z0 F100
M7
G1 X10
M9
G0 Z5
";
        let pts = parse_toolpath_text(text).unwrap();
        assert_eq!(pts[0].coolant, CoolantState::Flood);
        assert_eq!(pts[1].coolant, CoolantState::Flood);
        assert_eq!(pts[2].coolant, CoolantState::Both);
        assert_eq!(pts[3].coolant, CoolantState::Off);
    }

    #[test]
    fn parses_spindle_m3_m5() {
        let text = "\
S3000 M3
G0 X0 Y0 Z10
G1 Z0 F100
M5
G0 Z10
";
        let pts = parse_toolpath_text(text).unwrap();
        assert_eq!(pts.len(), 3);
        assert_eq!(pts[0].spindle, SpindleState::Cw);
        assert_eq!(pts[0].spindle_rpm, Some(3000.0));
        assert_eq!(pts[1].spindle, SpindleState::Cw);
        assert_eq!(pts[2].spindle, SpindleState::Off);
    }

    #[test]
    fn parses_tool_number_modal() {
        let text = "\
T1 M6
G0 X0 Y0 Z10
G1 Z0 F100
T2 M6
G0 X20 Y0 Z10
G1 Z0 F80
";
        let pts = parse_toolpath_text(text).unwrap();
        assert_eq!(pts.len(), 4);
        assert_eq!(pts[0].tool_number, Some(1));
        assert_eq!(pts[1].tool_number, Some(1));
        assert_eq!(pts[2].tool_number, Some(2));
        assert_eq!(pts[3].tool_number, Some(2));
        let tp = Toolpath::new(ToolpathId(1), "t", pts);
        assert_eq!(tp.tool_change_indices(), vec![0, 2]);
    }

    #[test]
    fn parses_feed_and_spindle_modal() {
        let text = "\
S4500 M3
G0 X0 Y0 Z20
G1 Z0 F200
G1 X100 F400
G0 Z20
";
        let pts = parse_toolpath_text(text).unwrap();
        assert_eq!(pts.len(), 4);
        assert_eq!(pts[0].spindle_rpm, Some(4500.0));
        assert_eq!(pts[1].feed_rate, Some(200.0));
        assert_eq!(pts[1].spindle_rpm, Some(4500.0));
        assert_eq!(pts[2].feed_rate, Some(400.0));
        assert_eq!(pts[2].spindle_rpm, Some(4500.0));
        let tp = crate::cam::toolpath::Toolpath::new(ToolpathId(9), "fs", pts);
        let est = tp.estimate_cycle_time(5_000.0);
        // feed 20@200 + feed 100@400 + rapid 20@5000 = 6 + 15 + 0.24 = 21.24 s
        assert!((est.seconds - 21.24).abs() < 0.05);
    }

    #[test]
    fn parses_g3_quarter_ijk() {
        let text = "\
G0 X10 Y0 Z0
G3 X0 Y10 I-10 J0
";
        let pts = parse_toolpath_text_with_tol(text, 0.2).unwrap();
        assert!(pts.len() > 3);
        let last = pts.last().unwrap();
        assert!((last.position.x).abs() < 1e-6);
        assert!((last.position.y - 10.0).abs() < 1e-6);
        assert_eq!(pts[0].motion, MotionType::Rapid);
        assert!(pts[1..].iter().all(|p| p.motion == MotionType::Feed));
    }

    #[test]
    fn parses_g2_with_r() {
        let text = "\
G0 X0 Y0 Z0
G2 X10 Y0 R10
";
        let pts = parse_toolpath_text_with_tol(text, 0.15).unwrap();
        assert!(pts.len() > 3);
        let last = pts.last().unwrap();
        assert!((last.position.x - 10.0).abs() < 1e-6);
        // Short G2 left→right bulges above Y=0
        let max_y = pts
            .iter()
            .map(|p| p.position.y)
            .fold(f64::NEG_INFINITY, f64::max);
        assert!(max_y > 1.0);
    }

    #[test]
    fn paren_comment_with_semicolon_ignored() {
        let text = "\
( All moves are G0; height-field milling ignores Rapid )
G0 X0 Y0 Z10
G0 X5 Y0 Z10
";
        let pts = parse_toolpath_text(text).unwrap();
        assert_eq!(pts.len(), 2);
        assert!(pts.iter().all(|p| p.motion == MotionType::Rapid));
    }

    #[test]
    fn loads_rapid_only_fixture() {
        let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/rapid_only.nc");
        let tp = load_toolpath_file(&path, ToolpathId(1)).unwrap();
        assert!(tp.points.len() >= 10);
        assert!(tp.points.iter().all(|p| p.motion == MotionType::Rapid));
    }

    #[test]
    fn loads_clearance_xy_fixture() {
        let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/clearance_xy.nc");
        let tp = load_toolpath_file(&path, ToolpathId(2)).unwrap();
        assert!(tp.points.len() >= 8);
        assert!(tp.points.iter().all(|p| p.motion == MotionType::Rapid));
        assert!(tp.points.iter().any(|p| p.position.z < 10.0));
        assert!(tp.points.iter().any(|p| p.position.z > 30.0));
    }
}

//! Export toolpaths as a G0/G1 NC subset (Phase 20 / 13.22).
//!
//! Round-trips with [`crate::cam::export_fidelity`] for the supported dialect.
//! Emits modal F/S when present (Phase 33). Optional WCS origin (Phase 37).
//! XYZ leaves the file quantized to [`crate::cam::export_fidelity::EXPORT_XYZ_DECIMALS`].
//!
//! Phase 13.29 — productive file writes require [`ExportSafetyPermit`]
//! ([`ReleaseClass::Unrestricted`] only). `format_*` helpers do not write files
//! and are not a productive export API by themselves.

use crate::cam::export_fidelity::{PreparedExport, format_prepared_export_gcode};
use crate::cam::export_safety::ExportSafetyPermit;
#[cfg(test)]
use crate::cam::toolpath::Toolpath;
#[cfg(test)]
use crate::cam::wcs::WcsFrame;
#[cfg(test)]
use glam::DVec3;
use std::fs;
use std::io::Write;
use std::path::{Path, PathBuf};

#[derive(Debug)]
#[cfg_attr(not(test), allow(dead_code))]
pub enum ToolpathExportError {
    Io(std::io::Error),
    Empty,
    NotMachineExecutable(String),
    InvalidWcs(String),
    Safety(String),
    /// Refusal of the export gates; the text says what is missing.
    Refused(String),
}

impl std::fmt::Display for ToolpathExportError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Io(e) => f.write_str(&t!("export.err.io", e = e)),
            Self::Empty => f.write_str(t!("export.err.empty")),
            Self::NotMachineExecutable(m) => f.write_str(&t!("export.err.not_3axis", m = m)),
            Self::InvalidWcs(m) => f.write_str(&t!("export.err.invalid_wcs", m = m)),
            Self::Safety(m) => f.write_str(&t!("export.err.safety", m = m)),
            Self::Refused(m) => f.write_str(m),
        }
    }
}

impl std::error::Error for ToolpathExportError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Io(e) => Some(e),
            _ => None,
        }
    }
}

impl From<std::io::Error> for ToolpathExportError {
    fn from(e: std::io::Error) -> Self {
        Self::Io(e)
    }
}

#[cfg(test)]
/// True when `approach` is compatible with the setup spindle for 3-axis G-code export.
pub fn approach_is_machine_executable(approach: glam::DVec3, setup_axis: glam::DVec3) -> bool {
    matches!(
        crate::cam::strategy::evaluate_machine_capability(approach, setup_axis).verdict,
        crate::cam::strategy::StrategyVerdict::Suitable
    )
}

/// Guard: refuse NC export when the cut approach is not 3-axis executable on `setup_axis`.
pub fn assert_machine_executable_for_export(
    approach: glam::DVec3,
    setup_axis: glam::DVec3,
) -> Result<(), ToolpathExportError> {
    let m = crate::cam::strategy::evaluate_machine_capability(approach, setup_axis);
    if matches!(m.verdict, crate::cam::strategy::StrategyVerdict::Suitable) {
        Ok(())
    } else {
        Err(ToolpathExportError::NotMachineExecutable(
            m.messages
                .first()
                .cloned()
                .unwrap_or_else(|| t!("export.approach_not_spindle").into()),
        ))
    }
}

/// Positioned 3+1: a setup that needs a rotary position may only be exported
/// when the postprocessor can output (and clamp) that position. The current
/// postprocessor writes X/Y/Z only → refused, never silently as 3-axis.
pub fn assert_setup_rotary_exportable(
    setup: Option<&crate::cam::setup::CamSetup>,
    kin: &crate::cam::machine_kinematics::MachineKinematics,
) -> Result<(), ToolpathExportError> {
    let Some(pos) = setup.and_then(|s| s.rotary_position) else {
        return Ok(());
    };
    if kin.postprocessor_rotary_output {
        return Ok(());
    }
    Err(ToolpathExportError::NotMachineExecutable(t!(
        "export.rotary_not_output",
        axis = pos.axis.label(),
        angle = format!("{:.3}", pos.angle_deg)
    )))
}

#[cfg(test)]
/// Format a toolpath as ISO-like G-code (mm, absolute XYZ).
pub fn format_toolpath_gcode(path: &Toolpath) -> Result<String, ToolpathExportError> {
    format_toolpath_gcode_with_origin(path, DVec3::ZERO)
}

#[cfg(test)]
/// Like [`format_toolpath_gcode`], but subtracts `wcs_origin` from every point
/// so the file is in workpiece coordinates (Phase 37).
pub fn format_toolpath_gcode_with_origin(
    path: &Toolpath,
    wcs_origin: DVec3,
) -> Result<String, ToolpathExportError> {
    let frame = WcsFrame {
        origin: wcs_origin,
        orientation: glam::DQuat::IDENTITY,
    };
    format_toolpath_gcode_with_frame(path, &frame)
}

#[cfg(test)]
/// Export in a full setup WCS frame via the central [`PreparedExport`] path.
///
/// `path` must be original CAM world tips (or already prepared for `frame`).
pub fn format_toolpath_gcode_with_frame(
    path: &Toolpath,
    frame: &WcsFrame,
) -> Result<String, ToolpathExportError> {
    let prep = PreparedExport::prepare(path, frame).map_err(ToolpathExportError::InvalidWcs)?;
    Ok(format_prepared_export_gcode(&prep))
}

/// Emit G-code from an already prepared export (no re-prepare).
pub fn format_prepared_export(prep: &PreparedExport) -> Result<String, ToolpathExportError> {
    if prep.wcs_points().is_empty() {
        return Err(ToolpathExportError::Empty);
    }
    Ok(format_prepared_export_gcode(prep))
}

/// Productive G-Code write — requires Unrestricted [`ExportSafetyPermit`].
///
/// Gate runs **before** any file create; on rejection no file is written.
#[cfg(test)]
pub fn save_prepared_export(
    path: &Path,
    prep: &PreparedExport,
    permit: &ExportSafetyPermit,
) -> Result<(), ToolpathExportError> {
    save_prepared_export_in_slot(path, prep, permit, None, None, None)
}

/// [`save_prepared_export`] selecting the work offset the coordinates refer to
/// (`None`: no word, whatever offset is active applies).
pub fn save_prepared_export_in_slot(
    path: &Path,
    prep: &PreparedExport,
    permit: &ExportSafetyPermit,
    slot: Option<crate::cam::wcs::WcsSlot>,
    post: Option<&crate::cam::linuxcnc_post::LinuxCncPost>,
    script: Option<(&crate::cam::nc_post::Script, &crate::cam::nc_post::ProgramInfo)>,
) -> Result<(), ToolpathExportError> {
    let text = checked_export_text(prep, permit, slot, post)?;
    let mut text = with_confirmations(&text, permit);
    // Written by the control's post script, read back and compared.
    if let Some((script, info)) = script {
        text = crate::cam::nc_post::post(script, &text, info).map_err(ToolpathExportError::Safety)?;
    }
    write_gcode_atomic(path, &text)
}

/// The released text of one prepared path: permit checked, work offset
/// inserted, the written moves re-read and compared with the prepared
/// path, then the program frame (`post`) around them.
pub fn checked_export_text(
    prep: &PreparedExport,
    permit: &ExportSafetyPermit,
    slot: Option<crate::cam::wcs::WcsSlot>,
    post: Option<&crate::cam::linuxcnc_post::LinuxCncPost>,
) -> Result<String, ToolpathExportError> {
    use crate::cam::export_fidelity as ef;
    permit
        .require_gcode_export()
        .map_err(ToolpathExportError::Safety)?;
    permit
        .assert_matches_prepared(prep)
        .map_err(ToolpathExportError::Safety)?;
    let mut text = format_prepared_export(prep)?;
    if let Some(slot) = slot {
        let with = format!("{}{}\n", ef::PLANE_LINE, slot.label());
        let new = text.replacen(ef::PLANE_LINE, &with, 1);
        if new == text {
            return Err(ToolpathExportError::Safety(
                t!("export.offset_not_written").into(),
            ));
        }
        text = new;
    }
    // The written text (header additions included) still is the checked path.
    let (parsed, inv) = ef::parse_cam_develop_export_ex(&text)
        .map_err(|e| ToolpathExportError::Safety(e.to_string()))?;
    // 4-axis simultaneous: the rotary word as written and the inverse-time
    // feed of every turning block, too.
    let same_opt = |a: Option<f64>, b: Option<f64>| match (a, b) {
        (None, None) => true,
        (Some(x), Some(y)) => (x - y).abs() <= 1e-9,
        _ => false,
    };
    let rot = prep.rotary();
    let same = parsed.len() == prep.wcs_points().len()
        && parsed
            .iter()
            .zip(prep.wcs_points())
            .zip(inv.iter().zip(prep.inverse_time()))
            .all(|((a, b), (ia, ib))| {
                a.motion == b.motion
                    && (a.position - b.position).length() <= 1e-12
                    && same_opt(a.rotary_deg, b.rotary_deg.zip(rot).map(|(t, r)| r.program_angle(t)))
                    && same_opt(*ia, *ib)
            });
    if !same || !ef::export_text_has_forbidden_motion(&text).is_empty() {
        return Err(ToolpathExportError::Safety(
            t!("export.text_differs").into(),
        ));
    }
    // Program frame last: it only adds its own lines around the verified moves.
    if let Some(post) = post {
        let framed = post.apply(&text).map_err(ToolpathExportError::Safety)?;
        // The compensation only adds its own lines, too.
        if let Some(c) = &post.comp {
            let plain = crate::cam::linuxcnc_post::LinuxCncPost { comp: None, ..post.clone() };
            if crate::cam::cutter_comp::without(&framed, c) != plain.apply(&text).map_err(ToolpathExportError::Safety)? {
                return Err(ToolpathExportError::Safety(t!("export.text_differs").into()));
            }
        }
        text = framed;
    }
    Ok(text)
}

/// Adds the user confirmations the release rests on as comments (motion lines
/// stay byte-identical), after a leading `%` / `O` line.
pub fn with_confirmations(text: &str, permit: &ExportSafetyPermit) -> String {
    let mut head: String = String::new();
    for n in permit.confirmations() {
        let clean = crate::cam::export_fidelity::comment_text(n);
        head.push_str(&format!("({clean})\n"));
    }
    if head.is_empty() {
        return text.to_string();
    }
    let mut at = 0;
    for line in text.split_inclusive('\n') {
        let l = line.trim_start();
        if !(l.starts_with('%') || l.starts_with('O')) {
            break;
        }
        at += line.len();
    }
    format!("{}{head}{}", &text[..at], &text[at..])
}

/// Test-only raw Toolpath write — **not** a productive export API (Phase 13.36).
///
/// Productive writes must use [`save_prepared_export`] with PreparedExport binding.
#[cfg(test)]
pub fn save_toolpath_file(
    path: &Path,
    toolpath: &Toolpath,
    permit: &ExportSafetyPermit,
) -> Result<(), ToolpathExportError> {
    save_toolpath_file_with_origin(path, toolpath, DVec3::ZERO, permit)
}

/// Test-only — see [`save_toolpath_file`].
#[cfg(test)]
pub fn save_toolpath_file_with_origin(
    path: &Path,
    toolpath: &Toolpath,
    wcs_origin: DVec3,
    permit: &ExportSafetyPermit,
) -> Result<(), ToolpathExportError> {
    permit
        .require_gcode_export()
        .map_err(ToolpathExportError::Safety)?;
    let text = format_toolpath_gcode_with_origin(toolpath, wcs_origin)?;
    write_gcode_atomic(path, &text)
}

pub fn write_gcode_atomic(path: &Path, text: &str) -> Result<(), ToolpathExportError> {
    let parent = path.parent().unwrap_or_else(|| Path::new("."));
    let mut tmp = PathBuf::from(parent);
    let name = path
        .file_name()
        .and_then(|s| s.to_str())
        .unwrap_or("export.nc");
    tmp.push(format!(".{name}.cam-export-tmp"));
    {
        let mut f = fs::File::create(&tmp)?;
        f.write_all(text.as_bytes())?;
        f.sync_all()?;
    }
    fs::rename(&tmp, path).map_err(|e| {
        let _ = fs::remove_file(&tmp);
        ToolpathExportError::Io(e)
    })?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cam::toolpath::{MotionType, Toolpath, ToolpathPoint};
    use crate::cam::toolpath_import::parse_toolpath_text;
    use crate::scene::object_id::ToolpathId;
    use glam::dvec3;

    #[test]
    fn round_trip_gcode() {
        let tp = Toolpath::new(
            ToolpathId(1),
            "demo",
            vec![
                ToolpathPoint::xyz(dvec3(0.0, 0.0, 20.0), MotionType::Rapid),
                ToolpathPoint::xyz(dvec3(0.0, 0.0, 2.0), MotionType::Feed)
                    .with_rates(Some(200.0), Some(4500.0)),
                ToolpathPoint::xyz(dvec3(40.0, 0.0, 2.0), MotionType::Feed)
                    .with_rates(Some(200.0), Some(4500.0)),
                ToolpathPoint::xyz(dvec3(0.0, 0.0, 20.0), MotionType::Rapid),
            ],
        );
        let text = format_toolpath_gcode(&tp).unwrap();
        assert!(text.contains("G0"));
        assert!(text.contains("G1"));
        assert!(text.contains("F200"));
        assert!(text.contains("S4500"));
        let pts = parse_toolpath_text(&text).unwrap();
        assert_eq!(pts.len(), 4);
        assert_eq!(pts[0].motion, MotionType::Rapid);
        assert_eq!(pts[1].motion, MotionType::Feed);
        assert_eq!(pts[1].feed_rate, Some(200.0));
        assert_eq!(pts[1].spindle_rpm, Some(4500.0));
        assert!((pts[2].position.x - 40.0).abs() < 1e-6);
        assert_eq!(pts[3].motion, MotionType::Rapid);
    }

    #[test]
    fn export_subtracts_wcs_origin() {
        let tp = Toolpath::new(
            ToolpathId(2),
            "wcs",
            vec![
                ToolpathPoint::xyz(dvec3(100.0, 50.0, 20.0), MotionType::Rapid),
                ToolpathPoint::xyz(dvec3(110.0, 50.0, 2.0), MotionType::Feed)
                    .with_rates(Some(200.0), None),
            ],
        );
        let text = format_toolpath_gcode_with_origin(&tp, dvec3(100.0, 50.0, 0.0)).unwrap();
        assert!(text.contains("WCS origin"));
        let pts = parse_toolpath_text(&text).unwrap();
        assert!((pts[0].position - dvec3(0.0, 0.0, 20.0)).length() < 1e-6);
        assert!((pts[1].position - dvec3(10.0, 0.0, 2.0)).length() < 1e-6);
    }

    #[test]
    fn export_with_rotated_wcs_frame() {
        use crate::cam::wcs::WcsFrame;
        let frame = WcsFrame::from_origin_z(dvec3(10.0, 0.0, 0.0), dvec3(0.0, 0.0, 1.0));
        let tp = Toolpath::new(
            ToolpathId(3),
            "frame",
            vec![ToolpathPoint::xyz(dvec3(15.0, 5.0, 2.0), MotionType::Feed)],
        );
        let text = format_toolpath_gcode_with_frame(&tp, &frame).unwrap();
        let pts = parse_toolpath_text(&text).unwrap();
        assert!((pts[0].position - dvec3(5.0, 5.0, 2.0)).length() < 1e-6);
    }
}

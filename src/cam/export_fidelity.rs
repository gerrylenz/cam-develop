//! Phase 13.22–13.24 — export fidelity: single authoritative preparation path.
//!
//! Order (Phase 13.24 — Preflight and Toolbar share [`PreparedExport`]):
//! 1. CAM tips in world coordinates
//! 2. Feed contract
//! 3. `world_to_wcs`
//! 4. quantize exported coordinates (4 decimals) — once
//! 5. G-code from those WCS points (no second transform)
//! 6. independent parse
//! 7. independent rigid back-transform
//! 8. engage / collision / simulation on quantized world tips
//!
//! Feed contract (option A): missing Feed F → [`DEFAULT_FEED_RATE`] (200) before
//! engage/collision/sim/export. Zero, negative, NaN, Inf on Feed → reject.

use crate::cam::job_identity::{CamJobFingerprint, PreparedExportFingerprint, ToolpathFingerprint};
use crate::cam::toolpath::{DEFAULT_FEED_RATE, MotionType, Toolpath, ToolpathPoint};
use crate::cam::wcs::WcsFrame;
use crate::scene::object_id::ToolpathId;
use glam::DVec3;
#[cfg(test)]
use glam::DMat3;
use std::fmt::Write as _;

/// Decimal places for exported X/Y/Z (`{:.4}` in the postprocessor).
pub const EXPORT_XYZ_DECIMALS: u32 = 4;
/// Decimal places for exported F (`{:.3}`).
pub const EXPORT_FEED_DECIMALS: u32 = 3;
/// Decimals of a rotary angle word (deg) — as the positioned `G0 A…`.
pub const EXPORT_A_DECIMALS: u32 = 3;
/// Shortest tip travel (part frame) a G93 block is timed by [mm]: a block
/// that only turns the part takes at least this long at the feed.
pub const INVERSE_TIME_MIN_LEN_MM: f64 = 0.01;

/// 4-axis simultaneous export: the rotary axis the angles of the points
/// refer to (machine data of the base offset the program is written in).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RotaryExport {
    pub name: crate::cam::machine_kinematics::RotaryAxisName,
    /// Axis direction in the base offset.
    pub axis_machine: DVec3,
    /// A point on the axis in base-offset coordinates.
    pub center_wcs: DVec3,
    /// Program angle = −θ.
    pub reversed: bool,
}

impl RotaryExport {
    /// The angle as written (sign of the axis convention applied).
    pub fn program_angle(&self, theta: f64) -> f64 {
        (if self.reversed { -theta } else { theta }) + 0.0
    }
}

/// Half-unit of the last decimal place [mm].
pub fn export_half_unit_mm(decimals: u32) -> f64 {
    0.5 * 10f64.powi(-(decimals as i32))
}

/// Maximum Euclidean tip error from independent XYZ rounding.
pub fn export_max_point_error_mm() -> f64 {
    3.0_f64.sqrt() * export_half_unit_mm(EXPORT_XYZ_DECIMALS)
}

pub fn quantize_mm(v: f64, decimals: u32) -> f64 {
    if !v.is_finite() {
        return v;
    }
    let s = 10f64.powi(decimals as i32);
    (v * s).round() / s
}

pub fn quantize_point_xyz(p: DVec3) -> DVec3 {
    DVec3::new(
        quantize_mm(p.x, EXPORT_XYZ_DECIMALS),
        quantize_mm(p.y, EXPORT_XYZ_DECIMALS),
        quantize_mm(p.z, EXPORT_XYZ_DECIMALS),
    )
}

#[cfg(test)]
/// World tip that matches `format_toolpath_gcode_with_frame` after roundtrip.
///
/// Export writes `quantize(local_from_world(p))`. A control that executes that
/// number in the same WCS reaches `world_from_local(quantize(...))`.
pub fn export_world_tip(world: DVec3, frame: &WcsFrame) -> DVec3 {
    let local = frame.local_from_world(world);
    frame.world_from_local(quantize_point_xyz(local))
}

#[cfg(test)]
/// In-place: every tip becomes the tip the export file will describe.
pub fn quantize_toolpath_in_place(tp: &mut Toolpath, frame: &WcsFrame) {
    for p in &mut tp.points {
        p.position = export_world_tip(p.position, frame);
        if let Some(f) = p.feed_rate {
            p.feed_rate = Some(quantize_mm(f, EXPORT_FEED_DECIMALS));
        }
    }
}

#[cfg(test)]
pub fn quantize_toolpath(tp: &Toolpath, frame: &WcsFrame) -> Toolpath {
    let mut out = tp.clone();
    quantize_toolpath_in_place(&mut out, frame);
    out
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum FeedContractError {
    Zero,
    Negative,
    NonFinite,
}

impl std::fmt::Display for FeedContractError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            Self::Zero => t!("export.feed_zero"),
            Self::Negative => t!("export.feed_negative"),
            Self::NonFinite => t!("export.feed_non_finite"),
        })
    }
}

impl std::error::Error for FeedContractError {}

/// Option A: inject [`DEFAULT_FEED_RATE`] where Feed lacks F; reject invalid Feed.
/// Rapid stays outside material/feed semantics (field left unchanged except non-finite reject).
pub fn apply_feed_contract_in_place(tp: &mut Toolpath) -> Result<(), FeedContractError> {
    for p in &mut tp.points {
        match p.motion {
            MotionType::Rapid => {
                if let Some(f) = p.feed_rate {
                    if !f.is_finite() {
                        return Err(FeedContractError::NonFinite);
                    }
                }
            }
            MotionType::Feed => match p.feed_rate {
                None => {
                    p.feed_rate = Some(DEFAULT_FEED_RATE);
                }
                Some(f) if !f.is_finite() => return Err(FeedContractError::NonFinite),
                Some(f) if f < 0.0 => return Err(FeedContractError::Negative),
                Some(f) if f <= 1e-9 => return Err(FeedContractError::Zero),
                Some(f) => {
                    p.feed_rate = Some(f);
                }
            },
        }
    }
    Ok(())
}

#[cfg(test)]
/// Feed contract then WCS quantize — thin wrapper that keeps the toolpath as the
/// quantized **world** tips. Prefer [`PreparedExport::prepare`] for full export.
pub fn prepare_authoritative_export_path(
    tp: &mut Toolpath,
    frame: &WcsFrame,
) -> Result<(), String> {
    let prep = PreparedExport::prepare(tp, frame)?;
    *tp = prep.world_toolpath().clone();
    Ok(())
}

fn mix_u64(h: u64, x: u64) -> u64 {
    h ^ x.wrapping_mul(0x9e3779b97f4a7c15).rotate_left(17)
}

fn hash_f64(h: u64, v: f64) -> u64 {
    mix_u64(h, v.to_bits())
}

/// Content hash of original world tips + rigid frame (invalidates prior validation).
pub fn export_source_fingerprint(tp: &Toolpath, frame: &WcsFrame) -> u64 {
    let mut h = 0xcbf2_9ce4_8422_2325_u64;
    h = mix_u64(h, tp.id.0);
    h = mix_u64(h, tp.points.len() as u64);
    for p in &tp.points {
        h = hash_f64(h, p.position.x);
        h = hash_f64(h, p.position.y);
        h = hash_f64(h, p.position.z);
        h = mix_u64(
            h,
            match p.motion {
                MotionType::Rapid => 1,
                MotionType::Feed => 2,
            },
        );
        h = mix_u64(h, p.feed_rate.map(|f| f.to_bits()).unwrap_or(0));
        // 4-axis simultaneous only: paths without angles hash as before.
        if let Some(a) = p.rotary_deg {
            h = hash_f64(mix_u64(h, 0xa4), a);
        }
    }
    h = hash_f64(h, frame.origin.x);
    h = hash_f64(h, frame.origin.y);
    h = hash_f64(h, frame.origin.z);
    let q = frame.orientation;
    h = hash_f64(h, q.x);
    h = hash_f64(h, q.y);
    h = hash_f64(h, q.z);
    h = hash_f64(h, q.w);
    h
}

/// True when two frames are the same rigid pose for export matching.
pub fn wcs_frames_equivalent(a: &WcsFrame, b: &WcsFrame) -> bool {
    (a.origin - b.origin).length() < 1e-12 && {
        let qa = a.orientation;
        let qb = b.orientation;
        // q and -q represent the same rotation
        let d1 =
            (qa.x - qb.x).abs() + (qa.y - qb.y).abs() + (qa.z - qb.z).abs() + (qa.w - qb.w).abs();
        let d2 =
            (qa.x + qb.x).abs() + (qa.y + qb.y).abs() + (qa.z + qb.z).abs() + (qa.w + qb.w).abs();
        d1.min(d2) < 1e-12
    }
}

/// Phase 13.24 — single authoritative export preparation for Preflight and Toolbar.
///
/// After [`PreparedExport::prepare`], WCS points and world tips are fixed. G-code
/// is emitted from WCS points only (no second `world_to_wcs`). Validation seals
/// the object; fields are not mutated afterward.
#[derive(Debug, Clone)]
#[cfg_attr(not(test), allow(dead_code))]
pub struct PreparedExport {
    name: String,
    path_id: ToolpathId,
    frame: WcsFrame,
    xyz_decimals: u32,
    feed_decimals: u32,
    /// Quantized coordinates in the export WCS (file / parser basis).
    wcs_points: Vec<ToolpathPoint>,
    /// Rigid back-transform of `wcs_points` — engage / collision / simulation.
    world_toolpath: Toolpath,
    /// Legacy 13.23/13.24 hash of original tips + frame (kept for compatibility).
    source_fingerprint: u64,
    /// A — path after feed contract, before WCS quantize (world tips).
    toolpath_fingerprint: ToolpathFingerprint,
    /// C — full prepared export content identity.
    prepared_export_fingerprint: PreparedExportFingerprint,
    /// Seal equals `prepared_export_fingerprint` after successful roundtrip.
    seal_fingerprint: Option<PreparedExportFingerprint>,
    /// B — optional full job binding (set by Preflight).
    cam_job_fingerprint: Option<CamJobFingerprint>,
    /// 4-axis simultaneous: the axis of the points' angles (`None`: no
    /// point has one).
    rotary: Option<RotaryExport>,
    /// Per point: inverse-time feed (G93, 1/min) of a feed block that turns
    /// the rotary axis; `None`: feed per minute (G94).
    inverse_time: Vec<Option<f64>>,
    validated: bool,
    validation_notes: Vec<String>,
}

impl PreparedExport {
    /// Central preparation: feed contract → WCS → quantize once.
    ///
    /// `world_cam` must be the original CAM world polyline (or an already prepared
    /// world tip list for **this** frame — then preparation is idempotent).
    pub fn prepare(world_cam: &Toolpath, frame: &WcsFrame) -> Result<Self, String> {
        Self::prepare_ex(world_cam, frame, None)
    }

    /// [`Self::prepare`] for a path whose points carry rotary angles (4-axis
    /// simultaneous): each such point is written as the part stands at its
    /// angle, in the base offset `frame` (rigid frame per angle, see
    /// [`crate::cam::nc_program::offset_frame_on_axis`]); feed blocks that
    /// turn the axis get an inverse-time feed. A path with angles but no
    /// `rotary` is refused.
    pub fn prepare_ex(world_cam: &Toolpath, frame: &WcsFrame, rotary: Option<RotaryExport>) -> Result<Self, String> {
        frame.validate_rigid()?;
        let simultaneous = world_cam.points.iter().any(|p| p.rotary_deg.is_some());
        if simultaneous && rotary.is_none() {
            return Err(t!("export.simultaneous_no_axis").into());
        }
        let rotary = rotary.filter(|_| simultaneous);
        if world_cam.points.is_empty() {
            return Err(t!("export.err.empty").into());
        }
        let source_fingerprint = export_source_fingerprint(world_cam, frame);
        let mut work = world_cam.clone();
        apply_feed_contract_in_place(&mut work).map_err(|e| e.to_string())?;
        let toolpath_fingerprint = ToolpathFingerprint::compute(&work)?;

        let mut wcs_points = Vec::with_capacity(work.points.len());
        let mut world_points: Vec<ToolpathPoint> = Vec::with_capacity(work.points.len());
        let mut inverse_time: Vec<Option<f64>> = Vec::with_capacity(work.points.len());
        let mut last_feed = DEFAULT_FEED_RATE;
        for p in &work.points {
            // The frame of the point's angle (quantised as written).
            let theta = p.rotary_deg.map(|a| quantize_mm(a, EXPORT_A_DECIMALS));
            let f = match (theta, rotary) {
                (Some(a), Some(r)) => crate::cam::nc_program::offset_frame_on_axis(frame, r.axis_machine, r.center_wcs, a),
                _ => *frame,
            };
            let local = f.world_to_wcs(p.position);
            let q_local = quantize_point_xyz(local);
            let mut wcs_pt = p.clone();
            wcs_pt.position = q_local;
            wcs_pt.rotary_deg = theta;
            if let Some(f) = wcs_pt.feed_rate {
                wcs_pt.feed_rate = Some(quantize_mm(f, EXPORT_FEED_DECIMALS));
            }
            let mut world_pt = wcs_pt.clone();
            world_pt.position = f.wcs_to_world(q_local);
            // Inverse time: a feed block whose angle differs from the last
            // point's, timed by the tip travel relative to the part — the
            // control moves the axes linearly, so relative to the part the
            // tip runs a helix about the axis: the straight program move and
            // the turn at the tips' mean distance from the axis.
            if p.motion == MotionType::Feed {
                last_feed = wcs_pt.feed_rate.unwrap_or(last_feed);
            }
            let prev = wcs_points.last().map(|w: &ToolpathPoint| (w.position, w.rotary_deg));
            let turn = match (prev, theta) {
                (Some((_, Some(b))), Some(a)) if (a - b).abs() > 1e-9 => Some((a - b).abs()),
                (Some((_, None)), Some(_)) => Some(0.0),
                _ => None,
            };
            inverse_time.push(match (p.motion, turn, prev, rotary) {
                (MotionType::Feed, Some(dth), Some((p0, _)), Some(r)) => {
                    let u = r.axis_machine.normalize_or_zero();
                    let dist = |q: DVec3| {
                        let d = q - r.center_wcs;
                        (d - u * d.dot(u)).length()
                    };
                    let rm = 0.5 * (dist(p0) + dist(q_local));
                    let len = (q_local - p0).length().hypot(rm * dth.to_radians()).max(INVERSE_TIME_MIN_LEN_MM);
                    Some(quantize_mm(last_feed / len, EXPORT_FEED_DECIMALS))
                }
                _ => None,
            });
            wcs_points.push(wcs_pt);
            world_points.push(world_pt);
        }
        let mut world_toolpath = Toolpath::new(work.id, &work.name, world_points);
        world_toolpath.source_path = work.source_path.clone();
        // The tool axis of each released point follows its (quantised) angle.
        world_toolpath.rotary = work.rotary;
        let prepared_export_fingerprint = PreparedExportFingerprint::compute_from_parts(
            &wcs_points,
            frame,
            EXPORT_XYZ_DECIMALS,
            EXPORT_FEED_DECIMALS,
            work.id.0,
            &work.name,
        )?;
        Ok(Self {
            name: work.name.clone(),
            path_id: work.id,
            frame: *frame,
            xyz_decimals: EXPORT_XYZ_DECIMALS,
            feed_decimals: EXPORT_FEED_DECIMALS,
            wcs_points,
            world_toolpath,
            source_fingerprint,
            toolpath_fingerprint,
            prepared_export_fingerprint,
            seal_fingerprint: None,
            cam_job_fingerprint: None,
            rotary,
            inverse_time,
            validated: false,
            validation_notes: Vec::new(),
        })
    }

    pub fn name(&self) -> &str {
        &self.name
    }
    pub fn path_id(&self) -> ToolpathId {
        self.path_id
    }
    pub fn frame(&self) -> &WcsFrame {
        &self.frame
    }
    pub fn xyz_decimals(&self) -> u32 {
        self.xyz_decimals
    }
    pub fn feed_decimals(&self) -> u32 {
        self.feed_decimals
    }
    pub fn wcs_points(&self) -> &[ToolpathPoint] {
        &self.wcs_points
    }
    pub fn world_toolpath(&self) -> &Toolpath {
        &self.world_toolpath
    }
    /// 4-axis simultaneous: the rotary axis of the points' angles.
    pub fn rotary(&self) -> Option<RotaryExport> {
        self.rotary
    }
    /// Per point: inverse-time feed of a block that turns the axis.
    pub fn inverse_time(&self) -> &[Option<f64>] {
        &self.inverse_time
    }
    #[cfg(test)]
    pub fn source_fingerprint(&self) -> u64 {
        self.source_fingerprint
    }
    pub fn toolpath_fingerprint(&self) -> ToolpathFingerprint {
        self.toolpath_fingerprint
    }
    pub fn prepared_export_fingerprint(&self) -> PreparedExportFingerprint {
        self.prepared_export_fingerprint
    }
    #[cfg(test)]
    pub fn seal_fingerprint(&self) -> Option<PreparedExportFingerprint> {
        self.seal_fingerprint
    }
    pub fn cam_job_fingerprint(&self) -> Option<CamJobFingerprint> {
        self.cam_job_fingerprint
    }
    #[cfg(test)]
    pub fn is_validated(&self) -> bool {
        self.validated
    }

    pub fn matches_frame(&self, frame: &WcsFrame) -> bool {
        wcs_frames_equivalent(&self.frame, frame)
    }

    /// Bind the full CAM job identity captured at Preflight (does not alter geometry).
    pub fn bind_cam_job(&mut self, job: CamJobFingerprint) {
        self.cam_job_fingerprint = Some(job);
    }

    /// Recompute content fingerprint; used to detect post-seal tampering.
    pub fn recompute_prepared_fingerprint(&self) -> Result<PreparedExportFingerprint, String> {
        PreparedExportFingerprint::compute_from_parts(
            &self.wcs_points,
            &self.frame,
            self.xyz_decimals,
            self.feed_decimals,
            self.path_id.0,
            &self.name,
        )
    }

    /// Emit G-code from quantized WCS points only (no second WCS transform).
    pub fn format_gcode(&self) -> String {
        format_prepared_export_gcode(self)
    }

    /// Independent parser roundtrip against WCS points; seals on success.
    /// Does not mutate prepared coordinates. Seal binds to full export content identity.
    pub fn validate_roundtrip(&mut self) -> Result<(), String> {
        let content = self.recompute_prepared_fingerprint()?;
        if content != self.prepared_export_fingerprint {
            return Err(t!("export.prepared_differs").into());
        }
        let text = self.format_gcode();
        let (parsed, inv) = parse_cam_develop_export_ex(&text).map_err(|e| e.to_string())?;
        if parsed.len() != self.wcs_points.len() {
            return Err(t!("export.parser_count", parsed = parsed.len(), export = self.wcs_points.len()));
        }
        let mut max_e = 0.0_f64;
        for (i, (a, b)) in self.wcs_points.iter().zip(parsed.iter()).enumerate() {
            if a.motion != b.motion {
                return Err(t!("export.parser_motion").into());
            }
            max_e = max_e.max((a.position - b.position).length());
            // Rotary word and inverse-time feed exactly as prepared.
            let want = match (a.rotary_deg, self.rotary) {
                (Some(t), Some(r)) => Some(r.program_angle(t)),
                _ => None,
            };
            let same_a = match (want, b.rotary_deg) {
                (None, None) => true,
                (Some(w), Some(g)) => (w - g).abs() <= 1e-9,
                _ => false,
            };
            if !same_a {
                return Err(t!("export.parser_rotary", n = i + 1));
            }
            let same_t = match (self.inverse_time[i], inv[i]) {
                (None, None) => true,
                (Some(w), Some(g)) => (w - g).abs() <= 1e-9,
                _ => false,
            };
            if !same_t {
                return Err(t!("export.parser_inverse_time", n = i + 1));
            }
        }
        if max_e > 1e-12 {
            return Err(t!("export.parser_wcs", e = format!("{max_e:.3e}")));
        }
        let bad = export_text_has_forbidden_motion(&text);
        if !bad.is_empty() {
            return Err(t!("export.forbidden_modes", modes = format!("{bad:?}")));
        }
        self.seal_fingerprint = Some(content);
        self.validation_notes.push(format!(
            "roundtrip OK points={} max_e={max_e:.3e} seal={}",
            self.wcs_points.len(),
            content.0.to_hex()
        ));
        self.validated = true;
        Ok(())
    }

    /// Seal must match current content; optional job binding must match live job.
    pub fn assert_sealed_integrity(&self) -> Result<(), String> {
        if !self.validated {
            return Err(crate::cam::job_identity::StaleReason::PreparedExportNotSealed.label_de());
        }
        let content = self.recompute_prepared_fingerprint()?;
        if self.prepared_export_fingerprint != content {
            return Err(crate::cam::job_identity::StaleReason::PreparedExportTampered.label_de());
        }
        match self.seal_fingerprint {
            Some(seal) if seal == content => Ok(()),
            Some(_) => {
                Err(crate::cam::job_identity::StaleReason::PreparedExportTampered.label_de())
            }
            None => Err(crate::cam::job_identity::StaleReason::PreparedExportNotSealed.label_de()),
        }
    }

    pub fn assert_job_binding(&self, live_job: CamJobFingerprint) -> Result<(), String> {
        self.assert_sealed_integrity()?;
        match self.cam_job_fingerprint {
            Some(j) if j == live_job => Ok(()),
            Some(_) => Err(crate::cam::job_identity::StaleReason::JobChanged.label_de()),
            None => Err(t!("export.no_job_binding").into()),
        }
    }
}

#[cfg(test)]
/// Independent rigid map `p_world = origin + R · p_local` (no `WcsFrame` methods).
pub fn rigid_local_to_world(origin: DVec3, rotation: DMat3, local: DVec3) -> DVec3 {
    origin + rotation * local
}

#[cfg(test)]
/// Independent rigid map `p_local = Rᵀ · (p_world − origin)` for orthonormal R.
pub fn rigid_world_to_local(origin: DVec3, rotation: DMat3, world: DVec3) -> DVec3 {
    rotation.transpose() * (world - origin)
}

#[cfg(test)]
/// Back-transform parsed export coordinates (file / WCS) into world via an
/// explicit matrix — does not call [`WcsFrame::world_from_local`].
pub fn back_transform_parsed_to_world(
    parsed: &[ToolpathPoint],
    origin: DVec3,
    rotation: DMat3,
) -> Vec<ToolpathPoint> {
    parsed
        .iter()
        .map(|p| {
            let mut q = p.clone();
            q.position = rigid_local_to_world(origin, rotation, p.position);
            q
        })
        .collect()
}

#[derive(Debug, Clone, PartialEq)]
#[cfg(test)]
pub struct ExportRoundtripReport {
    pub point_count: usize,
    pub rapid_count: usize,
    pub feed_count: usize,
    pub max_position_error_mm: f64,
    pub max_feed_error: f64,
    pub g2_or_g3_present: bool,
    pub unsupported_modal: Vec<String>,
    pub identical_motion_kinds: bool,
    pub identical_count: bool,
}

#[derive(Debug)]
pub enum ExportParseError {
    Empty,
    Parse { line: usize, msg: String },
    Contract(String),
}

impl std::fmt::Display for ExportParseError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Empty => f.write_str(t!("export.parse.empty")),
            Self::Parse { line, msg } => f.write_str(&t!("export.parse.line", line = line, msg = msg)),
            Self::Contract(m) => f.write_str(&t!("export.parse.contract", m = m)),
        }
    }
}

impl std::error::Error for ExportParseError {}

/// Independent reconstruction of a cam-develop export file.
///
/// Accepts the dialect the postprocessor emits: G21, G90, G17, G0, G1, F, S, T/M.
/// Rejects G2/G3, G20, G91, G64/G61, G43 and other path-changing modes so a
/// reconstructed Clear cannot hide an unexported circle or a smoothed path.
pub fn parse_cam_develop_export(text: &str) -> Result<Vec<ToolpathPoint>, ExportParseError> {
    parse_cam_develop_export_ex(text).map(|(p, _)| p)
}

/// [`parse_cam_develop_export`] with the rotary words (`A`/`B`, the angle as
/// written, in `rotary_deg`) and, per point, the inverse-time feed of a G93
/// block (`None`: feed per minute). In G93 every feed block must carry F.
pub fn parse_cam_develop_export_ex(text: &str) -> Result<(Vec<ToolpathPoint>, Vec<Option<f64>>), ExportParseError> {
    let mut points = Vec::new();
    let mut inv_time: Vec<Option<f64>> = Vec::new();
    let mut inverse_mode = false;
    let mut rot: Option<f64> = None;
    let mut rot_letter: Option<char> = None;
    let mut x = 0.0_f64;
    let mut y = 0.0_f64;
    let mut z = 0.0_f64;
    let mut have = false;
    let mut motion = MotionType::Feed;
    let mut feed: Option<f64> = None;
    let mut spindle_rpm: Option<f64> = None;
    let mut tool: Option<u32> = None;
    let mut units_mm = false;
    let mut absolute = false;
    let mut unsupported = Vec::new();

    for (idx, raw) in text.lines().enumerate() {
        let line_no = idx + 1;
        let line = strip_paren_and_eol(raw).trim().to_string();
        if line.is_empty() {
            continue;
        }
        let upper = line.to_ascii_uppercase();
        let mut xyz = false;
        let mut block_f: Option<f64> = None;
        let mut nx = x;
        let mut ny = y;
        let mut nz = z;

        for token in upper.split_whitespace() {
            if token.starts_with('G') {
                let Some(g) = parse_int_word(token, 'G') else {
                    return Err(ExportParseError::Parse {
                        line: line_no,
                        msg: t!("export.parse.bad_g", token = token),
                    });
                };
                match g {
                    0 => motion = MotionType::Rapid,
                    1 => motion = MotionType::Feed,
                    17 => {}
                    20 => {
                        return Err(ExportParseError::Contract(
                            t!("export.parse.g20").into(),
                        ));
                    }
                    21 => units_mm = true,
                    90 => absolute = true,
                    91 => {
                        return Err(ExportParseError::Contract(
                            t!("export.parse.g91").into(),
                        ));
                    }
                    93 => inverse_mode = true,
                    94 => inverse_mode = false,
                    2 | 3 => {
                        return Err(ExportParseError::Contract(
                            t!("export.parse.arcs").into(),
                        ));
                    }
                    40 | 49 => {}
                    41 | 42 | 43 | 44 => {
                        return Err(ExportParseError::Contract(t!("export.parse.cutter_comp", g = g)));
                    }
                    54 | 55 | 56 | 57 | 58 | 59 => {
                        // Coordinates are already in the chosen frame; a slot word
                        // is not emitted by the postprocessor.
                        unsupported.push(format!("G{g}"));
                    }
                    61 | 64 => {
                        return Err(ExportParseError::Contract(t!("export.parse.path_mode", g = g)));
                    }
                    _ => {
                        // Other G words do not move; record and continue.
                        unsupported.push(format!("G{g}"));
                    }
                }
            } else if let Some(v) = parse_float_word(token, 'X') {
                nx = if absolute || !have { v } else { x + v };
                xyz = true;
                have = true;
            } else if let Some(v) = parse_float_word(token, 'Y') {
                ny = if absolute || !have { v } else { y + v };
                xyz = true;
                have = true;
            } else if let Some(v) = parse_float_word(token, 'Z') {
                nz = if absolute || !have { v } else { z + v };
                xyz = true;
                have = true;
            } else if let Some(v) = parse_float_word(token, 'F') {
                block_f = Some(v);
                if !inverse_mode {
                    feed = Some(v);
                }
            } else if let Some(letter) = ['A', 'B', 'C'].into_iter().find(|c| token.starts_with(*c)) {
                // One rotary axis per program, absolute angle.
                let Some(v) = parse_float_word(token, letter) else {
                    return Err(ExportParseError::Parse { line: line_no, msg: token.to_string() });
                };
                if rot_letter.is_some_and(|l| l != letter) {
                    return Err(ExportParseError::Contract(t!("export.parse.two_rotary").into()));
                }
                rot_letter = Some(letter);
                rot = Some(v);
                xyz = true;
            } else if let Some(v) = parse_float_word(token, 'S') {
                spindle_rpm = Some(v);
            } else if let Some(v) = parse_float_word(token, 'T') {
                if v >= 0.0 && v < u32::MAX as f64 {
                    tool = Some(v as u32);
                }
            } else if token.starts_with('M') {
                let _ = parse_int_word(token, 'M');
            } else if token.starts_with('I')
                || token.starts_with('J')
                || token.starts_with('K')
                || token.starts_with('R')
            {
                return Err(ExportParseError::Contract(t!("export.parse.arc_word", token = token)));
            }
        }

        if xyz && have {
            if !units_mm {
                return Err(ExportParseError::Contract(
                    t!("export.parse.move_before_g21").into(),
                ));
            }
            if !absolute {
                return Err(ExportParseError::Contract(
                    t!("export.parse.move_before_g90").into(),
                ));
            }
            x = nx;
            y = ny;
            z = nz;
            let mut pt = ToolpathPoint::xyz(DVec3::new(x, y, z), motion).with_tool(tool);
            pt.feed_rate = feed;
            pt.spindle_rpm = spindle_rpm;
            pt.rotary_deg = rot;
            let inv = if inverse_mode && motion == MotionType::Feed {
                // LinuxCNC: a G1 in G93 without F is an error.
                let Some(f) = block_f else {
                    return Err(ExportParseError::Contract(t!("export.parse.g93_no_f", line = line_no)));
                };
                Some(f)
            } else {
                None
            };
            points.push(pt);
            inv_time.push(inv);
        }
    }

    if points.is_empty() {
        return Err(ExportParseError::Empty);
    }
    let _ = unsupported;
    Ok((points, inv_time))
}

#[cfg(test)]
/// Compare a quantized reference toolpath to an independently parsed export.
pub fn compare_export_roundtrip(
    reference: &Toolpath,
    parsed: &[ToolpathPoint],
) -> Result<ExportRoundtripReport, ExportParseError> {
    if reference.points.len() != parsed.len() {
        return Err(ExportParseError::Contract(format!(
            "Punktzahl {} ≠ rekonstruiert {}",
            reference.points.len(),
            parsed.len()
        )));
    }
    let mut max_e = 0.0_f64;
    let mut max_f = 0.0_f64;
    let mut identical_kinds = true;
    let mut rapid = 0usize;
    let mut feed = 0usize;
    for (a, b) in reference.points.iter().zip(parsed.iter()) {
        if a.motion != b.motion {
            identical_kinds = false;
        }
        match b.motion {
            MotionType::Rapid => rapid += 1,
            MotionType::Feed => feed += 1,
        }
        max_e = max_e.max((a.position - b.position).length());
        match (a.feed_rate, b.feed_rate) {
            (Some(fa), Some(fb)) => max_f = max_f.max((fa - fb).abs()),
            (None, None) => {}
            (Some(_), None) | (None, Some(_)) => {
                // Export may inject DEFAULT_FEED_RATE on feed without F.
                if a.motion == MotionType::Feed || b.motion == MotionType::Feed {
                    max_f = max_f.max(f64::INFINITY);
                }
            }
        }
    }
    let lim = export_max_point_error_mm() + 1e-12;
    if max_e > lim {
        return Err(ExportParseError::Contract(format!(
            "maximale Punktdifferenz {max_e:.9} mm übersteigt Quantisierungsgrenze {lim:.9} mm"
        )));
    }
    Ok(ExportRoundtripReport {
        point_count: parsed.len(),
        rapid_count: rapid,
        feed_count: feed,
        max_position_error_mm: max_e,
        max_feed_error: if max_f.is_finite() { max_f } else { f64::NAN },
        g2_or_g3_present: false,
        unsupported_modal: Vec::new(),
        identical_motion_kinds: identical_kinds,
        identical_count: true,
    })
}

/// Scan raw text for path-changing words that our export must never emit.
/// Comments are stripped first so documentation mentioning G2/G3 does not trip.
pub fn export_text_has_forbidden_motion(text: &str) -> Vec<&'static str> {
    let mut bad = Vec::new();
    for line in text.lines() {
        let t = strip_paren_and_eol(line).to_ascii_uppercase();
        for token in t.split_whitespace() {
            let g = if token.starts_with('G') {
                parse_int_word(token, 'G')
            } else {
                None
            };
            let tag = match g {
                Some(2) | Some(3) => Some("G2/G3"),
                Some(20) => Some("G20"),
                Some(91) => Some("G91"),
                Some(64) => Some("G64"),
                Some(61) => Some("G61"),
                Some(43) => Some("G43"),
                _ => None,
            };
            if let Some(tag) = tag {
                if !bad.contains(&tag) {
                    bad.push(tag);
                }
            }
        }
    }
    bad
}

fn strip_paren_and_eol(line: &str) -> String {
    let mut s = line.to_string();
    while let (Some(a), Some(b)) = (s.find('('), s.find(')')) {
        if b > a {
            s.replace_range(a..=b, " ");
        } else {
            break;
        }
    }
    if let Some(i) = s.find(';') {
        s.truncate(i);
    }
    if let Some(i) = s.find('#') {
        s.truncate(i);
    }
    s
}

fn parse_int_word(token: &str, letter: char) -> Option<u32> {
    let rest = token.trim_start_matches(letter);
    let n: f64 = rest.parse().ok()?;
    Some(n as u32)
}

fn parse_float_word(token: &str, letter: char) -> Option<f64> {
    if !token.starts_with(letter) {
        return None;
    }
    token[1..].parse().ok()
}

/// Header line after which a work-offset word may be inserted.
pub const PLANE_LINE: &str = "G17 (XY)\n";

/// Text safe inside a `( … )` comment: ASCII, one line, no nested parentheses
/// (LinuxCNC: „Nested comment found“).
pub fn comment_text(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    for c in s.chars() {
        match c {
            'ä' => out.push_str("ae"),
            'ö' => out.push_str("oe"),
            'ü' => out.push_str("ue"),
            'Ä' => out.push_str("Ae"),
            'Ö' => out.push_str("Oe"),
            'Ü' => out.push_str("Ue"),
            'ß' => out.push_str("ss"),
            'Ø' => out.push('D'),
            '×' => out.push('x'),
            '(' => out.push('['),
            ')' => out.push(']'),
            ';' | '%' | '#' => out.push(' '),
            c if c.is_ascii_graphic() || c == ' ' => out.push(c),
            _ => out.push('-'),
        }
    }
    out
}

/// G-code from a [`PreparedExport`]: writes quantized WCS points verbatim.
///
/// Does **not** call `world_to_wcs` or re-quantize XYZ (idempotent formatting only
/// for feed display decimals already applied at prepare).
pub fn format_prepared_export_gcode(prep: &PreparedExport) -> String {
    use crate::cam::toolpath::{CoolantState, ProgramStop, SpindleState};
    let mut out = String::new();
    let _ = writeln!(out, "( cam-develop export: {} )", comment_text(prep.name()));
    out.push_str(&export_contract_comment());
    let frame = prep.frame();
    let ax = frame.tool_axis();
    if frame.origin.length_squared() > 1e-18 || (ax - DVec3::Z).length_squared() > 1e-6 {
        let _ = writeln!(
            out,
            "( WCS origin X{:.4} Y{:.4} Z{:.4}  toolZ {:.3},{:.3},{:.4} )",
            frame.origin.x, frame.origin.y, frame.origin.z, ax.x, ax.y, ax.z
        );
        out.push_str("( coordinates are already in this frame )\n");
    }
    out.push_str("G21 (mm)\n");
    out.push_str("G90 (absolute)\n");
    out.push_str(PLANE_LINE);
    // Feed per minute, no cutter compensation, no canned cycle left over from
    // an earlier program. Tool length (G43/G49) is not touched here.
    out.push_str("G94 G40 G80\n");

    let mut last_f: Option<f64> = None;
    let mut last_s: Option<f64> = None;
    let mut last_t: Option<u32> = None;
    let mut last_spindle: Option<SpindleState> = None;
    let mut last_coolant: Option<CoolantState> = None;
    let prec = prep.xyz_decimals() as usize;
    let fprec = prep.feed_decimals() as usize;
    let rotary = prep.rotary();
    if let Some(r) = rotary {
        let _ = writeln!(
            out,
            "( 4-axis simultaneous: {} turns while cutting; G93 inverse time on blocks that turn it )",
            r.name.label()
        );
    }
    // Feed mode of the blocks: inverse time only on blocks that turn.
    let mut inverse_mode = false;

    for (i, pt) in prep.wcs_points().iter().enumerate() {
        if let Some(t) = pt.tool_number {
            if last_t != Some(t) {
                let _ = writeln!(out, "T{t} M6");
                last_t = Some(t);
            }
        }
        if last_spindle != Some(pt.spindle) {
            if pt.spindle.is_on() {
                if let Some(s) = pt.spindle_rpm {
                    if last_s != Some(s) {
                        let _ = writeln!(out, "S{s:.0}");
                        last_s = Some(s);
                    }
                }
            }
            let _ = writeln!(out, "{}", pt.spindle.label());
            last_spindle = Some(pt.spindle);
        }
        if last_coolant != Some(pt.coolant) {
            match pt.coolant {
                CoolantState::Off => out.push_str("M9\n"),
                CoolantState::Mist => out.push_str("M7\n"),
                CoolantState::Flood => out.push_str("M8\n"),
                CoolantState::Both => out.push_str("M7\nM8\n"),
            }
            last_coolant = Some(pt.coolant);
        }
        match pt.program_stop {
            ProgramStop::None => {}
            ProgramStop::Mandatory => out.push_str("M0\n"),
            ProgramStop::Optional => out.push_str("M1\n"),
        }
        let g = match pt.motion {
            MotionType::Rapid => "G0",
            MotionType::Feed => "G1",
        };
        let inv = prep.inverse_time().get(i).copied().flatten();
        if pt.motion == MotionType::Feed {
            if inv.is_some() && !inverse_mode {
                out.push_str("G93\n");
                inverse_mode = true;
            } else if inv.is_none() && inverse_mode {
                out.push_str("G94\n");
                inverse_mode = false;
                // Feed per minute again: its F is written anew.
                last_f = None;
            }
        }
        // Verbatim quantized WCS coordinates — single quantization at prepare.
        let p = pt.position;
        out.push_str(g);
        let _ = write!(
            out,
            " X{x:.prec$} Y{y:.prec$} Z{z:.prec$}",
            x = p.x,
            y = p.y,
            z = p.z,
        );
        if let (Some(t), Some(r)) = (pt.rotary_deg, rotary) {
            let _ = write!(out, " {}{:.3}", r.name.label(), r.program_angle(t));
        }
        if let Some(s) = pt.spindle_rpm {
            if last_s != Some(s) {
                let _ = write!(out, " S{s:.0}");
                last_s = Some(s);
            }
        }
        if let Some(f) = inv {
            // G93: every block carries its own F (1/min).
            let _ = write!(out, " F{f:.fprec$}");
            out.push('\n');
            continue;
        }
        if let Some(f) = pt.feed_rate {
            if last_f != Some(f) {
                let _ = write!(out, " F{f:.fprec$}");
                last_f = Some(f);
            }
        } else if pt.motion == MotionType::Feed && last_f.is_none() {
            let _ = write!(out, " F{DEFAULT_FEED_RATE:.0}");
            last_f = Some(DEFAULT_FEED_RATE);
        }
        out.push('\n');
    }
    if inverse_mode {
        out.push_str("G94\n");
    }
    out.push_str("M2\n");
    out
}

/// Human-readable export contract for headers and reports.
pub fn export_contract_comment() -> String {
    let mut s = String::new();
    let _ = writeln!(
        s,
        "( G21 mm, G90 absolute, G17 XY )"
    );
    let _ = writeln!(
        s,
        // No nested parentheses: G-code comments do not nest (toolpath_import and
        // common controls end the comment at the first ')'). ASCII only: a
        // control reading the file as Latin-1 shows '→' as garbage.
        "( order: world->WCS->quantize to {EXPORT_XYZ_DECIMALS} decimals->G-code; max tip error {:.6} mm )",
        export_max_point_error_mm()
    );
    let _ = writeln!(
        s,
        "( feed contract: missing F on G1 -> F{DEFAULT_FEED_RATE:.0}; 0/neg/NaN/Inf rejected )"
    );
    let _ = writeln!(
        s,
        "( no G2/G3, no G64/G61, no G43; exact polyline - control look-ahead not modelled )"
    );
    s
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 4-axis simultaneous (accepted 2026-12-09): a groove round a shaft on
    /// an A axis along X — the angle per point brings each tip to the top of
    /// the axis; blocks that turn get G93 with their own F, the rest stay
    /// G94; the roundtrip reads A and the inverse time back.
    #[test]
    fn simultaneous_points_are_written_turned_with_inverse_time() {
        use crate::cam::machine_kinematics::RotaryAxisName;
        let r = 25.0;
        let mut pts = vec![ToolpathPoint::xyz(DVec3::new(0.0, 0.0, r + 5.0), MotionType::Rapid).with_rotary(Some(0.0))];
        for k in 0..=36 {
            let phi = (k as f64 * 5.0).to_radians();
            let p = DVec3::new(0.1 * k as f64, -r * phi.sin(), r * phi.cos());
            pts.push(
                ToolpathPoint::xyz(p, MotionType::Feed)
                    .with_rates(Some(600.0), Some(10000.0))
                    .with_rotary(Some(-phi.to_degrees())),
            );
        }
        // A last straight block without turning: back to G94.
        let last = pts.last().unwrap().clone();
        let mut straight = last.clone();
        straight.position.x += 5.0;
        pts.push(straight);
        let tp = Toolpath::new(ToolpathId(7), "wrap", pts);
        let frame = WcsFrame::default();
        assert!(PreparedExport::prepare(&tp, &frame).is_err(), "angles without an axis are refused");
        let rot = RotaryExport { name: RotaryAxisName::A, axis_machine: DVec3::X, center_wcs: DVec3::ZERO, reversed: false };
        let mut prep = PreparedExport::prepare_ex(&tp, &frame, Some(rot)).unwrap();
        for p in &prep.wcs_points()[1..] {
            assert!(p.position.y.abs() < 1e-3 && (p.position.z - r).abs() < 1e-3, "tip on top of the axis: {:?}", p.position);
        }
        prep.validate_roundtrip().unwrap();
        let text = prep.format_gcode();
        assert!(text.contains("G93\n") && text.contains("G94\n"), "{text}");
        assert!(text.contains(" A-180.000 F"), "{text}");
        let inv: Vec<_> = prep.inverse_time().iter().flatten().collect();
        assert_eq!(inv.len(), 36, "every turning feed block: {inv:?}");
        // 5° on r 25 plus 0.1 mm along (helix): F = 600 / length.
        let len = (25.0 * 5f64.to_radians()).hypot(0.1);
        assert!((inv[1] - 600.0 / len).abs() < 0.01, "{} vs {}", inv[1], 600.0 / len);
        // Reversed axis: the written angle changes sign, the points not.
        let rev = RotaryExport { reversed: true, ..rot };
        let mut prep2 = PreparedExport::prepare_ex(&tp, &frame, Some(rev)).unwrap();
        prep2.validate_roundtrip().unwrap();
        assert!(prep2.format_gcode().contains(" A180.000 F"));
        // A G93 feed block without F is refused when re-read.
        let bad = "G21\nG90\nG93\nG1 X0 Y0 Z1 A10\n";
        assert!(parse_cam_develop_export_ex(bad).is_err());
    }

    /// Paths without angles: text and fingerprints exactly as before the
    /// 4-axis field (no A word, no G93).
    #[test]
    fn paths_without_angles_export_as_before() {
        let pts = vec![
            ToolpathPoint::xyz(DVec3::new(0.0, 0.0, 5.0), MotionType::Rapid),
            ToolpathPoint::xyz(DVec3::new(10.0, 0.0, -1.0), MotionType::Feed).with_rates(Some(500.0), Some(8000.0)),
        ];
        let tp = Toolpath::new(ToolpathId(3), "plain", pts);
        let frame = WcsFrame::default();
        let mut a = PreparedExport::prepare(&tp, &frame).unwrap();
        let b = PreparedExport::prepare_ex(&tp, &frame, None).unwrap();
        assert_eq!(a.format_gcode(), b.format_gcode());
        assert_eq!(a.prepared_export_fingerprint(), b.prepared_export_fingerprint());
        a.validate_roundtrip().unwrap();
        let text = a.format_gcode();
        assert!(!text.contains("G93") && !text.contains(" A"), "{text}");
        assert!(a.inverse_time().iter().all(|x| x.is_none()));
    }

    #[test]
    fn contract_comment_lines_have_no_nested_parentheses() {
        // Nothing the written program does not keep: arcs and drilling cycles
        // are written by the post.
        assert!(!export_contract_comment().contains("G0/G1 only"));
        // ASCII only: controls that read Latin-1 show anything else as garbage.
        assert!(export_contract_comment().is_ascii(), "{}", export_contract_comment());
        for line in export_contract_comment().lines() {
            let mut depth = 0i32;
            for c in line.chars() {
                match c {
                    '(' => {
                        depth += 1;
                        assert!(depth <= 1, "nested '(' in G-code comment: {line}");
                    }
                    ')' => {
                        depth -= 1;
                        assert!(depth >= 0, "unbalanced ')' in G-code comment: {line}");
                    }
                    _ => {}
                }
            }
            assert_eq!(depth, 0, "unclosed comment: {line}");
        }
    }

    #[test]
    fn half_unit_and_xyz_bound() {
        assert!((export_half_unit_mm(4) - 5e-5).abs() < 1e-18);
        let e = export_max_point_error_mm();
        assert!((e - 3.0_f64.sqrt() * 5e-5).abs() < 1e-18);
    }

    #[test]
    fn quantize_matches_format4() {
        let v = 1.23456;
        assert_eq!(
            format!("{:.4}", v).parse::<f64>().unwrap(),
            quantize_mm(v, 4)
        );
    }
}

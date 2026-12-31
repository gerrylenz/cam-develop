//! CAM project file — save / load session without the STEP document (Phase 21).
//!
//! Format: JSON `.camproj`. Rebuilds stock, toolpaths, tools and optional
//! machine placeholders into the current scene after load.

use crate::cam::engine::CamEngineSnapshot;
use crate::cam::stock::StockBox;
use crate::cam::tool::CuttingToolSpec;
use crate::cam::toolpath::Toolpath;
use crate::scene::object_id::{ToolId, ToolpathId};
use crate::scene::transform::Transform3;
use serde::{Deserialize, Serialize};
use std::fs;
use std::path::{Path, PathBuf};

/// Current write version. Version 1 files still load (plan fields default empty);
/// version 2 files have no workpiece placement (the STEP is not re-imported);
/// files before version 4 know no body roles: every body is the finished part,
/// as it was checked then. An older program refuses version 4, as it must: it
/// would take a fixture for the part. Where every body is the finished part it
/// checks the same as this one, and the file is written as version 3
/// ([`CamProjectFile::version_for_roles`]).
pub const CAM_PROJECT_VERSION: u32 = 4;
/// First version with [`CamProjectFile::body_roles`].
pub const CAM_PROJECT_VERSION_ROLES: u32 = 4;
pub const CAM_PROJECT_VERSION_MIN: u32 = 1;

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CamProjectFile {
    pub version: u32,
    /// Optional hint — STEP is not embedded; reopen separately if needed.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub step_path: Option<PathBuf>,
    pub toolpaths: Vec<Toolpath>,
    pub tools: Vec<CuttingToolSpec>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stock: Option<StockBox>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub active_toolpath: Option<ToolpathId>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub active_tool: Option<ToolId>,
    pub playback: PlaybackSnapshot,
    pub view: ViewSnapshot,
    pub machine: MachineSnapshot,
    /// Workpiece material of the stock (`None`: earlier files — aluminium).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub material: Option<crate::cam::tool_library::Material>,
    /// The user's own material the stock is of ([`Self::material`]: the one of
    /// the catalogue it is like).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub own_material: Option<crate::cam::work_material::OwnMaterial>,
    /// Prompt 8 CAM plan (features, setups, operations, WCS table).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cam_plan: Option<CamEngineSnapshot>,
    /// Version 3: which STEP file in which pose and where on the table — the
    /// plan is stored in table coordinates, so loading re-imports the part there.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub workpiece: Option<WorkpiecePlacement>,
    /// Version 4: what each body of the STEP file is for the machining.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub body_roles: Vec<BodyRoleRecord>,
    /// The clampings of the part (2026-12-23), each with its own pose, stock,
    /// plan and NC program; empty: one clamping, the project itself.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub clampings: Vec<Clamping>,
    /// Which of [`Self::clampings`] the project itself is.
    #[serde(default, skip_serializing_if = "is_zero_usize")]
    pub active_clamping: usize,
}

impl CamProjectFile {
    /// The lowest version that says what the roles in it mean.
    pub fn version_for_roles(&self) -> u32 {
        let all_part = self.body_roles.iter().all(|r| r.role == crate::scene::object::BodyRole::FinishedPart);
        if all_part { CAM_PROJECT_VERSION_ROLES - 1 } else { CAM_PROJECT_VERSION }
    }
}

/// The role of one body, with what tells the body apart: another body in its
/// place (the STEP file changed) does not inherit the role.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BodyRoleRecord {
    /// Place in the file.
    pub body: usize,
    pub name: String,
    pub role: crate::scene::object::BodyRole,
    pub faces: usize,
    pub edges: usize,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub volume: Option<f64>,
    /// Its box in the pose it was imported in.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bounds: Option<crate::geometry::bounding_box::Aabb>,
}

fn is_zero_usize(n: &usize) -> bool {
    *n == 0
}

/// One clamping of the part: turned over after the one before, its stock
/// what that one left.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Clamping {
    pub name: String,
    /// Its state while another clamping is worked on (`None`: the one
    /// worked on, the project itself).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub project: Option<Box<CamProjectFile>>,
    /// What only the running session knows of it (not saved): the pocket
    /// releases of its paths, so a clamping switched back to exports
    /// without computing its pockets again, and what its paths were made
    /// from.
    #[serde(skip)]
    pub kept: Option<KeptClamping>,
}

/// Session-only state of a stored clamping (see [`Clamping::kept`]).
#[derive(Debug, Clone, Default)]
pub struct KeptClamping {
    pub pocket_diagnoses: std::collections::HashMap<crate::scene::object_id::OperationId, crate::cam::pocket_strategy::PocketGuiDiagnosis>,
    pub pocket_export_ok: std::collections::HashMap<crate::scene::object_id::ToolpathId, bool>,
    /// What its paths were made from (see `CamSession::path_inputs`): its
    /// own, not those of the clamping worked on before (the operation ids
    /// of two clampings are the same numbers).
    pub path_inputs: std::collections::HashMap<crate::scene::object_id::OperationId, u64>,
}

/// The workpiece of a project: the STEP file (not embedded), the pose it was
/// imported in (file → model, „Seite auf Tisch“ / „Z ±90°“) and its XY move on
/// the table since that import (table middle + drags).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct WorkpiecePlacement {
    pub step_path: PathBuf,
    /// `step_path` relative to the project file's folder (moved folders).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub step_path_relative: Option<PathBuf>,
    /// Column-major 4×4 pose matrix (glam `DMat4::to_cols_array`).
    pub pose: [f64; 16],
    pub offset_xy: [f64; 2],
    /// Its move in Z: the stock laid onto the fixed table.
    #[serde(default, skip_serializing_if = "is_zero")]
    pub offset_z: f64,
    /// blake3 of the STEP file at save time (hex) and its size in bytes.
    pub step_blake3: String,
    pub step_size: u64,
}

/// blake3 (hex) and size of a file — tells a changed STEP file apart.
pub fn file_fingerprint(path: &Path) -> std::io::Result<(String, u64)> {
    let bytes = fs::read(path)?;
    Ok((blake3::hash(&bytes).to_hex().to_string(), bytes.len() as u64))
}

/// `target` relative to the folder `base` (`None`: different roots).
pub fn relative_path(target: &Path, base: &Path) -> Option<PathBuf> {
    use std::path::Component;
    let t: Vec<Component> = target.components().collect();
    let b: Vec<Component> = base.components().collect();
    if t.first() != b.first() {
        return None;
    }
    let common = t.iter().zip(&b).take_while(|(x, y)| x == y).count();
    let mut out = PathBuf::new();
    for _ in common..b.len() {
        out.push("..");
    }
    for c in &t[common..] {
        out.push(c.as_os_str());
    }
    Some(out)
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PlaybackSnapshot {
    pub progress: f64,
    pub speed: f64,
    pub loop_playback: bool,
    /// Programmed F/rapid timing (Phase 34).
    #[serde(default)]
    pub use_feed_time: bool,
    /// Multiplier on programmed time (Phase 34).
    #[serde(default = "default_time_scale")]
    pub time_scale: f64,
    #[serde(default = "default_true")]
    pub pause_on_m0: bool,
    #[serde(default)]
    pub pause_on_m1: bool,
}

fn default_time_scale() -> f64 {
    10.0
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ViewSnapshot {
    pub show_stock: bool,
    pub show_tool_mesh: bool,
    pub show_tool_holder: bool,
    pub show_tool_preview: bool,
    pub show_machining_progress: bool,
    pub show_remaining_mesh: bool,
    pub show_heightfield_wire: bool,
    pub show_occupancy: bool,
    #[serde(default)]
    pub show_octree: bool,
    #[serde(default = "default_true")]
    pub show_path_scan_markers: bool,
    #[serde(default = "default_true")]
    pub show_program_stops: bool,
    /// Color feed path by F (Phase 44); default off.
    #[serde(default)]
    pub show_feed_colors: bool,
    /// Draw T-change markers (Phase 45).
    #[serde(default = "default_true")]
    pub show_tool_changes: bool,
    pub show_collision_zone: bool,
    pub show_machine_table: bool,
    pub show_fixtures: bool,
    #[serde(default = "default_true")]
    pub show_clearance_plane: bool,
    pub heightfield_resolution: usize,
    pub occupancy_resolution: usize,
    #[serde(default = "default_octree_max_depth")]
    pub octree_max_depth: u8,
    #[serde(default = "default_true")]
    pub clearance_enabled: bool,
    #[serde(default = "default_clearance_z")]
    pub clearance_z: f64,
    #[serde(default = "default_clearance_offset")]
    pub clearance_offset: f64,
    #[serde(default = "default_true")]
    pub show_work_envelope: bool,
    #[serde(default = "default_true")]
    pub work_envelope_enabled: bool,
    /// Read for old files only: the work envelope is machine data since
    /// 2026-12-06 (Setup → Arbeitsraum), no longer derived from the stock.
    #[serde(default = "default_work_envelope_margin")]
    pub work_envelope_margin: f64,
    /// Written for information (the box in effect); ignored when loading.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub work_envelope: Option<crate::geometry::bounding_box::Aabb>,
    #[serde(default = "default_true")]
    pub show_wcs: bool,
    #[serde(default = "default_wcs_origin")]
    pub wcs_origin: [f64; 3],
    /// Offset applied by „Bahn an WCS legen“ (Phase 37).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub wcs_place_offset: Option<[f64; 3]>,
    /// Auto-place imported NC onto WCS (Phase 41).
    #[serde(default)]
    pub auto_place_on_wcs: bool,
    /// The part is clamped in the chuck of the rotary axis (2026-12-06).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rotary_mount: Option<crate::cam::machine_kinematics::RotaryMount>,
}

fn default_octree_max_depth() -> u8 {
    5
}

fn default_true() -> bool {
    true
}

fn default_clearance_z() -> f64 {
    20.0
}

fn default_clearance_offset() -> f64 {
    5.0
}

fn default_work_envelope_margin() -> f64 {
    20.0
}

fn default_wcs_origin() -> [f64; 3] {
    [0.0, 0.0, 0.0]
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MachineSnapshot {
    pub include_table: bool,
    pub include_fixtures: bool,
    /// Local transforms of fixture objects (same order as created ±X).
    #[serde(default)]
    pub fixture_transforms: Vec<Transform3>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub table_transform: Option<Transform3>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub plate: Option<crate::cam::sacrificial_plate::SacrificialPlate>,
    /// Confirmed clamping per setup id (0 = without setup).
    #[serde(default, skip_serializing_if = "std::collections::BTreeMap::is_empty")]
    pub clamping: std::collections::BTreeMap<u64, crate::cam::confirmation::ClampingConfirmation>,
    /// Middle of the table's top when saved; older projects: the origin.
    #[serde(default)]
    pub table_top: glam::DVec3,
}

#[derive(Debug)]
pub enum CamProjectError {
    Io(std::io::Error),
    Json(serde_json::Error),
    Version(u32),
    Other(String),
}

impl std::fmt::Display for CamProjectError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Io(e) => f.write_str(&t!("cam_project.io", e = e)),
            Self::Json(e) => write!(f, "JSON: {e}"),
            Self::Version(v) => f.write_str(&t!("cam_project.version", v = v, expected = CAM_PROJECT_VERSION)),
            Self::Other(s) => f.write_str(s),
        }
    }
}

impl std::error::Error for CamProjectError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Io(e) => Some(e),
            Self::Json(e) => Some(e),
            _ => None,
        }
    }
}

impl From<std::io::Error> for CamProjectError {
    fn from(e: std::io::Error) -> Self {
        Self::Io(e)
    }
}

impl From<serde_json::Error> for CamProjectError {
    fn from(e: serde_json::Error) -> Self {
        Self::Json(e)
    }
}

pub fn save_cam_project(path: &Path, project: &CamProjectFile) -> Result<(), CamProjectError> {
    let text = serde_json::to_string_pretty(project)?;
    fs::write(path, text)?;
    Ok(())
}

pub fn load_cam_project(path: &Path) -> Result<CamProjectFile, CamProjectError> {
    let text = fs::read_to_string(path)?;
    let project: CamProjectFile = serde_json::from_str(&text)?;
    if project.version < CAM_PROJECT_VERSION_MIN || project.version > CAM_PROJECT_VERSION {
        return Err(CamProjectError::Version(project.version));
    }
    Ok(project)
}

fn is_zero(v: &f64) -> bool {
    *v == 0.0
}

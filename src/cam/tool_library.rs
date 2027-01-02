//! Persistent CAM tool library (the author's own library, carried over from solidcraft-cam).
//!
//! Stored as `cam_tools.json` under the app data folder. On first load,
//! migrates the user's earlier `cam_tools.json` from the SolidCraft data folder when present.

use crate::cam::tool::{CuttingToolSpec, ToolKind};
use crate::scene::object_id::ToolId;
use serde::{Deserialize, Serialize};
use serde_json::Value;
use std::fs;
use std::path::{Path, PathBuf};

/// One tool per T number 1–199.
pub const MAX_TOOLS: usize = MAX_TOOL_NUMBER as usize;
pub const MAX_TOOL_NUMBER: u32 = 199;
/// Standard tools stand from this number on once there is a tool of one's
/// own: both trees then count from T1 without meeting ([`shown_number`]).
pub const STANDARD_FROM: u32 = 1000;
/// Said once at the start: the tool table could not be read.
static LOAD_NOTE: std::sync::Mutex<Option<String>> = std::sync::Mutex::new(None);
/// The unreadable tool table could not be kept aside: never overwritten.
static KEEP_FILE: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);

/// What went wrong loading the tool table at the start, once.
pub fn take_load_note() -> Option<String> {
    LOAD_NOTE.lock().ok().and_then(|mut n| n.take())
}

pub const TOOLS_FILE: &str = "cam_tools.json";

/// Name of the app data folder, and the one up to version 0.7.96.
const DATA_FOLDER: &str = "cambene";
const OLD_DATA_FOLDER: &str = "cam-develop";

fn env_path(k: &str) -> Option<PathBuf> {
    std::env::var_os(k).filter(|d| !d.is_empty()).map(PathBuf::from)
}

/// Where the system keeps the data folders of programs.
fn data_root() -> Option<PathBuf> {
    if cfg!(windows) {
        env_path("LOCALAPPDATA")
    } else if cfg!(target_os = "macos") {
        Some(env_path("HOME")?.join("Library/Application Support"))
    } else {
        env_path("XDG_CONFIG_HOME").or_else(|| env_path("HOME").map(|h| h.join(".config")))
    }
}

/// App data folder (tool library, machine profile, app settings): on Linux
/// `$XDG_CONFIG_HOME/cambene`, i.e. `~/.config/cambene`.
pub fn data_dir() -> Option<PathBuf> {
    data_root().map(|r| data_dir_in(&r))
}

/// The folder of the earlier name stays in use as long as its files are not
/// taken over ([`migrate_data_dir`]), so nothing looks lost.
fn data_dir_in(root: &Path) -> PathBuf {
    let (new, old) = (root.join(DATA_FOLDER), root.join(OLD_DATA_FOLDER));
    if !new.is_dir() && old.is_dir() { old } else { new }
}

/// Earlier app data folder on Linux (`~/.local/share/cam-develop`).
fn old_data_dir() -> Option<PathBuf> {
    if cfg!(windows) || cfg!(target_os = "macos") {
        return None;
    }
    Some(env_path("XDG_DATA_HOME").or_else(|| env_path("HOME").map(|h| h.join(".local/share")))?.join(OLD_DATA_FOLDER))
}

/// The app settings file (window, panels, display, clamping length …).
/// eframe's `persistence_path` is this file, not the folder: given the
/// folder, eframe neither loads nor saves and reports nothing.
pub fn settings_file() -> Option<PathBuf> {
    Some(data_dir()?.join("app.ron"))
}

/// Takes the files of the earlier data folders over into [`data_dir`] once;
/// the old folders stay as they are. Returns what was made.
pub fn migrate_data_dir() -> Vec<PathBuf> {
    let mut made = Vec::new();
    if let Some(root) = data_root() {
        match rename_data_dir(&root) {
            Ok(Some(dir)) => made.push(dir),
            Ok(None) => {}
            Err(e) => eprintln!("cam-develop: {}: {e}", root.join(DATA_FOLDER).display()),
        }
    }
    let (Some(old), Some(new)) = (old_data_dir(), data_dir()) else {
        return made;
    };
    if old == new || !old.is_dir() {
        return made;
    }
    for name in [TOOLS_FILE, "app.ron"] {
        let (from, to) = (old.join(name), new.join(name));
        if from.is_file() && !to.exists() && fs::create_dir_all(&new).is_ok() && fs::copy(&from, &to).is_ok() {
            made.push(to);
        }
    }
    made
}

/// Copies `cam-develop` in `root` to `cambene` when only the first is there.
/// The copy gets its name when it is complete: one that fails, or a second
/// program started meanwhile, leaves no half-filled folder behind.
fn rename_data_dir(root: &Path) -> std::io::Result<Option<PathBuf>> {
    let (new, old) = (root.join(DATA_FOLDER), root.join(OLD_DATA_FOLDER));
    if new.exists() || !old.is_dir() {
        return Ok(None);
    }
    let part = root.join(format!(".{DATA_FOLDER}-{}.part", std::process::id()));
    let result = copy_folder(&old, &part, 0).and_then(|()| fs::rename(&part, &new));
    if result.is_err() {
        let _ = fs::remove_dir_all(&part);
        // Another program was faster: its copy counts.
        if new.is_dir() {
            return Ok(None);
        }
    }
    result.map(|()| Some(new))
}

fn copy_folder(from: &Path, to: &Path, depth: u32) -> std::io::Result<()> {
    if depth > 16 {
        return Err(std::io::Error::other("folders nested too deep"));
    }
    fs::create_dir_all(to)?;
    for entry in fs::read_dir(from)? {
        let entry = entry?;
        let (path, name) = (entry.path(), entry.file_name());
        // `running`: the open windows of the program, nothing to keep.
        if depth == 0 && name == "running" {
            continue;
        }
        // A link to nowhere is no file to keep.
        let Ok(meta) = fs::metadata(&path) else { continue };
        if meta.is_dir() {
            copy_folder(&path, &to.join(name), depth + 1)?;
        } else if meta.is_file() {
            fs::copy(&path, to.join(name))?;
        }
    }
    Ok(())
}

fn solidcraft_tools_path() -> Option<PathBuf> {
    let env = |k: &str| {
        std::env::var_os(k)
            .filter(|d| !d.is_empty())
            .map(PathBuf::from)
    };
    let dir = if cfg!(windows) {
        env("LOCALAPPDATA")?.join("SolidCraft")
    } else if cfg!(target_os = "macos") {
        env("HOME")?.join("Library/Application Support/SolidCraft")
    } else {
        env("XDG_DATA_HOME")
            .or_else(|| env("HOME").map(|h| h.join(".local/share")))?
            .join("solidcraft")
    };
    Some(dir.join(TOOLS_FILE))
}

pub fn tools_path() -> Option<PathBuf> {
    data_dir().map(|d| d.join(TOOLS_FILE))
}

/// Which values a machine takes, derived from its stiffness (no setting of
/// its own any more): 100 % = industrial, less = gantry (hobby) machine.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum MachineClass {
    Industry,
    #[default]
    Hobby,
}

pub use crate::cam::work_material::{Material, MaterialGroup};

#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct CutValues {
    pub stepdown: f64,
    pub stepover: f64,
    pub feed: f64,
    pub plunge: f64,
    #[serde(default = "default_spindle_rpm")]
    pub spindle_rpm: f64,
    #[serde(default)]
    pub trochoidal_feed: f64,
}

fn default_spindle_rpm() -> f64 {
    8000.0
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(from = "MachineProfileFile")]
pub struct MachineProfile {
    #[serde(default = "default_machine_name")]
    pub name: String,
    #[serde(default = "default_rpm_min")]
    pub spindle_rpm_min: f64,
    #[serde(default = "default_rpm_max")]
    pub spindle_rpm_max: f64,
    /// Dwell after the spindle start [s] (NC export).
    #[serde(default = "default_spindle_start_s")]
    pub spindle_start_s: f64,
    /// Axes of the machine (3 or positioned 3+1).
    #[serde(default)]
    pub kinematics: crate::cam::machine_kinematics::MachineKinematics,
    /// Rated spindle power [kW]; 0 = unknown (no power limit on the
    /// adaptive cutting values, the table stepdown stays).
    #[serde(default)]
    pub spindle_power_kw: f64,
    /// Stiffness of the frame [%]: the share of the stepdown calculated from
    /// the full spindle power that is used. 100 % = industrial machine
    /// (industrial values), less = gantry machine (gantry values). A setting,
    /// not a formula.
    pub stiffness_pct: f64,
    /// Efficiency η of the spindle drive: the spindle delivers η × its
    /// rated power at the cutter. Sandvik Coromant calculates with ηmt = 0,8
    /// („Metalcutting Technical Guide“, Milling, D26).
    #[serde(default = "default_efficiency")]
    pub efficiency: f64,
    /// Rated spindle torque [Nm]; 0 = unknown (no torque check).
    #[serde(default)]
    pub spindle_torque_nm: f64,
    /// Spindle mount: which catalog holders fit (unknown: all).
    #[serde(default)]
    pub spindle_mount: crate::cam::holder_catalog::SpindleMount,
    /// Direct ER spindle: housing Ø, nut → housing, housing length [mm].
    #[serde(default = "default_housing_d")]
    pub spindle_housing_d: f64,
    #[serde(default = "default_nose_len")]
    pub spindle_nose_len: f64,
    #[serde(default = "default_housing_len")]
    pub spindle_housing_len: f64,
    /// ISO20 / ISO25 / TTS: flange (collar) as measured on the holder —
    /// Ø, thickness, gauge line (spindle face) → flange [mm]. `None`: the
    /// catalog's assumption (no source found; accepted 2026-12-04).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub spindle_flange: Option<MeasuredFlange>,
    /// NC program: the post script it is written with (`posts/<name>.js`
    /// in the data folder).
    #[serde(default = "default_post", alias = "controller", deserialize_with = "post_name")]
    pub post: String,
    /// Settings of the post scripts, by script name.
    #[serde(default, skip_serializing_if = "std::collections::BTreeMap::is_empty")]
    pub post_options: std::collections::BTreeMap<String, crate::cam::nc_post::Options>,
    /// NC program (milling): numbers in mm (G21) or inches (G20).
    #[serde(default)]
    pub nc_unit: crate::cam::nc_post::NcUnit,
    /// NC program: how a tool change is written.
    #[serde(default)]
    pub tool_change: ToolChangeMode,
    /// With M6: `G43 H…` after the change. Off when the control's M6
    /// (remap) applies the tool length itself.
    #[serde(default = "default_m6_g43")]
    pub m6_g43: bool,
    /// With M6: the word written for it (`M6`, or an own M-code such as
    /// `M106` that calls the control's own change).
    #[serde(default = "default_m6_code")]
    pub m6_code: String,
    /// Change by hand: the program measures the tool on a fixed sensor.
    #[serde(default, skip_serializing_if = "is_default_sensor")]
    pub tool_sensor: crate::cam::tool_sensor::ToolSensor,
    /// Travel of the tool tip (soft limits) in table coordinates; `None` = not
    /// entered (the work envelope is then not checked).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub work_envelope: Option<WorkEnvelope>,
    /// Where the machine's own zero (X0 Y0 Z0, G53) lies in the program's
    /// coordinates — from the table's front left corner and underside [mm].
    /// The work envelope is then entered in machine coordinates. `None`: not
    /// entered; the machine zero is that corner.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub machine_zero: Option<[f64; 3]>,
    /// Own STEP of the three-jaw chuck (axis +X, face at X 0); empty: the
    /// shipped `appdata/fixtures/futter_k11_100.step` (accepted 2026-12-06).
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub chuck_step: String,
    /// Own model of the machine table: a file name in the `fixtures` folder
    /// of the data folder; empty: `tisch.step` there.
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub table_step: String,
    /// Size of the machine table: X, Y, thickness [mm]. Its front left corner
    /// and its underside are X0 Y0 Z0.
    #[serde(default = "crate::cam::machine::default_table_size")]
    pub table_size: [f64; 3],
    /// Always set: machine zero and envelope are measured from the table's
    /// corner and underside. Missing in a file from before 2026-12-21, when
    /// it was the middle of its top: converted on reading.
    #[serde(default)]
    pub table_at_zero: bool,
    /// Machine Z [mm, G53] the tool retracts to before a tool change or a
    /// rotary move (LinuxCNC: 0 = top of travel on most machines).
    #[serde(default)]
    pub retract_g53_z: f64,
    /// M-codes that clamp / release the rotary axis (empty: none), e.g.
    /// `M64 P0` / `M65 P0`.
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub rotary_clamp: String,
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub rotary_unclamp: String,
    /// Gewindebohren: spindle encoder (G33.1), floating tap holder, or not
    /// set (tapping refused).
    #[serde(default)]
    pub tapping: crate::cam::tapping::TappingMode,
    /// NC program: drilling written as G81 / G83 cycles (else G0/G1).
    #[serde(default)]
    pub drill_cycles: bool,
    /// Planning: every hole drilled with a drill is centre drilled first,
    /// all holes in a row with the centre drill (2026-12-22).
    #[serde(default)]
    pub center_drill_first: bool,
    /// Planning: where the part's outer contour goes in the order.
    #[serde(default)]
    pub outer_contour_order: crate::cam::planning::OuterContourOrder,
    /// NC program: runs on a circle or helix written as G2 / G3.
    #[serde(default)]
    pub arcs: bool,
    /// Milling or plasma cutting (accepted 2026-12-11).
    #[serde(default)]
    pub process: crate::cam::plasma::MachineProcess,
    /// Plasma: cut chart, leads, small holes.
    #[serde(default)]
    pub plasma: crate::cam::plasma::PlasmaSettings,
    /// The same for the laser: a table and values of its own.
    #[serde(default = "crate::cam::plasma::PlasmaSettings::laser")]
    pub laser: crate::cam::plasma::PlasmaSettings,
}

/// Flange / collar of a holder as measured [mm] (mounts without a source).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct MeasuredFlange {
    pub flange_d: f64,
    pub flange_t: f64,
    /// Gauge line (spindle face) → back face of the flange.
    #[serde(default)]
    pub standoff: f64,
}

fn default_post() -> String {
    crate::cam::nc_post::DEFAULT.into()
}

/// A post script's name; also the controls of the former built-in
/// dialects (`linux_cnc`, `grbl_hal`, `fluid_nc`).
fn post_name<'de, D: serde::Deserializer<'de>>(d: D) -> Result<String, D::Error> {
    let s = String::deserialize(d)?;
    Ok(match s.as_str() {
        "linux_cnc" => "linuxcnc".into(),
        "grbl_hal" => "grblhal".into(),
        "fluid_nc" => "fluidnc".into(),
        "" => default_post(),
        _ => s,
    })
}

fn is_default_sensor(s: &crate::cam::tool_sensor::ToolSensor) -> bool {
    *s == Default::default()
}

fn default_m6_g43() -> bool {
    true
}

pub fn default_m6_code() -> String {
    "M6".into()
}

/// The M-code written for a tool change instead of `M6`: `M` and a whole
/// number that is no standard code the export writes or reads (an own
/// macro, e.g. `M106`), as its number; else why not.
pub fn m6_code_number(code: &str) -> Result<u32, String> {
    let c = code.trim();
    let n = c
        .strip_prefix(['M', 'm'])
        .filter(|d| !d.is_empty() && d.chars().all(|ch| ch.is_ascii_digit()))
        .and_then(|d| d.parse::<u32>().ok())
        .ok_or_else(|| t!("setup.m6_code_invalid").to_string())?;
    match n {
        6 => Ok(6),
        0..=9 | 30 | 48..=53 | 60..=68 => Err(t!("setup.m6_code_taken", code = format!("M{n}"))),
        _ => Ok(n),
    }
}

/// How the NC program changes tools.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ToolChangeMode {
    /// Stop (M0) with a message: clamp the tool and touch off Z; no T/M6/G43.
    #[default]
    ManualTouchOff,
    /// `T… M6` then `G43 H…`: lengths from the control's tool table.
    M6ToolTable,
}

impl ToolChangeMode {
    pub fn label(self) -> &'static str {
        match self {
            Self::ManualTouchOff => t!("tool_library.change.manual"),
            Self::M6ToolTable => t!("tool_library.change.m6"),
        }
    }
}

fn default_housing_d() -> f64 {
    crate::cam::holder_catalog::DirectSpindle::default().housing_d
}
fn default_nose_len() -> f64 {
    crate::cam::holder_catalog::DirectSpindle::default().nose_len
}
fn default_housing_len() -> f64 {
    crate::cam::holder_catalog::DirectSpindle::default().housing_len
}

pub fn default_efficiency() -> f64 {
    0.8
}

/// New machines: a gantry machine at 80 %.
fn default_stiffness_pct() -> f64 {
    80.0
}

/// The machine profile as stored, also in the former form (class Hobby /
/// Industry + `hobby_power_pct`): Industry becomes 100 %, Hobby keeps its
/// share (missing: 100 %, as before).
#[derive(Deserialize)]
struct MachineProfileFile {
    #[serde(default)]
    class: Option<MachineClass>,
    #[serde(default = "default_machine_name")]
    name: String,
    #[serde(default = "default_rpm_min")]
    spindle_rpm_min: f64,
    #[serde(default = "default_rpm_max")]
    spindle_rpm_max: f64,
    #[serde(default = "default_spindle_start_s")]
    spindle_start_s: f64,
    #[serde(default)]
    kinematics: crate::cam::machine_kinematics::MachineKinematics,
    #[serde(default)]
    spindle_power_kw: f64,
    #[serde(default)]
    stiffness_pct: Option<f64>,
    #[serde(default)]
    hobby_power_pct: Option<f64>,
    #[serde(default = "default_efficiency")]
    efficiency: f64,
    #[serde(default)]
    spindle_torque_nm: f64,
    #[serde(default)]
    spindle_mount: crate::cam::holder_catalog::SpindleMount,
    #[serde(default = "default_housing_d")]
    spindle_housing_d: f64,
    #[serde(default = "default_nose_len")]
    spindle_nose_len: f64,
    #[serde(default = "default_housing_len")]
    spindle_housing_len: f64,
    #[serde(default)]
    spindle_flange: Option<MeasuredFlange>,
    #[serde(default = "default_post", alias = "controller", deserialize_with = "post_name")]
    post: String,
    #[serde(default)]
    post_options: std::collections::BTreeMap<String, crate::cam::nc_post::Options>,
    #[serde(default)]
    nc_unit: crate::cam::nc_post::NcUnit,
    #[serde(default)]
    tool_change: ToolChangeMode,
    #[serde(default = "default_m6_g43")]
    m6_g43: bool,
    #[serde(default = "default_m6_code")]
    m6_code: String,
    #[serde(default)]
    tool_sensor: crate::cam::tool_sensor::ToolSensor,
    #[serde(default)]
    work_envelope: Option<WorkEnvelope>,
    #[serde(default)]
    machine_zero: Option<[f64; 3]>,
    #[serde(default)]
    chuck_step: String,
    #[serde(default)]
    table_step: String,
    #[serde(default = "crate::cam::machine::default_table_size")]
    table_size: [f64; 3],
    #[serde(default)]
    table_at_zero: bool,
    #[serde(default)]
    retract_g53_z: f64,
    #[serde(default)]
    rotary_clamp: String,
    #[serde(default)]
    rotary_unclamp: String,
    #[serde(default)]
    tapping: crate::cam::tapping::TappingMode,
    #[serde(default)]
    drill_cycles: bool,
    #[serde(default)]
    center_drill_first: bool,
    #[serde(default)]
    outer_contour_order: crate::cam::planning::OuterContourOrder,
    #[serde(default)]
    arcs: bool,
    #[serde(default)]
    process: crate::cam::plasma::MachineProcess,
    #[serde(default)]
    plasma: crate::cam::plasma::PlasmaSettings,
    #[serde(default = "crate::cam::plasma::PlasmaSettings::laser")]
    laser: crate::cam::plasma::PlasmaSettings,
}

impl MachineProfile {
    /// Settings of the thermal cutter in use: the laser's under the laser,
    /// else the plasma's.
    pub fn cutter(&self) -> &crate::cam::plasma::PlasmaSettings {
        if self.process == crate::cam::plasma::MachineProcess::Laser { &self.laser } else { &self.plasma }
    }

    pub fn cutter_mut(&mut self) -> &mut crate::cam::plasma::PlasmaSettings {
        if self.process == crate::cam::plasma::MachineProcess::Laser { &mut self.laser } else { &mut self.plasma }
    }
}

impl From<MachineProfileFile> for MachineProfile {
    fn from(f: MachineProfileFile) -> Self {
        let stiffness_pct = match (f.stiffness_pct, f.class) {
            (Some(v), _) => v,
            (None, Some(MachineClass::Industry)) => 100.0,
            (None, _) => f.hobby_power_pct.unwrap_or(100.0),
        };
        let (machine_zero, work_envelope) = if f.table_at_zero || f.process.is_cutter() {
            (f.machine_zero, f.work_envelope)
        } else {
            from_table_middle(f.machine_zero, f.work_envelope, f.table_size)
        };
        Self {
            name: f.name,
            spindle_rpm_min: f.spindle_rpm_min,
            spindle_rpm_max: f.spindle_rpm_max,
            spindle_start_s: f.spindle_start_s,
            kinematics: f.kinematics,
            spindle_power_kw: f.spindle_power_kw,
            stiffness_pct: stiffness_pct.clamp(1.0, 100.0),
            efficiency: if f.efficiency > 0.0 && f.efficiency <= 1.0 { f.efficiency } else { default_efficiency() },
            spindle_torque_nm: f.spindle_torque_nm.max(0.0),
            spindle_mount: f.spindle_mount,
            spindle_housing_d: f.spindle_housing_d,
            spindle_nose_len: f.spindle_nose_len,
            spindle_housing_len: f.spindle_housing_len,
            spindle_flange: f.spindle_flange,
            post: f.post,
            post_options: f.post_options,
            nc_unit: f.nc_unit,
            tool_change: f.tool_change,
            m6_g43: f.m6_g43,
            m6_code: f.m6_code,
            tool_sensor: f.tool_sensor,
            work_envelope,
            machine_zero,
            chuck_step: f.chuck_step,
            table_step: f.table_step,
            table_size: f.table_size,
            table_at_zero: true,
            retract_g53_z: f.retract_g53_z,
            rotary_clamp: f.rotary_clamp,
            rotary_unclamp: f.rotary_unclamp,
            tapping: f.tapping,
            drill_cycles: f.drill_cycles,
            center_drill_first: f.center_drill_first,
            outer_contour_order: f.outer_contour_order,
            arcs: f.arcs,
            process: f.process,
            plasma: f.plasma,
            laser: f.laser,
        }
    }
}

/// Machine zero and travel measured from the middle of the table's top (files
/// from before 2026-12-21), now from its corner and underside: the same place
/// on the table.
fn from_table_middle(zero: Option<[f64; 3]>, travel: Option<WorkEnvelope>, table: [f64; 3]) -> (Option<[f64; 3]>, Option<WorkEnvelope>) {
    let (cx, cy) = (0.5 * table[0], 0.5 * table[1]);
    match (zero, travel) {
        // Only ticked, the proposed value (middle, underside) kept: the new one.
        (Some(z), None) if z == [0.0, 0.0, -table[2]] => (Some([0.0; 3]), None),
        (Some(z), t) => (Some([z[0] + cx, z[1] + cy, z[2] + table[2]]), t),
        // About the middle, from the floor: Z stays.
        (None, Some(t)) => (
            None,
            Some(WorkEnvelope { x_min: t.x_min + cx, x_max: t.x_max + cx, y_min: t.y_min + cy, y_max: t.y_max + cy, ..t }),
        ),
        (None, None) => (None, None),
    }
}

/// mm without trailing zeros, decimal comma (36 / 38,1 / 12,7).
fn fmt_mm(v: f64) -> String {
    let s = format!("{v:.2}");
    let s = s.trim_end_matches('0').trim_end_matches('.').to_string();
    s.replace('.', ",")
}

fn default_machine_name() -> String {
    "Default".into()
}
fn default_rpm_min() -> f64 {
    1000.0
}
fn default_rpm_max() -> f64 {
    24_000.0
}

fn default_spindle_start_s() -> f64 {
    5.0
}

/// Travel of the tool tip [mm] in machine coordinates: about the machine
/// zero (`MachineProfile::machine_zero`; without one the table centre on the
/// machine floor, so Z is the height above that floor).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct WorkEnvelope {
    pub x_min: f64,
    pub x_max: f64,
    pub y_min: f64,
    pub y_max: f64,
    /// Lowest Z; 0 (the floor) unless a machine zero is entered.
    #[serde(default)]
    pub z_min: f64,
    pub z_max: f64,
}

impl WorkEnvelope {
    /// The envelope in the scene: the machine coordinates moved by `zero`,
    /// where the machine zero lies in the scene. Without an entered machine
    /// zero that is the origin, the table's corner on the machine floor; a
    /// table shown takes its height from the travel.
    /// The stock plays no part.
    pub fn in_machine(&self, zero: glam::DVec3) -> crate::geometry::bounding_box::Aabb {
        crate::geometry::bounding_box::Aabb {
            min: zero + glam::dvec3(self.x_min, self.y_min, self.z_min),
            max: zero + glam::dvec3(self.x_max, self.y_max, self.z_max),
        }
    }

    /// Usable: every range positive.
    pub fn is_valid(&self) -> bool {
        [self.x_min, self.x_max, self.y_min, self.y_max, self.z_min, self.z_max].iter().all(|v| v.is_finite())
            && self.x_max > self.x_min
            && self.y_max > self.y_min
            && self.z_max > self.z_min
    }
}

impl Default for MachineProfile {
    fn default() -> Self {
        Self {
            name: default_machine_name(),
            spindle_rpm_min: default_rpm_min(),
            spindle_rpm_max: default_rpm_max(),
            spindle_start_s: default_spindle_start_s(),
            kinematics: Default::default(),
            spindle_power_kw: 0.0,
            stiffness_pct: default_stiffness_pct(),
            efficiency: default_efficiency(),
            spindle_torque_nm: 0.0,
            spindle_mount: Default::default(),
            spindle_housing_d: default_housing_d(),
            spindle_nose_len: default_nose_len(),
            spindle_housing_len: default_housing_len(),
            spindle_flange: None,
            post: default_post(),
            post_options: Default::default(),
            nc_unit: Default::default(),
            tool_change: ToolChangeMode::default(),
            m6_g43: true,
            m6_code: default_m6_code(),
            tool_sensor: Default::default(),
            work_envelope: None,
            machine_zero: None,
            chuck_step: String::new(),
            table_step: String::new(),
            table_size: crate::cam::machine::default_table_size(),
            table_at_zero: true,
            retract_g53_z: 0.0,
            rotary_clamp: String::new(),
            rotary_unclamp: String::new(),
            tapping: Default::default(),
            drill_cycles: false,
            center_drill_first: false,
            outer_contour_order: Default::default(),
            arcs: false,
            process: Default::default(),
            plasma: Default::default(),
            laser: crate::cam::plasma::PlasmaSettings::laser(),
        }
    }
}

impl MachineProfile {
    /// The program measures every tool on the sensor.
    pub fn measures_tools(&self) -> bool {
        self.tool_sensor.on && self.tool_change == ToolChangeMode::ManualTouchOff && !self.process.is_cutter()
    }

    /// The measuring of a tool on the sensor, or why it cannot be. The travel
    /// is in the machine's own coordinates once its zero is entered.
    pub fn sensor_block(&self, diameter: f64, corner_radius: f64) -> Result<crate::cam::tool_sensor::Block, String> {
        let travel = self.work_envelope.as_ref().filter(|e| self.machine_zero.is_some() && e.is_valid());
        self.tool_sensor.block(self.retract_g53_z, diameter, corner_radius, travel)
    }

    /// Spindle power [kW] the cutting values are calculated with; `None` when
    /// it is unknown.
    pub fn spindle_power(&self) -> Option<f64> {
        (self.spindle_power_kw > 1e-6).then_some(self.spindle_power_kw)
    }

    /// Efficiency of the spindle drive (0 < η ≤ 1).
    pub fn eta(&self) -> f64 {
        if self.efficiency > 0.0 && self.efficiency <= 1.0 { self.efficiency } else { default_efficiency() }
    }

    /// Power the spindle delivers at the cutter [kW]: η × rated power.
    pub fn power_at_cutter(&self) -> Option<f64> {
        self.spindle_power().map(|p| p * self.eta())
    }

    /// Rated spindle torque [Nm]; `None` when unknown.
    pub fn spindle_torque(&self) -> Option<f64> {
        (self.spindle_torque_nm > 1e-6).then_some(self.spindle_torque_nm)
    }

    /// The spindle of a direct ER machine.
    pub fn direct_spindle(&self) -> crate::cam::holder_catalog::DirectSpindle {
        let d = crate::cam::holder_catalog::DirectSpindle::default();
        let pos = |v: f64, def: f64| if v.is_finite() && v > 0.0 { v } else { def };
        crate::cam::holder_catalog::DirectSpindle {
            housing_d: pos(self.spindle_housing_d, d.housing_d),
            nose_len: if self.spindle_nose_len.is_finite() && self.spindle_nose_len >= 0.0 { self.spindle_nose_len } else { d.nose_len },
            housing_len: pos(self.spindle_housing_len, d.housing_len),
            measured_flange: self.measured_flange(),
        }
    }

    /// The measured flange as the catalog's ring (the mount's gauge Ø kept);
    /// `None` when not measured, not valid, or the mount has a source.
    pub fn measured_flange(&self) -> Option<crate::cam::holder_catalog::Taper> {
        let f = self.spindle_flange?;
        let t = self.spindle_mount.taper()?;
        (self.spindle_mount.assumed()
            && f.flange_d.is_finite()
            && f.flange_d > 0.0
            && f.flange_t.is_finite()
            && f.flange_t > 0.0
            && f.standoff.is_finite()
            && f.standoff >= 0.0)
            .then_some(crate::cam::holder_catalog::Taper {
                gauge_d: t.gauge_d,
                flange_d: f.flange_d,
                flange_t: f.flange_t,
                standoff: f.standoff,
            })
    }

    /// Flange of an assumed mount still unmeasured: the note for the holder
    /// confirmation, e.g. „ISO20-Flansch Ø36 × 12 angenommen — am Halter
    /// nachmessen (Setup → Maschine)“.
    pub fn assumed_flange_note(&self, mount: crate::cam::holder_catalog::SpindleMount) -> Option<String> {
        if !mount.assumed() || (mount == self.spindle_mount && self.measured_flange().is_some()) {
            return None;
        }
        let t = mount.taper()?;
        let (m, d, t) = (mount.short(), fmt_mm(t.flange_d), fmt_mm(t.flange_t));
        Some(if mount == crate::cam::holder_catalog::SpindleMount::Tts {
            t!("tool_library.assumed_collar", mount = m, d = d, t = t)
        } else {
            t!("tool_library.assumed_flange", mount = m, d = d, t = t)
        })
    }

    /// Share of the calculated stepdown a machine takes (frame stiffness).
    /// A setting, not a formula.
    pub fn stiffness_share(&self) -> f64 {
        self.stiffness_pct.clamp(1.0, 100.0) / 100.0
    }

    /// The values the machine takes: industrial at 100 % stiffness, gantry
    /// (hobby) below — HEM ae, start stepdowns of the table, drilling vc.
    pub fn class(&self) -> MachineClass {
        if self.stiffness_pct >= 100.0 - 1e-9 { MachineClass::Industry } else { MachineClass::Hobby }
    }

    pub fn clamp_rpm(&self, rpm: f64) -> f64 {
        let lo = self.spindle_rpm_min.max(100.0);
        let hi = self.spindle_rpm_max.max(lo);
        rpm.clamp(lo, hi)
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct MaterialProfile {
    pub id: String,
    pub label: String,
    pub vc: f64,
    pub fz: f64,
    pub ap_frac: f64,
    pub ae_frac: f64,
    #[serde(default = "default_vc_drill")]
    pub vc_drill: f64,
    #[serde(default = "default_f_rev")]
    pub f_rev: f64,
    #[serde(default = "default_peck_frac")]
    pub peck_frac: f64,
}

fn default_vc_drill() -> f64 {
    80.0
}
fn default_f_rev() -> f64 {
    0.08
}
fn default_peck_frac() -> f64 {
    0.25
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, Default)]
pub struct VendorCuts {
    #[serde(default)]
    pub material_hint: String,
    #[serde(default)]
    pub vc: f64,
    #[serde(default)]
    pub fz: f64,
    #[serde(default)]
    pub n: f64,
    #[serde(default)]
    pub vf: f64,
    #[serde(default)]
    pub vf_plunge: f64,
    #[serde(default)]
    pub vf_ramp: f64,
    #[serde(default)]
    pub ramp_angle_deg: f64,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct LibraryTool {
    pub number: u32,
    pub name: String,
    pub kind: ToolKind,
    pub diameter: f64,
    #[serde(default)]
    pub corner_radius: f64,
    #[serde(default = "default_flutes")]
    pub flutes: u32,
    #[serde(default)]
    pub flute_length: f64,
    #[serde(default)]
    pub overall_length: f64,
    #[serde(default = "default_helix")]
    pub helix_angle_deg: f64,
    #[serde(default)]
    pub tip_angle_deg: f64,
    /// Chamfer mill: diameter of the flat tip [mm] (0 = pointed).
    #[serde(default)]
    pub tip_diameter: f64,
    /// Thread mill: fixed pitch of a multi-form mill [mm]; 0 = single profile.
    #[serde(default)]
    pub thread_pitch: f64,
    /// Thread mill: tooth rows (0/1 = single profile).
    #[serde(default)]
    pub thread_rows: u32,
    #[serde(default)]
    pub tool_material: String,
    #[serde(default)]
    pub vendor: String,
    #[serde(default)]
    pub description: String,
    #[serde(default)]
    pub product_id: String,
    #[serde(default)]
    pub product_link: String,
    #[serde(default)]
    pub vendor_cuts: Option<VendorCuts>,
    #[serde(default, skip_serializing)]
    pub cuts: Option<Value>,
    /// M45 — l3: tip → end of the relieved neck [mm] (0 = unknown).
    #[serde(default)]
    pub shoulder_length: f64,
    /// M45 — neck diameter [mm] (0 = unknown).
    #[serde(default)]
    pub shoulder_diameter: f64,
    /// M57 — cuts over centre (axial entry allowed in drilling). false = unknown.
    #[serde(default)]
    pub center_cutting: bool,
    /// M81 — entry limits from the data sheet.
    #[serde(default)]
    pub entry_limits: crate::cam::tool::ToolEntryLimits,
    /// Assigned holder (name in [`ToolLibrary::holders`]); empty = none.
    #[serde(default)]
    pub holder: String,
    /// Tip → lower end of the holder [mm]; 0 = not set.
    #[serde(default)]
    pub stickout: f64,
    /// Shank diameter [mm]; 0 = unknown.
    #[serde(default)]
    pub shank_diameter: f64,
    /// Fixed spindle speed of this tool [1/min]; 0 = from vc.
    #[serde(default)]
    pub spindle_rpm: f64,
    /// Centre drill: length of the pilot [mm]; 0 = the usual one of its size.
    #[serde(default, skip_serializing_if = "is_zero")]
    pub pilot_length: f64,
    /// Centre drill without a pilot (spotting drill): pointed up to its Ø.
    #[serde(default, skip_serializing_if = "is_false")]
    pub no_pilot: bool,
    /// Chamfer mill that is an engraving point: listed in a section of its
    /// own, cuts like every other cone. Not said: one with a single flute.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub engraving: Option<bool>,
    /// The user's own tool (tree „Eigene“); else one that came with the
    /// program or was imported (tree „Standard“).
    #[serde(default, skip_serializing_if = "is_false")]
    pub own: bool,
    /// Own tool that is there: only these the Auto-Plan takes.
    #[serde(default = "yes", skip_serializing_if = "is_true")]
    pub available: bool,
    /// Work material it is meant for; not said: read from its name.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub work: Option<ToolWork>,
}

fn is_zero(v: &f64) -> bool {
    *v == 0.0
}
fn is_false(b: &bool) -> bool {
    !*b
}
fn is_true(b: &bool) -> bool {
    *b
}
fn yes() -> bool {
    true
}

/// Work material a tool is meant for: sorts the tool table, and the choice of
/// a tool prefers those for the material of the stock.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ToolWork {
    Wood,
    Plastic,
    Aluminum,
    Copper,
    Steel,
    Stainless,
    CastIron,
    Composite,
    /// Titanium and heat-resistant alloys.
    Titanium,
    Hardened,
    /// For several materials, or not known.
    Any,
    /// A material the user made.
    Own(u64),
}

impl ToolWork {
    pub const ALL: [ToolWork; 11] = [
        Self::Wood,
        Self::Plastic,
        Self::Aluminum,
        Self::Copper,
        Self::Steel,
        Self::Stainless,
        Self::CastIron,
        Self::Composite,
        Self::Titanium,
        Self::Hardened,
        Self::Any,
    ];

    pub fn label(self) -> &'static str {
        match self {
            Self::Wood => t!("material.group.wood"),
            Self::Plastic => t!("material.group.plastic"),
            Self::Aluminum => t!("tool_table.work_aluminum"),
            Self::Copper => t!("material.group.copper"),
            Self::Steel => t!("material.group.steel"),
            Self::Stainless => t!("material.group.stainless"),
            Self::CastIron => t!("material.group.cast_iron"),
            Self::Composite => t!("material.group.composite"),
            Self::Titanium => t!("tool_table.work_titanium"),
            Self::Hardened => t!("material.group.hardened"),
            Self::Any => t!("tool_table.work_any"),
            Self::Own(id) => Material::Own(id).label(),
        }
    }

    /// All to choose from, the own ones first.
    pub fn list() -> Vec<Self> {
        let own = crate::cam::work_material::own_materials();
        own.iter().map(|o| Self::Own(o.id)).chain(Self::ALL).collect()
    }

    /// The material named in `text`; several give [`Self::Any`], none `None`.
    pub fn named_in(text: &str) -> Option<Self> {
        match Self::all_in(text)[..] {
            [] => None,
            [one] => Some(one),
            _ => Some(Self::Any),
        }
    }

    /// What a tool must be meant for to suit a stock of `m`.
    fn of_stock(m: Material) -> Vec<Self> {
        use MaterialGroup as G;
        let group = match m.group() {
            G::Wood => Self::Wood,
            G::Plastic => Self::Plastic,
            G::AluWrought | G::AluCast => Self::Aluminum,
            G::Copper => Self::Copper,
            G::Steel => Self::Steel,
            G::Stainless => Self::Stainless,
            G::CastIron => Self::CastIron,
            G::Composite => Self::Composite,
            G::Hrsa | G::Titanium => Self::Titanium,
            G::Hardened => Self::Hardened,
        };
        let mut all = vec![group];
        if let Material::Own(id) = m {
            all.push(Self::Own(id));
            all.extend(Self::all_in(m.label()));
        }
        all
    }

    /// Every material named in `text`.
    fn all_in(text: &str) -> Vec<Self> {
        let mut text = text.to_lowercase();
        // Coatings and what the tool is made of, no work materials.
        for coating in ["titanium nitride", "titannitrid", "schnellarbeitsstahl", "high speed steel", "high-speed steel"] {
            text = text.replace(coating, " ");
        }
        let mut found: Vec<Self> = Vec::new();
        for w in text.split(|c: char| !c.is_alphanumeric()) {
            let starts = |l: &[&str]| l.iter().any(|s| w.starts_with(s));
            let holds = |l: &[&str]| l.iter().any(|s| w.contains(s));
            let m = if starts(&["edelstahl", "stainless", "inox", "rostfrei"]) {
                Self::Stainless
            } else if starts(&["gehärtet", "hardened"]) {
                Self::Hardened
            } else if holds(&["stahl"]) || w == "steel" || w == "steels" {
                Self::Steel
            } else if holds(&["alu"]) && !holds(&["valu"]) {
                Self::Aluminum
            } else if holds(&["holz", "hölzer", "wood"]) || starts(&["mdf", "laminat"]) {
                Self::Wood
            } else if starts(&["kunststoff", "plastic", "acryl", "acetal", "pmma"]) {
                Self::Plastic
            } else if starts(&["messing", "kupfer", "bronze", "brass", "copper"]) {
                Self::Copper
            } else if starts(&["gusseisen", "grauguss", "iron"]) {
                Self::CastIron
            } else if starts(&["cfk", "gfk", "cfrp", "gfrp", "graphit"]) {
                Self::Composite
            } else if starts(&["titan", "inconel"]) {
                Self::Titanium
            } else {
                continue;
            };
            if !found.contains(&m) {
                found.push(m);
            }
        }
        // „Stainless Steel“, „hardened steel“: one material, not two.
        if found.iter().any(|m| matches!(m, Self::Stainless | Self::Hardened)) {
            found.retain(|m| *m != Self::Steel);
        }
        found
    }
}

/// The standard table for new installations (`appdata/standard/cam_tools.json`):
/// the part of a tool table that does not belong to one machine.
#[derive(Deserialize)]
struct StandardTable {
    tools: Vec<LibraryTool>,
    #[serde(default)]
    holders: Vec<LibraryHolder>,
    #[serde(default)]
    default_holder: String,
}

/// Holder of the library (contour from the cutter side upwards).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct LibraryHolder {
    pub name: String,
    pub segments: Vec<crate::cam::tool::HolderSegment>,
}

fn default_flutes() -> u32 {
    2
}
fn default_helix() -> f64 {
    30.0
}

impl LibraryTool {
    pub fn is_engraving_point(&self) -> bool {
        self.kind == ToolKind::ChamferMill && self.engraving.unwrap_or(self.flutes == 1)
    }

    /// The work material it is listed under.
    pub fn work_material(&self) -> ToolWork {
        self.work
            // One that is gone: as its name says.
            .filter(|w| !matches!(w, ToolWork::Own(id) if !crate::cam::work_material::is_listed(*id)))
            .or_else(|| ToolWork::named_in(&self.name))
            .or_else(|| ToolWork::named_in(&self.description))
            .unwrap_or(ToolWork::Any)
    }

    /// How it suits a stock of `m`: a name that says the material counts,
    /// whatever else it says; what was set in the table comes first.
    pub fn work_fit(&self, m: Material) -> crate::cam::tool::WorkFit {
        use crate::cam::tool::WorkFit;
        let set = self.work_material();
        let mut meant = vec![set];
        if set == ToolWork::Any {
            meant = ToolWork::all_in(&self.name);
            if meant.is_empty() {
                meant = ToolWork::all_in(&self.description);
            }
        } else if let ToolWork::Own(id) = set {
            meant.extend(ToolWork::of_stock(Material::Own(id)));
        }
        let stock = ToolWork::of_stock(m);
        if meant.iter().any(|w| stock.contains(w)) {
            WorkFit::Meant
        } else if set == ToolWork::Any {
            WorkFit::General
        } else {
            WorkFit::Other
        }
    }

    /// Of the catalog „Standard“, which the plan leaves alone (the torch,
    /// though not an own tool, is the machine's).
    pub fn of_catalog(&self) -> bool {
        !self.own && self.kind != ToolKind::PlasmaTorch
    }

    pub fn validate(&self) -> Result<(), String> {
        validate_number(if self.of_catalog() { shown_number(self.number) } else { self.number })?;
        if self.name.trim().is_empty() || self.name.len() > 128 {
            return Err(t!("tool_library.name_length").into());
        }
        validate_diameter(self.diameter)?;
        if self.flutes == 0 || self.flutes > 20 {
            return Err(t!("tool_library.flutes_range").into());
        }
        if self.corner_radius < 0.0 || self.corner_radius > self.diameter * 0.5 + 1e-9 {
            return Err(t!("tool_library.corner_radius_range").into());
        }
        Ok(())
    }

    /// Shape of a centre drill with its body Ø. `None`: another tool, or a
    /// spotting drill (said so, or its shank is no thicker than its Ø).
    pub fn centre_form(&self) -> Option<(crate::cam::tool::CentreForm, f64)> {
        let thin = self.shank_diameter > 0.0 && self.shank_diameter < 1.2 * self.diameter;
        if self.kind != ToolKind::CenterDrill || self.no_pilot || thin {
            return None;
        }
        let (length, body) = crate::cam::tool::CentreForm::usual(self.diameter);
        let length = if self.pilot_length > 0.0 { self.pilot_length } else { length };
        let body = if self.shank_diameter > 0.0 { self.shank_diameter } else { body };
        let c = crate::cam::tool::CentreForm { diameter: self.diameter, length };
        Some((crate::cam::tool::CentreForm { length: length.max(c.point_height()), ..c }, body))
    }

    pub fn to_cutting_spec(&self, cuts: &CutValues) -> CuttingToolSpec {
        let kind = self.kind.normalize(self.corner_radius);
        let centre = self.centre_form();
        let flute = if self.flute_length > 0.05 {
            self.flute_length
        } else {
            self.diameter * 3.0
        };
        // Cuts at least to the end of its cone.
        let flute = centre.map_or(flute, |(c, body)| flute.max(c.height_at(body)));
        let overall = if self.overall_length > flute {
            self.overall_length
        } else {
            flute + 28.0
        };
        CuttingToolSpec {
            id: ToolId(self.number as u64),
            name: self.name.clone(),
            diameter: centre.map_or(self.diameter, |c| c.1),
            flute_length: flute,
            overall_length: overall,
            pocket: Some(self.number),
            kind,
            default_feed: cuts.feed,
            default_rpm: cuts.spindle_rpm,
            corner_radius: if matches!(kind, ToolKind::BallMill) {
                self.diameter * 0.5
            } else {
                self.corner_radius.clamp(0.0, self.diameter * 0.5)
            },
            flutes: self.flutes.max(1),
            tip_angle_deg: if centre.is_some() {
                Some(crate::cam::tool::CentreForm::POINT_DEG)
            } else if kind.is_drill() {
                Some(if self.tip_angle_deg > 1.0 {
                    self.tip_angle_deg
                } else if matches!(kind, ToolKind::CenterDrill) {
                    90.0
                } else {
                    118.0
                })
            } else if matches!(kind, ToolKind::ChamferMill) {
                // Included angle of the cone; unknown → none (no invented cone).
                (self.tip_angle_deg > 1.0 && self.tip_angle_deg < 179.0).then_some(self.tip_angle_deg)
            } else if matches!(kind, ToolKind::TaperMill) {
                // Taper angle per side (half angle, Fusion „TA“); unknown → none.
                (self.tip_angle_deg > 0.1 && self.tip_angle_deg < 45.0).then_some(self.tip_angle_deg)
            } else {
                None
            },
            tip_diameter: if matches!(kind, ToolKind::ChamferMill | ToolKind::TaperMill) {
                self.tip_diameter.clamp(0.0, self.diameter)
            } else {
                0.0
            },
            stepdown: Some(cuts.stepdown),
            stepover: Some(cuts.stepover),
            plunge: Some(cuts.plunge),
            assembly_cad: None,
            reach_length: if centre.is_none() && self.shoulder_length > flute { self.shoulder_length } else { 0.0 },
            // No neck Ø given: the neck is as thick as the shank.
            neck_diameter: if centre.is_some() {
                None
            } else if self.shoulder_diameter > 0.0 {
                Some(self.shoulder_diameter)
            } else if self.shoulder_length > flute && self.shank_diameter > 0.0 {
                Some(self.shank_diameter)
            } else {
                None
            },
            center_cutting: self.center_cutting,
            entry_limits: self.entry_limits,
            mount: None,
            tool_material: crate::cam::tool::ToolMaterial::parse(&self.tool_material),
            thread_pitch: if matches!(kind, ToolKind::ThreadMill | ToolKind::Tap) { self.thread_pitch.max(0.0) } else { 0.0 },
            thread_rows: if kind == ToolKind::ThreadMill { self.thread_rows.max(1) } else { 1 },
            centre: centre.map(|c| c.0),
            work_fit: Default::default(),
            engraving_point: self.is_engraving_point(),
        }
    }
}

pub(crate) fn trim_float(v: f64) -> String {
    let s = format!("{v:.3}");
    s.trim_end_matches('0').trim_end_matches('.').to_string()
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ToolLibrary {
    #[serde(default = "default_version")]
    pub version: u32,
    #[serde(default)]
    pub machine: MachineProfile,
    #[serde(default = "default_materials")]
    pub materials: Vec<MaterialProfile>,
    #[serde(default)]
    pub tools: Vec<LibraryTool>,
    #[serde(default)]
    pub holders: Vec<LibraryHolder>,
    /// Holder of every tool without its own; empty = none.
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub default_holder: String,
    /// Work materials the user made.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub own_materials: Vec<crate::cam::work_material::OwnMaterial>,
}

fn default_version() -> u32 {
    2
}

impl Default for ToolLibrary {
    fn default() -> Self {
        Self {
            version: 3,
            machine: MachineProfile::default(),
            materials: default_materials(),
            tools: default_catalog(),
            holders: Vec::new(),
            default_holder: String::new(),
            own_materials: Vec::new(),
        }
    }
}

impl ToolLibrary {
    /// Holder by name: an own (imported) holder first, else a catalog
    /// holder drawn for this machine's spindle.
    pub fn holder(&self, name: &str) -> Option<LibraryHolder> {
        if let Some(h) = self.holders.iter().find(|h| h.name == name) {
            return Some(h.clone());
        }
        let c = crate::cam::holder_catalog::find(name)?;
        Some(LibraryHolder { name: c.name(), segments: c.segments(&self.machine.direct_spindle()) })
    }

    /// Names of the holders to choose from: the own ones, then the catalog
    /// holders of the machine's spindle mount (all when it is unknown).
    pub fn holder_names(&self) -> Vec<String> {
        use crate::cam::holder_catalog::{SpindleMount, catalog, for_mount};
        let mut v: Vec<String> = self.holders.iter().map(|h| h.name.clone()).collect();
        let cat = match self.machine.spindle_mount {
            SpindleMount::Unknown => catalog(),
            m => for_mount(m),
        };
        v.extend(cat.iter().map(|c| c.name()).filter(|n| !self.holders.iter().any(|h| &h.name == n)));
        v
    }

    pub fn find(&self, number: u32) -> Option<&LibraryTool> {
        self.tools.iter().find(|t| t.number == number)
    }

    pub fn find_mut(&mut self, number: u32) -> Option<&mut LibraryTool> {
        self.tools.iter_mut().find(|t| t.number == number)
    }

    pub fn material_profile(&self, material: Material) -> MaterialProfile {
        let id = material.as_str();
        self.materials
            .iter()
            .find(|m| m.id == id)
            .cloned()
            .unwrap_or_else(|| default_material(material))
    }

    pub fn upsert(&mut self, tool: LibraryTool) -> Result<(), String> {
        tool.validate()?;
        match self.find_mut(tool.number) {
            Some(slot) => *slot = tool,
            None => self.tools.push(tool),
        }
        self.tools.sort_by_key(|t| t.number);
        Ok(())
    }

    /// Mount of `tool`. With a default holder every tool is clamped in it: at
    /// its entered stickout, else at the overall length less
    /// [`Self::CLAMP_LENGTH_MM`] (decided by the user 2026-12-03: the default
    /// holder clamps the tools, no per-tool entry needed). An impossible
    /// stickout (holder on the flutes) falls back to the shortest one right
    /// above the flutes / neck ([`Self::auto_mount`]). Without a default
    /// holder: the tool's own — `Ok(None)` when it has none, `Err` when its
    /// data are unusable.
    pub fn mount_of(
        &self,
        tool: &LibraryTool,
    ) -> Result<Option<crate::cam::tool::ToolMount>, String> {
        if tool.kind == ToolKind::PlasmaTorch {
            return Ok(Some(self.torch_mount(tool)));
        }
        if self.default_holder.is_empty() {
            if tool.holder.is_empty() {
                return Ok(None);
            }
            return self
                .mount_with(tool, &tool.holder, tool.stickout, tool.shank_diameter)
                .map(Some);
        }
        self.default_mount(tool).or_else(|_| self.auto_mount(tool)).map(Some)
    }

    /// The plasma torch instead of holder and spindle: its nozzle at the cut
    /// height of the active material, the arc (the tool) down through the
    /// sheet.
    pub fn torch_mount(&self, tool: &LibraryTool) -> crate::cam::tool::ToolMount {
        let p = self.machine.cutter();
        crate::cam::tool::ToolMount {
            holder: self.torch_name().into(),
            // The holder check keeps STICKOUT_ALLOWANCE_MM off the nozzle.
            // Engraving, the beam ends on the surface: as long as its tool.
            stickout: if tool.product_id == LASER_ENGRAVER { tool.flute_length } else { p.arc_length() } + crate::cam::tool::ToolMount::STICKOUT_ALLOWANCE_MM,
            shank_diameter: 0.0,
            segments: p.torch_segments(),
        }
    }

    /// Name of the torch, under the laser of its head.
    pub fn torch_name(&self) -> &'static str {
        let laser = self.machine.process == crate::cam::plasma::MachineProcess::Laser;
        crate::i18n::with_laser(laser, || t!("tool.kind.plasma_torch"))
    }

    /// Shank length held in the default holder when no stickout is entered
    /// [mm] (user's rule, 2026-12-03).
    pub const CLAMP_LENGTH_MM: f64 = 15.0;

    /// Stickout without an entered one: overall length less the clamped
    /// length; `None` when the overall length is unknown.
    fn clamped_stickout(tool: &LibraryTool) -> Option<f64> {
        (tool.overall_length > Self::CLAMP_LENGTH_MM).then(|| tool.overall_length - Self::CLAMP_LENGTH_MM)
    }

    /// Default holder with the tool's own values, gaps filled (no stickout:
    /// overall length less the clamped length).
    fn default_mount(&self, tool: &LibraryTool) -> Result<crate::cam::tool::ToolMount, String> {
        let auto = self.auto_values(tool);
        let stickout = if tool.stickout > 0.0 {
            tool.stickout
        } else {
            Self::clamped_stickout(tool).unwrap_or(auto.0)
        };
        let shank = if tool.shank_diameter > 0.0 { tool.shank_diameter } else { auto.1 };
        self.mount_with(tool, &self.default_holder, stickout, shank)
    }

    /// Default holder right above the flutes / neck: the shortest stickout, where
    /// the holder reaches lowest. Clamping the tool out further is only safer.
    fn auto_mount(&self, tool: &LibraryTool) -> Result<crate::cam::tool::ToolMount, String> {
        let (stickout, shank) = self.auto_values(tool);
        self.mount_with(tool, &self.default_holder, stickout, shank)
    }

    /// (stickout, shank Ø) when nothing is entered. The shank has no length at
    /// this stickout, its Ø does not matter for collisions.
    fn auto_values(&self, tool: &LibraryTool) -> (f64, f64) {
        (
            Self::body_end(tool) + crate::cam::tool::ToolMount::STICKOUT_ALLOWANCE_MM,
            tool.centre_form().map_or(tool.diameter, |c| c.1),
        )
    }

    /// End of the flutes / neck from the tip.
    fn body_end(tool: &LibraryTool) -> f64 {
        let spec = tool.to_cutting_spec(&CutValues::default());
        spec.usable_depth().max(crate::cam::tool_mesh::flute_dims(&spec).1)
    }

    fn mount_with(
        &self,
        tool: &LibraryTool,
        holder: &str,
        stickout: f64,
        shank_diameter: f64,
    ) -> Result<crate::cam::tool::ToolMount, String> {
        let h = self.holder(holder).ok_or_else(|| t!("tool_library.holder_not_in_library", holder = holder))?;
        if shank_diameter > 0.0 {
            if let Some(c) = crate::cam::holder_catalog::find(holder).filter(|_| !self.holders.iter().any(|o| o.name == holder)) {
                c.fits_shank(shank_diameter)?;
            }
        }
        let mount = crate::cam::tool::ToolMount {
            holder: h.name.clone(),
            stickout,
            shank_diameter,
            segments: h.segments.clone(),
        };
        let overall = tool.to_cutting_spec(&CutValues::default()).overall_length;
        mount.validate(Self::body_end(tool), overall)?;
        Ok(mount)
    }

    /// Clamped length inside the holder: l1 − stickout. Without an entered
    /// stickout that is l1 − l2 − neck (l3 counts from the tip and contains l2)
    /// less the stickout allowance.
    pub fn clamp_length(&self, tool: &LibraryTool) -> Option<f64> {
        let m = self.mount_of(tool).ok().flatten()?;
        let l1 = tool.to_cutting_spec(&CutValues::default()).overall_length;
        Some(l1 - m.stickout)
    }

    /// What is assumed or wrong about the mount of `tool` (default holder).
    pub fn mount_note(&self, tool: &LibraryTool) -> Option<String> {
        if self.default_holder.is_empty() {
            return None;
        }
        let (stickout, _) = self.auto_values(tool);
        if tool.stickout <= 0.0 && self.default_mount(tool).is_ok() {
            return Some(t!(
                "tool_library.stickout_not_entered",
                clamp = format!("{:.0}", Self::CLAMP_LENGTH_MM),
                stickout = format!("{:.1}", Self::clamped_stickout(tool).unwrap_or(stickout))
            ));
        }
        if let Err(why) = self.default_mount(tool) {
            return Some(match self.auto_mount(tool) {
                Ok(_) => t!("tool_library.calculated_with_stickout", why = why, stickout = format!("{stickout:.1}")),
                Err(e) => t!("tool_library.holder_impossible", e = e),
            });
        }
        let _ = stickout;
        None
    }

    /// Import Fusion holders (`type: holder`); an existing name is replaced.
    /// Returns (imported, skipped).
    pub fn import_fusion_holders_json(&mut self, path: &Path) -> Result<(usize, usize), String> {
        let bytes = fs::read(path).map_err(|e| t!("tool_library.read_error", path = path.display(), e = e))?;
        let root: Value =
            serde_json::from_slice(&bytes).map_err(|e| format!("parse {}: {e}", path.display()))?;
        let data = root
            .get("data")
            .and_then(|v| v.as_array())
            .ok_or_else(|| t!("tool_library.data_missing").to_string())?;
        let (mut added, mut skipped) = (0, 0);
        for item in data {
            if item.get("type").and_then(|v| v.as_str()) != Some("holder") {
                continue;
            }
            match fusion_holder_from_json(item) {
                Some(h) => {
                    self.holders.retain(|o| o.name != h.name);
                    self.holders.push(h);
                    added += 1;
                }
                None => skipped += 1,
            }
        }
        self.holders.sort_by(|a, b| a.name.cmp(&b.name));
        Ok((added, skipped))
    }

    pub fn remove(&mut self, number: u32) -> Result<(), String> {
        let before = self.tools.len();
        self.tools.retain(|t| t.number != number);
        if self.tools.len() == before {
            return Err(t!("tool_library.no_tool_number", number = number));
        }
        if self.tools.is_empty() {
            self.tools = default_catalog();
        }
        Ok(())
    }

    /// Adds an own material or replaces the one of its id.
    pub fn put_own_material(&mut self, own: crate::cam::work_material::OwnMaterial) -> Result<Material, String> {
        own.validate()?;
        let name = own.name.to_lowercase();
        let taken = crate::cam::work_material::own_materials().iter().any(|o| o.id != own.id && o.name.to_lowercase() == name)
            || Material::ALL.iter().any(|m| m.label().to_lowercase() == name);
        if taken {
            return Err(t!("own_material.name_taken", name = own.name));
        }
        crate::cam::work_material::know(&own);
        let m = Material::Own(own.id);
        match self.own_materials.iter_mut().find(|o| o.id == own.id) {
            Some(o) => *o = own,
            None => self.own_materials.push(own),
        }
        Ok(m)
    }

    /// Removes an own material; tools meant for it are listed by their names
    /// again. Returns how many.
    pub fn remove_own_material(&mut self, id: u64) -> usize {
        self.own_materials.retain(|o| o.id != id);
        crate::cam::work_material::unlist(id);
        let mut n = 0;
        for t in self.tools.iter_mut().filter(|t| t.work == Some(ToolWork::Own(id))) {
            t.work = None;
            n += 1;
        }
        n
    }

    pub fn derive_cuts(&self, tool: &LibraryTool, material: Material) -> CutValues {
        let profile = self.machine.clone();
        if tool.kind == ToolKind::ThreadMill {
            if let Some((vc, fz)) = crate::cam::thread::emuge_start(material, tool.diameter) {
                // Feed at the cutting edge; the ride scales it to the centre.
                let rpm = profile.clamp_rpm(fixed_rpm(tool).unwrap_or(rpm_from_vc(vc, tool.diameter.clamp(0.5, 50.0))));
                let feed = feed_from_fz(fz, tool.flutes.max(1), rpm);
                return cut_values(0.0, 0.0, feed, (feed * 0.5).max(1.0), rpm, feed);
            }
        }
        if tool.kind == ToolKind::Reamer {
            reamer_cuts(tool, &profile, &self.material_profile(material))
        } else if tool.kind == ToolKind::Tap {
            tap_cuts(tool, &profile)
        } else if tool.kind.is_mill() {
            mill_cuts(tool, &profile, &self.material_profile(material))
        } else {
            drill_cuts(
                tool,
                &profile,
                &self.material_profile(material),
                matches!(tool.kind, ToolKind::CenterDrill),
            )
        }
    }

    pub fn to_session_tools(&self, material: Material) -> Vec<CuttingToolSpec> {
        // 2027-01-01 (the user): the plan never takes from the standard table,
        // only own tools. Without any (a new installation) there is only it.
        let own = self.has_own();
        self.tools
            .iter()
            .filter(|t| !own || !t.of_catalog())
            .map(|t| {
                let cuts = self.derive_cuts(t, material);
                let mut spec = t.to_cutting_spec(&cuts);
                spec.mount = self.mount_of(t).ok().flatten();
                spec.work_fit = t.work_fit(material);
                spec
            })
            .collect()
    }

    pub fn sanitize(mut self) -> Self {
        // Version 3: the material catalog (stored profiles were the four
        // earlier defaults, never edited in the app) — take the catalog.
        if self.version < 3 || self.materials.is_empty() {
            self.materials = default_materials();
            self.version = 3;
        }
        self.materials.retain(|m| {
            !m.id.trim().is_empty()
                && (1.0..=2000.0).contains(&m.vc)
                && (0.001..=1.0).contains(&m.fz)
        });
        if self.materials.is_empty() {
            self.materials = default_materials();
        }
        for t in &mut self.tools {
            t.kind = t.kind.normalize(t.corner_radius);
            t.cuts = None;
            if t.flutes == 0 {
                t.flutes = assumed_endmill_flutes(t.diameter);
            }
            if t.helix_angle_deg <= 0.0 {
                t.helix_angle_deg = 30.0;
            }
        }
        self.part_trees();
        self.tools.retain(|t| t.validate().is_ok());
        self.tools.sort_by_key(|t| t.number);
        self.tools.dedup_by_key(|t| t.number);
        if self.tools.is_empty() {
            self.tools = default_catalog();
        }
        self.version = self.version.max(3);
        self.own_materials.retain(|m| m.validate().is_ok());
        self.own_materials.iter().for_each(crate::cam::work_material::know);
        self
    }

    pub fn load_from_path(path: &Path) -> Result<Self, String> {
        let bytes = fs::read(path).map_err(|e| t!("tool_library.read_error", path = path.display(), e = e))?;
        if bytes.len() > 4 * 1024 * 1024 {
            return Err(t!("tool_library.file_too_big").into());
        }
        let value: Value =
            serde_json::from_slice(&bytes).map_err(|e| format!("parse {}: {e}", path.display()))?;
        Ok(migrate_library_json(value).sanitize())
    }

    pub fn save_to_path(&self, path: &Path) -> Result<(), String> {
        if let Some(parent) = path.parent() {
            fs::create_dir_all(parent).map_err(|e| t!("tool_library.folder_error", path = parent.display(), e = e))?;
        }
        let json = serde_json::to_vec_pretty(self).map_err(|e| format!("encode: {e}"))?;
        let tmp = path.with_extension("json.tmp");
        fs::write(&tmp, &json).map_err(|e| t!("tool_library.write_error", path = tmp.display(), e = e))?;
        fs::rename(&tmp, path).map_err(|e| format!("rename {}: {e}", path.display()))?;
        Ok(())
    }

    /// Load cam-develop library, or migrate once from SolidCraft, or defaults.
    /// A file that cannot be read is kept beside it (`.unreadable`) before
    /// the defaults take its place, and said ([`take_load_note`]).
    pub fn load_user_or_default() -> Self {
        if let Some(path) = tools_path() {
            if path.is_file() {
                match Self::load_from_path(&path) {
                    Ok(mut lib) => {
                        lib.tidy_user_file(&path);
                        return lib;
                    }
                    // Tests never touch the user's files.
                    Err(_) if cfg!(test) => return Self::default(),
                    Err(e) => {
                        let keep = path.with_extension("json.unreadable");
                        let kept = fs::copy(&path, &keep).is_ok();
                        eprintln!("cam-develop: {}: {e}", path.display());
                        let note = if kept {
                            t!("tool_library.unreadable", path = path.display(), keep = keep.display(), e = e)
                        } else {
                            t!("tool_library.unreadable_lost", path = path.display(), e = e)
                        };
                        if let Ok(mut n) = LOAD_NOTE.lock() {
                            *n = Some(note);
                        }
                        // Not overwritten when no copy could be kept.
                        if !kept {
                            KEEP_FILE.store(true, std::sync::atomic::Ordering::Relaxed);
                            return Self::default();
                        }
                    }
                }
            }
        }
        if let Some(sc) = solidcraft_tools_path() {
            if sc.is_file() {
                if let Ok(lib) = Self::load_from_path(&sc) {
                    let _ = lib.save_user_file();
                    return lib;
                }
            }
        }
        let lib = Self::new_installation();
        let _ = lib.save_user_file();
        lib
    }

    /// Standard tools that are in the table once more, alike in all but their
    /// T number: only the one with the lowest number stays. Own tools stay,
    /// also those copied from a standard one. Returns how many went.
    pub fn drop_standard_doubles(&mut self) -> usize {
        let before = self.tools.len();
        self.tools.sort_by_key(|t| t.number);
        let mut kept: Vec<LibraryTool> = Vec::with_capacity(before);
        for t in std::mem::take(&mut self.tools) {
            let alike = |k: &LibraryTool| LibraryTool { number: t.number, ..k.clone() } == t;
            if t.own || !kept.iter().any(alike) {
                kept.push(t);
            }
        }
        self.tools = kept;
        before - self.tools.len()
    }

    /// 2027-01-01: tables filled by earlier versions held standard tools
    /// twice. The table as it was is kept beside it (`.with-doubles`); where
    /// that is not possible the table stays as it is.
    fn tidy_user_file(&mut self, path: &Path) {
        let mut tidy = self.clone();
        let n = tidy.drop_standard_doubles();
        if n == 0 || cfg!(test) {
            return;
        }
        let keep = path.with_extension("json.with-doubles");
        if let Err(e) = fs::copy(path, &keep) {
            eprintln!("cam-develop: {}: {e}", keep.display());
            return;
        }
        *self = tidy;
        if let Err(e) = self.save_user_file() {
            eprintln!("cam-develop: {e}");
        }
        if let Ok(mut note) = LOAD_NOTE.lock() {
            *note = Some(t!("tool_library.doubles_dropped", n = n, keep = keep.display()));
        }
    }

    /// The table of a new installation: the standard table when it is in the
    /// data folder already, else the built-in one until it is downloaded
    /// ([`Self::take_standard`]).
    fn new_installation() -> Self {
        let mut lib = Self::default();
        if let Some(p) = crate::app::appdata::standard_table().filter(|p| p.is_file()) {
            if let Err(e) = lib.take_standard(&p) {
                eprintln!("cam-develop: {e}");
            }
        }
        lib
    }

    /// Tools (names too) and holders are still the built-in ones.
    fn is_built_in(&self) -> bool {
        let mut built_in = default_catalog();
        built_in.sort_by_key(|t| t.number);
        let mut tools = self.tools.clone();
        tools.sort_by_key(|t| t.number);
        self.holders.is_empty() && self.default_holder.is_empty() && tools == built_in
    }

    /// Takes tools, holders and the default holder of the standard table at
    /// `path` (`appdata/standard/cam_tools.json`, from GitHub) into a table
    /// still as built in; one the user changed stays as it is (`None`). The
    /// machine and the materials stay. Returns the numbers of tools and
    /// holders.
    pub fn take_standard(&mut self, path: &Path) -> Result<Option<(usize, usize)>, String> {
        if !self.is_built_in() {
            return Ok(None);
        }
        let bytes = fs::read(path).map_err(|e| t!("tool_library.read_error", path = path.display(), e = e))?;
        let std: StandardTable =
            serde_json::from_slice(&bytes).map_err(|e| format!("parse {}: {e}", path.display()))?;
        if std.tools.is_empty() {
            return Err(t!("tool_library.tools_json_data_missing").into());
        }
        self.tools = std.tools;
        self.holders = std.holders;
        self.holders.retain(|h| crate::cam::tool::validate_holder_segments(&h.segments).is_ok());
        if self.holder(&std.default_holder).is_some() {
            self.default_holder = std.default_holder;
        }
        *self = std::mem::take(self).sanitize();
        Ok(Some((self.tools.len(), self.holders.len())))
    }

    pub fn save_user_file(&self) -> Result<(), String> {
        if KEEP_FILE.load(std::sync::atomic::Ordering::Relaxed) {
            return Err(t!("tool_library.not_overwritten").into());
        }
        // Tests never write the user's tool table (2026-12-06: a test saved
        // the built-in table over the real one). They use `save_to_path`.
        if cfg!(test) {
            return Ok(());
        }
        let path = tools_path().ok_or_else(|| t!("tool_library.no_data_dir").to_string())?;
        self.save_to_path(&path)
    }

    #[cfg(test)]
    pub fn import_fusion_tools_json(&mut self, path: &Path) -> Result<usize, String> {
        let file = FusionFile::read(path)?;
        Ok(self.import_tools(&file.tools).added)
    }

    /// Why `tool` would not be taken over (already there, invalid), if so.
    pub fn import_conflict(&self, tool: &LibraryTool) -> Option<String> {
        let same = |t: &LibraryTool| {
            if !tool.product_id.is_empty() || !t.product_id.is_empty() {
                t.product_id == tool.product_id && t.vendor == tool.vendor
            } else {
                t.name == tool.name && t.kind == tool.kind && t.diameter == tool.diameter
            }
        };
        // An own copy of it does not count.
        if let Some(t) = self.tools.iter().filter(|t| !t.own).find(|t| same(t)) {
            return Some(t!("tool_library.already_present", number = shown_number(t.number)));
        }
        let mut probe = tool.clone();
        probe.number = 1;
        probe.validate().err()
    }

    /// Free numbers of the tree „Standard“, which imports go to.
    pub fn free_slots(&self) -> usize {
        let parted = self.has_own();
        MAX_TOOLS.saturating_sub(self.tools.iter().filter(|t| !parted || t.of_catalog()).count())
    }

    pub fn has_own(&self) -> bool {
        self.tools.iter().any(|t| t.own)
    }

    /// With a tool of one's own the two trees count each for itself: the
    /// standard tools go to numbers from [`STANDARD_FROM`] on. Where they had
    /// made room for own ones (all of them from T101 on, say) they move down
    /// by whole tens to begin at the first ten again.
    fn part_trees(&mut self) {
        if !self.has_own() {
            return;
        }
        let lowest = self.tools.iter().filter(|t| t.of_catalog()).map(|t| t.number).min().unwrap_or(0);
        let parted = self.tools.iter().any(|t| t.of_catalog() && t.number > STANDARD_FROM);
        let down = if parted { 0 } else { lowest.saturating_sub(1) / 10 * 10 };
        self.tools.iter_mut().filter(|t| t.of_catalog() && t.number <= STANDARD_FROM).for_each(|t| t.number = t.number - down + STANDARD_FROM);
        self.tools.sort_by_key(|t| t.number);
    }

    /// Makes the standard tools `numbers` (those of a plan) own ones under
    /// the same numbers, so that the plan keeps its tools when the first own
    /// tool comes. Nothing once there is an own one.
    pub fn adopt(&mut self, numbers: &[u32]) -> usize {
        if self.has_own() {
            return 0;
        }
        let taken: Vec<LibraryTool> = self.tools.iter().filter(|t| t.of_catalog() && numbers.contains(&t.number)).map(|t| LibraryTool { own: true, available: true, ..t.clone() }).collect();
        let n = taken.len();
        if n > 0 {
            self.tools.iter_mut().filter(|t| t.of_catalog()).for_each(|t| t.number += STANDARD_FROM);
            self.tools.extend(taken);
            self.tools.sort_by_key(|t| t.number);
        }
        n
    }

    /// The own tool that was copied from standard tool `t`.
    pub fn own_twin(&self, t: &LibraryTool) -> Option<&LibraryTool> {
        self.tools.iter().find(|o| o.own && o.name == t.name && o.product_id == t.product_id && o.kind == t.kind && o.diameter == t.diameter)
    }

    /// Number for a new own tool: after the last one of its kind and work
    /// material, a new group from the next ten on; else the first free one.
    /// The first own tool is T1. `kept`: numbers not to use.
    pub fn free_own(&self, kind: ToolKind, engraving: bool, work: ToolWork, kept: &[u32]) -> Option<u32> {
        let parted = self.has_own();
        let free = |n: &u32| (1..=MAX_TOOL_NUMBER).contains(n) && !kept.contains(n) && !self.tools.iter().any(|t| t.number == *n && (parted || !t.of_catalog()));
        let last = |f: &dyn Fn(&LibraryTool) -> bool| self.tools.iter().filter(|t| t.own && f(t)).map(|t| t.number).max();
        let like = |t: &LibraryTool| t.kind == kind && t.is_engraving_point() == engraving;
        let after = last(&|t| like(t) && t.work_material() == work).or_else(|| last(&like)).map(|n| n + 1);
        let group = last(&|_| true).map_or(1, |n| n.div_ceil(10) * 10 + 1);
        after.filter(free).or(Some(group).filter(free)).or_else(|| (1..=MAX_TOOL_NUMBER).find(free))
    }

    /// Adds `tools` under free numbers; never replaces a tool. Everything not
    /// taken over is listed with its reason.
    pub fn import_tools(&mut self, tools: &[LibraryTool]) -> ImportReport {
        let mut report = ImportReport::default();
        for tool in tools {
            let mut tool = LibraryTool { own: false, available: true, ..tool.clone() };
            let refused = self.import_conflict(&tool).or_else(|| {
                if self.free_slots() == 0 {
                    return Some(t!("tool_library.library_full", n = MAX_TOOLS));
                }
                tool.number = shown_number(tool.number);
                let base = if self.has_own() { STANDARD_FROM } else { 0 };
                if self.find(base + tool.number).is_none() && validate_number(tool.number).is_ok() {
                    tool.number += base;
                } else {
                    match free_number(&self.tools, tool.kind, base) {
                        Some(n) => tool.number = n,
                        None => return Some(t!("tool_library.no_free_number").into()),
                    }
                }
                None
            });
            let name = tool.name.clone();
            match refused.map_or_else(|| self.upsert(tool), Err) {
                Ok(()) => report.added += 1,
                Err(why) => report.refused.push((name, why)),
            }
        }
        report
    }

    /// Numbers of the tools the Auto-Plan takes: the own ones that are there.
    /// `None`: no own tool yet — it takes the whole table.
    pub fn numbers_at_hand(&self) -> Option<std::collections::HashSet<u32>> {
        let own = || self.tools.iter().filter(|t| t.own);
        own().next()?;
        Some(own().filter(|t| t.available).map(|t| t.number).collect())
    }

    /// Copies tool `number` to the user's own ones, under a free number,
    /// which is returned.
    pub fn copy_to_own(&mut self, number: u32) -> Result<u32, String> {
        let mut tool = self.find(number).cloned().ok_or_else(|| t!("tool_table.bad_number").to_string())?;
        if tool.kind == ToolKind::PlasmaTorch {
            return Err(t!("tool_table.torch_not_copied").into());
        }
        (tool.own, tool.available) = (true, true);
        tool.number = self.free_own(tool.kind, tool.is_engraving_point(), tool.work_material(), &[]).ok_or_else(|| t!("tool_library.no_free_number").to_string())?;
        let n = tool.number;
        self.put(tool, None)?;
        Ok(n)
    }

    /// Puts `tool` into the table in place of number `was` (`None`: a new
    /// one). Never in place of another tool of its tree.
    pub fn put(&mut self, tool: LibraryTool, was: Option<u32>) -> Result<(), String> {
        tool.validate()?;
        let n = tool.number;
        let mut next = self.clone();
        if tool.own && !next.has_own() {
            next.tools.iter_mut().filter(|t| t.of_catalog()).for_each(|t| t.number += STANDARD_FROM);
        }
        if let Some(w) = was.filter(|w| *w != n) {
            next.tools.retain(|t| t.number != w);
        }
        if was != Some(n) && next.find(n).is_some() {
            return Err(t!("tool_table.number_taken", n = shown_number(n)));
        }
        next.upsert(tool)?;
        *self = next;
        Ok(())
    }
}

/// The T number as the user reads it: both trees count from T1.
pub fn shown_number(number: u32) -> u32 {
    if number > STANDARD_FROM { number - STANDARD_FROM } else { number }
}

pub fn validate_number(number: u32) -> Result<(), String> {
    if !(1..=MAX_TOOL_NUMBER).contains(&number) {
        return Err(t!("tool_library.number_range").into());
    }
    Ok(())
}

pub fn validate_diameter(diameter: f64) -> Result<(), String> {
    if !(0.1..=200.0).contains(&diameter) {
        return Err(t!("tool_library.diameter_range").into());
    }
    Ok(())
}

/// Free number of a standard tool: in the block of `kind`, else anywhere,
/// `base` above the one shown.
fn free_number(tools: &[LibraryTool], kind: ToolKind, base: u32) -> Option<u32> {
    let (lo, hi) = kind.number_block();
    (lo..=hi.min(MAX_TOOL_NUMBER))
        .chain(1..=MAX_TOOL_NUMBER)
        .map(|n| base + n)
        .find(|n| tools.iter().all(|t| t.number != *n))
}

/// Result of [`ToolLibrary::import_tools`].
#[derive(Clone, Debug, Default)]
pub struct ImportReport {
    pub added: usize,
    /// (tool, reason)
    pub refused: Vec<(String, String)>,
}

/// Tools of a Fusion library file, before choosing what to import.
#[derive(Clone, Debug, Default)]
pub struct FusionFile {
    pub tools: Vec<LibraryTool>,
    /// Entries that cannot be read as a tool: reason → count (holders excluded).
    pub unreadable: std::collections::BTreeMap<String, usize>,
    pub holders: usize,
}

impl FusionFile {
    pub fn read(path: &Path) -> Result<Self, String> {
        let bytes = fs::read(path).map_err(|e| t!("tool_library.read_error", path = path.display(), e = e))?;
        let root: Value =
            serde_json::from_slice(&bytes).map_err(|e| format!("parse {}: {e}", path.display()))?;
        let data = root
            .get("data")
            .and_then(|v| v.as_array())
            .ok_or_else(|| t!("tool_library.tools_json_data_missing").to_string())?;
        let mut out = Self::default();
        for item in data {
            let typ = item.get("type").and_then(|v| v.as_str()).unwrap_or(t!("tool_library.no_type"));
            if typ == "holder" {
                out.holders += 1;
            } else if let Some(t) = fusion_tool_from_json(item) {
                out.tools.push(t);
            } else {
                let why = if fusion_unit(item).is_none() {
                    t!("tool_library.unknown_unit").to_string()
                } else if !FUSION_TYPES.contains(&typ.to_ascii_lowercase().as_str()) {
                    t!("tool_library.type_unsupported", typ = typ)
                } else {
                    t!("tool_library.type_without_sizes", typ = typ)
                };
                *out.unreadable.entry(why).or_default() += 1;
            }
        }
        Ok(out)
    }
}

/// Fusion tool types [`fusion_tool_from_json`] understands.
const FUSION_TYPES: [&str; 7] = [
    "flat end mill",
    "ball end mill",
    "bull nose end mill",
    "chamfer mill",
    "tapered mill",
    "drill",
    "thread mill",
];

fn migrate_library_json(value: Value) -> ToolLibrary {
    if value.get("materials").is_some() {
        if let Ok(lib) = serde_json::from_value::<ToolLibrary>(value.clone()) {
            return lib;
        }
    }
    let mut lib = ToolLibrary::default();
    lib.tools.clear();
    if let Some(arr) = value.get("tools").and_then(|t| t.as_array()) {
        for t in arr {
            let number = t.get("number").and_then(|v| v.as_u64()).unwrap_or(0) as u32;
            let name = t
                .get("name")
                .and_then(|v| v.as_str())
                .unwrap_or("Tool")
                .to_string();
            let kind = t
                .get("kind")
                .and_then(|v| v.as_str())
                .and_then(ToolKind::parse)
                .unwrap_or(ToolKind::EndMill);
            let diameter = t.get("diameter").and_then(|v| v.as_f64()).unwrap_or(6.0);
            let corner_radius = t
                .get("corner_radius")
                .and_then(|v| v.as_f64())
                .unwrap_or(0.0);
            let kind = kind.normalize(corner_radius);
            let flutes = assumed_endmill_flutes(diameter);
            let flute_length = diameter * 3.0;
            let entry = LibraryTool {
                number,
                name,
                kind,
                diameter,
                corner_radius,
                flutes,
                flute_length,
                overall_length: flute_length + 20.0,
                helix_angle_deg: 30.0,
                tip_angle_deg: 0.0,
                tip_diameter: 0.0,
                thread_pitch: 0.0,
                thread_rows: 1,
                tool_material: String::new(),
                vendor: String::new(),
                description: String::new(),
                product_id: String::new(),
                product_link: String::new(),
                vendor_cuts: None,
                cuts: None,
                shoulder_length: 0.0,
                shoulder_diameter: 0.0,
                center_cutting: false,
                entry_limits: Default::default(),
                holder: String::new(),
                stickout: 0.0,
                shank_diameter: 0.0,
                spindle_rpm: 0.0,
                pilot_length: 0.0,
                no_pilot: false,
                engraving: None,
                own: false,
                available: true,
                work: None,
            };
            if entry.validate().is_ok() {
                lib.tools.push(entry);
            }
        }
    }
    if lib.tools.is_empty() {
        lib.tools = default_catalog();
    }
    lib
}

/// Factor unit → mm and cutting speed → m/min of a Fusion entry. Missing = mm;
/// an unknown unit is not guessed.
fn fusion_unit(item: &Value) -> Option<(f64, f64)> {
    let Some(u) = item.get("unit") else {
        return Some((1.0, 1.0));
    };
    match u.as_str()?.to_ascii_lowercase().as_str() {
        "millimeters" => Some((1.0, 1.0)),
        // in → mm, in/min → mm/min; cutting speed ft/min → m/min.
        "inches" => Some((25.4, 0.3048)),
        _ => None,
    }
}

fn fusion_holder_from_json(item: &Value) -> Option<LibraryHolder> {
    let (mm, _) = fusion_unit(item)?;
    let name = item.get("description")?.as_str()?.trim().to_string();
    let segments = item
        .get("segments")?
        .as_array()?
        .iter()
        .map(|s| {
            let v = |k: &str| s.get(k).and_then(|v| v.as_f64()).map(|v| v * mm);
            Some(crate::cam::tool::HolderSegment {
                height: v("height")?,
                lower_diameter: v("lower-diameter")?,
                upper_diameter: v("upper-diameter")?,
            })
        })
        .collect::<Option<Vec<_>>>()?;
    crate::cam::tool::validate_holder_segments(&segments).ok()?;
    (!name.is_empty()).then_some(LibraryHolder { name, segments })
}

fn fusion_tool_from_json(item: &Value) -> Option<LibraryTool> {
    let typ = item.get("type")?.as_str()?.to_ascii_lowercase();
    let geom = item.get("geometry")?;
    // Lengths and feeds follow the tool's own unit; internally everything is mm.
    let (mm, vc_m_min) = fusion_unit(item)?;
    let len = |key: &str| geom.get(key).and_then(|v| v.as_f64()).map(|v| v * mm);
    let diameter = len("DC")?;
    let flutes = geom.get("NOF").and_then(|v| v.as_u64()).unwrap_or(2) as u32;
    let flute_length = len("LCF").unwrap_or(diameter * 3.0);
    let overall_length = len("OAL").unwrap_or(flute_length + 20.0);
    let mut corner_radius = len("RE").unwrap_or(0.0);
    // M45: l3 (from the tip) and the neck diameter of relieved tools.
    let shoulder_length = len("shoulder-length").unwrap_or(0.0);
    let shoulder_diameter = len("shoulder-diameter").unwrap_or(0.0);
    let shank_diameter = len("SFDM").unwrap_or(0.0);
    let tip_angle = geom.get("TA").and_then(|v| v.as_f64()).unwrap_or(0.0);

    let (kind, tip_angle_deg) = match typ.as_str() {
        "flat end mill" => {
            if corner_radius > 1e-6 {
                (ToolKind::BullNose, 0.0)
            } else {
                (ToolKind::EndMill, 0.0)
            }
        }
        "ball end mill" => {
            corner_radius = diameter * 0.5;
            (ToolKind::BallMill, 0.0)
        }
        // Without its corner radius the shape is unknown: not guessed.
        "bull nose end mill" if corner_radius <= 1e-6 => return None,
        // Full radius (catalogues round it, e.g. Ø24.9999 r12.5001): a ball.
        "bull nose end mill" if (corner_radius - diameter * 0.5).abs() < 1e-3 => {
            corner_radius = diameter * 0.5;
            (ToolKind::BallMill, 0.0)
        }
        "bull nose end mill" => (ToolKind::BullNose, 0.0),
        "chamfer mill" => (
            ToolKind::ChamferMill,
            if tip_angle > 0.0 {
                tip_angle * 2.0
            } else {
                90.0
            },
        ),
        "tapered mill" => (ToolKind::TaperMill, tip_angle),
        // SIG = point angle.
        "drill" => (
            ToolKind::Drill,
            geom.get("SIG").and_then(|v| v.as_f64()).unwrap_or(118.0),
        ),
        "thread mill" => (ToolKind::ThreadMill, 0.0),
        "reamer" => (ToolKind::Reamer, 0.0),
        "tap right hand" | "tap" => (ToolKind::Tap, 0.0),
        _ => return None,
    };

    let description = item
        .get("description")
        .and_then(|v| v.as_str())
        .or_else(|| {
            item.pointer("/expressions/tool_description")
                .and_then(|v| v.as_str())
        })
        .unwrap_or("")
        .to_string();
    let product_id = item
        .get("product-id")
        .and_then(|v| v.as_str())
        .unwrap_or("")
        .to_string();
    let product_link = item
        .get("product-link")
        .and_then(|v| v.as_str())
        .unwrap_or("")
        .to_string();
    let vendor = item
        .get("vendor")
        .and_then(|v| v.as_str())
        .unwrap_or("")
        .to_string();
    let tool_material = item
        .get("BMC")
        .and_then(|v| v.as_str())
        .unwrap_or("")
        .to_string();
    let name = if description.is_empty() {
        format!("{} Ø{}", kind.short_label(), trim_float(diameter))
    } else {
        // Library names are limited to 128 bytes.
        let mut end = description.len().min(128);
        while !description.is_char_boundary(end) {
            end -= 1;
        }
        description[..end].trim().to_string()
    };

    let vendor_cuts = item
        .pointer("/start-values/presets")
        .and_then(|v| v.as_array())
        .and_then(|a| a.first())
        .map(|p| {
            let hint = p
                .pointer("/material/query")
                .and_then(|v| v.as_str())
                .or_else(|| p.get("name").and_then(|v| v.as_str()))
                .unwrap_or("")
                .to_string();
            VendorCuts {
                material_hint: hint,
                vc: p.get("v_c").and_then(|v| v.as_f64()).unwrap_or(0.0) * vc_m_min,
                fz: p.get("f_z").and_then(|v| v.as_f64()).unwrap_or(0.0) * mm,
                n: p.get("n").and_then(|v| v.as_f64()).unwrap_or(0.0),
                vf: p.get("v_f").and_then(|v| v.as_f64()).unwrap_or(0.0) * mm,
                vf_plunge: p.get("v_f_plunge").and_then(|v| v.as_f64()).unwrap_or(0.0) * mm,
                vf_ramp: p.get("v_f_ramp").and_then(|v| v.as_f64()).unwrap_or(0.0) * mm,
                ramp_angle_deg: p.get("ramp-angle").and_then(|v| v.as_f64()).unwrap_or(0.0),
            }
        });

    // Cutting data for one material only: meant for it.
    let presets: Vec<Option<ToolWork>> = item
        .pointer("/start-values/presets")
        .and_then(|v| v.as_array())
        .into_iter()
        .flatten()
        .filter_map(|p| p.pointer("/material/query").and_then(|v| v.as_str()).filter(|q| !q.is_empty()).or_else(|| p.get("name").and_then(|v| v.as_str())))
        .map(ToolWork::named_in)
        .collect();
    let work = ToolWork::named_in(&name)
        .or_else(|| ToolWork::named_in(&description))
        .or_else(|| presets.first().copied().flatten().filter(|w| presets.iter().all(|p| *p == Some(*w))));

    let number = item
        .pointer("/post-process/number")
        .and_then(|v| v.as_u64())
        .map(|n| n as u32)
        .filter(|&n| (1..=199).contains(&n))
        .unwrap_or_else(|| kind.number_block().0);

    Some(LibraryTool {
        number,
        name,
        kind,
        diameter,
        corner_radius,
        flutes: flutes.max(1),
        flute_length,
        overall_length,
        helix_angle_deg: 30.0,
        tip_angle_deg,
        tip_diameter: len("tip-diameter").unwrap_or(0.0).max(0.0),
        // Fusion thread mill: its pitch (multi-form); single profile unknown.
        thread_pitch: len("thread-pitch").unwrap_or(0.0).max(0.0),
        thread_rows: 1,
        tool_material,
        vendor,
        description,
        product_id,
        product_link,
        vendor_cuts,
        cuts: None,
        shoulder_length,
        shoulder_diameter,
        // M57: catalogue JSON has no centre-cutting flag → unknown (set in the table).
        center_cutting: false,
        entry_limits: Default::default(),
        holder: String::new(),
        // Clamping is the user's: catalogue LB is no reliable stickout.
        stickout: 0.0,
        shank_diameter,
        spindle_rpm: 0.0,
        pilot_length: 0.0,
        no_pilot: false,
        engraving: None,
        own: false,
        available: true,
        work,
    })
}

fn rpm_from_vc(vc_m_min: f64, diameter_mm: f64) -> f64 {
    let d = diameter_mm.max(0.5);
    let vc = vc_m_min.max(1.0);
    ((vc * 1000.0) / (std::f64::consts::PI * d)).clamp(100.0, 60_000.0)
}

fn feed_from_fz(fz_mm: f64, flutes: u32, rpm: f64) -> f64 {
    let z = flutes.max(1) as f64;
    (fz_mm.max(0.001) * z * rpm.max(100.0)).clamp(1.0, 20_000.0)
}

fn feed_from_f_rev(f_mm_rev: f64, rpm: f64) -> f64 {
    (f_mm_rev.max(0.001) * rpm.max(100.0)).clamp(1.0, 5_000.0)
}

const FZ_TABLE_D: [f64; 9] = [1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 8.0, 10.0, 12.0];

/// fz over Ø (manufacturer table for hobby machines, 2021). Materials without a row of their own
/// take the course of the nearest group, scaled to their fz at Ø6:
/// copper and composites like wrought aluminium, steel, stainless, cast
/// iron, heat-resistant, titanium and hardened like cast aluminium (the
/// flattest course) — an assumption.
fn table_fz_row(material: Material) -> [f64; 9] {
    match material.group() {
        MaterialGroup::AluCast
        | MaterialGroup::Steel
        | MaterialGroup::Stainless
        | MaterialGroup::CastIron
        | MaterialGroup::Hrsa
        | MaterialGroup::Titanium
        | MaterialGroup::Hardened => [
            0.010, 0.010, 0.010, 0.015, 0.015, 0.025, 0.030, 0.038, 0.050,
        ],
        MaterialGroup::AluWrought | MaterialGroup::Copper | MaterialGroup::Composite => [
            0.010, 0.020, 0.025, 0.050, 0.050, 0.050, 0.064, 0.080, 0.100,
        ],
        MaterialGroup::Wood => [
            0.025, 0.030, 0.035, 0.060, 0.070, 0.090, 0.100, 0.110, 0.160,
        ],
        MaterialGroup::Plastic => [
            0.025, 0.030, 0.035, 0.045, 0.065, 0.090, 0.100, 0.200, 0.300,
        ],
    }
}

fn fz_for_diameter(mat: &MaterialProfile, material: Material, diameter_mm: f64) -> f64 {
    let row = table_fz_row(material);
    let at_d = interpolate_fz(&FZ_TABLE_D, &row, diameter_mm);
    let at_6 = row[5];
    let scale = if at_6 > 1e-9 { mat.fz / at_6 } else { 1.0 };
    (at_d * scale).clamp(0.005, 0.60)
}

fn interpolate_fz(xs: &[f64; 9], ys: &[f64; 9], x: f64) -> f64 {
    let x = x.clamp(xs[0], xs[8]);
    for i in 0..8 {
        if x <= xs[i + 1] {
            let t = (x - xs[i]) / (xs[i + 1] - xs[i]);
            return ys[i] + t * (ys[i + 1] - ys[i]);
        }
    }
    ys[8]
}

fn assumed_endmill_flutes(diameter_mm: f64) -> u32 {
    if diameter_mm < 4.0 { 2 } else { 3 }
}

fn ap_series_scale(machine: MachineClass, material: Material) -> f64 {
    let non_ferrous = material.group().non_ferrous();
    match (machine, non_ferrous) {
        (MachineClass::Hobby, _) => 1.0,
        (MachineClass::Industry, true) => 6.0,
        (MachineClass::Industry, false) => 2.0,
    }
}

fn cut_values(
    stepdown: f64,
    stepover: f64,
    feed: f64,
    plunge: f64,
    rpm: f64,
    trochoidal_feed: f64,
) -> CutValues {
    CutValues {
        stepdown: stepdown.clamp(0.05, 50.0),
        stepover: stepover.clamp(0.05, 100.0),
        feed: feed.clamp(1.0, 20_000.0),
        plunge: plunge.clamp(1.0, 5_000.0),
        spindle_rpm: rpm.clamp(100.0, 60_000.0),
        trochoidal_feed: trochoidal_feed.clamp(0.0, 20_000.0),
    }
}

/// Fixed speed of the tool (None: from vc).
fn fixed_rpm(tool: &LibraryTool) -> Option<f64> {
    (tool.spindle_rpm > 100.0).then_some(tool.spindle_rpm)
}

fn mill_cuts(tool: &LibraryTool, machine: &MachineProfile, mat: &MaterialProfile) -> CutValues {
    let d = tool.diameter.clamp(1.0, 25.0);
    let material = Material::parse(&mat.id).unwrap_or(Material::Aluminum);
    let mut rpm = rpm_from_vc(mat.vc, d);
    rpm = fixed_rpm(tool).unwrap_or(rpm);
    rpm = machine.clamp_rpm(rpm);
    let z = tool.flutes.max(1);
    let fz = fz_for_diameter(mat, material, d);
    let feed = feed_from_fz(fz, z, rpm);
    let ap = (mat.ap_frac * ap_series_scale(machine.class(), material) * d).clamp(0.05, 12.0);
    let ae = (mat.ae_frac * d).clamp(0.05, 16.0);
    let plunge_hi = feed.min(2_000.0).max(1.0);
    let plunge = (feed * 0.25).clamp(40.0_f64.min(plunge_hi), plunge_hi);
    let troch = (feed * 1.25).clamp(1.0, 20_000.0);
    cut_values(ap, ae, feed, plunge, rpm, troch)
}

fn drill_cuts(
    tool: &LibraryTool,
    machine: &MachineProfile,
    mat: &MaterialProfile,
    center: bool,
) -> CutValues {
    let d = tool.diameter.clamp(0.8, 25.0);
    // Horn start values are for industrial machines: − 25 % on a gantry
    // machine (hobby machine table: lower vc up to 25 % for roughing).
    let industrial = Material::parse(&mat.id).is_some_and(|m| m.data().drill_industrial);
    let hobby = if industrial && machine.class() == MachineClass::Hobby { crate::cam::work_material::HOBBY_DRILL_SHARE } else { 1.0 };
    let vc = mat.vc_drill * hobby * if center { 0.85 } else { 1.0 };
    // A centre drill's speed by the widest it cuts, its feed by the pilot.
    let wide = tool.centre_form().map_or(d, |c| c.1.clamp(0.8, 40.0));
    let mut rpm = rpm_from_vc(vc, wide);
    rpm = fixed_rpm(tool).unwrap_or(rpm);
    rpm = machine.clamp_rpm(rpm);
    let f_rev = (mat.f_rev * (d / 6.0).powf(0.2).clamp(0.6, 1.3)).clamp(0.01, 0.35);
    let feed = feed_from_f_rev(f_rev, rpm);
    let peck = (mat.peck_frac * d).clamp(0.15, if center { 2.0 } else { 8.0 });
    cut_values(peck, d, feed, feed, rpm, 0.0)
}

/// Reiben from the drilling start values of the material (assumption,
/// common rule of the reamer makers): about 40 % of the drilling speed,
/// 2.5 × its feed per revolution; no pecking.
fn reamer_cuts(tool: &LibraryTool, machine: &MachineProfile, mat: &MaterialProfile) -> CutValues {
    let d = tool.diameter.clamp(0.8, 40.0);
    let vc = mat.vc_drill * crate::cam::reaming::VC_SHARE_OF_DRILL;
    let rpm = machine.clamp_rpm(fixed_rpm(tool).unwrap_or(rpm_from_vc(vc, d)));
    let f_rev = (mat.f_rev * crate::cam::reaming::F_REV_FACTOR * (d / 6.0).powf(0.2).clamp(0.6, 1.3)).clamp(0.03, 0.8);
    let feed = feed_from_f_rev(f_rev, rpm);
    cut_values(0.0, 0.0, feed, feed, rpm, 0.0)
}

/// Gewindebohren: speed from the tap's cutting speed, feed = rpm × pitch.
fn tap_cuts(tool: &LibraryTool, machine: &MachineProfile) -> CutValues {
    let rpm = machine.clamp_rpm(fixed_rpm(tool).unwrap_or(crate::cam::tapping::start_rpm(tool.diameter, 0.0, 0.0)));
    let feed = rpm * tool.thread_pitch.max(0.0);
    cut_values(0.0, 0.0, feed, feed, rpm, 0.0)
}

fn default_material(m: Material) -> MaterialProfile {
    let d = m.data();
    let (ap_frac, ae_frac) = d.group.ap_ae_frac();
    MaterialProfile {
        id: d.id.into(),
        label: d.label.into(),
        vc: d.vc,
        fz: d.fz6,
        ap_frac,
        ae_frac,
        vc_drill: d.vc_drill,
        f_rev: d.f_rev,
        peck_frac: d.group.peck_frac(),
    }
}

fn default_materials() -> Vec<MaterialProfile> {
    Material::ALL.iter().map(|m| default_material(*m)).collect()
}

/// Marks the laser head's tool for engraving (beside the one for cutting).
pub const LASER_ENGRAVER: &str = "cambene-laser-engraving";

/// The plasma torch of a plasma machine: Ø = kerf, long enough for any
/// plate (it only stands for the arc).
pub fn plasma_torch(number: u32, kerf: f64) -> LibraryTool {
    LibraryTool {
        name: t!("tool.kind.plasma_torch").into(),
        kind: ToolKind::PlasmaTorch,
        flutes: 1,
        flute_length: 80.0,
        overall_length: 150.0,
        tool_material: String::new(),
        ..mill_tool(number, kerf)
    }
}

fn mill_tool(number: u32, diameter: f64) -> LibraryTool {
    let flutes = assumed_endmill_flutes(diameter);
    let flute_length = diameter * (if diameter < 5.0 { 4.0 } else { 3.5 });
    LibraryTool {
        number,
        name: t!("tool_library.default_end_mill", d = trim_float(diameter)),
        kind: ToolKind::EndMill,
        diameter,
        corner_radius: 0.0,
        flutes,
        flute_length,
        overall_length: flute_length + 28.0,
        helix_angle_deg: 30.0,
        tip_angle_deg: 0.0,
        tip_diameter: 0.0,
        thread_pitch: 0.0,
        thread_rows: 1,
        tool_material: "carbide".into(),
        vendor: String::new(),
        description: String::new(),
        product_id: String::new(),
        product_link: String::new(),
        vendor_cuts: None,
        cuts: None,
        shoulder_length: 0.0,
        shoulder_diameter: 0.0,
        center_cutting: false,
        entry_limits: Default::default(),
        holder: String::new(),
        stickout: 0.0,
        shank_diameter: 0.0,
        spindle_rpm: 0.0,
        pilot_length: 0.0,
        no_pilot: false,
        engraving: None,
        own: false,
        available: true,
        work: None,
    }
}

/// Ball mill of the default table (finishing of 3D surfaces and turned
/// profiles): as the end mill of its Ø, the corner radius half of it.
fn ball_tool(number: u32, diameter: f64) -> LibraryTool {
    LibraryTool {
        name: t!("tool_library.default_ball_mill", d = trim_float(diameter)),
        kind: ToolKind::BallMill,
        corner_radius: 0.5 * diameter,
        flutes: 2,
        center_cutting: true,
        ..mill_tool(number, diameter)
    }
}

fn drill_tool(number: u32, name: &str, diameter: f64, kind: ToolKind) -> LibraryTool {
    LibraryTool {
        number,
        name: name.into(),
        kind,
        diameter,
        corner_radius: 0.0,
        flutes: 2,
        flute_length: diameter * 5.0,
        overall_length: diameter * 8.0 + 20.0,
        helix_angle_deg: 30.0,
        tip_angle_deg: if matches!(kind, ToolKind::CenterDrill) {
            90.0
        } else {
            118.0
        },
        tip_diameter: 0.0,
        thread_pitch: 0.0,
        thread_rows: 1,
        tool_material: "hss".into(),
        vendor: String::new(),
        description: String::new(),
        product_id: String::new(),
        product_link: String::new(),
        vendor_cuts: None,
        cuts: None,
        shoulder_length: 0.0,
        shoulder_diameter: 0.0,
        center_cutting: false,
        entry_limits: Default::default(),
        holder: String::new(),
        stickout: 0.0,
        shank_diameter: 0.0,
        spindle_rpm: 0.0,
        pilot_length: 0.0,
        no_pilot: false,
        engraving: None,
        own: false,
        available: true,
        work: None,
    }
}

fn default_catalog() -> Vec<LibraryTool> {
    vec![
        mill_tool(1, 6.0),
        mill_tool(3, 3.0),
        mill_tool(7, 4.0),
        mill_tool(8, 5.0),
        mill_tool(9, 7.0),
        mill_tool(10, 8.0),
        mill_tool(11, 12.0),
        ball_tool(12, 6.0),
        drill_tool(2, &t!("tool_library.default_drill", d = 6), 6.0, ToolKind::Drill),
        drill_tool(4, &t!("tool_library.default_drill", d = 8), 8.0, ToolKind::Drill),
        drill_tool(5, &t!("tool_library.default_drill", d = 12), 12.0, ToolKind::Drill),
        drill_tool(6, &t!("tool_library.default_center_drill", d = 3), 3.0, ToolKind::CenterDrill),
    ]
}

#[cfg(test)]
mod data_dir_tests {
    use super::*;

    /// eframe needs the settings file, not the folder: with the folder it
    /// silently neither loads nor saves (settings were lost that way).
    #[test]
    fn settings_file_is_app_ron_in_the_data_folder() {
        let (Some(dir), Some(file)) = (data_dir(), settings_file()) else { return };
        assert_eq!(file, dir.join("app.ron"));
    }

    /// Everything of the folder of the earlier name is there under the new
    /// one after the first start, and later starts leave it alone.
    #[test]
    fn data_folder_of_the_earlier_name_is_taken_over_once() {
        let tmp = tempfile::tempdir().unwrap();
        let root = tmp.path();
        let (old, new) = (root.join("cam-develop"), root.join("cambene"));
        assert_eq!(data_dir_in(root), new, "first start ever");
        assert!(rename_data_dir(root).unwrap().is_none() && !new.exists());

        for (name, text) in
            [(TOOLS_FILE, "my tools"), ("app.ron", "my window"), ("posts/own.js", "post"), ("setups/a/b.json", "setup"), ("tools/.installed.json", "{}"), ("running/1.lock", "")]
        {
            let p = old.join(name);
            fs::create_dir_all(p.parent().unwrap()).unwrap();
            fs::write(p, text).unwrap();
        }
        assert_eq!(data_dir_in(root), old, "in use until it is taken over");
        assert_eq!(rename_data_dir(root).unwrap(), Some(new.clone()));
        assert_eq!(data_dir_in(root), new);
        for (name, text) in
            [(TOOLS_FILE, "my tools"), ("app.ron", "my window"), ("posts/own.js", "post"), ("setups/a/b.json", "setup"), ("tools/.installed.json", "{}")]
        {
            assert_eq!(fs::read_to_string(new.join(name)).unwrap(), text, "{name}");
            assert_eq!(fs::read_to_string(old.join(name)).unwrap(), text, "the old folder stays: {name}");
        }
        assert!(!new.join("running").exists());

        fs::write(new.join(TOOLS_FILE), "newer tools").unwrap();
        assert!(rename_data_dir(root).unwrap().is_none());
        assert_eq!(fs::read_to_string(new.join(TOOLS_FILE)).unwrap(), "newer tools");
        let left: Vec<_> = fs::read_dir(root).unwrap().map(|e| e.unwrap().file_name()).collect();
        assert_eq!(left.len(), 2, "no part folder left: {left:?}");
    }

    /// A folder that cannot be copied stays in use.
    #[test]
    fn a_data_folder_that_cannot_be_taken_over_stays_in_use() {
        let tmp = tempfile::tempdir().unwrap();
        let old = tmp.path().join("cam-develop");
        let mut deep = old.clone();
        for _ in 0..20 {
            deep.push("d");
        }
        fs::create_dir_all(&deep).unwrap();
        fs::write(old.join(TOOLS_FILE), "my tools").unwrap();
        assert!(rename_data_dir(tmp.path()).is_err());
        assert_eq!(data_dir_in(tmp.path()), old);
        assert_eq!(fs::read_dir(tmp.path()).unwrap().count(), 1);
        assert_eq!(fs::read_to_string(old.join(TOOLS_FILE)).unwrap(), "my tools");
    }

    /// App data in ~/.config/cambene; the earlier ~/.local/share folder
    /// is taken over once, files already there are kept.
    #[test]
    fn data_dir_is_the_config_folder_and_old_files_move_over_once() {
        if cfg!(windows) || cfg!(target_os = "macos") {
            return;
        }
        let base = std::env::temp_dir().join(format!("cam_data_dir_{}", std::process::id()));
        let (data, config) = (base.join("share"), base.join("config"));
        let saved = (std::env::var_os("XDG_DATA_HOME"), std::env::var_os("XDG_CONFIG_HOME"));
        // SAFETY: tests run with --test-threads=1 in this project.
        unsafe {
            std::env::set_var("XDG_DATA_HOME", &data);
            std::env::set_var("XDG_CONFIG_HOME", &config);
        }
        let old = data.join("cam-develop");
        fs::create_dir_all(&old).unwrap();
        fs::write(old.join(TOOLS_FILE), "old tools").unwrap();
        fs::write(old.join("app.ron"), "old app").unwrap();
        assert_eq!(data_dir(), Some(config.join("cambene")));
        let copied = migrate_data_dir();
        assert_eq!(copied.len(), 2);
        assert_eq!(fs::read_to_string(config.join("cambene").join(TOOLS_FILE)).unwrap(), "old tools");
        // Second start: nothing overwritten.
        fs::write(config.join("cambene").join("app.ron"), "new app").unwrap();
        assert!(migrate_data_dir().is_empty());
        assert_eq!(fs::read_to_string(config.join("cambene").join("app.ron")).unwrap(), "new app");
        unsafe {
            match saved.0 {
                Some(v) => std::env::set_var("XDG_DATA_HOME", v),
                None => std::env::remove_var("XDG_DATA_HOME"),
            }
            match saved.1 {
                Some(v) => std::env::set_var("XDG_CONFIG_HOME", v),
                None => std::env::remove_var("XDG_CONFIG_HOME"),
            }
        }
        let _ = fs::remove_dir_all(&base);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Former profiles: Industry → 100 % (industrial values), Hobby keeps its
    /// share (missing: 100 %); new ones are stored without a class.
    #[test]
    fn stiffness_replaces_the_machine_class() {
        let load = |v: serde_json::Value| -> MachineProfile { serde_json::from_value(v).unwrap() };
        let ind = load(serde_json::json!({"class": "industry", "hobby_power_pct": 60.0}));
        assert_eq!((ind.stiffness_pct, ind.class()), (100.0, MachineClass::Industry));
        let hob = load(serde_json::json!({"class": "hobby", "hobby_power_pct": 80.0}));
        assert_eq!((hob.stiffness_pct, hob.class()), (80.0, MachineClass::Hobby));
        assert_eq!(load(serde_json::json!({})).stiffness_pct, 100.0);
        let new = MachineProfile::default();
        assert_eq!((new.stiffness_pct, new.class()), (80.0, MachineClass::Hobby));
        let json = serde_json::to_value(&hob).unwrap();
        assert!(json.get("class").is_none() && json.get("hobby_power_pct").is_none(), "{json}");
        assert_eq!(load(json), hob);
    }


    /// The tool's own speed replaces the one from vc and stays within the
    /// machine range; the feed follows (fz × z × n).
    #[test]
    fn tool_speed_overrides_the_derived_speed() {
        let mut lib = ToolLibrary::default();
        lib.machine.spindle_rpm_min = 1_000.0;
        lib.machine.spindle_rpm_max = 20_000.0;
        let mut t = lib.find(1).unwrap().clone();
        t.spindle_rpm = 18_000.0;
        let machine = lib.derive_cuts(&t, Material::Aluminum);
        assert_eq!(machine.spindle_rpm, 18_000.0);
        t.spindle_rpm = 12_000.0;
        let own = lib.derive_cuts(&t, Material::Aluminum);
        assert_eq!(own.spindle_rpm, 12_000.0);
        assert!((own.feed / machine.feed - 12.0 / 18.0).abs() < 1e-6);
        t.spindle_rpm = 30_000.0;
        assert_eq!(lib.derive_cuts(&t, Material::Aluminum).spindle_rpm, 20_000.0);
    }

    /// Without a neck Ø the neck is as thick as the shank: a shank thinner
    /// than the cutter makes l3 usable, an equal one keeps l2.
    #[test]
    fn missing_neck_diameter_takes_the_shank() {
        let lib = ToolLibrary::default();
        let mut t = lib.find(1).unwrap().clone();
        t.diameter = 10.0;
        t.flute_length = 20.0;
        t.overall_length = 60.0;
        t.shoulder_length = 30.0;
        t.shoulder_diameter = 0.0;
        t.shank_diameter = 8.0;
        let spec = t.to_cutting_spec(&CutValues::default());
        assert_eq!(spec.neck_diameter, Some(8.0));
        assert_eq!(spec.usable_depth(), 30.0);
        t.shank_diameter = 10.0;
        assert_eq!(t.to_cutting_spec(&CutValues::default()).usable_depth(), 20.0);
        t.shoulder_diameter = 9.0;
        assert_eq!(t.to_cutting_spec(&CutValues::default()).neck_diameter, Some(9.0));
    }

    /// The standard table of the repository goes into a table as built in
    /// (also once it was saved): all tools, holders and the default holder,
    /// machine and materials untouched. A table the user changed stays.
    #[test]
    fn standard_table_goes_into_an_untouched_table_only() {
        let std = Path::new(env!("CARGO_MANIFEST_DIR")).join("appdata/standard/cam_tools.json");
        let file: StandardTable = serde_json::from_slice(&fs::read(&std).unwrap()).unwrap();
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("t.json");
        ToolLibrary::default().save_to_path(&path).unwrap();
        let mut lib = ToolLibrary::load_from_path(&path).unwrap();
        let (machine, materials) = (format!("{:?}", lib.machine), lib.materials.len());
        assert_eq!(lib.take_standard(&std).unwrap(), Some((file.tools.len(), file.holders.len())));
        for t in &file.tools {
            t.validate().unwrap();
            assert_eq!(lib.find(t.number), Some(t), "T{}", t.number);
        }
        assert_eq!(lib.holders.len(), 6);
        assert_eq!(lib.default_holder, file.default_holder);
        assert!(lib.holder(&lib.default_holder).is_some());
        assert_eq!((format!("{:?}", lib.machine), lib.materials.len()), (machine, materials));
        // Not a second time, and never into a changed table.
        assert_eq!(lib.take_standard(&std).unwrap(), None);
        let mut own = ToolLibrary::default();
        own.tools[0].name.push('!');
        let before = own.tools.clone();
        assert_eq!(own.take_standard(&std).unwrap(), None);
        assert_eq!(own.tools, before);
        // An unreadable file changes nothing.
        let bad = dir.path().join("bad.json");
        fs::write(&bad, "{").unwrap();
        let mut lib = ToolLibrary::default();
        assert!(lib.take_standard(&bad).is_err());
        assert!(lib.is_built_in());
    }

    /// 2027-01-01: a standard tool stands in the table once; own copies and
    /// tools that differ in anything but the number stay.
    #[test]
    fn standard_tools_stand_in_the_table_once() {
        let mut lib = ToolLibrary::default();
        assert_eq!(lib.drop_standard_doubles(), 0);
        let first = lib.tools[0].clone();
        let known = lib.tools.len();
        lib.tools.push(LibraryTool { number: 150, ..first.clone() });
        lib.tools.push(LibraryTool { number: 151, own: true, ..first.clone() });
        lib.tools.push(LibraryTool { number: 152, own: true, ..first.clone() });
        lib.tools.push(LibraryTool { number: 153, flute_length: first.flute_length + 1.0, ..first.clone() });
        assert_eq!(lib.drop_standard_doubles(), 1);
        assert_eq!(lib.tools.len(), known + 3);
        assert!(lib.find(first.number).is_some() && lib.find(150).is_none());
        // The table that comes with the program has none.
        let std = Path::new(env!("CARGO_MANIFEST_DIR")).join("appdata/standard/cam_tools.json");
        assert_eq!(ToolLibrary::load_from_path(&std).unwrap().drop_standard_doubles(), 0);
    }

    /// 2027-01-01: both trees begin at T1, also in a table where the standard
    /// tools stood above the own ones; reading it again changes nothing.
    #[test]
    fn both_trees_begin_at_one() {
        let made = ToolLibrary::default().tools;
        let known = made.len();
        let mut lib = ToolLibrary { tools: made.iter().filter(|t| t.of_catalog()).take(3).enumerate().map(|(i, t)| LibraryTool { number: 101 + 10 * i as u32, ..t.clone() }).collect(), ..ToolLibrary::default() };
        lib.tools.push(LibraryTool { number: 1, own: true, ..made[0].clone() });
        lib.tools.extend(made.iter().find(|t| t.kind == ToolKind::PlasmaTorch).map(|t| LibraryTool { number: 199, ..t.clone() }));
        assert!(known > 3);
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("t.json");
        for _ in 0..2 {
            lib.save_to_path(&path).unwrap();
            lib = ToolLibrary::load_from_path(&path).unwrap();
            let shown: Vec<u32> = lib.tools.iter().filter(|t| t.of_catalog()).map(|t| shown_number(t.number)).collect();
            assert_eq!(shown, [1, 11, 21]);
            assert!(lib.find(1).is_some_and(|t| t.own));
            assert!(lib.tools.iter().filter(|t| t.kind == ToolKind::PlasmaTorch).all(|t| t.number == 199));
        }
    }

    #[test]
    fn default_library_resolves_feeds() {
        let mut lib = ToolLibrary::default();
        lib.machine.spindle_rpm_max = 60_000.0;
        let t = lib.find(1).unwrap();
        let cuts = lib.derive_cuts(t, Material::Aluminum);
        assert!((cuts.stepdown - 0.3).abs() < 0.05);
        assert!(cuts.spindle_rpm > 20_000.0);
    }

    #[test]
    fn round_trip_json() {
        let dir = std::env::temp_dir().join(format!("cam-dev-tools-{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();
        let path = dir.join("cam_tools.json");
        let mut lib = ToolLibrary::default();
        let mut tool = lib.find(1).unwrap().clone();
        tool.name = "Custom".into();
        lib.upsert(tool).unwrap();
        lib.save_to_path(&path).unwrap();
        let loaded = ToolLibrary::load_from_path(&path).unwrap();
        assert_eq!(loaded.find(1).unwrap().name, "Custom");
        let _ = fs::remove_dir_all(&dir);
    }

    /// 2026-12-21: machine data measured from the table's middle keep their
    /// place on the table; the proposed zero, only ticked, is the new one.
    #[test]
    fn machine_data_from_the_table_middle_are_converted() {
        let read = |t: &str| serde_json::from_str::<MachineProfile>(t).unwrap();
        assert_eq!(read(r#"{"machine_zero":[0.0,0.0,-20.0]}"#).machine_zero, Some([0.0; 3]));
        assert_eq!(read(r#"{"machine_zero":[-300.0,450.0,150.0]}"#).machine_zero, Some([0.0, 900.0, 170.0]));
        let m = read(r#"{"work_envelope":{"x_min":-300.0,"x_max":300.0,"y_min":-450.0,"y_max":450.0,"z_max":150.0}}"#);
        let w = m.work_envelope.unwrap();
        assert_eq!((w.x_min, w.x_max, w.y_min, w.y_max, w.z_max), (0.0, 600.0, 0.0, 900.0, 150.0));
        // Once only.
        assert_eq!(read(&serde_json::to_string(&m).unwrap()).work_envelope, m.work_envelope);
    }
}

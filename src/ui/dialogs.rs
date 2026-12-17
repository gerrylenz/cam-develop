use std::path::PathBuf;
use std::sync::Mutex;

static PENDING_OPEN: Mutex<Option<PathBuf>> = Mutex::new(None);

/// Native file picker for STEP (.step / .stp / uppercase).
pub fn pick_step_file() -> Option<PathBuf> {
    rfd::FileDialog::new()
        .add_filter("STEP", &["step", "stp", "STEP", "STP"])
        .add_filter(t!("dialogs.all_files"), &["*"])
        .set_title(t!("dialogs.open_step"))
        .pick_file()
}

/// Native file picker for a model: STEP, a DXF drawing (becomes a plate)
/// or an STL mesh (becomes a solid).
pub fn pick_model_file() -> Option<PathBuf> {
    rfd::FileDialog::new()
        .add_filter(t!("dialogs.cad_files"), &["step", "stp", "dxf", "stl", "STEP", "STP", "DXF", "STL"])
        .add_filter("STEP", &["step", "stp", "STEP", "STP"])
        .add_filter("DXF", &["dxf", "DXF"])
        .add_filter("STL", &["stl", "STL"])
        .add_filter(t!("dialogs.all_files"), &["*"])
        .set_title(t!("dialogs.open_model"))
        .pick_file()
}

/// Native file picker for plates to lay out: several STEP and DXF files.
pub fn pick_plate_files() -> Vec<PathBuf> {
    rfd::FileDialog::new()
        .add_filter(t!("dialogs.cad_files"), &["step", "stp", "dxf", "STEP", "STP", "DXF"])
        .set_title(t!("plasma.nest.add"))
        .pick_files()
        .unwrap_or_default()
}

/// Native file picker for toolpaths (G-code / XYZ tables).
pub fn pick_toolpath_file() -> Option<PathBuf> {
    rfd::FileDialog::new()
        .add_filter(
            t!("dialogs.toolpath"),
            &["nc", "cnc", "gcode", "ngc", "path", "txt"],
        )
        .add_filter(t!("dialogs.all_files"), &["*"])
        .set_title(t!("dialogs.open_toolpath"))
        .pick_file()
}

/// Save dialog for exporting a toolpath as G0/G1 NC.
pub fn save_toolpath_file() -> Option<PathBuf> {
    rfd::FileDialog::new()
        .add_filter("NC / G-code", &["nc", "ngc", "gcode"])
        .add_filter(t!("dialogs.all_files"), &["*"])
        .set_file_name("toolpath.nc")
        .set_title(t!("dialogs.export_toolpath"))
        .save_file()
}

/// Save dialog for a path-collision report (.txt / .csv).
pub fn save_collision_report_file() -> Option<PathBuf> {
    rfd::FileDialog::new()
        .add_filter(t!("dialogs.text_report"), &["txt"])
        .add_filter("CSV", &["csv"])
        .add_filter(t!("dialogs.all_files"), &["*"])
        .set_file_name(t!("dialogs.collision_report_file"))
        .set_title(t!("dialogs.export_collision_report"))
        .save_file()
}

pub fn save_cam_project_file() -> Option<PathBuf> {
    rfd::FileDialog::new()
        .add_filter(t!("dialogs.cam_project"), &["camproj"])
        .add_filter(t!("dialogs.all_files"), &["*"])
        .set_file_name("session.camproj")
        .set_title(t!("dialogs.save_project"))
        .save_file()
}

pub fn pick_cam_project_file() -> Option<PathBuf> {
    rfd::FileDialog::new()
        .add_filter(t!("dialogs.cam_project"), &["camproj"])
        .add_filter(t!("dialogs.all_files"), &["*"])
        .set_title(t!("dialogs.load_project"))
        .pick_file()
}

pub fn consume_open_request() -> Option<PathBuf> {
    PENDING_OPEN.lock().ok()?.take()
}

/// Optional: queue a path from outside the UI thread (tests / future CLI).
#[allow(dead_code)]
pub fn request_open(path: PathBuf) {
    if let Ok(mut g) = PENDING_OPEN.lock() {
        *g = Some(path);
    }
}

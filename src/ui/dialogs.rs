use std::path::PathBuf;
use std::sync::Mutex;

static PENDING_OPEN: Mutex<Option<PathBuf>> = Mutex::new(None);

/// Native file picker for STEP (.step / .stp / uppercase).
pub fn pick_step_file() -> Option<PathBuf> {
    rfd::FileDialog::new()
        .add_filter("STEP", &["step", "stp", "STEP", "STP"])
        .add_filter("Alle Dateien", &["*"])
        .set_title("STEP-Datei öffnen")
        .pick_file()
}

/// Native file picker for toolpaths (G-code / XYZ tables).
pub fn pick_toolpath_file() -> Option<PathBuf> {
    rfd::FileDialog::new()
        .add_filter(
            "Werkzeugbahn",
            &["nc", "cnc", "gcode", "ngc", "path", "txt"],
        )
        .add_filter("Alle Dateien", &["*"])
        .set_title("Werkzeugbahn öffnen")
        .pick_file()
}

/// Save dialog for exporting a toolpath as G0/G1 NC.
pub fn save_toolpath_file() -> Option<PathBuf> {
    rfd::FileDialog::new()
        .add_filter("NC / G-code", &["nc", "ngc", "gcode"])
        .add_filter("Alle Dateien", &["*"])
        .set_file_name("toolpath.nc")
        .set_title("Werkzeugbahn exportieren")
        .save_file()
}

/// Save dialog for a path-collision report (.txt / .csv).
pub fn save_collision_report_file() -> Option<PathBuf> {
    rfd::FileDialog::new()
        .add_filter("Textbericht", &["txt"])
        .add_filter("CSV", &["csv"])
        .add_filter("Alle Dateien", &["*"])
        .set_file_name("kollisionsbericht.txt")
        .set_title("Kollisionsbericht exportieren")
        .save_file()
}

pub fn save_cam_project_file() -> Option<PathBuf> {
    rfd::FileDialog::new()
        .add_filter("CAM-Projekt", &["camproj"])
        .add_filter("Alle Dateien", &["*"])
        .set_file_name("session.camproj")
        .set_title("CAM-Projekt speichern")
        .save_file()
}

pub fn pick_cam_project_file() -> Option<PathBuf> {
    rfd::FileDialog::new()
        .add_filter("CAM-Projekt", &["camproj"])
        .add_filter("Alle Dateien", &["*"])
        .set_title("CAM-Projekt laden")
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

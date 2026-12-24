use std::cell::Cell;
use std::path::PathBuf;
use std::sync::Mutex;
use winit::raw_window_handle::{
    DisplayHandle, HandleError, HasDisplayHandle, HasWindowHandle, RawDisplayHandle, RawWindowHandle, WindowHandle,
};

static PENDING_OPEN: Mutex<Option<PathBuf>> = Mutex::new(None);

/// The program's window, the parent of every native dialog. Without one the
/// dialog could open behind the maximized window, and the program, waiting
/// for it, looked hung (2026-12-24).
#[derive(Clone, Copy)]
struct ParentWindow {
    window: RawWindowHandle,
    display: RawDisplayHandle,
}

thread_local! {
    /// Set on the UI thread only: dialogs opened elsewhere have no parent.
    static PARENT: Cell<Option<ParentWindow>> = const { Cell::new(None) };
}

impl HasWindowHandle for ParentWindow {
    fn window_handle(&self) -> Result<WindowHandle<'_>, HandleError> {
        // SAFETY: the handle of the main window, taken anew every frame on
        // the UI thread; the window lives as long as that thread draws.
        Ok(unsafe { WindowHandle::borrow_raw(self.window) })
    }
}

impl HasDisplayHandle for ParentWindow {
    fn display_handle(&self) -> Result<DisplayHandle<'_>, HandleError> {
        // SAFETY: as for the window.
        Ok(unsafe { DisplayHandle::borrow_raw(self.display) })
    }
}

/// Takes the program's window as parent of the dialogs (every frame).
pub fn set_parent_window(w: &(impl HasWindowHandle + HasDisplayHandle)) {
    let parent = match (w.window_handle(), w.display_handle()) {
        (Ok(window), Ok(display)) => Some(ParentWindow { window: window.as_raw(), display: display.as_raw() }),
        _ => None,
    };
    PARENT.set(parent);
}

/// A native file dialog in front of the program's window. Every file dialog
/// starts here.
pub fn file_dialog() -> rfd::FileDialog {
    let d = rfd::FileDialog::new();
    match PARENT.get() {
        Some(p) => d.set_parent(&p),
        None => d,
    }
}

/// A native message box in front of the program's window.
pub fn message_dialog() -> rfd::MessageDialog {
    let d = rfd::MessageDialog::new();
    match PARENT.get() {
        Some(p) => d.set_parent(&p),
        None => d,
    }
}

/// Native file picker for STEP (.step / .stp / uppercase).
pub fn pick_step_file() -> Option<PathBuf> {
    file_dialog()
        .add_filter("STEP", &["step", "stp", "STEP", "STP"])
        .add_filter(t!("dialogs.all_files"), &["*"])
        .set_title(t!("dialogs.open_step"))
        .pick_file()
}

/// Native file picker for a machine part (table, chuck): opens in the
/// `fixtures` folder of the data folder.
pub fn pick_fixture_file() -> Option<PathBuf> {
    let mut d = file_dialog().add_filter("STEP", &["step", "stp", "STEP", "STP"]);
    if let Some(f) = crate::app::appdata::fixtures_dir().filter(|f| f.is_dir()) {
        d = d.set_directory(f);
    }
    d.pick_file()
}

/// Native file picker for a model: STEP, a DXF drawing (becomes a plate)
/// or an STL mesh (becomes a solid).
pub fn pick_model_file() -> Option<PathBuf> {
    file_dialog()
        .add_filter(t!("dialogs.cad_files"), &["step", "stp", "dxf", "stl", "STEP", "STP", "DXF", "STL"])
        .add_filter("STEP", &["step", "stp", "STEP", "STP"])
        .add_filter("DXF", &["dxf", "DXF"])
        .add_filter("STL", &["stl", "STL"])
        .add_filter(t!("dialogs.all_files"), &["*"])
        .set_title(t!("dialogs.open_model"))
        .pick_file()
}

/// Native file picker for a drawing to engrave: DXF or SVG.
pub fn pick_template_file() -> Option<PathBuf> {
    file_dialog()
        .add_filter(t!("dialogs.template_files"), &["dxf", "svg", "DXF", "SVG"])
        .add_filter(t!("dialogs.all_files"), &["*"])
        .set_title(t!("template.title"))
        .pick_file()
}

/// Native file picker for plates to lay out: several STEP and DXF files.
pub fn pick_plate_files() -> Vec<PathBuf> {
    file_dialog()
        .add_filter(t!("dialogs.cad_files"), &["step", "stp", "dxf", "STEP", "STP", "DXF"])
        .set_title(t!("plasma.nest.add"))
        .pick_files()
        .unwrap_or_default()
}

/// Native file picker for toolpaths (G-code / XYZ tables).
pub fn pick_toolpath_file() -> Option<PathBuf> {
    file_dialog()
        .add_filter(
            t!("dialogs.toolpath"),
            &["nc", "cnc", "gcode", "ngc", "path", "txt"],
        )
        .add_filter(t!("dialogs.all_files"), &["*"])
        .set_title(t!("dialogs.open_toolpath"))
        .pick_file()
}

/// Save dialog for the NC program, proposed as `toolpath.<ext>`.
pub fn save_toolpath_file(ext: &str) -> Option<PathBuf> {
    save_program_file("toolpath", ext)
}

/// Save dialog for an NC program, proposed as `stem.ext`.
pub fn save_program_file(stem: &str, ext: &str) -> Option<PathBuf> {
    file_dialog()
        .add_filter("NC / G-code", &["ngc", "nc", "gcode"])
        .add_filter(t!("dialogs.all_files"), &["*"])
        .set_file_name(format!("{stem}.{ext}"))
        .set_title(t!("dialogs.export_toolpath"))
        .save_file()
}

/// Save dialog for a path-collision report (.txt / .csv).
pub fn save_collision_report_file() -> Option<PathBuf> {
    file_dialog()
        .add_filter(t!("dialogs.text_report"), &["txt"])
        .add_filter("CSV", &["csv"])
        .add_filter(t!("dialogs.all_files"), &["*"])
        .set_file_name(t!("dialogs.collision_report_file"))
        .set_title(t!("dialogs.export_collision_report"))
        .save_file()
}

pub fn save_cam_project_file() -> Option<PathBuf> {
    file_dialog()
        .add_filter(t!("dialogs.cam_project"), &["camproj"])
        .add_filter(t!("dialogs.all_files"), &["*"])
        .set_file_name("session.camproj")
        .set_title(t!("dialogs.save_project"))
        .save_file()
}

pub fn pick_cam_project_file() -> Option<PathBuf> {
    file_dialog()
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

#[cfg(test)]
mod tests {
    /// Every native dialog gets the program's window as parent: none is
    /// built outside this file.
    #[test]
    fn dialogs_are_built_here_only() {
        fn walk(dir: &std::path::Path, out: &mut Vec<std::path::PathBuf>) {
            for e in std::fs::read_dir(dir).unwrap().flatten() {
                let p = e.path();
                if p.is_dir() {
                    walk(&p, out);
                } else if p.extension().is_some_and(|x| x == "rs") && !p.ends_with("ui/dialogs.rs") {
                    out.push(p);
                }
            }
        }
        let mut files = Vec::new();
        walk(&std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("src"), &mut files);
        assert!(files.len() > 50);
        for f in files {
            let text = std::fs::read_to_string(&f).unwrap();
            assert!(!text.contains("Dialog::new()"), "{}: use ui::dialogs", f.display());
        }
    }
}

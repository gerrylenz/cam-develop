//! Data folders of the app in its data folder (`~/.config/cam-develop`, the
//! folder of `cam_tools.json` and `app.ron`): `tools` (Fusion tool and
//! holder libraries, the import opens there), `fixtures` (the STEP models
//! of the chuck and the vise jaws) and `lang` (further languages, see
//! `crate::i18n`).
//!
//! Which files belong there is `appdata/manifest.json` in the repository
//! (built into the program). At every start the folders are made when they
//! are missing and the files checked against the manifest on `main` (when
//! looking for updates is on; else the built-in one): missing files and
//! newer versions are offered for download. A file is only replaced while
//! it is as it was installed (its checksum is the one recorded at the
//! download, or the built-in manifest's): files changed by the user stay.
//! Each download is checked against the SHA-256 of the manifest on `main`
//! (else the built-in one) before it takes its place.

use eframe::egui;
use serde::Deserialize;
use sha2::{Digest, Sha256};
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};

/// The folders of the app folder.
pub const TOOLS: &str = "tools";
pub const FIXTURES: &str = "fixtures";
pub const LANG: &str = "lang";
pub const FOLDERS: [&str; 3] = [TOOLS, FIXTURES, LANG];

/// The chuck and vise jaw models in [`FIXTURES`].
pub const CHUCK_FILE: &str = "futter_k11_100.step";
pub const JAW_FILE: &str = "spannbacke.step";

const MANIFEST: &str = include_str!("../../appdata/manifest.json");

/// One file of the manifest: path below the app folder (`tools/…`).
#[derive(Clone, Debug, PartialEq, Eq, Deserialize)]
pub struct Entry {
    pub path: String,
    pub sha256: String,
    pub size: u64,
}

#[derive(Deserialize)]
struct Manifest {
    files: Vec<Entry>,
}

fn parse_manifest(text: &str) -> Result<Vec<Entry>, String> {
    serde_json::from_str::<Manifest>(text).map(|m| m.files).map_err(|e| e.to_string())
}

/// The files the app expects (built-in manifest).
pub fn expected() -> Vec<Entry> {
    parse_manifest(MANIFEST).unwrap_or_default()
}

/// The app folder: the data folder (`~/.config/cam-develop`), the same
/// wherever the AppImage lies or whatever it is called; `CAM_APP_DIR`
/// replaces it.
pub fn app_dir() -> Option<PathBuf> {
    if let Some(d) = std::env::var_os("CAM_APP_DIR").filter(|d| !d.is_empty()) {
        return Some(PathBuf::from(d));
    }
    crate::cam::tool_library::data_dir()
}

/// `tools` of the app folder.
pub fn tools_dir() -> Option<PathBuf> {
    Some(app_dir()?.join(TOOLS))
}

/// `fixtures` of the app folder.
pub fn fixtures_dir() -> Option<PathBuf> {
    Some(app_dir()?.join(FIXTURES))
}

/// A file of [`FIXTURES`] when it is there.
pub fn fixture_file(name: &str) -> Option<PathBuf> {
    let p = fixtures_dir()?.join(name);
    p.is_file().then_some(p)
}

/// Result of the check at start.
#[derive(Clone, Debug, Default)]
pub struct Check {
    pub dir: PathBuf,
    /// Folders made by the check.
    pub created: Vec<PathBuf>,
    /// Files of the manifest not there.
    pub missing: Vec<Entry>,
    /// Files there as installed, with a newer version in the manifest.
    pub updates: Vec<Entry>,
    /// Files changed by the user, a newer version in the manifest: kept.
    pub kept: Vec<String>,
}

impl Check {
    /// What a download would load.
    pub fn to_load(&self) -> Vec<Entry> {
        self.missing.iter().chain(&self.updates).cloned().collect()
    }
}

/// Makes the folders in `dir`.
fn make_folders(dir: &Path) -> Vec<PathBuf> {
    let mut created = Vec::new();
    for f in FOLDERS {
        let d = dir.join(f);
        if !d.is_dir() && std::fs::create_dir_all(&d).is_ok() {
            created.push(d);
        }
    }
    created
}

/// Makes the folders in `dir` and compares it with `wanted` (the manifest
/// on `main`, or the built-in one): missing files, files with a newer
/// version that are as installed, files changed by the user. `built_in`
/// (the program's manifest) tells for files from before the record what
/// was installed.
pub fn check_in(dir: &Path, built_in: &[Entry], wanted: &[Entry]) -> Check {
    let created = make_folders(dir);
    let installed = load_installed(dir);
    let mut c = Check { dir: dir.to_path_buf(), created, ..Default::default() };
    for e in wanted {
        let p = dir.join(&e.path);
        if !p.is_file() {
            c.missing.push(e.clone());
            continue;
        }
        let Ok(bytes) = std::fs::read(&p) else { continue };
        let local = hex(&Sha256::digest(&bytes));
        if local.eq_ignore_ascii_case(&e.sha256) {
            continue;
        }
        let as_installed = installed.get(&e.path).is_some_and(|s| s.eq_ignore_ascii_case(&local))
            || built_in.iter().any(|b| b.path == e.path && b.sha256.eq_ignore_ascii_case(&local));
        if as_installed {
            c.updates.push(e.clone());
        } else {
            c.kept.push(e.path.clone());
        }
    }
    c
}

/// Checksums of the files as downloaded, by path (in the app folder).
const INSTALLED: &str = ".installed.json";

fn load_installed(dir: &Path) -> std::collections::BTreeMap<String, String> {
    std::fs::read_to_string(dir.join(INSTALLED)).ok().and_then(|t| serde_json::from_str(&t).ok()).unwrap_or_default()
}

fn record_installed(dir: &Path, path: &str, sha: &str) {
    let mut m = load_installed(dir);
    m.insert(path.to_string(), sha.to_ascii_lowercase());
    if let Ok(t) = serde_json::to_string_pretty(&m) {
        let _ = std::fs::write(dir.join(INSTALLED), t);
    }
}

/// Writes `bytes` as `entry` below `dir` when its SHA-256 matches `sha`:
/// first beside it, then moved into place (no half file on failure).
pub fn store(dir: &Path, entry: &Entry, sha: &str, bytes: &[u8]) -> Result<(), String> {
    let got = hex(&Sha256::digest(bytes));
    if !got.eq_ignore_ascii_case(sha) {
        return Err(t!("appdata.checksum", file = entry.path));
    }
    let target = dir.join(&entry.path);
    let parent = target.parent().ok_or_else(|| t!("appdata.not_writable", path = dir.display()))?;
    std::fs::create_dir_all(parent).map_err(|_| t!("appdata.not_writable", path = parent.display()))?;
    let tmp = parent.join(format!(".{}.part", target.file_name().map(|n| n.to_string_lossy()).unwrap_or_default()));
    std::fs::write(&tmp, bytes).map_err(|_| t!("appdata.not_writable", path = parent.display()))?;
    std::fs::rename(&tmp, &target).map_err(|e| {
        let _ = std::fs::remove_file(&tmp);
        t!("appdata.not_writable", path = format!("{} ({e})", target.display()))
    })?;
    record_installed(dir, &entry.path, sha);
    Ok(())
}

fn hex(b: &[u8]) -> String {
    b.iter().map(|x| format!("{x:02x}")).collect()
}

fn raw_url(path: &str) -> String {
    let path: String = path.split('/').map(|p| p.replace(' ', "%20")).collect::<Vec<_>>().join("/");
    format!("https://raw.githubusercontent.com/{}/main/appdata/{path}", crate::app::updater::REPO)
}

fn agent() -> ureq::Agent {
    ureq::Agent::config_builder()
        .timeout_global(Some(std::time::Duration::from_secs(300)))
        .user_agent(format!("cam-develop/{}", crate::app::build_info::version()))
        .build()
        .into()
}

/// The manifest on `main`; `None` when it cannot be read.
fn remote_manifest() -> Option<Vec<Entry>> {
    get(&raw_url("manifest.json")).ok().and_then(|b| String::from_utf8(b).ok()).and_then(|t| parse_manifest(&t).ok())
}

fn get(url: &str) -> Result<Vec<u8>, String> {
    let mut r = agent().get(url).call().map_err(|e| t!("appdata.download_failed", error = e))?;
    r.body_mut()
        .with_config()
        .limit(1 << 30)
        .read_to_vec()
        .map_err(|e| t!("appdata.download_failed", error = e))
}

/// Progress of a download.
#[derive(Clone, Debug, Default)]
pub struct Progress {
    pub done: usize,
    pub total: usize,
    pub current: String,
    pub finished: bool,
    pub errors: Vec<String>,
}

/// Downloads `files` into `dir` (from `main`); the manifest on `main` gives
/// the checksums (a file changed there since this build), else the
/// built-in one.
fn download(dir: &Path, files: &[Entry], progress: &Arc<Mutex<Progress>>) {
    let remote = remote_manifest().unwrap_or_default();
    for e in files {
        if let Ok(mut p) = progress.lock() {
            p.current = e.path.clone();
        }
        let sha = remote.iter().find(|r| r.path == e.path).map_or(e.sha256.as_str(), |r| r.sha256.as_str());
        let res = get(&raw_url(&e.path)).and_then(|bytes| store(dir, e, sha, &bytes));
        if let Ok(mut p) = progress.lock() {
            p.done += 1;
            if let Err(err) = res {
                p.errors.push(format!("{}: {err}", e.path));
            }
        }
    }
    if let Ok(mut p) = progress.lock() {
        p.finished = true;
        p.current.clear();
    }
}

/// The question at start and a running download.
#[derive(Default)]
pub struct AppData {
    /// Files missing or newer, waiting for the user's answer.
    pub ask: Option<Check>,
    /// The check running in the background (it reads the manifest on `main`).
    checking: Option<Arc<Mutex<Option<Check>>>>,
    job: Option<Arc<Mutex<Progress>>>,
}

impl AppData {
    /// The check at start: folders made, then in the background the
    /// comparison with the manifest on `main` (`online`, else the built-in
    /// one); the question when files are missing or newer.
    pub fn check_at_start(&mut self, ctx: &egui::Context, online: bool) -> Option<String> {
        let dir = app_dir()?;
        let created = make_folders(&dir);
        let made = (!created.is_empty()).then(|| t!("appdata.created", dir = dir.display()).to_string());
        let slot = Arc::new(Mutex::new(None));
        self.checking = Some(slot.clone());
        let ctx = ctx.clone();
        std::thread::spawn(move || {
            let built_in = expected();
            let wanted = if online { remote_manifest().unwrap_or_else(|| built_in.clone()) } else { built_in.clone() };
            let c = check_in(&dir, &built_in, &wanted);
            if let Ok(mut s) = slot.lock() {
                *s = Some(c);
            }
            ctx.request_repaint();
        });
        made
    }

    fn start(&mut self, ctx: &egui::Context, c: Check) {
        let files = c.to_load();
        let p = Arc::new(Mutex::new(Progress { total: files.len(), ..Default::default() }));
        self.job = Some(p.clone());
        let ctx = ctx.clone();
        std::thread::spawn(move || {
            download(&c.dir, &files, &p);
            ctx.request_repaint();
        });
    }

    /// The window: the question, then the progress; `Some` with the result
    /// line once a download has finished.
    pub fn show(&mut self, ctx: &egui::Context) -> Option<Progress> {
        let done = self.checking.as_ref().and_then(|s| s.lock().ok().and_then(|mut s| s.take()));
        if let Some(c) = done {
            self.checking = None;
            if !c.missing.is_empty() || !c.updates.is_empty() {
                self.ask = Some(c);
            }
        }
        if let Some(c) = self.ask.clone() {
            let mut answer = None;
            egui::Window::new(t!("appdata.title"))
                .id(egui::Id::new("appdata_window"))
                .collapsible(false)
                .resizable(false)
                .default_width(460.0)
                .anchor(egui::Align2::CENTER_CENTER, [0.0, 0.0])
                .show(ctx, |ui| {
                    egui::ScrollArea::vertical().max_height(220.0).show(ui, |ui| {
                        for (list, head) in [
                            (&c.missing, t!("appdata.missing", n = c.missing.len(), dir = c.dir.display())),
                            (&c.updates, t!("appdata.updates", n = c.updates.len())),
                        ] {
                            if list.is_empty() {
                                continue;
                            }
                            ui.label(head);
                            for e in list {
                                ui.label(egui::RichText::new(format!("• {}  ({})", e.path, size_text(e.size))).monospace());
                            }
                            ui.add_space(4.0);
                        }
                        if !c.kept.is_empty() {
                            ui.label(egui::RichText::new(t!("appdata.kept", list = c.kept.join(", "))).small().weak());
                        }
                    });
                    ui.add_space(4.0);
                    let total: u64 = c.to_load().iter().map(|e| e.size).sum();
                    ui.label(egui::RichText::new(t!("appdata.from_github", size = size_text(total))).small().weak());
                    ui.add_space(6.0);
                    ui.horizontal(|ui| {
                        if ui.button(t!("appdata.download")).clicked() {
                            answer = Some(true);
                        }
                        if ui.button(t!("appdata.not_now")).clicked() {
                            answer = Some(false);
                        }
                    });
                });
            match answer {
                Some(true) => {
                    self.ask = None;
                    self.start(ctx, c);
                }
                Some(false) => self.ask = None,
                None => {}
            }
            return None;
        }
        let p = self.job.as_ref()?.lock().ok()?.clone();
        if p.finished {
            self.job = None;
            return Some(p);
        }
        egui::Window::new(t!("appdata.title"))
            .id(egui::Id::new("appdata_window"))
            .collapsible(false)
            .resizable(false)
            .anchor(egui::Align2::CENTER_CENTER, [0.0, 0.0])
            .show(ctx, |ui| {
                ui.horizontal(|ui| {
                    ui.spinner();
                    ui.label(t!("appdata.loading", done = p.done, total = p.total, file = p.current));
                });
            });
        ctx.request_repaint_after(std::time::Duration::from_millis(200));
        None
    }
}

fn size_text(b: u64) -> String {
    if b >= 1 << 20 {
        format!("{:.1} MB", b as f64 / (1u64 << 20) as f64)
    } else {
        format!("{:.0} KB", (b as f64 / 1024.0).max(1.0))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The built-in manifest names every file of `appdata/` in the
    /// repository with its size and checksum, the chuck and jaw models among
    /// them.
    #[test]
    fn manifest_matches_the_repository() {
        let files = expected();
        let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("appdata");
        assert!(files.iter().any(|e| e.path == format!("{FIXTURES}/{CHUCK_FILE}")));
        assert!(files.iter().any(|e| e.path == format!("{FIXTURES}/{JAW_FILE}")));
        assert!(files.iter().any(|e| e.path.starts_with(&format!("{TOOLS}/"))));
        for e in &files {
            let bytes = std::fs::read(root.join(&e.path)).unwrap_or_else(|_| panic!("{} in the repository", e.path));
            assert_eq!(bytes.len() as u64, e.size, "{}", e.path);
            assert_eq!(hex(&Sha256::digest(&bytes)), e.sha256, "{} (run scripts/appdata-manifest.sh)", e.path);
        }
        // Every file in the folders is in the manifest (an empty folder is
        // not in git).
        for f in FOLDERS {
            let Ok(rd) = std::fs::read_dir(root.join(f)) else { continue };
            for d in rd {
                let name = format!("{f}/{}", d.unwrap().file_name().to_string_lossy());
                assert!(files.iter().any(|e| e.path == name), "{name} not in the manifest");
            }
        }
    }

    /// The check makes the folders and names what is missing; a file is
    /// stored only with the right checksum, and is then no longer missing.
    #[test]
    fn check_makes_the_folders_and_store_checks_the_sum() {
        let dir = tempfile::tempdir().unwrap();
        let bytes = b"jaw".to_vec();
        let e = Entry { path: format!("{FIXTURES}/x.step"), sha256: hex(&Sha256::digest(&bytes)), size: 3 };
        let c = check_in(dir.path(), &[], std::slice::from_ref(&e));
        assert_eq!(c.created.len(), 3);
        assert!(FOLDERS.iter().all(|f| dir.path().join(f).is_dir()));
        assert_eq!(c.missing, vec![e.clone()]);
        assert!(store(dir.path(), &e, &"0".repeat(64), &bytes).is_err());
        assert!(!dir.path().join(&e.path).exists());
        store(dir.path(), &e, &e.sha256, &bytes).unwrap();
        let again = check_in(dir.path(), &[], std::slice::from_ref(&e));
        assert!(again.created.is_empty() && again.missing.is_empty() && again.updates.is_empty());
        assert_eq!(raw_url("tools/a b.json"), "https://raw.githubusercontent.com/gerrylenz/cam-develop/main/appdata/tools/a%20b.json");
    }

    /// A newer version replaces a file only while it is as installed
    /// (recorded at the download, or the built-in manifest's); a file the
    /// user changed is kept.
    #[test]
    fn newer_versions_replace_only_unchanged_files() {
        let dir = tempfile::tempdir().unwrap();
        let entry = |path: &str, bytes: &[u8]| Entry { path: path.into(), sha256: hex(&Sha256::digest(bytes)), size: bytes.len() as u64 };
        let (v1, v2) = (b"v1".as_slice(), b"v2".as_slice());
        // Downloaded: recorded.
        let lang = entry("lang/fr.toml", v1);
        store(dir.path(), &lang, &lang.sha256, v1).unwrap();
        // From before the record: the built-in manifest knows it.
        let tools = entry("tools/a.json", v1);
        std::fs::create_dir_all(dir.path().join(TOOLS)).unwrap();
        std::fs::write(dir.path().join(&tools.path), v1).unwrap();
        // Changed by the user.
        let jaw = entry("fixtures/b.step", v1);
        std::fs::create_dir_all(dir.path().join(FIXTURES)).unwrap();
        std::fs::write(dir.path().join(&jaw.path), b"own").unwrap();

        let built_in = vec![tools.clone(), jaw.clone()];
        let newer: Vec<Entry> = [&lang, &tools, &jaw].iter().map(|e| entry(&e.path, v2)).collect();
        let c = check_in(dir.path(), &built_in, &newer);
        assert!(c.missing.is_empty());
        assert_eq!(c.updates.iter().map(|e| e.path.as_str()).collect::<Vec<_>>(), ["lang/fr.toml", "tools/a.json"]);
        assert_eq!(c.kept, ["fixtures/b.step"]);
        // Up to date: nothing to do.
        let same = check_in(dir.path(), &built_in, &[lang.clone(), tools.clone()]);
        assert!(same.missing.is_empty() && same.updates.is_empty() && same.kept.is_empty());
        // Updated: recorded again, so the next version replaces it too.
        store(dir.path(), &newer[0], &newer[0].sha256, v2).unwrap();
        let v3 = entry("lang/fr.toml", b"v3");
        assert_eq!(check_in(dir.path(), &[], std::slice::from_ref(&v3)).updates, vec![v3.clone()]);
    }
}

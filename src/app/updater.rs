//! Update check and self-update from the GitHub releases.
//!
//! The check asks the GitHub API for the releases of the repository and takes
//! the newest one (pre-releases included, drafts not) whose version is above
//! the running build. Running as an AppImage (`$APPIMAGE` set), the new
//! AppImage is downloaded next to the running one, checked against its
//! SHA-256 (the `digest` GitHub gives for the asset, else the release's
//! `.sha256` file) and moved over the running file; the program then
//! offers a restart. Started any other way, it only points to the release page.
//!
//! The program contacts GitHub only when the user asks for a check, or at
//! start when the user switched the automatic check on (off by default).

use eframe::egui;
use sha2::{Digest, Sha256};
use std::io::{Read, Write};
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};

/// GitHub repository the releases come from.
pub const REPO: &str = "gerrylenz/cam-develop";

/// The AppImage of version `v` in a release. A release also has it under the
/// earlier name, for the programs up to 0.7.96 that look for that one only.
fn appimage_names(v: &str) -> [String; 2] {
    [format!("CAMbene-{v}-x86_64.AppImage"), format!("cam-develop-{v}-x86_64.AppImage")]
}

/// eframe storage key of the automatic check setting.
pub const AUTO_CHECK_KEY: &str = "ui.update_auto_check";

/// Version as shown in the title bar: major.minor.build.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct Version {
    pub major: u32,
    pub minor: u32,
    pub build: u32,
}

impl Version {
    /// `0.2.5395` or a tag `v0.2.5395`.
    pub fn parse(s: &str) -> Option<Self> {
        let s = s.trim().trim_start_matches(['v', 'V']);
        let mut it = s.split('.');
        let v = Self {
            major: it.next()?.parse().ok()?,
            minor: it.next()?.parse().ok()?,
            build: it.next()?.parse().ok()?,
        };
        it.next().is_none().then_some(v)
    }

    /// The running program.
    pub fn current() -> Option<Self> {
        Self::parse(&crate::app::build_info::version())
    }
}

impl std::fmt::Display for Version {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{}.{}.{}", self.major, self.minor, self.build)
    }
}

/// A downloadable file of a release.
#[derive(Clone, Debug, PartialEq)]
pub struct Asset {
    pub name: String,
    pub url: String,
    pub size: u64,
    /// SHA-256 in hex as GitHub reports it for the asset (`sha256:…`).
    pub digest: Option<String>,
}

/// The release an update would install.
#[derive(Clone, Debug, PartialEq)]
pub struct ReleaseInfo {
    pub version: Version,
    pub name: String,
    pub notes: String,
    pub page_url: String,
    pub appimage: Option<Asset>,
    pub sha256: Option<Asset>,
    /// Notes of every release above the running one, newest first (this
    /// release included): what changes with the update.
    pub changes: Vec<ReleaseNotes>,
}

/// Title and text of one release.
#[derive(Clone, Debug, PartialEq)]
pub struct ReleaseNotes {
    pub version: Version,
    pub name: String,
    pub notes: String,
}

/// What changed since the last release when no newer one exists: the
/// commits from that release's tag to the running build.
#[derive(Clone, Debug, PartialEq)]
pub struct SinceRelease {
    /// The newest release at or below the running version (its tag).
    pub tag: Option<String>,
    /// First lines of the commit messages, newest first; `Err`: why they
    /// could not be fetched.
    pub commits: Result<Vec<String>, String>,
}

/// Releases of a GitHub `/releases` answer that are no drafts and carry a
/// version tag: (version, tag, release JSON).
fn versioned(releases: &serde_json::Value) -> Vec<(Version, String, &serde_json::Value)> {
    releases
        .as_array()
        .map(|a| {
            a.iter()
                .filter(|r| !r["draft"].as_bool().unwrap_or(false))
                .filter_map(|r| {
                    let tag = r["tag_name"].as_str()?;
                    Some((Version::parse(tag)?, tag.to_string(), r))
                })
                .collect()
        })
        .unwrap_or_default()
}

/// Notes of the releases above `current`, newest first.
pub fn notes_since(releases: &serde_json::Value, current: Version) -> Vec<ReleaseNotes> {
    let mut v: Vec<ReleaseNotes> = versioned(releases)
        .into_iter()
        .filter(|(ver, ..)| *ver > current)
        .map(|(version, _, r)| ReleaseNotes {
            version,
            name: r["name"].as_str().unwrap_or_default().to_string(),
            notes: r["body"].as_str().unwrap_or_default().to_string(),
        })
        .collect();
    v.sort_by(|a, b| b.version.cmp(&a.version));
    v
}

/// The part of release notes in the language `code`: German first, the same in
/// English below a line „# English“ (since v0.7.41). Any other language reads
/// the English part; notes in one language only stay whole.
pub fn notes_in<'a>(notes: &'a str, code: &str) -> &'a str {
    let line_start = |want: &str| {
        let mut at = 0;
        notes.split_inclusive('\n').find_map(|l| {
            let from = at;
            at += l.len();
            (l.trim() == want).then_some((from, at))
        })
    };
    let Some((german_ends, english)) = line_start("# English") else { return notes.trim() };
    if code != "de" {
        return notes[english..].trim();
    }
    // Without the rule between them and the pointer to the English part.
    let german = notes[..german_ends].trim();
    let german = german.strip_suffix("---").unwrap_or(german).trim();
    german.strip_prefix("*English text below.*").unwrap_or(german).trim()
}

/// Tag of the newest release at or below `current`.
pub fn last_release_tag(releases: &serde_json::Value, current: Version) -> Option<String> {
    versioned(releases).into_iter().filter(|(v, ..)| *v <= current).max_by_key(|(v, ..)| *v).map(|(_, t, _)| t)
}

/// First lines of the commits of a GitHub `/compare` answer, newest first.
pub fn compare_commits(compare: &serde_json::Value) -> Option<Vec<String>> {
    let mut v: Vec<String> = compare["commits"]
        .as_array()?
        .iter()
        .filter_map(|c| c["commit"]["message"].as_str())
        .map(|m| m.lines().next().unwrap_or_default().trim().to_string())
        .filter(|m| !m.is_empty())
        .collect();
    v.reverse();
    Some(v)
}

/// Newest release above `current` in a GitHub `/releases` answer. Drafts and
/// tags that are no version are skipped.
pub fn pick_newest(releases: &serde_json::Value, current: Version) -> Option<ReleaseInfo> {
    let mut best: Option<ReleaseInfo> = None;
    for r in releases.as_array()? {
        if r["draft"].as_bool().unwrap_or(false) {
            continue;
        }
        let Some(version) = r["tag_name"].as_str().and_then(Version::parse) else {
            continue;
        };
        if version <= current || best.as_ref().is_some_and(|b| b.version >= version) {
            continue;
        }
        let assets: Vec<Asset> = r["assets"]
            .as_array()
            .map(|a| {
                a.iter()
                    .filter_map(|x| {
                        Some(Asset {
                            name: x["name"].as_str()?.to_string(),
                            url: x["browser_download_url"].as_str()?.to_string(),
                            size: x["size"].as_u64().unwrap_or(0),
                            digest: x["digest"]
                                .as_str()
                                .and_then(|d| d.strip_prefix("sha256:"))
                                .and_then(parse_sha256_line),
                        })
                    })
                    .collect()
            })
            .unwrap_or_default();
        // The versioned file only: a release also carries a copy under a fixed
        // name for the README's download link.
        let tag = r["tag_name"].as_str().unwrap_or_default();
        let appimage = appimage_names(tag.trim_start_matches('v'))
            .iter()
            .find_map(|want| assets.iter().find(|a| a.name == *want))
            .cloned();
        let sha256 = appimage.as_ref().and_then(|ai| {
            let want = format!("{}.sha256", ai.name);
            assets.iter().find(|a| a.name == want).cloned()
        });
        best = Some(ReleaseInfo {
            changes: Vec::new(),
            version,
            name: r["name"].as_str().unwrap_or_default().to_string(),
            notes: r["body"].as_str().unwrap_or_default().to_string(),
            page_url: r["html_url"]
                .as_str()
                .map(str::to_string)
                .unwrap_or_else(|| format!("https://github.com/{REPO}/releases")),
            appimage,
            sha256,
        });
    }
    if let Some(b) = best.as_mut() {
        b.changes = notes_since(releases, current);
    }
    best
}

impl ReleaseInfo {
    /// An AppImage with a known checksum: the program can install it.
    pub fn installable(&self) -> bool {
        self.appimage.as_ref().is_some_and(|a| a.digest.is_some()) || (self.appimage.is_some() && self.sha256.is_some())
    }
}

/// First word of a `sha256sum` line, if it is a SHA-256 in hex.
pub fn parse_sha256_line(text: &str) -> Option<String> {
    let h = text.split_whitespace().next()?.to_ascii_lowercase();
    (h.len() == 64 && h.bytes().all(|b| b.is_ascii_hexdigit())).then_some(h)
}

/// What the update window shows.
#[derive(Clone, Debug, PartialEq)]
pub enum UpdateStatus {
    Idle,
    Checking,
    UpToDate(SinceRelease),
    Available(ReleaseInfo),
    Downloading { release: ReleaseInfo, done: u64, total: u64 },
    /// The new AppImage replaced the file at this path.
    Installed { release: ReleaseInfo, path: PathBuf },
    Failed(String),
}

/// Update state shared with the worker thread.
#[derive(Clone)]
pub struct Updater {
    status: Arc<Mutex<UpdateStatus>>,
    /// Update window open.
    pub open: bool,
    /// Check automatically at start (setting, off by default).
    pub auto_check: bool,
    /// The automatic check opens the window only when it found an update.
    silent: Arc<Mutex<bool>>,
}

impl Default for Updater {
    fn default() -> Self {
        Self {
            status: Arc::new(Mutex::new(UpdateStatus::Idle)),
            open: false,
            auto_check: false,
            silent: Arc::new(Mutex::new(false)),
        }
    }
}

impl Updater {
    pub fn status(&self) -> UpdateStatus {
        self.status.lock().map(|s| s.clone()).unwrap_or(UpdateStatus::Idle)
    }

    fn set(&self, s: UpdateStatus) {
        if let Ok(mut g) = self.status.lock() {
            *g = s;
        }
    }

    fn busy(&self) -> bool {
        matches!(self.status(), UpdateStatus::Checking | UpdateStatus::Downloading { .. })
    }

    /// The running AppImage, if the program runs as one.
    pub fn appimage_path() -> Option<PathBuf> {
        std::env::var_os("APPIMAGE").map(PathBuf::from).filter(|p| p.is_file())
    }

    /// Check in the background. `silent`: no window unless an update exists.
    pub fn check(&mut self, ctx: &egui::Context, silent: bool) {
        if self.busy() {
            return;
        }
        if let Ok(mut s) = self.silent.lock() {
            *s = silent;
        }
        if !silent {
            self.open = true;
        }
        self.set(UpdateStatus::Checking);
        let me = self.clone();
        let ctx = ctx.clone();
        std::thread::spawn(move || {
            let result = fetch_newest();
            me.set(match result {
                Ok((Some(r), _)) => UpdateStatus::Available(r),
                Ok((None, tag)) => {
                    let commits = match &tag {
                        Some(t) => fetch_commits_since(t),
                        None => Err(t!("update.no_release_yet").to_string()),
                    };
                    UpdateStatus::UpToDate(SinceRelease { tag, commits })
                }
                Err(e) => UpdateStatus::Failed(e),
            });
            ctx.request_repaint();
        });
    }

    /// After a silent check: open the window when it found an update, forget
    /// any other outcome.
    pub fn poll_silent(&mut self) {
        let silent = self.silent.lock().map(|s| *s).unwrap_or(false);
        if !silent {
            return;
        }
        match self.status() {
            UpdateStatus::Checking => {}
            UpdateStatus::Available(_) => {
                self.open = true;
                if let Ok(mut s) = self.silent.lock() {
                    *s = false;
                }
            }
            _ => {
                self.set(UpdateStatus::Idle);
                if let Ok(mut s) = self.silent.lock() {
                    *s = false;
                }
            }
        }
    }

    /// Download the release's AppImage and put it in place of the running one.
    pub fn install(&self, ctx: &egui::Context, release: ReleaseInfo) {
        if self.busy() {
            return;
        }
        let Some(target) = Self::appimage_path() else {
            self.set(UpdateStatus::Failed(t!("update.not_appimage").to_string()));
            return;
        };
        let total = release.appimage.as_ref().map(|a| a.size).unwrap_or(0);
        self.set(UpdateStatus::Downloading { release: release.clone(), done: 0, total });
        let me = self.clone();
        let ctx = ctx.clone();
        std::thread::spawn(move || {
            let progress = |done: u64, total: u64| {
                me.set(UpdateStatus::Downloading { release: release.clone(), done, total });
                ctx.request_repaint();
            };
            let result = download_and_replace(&release, &target, progress);
            me.set(match result {
                Ok(()) => UpdateStatus::Installed { release: release.clone(), path: target },
                Err(e) => UpdateStatus::Failed(e),
            });
            ctx.request_repaint();
        });
    }
}

fn agent() -> ureq::Agent {
    ureq::Agent::config_builder()
        .timeout_global(Some(std::time::Duration::from_secs(30)))
        .user_agent(format!("cam-develop/{}", crate::app::build_info::version()))
        .build()
        .into()
}

/// Newest release above the running one, and the tag of the newest release
/// at or below it.
fn fetch_newest() -> Result<(Option<ReleaseInfo>, Option<String>), String> {
    let current = Version::current().ok_or_else(|| t!("update.no_version").to_string())?;
    let url = format!("https://api.github.com/repos/{REPO}/releases?per_page=30");
    let text = agent()
        .get(&url)
        .header("Accept", "application/vnd.github+json")
        .call()
        .map_err(|e| t!("update.check_failed", error = e))?
        .body_mut()
        .read_to_string()
        .map_err(|e| t!("update.check_failed", error = e))?;
    let json: serde_json::Value =
        serde_json::from_str(&text).map_err(|e| t!("update.check_failed", error = e))?;
    Ok((pick_newest(&json, current), last_release_tag(&json, current)))
}

/// Commits from `tag` to the running build (its commit, if GitHub knows it;
/// else to the newest commit on main).
fn fetch_commits_since(tag: &str) -> Result<Vec<String>, String> {
    let commit = crate::app::build_info::GIT_COMMIT;
    let heads: Vec<&str> = if commit.len() >= 7 && commit != "unknown" { vec![commit, "main"] } else { vec!["main"] };
    let mut last_err = String::new();
    for head in heads {
        let url = format!("https://api.github.com/repos/{REPO}/compare/{tag}...{head}");
        let got = agent()
            .get(&url)
            .header("Accept", "application/vnd.github+json")
            .call()
            .map_err(|e| e.to_string())
            .and_then(|mut r| r.body_mut().read_to_string().map_err(|e| e.to_string()))
            .and_then(|t| serde_json::from_str::<serde_json::Value>(&t).map_err(|e| e.to_string()));
        match got.map(|j| compare_commits(&j)) {
            Ok(Some(c)) => return Ok(c),
            Ok(None) => last_err = "no commits".into(),
            Err(e) => last_err = e,
        }
    }
    Err(t!("update.commits_failed", error = last_err))
}

fn get_text(url: &str) -> Result<String, String> {
    agent()
        .get(url)
        .call()
        .map_err(|e| t!("update.download_failed", error = e))?
        .body_mut()
        .read_to_string()
        .map_err(|e| t!("update.download_failed", error = e))
}

/// Download into a temporary file next to `target`, check its SHA-256, make
/// it executable and move it over `target`. The running program keeps its
/// open copy; the next start runs the new one.
fn download_and_replace(
    release: &ReleaseInfo,
    target: &Path,
    progress: impl Fn(u64, u64),
) -> Result<(), String> {
    let asset = release.appimage.as_ref().ok_or_else(|| t!("update.no_asset").to_string())?;
    let want = match &asset.digest {
        Some(d) => d.clone(),
        None => {
            let sum = release.sha256.as_ref().ok_or_else(|| t!("update.no_checksum").to_string())?;
            parse_sha256_line(&get_text(&sum.url)?).ok_or_else(|| t!("update.no_checksum").to_string())?
        }
    };

    let dir = target.parent().ok_or_else(|| t!("update.not_writable", path = target.display()))?;
    let tmp = dir.join(format!(".{}.part", asset.name));
    let result = (|| {
        let mut file = std::fs::File::create(&tmp)
            .map_err(|_| t!("update.not_writable", path = dir.display()))?;
        let mut resp = agent()
            .get(&asset.url)
            .call()
            .map_err(|e| t!("update.download_failed", error = e))?;
        let total = resp
            .headers()
            .get("content-length")
            .and_then(|v| v.to_str().ok())
            .and_then(|v| v.parse().ok())
            .unwrap_or(asset.size);
        let mut reader = resp.body_mut().with_config().limit(u64::MAX).reader();
        let mut hasher = Sha256::new();
        let mut buf = vec![0u8; 1 << 16];
        let mut done = 0u64;
        let mut last = 0u64;
        loop {
            let n = reader.read(&mut buf).map_err(|e| t!("update.download_failed", error = e))?;
            if n == 0 {
                break;
            }
            hasher.update(&buf[..n]);
            file.write_all(&buf[..n]).map_err(|e| t!("update.download_failed", error = e))?;
            done += n as u64;
            if done - last >= 1 << 20 {
                last = done;
                progress(done, total);
            }
        }
        file.sync_all().map_err(|e| t!("update.download_failed", error = e))?;
        drop(file);
        let got = format!("{:x}", hasher.finalize());
        if got != want {
            return Err(t!("update.checksum_mismatch").to_string());
        }
        #[cfg(unix)]
        {
            use std::os::unix::fs::PermissionsExt;
            std::fs::set_permissions(&tmp, std::fs::Permissions::from_mode(0o755))
                .map_err(|e| t!("update.download_failed", error = e))?;
        }
        std::fs::rename(&tmp, target).map_err(|_| t!("update.not_writable", path = target.display()))
    })();
    if result.is_err() {
        let _ = std::fs::remove_file(&tmp);
    }
    result
}

/// The new program, started once this one has ended.
static RESTART: std::sync::Mutex<Option<PathBuf>> = std::sync::Mutex::new(None);

/// Close this program and start the new one after it ([`start_new_program`]):
/// the settings are saved as it ends, the new one reads them at its start.
pub fn restart(ctx: &egui::Context, path: &Path) -> Result<(), String> {
    let file = std::fs::metadata(path).map_err(|e| t!("update.restart_failed", error = e))?;
    if !file.is_file() {
        return Err(t!("update.restart_failed", error = path.display()));
    }
    *RESTART.lock().unwrap() = Some(path.to_path_buf());
    ctx.send_viewport_cmd(egui::ViewportCommand::Close);
    Ok(())
}

/// Quitting was cancelled: no new program either.
pub fn cancel_restart() {
    RESTART.lock().unwrap().take();
}

/// The window is closed and the settings are saved: start the new program if
/// one was asked for.
pub fn start_new_program() {
    let Some(path) = RESTART.lock().unwrap().take() else { return };
    if let Err(e) = std::process::Command::new(&path).spawn() {
        eprintln!("cam-develop: {}", t!("update.restart_failed", error = e));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn v(s: &str) -> Version {
        Version::parse(s).unwrap()
    }

    #[test]
    fn notes_are_shown_in_one_language() {
        let both = "*English text below.*\r\n\r\n## Neu\r\n\r\n- **English** heißt nicht # English\r\n\r\n---\r\n\r\n# English\r\n\r\n## New\r\n\r\n- one\r\n";
        for text in [both.to_string(), both.replace('\r', "")] {
            let (de, en) = (notes_in(&text, "de"), notes_in(&text, "en"));
            assert!(de.starts_with("## Neu") && de.ends_with("# English") && !de.contains("text below") && !de.contains("---"), "{de}");
            assert!(en.starts_with("## New") && en.ends_with("- one"), "{en}");
            assert_eq!(notes_in(&text, "fr"), en);
        }
        for code in ["de", "en"] {
            assert_eq!(notes_in("## Neu\n\n- eins\n", code), "## Neu\n\n- eins");
            assert_eq!(notes_in("", code), "");
        }
    }

    #[test]
    fn versions_parse_and_order_by_build() {
        assert_eq!(v("v0.2.5395"), Version { major: 0, minor: 2, build: 5395 });
        assert_eq!(v("0.2.12"), Version { major: 0, minor: 2, build: 12 });
        assert!(Version::parse("v0.2").is_none());
        assert!(Version::parse("v0.2.3.4").is_none());
        assert!(Version::parse("continuous").is_none());
        assert!(v("0.2.1244") < v("0.2.5395"));
        assert!(v("0.2.9999") < v("0.3.1"));
        assert!(Version::current().is_some());
    }

    fn release(tag: &str, draft: bool, pre: bool) -> serde_json::Value {
        let name = format!("cam-develop-{}-x86_64.AppImage", tag.trim_start_matches('v'));
        serde_json::json!({
            "tag_name": tag, "name": format!("cam-develop {tag}"), "draft": draft, "prerelease": pre,
            "body": "notes", "html_url": format!("https://github.com/{REPO}/releases/tag/{tag}"),
            "assets": [
                {"name": name, "browser_download_url": format!("https://x/{name}"), "size": 100,
                 "digest": format!("sha256:{}", "ab".repeat(32))},
                {"name": format!("{name}.sha256"), "browser_download_url": format!("https://x/{name}.sha256"), "size": 90},
                {"name": format!("{name}.zsync"), "browser_download_url": format!("https://x/{name}.zsync"), "size": 10},
            ]
        })
    }

    #[test]
    fn newest_release_above_the_running_one_prereleases_included() {
        let list = serde_json::json!([
            release("v0.2.5395", false, true),
            release("v0.2.6000", true, false),
            release("v0.2.5500", false, true),
            release("nightly", false, true),
            release("v0.2.1244", false, true),
        ]);
        let r = pick_newest(&list, v("0.2.5420")).unwrap();
        assert_eq!(r.version, v("0.2.5500"), "drafts are skipped, pre-releases count");
        assert_eq!(r.appimage.as_ref().unwrap().name, "cam-develop-0.2.5500-x86_64.AppImage");
        assert_eq!(r.sha256.as_ref().unwrap().name, "cam-develop-0.2.5500-x86_64.AppImage.sha256");
        assert!(r.page_url.ends_with("/v0.2.5500"));
        assert!(r.installable());
        assert_eq!(r.appimage.as_ref().unwrap().digest.as_deref(), Some("ab".repeat(32).as_str()));
        assert!(pick_newest(&list, v("0.2.5500")).is_none(), "same version is no update");
        assert!(pick_newest(&serde_json::json!({"message": "rate limit"}), v("0.2.1")).is_none());
    }

    #[test]
    fn fixed_name_copy_is_not_taken_for_the_update() {
        let mut r = release("v0.3.1700", false, false);
        let copy = serde_json::json!({"name": "cam-develop-x86_64.AppImage",
            "browser_download_url": "https://x/cam-develop-x86_64.AppImage", "size": 100});
        r["assets"].as_array_mut().unwrap().insert(0, copy);
        let got = pick_newest(&serde_json::json!([r]), v("0.3.1")).unwrap();
        assert_eq!(got.appimage.as_ref().unwrap().name, "cam-develop-0.3.1700-x86_64.AppImage");
        assert_eq!(got.sha256.as_ref().unwrap().name, "cam-develop-0.3.1700-x86_64.AppImage.sha256");
    }

    /// The new file name is taken, whatever the order; a release with the
    /// earlier name alone still counts.
    #[test]
    fn appimage_is_found_under_the_new_and_the_earlier_name() {
        let old = release("v0.8.3", false, false);
        let mut both = old.clone();
        let assets = both["assets"].as_array_mut().unwrap();
        for a in old["assets"].as_array().unwrap() {
            let text = a.to_string().replace("cam-develop-", "CAMbene-");
            assets.push(serde_json::from_str(&text).unwrap());
        }
        let name = |r: &serde_json::Value| {
            let got = pick_newest(&serde_json::json!([r]), v("0.7.96")).unwrap();
            assert!(got.installable());
            (got.appimage.unwrap().name, got.sha256.unwrap().name)
        };
        let new = "CAMbene-0.8.3-x86_64.AppImage";
        assert_eq!(name(&both), (new.into(), format!("{new}.sha256")));
        assert_eq!(name(&old).0, "cam-develop-0.8.3-x86_64.AppImage");
    }

    #[test]
    fn release_without_checksum_has_no_sha256_asset() {
        let mut r = release("v0.2.7000", false, false);
        r["assets"].as_array_mut().unwrap().remove(1);
        let got = pick_newest(&serde_json::json!([r.clone()]), v("0.2.1")).unwrap();
        assert!(got.appimage.is_some());
        assert!(got.sha256.is_none());
        assert!(got.installable(), "GitHub's digest is enough");
        r["assets"][0]["digest"] = serde_json::Value::Null;
        let got = pick_newest(&serde_json::json!([r]), v("0.2.1")).unwrap();
        assert!(!got.installable(), "no checksum at all: only the release page");
    }

    /// Talks to GitHub and downloads a real release (~21 MB):
    /// `cargo test --release -- --ignored updater::tests::live`.
    #[test]
    #[ignore]
    fn live_check_and_download_of_a_real_release() {
        let json: serde_json::Value = serde_json::from_str(
            &agent()
                .get(&format!("https://api.github.com/repos/{REPO}/releases?per_page=30"))
                .call()
                .unwrap()
                .body_mut()
                .read_to_string()
                .unwrap(),
        )
        .unwrap();
        let r = pick_newest(&json, v("0.2.0")).expect("a release above 0.2.0");
        assert!(!r.changes.is_empty());
        // Commits since the last release, from GitHub's compare.
        let tag = last_release_tag(&json, v("99.0.0")).expect("a release");
        let commits = fetch_commits_since(&tag).unwrap();
        assert!(!commits.is_empty(), "commits since {tag}");
        assert!(commits.iter().all(|c| !c.contains('\n')));
        assert!(r.installable(), "{r:?}");
        let dir = tempfile::tempdir().unwrap();
        let target = dir.path().join("cam-develop.AppImage");
        std::fs::write(&target, b"old").unwrap();
        download_and_replace(&r, &target, |_, _| {}).unwrap();
        let bytes = std::fs::read(&target).unwrap();
        assert_eq!(bytes.len() as u64, r.appimage.as_ref().unwrap().size);
        let want = r.appimage.as_ref().unwrap().digest.clone().unwrap();
        assert_eq!(format!("{:x}", Sha256::digest(&bytes)), want);
        assert_eq!(std::fs::read_dir(dir.path()).unwrap().count(), 1, "no .part file left");
        // A wrong checksum discards the download and keeps the old file.
        let mut bad = r.clone();
        bad.appimage.as_mut().unwrap().digest = Some("0".repeat(64));
        std::fs::write(&target, b"old").unwrap();
        assert!(download_and_replace(&bad, &target, |_, _| {}).is_err());
        assert_eq!(std::fs::read(&target).unwrap(), b"old");
        assert_eq!(std::fs::read_dir(dir.path()).unwrap().count(), 1);
    }

    #[test]
    fn changes_since_the_running_version_newest_first() {
        let list = serde_json::json!([
            release("v0.2.1244", false, true),
            release("v0.3.20", false, true),
            release("v0.3.5", false, true),
            release("v0.3.9", true, false),
            release("v0.2.5395", false, true),
        ]);
        let r = pick_newest(&list, v("0.2.5395")).unwrap();
        assert_eq!(r.version, v("0.3.20"));
        let vs: Vec<Version> = r.changes.iter().map(|c| c.version).collect();
        assert_eq!(vs, vec![v("0.3.20"), v("0.3.5")], "every newer release, no draft, newest first");
        assert_eq!(r.changes[0].notes, "notes");
        assert_eq!(last_release_tag(&list, v("0.3.12")).as_deref(), Some("v0.3.5"));
        assert_eq!(last_release_tag(&list, v("0.3.1")).as_deref(), Some("v0.2.5395"));
        assert_eq!(last_release_tag(&list, v("0.1.1")), None);
    }

    #[test]
    fn compare_answer_gives_first_lines_newest_first() {
        let j = serde_json::json!({"commits": [
            {"commit": {"message": "older change\n\nbody"}},
            {"commit": {"message": "newer change\n\nCo-Authored-By: x"}},
        ]});
        assert_eq!(compare_commits(&j).unwrap(), vec!["newer change", "older change"]);
        assert!(compare_commits(&serde_json::json!({"message": "Not Found"})).is_none());
    }

    #[test]
    fn checksum_line_as_sha256sum_writes_it() {
        let h = "a".repeat(64);
        assert_eq!(parse_sha256_line(&format!("{h}  cam-develop-0.2.1-x86_64.AppImage\n")), Some(h.clone()));
        assert_eq!(parse_sha256_line(&h.to_uppercase()), Some(h));
        assert!(parse_sha256_line("xyz  file").is_none());
        assert!(parse_sha256_line("").is_none());
    }
}

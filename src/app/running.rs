//! Programs that are running and the model each has open, so a second start
//! with the same file (a CAD sending its part again) goes to the
//! window that has it instead of opening another one. Another STEP file goes
//! to an open window too, which asks: the changed state of its part, or a
//! window of its own ([`open_window`]).
//!
//! Plain files in `running` of the data folder, the same on every system, no
//! port and no socket. Each program has, by its process number:
//! - `<pid>.lock`, locked while it runs. The system lets go of the lock when
//!   the program ends, also after a crash: a file that can be locked belongs
//!   to nobody any more.
//! - `<pid>.model`, the model file it has open.
//! - `<pid>.ask`, written by a second start: that model was sent again. The
//!   running program removes it, which is the answer.
//!
//! Whatever goes wrong here ends in what happens without it: another window.

use std::fs::{File, TryLockError};
use std::io;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

/// How often a running program looks for `<pid>.ask`.
const LOOK: Duration = Duration::from_millis(250);
/// How long a second start waits for the answer.
const ANSWER: Duration = Duration::from_secs(3);

fn folder() -> Option<PathBuf> {
    Some(crate::cam::tool_library::data_dir()?.join("running"))
}

/// Written whole or not at all: the other program never reads half a path.
fn write_whole(file: &Path, text: &str) -> io::Result<()> {
    let tmp = file.with_extension(format!("{}.tmp", std::process::id()));
    std::fs::write(&tmp, text)?;
    std::fs::rename(&tmp, file).inspect_err(|_| {
        let _ = std::fs::remove_file(&tmp);
    })
}

/// The path as text both programs write the same way (`None`: no such file,
/// or a name that is not text).
fn name_of(model: &Path) -> Option<String> {
    model.canonicalize().ok()?.to_str().map(str::to_string)
}

/// Whether the program with this lock file is still there.
fn alive(lock: &Path) -> bool {
    File::open(lock).is_ok_and(|f| matches!(f.try_lock(), Err(TryLockError::WouldBlock)))
}

/// This program among those running.
pub struct Running {
    base: PathBuf,
    /// Held as long as the program runs.
    _lock: File,
    /// What `<pid>.model` was written for.
    told: Option<PathBuf>,
    asked: Arc<Mutex<Vec<PathBuf>>>,
    end: Arc<AtomicBool>,
}

impl Running {
    /// Enter this program; `wake` is called (on a thread of its own) when
    /// its model was sent again.
    pub fn enter(wake: impl Fn() + Send + 'static) -> Option<Self> {
        Self::enter_in(&folder()?, std::process::id(), wake).ok()
    }

    fn enter_in(dir: &Path, pid: u32, wake: impl Fn() + Send + 'static) -> io::Result<Self> {
        std::fs::create_dir_all(dir)?;
        sweep(dir);
        let base = dir.join(pid.to_string());
        // Left by an earlier program with the same number.
        for ext in ["model", "ask"] {
            let _ = std::fs::remove_file(base.with_extension(ext));
        }
        let lock = File::create(base.with_extension("lock"))?;
        lock.try_lock().map_err(io::Error::from)?;
        let asked = Arc::new(Mutex::new(Vec::new()));
        let end = Arc::new(AtomicBool::new(false));
        let me = Self { base: base.clone(), _lock: lock, told: None, asked: asked.clone(), end: end.clone() };
        // A thread, not the frames: a window at rest draws none.
        std::thread::Builder::new().name("running".into()).spawn(move || {
            let ask = base.with_extension("ask");
            while !end.load(Ordering::Relaxed) {
                if let Ok(text) = std::fs::read_to_string(&ask)
                    && std::fs::remove_file(&ask).is_ok()
                {
                    asked.lock().unwrap().push(PathBuf::from(text));
                    wake();
                }
                std::thread::sleep(LOOK);
            }
        })?;
        Ok(me)
    }

    /// The model open now; called every frame, writes only when it changed.
    pub fn tell(&mut self, model: Option<PathBuf>) {
        if self.told == model {
            return;
        }
        let file = self.base.with_extension("model");
        // Only STEP files can be loaded again into the plan.
        let done = match model.as_ref().filter(|p| is_step(p)).and_then(|p| name_of(p)) {
            Some(name) => write_whole(&file, &name).is_ok(),
            None => false,
        };
        if !done {
            let _ = std::fs::remove_file(&file);
        }
        self.told = model;
    }

    /// The models sent since the last call, in their order.
    pub fn asked(&self) -> Vec<PathBuf> {
        std::mem::take(&mut *self.asked.lock().unwrap())
    }
}

impl Drop for Running {
    fn drop(&mut self) {
        self.end.store(true, Ordering::Relaxed);
        for ext in ["model", "ask"] {
            let _ = std::fs::remove_file(self.base.with_extension(ext));
        }
        // The lock file itself goes with the next start (sweep): Windows
        // may refuse to delete it while it is open here.
    }
}

/// Whether `a` and `b` are the same file.
pub fn same_file(a: &Path, b: &Path) -> bool {
    a == b || matches!((name_of(a), name_of(b)), (Some(x), Some(y)) if x == y)
}

fn is_step(p: &Path) -> bool {
    p.extension().is_some_and(|e| e.eq_ignore_ascii_case("step") || e.eq_ignore_ascii_case("stp"))
}

/// The design a sent file is of, as far as its name tells: SolidCraft puts
/// `-` and 16 hex digits behind it, others for every choice of bodies.
fn design(model: &Path) -> Option<&str> {
    let stem = model.file_stem()?.to_str()?;
    Some(match stem.rsplit_once('-') {
        Some((name, hash)) if hash.len() == 16 && hash.bytes().all(|b| b.is_ascii_hexdigit()) => name,
        _ => stem,
    })
}

fn locks(dir: &Path) -> Vec<PathBuf> {
    let Ok(entries) = std::fs::read_dir(dir) else { return Vec::new() };
    entries.flatten().map(|e| e.path()).filter(|p| p.extension().is_some_and(|e| e == "lock")).collect()
}

/// Remove what programs left that no longer run.
fn sweep(dir: &Path) {
    for lock in locks(dir) {
        if !alive(&lock) {
            for ext in ["model", "ask", "lock"] {
                let _ = std::fs::remove_file(lock.with_extension(ext));
            }
        }
    }
}

/// Start the program once more with `model` in a window of its own, whatever
/// the open ones have.
pub fn open_window(model: &Path) -> io::Result<()> {
    // The AppImage itself: what it unpacked goes when this window closes.
    let program = match crate::app::updater::Updater::appimage_path() {
        Some(p) => p,
        None => std::env::current_exe()?,
    };
    let mut child = std::process::Command::new(program).arg("--open").arg(model).arg(NEW_WINDOW).spawn()?;
    // Its end is taken note of, or it stays in the process list.
    std::thread::Builder::new().name("window".into()).spawn(move || child.wait())?;
    Ok(())
}

/// Not handed to an open window.
pub const NEW_WINDOW: &str = "--new-window";

/// A second start with `model`: hand it to the running program that has it
/// open, else to the one it most likely belongs to (same folder and design,
/// same folder, the model loaded last). `true`: that one took it, this start
/// is done.
pub fn hand_over(model: &Path) -> bool {
    folder().is_some_and(|dir| hand_over_in(&dir, model, ANSWER))
}

fn hand_over_in(dir: &Path, model: &Path, patience: Duration) -> bool {
    let Some(name) = name_of(model) else { return false };
    if !is_step(Path::new(&name)) {
        return false;
    }
    let new = Path::new(&name);
    let best = locks(dir)
        .into_iter()
        .filter_map(|lock| {
            let file = lock.with_extension("model");
            let has = PathBuf::from(std::fs::read_to_string(&file).ok()?);
            let since = std::fs::metadata(&file).and_then(|m| m.modified()).ok()?;
            let beside = has.parent() == new.parent();
            alive(&lock).then(|| ((has == new, beside && design(&has) == design(new), beside, since), lock))
        })
        .max_by_key(|(rank, _)| *rank);
    best.is_some_and(|(_, lock)| ask(&lock.with_extension("ask"), &name, patience))
}

fn ask(file: &Path, name: &str, patience: Duration) -> bool {
    if write_whole(file, name).is_err() {
        return false;
    }
    let until = Instant::now() + patience;
    while Instant::now() < until {
        if !file.exists() {
            return true;
        }
        std::thread::sleep(Duration::from_millis(30));
    }
    // Taken back; already gone: it was taken in the last moment after all.
    matches!(std::fs::remove_file(file), Err(e) if e.kind() == io::ErrorKind::NotFound)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn part(dir: &Path, name: &str) -> PathBuf {
        let p = dir.join(name);
        std::fs::write(&p, "x").unwrap();
        p
    }

    fn wait_for(r: &Running) -> Option<PathBuf> {
        (0..100).find_map(|_| {
            std::thread::sleep(Duration::from_millis(20));
            r.asked().pop()
        })
    }

    #[test]
    fn the_same_file_goes_to_the_program_that_has_it() {
        let tmp = tempfile::tempdir().unwrap();
        let dir = tmp.path().join("running");
        let (a, b) = (part(tmp.path(), "a.step"), part(tmp.path(), "b.step"));
        let short = Duration::from_millis(600);
        assert!(!hand_over_in(&dir, &a, short), "nobody runs");
        let mut one = Running::enter_in(&dir, 1, || {}).unwrap();
        let mut two = Running::enter_in(&dir, 2, || {}).unwrap();
        assert!(!hand_over_in(&dir, &a, short), "nobody has it open");
        one.tell(Some(b.clone()));
        two.tell(Some(a.clone()));
        // Sent again: the file is a new one under the old name.
        std::fs::write(tmp.path().join("new"), "y").unwrap();
        std::fs::rename(tmp.path().join("new"), &a).unwrap();
        // Another way to write the same path.
        let other = tmp.path().join("running").join("..").join("a.step");
        assert!(hand_over_in(&dir, &other, short));
        assert!(wait_for(&two).is_some_and(|p| same_file(&p, &a)));
        assert!(one.asked().is_empty() && two.asked().is_empty(), "once, and only there");
        // A mesh is not given, nor anything to a window without a STEP file.
        two.tell(Some(part(tmp.path(), "c.stl")));
        assert!(!hand_over_in(&dir, &tmp.path().join("c.stl"), short));
        one.tell(None);
        assert!(!hand_over_in(&dir, &a, short) && !hand_over_in(&dir, &b, short));
    }

    #[test]
    fn another_file_goes_to_the_window_it_belongs_to() {
        let tmp = tempfile::tempdir().unwrap();
        let (dir, sent) = (tmp.path().join("running"), tmp.path().join("sent"));
        std::fs::create_dir_all(&sent).unwrap();
        let short = Duration::from_millis(600);
        let wins: Vec<Running> = [part(&sent, "plate-0123456789abcdef.step"), part(&sent, "lid.step"), part(tmp.path(), "last.step")]
            .into_iter()
            .enumerate()
            .map(|(i, p)| {
                let mut r = Running::enter_in(&dir, i as u32 + 1, || {}).unwrap();
                r.tell(Some(p));
                std::thread::sleep(Duration::from_millis(20));
                r
            })
            .collect();
        let goes = |file: PathBuf, to: usize| {
            assert!(hand_over_in(&dir, &file, short), "{file:?}");
            assert!(wait_for(&wins[to]).is_some_and(|p| same_file(&p, &file)), "{file:?} to {to}");
            assert!(wins.iter().all(|w| w.asked().is_empty()), "{file:?} once");
        };
        // The same design with other bodies, the same folder, anywhere.
        goes(part(&sent, "plate-fedcba9876543210.step"), 0);
        goes(part(&sent, "new.step"), 1);
        let far = tmp.path().join("far");
        std::fs::create_dir_all(&far).unwrap();
        goes(part(&far, "plate.STP"), 2);
    }

    #[test]
    fn a_program_that_ended_or_does_not_answer_gets_nothing() {
        let tmp = tempfile::tempdir().unwrap();
        let dir = tmp.path().join("running");
        let a = part(tmp.path(), "a.step");
        let short = Duration::from_millis(100);
        // Crashed: its files are there, the lock is not held.
        std::fs::create_dir_all(&dir).unwrap();
        std::fs::write(dir.join("7.lock"), "").unwrap();
        std::fs::write(dir.join("7.model"), name_of(&a).unwrap()).unwrap();
        assert!(!hand_over_in(&dir, &a, short) && !dir.join("7.ask").exists());
        // Locked but hanging: the question is taken back.
        let held = File::open(dir.join("7.lock")).unwrap();
        held.lock().unwrap();
        assert!(!hand_over_in(&dir, &a, short) && !dir.join("7.ask").exists());
        // The next start clears away what is left, not what runs.
        let mut one = Running::enter_in(&dir, 1, || {}).unwrap();
        one.tell(Some(a.clone()));
        assert!(dir.join("7.model").exists());
        drop(held);
        let two = Running::enter_in(&dir, 2, || {}).unwrap();
        assert!(!dir.join("7.model").exists() && !dir.join("7.lock").exists() && dir.join("1.model").exists());
        drop((one, two));
        assert!(!hand_over_in(&dir, &a, short));
    }
}

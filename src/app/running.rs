//! Programs that are running and the model each has open, so a second start
//! with `--open` of the same file (a CAD sending its part again) goes to the
//! window that has it instead of opening another one.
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
    asked: Arc<Mutex<Option<PathBuf>>>,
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
        let asked = Arc::new(Mutex::new(None));
        let end = Arc::new(AtomicBool::new(false));
        let me = Self { base: base.clone(), _lock: lock, told: None, asked: asked.clone(), end: end.clone() };
        // A thread, not the frames: a window at rest draws none.
        std::thread::Builder::new().name("running".into()).spawn(move || {
            let ask = base.with_extension("ask");
            while !end.load(Ordering::Relaxed) {
                if let Ok(text) = std::fs::read_to_string(&ask)
                    && std::fs::remove_file(&ask).is_ok()
                {
                    *asked.lock().unwrap() = Some(PathBuf::from(text));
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
        let step = |p: &&PathBuf| p.extension().is_some_and(|e| e.eq_ignore_ascii_case("step") || e.eq_ignore_ascii_case("stp"));
        let done = match model.as_ref().filter(step).and_then(|p| name_of(p)) {
            Some(name) => write_whole(&file, &name).is_ok(),
            None => false,
        };
        if !done {
            let _ = std::fs::remove_file(&file);
        }
        self.told = model;
    }

    /// The model that was sent again since the last call.
    pub fn asked(&self) -> Option<PathBuf> {
        self.asked.lock().unwrap().take()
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

/// A second start with `model`: hand it to the running program that has it
/// open. `true`: that one took it, this start is done.
pub fn hand_over(model: &Path) -> bool {
    folder().is_some_and(|dir| hand_over_in(&dir, model, ANSWER))
}

fn hand_over_in(dir: &Path, model: &Path, patience: Duration) -> bool {
    let Some(name) = name_of(model) else { return false };
    locks(dir).into_iter().any(|lock| {
        std::fs::read_to_string(lock.with_extension("model")).is_ok_and(|m| m == name) && alive(&lock) && ask(&lock.with_extension("ask"), &name, patience)
    })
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
            r.asked()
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
        assert!(one.asked().is_none() && two.asked().is_none(), "once, and only there");
        // Another part, a mesh, none: not given.
        two.tell(Some(part(tmp.path(), "c.stl")));
        assert!(!hand_over_in(&dir, &a, short) && !hand_over_in(&dir, &tmp.path().join("c.stl"), short));
        one.tell(None);
        assert!(!hand_over_in(&dir, &b, short));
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

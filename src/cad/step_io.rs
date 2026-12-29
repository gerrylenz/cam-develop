//! STEP read / write through OCCT, one at a time per process.
//!
//! OCCT's STEP translator (XSControl / StepData) fills global data lazily and
//! unguarded: the first `STEPControl_Reader` runs `Interface_Static::Standards`,
//! the first parse registers the reader libraries
//! (`Interface_FileReaderTool::RecognizeByLib`). Two threads reading or
//! writing STEP at once crashed the process (SIGSEGV in the test runs, both
//! places seen in core dumps). Every STEP read and write therefore holds one
//! process-wide lock; meshing, recognition and everything else stay parallel.
//! (The app imports in a child process — see `import_worker` — so it is
//! affected only where it reads STEP in-process.)

use opencascade::primitives::Shape;
use std::path::Path;
use std::sync::Mutex;

static STEP_LOCK: Mutex<()> = Mutex::new(());

fn locked<T>(f: impl FnOnce() -> T) -> T {
    // A panic inside OCCT under the lock leaves no broken state of ours.
    let _guard = STEP_LOCK.lock().unwrap_or_else(|p| p.into_inner());
    f()
}

/// `Shape::read_step` under the process-wide STEP lock.
pub fn read_step(path: &Path) -> Result<Shape, String> {
    locked(|| Shape::read_step(path).map_err(|e| e.to_string()))
}

/// Several bodies into one file, under the process-wide STEP lock.
pub fn write_all_step(shapes: &[Shape], path: &Path) -> Result<(), String> {
    locked(|| Shape::write_all_step(shapes, path).map_err(|e| e.to_string()))
}

/// `Shape::write_step` under the process-wide STEP lock.
pub fn write_step(shape: &Shape, path: &Path) -> Result<(), String> {
    locked(|| shape.write_step(path).map_err(|e| e.to_string()))
}

#[cfg(test)]
mod tests {
    use crate::cad::kernel::OcctKernel;
    use crate::cad::step_importer::StepImporter;
    use std::path::Path;

    /// Child of [`first_step_access_in_parallel_threads_does_not_crash`]:
    /// 8 threads import a STEP file at the same moment (the first STEP access
    /// of this process).
    #[test]
    #[ignore = "child process of the stress test"]
    fn parallel_first_step_import_child() {
        let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/box.step");
        let barrier = std::sync::Arc::new(std::sync::Barrier::new(8));
        let handles: Vec<_> = (0..8)
            .map(|_| {
                let (p, b) = (p.clone(), barrier.clone());
                std::thread::spawn(move || {
                    b.wait();
                    StepImporter::new(OcctKernel::new()).import(&p, 0.5).expect("import");
                })
            })
            .collect();
        for h in handles {
            h.join().expect("thread");
        }
    }

    /// The first STEP access of a process from 8 threads at once, 10 fresh
    /// processes: none may crash (OCCT's STEP translator is not thread safe).
    #[test]
    fn first_step_access_in_parallel_threads_does_not_crash() {
        let exe = std::env::current_exe().expect("test binary");
        let mut crashed = Vec::new();
        for i in 0..10 {
            let out = std::process::Command::new(&exe)
                .args(["--exact", "cad::step_io::tests::parallel_first_step_import_child", "--ignored", "--quiet", "--test-threads=1"])
                .output()
                .expect("run child");
            if !out.status.success() {
                crashed.push((i, out.status));
            }
        }
        assert!(crashed.is_empty(), "child runs failed: {crashed:?}");
    }
}

//! STEP import runs in a child process so OCCT crashes cannot kill the GUI.

use crate::cad::geometry::CadDocument;
use crate::cad::kernel::{CadError, OcctKernel};
use crate::cad::step_importer::StepImporter;
use crate::scene::scene::Scene;
use serde::{Deserialize, Serialize};
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::time::Duration;

#[derive(Debug, Serialize, Deserialize)]
pub struct ImportArtifact {
    pub document: CadDocument,
    pub scene: Scene,
    pub duration_secs: f64,
}

#[derive(Debug, Serialize, Deserialize)]
pub enum WorkerResult {
    Ok(ImportArtifact),
    Err(String),
}

/// GUI-side: spawn this binary as `--import-worker <step> <out.bin> <tol>`.
pub fn import_via_subprocess(
    step_path: &Path,
    tolerance: f64,
) -> Result<(CadDocument, Scene, Duration), CadError> {
    import_via_subprocess_posed(step_path, tolerance, None)
}

/// Pose argument of the worker: `pose:` + the 16 column-major values.
pub fn pose_arg(m: glam::DMat4) -> String {
    let v: Vec<String> = m.to_cols_array().iter().map(|x| format!("{x:.17e}")).collect();
    format!("pose:{}", v.join(","))
}

/// The pose of a `pose:` argument.
pub fn parse_pose_arg(s: &str) -> Option<glam::DMat4> {
    let v: Vec<f64> = s.strip_prefix("pose:")?.split(',').map(|x| x.parse().ok()).collect::<Option<_>>()?;
    (v.len() == 16).then(|| glam::DMat4::from_cols_slice(&v))
}

/// [`import_via_subprocess`] with the model placed by `pose`.
pub fn import_via_subprocess_posed(
    step_path: &Path,
    tolerance: f64,
    pose: Option<glam::DMat4>,
) -> Result<(CadDocument, Scene, Duration), CadError> {
    let exe = std::env::current_exe().map_err(|e| CadError::Other(e.to_string()))?;
    let out = tempfile::Builder::new()
        .prefix("cam-import-")
        .suffix(".bin")
        .tempfile()
        .map_err(|e| CadError::Other(e.to_string()))?;
    let out_path = out.path().to_path_buf();

    // IMPORTANT: do not pipe stderr/stdout without a reader — OCCT can fill the
    // pipe and deadlock the worker while the parent waits on `.status()`.
    let status = Command::new(&exe)
        .arg("--import-worker")
        .arg(step_path)
        .arg(&out_path)
        .arg(tolerance.to_string())
        .args(pose.map(pose_arg))
        .stdin(Stdio::null())
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .env("CAM_IMPORT_WORKER", "1")
        .status()
        .map_err(|e| CadError::Other(format!("Import-Worker starten fehlgeschlagen: {e}")))?;

    // Always try to read the artifact — worker writes it even on logical errors
    // (exit 2). Only treat missing/unreadable output as hard crash.
    let bytes = match std::fs::read(&out_path) {
        Ok(b) if !b.is_empty() => b,
        Ok(_) | Err(_) => {
            let code = status.code().unwrap_or(-1);
            #[cfg(unix)]
            let signal = {
                use std::os::unix::process::ExitStatusExt;
                status
                    .signal()
                    .map(|s| format!(" signal={s}"))
                    .unwrap_or_default()
            };
            #[cfg(not(unix))]
            let signal = String::new();
            let _ = std::fs::write(
                "/tmp/cam-import-last-error.log",
                format!(
                    "worker failed: exit={code}{signal}\nstep={}\ntol={tolerance}\nexe={}\n",
                    step_path.display(),
                    exe.display()
                ),
            );
            return Err(CadError::StepRead(format!(
                "Import-Worker lieferte kein Ergebnis (exit {code}{signal}). \
                 STEP-Datei oder OCCT-Fehler — Details: /tmp/cam-import-last-error.log"
            )));
        }
    };

    // Keep tempfile alive until after read.
    drop(out);

    let result: WorkerResult = bincode::deserialize(&bytes)
        .map_err(|e| CadError::Other(format!("Import-Ergebnis lesen: {e}")))?;

    match result {
        WorkerResult::Ok(mut artifact) => {
            artifact.scene.reindex();
            let duration = Duration::from_secs_f64(artifact.duration_secs.max(0.0));
            Ok((artifact.document, artifact.scene, duration))
        }
        WorkerResult::Err(msg) => Err(CadError::StepRead(msg)),
    }
}

/// Child-process entry: import STEP, write bincode, `_exit` (skip OCCT atexit).
pub fn run_worker(step: PathBuf, out: PathBuf, tolerance: f64, pose: Option<glam::DMat4>) -> ! {
    let started = std::time::Instant::now();
    let result = match StepImporter::new(OcctKernel::new()).import_posed(&step, tolerance, pose) {
        Ok((document, scene)) => WorkerResult::Ok(ImportArtifact {
            document,
            scene,
            duration_secs: started.elapsed().as_secs_f64(),
        }),
        Err(err) => WorkerResult::Err(err.to_string()),
    };

    let write_ok = (|| -> Result<(), String> {
        let bytes = bincode::serialize(&result).map_err(|e| e.to_string())?;
        std::fs::write(&out, bytes).map_err(|e| e.to_string())?;
        Ok(())
    })();

    let code = match write_ok {
        Ok(()) => match &result {
            WorkerResult::Ok(_) => 0,
            WorkerResult::Err(_) => 2,
        },
        Err(_) => 3,
    };

    // Skip C++ static destructors — OCCT can throw Standard_OutOfRange on exit.
    unsafe { libc::_exit(code) }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cad::kernel::OcctKernel;
    use crate::cad::step_importer::StepImporter;
    use std::path::PathBuf;

    #[test]
    fn subprocess_imports_box_step() {
        let path = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/box.step");
        if !path.exists() {
            return;
        }
        // Prefer release binary (same layout as GUI). The `cargo test` harness
        // binary is a different artifact and must not deserialize release
        // bincode (cfg(test) / link differences → InvalidTagEncoding).
        // Local install only (never NFS project dist/).
        let cache = std::env::var_os("XDG_CACHE_HOME")
            .map(PathBuf::from)
            .unwrap_or_else(|| PathBuf::from(std::env::var_os("HOME").unwrap()).join(".cache"));
        let exe = cache.join("cam-develop/dist/cam-develop");
        if !exe.exists() {
            return;
        }
        let out = tempfile::Builder::new()
            .prefix("cam-import-test-")
            .suffix(".bin")
            .tempfile()
            .unwrap();
        let status = Command::new(&exe)
            .arg("--import-worker")
            .arg(&path)
            .arg(out.path())
            .arg("0.5")
            .stdin(Stdio::null())
            .stdout(Stdio::null())
            .stderr(Stdio::null())
            .status()
            .expect("spawn worker");
        assert!(status.success(), "worker exit {:?}", status.code());
        let bytes = std::fs::read(out.path()).unwrap();
        assert!(
            bytes.len() > 64,
            "worker artifact too small ({} bytes)",
            bytes.len()
        );
        // Tag 0 = WorkerResult::Ok (bincode u32 LE).
        assert_eq!(bytes[0], 0, "expected WorkerResult::Ok tag");
    }

    #[test]
    fn worker_artifact_roundtrip_in_process() {
        let path = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/box.step");
        if !path.exists() {
            return;
        }
        let (document, scene) = StepImporter::new(OcctKernel::new())
            .import(&path, 0.5)
            .expect("import");
        let artifact = ImportArtifact {
            document,
            scene,
            duration_secs: 0.01,
        };
        let bytes = bincode::serialize(&WorkerResult::Ok(artifact)).expect("serialize");
        let result: WorkerResult = bincode::deserialize(&bytes).expect("deserialize");
        match result {
            WorkerResult::Ok(mut artifact) => {
                artifact.scene.reindex();
                assert_eq!(artifact.document.bodies.len(), 1);
                assert!(!artifact.scene.objects.is_empty());
                assert!(!artifact.scene.render_meshes.is_empty());
            }
            WorkerResult::Err(e) => panic!("roundtrip err: {e}"),
        }
    }

    #[test]
    fn pose_argument_roundtrip() {
        let m = glam::DMat4::from_rotation_translation(glam::DQuat::from_rotation_x(1.0), glam::DVec3::new(1.5, -2.0, 3.25));
        assert_eq!(parse_pose_arg(&pose_arg(m)), Some(m));
        assert_eq!(parse_pose_arg("pose:1,2"), None);
    }
}

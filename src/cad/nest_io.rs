//! Plates for the nesting: their outlines from STEP or DXF, and a laid out
//! sheet written as one STEP with every plate in its place. OCCT runs only in
//! a child process (`--nest-read`, `--nest-write`), like every import.

use glam::{DVec2, DVec3};
use opencascade::primitives::Shape;
use serde::{Deserialize, Serialize};
use std::path::{Path, PathBuf};

/// A plate of a file, lying flat with its underside at Z 0.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PlateShape {
    /// Closed rings of its section at half the thickness.
    pub rings: Vec<Vec<[f64; 2]>>,
    pub thickness: f64,
}

impl PlateShape {
    pub fn rings(&self) -> Vec<Vec<DVec2>> {
        self.rings.iter().map(|r| r.iter().map(|p| DVec2::from(*p)).collect()).collect()
    }
}

/// A plate on the sheet: `shape` of `file`, turned about the file's zero,
/// then moved.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PlateAt {
    pub file: PathBuf,
    pub shape: usize,
    pub angle_deg: f64,
    pub at: [f64; 2],
}

#[derive(Debug, Serialize, Deserialize)]
struct WriteJob {
    /// Plate thickness of DXF drawings [mm].
    thickness: f64,
    plates: Vec<PlateAt>,
}

/// The plates of a file laid flat, each with its section: a piece of a DXF
/// each, a STEP as a whole (several bodies in it keep their places).
fn flat_plates(file: &Path, thickness: f64) -> Result<Vec<(Shape, PlateShape)>, String> {
    let dxf = file.extension().is_some_and(|e| e.eq_ignore_ascii_case("dxf"));
    let shapes = if dxf {
        crate::cad::dxf::plate_shapes(&crate::cad::dxf::read_dxf(file)?, thickness)?
    } else {
        vec![Shape::read_step(file).map_err(|e| format!("{e:?}"))?]
    };
    shapes.into_iter().map(flat).collect()
}

fn flat(shape: Shape) -> Result<(Shape, PlateShape), String> {
    // A file of its own each time: the bridge keeps shapes by their path.
    let write = |s: &Shape| {
        let tmp = tempfile::Builder::new().prefix("cam_nest_").suffix(".brep").tempfile().map_err(|e| e.to_string())?;
        s.write_brep_text(tmp.path()).map_err(|e| format!("{e:?}"))?;
        Ok::<_, String>(tmp)
    };
    let measure = |s: &Shape| {
        let tmp = write(s)?;
        crate::cad::occt_cyl::brep_certified_aabb(tmp.path()).ok_or_else(|| t!("plasma.no_brep").to_string())
    };
    let (lo, hi) = measure(&shape)?;
    // Standing on an edge: its shortest side becomes the thickness.
    let size = hi - lo;
    let quarter = std::f64::consts::FRAC_PI_2;
    let shape = if size.z <= size.x.min(size.y) + 1e-6 {
        shape
    } else if size.x <= size.y {
        shape.rotated(DVec3::Y, quarter)
    } else {
        shape.rotated(DVec3::X, quarter)
    };
    let (lo, hi) = measure(&shape)?;
    let shape = shape.translated(DVec3::Z * -lo.z);
    let tmp = write(&shape)?;
    let thickness = hi.z - lo.z;
    let contours = crate::cam::plasma::plate_contours(&crate::cam::plasma::section_polylines(tmp.path(), thickness * 0.5)?);
    if contours.is_empty() {
        return Err(t!("plasma.no_contour").into());
    }
    let rings = contours.iter().map(|c| c.points.iter().map(|p| p.to_array()).collect()).collect();
    Ok((shape, PlateShape { rings, thickness }))
}

/// The laid out sheet as STEP.
fn write_sheet(job: &WriteJob, out: &Path) -> Result<(), String> {
    let mut read: std::collections::HashMap<&Path, Vec<(Shape, PlateShape)>> = Default::default();
    let mut placed = Vec::new();
    for p in &job.plates {
        if !read.contains_key(p.file.as_path()) {
            read.insert(&p.file, flat_plates(&p.file, job.thickness)?);
        }
        let (shape, _) = read[p.file.as_path()].get(p.shape).ok_or_else(|| t!("plasma.nest.file_changed", path = p.file.display()).to_string())?;
        placed.push(shape.rotated(DVec3::Z, p.angle_deg.to_radians()).translated(DVec3::new(p.at[0], p.at[1], 0.0)));
    }
    Shape::write_all_step(&placed, out).map_err(|e| format!("{e:?}"))
}

/// Child-process entry, when the arguments ask for it. Exit 0: written; else
/// the message is in `<out>.err`.
pub fn run_worker_if_asked() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let (flag, file, out) = match args.as_slice() {
        [flag, file, out, ..] if ["--nest-read", "--nest-write", "--arrange-read", "--arrange-write", "--shape-write", "--drawing-cut"].contains(&flag.as_str()) => (flag, PathBuf::from(file), PathBuf::from(out)),
        _ => return,
    };
    let result = if flag.starts_with("--arrange") {
        crate::cad::arrange::worker(flag, &file, &out, args.get(3).map(String::as_str))
    } else if flag == "--drawing-cut" {
        crate::cad::drawing::worker(&file, &out)
    } else if flag == "--shape-write" {
        crate::cad::shapes::worker(&file, &out)
    } else if flag == "--nest-read" {
        let thickness = args.get(3).and_then(|t| t.parse().ok()).unwrap_or(1.0);
        flat_plates(&file, thickness).and_then(|p| {
            let p: Vec<PlateShape> = p.into_iter().map(|p| p.1).collect();
            serde_json::to_vec(&p).map_err(|e| e.to_string()).and_then(|j| std::fs::write(&out, j).map_err(|e| e.to_string()))
        })
    } else {
        std::fs::read(&file)
            .map_err(|e| e.to_string())
            .and_then(|j| serde_json::from_slice::<WriteJob>(&j).map_err(|e| e.to_string()))
            .and_then(|job| write_sheet(&job, &out))
    };
    let code = match result {
        Ok(()) => 0,
        Err(e) => {
            let _ = std::fs::write(out.with_extension("err"), e);
            2
        }
    };
    unsafe { libc::_exit(code) }
}

pub(super) fn run_child(args: &[&std::ffi::OsStr], out: &Path) -> Result<(), String> {
    let err = out.with_extension("err");
    let exe = std::env::current_exe().map_err(|e| e.to_string())?;
    let null = std::process::Stdio::null;
    let status = std::process::Command::new(exe)
        .args(args)
        .stdin(null())
        .stdout(null())
        .stderr(null())
        .status()
        .map_err(|e| t!("cad.worker_start_failed", e = e).to_string())?;
    if status.success() {
        return Ok(());
    }
    let msg = std::fs::read_to_string(&err).unwrap_or_else(|_| format!("exit {:?}", status.code()));
    let _ = std::fs::remove_file(&err);
    Err(msg)
}

/// GUI side: the plates of `file` (a DXF cut from `thickness`).
pub fn read_plates(file: &Path, thickness: f64) -> Result<Vec<PlateShape>, String> {
    // No second program to call in the tests.
    if cfg!(test) {
        return Ok(flat_plates(file, thickness)?.into_iter().map(|p| p.1).collect());
    }
    let dir = tempfile::tempdir().map_err(|e| e.to_string())?;
    let out = dir.path().join("plates.json");
    run_child(&["--nest-read".as_ref(), file.as_os_str(), out.as_os_str(), thickness.to_string().as_ref()], &out)?;
    serde_json::from_slice(&std::fs::read(&out).map_err(|e| e.to_string())?).map_err(|e| e.to_string())
}

/// GUI side: the sheet `plates` as STEP beside the first plate's file (or in
/// the cache), under a name of its own: a saved project keeps its sheet.
pub fn write_plates(plates: Vec<PlateAt>, thickness: f64, number: usize) -> Result<PathBuf, String> {
    let first = plates.first().map(|p| p.file.clone()).unwrap_or_default();
    let dir = crate::cad::dxf::plate_dir(&first);
    let stem = first.file_stem().map(|s| s.to_string_lossy().into_owned()).unwrap_or_default();
    let out = (1..)
        .map(|k| dir.join(if k == 1 { format!("{stem}_tafel{number}.step") } else { format!("{stem}_tafel{number}_{k}.step") }))
        .find(|p| !p.exists())
        .unwrap();
    let job = WriteJob { thickness, plates };
    if cfg!(test) {
        write_sheet(&job, &out)?;
        return Ok(out);
    }
    let tmp = tempfile::tempdir().map_err(|e| e.to_string())?;
    let file = tmp.path().join("job.json");
    std::fs::write(&file, serde_json::to_vec(&job).map_err(|e| e.to_string())?).map_err(|e| e.to_string())?;
    run_child(&["--nest-write".as_ref(), file.as_os_str(), out.as_os_str()], &out)?;
    Ok(out)
}

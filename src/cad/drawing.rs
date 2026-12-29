//! A drawing (DXF, SVG) put on a part: its outlines are cut into the part as
//! pockets or openings, or cut out of it, so that they become the parts and
//! the part their raw plate. What comes out is a STEP file of its own, taken
//! in by the usual import: features, plan, simulation, plasma and the checks
//! see real geometry. OCCT runs in a child process (`--drawing-cut`), see
//! [`crate::cad::nest_io`].

use crate::cad::arrange::{self, BodyRecord, Record};
use crate::cad::dxf::{Region, Seg};
use glam::{DMat4, DVec2, DVec3};
use opencascade::primitives::{Edge, Face, Shape, Wire};
use serde::{Deserialize, Serialize};
use std::path::{Path, PathBuf};

/// How far the cutter stands over the faces it goes through [mm].
const OVER_MM: f64 = 1.0;

/// A closed outline with the holes in it.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Outline {
    pub outer: Vec<Seg>,
    pub holes: Vec<Vec<Seg>>,
}

impl From<&Region> for Outline {
    fn from(r: &Region) -> Self {
        Self { outer: r.outer.segs.clone(), holes: r.holes.iter().map(|h| h.segs.clone()).collect() }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub enum Work {
    /// Taken out of these bodies of the file (by their place in it).
    Into { model: PathBuf, bodies: Vec<usize> },
    /// The outlines are the parts.
    Out,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CutJob {
    pub work: Work,
    /// Names of the bodies of the model; of the parts: the drawing's.
    pub names: Vec<String>,
    /// From the world, in which the outlines lie, into the file.
    pub to_file: DMat4,
    pub outlines: Vec<Outline>,
    /// From and up to this height.
    pub z: (f64, f64),
}

fn wire(segs: &[Seg], at: &impl Fn(DVec2) -> DVec3, up: DVec3) -> Wire {
    let mut edges = Vec::new();
    for s in segs {
        match s {
            Seg::Line(a, b) => edges.push(Edge::segment(at(*a), at(*b))),
            Seg::Arc { c, r, sweep, .. } if sweep.abs() >= std::f64::consts::TAU - 1e-9 => edges.push(Edge::circle(at(*c), up, *r)),
            Seg::Arc { .. } => edges.push(Edge::arc(at(s.start()), at(s.mid()), at(s.end()))),
            Seg::Curve(p) if s.is_closed() => {
                // Interpolation cannot close on itself: two halves.
                let h = p.len() / 2;
                edges.push(Edge::spline_from_points(p[..=h].iter().map(|q| at(*q)), None));
                let mut back: Vec<DVec3> = p[h..].iter().map(|q| at(*q)).collect();
                *back.last_mut().unwrap() = at(p[0]);
                edges.push(Edge::spline_from_points(back, None));
            }
            Seg::Curve(p) => edges.push(Edge::spline_from_points(p.iter().map(|q| at(*q)), None)),
        }
    }
    Wire::from_edges(&edges)
}

/// The outline as a body from `z.0` to `z.1` (world), in the file's place.
fn solid(o: &Outline, z: (f64, f64), to: DMat4) -> Shape {
    let up = to.transform_vector3(DVec3::Z);
    let drawn = |segs: &[Seg], from: f64, till: f64| -> Shape {
        let at = |p: DVec2| to.transform_point3(p.extend(from));
        Face::from_wire(&wire(segs, &at, up)).extrude(up * (till - from)).into()
    };
    let mut out = drawn(&o.outer, z.0, z.1);
    for h in &o.holes {
        out = out.subtract(&drawn(h, z.0 - OVER_MM, z.1 + OVER_MM)).into();
    }
    out
}

fn write(job: &CutJob, out: &Path) -> Result<(), String> {
    let changed = |p: &Path| t!("plasma.nest.file_changed", path = p.display()).to_string();
    let mut record = Record::default();
    let bodies = match &job.work {
        Work::Out => {
            let n = job.outlines.len();
            let name = job.names.first().cloned().unwrap_or_default();
            for k in 1..=n {
                record.bodies.push(BodyRecord { name: if n > 1 { format!("{name} ({k})") } else { name.clone() }, part: true });
            }
            job.outlines.iter().map(|o| solid(o, job.z, job.to_file)).collect()
        }
        Work::Into { model, bodies } => {
            let mut shapes = arrange::solids(model)?;
            if shapes.len() != job.names.len() {
                return Err(changed(model));
            }
            let old = arrange::record_of(model).map(|r| r.bodies).filter(|b| b.len() == shapes.len());
            record.bodies = old.unwrap_or_else(|| job.names.iter().map(|n| BodyRecord { name: n.clone(), part: shapes.len() == 1 }).collect());
            record.threads = crate::cad::step_threads::scan_file(model).unwrap_or_default();
            let cutters: Vec<Shape> = job.outlines.iter().map(|o| solid(o, job.z, job.to_file)).collect();
            let mut met = false;
            for k in bodies {
                let body = shapes.get_mut(*k).ok_or_else(|| changed(model))?;
                let faces = body.faces().count();
                let mut cut: Option<Shape> = None;
                for c in &cutters {
                    cut = Some(cut.as_ref().unwrap_or(body).subtract(c).into());
                }
                let Some(cut) = cut else { continue };
                if cut.faces().count() == faces {
                    continue;
                }
                let mut left = crate::cad::assembly::solids_of(&cut).map_err(|e| e.to_string())?;
                // Every body keeps its place, its name and its role.
                if left.len() != 1 {
                    return Err(t!("drawing.falls_apart").into());
                }
                *body = left.remove(0);
                met = true;
            }
            if !met {
                return Err(t!("drawing.misses").into());
            }
            shapes
        }
    };
    let n = bodies.len();
    crate::cad::step_io::write_all_step(&bodies, out)?;
    // STEP is ISO 8859-1; the program's own files are plain ASCII.
    let text: String = std::fs::read(out).map_err(|e| e.to_string())?.iter().map(|b| *b as char).collect();
    let text: Vec<u8> = arrange::with_record(&text, &record)?.chars().map(|c| c as u8).collect();
    std::fs::write(out, text).map_err(|e| e.to_string())?;
    if arrange::solids(out)?.len() == n { Ok(()) } else { Err(t!("drawing.not_written").into()) }
}

/// [`write`], leaving no file behind that is not right.
fn write_checked(job: &CutJob, out: &Path) -> Result<(), String> {
    write(job, out).inspect_err(|_| {
        let _ = std::fs::remove_file(out);
    })
}

/// Child-process side of [`make`].
pub(super) fn worker(job: &Path, out: &Path) -> Result<(), String> {
    let job = std::fs::read(job).map_err(|e| e.to_string())?;
    write_checked(&serde_json::from_slice(&job).map_err(|e| e.to_string())?, out)
}

/// `teil.step`, `teil_zeichnung1.step` → the next `teil_zeichnungN.step`
/// that is free, beside the model (or in the cache).
fn free_name(model: &Path) -> PathBuf {
    let dir = crate::cad::dxf::plate_dir(model);
    let stem = model.file_stem().map(|s| s.to_string_lossy().into_owned()).unwrap_or_default();
    let base = match stem.rfind("_zeichnung") {
        Some(i) if stem[i + 10..].chars().all(|c| c.is_ascii_digit()) => &stem[..i],
        _ => &stem,
    };
    (1..).map(|k| dir.join(format!("{base}_zeichnung{k}.step"))).find(|p| !p.exists()).unwrap()
}

/// GUI side: the STEP of `job`, beside `model`.
pub fn make(job: &CutJob, model: &Path) -> Result<PathBuf, String> {
    let out = free_name(model);
    // No second program to call in the tests.
    if cfg!(test) {
        write_checked(job, &out)?;
        return Ok(out);
    }
    let tmp = tempfile::tempdir().map_err(|e| e.to_string())?;
    let file = tmp.path().join("job.json");
    std::fs::write(&file, serde_json::to_vec(job).map_err(|e| e.to_string())?).map_err(|e| e.to_string())?;
    super::nest_io::run_child(&["--drawing-cut".as_ref(), file.as_os_str(), out.as_os_str()], &out)?;
    Ok(out)
}

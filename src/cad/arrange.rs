//! Different parts side by side on the table: their footprints from STEP, and
//! the arrangement written as one STEP. What the geometry of that file does
//! not carry (names, thread callouts, which bodies are parts) goes into a
//! comment at its head ([`Record`]). OCCT runs in a child process
//! (`--arrange-read`, `--arrange-write`), see [`crate::cad::nest_io`].

use crate::cad::geometry::OcctShapeHandle;
use crate::cad::step_threads::StepThreadScan;
use crate::geometry::polygon;
use glam::{DMat4, DQuat, DVec2, DVec3};
use opencascade::primitives::Shape;
use serde::{Deserialize, Serialize};
use std::path::{Path, PathBuf};

/// The hull comes from the calculation mesh: the part reaches at most this
/// far beyond it [mm].
pub const HULL_SLACK_MM: f64 = 2.0 * crate::geometry::tolerances::CALC_DEFLECTION_MM;

/// How far a body may lie off its place in the written file [mm].
const PLACE_TOL_MM: f64 = 0.02;

/// The part of a file as it stands there, seen from above.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct PartShape {
    /// Convex outline over the whole height, counter-clockwise.
    pub hull: Vec<[f64; 2]>,
    /// Its edges, to draw.
    pub lines: Vec<Vec<[f64; 2]>>,
    pub height: f64,
    pub bodies: usize,
    /// Fingerprint of the file read.
    pub hash: String,
}

/// A piece on the table: the part of `file`, laid by `turn`, turned about the
/// file's zero, then moved; its underside comes to Z 0.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PartAt {
    pub file: PathBuf,
    pub hash: String,
    /// Which side is down, where that is not as in the file.
    #[serde(default)]
    pub turn: DQuat,
    pub angle_deg: f64,
    pub at: [f64; 2],
}

/// A body of an arranged file.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BodyRecord {
    pub name: String,
    /// The only body of its file: the part. Otherwise the user says.
    pub part: bool,
}

/// What an arranged STEP says about itself.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct Record {
    /// In the order of the bodies in the file.
    pub bodies: Vec<BodyRecord>,
    /// Threads of the parts, at their places.
    pub threads: StepThreadScan,
    /// What it was made of, the files as seen from this one's folder.
    #[serde(default)]
    pub pieces: Vec<PartAt>,
}

impl Record {
    /// Equal but for the last digits numbers lose as text.
    fn says_the_same(&self, o: &Record) -> bool {
        let sites = |r: &Record| r.threads.threads.iter().flat_map(|t| t.sites.clone()).collect::<Vec<_>>();
        let (a, b) = (sites(self), sites(o));
        self.bodies == o.bodies
            && self.threads.threads.len() == o.threads.threads.len()
            && self.threads.skipped == o.threads.skipped
            && self.pieces.len() == o.pieces.len()
            && a.len() == b.len()
            && a.iter().zip(&b).all(|(a, b)| (a.point - b.point).length() < 1e-6 && (a.dir - b.dir).length() < 1e-9 && (a.radius - b.radius).abs() < 1e-9)
    }
}

const HEAD: &str = "/* CAM-DEVELOP PARTS 1";

/// `text` of a STEP file with the record behind its first line.
pub(crate) fn with_record(text: &str, r: &Record) -> Result<String, String> {
    let (first, rest) = text.split_once('\n').filter(|t| t.0.trim() == "ISO-10303-21;").ok_or("no STEP header")?;
    // Hex: no name can end the comment, and the file stays ASCII.
    let hex: String = serde_json::to_vec(r).map_err(|e| e.to_string())?.iter().map(|b| format!("{b:02x}")).collect();
    let lines: Vec<&str> = hex.as_bytes().chunks(76).map(|c| std::str::from_utf8(c).unwrap_or_default()).collect();
    Ok(format!("{}\n{HEAD}\n{}\n*/\n{rest}", first.trim_end(), lines.join("\n")))
}

/// The record of an arranged STEP; `None` for every other file.
pub fn record_of(step: &Path) -> Option<Record> {
    use std::io::BufRead;
    let mut lines = std::io::BufReader::new(std::fs::File::open(step).ok()?).split(b'\n').map_while(Result::ok);
    lines.next()?;
    if lines.next()?.trim_ascii_end() != HEAD.as_bytes() {
        return None;
    }
    let mut json = Vec::new();
    for l in lines {
        let l = l.trim_ascii();
        if l == b"*/" {
            return serde_json::from_slice(&json).ok();
        }
        for pair in l.chunks(2) {
            json.push(u8::from_str_radix(std::str::from_utf8(pair).ok()?, 16).ok()?);
        }
    }
    None
}

/// The bodies of each piece of an arrangement, by their place in the file;
/// empty for every other file, one laid on another side since, and where the
/// names do not tell the pieces apart.
pub fn bodies_of_pieces(step: &Path, pose: DMat4) -> Vec<std::ops::Range<usize>> {
    let Some(r) = record_of(step).filter(|_| about_z(DQuat::from_mat4(&pose).normalize()).is_some()) else { return Vec::new() };
    let mut out = Vec::new();
    let mut at = 0;
    for i in 0..r.pieces.len() {
        let name = piece_name(&r.pieces, i);
        let inner = format!("{name} / ");
        let left = &r.bodies[at..];
        let n = if left.first().is_some_and(|b| b.name == name) { 1 } else { left.iter().take_while(|b| b.name.starts_with(&inner)).count() };
        if n == 0 {
            return Vec::new();
        }
        out.push(at..at + n);
        at += n;
    }
    if at == r.bodies.len() { out } else { Vec::new() }
}

/// The name of a piece; pieces of one file are numbered.
fn piece_name(pieces: &[PartAt], i: usize) -> String {
    let file = &pieces[i].file;
    let stem = file.file_stem().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default();
    let same = |q: &&PartAt| q.file == *file;
    if pieces.iter().filter(same).count() > 1 { format!("{stem} ({})", pieces[..=i].iter().filter(same).count()) } else { stem }
}

fn fingerprint(file: &Path) -> Result<String, String> {
    Ok(blake3::hash(&std::fs::read(file).map_err(|e| e.to_string())?).to_hex().to_string())
}

/// The solids of a file, as the import takes them.
pub(super) fn solids(file: &Path) -> Result<Vec<Shape>, String> {
    // Its mesh lies beside it by name: it would not come along.
    if crate::cad::relief::mesh_path(file).is_some_and(|m| m.is_file()) {
        return Err(t!("arrange.relief").into());
    }
    let solids = crate::cad::assembly::solids_of(&crate::cad::step_io::read_step(file)?).map_err(|e| e.to_string())?;
    if solids.is_empty() { Err(t!("arrange.no_solid").into()) } else { Ok(solids) }
}

fn boxed(s: &Shape) -> Result<(DVec3, DVec3), String> {
    // A file of its own each time: the bridge keeps shapes by their path.
    let tmp = tempfile::Builder::new().prefix("cam_arrange_").suffix(".brep").tempfile().map_err(|e| e.to_string())?;
    s.write_brep_text(tmp.path()).map_err(|e| e.to_string())?;
    crate::cad::occt_cyl::brep_certified_aabb(tmp.path()).ok_or_else(|| t!("plasma.no_brep").to_string())
}

fn underside(bodies: &[Shape]) -> Result<(f64, f64), String> {
    let mut z = (f64::INFINITY, f64::NEG_INFINITY);
    for b in bodies {
        let (lo, hi) = boxed(b)?;
        z = (z.0.min(lo.z), z.1.max(hi.z));
    }
    Ok(z)
}

/// The bodies laid as `turn` says.
fn laid(bodies: Vec<Shape>, turn: DQuat) -> Vec<Shape> {
    let (axis, angle) = turn.to_axis_angle();
    if angle.abs() < 1e-12 { bodies } else { bodies.iter().map(|b| b.rotated(axis, angle)).collect() }
}

fn part_shape(file: &Path, turn: DQuat) -> Result<PartShape, String> {
    let hash = fingerprint(file)?;
    let bodies = laid(solids(file)?, turn);
    let mut points: Vec<(f64, f64)> = Vec::new();
    let mut lines = Vec::new();
    for b in &bodies {
        let handle = OcctShapeHandle::from_shape(b).map_err(|e| e.to_string())?;
        points.extend(handle.calc_mesh()?.vertices.iter().map(|v| (v.x, v.y)));
        // Only to look at.
        for l in crate::cad::topology_query::body_edge_lines(&handle, 0.1).unwrap_or_default() {
            lines.push(l.points.iter().map(|p| [p.x, p.y]).collect());
        }
    }
    let hull = polygon::convex_hull(&points);
    if hull.len() < 3 {
        return Err(t!("arrange.no_solid").into());
    }
    let (lo, hi) = underside(&bodies)?;
    Ok(PartShape { hull: hull.into_iter().map(|p| [p.0, p.1]).collect(), lines, height: hi - lo, bodies: bodies.len(), hash })
}

fn write_step(pieces: &[PartAt], out: &Path) -> Result<(), String> {
    struct Source {
        bodies: Vec<Shape>,
        names: Option<Vec<BodyRecord>>,
        threads: StepThreadScan,
        z: f64,
    }
    let key = |p: &PartAt| (p.file.clone(), p.turn.to_array().map(f64::to_bits));
    let mut read: std::collections::HashMap<(PathBuf, [u64; 4]), Source> = Default::default();
    let mut placed = Vec::new();
    let mut boxes = Vec::new();
    let mut record = Record::default();
    for (i, p) in pieces.iter().enumerate() {
        if !read.contains_key(&key(p)) {
            let bodies = laid(solids(&p.file)?, p.turn);
            let z = underside(&bodies)?.0;
            let names = record_of(&p.file).map(|r| r.bodies).filter(|r| r.len() == bodies.len());
            let threads = crate::cad::step_threads::scan_file(&p.file).unwrap_or_default();
            if fingerprint(&p.file)? != p.hash {
                return Err(t!("plasma.nest.file_changed", path = p.file.display()).into());
            }
            read.insert(key(p), Source { bodies, names, threads, z });
        }
        let s = &read[&key(p)];
        let angle = p.angle_deg.to_radians();
        let to = DVec3::new(p.at[0], p.at[1], -s.z);
        let name = piece_name(pieces, i);
        for (k, b) in s.bodies.iter().enumerate() {
            let b = b.rotated(DVec3::Z, angle).translated(to);
            boxes.push(boxed(&b)?);
            placed.push(b);
            let own = s.names.as_ref().map(|n| &n[k]);
            record.bodies.push(BodyRecord {
                name: match own {
                    Some(o) => format!("{name} / {}", o.name),
                    None if s.bodies.len() > 1 => format!("{name} / Solid {}", k + 1),
                    None => name.clone(),
                },
                part: own.map_or(s.bodies.len() == 1, |o| o.part),
            });
        }
        let mut scan = s.threads.clone();
        scan.transform(DMat4::from_translation(to) * DMat4::from_rotation_z(angle) * DMat4::from_quat(p.turn));
        record.threads.take_in(scan);
    }
    let folder = out.parent().map(absolute);
    record.pieces = pieces.to_vec();
    for p in &mut record.pieces {
        let file = absolute(&p.file);
        p.file = folder.as_ref().and_then(|d| crate::cam::project::relative_path(&file, d)).unwrap_or(file);
    }
    Shape::write_all_step(&placed, out).map_err(|e| e.to_string())?;
    // STEP is ISO 8859-1; the program's own files are plain ASCII.
    let text: String = std::fs::read(out).map_err(|e| e.to_string())?.iter().map(|b| *b as char).collect();
    let text: Vec<u8> = with_record(&text, &record)?.chars().map(|c| c as u8).collect();
    std::fs::write(out, text).map_err(|e| e.to_string())?;
    // Read back as the import does: every body, in this order, in its place.
    let back = solids(out)?;
    let near = |a: DVec3, b: DVec3| (a - b).abs().max_element() <= PLACE_TOL_MM;
    let mut same = back.len() == boxes.len() && record_of(out).is_some_and(|r| r.says_the_same(&record));
    for (b, want) in back.iter().zip(&boxes) {
        let is = boxed(b)?;
        same &= near(is.0, want.0) && near(is.1, want.1);
    }
    if same { Ok(()) } else { Err(t!("arrange.not_as_placed").into()) }
}

/// [`write_step`], leaving no file behind that is not right.
fn write_checked(pieces: &[PartAt], out: &Path) -> Result<(), String> {
    write_step(pieces, out).inspect_err(|_| {
        let _ = std::fs::remove_file(out);
    })
}

/// Child-process side of the two calls below.
pub(super) fn worker(flag: &str, file: &Path, out: &Path, turn: Option<&str>) -> Result<(), String> {
    if flag == "--arrange-read" {
        let turn = turn.and_then(|t| serde_json::from_str(t).ok()).ok_or("no turn")?;
        let p = part_shape(file, turn)?;
        return serde_json::to_vec(&p).map_err(|e| e.to_string()).and_then(|j| std::fs::write(out, j).map_err(|e| e.to_string()));
    }
    let job = std::fs::read(file).map_err(|e| e.to_string())?;
    let pieces: Vec<PartAt> = serde_json::from_slice(&job).map_err(|e| e.to_string())?;
    write_checked(&pieces, out)
}

/// GUI side: the part of a STEP file, laid as `turn` says.
pub fn read_part(file: &Path, turn: DQuat) -> Result<PartShape, String> {
    // No second program to call in the tests.
    if cfg!(test) {
        return part_shape(file, turn);
    }
    let dir = tempfile::tempdir().map_err(|e| e.to_string())?;
    let out = dir.path().join("part.json");
    let turn = serde_json::to_string(&turn).map_err(|e| e.to_string())?;
    super::nest_io::run_child(&["--arrange-read".as_ref(), file.as_os_str(), out.as_os_str(), turn.as_ref()], &out)?;
    serde_json::from_slice(&std::fs::read(&out).map_err(|e| e.to_string())?).map_err(|e| e.to_string())
}

/// GUI side: the arrangement as STEP beside the first part's file (or in the
/// cache), under a name of its own: a saved project keeps its arrangement.
/// `instead`: an arrangement this one takes the place of; it stays as it is
/// when the writing fails.
pub fn write_parts(pieces: Vec<PartAt>, instead: Option<PathBuf>) -> Result<PathBuf, String> {
    let first = pieces.first().map(|p| p.file.clone()).unwrap_or_default();
    let dir = crate::cad::dxf::plate_dir(&first);
    let stem = first.file_stem().map(|s| s.to_string_lossy().into_owned()).unwrap_or_default();
    let out = (1..).map(|k| dir.join(format!("{stem}_anordnung{k}.step"))).find(|p| !p.exists()).unwrap();
    // Never over a file the arrangement is made of.
    let instead = instead.filter(|o| pieces.iter().all(|p| absolute(&p.file) != absolute(o)));
    let place = |out: PathBuf| match &instead {
        Some(old) => std::fs::rename(&out, old).map(|_| old.clone()).map_err(|e| {
            let _ = std::fs::remove_file(&out);
            e.to_string()
        }),
        None => Ok(out),
    };
    if cfg!(test) {
        write_checked(&pieces, &out)?;
        return place(out);
    }
    let tmp = tempfile::tempdir().map_err(|e| e.to_string())?;
    let file = tmp.path().join("job.json");
    std::fs::write(&file, serde_json::to_vec(&pieces).map_err(|e| e.to_string())?).map_err(|e| e.to_string())?;
    super::nest_io::run_child(&["--arrange-write".as_ref(), file.as_os_str(), out.as_os_str()], &out)?;
    place(out)
}

fn absolute(p: &Path) -> PathBuf {
    p.canonicalize().unwrap_or_else(|_| p.to_path_buf())
}

/// A turn about Z only: its angle [°].
fn about_z(turn: DQuat) -> Option<f64> {
    let x = turn * DVec3::X;
    ((turn * DVec3::Z - DVec3::Z).length() < 1e-9).then(|| x.y.atan2(x.x).to_degrees())
}

/// The model `file`, placed by `pose`, as pieces again: an arrangement as the
/// files it was made of, while they are unchanged and it was only turned
/// about Z since; everything else as one part.
pub fn model_pieces(file: &Path, pose: DMat4) -> Result<Vec<(PartAt, PartShape)>, String> {
    let turn = DQuat::from_mat4(&pose).normalize();
    let angle = about_z(turn);
    let folder = file.parent().map(absolute).unwrap_or_default();
    if let (Some(angle), Some(r)) = (angle, record_of(file).filter(|r| !r.pieces.is_empty())) {
        let mut out: Vec<(PartAt, PartShape)> = Vec::new();
        for mut p in r.pieces {
            p.file = absolute(&folder.join(&p.file));
            let known = out.iter().find(|(q, _)| q.file == p.file && q.turn == p.turn).map(|q| q.1.clone());
            let Some(shape) = known.or_else(|| read_part(&p.file, p.turn).ok()).filter(|s| s.hash == p.hash) else {
                out.clear();
                break;
            };
            p.angle_deg += angle;
            p.at = pose.transform_point3(DVec3::new(p.at[0], p.at[1], 0.0)).truncate().to_array();
            out.push((p, shape));
        }
        if !out.is_empty() && out.iter().map(|p| p.1.bodies).sum::<usize>() == r.bodies.len() {
            return Ok(out);
        }
    }
    let turn = if angle.is_some() { DQuat::IDENTITY } else { turn };
    let shape = read_part(file, turn)?;
    Ok(vec![(PartAt { file: absolute(file), hash: shape.hash.clone(), turn, angle_deg: angle.unwrap_or(0.0), at: [0.0; 2] }, shape)])
}

/// Distance of two convex outlines; 0 where they touch or overlap.
pub fn hull_distance(a: &[DVec2], b: &[DVec2]) -> f64 {
    let edges = |r: &[DVec2]| (0..r.len()).map(|i| (r[i], r[(i + 1) % r.len()])).collect::<Vec<_>>();
    // Apart exactly when an edge of one has all of the other outside.
    let parted = |r: &[DVec2], o: &[DVec2]| edges(r).iter().any(|(p, q)| o.iter().all(|x| (*q - *p).perp_dot(*x - *p) < 0.0));
    if !parted(a, b) && !parted(b, a) {
        return 0.0;
    }
    let to = |r: &[DVec2], o: &[DVec2]| {
        edges(r).iter().flat_map(|(p, q)| o.iter().map(|x| polygon::segment_distance((p.x, p.y), (q.x, q.y), (x.x, x.y)))).fold(f64::INFINITY, f64::min)
    };
    to(a, b).min(to(b, a))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn distance_of_convex_outlines() {
        let sq = |x: f64, y: f64, w: f64, h: f64| vec![DVec2::new(x, y), DVec2::new(x + w, y), DVec2::new(x + w, y + h), DVec2::new(x, y + h)];
        let a = sq(0.0, 0.0, 10.0, 10.0);
        assert!((hull_distance(&a, &sq(13.0, 0.0, 5.0, 5.0)) - 3.0).abs() < 1e-12);
        assert!((hull_distance(&a, &sq(13.0, 14.0, 5.0, 5.0)) - 5.0).abs() < 1e-12);
        // A cross: no corner of one inside the other. One inside the other.
        assert_eq!(hull_distance(&sq(-5.0, 4.0, 20.0, 2.0), &sq(4.0, -5.0, 2.0, 20.0)), 0.0);
        assert_eq!(hull_distance(&a, &sq(4.0, 4.0, 1.0, 1.0)), 0.0);
        assert_eq!(hull_distance(&a, &sq(10.0, 0.0, 1.0, 1.0)), 0.0);
    }
}

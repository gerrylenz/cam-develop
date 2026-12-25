//! STL import: a triangle mesh becomes a solid.
//!
//! The mesh is read here in pure Rust (binary and ASCII STL; the file holds
//! no unit, [`StlUnit`] says how it is read — the mesh is always in mm),
//! its corners joined and its triangles turned one way round (outward).
//! Then it is cut into surfaces:
//!
//! - **Cylinders**: strips of facets round one axis (a bore, a boss, a
//!   fillet); where it meets another bore or a slanted face its border runs
//!   along the mesh corners.
//! - **Planes**: neighbouring triangles in one plane.
//! - What is left (free-form areas) stays facets, every one a small plane.
//!
//! [`stl_to_step`] writes that as a STEP solid (planes, cylinders, line and
//! circle edges), which the usual STEP import then reads — feature
//! recognition finds pockets, contours and holes as in any STEP file.

use glam::{DMat3, DVec2, DVec3};
use std::collections::{HashMap, HashSet};
use std::fmt::Write as _;
use std::path::{Path, PathBuf};

/// A closed triangle mesh: corners joined, triangles counter-clockwise seen
/// from outside.
#[derive(Debug, Clone, Default)]
pub struct Mesh {
    pub verts: Vec<DVec3>,
    pub tris: Vec<[u32; 3]>,
}

/// What one unit of an STL file stands for (the file does not say).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum StlUnit {
    #[default]
    Mm,
    Inch,
}

impl StlUnit {
    /// The file stores no unit: its numbers are in the unit the program is
    /// set to (Setup → Language → Unit).
    pub fn from_setup() -> Self {
        match crate::i18n::units::unit() {
            crate::i18n::units::Unit::Mm => Self::Mm,
            crate::i18n::units::Unit::Inch => Self::Inch,
        }
    }

    pub fn mm(self) -> f64 {
        match self {
            Self::Mm => 1.0,
            Self::Inch => 25.4,
        }
    }

    /// End of the names of the files made (they are in mm): both readings of
    /// one STL stay apart.
    pub fn file_tail(self) -> &'static str {
        match self {
            Self::Mm => "",
            Self::Inch => FROM_INCH,
        }
    }
}

pub const FROM_INCH: &str = "_from_inch";

/// What [`stl_to_step`] made of the mesh.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct StlSummary {
    pub triangles: usize,
    pub planes: usize,
    pub cylinders: usize,
    pub solids: usize,
    /// The solid could be made, but the mesh is machined better as a relief.
    pub relief: Option<ReliefShape>,
}

/// Why a closed mesh of few faces is loaded as a relief all the same.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ReliefShape {
    /// Slanted facets at sharp angles: feature recognition joins only facets
    /// that meet smoothly, each of these would be a face of its own.
    Edgy,
    /// A long free-form figure: all-round 3D is planned for a relief only.
    LongFigure,
}

impl ReliefShape {
    fn why(self) -> String {
        match self {
            Self::Edgy => t!("stl.edgy_relief"),
            Self::LongFigure => t!("stl.long_figure"),
        }
        .into()
    }
}

/// The triangles of an STL file (binary or ASCII) in mm; at least one.
pub(crate) fn read_triangles(path: &Path, unit: StlUnit) -> Result<Vec<[DVec3; 3]>, String> {
    let bytes = std::fs::read(path).map_err(|e| t!("stl.unreadable", e = e))?;
    let mut raw = if is_binary(&bytes) { parse_binary(&bytes)? } else { parse_ascii(&bytes)? };
    if raw.is_empty() {
        return Err(t!("stl.no_triangles").into());
    }
    if unit != StlUnit::Mm {
        for p in raw.iter_mut().flatten() {
            *p *= unit.mm();
        }
    }
    Ok(raw)
}

/// Reads an STL file (binary or ASCII) as a closed mesh.
pub fn read_stl(path: &Path, unit: StlUnit) -> Result<Mesh, String> {
    let mut mesh = weld(&read_triangles(path, unit)?);
    orient(&mut mesh)?;
    Ok(mesh)
}

/// A binary STL: 80 byte header, count, 50 bytes a triangle. An ASCII file
/// starts with `solid` and has `facet` in it (some binary headers start
/// with `solid` too — the size decides then).
fn is_binary(b: &[u8]) -> bool {
    if b.len() >= 84 {
        let n = u32::from_le_bytes([b[80], b[81], b[82], b[83]]) as usize;
        if 84 + n * 50 == b.len() {
            return true;
        }
    }
    let head = &b[..b.len().min(512)];
    let ascii = head.trim_ascii_start().starts_with(b"solid")
        && b.windows(5).take(4096).any(|w| w == b"facet");
    !ascii
}

fn parse_binary(b: &[u8]) -> Result<Vec<[DVec3; 3]>, String> {
    if b.len() < 84 {
        return Err(t!("stl.truncated").into());
    }
    let n = u32::from_le_bytes([b[80], b[81], b[82], b[83]]) as usize;
    if 84 + n * 50 > b.len() {
        return Err(t!("stl.truncated").into());
    }
    let f = |o: usize| f32::from_le_bytes([b[o], b[o + 1], b[o + 2], b[o + 3]]) as f64;
    let mut out = Vec::with_capacity(n);
    for i in 0..n {
        let o = 84 + i * 50 + 12;
        let v = |k: usize| DVec3::new(f(o + k * 12), f(o + k * 12 + 4), f(o + k * 12 + 8));
        out.push([v(0), v(1), v(2)]);
    }
    Ok(out)
}

fn parse_ascii(b: &[u8]) -> Result<Vec<[DVec3; 3]>, String> {
    let text = String::from_utf8_lossy(b);
    let mut words = text.split_ascii_whitespace();
    let mut out = Vec::new();
    let mut cur: Vec<DVec3> = Vec::with_capacity(3);
    while let Some(w) = words.next() {
        if !w.eq_ignore_ascii_case("vertex") {
            continue;
        }
        let mut c = [0.0; 3];
        for x in &mut c {
            *x = words
                .next()
                .and_then(|s| s.parse::<f64>().ok())
                .ok_or_else(|| t!("stl.bad_number").to_string())?;
        }
        cur.push(DVec3::from_array(c));
        if cur.len() == 3 {
            out.push([cur[0], cur[1], cur[2]]);
            cur.clear();
        }
    }
    Ok(out)
}

/// Joins corners at the same place (STL stores every triangle on its own)
/// and drops triangles with a repeated corner.
pub(crate) fn weld(raw: &[[DVec3; 3]]) -> Mesh {
    const GRID_MM: f64 = 1e-6;
    let key = |p: DVec3| ((p.x / GRID_MM).round() as i64, (p.y / GRID_MM).round() as i64, (p.z / GRID_MM).round() as i64);
    let mut index: HashMap<(i64, i64, i64), u32> = HashMap::new();
    let mut mesh = Mesh::default();
    for t in raw {
        let mut ids = [0u32; 3];
        for (k, p) in t.iter().enumerate() {
            ids[k] = *index.entry(key(*p)).or_insert_with(|| {
                mesh.verts.push(*p);
                (mesh.verts.len() - 1) as u32
            });
        }
        if ids[0] != ids[1] && ids[1] != ids[2] && ids[0] != ids[2] {
            mesh.tris.push(ids);
        }
    }
    mesh
}

/// Every edge between exactly two triangles, which run along it in opposite
/// directions (turned so where needed); each closed piece outward (positive
/// volume).
pub(crate) fn orient(mesh: &mut Mesh) -> Result<(), String> {
    let mut by_edge: HashMap<(u32, u32), Vec<usize>> = HashMap::new();
    for (i, t) in mesh.tris.iter().enumerate() {
        for k in 0..3 {
            let (a, b) = (t[k], t[(k + 1) % 3]);
            by_edge.entry((a.min(b), a.max(b))).or_default().push(i);
        }
    }
    let open = by_edge.values().filter(|v| v.len() != 2).count();
    if open > 0 {
        return Err(t!("stl.not_closed", n = open));
    }
    let has = |t: &[u32; 3], a: u32, b: u32| (0..3).any(|k| t[k] == a && t[(k + 1) % 3] == b);
    let mut done = vec![false; mesh.tris.len()];
    for start in 0..mesh.tris.len() {
        if done[start] {
            continue;
        }
        done[start] = true;
        let mut piece = vec![start];
        let mut queue = vec![start];
        while let Some(i) = queue.pop() {
            let t = mesh.tris[i];
            for k in 0..3 {
                let (a, b) = (t[k], t[(k + 1) % 3]);
                for &j in &by_edge[&(a.min(b), a.max(b))] {
                    if j == i {
                        continue;
                    }
                    if !done[j] {
                        if has(&mesh.tris[j], a, b) {
                            mesh.tris[j].swap(1, 2);
                        }
                        done[j] = true;
                        piece.push(j);
                        queue.push(j);
                    } else if has(&mesh.tris[j], a, b) {
                        return Err(t!("stl.not_orientable").into());
                    }
                }
            }
        }
        let vol: f64 = piece
            .iter()
            .map(|&i| {
                let [a, b, c] = mesh.tris[i].map(|v| mesh.verts[v as usize]);
                a.dot(b.cross(c))
            })
            .sum();
        if vol < 0.0 {
            for &i in &piece {
                mesh.tris[i].swap(1, 2);
            }
        }
    }
    Ok(())
}

/// A surface the triangles of one region lie on.
#[derive(Debug, Clone, Copy)]
enum Surf {
    Plane { origin: DVec3, normal: DVec3 },
    /// `origin` on the axis, `axis` unit, radius `r`; `outward`: the
    /// material lies inside (a boss) — else outside (a bore).
    Cyl { origin: DVec3, axis: DVec3, r: f64, outward: bool },
}

struct Topo<'a> {
    mesh: &'a Mesh,
    /// Triangle on the other side of each directed edge.
    twin: HashMap<(u32, u32), usize>,
    normal: Vec<DVec3>,
    tol: f64,
}

impl Topo<'_> {
    fn p(&self, v: u32) -> DVec3 {
        self.mesh.verts[v as usize]
    }
    fn edges(&self, t: usize) -> [(u32, u32); 3] {
        let x = self.mesh.tris[t];
        [(x[0], x[1]), (x[1], x[2]), (x[2], x[0])]
    }
    /// The triangle across edge `a → b` of `_t`.
    fn other(&self, _t: usize, a: u32, b: u32) -> usize {
        self.twin[&(b, a)]
    }
}

/// Two unit vectors across `a`.
fn basis(a: DVec3) -> (DVec3, DVec3) {
    let u = if a.z.abs() < 0.9 { a.cross(DVec3::Z) } else { a.cross(DVec3::X) }.normalize();
    (u, a.cross(u))
}

/// Circle through three points in the plane; `None` when they are in line.
fn circle3(p: DVec2, q: DVec2, r: DVec2) -> Option<(DVec2, f64)> {
    let d = 2.0 * (p.x * (q.y - r.y) + q.x * (r.y - p.y) + r.x * (p.y - q.y));
    if d.abs() < 1e-12 {
        return None;
    }
    let (p2, q2, r2) = (p.length_squared(), q.length_squared(), r.length_squared());
    let c = DVec2::new(
        (p2 * (q.y - r.y) + q2 * (r.y - p.y) + r2 * (p.y - q.y)) / d,
        (p2 * (r.x - q.x) + q2 * (p.x - r.x) + r2 * (q.x - p.x)) / d,
    );
    Some((c, c.distance(p)))
}

/// Least-squares circle through points in the plane (Kåsa).
fn fit_circle(pts: &[DVec2]) -> Option<(DVec2, f64)> {
    let mean = pts.iter().fold(DVec2::ZERO, |s, p| s + *p) / pts.len() as f64;
    let (mut m, mut v) = (DMat3::ZERO, glam::DVec3::ZERO);
    for p in pts {
        let q = *p - mean;
        let row = DVec3::new(q.x, q.y, 1.0);
        let z = -(q.x * q.x + q.y * q.y);
        m += DMat3::from_cols(row * row.x, row * row.y, row * row.z);
        v += row * z;
    }
    if m.determinant().abs() < 1e-18 {
        return None;
    }
    let s = m.inverse() * v;
    let c = DVec2::new(-s.x / 2.0, -s.y / 2.0);
    let r2 = c.length_squared() - s.z;
    (r2 > 0.0).then(|| (c + mean, r2.sqrt()))
}

const NONE: usize = usize::MAX;

/// Splits the triangles into regions: cylinders first, then planes.
fn segment(topo: &Topo) -> (Vec<usize>, Vec<Surf>) {
    let n = topo.mesh.tris.len();
    let mut region = vec![NONE; n];
    let mut surfs: Vec<Surf> = Vec::new();
    find_cylinders(topo, &mut region, &mut surfs);
    find_planes(topo, &mut region, &mut surfs);
    // A strip of a free-form mesh can be a cylinder too (the facets between
    // two meridians of a sphere): it runs on smoothly into more facets. A
    // real cylinder ends in sharp edges or in large faces (a fillet).
    let mut count = vec![0usize; surfs.len()];
    for &r in &region {
        count[r] += 1;
    }
    let cos_smooth = 20f64.to_radians().cos();
    let mut border = vec![(0.0f64, 0.0f64); surfs.len()];
    for x in 0..n {
        let r = region[x];
        if !matches!(surfs[r], Surf::Cyl { .. }) {
            continue;
        }
        for (a, b) in topo.edges(x) {
            let y = topo.other(x, a, b);
            let q = region[y];
            if q == r {
                continue;
            }
            let len = topo.p(a).distance(topo.p(b));
            border[r].1 += len;
            let small = matches!(surfs[q], Surf::Cyl { .. }) || count[q] <= FACET_MAX_TRIS;
            if small && topo.normal[x].dot(topo.normal[y]) > cos_smooth {
                border[r].0 += len;
            }
        }
    }
    let spurious: Vec<bool> = border.iter().map(|(smooth, all)| *all > 0.0 && *smooth > 0.5 * all).collect();
    if spurious.iter().any(|&b| b) {
        for r in region.iter_mut() {
            if spurious[*r] {
                *r = NONE;
            }
        }
        find_planes(topo, &mut region, &mut surfs);
        // Renumber the regions still used.
        let mut map = vec![NONE; surfs.len()];
        let mut kept = Vec::new();
        for r in region.iter_mut() {
            if map[*r] == NONE {
                map[*r] = kept.len();
                kept.push(surfs[*r]);
            }
            *r = map[*r];
        }
        surfs = kept;
    }
    (region, surfs)
}

fn find_cylinders(topo: &Topo, region: &mut [usize], surfs: &mut Vec<Surf>) {
    let n = topo.mesh.tris.len();
    let tol = topo.tol;
    let (cos_lo, cos_hi) = (40f64.to_radians().cos(), 0.3f64.to_radians().cos());
    let mut tried = vec![false; n];
    for t in 0..n {
        if region[t] != NONE || tried[t] {
            continue;
        }
        for (a, b) in topo.edges(t) {
            let u = topo.other(t, a, b);
            if region[t] != NONE || region[u] != NONE || u < t {
                continue;
            }
            let (nt, nu) = (topo.normal[t], topo.normal[u]);
            let c = nt.dot(nu);
            if nt == DVec3::ZERO || nu == DVec3::ZERO || c <= cos_lo || c >= cos_hi {
                continue;
            }
            // Facets of a cylinder meet in lines along its axis: the shared
            // edge is the axis candidate (growing checks the rest).
            let e = (topo.p(b) - topo.p(a)).normalize();
            let third = |t: usize| topo.mesh.tris[t].into_iter().find(|&v| v != a && v != b).unwrap();
            let o = topo.p(a);
            let (bu, bv) = basis(e);
            let flat = |p: DVec3| DVec2::new((p - o).dot(bu), (p - o).dot(bv));
            let Some((c2, r)) = circle3(DVec2::ZERO, flat(topo.p(third(t))), flat(topo.p(third(u)))) else {
                continue;
            };
            tried[t] = true;
            match grow_cylinder(topo, region, t, u, o, e, c2, r, tol) {
                Ok((tris, surf)) => {
                    let id = surfs.len();
                    surfs.push(surf);
                    for x in tris {
                        region[x] = id;
                    }
                    break;
                }
                // Its facets would grow into the same failure again (a fine
                // mesh tried facet by facet took 30 s, 2026-12-20).
                Err(grown) => {
                    for x in grown {
                        tried[x] = true;
                    }
                }
            }
        }
    }
}

/// The facets round the axis through `o + c2` along `e` with radius `r`;
/// refitted and checked, regrown on the refitted circle while that changes
/// it (the circle through three small facets is rough) — else the facets
/// last grown.
#[allow(clippy::too_many_arguments)]
fn grow_cylinder(
    topo: &Topo,
    region: &[usize],
    t: usize,
    u: usize,
    o: DVec3,
    e: DVec3,
    c2: DVec2,
    r: f64,
    tol: f64,
) -> Result<(Vec<usize>, Surf), Vec<usize>> {
    let (bu, bv) = basis(e);
    let (mut c2, mut r) = (c2, r);
    let mut last: Vec<usize> = Vec::new();
    let mut found = None;
    for _ in 0..4 {
        let axis_pt = o + bu * c2.x + bv * c2.y;
        let off_axis = |p: DVec3| {
            let d = p - axis_pt;
            (d - e * d.dot(e)).length()
        };
        let fits = |x: usize| {
            let nx = topo.normal[x];
            nx != DVec3::ZERO
                && nx.dot(e).abs() < 2e-3
                && topo.mesh.tris[x].iter().all(|&v| (off_axis(topo.p(v)) - r).abs() < tol * 4.0)
        };
        if !fits(t) || !fits(u) {
            return Err(last);
        }
        let mut inside: HashSet<usize> = HashSet::from([t, u]);
        let mut tris = vec![t, u];
        let mut queue = vec![t, u];
        while let Some(x) = queue.pop() {
            for (a, b) in topo.edges(x) {
                let y = topo.other(x, a, b);
                if region[y] == NONE && !inside.contains(&y) && fits(y) {
                    inside.insert(y);
                    tris.push(y);
                    queue.push(y);
                }
            }
        }
        if tris.len() < 4 {
            return Err(tris);
        }
        // Refit on every corner, then every corner on the circle.
        let mut verts: Vec<u32> = tris.iter().flat_map(|&x| topo.mesh.tris[x]).collect();
        verts.sort_unstable();
        verts.dedup();
        let flat: Vec<DVec2> = verts.iter().map(|&v| {
            let d = topo.p(v) - o;
            DVec2::new(d.dot(bu), d.dot(bv))
        }).collect();
        let Some((c, rf)) = fit_circle(&flat) else {
            return Err(tris);
        };
        if flat.iter().all(|p| (p.distance(c) - rf).abs() <= tol) {
            found = Some((tris, flat, c, rf));
            break;
        }
        // Regrow on the refitted circle only while it moves.
        let moved = c.distance(c2).max((rf - r).abs());
        last = tris;
        if moved < 0.1 * tol {
            break;
        }
        (c2, r) = (c, rf);
    }
    let Some((tris, flat, c, r)) = found else {
        return Err(last);
    };
    // At least three facets round (not one flat strip).
    let mut angles: Vec<f64> = flat.iter().map(|p| (p.y - c.y).atan2(p.x - c.x)).collect();
    angles.sort_by(f64::total_cmp);
    angles.dedup_by(|a, b| (*a - *b).abs() < 1e-4);
    if angles.len() < 4 {
        return Err(tris);
    }
    let origin = o + bu * c.x + bv * c.y;
    let outward = tris
        .iter()
        .map(|&x| {
            let [a, b, cc] = topo.mesh.tris[x].map(|v| topo.p(v));
            let m = (a + b + cc) / 3.0 - origin;
            topo.normal[x].dot(m - e * m.dot(e))
        })
        .sum::<f64>()
        > 0.0;
    Ok((tris, Surf::Cyl { origin, axis: e, r, outward }))
}

fn find_planes(topo: &Topo, region: &mut [usize], surfs: &mut Vec<Surf>) {
    let n = topo.mesh.tris.len();
    let cos_max = 1f64.to_radians().cos();
    // Seeds with a normal first; slivers join a neighbour.
    for pass in 0..2 {
        for t in 0..n {
            if region[t] != NONE || (pass == 0 && topo.normal[t] == DVec3::ZERO) {
                continue;
            }
            let n0 = if topo.normal[t] == DVec3::ZERO { sliver_normal(topo, region, surfs, t) } else { topo.normal[t] };
            let p0 = topo.p(topo.mesh.tris[t][0]);
            let on = |x: usize| {
                let nx = topo.normal[x];
                (nx == DVec3::ZERO || nx.dot(n0) > cos_max)
                    && topo.mesh.tris[x].iter().all(|&v| (topo.p(v) - p0).dot(n0).abs() < topo.tol)
            };
            let id = surfs.len();
            region[t] = id;
            let mut tris = vec![t];
            let mut queue = vec![t];
            while let Some(x) = queue.pop() {
                for (a, b) in topo.edges(x) {
                    let y = topo.other(x, a, b);
                    if region[y] == NONE && on(y) {
                        region[y] = id;
                        tris.push(y);
                        queue.push(y);
                    }
                }
            }
            // The plane: area-weighted normal of its triangles.
            let mut nsum = DVec3::ZERO;
            for &x in &tris {
                let [a, b, c] = topo.mesh.tris[x].map(|v| topo.p(v));
                nsum += (b - a).cross(c - a);
            }
            let normal = nsum.try_normalize().unwrap_or(n0);
            surfs.push(Surf::Plane { origin: p0, normal });
        }
    }
}

/// A triangle without area: the plane of a neighbour with a normal.
fn sliver_normal(topo: &Topo, region: &[usize], surfs: &[Surf], t: usize) -> DVec3 {
    for (a, b) in topo.edges(t) {
        let y = topo.other(t, a, b);
        if let Some(Surf::Plane { normal, .. }) = surfs.get(region[y]) {
            return *normal;
        }
        if topo.normal[y] != DVec3::ZERO {
            return topo.normal[y];
        }
    }
    DVec3::Z
}

/// Free-form facets are thinned out to this deviation [mm].
pub const FREEFORM_TOL_MM: f64 = 0.02;
/// A plane region of at most this many triangles is a facet of a free-form
/// area (a real flat face is mostly larger; a small one stays within the
/// deviation anyway).
const FACET_MAX_TRIS: usize = 2;
/// More faces than this: feature recognition takes long and much memory
/// over the facets (303 faces: 1.9 s, 370 MB; growing faster than the
/// count, measured 2026-12-13) — refused with a note.
pub const MAX_FACES: usize = 400;

/// From this many free-form triangles on, samples tell first whether thinning
/// out can get below [`MAX_FACES`] (below it takes about 2 s at most).
const SAMPLE_FROM_TRIS: usize = 40_000;
const SAMPLES: usize = 12;
const SAMPLE_TRIS: usize = 4_000;
/// Refused only when the samples promise this many times [`MAX_FACES`]: in
/// doubt the whole mesh is thinned out and counted.
const SAMPLE_MARGIN: usize = 10;

/// About how many triangles [`decimate`] leaves of the free ones: patches
/// spread over the mesh are thinned out on their own (2026-12-16: a closed
/// relief of 760 000 triangles took 38 s only to be refused with 99 000
/// faces). The rim of a patch is held fast, so only the corners of its inner
/// half count.
fn estimate_thinned(topo: &Topo, free: &[bool]) -> usize {
    let mesh = topo.mesh;
    let all: Vec<usize> = (0..mesh.tris.len()).filter(|&i| free[i]).collect();
    if all.is_empty() {
        return 0;
    }
    // (corners left, triangles) of the inner half of the patch round `seed`.
    let sample = |seed: usize| -> (usize, usize) {
        let mut patch = vec![seed];
        let mut within: HashSet<usize> = HashSet::from([seed]);
        let mut next = 0;
        while next < patch.len() && patch.len() < SAMPLE_TRIS {
            let t = mesh.tris[patch[next]];
            next += 1;
            for k in 0..3 {
                if let Some(&u) = topo.twin.get(&(t[(k + 1) % 3], t[k])) {
                    if free[u] && within.insert(u) {
                        patch.push(u);
                    }
                }
            }
        }
        // Corners on the rim: of an edge with no patch triangle beyond it.
        // `cut`: where the sample stops inside the free area; the rest of
        // the rim borders fixed triangles, its corners stay in the thinned
        // mesh too (a narrow free band is mostly such corners).
        let mut rim: HashSet<u32> = HashSet::new();
        let mut cut: HashSet<u32> = HashSet::new();
        for &i in &patch {
            let t = mesh.tris[i];
            for k in 0..3 {
                let (a, b) = (t[k], t[(k + 1) % 3]);
                let beyond = topo.twin.get(&(b, a));
                if beyond.is_none_or(|u| !within.contains(u)) {
                    rim.extend([a, b]);
                    if beyond.is_some_and(|&u| free[u]) {
                        cut.extend([a, b]);
                    }
                }
            }
        }
        let mut sub = Mesh::default();
        let mut ids: HashMap<u32, u32> = HashMap::new();
        for &i in &patch {
            sub.tris.push(mesh.tris[i].map(|v| {
                *ids.entry(v).or_insert_with(|| {
                    sub.verts.push(mesh.verts[v as usize]);
                    (sub.verts.len() - 1) as u32
                })
            }));
        }
        let inside: Vec<bool> = patch.iter().map(|&i| !mesh.tris[i].iter().any(|v| rim.contains(v))).collect();
        let bits = |p: DVec3| p.to_array().map(f64::to_bits);
        let half = patch.len().div_ceil(2);
        let core: HashSet<[u64; 3]> = patch[..half]
            .iter()
            .flat_map(|&i| mesh.tris[i])
            .filter(|v| !cut.contains(v))
            .map(|v| bits(mesh.verts[v as usize]))
            .collect();
        let left = decimate(&sub, &inside, FREEFORM_TOL_MM);
        (left.verts.iter().filter(|p| core.contains(&bits(**p))).count(), half)
    };
    let found: Vec<(usize, usize)> = std::thread::scope(|sc| {
        let sample = &sample;
        let jobs: Vec<_> = (0..SAMPLES)
            .map(|k| {
                let seed = all[(2 * k + 1) * all.len() / (2 * SAMPLES)];
                sc.spawn(move || sample(seed))
            })
            .collect();
        jobs.into_iter().map(|j| j.join().unwrap_or((0, 1))).collect()
    });
    let (left, of) = found.iter().fold((0, 0), |(l, o), f| (l + f.0, o + f.1));
    // A closed mesh has two triangles to a corner.
    (2.0 * left as f64 / of as f64 * all.len() as f64) as usize
}

fn topology(mesh: &Mesh, tol: f64) -> Topo<'_> {
    let mut twin = HashMap::with_capacity(mesh.tris.len() * 3);
    for (i, t) in mesh.tris.iter().enumerate() {
        for k in 0..3 {
            twin.insert((t[k], t[(k + 1) % 3]), i);
        }
    }
    let normal = mesh
        .tris
        .iter()
        .map(|t| {
            let [a, b, c] = t.map(|v| mesh.verts[v as usize]);
            let n = (b - a).cross(c - a);
            if n.length() < 1e-12 { DVec3::ZERO } else { n.normalize() }
        })
        .collect();
    Topo { mesh, twin, normal, tol }
}

/// Plane quadric (Garland–Heckbert): squared distance to the plane
/// `n·x + d = 0` as `[a², ab, ac, ad, b², bc, bd, c², cd, d²]`.
type Quadric = [f64; 10];

fn plane_quadric(n: DVec3, d: f64) -> Quadric {
    let (a, b, c) = (n.x, n.y, n.z);
    [a * a, a * b, a * c, a * d, b * b, b * c, b * d, c * c, c * d, d * d]
}

fn quadric_error(q: &Quadric, p: DVec3) -> f64 {
    let (x, y, z) = (p.x, p.y, p.z);
    q[0] * x * x + 2.0 * q[1] * x * y + 2.0 * q[2] * x * z + 2.0 * q[3] * x
        + q[4] * y * y + 2.0 * q[5] * y * z + 2.0 * q[6] * y
        + q[7] * z * z + 2.0 * q[8] * z
        + q[9]
}

/// Distance from `p` to the triangle `a b c`.
fn point_tri_dist(p: DVec3, a: DVec3, b: DVec3, c: DVec3) -> f64 {
    // Closest point (Ericson, Real-Time Collision Detection 5.1.5).
    let (ab, ac, ap) = (b - a, c - a, p - a);
    let (d1, d2) = (ab.dot(ap), ac.dot(ap));
    if d1 <= 0.0 && d2 <= 0.0 {
        return p.distance(a);
    }
    let bp = p - b;
    let (d3, d4) = (ab.dot(bp), ac.dot(bp));
    if d3 >= 0.0 && d4 <= d3 {
        return p.distance(b);
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        return p.distance(a + ab * (d1 / (d1 - d3)));
    }
    let cp = p - c;
    let (d5, d6) = (ab.dot(cp), ac.dot(cp));
    if d6 >= 0.0 && d5 <= d6 {
        return p.distance(c);
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        return p.distance(a + ac * (d2 / (d2 - d6)));
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        return p.distance(b + (c - b) * ((d4 - d3) / ((d4 - d3) + (d5 - d6))));
    }
    let denom = 1.0 / (va + vb + vc);
    p.distance(a + ab * (vb * denom) + ac * (vc * denom))
}

/// Thins out the `free` triangles: edges collapse onto one of their ends
/// (so every corner stays a corner of the file, on the true surface) while
/// every corner taken away keeps within `tol` of the triangles left (the
/// cheapest collapses first, by the plane quadrics).
/// Corners touching a plane or cylinder region stay; the mesh stays closed,
/// manifold and turned outward.
fn decimate(mesh: &Mesh, free: &[bool], tol: f64) -> Mesh {
    use std::cmp::Reverse;
    use std::collections::BinaryHeap;
    let nv = mesh.verts.len();
    let mut tris = mesh.tris.clone();
    let mut alive = vec![true; tris.len()];
    let mut vt: Vec<Vec<usize>> = vec![Vec::new(); nv];
    let mut locked = vec![false; nv];
    let mut q: Vec<Quadric> = vec![[0.0; 10]; nv];
    for (i, t) in tris.iter().enumerate() {
        let [a, b, c] = t.map(|v| mesh.verts[v as usize]);
        let n = (b - a).cross(c - a).normalize_or_zero();
        let pq = plane_quadric(n, -n.dot(a));
        for &v in t {
            vt[v as usize].push(i);
            if free[i] {
                for k in 0..10 {
                    q[v as usize][k] += pq[k];
                }
            } else {
                locked[v as usize] = true;
            }
        }
    }
    let p = |v: u32| mesh.verts[v as usize];
    let mut stamp = vec![0u32; nv];
    // Corners taken away, each kept on the triangle nearest to it.
    let mut gone: Vec<Vec<u32>> = vec![Vec::new(); tris.len()];
    // The free triangles of the file in a grid: a new triangle's middle
    // keeps within `tol` of them.
    let edge = {
        let (mut sum, mut n) = (0.0, 0usize);
        for (i, t) in mesh.tris.iter().enumerate() {
            if free[i] {
                sum += p(t[0]).distance(p(t[1]));
                n += 1;
            }
        }
        if n == 0 { 1.0 } else { sum / n as f64 }
    };
    let cell = (edge * 2.0).max(tol * 4.0);
    let cell_of = |x: DVec3| ((x.x / cell).floor() as i64, (x.y / cell).floor() as i64, (x.z / cell).floor() as i64);
    let mut grid: HashMap<(i64, i64, i64), Vec<usize>> = HashMap::new();
    for (i, t) in mesh.tris.iter().enumerate() {
        if !free[i] {
            continue;
        }
        let [a, b, c] = t.map(p);
        let (lo, hi) = (cell_of(a.min(b).min(c)), cell_of(a.max(b).max(c)));
        for x in lo.0..=hi.0 {
            for y in lo.1..=hi.1 {
                for z in lo.2..=hi.2 {
                    grid.entry((x, y, z)).or_default().push(i);
                }
            }
        }
    }
    let near_original = |x: DVec3| {
        let c = cell_of(x);
        for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    if let Some(list) = grid.get(&(c.0 + dx, c.1 + dy, c.2 + dz)) {
                        if list.iter().any(|&i| {
                            let [a, b, cc] = mesh.tris[i].map(p);
                            point_tri_dist(x, a, b, cc) <= tol
                        }) {
                            return true;
                        }
                    }
                }
            }
        }
        false
    };
    let cost = |q: &[Quadric], u: u32, v: u32| {
        let mut s = q[u as usize];
        for k in 0..10 {
            s[k] += q[v as usize][k];
        }
        quadric_error(&s, p(v)).max(0.0)
    };
    let ring = |vt: &[Vec<usize>], tris: &[[u32; 3]], v: u32| {
        let mut r: Vec<u32> = vt[v as usize].iter().flat_map(|&t| tris[t]).filter(|&w| w != v).collect();
        r.sort_unstable();
        r.dedup();
        r
    };
    // (cost in nm², from, to, stamp of from, stamp of to)
    let key = |c: f64| (c * 1e12) as u64;
    // Rounds: a collapse refused once may fit after its neighbours went.
    for _round in 0..6 {
    let mut done = 0usize;
    let mut heap: BinaryHeap<Reverse<(u64, u32, u32, u32, u32)>> = BinaryHeap::new();
    for (i, t) in tris.iter().enumerate() {
        if !free[i] || !alive[i] {
            continue;
        }
        for k in 0..3 {
            let (u, v) = (t[k], t[(k + 1) % 3]);
            for (a, b) in [(u, v), (v, u)] {
                if !locked[a as usize] {
                    heap.push(Reverse((key(cost(&q, a, b)), a, b, stamp[a as usize], stamp[b as usize])));
                }
            }
        }
    }
    while let Some(Reverse((_, u, v, su, sv))) = heap.pop() {
        if su != stamp[u as usize] || sv != stamp[v as usize] || locked[u as usize] {
            continue;
        }
        let shared: Vec<usize> = vt[u as usize].iter().copied().filter(|&t| tris[t].contains(&v)).collect();
        if shared.len() != 2 {
            continue;
        }
        // Link condition: u and v share only the corners of those two.
        let opp: Vec<u32> = shared.iter().flat_map(|&t| tris[t]).filter(|&w| w != u && w != v).collect();
        let (ru, rv) = (ring(&vt, &tris, u), ring(&vt, &tris, v));
        let _ = &ru;
        let common = ru.iter().filter(|w| rv.binary_search(w).is_ok()).count();
        if common != 2 || opp.len() != 2 || opp[0] == opp[1] {
            continue;
        }
        // A corner across with three neighbours would fold flat.
        if opp.iter().any(|&w| ring(&vt, &tris, w).len() <= 3) {
            continue;
        }
        // No triangle turns over or shrinks to a line.
        let ok = vt[u as usize].iter().filter(|t| !shared.contains(t)).all(|&t| {
            let [a, b, c] = tris[t].map(p);
            let n0 = (b - a).cross(c - a);
            let moved = tris[t].map(|w| if w == u { p(v) } else { p(w) });
            let n1 = (moved[1] - moved[0]).cross(moved[2] - moved[0]);
            n1.length() > 1e-9 * n0.length().max(1e-12) && n0.normalize_or_zero().dot(n1.normalize_or_zero()) > 0.3
        });
        if !ok {
            continue;
        }
        // Every corner taken away here (u and those kept on its triangles)
        // within `tol` of the triangles round v afterwards. The triangles
        // of v away from u do not change: what they keep stays there (until
        // 2026-12-16 it was measured anew at every collapse, on a smooth
        // surface nearly all corners each time).
        let fan: Vec<(usize, [DVec3; 3])> = vt[u as usize]
            .iter()
            .chain(vt[v as usize].iter())
            .filter(|t| !shared.contains(t))
            .map(|&t| (t, tris[t].map(|w| if w == u { p(v) } else { p(w) })))
            .collect();
        let pts: Vec<u32> = std::iter::once(u)
            .chain(vt[u as usize].iter().flat_map(|&t| gone[t].iter().copied()))
            .collect();
        let mut home = Vec::with_capacity(pts.len());
        let mut within = true;
        for &x in &pts {
            let best = fan
                .iter()
                .map(|(t, [a, b, c])| (*t, point_tri_dist(p(x), *a, *b, *c)))
                .min_by(|a, b| a.1.total_cmp(&b.1));
            match best {
                Some((t, d)) if d <= tol => home.push((t, x)),
                _ => {
                    within = false;
                    break;
                }
            }
        }
        // The unchanged free triangles were looked at when they were made.
        let near = |(t, [a, b, c]): &(usize, [DVec3; 3])| {
            (free[*t] && !vt[u as usize].contains(t)) || near_original((*a + *b + *c) / 3.0)
        };
        if !within || !fan.iter().all(near) {
            continue;
        }
        for &t in &vt[u as usize] {
            gone[t].clear();
        }
        for (t, x) in home {
            gone[t].push(x);
        }
        for &t in &shared {
            alive[t] = false;
            for w in tris[t] {
                vt[w as usize].retain(|&x| x != t);
            }
        }
        let moved: Vec<usize> = std::mem::take(&mut vt[u as usize]);
        for &t in &moved {
            for w in &mut tris[t] {
                if *w == u {
                    *w = v;
                }
            }
            vt[v as usize].push(t);
        }
        for k in 0..10 {
            let x = q[u as usize][k];
            q[v as usize][k] += x;
        }
        locked[u as usize] = true;
        done += 1;
        let around = ring(&vt, &tris, v);
        stamp[v as usize] += 1;
        for &w in &around {
            stamp[w as usize] += 1;
        }
        for &w in &around {
            for (a, b) in [(v, w), (w, v)] {
                if !locked[a as usize] {
                    heap.push(Reverse((key(cost(&q, a, b)), a, b, stamp[a as usize], stamp[b as usize])));
                }
            }
        }
    }
    if done == 0 {
        break;
    }
    }
    // Compact.
    let mut map = vec![u32::MAX; nv];
    let mut out = Mesh::default();
    for (i, t) in tris.iter().enumerate() {
        if !alive[i] {
            continue;
        }
        let mut nt = [0u32; 3];
        for (k, &v) in t.iter().enumerate() {
            if map[v as usize] == u32::MAX {
                map[v as usize] = out.verts.len() as u32;
                out.verts.push(mesh.verts[v as usize]);
            }
            nt[k] = map[v as usize];
        }
        out.tris.push(nt);
    }
    out
}

/// Geometry of a border segment: a line, or round a cylinder at one height.
#[derive(Debug, Clone, Copy, PartialEq)]
enum SegKind {
    Line,
    Arc { cyl: usize, h: i64 },
    /// On a cylinder, neither round it nor along it (where two bores meet):
    /// every segment an edge of its own.
    Free,
}

/// One STEP edge: its curve and its two end vertices (mesh corners).
struct EdgeDef {
    start: u32,
    end: u32,
    kind: SegKind,
    /// Corners along it, start to end.
    path: Vec<u32>,
}

/// Converts the STL at `stl` into a STEP solid at `out`. Refused, and nothing
/// written, too when the mesh is better loaded as a relief.
pub fn stl_to_step(stl: &Path, out: &Path, unit: StlUnit) -> Result<StlSummary, String> {
    let mesh = read_stl(stl, unit)?;
    let name = stl.file_stem().map(|s| s.to_string_lossy().into_owned()).unwrap_or_else(|| "stl".into());
    let (text, summary) = mesh_to_step(&mesh, &name)?;
    if let Some(shape) = summary.relief {
        return Err(shape.why());
    }
    std::fs::write(out, text).map_err(|e| t!("stl.write_failed", e = e))?;
    Ok(summary)
}

/// Facets of one curved surface meet at no more than this angle, and it has
/// at least so many (as `recognize_faceted` joins them).
const SMOOTH_DEG: f64 = 30.0;
const SMOOTH_MIN: usize = 12;
/// An edgy relief has at least so many slanted facets with three slanted
/// neighbours (the double chamfer round a rectangle has eight) …
const EDGY_MIN: usize = 9;
/// … and they take at least this share of the part seen from above.
const EDGY_SHARE: f64 = 0.2;
/// So many slanted faces in a row without such neighbours (ridges side by
/// side): this share.
const RIDGES_SHARE: f64 = 0.5;
/// A free-form figure: this share of its surface is facets.
const FIGURE_SHARE: f64 = 0.5;
/// A round wall has at least so many facets: three or four sharp ones lie on
/// one cylinder by chance.
const ROUND_MIN: usize = 5;

/// Whether a mesh cut into `surfs` is better machined as a relief. Only
/// without any round wall: a bore, a boss or a fillet speaks for a part, whose
/// features a relief would lose. A few slopes and chamfers stay a solid: they
/// have few slanted neighbours, or take little of the part.
fn relief_shape(topo: &Topo, region: &[usize], surfs: &[Surf]) -> Option<ReliefShape> {
    let n = surfs.len();
    let mut sums = vec![DVec3::ZERO; n];
    let mut round: HashMap<usize, Vec<DVec3>> = HashMap::new();
    let cos_same = 0.3f64.to_radians().cos();
    for (t, tri) in topo.mesh.tris.iter().enumerate() {
        let r = region[t];
        let [a, b, c] = tri.map(|v| topo.p(v));
        sums[r] += (b - a).cross(c - a);
        if matches!(surfs[r], Surf::Cyl { .. }) {
            let dirs = round.entry(r).or_default();
            if dirs.iter().all(|d| d.dot(topo.normal[t]) < cos_same) {
                dirs.push(topo.normal[t]);
            }
        }
    }
    if round.values().any(|dirs| dirs.len() >= ROUND_MIN) {
        return None;
    }
    let normals: Vec<DVec3> = (0..n)
        .map(|r| match surfs[r] {
            Surf::Plane { normal, .. } => normal,
            Surf::Cyl { .. } => sums[r].normalize_or_zero(),
        })
        .collect();
    let mut area = vec![0.0; n];
    let mut near: Vec<HashSet<usize>> = vec![HashSet::new(); n];
    for (t, tri) in topo.mesh.tris.iter().enumerate() {
        let [a, b, c] = tri.map(|v| topo.p(v));
        area[region[t]] += 0.5 * (b - a).cross(c - a).length();
        for (a, b) in topo.edges(t) {
            let q = region[topo.other(t, a, b)];
            if q != region[t] {
                near[region[t]].insert(q);
            }
        }
    }
    // Connected faces from `start` on, over neighbours that `step` allows.
    let grow = |start: usize, seen: &mut [bool], step: &dyn Fn(usize, usize) -> bool| {
        let mut group = vec![start];
        seen[start] = true;
        let mut i = 0;
        while i < group.len() {
            for &q in &near[group[i]] {
                if !seen[q] && step(group[i], q) {
                    seen[q] = true;
                    group.push(q);
                }
            }
            i += 1;
        }
        group
    };

    // Curved surfaces: facets in a row, each meeting the next smoothly.
    let cos_smooth = SMOOTH_DEG.to_radians().cos();
    let facet = |f: usize| near[f].len() <= 4;
    let mut smooth = vec![false; n];
    let mut seen = vec![false; n];
    for f in 0..n {
        if seen[f] || !facet(f) {
            continue;
        }
        let group = grow(f, &mut seen, &|a, b| facet(b) && normals[a].dot(normals[b]) >= cos_smooth);
        // Upright facets only are a wall.
        if group.len() >= SMOOTH_MIN && group.iter().any(|&f| normals[f].z.abs() >= 0.02) {
            group.iter().for_each(|&f| smooth[f] = true);
        }
    }

    // Slanted facets left over, joined at any angle.
    let slanted = |f: usize| !smooth[f] && (0.02..0.9998).contains(&normals[f].z.abs());
    let mut edgy = vec![false; n];
    let mut share = EDGY_SHARE;
    let mut seen = vec![false; n];
    for f in 0..n {
        if seen[f] || !slanted(f) {
            continue;
        }
        let group = grow(f, &mut seen, &|_, b| slanted(b));
        let inner = group.iter().filter(|&&f| near[f].iter().filter(|&&q| slanted(q)).count() >= 3).count();
        if group.len() >= EDGY_MIN {
            group.iter().for_each(|&f| edgy[f] = true);
            if inner < EDGY_MIN {
                share = RIDGES_SHARE;
            }
        }
    }

    let (lo, hi) = topo.mesh.verts.iter().fold((DVec3::INFINITY, DVec3::NEG_INFINITY), |(l, h), p| (l.min(*p), h.max(*p)));
    let mut size = (hi - lo).to_array();
    size.sort_by(f64::total_cmp);
    let facets: f64 = (0..n).filter(|&f| smooth[f] || edgy[f]).map(|f| area[f]).sum();
    // As long as the rotary axis is offered for a relief, and no flat plate.
    if size[2] >= 1.5 * size[1] && size[1] <= 2.0 * size[0] && facets >= FIGURE_SHARE * area.iter().sum::<f64>() {
        return Some(ReliefShape::LongFigure);
    }
    // A relief is machined from above: the edgy facets must look there.
    let seen_from = |d: DVec3, which: &dyn Fn(usize) -> bool| -> f64 {
        (0..n).filter(|&f| which(f)).map(|f| area[f] * normals[f].dot(d).max(0.0)).sum()
    };
    let up = seen_from(DVec3::Z, &|f| edgy[f]);
    let aside = [DVec3::X, -DVec3::X, DVec3::Y, -DVec3::Y, -DVec3::Z]
        .into_iter()
        .map(|d| seen_from(d, &|f| edgy[f]))
        .fold(0.0, f64::max);
    (up > 0.0 && up >= share * seen_from(DVec3::Z, &|_| true) && up >= 0.5 * aside).then_some(ReliefShape::Edgy)
}

/// The STEP text of a closed, outward mesh.
pub fn mesh_to_step(mesh: &Mesh, name: &str) -> Result<(String, StlSummary), String> {
    let (lo, hi) = mesh.verts.iter().fold((DVec3::INFINITY, DVec3::NEG_INFINITY), |(l, h), p| (l.min(*p), h.max(*p)));
    let diag = (hi - lo).length();
    if !diag.is_finite() || diag <= 0.0 {
        return Err(t!("stl.no_triangles").into());
    }
    // Corners of an exported mesh lie on the true surface up to the float
    // precision of the file.
    let tol = (diag * 2e-6).max(2e-4);
    let triangles = mesh.tris.len();
    // Free-form areas thinned out first (planes and cylinders untouched).
    let thinned = {
        let topo = topology(mesh, tol);
        let (region, surfs) = segment(&topo);
        let mut count = vec![0usize; surfs.len()];
        for &r in &region {
            count[r] += 1;
        }
        let free: Vec<bool> = region
            .iter()
            .map(|&r| matches!(surfs[r], Surf::Plane { .. }) && count[r] <= FACET_MAX_TRIS)
            .collect();
        // Thinning out leaves the planes and cylinders as they are: already
        // too many of them, it is not worth it.
        let kept = surfs
            .iter()
            .zip(&count)
            .filter(|(s, c)| !(matches!(s, Surf::Plane { .. }) && **c <= FACET_MAX_TRIS))
            .count();
        if kept > MAX_FACES {
            return Err(t!("stl.too_many_faces_kept", n = kept, max = MAX_FACES));
        }
        if free.iter().filter(|&&f| f).count() >= SAMPLE_FROM_TRIS {
            let n = estimate_thinned(&topo, &free);
            if n > MAX_FACES * SAMPLE_MARGIN {
                // Two digits: it is an estimate.
                let unit = 10usize.pow(n.ilog10().saturating_sub(1));
                return Err(t!("stl.too_many_faces_estimated", n = (n + unit / 2) / unit * unit, max = MAX_FACES));
            }
        }
        free.iter().any(|&f| f).then(|| decimate(mesh, &free, FREEFORM_TOL_MM))
    };
    let mesh = thinned.as_ref().unwrap_or(mesh);
    let topo = topology(mesh, tol);
    let (region, surfs) = segment(&topo);
    if surfs.len() > MAX_FACES {
        return Err(t!("stl.too_many_faces", n = surfs.len(), max = MAX_FACES));
    }

    // Border loops of every region, cut into edges.
    let kind_of = |a: u32, b: u32, r: usize, nb: usize| -> SegKind {
        let (pa, pb) = (topo.p(a), topo.p(b));
        let mut free = false;
        for c in [r.min(nb), r.max(nb)] {
            if let Surf::Cyl { origin, axis, .. } = surfs[c] {
                let (ha, hb) = ((pa - origin).dot(axis), (pb - origin).dot(axis));
                if (ha - hb).abs() < tol {
                    return SegKind::Arc { cyl: c, h: (0.5 * (ha + hb) / tol).round() as i64 };
                }
                free |= (pb - pa).normalize_or_zero().cross(axis).length() > 1e-3;
            }
        }
        if free { SegKind::Free } else { SegKind::Line }
    };
    let mut border: Vec<HashMap<u32, Vec<(u32, usize)>>> = vec![HashMap::new(); surfs.len()];
    for (t, tri) in mesh.tris.iter().enumerate() {
        for k in 0..3 {
            let (a, b) = (tri[k], tri[(k + 1) % 3]);
            let u = topo.other(t, a, b);
            if region[u] != region[t] {
                border[region[t]].entry(a).or_default().push((b, region[u]));
            }
        }
    }
    let mut edges: Vec<EdgeDef> = Vec::new();
    let mut seg_edge: HashMap<(u32, u32), usize> = HashMap::new();
    // Per region: loops of (edge, forward).
    let mut loops: Vec<Vec<Vec<(usize, bool)>>> = vec![Vec::new(); surfs.len()];
    for r in 0..surfs.len() {
        let mut out = std::mem::take(&mut border[r]);
        let mut starts: Vec<u32> = out.keys().copied().collect();
        starts.sort_unstable();
        for s in starts {
            while let Some((b0, nb0)) = out.get_mut(&s).and_then(|v| v.pop()) {
                // One loop: (from, to, neighbour region).
                let mut segs = vec![(s, b0, nb0)];
                let mut cur = b0;
                while cur != s {
                    let Some((b, nb)) = out.get_mut(&cur).and_then(|v| v.pop()) else {
                        return Err(t!("stl.bad_border").into());
                    };
                    segs.push((cur, b, nb));
                    cur = b;
                }
                let kinds: Vec<SegKind> = segs.iter().map(|&(a, b, nb)| kind_of(a, b, r, nb)).collect();
                let dir = |i: usize| (topo.p(segs[i].1) - topo.p(segs[i].0)).normalize_or_zero();
                let m = segs.len();
                let breaks: Vec<bool> = (0..m)
                    .map(|i| {
                        let j = (i + m - 1) % m;
                        segs[i].2 != segs[j].2
                            || kinds[i] != kinds[j]
                            || kinds[i] == SegKind::Free
                            || (kinds[i] == SegKind::Line && dir(i).cross(dir(j)).length() > 1e-5)
                    })
                    .collect();
                // Start at a break; a loop without one at its lowest corner
                // (both sides of a closed edge start at the same corner).
                let first = match breaks.iter().position(|&b| b) {
                    Some(i) => i,
                    None => (0..m).min_by_key(|&i| segs[i].0).unwrap(),
                };
                let mut lp: Vec<(usize, bool)> = Vec::new();
                let mut i = 0;
                while i < m {
                    let k0 = (first + i) % m;
                    let mut run = vec![segs[k0]];
                    i += 1;
                    while i < m && !breaks[(first + i) % m] {
                        run.push(segs[(first + i) % m]);
                        i += 1;
                    }
                    let (a0, b0) = (run[0].0, run[0].1);
                    if let Some(&e) = seg_edge.get(&(b0, a0)) {
                        lp.push((e, false));
                    } else {
                        let e = edges.len();
                        let mut path: Vec<u32> = run.iter().map(|s| s.0).collect();
                        path.push(run.last().unwrap().1);
                        for s in &run {
                            seg_edge.insert((s.0, s.1), e);
                        }
                        edges.push(EdgeDef { start: path[0], end: *path.last().unwrap(), kind: kinds[k0], path });
                        lp.push((e, true));
                    }
                }
                loops[r].push(lp);
            }
        }
    }

    // Solids: regions joined through their edges.
    let mut piece = vec![NONE; surfs.len()];
    let mut solids: Vec<Vec<usize>> = Vec::new();
    let mut edge_regions: HashMap<usize, Vec<usize>> = HashMap::new();
    for (r, ls) in loops.iter().enumerate() {
        for l in ls {
            for &(e, _) in l {
                edge_regions.entry(e).or_default().push(r);
            }
        }
    }
    for r0 in 0..surfs.len() {
        if piece[r0] != NONE {
            continue;
        }
        let id = solids.len();
        piece[r0] = id;
        let mut list = vec![r0];
        let mut queue = vec![r0];
        while let Some(r) = queue.pop() {
            for l in &loops[r] {
                for &(e, _) in l {
                    for &q in &edge_regions[&e] {
                        if piece[q] == NONE {
                            piece[q] = id;
                            list.push(q);
                            queue.push(q);
                        }
                    }
                }
            }
        }
        solids.push(list);
    }

    let mut w = StepWriter::new(name, tol);
    let mut vids: HashMap<u32, usize> = HashMap::new();
    let mut vertex = |w: &mut StepWriter, v: u32| *vids.entry(v).or_insert_with(|| {
        let p = w.point(topo.p(v));
        w.add(format!("VERTEX_POINT('',#{p})"))
    });
    let mut edge_ids = Vec::with_capacity(edges.len());
    for e in &edges {
        let (vs, ve) = (vertex(&mut w, e.start), vertex(&mut w, e.end));
        let (curve, sense) = match e.kind {
            SegKind::Line | SegKind::Free => {
                let (a, b) = (topo.p(e.start), topo.p(e.end));
                let p = w.point(a);
                let d = w.dir((b - a).normalize());
                let v = w.add(format!("VECTOR('',#{d},{})", real((b - a).length())));
                (w.add(format!("LINE('',#{p},#{v})")), true)
            }
            SegKind::Arc { cyl, .. } => {
                let Surf::Cyl { origin, axis, r, .. } = surfs[cyl] else { unreachable!() };
                let p0 = topo.p(e.start);
                let centre = origin + axis * (p0 - origin).dot(axis);
                let (u, _) = basis(axis);
                let ax = w.placement(centre, axis, u);
                let turn: f64 = e
                    .path
                    .windows(2)
                    .map(|s| (topo.p(s[0]) - centre).cross(topo.p(s[1]) - centre).dot(axis))
                    .sum();
                (w.add(format!("CIRCLE('',#{ax},{})", real(r))), turn > 0.0)
            }
        };
        edge_ids.push(w.add(format!("EDGE_CURVE('',#{vs},#{ve},#{curve},{})", flag(sense))));
    }
    let mut summary = StlSummary { triangles, solids: solids.len(), relief: relief_shape(&topo, &region, &surfs), ..Default::default() };
    let mut breps = Vec::new();
    for list in &solids {
        let mut faces = Vec::new();
        for &r in list {
            let (surface, same) = match surfs[r] {
                Surf::Plane { origin, normal } => {
                    summary.planes += 1;
                    let (u, _) = basis(normal);
                    let ax = w.placement(origin, normal, u);
                    (w.add(format!("PLANE('',#{ax})")), true)
                }
                Surf::Cyl { origin, axis, r: rad, outward } => {
                    summary.cylinders += 1;
                    let (u, _) = basis(axis);
                    let ax = w.placement(origin, axis, u);
                    (w.add(format!("CYLINDRICAL_SURFACE('',#{ax},{})", real(rad))), outward)
                }
            };
            // The outer loop of a plane: the one enclosing the largest area.
            let outer = match surfs[r] {
                Surf::Plane { normal, .. } => (0..loops[r].len()).max_by(|&i, &j| {
                    let area = |l: &Vec<(usize, bool)>| {
                        let pts: Vec<DVec3> = l
                            .iter()
                            .flat_map(|&(e, fwd)| {
                                let p = &edges[e].path;
                                let v: Vec<u32> = if fwd { p.clone() } else { p.iter().rev().copied().collect() };
                                v.into_iter().map(|x| topo.p(x))
                            })
                            .collect();
                        (0..pts.len()).map(|k| pts[k].cross(pts[(k + 1) % pts.len()])).fold(DVec3::ZERO, |s, x| s + x).dot(normal)
                    };
                    area(&loops[r][i]).total_cmp(&area(&loops[r][j]))
                }),
                Surf::Cyl { .. } => None,
            };
            let mut bounds = Vec::new();
            for (i, l) in loops[r].iter().enumerate() {
                let oes: Vec<String> = l
                    .iter()
                    .map(|&(e, fwd)| format!("#{}", w.add(format!("ORIENTED_EDGE('',*,*,#{},{})", edge_ids[e], flag(fwd)))))
                    .collect();
                let lp = w.add(format!("EDGE_LOOP('',({}))", oes.join(",")));
                let kind = if Some(i) == outer { "FACE_OUTER_BOUND" } else { "FACE_BOUND" };
                bounds.push(format!("#{}", w.add(format!("{kind}('',#{lp},.T.)"))));
            }
            faces.push(format!("#{}", w.add(format!("ADVANCED_FACE('',({}),#{surface},{})", bounds.join(","), flag(same)))));
        }
        let shell = w.add(format!("CLOSED_SHELL('',({}))", faces.join(",")));
        breps.push(format!("#{}", w.add(format!("MANIFOLD_SOLID_BREP('',#{shell})"))));
    }
    Ok((w.finish(&breps), summary))
}

fn flag(b: bool) -> &'static str {
    if b { ".T." } else { ".F." }
}

/// A STEP real: always with a decimal point.
fn real(x: f64) -> String {
    let s = format!("{x:.10}");
    let s = s.trim_end_matches('0');
    if s.ends_with('.') { format!("{s}0") } else { s.to_string() }
}

/// AP214 file with a product round the solids (what OCCT's reader expects).
struct StepWriter {
    data: String,
    next: usize,
    ctx: usize,
    head: String,
}

impl StepWriter {
    fn new(name: &str, tol: f64) -> Self {
        let name: String = name.chars().filter(|c| *c != '\'' && *c != '\\').collect();
        let mut w = StepWriter { data: String::new(), next: 1, ctx: 0, head: String::new() };
        w.head = format!(
            "ISO-10303-21;\nHEADER;\nFILE_DESCRIPTION(('STL import'),'2;1');\nFILE_NAME('{name}','',(''),(''),'cam-develop','cam-develop','');\nFILE_SCHEMA(('AUTOMOTIVE_DESIGN {{ 1 0 10303 214 1 1 1 1 }}'));\nENDSEC;\nDATA;\n"
        );
        let app = w.add("APPLICATION_CONTEXT('core data for automotive mechanical design processes')".into());
        w.add(format!("APPLICATION_PROTOCOL_DEFINITION('international standard','automotive_design',2000,#{app})"));
        let pc = w.add(format!("PRODUCT_CONTEXT('',#{app},'mechanical')"));
        let prod = w.add(format!("PRODUCT('{name}','{name}','',(#{pc}))"));
        let form = w.add(format!("PRODUCT_DEFINITION_FORMATION('','',#{prod})"));
        let pdc = w.add(format!("PRODUCT_DEFINITION_CONTEXT('part definition',#{app},'design')"));
        let pd = w.add(format!("PRODUCT_DEFINITION('design','',#{form},#{pdc})"));
        w.add(format!("PRODUCT_DEFINITION_SHAPE('','',#{pd})"));
        let mm = w.add("(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.))".into());
        let rad = w.add("(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.))".into());
        let sr = w.add("(NAMED_UNIT(*)SI_UNIT($,.STERADIAN.)SOLID_ANGLE_UNIT())".into());
        let unc = w.add(format!(
            "UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE({}),#{mm},'distance_accuracy_value','')",
            real(tol)
        ));
        w.ctx = w.add(format!(
            "(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#{unc}))GLOBAL_UNIT_ASSIGNED_CONTEXT((#{mm},#{rad},#{sr}))REPRESENTATION_CONTEXT('',''))"
        ));
        w
    }
    fn add(&mut self, entity: String) -> usize {
        let id = self.next;
        self.next += 1;
        let _ = writeln!(self.data, "#{id}={entity};");
        id
    }
    fn point(&mut self, p: DVec3) -> usize {
        self.add(format!("CARTESIAN_POINT('',({},{},{}))", real(p.x), real(p.y), real(p.z)))
    }
    fn dir(&mut self, d: DVec3) -> usize {
        self.add(format!("DIRECTION('',({},{},{}))", real(d.x), real(d.y), real(d.z)))
    }
    fn placement(&mut self, at: DVec3, axis: DVec3, refd: DVec3) -> usize {
        let (p, a, r) = (self.point(at), self.dir(axis), self.dir(refd));
        self.add(format!("AXIS2_PLACEMENT_3D('',#{p},#{a},#{r})"))
    }
    fn finish(mut self, breps: &[String]) -> String {
        // The product's shape definition (#8) and the representation.
        let rep = self.add(format!("ADVANCED_BREP_SHAPE_REPRESENTATION('',({}),#{})", breps.join(","), self.ctx));
        self.add(format!("SHAPE_DEFINITION_REPRESENTATION(#8,#{rep})"));
        format!("{}{}ENDSEC;\nEND-ISO-10303-21;\n", self.head, self.data)
    }
}

/// `teil_stl.step` (read in inches: `teil_stl_from_inch.step`) beside `teil.stl` (or in the cache when that folder is
/// not writable).
pub fn step_path(stl: &Path, unit: StlUnit) -> PathBuf {
    let stem = stl.file_stem().map(|s| s.to_string_lossy().into_owned()).unwrap_or_else(|| "stl".into());
    crate::cad::dxf::plate_dir(stl).join(format!("{stem}_stl{}.step", unit.file_tail()))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The unit set in the setup says how an STL is read.
    #[test]
    fn an_stl_is_read_in_the_unit_of_the_setup() {
        use crate::i18n::units::{Unit, set_unit};
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("teil.stl");
        let mesh = weld(&[[DVec3::ZERO, DVec3::X * 4.0, DVec3::Y]]);
        crate::cad::relief::write_binary_stl(&path, &mesh).unwrap();
        let length = || {
            let t = read_triangles(&path, StlUnit::from_setup()).unwrap();
            t.iter().flatten().fold(0.0_f64, |m, p| m.max(p.x))
        };
        set_unit(Unit::Inch);
        let inch = length();
        set_unit(Unit::Mm);
        assert!((inch - 101.6).abs() < 1e-4, "{inch}");
        assert!((length() - 4.0).abs() < 1e-6);
    }

    fn tetra() -> Vec<[DVec3; 3]> {
        let (a, b, c, d) = (DVec3::ZERO, DVec3::X * 10.0, DVec3::Y * 10.0, DVec3::Z * 10.0);
        // One triangle turned the wrong way.
        vec![[a, c, b], [a, b, d], [b, c, d], [c, d, a]]
    }

    #[test]
    fn ascii_and_binary_read_alike() {
        let dir = tempfile::tempdir().unwrap();
        let tris = tetra();
        let mut ascii = String::from("solid t\n");
        for t in &tris {
            ascii.push_str(" facet normal 0 0 0\n  outer loop\n");
            for p in t {
                ascii.push_str(&format!("   vertex {} {} {}\n", p.x, p.y, p.z));
            }
            ascii.push_str("  endloop\n endfacet\n");
        }
        ascii.push_str("endsolid t\n");
        let pa = dir.path().join("a.stl");
        std::fs::write(&pa, ascii).unwrap();
        let mut bin = vec![0u8; 80];
        bin[..5].copy_from_slice(b"solid");
        bin.extend((tris.len() as u32).to_le_bytes());
        for t in &tris {
            bin.extend([0u8; 12]);
            for p in t {
                for x in [p.x, p.y, p.z] {
                    bin.extend((x as f32).to_le_bytes());
                }
            }
            bin.extend([0u8; 2]);
        }
        let pb = dir.path().join("b.stl");
        std::fs::write(&pb, bin).unwrap();
        for p in [pa, pb] {
            let m = read_stl(&p, StlUnit::Mm).unwrap();
            assert_eq!((m.verts.len(), m.tris.len()), (4, 4));
            // All turned outward: positive volume of every triangle's cone.
            let vol: f64 = m.tris.iter().map(|t| {
                let [a, b, c] = t.map(|v| m.verts[v as usize]);
                a.dot(b.cross(c))
            }).sum();
            assert!(vol > 0.0);
        }
    }

    #[test]
    fn an_open_mesh_is_refused() {
        let dir = tempfile::tempdir().unwrap();
        let mut tris = tetra();
        tris.pop();
        let mut ascii = String::from("solid t\n");
        for t in &tris {
            ascii.push_str("facet normal 0 0 0\nouter loop\n");
            for p in t {
                ascii.push_str(&format!("vertex {} {} {}\n", p.x, p.y, p.z));
            }
            ascii.push_str("endloop\nendfacet\n");
        }
        let p = dir.path().join("o.stl");
        std::fs::write(&p, ascii).unwrap();
        let e = read_stl(&p, StlUnit::Mm).unwrap_err();
        assert!(e.contains('3'), "{e}");
    }

    /// A plate with a dome (free form) and a bore, meshed at `tol`.
    fn dome_plate(dir: &Path, r: f64, tol: f64) -> Mesh {
        use opencascade::primitives::Shape;
        let stl = dir.join(format!("kuppe_{r}.stl"));
        let mut part: Shape = Shape::box_from_corners(DVec3::new(-20.0, -20.0, -10.0), DVec3::new(20.0, 20.0, 0.0));
        let mut dome = Shape::sphere(r).build();
        dome.set_global_translation(DVec3::new(0.0, 0.0, -r * 0.5));
        part = part.union(&dome).into();
        part = part.subtract(&Shape::cylinder(DVec3::new(15.0, 15.0, -11.0), 3.0, DVec3::Z, 12.0)).into();
        part.write_stl_with_tolerance(&stl, tol).unwrap();
        read_stl(&stl, StlUnit::Mm).unwrap()
    }

    /// The dome is thinned out within the deviation, the plate and the bore
    /// stay as they are.
    #[test]
    fn a_dome_is_thinned_out_the_bore_stays() {
        let dir = tempfile::tempdir().unwrap();
        let (r, centre) = (3.0, DVec3::new(0.0, 0.0, -1.5));
        let mesh = dome_plate(dir.path(), r, 0.005);
        let (text, sum) = mesh_to_step(&mesh, "kuppe").unwrap();
        assert_eq!(sum.triangles, mesh.tris.len());
        assert!(sum.cylinders >= 1, "{sum:?}");
        assert!(sum.planes * 2 < mesh.tris.len(), "thinned out: {sum:?} of {}", mesh.tris.len());
        let step = dir.path().join("kuppe.step");
        std::fs::write(&step, text).unwrap();
        let shape = crate::cad::step_io::read_step(&step).unwrap();
        assert_eq!(shape.faces().count(), sum.planes + sum.cylinders);
        // Every corner left is a corner of the file (on the sphere): the
        // facets keep within the deviation of it.
        let thin = decimate(&mesh, &vec![true; mesh.tris.len()], FREEFORM_TOL_MM);
        assert!(thin.tris.len() < mesh.tris.len());
        for t in &thin.tris {
            let [a, b, c] = t.map(|v| thin.verts[v as usize]);
            // Above the plate (three corners on the dome's foot circle make
            // a triangle of the plate).
            let above = (a + b + c).z / 3.0 > 0.01;
            if above && [a, b, c].iter().all(|p| ((*p - centre).length() - r).abs() < 1e-3) {
                let depth = r - ((a + b + c) / 3.0 - centre).length();
                assert!(depth < FREEFORM_TOL_MM * 2.0 + 0.002, "facet {depth:.4} inside the dome");
            }
        }
    }

    /// Too many facets even thinned out: refused before OCCT reads them.
    #[test]
    fn a_fine_free_form_mesh_is_refused() {
        let dir = tempfile::tempdir().unwrap();
        let mesh = dome_plate(dir.path(), 15.0, 0.01);
        let e = mesh_to_step(&mesh, "kuppe").unwrap_err();
        assert!(e.contains(&MAX_FACES.to_string()), "{e}");
    }

    /// A 100 mm block with `n` × `n` squares on top at the height `f(x, y)`.
    fn field_block(n: usize, f: impl Fn(f64, f64) -> f64) -> Mesh {
        let at = |i: usize, j: usize| (100.0 * i as f64 / n as f64, 100.0 * j as f64 / n as f64);
        let top = |i: usize, j: usize| {
            let (x, y) = at(i, j);
            DVec3::new(x, y, f(x, y))
        };
        let foot = |p: DVec3| DVec3::new(p.x, p.y, 0.0);
        let mut raw = Vec::new();
        for i in 0..n {
            for j in 0..n {
                let (a, b, c, d) = (top(i, j), top(i + 1, j), top(i + 1, j + 1), top(i, j + 1));
                raw.extend([[a, b, c], [a, c, d]]);
                raw.extend([[foot(a), foot(c), foot(b)], [foot(a), foot(d), foot(c)]]);
            }
            for (p, q) in [
                (top(i, 0), top(i + 1, 0)),
                (top(n, i), top(n, i + 1)),
                (top(i + 1, n), top(i, n)),
                (top(0, i + 1), top(0, i)),
            ] {
                raw.extend([[foot(p), foot(q), q], [foot(p), q, p]]);
            }
        }
        let mut m = weld(&raw);
        orient(&mut m).unwrap();
        m
    }

    /// 2026-12-16: a fine closed relief is refused from samples, without
    /// thinning out all of it; a smooth surface meshed just as finely is not
    /// taken for one.
    #[test]
    fn samples_tell_a_relief_from_a_finely_meshed_surface() {
        let estimate = |m: &Mesh| {
            let topo = topology(m, 3e-4);
            let free: Vec<bool> = m.tris.iter().map(|t| t.iter().any(|&v| m.verts[v as usize].z > 5.0)).collect();
            (estimate_thinned(&topo, &free), free)
        };
        let carved = field_block(150, |x, y| 10.0 + (x * 2.1).sin() * (y * 1.7).cos() + 0.5 * (x * 0.9 + y * 2.9).sin());
        let (n, free) = estimate(&carved);
        // The triangles of the block's other sides are not thinned out.
        let fixed = free.iter().filter(|&&f| !f).count();
        let left = decimate(&carved, &free, FREEFORM_TOL_MM).tris.len() - fixed;
        assert!(n > MAX_FACES * SAMPLE_MARGIN && n > left / 2 && n < left * 2, "{n} of {left}");
        let e = mesh_to_step(&carved, "relief").unwrap_err();
        assert!(!e.contains(&t!("stl.too_many_faces", n = "#", max = MAX_FACES).split('#').next().unwrap().to_string()), "{e}");
        assert!(e.contains(&MAX_FACES.to_string()), "{e}");

        let smooth = field_block(150, |x, y| 10.0 + 0.001 * (x * (100.0 - x) + y * (100.0 - y)));
        let (n, _) = estimate(&smooth);
        assert!(n <= MAX_FACES * SAMPLE_MARGIN, "{n}");
    }

    /// Rings of corners one over the other, closed at both ends.
    fn loft(rings: &[Vec<DVec3>]) -> Mesh {
        let m = rings[0].len();
        let mut raw = Vec::new();
        for w in rings.windows(2) {
            for k in 0..m {
                let l = (k + 1) % m;
                raw.extend([[w[0][k], w[0][l], w[1][l]], [w[0][k], w[1][l], w[1][k]]]);
            }
        }
        let last = &rings[rings.len() - 1];
        for k in 1..m - 1 {
            raw.extend([[rings[0][0], rings[0][k + 1], rings[0][k]], [last[0], last[k], last[k + 1]]]);
        }
        let mut mesh = weld(&raw);
        orient(&mut mesh).unwrap();
        mesh
    }

    fn relief_of(mesh: &Mesh) -> (Option<ReliefShape>, StlSummary) {
        let (_, sum) = mesh_to_step(mesh, "teil").unwrap();
        assert!(sum.planes + sum.cylinders <= MAX_FACES);
        (sum.relief, sum)
    }

    /// Few faces, but sharp facets all over: a relief; nothing is written as
    /// a solid. Standing on its side or upside down it stays a solid, a
    /// relief is machined from above.
    #[test]
    fn an_edgy_relief_of_few_faces_is_a_relief() {
        // Ridges side by side: every face has two slanted neighbours only.
        let ridges = field_block(10, |x, _| if (x * 0.1).round() as i64 % 2 == 0 { 10.0 } else { 20.0 });
        let (shape, sum) = relief_of(&ridges);
        assert_eq!(shape, Some(ReliefShape::Edgy), "{sum:?}");
        let mesh = field_block(6, crystal);
        let (shape, sum) = relief_of(&mesh);
        assert_eq!(shape, Some(ReliefShape::Edgy), "{sum:?}");
        let dir = tempfile::tempdir().unwrap();
        let (stl, step) = (dir.path().join("k.stl"), dir.path().join("k.step"));
        crate::cad::relief::write_binary_stl(&stl, &mesh).unwrap();
        assert_eq!(stl_to_step(&stl, &step, StlUnit::Mm).unwrap_err(), ReliefShape::Edgy.why());
        assert!(!step.exists());
        for turn in [glam::DQuat::from_rotation_y(std::f64::consts::PI), glam::DQuat::from_rotation_y(std::f64::consts::FRAC_PI_2)] {
            let mut turned = mesh.clone();
            turned.verts.iter_mut().for_each(|p| *p = turn * *p);
            assert_eq!(relief_of(&turned).0, None, "{turn:?}");
        }
    }

    /// A round wall keeps the crystal a solid: a relief would lose it.
    #[test]
    fn a_round_wall_in_an_edgy_part_keeps_the_solid() {
        let crystal = field_block(6, crystal);
        let ring = |z: f64, r: f64| (0..24).map(|k| std::f64::consts::TAU * k as f64 / 24.0).map(|a| DVec3::new(150.0 + r * a.cos(), r * a.sin(), z)).collect::<Vec<_>>();
        let pin = loft(&[ring(0.0, 5.0), ring(20.0, 5.0)]);
        // A round boss beside it, in the same file.
        let n = crystal.verts.len() as u32;
        let mut both = crystal.clone();
        both.verts.extend(&pin.verts);
        both.tris.extend(pin.tris.iter().map(|t| t.map(|v| v + n)));
        let (shape, sum) = relief_of(&both);
        assert_eq!((shape, sum.solids), (None, 2), "{sum:?}");
    }

    /// Heights of a crystal on a 6 × 6 grid of 100 mm.
    fn crystal(x: f64, y: f64) -> f64 {
        let (i, j) = ((x * 0.06).round() as i64, (y * 0.06).round() as i64);
        10.0 + 6.0 * ((3 * i * i + 7 * j * j + i * j) % 5) as f64
    }

    /// A long figure (an oval spindle) is a relief, a short one is not.
    #[test]
    fn a_long_figure_of_few_faces_is_a_relief() {
        let spindle = |length: f64| {
            let rings: Vec<Vec<DVec3>> = (0..=10)
                .map(|i| {
                    let t = i as f64 / 10.0;
                    let r = 6.0 + 9.0 * (std::f64::consts::PI * t).sin();
                    (0..16)
                        .map(|k| std::f64::consts::TAU * k as f64 / 16.0)
                        .map(|a| DVec3::new(length * t, 1.2 * r * a.cos(), r * a.sin()))
                        .collect()
                })
                .collect();
            relief_of(&loft(&rings))
        };
        let (long, sum) = spindle(120.0);
        assert_eq!(long, Some(ReliefShape::LongFigure), "{sum:?}");
        let (short, sum) = spindle(40.0);
        assert_eq!(short, None, "{sum:?}");
    }

    /// The example parts with bores and pockets are loaded as solids.
    #[test]
    fn the_example_parts_stay_solids() {
        let dir = tempfile::tempdir().unwrap();
        for name in ["kreuzbohrung", "langloch", "platte_bohrung_tasche", "platte_kuppe", "rohr_fenster"] {
            let stl = Path::new(env!("CARGO_MANIFEST_DIR")).join(format!("testdata/stl/{name}.stl"));
            stl_to_step(&stl, &dir.path().join("teil.step"), StlUnit::Mm).unwrap_or_else(|e| panic!("{name}: {e}"));
        }
    }

    /// Simple parts with slopes stay solids: a box, a wedge, a pyramid's
    /// stump, a double chamfer all round, a long hexagon bar, a dome.
    #[test]
    fn simple_parts_with_slopes_stay_solids() {
        let square = |inset: f64, z: f64| {
            vec![
                DVec3::new(inset, inset, z),
                DVec3::new(100.0 - inset, inset, z),
                DVec3::new(100.0 - inset, 100.0 - inset, z),
                DVec3::new(inset, 100.0 - inset, z),
            ]
        };
        let bar = |x: f64| (0..6).map(|k| std::f64::consts::TAU * k as f64 / 6.0).map(|a| DVec3::new(x, 10.0 * a.cos(), 10.0 * a.sin())).collect();
        for (name, mesh) in [
            ("box", loft(&[square(0.0, 0.0), square(0.0, 10.0)])),
            ("wedge", field_block(4, |x, _| 5.0 + 0.2 * x)),
            ("stump", loft(&[square(0.0, 0.0), square(30.0, 30.0)])),
            ("double chamfer", loft(&[square(0.0, 0.0), square(0.0, 10.0), square(10.0, 20.0), square(30.0, 25.0)])),
            ("hexagon bar", loft(&[bar(0.0), bar(80.0)])),
            ("dome", field_block(12, |x, y| 10.0 + 0.003 * (x * (100.0 - x) + y * (100.0 - y)))),
        ] {
            let (shape, sum) = relief_of(&mesh);
            assert_eq!(shape, None, "{name}: {sum:?}");
        }
    }

    /// 2026-12-16: a smooth surface of 127 000 triangles took 74 s (every
    /// corner taken away was measured anew at each collapse), now 2 s; the
    /// thinned mesh is closed and keeps within the deviation.
    #[test]
    fn a_finely_meshed_smooth_surface_is_thinned_out_quickly() {
        let mesh = field_block(250, |x, y| 10.0 + 0.001 * (x * (100.0 - x) + y * (100.0 - y)));
        let free: Vec<bool> = mesh.tris.iter().map(|t| t.iter().any(|&v| mesh.verts[v as usize].z > 5.0)).collect();
        let fixed = free.iter().filter(|&&f| !f).count();
        let t0 = std::time::Instant::now();
        let mut thin = decimate(&mesh, &free, FREEFORM_TOL_MM);
        let secs = t0.elapsed().as_secs_f64();
        assert!(secs < 25.0, "{secs:.1} s");
        assert!(thin.tris.len() - fixed < 3000, "{} left", thin.tris.len() - fixed);
        orient(&mut thin).unwrap();
        for &p in mesh.verts.iter().step_by(61) {
            let d = thin
                .tris
                .iter()
                .map(|t| {
                    let [a, b, c] = t.map(|v| thin.verts[v as usize]);
                    point_tri_dist(p, a, b, c)
                })
                .fold(f64::INFINITY, f64::min);
            assert!(d <= FREEFORM_TOL_MM + 1e-9, "{d:.4} off at {p:?}");
        }
    }

    #[test]
    fn a_number_is_written_with_a_point() {
        assert_eq!(real(2.0), "2.0");
        assert_eq!(real(-0.5), "-0.5");
        assert_eq!(real(1e-12), "0.0");
    }

    /// 2026-12-20: a bar meshed in 0.25 mm facets (as exported finely) is one
    /// cylinder: the circle through three such facets is rough, the regrown
    /// fit not; before, every facet tried again for 30 s on a 480 000
    /// triangle bar.
    #[test]
    fn a_finely_faceted_bar_is_one_cylinder() {
        let (r, len, ns, nx) = (20.0, 20.0, 503usize, 81usize);
        let at = |i: usize, j: usize| {
            let th = std::f64::consts::TAU * (i % ns) as f64 / ns as f64;
            DVec3::new(len * j as f64 / (nx - 1) as f64, r * th.cos(), r * th.sin())
        };
        let mut raw = Vec::new();
        for j in 0..nx - 1 {
            for i in 0..ns {
                let (a, b, c, d) = (at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j + 1));
                raw.extend([[a, b, c], [a, c, d]]);
            }
        }
        let (c0, c1) = (DVec3::ZERO, DVec3::new(len, 0.0, 0.0));
        for i in 0..ns {
            raw.push([c0, at(i + 1, 0), at(i, 0)]);
            raw.push([c1, at(i, nx - 1), at(i + 1, nx - 1)]);
        }
        let mut m = weld(&raw);
        orient(&mut m).unwrap();
        let t0 = std::time::Instant::now();
        let (_, sum) = mesh_to_step(&m, "bar").unwrap();
        assert_eq!((sum.cylinders, sum.planes), (1, 2), "{sum:?}");
        assert!(t0.elapsed().as_secs_f64() < 10.0, "{:?}", t0.elapsed());
    }
}

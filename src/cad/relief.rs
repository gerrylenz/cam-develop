//! Relief: a free-form triangle mesh (an STL that makes no solid of a few
//! faces — open, or thousands of facets, say a carved rosette) machined from
//! above on its height map (accepted 2026-12-14).
//!
//! The import writes two files beside the STL: `<stem>_relief.step`, a box
//! round the mesh (a stand-in B-Rep: stock, placing, setups and display work
//! as for any part), and `<stem>_relief.stl`, the mesh itself. Loading that
//! STEP attaches the mesh to its body ([`attach`]); the recognition makes one
//! free-form feature of it and 3D roughing / finishing run on the mesh's
//! height map, never on the box.

use crate::cad::stl::{self, Mesh, StlUnit};
use glam::{DMat4, DVec3};
use std::path::{Path, PathBuf};

/// The relief mesh of a body, in the document's coordinates (import pose).
pub struct ReliefMesh {
    pub verts: Vec<DVec3>,
    pub tris: Vec<[u32; 3]>,
    /// Closed and every triangle turned outward: its normals hold all round
    /// (else the display guesses a side, see [`ReliefMesh::shown_normal`]).
    pub closed: bool,
}

impl std::fmt::Debug for ReliefMesh {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "ReliefMesh({} triangles)", self.tris.len())
    }
}

impl ReliefMesh {
    /// Its triangles placed by `m` (world).
    pub fn world_triangles(&self, m: DMat4) -> Vec<[DVec3; 3]> {
        let p: Vec<DVec3> = self.verts.iter().map(|v| m.transform_point3(*v)).collect();
        self.tris.iter().map(|t| [p[t[0] as usize], p[t[1] as usize], p[t[2] as usize]]).collect()
    }

    pub fn bounds(&self) -> (DVec3, DVec3) {
        self.verts.iter().fold((DVec3::INFINITY, DVec3::NEG_INFINITY), |(l, h), p| (l.min(*p), h.max(*p)))
    }

    /// How the display turns the normals of the triangles.
    fn facing(&self) -> Facing {
        if self.closed {
            return Facing::AsIs;
        }
        let (lo, hi) = self.bounds();
        let size = hi - lo;
        // Flat (a relief): seen from above. Long (a bar all round): away
        // from its centre line along the longest extent.
        if size.z <= 0.5 * size.x.min(size.y) {
            return Facing::Up;
        }
        let dir = if size.x >= size.y && size.x >= size.z {
            DVec3::X
        } else if size.y >= size.z {
            DVec3::Y
        } else {
            DVec3::Z
        };
        Facing::Away(0.5 * (lo + hi), dir)
    }

    /// The normal `n` of the triangle (a, b, c) as shown.
    fn shown_normal(f: Facing, [a, b, c]: [DVec3; 3], n: DVec3) -> DVec3 {
        let out = match f {
            Facing::AsIs => return n,
            Facing::Up => DVec3::Z,
            Facing::Away(at, dir) => {
                let d = (a + b + c) / 3.0 - at;
                d - dir * d.dot(dir)
            }
        };
        if n.dot(out) < 0.0 { -n } else { n }
    }
}

#[derive(Debug, Clone, Copy)]
enum Facing {
    AsIs,
    Up,
    Away(DVec3, DVec3),
}

/// What [`stl_to_relief`] made.
#[derive(Debug, Clone, Copy)]
pub struct ReliefSummary {
    pub triangles: usize,
    pub size: DVec3,
}

/// `teil_relief.step` beside `teil.stl` (or in the cache when that folder is
/// not writable); read in inches `teil_relief_from_inch.step`.
pub fn step_path(stl: &Path, unit: StlUnit) -> PathBuf {
    let stem = stl.file_stem().map(|s| s.to_string_lossy().into_owned()).unwrap_or_else(|| "stl".into());
    crate::cad::dxf::plate_dir(stl).join(format!("{stem}_relief{}.step", unit.file_tail()))
}

/// The mesh file of a relief STEP (`None`: no relief STEP).
pub fn mesh_path(step: &Path) -> Option<PathBuf> {
    let name = step.file_name()?.to_string_lossy();
    let stem = name.strip_suffix(".step").or_else(|| name.strip_suffix(".STEP"))?;
    stem.strip_suffix(stl::FROM_INCH).unwrap_or(stem).strip_suffix("_relief")?;
    Some(step.with_file_name(format!("{stem}.stl")))
}

/// Reads the STL at `stl` as a relief: its box as STEP at `out`, the mesh
/// beside it, both in mm. Open meshes are fine (only the top is machined).
pub fn stl_to_relief(stl: &Path, out: &Path, unit: StlUnit) -> Result<ReliefSummary, String> {
    let mesh = read_mesh(stl, unit)?;
    let (lo, hi) = bounds(&mesh);
    let size = hi - lo;
    if !(size.x > 1e-3 && size.y > 1e-3) {
        return Err(t!("stl.no_triangles").into());
    }
    // A flat relief still needs a box with height.
    let hi = DVec3::new(hi.x, hi.y, hi.z.max(lo.z + 0.01));
    let name = stl.file_stem().map(|s| s.to_string_lossy().into_owned()).unwrap_or_else(|| "relief".into());
    let (text, _) = stl::mesh_to_step(&box_mesh(lo, hi)?, &name)?;
    let mesh_file = mesh_path(out).ok_or_else(|| t!("stl.write_failed", e = out.display()).to_string())?;
    write_binary_stl(&mesh_file, &mesh).map_err(|e| t!("stl.write_failed", e = e))?;
    std::fs::write(out, text).map_err(|e| t!("stl.write_failed", e = e))?;
    Ok(ReliefSummary { triangles: mesh.tris.len(), size })
}

/// The relief mesh of the STEP at `step`, placed by `pose` (`None`: no
/// relief STEP or its mesh is missing).
pub fn load(step: &Path, pose: DMat4) -> Option<ReliefMesh> {
    let mut mesh = read_mesh(&mesh_path(step)?, StlUnit::Mm).ok()?;
    let closed = stl::orient(&mut mesh).is_ok();
    let mut tris = mesh.tris;
    // A mirroring pose turns the windings.
    if pose.determinant() < 0.0 {
        for t in &mut tris {
            t.swap(1, 2);
        }
    }
    Some(ReliefMesh { verts: mesh.verts.iter().map(|v| pose.transform_point3(*v)).collect(), tris, closed })
}

/// Attaches the relief mesh to the bodies of a document loaded from a
/// relief STEP and shows it in their place (the box stays the B-Rep).
pub fn attach(doc: &mut crate::cad::geometry::CadDocument, scene: &mut crate::scene::scene::Scene, pose: DMat4) {
    if doc.bodies.iter().all(|b| b.relief.is_some()) {
        return;
    }
    let Some(mesh) = load(&doc.source_path, pose) else { return };
    let mesh = std::sync::Arc::new(mesh);
    for body in &mut doc.bodies {
        if let Some(mid) = body.mesh_id {
            if let Some(rm) = scene.render_meshes.get_mut(&mid) {
                set_render_mesh(rm, &mesh);
            }
        }
        // The marking of the relief's feature (the box's top face) is the
        // mesh itself, not a plate floating over it at its highest point.
        let top = scene
            .render_meshes
            .values()
            .filter(|m| m.cad_body_id == body.id && m.cad_face_id.is_some() && !m.vertices.is_empty())
            .max_by(|a, b| min_z(&a.vertices).total_cmp(&min_z(&b.vertices)))
            .map(|m| m.id);
        if let Some(rm) = top.and_then(|id| scene.render_meshes.get_mut(&id)) {
            set_marking_mesh(rm, &mesh);
        }
        body.triangle_count = mesh.tris.len();
        body.vertex_count = mesh.verts.len();
        body.relief = Some(mesh.clone());
    }
}

fn set_render_mesh(rm: &mut crate::cad::geometry::RenderMeshData, mesh: &ReliefMesh) {
    // Flat shading per triangle: corners not shared (sharp carving).
    let f = mesh.facing();
    let mut verts = Vec::with_capacity(mesh.tris.len() * 3);
    let mut normals = Vec::with_capacity(mesh.tris.len() * 3);
    for t in &mesh.tris {
        let (a, b, c) = (mesh.verts[t[0] as usize], mesh.verts[t[1] as usize], mesh.verts[t[2] as usize]);
        let n = ReliefMesh::shown_normal(f, [a, b, c], (b - a).cross(c - a).normalize_or_zero());
        for p in [a, b, c] {
            verts.push(p);
            normals.push(n);
        }
    }
    rm.indices = (0..verts.len() as u32).collect();
    rm.vertices = verts;
    rm.normals = normals;
}

fn min_z(v: &[DVec3]) -> f64 {
    v.iter().map(|p| p.z).fold(f64::INFINITY, f64::min)
}

/// The mesh with its corners shared (half the memory of the shaded one),
/// normals averaged and turned as shaded: the orange marking over it.
fn set_marking_mesh(rm: &mut crate::cad::geometry::RenderMeshData, mesh: &ReliefMesh) {
    let f = mesh.facing();
    let mut normals = vec![DVec3::ZERO; mesh.verts.len()];
    for t in &mesh.tris {
        let (a, b, c) = (mesh.verts[t[0] as usize], mesh.verts[t[1] as usize], mesh.verts[t[2] as usize]);
        let n = ReliefMesh::shown_normal(f, [a, b, c], (b - a).cross(c - a));
        for &i in t {
            normals[i as usize] += n;
        }
    }
    rm.vertices = mesh.verts.clone();
    rm.normals = normals.into_iter().map(|n| n.try_normalize().unwrap_or(DVec3::Z)).collect();
    rm.indices = mesh.tris.iter().flatten().copied().collect();
}

fn read_mesh(path: &Path, unit: StlUnit) -> Result<Mesh, String> {
    Ok(stl::weld(&stl::read_triangles(path, unit)?))
}

fn bounds(mesh: &Mesh) -> (DVec3, DVec3) {
    mesh.verts.iter().fold((DVec3::INFINITY, DVec3::NEG_INFINITY), |(l, h), p| (l.min(*p), h.max(*p)))
}

fn box_mesh(lo: DVec3, hi: DVec3) -> Result<Mesh, String> {
    let c = |i: u32| DVec3::new(if i & 1 == 0 { lo.x } else { hi.x }, if i & 2 == 0 { lo.y } else { hi.y }, if i & 4 == 0 { lo.z } else { hi.z });
    let mut m = Mesh { verts: (0..8).map(c).collect(), tris: Vec::new() };
    for q in [[0, 2, 3, 1], [4, 5, 7, 6], [0, 1, 5, 4], [2, 6, 7, 3], [0, 4, 6, 2], [1, 3, 7, 5]] {
        m.tris.push([q[0], q[1], q[2]]);
        m.tris.push([q[0], q[2], q[3]]);
    }
    stl::orient(&mut m)?;
    Ok(m)
}

pub(crate) fn write_binary_stl(path: &Path, mesh: &Mesh) -> std::io::Result<()> {
    let mut out = Vec::with_capacity(84 + mesh.tris.len() * 50);
    let mut head = [0u8; 80];
    head[..19].copy_from_slice(b"cam-develop relief ");
    out.extend_from_slice(&head);
    out.extend_from_slice(&(mesh.tris.len() as u32).to_le_bytes());
    for t in &mesh.tris {
        let p = [mesh.verts[t[0] as usize], mesh.verts[t[1] as usize], mesh.verts[t[2] as usize]];
        let n = (p[1] - p[0]).cross(p[2] - p[0]).normalize_or_zero();
        for v in std::iter::once(n).chain(p) {
            for x in [v.x, v.y, v.z] {
                out.extend_from_slice(&(x as f32).to_le_bytes());
            }
        }
        out.extend_from_slice(&[0, 0]);
    }
    std::fs::write(path, out)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A dome of facets with an open underside becomes a relief: its box as
    /// STEP, the mesh beside it, read back placed.
    #[test]
    fn an_open_dome_becomes_a_relief() {
        let dir = tempfile::tempdir().unwrap();
        let stl = dir.path().join("kuppel.stl");
        let mut raw = Vec::new();
        let n = 16;
        let h = |x: f64, y: f64| 5.0 * (1.0 - (x * x + y * y) / 800.0).max(0.0);
        for i in 0..n {
            for j in 0..n {
                let (x0, y0) = (-20.0 + 40.0 * i as f64 / n as f64, -20.0 + 40.0 * j as f64 / n as f64);
                let d = 40.0 / n as f64;
                let p = |x: f64, y: f64| DVec3::new(x, y, h(x, y));
                raw.push([p(x0, y0), p(x0 + d, y0), p(x0 + d, y0 + d)]);
                raw.push([p(x0, y0), p(x0 + d, y0 + d), p(x0, y0 + d)]);
            }
        }
        write_binary_stl(&stl, &stl::weld(&raw)).unwrap();
        assert!(stl::read_stl(&stl, StlUnit::Mm).is_err(), "open: no solid");
        let step = step_path(&stl, StlUnit::Mm);
        let sum = stl_to_relief(&stl, &step, StlUnit::Mm).unwrap();
        assert_eq!(sum.triangles, 2 * n * n);
        assert!((sum.size - DVec3::new(40.0, 40.0, 5.0)).length() < 1e-3, "{sum:?}");
        assert!(step.is_file() && mesh_path(&step).unwrap().is_file());
        let m = load(&step, DMat4::from_translation(DVec3::new(0.0, 0.0, 10.0))).unwrap();
        let (lo, hi) = m.bounds();
        assert!((lo.z - 10.0).abs() < 1e-4 && (hi.z - 15.0).abs() < 1e-4, "{lo:?} {hi:?}");
        assert!(mesh_path(Path::new("/x/teil.step")).is_none());
        // The same file read in inches: box and mesh 25.4 times as large, in
        // files of their own; the mm ones stay.
        let inch = step_path(&stl, StlUnit::Inch);
        assert_ne!(inch, step);
        let sum = stl_to_relief(&stl, &inch, StlUnit::Inch).unwrap();
        assert!((sum.size - 25.4 * DVec3::new(40.0, 40.0, 5.0)).length() < 1e-3, "{sum:?}");
        let (lo, hi) = load(&inch, DMat4::IDENTITY).unwrap().bounds();
        assert!((hi - lo - sum.size).length() < 1e-3, "{lo:?} {hi:?}");
        let (lo, hi) = load(&step, DMat4::IDENTITY).unwrap().bounds();
        assert!((hi - lo - DVec3::new(40.0, 40.0, 5.0)).length() < 1e-3);
        assert!(mesh_path(Path::new("/x/teil_from_inch.step")).is_none());
    }

    /// The display mesh's normals of `stl` loaded as a relief, with the
    /// triangles' centres.
    fn shown(raw: &[[DVec3; 3]]) -> (bool, Vec<(DVec3, DVec3)>) {
        let dir = tempfile::tempdir().unwrap();
        let stl = dir.path().join("stab.stl");
        write_binary_stl(&stl, &stl::weld(raw)).unwrap();
        let step = step_path(&stl, StlUnit::Mm);
        stl_to_relief(&stl, &step, StlUnit::Mm).unwrap();
        let m = load(&step, DMat4::IDENTITY).unwrap();
        let mut rm = crate::cad::geometry::RenderMeshData {
            id: crate::scene::object_id::MeshId(0),
            cad_body_id: crate::scene::object_id::BodyId(0),
            cad_face_id: None,
            vertices: Vec::new(),
            normals: Vec::new(),
            indices: Vec::new(),
        };
        set_render_mesh(&mut rm, &m);
        let out = rm.vertices.chunks(3).zip(rm.normals.chunks(3)).map(|(v, n)| ((v[0] + v[1] + v[2]) / 3.0, n[0])).collect();
        (m.closed, out)
    }

    /// A bar along X (radius 10, length 60), its triangles turned inward
    /// half of them: with its ends closed or open.
    fn bar(caps: bool) -> Vec<[DVec3; 3]> {
        let (ns, nx) = (24usize, 7usize);
        let at = |i: usize, j: usize| {
            let th = std::f64::consts::TAU * (i % ns) as f64 / ns as f64;
            DVec3::new(60.0 * j as f64 / (nx - 1) as f64, 10.0 * th.cos(), 10.0 * th.sin())
        };
        let mut t = Vec::new();
        for j in 0..nx - 1 {
            for i in 0..ns {
                let (a, b, c, d) = (at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j + 1));
                if (i + j) % 2 == 0 { t.extend([[a, b, c], [a, c, d]]) } else { t.extend([[a, c, b], [a, d, c]]) }
            }
        }
        if caps {
            let (c0, c1) = (DVec3::ZERO, DVec3::new(60.0, 0.0, 0.0));
            for i in 0..ns {
                t.push([c0, at(i + 1, 0), at(i, 0)]);
                t.push([c1, at(i, nx - 1), at(i + 1, nx - 1)]);
            }
        }
        t
    }

    /// 2026-12-20: a bar machined all round shows its underside lit as its
    /// top: closed, every normal outward; open, away from its centre line.
    #[test]
    fn a_relief_bar_faces_outward_all_round() {
        for caps in [true, false] {
            let (closed, tris) = shown(&bar(caps));
            assert_eq!(closed, caps);
            let mut under = 0;
            for (c, n) in tris {
                let radial = DVec3::new(0.0, c.y, c.z);
                if c.x > 1e-6 && c.x < 60.0 - 1e-6 {
                    assert!(n.dot(radial) > 0.0, "caps {caps}: {c:?} {n:?}");
                    under += usize::from(c.z < -5.0);
                } else {
                    // An end cap: along the axis, outward.
                    assert!(n.x * (c.x - 30.0) > 0.0, "{c:?} {n:?}");
                }
            }
            assert!(under > 10);
        }
    }

    /// An open dome stays lit from above.
    #[test]
    fn an_open_relief_is_seen_from_above() {
        let n = 8;
        let h = |x: f64, y: f64| 5.0 * (1.0 - (x * x + y * y) / 800.0).max(0.0);
        let mut raw = Vec::new();
        for i in 0..n {
            for j in 0..n {
                let d = 40.0 / n as f64;
                let (x0, y0) = (-20.0 + d * i as f64, -20.0 + d * j as f64);
                let p = |x: f64, y: f64| DVec3::new(x, y, h(x, y));
                // Every other cell wound downward.
                if (i + j) % 2 == 0 {
                    raw.push([p(x0, y0), p(x0 + d, y0), p(x0 + d, y0 + d)]);
                } else {
                    raw.push([p(x0, y0), p(x0 + d, y0 + d), p(x0 + d, y0)]);
                }
                raw.push([p(x0, y0), p(x0 + d, y0 + d), p(x0, y0 + d)]);
            }
        }
        let (closed, tris) = shown(&raw);
        assert!(!closed);
        assert!(tris.iter().all(|(_, n)| n.z >= 0.0));
    }
}

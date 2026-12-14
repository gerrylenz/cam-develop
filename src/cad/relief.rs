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

use crate::cad::stl::{self, Mesh};
use glam::{DMat4, DVec3};
use std::path::{Path, PathBuf};

/// The relief mesh of a body, in the document's coordinates (import pose).
pub struct ReliefMesh {
    pub verts: Vec<DVec3>,
    pub tris: Vec<[u32; 3]>,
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
}

/// What [`stl_to_relief`] made.
#[derive(Debug, Clone, Copy)]
pub struct ReliefSummary {
    pub triangles: usize,
    pub size: DVec3,
}

/// `teil_relief.step` beside `teil.stl` (or in the cache when that folder is
/// not writable).
pub fn step_path(stl: &Path) -> PathBuf {
    let stem = stl.file_stem().map(|s| s.to_string_lossy().into_owned()).unwrap_or_else(|| "stl".into());
    crate::cad::dxf::plate_dir(stl).join(format!("{stem}_relief.step"))
}

/// The mesh file of a relief STEP (`None`: no relief STEP).
pub fn mesh_path(step: &Path) -> Option<PathBuf> {
    let name = step.file_name()?.to_string_lossy();
    let stem = name.strip_suffix("_relief.step").or_else(|| name.strip_suffix("_relief.STEP"))?;
    Some(step.with_file_name(format!("{stem}_relief.stl")))
}

/// Reads the STL at `stl` as a relief: its box as STEP at `out`, the mesh
/// beside it. Open meshes are fine (only the top is machined).
pub fn stl_to_relief(stl: &Path, out: &Path) -> Result<ReliefSummary, String> {
    let mesh = read_mesh(stl)?;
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
    let mesh = read_mesh(&mesh_path(step)?).ok()?;
    Some(ReliefMesh { verts: mesh.verts.iter().map(|v| pose.transform_point3(*v)).collect(), tris: mesh.tris })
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
    let mut verts = Vec::with_capacity(mesh.tris.len() * 3);
    let mut normals = Vec::with_capacity(mesh.tris.len() * 3);
    for t in &mesh.tris {
        let (a, b, c) = (mesh.verts[t[0] as usize], mesh.verts[t[1] as usize], mesh.verts[t[2] as usize]);
        let n = (b - a).cross(c - a).normalize_or_zero();
        // Open meshes may face down in places: seen from above.
        let n = if n.z < 0.0 { -n } else { n };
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
/// normals averaged and seen from above: the orange marking over it.
fn set_marking_mesh(rm: &mut crate::cad::geometry::RenderMeshData, mesh: &ReliefMesh) {
    let mut normals = vec![DVec3::ZERO; mesh.verts.len()];
    for t in &mesh.tris {
        let (a, b, c) = (mesh.verts[t[0] as usize], mesh.verts[t[1] as usize], mesh.verts[t[2] as usize]);
        let n = (b - a).cross(c - a);
        let n = if n.z < 0.0 { -n } else { n };
        for &i in t {
            normals[i as usize] += n;
        }
    }
    rm.vertices = mesh.verts.clone();
    rm.normals = normals.into_iter().map(|n| n.try_normalize().unwrap_or(DVec3::Z)).collect();
    rm.indices = mesh.tris.iter().flatten().copied().collect();
}

fn read_mesh(path: &Path) -> Result<Mesh, String> {
    let bytes = std::fs::read(path).map_err(|e| t!("stl.unreadable", e = e))?;
    let raw = if stl::is_binary(&bytes) { stl::parse_binary(&bytes)? } else { stl::parse_ascii(&bytes)? };
    if raw.is_empty() {
        return Err(t!("stl.no_triangles").into());
    }
    Ok(stl::weld(&raw))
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
        assert!(stl::read_stl(&stl).is_err(), "open: no solid");
        let step = step_path(&stl);
        let sum = stl_to_relief(&stl, &step).unwrap();
        assert_eq!(sum.triangles, 2 * n * n);
        assert!((sum.size - DVec3::new(40.0, 40.0, 5.0)).length() < 1e-3, "{sum:?}");
        assert!(step.is_file() && mesh_path(&step).unwrap().is_file());
        let m = load(&step, DMat4::from_translation(DVec3::new(0.0, 0.0, 10.0))).unwrap();
        let (lo, hi) = m.bounds();
        assert!((lo.z - 10.0).abs() < 1e-4 && (hi.z - 15.0).abs() < 1e-4, "{lo:?} {hi:?}");
        assert!(mesh_path(Path::new("/x/teil.step")).is_none());
    }
}

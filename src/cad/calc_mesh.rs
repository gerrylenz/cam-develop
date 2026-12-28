//! The calculation mesh of a body: tessellated from its exact B-Rep at one
//! fixed tolerance, whatever the display quality. Checks and calculations
//! that need triangles take these; the render meshes of the scene are for
//! the screen.
//!
//! One mesh per body: [`crate::cad::geometry::OcctShapeHandle::calc_mesh`]
//! makes it when it is first asked for and keeps it with the B-Rep.
//! [`of_file`] is the same mesh for a B-Rep written to a file (a body placed
//! in the scene, as path generation reads it).
//!
//! Unknown is not free: a B-Rep that cannot be tessellated gives an error,
//! never another mesh in its place.

use glam::{DMat4, DVec3};
use std::ops::Range;
use std::path::Path;
use std::sync::{Arc, Mutex};

pub use crate::geometry::tolerances::{CALC_ANGLE_RAD, CALC_DEFLECTION_MM};

/// Triangles of one body, in the body's coordinates, turned outward as its
/// faces are.
#[derive(Clone, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct CalcMesh {
    pub vertices: Vec<DVec3>,
    pub indices: Vec<u32>,
    /// Triangles of every B-Rep face, in the order of the faces in the shape;
    /// empty for a face without any.
    pub faces: Vec<Range<usize>>,
    /// Faces that are loose sheets lying on the surface of the closed rest
    /// (marks on the part): they bound no material ([`Self::material`]).
    pub sheets: Vec<usize>,
}

impl std::fmt::Debug for CalcMesh {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "CalcMesh({} triangles on {} faces)", self.triangle_count(), self.faces.len())
    }
}

impl CalcMesh {
    /// A mesh that is the body itself (a relief), without faces.
    pub fn of_relief(mesh: &crate::cad::relief::ReliefMesh) -> Self {
        Self { vertices: mesh.verts.clone(), indices: mesh.tris.iter().flatten().copied().collect(), faces: Vec::new(), sheets: Vec::new() }
    }

    pub fn triangle_count(&self) -> usize {
        self.indices.len() / 3
    }

    fn triangle(&self, t: &[u32]) -> [DVec3; 3] {
        [0, 1, 2].map(|k| self.vertices[t[k] as usize])
    }

    /// Every face of the B-Rep gave triangles: nothing of it is missing.
    pub fn is_complete(&self) -> bool {
        !self.indices.is_empty() && self.faces.iter().all(|f| !f.is_empty())
    }

    /// The triangles of face `k`.
    pub fn face_triangles(&self, k: usize) -> impl Iterator<Item = [DVec3; 3]> + '_ {
        let r = self.faces.get(k).cloned().unwrap_or(0..0);
        self.indices[3 * r.start..3 * r.end].chunks_exact(3).map(|t| self.triangle(t))
    }

    /// The corners of face `k`'s triangles, each once (the vertices of a face
    /// stand together).
    pub fn face_vertices(&self, k: usize) -> &[DVec3] {
        let r = self.faces.get(k).cloned().unwrap_or(0..0);
        let of = &self.indices[3 * r.start..3 * r.end];
        match (of.iter().min(), of.iter().max()) {
            (Some(&a), Some(&b)) => &self.vertices[a as usize..=b as usize],
            _ => &[],
        }
    }

    /// The triangles that bound the material (no [`Self::sheets`]), moved by
    /// `world`.
    pub fn triangles(&self, world: DMat4) -> impl Iterator<Item = [DVec3; 3]> + '_ {
        let skip: Vec<Range<usize>> = self.sheets.iter().filter_map(|k| self.faces.get(*k).cloned()).collect();
        self.indices
            .chunks_exact(3)
            .enumerate()
            .filter(move |(i, _)| !skip.iter().any(|r| r.contains(i)))
            .map(move |(_, t)| self.triangle(t).map(|p| world.transform_point3(p)))
    }

    /// The outlines of the horizontal section at height `z`: closed loops,
    /// first point not repeated. They follow the edges the triangles share,
    /// so nothing has to be joined by distance. `None` where the mesh has a
    /// gap at this height.
    pub fn section(&self, z: f64) -> Option<Vec<Vec<DVec3>>> {
        // Points within a micrometre are one; a second grid for those that
        // fall on either side of a cell's border.
        self.section_on(z, 0.0).or_else(|| self.section_on(z, 0.5))
    }

    fn section_on(&self, z: f64, shift: f64) -> Option<Vec<Vec<DVec3>>> {
        use std::collections::HashMap;
        type Key = [i64; 3];
        let key = |p: DVec3| p.to_array().map(|v| (v * 1000.0 + shift).round() as i64);
        // Above or below by the grid, the same for every triangle at a point.
        let level = z * 1000.0 + shift;
        let above = |k: &Key| k[2] as f64 > level;
        // Where the section crosses an edge, and the crossings next to it.
        let mut at: HashMap<(Key, Key), usize> = HashMap::new();
        let mut nodes: Vec<(DVec3, Vec<usize>)> = Vec::new();
        for t in self.triangles(DMat4::IDENTITY) {
            let k = t.map(key);
            let mut crossed = [0usize; 2];
            let mut n = 0;
            for (i, j) in [(0, 1), (1, 2), (2, 0)] {
                if above(&k[i]) == above(&k[j]) {
                    continue;
                }
                let (lo, hi) = if above(&k[j]) { (i, j) } else { (j, i) };
                let id = *at.entry((k[lo], k[hi])).or_insert_with(|| {
                    let (a, b) = (t[lo], t[hi]);
                    let f = if b.z - a.z > 1e-12 { ((z - a.z) / (b.z - a.z)).clamp(0.0, 1.0) } else { 0.5 };
                    nodes.push((a.lerp(b, f), Vec::with_capacity(2)));
                    nodes.len() - 1
                });
                crossed[n] = id;
                n += 1;
            }
            // (Two corners in one point: there and back on the same edge.)
            if n == 2 && crossed[0] != crossed[1] {
                nodes[crossed[0]].1.push(crossed[1]);
                nodes[crossed[1]].1.push(crossed[0]);
            }
        }
        if nodes.iter().any(|(_, next)| next.len() % 2 == 1) {
            return None;
        }
        let mut loops = Vec::new();
        for start in 0..nodes.len() {
            while let Some(mut i) = nodes[start].1.pop() {
                let mut from = start;
                let mut ring = vec![nodes[start].0];
                loop {
                    let back = nodes[i].1.iter().position(|n| *n == from)?;
                    nodes[i].1.swap_remove(back);
                    if i == start {
                        break;
                    }
                    ring.push(nodes[i].0);
                    from = i;
                    i = nodes[i].1.pop()?;
                }
                loops.push(ring);
            }
        }
        Some(loops)
    }

    /// The triangles of every face.
    pub fn triangles_by_face(&self) -> Vec<Vec<[DVec3; 3]>> {
        (0..self.faces.len()).map(|k| self.face_triangles(k).collect()).collect()
    }

    /// From the kernel's buffer. Any inconsistency is an error.
    fn decode(flat: &[f64]) -> Result<Self, String> {
        use crate::cam::face_mapped_mesh::{FaceMeshError, FaceOrientation, decode_bridge_mesh};
        let raw = decode_bridge_mesh(flat).map_err(|e| e.to_string())?;
        if raw.status != 0 {
            return Err(FaceMeshError::Kernel { status: raw.status }.to_string());
        }
        let mut out = Self::default();
        for f in &raw.faces {
            let base = out.vertices.len();
            let first = out.triangle_count();
            if !f.nodes.iter().all(|p| p.is_finite()) || base + f.nodes.len() > u32::MAX as usize {
                return Err(format!("face {}: bad points", f.face_index));
            }
            out.vertices.extend(&f.nodes);
            for t in &f.raw_triangles {
                let [a, b, c] = *t;
                if [a, b, c].iter().any(|&i| i < 1 || i as usize > f.nodes.len()) {
                    return Err(format!("face {}: bad triangle", f.face_index));
                }
                let t = if f.orientation == Some(FaceOrientation::Reversed) { [a, c, b] } else { [a, b, c] };
                out.indices.extend(t.map(|i| (base + i as usize - 1) as u32));
            }
            out.faces.push(first..out.triangle_count());
        }
        if out.indices.is_empty() {
            return Err("no triangles".into());
        }
        out.sheets = out.sheets_on_the_surface();
        Ok(out)
    }

    /// The mesh that bounds the material: without its [`Self::sheets`]. Their
    /// free rim made a closed body look open there.
    pub fn material(self: &Arc<Self>) -> Arc<Self> {
        if self.sheets.is_empty() {
            return self.clone();
        }
        let mut out = Self { vertices: self.vertices.clone(), ..Self::default() };
        for (k, r) in self.faces.iter().enumerate() {
            let first = out.triangle_count();
            if !self.sheets.contains(&k) {
                out.indices.extend(&self.indices[3 * r.start..3 * r.end]);
            }
            out.faces.push(first..out.triangle_count());
        }
        Arc::new(out)
    }

    /// Faces that hang together with no closed surface and lie flat on the
    /// rest, which is closed without them. Anything else with a free edge
    /// stays what it is: a gap.
    fn sheets_on_the_surface(&self) -> Vec<usize> {
        use std::collections::HashMap;
        type Key = [i64; 3];
        let key = |i: u32| self.vertices[i as usize].to_array().map(|v| (v * 1000.0).round() as i64);
        // The faces at every edge, one entry for each triangle.
        let mut edges: HashMap<(Key, Key), Vec<usize>> = HashMap::with_capacity(self.indices.len() / 2);
        for (f, r) in self.faces.iter().enumerate() {
            for t in self.indices[3 * r.start..3 * r.end].chunks_exact(3) {
                let k = [key(t[0]), key(t[1]), key(t[2])];
                if k[0] == k[1] || k[1] == k[2] || k[0] == k[2] {
                    continue;
                }
                for (i, j) in [(0, 1), (1, 2), (2, 0)] {
                    edges.entry((k[i].min(k[j]), k[i].max(k[j]))).or_default().push(f);
                }
            }
        }
        if edges.values().all(|e| e.len() % 2 == 0) {
            return Vec::new();
        }
        // Faces joined where exactly two triangles meet belong together.
        let mut of: Vec<usize> = (0..self.faces.len()).collect();
        fn root(of: &mut [usize], mut i: usize) -> usize {
            while of[i] != i {
                of[i] = of[of[i]];
                i = of[i];
            }
            i
        }
        for e in edges.values().filter(|e| e.len() == 2) {
            let (a, b) = (root(&mut of, e[0]), root(&mut of, e[1]));
            of[a.max(b)] = a.min(b);
        }
        let of: Vec<usize> = (0..of.len()).map(|i| root(&mut of, i)).collect();
        let mut open: Vec<usize> = edges.values().filter(|e| e.len() % 2 == 1).flatten().map(|f| of[*f]).collect();
        open.sort_unstable();
        open.dedup();
        // At an edge of the body itself the sheet's rim makes three: the
        // closed rest is no sheet, it is not flat.
        let flat = |g: usize| {
            let mut n: Option<(DVec3, f64)> = None;
            (0..self.faces.len()).filter(|f| of[*f] == g).flat_map(|f| self.face_triangles(f)).all(|t| match (n, plane(&t)) {
                (_, None) => true,
                (None, p) => {
                    n = p;
                    true
                }
                (Some((n, d)), _) => t.iter().all(|p| (p.dot(n) - d).abs() <= SHEET_TOL_MM),
            })
        };
        open.retain(|g| flat(*g));
        // Closed without them?
        if open.is_empty() || !edges.values().all(|e| e.iter().filter(|f| !open.contains(&of[**f])).count() % 2 == 0) {
            return Vec::new();
        }
        let (sheets, rest): (Vec<usize>, Vec<usize>) = (0..self.faces.len()).partition(|f| open.contains(&of[*f]));
        let rest: Vec<[DVec3; 3]> = rest.iter().flat_map(|f| self.face_triangles(*f)).collect();
        // One that does not lie on the rest: none is taken away.
        let on = |t: &[DVec3; 3]| lies_on(t, &rest);
        if sheets.iter().flat_map(|f| self.face_triangles(*f)).all(|t| on(&t)) { sheets } else { Vec::new() }
    }
}

/// A sheet this near the surface lies on it [mm].
const SHEET_TOL_MM: f64 = 1e-4;

/// Unit normal and distance of the triangle's plane; `None` without area.
fn plane(t: &[DVec3; 3]) -> Option<(DVec3, f64)> {
    let n = (t[1] - t[0]).cross(t[2] - t[0]);
    (n.length() > 1e-12).then(|| {
        let n = n.normalize();
        (n, n.dot(t[0]))
    })
}

/// Is the triangle covered, to its full area and once, by triangles of `rest`
/// in its plane?
fn lies_on(t: &[DVec3; 3], rest: &[[DVec3; 3]]) -> bool {
    use crate::cam::material_side::facing_geometry::cut_polygon;
    let Some((n, d)) = plane(t) else { return true };
    let area = |p: &[DVec3]| (1..p.len().saturating_sub(1)).map(|i| (p[i] - p[0]).cross(p[i + 1] - p[0]).dot(n)).sum::<f64>().abs();
    let (lo, hi) = (t[0].min(t[1]).min(t[2]), t[0].max(t[1]).max(t[2]));
    let tol = DVec3::splat(SHEET_TOL_MM);
    let mut covered = 0.0;
    for r in rest {
        if !r.iter().all(|p| (p.dot(n) - d).abs() <= SHEET_TOL_MM)
            || r[0].max(r[1]).max(r[2]).cmplt(lo - tol).any()
            || r[0].min(r[1]).min(r[2]).cmpgt(hi + tol).any()
        {
            continue;
        }
        // The part of `r` within the three sides of `t`.
        let mut part = r.to_vec();
        for i in 0..3 {
            let inward = n.cross(t[(i + 1) % 3] - t[i]);
            part = cut_polygon(&part, |p| (p - t[i]).dot(inward));
            if part.len() < 3 {
                break;
            }
        }
        covered += area(&part);
    }
    let own = area(t);
    (covered - own).abs() <= 1e-3 * own.max(1e-6)
}

/// The calculation mesh of the B-Rep file `path`. The last few are kept by
/// their content: every pass over a part asks for the same one.
pub fn of_file(path: &Path) -> Result<Arc<CalcMesh>, String> {
    const KEPT: usize = 4;
    type Kept = Vec<(blake3::Hash, Arc<CalcMesh>)>;
    static LAST: Mutex<Kept> = Mutex::new(Vec::new());
    let key = blake3::hash(&std::fs::read(path).map_err(|e| e.to_string())?);
    if let Ok(mut last) = LAST.lock() {
        if let Some(i) = last.iter().position(|k| k.0 == key) {
            let k = last.remove(i);
            let mesh = k.1.clone();
            last.push(k);
            return Ok(mesh);
        }
    }
    // A triangulation stored in the B-Rep (the display's) is cleaned away.
    let flat = crate::cad::occt_cyl::mesh_brep_faces_raw(path, CALC_DEFLECTION_MM, CALC_ANGLE_RAD, false, true, -1);
    let mesh = Arc::new(CalcMesh::decode(&flat)?);
    if let Ok(mut last) = LAST.lock() {
        if last.len() >= KEPT {
            last.remove(0);
        }
        last.push((key, mesh.clone()));
    }
    Ok(mesh)
}

/// The calculation mesh of a B-Rep given as text.
pub(crate) fn of_text(brep: &str) -> Result<Arc<CalcMesh>, String> {
    let file = tempfile::Builder::new().prefix("cam_calc_").suffix(".brep").tempfile().map_err(|e| e.to_string())?;
    std::fs::write(file.path(), brep).map_err(|e| e.to_string())?;
    of_file(file.path())
}

#[cfg(test)]
mod sheet_tests {
    use super::*;

    /// A closed 10 mm cube; faces in the order -z, +z, and the four sides.
    fn cube() -> CalcMesh {
        let vertices = [0.0, 10.0].iter().flat_map(|z| [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)].map(|(x, y)| DVec3::new(x, y, *z))).collect();
        let mut m = CalcMesh { vertices, ..Default::default() };
        for q in [[0, 3, 2, 1], [4, 5, 6, 7], [0, 1, 5, 4], [1, 2, 6, 5], [2, 3, 7, 6], [3, 0, 4, 7]] {
            let first = m.triangle_count();
            m.indices.extend([q[0], q[1], q[2], q[0], q[2], q[3]]);
            m.faces.push(first..first + 2);
        }
        m
    }

    /// `cube` with one more square face.
    fn with_square(mut m: CalcMesh, corners: [DVec3; 4]) -> CalcMesh {
        let n = m.vertices.len() as u32;
        let first = m.triangle_count();
        m.vertices.extend(corners);
        m.indices.extend([n, n + 1, n + 2, n, n + 2, n + 3]);
        m.faces.push(first..first + 2);
        m
    }

    fn square(lo: f64, hi: f64, z: f64) -> [DVec3; 4] {
        [(lo, lo), (hi, lo), (hi, hi), (lo, hi)].map(|(x, y)| DVec3::new(x, y, z))
    }

    /// A mark on a face of a closed body bounds nothing (nist_ctc_04: a disc
    /// Ø35 on the underside made all below it unknown).
    #[test]
    fn a_mark_on_the_surface_is_no_gap() {
        assert!(cube().sheets_on_the_surface().is_empty());
        let mut m = with_square(cube(), square(3.0, 7.0, 10.0));
        m.sheets = m.sheets_on_the_surface();
        assert_eq!(m.sheets, [6]);
        assert_eq!(m.triangles(DMat4::IDENTITY).count(), 12);
        let body = Arc::new(m).material();
        assert_eq!((body.triangle_count(), body.faces.len(), body.faces[6].len()), (12, 7, 0));
        assert_eq!(crate::cam::part_gouge::open_edges(&body).1, 0);
    }

    /// The section of a closed mesh is closed at every height, also at that of
    /// its corners; with a gap there is none.
    #[test]
    fn the_section_is_closed_or_none() {
        let area = |l: &[DVec3]| crate::geometry::polygon::signed_area(&l.iter().map(|p| (p.x, p.y)).collect::<Vec<_>>()).abs();
        let m = cube();
        for z in [0.001, 3.3, 5.0, 9.99] {
            let s = m.section(z).unwrap();
            assert_eq!(s.len(), 1, "{z}");
            assert!((area(&s[0]) - 100.0).abs() < 1e-9 && s[0].iter().all(|p| (p.z - z).abs() < 1e-9), "{z}: {s:?}");
        }
        for z in [0.0, 10.0] {
            assert!(m.section(z).is_some(), "{z}");
        }
        assert_eq!(m.section(-1.0), Some(Vec::new()));
        assert_eq!(m.section(11.0), Some(Vec::new()));
        // Without one side.
        let mut open = cube();
        let r = open.faces.pop().unwrap();
        open.indices.truncate(3 * r.start);
        assert_eq!(open.section(5.0), None);
    }

    /// Everything else with a free edge stays a gap.
    #[test]
    fn a_real_gap_stays_one() {
        // Off the surface, inside the body, and past its edge.
        for sheet in [square(3.0, 7.0, 10.01), square(3.0, 7.0, 5.0), square(7.0, 12.0, 10.0)] {
            assert!(with_square(cube(), sheet).sheets_on_the_surface().is_empty(), "{sheet:?}");
        }
        // A face is missing, with and without a mark elsewhere; and a patch
        // that does not close the hole.
        let mut open = cube();
        let r = open.faces.remove(1);
        open.indices.drain(3 * r.start..3 * r.end);
        open.faces.iter_mut().skip(1).for_each(|f| *f = f.start - 2..f.end - 2);
        assert!(open.sheets_on_the_surface().is_empty());
        assert!(with_square(open.clone(), square(3.0, 7.0, 0.0)).sheets_on_the_surface().is_empty());
        assert!(with_square(open, square(0.1, 9.9, 10.0)).sheets_on_the_surface().is_empty());
    }
}

#[cfg(test)]
mod kernel_tests {
    use super::*;
    use crate::cad::occt_cyl::{mesh_brep_faces_raw, write_box_solid_brep, write_compound_two_brep, write_located_box_brep};

    fn volume(m: &CalcMesh) -> f64 {
        m.triangles(DMat4::IDENTITY).map(|[a, b, c]| a.dot(b.cross(c)) / 6.0).sum()
    }

    /// A body that stands where it is by a location in the B-Rep: moved
    /// once, turned outward on every face.
    #[test]
    fn a_located_body_is_meshed_where_it_stands() {
        let dir = tempfile::tempdir().unwrap();
        let (plain, placed) = (dir.path().join("plain.brep"), dir.path().join("placed.brep"));
        let (size, t) = (DVec3::new(10.0, 20.0, 30.0), DVec3::new(100.0, -50.0, 7.0));
        assert!(write_located_box_brep(&plain, size, DVec3::ZERO, 0.0) && write_located_box_brep(&placed, size, t, 30.0));
        let (a, b) = (of_file(&plain).unwrap(), of_file(&placed).unwrap());
        let m = DMat4::from_translation(t) * DMat4::from_rotation_z(30f64.to_radians());
        assert_eq!(a.vertices.len(), b.vertices.len());
        assert!(a.vertices.iter().zip(&b.vertices).all(|(p, q)| (m.transform_point3(*p) - *q).length() < 1e-9));
        for (mesh, mid) in [(&a, 0.5 * size), (&b, m.transform_point3(0.5 * size))] {
            assert!(mesh.is_complete() && mesh.faces.len() == 6);
            assert!((volume(mesh) - 6000.0).abs() < 1e-6);
            for [p, q, r] in (0..6).flat_map(|k| mesh.face_triangles(k)) {
                assert!((q - p).cross(r - p).dot(p - mid) > 0.0);
            }
        }
    }

    /// Two solids in one shape: the faces of both, each on its own solid.
    #[test]
    fn a_compound_gives_the_faces_of_every_solid() {
        let dir = tempfile::tempdir().unwrap();
        let [a, b, ab] = ["a.brep", "b.brep", "ab.brep"].map(|n| dir.path().join(n));
        assert!(write_box_solid_brep(&a, DVec3::ZERO, DVec3::splat(10.0)));
        assert!(write_box_solid_brep(&b, DVec3::new(20.0, 0.0, 0.0), DVec3::new(30.0, 10.0, 10.0)));
        assert!(write_compound_two_brep(&ab, &a, &b));
        let m = of_file(&ab).unwrap();
        assert!(m.is_complete() && m.faces.len() == 12);
        let on = |lo: f64, hi: f64| (0..12).filter(|k| m.face_vertices(*k).iter().all(|p| p.x >= lo - 1e-9 && p.x <= hi + 1e-9)).count();
        assert_eq!((on(0.0, 10.0), on(20.0, 30.0)), (6, 6));
        assert!((volume(&m) - 2000.0).abs() < 1e-6);
    }

    /// Triangles stored in the B-Rep (by the display) are not taken over.
    #[test]
    fn a_stored_triangulation_is_not_taken_over() {
        use crate::cad::geometry::OcctShapeHandle;
        let shape = opencascade::primitives::Shape::cylinder(DVec3::ZERO, 40.0, DVec3::Z, 10.0);
        let bare = OcctShapeHandle::from_shape(&shape).unwrap();
        let (mesh, body) = (crate::scene::object_id::MeshId(1), crate::scene::object_id::BodyId(1));
        let _ = crate::cad::tessellation::mesh_shape(&shape, 5.0, mesh, body, None).unwrap();
        let shown = OcctShapeHandle::from_shape(&shape).unwrap();
        assert_ne!(bare.brep_bytes(), shown.brep_bytes(), "the display's triangles are stored");
        assert!(*of_text(shown.brep_bytes()).unwrap() == *of_text(bare.brep_bytes()).unwrap());
    }

    /// A face the kernel gave no triangles is missing in the mesh and seen.
    #[test]
    fn a_face_without_triangles_is_a_gap() {
        let dir = tempfile::tempdir().unwrap();
        let file = dir.path().join("box.brep");
        assert!(write_box_solid_brep(&file, DVec3::ZERO, DVec3::splat(10.0)));
        let flat = |strip| mesh_brep_faces_raw(&file, CALC_DEFLECTION_MM, CALC_ANGLE_RAD, false, true, strip);
        assert!(CalcMesh::decode(&flat(-1)).unwrap().is_complete());
        let m = CalcMesh::decode(&flat(3)).unwrap();
        assert!(!m.is_complete() && m.faces.len() == 6 && m.faces[3].is_empty());
        assert!(crate::cam::part_gouge::open_edges(&m).1 > 0);
    }
}

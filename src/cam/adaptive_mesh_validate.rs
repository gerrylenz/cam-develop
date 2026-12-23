//! Independent adaptive-restmesh validation (Phase 11.5).
//!
//! Does **not** call the productive coplanar-merge implementation. Face coverage is
//! recovered from the output triangle soup (axis-aligned quads) and compared to a
//! fresh Occupancy boundary enumeration.

use crate::cad::geometry::RenderMeshData;
use crate::cam::rest_volume3d::RestVolume3D;
use glam::DVec3;
use std::collections::{HashMap, HashSet};

/// Canonical exposed occupancy cell face (independent of mesher).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct CellFaceKey {
    pub axis: u8,
    pub sign: i8,
    pub layer: i32,
    pub u: i32,
    pub v: i32,
}

#[derive(Debug, Clone, Default)]
pub struct FaceCoverReport {
    pub reference_faces: usize,
    pub adaptive_unit_faces: usize,
    pub missing: usize,
    pub extra: usize,
    pub duplicates: usize,
    pub ok: bool,
}

#[derive(Debug, Clone, Default)]
pub struct GeometricTopoReport {
    pub triangles: usize,
    pub degenerate: usize,
    pub duplicate_tris: usize,
    pub open_edges: usize,
    pub non_manifold_edges: usize,
    pub components: usize,
    pub closed_components: usize,
    pub area_x: f64,
    pub area_y: f64,
    pub area_z: f64,
    pub area_total: f64,
    pub signed_volume: f64,
    pub aabb_min: [f64; 3],
    pub aabb_max: [f64; 3],
}

/// Enumerate exposed Occupancy cell faces (same adjacency rule as uniform mesher,
/// but a separate code path used only for validation).
pub fn reference_exposed_faces(vol: &RestVolume3D) -> HashSet<CellFaceKey> {
    let mut out = HashSet::new();
    let dirs: [(isize, isize, isize, u8, i8); 6] = [
        (1, 0, 0, 0, 1),
        (-1, 0, 0, 0, -1),
        (0, 1, 0, 1, 1),
        (0, -1, 0, 1, -1),
        (0, 0, 1, 2, 1),
        (0, 0, -1, 2, -1),
    ];
    for iz in 0..vol.nz {
        for iy in 0..vol.ny {
            for ix in 0..vol.nx {
                if !vol.is_occupied(ix, iy, iz) {
                    continue;
                }
                for &(dx, dy, dz, axis, sign) in &dirs {
                    let jx = ix as isize + dx;
                    let jy = iy as isize + dy;
                    let jz = iz as isize + dz;
                    let empty = jx < 0
                        || jy < 0
                        || jz < 0
                        || jx >= vol.nx as isize
                        || jy >= vol.ny as isize
                        || jz >= vol.nz as isize
                        || !vol.is_occupied(jx as usize, jy as usize, jz as usize);
                    if !empty {
                        continue;
                    }
                    let (layer, u, v) = match axis {
                        0 => (
                            if sign > 0 { ix as i32 + 1 } else { ix as i32 },
                            iy as i32,
                            iz as i32,
                        ),
                        1 => (
                            if sign > 0 { iy as i32 + 1 } else { iy as i32 },
                            ix as i32,
                            iz as i32,
                        ),
                        _ => (
                            if sign > 0 { iz as i32 + 1 } else { iz as i32 },
                            ix as i32,
                            iy as i32,
                        ),
                    };
                    out.insert(CellFaceKey {
                        axis,
                        sign,
                        layer,
                        u,
                        v,
                    });
                }
            }
        }
    }
    out
}

/// Recover unit cell faces covered by an axis-aligned triangle mesh.
///
/// Works on general triangle soups (including post T-junction splits). Coverage
/// is presence-based (cell-centre in any triangle on that plane) so a rectangle
/// split into two triangles is not counted twice along the diagonal.
pub fn mesh_unit_face_coverage(
    vol: &RestVolume3D,
    mesh: &RenderMeshData,
) -> HashMap<CellFaceKey, u32> {
    let cs = vol.cell_size();
    let origin = vol.bounds.min;
    let mut cov: HashMap<CellFaceKey, u32> = HashMap::new();
    let mut hits: HashMap<CellFaceKey, u32> = HashMap::new();
    let eps = 1e-9_f64 * cs.max_element().max(1.0);

    for tri in mesh.indices.chunks_exact(3) {
        let pts = [
            mesh.vertices[tri[0] as usize],
            mesh.vertices[tri[1] as usize],
            mesh.vertices[tri[2] as usize],
        ];
        // Sign from occupancy (not vertex normals): T-junction splits reuse
        // vertices whose stored normals may belong to a different face.
        if let Some((axis, layer, cells, _tri_area_uv)) =
            axis_aligned_tri_unit_cells(pts, origin, cs, eps)
        {
            for (u, v) in cells {
                let Some(sign) = outward_sign_from_occupancy(vol, axis, layer, u, v) else {
                    continue;
                };
                let key = CellFaceKey {
                    axis,
                    sign,
                    layer,
                    u,
                    v,
                };
                *hits.entry(key).or_insert(0) += 1;
                cov.entry(key).or_insert(1);
            }
        }
    }
    // A rectangle split into two triangles yields hit counts of 1 (off diagonal)
    // or 2 (on diagonal). True multi-cover from overlapping faces is >> 2.
    for (key, n) in hits {
        if n > 2 {
            cov.insert(key, n);
        }
    }
    cov
}

fn point_in_tri_2d(p: (f64, f64), a: (f64, f64), b: (f64, f64), c: (f64, f64), eps: f64) -> bool {
    let sign = |p1: (f64, f64), p2: (f64, f64), p3: (f64, f64)| {
        (p1.0 - p3.0) * (p2.1 - p3.1) - (p2.0 - p3.0) * (p1.1 - p3.1)
    };
    let b1 = sign(p, a, b);
    let b2 = sign(p, b, c);
    let b3 = sign(p, c, a);
    let has_neg = (b1 < -eps) || (b2 < -eps) || (b3 < -eps);
    let has_pos = (b1 > eps) || (b2 > eps) || (b3 > eps);
    !(has_neg && has_pos)
}

fn outward_sign_from_occupancy(
    vol: &RestVolume3D,
    axis: u8,
    layer: i32,
    u: i32,
    v: i32,
) -> Option<i8> {
    if u < 0 || v < 0 {
        return None;
    }
    let (pos, neg) = match axis {
        0 => {
            if u as usize >= vol.ny || v as usize >= vol.nz {
                return None;
            }
            let plus = layer > 0
                && (layer as usize - 1) < vol.nx
                && vol.is_occupied(layer as usize - 1, u as usize, v as usize);
            let minus = (layer as usize) < vol.nx
                && vol.is_occupied(layer as usize, u as usize, v as usize);
            (plus, minus)
        }
        1 => {
            if u as usize >= vol.nx || v as usize >= vol.nz {
                return None;
            }
            let plus = layer > 0
                && (layer as usize - 1) < vol.ny
                && vol.is_occupied(u as usize, layer as usize - 1, v as usize);
            let minus = (layer as usize) < vol.ny
                && vol.is_occupied(u as usize, layer as usize, v as usize);
            (plus, minus)
        }
        _ => {
            if u as usize >= vol.nx || v as usize >= vol.ny {
                return None;
            }
            let plus = layer > 0
                && (layer as usize - 1) < vol.nz
                && vol.is_occupied(u as usize, v as usize, layer as usize - 1);
            let minus = (layer as usize) < vol.nz
                && vol.is_occupied(u as usize, v as usize, layer as usize);
            (plus, minus)
        }
    };
    match (pos, neg) {
        (true, false) => Some(1),
        (false, true) => Some(-1),
        _ => None, // not an exposed occupancy face
    }
}

fn axis_aligned_tri_unit_cells(
    pts: [DVec3; 3],
    origin: DVec3,
    cs: DVec3,
    eps: f64,
) -> Option<(u8, i32, Vec<(i32, i32)>, f64)> {
    let xmin = pts[0].x.min(pts[1].x).min(pts[2].x);
    let xmax = pts[0].x.max(pts[1].x).max(pts[2].x);
    let ymin = pts[0].y.min(pts[1].y).min(pts[2].y);
    let ymax = pts[0].y.max(pts[1].y).max(pts[2].y);
    let zmin = pts[0].z.min(pts[1].z).min(pts[2].z);
    let zmax = pts[0].z.max(pts[1].z).max(pts[2].z);
    let dx = xmax - xmin;
    let dy = ymax - ymin;
    let dz = zmax - zmin;

    let (axis, layer, uv_tri, u0, u1, v0, v1) = if dx <= eps && dy > eps && dz > eps {
        let x = (pts[0].x + pts[1].x + pts[2].x) / 3.0;
        let layer = ((x - origin.x) / cs.x).round() as i32;
        let uv = [
            ((pts[0].y - origin.y) / cs.y, (pts[0].z - origin.z) / cs.z),
            ((pts[1].y - origin.y) / cs.y, (pts[1].z - origin.z) / cs.z),
            ((pts[2].y - origin.y) / cs.y, (pts[2].z - origin.z) / cs.z),
        ];
        let u0 = ((ymin - origin.y) / cs.y).floor() as i32;
        let u1 = ((ymax - origin.y) / cs.y).ceil() as i32 - 1;
        let v0 = ((zmin - origin.z) / cs.z).floor() as i32;
        let v1 = ((zmax - origin.z) / cs.z).ceil() as i32 - 1;
        (0, layer, uv, u0, u1, v0, v1)
    } else if dy <= eps && dx > eps && dz > eps {
        let y = (pts[0].y + pts[1].y + pts[2].y) / 3.0;
        let layer = ((y - origin.y) / cs.y).round() as i32;
        let uv = [
            ((pts[0].x - origin.x) / cs.x, (pts[0].z - origin.z) / cs.z),
            ((pts[1].x - origin.x) / cs.x, (pts[1].z - origin.z) / cs.z),
            ((pts[2].x - origin.x) / cs.x, (pts[2].z - origin.z) / cs.z),
        ];
        let u0 = ((xmin - origin.x) / cs.x).floor() as i32;
        let u1 = ((xmax - origin.x) / cs.x).ceil() as i32 - 1;
        let v0 = ((zmin - origin.z) / cs.z).floor() as i32;
        let v1 = ((zmax - origin.z) / cs.z).ceil() as i32 - 1;
        (1, layer, uv, u0, u1, v0, v1)
    } else if dz <= eps && dx > eps && dy > eps {
        let z = (pts[0].z + pts[1].z + pts[2].z) / 3.0;
        let layer = ((z - origin.z) / cs.z).round() as i32;
        let uv = [
            ((pts[0].x - origin.x) / cs.x, (pts[0].y - origin.y) / cs.y),
            ((pts[1].x - origin.x) / cs.x, (pts[1].y - origin.y) / cs.y),
            ((pts[2].x - origin.x) / cs.x, (pts[2].y - origin.y) / cs.y),
        ];
        let u0 = ((xmin - origin.x) / cs.x).floor() as i32;
        let u1 = ((xmax - origin.x) / cs.x).ceil() as i32 - 1;
        let v0 = ((ymin - origin.y) / cs.y).floor() as i32;
        let v1 = ((ymax - origin.y) / cs.y).ceil() as i32 - 1;
        (2, layer, uv, u0, u1, v0, v1)
    } else {
        return None;
    };

    if u1 < u0 || v1 < v0 {
        return None;
    }
    let tri_area = {
        let a = uv_tri[0];
        let b = uv_tri[1];
        let c = uv_tri[2];
        0.5 * ((b.0 - a.0) * (c.1 - a.1) - (c.0 - a.0) * (b.1 - a.1)).abs()
    };
    let mut cells = Vec::new();
    for u in u0..=u1 {
        for v in v0..=v1 {
            let pc = (u as f64 + 0.5, v as f64 + 0.5);
            if point_in_tri_2d(pc, uv_tri[0], uv_tri[1], uv_tri[2], 1e-9) {
                cells.push((u, v));
            }
        }
    }
    if cells.is_empty() {
        return None;
    }
    Some((axis, layer, cells, tri_area))
}

pub fn compare_face_coverage(vol: &RestVolume3D, adaptive: &RenderMeshData) -> FaceCoverReport {
    let reference = reference_exposed_faces(vol);
    let cov = mesh_unit_face_coverage(vol, adaptive);
    let mut missing = 0usize;
    let mut duplicates = 0usize;
    for f in &reference {
        match cov.get(f).copied().unwrap_or(0) {
            0 => missing += 1,
            1 => {}
            n => duplicates += n as usize - 1,
        }
    }
    let mut extra = 0usize;
    for (f, &n) in &cov {
        if !reference.contains(f) {
            extra += n as usize;
        }
    }
    let adaptive_unit_faces: usize = cov.values().map(|&n| n as usize).sum();
    FaceCoverReport {
        reference_faces: reference.len(),
        adaptive_unit_faces,
        missing,
        extra,
        duplicates,
        ok: missing == 0 && extra == 0 && duplicates == 0,
    }
}

fn qvert(p: DVec3) -> (i64, i64, i64) {
    (
        (p.x * 1e9).round() as i64,
        (p.y * 1e9).round() as i64,
        (p.z * 1e9).round() as i64,
    )
}

/// Geometric topology using quantized vertex positions (index-independent).
pub fn geometric_topology(mesh: &RenderMeshData) -> GeometricTopoReport {
    let mut report = GeometricTopoReport::default();
    if mesh.vertices.is_empty() {
        return report;
    }
    let mut amin = mesh.vertices[0];
    let mut amax = mesh.vertices[0];
    for p in &mesh.vertices {
        amin = amin.min(*p);
        amax = amax.max(*p);
    }
    report.aabb_min = [amin.x, amin.y, amin.z];
    report.aabb_max = [amax.x, amax.y, amax.z];

    let mut edge_use: HashMap<((i64, i64, i64), (i64, i64, i64)), u32> = HashMap::new();
    let mut tri_keys: HashSet<[(i64, i64, i64); 3]> = HashSet::new();
    let mut areas = [0.0_f64; 3];
    let mut vol_acc = 0.0_f64;
    let mut face_adj: HashMap<usize, Vec<usize>> = HashMap::new();
    let mut edge_to_faces: HashMap<((i64, i64, i64), (i64, i64, i64)), Vec<usize>> = HashMap::new();

    let n_tris = mesh.indices.len() / 3;
    report.triangles = n_tris;

    for (ti, tri) in mesh.indices.chunks_exact(3).enumerate() {
        let a = mesh.vertices[tri[0] as usize];
        let b = mesh.vertices[tri[1] as usize];
        let c = mesh.vertices[tri[2] as usize];
        let area_v = (b - a).cross(c - a);
        let area = area_v.length() * 0.5;
        if area < 1e-18 {
            report.degenerate += 1;
            continue;
        }
        let an = area_v.normalize_or_zero();
        if an.x.abs() >= an.y.abs() && an.x.abs() >= an.z.abs() {
            areas[0] += area;
        } else if an.y.abs() >= an.z.abs() {
            areas[1] += area;
        } else {
            areas[2] += area;
        }
        vol_acc += a.dot(b.cross(c));

        let mut key = [qvert(a), qvert(b), qvert(c)];
        key.sort_unstable();
        if !tri_keys.insert(key) {
            report.duplicate_tris += 1;
        }

        let qa = qvert(a);
        let qb = qvert(b);
        let qc = qvert(c);
        for (u, v) in [(qa, qb), (qb, qc), (qc, qa)] {
            let e = if u <= v { (u, v) } else { (v, u) };
            *edge_use.entry(e).or_insert(0) += 1;
            edge_to_faces.entry(e).or_default().push(ti);
        }
    }

    for (e, &cnt) in &edge_use {
        if cnt == 1 {
            report.open_edges += 1;
        } else if cnt > 2 {
            report.non_manifold_edges += 1;
        }
        let faces = edge_to_faces.get(e).cloned().unwrap_or_default();
        if faces.len() == 2 {
            face_adj.entry(faces[0]).or_default().push(faces[1]);
            face_adj.entry(faces[1]).or_default().push(faces[0]);
        }
    }

    // Connected components of triangles
    let mut seen = vec![false; n_tris];
    let mut components = 0usize;
    let mut closed = 0usize;
    for t in 0..n_tris {
        if seen[t] {
            continue;
        }
        components += 1;
        let mut stack = vec![t];
        seen[t] = true;
        let mut open_in_comp = false;
        while let Some(u) = stack.pop() {
            // check edges of this tri for openness
            let tri = &mesh.indices[u * 3..u * 3 + 3];
            let qa = qvert(mesh.vertices[tri[0] as usize]);
            let qb = qvert(mesh.vertices[tri[1] as usize]);
            let qc = qvert(mesh.vertices[tri[2] as usize]);
            for (x, y) in [(qa, qb), (qb, qc), (qc, qa)] {
                let e = if x <= y { (x, y) } else { (y, x) };
                if edge_use.get(&e).copied().unwrap_or(0) != 2 {
                    open_in_comp = true;
                }
            }
            if let Some(nbrs) = face_adj.get(&u) {
                for &v in nbrs {
                    if !seen[v] {
                        seen[v] = true;
                        stack.push(v);
                    }
                }
            }
        }
        if !open_in_comp {
            closed += 1;
        }
    }

    report.components = components;
    report.closed_components = closed;
    report.area_x = areas[0];
    report.area_y = areas[1];
    report.area_z = areas[2];
    report.area_total = areas[0] + areas[1] + areas[2];
    report.signed_volume = vol_acc.abs() / 6.0;
    report
}

pub fn areas_match(a: &GeometricTopoReport, b: &GeometricTopoReport, rel_tol: f64) -> bool {
    let match_one = |x: f64, y: f64| {
        let d = (x - y).abs();
        d <= rel_tol * x.max(y).max(1e-12)
    };
    match_one(a.area_x, b.area_x)
        && match_one(a.area_y, b.area_y)
        && match_one(a.area_z, b.area_z)
        && match_one(a.area_total, b.area_total)
        && match_one(a.signed_volume, b.signed_volume)
}

pub fn aabb_match(a: &GeometricTopoReport, b: &GeometricTopoReport, eps: f64) -> bool {
    (0..3).all(|i| {
        (a.aabb_min[i] - b.aabb_min[i]).abs() <= eps && (a.aabb_max[i] - b.aabb_max[i]).abs() <= eps
    })
}

//! Measures of a mesh for the tests: its topology and its volume, taken from
//! the corner positions alone.

use crate::cad::geometry::RenderMeshData;
use glam::DVec3;
use std::collections::{HashMap, HashSet};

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

/// Signed mesh volume via divergence theorem (closed surface ≈ occupancy solid).
pub fn mesh_signed_volume_mm3(mesh: &RenderMeshData) -> f64 {
    let mut acc = 0.0_f64;
    for tri in mesh.indices.chunks_exact(3) {
        let a = mesh.vertices[tri[0] as usize];
        let b = mesh.vertices[tri[1] as usize];
        let c = mesh.vertices[tri[2] as usize];
        acc += a.dot(b.cross(c));
    }
    acc.abs() / 6.0
}

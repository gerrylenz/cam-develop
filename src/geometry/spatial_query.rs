//! Mesh ray-casts, distance queries, AABB helpers (display mesh — not exact B-Rep).
//! Exact face/edge queries belong behind `CadKernel` later.

use crate::geometry::bounding_box::Aabb;
use glam::DVec3;

#[derive(Debug, Clone, Copy)]
pub struct Ray {
    pub origin: DVec3,
    pub direction: DVec3,
}

#[derive(Debug, Clone, Copy)]
#[cfg_attr(not(test), allow(dead_code))]
pub struct RayHit {
    pub t: f64,
    pub point: DVec3,
}

pub fn aabb_contains(bb: &Aabb, p: DVec3) -> bool {
    p.x >= bb.min.x
        && p.x <= bb.max.x
        && p.y >= bb.min.y
        && p.y <= bb.max.y
        && p.z >= bb.min.z
        && p.z <= bb.max.z
}

/// Approximate distance from a point to a triangle mesh (closest point on faces).
pub fn point_to_triangle_mesh_distance(
    point: DVec3,
    vertices: &[DVec3],
    indices: &[u32],
) -> Option<f64> {
    if vertices.is_empty() {
        return None;
    }
    let mut best = f64::INFINITY;
    if indices.is_empty() {
        for v in vertices {
            best = best.min((*v - point).length());
        }
    } else {
        for tri in indices.chunks_exact(3) {
            let a = vertices.get(tri[0] as usize)?;
            let b = vertices.get(tri[1] as usize)?;
            let c = vertices.get(tri[2] as usize)?;
            best = best.min(point_to_triangle_distance(point, *a, *b, *c));
        }
    }
    if best.is_finite() { Some(best) } else { None }
}

fn point_to_triangle_distance(p: DVec3, a: DVec3, b: DVec3, c: DVec3) -> f64 {
    // Ericson-style closest point on triangle.
    let ab = b - a;
    let ac = c - a;
    let ap = p - a;
    let d1 = ab.dot(ap);
    let d2 = ac.dot(ap);
    if d1 <= 0.0 && d2 <= 0.0 {
        return (a - p).length();
    }
    let bp = p - b;
    let d3 = ab.dot(bp);
    let d4 = ac.dot(bp);
    if d3 >= 0.0 && d4 <= d3 {
        return (b - p).length();
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let v = d1 / (d1 - d3);
        return (a + ab * v - p).length();
    }
    let cp = p - c;
    let d5 = ab.dot(cp);
    let d6 = ac.dot(cp);
    if d6 >= 0.0 && d5 <= d6 {
        return (c - p).length();
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let w = d2 / (d2 - d6);
        return (a + ac * w - p).length();
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        let w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return (b + (c - b) * w - p).length();
    }
    let denom = 1.0 / (va + vb + vc);
    let v = vb * denom;
    let w = vc * denom;
    (a + ab * v + ac * w - p).length()
}

/// Möller–Trumbore ray–triangle test. `direction` should be normalized for `t` in world units.
pub fn ray_triangle(ray: Ray, a: DVec3, b: DVec3, c: DVec3) -> Option<RayHit> {
    let e1 = b - a;
    let e2 = c - a;
    let pvec = ray.direction.cross(e2);
    let det = e1.dot(pvec);
    if det.abs() < 1e-12 {
        return None;
    }
    let inv = 1.0 / det;
    let tvec = ray.origin - a;
    let u = tvec.dot(pvec) * inv;
    if !(0.0..=1.0).contains(&u) {
        return None;
    }
    let qvec = tvec.cross(e1);
    let v = ray.direction.dot(qvec) * inv;
    if v < 0.0 || u + v > 1.0 {
        return None;
    }
    let t = e2.dot(qvec) * inv;
    if t < 1e-6 {
        return None;
    }
    Some(RayHit {
        t,
        point: ray.origin + ray.direction * t,
    })
}

/// Closest hit along `ray` against an indexed triangle mesh.
pub fn ray_triangle_mesh(ray: Ray, vertices: &[DVec3], indices: &[u32]) -> Option<RayHit> {
    let mut best: Option<RayHit> = None;
    for tri in indices.chunks_exact(3) {
        let a = *vertices.get(tri[0] as usize)?;
        let b = *vertices.get(tri[1] as usize)?;
        let c = *vertices.get(tri[2] as usize)?;
        if let Some(hit) = ray_triangle(ray, a, b, c) {
            if best.map(|b| hit.t < b.t).unwrap_or(true) {
                best = Some(hit);
            }
        }
    }
    best
}

/// Count intersections with `t > eps` (for parity / inside tests). Counts both
/// front- and back-facing hits (Möller–Trumbore without culling).
pub fn ray_triangle_mesh_hit_count(
    ray: Ray,
    vertices: &[DVec3],
    indices: &[u32],
    eps: f64,
) -> usize {
    let mut n = 0usize;
    for tri in indices.chunks_exact(3) {
        let (Some(&a), Some(&b), Some(&c)) = (
            vertices.get(tri[0] as usize),
            vertices.get(tri[1] as usize),
            vertices.get(tri[2] as usize),
        ) else {
            continue;
        };
        if let Some(hit) = ray_triangle(ray, a, b, c) {
            if hit.t > eps {
                n += 1;
            }
        }
    }
    n
}

/// Point-in-solid via odd/even ray crossings. Uses a slightly skewed +X ray to
/// reduce grazing hits on edges. Meaningful for closed, consistently oriented meshes.
pub fn point_inside_triangle_mesh(point: DVec3, vertices: &[DVec3], indices: &[u32]) -> bool {
    if indices.len() < 3 || vertices.is_empty() {
        return false;
    }
    let ray = Ray {
        origin: point,
        direction: DVec3::new(1.0, 1e-4, 1.7e-5).normalize(),
    };
    ray_triangle_mesh_hit_count(ray, vertices, indices, 1e-8) % 2 == 1
}

/// Every undirected edge appears in exactly two triangles (manifold closed shell).
pub fn triangle_mesh_manifold_closed(indices: &[u32]) -> bool {
    boundary_edge_count(indices) == 0 && indices.len() >= 12
}

/// Number of undirected edges that do not appear in exactly two triangles.
pub fn boundary_edge_count(indices: &[u32]) -> usize {
    use std::collections::HashMap;
    let mut edges: HashMap<(u32, u32), u32> = HashMap::new();
    for tri in indices.chunks_exact(3) {
        let a = tri[0];
        let b = tri[1];
        let c = tri[2];
        for (u, v) in [(a, b), (b, c), (c, a)] {
            let key = if u < v { (u, v) } else { (v, u) };
            *edges.entry(key).or_insert(0) += 1;
        }
    }
    edges.values().filter(|&&c| c != 2).count()
}

/// Weld vertices closer than `eps` and remap indices (helps OCCT tessellation seams).
pub fn weld_triangle_mesh(vertices: &[DVec3], indices: &[u32], eps: f64) -> (Vec<DVec3>, Vec<u32>) {
    let eps2 = eps * eps;
    let mut out_v: Vec<DVec3> = Vec::new();
    let mut map = vec![0u32; vertices.len()];
    'outer: for (i, &v) in vertices.iter().enumerate() {
        for (j, o) in out_v.iter().enumerate() {
            if (*o - v).length_squared() <= eps2 {
                map[i] = j as u32;
                continue 'outer;
            }
        }
        map[i] = out_v.len() as u32;
        out_v.push(v);
    }
    let mut out_i = Vec::with_capacity(indices.len());
    for tri in indices.chunks_exact(3) {
        let a = map[tri[0] as usize];
        let b = map[tri[1] as usize];
        let c = map[tri[2] as usize];
        if a == b || b == c || c == a {
            continue;
        }
        out_i.extend_from_slice(&[a, b, c]);
    }
    (out_v, out_i)
}

/// True if mesh is manifold-closed after welding, or has very few boundary edges
/// relative to triangle count (typical of tessellated solids with micro-seams).
pub fn triangle_mesh_usable_as_solid(
    vertices: &[DVec3],
    indices: &[u32],
    weld_eps: f64,
) -> Option<(Vec<DVec3>, Vec<u32>)> {
    let (v, i) = weld_triangle_mesh(vertices, indices, weld_eps);
    if i.len() < 12 {
        return None;
    }
    if triangle_mesh_manifold_closed(&i) {
        return Some((v, i));
    }
    let boundary = boundary_edge_count(&i);
    let tris = i.len() / 3;
    // Allow ≤ 2% open edges after weld (display-mesh tolerance).
    if boundary * 50 <= tris {
        Some((v, i))
    } else {
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::dvec3;

    #[test]
    fn contains_point() {
        let bb = Aabb {
            min: dvec3(0.0, 0.0, 0.0),
            max: dvec3(1.0, 1.0, 1.0),
        };
        assert!(aabb_contains(&bb, dvec3(0.5, 0.5, 0.5)));
        assert!(!aabb_contains(&bb, dvec3(2.0, 0.0, 0.0)));
    }

    #[test]
    fn ray_hits_triangle() {
        let ray = Ray {
            origin: dvec3(0.0, 0.0, 5.0),
            direction: dvec3(0.0, 0.0, -1.0),
        };
        let hit = ray_triangle(
            ray,
            dvec3(-1.0, -1.0, 0.0),
            dvec3(1.0, -1.0, 0.0),
            dvec3(0.0, 1.0, 0.0),
        )
        .unwrap();
        assert!((hit.t - 5.0).abs() < 1e-9);
        assert!((hit.point.z).abs() < 1e-9);
    }

    #[test]
    fn ray_mesh_closest() {
        let verts = vec![
            dvec3(-1.0, -1.0, 0.0),
            dvec3(1.0, -1.0, 0.0),
            dvec3(0.0, 1.0, 0.0),
            dvec3(-1.0, -1.0, -2.0),
            dvec3(1.0, -1.0, -2.0),
            dvec3(0.0, 1.0, -2.0),
        ];
        let indices = vec![0, 1, 2, 3, 4, 5];
        let ray = Ray {
            origin: dvec3(0.0, 0.0, 5.0),
            direction: dvec3(0.0, 0.0, -1.0),
        };
        let hit = ray_triangle_mesh(ray, &verts, &indices).unwrap();
        assert!((hit.t - 5.0).abs() < 1e-6);
    }

    #[test]
    fn point_distance_on_face() {
        let verts = vec![
            dvec3(0.0, 0.0, 0.0),
            dvec3(2.0, 0.0, 0.0),
            dvec3(0.0, 2.0, 0.0),
        ];
        let indices = vec![0, 1, 2];
        let d = point_to_triangle_mesh_distance(dvec3(0.5, 0.5, 3.0), &verts, &indices).unwrap();
        assert!((d - 3.0).abs() < 1e-9);
    }

    #[test]
    fn closed_cube_inside_outside() {
        let verts = vec![
            dvec3(0.0, 0.0, 0.0),
            dvec3(1.0, 0.0, 0.0),
            dvec3(1.0, 1.0, 0.0),
            dvec3(0.0, 1.0, 0.0),
            dvec3(0.0, 0.0, 1.0),
            dvec3(1.0, 0.0, 1.0),
            dvec3(1.0, 1.0, 1.0),
            dvec3(0.0, 1.0, 1.0),
        ];
        let indices: Vec<u32> = vec![
            0, 2, 1, 0, 3, 2, 4, 5, 6, 4, 6, 7, 0, 1, 5, 0, 5, 4, 1, 2, 6, 1, 6, 5, 2, 3, 7, 2, 7,
            6, 3, 0, 4, 3, 4, 7,
        ];
        assert!(triangle_mesh_manifold_closed(&indices));
        assert!(point_inside_triangle_mesh(
            dvec3(0.5, 0.5, 0.5),
            &verts,
            &indices
        ));
        assert!(!point_inside_triangle_mesh(
            dvec3(2.0, 0.5, 0.5),
            &verts,
            &indices
        ));
    }
}

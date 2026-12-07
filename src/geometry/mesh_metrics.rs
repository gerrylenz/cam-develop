//! Derived metrics from triangle meshes (display / approximate CAD properties).

use glam::DVec3;

/// Sum of triangle areas.
pub fn triangle_surface_area(vertices: &[DVec3], indices: &[u32]) -> f64 {
    let mut area = 0.0;
    for tri in indices.chunks_exact(3) {
        let a = vertices[tri[0] as usize];
        let b = vertices[tri[1] as usize];
        let c = vertices[tri[2] as usize];
        area += 0.5 * (b - a).cross(c - a).length();
    }
    area
}

/// Signed volume of a triangle mesh via the divergence theorem.
/// Meaningful for closed, consistently oriented meshes; absolute value returned.
pub fn triangle_mesh_volume(vertices: &[DVec3], indices: &[u32]) -> f64 {
    let mut vol = 0.0;
    for tri in indices.chunks_exact(3) {
        let a = vertices[tri[0] as usize];
        let b = vertices[tri[1] as usize];
        let c = vertices[tri[2] as usize];
        vol += a.dot(b.cross(c));
    }
    (vol / 6.0).abs()
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::dvec3;

    #[test]
    fn unit_cube_mesh_metrics() {
        // Two triangles on the +Z face of the unit square [0,1]^2 at z=0 — area 1.
        let verts = [
            dvec3(0.0, 0.0, 0.0),
            dvec3(1.0, 0.0, 0.0),
            dvec3(1.0, 1.0, 0.0),
            dvec3(0.0, 1.0, 0.0),
        ];
        let idx = [0u32, 1, 2, 0, 2, 3];
        assert!((triangle_surface_area(&verts, &idx) - 1.0).abs() < 1e-9);

        // Closed unit cube (12 triangles) — volume ≈ 1.
        let cube_v = [
            dvec3(0.0, 0.0, 0.0),
            dvec3(1.0, 0.0, 0.0),
            dvec3(1.0, 1.0, 0.0),
            dvec3(0.0, 1.0, 0.0),
            dvec3(0.0, 0.0, 1.0),
            dvec3(1.0, 0.0, 1.0),
            dvec3(1.0, 1.0, 1.0),
            dvec3(0.0, 1.0, 1.0),
        ];
        let cube_i: Vec<u32> = vec![
            0, 2, 1, 0, 3, 2, // bottom
            4, 5, 6, 4, 6, 7, // top
            0, 1, 5, 0, 5, 4, // front
            1, 2, 6, 1, 6, 5, // right
            2, 3, 7, 2, 7, 6, // back
            3, 0, 4, 3, 4, 7, // left
        ];
        let v = triangle_mesh_volume(&cube_v, &cube_i);
        assert!((v - 1.0).abs() < 1e-6, "vol={v}");
    }
}

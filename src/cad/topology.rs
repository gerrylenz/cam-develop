//! Topologische Extraktion (Faces, Edges, Vertices) aus OCCT-Shapes.

use crate::cad::geometry::{CadEdge, CadVertex};
#[cfg(test)]
use crate::cad::geometry::{CadCurveType, CadFace};
use crate::geometry::bounding_box::Aabb;
use crate::scene::object_id::{BodyId, IdGenerator, VertexId};
#[cfg(test)]
use crate::scene::object_id::{EdgeId, FaceId};
use glam::DVec3;
use opencascade::bounding_box as occt_bb;
use opencascade::primitives::Shape;
#[cfg(test)]
use opencascade::primitives::EdgeType;

#[cfg(test)]
pub fn count_faces_edges(shape: &Shape) -> (usize, usize) {
    let faces = shape.faces().count();
    let edges = shape.edges().count();
    (faces, edges)
}

pub fn aabb_of(shape: &Shape) -> Option<Aabb> {
    let bb = occt_bb::aabb(shape);
    if bb.is_void() {
        None
    } else {
        Some(Aabb {
            min: bb.min(),
            max: bb.max(),
        })
    }
}

#[cfg(test)]
/// Point on the face surface (edge midpoint). Safer than CoM for cylinders:
/// CoM of a full cylindrical face lies on the axis, and `normal_at(CoM)` throws.
pub fn face_surface_sample(face: &opencascade::primitives::Face) -> DVec3 {
    if let Some(edge) = face.edges().next() {
        (edge.start_point() + edge.end_point()) * 0.5
    } else {
        face.center_of_mass()
    }
}

#[cfg(test)]
/// Extract faces with geometric attributes. Does not tessellate.
pub fn extract_faces(shape: &Shape, body_id: BodyId, ids: &mut IdGenerator) -> Vec<CadFace> {
    let mut faces = Vec::new();
    for (local_index, face) in shape.faces().enumerate() {
        let face_shape = Shape::from(&face);
        let face_id = FaceId(ids.next());
        // Always sample on-surface: CoM+normal_at_center crashes on full cylinders.
        let center = face_surface_sample(&face);
        let normal = face.normal_at(center);
        faces.push(CadFace {
            id: face_id,
            body_id,
            local_index: local_index as u32,
            mesh_id: None,
            bounding_box: aabb_of(&face_shape),
            center,
            normal,
            area: face.surface_area(),
            edge_ids: Vec::new(),
            triangle_count: 0,
            surface_kind: Default::default(),
            plane_origin: None,
            cylinder_radius: None,
            cylinder_axis: None,
            cylinder_depth: None,
            cone_semi_angle: None,
            cone_ref_radius: None,
            cone_axis: None,
            cone_apex: None,
            cone_location: None,
            cone_depth: None,
            cone_r_min: None,
            cone_r_max: None,
            cylinder_convex: None,
        });
    }
    faces
}

#[cfg(test)]
pub fn extract_edges(shape: &Shape, body_id: BodyId, ids: &mut IdGenerator) -> Vec<CadEdge> {
    let mut edges = Vec::new();
    for (local_index, edge) in shape.edges().enumerate() {
        let start = edge.start_point();
        let end = edge.end_point();
        edges.push(CadEdge {
            id: EdgeId(ids.next()),
            body_id,
            local_index: local_index as u32,
            start,
            end,
            curve_type: map_curve_type(edge.edge_type()),
            vertex_ids: Vec::new(),
            circle_radius: None,
            circle_center: None,
            circle_axis: None,
            arc_mid: None,
            ellipse_major: None,
            ellipse_minor: None,
            ellipse_major_dir: None,
        });
    }
    edges
}

/// Unique vertices from edge endpoints (approx. B-Rep vertices).
pub fn extract_vertices_from_edges(
    edges: &[CadEdge],
    body_id: BodyId,
    ids: &mut IdGenerator,
) -> Vec<CadVertex> {
    let mut vertices: Vec<CadVertex> = Vec::new();
    let mut seen: Vec<DVec3> = Vec::new();
    const EPS: f64 = 1e-7;

    for edge in edges {
        for p in [edge.start, edge.end] {
            if seen.iter().any(|q| (*q - p).length() < EPS) {
                continue;
            }
            let id = VertexId(ids.next());
            let local_index = vertices.len() as u32;
            seen.push(p);
            vertices.push(CadVertex {
                id,
                body_id,
                local_index,
                position: p,
            });
        }
    }
    vertices
}

#[cfg(test)]
pub fn map_curve_type(t: EdgeType) -> CadCurveType {
    match t {
        EdgeType::Line => CadCurveType::Line,
        EdgeType::Circle => CadCurveType::Circle,
        EdgeType::Ellipse => CadCurveType::Ellipse,
        EdgeType::Hyperbola => CadCurveType::Hyperbola,
        EdgeType::Parabola => CadCurveType::Parabola,
        EdgeType::BezierCurve => CadCurveType::Bezier,
        EdgeType::BSplineCurve => CadCurveType::BSpline,
        EdgeType::OffsetCurve => CadCurveType::Offset,
        EdgeType::OtherCurve => CadCurveType::Other,
    }
}

/// Link edge endpoint vertex IDs after vertices were collected.
pub fn link_edge_vertices(edges: &mut [CadEdge], vertices: &[CadVertex]) {
    const EPS: f64 = 1e-7;
    let find = |p: DVec3| -> Option<VertexId> {
        vertices
            .iter()
            .find(|v| (v.position - p).length() < EPS)
            .map(|v| v.id)
    };
    for edge in edges.iter_mut() {
        edge.vertex_ids.clear();
        if let Some(id) = find(edge.start) {
            edge.vertex_ids.push(id);
        }
        if let Some(id) = find(edge.end) {
            if edge.vertex_ids.last().copied() != Some(id) {
                edge.vertex_ids.push(id);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use opencascade::primitives::Shape;

    #[test]
    fn box_topology_counts() {
        let shape = Shape::box_with_dimensions(10.0, 20.0, 30.0);
        let (faces, edges) = count_faces_edges(&shape);
        assert_eq!(faces, 6);
        assert!(edges >= 12);
        assert!(aabb_of(&shape).is_some());
    }

    #[test]
    fn box_face_properties() {
        let shape = Shape::box_with_dimensions(10.0, 20.0, 30.0);
        let mut ids = IdGenerator::new();
        let body = BodyId(ids.next());
        let faces = extract_faces(&shape, body, &mut ids);
        assert_eq!(faces.len(), 6);
        let total_area: f64 = faces.iter().map(|f| f.area).sum();
        // 2*(10*20 + 10*30 + 20*30) = 2200
        assert!((total_area - 2200.0).abs() < 1.0);
    }
}

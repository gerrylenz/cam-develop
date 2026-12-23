//! M39 — B-Rep edge lines for the viewport.

use crate::cad::geometry::{EdgeLineKind, OcctShapeHandle};
use crate::cad::occt_cyl::parse_edge_lines;
use crate::cad::tessellation::mesh_shape;
use crate::cad::topology_query::body_edge_lines;
use crate::scene::object_id::{BodyId, MeshId};
use glam::DVec3;
use opencascade::primitives::Shape;

fn count(lines: &[crate::cad::geometry::EdgeLine], k: EdgeLineKind) -> usize {
    lines.iter().filter(|l| l.kind == k).count()
}

#[test]
fn m39_box_has_twelve_sharp_edges() {
    let shape = Shape::box_with_dimensions(20.0, 10.0, 5.0);
    let h = OcctShapeHandle::from_shape(&shape).unwrap();
    let lines = body_edge_lines(&h, 0.1).unwrap();
    assert_eq!(lines.len(), 12, "{lines:?}");
    assert_eq!(count(&lines, EdgeLineKind::Sharp), 12);
    for l in &lines {
        assert_eq!(l.points.len(), 2, "straight edge = one segment");
    }
}

#[test]
fn m39_cylinder_seam_hidden_circles_sharp() {
    let shape = Shape::cylinder_radius_height(5.0, 10.0);
    let h = OcctShapeHandle::from_shape(&shape).unwrap();
    let lines = body_edge_lines(&h, 0.1).unwrap();
    assert_eq!(count(&lines, EdgeLineKind::Seam), 1, "{lines:?}");
    assert_eq!(count(&lines, EdgeLineKind::Sharp), 2);
    assert_eq!(lines.iter().filter(|l| l.kind.is_drawn()).count(), 2);
    // Circles are polylines that stay on the radius.
    for l in lines.iter().filter(|l| l.kind == EdgeLineKind::Sharp) {
        assert!(l.points.len() > 8);
        for p in &l.points {
            assert!((DVec3::new(p.x, p.y, 0.0).length() - 5.0).abs() < 1e-6);
        }
    }
}

#[test]
fn m39_edge_points_are_display_mesh_nodes() {
    let shape = Shape::cylinder_radius_height(5.0, 10.0);
    let tol = 0.1;
    let h = OcctShapeHandle::from_shape(&shape).unwrap();
    let lines = body_edge_lines(&h, tol).unwrap();
    let mesh = mesh_shape(&shape, tol, MeshId(1), BodyId(1), None).unwrap();
    for l in lines.iter().filter(|l| l.kind.is_drawn()) {
        for p in &l.points {
            let d = mesh
                .vertices
                .iter()
                .map(|v| v.distance(*p))
                .fold(f64::INFINITY, f64::min);
            assert!(d < 1e-6, "edge point {p:?} is no mesh node (d={d})");
        }
    }
}

#[test]
fn m39_filleted_box_has_smooth_edges() {
    let shape = Shape::box_with_dimensions(20.0, 20.0, 10.0).fillet(2.0);
    let h = OcctShapeHandle::from_shape(&shape).unwrap();
    let lines = body_edge_lines(&h, 0.1).unwrap();
    assert!(count(&lines, EdgeLineKind::Smooth) > 0, "{:?}", lines.iter().map(|l| l.kind).collect::<Vec<_>>());
}

#[test]
fn m39_parse_stops_at_truncated_record() {
    // [edge, kind, nf, faces…, n, points…]
    let flat = [4.0, 0.0, 2.0, 1.0, 3.0, 2.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 5.0, 1.0, 0.0, 3.0, 0.0, 0.0];
    let lines = parse_edge_lines(&flat);
    assert_eq!(lines.len(), 1);
    assert_eq!(lines[0].kind, EdgeLineKind::Sharp);
    assert_eq!((lines[0].edge_index, lines[0].faces.clone()), (4, vec![1, 3]));
}

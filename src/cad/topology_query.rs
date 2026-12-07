//! Populate face↔edge incidence, curve types, and B-Rep normals on a CadBody.

use crate::cad::geometry::{CadBody, CadCurveType, CadDocument};
use crate::cad::kernel::CadError;
use crate::cad::occt_cyl::{
    query_brep_edges_topo, query_brep_face_edges, query_brep_face_wire_points,
    query_brep_faces_topo,
};
use crate::scene::object_id::EdgeId;
use std::collections::HashMap;
use std::io::Write;

/// Write body BREP to a temp file and enrich CadFace / CadEdge from OCCT.
pub fn enrich_body_topology(body: &mut CadBody) -> Result<(), CadError> {
    let dir = tempfile::tempdir().map_err(|e| CadError::Other(e.to_string()))?;
    let path = dir.path().join("body.brep");
    {
        let mut f = std::fs::File::create(&path).map_err(|e| CadError::Other(e.to_string()))?;
        f.write_all(body.occt_shape.brep_bytes().as_bytes())
            .map_err(|e| CadError::Other(e.to_string()))?;
    }

    let faces_topo = query_brep_faces_topo(&path);
    let edges_topo = query_brep_edges_topo(&path);
    let face_edges = query_brep_face_edges(&path);

    for ft in &faces_topo {
        let Some(face) = body
            .faces
            .iter_mut()
            .find(|f| f.local_index as i32 == ft.face_index)
        else {
            continue;
        };
        let n = ft.normal.normalize_or_zero();
        if n.length_squared() > 1e-12 {
            face.normal = n;
        }
        if ft.area > 0.0 {
            face.area = ft.area;
        }
    }

    for et in &edges_topo {
        let Some(edge) = body
            .edges
            .iter_mut()
            .find(|e| e.local_index as i32 == et.edge_index)
        else {
            continue;
        };
        edge.start = et.start;
        edge.end = et.end;
        edge.curve_type = match et.curve_kind {
            0 => CadCurveType::Line,
            1 => CadCurveType::Circle,
            2 => CadCurveType::Ellipse,
            _ => CadCurveType::Other,
        };
        edge.arc_mid = Some(et.mid);
        let ax = et.axis.normalize_or_zero();
        let ax_opt = if ax.length_squared() > 1e-12 {
            Some(ax)
        } else {
            None
        };
        let maj = et.major_dir.normalize_or_zero();
        let maj_opt = if maj.length_squared() > 1e-12 {
            Some(maj)
        } else {
            None
        };
        if et.curve_kind == 1 && et.radius > 1e-12 {
            edge.circle_radius = Some(et.radius);
            edge.circle_center = Some(et.center);
            edge.circle_axis = ax_opt;
            // Circles are ellipses with equal axes — keep analytical fields consistent.
            edge.ellipse_major = Some(et.radius);
            edge.ellipse_minor = Some(if et.minor_radius > 1e-12 {
                et.minor_radius
            } else {
                et.radius
            });
            edge.ellipse_major_dir = maj_opt;
        } else if et.curve_kind == 2 && et.radius > 1e-12 && et.minor_radius > 1e-12 {
            edge.circle_radius = None;
            edge.circle_center = Some(et.center);
            edge.circle_axis = ax_opt;
            edge.ellipse_major = Some(et.radius);
            edge.ellipse_minor = Some(et.minor_radius);
            edge.ellipse_major_dir = maj_opt;
        } else {
            edge.circle_radius = None;
            edge.circle_center = None;
            edge.circle_axis = None;
            edge.ellipse_major = None;
            edge.ellipse_minor = None;
            edge.ellipse_major_dir = None;
        }
    }

    // Build local_index → EdgeId
    let edge_by_local: HashMap<u32, EdgeId> =
        body.edges.iter().map(|e| (e.local_index, e.id)).collect();

    for face in &mut body.faces {
        face.edge_ids.clear();
    }
    for fe in &face_edges {
        let Some(face) = body
            .faces
            .iter_mut()
            .find(|f| f.local_index as i32 == fe.face_index)
        else {
            continue;
        };
        if let Some(&eid) = edge_by_local.get(&(fe.edge_index as u32)) {
            if !face.edge_ids.contains(&eid) {
                face.edge_ids.push(eid);
            }
        }
    }

    Ok(())
}

pub fn enrich_document_topology(doc: &mut CadDocument) -> Result<(), CadError> {
    for body in &mut doc.bodies {
        enrich_body_topology(body)?;
    }
    Ok(())
}

/// Wires of every face of a body in one OCCT query: face local index →
/// (outer, inners). For many faces (engravings) instead of
/// [`face_wire_polylines`] per face.
pub fn body_face_wires(
    body: &CadBody,
    chord_tol: f64,
) -> Result<HashMap<u32, (Vec<glam::DVec3>, Vec<Vec<glam::DVec3>>)>, CadError> {
    let dir = tempfile::tempdir().map_err(|e| CadError::Other(e.to_string()))?;
    let path = dir.path().join("body.brep");
    std::fs::write(&path, body.occt_shape.brep_bytes())
        .map_err(|e| CadError::Other(e.to_string()))?;
    let mut out: HashMap<u32, (Vec<glam::DVec3>, Vec<Vec<glam::DVec3>>)> = HashMap::new();
    for w in query_brep_face_wire_points(&path, chord_tol) {
        if w.face_index < 0 {
            continue;
        }
        let e = out.entry(w.face_index as u32).or_default();
        if w.wire_kind == 0 && e.0.is_empty() {
            e.0 = w.points;
        } else {
            e.1.push(w.points);
        }
    }
    Ok(out)
}

/// Wires for one body face (`local_index`), outer first then inners.
pub fn face_wire_polylines(
    body: &CadBody,
    face_local: u32,
    chord_tol: f64,
) -> Result<(Vec<glam::DVec3>, Vec<Vec<glam::DVec3>>), CadError> {
    let dir = tempfile::tempdir().map_err(|e| CadError::Other(e.to_string()))?;
    let path = dir.path().join("body.brep");
    std::fs::write(&path, body.occt_shape.brep_bytes())
        .map_err(|e| CadError::Other(e.to_string()))?;
    let wires = query_brep_face_wire_points(&path, chord_tol);
    let mut outer = Vec::new();
    let mut inners = Vec::new();
    for w in wires
        .into_iter()
        .filter(|w| w.face_index == face_local as i32)
    {
        if w.wire_kind == 0 && outer.is_empty() {
            outer = w.points;
        } else {
            inners.push(w.points);
        }
    }
    Ok((outer, inners))
}

/// M39 — display edge lines of a body (see [`crate::cad::occt_cyl::query_brep_edge_lines`]).
/// `tol` must be the body mesh's tessellation tolerance.
pub fn body_edge_lines(
    shape: &crate::cad::geometry::OcctShapeHandle,
    tol: f64,
) -> Result<Vec<crate::cad::geometry::EdgeLine>, CadError> {
    let dir = tempfile::tempdir().map_err(|e| CadError::Other(e.to_string()))?;
    let path = dir.path().join("body.brep");
    std::fs::write(&path, shape.brep_bytes()).map_err(|e| CadError::Other(e.to_string()))?;
    Ok(crate::cad::occt_cyl::query_brep_edge_lines(&path, tol))
}

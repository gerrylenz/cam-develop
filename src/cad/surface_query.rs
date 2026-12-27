//! B-Rep surface classification via OCCT (Prompt 8 / Phase 47 / Phase 7).
//!
//! Uses `BRep_Tool_Surface` + `DynamicType` — not tessellation meshes.
//! Cylinder / cone params come from Geom_*Surface (no AABB dimension invent).

use crate::cad::geometry::{CadBody, CadDocument, CadSurfaceKind, OcctShapeHandle};
use crate::cad::kernel::CadError;
use crate::cad::occt_cyl;
use glam::dvec3;
#[cfg(test)]
use glam::DVec3;
use opencascade::primitives::Shape;
use opencascade_sys as ffi;

/// Classify every face of `body` and write `surface_kind` / `plane_origin`.
/// Cylinder / cone radius/axis/depth from OCCT (Geom / Adaptor).
/// Face order matches `Shape::faces()` / `TopExp_Explorer(FACE)`.
pub fn classify_body_surfaces(body: &mut CadBody) -> Result<usize, CadError> {
    let shape = body.occt_shape.to_shape().ok();
    if let Some(shape) = shape.as_ref() {
        fill_missing_face_aabbs_from_shape(body, shape);
    }
    let kinds = classify_shape_surfaces(&body.occt_shape)?;
    let cyls = query_cylinder_params(&body.occt_shape);
    let cones = query_cone_params(&body.occt_shape);

    let mut n = 0;
    for face in &mut body.faces {
        let idx = face.local_index as usize;
        let cyl = cyls.get(idx).copied().filter(|c| c.is_cylinder);
        let cone = cones.get(idx).copied().filter(|c| c.is_cone);
        if let Some(info) = kinds.get(idx) {
            // Prefer cone over cylinder: truncated cones have circular edges and
            // must not be swallowed by the cylinder circle-edge fallback.
            face.surface_kind = if cone.is_some() {
                CadSurfaceKind::Cone
            } else if cyl.is_some_and(|c| c.side < 1.5) && info.kind != CadSurfaceKind::Torus {
                CadSurfaceKind::Cylinder
            } else {
                // A torus with circular edges (the rounded rim of a bore or of
                // a slot's end) keeps the circle's radius and axis below, but
                // it is no bore wall. A dome keeps those of its rim.
                info.kind
            };
            face.plane_origin = info.plane_origin;
            n += 1;
        } else if cone.is_some() {
            face.surface_kind = CadSurfaceKind::Cone;
            face.plane_origin = None;
            n += 1;
        } else if cyl.is_some() {
            face.surface_kind = CadSurfaceKind::Cylinder;
            face.plane_origin = None;
            n += 1;
        } else {
            face.surface_kind = CadSurfaceKind::Unknown;
            face.plane_origin = None;
        }

        // Clear analytical extras first; fill exactly one surface family.
        face.cylinder_radius = None;
        face.cylinder_axis = None;
        face.cylinder_depth = None;
        face.cone_semi_angle = None;
        face.cone_ref_radius = None;
        face.cone_axis = None;
        face.cone_apex = None;
        face.cone_location = None;
        face.cone_depth = None;
        face.cone_r_min = None;
        face.cone_r_max = None;
        face.cylinder_convex = None;

        if let Some(c) = cone {
            face.cone_semi_angle = Some(c.semi_angle);
            face.cone_ref_radius = Some(c.ref_radius);
            let axis = dvec3(c.ax, c.ay, c.az).normalize_or_zero();
            face.cone_axis = Some(axis);
            face.cone_apex = Some(c.apex);
            face.cone_location = Some(c.location);
            face.cone_depth = Some(c.depth.max(0.0));
            face.cone_r_min = Some(c.r_min.max(0.0));
            face.cone_r_max = Some(c.r_max.max(0.0));
            // Keep face.normal from topology; only move center onto axis mid-span.
            // On the cone r = t·tan(semi) with t measured from the apex along the
            // axis (signed semi-angle as OCCT gives it), so the face's middle sits
            // at t = r_mid / tan(semi), not at depth/2 from the apex — a truncated
            // cone (countersink) starts well away from its apex.
            let tan = c.semi_angle.tan();
            if c.depth > 1e-12 && c.r_max > 1e-12 && tan.abs() > 1e-9 {
                face.center = c.apex + axis * ((c.r_min + c.r_max) * 0.5 / tan);
            } else if c.depth > 1e-12 {
                face.center = c.apex + axis * (c.depth * 0.5);
            } else {
                face.center = c.location;
            }
        } else if let Some(c) = cyl {
            face.cylinder_radius = Some(c.radius);
            let axis = dvec3(c.ax, c.ay, c.az).normalize_or_zero();
            face.cylinder_axis = Some(axis);
            face.cylinder_depth = Some(c.depth.max(0.0));
            face.cylinder_convex = (c.side != 0.0).then_some(c.side > 0.0);
            // Axis point is more stable than mesh centroid for hole features.
            face.center = dvec3(c.ox, c.oy, c.oz) + axis * (c.depth * 0.5);
        }
    }
    Ok(n)
}

fn query_cylinder_params(handle: &OcctShapeHandle) -> Vec<occt_cyl::CamCylFace> {
    if !handle.is_present() {
        return Vec::new();
    }
    let Ok(dir) = tempfile::tempdir() else {
        return Vec::new();
    };
    let path = dir.path().join("cyl.brep");
    if std::fs::write(&path, handle.brep_bytes()).is_err() {
        return Vec::new();
    }
    occt_cyl::query_brep_cylinders(&path)
}

fn query_cone_params(handle: &OcctShapeHandle) -> Vec<occt_cyl::CamConeFace> {
    if !handle.is_present() {
        return Vec::new();
    }
    let Ok(dir) = tempfile::tempdir() else {
        return Vec::new();
    };
    let path = dir.path().join("cone.brep");
    if std::fs::write(&path, handle.brep_bytes()).is_err() {
        return Vec::new();
    }
    occt_cyl::query_brep_cones(&path)
}

/// STEP light import leaves `face.bounding_box = None` — hole recognition needs it
/// for spatial filtering only (not for diameters).
fn fill_missing_face_aabbs_from_shape(body: &mut CadBody, shape: &Shape) {
    for (i, occt_face) in shape.faces().enumerate() {
        let Some(face) = body.faces.get_mut(i) else {
            continue;
        };
        if face.bounding_box.is_none() {
            let face_shape = Shape::from(&occt_face);
            face.bounding_box = crate::cad::topology::aabb_of(&face_shape);
        }
        if face.center.length_squared() < 1e-18 {
            if let Some(bb) = face.bounding_box {
                let c = bb.center();
                let s = bb.size();
                face.center = if s.x >= s.y && s.x >= s.z {
                    dvec3(bb.max.x, c.y, c.z)
                } else if s.y >= s.z {
                    dvec3(c.x, bb.max.y, c.z)
                } else {
                    dvec3(c.x, c.y, bb.max.z)
                };
            }
        }
    }
}

/// Classify all bodies in the document. Returns (faces_classified, planar_count).
pub fn classify_document_surfaces(doc: &mut CadDocument) -> Result<(usize, usize), CadError> {
    let mut classified = 0;
    let mut planar = 0;
    for body in &mut doc.bodies {
        classified += classify_body_surfaces(body)?;
        planar += body
            .faces
            .iter()
            .filter(|f| f.surface_kind.is_planar())
            .count();
    }
    Ok((classified, planar))
}

#[derive(Debug, Clone)]
struct SurfaceInfo {
    kind: CadSurfaceKind,
    plane_origin: Option<glam::DVec3>,
}

fn classify_shape_surfaces(handle: &OcctShapeHandle) -> Result<Vec<SurfaceInfo>, CadError> {
    if !handle.is_present() {
        return Err(CadError::Other(
            t!("cad.no_brep_classify").into(),
        ));
    }
    let dir = tempfile::tempdir().map_err(|e| CadError::Other(e.to_string()))?;
    let path = dir.path().join("classify.brep");
    std::fs::write(&path, handle.brep_bytes()).map_err(|e| CadError::Other(e.to_string()))?;
    let raw = ffi::b_rep_tools::read(path.to_string_lossy().to_string());
    if raw.is_null() {
        return Err(CadError::Other(
            t!("cad.brep_read_classify").into(),
        ));
    }
    let root = raw.as_ref().expect("brep root");
    Ok(classify_topo_faces(root))
}

fn classify_topo_faces(root: &ffi::topo_ds::TopoDS_Shape) -> Vec<SurfaceInfo> {
    // Must match `Shape::faces()` / cylinder query: TopExp_Explorer, not IndexedMap.
    let mut out = Vec::new();
    let mut explorer =
        ffi::top_exp::TopExp_Explorer_new(root, ffi::top_abs::TopAbs_ShapeEnum::TopAbs_FACE);
    while explorer.More() {
        let shape = explorer.Current();
        let face = ffi::topo_ds::TopoDS::Face(shape);
        out.push(classify_one_face(face));
        explorer.pin_mut().Next();
    }
    out
}

fn classify_one_face(face: &ffi::topo_ds::TopoDS_Face) -> SurfaceInfo {
    let surface = ffi::b_rep::BRep_Tool_Surface(face);
    if surface.IsNull() {
        return SurfaceInfo {
            kind: CadSurfaceKind::Unknown,
            plane_origin: None,
        };
    }
    let dynamic_type = ffi::geom::DynamicType(&surface);
    let name = ffi::standard::type_name(dynamic_type);
    match name.as_str() {
        "Geom_Plane" => {
            let plane = ffi::geom::new_HandleGeomPlane_from_HandleGeomSurface(&surface);
            let origin = if plane.IsNull() {
                None
            } else {
                let p = ffi::geom::handle_geom_plane_location(&plane);
                Some(dvec3(p.X(), p.Y(), p.Z()))
            };
            SurfaceInfo {
                kind: CadSurfaceKind::Plane,
                plane_origin: origin,
            }
        }
        "Geom_CylindricalSurface" => SurfaceInfo {
            kind: CadSurfaceKind::Cylinder,
            plane_origin: None,
        },
        "Geom_ConicalSurface" => SurfaceInfo {
            kind: CadSurfaceKind::Cone,
            plane_origin: None,
        },
        "Geom_SphericalSurface" => SurfaceInfo {
            kind: CadSurfaceKind::Sphere,
            plane_origin: None,
        },
        "Geom_ToroidalSurface" => SurfaceInfo {
            kind: CadSurfaceKind::Torus,
            plane_origin: None,
        },
        "Geom_BSplineSurface" | "Geom_BezierSurface" => SurfaceInfo {
            kind: CadSurfaceKind::BSpline,
            plane_origin: None,
        },
        _ => SurfaceInfo {
            kind: CadSurfaceKind::Other,
            plane_origin: None,
        },
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cad::geometry::{CadBody, CadFace, CadShapeKind, OcctShapeHandle};
    use crate::cad::topology::aabb_of;
    use crate::scene::object_id::{BodyId, FaceId, IdGenerator, MeshId};
    use opencascade::primitives::Shape;

    #[test]
    fn box_has_six_planes() {
        let shape = Shape::box_with_dimensions(10.0, 20.0, 30.0);
        let handle = OcctShapeHandle::from_shape(&shape).expect("brep");
        let kinds = classify_shape_surfaces(&handle).expect("classify");
        assert_eq!(kinds.len(), 6);
        assert!(kinds.iter().all(|k| k.kind == CadSurfaceKind::Plane));
        assert!(kinds.iter().all(|k| k.plane_origin.is_some()));
    }

    #[test]
    fn cylinder_has_cyl_and_planes() {
        let shape = Shape::cylinder_radius_height(5.0, 20.0);
        let handle = OcctShapeHandle::from_shape(&shape).expect("brep");
        let kinds = classify_shape_surfaces(&handle).expect("classify");
        assert!(kinds.iter().any(|k| k.kind == CadSurfaceKind::Cylinder));
        assert!(kinds.iter().any(|k| k.kind == CadSurfaceKind::Plane));
    }

    #[test]
    fn geom_cylinder_radius_and_depth_exact() {
        let shape = Shape::cylinder_radius_height(7.5, 20.0);
        let handle = OcctShapeHandle::from_shape(&shape).unwrap();
        let bb = aabb_of(&shape);
        let mut ids = IdGenerator::new();
        let body_id = BodyId(ids.next());
        let faces: Vec<_> = shape
            .faces()
            .enumerate()
            .map(|(i, _)| CadFace {
                id: FaceId(ids.next()),
                body_id,
                local_index: i as u32,
                mesh_id: None,
                bounding_box: None,
                center: DVec3::ZERO,
                normal: DVec3::Z,
                area: 0.0,
                edge_ids: Vec::new(),
                triangle_count: 0,
                surface_kind: CadSurfaceKind::Unknown,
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
            })
            .collect();
        let mut body = CadBody {
            id: body_id,
            name: "cyl".into(),
            assembly_id: None,
            shape_kind: CadShapeKind::Solid,
            faces,
            edges: Vec::new(),
            vertices: Vec::new(),
            mesh_id: Some(MeshId(ids.next())),
            bounding_box: bb,
            triangle_count: 0,
            vertex_count: 0,
            surface_area: 0.0,
            volume: None,
            occt_shape: handle,
            relief: None,
        };
        classify_body_surfaces(&mut body).unwrap();
        let face = body
            .faces
            .iter()
            .find(|f| f.surface_kind.is_cylinder())
            .expect("cylinder face");
        let r = face.cylinder_radius.expect("radius");
        let d = face.cylinder_depth.expect("depth");
        assert!((r - 7.5).abs() < 1e-6, "r={r}");
        assert!((d - 20.0).abs() < 1e-3, "depth={d}");
    }
}

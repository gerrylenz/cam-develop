use crate::cad::assembly::{load_step_assembly_posed, shape_kind_of};
use crate::cad::geometry::{
    CadAssembly, CadBody, CadDocument, CadEdge, CadFace, CadVertex, OcctShapeHandle,
};
use crate::cad::kernel::{CadError, OcctKernel};
use crate::cad::tessellation::{mesh_faces, mesh_shape};
use crate::cad::topology::{aabb_of, extract_vertices_from_edges, link_edge_vertices};
use crate::geometry::mesh_metrics::{triangle_mesh_volume, triangle_surface_area};
use crate::scene::object::{BodyRole, ObjectKind, SceneObject};
use crate::scene::object_id::{
    AssemblyId, BodyId, CadObjectId, EdgeId, FaceId, IdGenerator, MeshId,
};
use crate::scene::scene::Scene;
use crate::scene::transform::Transform3;
use std::path::Path;

/// Validates and imports STEP/STP files through the OCCT kernel.
pub struct StepImporter {
    _kernel: OcctKernel,
}

impl StepImporter {
    pub fn new(kernel: OcctKernel) -> Self {
        Self { _kernel: kernel }
    }

    #[cfg(test)]
    pub fn import(
        &self,
        path: &Path,
        tessellation_tolerance: f64,
    ) -> Result<(CadDocument, Scene), CadError> {
        self.import_posed(path, tessellation_tolerance, None)
    }

    /// Import with the model placed by `pose` (see
    /// [`crate::cad::assembly::load_step_assembly_posed`]).
    pub fn import_posed(
        &self,
        path: &Path,
        tessellation_tolerance: f64,
        pose: Option<glam::DMat4>,
    ) -> Result<(CadDocument, Scene), CadError> {
        validate_step_path(path)?;

        // Before it is read: written meanwhile, it counts as changed.
        let source_fingerprint = crate::cam::project::file_fingerprint(path).ok();
        let assembly = load_step_assembly_posed(path, pose)?;
        let mut ids = IdGenerator::new();
        let root_id = CadObjectId(ids.next());
        let stem = path
            .file_stem()
            .map(|s| s.to_string_lossy().into_owned())
            .unwrap_or_else(|| "Model".into());

        let root_bb = aabb_of(&assembly.root);
        // Parts this program arranged keep the names of their files.
        let named = crate::cad::arrange::record_of(path).map(|r| r.bodies).filter(|b| b.len() == assembly.bodies.len());
        let multi = assembly.bodies.len() > 1;
        let role = BodyRole::of_import(assembly.bodies.len());
        let assembly_id = if multi {
            Some(AssemblyId(ids.next()))
        } else {
            None
        };

        let mut bodies = Vec::new();
        let mut scene = Scene::new();
        scene.ensure_default_materials();
        let mut child_body_ids = Vec::new();
        let mut child_scene_ids = Vec::new();

        // Assembly root first when multi-body, so children can attach.
        if multi {
            scene
                .add(
                    SceneObject::new(root_id, stem.clone(), ObjectKind::Assembly)
                        .with_bounds(root_bb),
                )
                .map_err(|e| CadError::Other(e.to_string()))?;
        }

        for (body_index, body_shape) in assembly.bodies.into_iter().enumerate() {
            let body_id = BodyId(ids.next());
            let body_name = if let Some(n) = &named {
                n[body_index].name.clone()
            } else if multi {
                format!("{stem} / Solid {}", body_index + 1)
            } else {
                stem.clone()
            };

            import_stage(&format!("body{body_index}_topology"));
            // Detailed face property queries (area/normal/CoM) throw
            // Standard_OutOfRange on many real STEP files. Keep topology light.
            let (mut faces, mut edges, vertices) =
                extract_topology_light(&body_shape, body_id, &mut ids);
            link_edge_vertices(&mut edges, &vertices);

            let body_bb = aabb_of(&body_shape);
            let shape_kind = shape_kind_of(&body_shape);
            import_stage(&format!("body{body_index}_brep_snapshot"));
            let occt_shape = OcctShapeHandle::from_shape(&body_shape)?;

            // Body mesh first (required for display).
            import_stage(&format!("body{body_index}_mesh_body"));
            let body_mesh_id = MeshId(ids.next());
            let body_mesh = mesh_shape(
                &body_shape,
                tessellation_tolerance,
                body_mesh_id,
                body_id,
                None,
            )?;
            // OCCT's quick box of surfaces of revolution trimmed by planes
            // reaches to their full radius (a turned square, ±25 mm:
            // ±35.4 mm): use the certified tight box of the exact geometry.
            let body_bb = certified_box(&occt_shape).or(body_bb);
            let tri_count = body_mesh.indices.len() / 3;
            let vertex_count = body_mesh.vertices.len();
            // What is measured on the body comes from its calculation mesh, not
            // from the display's: the same at every display quality.
            import_stage(&format!("body{body_index}_calc_mesh"));
            let calc = occt_shape.calc_mesh().ok();
            let surface_area = calc.as_ref().map_or(0.0, |m| triangle_surface_area(&m.vertices, &m.indices));
            let volume = {
                let v = calc.as_ref().map_or(0.0, |m| triangle_mesh_volume(&m.vertices, &m.indices));
                if v > 1e-12 {
                    Some(v)
                } else {
                    body_bb.map(|bb| {
                        let s = bb.size();
                        s.x * s.y * s.z
                    })
                }
            };
            if let Some(m) = calc.filter(|m| m.faces.len() == faces.len()) {
                for (k, face) in faces.iter_mut().enumerate() {
                    measure_face(face, m.face_vertices(k), m.face_triangles(k));
                }
            }
            scene.render_meshes.insert(body_mesh_id, body_mesh);
            // M39: B-Rep edges for the viewport. Display only — a failure leaves
            // the triangle wireframe as fallback.
            import_stage(&format!("body{body_index}_edge_lines"));
            match crate::cad::topology_query::body_edge_lines(&occt_shape, tessellation_tolerance) {
                Ok(lines) if !lines.is_empty() => {
                    scene.edge_lines.insert(body_mesh_id, lines);
                }
                Ok(_) => import_stage(&format!("body{body_index}_edge_lines_empty")),
                Err(e) => import_stage(&format!("body{body_index}_edge_lines_failed: {e}")),
            }

            // Per-face meshes optional (display).
            if !faces.is_empty() {
                import_stage(&format!("body{body_index}_mesh_faces"));
                let face_ids: Vec<_> = faces.iter().map(|f| f.id).collect();
                if let Ok(face_meshes) = mesh_faces(
                    &body_shape,
                    tessellation_tolerance,
                    body_id,
                    &face_ids,
                    &mut || MeshId(ids.next()),
                ) {
                    for (face_id, mesh) in &face_meshes {
                        if let Some(face) = faces.iter_mut().find(|f| f.id == *face_id) {
                            face.mesh_id = Some(mesh.id);
                            face.triangle_count = mesh.indices.len() / 3;
                        }
                        scene.render_meshes.insert(mesh.id, mesh.clone());
                    }
                }
            }

            // Live OCCT handle must not outlive the import — keep BREP text only.
            drop(body_shape);

            let scene_obj_id = if multi {
                CadObjectId(ids.next())
            } else {
                root_id
            };
            let kind = if multi {
                ObjectKind::Part
            } else {
                ObjectKind::Workpiece
            };
            let mut obj = SceneObject::new(scene_obj_id, body_name.clone(), kind)
                .with_role(role)
                .with_cad_body(body_id)
                .with_mesh(body_mesh_id)
                .with_bounds(body_bb)
                .with_transform(Transform3::identity());
            if multi {
                obj = obj.with_parent(root_id);
            }
            scene.add(obj).map_err(|e| CadError::Other(e.to_string()))?;
            child_scene_ids.push(scene_obj_id);
            child_body_ids.push(body_id);

            bodies.push(CadBody {
                id: body_id,
                name: body_name,
                assembly_id,
                shape_kind,
                faces,
                edges,
                vertices,
                mesh_id: Some(body_mesh_id),
                bounding_box: body_bb,
                triangle_count: tri_count,
                vertex_count,
                surface_area,
                volume,
                occt_shape,
                relief: None,
            });
        }

        let mut assemblies = Vec::new();
        if let Some(aid) = assembly_id {
            assemblies.push(CadAssembly {
                id: aid,
                name: stem.clone(),
                child_body_ids: child_body_ids.clone(),
                child_assembly_ids: vec![],
                bounding_box: root_bb,
            });
            let _ = child_scene_ids;
        }

        let root_kind = assembly.root_kind;
        let occt_root = OcctShapeHandle::from_shape(&assembly.root)?;
        drop(assembly.root);

        let document = CadDocument {
            source_path: path.to_path_buf(),
            source_fingerprint,
            root_id,
            root_shape_type: root_kind,
            assemblies,
            bodies,
            bounding_box: root_bb,
            occt_root,
        };

        Ok((document, scene))
    }
}

fn import_stage(msg: &str) {
    let line = format!("cam-import: {msg}\n");
    let _ = std::fs::OpenOptions::new()
        .create(true)
        .append(true)
        .open("/tmp/cam-import-stages.log")
        .and_then(|mut f| {
            use std::io::Write;
            f.write_all(line.as_bytes())
        });
}

/// Faces/edges without OCCT property queries that throw on imperfect geometry.
fn extract_topology_light(
    shape: &opencascade::primitives::Shape,
    body_id: BodyId,
    ids: &mut IdGenerator,
) -> (Vec<CadFace>, Vec<CadEdge>, Vec<CadVertex>) {
    let mut faces = Vec::new();
    for (local_index, _face) in shape.faces().enumerate() {
        faces.push(CadFace {
            id: FaceId(ids.next()),
            body_id,
            local_index: local_index as u32,
            mesh_id: None,
            bounding_box: None,
            center: glam::DVec3::ZERO,
            normal: glam::DVec3::Z,
            area: 0.0,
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
    let mut edges = Vec::new();
    for (local_index, edge) in shape.edges().enumerate() {
        edges.push(CadEdge {
            id: EdgeId(ids.next()),
            body_id,
            local_index: local_index as u32,
            start: edge.start_point(),
            end: edge.end_point(),
            curve_type: crate::cad::geometry::CadCurveType::Other,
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
    let vertices = extract_vertices_from_edges(&edges, body_id, ids);
    (faces, edges, vertices)
}

fn validate_step_path(path: &Path) -> Result<(), CadError> {
    let ext = path
        .extension()
        .and_then(|e| e.to_str())
        .unwrap_or("")
        .to_ascii_lowercase();
    if ext != "step" && ext != "stp" {
        return Err(CadError::InvalidFormat(t!("cad.expected_step", path = path.display())));
    }
    if !path.exists() {
        return Err(CadError::NotFound(path.display().to_string()));
    }
    Ok(())
}

/// `AddOptimal` box of the body's exact geometry (`None` when OCCT has none).
fn certified_box(shape: &OcctShapeHandle) -> Option<crate::geometry::bounding_box::Aabb> {
    let dir = tempfile::tempdir().ok()?;
    let path = dir.path().join("body.brep");
    std::fs::write(&path, shape.brep_bytes()).ok()?;
    let (min, max) = crate::cad::occt_cyl::brep_certified_aabb(&path)?;
    min.cmple(max).all().then_some(crate::geometry::bounding_box::Aabb { min, max })
}

/// Area, normal, middle and box of a face from its triangles; a face without
/// any keeps what the topology said.
fn measure_face(face: &mut crate::cad::geometry::CadFace, vertices: &[glam::DVec3], triangles: impl Iterator<Item = [glam::DVec3; 3]>) {
    let crosses: Vec<glam::DVec3> = triangles.map(|[a, b, c]| (b - a).cross(c - a)).collect();
    let Some(first) = crosses.iter().find(|n| n.length() > 1e-12) else { return };
    face.area = crosses.iter().map(|n| 0.5 * n.length()).sum();
    face.normal = first.normalize();
    face.center = vertices.iter().copied().sum::<glam::DVec3>() / vertices.len() as f64;
    let (min, max) = vertices.iter().fold((glam::DVec3::INFINITY, glam::DVec3::NEG_INFINITY), |(a, b), v| (a.min(*v), b.max(*v)));
    face.bounding_box = Some(crate::geometry::bounding_box::Aabb { min, max });
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cad::kernel::OcctKernel;
    use std::path::PathBuf;

    #[test]
    fn rejects_missing_file() {
        let importer = StepImporter::new(OcctKernel::new());
        let err = importer
            .import(Path::new("/tmp/does-not-exist.step"), 0.1)
            .unwrap_err();
        assert!(matches!(err, CadError::NotFound(_)));
    }

    #[test]
    fn rejects_wrong_extension() {
        let importer = StepImporter::new(OcctKernel::new());
        let path = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("Cargo.toml");
        let err = importer.import(&path, 0.1).unwrap_err();
        assert!(matches!(err, CadError::InvalidFormat(_)));
    }

    #[test]
    fn imports_box_step_with_topology_and_face_meshes() {
        let path = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/box.step");
        if !path.exists() {
            return;
        }
        let importer = StepImporter::new(OcctKernel::new());
        let (doc, scene) = importer.import(&path, 0.5).expect("STEP import");

        assert_eq!(doc.bodies.len(), 1);
        let body = &doc.bodies[0];
        assert!(body.faces.len() >= 6);
        assert!(body.edges.len() >= 12);
        assert!(!body.vertices.is_empty());
        assert!(body.bounding_box.is_some());
        // Area may be 0 with light topology (property queries disabled for stability).
        assert!(body.mesh_id.is_some());
        assert!(body.triangle_count > 0);

        // Body mesh is required for display; per-face meshes are best-effort.
        assert!(!body.faces.is_empty());
        for face in &body.faces {
            if let Some(mid) = face.mesh_id {
                let mesh = scene.render_meshes.get(&mid).expect("mesh in scene");
                assert_eq!(mesh.cad_face_id, Some(face.id));
                assert_eq!(mesh.cad_body_id, body.id);
            }
        }

        // Body-level mesh exists and is distinct from face meshes.
        let body_mesh_id = body.mesh_id.unwrap();
        let body_mesh = scene.render_meshes.get(&body_mesh_id).unwrap();
        assert!(body_mesh.cad_face_id.is_none());

        // Exact B-Rep preserved as BREP text (not replaced by meshes).
        assert!(doc.occt_root.is_present());
        assert!(body.occt_shape.is_present());
        let reloaded = body.occt_shape.to_shape().expect("reload B-Rep");
        assert!(reloaded.faces().count() >= 6);
    }

    #[test]
    fn face_mesh_ids_are_unique() {
        let path = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/box.step");
        if !path.exists() {
            return;
        }
        let (doc, _) = StepImporter::new(OcctKernel::new())
            .import(&path, 0.5)
            .unwrap();
        let mut ids: Vec<_> = doc.bodies[0]
            .faces
            .iter()
            .filter_map(|f| f.mesh_id)
            .collect();
        ids.sort_by_key(|m| m.0);
        ids.dedup();
        assert_eq!(ids.len(), doc.bodies[0].faces.len());
    }
}

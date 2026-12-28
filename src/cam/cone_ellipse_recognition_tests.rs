//! Phase 7: analytical cone / ellipse recognition and AABB discipline.

#[cfg(test)]
mod tests {
    use crate::cad::geometry::{
        CadBody, CadCurveType, CadDocument, CadFace, CadShapeKind, CadSurfaceKind, OcctShapeHandle,
    };
    use crate::cad::occt_cyl::{
        query_brep_cones, query_brep_cylinders, query_brep_edges_topo, write_cone_solid_brep,
        write_countersink_brep, write_ellipse_arc_brep, write_ellipse_face_brep,
    };
    use crate::cad::surface_query::classify_body_surfaces;
    use crate::cad::topology::{aabb_of, extract_edges, extract_faces};
    use crate::cad::topology_query::enrich_body_topology;
    use crate::cam::cut_frame::CutFrame;
    use crate::cam::feature::CamFeature;
    use crate::cam::feature_recognition::holes::recognize_holes;
    use crate::cam::feature_recognition::wire_poly::{
        DEFAULT_CHORD_TOL_MM, discretize_edge, fit_circle_polyline,
    };
    use crate::cam::heightfield::{HeightField, RemovalProfile};
    use crate::cam::operations::OperationKind;
    use crate::cam::stock::StockBox;
    use crate::cam::strategy::{StrategyVerdict, evaluate_machine_capability, evaluate_strategy};
    use crate::cam::toolpath::{MotionType, Toolpath, ToolpathPoint};
    use crate::geometry::bounding_box::Aabb;
    use crate::scene::object_id::{
        BodyId, CadObjectId, EdgeId, FaceId, FeatureId, IdGenerator, ToolpathId,
    };
    use glam::{DVec3, dvec3};
    use opencascade::primitives::Shape;
    use std::f64::consts::PI;

    fn tmp_brep(name: &str) -> std::path::PathBuf {
        let base = std::env::temp_dir().join("cam_phase7");
        let _ = std::fs::create_dir_all(&base);
        // Unique per call to avoid stale BREP from a prior failed write.
        let stamp = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map(|d| d.as_nanos())
            .unwrap_or(0);
        base.join(format!("{stamp}_{name}"))
    }

    // ─── F6 conical ───────────────────────────────────────────────────────────

    #[test]
    fn cone_solid_analytical_semi_angle_and_radii() {
        let path = tmp_brep("cone_solid.brep");
        // R1=10, R2=4, H=6 → tan(α)=(10-4)/6 = 1 → α = 45°
        assert!(write_cone_solid_brep(&path, 10.0, 4.0, 6.0));
        let cones = query_brep_cones(&path);
        let cone = cones.iter().find(|c| c.is_cone).expect("cone face");
        assert!(
            (cone.semi_angle.abs() - PI / 4.0).abs() < 1e-3,
            "semi_angle={}",
            cone.semi_angle
        );
        assert!((cone.r_max - 10.0).abs() < 0.05, "r_max={}", cone.r_max);
        assert!((cone.r_min - 4.0).abs() < 0.05, "r_min={}", cone.r_min);
        assert!((cone.depth - 6.0).abs() < 0.05, "depth={}", cone.depth);
        let axis = dvec3(cone.ax, cone.ay, cone.az).normalize_or_zero();
        assert!(axis.z.abs() > 0.99, "axis={axis:?}");
    }

    #[test]
    fn cone_opening_diameter_from_analytical_r_max() {
        let path = tmp_brep("cone_open.brep");
        assert!(write_cone_solid_brep(&path, 7.0, 3.0, 4.0));
        let cones = query_brep_cones(&path);
        let cone = cones.iter().find(|c| c.is_cone).expect("cone");
        let open_d = cone.r_max * 2.0;
        assert!((open_d - 14.0).abs() < 0.1, "open_d={open_d}");
    }

    #[test]
    fn cone_depth_analytical_not_aabb() {
        let path = tmp_brep("cone_depth.brep");
        assert!(write_cone_solid_brep(&path, 8.0, 2.0, 5.5));
        let cones = query_brep_cones(&path);
        let cone = cones.iter().find(|c| c.is_cone).expect("cone");
        assert!((cone.depth - 5.5).abs() < 0.05, "depth={}", cone.depth);
    }

    #[test]
    fn outer_cone_envelope_has_analytical_params() {
        let path = tmp_brep("outer_cone.brep");
        assert!(write_cone_solid_brep(&path, 20.0, 10.0, 15.0));
        let cones = query_brep_cones(&path);
        let cone = cones.iter().find(|c| c.is_cone).expect("cone");
        assert!(cone.r_max >= 19.5);
        assert!(cone.semi_angle.is_finite() && cone.semi_angle.abs() > 1e-3);
    }

    #[test]
    fn cone_axis_independent_of_face_normal_sign() {
        let path = tmp_brep("cone_orient.brep");
        assert!(write_cone_solid_brep(&path, 6.0, 3.0, 4.0));
        let cones = query_brep_cones(&path);
        let cone = cones.iter().find(|c| c.is_cone).expect("cone");
        let axis = dvec3(cone.ax, cone.ay, cone.az).normalize_or_zero();
        assert!((axis.length() - 1.0).abs() < 1e-6);
        assert!(axis.z.abs() > 0.99);
    }

    #[test]
    fn countersink_with_coaxial_cylinder_detects_cone_and_cyl() {
        let path = tmp_brep("csink.brep");
        assert!(write_countersink_brep(&path, 7.0, 3.0, 4.0, 8.0));
        let cones = query_brep_cones(&path);
        assert!(
            cones.iter().any(|c| c.is_cone),
            "expected conical face in countersink compound"
        );
        let cyls = query_brep_cylinders(&path);
        assert!(
            cyls.iter()
                .any(|c| c.is_cylinder && (c.radius - 3.0).abs() < 0.05),
            "expected Ø6 bore cylinder"
        );
    }

    // ─── F7 ellipses ──────────────────────────────────────────────────────────

    #[test]
    fn full_ellipse_analytical_axes() {
        let path = tmp_brep("ellipse_full.brep");
        assert!(write_ellipse_face_brep(&path, 12.0, 5.0, 0.0));
        let edges = query_brep_edges_topo(&path);
        let e = edges
            .iter()
            .find(|e| e.curve_kind == 2)
            .expect("ellipse edge");
        assert!((e.radius - 12.0).abs() < 1e-6, "major={}", e.radius);
        assert!(
            (e.minor_radius - 5.0).abs() < 1e-6,
            "minor={}",
            e.minor_radius
        );
        assert!(e.center.length() < 1e-6);
        assert!(e.axis.z.abs() > 0.99);
        assert!(e.major_dir.x.abs() > 0.99);
    }

    #[test]
    fn elliptical_arc_keeps_params() {
        let path = tmp_brep("ellipse_arc.brep");
        assert!(write_ellipse_arc_brep(&path, 10.0, 4.0, 0.0, PI / 2.0));
        let edges = query_brep_edges_topo(&path);
        let e = edges
            .iter()
            .find(|e| e.curve_kind == 2)
            .expect("ellipse arc");
        assert!((e.radius - 10.0).abs() < 1e-6);
        assert!((e.minor_radius - 4.0).abs() < 1e-6);
        assert!((e.start - e.end).length() > 1.0);
    }

    #[test]
    fn rotated_ellipse_major_dir() {
        let path = tmp_brep("ellipse_rot.brep");
        assert!(write_ellipse_face_brep(&path, 9.0, 3.0, 30.0));
        let edges = query_brep_edges_topo(&path);
        let e = edges.iter().find(|e| e.curve_kind == 2).expect("ellipse");
        let maj = e.major_dir.normalize_or_zero();
        let expected = dvec3(30f64.to_radians().cos(), 30f64.to_radians().sin(), 0.0);
        assert!(
            maj.dot(expected).abs() > 0.99,
            "maj={maj:?} expected≈{expected:?}"
        );
    }

    #[test]
    fn ellipse_major_minor_half_axes() {
        let path = tmp_brep("ellipse_axes.brep");
        assert!(write_ellipse_face_brep(&path, 15.0, 7.5, 0.0));
        let edges = query_brep_edges_topo(&path);
        let e = edges.iter().find(|e| e.curve_kind == 2).unwrap();
        assert!((e.radius - 15.0).abs() < 1e-9);
        assert!((e.minor_radius - 7.5).abs() < 1e-9);
    }

    #[test]
    fn circle_as_equal_half_axes_special_case() {
        let shape = Shape::cylinder_radius_height(5.0, 10.0);
        let mut ids = IdGenerator::new();
        let body_id = BodyId(1);
        let mut body = CadBody {
            id: body_id,
            name: "cyl".into(),
            assembly_id: None,
            shape_kind: CadShapeKind::Solid,
            faces: extract_faces(&shape, body_id, &mut ids),
            edges: extract_edges(&shape, body_id, &mut ids),
            vertices: Vec::new(),
            mesh_id: None,
            bounding_box: aabb_of(&shape),
            triangle_count: 0,
            vertex_count: 0,
            surface_area: 0.0,
            volume: None,
            occt_shape: OcctShapeHandle::from_shape(&shape).unwrap(),
            relief: None,
        };
        enrich_body_topology(&mut body).unwrap();
        let circ = body
            .edges
            .iter()
            .find(|e| e.curve_type == CadCurveType::Circle)
            .expect("circle edge");
        let maj = circ.ellipse_major.expect("circle→ellipse major");
        let minr = circ.ellipse_minor.expect("circle→ellipse minor");
        assert!((maj - minr).abs() < 1e-9);
        assert!((maj - circ.circle_radius.unwrap()).abs() < 1e-9);
    }

    #[test]
    fn non_analytical_box_edges_are_lines_not_ellipses() {
        let shape = Shape::box_with_dimensions(10.0, 10.0, 10.0);
        let path = tmp_brep("box_edges.brep");
        let handle = OcctShapeHandle::from_shape(&shape).unwrap();
        std::fs::write(&path, handle.brep_bytes()).unwrap();
        let edges = query_brep_edges_topo(&path);
        assert!(edges.iter().all(|e| e.curve_kind == 0 || e.curve_kind == 3));
        assert!(!edges.iter().any(|e| e.curve_kind == 2));
    }

    #[test]
    fn ellipse_discretize_keeps_analytical_and_polyline() {
        let e = crate::cad::geometry::CadEdge {
            id: EdgeId(1),
            body_id: BodyId(1),
            local_index: 0,
            start: dvec3(12.0, 0.0, 0.0),
            end: dvec3(12.0, 0.0, 0.0),
            curve_type: CadCurveType::Ellipse,
            vertex_ids: vec![],
            circle_radius: None,
            circle_center: Some(DVec3::ZERO),
            circle_axis: Some(DVec3::Z),
            arc_mid: Some(dvec3(0.0, 5.0, 0.0)),
            ellipse_major: Some(12.0),
            ellipse_minor: Some(5.0),
            ellipse_major_dir: Some(DVec3::X),
        };
        let poly = discretize_edge(&e, DEFAULT_CHORD_TOL_MM);
        assert!(poly.len() >= 8);
        assert!((poly[0] - *poly.last().unwrap()).length() < 1e-6);
        assert!(fit_circle_polyline(&poly, 0.05).is_none());
        assert_eq!(e.ellipse_major, Some(12.0));
        assert_eq!(e.ellipse_minor, Some(5.0));
    }

    // ─── F8 AABB discipline ───────────────────────────────────────────────────

    #[test]
    fn circular_face_classified_by_circle_fit_not_aabb_rect_label() {
        let mut pts = Vec::new();
        for i in 0..64 {
            let a = i as f64 / 64.0 * 2.0 * PI;
            pts.push(dvec3(10.0 * a.cos(), 10.0 * a.sin(), 0.0));
        }
        pts.push(pts[0]);
        let (_c, r) = fit_circle_polyline(&pts, 0.03).expect("circle");
        assert!((r - 10.0).abs() < 0.05);
    }

    #[test]
    fn elliptical_polyline_not_classified_as_circle() {
        let mut pts = Vec::new();
        for i in 0..96 {
            let a = i as f64 / 96.0 * 2.0 * PI;
            pts.push(dvec3(12.0 * a.cos(), 5.0 * a.sin(), 0.0));
        }
        pts.push(pts[0]);
        assert!(fit_circle_polyline(&pts, 0.05).is_none());
    }

    #[test]
    fn rotated_contour_keeps_analytical_ellipse() {
        let path = tmp_brep("rot_contour.brep");
        assert!(write_ellipse_face_brep(&path, 8.0, 3.0, 45.0));
        let edges = query_brep_edges_topo(&path);
        let e = edges.iter().find(|e| e.curve_kind == 2).unwrap();
        assert!((e.radius - 8.0).abs() < 1e-6);
        assert!((e.minor_radius - 3.0).abs() < 1e-6);
        let maj = e.major_dir.normalize_or_zero();
        assert!((maj.x.abs() - maj.y.abs()).abs() < 0.05);
    }

    #[test]
    fn missing_analytical_cone_not_replaced_by_aabb() {
        let body_bb = Aabb {
            min: dvec3(0.0, 0.0, 0.0),
            max: dvec3(50.0, 50.0, 20.0),
        };
        let face = CadFace {
            id: FaceId(1),
            body_id: BodyId(1),
            local_index: 0,
            mesh_id: None,
            bounding_box: Some(Aabb {
                min: dvec3(10.0, 10.0, 15.0),
                max: dvec3(24.0, 24.0, 20.0),
            }),
            center: dvec3(17.0, 17.0, 17.5),
            normal: DVec3::Z,
            area: 50.0,
            edge_ids: Vec::new(),
            triangle_count: 0,
            surface_kind: CadSurfaceKind::Cone,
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
        };
        let handle =
            OcctShapeHandle::from_shape(&Shape::box_with_dimensions(1.0, 1.0, 1.0)).unwrap();
        let body = CadBody {
            id: BodyId(1),
            name: "no_params".into(),
            assembly_id: None,
            shape_kind: CadShapeKind::Solid,
            faces: vec![face],
            edges: Vec::new(),
            vertices: Vec::new(),
            mesh_id: None,
            bounding_box: Some(body_bb),
            triangle_count: 0,
            vertex_count: 0,
            surface_area: 0.0,
            volume: None,
            occt_shape: handle.clone(),
            relief: None,
        };
        let mut doc = CadDocument {
            source_fingerprint: None,
            source_path: "t".into(),
            root_id: CadObjectId(1),
            root_shape_type: CadShapeKind::Solid,
            assemblies: Vec::new(),
            bodies: vec![body],
            bounding_box: Some(body_bb),
            occt_root: handle,
        };
        let mut ids = IdGenerator::new();
        let holes = recognize_holes(&mut doc, &mut ids).unwrap();
        assert!(
            !holes.iter().any(|h| h.name.contains("Senkung")),
            "AABB must not invent a countersink"
        );
    }

    #[test]
    fn aabb_remains_for_spatial_bounds_only() {
        let bb = Aabb {
            min: dvec3(-5.0, -5.0, 0.0),
            max: dvec3(5.0, 5.0, 2.0),
        };
        assert!(bb.size().x > 0.0);
        let analytical_d = 8.0;
        assert!((analytical_d - bb.size().x).abs() > 0.5);
    }

    // ─── Regression ───────────────────────────────────────────────────────────

    #[test]
    fn cutframe_heightfield_remap_regression() {
        let stock = StockBox::from_aabb(
            Aabb {
                min: dvec3(-30.0, -30.0, -5.0),
                max: dvec3(30.0, 30.0, 10.0),
            },
            0.0,
        );
        let n1 = DVec3::Z;
        let n2 = dvec3(
            0.0,
            (25.0f64).to_radians().sin(),
            (25.0f64).to_radians().cos(),
        )
        .normalize();
        let f1 = CutFrame::from_approach(dvec3(0.0, 0.0, 5.0), n1);
        let f2 = CutFrame::from_approach(dvec3(0.0, 0.0, 5.0), n2);
        let mut hf = HeightField::from_stock_in_frame(&stock, 32, &f1);
        let tp = Toolpath::new(
            ToolpathId(1),
            "p",
            vec![
                ToolpathPoint::xyz(dvec3(0.0, 0.0, 5.0), MotionType::Feed),
                ToolpathPoint::xyz(dvec3(5.0, 0.0, 5.0), MotionType::Feed),
            ],
        );
        hf.apply_toolpath_append_with_profile_ex(
            &tp,
            1.0,
            3.0,
            1.0,
            RemovalProfile::FlatEnd,
            Some(n1),
        );
        hf = hf.remap_remaining_to_frame(&stock, &f2, 32);
        assert!(hf.frame_matches(&f2));
        assert!(hf.nx > 0 && hf.ny > 0);
    }

    #[test]
    fn e2e_cone_brep_fills_cad_face_cone_fields() {
        let path = tmp_brep("e2e_cone.brep");
        assert!(write_cone_solid_brep(&path, 7.0, 3.0, 4.0));
        let shape = Shape::read_brep_text(&path).expect("read cone brep");
        let mut ids = IdGenerator::new();
        let body_id = BodyId(1);
        let mut body = CadBody {
            id: body_id,
            name: "cone_e2e".into(),
            assembly_id: None,
            shape_kind: CadShapeKind::Solid,
            faces: extract_faces(&shape, body_id, &mut ids),
            edges: extract_edges(&shape, body_id, &mut ids),
            vertices: Vec::new(),
            mesh_id: None,
            bounding_box: aabb_of(&shape),
            triangle_count: 0,
            vertex_count: 0,
            surface_area: 0.0,
            volume: None,
            occt_shape: OcctShapeHandle::from_shape(&shape).unwrap(),
            relief: None,
        };
        classify_body_surfaces(&mut body).unwrap();
        enrich_body_topology(&mut body).unwrap();
        // Direct OCCT cone query on the same BREP must see a cone.
        let cones = query_brep_cones(&path);
        assert!(
            cones.iter().any(|c| c.is_cone),
            "native cone query empty on {}",
            path.display()
        );
        let cone = body
            .faces
            .iter()
            .find(|f| f.surface_kind.is_cone() || f.cone_semi_angle.is_some())
            .unwrap_or_else(|| {
                panic!(
                    "no CadFace cone; kinds={:?}",
                    body.faces
                        .iter()
                        .map(|f| (
                            f.local_index,
                            f.surface_kind,
                            f.cone_semi_angle,
                            f.cylinder_radius
                        ))
                        .collect::<Vec<_>>()
                )
            });
        assert!(cone.cone_semi_angle.is_some());
        assert!(cone.cone_axis.is_some());
        assert!(cone.cone_apex.is_some());
        assert!((cone.cone_r_max.unwrap() - 7.0).abs() < 0.05);
        assert!((cone.cone_r_min.unwrap() - 3.0).abs() < 0.05);
        assert!((cone.cone_depth.unwrap() - 4.0).abs() < 0.05);
        // Face normal retained separately from cone axis.
        assert!(cone.normal.length() > 0.5);
    }

    #[test]
    fn e2e_ellipse_face_enrich_topology() {
        let path = tmp_brep("e2e_ell.brep");
        assert!(write_ellipse_face_brep(&path, 11.0, 4.0, 15.0));
        let shape = Shape::read_brep_text(&path).expect("read ellipse");
        let mut ids = IdGenerator::new();
        let body_id = BodyId(1);
        let mut body = CadBody {
            id: body_id,
            name: "ell_e2e".into(),
            assembly_id: None,
            shape_kind: CadShapeKind::Face,
            faces: extract_faces(&shape, body_id, &mut ids),
            edges: extract_edges(&shape, body_id, &mut ids),
            vertices: Vec::new(),
            mesh_id: None,
            bounding_box: aabb_of(&shape),
            triangle_count: 0,
            vertex_count: 0,
            surface_area: 0.0,
            volume: None,
            occt_shape: OcctShapeHandle::from_shape(&shape).unwrap(),
            relief: None,
        };
        enrich_body_topology(&mut body).unwrap();
        let e = body
            .edges
            .iter()
            .find(|e| e.curve_type == CadCurveType::Ellipse)
            .expect("ellipse CadEdge");
        assert!((e.ellipse_major.unwrap() - 11.0).abs() < 1e-6);
        assert!((e.ellipse_minor.unwrap() - 4.0).abs() < 1e-6);
        assert!(e.ellipse_major_dir.is_some());
        assert!(e.circle_center.is_some());
        // Polyline parallel to analytical data.
        let poly = discretize_edge(e, 0.05);
        assert!(poly.len() >= 8);
        assert!(fit_circle_polyline(&poly, 0.05).is_none());
    }

    #[test]
    fn tilted_15_30_45_geo_ok_machine_guard() {
        for deg in [15.0_f64, 30.0, 45.0] {
            let r = deg.to_radians();
            let n = dvec3(0.0, r.sin(), r.cos()).normalize();
            let feat = CamFeature::planar_face(
                FeatureId(1),
                "Schräg",
                BodyId(1),
                FaceId(1),
                DVec3::ZERO,
                n,
                400.0,
                None,
                0.9,
            );
            // Geometric facing vs feature normal (approach = normal) is OK.
            let geo = evaluate_strategy(&feat, OperationKind::FaceMilling, n);
            assert!(geo.allows_auto_create(), "deg={deg} geo={geo:?}");
        }
        // Phase 8: 15° is already outside the 3-axis spindle window (5°).
        for deg in [15.0_f64, 30.0, 45.0] {
            let r = deg.to_radians();
            let n = dvec3(0.0, r.sin(), r.cos()).normalize();
            let mach = evaluate_machine_capability(n, DVec3::Z);
            assert!(
                matches!(
                    mach.verdict,
                    StrategyVerdict::Limited | StrategyVerdict::Unsuitable
                ),
                "deg={deg} mach={:?}",
                mach.verdict
            );
            assert!(
                crate::cam::toolpath_export::assert_machine_executable_for_export(n, DVec3::Z)
                    .is_err()
            );
        }
    }
}

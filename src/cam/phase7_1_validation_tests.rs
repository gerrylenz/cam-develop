//! Phase 7.1: STEP countersink E2E, geometry_uncertain gates, pocket/slot wires.

#[cfg(test)]
mod tests {
    use crate::cad::geometry::CadSurfaceKind;
    use crate::cad::kernel::OcctKernel;
    use crate::cad::occt_cyl::{query_brep_edges_topo, write_ellipse_face_brep};
    use crate::cad::step_importer::StepImporter;

    use crate::cam::cut_frame::CutFrame;
    use crate::cam::feature::{CamFeature, FeatureKind};
    use crate::cam::feature_recognition::recognize_features;
    use crate::cam::feature_recognition::wire_poly::{
        fit_circle_polyline, plane_extents_and_perimeter,
    };
    use crate::cam::geometry_quality::{GeometryReliability, evaluate_geometry_for_operation};
    use crate::cam::heightfield::{HeightField, RemovalProfile};
    use crate::cam::operations::OperationKind;
    use crate::cam::planning::{AutoPlanInput, plan_automatic};
    use crate::cam::setup::CamSetup;
    use crate::cam::stock::StockBox;
    use crate::cam::strategy::{StrategyVerdict, evaluate_machine_capability, evaluate_strategy};

    use crate::cam::tool_library::{Material, ToolLibrary};
    use crate::cam::toolpath::{MotionType, Toolpath, ToolpathPoint};
    use crate::geometry::bounding_box::Aabb;
    use crate::scene::object_id::{BodyId, FaceId, FeatureId, IdGenerator, ToolpathId};
    use glam::{DVec3, dvec3};
    use std::f64::consts::PI;
    use std::path::PathBuf;

    /// Documented geometric tolerances for Phase 7.1 STEP countersink checks.
    const TOL_ANGLE_DEG: f64 = 0.5;
    const TOL_DIA_MM: f64 = 0.15;
    const TOL_DEPTH_MM: f64 = 0.15;

    fn fixture(name: &str) -> PathBuf {
        PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("testdata/phase7_1")
            .join(name)
    }

    fn import_recognize(
        name: &str,
    ) -> (
        crate::cad::geometry::CadDocument,
        crate::cam::feature_recognition::RecognitionReport,
    ) {
        let path = fixture(name);
        assert!(path.exists(), "missing fixture {}", path.display());
        let (mut doc, _) = StepImporter::new(OcctKernel::new())
            .import(&path, 0.2)
            .unwrap_or_else(|e| panic!("import {}: {e}", path.display()));
        let mut ids = IdGenerator::new();
        let report = recognize_features(&mut doc, &mut ids).expect("recognize");
        (doc, report)
    }

    fn find_senkung(
        report: &crate::cam::feature_recognition::RecognitionReport,
    ) -> Option<&CamFeature> {
        report
            .features
            .iter()
            .find(|f| f.kind == FeatureKind::Hole && f.name.contains("Senkung"))
    }

    // ─── B: real STEP countersinks ────────────────────────────────────────────

    #[test]
    fn step_countersink_90_deg() {
        let (doc, report) = import_recognize("countersink_90.step");
        let cone = doc.bodies[0]
            .faces
            .iter()
            .find(|f| f.surface_kind.is_cone() || f.cone_semi_angle.is_some())
            .unwrap_or_else(|| {
                panic!(
                    "Cone face missing after STEP import; kinds={:?}",
                    doc.bodies[0]
                        .faces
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
        assert_eq!(cone.surface_kind, CadSurfaceKind::Cone);
        assert!(cone.cone_semi_angle.is_some());
        assert!(cone.cone_axis.is_some());
        let semi = cone.cone_semi_angle.unwrap().abs().to_degrees();
        assert!(
            (semi - 45.0).abs() < TOL_ANGLE_DEG,
            "semi-angle {semi}° (want 45°±{TOL_ANGLE_DEG})"
        );
        // Axis vs face normal are independent.
        assert!(cone.normal.length() > 0.5);
        assert!((cone.cone_axis.unwrap().length() - 1.0).abs() < 1e-6);

        let sink = find_senkung(&report).expect(&format!("no Senkung: {}", report.summary()));
        assert!(
            (sink.dimensions.primary - 14.0).abs() < TOL_DIA_MM,
            "open Ø got {} (want 14±{}); face r_max={:?} r_min={:?} depth={:?} semi={:?}; sink={:?}",
            sink.dimensions.primary,
            TOL_DIA_MM,
            cone.cone_r_max,
            cone.cone_r_min,
            cone.cone_depth,
            cone.cone_semi_angle,
            (
                sink.dimensions.primary,
                sink.dimensions.secondary,
                sink.dimensions.depth,
                sink.taper_angle_deg
            )
        );
        assert!((sink.dimensions.secondary - 6.0).abs() < TOL_DIA_MM);
        assert!((sink.dimensions.depth - 4.0).abs() < TOL_DEPTH_MM);
        assert!(
            (sink.taper_angle_deg.unwrap() - 45.0).abs() < TOL_ANGLE_DEG,
            "taper {:?}",
            sink.taper_angle_deg
        );
        assert!(sink.hole_steps.len() >= 2);
        assert!(!sink.geometry_uncertain);
        // Cone face centre sits on the frustum (Z 16…20), not depth/2 from the apex.
        assert!(
            (cone.center.z - 18.0).abs() < TOL_DEPTH_MM,
            "cone centre z {} (want 18)",
            cone.center.z
        );
    }

    /// fig8 case: a 1×45° chamfer along a rounded outline is an arc piece of a
    /// cone. It must not become a Senkung (nor be merged into the coaxial bore).
    /// The 1×45° cones on the bore rims (Ø22/Ø20, Ø18/Ø16) are edge breaks:
    /// Fasen on the hole wires, the holes plain bores (user 2026-12-03).
    #[test]
    fn contour_chamfer_arc_is_not_a_countersink() {
        let (doc, report) = import_recognize("lobe_chamfer.step");
        let body = &doc.bodies[0];
        let cones: Vec<_> = body.faces.iter().filter(|f| f.surface_kind.is_cone()).collect();
        assert!(cones.len() >= 3, "bore rims + outline arc chamfers, got {}", cones.len());
        for c in &cones {
            assert!(
                c.center.z > 19.0 - 0.05 && c.center.z < 20.0 + 0.05,
                "cone F{} centre z {} outside its 19…20 band",
                c.id.0,
                c.center.z
            );
        }
        let chamfers: Vec<_> = report.features.iter().filter(|f| f.kind == FeatureKind::Chamfer).collect();
        let names: Vec<_> = chamfers.iter().map(|f| (f.name.clone(), f.chamfer.clone())).collect();
        assert_eq!(chamfers.len(), 3, "outline + two bore rims: {names:?}");
        assert!(chamfers.iter().all(|f| !f.chamfer.as_ref().unwrap().open), "{names:?}");
        // The outline chamfer: one closed chamfer, the waist arcs and the
        // free-form transition pieces included.
        let outer: Vec<_> = chamfers.iter().filter(|f| f.chamfer.as_ref().unwrap().part_inside).collect();
        assert_eq!(outer.len(), 1, "{names:?}");
        assert!(outer[0].face_ids.len() >= 6, "{names:?}");
        // Every 19…20 cone belongs to a chamfer, none to a hole.
        assert!(
            cones.iter().all(|c| chamfers.iter().any(|f| f.face_ids.contains(&c.id))),
            "every cone is a chamfer face: {names:?}"
        );
        // The bore-rim chamfers lie around the holes, b = 1 outside the hole wire.
        for (y, open) in [(0.0, 22.0), (50.0, 18.0)] {
            let f = chamfers
                .iter()
                .find(|f| !f.chamfer.as_ref().unwrap().part_inside && (f.position.y - y).abs() < 0.5)
                .unwrap_or_else(|| panic!("no bore chamfer at y {y}: {names:?}"));
            let (x0, x1) = f.boundary_polyline.iter().fold((f64::MAX, f64::MIN), |m, p| (m.0.min(p.x), m.1.max(p.x)));
            // Virtual sharp edge: the top wire (opening Ø) moved b = 1 into the hole.
            assert!(((x1 - x0) - (open - 2.0)).abs() < 0.2, "{} width {}", f.name, x1 - x0);
        }
        assert!(
            !report.features.iter().any(|f| f.kind == FeatureKind::Hole && f.name.contains("Senkung")),
            "no Senkung left"
        );
        let mut holes: Vec<_> = report.features.iter().filter(|f| f.kind == FeatureKind::Hole).collect();
        holes.sort_by(|a, b| a.position.y.total_cmp(&b.position.y));
        let hn: Vec<_> = holes.iter().map(|f| f.name.clone()).collect();
        assert_eq!(holes.len(), 2, "{hn:?}");
        for (f, (y, bore)) in holes.iter().zip([(0.0, 20.0), (50.0, 16.0)]) {
            assert!((f.dimensions.primary - bore).abs() < TOL_DIA_MM, "{} (want Ø{bore})", f.name);
            assert!(f.taper_angle_deg.is_none(), "{} still tapered", f.name);
            // Without the rim cone the bore still starts at the part top:
            // the depth (body thickness) and the bounds agree, else the
            // operation starts 1 mm low and bores 1 mm under the part.
            let (bb, body_bb) = (f.bounds.unwrap(), body.bounding_box.unwrap());
            assert!((bb.max.z - body_bb.max.z).abs() < 1e-3, "{} top {}", f.name, bb.max.z);
            assert!(((bb.max.z - bb.min.z) - f.dimensions.depth).abs() < 1e-3, "{} bounds {bb:?} depth {}", f.name, f.dimensions.depth);
            assert!(f.orientation.z > 0.999, "{} axis {:?}", f.name, f.orientation);
            assert!(
                f.position.x.abs() < 1e-3 && (f.position.y - y).abs() < 1e-3,
                "{} at {:?}",
                f.name,
                f.position
            );
        }
    }

    #[test]
    fn step_countersink_120_deg() {
        let (doc, report) = import_recognize("countersink_120.step");
        let cone = doc.bodies[0]
            .faces
            .iter()
            .find(|f| f.surface_kind.is_cone())
            .expect("Cone");
        let semi = cone.cone_semi_angle.unwrap().abs().to_degrees();
        assert!(
            (semi - 60.0).abs() < TOL_ANGLE_DEG,
            "semi-angle {semi}° (want 60°)"
        );
        let sink = find_senkung(&report).expect("Senkung 120");
        assert!((sink.taper_angle_deg.unwrap() - 60.0).abs() < TOL_ANGLE_DEG);
        assert!((sink.dimensions.primary - 14.0).abs() < TOL_DIA_MM);
        let h120 = 4.0 / (PI / 3.0).tan();
        assert!((sink.dimensions.depth - h120).abs() < TOL_DEPTH_MM);
    }

    #[test]
    fn step_cone_only_countersink() {
        let (_doc, report) = import_recognize("countersink_cone_only.step");
        let sink = find_senkung(&report).expect("cone-only Senkung");
        assert!(sink.dimensions.primary > 10.0);
        assert!(sink.taper_angle_deg.is_some());
        assert!(!sink.geometry_uncertain);
    }

    #[test]
    fn step_outer_cone_not_classified_as_senkung() {
        let (doc, report) = import_recognize("outer_cone.step");
        assert!(
            doc.bodies[0].faces.iter().any(|f| f.surface_kind.is_cone()),
            "outer cone must still be Cone analytically"
        );
        assert!(
            find_senkung(&report).is_none(),
            "outer cone must not become Senkung: {}",
            report.summary()
        );
    }

    #[test]
    fn step_countersink_axis_and_normal_independent() {
        let (doc, _) = import_recognize("countersink_90_orient.step");
        let cone = doc.bodies[0]
            .faces
            .iter()
            .find(|f| f.surface_kind.is_cone())
            .unwrap();
        let axis = cone.cone_axis.unwrap().normalize_or_zero();
        let n = cone.normal.normalize_or_zero();
        // Both defined; for lateral cone wall, |n·axis| is typically small.
        assert!(axis.length() > 0.99);
        assert!(n.length() > 0.5);
        assert!(cone.cone_apex.is_some());
    }

    #[test]
    fn step_countersink_known_open_depth_bore() {
        let (_doc, report) = import_recognize("countersink_known.step");
        let sink = find_senkung(&report).expect("known Senkung");
        assert!(
            (sink.dimensions.primary - 14.0).abs() < TOL_DIA_MM,
            "open Ø"
        );
        assert!((sink.dimensions.depth - 4.0).abs() < TOL_DEPTH_MM, "depth");
        // Bore in hole_steps or secondary.
        let bore_ok = (sink.dimensions.secondary - 6.0).abs() < TOL_DIA_MM
            || sink
                .hole_steps
                .iter()
                .any(|s| (s.diameter - 6.0).abs() < TOL_DIA_MM);
        assert!(bore_ok, "bore Ø6 missing in {:?}", sink.hole_steps);
    }

    // ─── Uncertainty gates ────────────────────────────────────────────────────

    #[test]
    fn missing_taper_blocks_auto_drill() {
        let mut f = CamFeature::hole(
            FeatureId(1),
            "Senkung Ø14",
            BodyId(1),
            FaceId(1),
            DVec3::ZERO,
            DVec3::Z,
            14.0,
            3.0,
            None,
            crate::cam::feature::HoleKind::Blind,
            0.8,
        );
        f.taper_angle_deg = None;
        let d = evaluate_strategy(&f, OperationKind::Drilling, DVec3::Z);
        assert!(!d.allows_auto_create(), "{:?}", d.messages);
        assert!(d.messages.iter().any(|m| m.contains("Kegelwinkel")));
    }

    #[test]
    fn missing_pocket_contour_blocks_auto() {
        let mut f = CamFeature::pocket(
            FeatureId(1),
            "T",
            BodyId(1),
            FaceId(1),
            DVec3::ZERO,
            DVec3::Z,
            20.0,
            10.0,
            5.0,
            None,
            0.5,
        );
        f.geometry_uncertain = true;
        let d = evaluate_strategy(&f, OperationKind::PocketMilling, DVec3::Z);
        assert!(!d.allows_auto_create(), "{:?}", d.messages);
    }

    #[test]
    fn facing_with_wire_despite_uncertain_flag_is_limited_not_blocked() {
        let mut f = CamFeature::planar_face(
            FeatureId(1),
            "P",
            BodyId(1),
            FaceId(1),
            DVec3::ZERO,
            DVec3::Z,
            400.0,
            None,
            0.9,
        );
        f.geometry_uncertain = true;
        f.boundary_polyline = vec![
            dvec3(-10.0, -10.0, 0.0),
            dvec3(10.0, -10.0, 0.0),
            dvec3(10.0, 10.0, 0.0),
            dvec3(-10.0, 10.0, 0.0),
            dvec3(-10.0, -10.0, 0.0),
        ];
        let d = evaluate_strategy(&f, OperationKind::FaceMilling, DVec3::Z);
        assert!(d.allows_auto_create(), "{:?}", d.messages);
        assert!(matches!(d.verdict, StrategyVerdict::Limited));
    }

    #[test]
    fn uncertain_feature_skipped_by_automatic_planner() {
        let mut feat = CamFeature::pocket(
            FeatureId(10),
            "Unsicher",
            BodyId(1),
            FaceId(1),
            dvec3(0.0, 0.0, 5.0),
            DVec3::Z,
            30.0,
            20.0,
            8.0,
            Some(Aabb {
                min: dvec3(-15.0, -10.0, 0.0),
                max: dvec3(15.0, 10.0, 5.0),
            }),
            0.4,
        );
        feat.geometry_uncertain = true;
        let lib = ToolLibrary::default();
        let tools = lib.to_session_tools(Material::Aluminum);
        let features = vec![feat];
        let mut setups: Vec<CamSetup> = Vec::new();
        let mut ids = IdGenerator::new();
        let plan = plan_automatic(
            AutoPlanInput {
                reliefs: None,
                body_brep: None,
                kinematics: &crate::cam::machine_kinematics::MachineKinematics::default(),
                features: &features,
                tools: &tools,
                setups: &mut setups,
                origin_hint: DVec3::ZERO,
                stock: None,
                scope: None,
                progress: None,
                center_drill: false,
                reachable_only: false,
            },
            &mut ids,
        );
        assert!(
            plan.operations.is_empty(),
            "uncertain pocket must not auto-plan: {} ops, excluded={}",
            plan.operations.len(),
            plan.excluded
        );
        assert!(plan.excluded >= 1);
    }

    #[test]
    fn reliable_manual_dims_with_wire_allow_pocket() {
        let mut f = CamFeature::pocket(
            FeatureId(1),
            "T",
            BodyId(1),
            FaceId(1),
            DVec3::ZERO,
            DVec3::Z,
            40.0,
            30.0,
            8.0,
            None,
            0.9,
        );
        f.boundary_polyline = vec![
            dvec3(-20.0, -15.0, 0.0),
            dvec3(20.0, -15.0, 0.0),
            dvec3(20.0, 15.0, 0.0),
            dvec3(-20.0, 15.0, 0.0),
            dvec3(-20.0, -15.0, 0.0),
        ];
        let r = evaluate_geometry_for_operation(&f, OperationKind::PocketMilling);
        assert!(matches!(r, GeometryReliability::Reliable), "{r:?}");
        assert!(evaluate_strategy(&f, OperationKind::PocketMilling, DVec3::Z).allows_auto_create());
    }

    // ─── Ellipse / contours ───────────────────────────────────────────────────

    #[test]
    fn ellipse_not_circle_or_aabb_rect() {
        let mut pts = Vec::new();
        for i in 0..96 {
            let a = i as f64 / 96.0 * 2.0 * PI;
            pts.push(dvec3(12.0 * a.cos(), 5.0 * a.sin(), 0.0));
        }
        pts.push(pts[0]);
        assert!(fit_circle_polyline(&pts, 0.05).is_none());
        let (u, v, _) = plane_extents_and_perimeter(&pts, DVec3::Z).unwrap();
        assert!((u - 24.0).abs() < 0.2 || (v - 24.0).abs() < 0.2);
        assert!((u.min(v) - 10.0).abs() < 0.2);
    }

    #[test]
    fn rotated_ellipse_analytical_after_brep() {
        let path = std::env::temp_dir().join("p71_ell_rot.brep");
        assert!(write_ellipse_face_brep(&path, 10.0, 4.0, 35.0));
        let edges = query_brep_edges_topo(&path);
        let e = edges.iter().find(|e| e.curve_kind == 2).expect("ellipse");
        assert!((e.radius - 10.0).abs() < 1e-6);
        assert!((e.minor_radius - 4.0).abs() < 1e-6);
    }

    // ─── Pocket wire dims (gallery) ───────────────────────────────────────────

    #[test]
    fn gallery_pocket_has_wire_not_uncertain() {
        let path = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/feature_gallery.step");
        let (mut doc, _) = StepImporter::new(OcctKernel::new())
            .import(&path, 0.2)
            .expect("gallery");
        let mut ids = IdGenerator::new();
        let report = recognize_features(&mut doc, &mut ids).unwrap();
        let pockets: Vec<_> = report
            .features
            .iter()
            .filter(|f| f.kind == FeatureKind::Pocket)
            .collect();
        assert!(!pockets.is_empty(), "{}", report.summary());
        for p in &pockets {
            assert!(
                p.boundary_polyline.len() >= 3,
                "pocket {} missing wire",
                p.name
            );
            assert!(
                !p.geometry_uncertain,
                "pocket {} should not be uncertain with wire",
                p.name
            );
        }
    }

    #[test]
    fn gallery_slot_has_wire_when_present() {
        let path = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/feature_gallery.step");
        let (mut doc, _) = StepImporter::new(OcctKernel::new())
            .import(&path, 0.2)
            .expect("gallery");
        let mut ids = IdGenerator::new();
        let report = recognize_features(&mut doc, &mut ids).unwrap();
        for s in report
            .features
            .iter()
            .filter(|f| f.kind == FeatureKind::Slot)
        {
            if s.boundary_polyline.len() >= 3 {
                assert!(!s.geometry_uncertain, "{}", s.name);
            }
        }
    }

    // ─── Regression Phase 6 ───────────────────────────────────────────────────

    #[test]
    fn tilt_15_30_45_and_export_guard() {
        for deg in [15.0_f64, 30.0, 45.0] {
            let r = deg.to_radians();
            let n = dvec3(0.0, r.sin(), r.cos()).normalize();
            let f = CamFeature::planar_face(
                FeatureId(1),
                "S",
                BodyId(1),
                FaceId(1),
                DVec3::ZERO,
                n,
                400.0,
                None,
                0.9,
            );
            assert!(evaluate_strategy(&f, OperationKind::FaceMilling, n).allows_auto_create());
        }
        let n30 = dvec3(0.0, 30f64.to_radians().sin(), 30f64.to_radians().cos()).normalize();
        assert!(
            crate::cam::toolpath_export::assert_machine_executable_for_export(n30, DVec3::Z)
                .is_err()
        );
        let m = evaluate_machine_capability(n30, DVec3::Z);
        assert!(matches!(
            m.verdict,
            StrategyVerdict::Limited | StrategyVerdict::Unsuitable
        ));
    }

    #[test]
    fn cutframe_hf_remap_keepout_regression() {
        let stock = StockBox::from_aabb(
            Aabb {
                min: dvec3(-30.0, -30.0, -5.0),
                max: dvec3(30.0, 30.0, 10.0),
            },
            0.0,
        );
        let n1 = DVec3::Z;
        let n2 = dvec3(0.0, 25f64.to_radians().sin(), 25f64.to_radians().cos()).normalize();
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
    }

    #[test]
    fn step_senkung_auto_plan_allowed_when_analytical() {
        let (_doc, report) = import_recognize("countersink_90.step");
        let sink = find_senkung(&report).expect("Senkung");
        let d = evaluate_strategy(sink, OperationKind::Drilling, sink.orientation);
        assert!(
            d.allows_auto_create(),
            "analytical Senkung should allow drill auto: {:?}",
            d.messages
        );
    }
}

//! U2 — inclined facing: edge walls vs central obstacles for the facing tool
//! diameter. Edge walls stay keep-outs (path + Phase 14.28) but no longer demand
//! an annular ring; central obstacles keep limiting Ø; unprovable stays central.

#[cfg(test)]
mod tests {
    use crate::cad::kernel::OcctKernel;
    use crate::cad::step_importer::StepImporter;
    use crate::cam::engine::CamEngine;
    use crate::cam::feasibility::FeasibilityStatus;
    use crate::cam::feature::{CamFeature, FeatureKind};
    use crate::cam::operations::OperationKind;
    use crate::cam::session::CamSession;
    use crate::cam::toolpath::MotionType;
    use crate::cam::toolpath_export::assert_machine_executable_for_export;
    use crate::cam::validation::{
        facing_islands, facing_obstacle_set_ex, max_facing_tool_diameter,
    };
    use crate::geometry::bounding_box::Aabb;
    use crate::scene::object_id::{BodyId, FaceId, FeatureId};
    use glam::{DVec3, dvec3};
    use std::path::PathBuf;

    /// Planar face from a closed polygon (bounds + centroid derived).
    fn planar(id: u64, name: &str, poly: Vec<DVec3>, normal: DVec3) -> CamFeature {
        let (mut min, mut max) = (poly[0], poly[0]);
        for p in &poly {
            min = min.min(*p);
            max = max.max(*p);
        }
        let s = max - min;
        let area = (s.x * s.y).max(s.x * s.z).max(s.y * s.z).max(1.0);
        let mut f = CamFeature::planar_face(
            FeatureId(id),
            name,
            BodyId(1),
            FaceId(id),
            (min + max) * 0.5,
            normal,
            area,
            Some(Aabb { min, max }),
            1.0,
        );
        f.boundary_polyline = poly;
        f
    }

    fn rect_z(x0: f64, y0: f64, x1: f64, y1: f64, z: f64) -> Vec<DVec3> {
        vec![
            dvec3(x0, y0, z),
            dvec3(x1, y0, z),
            dvec3(x1, y1, z),
            dvec3(x0, y1, z),
            dvec3(x0, y0, z),
        ]
    }

    /// Target: top face z=10 over x 0..60, y 0..40.
    fn target() -> CamFeature {
        planar(1, "Ziel", rect_z(0.0, 0.0, 60.0, 40.0, 10.0), DVec3::Z)
    }

    /// Edge wall block x −10..0 rising to z=30 next to the target: its wall
    /// face lies on the target outline (x=0), its top face beside it.
    fn edge_wall() -> Vec<CamFeature> {
        let wall = planar(
            2,
            "Randwand",
            vec![
                dvec3(0.0, 0.0, 10.0),
                dvec3(0.0, 40.0, 10.0),
                dvec3(0.0, 40.0, 30.0),
                dvec3(0.0, 0.0, 30.0),
                dvec3(0.0, 0.0, 10.0),
            ],
            DVec3::X,
        );
        let top = planar(
            3,
            "Randblock oben",
            rect_z(-10.0, 0.0, 0.0, 40.0, 30.0),
            DVec3::Z,
        );
        vec![wall, top]
    }

    /// Raised pad inside the target outline (central planar obstacle).
    fn central_pad(id: u64, x0: f64, y0: f64, x1: f64, y1: f64) -> CamFeature {
        planar(id, "Absatz", rect_z(x0, y0, x1, y1, 15.0), DVec3::Z)
    }

    fn central_boss() -> CamFeature {
        CamFeature::boss(
            FeatureId(9),
            "Zapfen",
            BodyId(1),
            vec![FaceId(9)],
            dvec3(30.0, 20.0, 13.0),
            DVec3::Z,
            10.0,
            10.0,
            6.0,
            Some(Aabb {
                min: dvec3(25.0, 15.0, 10.0),
                max: dvec3(35.0, 25.0, 16.0),
            }),
            0.95,
        )
    }

    #[test]
    fn u2_edge_wall_stays_keepout_but_does_not_limit_tool() {
        let face = target();
        let mut all = vec![face.clone()];
        all.extend(edge_wall());
        let set = facing_obstacle_set_ex(&face, DVec3::Z, &all, 10.0, None);
        assert_eq!(set.islands.len(), set.island_central.len());
        assert!(!set.islands.is_empty(), "edge wall must remain a keep-out");
        assert!(
            set.island_central.iter().all(|c| !c),
            "wall + block top are edge walls: {:?}",
            set.islands.iter().map(|i| &i.name).collect::<Vec<_>>()
        );
        // Keep-outs for the path are unchanged (same islands as before).
        assert_eq!(
            facing_islands(&face, DVec3::Z, &all).len(),
            set.islands.len()
        );
        assert_eq!(max_facing_tool_diameter(&face, DVec3::Z, &all, None), None);
    }

    #[test]
    fn u2_central_planar_obstacle_still_limits_tool() {
        let face = target();
        let mut all = vec![face.clone(), central_pad(4, 25.0, 15.0, 35.0, 25.0)];
        all.extend(edge_wall());
        let set = facing_obstacle_set_ex(&face, DVec3::Z, &all, 10.0, None);
        let central: Vec<_> = set.central_islands().map(|(i, _)| i.name.clone()).collect();
        assert_eq!(central.len(), 1, "only the pad is central: {central:?}");
        assert!(central[0].starts_with("Absatz"));
        let d = max_facing_tool_diameter(&face, DVec3::Z, &all, None).expect("limited");
        let pad_r = set.central_islands().next().unwrap().0.radius;
        // Ring formula unchanged: D = face_r − r_obstacle − 0.5 (face_r = 20).
        assert!((d - (20.0 - pad_r - 0.5).max(0.5)).abs() < 1e-9, "d={d}");
    }

    #[test]
    fn u2_central_boss_still_limits_tool() {
        let face = target();
        let mut all = vec![face.clone(), central_boss()];
        all.extend(edge_wall());
        let d = max_facing_tool_diameter(&face, DVec3::Z, &all, None).expect("boss limits Ø");
        let only_boss = max_facing_tool_diameter(&face, DVec3::Z, &[face.clone(), central_boss()], None)
            .expect("boss alone");
        // Edge walls add no constraint on top of the boss.
        assert!((d - only_boss).abs() < 1e-12, "d={d} boss={only_boss}");
        assert!(d < 20.0);
    }

    #[test]
    fn u2_insufficient_free_space_gives_no_usable_tool() {
        // A pad covering nearly the whole face leaves no ring: Ø collapses to the
        // 0.5 mm floor — no real tool is released.
        let face = target();
        let all = vec![face.clone(), central_pad(4, 0.5, 0.5, 59.5, 39.5)];
        let d = max_facing_tool_diameter(&face, DVec3::Z, &all, None).expect("limited");
        assert!(d <= 0.5 + 1e-12, "d={d}");
        // A ring of 2 mm (less the 0.5 mm reserve): the outline counts, not
        // the disc round it.
        let all = vec![face.clone(), central_pad(4, 2.0, 2.0, 58.0, 38.0)];
        let d = max_facing_tool_diameter(&face, DVec3::Z, &all, None).expect("limited");
        assert!((d - 1.5).abs() < 1e-9, "d={d}");
    }

    #[test]
    fn u2_unprovable_obstacle_stays_central() {
        // Obstacle face without a wire: relation to the outline not provable →
        // treated as central (fail-closed), still limits Ø.
        let face = target();
        let mut wall = edge_wall().remove(1);
        wall.boundary_polyline.clear();
        let all = vec![face.clone(), wall];
        let set = facing_obstacle_set_ex(&face, DVec3::Z, &all, 10.0, None);
        assert!(!set.islands.is_empty());
        assert!(set.island_central.iter().all(|c| *c));
        assert!(max_facing_tool_diameter(&face, DVec3::Z, &all, None).is_some());
    }

    // ---- Fixture: tilt_45 (U2) and tilt_30 -------------------------------

    fn tilted_face_ops(deg: f64, keep_tilted: bool) -> (CamEngine, CamSession, FeatureId, crate::scene::scene::Scene) {
        let p = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join(format!("testdata/phase8/tilt_{deg:.0}.step"));
        let (mut doc, mut scene) = StepImporter::new(OcctKernel::new())
            .import(&p, 0.2)
            .expect("import");
        let mut engine = CamEngine::new();
        engine.keep_tilted = keep_tilted;
        engine.run_recognition(&mut doc).expect("recognize");
        let face = engine
            .features
            .iter()
            .filter(|f| f.kind == FeatureKind::PlanarFace && f.orientation.z > 0.2)
            .filter(|f| f.boundary_polyline.len() >= 3)
            .min_by(|a, b| {
                let ang = |f: &CamFeature| {
                    (f.orientation.normalize().dot(DVec3::Z).acos().to_degrees() - deg).abs()
                };
                ang(a).partial_cmp(&ang(b)).unwrap()
            })
            .expect("tilted face")
            .clone();
        let set = facing_obstacle_set_ex(&face, face.orientation, &engine.features, 10.0, None);
        assert!(
            !set.islands.is_empty(),
            "tilt {deg}: neighbours stay keep-outs"
        );
        assert!(
            set.island_central.iter().all(|c| !c),
            "tilt {deg}: only the end block beside the face rises above it"
        );
        assert_eq!(
            max_facing_tool_diameter(&face, face.orientation, &engine.features, None),
            None
        );
        let mut cam = CamSession::new();
        cam.run_gui_plan_pipeline(&mut engine, &mut scene, doc.bounding_box, true)
            .expect("pipeline");
        (engine, cam, face.id, scene)
    }

    fn assert_limited_blocked_and_visible(deg: f64) {
        use crate::cam::collision::{
            CollisionGeometry, ToolAssembly, ToolpathCollisionOptions, check_toolpath_3d,
        };
        let (engine, mut cam, fid, scene) = tilted_face_ops(deg, true);
        let face_op = engine
            .operations
            .iter()
            .find(|o| o.feature_id == fid && o.kind == OperationKind::FaceMilling)
            .expect("facing op on the tilted face")
            .clone();
        let tool = face_op
            .tool_id
            .and_then(|t| cam.tools.get(&t))
            .cloned()
            .unwrap_or_else(|| panic!("tilt {deg}: a tool is released"));
        assert_eq!(
            face_op.feasibility,
            FeasibilityStatus::Limited,
            "tilt {deg}"
        );
        let tid = face_op
            .toolpath_id
            .unwrap_or_else(|| panic!("tilt {deg}: path visible — {:?}", face_op.strategy_notes));
        let tp = cam.toolpaths[&tid].clone();
        assert!(tp.points.iter().any(|p| p.motion == MotionType::Feed));
        // Export gate exactly as the toolbar applies it: machine axis vs setup
        // spindle, then the classical swept/collision assessment.
        let setup_axis = face_op
            .setup_id
            .and_then(|sid| engine.setup(sid))
            .map(|s| s.tool_axis())
            .unwrap_or(DVec3::Z);
        let permit = if assert_machine_executable_for_export(face_op.approach, setup_axis).is_err()
        {
            false
        } else {
            let prep = crate::cam::export_fidelity::PreparedExport::prepare(
                &tp,
                &crate::cam::wcs::WcsFrame::default(),
            )
            .expect("prepare");
            let d = cam
                .assess_classical_export_prepared(&prep, &tool, DVec3::Z, true, &scene, false, None)
                .expect("assessment");
            crate::cam::export_safety::issue_classical_export_permit_from_diagnosis(&d, &prep)
                .is_ok()
        };
        // Safety: a permit may only exist when Phase 14.28 has no rejecting finding.
        let col = check_toolpath_3d(
            &tp,
            &ToolAssembly::from_tool(&tool),
            &CollisionGeometry::new().with_stock(cam.stock.as_ref().unwrap()),
            &ToolpathCollisionOptions {
                allow_cutting_engagement: true,
                default_axis: face_op.approach.normalize(),
                ..Default::default()
            },
        );
        assert!(
            !permit || !col.is_rejecting(),
            "tilt {deg}: export permitted although 14.28 rejects: {}",
            col.message
        );
        eprintln!(
            "U2 tilt {deg}: tool Ø{} Limited, path pts={}, export_permit={permit}, 14.28={:?}",
            tool.diameter,
            tp.points.len(),
            col.verdict
        );
    }

    #[test]
    fn u2_tilt_45_edge_wall_gives_limited_op_with_visible_blocked_path() {
        assert_limited_blocked_and_visible(45.0);
    }

    /// The 30° and the 45° face are slanted to the 3-axis spindle: each is
    /// step milled with a vertical spindle instead of faced along its normal.
    /// Its neighbours stay edge keep-outs (checked in `tilted_face_ops`), and
    /// no operation with a tilted spindle is left on it.
    #[test]
    fn u2_tilted_face_keepouts_and_step_milling() {
        for deg in [30.0, 45.0] {
            let (engine, _cam, fid, _scene) = tilted_face_ops(deg, false);
            let ops: Vec<_> = engine.operations.iter().filter(|o| o.feature_id == fid).collect();
            assert_eq!(
                ops.iter().map(|o| o.kind).collect::<Vec<_>>(),
                [OperationKind::StepMilling, OperationKind::ThreeDFinishing]
            );
            assert!((ops[0].approach - DVec3::Z).length() < 1e-9, "{:?}", ops[0].approach);
        }
    }
}

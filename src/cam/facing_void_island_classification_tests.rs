//! Phase 14.21 — B-Rep material-side / void vs island classification for facing.

#[cfg(test)]
mod tests {
    use crate::cad::kernel::OcctKernel;
    use crate::cad::step_importer::StepImporter;
    use crate::cam::engine::CamEngine;
    use crate::cam::feature::{CamFeature, FeatureKind, HoleKind};
    use crate::cam::operations::OperationKind;
    use crate::cam::tool::CuttingToolSpec;
    use crate::cam::toolpath::MotionType;
    use crate::cam::toolpath_gen::keepout::keepouts_xy_frame;
    use crate::cam::toolpath_gen::{cut_frame_for_job, generate};
    use crate::cam::validation::{
        FacingInnerClass, classify_facing_inner, classify_facing_inners, facing_islands,
    };
    use crate::geometry::bounding_box::Aabb;
    use crate::scene::object_id::{BodyId, FaceId, FeatureId, ToolId, ToolpathId};
    use glam::{DVec3, dvec3};
    use std::f64::consts::TAU;
    use std::fs;
    use std::path::PathBuf;

    fn out_dir() -> PathBuf {
        let p =
            PathBuf::from(std::env::var_os("HOME").unwrap()).join(".cache/cam-develop/phase14_21");
        for sub in [
            "audit",
            "geometry",
            "classification",
            "toolpath",
            "safe_z",
            "tests",
            "regression",
            "dist",
        ] {
            let _ = fs::create_dir_all(p.join(sub));
        }
        p
    }

    fn circle_poly(cx: f64, cy: f64, z: f64, r: f64, n: usize) -> Vec<DVec3> {
        let mut pts = Vec::with_capacity(n + 1);
        for i in 0..n {
            let a = TAU * (i as f64) / n as f64;
            pts.push(dvec3(cx + r * a.cos(), cy + r * a.sin(), z));
        }
        pts.push(pts[0]);
        pts
    }

    fn planar_face(inners: Vec<Vec<DVec3>>) -> CamFeature {
        let mut f = CamFeature::planar_face(
            FeatureId(1),
            "face",
            BodyId(1),
            FaceId(1),
            dvec3(0.0, 0.0, 10.0),
            DVec3::Z,
            100.0,
            Some(Aabb {
                min: dvec3(-50.0, -50.0, 9.5),
                max: dvec3(50.0, 50.0, 10.5),
            }),
            1.0,
        );
        f.inner_boundary_polylines = inners;
        f
    }

    fn hole(id: u64, cx: f64, cy: f64, dia: f64, kind: HoleKind) -> CamFeature {
        CamFeature::hole(
            FeatureId(id),
            format!("H{id}"),
            BodyId(1),
            FaceId(id),
            dvec3(cx, cy, 5.0),
            DVec3::Z,
            dia,
            10.0,
            None,
            kind,
            0.95,
        )
    }

    fn boss(id: u64, dia: f64, height: f64) -> CamFeature {
        CamFeature::boss(
            FeatureId(id),
            "hub",
            BodyId(1),
            vec![FaceId(id)],
            dvec3(0.0, 0.0, 10.0 + height * 0.5),
            DVec3::Z,
            dia,
            dia,
            height,
            Some(Aabb {
                min: dvec3(-dia * 0.5, -dia * 0.5, 10.0),
                max: dvec3(dia * 0.5, dia * 0.5, 10.0 + height),
            }),
            0.95,
        )
    }

    fn count_safe_z_retracs(tp: &crate::cam::toolpath::Toolpath, face_z: f64, clear: f64) -> usize {
        let thresh = face_z + clear * 0.5;
        let mut n = 0usize;
        let mut prev_feed = false;
        for p in &tp.points {
            match p.motion {
                MotionType::Feed => prev_feed = true,
                MotionType::Rapid => {
                    if prev_feed && p.position.z >= thresh {
                        n += 1;
                    }
                    prev_feed = false;
                }
            }
        }
        n
    }

    #[test]
    fn classification_matrix() {
        out_dir();
        let mut rows = String::from(
            "# Classification matrix\n\n| Case | class | void | keepout |\n|---|---|---|---|\n",
        );

        // Plane without inners — N/A
        let face0 = planar_face(vec![]);
        assert!(classify_facing_inners(&face0, DVec3::Z, &[]).is_empty());
        rows.push_str("| plane_no_inners | — | — | — |\n");

        // Single circular hole → VoidThrough
        let face1 = planar_face(vec![circle_poly(10.0, 0.0, 10.0, 4.5, 32)]);
        let holes1 = vec![hole(2, 10.0, 0.0, 9.0, HoleKind::Through)];
        let c1 = classify_facing_inner(
            &face1.inner_boundary_polylines[0],
            &face1,
            DVec3::Z,
            &holes1,
        );
        assert_eq!(c1, FacingInnerClass::VoidThroughHole);
        assert!(c1.is_void());
        rows.push_str(&format!(
            "| one_through_hole | {} | {} | {} |\n",
            c1.label(),
            c1.is_void(),
            c1.requires_keepout()
        ));

        // Blind hole
        let face_b = planar_face(vec![circle_poly(0.0, 0.0, 10.0, 5.0, 32)]);
        let holes_b = vec![hole(3, 0.0, 0.0, 10.0, HoleKind::Blind)];
        let cb = classify_facing_inner(
            &face_b.inner_boundary_polylines[0],
            &face_b,
            DVec3::Z,
            &holes_b,
        );
        assert_eq!(cb, FacingInnerClass::VoidBlindHole);
        rows.push_str(&format!(
            "| blind_hole | {} | {} | {} |\n",
            cb.label(),
            cb.is_void(),
            cb.requires_keepout()
        ));

        // Six bolt holes
        let mut inners6 = Vec::new();
        let mut holes6 = Vec::new();
        for i in 0..6 {
            let a = TAU * (i as f64) / 6.0;
            let cx = 30.0 * a.cos();
            let cy = 30.0 * a.sin();
            inners6.push(circle_poly(cx, cy, 10.0, 4.5, 24));
            holes6.push(hole(10 + i as u64, cx, cy, 9.0, HoleKind::Through));
        }
        let face6 = planar_face(inners6);
        let classes6 = classify_facing_inners(&face6, DVec3::Z, &holes6);
        assert_eq!(classes6.len(), 6);
        assert!(
            classes6
                .iter()
                .all(|c| *c == FacingInnerClass::VoidThroughHole)
        );
        rows.push_str("| six_bolt_holes | VoidThroughHole×6 | true | false |\n");

        // Raised boss → island; matching inner → BossFootprint
        let hub = boss(50, 44.0, 12.0);
        let face_hub = planar_face(vec![circle_poly(0.0, 0.0, 10.0, 22.0, 48)]);
        let ch = classify_facing_inner(
            &face_hub.inner_boundary_polylines[0],
            &face_hub,
            DVec3::Z,
            &[hub.clone()],
        );
        assert_eq!(ch, FacingInnerClass::BossFootprint);
        let islands = facing_islands(&face_hub, DVec3::Z, &[hub]);
        assert!(
            islands.iter().any(|i| i.height > 5.0),
            "boss must appear as raised island"
        );
        assert!(
            !islands
                .iter()
                .any(|i| i.height < 1e-3 && (i.radius - 22.0).abs() < 1.0),
            "boss footprint must not add height-0 hole island"
        );
        rows.push_str(&format!(
            "| boss_footprint | {} | {} | {} |\n",
            ch.label(),
            ch.is_void(),
            ch.requires_keepout()
        ));

        // Unmatched circle → Uncertain fail-closed
        let face_u = planar_face(vec![circle_poly(5.0, 5.0, 10.0, 3.0, 24)]);
        let cu = classify_facing_inner(&face_u.inner_boundary_polylines[0], &face_u, DVec3::Z, &[]);
        assert_eq!(cu, FacingInnerClass::Uncertain);
        assert!(cu.requires_keepout());
        rows.push_str("| unmatched_circle | Uncertain | false | true |\n");

        // Circle alone must NOT become MaterialIsland
        assert_ne!(cu, FacingInnerClass::MaterialIsland);
        rows.push_str("| circle_alone_not_island | ok | — | — |\n");

        let _ = fs::write(out_dir().join("classification/matrix.md"), &rows);
        let _ = fs::write(out_dir().join("geometry/synthetic_cases.md"), &rows);
    }

    #[test]
    fn bolted_flange_classification_and_toolpath() {
        let path = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/bolted_flange.step");
        if !path.exists() {
            return;
        }
        out_dir();
        let (mut doc, _) = StepImporter::new(OcctKernel::new())
            .import(&path, 0.2)
            .expect("import");
        let mut engine = CamEngine::new();
        let _ = engine.run_recognition(&mut doc).unwrap();
        let tools = vec![
            CuttingToolSpec::end_mill(ToolId(1), "EM10", 10.0),
            CuttingToolSpec::drill(ToolId(2), "D9", 9.0),
            CuttingToolSpec::drill(ToolId(3), "D24", 24.0),
            CuttingToolSpec::face_mill(ToolId(4), "FM50", 50.0),
        ];
        let _ = engine.run_automatic_plan(&tools, DVec3::ZERO);
        engine.validate_all(&tools, None, doc.bounding_box.as_ref());

        let holes: Vec<_> = engine
            .features
            .iter()
            .filter(|f| f.kind == FeatureKind::Hole)
            .collect();
        let bosses: Vec<_> = engine
            .features
            .iter()
            .filter(|f| f.kind == FeatureKind::Boss)
            .collect();
        assert!(holes.len() >= 7, "expected ≥7 holes, got {}", holes.len());
        assert!(!bosses.is_empty(), "expected boss");

        let top = engine
            .features
            .iter()
            .filter(|f| f.kind == FeatureKind::PlanarFace || f.kind == FeatureKind::Contour)
            .filter(|f| f.orientation.z > 0.7)
            .max_by(|a, b| {
                a.inner_boundary_polylines
                    .len()
                    .cmp(&b.inner_boundary_polylines.len())
            })
            .expect("top face with inners");

        let classes = classify_facing_inners(top, DVec3::Z, &engine.features);
        let mut class_md = String::from("# bolted_flange inner classification\n\n");
        class_md.push_str(&format!(
            "face={} inners={} holes={} bosses={}\n\n",
            top.name,
            top.inner_boundary_polylines.len(),
            holes.len(),
            bosses.len()
        ));
        class_md.push_str("| i | class | void |\n|---|---|---|\n");
        let mut n_void = 0usize;
        let mut n_boss_foot = 0usize;
        for (i, c) in classes.iter().enumerate() {
            class_md.push_str(&format!("| {i} | {} | {} |\n", c.label(), c.is_void()));
            if c.is_void() {
                n_void += 1;
            }
            if matches!(c, FacingInnerClass::BossFootprint) {
                n_boss_foot += 1;
            }
        }
        assert!(
            n_void >= 6,
            "expected ≥6 void inners (bolt holes), got {n_void}; classes={classes:?}"
        );
        // Central hole should also be void (through Ø24).
        assert!(
            classes.iter().any(|c| matches!(
                c,
                FacingInnerClass::VoidThroughHole
                    | FacingInnerClass::VoidHoleUnknown
                    | FacingInnerClass::VoidBlindHole
            )),
            "expected hole void class"
        );
        let _ = fs::write(out_dir().join("classification/bolted_flange.md"), &class_md);

        let islands = facing_islands(top, DVec3::Z, &engine.features);
        assert!(
            islands.iter().any(|i| i.height > 5.0),
            "central hub must remain material island"
        );
        assert!(
            !islands
                .iter()
                .any(|i| i.height < 0.5 && i.name.contains("Innenkontur")),
            "hole mouths must not be height-0 islands: {islands:?}"
        );
        let _ = fs::write(
            out_dir().join("classification/islands.md"),
            format!("{islands:#?}"),
        );

        let jobs = engine.toolpath_jobs(&tools, None);
        let face_job = jobs
            .iter()
            .filter(|j| j.operation_kind == OperationKind::FaceMilling)
            .find(|j| {
                j.approach.z > 0.5 && (!j.islands.is_empty() || !j.inner_void_mask.is_empty())
            })
            .expect("facing job");

        let frame = cut_frame_for_job(face_job);
        let kos = keepouts_xy_frame(face_job, &frame);
        let tp = generate(face_job, ToolpathId(1421)).expect("toolpath");
        let face_z = face_job.feature.position.z;
        let n_retract = count_safe_z_retracs(&tp, face_z, face_job.clearance);

        let mut tp_md = String::from("# bolted_flange facing toolpath\n\n");
        tp_md.push_str(&format!(
            "islands={} void_mask_true={} keepouts={} feed_len={:.1} rapids={} safe_z_retracs≈{}\n",
            face_job.islands.len(),
            face_job.inner_void_mask.iter().filter(|v| **v).count(),
            kos.len(),
            tp.length_of(MotionType::Feed),
            tp.points
                .iter()
                .filter(|p| p.motion == MotionType::Rapid)
                .count(),
            n_retract,
        ));
        // Hub keep-out must still block feed.
        let hub = face_job
            .islands
            .iter()
            .max_by(|a, b| a.height.partial_cmp(&b.height).unwrap())
            .expect("hub");
        let keep = hub.radius + face_job.tool.diameter * 0.5 + 0.5;
        for p in tp.points.iter().filter(|p| p.motion == MotionType::Feed) {
            let d = ((p.position.x - hub.center_world.x).powi(2)
                + (p.position.y - hub.center_world.y).powi(2))
            .sqrt();
            assert!(d + 1e-6 >= keep, "feed inside hub");
        }
        // Determinism
        let tp2 = generate(face_job, ToolpathId(1422)).expect("toolpath2");
        assert_eq!(tp.points.len(), tp2.points.len());

        let _ = fs::write(out_dir().join("toolpath/bolted_flange.md"), &tp_md);
        let _ = fs::write(
            out_dir().join("safe_z/bolted_flange.md"),
            format!(
                "# Safe-Z\n\nretracs≈{n_retract}\nhub_height={:.2}\nkeepouts={}\n\
                 Note: hole mouths no longer force per-hole Safe-Z; hub retracts remain.\n\
                 boss_foot={n_boss_foot}\n",
                hub.height,
                kos.len()
            ),
        );
        let _ = (n_boss_foot,);
    }

    #[test]
    fn invariants_void_vs_island() {
        out_dir();
        // Void must not become island obstacle.
        let face = planar_face(vec![circle_poly(0.0, 0.0, 10.0, 4.5, 32)]);
        let holes = vec![hole(1, 0.0, 0.0, 9.0, HoleKind::Through)];
        let islands = facing_islands(&face, DVec3::Z, &holes);
        assert!(
            islands.is_empty(),
            "through-hole void must not create IslandObstacle: {islands:?}"
        );

        // Island (boss) must not become void-only (still present with height).
        let hub = boss(2, 44.0, 12.0);
        let face2 = planar_face(vec![]);
        let islands2 = facing_islands(&face2, DVec3::Z, &[hub]);
        assert!(islands2.iter().any(|i| i.height > 5.0));

        // Uncertain stays keep-out requirement.
        let face3 = planar_face(vec![circle_poly(1.0, 2.0, 10.0, 3.0, 24)]);
        let c = classify_facing_inner(&face3.inner_boundary_polylines[0], &face3, DVec3::Z, &[]);
        assert_eq!(c, FacingInnerClass::Uncertain);
        assert!(c.requires_keepout());

        let _ = fs::write(
            out_dir().join("tests/invariants.md"),
            "void≠island\nisland≠void\nuncertain=fail-closed\n",
        );
    }

    #[test]
    fn safe_z_compare_legacy_mask() {
        use crate::cam::operations::{LeadStrategy, RoughFinish};
        use crate::cam::toolpath_job::{FeatureJobSnapshot, IslandObstacle, ToolpathJobSpec};
        use crate::cam::wcs::WcsFrame;
        use crate::scene::object_id::OperationId;

        out_dir();
        // Synthetic annular-ish face with hub island + 6 hole inners.
        let mut inners = Vec::new();
        for i in 0..6 {
            let a = TAU * (i as f64) / 6.0;
            inners.push(circle_poly(25.0 * a.cos(), 25.0 * a.sin(), 10.0, 4.5, 20));
        }
        let feat = planar_face(inners.clone());
        let tool = {
            let mut t = CuttingToolSpec::end_mill(ToolId(1), "EM8", 8.0);
            t.flute_length = 30.0;
            t.overall_length = 80.0;
            t
        };
        let hub = IslandObstacle {
            center_world: dvec3(0.0, 0.0, 16.0),
            radius: 22.0,
            height: 12.0,
            name: "hub".into(),
        };
        let base = ToolpathJobSpec {
            adaptive_profile: false,
            helix_bore: false,
            cutter_comp: false,
            rest_finish: false,
            pencil: false,
            corners: None,
            rows: Default::default(),
            tool_anyway: None,
            start_depth: None,
            dogbone: false,
            tabs: None,
            entry: Default::default(),
            operation_id: OperationId(1),
            operation_kind: OperationKind::FaceMilling,
            rough_finish: RoughFinish::Single,
            feature: FeatureJobSnapshot::from_feature(&feat),
            tool_id: ToolId(1),
            tool,
            setup_id: None,
            wcs: WcsFrame::default(),
            stock_aabb: None,
            stock_round: None,
            floor_allowance: 0.0,
            finish: Default::default(),
            depth: 0.5,
            clearance: 5.0,
            stepdown: 0.5,
            stepover: 3.0,
            feed_rate: 500.0,
            spindle_rpm: 6000.0,
            approach: DVec3::Z,
            lead_in: LeadStrategy::Plunge,
            lead_out: LeadStrategy::None,
            islands: vec![hub],
            inner_void_mask: vec![],
            feature_bound_region: false,
            steps: false,
            facing_obstacle_polys: vec![],
            brep_path: None,
            plasma: None,
            threed_finish: None,
            face_floor_at_plane: false,
            geometry_snapshot: None,
            face_pattern: Default::default(),
            relief: None,
            face_rough_job: None,
            chamfer: Default::default(),
            thread: Default::default(),
            stock_solid: None,
            wrap: None,
        };
        // Legacy: empty mask → holes become keep-outs → many Safe-Z.
        let legacy = base.clone();
        let tp_legacy = generate(&legacy, ToolpathId(1)).expect("legacy");
        let n_legacy = count_safe_z_retracs(&tp_legacy, 10.0, 5.0);

        // New: all inners marked void → only hub keep-out.
        let mut modern = base;
        modern.inner_void_mask = vec![true; inners.len()];
        let tp_new = generate(&modern, ToolpathId(2)).expect("modern");
        let n_new = count_safe_z_retracs(&tp_new, 10.0, 5.0);

        assert!(
            n_new < n_legacy,
            "void mask must reduce Safe-Z hops: legacy={n_legacy} new={n_new}"
        );
        // Hub still avoided.
        for p in tp_new
            .points
            .iter()
            .filter(|p| p.motion == MotionType::Feed)
        {
            let d = (p.position.x.powi(2) + p.position.y.powi(2)).sqrt();
            assert!(d + 1e-6 >= 22.0 + 4.0 + 0.5, "feed inside hub");
        }
        let _ = fs::write(
            out_dir().join("safe_z/compare_legacy.md"),
            format!(
                "# Safe-Z compare\n\nlegacy_retracs≈{n_legacy}\nvoid_mask_retracs≈{n_new}\n\
                 reduction={}\n",
                n_legacy.saturating_sub(n_new)
            ),
        );
    }
}

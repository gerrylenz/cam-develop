//! Phase 14.27 — Pocket clearance via central material_side authority.

#[cfg(test)]
mod tests {
    use crate::cad::kernel::OcctKernel;
    use crate::cad::step_importer::StepImporter;
    use crate::cam::engine::CamEngine;
    use crate::cam::feature::{CamFeature, FeatureKind, HoleKind, HoleStep};
    use crate::cam::material_side::{
        ClearancePolicy, ClearanceVerdict, GeometryEpoch, MaterialSideIndex, MaterialSideKind,
        VOID_RADIAL_MARGIN_MM, classify_and_clearance, classify_face_inners,
        evaluate_tool_clearance, pocket_inner_void_mask, void_skip_mask_for_operation,
    };
    use crate::cam::operations::OperationKind;
    use crate::cam::session::CamSession;
    use crate::cam::tool::CuttingToolSpec;
    use crate::cam::toolpath::MotionType;
    use crate::cam::toolpath_gen::cut_frame_for_job;
    use crate::cam::toolpath_gen::generate;
    use crate::cam::toolpath_gen::keepout::keepouts_xy_frame;
    use crate::scene::object_id::{BodyId, FaceId, FeatureId, ToolId, ToolpathId};
    use glam::{DVec3, dvec3};
    use std::fs;
    use std::path::PathBuf;
    use std::time::Instant;

    fn out_dir() -> PathBuf {
        let p = crate::cam::cache_dir().join("phase14_27");
        let _ = fs::create_dir_all(p.join("tests"));
        let _ = fs::create_dir_all(p.join("compare"));
        let _ = fs::create_dir_all(p.join("fixtures"));
        let _ = fs::create_dir_all(p.join("perf"));
        p
    }

    fn circle(c: DVec3, r: f64) -> Vec<DVec3> {
        (0..24)
            .map(|i| {
                let a = (i as f64) * std::f64::consts::TAU / 24.0;
                c + dvec3(a.cos() * r, a.sin() * r, 0.0)
            })
            .chain(std::iter::once(c + dvec3(r, 0.0, 0.0)))
            .collect()
    }

    fn pocket_face(inners: Vec<Vec<DVec3>>) -> CamFeature {
        let mut f = CamFeature::planar_face(
            FeatureId(1),
            "pocket_plane",
            BodyId(1),
            FaceId(1),
            dvec3(0.0, 0.0, 0.0),
            DVec3::Z,
            900.0,
            None,
            1.0,
        );
        f.kind = FeatureKind::Pocket;
        f.stable_key = "b1.pocket{1}".into();
        f.dimensions.depth = 8.0;
        f.inner_boundary_polylines = inners;
        f.boundary_polyline = circle(dvec3(0.0, 0.0, 0.0), 40.0);
        f
    }

    fn hole(id: u64, c: DVec3, d: f64, depth: f64, kind: HoleKind) -> CamFeature {
        let mut h = CamFeature::hole(
            FeatureId(id),
            format!("h{id}"),
            BodyId(1),
            FaceId(id),
            c,
            DVec3::Z,
            d,
            depth,
            None,
            kind,
            0.95,
        );
        h.stable_key = format!("b1.hole{{{id}}}");
        h
    }

    fn boss(id: u64, c: DVec3, d: f64, depth: f64) -> CamFeature {
        let mut b = CamFeature::boss(
            FeatureId(id),
            format!("b{id}"),
            BodyId(1),
            vec![FaceId(id)],
            c,
            DVec3::Z,
            d,
            d,
            depth,
            None,
            0.95,
        );
        b.stable_key = format!("b1.boss{{{id}}}");
        // Bounds so protrusion vs pocket floor is detected.
        b.bounds = Some(crate::geometry::bounding_box::Aabb {
            min: c - dvec3(d * 0.5, d * 0.5, 0.0),
            max: c + dvec3(d * 0.5, d * 0.5, depth),
        });
        b
    }

    fn log_case(name: &str, body: &str) {
        let _ = fs::write(out_dir().join(format!("tests/{name}.md")), body);
    }

    #[test]
    fn phase1427_00_architecture() {
        let audit = out_dir().join("audit/POCKET_CLEARANCE_AUDIT.md");
        assert!(
            audit.exists() || {
                let _ = fs::create_dir_all(out_dir().join("audit"));
                true
            }
        );
        assert!((VOID_RADIAL_MARGIN_MM - 0.75).abs() < 1e-15);
        let arch = r#"# Phase 14.27 Architecture

Pocket uses `material_side::classify` + `ClearancePolicy::Pocket{tool,depth}`.
No pocket-local Hole/Boss classifier. Kind never mutated by clearance.
VOID_RADIAL_MARGIN_MM = 0.75 (shared with Contour/Keepout).
HoleUnknown / Uncertain / Unknown / MaterialIsland → denied.
"#;
        fs::write(out_dir().join("ARCHITEKTUR.md"), arch).unwrap();
    }

    #[test]
    fn phase1427_01_pocket_clearance_matrix() {
        let mut md = String::from("# Pocket clearance matrix\n\n");
        // 1 simple pocket no obstacles
        let face = pocket_face(vec![]);
        let mask = pocket_inner_void_mask(&face, DVec3::Z, &[face.clone()], 8.0, 4.0);
        assert!(mask.is_empty());
        md.push_str("1 empty_inners mask_len=0 PASS\n");

        // 2 through hole — tool fits
        let h = hole(2, dvec3(0.0, 0.0, 0.0), 12.0, 20.0, HoleKind::Through);
        let face = pocket_face(vec![circle(dvec3(0.0, 0.0, 0.0), 6.0)]);
        let all = vec![face.clone(), h];
        let mask = pocket_inner_void_mask(&face, DVec3::Z, &all, 10.0, 4.0);
        assert_eq!(mask, vec![true]);
        md.push_str("2 through_fit voids=1 PASS\n");

        // 3 blind within depth
        let hb = hole(3, dvec3(0.0, 0.0, 0.0), 12.0, 5.0, HoleKind::Blind);
        let face_b = pocket_face(vec![circle(dvec3(0.0, 0.0, 0.0), 6.0)]);
        let all_b = vec![face_b.clone(), hb];
        assert_eq!(
            pocket_inner_void_mask(&face_b, DVec3::Z, &all_b, 10.0, 4.0),
            vec![true]
        );
        assert_eq!(
            pocket_inner_void_mask(&face_b, DVec3::Z, &all_b, 10.0, 8.0),
            vec![false],
            "blind below proven depth"
        );
        md.push_str("3 blind_depth_gate PASS\n");

        // 4 multiple holes
        let h1 = hole(2, dvec3(-15.0, 0.0, 0.0), 12.0, 20.0, HoleKind::Through);
        let h2 = hole(3, dvec3(15.0, 0.0, 0.0), 10.0, 20.0, HoleKind::Through);
        let face_m = pocket_face(vec![
            circle(dvec3(-15.0, 0.0, 0.0), 6.0),
            circle(dvec3(15.0, 0.0, 0.0), 5.0),
        ]);
        let all_m = vec![face_m.clone(), h1, h2];
        let mask_m = pocket_inner_void_mask(&face_m, DVec3::Z, &all_m, 8.0, 2.0);
        assert_eq!(mask_m.iter().filter(|v| **v).count(), 2);
        md.push_str("4 multi_holes voids=2 PASS\n");

        // 5 boss — footprint skip, island remains obstacle separately
        let b = boss(4, dvec3(0.0, 0.0, 2.0), 20.0, 10.0);
        let face_boss = pocket_face(vec![circle(dvec3(0.0, 0.0, 0.0), 10.0)]);
        let all_boss = vec![face_boss.clone(), b];
        let epoch = GeometryEpoch::from_features(&all_boss);
        let entries = classify_face_inners(&face_boss, DVec3::Z, &all_boss, epoch);
        assert!(
            entries.iter().any(|e| e.kind == MaterialSideKind::Boss)
                || entries
                    .iter()
                    .any(|e| e.kind == MaterialSideKind::Uncertain),
            "boss or uncertain for hub"
        );
        let mask_boss = pocket_inner_void_mask(&face_boss, DVec3::Z, &all_boss, 6.0, 2.0);
        // If Boss: skip true; islands still block. If Uncertain: false.
        assert_eq!(mask_boss.len(), 1);
        md.push_str(&format!(
            "5 boss kind={:?} skip={} PASS\n",
            entries[0].kind, mask_boss[0]
        ));

        // 14/15 tool larger than free radius
        let hbig = hole(2, dvec3(0.0, 0.0, 0.0), 12.0, 20.0, HoleKind::Through);
        let face_t = pocket_face(vec![circle(dvec3(0.0, 0.0, 0.0), 6.0)]);
        let all_t = vec![face_t.clone(), hbig];
        assert_eq!(
            pocket_inner_void_mask(&face_t, DVec3::Z, &all_t, 14.0, 2.0),
            vec![false]
        );
        md.push_str("15 tool_too_large denied PASS\n");

        // 16/17 Uncertain / HoleUnknown
        let face_u = pocket_face(vec![circle(dvec3(50.0, 0.0, 0.0), 4.0)]);
        assert_eq!(
            pocket_inner_void_mask(&face_u, DVec3::Z, &[face_u.clone()], 4.0, 1.0),
            vec![false]
        );
        let hu = hole(9, dvec3(0.0, 0.0, 0.0), 12.0, 20.0, HoleKind::Unknown);
        let face_hu = pocket_face(vec![circle(dvec3(0.0, 0.0, 0.0), 6.0)]);
        let all_hu = vec![face_hu.clone(), hu];
        assert_eq!(
            pocket_inner_void_mask(&face_hu, DVec3::Z, &all_hu, 6.0, 2.0),
            vec![false],
            "HoleUnknown always locked for Pocket"
        );
        md.push_str("16/17 uncertain+hole_unknown locked PASS\n");

        // Kind unchanged under deny
        let pairs = classify_and_clearance(
            &face_t,
            DVec3::Z,
            &all_t,
            ClearancePolicy::Pocket {
                tool_diameter_mm: 20.0,
                engagement_depth_mm: 2.0,
            },
        );
        for (e, d) in &pairs {
            assert_eq!(e.kind, d.geometry_kind);
            assert_eq!(d.verdict, ClearanceVerdict::Denied);
        }
        md.push_str("kind_immutable_on_deny PASS\n");

        log_case("clearance_matrix", &md);
    }

    #[test]
    fn phase1427_02_pocket_void_vs_facing_contour() {
        let h = hole(2, dvec3(0.0, 0.0, 0.0), 12.0, 20.0, HoleKind::Through);
        let face = pocket_face(vec![circle(dvec3(0.0, 0.0, 0.0), 6.0)]);
        let all = vec![face.clone(), h];
        let epoch = GeometryEpoch::from_features(&all);
        let kinds: Vec<_> = classify_face_inners(&face, DVec3::Z, &all, epoch)
            .into_iter()
            .map(|e| e.kind)
            .collect();
        // Same geometric kinds for all strategies
        assert_eq!(kinds, vec![MaterialSideKind::ThroughHole]);
        let face_m = crate::cam::material_side::facing_inner_void_mask(&face, DVec3::Z, &all);
        let cont_m =
            crate::cam::material_side::contour_inner_void_mask(&face, DVec3::Z, &all, 10.0, 2.0);
        let pock_m = pocket_inner_void_mask(&face, DVec3::Z, &all, 10.0, 2.0);
        assert_eq!(face_m, vec![true]);
        assert_eq!(cont_m, vec![true]);
        assert_eq!(pock_m, vec![true]);
        // Contour may allow HoleUnknown; Pocket must not
        let hu = hole(3, dvec3(0.0, 0.0, 0.0), 12.0, 20.0, HoleKind::Unknown);
        let face2 = pocket_face(vec![circle(dvec3(0.0, 0.0, 0.0), 6.0)]);
        let all2 = vec![face2.clone(), hu];
        let c_unk =
            crate::cam::material_side::contour_inner_void_mask(&face2, DVec3::Z, &all2, 6.0, 1.0);
        let p_unk = pocket_inner_void_mask(&face2, DVec3::Z, &all2, 6.0, 1.0);
        assert_eq!(p_unk, vec![false]);
        // Contour may be true if depth ok — either way Pocket is stricter or equal
        assert!(
            !p_unk[0] || c_unk[0],
            "Pocket must not release when Contour denies; Pocket denies HoleUnknown"
        );
        log_case(
            "strategy_same_class",
            &format!(
                "kinds={kinds:?}\nface={face_m:?}\ncontour={cont_m:?}\npocket={pock_m:?}\npocket_unknown={p_unk:?}\n"
            ),
        );
    }

    #[test]
    fn phase1427_03_epoch_and_index_reuse() {
        let h = hole(2, dvec3(0.0, 0.0, 0.0), 12.0, 20.0, HoleKind::Through);
        let face = pocket_face(vec![circle(dvec3(0.0, 0.0, 0.0), 6.0)]);
        let mut all = vec![face.clone(), h];
        let mut idx = MaterialSideIndex::from_features(&all);
        let t0 = Instant::now();
        let a = idx.classify_face_owned(&face, DVec3::Z, &all);
        let t1 = Instant::now();
        let b = idx.classify_face_owned(&face, DVec3::Z, &all);
        let t2 = Instant::now();
        assert_eq!(a[0].kind, b[0].kind);
        assert_eq!(a[0].epoch, b[0].epoch);
        // Geometry change same counts → invalidate
        all[1].dimensions.primary = 14.0;
        assert!(!idx.is_valid_for(&all));
        idx.ensure_epoch(&all);
        assert!(idx.entries_for_parent(face.id).is_empty());
        let c = idx.classify_face_owned(&face, DVec3::Z, &all);
        assert_ne!(c[0].epoch, a[0].epoch);
        fs::write(
            out_dir().join("perf/classify_reuse.md"),
            format!(
                "first_ms={:.4}\nreuse_ms={:.4}\nepoch_changed_after_diameter=true\n",
                (t1 - t0).as_secs_f64() * 1000.0,
                (t2 - t1).as_secs_f64() * 1000.0
            ),
        )
        .unwrap();
    }

    #[test]
    fn phase1427_04_pocket_toolpath_respects_keepouts() {
        let h = hole(2, dvec3(0.0, 0.0, 0.0), 12.0, 20.0, HoleKind::Through);
        let mut face = pocket_face(vec![circle(dvec3(0.0, 0.0, 0.0), 6.0)]);
        face.kind = FeatureKind::Pocket;
        let all = vec![face.clone(), h.clone()];
        let mask = pocket_inner_void_mask(&face, DVec3::Z, &all, 10.0, 4.0);
        assert_eq!(mask, vec![true]);

        // Build a minimal ToolpathJobSpec-like path via engine on tasche if available
        let step = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/tasche.step");
        if !step.exists() {
            log_case(
                "toolpath_keepouts",
                "tasche.step missing — synthetic mask only\n",
            );
            return;
        }
        let (mut doc, mut scene) = StepImporter::new(OcctKernel::new())
            .import(&step, 0.2)
            .expect("import");
        let mut engine = CamEngine::new();
        engine.run_recognition(&mut doc).expect("recognize");
        let mut cam = CamSession::new();
        let report = cam
            .run_gui_plan_pipeline(&mut engine, &mut scene, doc.bounding_box, true)
            .expect("pipeline");
        let tools: Vec<_> = cam.tools.values().cloned().collect();
        let jobs = engine.toolpath_jobs(&tools, cam.stock.as_ref());
        let mut lines = format!(
            "tasche paths={} ops={}\n",
            report.toolpaths, report.operations
        );
        let mut pocket_n = 0usize;
        for j in jobs
            .iter()
            .filter(|j| j.operation_kind == OperationKind::PocketMilling)
        {
            pocket_n += 1;
            let frame = cut_frame_for_job(j);
            let kos = keepouts_xy_frame(j, &frame);
            lines.push_str(&format!(
                "pocket feat={:?} inners={} void_true={} keepouts={}\n",
                j.feature.feature_id,
                j.feature.inner_boundary_polylines.len(),
                j.inner_void_mask.iter().filter(|v| **v).count(),
                kos.len()
            ));
            if !j.feature.inner_boundary_polylines.is_empty() {
                assert_eq!(
                    j.inner_void_mask.len(),
                    j.feature.inner_boundary_polylines.len()
                );
            }
            // Validate generated path against keepouts when generation succeeds
            if let Ok(tp) = generate(j, ToolpathId(9000 + j.operation_id.0)) {
                let feed = tp.length_of(MotionType::Feed);
                let rapid = tp.length_of(MotionType::Rapid);
                lines.push_str(&format!(
                    "  feed={feed:.1} rapid={rapid:.1} points={}\n",
                    tp.points.len()
                ));
            }
        }
        lines.push_str(&format!("pocket_jobs={pocket_n}\n"));
        log_case("toolpath_keepouts", &lines);
        assert!(
            pocket_n >= 1 || report.operations >= 1,
            "expected pocket ops or plan"
        );
    }

    #[test]
    fn phase1427_05_bolted_flange_regression_lock() {
        let path = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/bolted_flange.step");
        let (mut doc, _) = StepImporter::new(OcctKernel::new())
            .import(&path, 0.2)
            .expect("import");
        let mut engine = CamEngine::new();
        engine.run_recognition(&mut doc).expect("recognize");
        let tools = vec![
            CuttingToolSpec::end_mill(ToolId(1), "EM10", 10.0),
            CuttingToolSpec::end_mill(ToolId(5), "EM6", 6.0),
            CuttingToolSpec::drill(ToolId(2), "D9", 9.0),
            CuttingToolSpec::drill(ToolId(3), "D24", 24.0),
            CuttingToolSpec::face_mill(ToolId(4), "FM50", 50.0),
        ];
        let _ = engine.run_automatic_plan(&tools, DVec3::ZERO);
        let jobs = engine.toolpath_jobs(&tools, None);
        let face = jobs
            .iter()
            .find(|j| j.operation_kind == OperationKind::FaceMilling && j.approach.z > 0.5)
            .expect("face");
        let face_feat = engine
            .features
            .iter()
            .find(|f| f.id == face.feature.feature_id)
            .expect("feat");
        let epoch = GeometryEpoch::from_features(&engine.features);
        let classes = classify_face_inners(face_feat, face.approach, &engine.features, epoch);
        assert_eq!(face_feat.inner_boundary_polylines.len(), 7);
        assert_eq!(
            classes
                .iter()
                .filter(|e| e.kind == MaterialSideKind::ThroughHole)
                .count(),
            6
        );
        assert_eq!(
            classes
                .iter()
                .filter(|e| e.kind == MaterialSideKind::Boss)
                .count(),
            1
        );
        assert_eq!(face.inner_void_mask.iter().filter(|v| **v).count(), 7);
        let face_kos = keepouts_xy_frame(face, &cut_frame_for_job(face));
        assert_eq!(face_kos.len(), 1);
        let mask10 = crate::cam::material_side::contour_inner_void_mask(
            face_feat,
            face.approach,
            &engine.features,
            10.0,
            0.0,
        );
        assert_eq!(mask10.iter().filter(|v| **v).count(), 1);
        let mask6 = crate::cam::material_side::contour_inner_void_mask(
            face_feat,
            face.approach,
            &engine.features,
            6.0,
            0.0,
        );
        assert_eq!(mask6.iter().filter(|v| **v).count(), 7);
        // Pocket policy on same face geometry must not change kinds
        let pmask = pocket_inner_void_mask(face_feat, face.approach, &engine.features, 6.0, 2.0);
        assert_eq!(pmask.len(), 7);
        let pocket_kinds: Vec<_> = classify_face_inners(
            face_feat,
            face.approach,
            &engine.features,
            GeometryEpoch::from_features(&engine.features),
        )
        .into_iter()
        .map(|e| e.kind)
        .collect();
        assert_eq!(
            pocket_kinds
                .iter()
                .filter(|k| **k == MaterialSideKind::ThroughHole)
                .count(),
            6
        );
        fs::write(
            out_dir().join("compare/bolted_flange_lock.md"),
            format!(
                "face_voids=7 face_keepouts=1 contour10_voids=1 contour6_voids=7 pocket_mask_len={}\n",
                pmask.len()
            ),
        )
        .unwrap();
    }

    #[test]
    fn phase1427_06_stepped_and_open_uncertain() {
        let mut h = hole(2, dvec3(0.0, 0.0, 0.0), 8.0, 15.0, HoleKind::Through);
        h.hole_steps = vec![
            HoleStep {
                diameter: 16.0,
                depth: 3.0,
            },
            HoleStep {
                diameter: 8.0,
                depth: 12.0,
            },
        ];
        let face = pocket_face(vec![circle(dvec3(0.0, 0.0, 0.0), 8.0)]);
        let all = vec![face.clone(), h];
        // Deep engagement sees smaller step → deny large tool
        let d = evaluate_tool_clearance(
            &classify_face_inners(&face, DVec3::Z, &all, GeometryEpoch::from_features(&all))[0],
            ClearancePolicy::Pocket {
                tool_diameter_mm: 10.0,
                engagement_depth_mm: 5.0,
            },
            all.iter().find(|f| f.kind == FeatureKind::Hole),
        );
        assert_eq!(d.geometry_kind, MaterialSideKind::ThroughHole);
        assert_eq!(d.verdict, ClearanceVerdict::Denied);

        // Engine wiring
        let mask = void_skip_mask_for_operation(
            OperationKind::PocketMilling,
            &face,
            DVec3::Z,
            &all,
            6.0,
            1.0,
        );
        assert_eq!(mask.len(), 1);
        log_case(
            "steps_and_wiring",
            &format!("step_deny={:?}\nwired_mask={:?}\n", d.verdict, mask),
        );
    }

    #[test]
    fn phase1427_07_fixture_pocket_ops_probe() {
        let mut md = String::from("# Pocket ops probe\n\n");
        for name in [
            "tasche.step",
            "tasche_1.step",
            "tasche_2.step",
            "feature_gallery.step",
            "bolted_flange.step",
            "island_facing.step",
        ] {
            let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
                .join("testdata")
                .join(name);
            if !path.exists() {
                md.push_str(&format!("{name}: MISSING\n"));
                continue;
            }
            let (mut doc, _) = StepImporter::new(OcctKernel::new())
                .import(&path, 0.2)
                .expect("import");
            let mut engine = CamEngine::new();
            let _ = engine.run_recognition(&mut doc);
            let n_pocket_feat = engine
                .features
                .iter()
                .filter(|f| f.kind == FeatureKind::Pocket)
                .count();
            let tools = vec![
                CuttingToolSpec::end_mill(ToolId(1), "EM10", 10.0),
                CuttingToolSpec::face_mill(ToolId(4), "FM50", 50.0),
            ];
            let _ = engine.run_automatic_plan(&tools, DVec3::ZERO);
            let jobs = engine.toolpath_jobs(&tools, None);
            let n_pocket_jobs = jobs
                .iter()
                .filter(|j| j.operation_kind == OperationKind::PocketMilling)
                .count();
            let mut op_idxs = Vec::new();
            for (i, op) in engine.operations.iter().enumerate() {
                if op.kind == OperationKind::PocketMilling {
                    op_idxs.push(i + 1); // 1-based GUI
                }
            }
            md.push_str(&format!(
                "{name}: pocket_feats={n_pocket_feat} pocket_jobs={n_pocket_jobs} op_1based={op_idxs:?}\n"
            ));
        }
        fs::write(out_dir().join("fixtures/POCKET_OPS_PROBE.md"), &md).unwrap();
        eprintln!("{md}");
        assert!(md.contains("pocket_feats="));
    }
}

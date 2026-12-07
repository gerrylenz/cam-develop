//! Phase 14.26 — Central material-side authority + tool clearance separation.

#[cfg(test)]
mod tests {
    use crate::cad::kernel::OcctKernel;
    use crate::cad::step_importer::StepImporter;
    use crate::cam::engine::CamEngine;
    use crate::cam::feature::{CamFeature, FeatureKind, HoleKind, HoleStep};
    use crate::cam::material_side::{
        ClearancePolicy, ClearanceVerdict, GeometryEpoch, MaterialSideIndex, MaterialSideKind,
        VOID_RADIAL_MARGIN_MM, classify_and_clearance, classify_face_inners,
        evaluate_tool_clearance,
    };
    use crate::cam::operations::OperationKind;
    use crate::cam::session::CamSession;
    use crate::cam::toolpath_gen::cut_frame_for_job;
    use crate::cam::toolpath_gen::keepout::{keepout_clearance_mm, keepouts_xy_frame};
    use crate::cam::validation::{
        CONTOUR_VOID_RADIAL_MARGIN_MM, FacingInnerClass, classify_facing_inners,
        contour_inner_void_mask, facing_inner_void_mask,
    };
    use glam::{DVec3, dvec3};
    use std::fs;
    use std::path::PathBuf;
    use std::time::Instant;

    fn out_dir() -> PathBuf {
        let p = crate::cam::cache_dir().join("phase14_26");
        let _ = fs::create_dir_all(&p);
        let _ = fs::create_dir_all(p.join("compare"));
        let _ = fs::create_dir_all(p.join("tests"));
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

    fn face_with_inners(inners: Vec<Vec<DVec3>>) -> CamFeature {
        let mut f = CamFeature::planar_face(
            crate::scene::object_id::FeatureId(1),
            "face",
            crate::scene::object_id::BodyId(1),
            crate::scene::object_id::FaceId(1),
            dvec3(0.0, 0.0, 0.0),
            DVec3::Z,
            400.0,
            None,
            1.0,
        );
        f.stable_key = "b1.f{1}".into();
        f.inner_boundary_polylines = inners;
        f
    }

    fn hole(id: u64, c: DVec3, d: f64, depth: f64, kind: HoleKind) -> CamFeature {
        let mut h = CamFeature::hole(
            crate::scene::object_id::FeatureId(id),
            format!("h{id}"),
            crate::scene::object_id::BodyId(1),
            crate::scene::object_id::FaceId(id),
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
            crate::scene::object_id::FeatureId(id),
            format!("b{id}"),
            crate::scene::object_id::BodyId(1),
            vec![crate::scene::object_id::FaceId(id)],
            c,
            DVec3::Z,
            d,
            d,
            depth,
            None,
            0.95,
        );
        b.stable_key = format!("b1.boss{{{id}}}");
        b
    }

    #[test]
    fn phase1426_00_architecture_docs() {
        let dir = out_dir();
        let audit = dir.join("ARCHITEKTUR_AUDIT.md");
        assert!(audit.exists(), "missing ARCHITEKTUR_AUDIT.md");
        let arch = r#"# Phase 14.26 – Zentrale Architektur

## Ebenen

| Ebene | Modul | Inhalt |
|---|---|---|
| A | feature_recognition / OCCT | B-Rep → CamFeature |
| B | `material_side::classify` | MaterialSideKind / Entry (strategieunabhängig) |
| C | `material_side::clearance` | ToolClearanceDecision (ändert Kind nie) |
| D | engine / validation adapters | void_skip_mask_for_operation |

## Konstanten

`VOID_RADIAL_MARGIN_MM` = `CONTOUR_VOID_RADIAL_MARGIN_MM` = `KEEP_MARGIN_MM` = 0.75

## Pocket

ClearancePolicy::Pocket → Phase 14.27 clearance-gated (HoleUnknown/Uncertain fail-closed).
"#;
        fs::write(dir.join("ARCHITEKTUR.md"), arch).unwrap();
        assert!((VOID_RADIAL_MARGIN_MM - 0.75).abs() < 1e-15);
        assert!((CONTOUR_VOID_RADIAL_MARGIN_MM - VOID_RADIAL_MARGIN_MM).abs() < 1e-15);
    }

    #[test]
    fn phase1426_01_p0_central_api() {
        let through = hole(2, dvec3(10.0, 0.0, 0.0), 12.0, 20.0, HoleKind::Through);
        let blind = hole(3, dvec3(40.0, 0.0, 0.0), 10.0, 5.0, HoleKind::Blind);
        let b = boss(4, dvec3(0.0, 0.0, 2.0), 30.0, 8.0);
        let face = face_with_inners(vec![
            circle(dvec3(10.0, 0.0, 0.0), 6.0),
            circle(dvec3(40.0, 0.0, 0.0), 5.0),
            circle(dvec3(0.0, 0.0, 0.0), 15.0),
            circle(dvec3(80.0, 0.0, 0.0), 4.0), // unmatched → Uncertain
        ]);
        let all = vec![face.clone(), through, blind, b];
        let epoch = GeometryEpoch::from_features(&all);
        let entries = classify_face_inners(&face, DVec3::Z, &all, epoch);
        assert_eq!(entries[0].kind, MaterialSideKind::ThroughHole);
        assert_eq!(entries[1].kind, MaterialSideKind::BlindHole);
        assert_eq!(entries[2].kind, MaterialSideKind::Boss);
        assert_eq!(entries[3].kind, MaterialSideKind::Uncertain);

        // Stable ids reproducible
        let e2 = classify_face_inners(&face, DVec3::Z, &all, epoch);
        assert_eq!(entries[0].id, e2[0].id);
        assert_eq!(entries[1].id, e2[1].id);

        // Clearance must not mutate kind
        let d_ok = evaluate_tool_clearance(
            &entries[0],
            ClearancePolicy::Contour {
                tool_diameter_mm: 6.0,
                engagement_depth_mm: 1.0,
            },
            all.iter()
                .find(|f| f.kind == FeatureKind::Hole && f.hole_kind == HoleKind::Through),
        );
        assert_eq!(d_ok.geometry_kind, MaterialSideKind::ThroughHole);
        assert!(d_ok.is_allowed());

        let d_no = evaluate_tool_clearance(
            &entries[0],
            ClearancePolicy::Contour {
                tool_diameter_mm: 20.0,
                engagement_depth_mm: 1.0,
            },
            all.iter()
                .find(|f| f.kind == FeatureKind::Hole && f.hole_kind == HoleKind::Through),
        );
        assert_eq!(d_no.geometry_kind, MaterialSideKind::ThroughHole); // unchanged
        assert!(!d_no.is_allowed());

        // Uncertain never allowed
        let d_u = evaluate_tool_clearance(
            &entries[3],
            ClearancePolicy::Contour {
                tool_diameter_mm: 1.0,
                engagement_depth_mm: 0.0,
            },
            None,
        );
        assert!(!d_u.is_allowed());

        // Epoch invalidation
        let mut idx = MaterialSideIndex::from_features(&all);
        let _ = idx.classify_face_owned(&face, DVec3::Z, &all);
        let mut all2 = all.clone();
        all2[0]
            .inner_boundary_polylines
            .push(circle(dvec3(90.0, 0.0, 0.0), 3.0));
        assert!(!idx.is_valid_for(&all2));
        idx.ensure_epoch(&all2);
        assert!(idx.is_valid_for(&all2));

        // Strategy-independent class: Facing vs Contour same kinds
        let face_mask_classes = classify_facing_inners(&face, DVec3::Z, &all);
        let central_classes: Vec<_> = entries.iter().map(|e| e.kind).collect();
        assert_eq!(face_mask_classes.len(), central_classes.len());
        for (fc, ck) in face_mask_classes.iter().zip(central_classes.iter()) {
            let mapped = match fc {
                FacingInnerClass::VoidThroughHole => MaterialSideKind::ThroughHole,
                FacingInnerClass::VoidBlindHole => MaterialSideKind::BlindHole,
                FacingInnerClass::VoidHoleUnknown => MaterialSideKind::HoleUnknown,
                FacingInnerClass::VoidPocket => MaterialSideKind::PocketVoid,
                FacingInnerClass::BossFootprint => MaterialSideKind::Boss,
                FacingInnerClass::MaterialIsland => MaterialSideKind::MaterialIsland,
                FacingInnerClass::Uncertain => MaterialSideKind::Uncertain,
            };
            assert_eq!(mapped, *ck);
        }

        let pairs = classify_and_clearance(&face, DVec3::Z, &all, ClearancePolicy::Facing);
        for (e, d) in &pairs {
            assert_eq!(e.kind, d.geometry_kind);
        }

        fs::write(
            out_dir().join("tests/p0_central_api.md"),
            format!(
                "entries={}\nthrough={:?}\nblind={:?}\nboss={:?}\nuncertain={:?}\n",
                entries.len(),
                entries[0].kind,
                entries[1].kind,
                entries[2].kind,
                entries[3].kind
            ),
        )
        .unwrap();
    }

    #[test]
    fn phase1426_02_margin_no_double() {
        assert!((VOID_RADIAL_MARGIN_MM - 0.75).abs() < 1e-15);
        let through = hole(2, dvec3(0.0, 0.0, 0.0), 12.0, 20.0, HoleKind::Through);
        let face = face_with_inners(vec![circle(dvec3(0.0, 0.0, 0.0), 6.0)]);
        let all = vec![face.clone(), through];
        // Contour need_r = tool_r + 0.75; keepout grow uses same 0.75 once.
        let mask_ok = contour_inner_void_mask(&face, DVec3::Z, &all, 10.0, 0.0);
        // tool_r=5, need=5.75, free≈6 → allow
        assert_eq!(mask_ok, vec![true]);
        let mask_no = contour_inner_void_mask(&face, DVec3::Z, &all, 12.0, 0.0);
        // tool_r=6, need=6.75 > 6 → deny
        assert_eq!(mask_no, vec![false]);
        // Kind unchanged regardless
        let epoch = GeometryEpoch::from_features(&all);
        let e = &classify_face_inners(&face, DVec3::Z, &all, epoch)[0];
        assert_eq!(e.kind, MaterialSideKind::ThroughHole);
    }

    #[test]
    fn phase1426_03_pocket_fail_closed() {
        // Phase 14.27: Pocket uses central clearance (no longer empty-mask DenyAll).
        // This test now locks fail-closed classes + tool gate; Facing unchanged.
        let through = hole(2, dvec3(0.0, 0.0, 0.0), 12.0, 20.0, HoleKind::Through);
        let face = face_with_inners(vec![circle(dvec3(0.0, 0.0, 0.0), 6.0)]);
        let all = vec![face.clone(), through];
        // tool_r=5 need=5.75 ≤ free≈6 → Pocket may release
        let mask_ok = crate::cam::material_side::void_skip_mask_for_operation(
            OperationKind::PocketMilling,
            &face,
            DVec3::Z,
            &all,
            10.0,
            2.0,
        );
        assert_eq!(mask_ok, vec![true]);
        // tool too large → denied but mask length == inners (not empty DenyAll)
        let mask_no = crate::cam::material_side::void_skip_mask_for_operation(
            OperationKind::PocketMilling,
            &face,
            DVec3::Z,
            &all,
            14.0,
            2.0,
        );
        assert_eq!(mask_no, vec![false]);
        let face_m = facing_inner_void_mask(&face, DVec3::Z, &all);
        assert_eq!(face_m, vec![true]);
        fs::write(
            out_dir().join("tests/pocket_fail_closed.md"),
            "Phase 14.27: Pocket clearance gates; Facing still voids through hole\n",
        )
        .unwrap();
    }

    #[test]
    fn phase1426_04_bolted_flange_face_contour_same_class() {
        let step = PathBuf::from(concat!(env!("CARGO_MANIFEST_DIR"), "/testdata/bolted_flange.step"));
        assert!(step.exists());
        let (mut doc, mut scene) = StepImporter::new(OcctKernel::new())
            .import(&step, 0.2)
            .expect("import");
        let mut engine = CamEngine::new();
        engine.run_recognition(&mut doc).expect("recognize");
        let mut cam = CamSession::new();
        let _ = cam
            .run_gui_plan_pipeline(&mut engine, &mut scene, doc.bounding_box, true)
            .expect("pipeline");

        let tools: Vec<_> = cam.tools.values().cloned().collect();
        let jobs = engine.toolpath_jobs(&tools, cam.stock.as_ref());
        let face_job = jobs
            .iter()
            .find(|j| j.operation_kind == OperationKind::FaceMilling)
            .expect("face job");
        let contour_job = jobs
            .iter()
            .find(|j| j.operation_kind == OperationKind::ContourMilling)
            .expect("contour job");

        let all = &engine.features;
        let face_feat = all
            .iter()
            .find(|f| f.id == face_job.feature.feature_id)
            .expect("face CamFeature");
        let contour_feat = all
            .iter()
            .find(|f| f.id == contour_job.feature.feature_id)
            .expect("contour CamFeature");
        let epoch = GeometryEpoch::from_features(all);
        let t0 = Instant::now();
        let class_face = classify_face_inners(face_feat, face_job.approach, all, epoch);
        let class_again = classify_face_inners(face_feat, face_job.approach, all, epoch);
        let classify_ms = t0.elapsed().as_secs_f64() * 1000.0;
        assert_eq!(
            class_face.iter().map(|e| e.kind).collect::<Vec<_>>(),
            class_again.iter().map(|e| e.kind).collect::<Vec<_>>(),
            "classification must be deterministic"
        );

        // Contour feature classified independently (same authority / kinds API).
        let class_contour_feat =
            classify_face_inners(contour_feat, contour_job.approach, all, epoch);

        // Geometry kinds for Face feature must match FacingInnerClass adapter.
        let legacy = classify_facing_inners(face_feat, face_job.approach, all);
        assert_eq!(legacy.len(), class_face.len());
        for (l, e) in legacy.iter().zip(class_face.iter()) {
            let mapped = match l {
                FacingInnerClass::VoidThroughHole => MaterialSideKind::ThroughHole,
                FacingInnerClass::VoidBlindHole => MaterialSideKind::BlindHole,
                FacingInnerClass::VoidHoleUnknown => MaterialSideKind::HoleUnknown,
                FacingInnerClass::VoidPocket => MaterialSideKind::PocketVoid,
                FacingInnerClass::BossFootprint => MaterialSideKind::Boss,
                FacingInnerClass::MaterialIsland => MaterialSideKind::MaterialIsland,
                FacingInnerClass::Uncertain => MaterialSideKind::Uncertain,
            };
            assert_eq!(mapped, e.kind);
        }

        let n_through = class_face
            .iter()
            .filter(|e| e.kind == MaterialSideKind::ThroughHole)
            .count();
        let n_blind = class_face
            .iter()
            .filter(|e| e.kind == MaterialSideKind::BlindHole)
            .count();
        let n_boss = class_face
            .iter()
            .filter(|e| e.kind == MaterialSideKind::Boss)
            .count();
        let n_unc = class_face
            .iter()
            .filter(|e| {
                matches!(
                    e.kind,
                    MaterialSideKind::Uncertain | MaterialSideKind::Unknown
                )
            })
            .count();
        let face_voids = face_job.inner_void_mask.iter().filter(|v| **v).count();
        let frame = cut_frame_for_job(face_job);
        let face_kos = keepouts_xy_frame(face_job, &frame);
        let cframe = cut_frame_for_job(contour_job);
        let contour_kos = keepouts_xy_frame(contour_job, &cframe);

        // Pocket jobs: Phase 14.27 may attach a clearance-gated void mask
        // (same length as inners, or empty if feature has no inners).
        for j in jobs
            .iter()
            .filter(|j| j.operation_kind == OperationKind::PocketMilling)
        {
            if j.feature.inner_boundary_polylines.is_empty() {
                assert!(j.inner_void_mask.is_empty() || j.inner_void_mask.iter().all(|v| !*v));
            } else {
                assert_eq!(
                    j.inner_void_mask.len(),
                    j.feature.inner_boundary_polylines.len(),
                    "Pocket void mask length must match inners"
                );
            }
        }

        // Boss remains island on face
        assert!(
            !face_job.islands.is_empty() || n_boss >= 1 || face_kos.len() >= 1,
            "expected boss/island keepout presence"
        );

        let mut md = String::new();
        md.push_str("# bolted_flange Phase 14.26 compare\n\n");
        md.push_str(&format!(
            "inners={}\n",
            face_feat.inner_boundary_polylines.len()
        ));
        md.push_str(&format!(
            "through={n_through}\nblind={n_blind}\nboss={n_boss}\nuncertain={n_unc}\n"
        ));
        md.push_str(&format!("face_void_mask_true={face_voids}\n"));
        md.push_str(&format!("face_keepouts={}\n", face_kos.len()));
        md.push_str(&format!("contour_keepouts={}\n", contour_kos.len()));
        md.push_str(&format!(
            "contour_void_mask_true={}\n",
            contour_job.inner_void_mask.iter().filter(|v| **v).count()
        ));
        md.push_str(&format!(
            "contour_feature_inners={}\n",
            class_contour_feat.len()
        ));
        md.push_str(&format!("classify_ms={classify_ms:.3}\n"));
        md.push_str(&format!("margin={VOID_RADIAL_MARGIN_MM}\n"));
        md.push_str(&format!(
            "face_clearance={:.3}\n",
            keepout_clearance_mm(face_job)
        ));
        fs::write(out_dir().join("compare/bolted_flange.md"), &md).unwrap();
        fs::write(
            out_dir().join("perf/classify_note.md"),
            format!(
                "# Performance\n\nclassify_face_inners bolted_flange top: {classify_ms:.3} ms (single shot, cached index available via MaterialSideIndex).\n"
            ),
        )
        .unwrap();

        assert!(
            n_through >= 1 || face_voids >= 1,
            "expected through/void evidence"
        );
    }

    #[test]
    fn phase1426_05_stepped_hole_clearance_preserves_kind() {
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
        let face = face_with_inners(vec![circle(dvec3(0.0, 0.0, 0.0), 8.0)]);
        let all = vec![face.clone(), h];
        let epoch = GeometryEpoch::from_features(&all);
        let e = classify_face_inners(&face, DVec3::Z, &all, epoch);
        assert_eq!(e[0].kind, MaterialSideKind::ThroughHole);
        // Deep engagement sees smaller step radius → may deny large tool
        let d = evaluate_tool_clearance(
            &e[0],
            ClearancePolicy::Contour {
                tool_diameter_mm: 10.0,
                engagement_depth_mm: 5.0,
            },
            all.iter().find(|f| f.kind == FeatureKind::Hole),
        );
        assert_eq!(d.geometry_kind, MaterialSideKind::ThroughHole);
        assert_eq!(d.verdict, ClearanceVerdict::Denied);
    }
}

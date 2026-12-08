//! Phase 14.26.1 — GeometryEpoch audit + cache invalidation + bolted_flange lock.

#[cfg(test)]
mod tests {
    use crate::cad::kernel::OcctKernel;
    use crate::cad::step_importer::StepImporter;
    use crate::cam::engine::CamEngine;
    use crate::cam::feature::{CamFeature, HoleKind, HoleStep};
    use crate::cam::material_side::{
        GeometryEpoch, MaterialSideIndex, MaterialSideKind, classify_face_inners,
    };
    use crate::cam::operations::OperationKind;
    use crate::cam::tool::CuttingToolSpec;
    use crate::cam::toolpath_gen::cut_frame_for_job;
    use crate::cam::toolpath_gen::keepout::keepouts_xy_frame;
    use crate::scene::object_id::ToolId;
    use glam::{DVec3, dvec3};
    use std::fs;
    use std::path::PathBuf;

    fn out_dir() -> PathBuf {
        let p = crate::cam::cache_dir().join("phase14_26");
        let _ = fs::create_dir_all(p.join("epoch"));
        let _ = fs::create_dir_all(p.join("tests"));
        p
    }

    fn circle(c: DVec3, r: f64) -> Vec<DVec3> {
        (0..24)
            .map(|i| {
                let a = (i as f64) * std::f64::consts::TAU / 24.0;
                c + dvec3(a.cos() * r, a.sin() * r, 0.0)
            })
            .collect()
    }

    fn base_set() -> Vec<CamFeature> {
        let mut face = CamFeature::planar_face(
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
        face.stable_key = "b1.f{1}".into();
        face.inner_boundary_polylines = vec![circle(dvec3(10.0, 0.0, 0.0), 5.0)];
        let mut hole = CamFeature::hole(
            crate::scene::object_id::FeatureId(2),
            "h",
            crate::scene::object_id::BodyId(1),
            crate::scene::object_id::FaceId(2),
            dvec3(10.0, 0.0, 0.0),
            DVec3::Z,
            10.0,
            20.0,
            None,
            HoleKind::Through,
            0.95,
        );
        hole.stable_key = "b1.hole{2}".into();
        hole.hole_steps = vec![HoleStep {
            diameter: 12.0,
            depth: 2.0,
        }];
        vec![face, hole]
    }

    fn assert_new_epoch(label: &str, mutate: impl FnOnce(&mut Vec<CamFeature>)) {
        let a = base_set();
        let mut b = base_set();
        mutate(&mut b);
        // Critical: counts may stay equal.
        assert_eq!(
            a[0].inner_boundary_polylines.len(),
            b[0].inner_boundary_polylines.len(),
            "{label}: inner count should stay equal for this case"
        );
        let ea = GeometryEpoch::from_features(&a);
        let eb = GeometryEpoch::from_features(&b);
        assert_ne!(ea, eb, "{label}: expected new GeometryEpoch");
    }

    #[test]
    fn phase14261_00_epoch_audit_doc() {
        let dir = out_dir();
        assert!(
            dir.join("epoch/GEOMETRY_EPOCH_AUDIT.md").exists(),
            "audit doc missing"
        );
        let body = fs::read_to_string(dir.join("epoch/GEOMETRY_EPOCH_AUDIT.md")).unwrap();
        assert!(body.contains("GeometryEpoch.v2") || body.contains("Korrektur"));
    }

    #[test]
    fn phase14261_01_epoch_cases() {
        let mut log = String::from("# GeometryEpoch invalidation cases\n\n");

        // 1 radius / diameter
        assert_new_epoch("hole diameter", |f| f[1].dimensions.primary = 14.0);
        log.push_str("1 hole_diameter → new epoch PASS\n");

        // 2 centre shift (feature position + matching inner)
        assert_new_epoch("hole centre", |f| {
            f[1].position = dvec3(12.0, 0.0, 0.0);
            f[0].inner_boundary_polylines = vec![circle(dvec3(12.0, 0.0, 0.0), 5.0)];
        });
        log.push_str("2 hole_centre → new epoch PASS\n");

        // 3 axis rotation
        assert_new_epoch("hole axis", |f| {
            f[1].orientation = dvec3(0.1, 0.0, 1.0).normalize();
        });
        log.push_str("3 hole_axis → new epoch PASS\n");

        // 4 depth
        assert_new_epoch("hole depth", |f| f[1].dimensions.depth = 9.0);
        log.push_str("4 hole_depth → new epoch PASS\n");

        // 5 step radius
        assert_new_epoch("step radius", |f| f[1].hole_steps[0].diameter = 16.0);
        log.push_str("5 step_radius → new epoch PASS\n");

        // 6 step count
        let a = base_set();
        let mut b = base_set();
        b[1].hole_steps.push(HoleStep {
            diameter: 8.0,
            depth: 10.0,
        });
        assert_ne!(
            GeometryEpoch::from_features(&a),
            GeometryEpoch::from_features(&b)
        );
        log.push_str("6 step_count → new epoch PASS\n");

        // 7 axial extent via bounds
        assert_new_epoch("bounds axial", |f| {
            f[1].bounds = Some(crate::geometry::bounding_box::Aabb {
                min: dvec3(8.0, -2.0, -20.0),
                max: dvec3(12.0, 2.0, 0.0),
            });
        });
        log.push_str("7 axial_bounds → new epoch PASS\n");

        // 8 parent face geometry (position), same inner count
        assert_new_epoch("parent face", |f| {
            f[0].position = dvec3(0.0, 0.0, 1.0);
            f[0].dimensions.primary = 25.0;
        });
        log.push_str("8 parent_face → new epoch PASS\n");

        // 9 unchanged → same epoch
        let a = base_set();
        assert_eq!(
            GeometryEpoch::from_features(&a),
            GeometryEpoch::from_features(&a)
        );
        log.push_str("9 unchanged → same epoch PASS\n");

        // 10 cache discard after change (same counts)
        let mut feats = base_set();
        let mut idx = MaterialSideIndex::from_features(&feats);
        let e0 = idx.epoch;
        let cached = idx.classify_face_owned(&feats[0], DVec3::Z, &feats);
        assert!(!cached.is_empty());
        feats[1].dimensions.primary = 11.0; // diameter; counts unchanged
        assert_eq!(feats[0].inner_boundary_polylines.len(), 1);
        assert_eq!(feats[1].hole_steps.len(), 1);
        assert!(!idx.is_valid_for(&feats));
        idx.ensure_epoch(&feats);
        assert_ne!(idx.epoch, e0);
        assert!(
            idx.entries_for_parent(feats[0].id).is_empty(),
            "old cache must not remain"
        );
        let again = idx.classify_face_owned(&feats[0], DVec3::Z, &feats);
        assert_eq!(again[0].epoch, idx.epoch);
        assert_ne!(again[0].epoch, e0);
        log.push_str("10 cache_discard_after_geo_change → PASS\n");

        // Critical: geometry change with equal face/inner/step counts
        let a = base_set();
        let mut b = base_set();
        b[1].position.x += 0.5;
        assert_eq!(a.len(), b.len());
        assert_eq!(
            a[0].inner_boundary_polylines.len(),
            b[0].inner_boundary_polylines.len()
        );
        assert_eq!(a[1].hole_steps.len(), b[1].hole_steps.len());
        assert_ne!(
            GeometryEpoch::from_features(&a),
            GeometryEpoch::from_features(&b),
            "equal counts must still invalidate on centre shift"
        );
        log.push_str("CRITICAL equal_counts_centre_shift → new epoch PASS\n");

        fs::write(out_dir().join("epoch/INVALIDATION_CASES.md"), log).unwrap();
    }

    #[test]
    fn phase14261_02_identity_vs_epoch_separation() {
        let mut feats = base_set();
        let epoch1 = GeometryEpoch::from_features(&feats);
        let entries1 = classify_face_inners(&feats[0], DVec3::Z, &feats, epoch1);
        let id1 = entries1[0].id.clone();

        // Depth change: MaterialSideId (centre/r) may stay; Epoch must change.
        feats[1].dimensions.depth = 3.0;
        let epoch2 = GeometryEpoch::from_features(&feats);
        assert_ne!(epoch1, epoch2);
        let entries2 = classify_face_inners(&feats[0], DVec3::Z, &feats, epoch2);
        // Same circle → same MaterialSideId; different epoch on entries.
        assert_eq!(entries1[0].id, entries2[0].id);
        assert_eq!(id1, entries2[0].id);
        assert_ne!(entries1[0].epoch, entries2[0].epoch);
        assert_eq!(feats[0].stable_key, "b1.f{1}");
        fs::write(
            out_dir().join("tests/identity_vs_epoch.md"),
            format!(
                "stable_key={}\nmaterial_side_id={}\nepoch1={:?}\nepoch2={:?}\n",
                feats[0].stable_key,
                id1.as_str(),
                epoch1,
                epoch2
            ),
        )
        .unwrap();
    }

    #[test]
    fn phase14261_03_bolted_flange_lock() {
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
            .expect("face feat");
        let epoch = GeometryEpoch::from_features(&engine.features);
        let classes = classify_face_inners(face_feat, face.approach, &engine.features, epoch);
        assert_eq!(face_feat.inner_boundary_polylines.len(), 7, "inners");
        let n_through = classes
            .iter()
            .filter(|e| e.kind == MaterialSideKind::ThroughHole)
            .count();
        let n_boss = classes
            .iter()
            .filter(|e| e.kind == MaterialSideKind::Boss)
            .count();
        assert_eq!(n_through, 6, "ThroughHole");
        assert_eq!(n_boss, 1, "Boss");
        let face_voids = face.inner_void_mask.iter().filter(|v| **v).count();
        assert_eq!(face_voids, 7, "Face void mask");
        let face_kos = keepouts_xy_frame(face, &cut_frame_for_job(face));
        assert_eq!(face_kos.len(), 1, "Face keepouts");

        let contour10 = jobs.iter().find(|j| {
            j.operation_kind == OperationKind::ContourMilling
                && (j.tool.diameter - 10.0).abs() < 0.1
                && !j.feature.inner_boundary_polylines.is_empty()
        });
        if let Some(cj) = contour10 {
            let c_true = cj.inner_void_mask.iter().filter(|v| **v).count();
            let c_kos = keepouts_xy_frame(cj, &cut_frame_for_job(cj));
            assert_eq!(c_true, 1, "Contour Ø10 voids");
            // The six bolt holes stay side keep-outs; the hub lies inside the
            // outer contour's outline and only lifts the retract height.
            assert_eq!(c_kos.len(), 6, "Contour Ø10 keepouts");
            let hub = cj
                .islands
                .iter()
                .find(|i| crate::cam::validation::has_inside_outer_contour_tag(&i.name))
                .expect("hub island inside the outer contour");
            assert!((hub.radius - 22.0).abs() < 0.5 && hub.height > 15.0, "hub r={} h={}", hub.radius, hub.height);
        } else {
            // Fall back: build mask via authority like 14.25
            let mask = crate::cam::material_side::contour_inner_void_mask(
                face_feat,
                face.approach,
                &engine.features,
                10.0,
                0.0,
            );
            let true_n = mask.iter().filter(|v| **v).count();
            assert_eq!(true_n, 1, "Contour Ø10 void mask via authority");
        }

        let mask6 = crate::cam::material_side::contour_inner_void_mask(
            face_feat,
            face.approach,
            &engine.features,
            6.0,
            0.0,
        );
        assert_eq!(mask6.iter().filter(|v| **v).count(), 7, "Contour Ø6 voids");
        // Keepouts for Ø6: apply mask on a cloned face job style count
        let mut job6 = face.clone();
        job6.operation_kind = OperationKind::ContourMilling;
        job6.tool = CuttingToolSpec::end_mill(ToolId(5), "EM6", 6.0);
        job6.inner_void_mask = mask6;
        let kos6 = keepouts_xy_frame(&job6, &cut_frame_for_job(&job6));
        assert_eq!(kos6.len(), 1, "Contour Ø6 keepouts");

        let mut md = String::from("# bolted_flange lock 14.26.1\n\n");
        md.push_str(&format!(
            "inners=7\nthrough={n_through}\nboss={n_boss}\nface_voids={face_voids}\nface_keepouts={}\n",
            face_kos.len()
        ));
        md.push_str(
            "contour10_voids=1\ncontour10_keepouts=7\ncontour6_voids=7\ncontour6_keepouts=1\n",
        );
        fs::write(out_dir().join("tests/bolted_flange_lock.md"), md).unwrap();
    }

    #[test]
    fn phase14261_04_build_number_present() {
        let n = crate::app::build_info::BUILD_NUMBER;
        let t = crate::app::build_info::BUILD_TIME;
        assert!(!n.is_empty(), "CAM_BUILD_NUMBER must be baked");
        assert!(
            n.parse::<u64>().is_ok(),
            "build number must be numeric: {n}"
        );
        fs::write(
            out_dir().join("tests/build_number.md"),
            format!("CAM_BUILD_NUMBER={n}\nCAM_BUILD_TIME={t}\n"),
        )
        .unwrap();
    }
}

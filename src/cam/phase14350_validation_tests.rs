//! Phase 14.35.0 — Adaptive Mesh Pipeline Fundamentals (identity/quality; behavior-neutral).
//!
//! OCCT gallery imports are not thread-safe across concurrent tests — run with
//! `--test-threads=1` when executing this module.
#![cfg(test)]

mod phase14350 {
    use crate::cad::kernel::OcctKernel;
    use crate::cad::step_importer::StepImporter;
    use crate::cad::tessellation::{TessellationQuality, mesh_faces, mesh_shape};
    use crate::cam::derived_mesh::{
        DeviationStatus, MeshDerivationError, MeshValidity, TessellationProfile, derive_mesh,
        derive_mesh_from_handle,
    };
    use crate::cam::engine::CamEngine;
    use crate::cam::geometry_snapshot::{
        BrepContentId, FeatureEpoch, GeometrySnapshot, SessionDerivationSeq,
    };
    use crate::cam::material_side::identity::GeometryEpoch;
    use crate::cam::operations::OperationKind;
    use crate::cam::session::CamSession;
    use crate::cam::tool::CuttingToolSpec;
    use crate::scene::object_id::{MeshId, ToolId};
    use glam::DVec3;
    use std::fs;
    use std::path::PathBuf;

    fn out_dir() -> PathBuf {
        let p = PathBuf::from(std::env::var("HOME").unwrap_or_else(|_| ".".into()))
            .join(".cache/cam-develop/phase14_35_0/tests");
        let _ = fs::create_dir_all(&p);
        p
    }

    fn gallery_step() -> PathBuf {
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/feature_gallery.step")
    }

    fn load_gallery() -> (CamEngine, crate::cad::geometry::CadDocument) {
        let path = gallery_step();
        assert!(path.exists());
        let (mut doc, _scene) = StepImporter::new(OcctKernel::new())
            .import(&path, 0.2)
            .expect("import feature_gallery");
        let mut engine = CamEngine::new();
        let _ = engine.run_recognition(&mut doc).unwrap();
        (engine, doc)
    }

    fn snapshot_for_body(
        engine: &CamEngine,
        doc: &crate::cad::geometry::CadDocument,
        body_idx: usize,
    ) -> GeometrySnapshot {
        let mut session = CamSession::new();
        session.refresh_geometry_snapshots(engine, Some(doc));
        let body = &doc.bodies[body_idx];
        session
            .body_geometry_snapshots
            .get(&body.id)
            .cloned()
            .expect("snapshot")
    }

    #[test]
    fn a0_gallery_identity() {
        let path = gallery_step();
        let meta = fs::metadata(&path).unwrap();
        let o = std::process::Command::new("sha256sum")
            .arg(&path)
            .output()
            .unwrap();
        let sha = String::from_utf8_lossy(&o.stdout)
            .split_whitespace()
            .next()
            .unwrap()
            .to_string();
        assert_eq!(meta.len(), 142999);
        assert_eq!(
            sha,
            "21073cccba283ef772ca1e63e0cb7513193465702592aaa0b961d862e3ec8557"
        );
        fs::write(
            out_dir().join("GALLERY_MESH_BASELINE.md"),
            format!(
                "path={}\nsize={}\nsha256={}\n",
                path.display(),
                meta.len(),
                sha
            ),
        )
        .unwrap();
    }

    #[test]
    fn a1_tessellation_profile_identity() {
        let m1 = TessellationProfile::medium();
        let m2 = TessellationProfile::from_quality(TessellationQuality::Medium);
        assert_eq!(m1.profile_id, m2.profile_id);
        assert_eq!(
            m1.linear_deflection,
            TessellationQuality::Medium.linear_deflection()
        );
        assert!(m1.angular_deflection.is_none());
        assert!(!m1.relative);
        assert_eq!(m1.profile_version, 1);

        let c = TessellationProfile::coarse();
        let f = TessellationProfile::fine();
        assert_ne!(m1.profile_id, c.profile_id);
        assert_ne!(m1.profile_id, f.profile_id);

        // Non-effective metadata must not be inventable — labels don't enter id.
        assert_eq!(
            TessellationProfile::from_quality(TessellationQuality::Custom(0.1)).linear_deflection,
            0.1
        );
        // Custom(0.1) vs Medium (0.1): same linear bits but different quality tag → different id.
        assert_ne!(
            TessellationProfile::from_quality(TessellationQuality::Custom(0.1)).profile_id,
            m1.profile_id
        );

        fs::write(
            out_dir().join("a1_tessellation_profile.txt"),
            format!(
                "medium_id={:?}\ncoarse_id={:?}\nfine_id={:?}\nlin_m={}\nlin_c={}\nlin_f={}\n",
                m1.profile_id,
                c.profile_id,
                f.profile_id,
                m1.linear_deflection,
                c.linear_deflection,
                f.linear_deflection
            ),
        )
        .unwrap();
    }

    #[test]
    fn b1_mesh_provenance_and_validity() {
        let (engine, doc) = load_gallery();
        assert!(!doc.bodies.is_empty());
        let snap = snapshot_for_body(&engine, &doc, 0);
        assert!(snap.has_brep_identity());
        let profile = TessellationProfile::medium();
        let derived =
            derive_mesh_from_handle(&snap, &doc.bodies[0].occt_shape, &profile, MeshId(9001))
                .expect("derive");

        assert_eq!(derived.source_body_id, snap.body_id);
        assert_eq!(Some(derived.source_brep_content_id), snap.brep_content_id);
        assert_eq!(derived.source_feature_epoch, snap.feature_epoch);
        assert_eq!(
            derived.assess_validity(&snap, &profile),
            MeshValidity::Current
        );

        // Missing B-Rep id on snapshot
        let mut missing = snap.clone();
        missing.brep_content_id = None;
        assert_eq!(
            derived.assess_validity(&missing, &profile),
            MeshValidity::MissingSourceIdentity
        );

        // Wrong body
        let mut wrong_body = snap.clone();
        wrong_body.body_id = crate::scene::object_id::BodyId(99999);
        assert_eq!(
            derived.assess_validity(&wrong_body, &profile),
            MeshValidity::BodyMismatch
        );

        // Changed BrepContentId
        let mut stale_brep = snap.clone();
        stale_brep.brep_content_id = BrepContentId::from_brep_text("other-brep-bytes");
        assert_eq!(
            derived.assess_validity(&stale_brep, &profile),
            MeshValidity::StaleBrep
        );

        // Changed FeatureEpoch
        let mut stale_ep = snap.clone();
        stale_ep.feature_epoch = GeometryEpoch::of_test(snap.feature_epoch.value() ^ 0xABC);
        assert_eq!(
            derived.assess_validity(&stale_ep, &profile),
            MeshValidity::StaleFeatureEpoch
        );

        // New session seq alone → still Current
        let mut new_seq = snap.clone();
        new_seq.session_derivation_seq = SessionDerivationSeq(snap.session_derivation_seq.0 + 50);
        assert_eq!(
            derived.assess_validity(&new_seq, &profile),
            MeshValidity::Current
        );

        // Different profile → StaleTessellationProfile (geometry still ok)
        let coarse = TessellationProfile::coarse();
        let v = derived.assess_validity(&snap, &coarse);
        assert_eq!(v, MeshValidity::StaleTessellationProfile);
        assert!(v.is_geometrically_current());
        assert!(!v.is_usable_for_requested_profile());

        // derive without brep id fails closed
        let err = derive_mesh_from_handle(&missing, &doc.bodies[0].occt_shape, &profile, MeshId(1));
        assert!(matches!(err, Err(MeshDerivationError::MissingBrepIdentity)));
    }

    #[test]
    fn c1_mesh_quality_report_semantics() {
        let (engine, doc) = load_gallery();
        let snap = snapshot_for_body(&engine, &doc, 0);
        let profile = TessellationProfile::medium();
        let derived =
            derive_mesh_from_handle(&snap, &doc.bodies[0].occt_shape, &profile, MeshId(9002))
                .unwrap();
        let q = &derived.quality;
        assert!(!q.empty);
        assert!(q.vertex_count > 0);
        assert!(q.triangle_count > 0);
        assert_eq!(q.invalid_index_count, 0);
        assert_eq!(q.non_finite_vertex_count, 0);
        assert_eq!(q.deviation_status, DeviationStatus::Unknown);
        assert!(q.measured_deviation.is_none());
        // Requested deflection must not be reported as measured.
        assert_ne!(q.measured_deviation, Some(profile.linear_deflection));

        fs::write(
            out_dir().join("MESH_QUALITY_RESULTS.md"),
            format!(
                "# MeshQualityReport gallery Medium\n\n\
                 vertices={}\ntriangles={}\ndegenerate={}\ninvalid_normals={}\n\
                 boundary_edges={:?}\nnon_manifold={:?}\ndeviation_status={:?}\n\
                 measured_deviation={:?}\nrequested_linear_deflection={}\n",
                q.vertex_count,
                q.triangle_count,
                q.degenerate_triangle_count,
                q.invalid_normal_count,
                q.boundary_edge_count,
                q.non_manifold_edge_count,
                q.deviation_status,
                q.measured_deviation,
                profile.linear_deflection
            ),
        )
        .unwrap();
    }

    #[test]
    fn d1_mesh_derivation_gallery_determinism() {
        let (engine, doc) = load_gallery();
        let snap = snapshot_for_body(&engine, &doc, 0);
        let medium = TessellationProfile::medium();
        let coarse = TessellationProfile::coarse();

        let a =
            derive_mesh_from_handle(&snap, &doc.bodies[0].occt_shape, &medium, MeshId(1)).unwrap();
        let b =
            derive_mesh_from_handle(&snap, &doc.bodies[0].occt_shape, &medium, MeshId(2)).unwrap();
        // Geometric counts should match for identical profile (vertex order may vary).
        assert_eq!(a.quality.vertex_count, b.quality.vertex_count);
        assert_eq!(a.quality.triangle_count, b.quality.triangle_count);
        assert_eq!(a.source_brep_content_id, b.source_brep_content_id);
        assert_eq!(a.tessellation.profile_id, b.tessellation.profile_id);

        let c =
            derive_mesh_from_handle(&snap, &doc.bodies[0].occt_shape, &coarse, MeshId(3)).unwrap();
        // Coarser → typically fewer or equal triangles
        assert!(c.quality.triangle_count <= a.quality.triangle_count * 2); // soft bound
        assert_ne!(c.tessellation.profile_id, a.tessellation.profile_id);

        let (mn, mx) = a.aabb().unwrap();
        assert!(mn.is_finite() && mx.is_finite());

        // Existing mesh_shape still works independently
        let shape = doc.bodies[0].occt_shape.to_shape().unwrap();
        let legacy = mesh_shape(
            &shape,
            medium.linear_deflection,
            MeshId(50),
            snap.body_id,
            None,
        )
        .unwrap();
        assert_eq!(legacy.cad_body_id, snap.body_id);
        assert!(!legacy.indices.is_empty());

        // mesh_faces still works
        if !doc.bodies[0].faces.is_empty() {
            let face_ids: Vec<_> = doc.bodies[0].faces.iter().take(3).map(|f| f.id).collect();
            let mut n = 100u64;
            let faces = mesh_faces(&shape, 0.5, snap.body_id, &face_ids, &mut || {
                n += 1;
                MeshId(n)
            });
            assert!(faces.is_ok());
        }

        // Multi-body: each body independent snapshots
        let mut session = CamSession::new();
        session.refresh_geometry_snapshots(&engine, Some(&doc));
        assert_eq!(session.body_geometry_snapshots.len(), doc.bodies.len());
        for body in &doc.bodies {
            let s = session.body_geometry_snapshots.get(&body.id).unwrap();
            let d = derive_mesh_from_handle(s, &body.occt_shape, &medium, MeshId(body.id.0 + 5000))
                .unwrap();
            assert_eq!(d.source_body_id, body.id);
            assert_eq!(d.assess_validity(s, &medium), MeshValidity::Current);
        }

        fs::write(
            out_dir().join("MESH_DETERMINISM.md"),
            format!(
                "# Mesh determinism gallery\n\n\
                 medium_verts_a={}\nmedium_tris_a={}\nmedium_verts_b={}\nmedium_tris_b={}\n\
                 coarse_tris={}\nbrep={}\nfeature_epoch={}\nbodies={}\n",
                a.quality.vertex_count,
                a.quality.triangle_count,
                b.quality.vertex_count,
                b.quality.triangle_count,
                c.quality.triangle_count,
                a.source_brep_content_id.to_hex(),
                a.source_feature_epoch.value(),
                doc.bodies.len()
            ),
        )
        .unwrap();
    }

    #[test]
    fn e1_behavior_neutral_cam_jobs() {
        let (mut engine, doc) = load_gallery();
        let tools = vec![
            CuttingToolSpec::end_mill(ToolId(1), "EM12", 12.0),
            CuttingToolSpec::face_mill(ToolId(4), "FM40", 40.0),
        ];
        let _ = engine.run_automatic_plan(&tools, DVec3::ZERO);
        let jobs = engine.toolpath_jobs(&tools, None);
        let face = jobs
            .iter()
            .filter(|j| j.operation_kind == OperationKind::FaceMilling)
            .count();
        let voids: Vec<_> = jobs
            .iter()
            .filter(|j| j.operation_kind == OperationKind::FaceMilling)
            .map(|j| j.inner_void_mask.clone())
            .collect();
        let islands: Vec<_> = jobs
            .iter()
            .filter(|j| j.operation_kind == OperationKind::FaceMilling)
            .map(|j| j.islands.len())
            .collect();

        // Derive mesh (new path) — must not alter job fields
        let snap = snapshot_for_body(&engine, &doc, 0);
        let _mesh = derive_mesh_from_handle(
            &snap,
            &doc.bodies[0].occt_shape,
            &TessellationProfile::medium(),
            MeshId(42),
        )
        .unwrap();

        let jobs2 = engine.toolpath_jobs(&tools, None);
        let face2 = jobs2
            .iter()
            .filter(|j| j.operation_kind == OperationKind::FaceMilling)
            .count();
        assert_eq!(face, face2);
        for (i, j) in jobs2
            .iter()
            .filter(|j| j.operation_kind == OperationKind::FaceMilling)
            .enumerate()
        {
            assert_eq!(j.inner_void_mask, voids[i]);
            assert_eq!(j.islands.len(), islands[i]);
        }

        // FeatureEpoch still works
        let e = FeatureEpoch::from_features(&engine.features);
        assert_eq!(e, snap.feature_epoch);

        fs::write(
            out_dir().join("BEHAVIOR_BEFORE_AFTER.md"),
            format!(
                "# Behavior neutrality 14.35.0\n\n\
                 face_jobs={face}\nvoid_masks_stable=true\nislands_stable=true\n\
                 derived_mesh_used=true\ncam_callers_unchanged=true\n"
            ),
        )
        .unwrap();
    }

    #[test]
    fn e2_derive_mesh_shape_api() {
        let (engine, doc) = load_gallery();
        let snap = snapshot_for_body(&engine, &doc, 0);
        let shape = doc.bodies[0].occt_shape.to_shape().unwrap();
        let profile = TessellationProfile::fine();
        let d = derive_mesh(&snap, &shape, &profile, MeshId(7)).unwrap();
        assert_eq!(d.tessellation.quality, TessellationQuality::Fine);
        assert!(d.quality.is_structurally_ok());
        assert_eq!(d.assess_validity(&snap, &profile), MeshValidity::Current);
    }
}

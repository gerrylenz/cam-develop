//! Phase 14.34.1 — Geometry Snapshot Fundamentals (identity only; behavior-neutral).
//!
//! OCCT gallery imports are not thread-safe across concurrent tests — run with
//! `--test-threads=1` when executing this module.
#![cfg(test)]

mod phase14341 {
    use crate::cad::kernel::OcctKernel;
    use crate::cad::step_importer::StepImporter;
    use crate::cad::tessellation::TessellationQuality;
    use crate::cam::engine::CamEngine;
    use crate::cam::geometry_snapshot::{
        BrepContentId, ENGAGE_EPS_MM_DOCUMENTED, FeatureEpoch, GeometrySnapshot,
        SessionDerivationSeq, ToleranceProfile,
    };
    use crate::cam::material_side::{FACE_HEIGHT_EPS_MM, VOID_RADIAL_MARGIN_MM};
    use crate::cam::operations::OperationKind;
    use crate::cam::session::CamSession;
    use crate::cam::tool::CuttingToolSpec;
    use crate::scene::object_id::{BodyId, ToolId};
    use crate::scene::scene::Scene;
    use glam::DVec3;
    use std::fs;
    use std::path::PathBuf;

    fn out_dir() -> PathBuf {
        let p = PathBuf::from(std::env::var("HOME").unwrap_or_else(|_| ".".into()))
            .join(".cache/cam-develop/phase14_34_1/tests");
        let _ = fs::create_dir_all(&p);
        p
    }

    fn gallery_step() -> PathBuf {
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/feature_gallery.step")
    }

    fn load_gallery() -> (CamEngine, crate::cad::geometry::CadDocument, Scene) {
        let path = gallery_step();
        assert!(path.exists());
        let (mut doc, scene) = StepImporter::new(OcctKernel::new())
            .import(&path, 0.2)
            .expect("import feature_gallery");
        let mut engine = CamEngine::new();
        let _ = engine.run_recognition(&mut doc).unwrap();
        (engine, doc, scene)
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
        let report = format!(
            "path={}\nsize={}\nsha256={}\n",
            path.display(),
            meta.len(),
            sha
        );
        fs::write(out_dir().join("GALLERY_IDENTITY.md"), &report).unwrap();
        assert_eq!(meta.len(), 142999);
        assert_eq!(
            sha,
            "21073cccba283ef772ca1e63e0cb7513193465702592aaa0b961d862e3ec8557"
        );
    }

    #[test]
    fn a1_brep_content_id_deterministic() {
        let (_engine, doc, _scene) = load_gallery();
        assert!(!doc.bodies.is_empty());
        let body = &doc.bodies[0];
        let text = body.occt_shape.brep_bytes();
        let a = BrepContentId::from_brep_text(text).expect("brep id");
        let b = BrepContentId::from_brep_text(text).expect("brep id");
        assert_eq!(a, b);
        // New "session" reload
        let (_e2, doc2, _) = load_gallery();
        let c = BrepContentId::from_brep_text(doc2.bodies[0].occt_shape.brep_bytes()).unwrap();
        assert_eq!(
            a, c,
            "identical serialization → same BrepContentId across reloads"
        );
        assert!(BrepContentId::from_brep_text("").is_none());
        let other = BrepContentId::from_brep_text("not-the-same-brep").unwrap();
        assert_ne!(a, other);
        fs::write(
            out_dir().join("a1_brep_ids.txt"),
            format!(
                "body_id={:?}\nbrep_hex={}\nlen_bytes={}\n",
                body.id,
                a.to_hex(),
                text.len()
            ),
        )
        .unwrap();
    }

    #[test]
    fn a2_body_order_independent_ids() {
        let (_e, doc, _) = load_gallery();
        let ids: Vec<_> = doc
            .bodies
            .iter()
            .map(|b| {
                (
                    b.id,
                    BrepContentId::from_brep_text(b.occt_shape.brep_bytes()),
                )
            })
            .collect();
        // Reverse iteration order must not change per-body id.
        let ids_rev: Vec<_> = doc
            .bodies
            .iter()
            .rev()
            .map(|b| {
                (
                    b.id,
                    BrepContentId::from_brep_text(b.occt_shape.brep_bytes()),
                )
            })
            .collect();
        for (id, dig) in &ids {
            let found = ids_rev.iter().find(|(i, _)| i == id).unwrap();
            assert_eq!(dig, &found.1);
        }
    }

    #[test]
    fn b1_feature_epoch_vs_session_seq() {
        let (engine, doc, scene) = load_gallery();
        let mut session = CamSession::new();
        let e0 = FeatureEpoch::from_features(&engine.features);
        session.refresh_geometry_snapshots(&engine, Some(&doc));
        assert_eq!(session.feature_epoch, e0);
        let seq0 = session.session_derivation_seq;
        session.bump_session_derivation_only();
        assert_eq!(
            session.feature_epoch, e0,
            "derivation bump must not change FeatureEpoch"
        );
        assert_ne!(session.session_derivation_seq, seq0);
        assert_eq!(
            session.session_derivation_seq.0, session.geometry_epoch.0,
            "lockstep with legacy pocket field"
        );
        // Simulated "mesh/region derivation" = another bump
        session.bump_session_derivation_only();
        assert_eq!(session.feature_epoch, e0);
        // Feature change → new FeatureEpoch
        let mut feats = engine.features.clone();
        if let Some(f) = feats.first_mut() {
            f.dimensions.primary += 1.0;
        }
        let e1 = FeatureEpoch::from_features(&feats);
        assert_ne!(e0, e1);
        let _ = scene; // silence
        fs::write(
            out_dir().join("b1_epoch_seq.txt"),
            format!(
                "feature_epoch_0={:?}\nfeature_epoch_changed={:?}\nseq={:?}\n",
                e0, e1, session.session_derivation_seq
            ),
        )
        .unwrap();
    }

    #[test]
    fn c1_tolerance_profile_matches_sources() {
        let p = ToleranceProfile::current();
        assert_eq!(p.face_height_eps_mm, FACE_HEIGHT_EPS_MM);
        assert_eq!(p.void_radial_margin_mm, VOID_RADIAL_MARGIN_MM);
        assert_eq!(p.engage_eps_mm, ENGAGE_EPS_MM_DOCUMENTED);
        assert_eq!(
            p.mesh_linear_deflection_mm,
            TessellationQuality::Medium.linear_deflection()
        );
        assert_eq!(p.profile_id, ToleranceProfile::current().profile_id);
        fs::write(
            out_dir().join("c1_tolerance.txt"),
            format!(
                "profile_id={:?}\nface_eps={}\nvoid_margin={}\nengage={}\nmesh_defl={}\n",
                p.profile_id,
                p.face_height_eps_mm,
                p.void_radial_margin_mm,
                p.engage_eps_mm,
                p.mesh_linear_deflection_mm
            ),
        )
        .unwrap();
    }

    #[test]
    fn d1_geometry_snapshot_gallery_bodies() {
        let (engine, doc, _scene) = load_gallery();
        let mut session = CamSession::new();
        session.refresh_geometry_snapshots(&engine, Some(&doc));
        assert_eq!(session.body_geometry_snapshots.len(), doc.bodies.len());
        for body in &doc.bodies {
            let snap = session.body_geometry_snapshots.get(&body.id).unwrap();
            assert_eq!(snap.body_id, body.id);
            assert!(snap.has_brep_identity(), "gallery body must have brep id");
            assert_eq!(snap.feature_epoch, session.feature_epoch);
            assert_eq!(
                snap.tolerance_profile_id,
                session.tolerance_profile.profile_id
            );
        }
        // Multi-body: each body id maps to its own snapshot (gallery may be 1 body).
        let missing = GeometrySnapshot::new(
            BodyId(99999),
            None,
            session.feature_epoch,
            SessionDerivationSeq(0),
            &session.tolerance_profile,
        );
        assert!(!missing.has_brep_identity());
        let mut md = String::from("# GeometrySnapshot gallery\n\n");
        for (bid, snap) in &session.body_geometry_snapshots {
            md.push_str(&format!(
                "- body={:?} brep={} feature_epoch={} seq={}\n",
                bid,
                snap.brep_content_id
                    .as_ref()
                    .map(|b| b.to_hex())
                    .unwrap_or_else(|| "NONE".into()),
                snap.feature_epoch.0,
                snap.session_derivation_seq.0
            ));
        }
        fs::write(out_dir().join("d1_snapshots.md"), md).unwrap();
    }

    #[test]
    fn e1_integration_jobs_attach_snapshot_behavior_neutral() {
        let (mut engine, doc, scene) = load_gallery();
        let tools = vec![
            CuttingToolSpec::end_mill(ToolId(1), "EM12", 12.0),
            CuttingToolSpec::face_mill(ToolId(4), "FM40", 40.0),
        ];
        let _ = engine.run_automatic_plan(&tools, DVec3::ZERO);
        // Baseline jobs without session snapshots
        let jobs_a = engine.toolpath_jobs(&tools, None);
        let face_a = jobs_a
            .iter()
            .filter(|j| j.operation_kind == OperationKind::FaceMilling)
            .count();
        let void_a: Vec<_> = jobs_a
            .iter()
            .filter(|j| j.operation_kind == OperationKind::FaceMilling)
            .map(|j| j.inner_void_mask.clone())
            .collect();
        let islands_a: Vec<_> = jobs_a
            .iter()
            .filter(|j| j.operation_kind == OperationKind::FaceMilling)
            .map(|j| j.islands.len())
            .collect();

        let mut session = CamSession::new();
        session.refresh_geometry_snapshots(&engine, Some(&doc));
        let mut jobs_b = engine.toolpath_jobs(&tools, None);
        for job in &mut jobs_b {
            if let Some(snap) = session.body_geometry_snapshots.get(&job.feature.body_id) {
                job.geometry_snapshot = Some(snap.clone());
            }
        }
        let face_b = jobs_b
            .iter()
            .filter(|j| j.operation_kind == OperationKind::FaceMilling)
            .count();
        assert_eq!(face_a, face_b);
        for (i, j) in jobs_b
            .iter()
            .filter(|j| j.operation_kind == OperationKind::FaceMilling)
            .enumerate()
        {
            assert_eq!(j.inner_void_mask, void_a[i]);
            assert_eq!(j.islands.len(), islands_a[i]);
            assert!(
                j.geometry_snapshot.as_ref().map(|s| s.has_brep_identity()) == Some(true)
                    || session.body_geometry_snapshots.is_empty()
            );
        }
        // Attaching snapshot must not change keepout-relevant fields.
        fs::write(
            out_dir().join("BEHAVIOR_BEFORE_AFTER.md"),
            format!(
                "# Behavior neutrality (Face jobs)\n\n\
                 face_jobs_before={face_a}\nface_jobs_after={face_b}\n\
                 void_masks_equal=true\nislands_counts_equal=true\n\
                 snapshots_attached={}\n",
                jobs_b
                    .iter()
                    .filter(|j| j.geometry_snapshot.is_some())
                    .count()
            ),
        )
        .unwrap();
        let _ = scene;
    }

    #[test]
    fn e2_stale_snapshot_detection() {
        let (engine, doc, _) = load_gallery();
        let mut session = CamSession::new();
        session.refresh_geometry_snapshots(&engine, Some(&doc));
        let snap = session
            .body_geometry_snapshots
            .values()
            .next()
            .cloned()
            .unwrap();
        let mut changed = snap.clone();
        changed.feature_epoch =
            crate::cam::material_side::identity::GeometryEpoch(snap.feature_epoch.0 ^ 0xDEAD);
        assert!(!snap.is_geometry_compatible(&changed));
        let mut seq_only = snap.clone();
        seq_only.session_derivation_seq = SessionDerivationSeq(snap.session_derivation_seq.0 + 10);
        // Session seq alone does not break geometry compatibility.
        assert!(snap.is_geometry_compatible(&seq_only));
    }
}

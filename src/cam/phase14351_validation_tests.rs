//! Phase 14.35.1 — Where a derived mesh comes from, and when it is out of date.
//!
//! Primary test data: `testdata/feature_gallery.step` (SHA256 + size verified).
//! OCCT-heavy: run with `--test-threads=1`.
//!
//! Raw measurement output → `~/.cache/cam-develop/phase14_35_1/tests/raw/`.
#![cfg(test)]

mod phase14351 {
    use crate::cad::geometry::{CadDocument, OcctShapeHandle};
    use crate::cad::kernel::OcctKernel;
    use crate::cad::step_importer::StepImporter;
    use crate::cad::tessellation::TessellationQuality;
    use crate::cam::derived_mesh::{
        DerivedMesh, DeviationMethod, DeviationStatus, MeshDerivationError, MeshValidity,
        OCCT_IMPLICIT_ANGULAR_DEFLECTION_RAD, TessellationProfile, derive_mesh_from_handle,
    };
    use crate::cam::engine::CamEngine;
    use crate::cam::geometry_snapshot::{BrepContentId, GeometrySnapshot, SessionDerivationSeq};
    use crate::cam::material_side::identity::GeometryEpoch;
    use crate::cam::session::CamSession;
    use crate::scene::object_id::MeshId;
    use std::fs;
    use std::path::PathBuf;

    const GALLERY_SHA256: &str = "21073cccba283ef772ca1e63e0cb7513193465702592aaa0b961d862e3ec8557";
    const GALLERY_SIZE: u64 = 142999;

    fn raw_dir() -> PathBuf {
        let p = PathBuf::from(std::env::var("HOME").unwrap_or_else(|_| ".".into()))
            .join(".cache/cam-develop/phase14_35_1/tests/raw");
        let _ = fs::create_dir_all(&p);
        p
    }

    fn gallery_step() -> PathBuf {
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/feature_gallery.step")
    }

    fn assert_gallery_identity() {
        let path = gallery_step();
        assert_eq!(fs::metadata(&path).unwrap().len(), GALLERY_SIZE);
        let o = std::process::Command::new("sha256sum")
            .arg(&path)
            .output()
            .unwrap();
        let sha = String::from_utf8_lossy(&o.stdout)
            .split_whitespace()
            .next()
            .unwrap()
            .to_string();
        assert_eq!(sha, GALLERY_SHA256);
    }

    fn load_gallery() -> (CamEngine, CadDocument) {
        assert_gallery_identity();
        let (mut doc, _) = StepImporter::new(OcctKernel::new())
            .import(&gallery_step(), 0.2)
            .expect("import");
        let mut engine = CamEngine::new();
        let _ = engine.run_recognition(&mut doc).unwrap();
        (engine, doc)
    }

    fn snapshot(engine: &CamEngine, doc: &CadDocument) -> GeometrySnapshot {
        let mut session = CamSession::new();
        session.refresh_geometry_snapshots(engine, Some(doc));
        session
            .body_geometry_snapshots
            .get(&doc.bodies[0].id)
            .cloned()
            .unwrap()
    }

    fn mesh_at(
        snap: &GeometrySnapshot,
        h: &OcctShapeHandle,
        q: TessellationQuality,
        id: u64,
    ) -> DerivedMesh {
        derive_mesh_from_handle(snap, h, &TessellationProfile::from_quality(q), MeshId(id)).unwrap()
    }

    #[test]
    fn a0_gallery_identity_and_reference() {
        let (engine, doc) = load_gallery();
        let snap = snapshot(&engine, &doc);
        assert!(snap.has_brep_identity());
        let m = mesh_at(
            &snap,
            &doc.bodies[0].occt_shape,
            TessellationQuality::Medium,
            9100,
        );
        // 14.35.0 reference state (gallery regenerated 2026-12-01: 49 faces).
        assert_eq!(m.quality.vertex_count, 1244);
        assert_eq!(m.quality.triangle_count, 1176);
        assert_eq!(m.tessellation.linear_deflection, 0.1);
        assert_eq!(m.tessellation.angular_deflection, None);
        assert!(!m.tessellation.relative);
        assert_eq!(m.quality.deviation_status, DeviationStatus::Unknown);
        assert_eq!(m.quality.measured_deviation, None);
        assert_eq!(m.quality.deviation_method, DeviationMethod::None);
        assert_eq!(m.quality.sample_count, 0);
        assert_eq!(OCCT_IMPLICIT_ANGULAR_DEFLECTION_RAD, 0.5);
        fs::write(
            raw_dir().join("a0_identity.json"),
            serde_json::to_string_pretty(&serde_json::json!({
                "gallery_sha256": GALLERY_SHA256,
                "gallery_size": GALLERY_SIZE,
                "bodies": doc.bodies.len(),
                "brep_content_id": snap.brep_content_id.map(|b| b.to_hex()),
                "feature_epoch": snap.feature_epoch.value(),
                "medium_profile_id": m.tessellation.profile_id.0,
                "vertices": m.quality.vertex_count,
                "triangles": m.quality.triangle_count,
            }))
            .unwrap(),
        )
        .unwrap();
    }

    /// Cases 1–6: provenance / identity semantics.
    #[test]
    fn b1_provenance_cases_1_to_6() {
        let (engine, doc) = load_gallery();
        let h = &doc.bodies[0].occt_shape;
        let snap = snapshot(&engine, &doc);
        let mesh = mesh_at(&snap, h, TessellationQuality::Medium, 9101);

        // (1) No B-Rep identity: derivation refused.
        let mut missing = snap.clone();
        missing.brep_content_id = None;
        assert_eq!(
            derive_mesh_from_handle(&missing, h, &TessellationProfile::medium(), MeshId(1))
                .unwrap_err(),
            MeshDerivationError::MissingBrepIdentity
        );

        // (2) Valid identity.
        assert_eq!(mesh.assess_validity(&snap, &mesh.tessellation), MeshValidity::Current);

        // (3) Changed B-Rep geometry: other real B-Rep.
        let other = OcctShapeHandle::from_shape(
            &opencascade::primitives::Shape::box_with_dimensions(10.0, 10.0, 10.0),
        )
        .unwrap();
        let mut changed = snap.clone();
        changed.brep_content_id = BrepContentId::from_brep_text(other.brep_bytes());
        assert_eq!(
            mesh.assess_validity(&changed, &mesh.tessellation),
            MeshValidity::StaleBrep
        );

        // (4) Changed FeatureEpoch.
        let mut ep = snap.clone();
        ep.feature_epoch = GeometryEpoch::of_test(snap.feature_epoch.value() ^ 1);
        assert_eq!(
            mesh.assess_validity(&ep, &mesh.tessellation),
            MeshValidity::StaleFeatureEpoch
        );

        // (5) Only SessionDerivationSeq changed → still Current.
        let mut seq = snap.clone();
        seq.session_derivation_seq = SessionDerivationSeq(snap.session_derivation_seq.0 + 999);
        assert_eq!(
            mesh.assess_validity(&seq, &mesh.tessellation),
            MeshValidity::Current
        );

        // (6) Different requested profile → not geometrically stale, but not usable.
        let v = mesh.assess_validity(&snap, &TessellationProfile::coarse());
        assert_eq!(v, MeshValidity::StaleTessellationProfile);
        assert!(v.is_geometrically_current());
        assert!(!v.is_usable_for_requested_profile());
        // B-Rep id unchanged.
        let coarse = mesh_at(&snap, h, TessellationQuality::Coarse, 9102);
        assert_eq!(coarse.source_brep_content_id, mesh.source_brep_content_id);
        assert_ne!(coarse.tessellation.profile_id, mesh.tessellation.profile_id);
    }
}

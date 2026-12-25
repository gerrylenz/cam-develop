//! Phase 14.35.1 — Mesh deviation validation & adaptive refinement foundations.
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
    use crate::cam::mesh_deviation::{
        DeviationAssessment, DeviationError, DeviationEvaluation, DeviationFailure,
        DeviationSampleConfig, MeshErrorCause, RefinementAbort, RefinementConfidence,
        RefinementKind, RefinementLimits, RefinementRealization, RefinementStop, assess_deviation,
        evaluate_against_brep_file, evaluate_mesh_deviation, evaluate_mesh_deviation_checked,
        run_bounded_global_retessellation,
    };
    use crate::cam::session::CamSession;
    use crate::scene::object_id::MeshId;
    use std::fs;
    use std::path::PathBuf;
    use std::time::Instant;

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

    fn forward_only() -> DeviationSampleConfig {
        DeviationSampleConfig {
            bidirectional: false,
            ..Default::default()
        }
    }

    fn summary(label: &str, m: &DerivedMesh, ev: &DeviationEvaluation) -> serde_json::Value {
        serde_json::json!({
            "label": label,
            "quality": format!("{:?}", m.tessellation.quality),
            "linear_deflection": m.tessellation.linear_deflection,
            "angular_deflection_profile": m.tessellation.angular_deflection,
            "vertices": m.quality.vertex_count,
            "triangles": m.quality.triangle_count,
            "brep_faces": ev.brep_face_count,
            "projected_faces_hit": ev.projected_face_count,
            "evaluated_triangles": ev.evaluated_triangle_count,
            "triangle_sampling_capped": ev.triangle_sampling_capped,
            "deviation_status": format!("{:?}", ev.quality.deviation_status),
            "deviation_method": format!("{:?}", ev.quality.deviation_method),
            "measured_deviation": ev.quality.measured_deviation,
            "bounded_deviation": ev.quality.bounded_deviation,
            "max_sampled_deviation": ev.quality.max_sampled_deviation,
            "mean_sampled_deviation": ev.quality.mean_sampled_deviation,
            "rms_sampled_deviation": ev.quality.rms_sampled_deviation,
            "sample_count": ev.quality.sample_count,
            "failed_sample_count": ev.quality.failed_sample_count,
            "mesh_to_brep": ev.mesh_to_brep,
            "brep_to_mesh": ev.brep_to_mesh,
            "vertex_to_brep": ev.vertex_to_brep,
            "max_curvature_chord_estimate": ev.max_curvature_chord_estimate,
            "threshold": ev.threshold,
            "regions": ev.regions.len(),
            "regions_truncated": ev.regions_truncated,
            "suggestions": ev.suggestions.len(),
            "reverse_note": ev.reverse_note,
            "failure": ev.failure,
            "elapsed_ms": ev.elapsed_ms,
        })
    }

    fn vm_hwm_kb() -> Option<u64> {
        let s = fs::read_to_string("/proc/self/status").ok()?;
        s.lines()
            .find(|l| l.starts_with("VmHWM:"))
            .and_then(|l| l.split_whitespace().nth(1))
            .and_then(|v| v.parse().ok())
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
        let cfg = DeviationSampleConfig {
            max_triangles: 128,
            bidirectional: false,
            ..Default::default()
        };

        // (1) No B-Rep identity: derivation refused, evaluation refused.
        let mut missing = snap.clone();
        missing.brep_content_id = None;
        assert_eq!(
            derive_mesh_from_handle(&missing, h, &TessellationProfile::medium(), MeshId(1))
                .unwrap_err(),
            MeshDerivationError::MissingBrepIdentity
        );
        assert_eq!(
            evaluate_mesh_deviation_checked(&mesh, &missing, h, &cfg).unwrap_err(),
            DeviationError::MissingBrepIdentity
        );

        // (2) Valid identity → evaluation runs, Estimated.
        let ok = evaluate_mesh_deviation_checked(&mesh, &snap, h, &cfg).unwrap();
        assert_eq!(ok.quality.deviation_status, DeviationStatus::Estimated);
        assert_eq!(ok.brep_content_id, snap.brep_content_id.unwrap());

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
        assert_eq!(
            evaluate_mesh_deviation_checked(&mesh, &changed, &other, &cfg).unwrap_err(),
            DeviationError::ProvenanceMismatch(MeshValidity::StaleBrep)
        );
        // Snapshot current, but wrong handle passed → refused (no silent mismatch).
        assert_eq!(
            evaluate_mesh_deviation_checked(&mesh, &snap, &other, &cfg).unwrap_err(),
            DeviationError::HandleMismatch
        );

        // (4) Changed FeatureEpoch.
        let mut ep = snap.clone();
        ep.feature_epoch = GeometryEpoch::of_test(snap.feature_epoch.value() ^ 1);
        assert_eq!(
            mesh.assess_validity(&ep, &mesh.tessellation),
            MeshValidity::StaleFeatureEpoch
        );
        assert_eq!(
            evaluate_mesh_deviation_checked(&mesh, &ep, h, &cfg).unwrap_err(),
            DeviationError::ProvenanceMismatch(MeshValidity::StaleFeatureEpoch)
        );

        // (5) Only SessionDerivationSeq changed → still Current, identical result.
        let mut seq = snap.clone();
        seq.session_derivation_seq = SessionDerivationSeq(snap.session_derivation_seq.0 + 999);
        assert_eq!(
            mesh.assess_validity(&seq, &mesh.tessellation),
            MeshValidity::Current
        );
        let ev_seq = evaluate_mesh_deviation_checked(&mesh, &seq, h, &cfg).unwrap();
        assert_eq!(ev_seq.without_timing(), ok.without_timing());

        // (6) Different requested profile → not geometrically stale, but not usable.
        let v = mesh.assess_validity(&snap, &TessellationProfile::coarse());
        assert_eq!(v, MeshValidity::StaleTessellationProfile);
        assert!(v.is_geometrically_current());
        assert!(!v.is_usable_for_requested_profile());
        // Deviation is evaluated against the mesh's own profile; B-Rep id unchanged.
        let coarse = mesh_at(&snap, h, TessellationQuality::Coarse, 9102);
        assert_eq!(coarse.source_brep_content_id, mesh.source_brep_content_id);
        let ev_c = evaluate_mesh_deviation_checked(&coarse, &snap, h, &cfg).unwrap();
        assert_ne!(ev_c.tessellation_profile_id, ok.tessellation_profile_id);
        assert_eq!(ev_c.brep_content_id, ok.brep_content_id);
    }

    /// Cases 7–10 + mathematical semantics (B1 vs B2, Estimated/Bounded/Unknown/Failed).
    #[test]
    fn c1_deviation_semantics_cases_7_to_10() {
        let (engine, doc) = load_gallery();
        let h = &doc.bodies[0].occt_shape;
        let snap = snapshot(&engine, &doc);
        let mesh = mesh_at(&snap, h, TessellationQuality::Medium, 9110);
        let geometry_before = mesh.geometry.clone();
        let brep_before = h.brep_bytes().to_string();

        // (7)+(8) Valid evaluation, sampled only → Estimated, never Measured/Bounded.
        let ev =
            evaluate_mesh_deviation_checked(&mesh, &snap, h, &DeviationSampleConfig::default())
                .unwrap();
        let q = &ev.quality;
        assert_eq!(q.deviation_status, DeviationStatus::Estimated);
        assert_eq!(q.deviation_method, DeviationMethod::BidirectionalSampling);
        assert_eq!(q.measured_deviation, None);
        assert_eq!(q.bounded_deviation, None);
        assert!(q.max_sampled_deviation.unwrap() > 0.0);
        assert!(q.sample_count > 0);
        assert_eq!(ev.failure, None);
        // Requested deflection is never copied into a measured/bounded field.
        assert_ne!(
            q.measured_deviation,
            Some(mesh.tessellation.linear_deflection)
        );
        let a = assess_deviation(q, mesh.tessellation.linear_deflection);
        assert!(
            !a.is_guaranteed_within_target(),
            "sampling must never guarantee: {a:?}"
        );
        assert!(matches!(
            a,
            DeviationAssessment::SampledWithinTarget { .. }
                | DeviationAssessment::SampledExceedsTarget { .. }
        ));
        // Combined max = max of both directions.
        let fwd = ev.mesh_to_brep.max.unwrap();
        let rev = ev.brep_to_mesh.unwrap().max.unwrap();
        assert_eq!(q.max_sampled_deviation.unwrap(), fwd.max(rev));
        assert_eq!(
            q.sample_count,
            ev.mesh_to_brep.count + ev.brep_to_mesh.unwrap().count
        );

        // B1: vertex distances ≈ 0 while triangle-interior samples deviate.
        let vtx = ev.vertex_to_brep.expect("vertex diagnostic");
        let vmax = vtx.max.unwrap();
        assert!(vmax < 1e-3, "mesh nodes lie on the surface: {vmax}");
        assert!(
            fwd > 10.0 * vmax,
            "triangle samples must exceed vertex distances: {fwd} vs {vmax}"
        );
        assert_ne!(
            q.max_sampled_deviation, vtx.max,
            "vertex max is not reported as triangle max"
        );

        // Mesh and B-Rep untouched.
        assert_eq!(mesh.geometry.vertices, geometry_before.vertices);
        assert_eq!(mesh.geometry.indices, geometry_before.indices);
        assert_eq!(h.brep_bytes(), brep_before);

        // (9) Method not available / not run → Unknown, no stats, not "sufficient".
        assert_eq!(mesh.quality.deviation_status, DeviationStatus::Unknown);
        assert_eq!(
            assess_deviation(&mesh.quality, 1e9),
            DeviationAssessment::Unverified
        );
        let none = evaluate_mesh_deviation(&mesh, h, &DeviationSampleConfig::disabled());
        assert_eq!(none.quality.deviation_status, DeviationStatus::Unknown);
        assert_eq!(none.quality.deviation_method, DeviationMethod::None);
        assert_eq!(none.quality.max_sampled_deviation, None);
        assert_eq!(none.quality.sample_count, 0);
        assert!(none.regions.is_empty() && none.suggestions.is_empty());

        // (10) Failed method: unreadable BREP and empty handle → Failed (not Unknown).
        let tmp = tempfile::tempdir().unwrap();
        let bad = tmp.path().join("garbage.brep");
        fs::write(&bad, "this is not a BREP file").unwrap();
        let failed = evaluate_against_brep_file(&mesh, &bad, None, &forward_only(), Instant::now());
        assert_eq!(failed.quality.deviation_status, DeviationStatus::Failed);
        assert!(matches!(failed.failure, Some(DeviationFailure::Kernel(_))));
        assert_eq!(
            failed.quality.max_sampled_deviation, None,
            "failure is not zero deviation"
        );
        assert!(failed.regions.is_empty());
        assert_eq!(
            assess_deviation(&failed.quality, 1e9),
            DeviationAssessment::EvaluationFailed
        );
        let empty: OcctShapeHandle = serde_json::from_str(r#"{"brep_text":""}"#).unwrap();
        let f2 = evaluate_mesh_deviation(&mesh, &empty, &forward_only());
        assert_eq!(f2.quality.deviation_status, DeviationStatus::Failed);
        assert_eq!(f2.failure, Some(DeviationFailure::BrepUnavailable));

        fs::write(
            raw_dir().join("c1_semantics_medium.json"),
            serde_json::to_string_pretty(&serde_json::json!({
                "default_config": summary("medium_default", &mesh, &ev),
                "disabled": summary("medium_disabled", &mesh, &none),
                "failed_garbage_brep": summary("medium_failed", &mesh, &failed),
                "assessment_vs_linear_deflection": format!("{a:?}"),
            }))
            .unwrap(),
        )
        .unwrap();
    }

    /// Cases 11–12 + localization requirements.
    #[test]
    fn d1_localization_cases_11_12() {
        let (engine, doc) = load_gallery();
        let h = &doc.bodies[0].occt_shape;
        let snap = snapshot(&engine, &doc);
        let mesh = mesh_at(&snap, h, TessellationQuality::Medium, 9120);

        // (12) Default target = linear deflection → no regions expected on gallery Medium.
        let clean =
            evaluate_mesh_deviation_checked(&mesh, &snap, h, &DeviationSampleConfig::default())
                .unwrap();
        assert_eq!(clean.quality.deviation_status, DeviationStatus::Estimated);
        assert!(
            clean.regions.is_empty(),
            "regions: {:?}",
            clean.regions.len()
        );
        assert!(clean.suggestions.is_empty());
        // No regions ≠ guaranteed: assessment stays sample-based.
        assert!(
            !assess_deviation(&clean.quality, mesh.tessellation.linear_deflection)
                .is_guaranteed_within_target()
        );

        // (11) Stricter absolute target → several regions.
        let cfg = DeviationSampleConfig {
            target_deviation: Some(0.02),
            ..Default::default()
        };
        let a = evaluate_mesh_deviation_checked(&mesh, &snap, h, &cfg).unwrap();
        let b = evaluate_mesh_deviation_checked(&mesh, &snap, h, &cfg).unwrap();
        assert_eq!(a.without_timing(), b.without_timing(), "deterministic");
        assert!(
            a.regions.len() >= 2,
            "expected several regions, got {}",
            a.regions.len()
        );
        let mut faces: Vec<_> = a
            .regions
            .iter()
            .filter_map(|r| r.projected_occt_face_index)
            .collect();
        faces.sort_unstable();
        faces.dedup();
        assert!(faces.len() >= 2, "regions on several faces: {faces:?}");
        let n_faces = a.brep_face_count.unwrap() as i32;
        let n_tri = mesh.quality.triangle_count;
        let mut seen = std::collections::BTreeSet::new();
        for (i, r) in a.regions.iter().enumerate() {
            assert_eq!(r.body_id, mesh.source_body_id);
            assert_eq!(r.mesh_id, mesh.mesh_id);
            assert_eq!(r.brep_content_id, mesh.source_brep_content_id);
            if let Some(f) = r.projected_occt_face_index {
                assert!(f >= 0 && f < n_faces, "face index {f} out of 0..{n_faces}");
            }
            assert!(!r.triangle_indices.is_empty());
            assert!(
                r.triangle_indices.windows(2).all(|w| w[0] < w[1]),
                "sorted unique"
            );
            for &t in &r.triangle_indices {
                assert!((t as usize) < n_tri);
                assert!(seen.insert(t), "triangle {t} in two regions");
                // AABB contains triangle vertices.
                for k in 0..3 {
                    let v =
                        mesh.geometry.vertices[mesh.geometry.indices[t as usize * 3 + k] as usize];
                    for d in 0..3 {
                        assert!(v[d] >= r.aabb_min[d] && v[d] <= r.aabb_max[d]);
                    }
                }
            }
            assert_eq!(r.deviation_status, DeviationStatus::Estimated);
            // Regions sorted by indicator desc.
            if i > 0 {
                let prev = &a.regions[i - 1];
                let pv = if prev.cause == MeshErrorCause::CurvatureChordEstimate {
                    prev.max_curvature_chord_estimate
                } else {
                    prev.max_sampled_deviation
                };
                let cv = if r.cause == MeshErrorCause::CurvatureChordEstimate {
                    r.max_curvature_chord_estimate
                } else {
                    r.max_sampled_deviation
                };
                assert!(pv.unwrap_or(f64::NEG_INFINITY) >= cv.unwrap_or(f64::NEG_INFINITY));
            }
        }
        // Suggestions: deterministic, mapped to regions, never applied.
        assert!(!a.suggestions.is_empty());
        for s in &a.suggestions {
            let r = &a.regions[s.region_index];
            assert_eq!(s.triangle_indices, r.triangle_indices);
            assert_eq!(s.body_id, r.body_id);
            assert_eq!(s.reason, r.cause);
            assert!(!s.applied);
            assert_eq!(s.current_quality, TessellationQuality::Medium);
            assert_eq!(s.recommended_quality, Some(TessellationQuality::Fine));
            assert_eq!(
                s.realizable_as,
                RefinementRealization::GlobalRetessellationOnly
            );
            assert_ne!(s.confidence, RefinementConfidence::Unavailable);
            assert_eq!(s.target_deviation, 0.02);
        }

        // Opt-in curvature chord indicator: record its (false-positive) behaviour.
        let chord_cfg = DeviationSampleConfig {
            curvature_chord_check: true,
            ..Default::default()
        };
        let chord = evaluate_mesh_deviation_checked(&mesh, &snap, h, &chord_cfg).unwrap();
        let chord_regions: Vec<_> = chord
            .regions
            .iter()
            .filter(|r| r.cause == MeshErrorCause::CurvatureChordEstimate)
            .collect();
        for r in &chord_regions {
            // Priority rule: chord regions only where samples are below target.
            assert!(r.max_sampled_deviation.unwrap() < chord.threshold);
        }
        let chord_json: Vec<_> = chord_regions
            .iter()
            .map(|r| {
                serde_json::json!({
                    "face": r.projected_occt_face_index,
                    "triangles": r.triangle_indices.len(),
                    "max_curvature_chord_estimate": r.max_curvature_chord_estimate,
                    "max_sampled_deviation": r.max_sampled_deviation,
                })
            })
            .collect();

        let regions_json: Vec<_> = a
            .regions
            .iter()
            .map(|r| {
                serde_json::json!({
                    "face": r.projected_occt_face_index,
                    "cause": format!("{:?}", r.cause),
                    "triangles": r.triangle_indices.len(),
                    "first_triangle": r.triangle_indices.first(),
                    "max_sampled_deviation": r.max_sampled_deviation,
                    "max_curvature_chord_estimate": r.max_curvature_chord_estimate,
                    "sample_count": r.sample_count,
                    "aabb_min": r.aabb_min,
                    "aabb_max": r.aabb_max,
                    "recommended_quality": format!("{:?}", r.recommended_quality),
                })
            })
            .collect();
        fs::write(
            raw_dir().join("d1_localization.json"),
            serde_json::to_string_pretty(&serde_json::json!({
                "case12_default": summary("medium_default_target", &mesh, &clean),
                "case11_target_0_02": summary("medium_target_0.02", &mesh, &a),
                "case11_regions": regions_json,
                "runs_identical_without_timing": true,
                "chord_opt_in": summary("medium_chord_opt_in", &mesh, &chord),
                "chord_opt_in_regions": chord_json,
            }))
            .unwrap(),
        )
        .unwrap();
    }

    /// Bounded global re-tessellation — never labeled as local refinement.
    #[test]
    fn e1_refinement_bounded_global_only() {
        let (engine, doc) = load_gallery();
        let h = &doc.bodies[0].occt_shape;
        let snap = snapshot(&engine, &doc);
        let src = mesh_at(&snap, h, TessellationQuality::Coarse, 9130);
        let src_before = src.geometry.clone();
        let brep_before = h.brep_bytes().to_string();
        let cfg = DeviationSampleConfig {
            target_deviation: Some(0.05),
            ..Default::default()
        };

        let lim = RefinementLimits {
            max_passes: 2,
            ..Default::default()
        };
        let out =
            run_bounded_global_retessellation(&snap, h, &src, &cfg, &lim, MeshId(9300)).unwrap();
        assert_eq!(out.kind, RefinementKind::GlobalRetessellation);
        assert!(out.passes.len() as u32 <= lim.max_passes + 1);
        assert_eq!(out.passes[0].mesh_id, src.mesh_id);
        assert!(
            out.passes[0].region_count > 0,
            "coarse must be flagged at 0.05"
        );
        let res = out.result.as_ref().expect("at least one accepted pass");
        assert_eq!(res.source_brep_content_id, src.source_brep_content_id);
        assert_eq!(res.source_feature_epoch, src.source_feature_epoch);
        assert_ne!(res.tessellation.profile_id, src.tessellation.profile_id);
        assert_ne!(res.mesh_id, src.mesh_id);
        assert_eq!(
            res.assess_validity(&snap, &res.tessellation),
            MeshValidity::Current
        );
        assert!(res.tessellation.linear_deflection >= lim.max_quality.linear_deflection());
        for w in out.passes.windows(2) {
            assert!(w[1].profile.linear_deflection < w[0].profile.linear_deflection);
        }
        assert_eq!(
            src.geometry.vertices, src_before.vertices,
            "source mesh unchanged"
        );
        assert_eq!(src.geometry.indices, src_before.indices);
        assert_eq!(h.brep_bytes(), brep_before, "B-Rep unchanged");

        // Max quality limit respected.
        let lim_m = RefinementLimits {
            max_quality: TessellationQuality::Medium,
            max_passes: 5,
            ..Default::default()
        };
        let out_m =
            run_bounded_global_retessellation(&snap, h, &src, &cfg, &lim_m, MeshId(9310)).unwrap();
        for p in &out_m.passes {
            assert!(p.profile.linear_deflection >= TessellationQuality::Medium.linear_deflection());
        }
        assert!(matches!(
            out_m.stop,
            RefinementStop::MaxQualityReached | RefinementStop::NoRegionsFlagged
        ));

        // Size limit: candidate rejected, no result.
        let lim_s = RefinementLimits {
            max_triangles: src.quality.triangle_count,
            ..Default::default()
        };
        let out_s =
            run_bounded_global_retessellation(&snap, h, &src, &cfg, &lim_s, MeshId(9320)).unwrap();
        assert!(
            matches!(out_s.stop, RefinementStop::MeshSizeLimitExceeded { .. }),
            "{:?}",
            out_s.stop
        );
        assert!(out_s.result.is_none());
        assert_eq!(out_s.passes.len(), 1);

        // Zero passes allowed → nothing derived.
        let lim_0 = RefinementLimits {
            max_passes: 0,
            ..Default::default()
        };
        let out_0 =
            run_bounded_global_retessellation(&snap, h, &src, &cfg, &lim_0, MeshId(9330)).unwrap();
        assert_eq!(out_0.stop, RefinementStop::MaxPassesReached);
        assert!(out_0.result.is_none());

        // Missing identity / inconsistent geometry → abort.
        let mut missing = snap.clone();
        missing.brep_content_id = None;
        assert_eq!(
            run_bounded_global_retessellation(&missing, h, &src, &cfg, &lim, MeshId(9340))
                .unwrap_err(),
            RefinementAbort::MissingBrepIdentity
        );
        let other = OcctShapeHandle::from_shape(
            &opencascade::primitives::Shape::box_with_dimensions(5.0, 5.0, 5.0),
        )
        .unwrap();
        assert_eq!(
            run_bounded_global_retessellation(&snap, &other, &src, &cfg, &lim, MeshId(9350))
                .unwrap_err(),
            RefinementAbort::Inconsistent(DeviationError::HandleMismatch)
        );

        // Determinism of the whole loop.
        let out2 =
            run_bounded_global_retessellation(&snap, h, &src, &cfg, &lim, MeshId(9300)).unwrap();
        assert_eq!(out.passes, out2.passes);
        assert_eq!(out.stop, out2.stop);

        let passes =
            |o: &crate::cam::mesh_deviation::GlobalRetessellationOutcome| -> serde_json::Value {
                serde_json::json!({
                    "kind": format!("{:?}", o.kind),
                    "stop": format!("{:?}", o.stop),
                    "target_deviation": o.target_deviation,
                    "passes": o.passes,
                })
            };
        fs::write(
            raw_dir().join("e1_refinement.json"),
            serde_json::to_string_pretty(&serde_json::json!({
                "default_limits_2_passes": passes(&out),
                "max_quality_medium": passes(&out_m),
                "size_limit": passes(&out_s),
                "zero_passes": passes(&out_0),
            }))
            .unwrap(),
        )
        .unwrap();
    }

    /// Determinism + performance across Coarse/Medium/Fine with the default config.
    #[test]
    fn f1_determinism_and_performance() {
        let (engine, doc) = load_gallery();
        let h = &doc.bodies[0].occt_shape;
        let snap = snapshot(&engine, &doc);
        let cfg = DeviationSampleConfig::default();
        let mut rows = Vec::new();
        for (i, q) in [
            TessellationQuality::Coarse,
            TessellationQuality::Medium,
            TessellationQuality::Fine,
        ]
        .into_iter()
        .enumerate()
        {
            let hwm_before = vm_hwm_kb();
            let m1 = mesh_at(&snap, h, q, 9400 + i as u64);
            let m2 = mesh_at(&snap, h, q, 9400 + i as u64);
            assert_eq!(
                m1.geometry.vertices, m2.geometry.vertices,
                "tessellation deterministic"
            );
            assert_eq!(m1.geometry.indices, m2.geometry.indices);
            let e1 = evaluate_mesh_deviation_checked(&m1, &snap, h, &cfg).unwrap();
            let e2 = evaluate_mesh_deviation_checked(&m2, &snap, h, &cfg).unwrap();
            assert_eq!(
                e1.without_timing(),
                e2.without_timing(),
                "{q:?} report deterministic"
            );
            assert_eq!(e1.quality.deviation_status, DeviationStatus::Estimated);
            assert!(e1.evaluated_triangle_count <= cfg.max_triangles);
            let mut v = summary(&format!("{q:?}"), &m1, &e1);
            v["elapsed_ms_run2"] = serde_json::json!(e2.elapsed_ms);
            v["vm_hwm_kb_before"] = serde_json::json!(hwm_before);
            v["vm_hwm_kb_after"] = serde_json::json!(vm_hwm_kb());
            v["estimated_mesh_bytes"] = serde_json::json!(
                crate::cam::mesh_deviation::estimated_mesh_bytes(&m1.geometry)
            );
            rows.push(v);
        }
        fs::write(
            raw_dir().join("f1_performance.json"),
            serde_json::to_string_pretty(&rows).unwrap(),
        )
        .unwrap();
    }
}

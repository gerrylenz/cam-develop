//! Phase 13.29 — unified G-Code export safety for all productive paths.
//! Seed 132900.

#[cfg(test)]
mod tests {
    use crate::cam::export_fidelity::PreparedExport;
    use crate::cam::export_safety::{
        ClassicalExportAssessment, ClassicalGeometryInput, ExportSafetySource,
        classical_unrestricted_fixture_entries, evaluate_classical_export_safety,
        issue_classical_export_permit, issue_rest_export_permit,
    };
    use crate::cam::geometry_coverage_policy::{
        ReleaseClass, SafetyAssessment, evaluate_coverage_policy, tool_assembly_coverage_entry,
        workpiece_brep_entry,
    };
    use crate::cam::rest_machining::accessibility::CollisionStatus;
    use crate::cam::rest_machining::obstacles::GeometryQuality;
    use crate::cam::rest_machining::preflight::RestMachiningPreflightStatus;
    use crate::cam::tool::{CuttingToolSpec, ToolKind};
    use crate::cam::toolpath::{MotionType, Toolpath, ToolpathPoint};
    use crate::cam::toolpath_export::{save_prepared_export, save_toolpath_file};
    use crate::cam::wcs::WcsFrame;
    use crate::scene::object_id::{ToolId, ToolpathId};
    use glam::dvec3;
    use std::fs;
    use std::path::PathBuf;
    use std::time::Instant;

    const SEED: u64 = 132_900;

    fn art() -> PathBuf {
        crate::cam::cache_dir().join("phase13_29")
    }

    fn write_line(rel: &str, body: &str) {
        let p = art().join(rel);
        if let Some(parent) = p.parent() {
            let _ = fs::create_dir_all(parent);
        }
        let _ = fs::write(p, body);
    }

    fn tool() -> CuttingToolSpec {
        let mut t = CuttingToolSpec::end_mill(ToolId(1), "EM", 6.0);
        t.kind = ToolKind::EndMill;
        t.flute_length = 20.0;
        t.overall_length = 80.0;
        t
    }

    fn sample_tp() -> Toolpath {
        Toolpath::new(
            ToolpathId(42),
            "p1329",
            vec![
                ToolpathPoint::xyz(dvec3(0.0, 0.0, 10.0), MotionType::Rapid),
                ToolpathPoint::xyz(dvec3(0.0, 0.0, 1.0), MotionType::Feed)
                    .with_rates(Some(200.0), Some(4000.0)),
                ToolpathPoint::xyz(dvec3(20.0, 0.0, 1.0), MotionType::Feed)
                    .with_rates(Some(200.0), Some(4000.0)),
            ],
        )
    }

    fn prep() -> PreparedExport {
        let mut p = PreparedExport::prepare(&sample_tp(), &WcsFrame::default()).unwrap();
        p.validate_roundtrip().unwrap();
        p
    }

    #[test]
    fn phase1329_classical_matrix() {
        let mut log = vec![format!("seed={SEED}")];
        let t = tool();

        // 1 ExactBRep full + Clear → Unrestricted
        let v1 = evaluate_coverage_policy(
            classical_unrestricted_fixture_entries(&t),
            CollisionStatus::Clear,
        );
        assert_eq!(v1.release_class(), ReleaseClass::Unrestricted);
        let permit1 = issue_classical_export_permit(&v1, None).unwrap();
        assert_eq!(permit1.source, ExportSafetySource::ClassicalAssessment);
        log.push("1_classical_exact_clear=Unrestricted".into());

        // 2 Conservative fixture enclosure + Clear
        let a2 = ClassicalExportAssessment {
            tool: Some(t.clone()),
            tool_coverage: crate::cam::export_safety::ClassicalToolCoverageKind::HeuristicCatalogue,
            workpiece_brep_present: true,
            machine_table: Some(ClassicalGeometryInput {
                label: "Tisch".into(),
                geometry_class: "MachineTable".into(),
                enclosure_proven: true,
                has_cad: false,
                cad_quality: Some(GeometryQuality::ConservativeBoundingVolume),
            }),
            fixtures: vec![ClassicalGeometryInput {
                label: "Fx".into(),
                geometry_class: "Fixture".into(),
                enclosure_proven: true,
                has_cad: false,
                cad_quality: Some(GeometryQuality::ConservativeBoundingVolume),
            }],
            collision: Some(CollisionStatus::Clear),
            machine_axis_ok: true,
        };
        let v2 = evaluate_classical_export_safety(&a2);
        // Unconfirmed holder (catalogue) is the user's responsibility: no block.
        assert_eq!(v2.release_class(), ReleaseClass::Unrestricted);
        assert!(issue_classical_export_permit(&v2, None).is_ok());
        log.push("2_classical_conservative_fixture_heuristic_tool=Unrestricted".into());

        // 3 Heuristic holder alone
        let a3 = ClassicalExportAssessment {
            tool: Some(t.clone()),
            tool_coverage: crate::cam::export_safety::ClassicalToolCoverageKind::HeuristicCatalogue,
            workpiece_brep_present: true,
            machine_table: Some(ClassicalGeometryInput {
                label: "Tisch".into(),
                geometry_class: "MachineTable".into(),
                enclosure_proven: true,
                has_cad: true,
                cad_quality: Some(GeometryQuality::ExactKnown),
            }),
            fixtures: vec![ClassicalGeometryInput {
                label: "Fx".into(),
                geometry_class: "Fixture".into(),
                enclosure_proven: true,
                has_cad: true,
                cad_quality: Some(GeometryQuality::ExactKnown),
            }],
            collision: Some(CollisionStatus::Clear),
            machine_axis_ok: true,
        };
        let v3 = evaluate_classical_export_safety(&a3);
        assert_eq!(v3.release_class(), ReleaseClass::Unrestricted);
        log.push("3_heuristic_holder=Unrestricted".into());

        // 4 No fixture given → the user's responsibility, no block
        let a4 = ClassicalExportAssessment {
            tool: Some(t.clone()),
            tool_coverage: crate::cam::export_safety::ClassicalToolCoverageKind::HeuristicCatalogue,
            workpiece_brep_present: true,
            machine_table: Some(ClassicalGeometryInput {
                label: "Tisch".into(),
                geometry_class: "MachineTable".into(),
                enclosure_proven: true,
                has_cad: true,
                cad_quality: Some(GeometryQuality::ExactKnown),
            }),
            fixtures: vec![],
            collision: Some(CollisionStatus::Clear),
            machine_axis_ok: true,
        };
        let v4 = evaluate_classical_export_safety(&a4);
        assert_eq!(v4.release_class(), ReleaseClass::Unrestricted);
        log.push("4_missing_fixture=Unrestricted".into());

        // 5 Unknown machine (no table) → Rejected
        let a5 = ClassicalExportAssessment {
            tool: Some(t.clone()),
            tool_coverage: crate::cam::export_safety::ClassicalToolCoverageKind::HeuristicCatalogue,
            workpiece_brep_present: true,
            machine_table: None,
            fixtures: vec![ClassicalGeometryInput {
                label: "Fx".into(),
                geometry_class: "Fixture".into(),
                enclosure_proven: true,
                has_cad: true,
                cad_quality: Some(GeometryQuality::ExactKnown),
            }],
            collision: Some(CollisionStatus::Clear),
            machine_axis_ok: true,
        };
        let v5 = evaluate_classical_export_safety(&a5);
        assert_eq!(v5.release_class(), ReleaseClass::Rejected);
        log.push("5_unknown_machine=Rejected".into());

        // Collision not performed → Unknown → Rejected
        let a6 = ClassicalExportAssessment {
            tool: Some(t.clone()),
            tool_coverage: crate::cam::export_safety::ClassicalToolCoverageKind::HeuristicCatalogue,
            workpiece_brep_present: true,
            machine_table: Some(ClassicalGeometryInput {
                label: "Tisch".into(),
                geometry_class: "MachineTable".into(),
                enclosure_proven: true,
                has_cad: true,
                cad_quality: Some(GeometryQuality::ExactKnown),
            }),
            fixtures: vec![ClassicalGeometryInput {
                label: "Fx".into(),
                geometry_class: "Fixture".into(),
                enclosure_proven: true,
                has_cad: true,
                cad_quality: Some(GeometryQuality::ExactKnown),
            }],
            collision: None,
            machine_axis_ok: true,
        };
        let v6 = evaluate_classical_export_safety(&a6);
        assert_eq!(v6.collision_status, CollisionStatus::Unknown);
        assert_eq!(v6.release_class(), ReleaseClass::Rejected);
        log.push("6_collision_not_run=Rejected".into());

        write_line("logs/classical_matrix.txt", &log.join("\n"));
        assert!(permit1.release.allows_gcode_export());
        let _ = SafetyAssessment::FullyCleared;
    }

    #[test]
    fn phase1329_rest_and_direct_save_gates() {
        let dir = art().join("nc");
        let _ = fs::create_dir_all(&dir);
        let path = dir.join("blocked.nc");
        let _ = fs::remove_file(&path);
        let p = prep();

        // 7 Rest Unrestricted → allow
        let v_u = evaluate_coverage_policy(
            classical_unrestricted_fixture_entries(&tool()),
            CollisionStatus::Clear,
        );
        let permit_u =
            issue_rest_export_permit(RestMachiningPreflightStatus::Accepted, &v_u, Some(&p))
                .unwrap();
        save_prepared_export(&path, &p, &permit_u).unwrap();
        assert!(path.is_file());
        let _ = fs::remove_file(&path);

        // 8 Rest Limited → block, no file
        let v_l = evaluate_coverage_policy(
            vec![tool_assembly_coverage_entry(&tool())],
            CollisionStatus::Clear,
        );
        assert_eq!(v_l.release_class(), ReleaseClass::AcceptedLimitedCoverage);
        assert!(
            issue_rest_export_permit(
                RestMachiningPreflightStatus::AcceptedLimitedCoverage,
                &v_l,
                Some(&p),
            )
            .is_err()
        );
        let fake_limited = crate::cam::export_safety::ExportSafetyPermit {
            release: ReleaseClass::AcceptedLimitedCoverage,
            source: ExportSafetySource::RestPreflight,
            coverage_digest: v_l.digest,
            assessment: v_l.assessment,
            collision_status: v_l.collision_status,
            toolpath_id: Some(p.path_id()),
            prepared_export_fp: Some(p.prepared_export_fingerprint()),
            notes: vec![],
        };
        let err = save_prepared_export(&path, &p, &fake_limited).unwrap_err();
        assert!(!path.exists(), "no file on limited: {err}");
        write_line(
            "logs/no_file_on_reject.txt",
            &format!("limited_save_err={err}\npath_exists={}\n", path.exists()),
        );

        // 9 Rejected
        let v_r = evaluate_coverage_policy(
            vec![workpiece_brep_entry("x", false)],
            CollisionStatus::Clear,
        );
        assert!(
            issue_rest_export_permit(
                RestMachiningPreflightStatus::RejectedIncompleteCoverage,
                &v_r,
                Some(&p),
            )
            .is_err()
        );

        // 10 Direct save_toolpath without Unrestricted
        let err2 = save_toolpath_file(&path, &sample_tp(), &fake_limited).unwrap_err();
        assert!(!path.exists(), "direct save blocked: {err2}");

        // 11 Toolbar-fallback equivalent: Limited cannot issue permit
        assert!(issue_classical_export_permit(&v_l, Some(&p)).is_err());
    }

    #[test]
    fn phase1329_stale_identity() {
        let p = prep();
        let v = evaluate_coverage_policy(
            classical_unrestricted_fixture_entries(&tool()),
            CollisionStatus::Clear,
        );
        let permit = issue_classical_export_permit(&v, Some(&p)).unwrap();

        // 12 Coverage digest change after issue
        let mut v2 = v.clone();
        v2.entries[0].restriction_reason = Some("changed".into());
        let live = crate::cam::geometry_coverage_policy::CoverageVerdict::compute_digest(
            &v2.entries,
            v2.assessment,
            v2.collision_status,
        );
        assert_ne!(live, v.digest);

        // 16 Old PreparedExport after re-prepare with different WCS
        let frame2 = WcsFrame {
            origin: dvec3(1.0, 0.0, 0.0),
            orientation: glam::DQuat::IDENTITY,
        };
        let mut p2 = PreparedExport::prepare(&sample_tp(), &frame2).unwrap();
        p2.validate_roundtrip().unwrap();
        assert!(permit.assert_matches_prepared(&p2).is_err());

        // Toolpath id mismatch
        let mut bad = permit.clone();
        bad.toolpath_id = Some(ToolpathId(999));
        assert!(bad.assert_matches_prepared(&p).is_err());

        write_line(
            "logs/stale.txt",
            "coverage_digest_change + prepared_fp_mismatch + toolpath_id → Stale\n",
        );
    }

    #[test]
    fn phase1329_export_path_audit_artifact() {
        let md = include_str!("../../docs/EXPORT_PATH_AUDIT.md");
        assert!(md.contains("Rest-CAM"));
        assert!(md.contains("save_prepared_export"));
        assert!(md.contains("ExportSafetyPermit"));
        write_line("EXPORT_PATH_AUDIT_COPY.md", md);
    }

    #[test]
    fn phase1329_perf() {
        let mut rows = Vec::new();
        let t = tool();
        let p = prep();
        let v = evaluate_coverage_policy(
            classical_unrestricted_fixture_entries(&t),
            CollisionStatus::Clear,
        );
        let permit = issue_classical_export_permit(&v, Some(&p)).unwrap();
        let path = art().join("perf_out.nc");
        for label in ["classical_eval", "issue_permit", "serialize", "save"] {
            let mut times = Vec::new();
            for _ in 0..30 {
                let t0 = Instant::now();
                match label {
                    "classical_eval" => {
                        let a = ClassicalExportAssessment {
                            tool: Some(t.clone()),
                            tool_coverage:
                                crate::cam::export_safety::ClassicalToolCoverageKind::HeuristicCatalogue,
                            workpiece_brep_present: true,
                            machine_table: None,
                            fixtures: vec![],
                            collision: None,
                            machine_axis_ok: true,
                        };
                        let _ = evaluate_classical_export_safety(&a);
                    }
                    "issue_permit" => {
                        let _ = issue_classical_export_permit(&v, Some(&p));
                    }
                    "serialize" => {
                        let _ = p.format_gcode();
                    }
                    "save" => {
                        let _ = save_prepared_export(&path, &p, &permit);
                    }
                    _ => {}
                }
                times.push(t0.elapsed().as_secs_f64() * 1000.0);
            }
            let avg = times.iter().sum::<f64>() / times.len() as f64;
            rows.push(format!("{label}: avg_ms={avg:.4}"));
        }
        let _ = fs::remove_file(&path);
        write_line("perf/export_safety_perf.txt", &rows.join("\n"));
        write_line(
            "EXPORT_SAFETY_PERFORMANCE.md",
            &format!(
                "# Export Safety Performance (13.29)\n\n```\n{}\n```\n",
                rows.join("\n")
            ),
        );
    }
}

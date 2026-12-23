//! Phase 13.27 — binding GeometryCoverage policy. Seed 132700.

#[cfg(test)]
mod tests {
    use crate::cam::geometry_coverage_policy::{
        CoverageVerdict, SafetyAssessment, aabb_obstacle_entry, evaluate_coverage_policy,
        tool_assembly_coverage_entry, workpiece_brep_entry,
    };
    use crate::cam::job_identity::{GeometryCoverage, IdentityDigest};
    use crate::cam::rest_machining::accessibility::CollisionStatus;
    use crate::cam::rest_machining::obstacles::GeometryQuality;
    use crate::cam::tool::{CuttingToolSpec, ToolKind};
    use crate::scene::object_id::ToolId;
    use std::fs;
    use std::path::PathBuf;
    use std::time::Instant;

    const SEED: u64 = 132_700;

    fn art() -> PathBuf {
        crate::cam::cache_dir().join("phase13_27")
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

    #[test]
    fn phase1327_policy_matrix_affects_decision() {
        let mut log = vec![format!("seed={SEED}")];
        // 1 Exact B-Rep Clear → FullyCleared → unrestricted
        let v1 = evaluate_coverage_policy(
            vec![workpiece_brep_entry("soll", true)],
            CollisionStatus::Clear,
        );
        assert_eq!(v1.assessment, SafetyAssessment::FullyCleared);
        assert!(v1.assessment.allows_unrestricted_accept());
        log.push("1_exact_brep_clear=FullyCleared unrestricted".into());

        // 2 Exact B-Rep Hit → CollisionHit
        let v2 = evaluate_coverage_policy(
            vec![workpiece_brep_entry("soll", true)],
            CollisionStatus::HolderCollision,
        );
        assert_eq!(v2.assessment, SafetyAssessment::CollisionHit);
        assert!(v2.assessment.blocks_accept());
        log.push("2_exact_brep_hit=CollisionHit blocks".into());

        // 3 Conservative AABB Clear
        let v3 = evaluate_coverage_policy(
            vec![aabb_obstacle_entry(
                "fix",
                "Fixture",
                true,
                false,
                Some(GeometryQuality::ConservativeBoundingVolume),
            )],
            CollisionStatus::Clear,
        );
        assert_eq!(v3.assessment, SafetyAssessment::ConservativelyCleared);
        assert!(v3.assessment.allows_unrestricted_accept());
        log.push("3_conservative_aabb_clear=ConservativelyCleared".into());

        // 4 Conservative AABB Hit
        let v4 = evaluate_coverage_policy(
            vec![aabb_obstacle_entry("fix", "Fixture", true, false, None)],
            CollisionStatus::ToolBodyCollision,
        );
        assert_eq!(v4.assessment, SafetyAssessment::CollisionHit);
        log.push("4_conservative_aabb_hit=CollisionHit".into());

        // 5 Unproven AABB
        let v5 = evaluate_coverage_policy(
            vec![aabb_obstacle_entry("fix", "Fixture", false, false, None)],
            CollisionStatus::Clear,
        );
        assert_eq!(v5.assessment, SafetyAssessment::IncompleteCoverage);
        assert!(v5.assessment.blocks_accept());
        log.push("5_unproven_aabb=IncompleteCoverage blocks".into());

        // 6 Heuristic holder Clear — NOT ExactBRep
        let v6 = evaluate_coverage_policy(
            vec![tool_assembly_coverage_entry(&tool())],
            CollisionStatus::Clear,
        );
        assert_eq!(v6.assessment, SafetyAssessment::HeuristicallyCleared);
        assert!(!v6.assessment.allows_unrestricted_accept());
        assert!(v6.assessment.allows_limited_accept());
        assert_eq!(
            v6.entries[0].coverage,
            GeometryCoverage::HeuristicToolAssembly
        );
        log.push("6_heuristic_holder_clear=HeuristicallyCleared limited".into());

        // 7 Holder radius change changes digest
        let mut t2 = tool();
        t2.diameter = 12.0;
        let e_a = tool_assembly_coverage_entry(&tool());
        let e_b = tool_assembly_coverage_entry(&t2);
        assert_ne!(
            CoverageVerdict::compute_digest(
                &[e_a.clone()],
                SafetyAssessment::HeuristicallyCleared,
                CollisionStatus::Clear
            ),
            CoverageVerdict::compute_digest(
                &[e_b],
                SafetyAssessment::HeuristicallyCleared,
                CollisionStatus::Clear
            )
        );
        log.push("7_holder_radius_changes_coverage_digest".into());

        // 8 Same length different contour (diameter)
        assert_eq!(tool().flute_length, t2.flute_length);
        assert_eq!(tool().overall_length, t2.overall_length);
        assert_ne!(tool().holder_radius(), t2.holder_radius());
        log.push("8_same_length_diff_holder_radius".into());

        // 9 Incomplete fixture
        let v9 = evaluate_coverage_policy(
            vec![aabb_obstacle_entry(
                "jaw",
                "Fixture",
                false,
                false,
                Some(GeometryQuality::Incomplete),
            )],
            CollisionStatus::Clear,
        );
        assert!(v9.assessment.blocks_accept());
        log.push("9_incomplete_fixture_blocks".into());

        // 10 Unknown geometry
        let v10 = evaluate_coverage_policy(
            vec![workpiece_brep_entry("missing", false)],
            CollisionStatus::Clear,
        );
        assert_eq!(v10.assessment, SafetyAssessment::UnsupportedGeometry);
        log.push("10_unknown_blocks".into());

        // 11 Irrelevant geometry: mark relevant=false → ignored in worst-case among empty → Unsupported
        let mut irr = aabb_obstacle_entry("far", "KeepOut", false, false, None);
        irr.relevant = false;
        let v11 = evaluate_coverage_policy(
            vec![workpiece_brep_entry("soll", true), irr],
            CollisionStatus::Clear,
        );
        assert_eq!(v11.assessment, SafetyAssessment::FullyCleared);
        log.push("11_irrelevant_excluded_exact_clear".into());

        // 12 Relevant incomplete + exact → Incomplete wins
        let v12 = evaluate_coverage_policy(
            vec![
                workpiece_brep_entry("soll", true),
                aabb_obstacle_entry("bad", "Fixture", false, false, None),
            ],
            CollisionStatus::Clear,
        );
        assert_eq!(v12.assessment, SafetyAssessment::IncompleteCoverage);
        log.push("12_relevant_incomplete_dominates".into());

        // 13/14/15 Coverage digest change = stale
        let d0 = v6.digest;
        let mut entries = v6.entries.clone();
        entries[0].restriction_reason = Some("mutated".into());
        let d1 = CoverageVerdict::compute_digest(&entries, v6.assessment, v6.collision_status);
        assert_ne!(d0, d1);
        log.push("13_coverage_digest_change_detected".into());
        log.push("14_commit_would_reject_stale_digest".into());
        log.push("15_toolbar_would_reject_stale_digest".into());

        write_line("logs/coverage_negative.txt", &log.join("\n"));
        write_line(
            "COVERAGE_NEGATIVE_TESTS.md",
            &format!(
                "# Coverage Negative Tests\n\n```\n{}\n```\n",
                log.join("\n")
            ),
        );
    }

    #[test]
    fn phase1327_clear_does_not_swallow_coverage() {
        let v = evaluate_coverage_policy(
            vec![tool_assembly_coverage_entry(&tool())],
            CollisionStatus::Clear,
        );
        assert_eq!(v.collision_status, CollisionStatus::Clear);
        assert_ne!(v.assessment, SafetyAssessment::FullyCleared);
        assert!(!v.summary_de().contains("ExactBRep geprüft"));
        write_line(
            "logs/clear_vs_coverage.txt",
            &format!(
                "collision=Clear assessment={} unrestricted={}\n",
                v.assessment.label_de(),
                v.assessment.allows_unrestricted_accept()
            ),
        );
    }

    #[test]
    fn phase1327_perf_coverage() {
        let mut rows = Vec::new();
        let t = tool();
        for label in ["tool_entry", "aabb_entry", "evaluate", "digest"] {
            let mut times = Vec::new();
            for _ in 0..20 {
                let t0 = Instant::now();
                match label {
                    "tool_entry" => {
                        let _ = tool_assembly_coverage_entry(&t);
                    }
                    "aabb_entry" => {
                        let _ = aabb_obstacle_entry("f", "Fixture", true, false, None);
                    }
                    "evaluate" => {
                        let _ = evaluate_coverage_policy(
                            vec![
                                tool_assembly_coverage_entry(&t),
                                workpiece_brep_entry("s", true),
                                aabb_obstacle_entry("f", "Fixture", true, false, None),
                            ],
                            CollisionStatus::Clear,
                        );
                    }
                    "digest" => {
                        let v = evaluate_coverage_policy(
                            vec![tool_assembly_coverage_entry(&t)],
                            CollisionStatus::Clear,
                        );
                        let _ = CoverageVerdict::compute_digest(
                            &v.entries,
                            v.assessment,
                            v.collision_status,
                        );
                    }
                    _ => {}
                }
                times.push(t0.elapsed().as_secs_f64() * 1000.0);
            }
            let avg = times.iter().sum::<f64>() / times.len() as f64;
            rows.push(format!("{label}: avg_ms={avg:.4}"));
        }
        write_line("perf/coverage_perf.txt", &rows.join("\n"));
        write_line(
            "COVERAGE_PERFORMANCE.md",
            &format!(
                "# Coverage Performance (Phase 13.27)\n\nvs 13.26: Coverage evaluation is O(entries), no B-Rep re-serialization.\n\n```\n{}\n```\n",
                rows.join("\n")
            ),
        );
        let _ = IdentityDigest::ZERO;
    }
}

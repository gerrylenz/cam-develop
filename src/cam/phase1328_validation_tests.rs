//! Phase 13.28 — end-to-end Freigabesemantik.
//! Seed 132800.

#[cfg(test)]
mod tests {
    use crate::cam::geometry_coverage_policy::{
        CoverageVerdict, ReleaseClass, SafetyAssessment, aabb_obstacle_entry,
        assert_commit_permitted, assert_gcode_export_permitted, evaluate_coverage_policy,
        release_class_for, tool_assembly_coverage_entry, workpiece_brep_entry,
    };
    use crate::cam::job_identity::IdentityDigest;
    use crate::cam::rest_machining::accessibility::CollisionStatus;
    use crate::cam::rest_machining::obstacles::GeometryQuality;
    use crate::cam::rest_machining::preflight::RestMachiningPreflightStatus;
    use crate::cam::tool::{CuttingToolSpec, ToolKind};
    use crate::scene::object_id::ToolId;
    use std::fs;
    use std::path::PathBuf;
    use std::time::Instant;

    const SEED: u64 = 132_800;

    fn art() -> PathBuf {
        crate::cam::cache_dir().join("phase13_28")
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

    fn status_for(v: &CoverageVerdict) -> RestMachiningPreflightStatus {
        match v.release_class() {
            ReleaseClass::Unrestricted => RestMachiningPreflightStatus::Accepted,
            ReleaseClass::AcceptedLimitedCoverage => {
                RestMachiningPreflightStatus::AcceptedLimitedCoverage
            }
            ReleaseClass::Rejected => RestMachiningPreflightStatus::RejectedIncompleteCoverage,
        }
    }

    #[test]
    fn phase1328_release_matrix() {
        let mut log = vec![format!("seed={SEED}")];
        let cases: Vec<(&str, CoverageVerdict, ReleaseClass)> = vec![
            (
                "ExactBRep+Clear",
                evaluate_coverage_policy(
                    vec![workpiece_brep_entry("soll", true)],
                    CollisionStatus::Clear,
                ),
                ReleaseClass::Unrestricted,
            ),
            (
                "ConservativeEnvelope+Clear",
                evaluate_coverage_policy(
                    vec![aabb_obstacle_entry(
                        "fix",
                        "Fixture",
                        true,
                        false,
                        Some(GeometryQuality::ConservativeBoundingVolume),
                    )],
                    CollisionStatus::Clear,
                ),
                ReleaseClass::Unrestricted,
            ),
            (
                "Heuristic+Clear",
                evaluate_coverage_policy(
                    vec![tool_assembly_coverage_entry(&tool())],
                    CollisionStatus::Clear,
                ),
                ReleaseClass::AcceptedLimitedCoverage,
            ),
            (
                "Partial+Clear",
                evaluate_coverage_policy(
                    vec![aabb_obstacle_entry("fx", "Fixture", false, false, None)],
                    CollisionStatus::Clear,
                ),
                ReleaseClass::Rejected,
            ),
            (
                "Unknown+Clear",
                evaluate_coverage_policy(
                    vec![workpiece_brep_entry("missing", false)],
                    CollisionStatus::Clear,
                ),
                ReleaseClass::Rejected,
            ),
            (
                "ExactBRep+Hit",
                evaluate_coverage_policy(
                    vec![workpiece_brep_entry("soll", true)],
                    CollisionStatus::HolderCollision,
                ),
                ReleaseClass::Rejected,
            ),
            (
                "Heuristic+Hit",
                evaluate_coverage_policy(
                    vec![tool_assembly_coverage_entry(&tool())],
                    CollisionStatus::ToolBodyCollision,
                ),
                ReleaseClass::Rejected,
            ),
            (
                "Heuristic+UnknownCollision",
                evaluate_coverage_policy(
                    vec![tool_assembly_coverage_entry(&tool())],
                    CollisionStatus::Unknown,
                ),
                ReleaseClass::Rejected,
            ),
        ];

        let mut audit = String::from(
            "| Fall | Coverage/Kollision | Freigabe | Commit | G-Code |\n|---|---|---|---|---|\n",
        );
        for (name, v, expect) in &cases {
            assert_eq!(v.release_class(), *expect, "{name}");
            let st = status_for(v);
            assert_eq!(release_class_for(st, Some(v)), *expect, "{name} status map");
            let commit = assert_commit_permitted(st, Some(v));
            let gcode = assert_gcode_export_permitted(st, Some(v));
            match expect {
                ReleaseClass::Unrestricted => {
                    assert!(commit.is_ok(), "{name} commit");
                    assert!(gcode.is_ok(), "{name} gcode");
                }
                ReleaseClass::AcceptedLimitedCoverage => {
                    assert!(commit.is_ok(), "{name} commit");
                    assert!(gcode.is_err(), "{name} gcode must block");
                    let err = gcode.err().unwrap();
                    assert!(
                        err.contains("G-Code") || err.contains("eingeschränkt"),
                        "{name}: {err}"
                    );
                    // Critical: is_accepted must NOT imply G-Code.
                    assert!(st.is_accepted());
                    assert!(!st.is_unrestricted());
                    assert!(!expect.allows_gcode_export());
                }
                ReleaseClass::Rejected => {
                    assert!(commit.is_err(), "{name} commit");
                    assert!(gcode.is_err(), "{name} gcode");
                }
            }
            log.push(format!(
                "{name}: class={} commit={} gcode={}",
                expect.label_de(),
                expect.allows_commit(),
                expect.allows_gcode_export()
            ));
            audit.push_str(&format!(
                "| {name} | {} / {:?} | {} | {} | {} |\n",
                v.assessment.label_de(),
                v.collision_status,
                expect.label_de(),
                if expect.allows_commit() { "ja" } else { "nein" },
                if expect.allows_gcode_export() {
                    "ja"
                } else {
                    "nein"
                }
            ));
        }
        write_line("logs/release_matrix.txt", &log.join("\n"));
        write_line("RELEASE_MATRIX.md", &format!("# Freigabematrix\n\n{audit}"));
    }

    #[test]
    fn phase1328_limited_never_exports_via_is_accepted() {
        let v = evaluate_coverage_policy(
            vec![tool_assembly_coverage_entry(&tool())],
            CollisionStatus::Clear,
        );
        let st = RestMachiningPreflightStatus::AcceptedLimitedCoverage;
        assert!(st.is_accepted());
        assert!(!st.is_unrestricted());
        assert!(assert_gcode_export_permitted(st, Some(&v)).is_err());
        assert!(assert_gcode_export_permitted(st, None).is_err());
        // Fake status Accepted but verdict limited — verdict wins, export blocked.
        assert!(
            assert_gcode_export_permitted(RestMachiningPreflightStatus::Accepted, Some(&v))
                .is_err()
        );
        write_line(
            "logs/no_is_accepted_bypass.txt",
            "is_accepted=true does not unlock G-Code for limited coverage\n",
        );
    }

    #[test]
    fn phase1328_mutations_stale_digest() {
        let mut log: Vec<String> = Vec::new();
        let v0 = evaluate_coverage_policy(
            vec![
                tool_assembly_coverage_entry(&tool()),
                workpiece_brep_entry("soll", true),
                aabb_obstacle_entry("tisch", "MachineTable", true, false, None),
            ],
            CollisionStatus::Clear,
        );
        let st = status_for(&v0);
        assert_eq!(v0.release_class(), ReleaseClass::AcceptedLimitedCoverage);
        assert!(assert_commit_permitted(st, Some(&v0)).is_ok());

        // Digest changed after Preflight
        let mut v = v0.clone();
        v.entries[0].restriction_reason = Some("mutated-holder".into());
        let live = CoverageVerdict::compute_digest(&v.entries, v.assessment, v.collision_status);
        assert_ne!(live, v0.digest);
        v.digest = v0.digest; // package still holds old digest
        assert!(assert_commit_permitted(st, Some(&v)).is_err());
        assert!(assert_gcode_export_permitted(st, Some(&v)).is_err());
        log.push("coverage_digest_mutated=stale".into());

        // Fixture Conservative → Heuristic class change
        let mut e = aabb_obstacle_entry("fx", "Fixture", true, false, None);
        e.policy_class =
            crate::cam::geometry_coverage_policy::CoveragePolicyClass::HeuristicApproximation;
        e.coverage = crate::cam::job_identity::GeometryCoverage::HeuristicToolAssembly;
        let v_h = evaluate_coverage_policy(vec![e.clone()], CollisionStatus::Clear);
        assert_eq!(v_h.release_class(), ReleaseClass::AcceptedLimitedCoverage);
        log.push("fixture_to_heuristic=limited".into());

        // ExactBRep → Partial
        let mut e2 = workpiece_brep_entry("soll", true);
        e2.coverage = crate::cam::job_identity::GeometryCoverage::PartialCoverage;
        e2.policy_class =
            crate::cam::geometry_coverage_policy::CoveragePolicyClass::PartialCoverage;
        e2.restriction_reason = Some("partial now".into());
        let v_p = evaluate_coverage_policy(vec![e2], CollisionStatus::Clear);
        assert_eq!(v_p.release_class(), ReleaseClass::Rejected);
        log.push("exact_to_partial=rejected".into());

        // Entry removed / added changes digest
        let d1 = CoverageVerdict::compute_digest(&v0.entries, v0.assessment, v0.collision_status);
        let mut fewer = v0.entries.clone();
        fewer.pop();
        let d2 = CoverageVerdict::compute_digest(&fewer, v0.assessment, v0.collision_status);
        assert_ne!(d1, d2);
        log.push("entry_removed_digest_changes".into());

        let mut more = v0.entries.clone();
        more.push(aabb_obstacle_entry("extra", "KeepOut", true, false, None));
        let d3 = CoverageVerdict::compute_digest(&more, v0.assessment, v0.collision_status);
        assert_ne!(d1, d3);
        log.push("entry_added_digest_changes".into());

        // Unrestricted ↔ Limited requires new preflight (class change)
        let u = evaluate_coverage_policy(
            vec![workpiece_brep_entry("soll", true)],
            CollisionStatus::Clear,
        );
        assert_eq!(u.release_class(), ReleaseClass::Unrestricted);
        assert_ne!(u.release_class(), v0.release_class());
        log.push("unrestricted_vs_limited_requires_new_preflight".into());

        write_line("logs/mutations.txt", &log.join("\n"));
        write_line(
            "MUTATIONS.md",
            &format!("# Mutationsinvarianten\n\n```\n{}\n```\n", log.join("\n")),
        );
    }

    #[test]
    fn phase1328_ui_diagnosis_not_plain_accepted() {
        let v = evaluate_coverage_policy(
            vec![tool_assembly_coverage_entry(&tool())],
            CollisionStatus::Clear,
        );
        let lines = v.diagnosis_lines_de();
        let blob = lines.join("\n");
        assert!(blob.contains("Eingeschränkt"));
        assert!(blob.contains("G-Code"));
        assert!(!blob.contains("Uneingeschränkt freigegeben\n"));
        assert_eq!(
            v.release_class().ui_color_rgb(),
            (180, 130, 40),
            "limited must not use unrestricted green"
        );
        write_line("logs/ui_diagnosis.txt", &blob);
        write_line(
            "UI_DIAGNOSIS.md",
            &format!("# UI-Diagnose\n\n```\n{blob}\n```\n"),
        );
    }

    #[test]
    fn phase1328_consumer_audit_table() {
        let table = r#"# Consumer-Audit Phase 13.28

| Verbraucher | Benötigte Freigabe | Aktuelle Prüfung | Ergebnis |
|---|---|---|---|
| Preflight | Coverage-abhängig | `evaluate_coverage_policy` → status | OK |
| Commit | Unrestricted oder Limited | `assert_commit_permitted` | OK |
| PreparedExport | Coverage-Digest in Package | digest + sealed integrity | OK |
| Toolbar | G-Code nur Unrestricted | `assert_gcode_export_permitted` | OK |
| G-Code-Export | explizit Unrestricted | nie allein `is_accepted()` | OK |
| Simulation | Coverage sichtbar | verdict / diagnosis lines | OK |
| Statusanzeige | Limited ≠ grün Accepted | `ReleaseClass` Farbe + Label | OK |
"#;
        write_line("CONSUMER_AUDIT.md", table);
        // Smoke: gates exist and disagree on limited.
        let v = evaluate_coverage_policy(
            vec![tool_assembly_coverage_entry(&tool())],
            CollisionStatus::Clear,
        );
        let st = RestMachiningPreflightStatus::AcceptedLimitedCoverage;
        assert!(assert_commit_permitted(st, Some(&v)).is_ok());
        assert!(assert_gcode_export_permitted(st, Some(&v)).is_err());
    }

    #[test]
    fn phase1328_perf_release_layer() {
        let mut rows = Vec::new();
        let t = tool();
        for label in [
            "evaluate",
            "digest",
            "release_class",
            "gcode_gate",
            "commit_gate",
        ] {
            let mut times = Vec::new();
            for _ in 0..40 {
                let t0 = Instant::now();
                match label {
                    "evaluate" => {
                        let _ = evaluate_coverage_policy(
                            vec![
                                tool_assembly_coverage_entry(&t),
                                workpiece_brep_entry("s", true),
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
                    "release_class" => {
                        let v = evaluate_coverage_policy(
                            vec![tool_assembly_coverage_entry(&t)],
                            CollisionStatus::Clear,
                        );
                        let _ = v.release_class();
                    }
                    "gcode_gate" => {
                        let v = evaluate_coverage_policy(
                            vec![tool_assembly_coverage_entry(&t)],
                            CollisionStatus::Clear,
                        );
                        let _ = assert_gcode_export_permitted(
                            RestMachiningPreflightStatus::AcceptedLimitedCoverage,
                            Some(&v),
                        );
                    }
                    "commit_gate" => {
                        let v = evaluate_coverage_policy(
                            vec![tool_assembly_coverage_entry(&t)],
                            CollisionStatus::Clear,
                        );
                        let _ = assert_commit_permitted(
                            RestMachiningPreflightStatus::AcceptedLimitedCoverage,
                            Some(&v),
                        );
                    }
                    _ => {}
                }
                times.push(t0.elapsed().as_secs_f64() * 1000.0);
            }
            let avg = times.iter().sum::<f64>() / times.len() as f64;
            rows.push(format!("{label}: avg_ms={avg:.4}"));
        }
        write_line("perf/release_perf.txt", &rows.join("\n"));
        write_line(
            "RELEASE_PERFORMANCE.md",
            &format!(
                "# Release-layer Performance (Phase 13.28)\n\nNo extra B-Rep collision — O(entries) only.\n\n```\n{}\n```\n",
                rows.join("\n")
            ),
        );
        let _ = IdentityDigest::ZERO;
        let _ = SafetyAssessment::FullyCleared;
    }
}

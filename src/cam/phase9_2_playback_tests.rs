//! Phase 9.2: Playback HF sync, diagnostics, keep-out status, no new engine.

#[cfg(test)]
mod tests {
    use crate::cad::kernel::OcctKernel;
    use crate::cad::step_importer::StepImporter;
    use crate::cam::engine::CamEngine;
    use crate::cam::feasibility::FeasibilityStatus;
    use crate::cam::operations::OperationKind;
    use crate::cam::session::CamSession;
    use crate::cam::toolpath::MotionType;
    use crate::scene::object_id::ToolpathId;
    use std::path::{Path, PathBuf};

    fn phase9_dir() -> PathBuf {
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/phase9")
    }

    fn fixtures() -> Vec<&'static str> {
        vec![
            "pocket_tilt_20",
            "pocket_tilt_island_20",
            "slot_tilt_20",
            "outer_tilt_20",
            "inner_tilt_20",
            "adaptive_tilt_20",
            "multi_orient",
        ]
    }

    fn count_motion(tp: &crate::cam::toolpath::Toolpath, m: MotionType) -> usize {
        tp.points.windows(2).filter(|w| w[1].motion == m).count()
    }

    /// Snapshot HF at progress 0 / mid / 1 for the active path (true material contact).
    fn playback_hf_diag(cam: &mut CamSession, path_id: ToolpathId) -> String {
        // Phase 9.2 single-bahn diagnosis (not cumulative multi-op).
        cam.playback_cumulative = false;
        cam.active_toolpath = Some(path_id);
        if let Some(f) = cam.toolpath_cut_frame(path_id) {
            cam.heightfield_frame = Some(f);
        }
        let tp = cam.toolpaths.get(&path_id).cloned().expect("path");
        let feeds = count_motion(&tp, MotionType::Feed);
        let rapids = count_motion(&tp, MotionType::Rapid);

        cam.playback.progress = 0.0;
        cam.playback.playing = false;
        cam.rebuild_heightfield(true);
        let (sum0, cells0, max0) = cam
            .heightfield
            .as_ref()
            .map(|hf| {
                (
                    hf.height_sum(),
                    hf.changed_cell_count(),
                    hf.max_removal_depth(),
                )
            })
            .unwrap_or((0.0, 0, 0.0));

        cam.playback.progress = 0.5;
        cam.rebuild_heightfield(false);
        let (sum_m, cells_m, max_m) = cam
            .heightfield
            .as_ref()
            .map(|hf| {
                (
                    hf.height_sum(),
                    hf.changed_cell_count(),
                    hf.max_removal_depth(),
                )
            })
            .unwrap_or((0.0, 0, 0.0));

        cam.playback.progress = 1.0;
        cam.rebuild_heightfield(false);
        let (sum_e, cells_e, max_e) = cam
            .heightfield
            .as_ref()
            .map(|hf| {
                (
                    hf.height_sum(),
                    hf.changed_cell_count(),
                    hf.max_removal_depth(),
                )
            })
            .unwrap_or((0.0, 0, 0.0));

        let contact = cells_e > 0 && max_e > 1e-3;
        format!(
            "path={} feeds={feeds} rapids={rapids}\n\
             progress=0.0 sum={sum0:.1} cells={cells0} max_depth={max0:.3}\n\
             progress=0.5 sum={sum_m:.1} cells={cells_m} max_depth={max_m:.3}\n\
             progress=1.0 sum={sum_e:.1} cells={cells_e} max_depth={max_e:.3}\n\
             material_contact={contact} delta_cells_end_vs_start={} delta_sum={:.1}\n",
            tp.name,
            cells_e.saturating_sub(cells0),
            sum0 - sum_e
        )
    }

    fn run_pipeline(step: &Path) -> (CamSession, CamEngine, crate::cam::session::GuiPlanReport) {
        let (mut doc, mut scene) = StepImporter::new(OcctKernel::new())
            .import(step, 0.2)
            .unwrap_or_else(|e| panic!("import {}: {e}", step.display()));
        let mut engine = CamEngine::new();
        engine
            .run_recognition(&mut doc)
            .unwrap_or_else(|e| panic!("recognize: {e}"));
        let mut cam = CamSession::new();
        // The built-in table: independent of the user's tool table.
        cam.tool_library = crate::cam::tool_library::ToolLibrary::default();
        let report = cam
            .run_gui_plan_pipeline(&mut engine, &mut scene, doc.bounding_box, true)
            .unwrap_or_else(|e| panic!("pipeline: {e}"));
        (cam, engine, report)
    }

    #[test]
    fn phase92_playback_hf_diagnosis_all_fixtures() {
        let dir = phase9_dir();
        let out_dir = crate::cam::cache_dir().join("phase9/playback_diag");
        let _ = std::fs::create_dir_all(&out_dir);
        let mut summary = String::new();
        for name in fixtures() {
            let step = dir.join(format!("{name}.step"));
            if !step.exists() {
                summary.push_str(&format!("{name}: MISSING STEP\n"));
                continue;
            }
            let (mut cam, engine, report) = run_pipeline(&step);
            let mut body = format!(
                "fixture={name}\n{}\nplanning={}\npaths_failed={}\n",
                report.status_line(),
                report.planning_completeness(),
                report.paths_failed
            );
            // Prefer a pocket / contour / adaptive path with feed contact.
            let mut preferred: Vec<ToolpathId> = engine
                .operations
                .iter()
                .filter(|o| {
                    matches!(
                        o.kind,
                        OperationKind::PocketMilling
                            | OperationKind::ContourMilling
                            | OperationKind::AdaptiveClearing
                            | OperationKind::SlotMilling
                    ) && o.toolpath_id.is_some()
                })
                .filter_map(|o| o.toolpath_id)
                .collect();
            if preferred.is_empty() {
                preferred = cam.toolpaths.keys().copied().collect();
            }
            let mut any_contact = false;
            for tid in preferred.iter().take(3) {
                let diag = playback_hf_diag(&mut cam, *tid);
                if diag.contains("material_contact=true") {
                    any_contact = true;
                }
                body.push_str(&diag);
                body.push('\n');
            }
            // Rejected ops must not have a toolpath_id.
            for op in &engine.operations {
                let rejected = op
                    .strategy_notes
                    .iter()
                    .any(|n| n.starts_with("Bahn verworfen:"));
                if rejected {
                    assert!(
                        op.toolpath_id.is_none(),
                        "{name}: rejected op {} still has toolpath",
                        op.name
                    );
                    assert!(
                        matches!(
                            op.feasibility,
                            FeasibilityStatus::Limited | FeasibilityStatus::Infeasible
                        ),
                        "{name}: rejected op {} status {:?}",
                        op.name,
                        op.feasibility
                    );
                    body.push_str(&format!(
                        "REJECTED_OP {} {:?} notes={:?}\n",
                        op.name, op.feasibility, op.strategy_notes
                    ));
                }
            }
            body.push_str(&format!(
                "any_material_contact_among_sampled={any_contact}\n"
            ));
            let _ = std::fs::write(out_dir.join(format!("{name}.txt")), &body);
            summary.push_str(&format!(
                "{name}: paths={}/{} failed={} contact={any_contact} plan={}\n",
                report.toolpaths,
                report.toolpaths + report.paths_failed,
                report.paths_failed,
                report.planning_completeness()
            ));
            // Fixtures with pocket/slot/contour ops should show HF contact on at least one path.
            if name.contains("pocket") || name.contains("slot") || name == "outer_tilt_20" {
                assert!(
                    any_contact,
                    "{name}: expected material contact on playback HF"
                );
            }
        }
        let _ = std::fs::write(out_dir.join("summary.txt"), &summary);
        eprintln!("{summary}");
    }

    #[test]
    fn phase92_multi_orient_keepout_status_partial_plan() {
        let step = phase9_dir().join("multi_orient.step");
        let (cam, engine, report) = run_pipeline(&step);
        // Phase 14.25: Contour void release can clear the historical Contour keep-out
        // reject (holes were fail-closed keep-outs). Full plan is then expected.
        // M38: the duplicate inner contour (pocket floor outline, rejected by the
        // M36 guard for an 8.6 mm plunge) is no feature any more — 8 → 7 jobs.
        // A job whose material an earlier one already removed („Nichts zu
        // fräsen“, e.g. Planfräsen F5 after Stock-Räumen F5) is covered too.
        let nothing_left = engine
            .operations
            .iter()
            .filter(|o| o.strategy_notes.iter().any(|n| n.starts_with("Nichts zu fräsen")))
            .count();
        // Taschenfräsen in one operation: every operation with a tool is a job.
        let jobs = engine.operations.iter().filter(|o| o.tool_id.is_some()).count();
        assert!(
            report.toolpaths + report.paths_failed + nothing_left >= jobs,
            "paths+failed+nothing left should cover jobs: {}+{}+{nothing_left}",
            report.toolpaths,
            report.paths_failed
        );
        assert!(report.toolpaths >= jobs.saturating_sub(1), "valid paths should remain");
        if report.paths_failed == 0 {
            assert_eq!(
                report.planning_completeness(),
                "vollständig geplant",
                "{}",
                report.status_line()
            );
        } else {
            assert_eq!(
                report.planning_completeness(),
                "teilweise geplant",
                "{}",
                report.status_line()
            );
            let rejected: Vec<_> = engine
                .operations
                .iter()
                .filter(|o| {
                    o.strategy_notes
                        .iter()
                        .any(|n| n.contains("Keep-out") || n.contains("Bahn verworfen"))
                })
                .collect();
            assert!(
                !rejected.is_empty(),
                "paths_failed>0 but no op annotated with Keep-out reject"
            );
            for op in &rejected {
                assert!(op.toolpath_id.is_none());
                assert!(!cam.toolpaths.values().any(|tp| {
                    engine
                        .operations
                        .iter()
                        .any(|o| o.toolpath_id == Some(tp.id) && o.id == op.id)
                }));
            }
        }
    }

    #[test]
    fn phase92_playback_end_changes_hf_vs_start() {
        let step = phase9_dir().join("pocket_tilt_20.step");
        let (mut cam, engine, _) = run_pipeline(&step);
        let tid = engine
            .operations
            .iter()
            .find(|o| o.kind == OperationKind::PocketMilling && o.toolpath_id.is_some())
            .and_then(|o| o.toolpath_id)
            .expect("pocket path");
        cam.playback_cumulative = false;
        cam.active_toolpath = Some(tid);
        if let Some(f) = cam.toolpath_cut_frame(tid) {
            cam.heightfield_frame = Some(f);
        }
        cam.jump_to_start();
        let start_cells = cam
            .heightfield
            .as_ref()
            .map(|hf| hf.changed_cell_count())
            .unwrap_or(0);
        let start_sum = cam
            .heightfield
            .as_ref()
            .map(|hf| hf.height_sum())
            .unwrap_or(0.0);
        cam.jump_to_end();
        let end_cells = cam
            .heightfield
            .as_ref()
            .map(|hf| hf.changed_cell_count())
            .unwrap_or(0);
        let end_sum = cam
            .heightfield
            .as_ref()
            .map(|hf| hf.height_sum())
            .unwrap_or(0.0);
        assert!(
            end_cells > start_cells,
            "End should remove more cells than Start ({end_cells} vs {start_cells})"
        );
        assert!(
            end_sum < start_sum - 1.0,
            "End height sum should drop ({end_sum} vs {start_sum})"
        );
        // Frame must match the pocket path (inclined).
        let frame = cam.toolpath_cut_frame(tid).expect("frame");
        assert!(
            frame.z.z < 0.99,
            "pocket frame should be tilted, z.z={}",
            frame.z.z
        );
        assert!(
            cam.heightfield
                .as_ref()
                .map(|hf| hf.frame_matches(&frame))
                .unwrap_or(false),
            "HF frame must match active pocket CutFrame after End"
        );
    }
}

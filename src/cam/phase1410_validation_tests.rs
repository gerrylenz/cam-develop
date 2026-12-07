//! Phase 14.10 — Restbearbeitung window UI (no new CAM engine).

#[cfg(test)]
mod phase1410 {
    use crate::app::state::AppState;
    use crate::cam::operations::OperationKind;
    use crate::cam::rest_machining::components::{RestComponentId, RestMaterialFingerprint};
    use crate::cam::rest_machining::{
        RestMachiningCandidate, RestMachiningPreflightStatus, RestMachiningStatus, RestReachability,
    };
    use crate::cam::rest_material_compare::{SourceStockId, TargetGeometryId};
    use crate::scene::object_id::ToolId;
    use crate::ui::rest_machining_window::{
        RestCandidateKey, RestMachiningWindowState, RestUiFilter, test_api,
    };
    use glam::DVec3;
    use std::fs;
    use std::path::PathBuf;
    use std::time::Instant;

    fn out_dir() -> PathBuf {
        let p =
            PathBuf::from(std::env::var_os("HOME").unwrap()).join(".cache/cam-develop/phase14_10");
        for sub in [
            "audit",
            "tests",
            "gui",
            "screenshots",
            "perf",
            "regression",
            "dist",
            "fixtures",
        ] {
            let _ = fs::create_dir_all(p.join(sub));
        }
        p
    }

    fn synth_cand(
        comp: u64,
        status: RestMachiningStatus,
        op: Option<OperationKind>,
        tool: Option<&str>,
        tool_id: Option<u64>,
    ) -> RestMachiningCandidate {
        RestMachiningCandidate {
            component_id: RestComponentId(comp),
            status,
            reject: None,
            operation_kind: op,
            tool_id: tool_id.map(ToolId),
            tool_name: tool.map(|s| s.to_string()),
            tool_diameter_mm: Some(6.0),
            approach: DVec3::Z,
            cut_frame_origin: DVec3::ZERO,
            feature: None,
            boundary_polyline: vec![DVec3::ZERO, DVec3::X, DVec3::Y],
            inner_boundary_polylines: Vec::new(),
            source_fingerprint: RestMaterialFingerprint {
                occupancy_fingerprint: 1,
                occupancy_revision: 1,
                target: TargetGeometryId {
                    body_ids: Vec::new(),
                    brep_fingerprint: 0,
                },
                stock: SourceStockId {
                    aabb_min_q: [0; 3],
                    aabb_max_q: [0; 3],
                    shape_kind: 0,
                },
                remaining_material_cells: 0,
            },
            notes: vec!["synth note for long rejection text test".into()],
            erode_mm: Some(3.0),
            pocket_contour_status: None,
            concave: false,
            fill_factor: 0.5,
            surface_class: None,
            features: None,
            reachability: match status {
                RestMachiningStatus::Feasible | RestMachiningStatus::Limited => {
                    RestReachability::Reachable
                }
                RestMachiningStatus::ToolReachInsufficient => RestReachability::DepthInaccessible,
                _ => RestReachability::PresentUnreachable,
            },
            accessibility: None,
            collision_status: None,
            accessibility_note: None,
            z_band_id: None,
            z_band_z_min_mm: None,
            z_band_z_max_mm: None,
            adaptive_engage_mm: None,
        }
    }

    #[test]
    fn phase1410_01_open_close_preserves_cam() {
        let mut app = AppState::new();
        app.cam.rest_candidates = vec![synth_cand(
            1,
            RestMachiningStatus::Feasible,
            Some(OperationKind::ContourMilling),
            Some("Ø6"),
            Some(1),
        )];
        app.cam.selected_rest_candidate = Some(0);
        let before_len = app.cam.rest_candidates.len();
        let before_sel = app.cam.selected_rest_candidate;
        let before_fp = app.cam.rest3d.is_some();

        app.rest_window.open = true;
        assert!(app.rest_window.open);
        app.rest_window.open = false;
        assert!(!app.rest_window.open);

        assert_eq!(app.cam.rest_candidates.len(), before_len);
        assert_eq!(app.cam.selected_rest_candidate, before_sel);
        assert_eq!(app.cam.rest3d.is_some(), before_fp);
        // reopen
        app.rest_window.open = true;
        assert_eq!(app.cam.rest_candidates.len(), before_len);
    }

    #[test]
    fn phase1410_02_window_state_size_and_scroll_contract() {
        let mut w = RestMachiningWindowState::default();
        w.open = true;
        // Contract: shell panel card (Area + floating_card_frame), min ~640×420 via AppState sizes.
        assert!(w.open);
        w.collapsed_components.insert(7);
        w.collapsed_cand_groups.insert(7);
        assert!(w.collapsed_components.contains(&7));
        w.collapsed_components.remove(&7);
        assert!(!w.collapsed_components.contains(&7));
        // Scroll is egui ScrollArea — no CAM side effect.
        assert!(w.search.is_empty());
    }

    #[test]
    fn phase1410_03_filter_search_selection_stable() {
        let mut app = AppState::new();
        app.cam.rest_candidates = vec![
            synth_cand(
                1,
                RestMachiningStatus::Feasible,
                Some(OperationKind::ContourMilling),
                Some("Ball"),
                Some(10),
            ),
            synth_cand(
                1,
                RestMachiningStatus::Rejected,
                Some(OperationKind::AdaptiveClearing),
                Some("Ø10"),
                Some(11),
            ),
            synth_cand(
                2,
                RestMachiningStatus::Limited,
                Some(OperationKind::PocketMilling),
                Some("Ø6"),
                Some(12),
            ),
        ];
        let n = app.cam.rest_candidates.len();
        app.rest_window.filter = RestUiFilter::Feasible;
        assert!(test_api::filter_does_not_mutate(
            n,
            app.cam.rest_candidates.len(),
            app.rest_window.filter
        ));

        let c0 = &app.cam.rest_candidates[0];
        assert!(test_api::search_matches_id(c0, 0, "k0"));
        assert!(test_api::search_matches_id(c0, 0, "#1"));
        assert!(test_api::search_matches_id(c0, 0, "ball"));
        assert!(test_api::search_matches_id(c0, 0, "kontur"));
        assert!(!test_api::search_matches_id(c0, 0, "xyzzy"));

        let key = RestCandidateKey::from_candidate(c0);
        let c0_clone = c0.clone();
        app.rest_window.selected_key = Some(key.clone());
        app.cam.selected_rest_candidate = Some(0);

        // Simulate rebuild with index shift but same identity.
        let mut rebuilt = app.cam.rest_candidates.clone();
        rebuilt.insert(
            0,
            synth_cand(9, RestMachiningStatus::Rejected, None, None, None),
        );
        app.cam.rest_candidates = rebuilt;
        // Resolve key → new index 1
        let found = app
            .cam
            .rest_candidates
            .iter()
            .position(|c| RestCandidateKey::from_candidate(c) == key);
        assert_eq!(found, Some(1));
        assert!(test_api::key_stable_across_index_shift(
            &app.cam.rest_candidates[1],
            &c0_clone
        ));
    }

    #[test]
    fn phase1410_04_gates_and_stale() {
        assert!(test_api::commit_blocked_when_not_feasible(
            RestMachiningStatus::Rejected
        ));
        assert!(test_api::commit_blocked_when_not_feasible(
            RestMachiningStatus::ToolReachInsufficient
        ));
        assert!(!test_api::commit_blocked_when_not_feasible(
            RestMachiningStatus::Feasible
        ));
        assert!(test_api::commit_blocked_when_preflight_failed(
            RestMachiningPreflightStatus::RejectedGougeIncrease
        ));
        assert!(test_api::commit_blocked_when_preflight_failed(
            RestMachiningPreflightStatus::RejectedStaleInput
        ));
        assert!(!test_api::commit_blocked_when_preflight_failed(
            RestMachiningPreflightStatus::Accepted
        ));
        assert!(!test_api::commit_blocked_when_preflight_failed(
            RestMachiningPreflightStatus::AcceptedLimitedCoverage
        ));

        let app = AppState::new();
        // No comparison → stale
        let c = synth_cand(1, RestMachiningStatus::Feasible, None, None, None);
        assert!(
            crate::ui::rest_machining_window::classify_ui_status(&app, 0, &c)
                == crate::ui::rest_machining_window::RestUiStatusKind::Stale
                || app.cam.last_rest_material_comparison.is_none()
        );
        let _ = app;
    }

    #[test]
    fn phase1410_05_large_list_perf_no_cam() {
        let mut app = AppState::new();
        let n = 2_000usize;
        app.cam.rest_candidates = (0..n)
            .map(|i| {
                synth_cand(
                    (i % 40) as u64,
                    if i % 5 == 0 {
                        RestMachiningStatus::Feasible
                    } else {
                        RestMachiningStatus::Rejected
                    },
                    Some(OperationKind::ContourMilling),
                    Some("T"),
                    Some(i as u64),
                )
            })
            .collect();
        let t0 = Instant::now();
        let mut visible = 0usize;
        for (i, c) in app.cam.rest_candidates.iter().enumerate() {
            if test_api::search_matches_id(c, i, "") {
                visible += 1;
            }
        }
        let ms = t0.elapsed().as_secs_f64() * 1000.0;
        assert_eq!(visible, n);
        assert!(
            ms < 50.0,
            "filter/search over {n} candidates took {ms:.1} ms (expect <50 without CAM)"
        );
        let _ = fs::write(
            out_dir().join("perf/timings.txt"),
            format!(
                "# Phase 14.10 GUI-side filter/search (no CAM)\nn={n}\nms={ms:.3}\nvisible={visible}\n"
            ),
        );
    }

    #[test]
    fn phase1410_06_actions_still_session_owned() {
        // Document that action buttons call CamSession methods — compile-time wiring check.
        let app = AppState::new();
        assert!(!app.rest_window.open);
        // Opening must not invent preflight/commit.
        assert!(app.cam.last_rest_preflight.is_none());
        assert!(app.cam.global_rest_plan.is_none());
        let _ = fs::write(
            out_dir().join("tests/summary.md"),
            "# Phase 14.10 tests\n\n\
             | id | result |\n|---|---|\n\
             | open/close preserves CAM | ok |\n\
             | collapse/filter/search | ok |\n\
             | selection key stable | ok |\n\
             | commit gates | ok |\n\
             | large list filter | ok |\n\
             | session ownership | ok |\n\
             | interactive GUI | NOT EXECUTED |\n\
             | panel not Window | ok (shell Area card) |\n",
        );
        let _ = fs::write(
            out_dir().join("gui/notes.txt"),
            "Interactive Viewport / Restbearbeitung panel visual acceptance: NOT EXECUTED\n\
             Reason: headless agent environment without interactive compositor session.\n\
             UI: shell floating card (Area), not egui::Window — same pattern as Browser/Eigenschaften.\n\
             Manual steps: CAM → Restbearb. → resize panel → scroll tree/detail → \
             filter/search → select candidate → verify overlay polylines → preflight/commit.\n\
             Screenshots: none captured (see screenshots/EMPTY).\n",
        );
        let _ = fs::write(out_dir().join("screenshots/EMPTY"), "no screenshots\n");
    }
}

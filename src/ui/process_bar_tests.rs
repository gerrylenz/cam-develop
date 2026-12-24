//! G5 — process bar / findings tests (headless).

use crate::app::commands::{self, CommandCtx, Dispatch, FileDialogs};
use crate::app::state::AppState;
use crate::cad::kernel::OcctKernel;
use crate::cad::step_importer::StepImporter;
use crate::cam::tool_library::ToolLibrary;
use crate::ui::process_bar::{neighbour_op, ordered_ops, select_op_after};
use crate::ui::shell::{CardOffsets, Layout};
use eframe::egui::{Pos2, Rect};
use std::path::{Path, PathBuf};

struct NoDialogs;
impl FileDialogs for NoDialogs {
    fn pick_step(&mut self) -> Option<PathBuf> {
        None
    }
    fn pick_toolpath(&mut self) -> Option<PathBuf> {
        None
    }
    fn save_toolpath(&mut self) -> Option<PathBuf> {
        None
    }
    fn save_collision_report(&mut self) -> Option<PathBuf> {
        None
    }
    fn pick_project(&mut self) -> Option<PathBuf> {
        None
    }
    fn save_project(&mut self) -> Option<PathBuf> {
        None
    }
}

fn planned_state() -> AppState {
    let mut s = AppState::new();
    s.cam.tool_library = ToolLibrary::default();
    let p = Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/testdata/feature_gallery.step"));
    let (mut doc, scene) = StepImporter::new(OcctKernel::new()).import(p, 0.2).unwrap();
    s.cam_engine.run_recognition(&mut doc).unwrap();
    let bb = doc.bounding_box;
    let engine = std::mem::take(&mut s.cam_engine);
    s.replace_model(doc, scene);
    s.cam_engine = engine;
    s.cam
        .run_gui_plan_pipeline(&mut s.cam_engine, &mut s.scene, bb, true)
        .unwrap();
    s
}

fn run(s: &mut AppState, id: &str) -> Dispatch {
    let mut d = NoDialogs;
    let mut ctx = CommandCtx::new(&mut d, false);
    commands::run(id, s, &mut ctx)
}

#[test]
fn g5_chip_selects_operation_and_shows_material_after_it() {
    let mut s = planned_state();
    let order = ordered_ops(&s);
    assert_eq!(order.len(), s.cam_engine.operations.len());
    let with_path = *order
        .iter()
        .find(|id| s.cam_engine.operation(**id).unwrap().toolpath_id.is_some())
        .unwrap();
    select_op_after(&mut s, with_path);
    let tid = s.cam_engine.operation(with_path).unwrap().toolpath_id;
    assert_eq!(s.cam_engine.selected_operation, Some(with_path));
    assert_eq!(s.cam.active_toolpath, tid);
    assert!(
        (s.cam.playback.progress - 1.0).abs() < 1e-9,
        "material after op"
    );
    assert!(s.cam.remaining_mesh_from_rest3d && s.cam.rest3d.is_some(), "material from RestVolume3D");

    // Operation without a path: selected, but no playback jump is invented.
    if let Some(no_path) = order
        .iter()
        .find(|id| s.cam_engine.operation(**id).unwrap().toolpath_id.is_none())
    {
        s.cam.playback.progress = 0.25;
        select_op_after(&mut s, *no_path);
        assert_eq!(s.cam_engine.selected_operation, Some(*no_path));
        assert!((s.cam.playback.progress - 0.25).abs() < 1e-9);
    }
}

#[test]
fn g5_flow_commands_walk_machining_order() {
    let mut s = planned_state();
    let order = ordered_ops(&s);
    s.cam_engine.selected_operation = None;
    assert_eq!(neighbour_op(&s, 1), Some(order[0]));
    assert_eq!(neighbour_op(&s, -1), Some(*order.last().unwrap()));
    assert_eq!(run(&mut s, "flow.next_op"), Dispatch::Ran);
    assert_eq!(s.cam_engine.selected_operation, Some(order[0]));
    assert_eq!(run(&mut s, "flow.next_op"), Dispatch::Ran);
    assert_eq!(s.cam_engine.selected_operation, Some(order[1]));
    assert_eq!(run(&mut s, "flow.prev_op"), Dispatch::Ran);
    assert_eq!(s.cam_engine.selected_operation, Some(order[0]));
    // Clamped at the start.
    assert_eq!(run(&mut s, "flow.prev_op"), Dispatch::Ran);
    assert_eq!(s.cam_engine.selected_operation, Some(order[0]));
    let empty = AppState::new();
    assert!(commands::availability("flow.next_op", &empty, false).is_err());
}

/// Without the former bar the cards end above the status bar.
#[test]
fn g5_cards_end_above_the_status_bar() {
    let full = Rect::from_min_max(Pos2::ZERO, Pos2::new(1920.0, 1080.0));
    let l = Layout::compute(
        full,
        290.0,
        300.0,
        0.0,
        0.0,
        None,
        &CardOffsets::default(),
    );
    assert!(l.browser.bottom() < l.status.top());
    assert!(l.properties.bottom() < l.status.top());
    assert!(l.title_bar.bottom() <= l.top_chrome.top());
    assert!(l.chrome_rects().contains(&l.status));
    // The properties card is not drawn: its place gives the pointer to the viewport.
    assert!(!l.input_rects(false).contains(&l.properties));
    assert!(l.input_rects(true).contains(&l.properties));
    assert!(l.input_rects(false).contains(&l.browser));
}

/// The findings window opens by itself on new findings; closed, it stays
/// closed for the same findings; the command reopens it.
#[test]
fn findings_window_opens_on_new_findings() {
    use crate::ui::process_bar::sync_findings_window;
    let mut s = AppState::new();
    sync_findings_window(&mut s);
    assert!(!s.show_findings, "no findings, no window");
    s.cam_engine.machine_findings.push(crate::cam::machine_kinematics::MachineFinding {
        feature_id: crate::scene::object_id::FeatureId(7),
        feature_name: "Planfläche F3".into(),
        operation: None,
        reason: "Seitenfläche".into(),
        alternatives: vec!["drehen".into()],
        blocked: true,
        from_path: false,
    });
    sync_findings_window(&mut s);
    assert!(s.show_findings);
    s.show_findings = false; // closed by the user
    sync_findings_window(&mut s);
    assert!(!s.show_findings, "same findings: stays closed");
    assert_eq!(run(&mut s, "findings.toggle"), Dispatch::Ran);
    assert!(s.show_findings);
    // „Leeren“ in its title bar: the list is empty, the window closed and
    // it stays so until new findings come.
    crate::ui::process_bar::clear_findings(&mut s);
    assert!(s.cam_engine.machine_findings.is_empty() && !s.show_findings, "{}", s.status);
    assert_eq!(s.status, "Befunde geleert: 1");
    sync_findings_window(&mut s);
    assert!(!s.show_findings);
}

/// The playback card: centred in the window, 5 px above the status bar,
/// independent of any drag offset.
#[test]
fn playback_card_sits_centred_above_the_status_bar() {
    let full = Rect::from_min_max(Pos2::ZERO, Pos2::new(1920.0, 1080.0));
    let mut off = CardOffsets::default();
    off.playback = egui::vec2(300.0, -200.0);
    let l = Layout::compute(full, 290.0, 300.0, 0.0, 0.0, Some(64.0), &off);
    let pb = l.playback.expect("playback card");
    assert!((pb.center().x - full.center().x).abs() < 0.5, "{pb:?}");
    assert!((l.status.top() - pb.bottom() - crate::ui::shell::PLAYBACK_ABOVE_STATUS).abs() < 0.5, "{pb:?} {:?}", l.status);
    assert!(pb.width() <= crate::ui::shell::PLAYBACK_MAX_W + 0.5);
}

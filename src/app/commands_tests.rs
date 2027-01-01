//! GUI 2.0 / G1 — command layer tests (headless).

use crate::app::commands::{self, CommandCtx, Dispatch, FileDialogs, UiRequest};
use crate::app::state::{AppState, RibbonTab};
use crate::cad::kernel::OcctKernel;
use crate::cad::step_importer::StepImporter;
use crate::cam::tool_library::ToolLibrary;
use crate::ui::command_search::search;
use crate::ui::shortcuts::CAM_KEYS;
use crate::ui::toolbar::{HELP_MENU, PROJECT_MENU, SEARCH_ONLY, command_tooltip, ribbon_layout};
use std::collections::HashSet;
use std::path::{Path, PathBuf};

const GALLERY: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/testdata/feature_gallery.step");

/// Dialog stub: STEP picker returns `step`, every other dialog is cancelled.
#[derive(Default)]
struct StubDialogs {
    step: Option<PathBuf>,
}

impl FileDialogs for StubDialogs {
    fn pick_step(&mut self) -> Option<PathBuf> {
        self.step.clone()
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

fn run(state: &mut AppState, id: &str) -> (Dispatch, Vec<UiRequest>) {
    let mut d = StubDialogs::default();
    let mut ctx = CommandCtx::new(&mut d, false);
    let r = commands::run(id, state, &mut ctx);
    (r, ctx.requests)
}

fn headless_state() -> AppState {
    let mut s = AppState::new();
    // Deterministic tools (not the user's library file).
    s.cam.tool_library = ToolLibrary::default();
    s
}

fn load_gallery(state: &mut AppState) {
    let (doc, scene) = StepImporter::new(OcctKernel::new())
        .import(Path::new(GALLERY), 0.2)
        .expect("import gallery");
    state.replace_model(doc, scene);
    state.last_path = Some(PathBuf::from(GALLERY));
}

/// Every registered command has its texts in the language files
/// (`cmd.<id>.label` / `.short`, `.key` when it has a key hint).
#[test]
fn registry_texts_in_language_files() {
    let mut missing = Vec::new();
    for c in commands::registry() {
        let mut keys = vec![format!("cmd.{}.label", c.id), format!("cmd.{}.short", c.id)];
        if c.key().is_some() {
            keys.push(format!("cmd.{}.key", c.id));
        }
        missing.extend(keys.into_iter().filter(|k| !crate::i18n::has(k)));
    }
    assert!(missing.is_empty(), "no text for {missing:?}");
}

#[test]
fn g1_registry_ids_unique_and_complete() {
    let mut seen = HashSet::new();
    for c in commands::registry() {
        assert!(seen.insert(c.id), "duplicate id {}", c.id);
        assert!(!c.label().is_empty() && !c.short().is_empty(), "{}", c.id);
        assert!(c.id.contains('.'), "id {} must be namespaced", c.id);
    }
    for tab in RibbonTab::ALL {
        for (_, ids) in [ribbon_layout(tab), crate::ui::toolbar::plasma_ribbon_layout(tab), crate::ui::toolbar::laser_ribbon_layout(tab)].concat() {
            for id in ids {
                assert!(
                    commands::find(id).is_some(),
                    "ribbon id {id} not registered"
                );
            }
        }
    }
    for (_, id) in CAM_KEYS {
        assert!(commands::find(id).is_some(), "key id {id} not registered");
    }
}

/// G3: every registered command is reachable from the ribbon (incl. the
/// context tab), a title-bar menu or the browser tabs; nothing from the pre-G3 ribbon got lost.
#[test]
fn g3_every_command_reachable() {
    let mut reachable: HashSet<&str> = HashSet::new();
    let mut tabs = RibbonTab::ALL.to_vec();
    tabs.push(RibbonTab::Operation);
    for tab in tabs {
        for (title, ids) in [ribbon_layout(tab), crate::ui::toolbar::plasma_ribbon_layout(tab), crate::ui::toolbar::laser_ribbon_layout(tab)].concat() {
            assert!(!title.is_empty(), "{tab:?} section without title");
            reachable.extend(ids.iter().copied());
        }
    }
    reachable.extend(crate::ui::toolbar::PROCESS_TILE);
    reachable.extend(crate::ui::toolbar::EDIT_BUTTONS);
    reachable.insert(crate::ui::model_tree::NEW_SETUP_TAB);
    reachable.extend(PROJECT_MENU.iter().copied());
    reachable.extend(HELP_MENU.iter().copied());
    reachable.extend(SEARCH_ONLY.iter().copied());
    for id in PROJECT_MENU.iter().chain(HELP_MENU) {
        assert!(commands::find(id).is_some(), "menu id {id} not registered");
    }
    let missing: Vec<_> = commands::registry()
        .iter()
        .map(|c| c.id)
        .filter(|id| !reachable.contains(id))
        .collect();
    assert!(missing.is_empty(), "not reachable: {missing:?}");
}

#[test]
fn g3_tabs_in_workflow_order() {
    let labels: Vec<_> = RibbonTab::ALL.iter().map(|t| t.label()).collect();
    assert_eq!(
        labels,
        [
            "VORBEREITEN",
            "FORMEN",
            "PLANEN",
            "PRÜFEN",
            "SIMULATION",
            "EXPORT",
            "ANSICHT"
        ]
    );
    assert!(
        !RibbonTab::ALL.contains(&RibbonTab::Operation),
        "context tab not always shown"
    );
}

#[test]
fn g3_command_search_finds_and_explains() {
    let s = headless_state();
    let all = search("", &s, false);
    assert_eq!(all.len(), commands::registry().len());
    let hits = search("auto plan", &s, false);
    let (c, avail) = hits
        .iter()
        .find(|(c, _)| c.id == "plan.auto")
        .expect("plan.auto");
    assert_eq!(c.id, "plan.auto");
    assert_eq!(*avail, Err("keine Features — erst erkennen"));
    // Available commands are listed before unavailable ones.
    let first_err = all
        .iter()
        .position(|(_, a)| a.is_err())
        .unwrap_or(all.len());
    assert!(all[first_err..].iter().all(|(_, a)| a.is_err()));
    assert!(search("xyz-nichts", &s, false).is_empty());
    assert_eq!(
        run(&mut headless_state(), "app.search").1,
        vec![UiRequest::OpenCommandSearch]
    );
}

#[test]
fn g1_unavailable_command_is_refused_with_reason() {
    let mut s = headless_state();
    let (r, _) = run(&mut s, "plan.auto");
    assert_eq!(r, Dispatch::Refused("keine Features — erst erkennen"));
    assert!(s.status.contains("nicht verfügbar"), "{}", s.status);
    assert!(
        s.cam_engine.operations.is_empty(),
        "refused command must not act"
    );
    let tip = command_tooltip("plan.auto", &s, false);
    assert!(tip.contains("Nicht verfügbar: keine Features"), "{tip}");
    // Import running → Open refused.
    let mut d = StubDialogs::default();
    let mut ctx = CommandCtx::new(&mut d, true);
    assert!(matches!(
        commands::run("file.open_step", &mut s, &mut ctx),
        Dispatch::Refused(_)
    ));
    assert_eq!(run(&mut s, "no.such").0, Dispatch::Unknown);
}

#[test]
fn g1_ui_requests_from_commands() {
    let mut s = headless_state();
    let mut d = StubDialogs {
        step: Some(PathBuf::from(GALLERY)),
    };
    let mut ctx = CommandCtx::new(&mut d, false);
    commands::run("file.open_step", &mut s, &mut ctx);
    assert_eq!(
        ctx.requests,
        vec![UiRequest::OpenStep(PathBuf::from(GALLERY))]
    );
    assert_eq!(run(&mut s, "help.about").1, vec![UiRequest::ShowAbout]);
    assert_eq!(run(&mut s, "help.update").1, vec![UiRequest::CheckUpdate]);
    assert_eq!(run(&mut s, "help.appdata").1, vec![UiRequest::LoadAppData]);
    assert_eq!(
        run(&mut s, "help.shortcuts").1,
        vec![UiRequest::ShowShortcuts]
    );
    assert_eq!(run(&mut s, "app.quit").1, vec![UiRequest::Quit]);
}

/// Headless workflow on the gallery through commands only, then every command once.
#[test]
fn g1_gallery_workflow_via_commands() {
    let mut s = headless_state();
    load_gallery(&mut s);
    assert_eq!(run(&mut s, "feature.recognize").0, Dispatch::Ran);
    assert!(!s.cam_engine.features.is_empty(), "{}", s.status);
    assert_eq!(run(&mut s, "stock.from_model").0, Dispatch::Ran);
    assert!(s.cam.stock.is_some(), "{}", s.status);
    assert_eq!(run(&mut s, "plan.auto").0, Dispatch::Ran);
    assert!(!s.cam_engine.operations.is_empty(), "{}", s.status);
    assert_eq!(run(&mut s, "plan.validate").0, Dispatch::Ran);
    assert!(s.status.starts_with("Machbarkeit:"), "{}", s.status);
    assert_eq!(s.browser_tab, crate::app::state::BrowserTab::Modell);
    assert_eq!(run(&mut s, "plan.toolpaths").0, Dispatch::Ran);
    assert!(!s.cam.toolpaths.is_empty(), "{}", s.status);
    assert_eq!(s.browser_tab, crate::app::state::BrowserTab::Setup, "made paths show the Setup tab");
    // Every planned path belongs to an operation of the engine (no GUI-only paths).
    for tid in s.cam.toolpaths.keys() {
        assert!(
            s.cam_engine
                .operations
                .iter()
                .any(|o| o.toolpath_id == Some(*tid)),
            "path {tid:?} without operation"
        );
    }
    // G3: a selected operation offers the context tab, but the ribbon stays
    // in the user's tab (no jump to OPERATION).
    let op = s.cam_engine.operations[0].id;
    s.ribbon_tab = RibbonTab::Planen;
    s.cam_engine.selected_operation = Some(op);
    let tabs = s.sync_context_tab();
    assert_eq!(s.ribbon_tab, RibbonTab::Planen);
    assert!(tabs.contains(&RibbonTab::Operation));
    s.ribbon_tab = RibbonTab::Ansicht;
    s.sync_context_tab();
    assert_eq!(s.ribbon_tab, RibbonTab::Ansicht);
    assert_eq!(run(&mut s, "op.toggle_enabled").0, Dispatch::Ran);
    assert!(!s.cam_engine.operation(op).unwrap().enabled);
    assert_eq!(run(&mut s, "op.toggle_enabled").0, Dispatch::Ran);
    assert!(s.cam_engine.operation(op).unwrap().enabled);
    s.ribbon_tab = RibbonTab::Operation;
    assert_eq!(run(&mut s, "op.deselect").0, Dispatch::Ran);
    let tabs = s.sync_context_tab();
    assert_eq!(s.ribbon_tab, RibbonTab::Planen);
    assert!(!tabs.contains(&RibbonTab::Operation));
    // Switching the path in the playback card selects its operation but
    // keeps the Simulation tab (no jump to the OPERATION context tab).
    s.ribbon_tab = RibbonTab::Simulation;
    let (pick_op, pick_tid) = s
        .cam_engine
        .operations
        .iter()
        .rev()
        .find_map(|o| o.toolpath_id.map(|t| (o.id, t)))
        .expect("operation with a path");
    let _ = s.select_toolpath_gui(pick_tid);
    s.sync_context_tab();
    assert_eq!(s.cam_engine.selected_operation, Some(pick_op));
    assert_eq!(s.ribbon_tab, RibbonTab::Simulation);
    assert_eq!(run(&mut s, "op.deselect").0, Dispatch::Ran);
    s.sync_context_tab();

    // Export with a cancelled dialog writes nothing and keeps the plan.
    let n_paths = s.cam.toolpaths.len();
    assert_eq!(run(&mut s, "export.world").0, Dispatch::Ran);
    assert_eq!(s.cam.toolpaths.len(), n_paths);

    // Every registered command once: never panics; refused ones carry a reason.
    for c in commands::registry() {
        if c.id == "app.quit" {
            continue;
        }
        match run(&mut s, c.id).0 {
            Dispatch::Ran => {}
            Dispatch::Refused(why) => assert!(!why.is_empty(), "{}", c.id),
            Dispatch::Unknown => panic!("{} unknown", c.id),
        }
    }
}

/// M37: a plain click on a face selects the feature owning it (most specific),
/// Shift/Ctrl toggles faces, an unowned face selects no feature.
#[test]
fn m37_face_click_selects_its_feature() {
    let mut s = headless_state();
    load_gallery(&mut s);
    assert_eq!(run(&mut s, "feature.recognize").0, Dispatch::Ran);
    let f43 = s
        .cam_engine
        .features
        .iter()
        .find(|f| f.name.contains("Tasche 50.0×40.0×10.0"))
        .expect("pocket with island")
        .clone();
    let face = f43.face_ids[0];
    s.apply_face_pick(face, f43.body_id, false);
    assert_eq!(s.cam_engine.selected_feature, Some(f43.id), "{}", s.status);
    assert_eq!(s.cam_engine.selected_face_ids, vec![face]);
    assert!(s.scene.selection.is_empty(), "no whole-body selection");
    // Additive click on a second face extends, a second additive click removes it.
    let f5 = s
        .cam_engine
        .features
        .iter()
        .find(|f| f.name == "Planfläche F5")
        .unwrap()
        .clone();
    s.apply_face_pick(f5.face_ids[0], f5.body_id, true);
    assert_eq!(s.cam_engine.selected_face_ids.len(), 2);
    assert_eq!(s.cam_engine.selected_feature, Some(f5.id));
    s.apply_face_pick(f5.face_ids[0], f5.body_id, true);
    assert_eq!(s.cam_engine.selected_face_ids, vec![face]);
    // A plain click replaces the face selection.
    s.apply_face_pick(f5.face_ids[0], f5.body_id, false);
    assert_eq!(s.cam_engine.selected_face_ids, vec![f5.face_ids[0]]);
    // Face not owned by any feature.
    s.apply_face_pick(crate::scene::object_id::FaceId(999_999), f5.body_id, false);
    assert_eq!(s.cam_engine.selected_feature, None);
    assert!(
        s.status.contains("keinem erkannten Feature"),
        "{}",
        s.status
    );
}

/// M50: the marked feature's faces are highlighted; a stale face pick from
/// another feature is not, an additive pick together with the feature is.
#[test]
fn hovered_face_lights_up_its_feature() {
    let mut s = headless_state();
    load_gallery(&mut s);
    assert_eq!(run(&mut s, "feature.recognize").0, Dispatch::Ran);
    let f43 = s.cam_engine.features.iter().find(|f| f.name.contains("Tasche 50.0×40.0×10.0")).unwrap().clone();
    assert!(s.hover_feature_faces().is_empty(), "nothing under the pointer");
    // Pointer on one of its faces: all faces of the feature, as a click
    // would pick it (most specific owner).
    s.viewport.hover_face = Some((f43.face_ids[0], f43.body_id));
    let owner = s.face_owner(f43.face_ids[0], f43.body_id).unwrap().clone();
    assert_eq!(s.hover_feature_faces(), owner.face_ids);
    // A face of no feature lights nothing.
    s.viewport.hover_face = Some((crate::scene::object_id::FaceId(u64::MAX), f43.body_id));
    assert!(s.hover_feature_faces().is_empty());
}

#[test]
fn m50_feature_highlight_faces_follow_selection() {
    let mut s = headless_state();
    load_gallery(&mut s);
    assert_eq!(run(&mut s, "feature.recognize").0, Dispatch::Ran);
    assert!(s.feature_highlight_faces().is_empty() || s.cam_engine.selected_feature.is_some());
    let f43 = s.cam_engine.features.iter().find(|f| f.name.contains("Tasche 50.0×40.0×10.0")).unwrap().clone();
    let f5 = s.cam_engine.features.iter().find(|f| f.name == "Planfläche F5").unwrap().clone();
    s.apply_face_pick(f43.face_ids[0], f43.body_id, false);
    let mut want = f43.face_ids.clone();
    want.sort_by_key(|f| f.0);
    want.dedup();
    assert_eq!(s.feature_highlight_faces(), want);
    // Tree selection of another feature: only its faces, not the old pick.
    s.cam_engine.selected_feature = Some(f5.id);
    let h = s.feature_highlight_faces();
    assert!(f5.face_ids.iter().all(|f| h.contains(f)));
    assert!(!h.contains(&f43.face_ids[0]) || f5.face_ids.contains(&f43.face_ids[0]));
    // Additive pick: feature faces plus the earlier picked face.
    s.apply_face_pick(f5.face_ids[0], f5.body_id, true);
    let h = s.feature_highlight_faces();
    assert!(h.contains(&f43.face_ids[0]) && h.contains(&f5.face_ids[0]));
    s.cam_engine.selected_feature = None;
    s.cam_engine.selected_face_ids.clear();
    assert!(s.feature_highlight_faces().is_empty());
}

/// M51: all view orientations live in the single „Ausrichtung“ drop-down of
/// the Ansicht tab; no other section repeats them.
#[test]
fn m51_view_orientations_in_one_dropdown() {
    use crate::ui::toolbar::{ORIENTATION_IDS, ORIENTATION_SECTION};
    let layout = ribbon_layout(RibbonTab::Ansicht);
    let drop: Vec<_> = layout.iter().filter(|(t, _)| *t == ORIENTATION_SECTION).collect();
    assert_eq!(drop.len(), 1, "one orientation section");
    assert_eq!(drop[0].1, ORIENTATION_IDS);
    for id in [
        "view.iso", "view.front", "view.top", "view.right", "view.back", "view.left",
        "view.bottom", "view.reset",
    ] {
        assert!(ORIENTATION_IDS.contains(&id), "{id} missing in drop-down");
        assert!(commands::find(id).is_some(), "{id} not registered");
    }
    for (title, ids) in layout.iter().filter(|(t, _)| *t != ORIENTATION_SECTION) {
        assert!(
            ids.iter().all(|id| !ORIENTATION_IDS.contains(id)),
            "section {title} repeats an orientation"
        );
    }
}

/// M52: recognition is not on the ribbon; re-running it with a plan asks for
/// confirmation, cancel keeps the plan, confirm discards it cleanly.
#[test]
fn m52_rerecognize_guards_existing_plan() {
    let mut s = headless_state();
    load_gallery(&mut s);
    assert!(RibbonTab::ALL.iter().all(|t| ribbon_layout(*t)
        .iter()
        .all(|(_, ids)| !ids.contains(&"feature.recognize"))));
    // Without a plan: runs directly.
    assert_eq!(run(&mut s, "feature.recognize").0, Dispatch::Ran);
    // Operations are planned on a stock.
    assert_eq!(run(&mut s, "stock.from_model").0, Dispatch::Ran);
    assert!(!s.confirm_rerecognize);
    assert!(!s.cam_engine.features.is_empty());
    assert_eq!(run(&mut s, "plan.auto").0, Dispatch::Ran);
    let n_ops = s.cam_engine.operations.len();
    assert!(n_ops > 0, "{}", s.status);
    // With a plan: only asks.
    assert_eq!(run(&mut s, "feature.recognize").0, Dispatch::Ran);
    assert!(s.confirm_rerecognize);
    assert_eq!(s.cam_engine.operations.len(), n_ops);
    // Cancel keeps everything.
    s.rerecognize_features(false);
    assert!(!s.confirm_rerecognize);
    assert_eq!(s.cam_engine.operations.len(), n_ops);
    // Confirm discards the plan; no operation refers to a missing feature.
    s.confirm_rerecognize = true;
    s.rerecognize_features(true);
    assert!(!s.confirm_rerecognize);
    assert!(s.cam_engine.operations.is_empty() && s.cam_engine.setups.is_empty());
    assert!(s.cam.toolpaths.is_empty());
    assert!(!s.cam_engine.features.is_empty(), "{}", s.status);
}

/// M53: Ansicht → Anzeige has the „Feature Box“ toggle; it flips the
/// viewport flag (default off) and back.
#[test]
fn m53_feature_outline_toggle() {
    let mut s = headless_state();
    assert!(
        ribbon_layout(RibbonTab::Ansicht)
            .iter()
            .any(|(t, ids)| *t == "toolbar.section.show" && ids.contains(&"show.feature_outlines"))
    );
    assert!(!s.viewport.show_feature_outlines, "default off");
    assert_eq!(commands::find("show.feature_outlines").unwrap().label(), "Feature Box");
    assert_eq!(run(&mut s, "show.feature_outlines").0, Dispatch::Ran);
    assert!(s.viewport.show_feature_outlines);
    assert_eq!(run(&mut s, "show.feature_outlines").0, Dispatch::Ran);
    assert!(!s.viewport.show_feature_outlines);
}

/// M54/M55: Planen → Strategien holds one tile per standard strategy; each is
/// refused without a marked feature and plans the marked feature with it
/// (strategies that do not fit are refused with a reason, no operation).
#[test]
fn m54_strategy_tiles_create_operations() {
    use crate::cam::OperationKind as K;
    let tiles = [
        ("strat.face", K::FaceMilling),
        ("strat.side_face", K::SideFacing),
        ("strat.wrap", K::Wrapping),
        ("strat.wrap_vcarve", K::WrappedVCarving),
        ("strat.wrap_engrave", K::WrappedEngraving),
        ("strat.stock", K::StockClearing),
        ("strat.pocket", K::PocketMilling),
        ("strat.adaptive", K::AdaptiveClearing),
        ("strat.contour", K::ContourMilling),
        ("strat.slot", K::SlotMilling),
        ("strat.center", K::CenterDrilling),
        ("strat.drill", K::Drilling),
        ("strat.rough3d", K::ThreeDRoughing),
        ("strat.3d", K::ThreeDFinishing),
        ("strat.thread", K::ThreadMilling),
        ("strat.ream", K::Reaming),
        ("strat.tap", K::Tapping),
        ("strat.engrave", K::Engraving),
        ("strat.vcarve", K::VCarving),
        ("strat.steps", K::StepMilling),
        // Last: it marks the chamfer feature it makes.
        ("strat.chamfer", K::Chamfering),
    ];
    // The strategy tiles: 2D, 3D, holes and edges sections.
    let strat: Vec<&str> = ribbon_layout(RibbonTab::Planen)
        .iter()
        .flat_map(|(_, ids)| ids.iter().copied())
        // These find what they cut themselves (no marked feature).
        .filter(|id| id.starts_with("strat.") && !["strat.mantle", "strat.turning", "strat.round_mesh", "strat.tube_end", "strat.rough3d_part"].contains(id))
        // (Beside the operations a feature has: its own test.)
        .filter(|id| !["strat.pencil", "strat.corners"].contains(id))
        .collect();
    assert_eq!(strat.len(), tiles.len());
    let mut s = headless_state();
    load_gallery(&mut s);
    assert_eq!(run(&mut s, "feature.recognize").0, Dispatch::Ran);
    // Operations are planned on a stock.
    assert_eq!(run(&mut s, "stock.from_model").0, Dispatch::Ran);
    s.cam_engine.selected_feature = None;
    for (id, _) in tiles {
        assert!(strat.contains(&id), "{id} not on the ribbon");
        assert!(matches!(run(&mut s, id).0, Dispatch::Refused(_)), "{id} without feature");
    }
    assert!(s.cam_engine.operations.is_empty());
    // A pocket: only „Tasche“ and „3D-Schlicht“ plan it, the others refuse
    // and leave its operations as they are.
    let f = s.cam_engine.features.iter().find(|f| f.name.contains("F10")).unwrap().id;
    s.cam_engine.select_feature_only(f);
    let ops_of = |s: &AppState| -> Vec<_> { s.cam_engine.operations.iter().filter(|o| o.feature_id == f).map(|o| (o.id, o.kind)).collect() };
    for (id, kind) in tiles {
        let before = ops_of(&s);
        assert_eq!(run(&mut s, id).0, Dispatch::Ran, "{id}");
        let kinds: Vec<_> = s
            .cam_engine
            .operations
            .iter()
            .filter(|o| o.feature_id == f)
            .map(|o| o.kind)
            .collect();
        match kind {
            // Taschenfräsen: one operation (rough to allowance + finishing passes).
            K::PocketMilling => assert_eq!(kinds, vec![K::PocketMilling], "{}", s.status),
            // 3D-Schlichten keeps the 3D roughing of the tile before.
            K::ThreeDFinishing => assert_eq!(kinds, vec![K::ThreeDRoughing, K::ThreeDFinishing], "{}", s.status),
            // 3D-Schruppen: any feature with an extent; replaces only its own
            // kind (the pocket of its tile is still there).
            K::ThreeDRoughing => assert_eq!(kinds, vec![K::PocketMilling, K::ThreeDRoughing], "{}", s.status),
            // Fasen: the pocket's rim becomes a chamfer feature of its own.
            K::Chamfering => {
                // The pocket's own operations stay as they are.
                assert!(!kinds.contains(&K::Chamfering), "{kinds:?}");
                let name = s.cam_engine.feature(f).unwrap().name.clone();
                assert!(
                    s.cam_engine.operations.iter().any(|o| o.kind == K::Chamfering
                        && s.cam_engine.feature(o.feature_id).is_some_and(|c| c.name == format!("Fase an {name}"))),
                    "{}",
                    s.status
                );
            }
            // Gewinde / Reiben / Gewindebohren replace only their own kind:
            // refused, the others stay.
            K::ThreadMilling | K::Reaming | K::Tapping => {
                assert!(!kinds.contains(&K::ThreadMilling), "{kinds:?}");
                assert!(s.status.contains("passt nicht"), "{id}: {}", s.status);
            }
            _ => {
                assert_eq!(ops_of(&s), before, "{id}");
                assert!(s.status.contains("passt nicht"), "{id}: {}", s.status);
            }
        }
    }
}

/// M55: Strg/Shift marks several features (browser path and face picks);
/// the strategy tile then plans all marked features.
#[test]
fn m55_multi_mark_and_strategy_tile() {
    let mut s = headless_state();
    load_gallery(&mut s);
    assert_eq!(run(&mut s, "feature.recognize").0, Dispatch::Ran);
    // Operations are planned on a stock.
    assert_eq!(run(&mut s, "stock.from_model").0, Dispatch::Ran);
    let f10 = s.cam_engine.features.iter().find(|f| f.name.contains("Tasche 35.0×20.0×8.0")).unwrap().clone();
    let f42 = s.cam_engine.features.iter().find(|f| f.name.contains("Tasche 25.0×25.0×3.0")).unwrap().clone();
    s.cam_engine.select_feature_only(f10.id);
    s.cam_engine.toggle_feature_mark(f42.id);
    assert_eq!(s.cam_engine.marked_features(), vec![f10.id, f42.id]);
    let h = s.feature_highlight_faces();
    assert!(f10.face_ids.iter().chain(&f42.face_ids).all(|f| h.contains(f)));
    // Toggle off again, then back on via an additive face pick.
    s.cam_engine.toggle_feature_mark(f42.id);
    assert_eq!(s.cam_engine.marked_features(), vec![f10.id]);
    s.apply_face_pick(f42.face_ids[0], f42.body_id, true);
    assert_eq!(s.cam_engine.marked_features(), vec![f10.id, f42.id]);
    // A plain selection elsewhere collapses the marks.
    s.cam_engine.selected_feature = Some(f10.id);
    s.cam_engine.selected_features.clear();
    assert_eq!(s.cam_engine.marked_features(), vec![f10.id]);
    s.cam_engine.toggle_feature_mark(f42.id);
    assert_eq!(run(&mut s, "strat.pocket").0, Dispatch::Ran, "{}", s.status);
    for f in [f10.id, f42.id] {
        assert_eq!(
            s.cam_engine.operations.iter().filter(|o| o.feature_id == f).count(),
            1,
            "{}",
            s.status
        );
    }
    assert_eq!(s.cam_engine.operations.len(), 2, "{}", s.status);
}

/// M56: the operation dialog edits a draft — Abbrechen leaves the plan
/// untouched, Übernehmen writes it and marks this and every later path
/// outdated (status „veraltet“, browser group „übrige“); „Bahnen“ clears it.
#[test]
fn m56_op_dialog_draft_apply_cancel_outdated() {
    use crate::app::op_status::{OpStatus, op_status};
    let mut s = headless_state();
    load_gallery(&mut s);
    assert_eq!(run(&mut s, "feature.recognize").0, Dispatch::Ran);
    assert_eq!(run(&mut s, "stock.from_model").0, Dispatch::Ran);
    assert_eq!(run(&mut s, "plan.auto").0, Dispatch::Ran);
    assert_eq!(run(&mut s, "plan.toolpaths").0, Dispatch::Ran);
    let order = s.cam_engine.operation_order.clone();
    // An operation in the middle of the order that has a path.
    let (pos, id) = order
        .iter()
        .enumerate()
        .skip(order.len() / 3)
        .find(|(_, id)| s.cam_engine.operation(**id).unwrap().toolpath_id.is_some())
        .map(|(i, id)| (i, *id))
        .expect("op with path");
    let before = s.cam_engine.operation(id).unwrap().stepdown;
    assert!(s.open_op_dialog(id));
    assert!(!s.op_dialog_dirty());
    // Cancel: draft dropped.
    s.op_dialog.as_mut().unwrap().draft.stepdown = before * 0.5;
    assert!(s.op_dialog_dirty());
    s.close_op_dialog(false);
    assert!(s.op_dialog.is_none());
    assert_eq!(s.cam_engine.operation(id).unwrap().stepdown, before);
    assert!(s.cam.outdated_ops.is_empty());
    // Apply: written, this and later paths outdated, earlier ones untouched.
    s.open_op_dialog(id);
    s.op_dialog.as_mut().unwrap().draft.stepdown = before * 0.5;
    assert!(s.apply_op_dialog());
    assert!(!s.op_dialog_dirty(), "draft refreshed after apply");
    assert_eq!(s.cam_engine.operation(id).unwrap().stepdown, before * 0.5);
    for (i, oid) in s.cam_engine.operation_order.iter().enumerate() {
        let op = s.cam_engine.operation(*oid).unwrap();
        let outdated = s.cam.outdated_ops.contains(oid);
        if op.toolpath_id.is_some() && i >= pos {
            assert!(outdated, "{} after edited op must be outdated", op.name);
            if op.enabled {
                assert_eq!(op_status(&s.cam, op), OpStatus::Outdated, "{}", op.name);
            }
        }
        if i < pos {
            assert!(!outdated, "{} before edited op stays valid", op.name);
        }
    }
    assert!(s.status.contains("veraltet"), "{}", s.status);
    s.close_op_dialog(true);
    // Paths rebuilt: nothing outdated any more.
    assert_eq!(run(&mut s, "plan.toolpaths").0, Dispatch::Ran);
    assert!(s.cam.outdated_ops.is_empty());
}

/// M56: strategy icon for every operation kind (browser / dialog).
#[test]
fn m56_strategy_icon_per_kind() {
    use crate::cam::OperationKind as K;
    use crate::ui::chrome::{IconKind, strategy_icon};
    let all = [
        K::FaceMilling,
        K::StockClearing,
        K::PocketMilling,
        K::AdaptiveClearing,
        K::ContourMilling,
        K::SlotMilling,
        K::Drilling,
        K::ThreeDFinishing,
    ];
    let icons: std::collections::HashSet<_> = all.iter().map(|k| format!("{:?}", strategy_icon(*k))).collect();
    assert_eq!(icons.len(), all.len(), "distinct icons");
    assert_eq!(strategy_icon(K::Drilling), IconKind::StratDrill);
}

/// M57: axial entry only for operation Bohren with an axially cutting tool —
/// a drill passes, an end mill not marked as centre cutting is refused with
/// the reason, the same end mill marked as centre cutting is no longer
/// refused for that reason.
#[test]
fn m57_axial_entry_needs_axially_cutting_tool() {
    use crate::cam::OperationKind as K;
    let mut s = headless_state();
    load_gallery(&mut s);
    assert_eq!(run(&mut s, "feature.recognize").0, Dispatch::Ran);
    assert_eq!(run(&mut s, "stock.from_model").0, Dispatch::Ran);
    assert_eq!(run(&mut s, "plan.auto").0, Dispatch::Ran);
    assert_eq!(run(&mut s, "plan.toolpaths").0, Dispatch::Ran);
    // A drilling op that has a path with a drill.
    let op = s
        .cam_engine
        .operations
        .iter()
        .find(|o| {
            o.kind == K::Drilling
                && o.toolpath_id.is_some()
                && o.tool_id.and_then(|t| s.cam.tools.get(&t)).is_some_and(|t| t.kind.is_drill())
        })
        .expect("drilling op with drill path")
        .clone();
    let hole_d = s.cam_engine.feature(op.feature_id).unwrap().dimensions.primary;
    // An end mill smaller than the hole.
    let em = s
        .cam
        .tools
        .values()
        .filter(|t| t.kind == crate::cam::tool::ToolKind::EndMill && t.diameter < hole_d - 0.5)
        .max_by(|a, b| a.diameter.partial_cmp(&b.diameter).unwrap())
        .expect("end mill below hole Ø")
        .id;
    s.cam.tools.get_mut(&em).unwrap().center_cutting = false;
    s.cam_engine.operation_mut(op.id).unwrap().tool_id = Some(em);
    assert_eq!(run(&mut s, "plan.toolpaths").0, Dispatch::Ran);
    let o = s.cam_engine.operation(op.id).unwrap();
    assert!(o.toolpath_id.is_none(), "end mill without centre cut must not plunge");
    assert!(
        o.strategy_notes.iter().any(|n| n.contains("nicht über Mitte")),
        "{:?}",
        o.strategy_notes
    );
    // Marked as centre cutting: this refusal reason is gone.
    s.cam.tools.get_mut(&em).unwrap().center_cutting = true;
    s.cam_engine.operation_mut(op.id).unwrap().strategy_notes.clear();
    assert_eq!(run(&mut s, "plan.toolpaths").0, Dispatch::Ran);
    let o = s.cam_engine.operation(op.id).unwrap();
    assert!(
        !o.strategy_notes.iter().any(|n| n.contains("nicht über Mitte")),
        "{:?}",
        o.strategy_notes
    );
}

/// M58: operation window — every page is reachable by its own label in the
/// search, a nonsense query hides all pages, and „Werkzeugwerte übernehmen“
/// changes only the draft (the plan changes on Anwenden).
#[test]
fn m58_op_window_search_and_tool_defaults() {
    use crate::app::op_dialog::OpPage;
    let pages: Vec<OpPage> = OpPage::GROUPS.iter().flat_map(|(_, p)| p.iter().copied()).collect();
    assert_eq!(pages.len(), 12);
    for p in &pages {
        assert!(p.matches(p.label()), "{}", p.label());
        assert!(p.matches(""), "empty query shows all");
        assert!(!p.matches("xyzzy"), "{}", p.label());
    }
    assert!(OpPage::Werkzeug.matches("l3") && OpPage::Aufspannung.matches("G54"));
    let mut s = headless_state();
    load_gallery(&mut s);
    assert_eq!(run(&mut s, "feature.recognize").0, Dispatch::Ran);
    assert_eq!(run(&mut s, "stock.from_model").0, Dispatch::Ran);
    assert_eq!(run(&mut s, "plan.auto").0, Dispatch::Ran);
    let op = s.cam_engine.operations.iter().find(|o| o.tool_id.is_some()).unwrap().clone();
    let tool = s.cam.tools.get(&op.tool_id.unwrap()).unwrap().clone();
    s.open_op_dialog(op.id);
    s.op_dialog.as_mut().unwrap().draft.feed_rate = 1.0;
    assert!(s.op_dialog_tool_defaults());
    assert_eq!(s.op_dialog.as_ref().unwrap().draft.feed_rate, tool.default_feed);
    assert_eq!(s.cam_engine.operation(op.id).unwrap().feed_rate, op.feed_rate, "plan untouched");
}

/// „Wand schlichten“: another finishing or roughing tool brings the number of
/// wall passes that covers the allowance and the corners left.
#[test]
fn op_window_wall_finish_passes_follow_the_tools() {
    use crate::cam::operations::{OperationKind as K, RoughFinish, defaults_for_kind};
    use crate::cam::tool::CuttingToolSpec;
    use crate::scene::object_id::{FeatureId, OperationId, ToolId};
    let mut s = headless_state();
    s.cam.tools.clear();
    for (id, d) in [(1, 10.0), (2, 6.0), (3, 3.0), (4, 20.0)] {
        let mut t = CuttingToolSpec::end_mill(ToolId(id), format!("Ø{d}"), d);
        (t.default_rpm, t.default_feed) = (8000.0, 600.0);
        s.cam.tools.insert(ToolId(id), t);
    }
    let (machine, material) = (s.cam.tool_library.machine.clone(), s.cam.library_material);
    let mut add = |id: u64, tool: u64, rf| {
        let mut o = defaults_for_kind(OperationId(id), FeatureId(900), K::PocketMilling);
        o.rough_finish = rf;
        crate::cam::cutting_data::change_tool(&mut o, &s.cam.tools[&ToolId(tool)], &machine, material);
        o.finish.wall_passes = 1;
        s.cam_engine.operations.push(o);
    };
    add(901, 1, RoughFinish::Rough);
    add(902, 2, RoughFinish::Finish);
    let fin = |s: &AppState| s.cam_engine.operation(OperationId(902)).unwrap().clone();
    // Ø3 after Ø10: 0.5 + 3.5 · 0.4142 = 1.95 mm in steps of 0.15 → 13.
    let mut o = fin(&s);
    crate::cam::cutting_data::change_tool(&mut o, &s.cam.tools[&ToolId(3)], &machine, material);
    assert_eq!(s.match_wall_passes(&mut o), Some(13));
    assert_eq!(s.match_wall_passes(&mut o), Some(13));
    let key = "planning.wall_finish_note";
    assert_eq!(o.strategy_notes.iter().filter(|n| crate::i18n::starts_with_key(n, key)).count(), 1, "one note");
    s.open_op_dialog(OperationId(902));
    s.op_dialog.as_mut().unwrap().draft = o;
    assert!(s.apply_op_dialog());
    s.close_op_dialog(false);
    assert_eq!(fin(&s).finish.wall_passes, 13);
    // Roughing Ø20 instead: 1.0 + 8.5 · 0.4142 = 4.52 mm → 31.
    s.open_op_dialog(OperationId(901));
    let t = s.cam.tools[&ToolId(4)].clone();
    crate::cam::cutting_data::change_tool(&mut s.op_dialog.as_mut().unwrap().draft, &t, &machine, material);
    assert_eq!(fin(&s).finish.wall_passes, 13, "draft only");
    assert!(s.apply_op_dialog());
    assert_eq!(fin(&s).finish.wall_passes, 31);
    assert!(s.status.contains("31"), "{}", s.status);
    // Other edits of the roughing leave a hand-set number alone.
    s.cam_engine.operation_mut(OperationId(902)).unwrap().finish.wall_passes = 5;
    s.op_dialog.as_mut().unwrap().draft.feed_rate += 1.0;
    assert!(s.apply_op_dialog());
    assert_eq!(fin(&s).finish.wall_passes, 5);
}

/// M60: tessellation is one drop-down section of the „Ansicht“ tab (presets
/// there; the browser panel no longer carries it); presets still apply.
#[test]
fn m60_tessellation_in_view_ribbon() {
    use crate::cad::tessellation::TessellationQuality as Q;
    use crate::ui::toolbar::{TESS_IDS, TESS_SECTION};
    let layout = ribbon_layout(RibbonTab::Ansicht);
    let tess: Vec<_> = layout.iter().filter(|(t, _)| *t == TESS_SECTION).collect();
    assert_eq!(tess.len(), 1, "one tessellation section");
    assert_eq!(tess[0].1, TESS_IDS);
    let mut s = headless_state();
    for (id, q) in [("tess.fine", Q::Fine), ("tess.coarse", Q::Coarse), ("tess.medium", Q::Medium)] {
        run(&mut s, id);
        assert_eq!(s.tessellation_quality, q, "{id}");
        assert!((s.tessellation_tolerance - q.linear_deflection()).abs() < 1e-12);
    }
}

/// M61: an operation's properties are its browser branch; the separate
/// properties panel is hidden while an operation is the selection.
#[test]
fn m61_operation_properties_are_browser_branch() {
    let mut s = headless_state();
    load_gallery(&mut s);
    assert_eq!(run(&mut s, "feature.recognize").0, Dispatch::Ran);
    assert_eq!(run(&mut s, "stock.from_model").0, Dispatch::Ran);
    assert_eq!(run(&mut s, "plan.auto").0, Dispatch::Ran);
    s.cam_engine.selected_operation = None;
    s.cam_engine.selected_feature = None;
    // M75: the properties panel is gone altogether.
    assert!(!crate::ui::properties::panel_visible(&s), "no panel at all");
    let id = s.cam_engine.operation_order[0];
    let _ = s.select_operation_gui(id);
    assert!(!crate::ui::properties::panel_visible(&s), "op selected → no panel");
    let op = s.cam_engine.operation(id).unwrap().clone();
    let rows = crate::ui::model_tree::op_branch_rows(&s, &op);
    let keys: Vec<_> = rows.iter().map(|(k, _)| *k).collect();
    for k in ["Strategie", "Werkzeug", "Feature", "Aufspannung", "Tiefe", "Zustellung", "Schrittweite", "F / S", "Aktiv"] {
        assert!(keys.contains(&k), "{k} missing in branch");
    }
    let v = |k: &str| rows.iter().find(|(kk, _)| *kk == k).unwrap().1.clone();
    assert_eq!(v("Strategie"), op.kind.label());
    assert_eq!(v("Zustellung"), format!("{:.2} mm", op.stepdown));
    if let Some(setup) = op.setup_id.and_then(|sid| s.cam_engine.setup(sid)) {
        let slot = setup.wcs_slot.label();
        assert_eq!(v("Aufspannung").matches(slot).count(), 1, "WCS slot shown once");
    }
    // M75: nothing selected — still no panel (properties are browser branches).
    s.cam_engine.selected_operation = None;
    s.cam_engine.selected_feature = None;
    assert!(!crate::ui::properties::panel_visible(&s));
}

/// M62: features appear once in the browser (body „Features“ folder) and
/// their properties are their branch; panel hidden for a feature selection;
/// branch edits use the same engine calls as before.
#[test]
fn m62_feature_properties_are_browser_branch() {
    use crate::ui::feature_branch::{FeatureEdit, apply, feature_rows};
    let mut s = headless_state();
    load_gallery(&mut s);
    assert_eq!(run(&mut s, "feature.recognize").0, Dispatch::Ran);
    s.cam_engine.selected_operation = None;
    s.cam_engine.selected_feature = None;
    s.scene.set_selection(None);
    assert!(!crate::ui::properties::panel_visible(&s), "M75: no panel at all");
    let f = s.cam_engine.features[0].clone();
    s.cam_engine.select_feature_only(f.id);
    assert!(!crate::ui::properties::panel_visible(&s), "feature selected → no panel");
    let rows = feature_rows(&s, &f);
    let keys: Vec<_> = rows.iter().map(|(k, _)| *k).collect();
    for k in ["Typ", "Konfidenz", "Status", "Maße", "Maßherkunft", "Flächen", "Operationen"] {
        assert!(keys.contains(&k), "{k} missing in feature branch");
    }
    // Every feature belongs to a body in the scene (no orphan folder needed).
    let bodies: std::collections::HashSet<_> =
        s.scene.objects.iter().filter_map(|o| o.cad_body_id).collect();
    assert!(s.cam_engine.features.iter().all(|f| bodies.contains(&f.body_id)));
    // Branch edit: reverse direction.
    apply(&mut s, f.id, FeatureEdit::ReverseDirection);
    let o = s.cam_engine.feature(f.id).unwrap().orientation;
    assert!((o + f.orientation).length() < 1e-9, "orientation reversed");
}

/// M63: the browser panel has the tabs Modell (first, default) and Setup.
#[test]
fn m63_browser_tabs_modell_then_setup() {
    use crate::app::state::BrowserTab;
    assert_eq!(BrowserTab::ALL, [BrowserTab::Modell, BrowserTab::Setup]);
    assert_eq!(BrowserTab::ALL.map(|t| t.label()), ["Modell", "Setup"]);
    let s = headless_state();
    assert_eq!(s.browser_tab, BrowserTab::Modell, "Modell is the start tab");
}

/// M67: the operation window offers only the entries the generator implements
/// per strategy — pockets choose (helix / ramp / automatic), others show their
/// fixed entry, drilling without an axially cutting tool has none; never a
/// vertical plunge for milling.
#[test]
fn m67_entry_options_per_operation() {
    use crate::cam::operations::{LeadStrategy as L, OperationKind as K, current_entry, entry_options};
    let pocket = entry_options(K::PocketMilling, None);
    // 2026-12-05: from outside through an open side, else helix — first.
    assert_eq!(pocket.iter().map(|o| o.lead).collect::<Vec<_>>(), vec![L::Outside, L::Helix, L::Ramp, L::Plunge]);
    // M71: contours choose between the ramp on the contour and arc leads.
    let contour = entry_options(K::ContourMilling, None);
    assert_eq!(contour.iter().map(|o| o.lead).collect::<Vec<_>>(), vec![L::Ramp, L::Arc]);
    // M73: facing / stock clearing, slot and adaptive offer variants too.
    assert_eq!(entry_options(K::FaceMilling, None).iter().map(|o| o.lead).collect::<Vec<_>>(), vec![L::Plunge, L::Outside]);
    assert_eq!(entry_options(K::SlotMilling, None).iter().map(|o| o.lead).collect::<Vec<_>>(), vec![L::Plunge, L::Ramp, L::Helix]);
    assert_eq!(entry_options(K::AdaptiveClearing, None).iter().map(|o| o.lead).collect::<Vec<_>>(), vec![L::Plunge, L::Helix, L::Outside]);
    for k in [K::ThreeDFinishing] {
        let o = entry_options(k, None);
        assert_eq!(o.len(), 1, "{k:?}: fixed entry");
        assert!(!o[0].label.to_lowercase().contains("senkrecht"), "{k:?}: no plunge for milling");
    }
    let mut em = crate::cam::tool::CuttingToolSpec::end_mill(crate::scene::object_id::ToolId(1), "EM6", 6.0);
    em.center_cutting = false;
    assert!(entry_options(K::Drilling, Some(&em)).is_empty(), "no admissible entry");
    em.center_cutting = true;
    assert_eq!(entry_options(K::Drilling, Some(&em))[0].label, "Senkrecht (Bohrzyklus)");
    // Pocket: lead_in None counts as automatic; Helix stays Helix.
    assert_eq!(current_entry(K::PocketMilling, L::None, None).unwrap().lead, L::Plunge);
    assert_eq!(current_entry(K::PocketMilling, L::Helix, None).unwrap().lead, L::Helix);
    // A dialog choice is applied to the plan like every other setting.
    let mut s = headless_state();
    load_gallery(&mut s);
    assert_eq!(run(&mut s, "feature.recognize").0, Dispatch::Ran);
    assert_eq!(run(&mut s, "stock.from_model").0, Dispatch::Ran);
    assert_eq!(run(&mut s, "plan.auto").0, Dispatch::Ran);
    let id = s
        .cam_engine
        .operations
        .iter()
        .find(|o| o.kind == K::PocketMilling)
        .map(|o| o.id)
        .expect("pocket op");
    assert!(s.open_op_dialog(id));
    s.op_dialog.as_mut().unwrap().draft.lead_in = L::Ramp;
    s.close_op_dialog(true);
    assert_eq!(s.cam_engine.operation(id).unwrap().lead_in, L::Ramp);
    // Every offered pocket entry gives a valid path wherever the automatic
    // one does (gallery: 7 pocket operations, one each — all with a path).
    let mut counts = Vec::new();
    for lead in [L::Ramp, L::Helix, L::Plunge] {
        for o in s.cam_engine.operations.iter_mut().filter(|o| o.kind == K::PocketMilling) {
            o.lead_in = lead;
        }
        assert_eq!(run(&mut s, "plan.toolpaths").0, Dispatch::Ran);
        let ok = s
            .cam_engine
            .operations
            .iter()
            .filter(|o| o.kind == K::PocketMilling && o.toolpath_id.is_some())
            .count();
        counts.push(ok);
    }
    assert!(counts.iter().all(|c| *c == counts[2]), "pocket paths per entry {counts:?}");
    assert!(counts[2] >= 7, "{counts:?}");
}

/// M76: deleting an operation removes its toolpath too (scene object in the
/// model tree, caches); later operations with paths become outdated.
#[test]
fn m76_delete_operation_removes_its_toolpath() {
    let mut s = headless_state();
    load_gallery(&mut s);
    assert_eq!(run(&mut s, "feature.recognize").0, Dispatch::Ran);
    assert_eq!(run(&mut s, "stock.from_model").0, Dispatch::Ran);
    assert_eq!(run(&mut s, "plan.auto").0, Dispatch::Ran);
    assert_eq!(run(&mut s, "plan.toolpaths").0, Dispatch::Ran);
    let order = s.cam_engine.operation_order.clone();
    let (id, tid) = order
        .iter()
        .take(order.len() / 2)
        .find_map(|o| s.cam_engine.operation(*o).and_then(|op| op.toolpath_id.map(|t| (*o, t))))
        .expect("op with path in the first half");
    let scene_obj = *s.cam.toolpath_objects.get(&tid).expect("scene object of the path");
    // M79: paths of later operations become invalid and leave the viewport too.
    let pos = order.iter().position(|o| *o == id).unwrap();
    let earlier_paths = order[..pos]
        .iter()
        .filter(|o| s.cam_engine.operation(**o).is_some_and(|op| op.toolpath_id.is_some()))
        .count();
    let later: Vec<_> = order[pos + 1..]
        .iter()
        .copied()
        .filter(|o| s.cam_engine.operation(*o).is_some_and(|op| op.toolpath_id.is_some()))
        .collect();
    s.cam_engine.selected_operation = Some(id);
    assert_eq!(run(&mut s, "op.remove").0, Dispatch::Ran);
    assert!(s.cam_engine.operation(id).is_none(), "operation gone");
    assert!(!s.cam.toolpaths.contains_key(&tid), "toolpath gone");
    assert_eq!(s.cam.toolpaths.len(), earlier_paths, "only earlier paths remain");
    for o in &later {
        assert!(s.cam_engine.operation(*o).unwrap().toolpath_id.is_none(), "later path removed");
        assert_eq!(
            crate::app::op_status::op_status(&s.cam, s.cam_engine.operation(*o).unwrap()),
            crate::app::op_status::OpStatus::Outdated
        );
    }
    assert!(s.scene.get(scene_obj).is_none(), "scene object (model tree entry) gone");
    assert!(!s.cam.toolpath_playback_order().contains(&tid));
    assert!(!s.cam.outdated_ops.is_empty(), "later paths are outdated");
}

/// M77: the facing pass after an adaptive face clearing can be switched off
/// and on in the operation window (applied with Anwenden / OK).
#[test]
fn m77_face_after_adaptive_switchable() {
    use crate::cam::operations::OperationKind as K;
    let mut s = headless_state();
    load_gallery(&mut s);
    assert_eq!(run(&mut s, "feature.recognize").0, Dispatch::Ran);
    assert_eq!(run(&mut s, "stock.from_model").0, Dispatch::Ran);
    let f5 = s.cam_engine.features.iter().find(|f| f.name.contains("F5")).unwrap().id;
    let tools: Vec<_> = s.cam.tools.values().cloned().collect();
    let origin = s.cam.wcs_origin;
    let stock = s.cam.stock.clone();
    s.cam_engine.run_scoped_plan(&tools, origin, stock.as_ref(), &[f5], K::AdaptiveClearing);
    let ad = s.cam_engine.operations.iter().find(|o| o.kind == K::AdaptiveClearing).unwrap().id;
    assert!(s.face_after_op(ad).is_none(), "the chosen clearing only");
    // On → added.
    assert!(s.open_op_dialog(ad));
    s.op_dialog.as_mut().unwrap().face_after = Some(true);
    s.close_op_dialog(true);
    assert!(s.face_after_op(ad).is_some());
    // Off → the facing pass is gone after Anwenden.
    assert!(s.open_op_dialog(ad));
    s.op_dialog.as_mut().unwrap().face_after = Some(false);
    assert!(s.op_dialog_dirty());
    s.close_op_dialog(true);
    assert!(s.face_after_op(ad).is_none(), "facing removed");
    // On again → added with the clearing's tool.
    assert!(s.open_op_dialog(ad));
    s.op_dialog.as_mut().unwrap().face_after = Some(true);
    s.close_op_dialog(true);
    let fid = s.face_after_op(ad).expect("facing added again");
    let (a, f) = (s.cam_engine.operation(ad).unwrap(), s.cam_engine.operation(fid).unwrap());
    assert_eq!(a.tool_id, f.tool_id);
    assert_eq!(f.kind, K::FaceMilling);
    let order = &s.cam_engine.operation_order;
    let (pa, pf) = (order.iter().position(|o| *o == ad).unwrap(), order.iter().position(|o| *o == fid).unwrap());
    assert!(pf > pa, "facing after the clearing");
}

/// M79: paths whose inputs change leave the viewport — none right after the
/// generation (no false alarms), all after a stock change, from the first
/// affected operation on after a tool change.
#[test]
fn m79_changed_inputs_remove_paths() {
    let mut s = headless_state();
    load_gallery(&mut s);
    assert_eq!(run(&mut s, "feature.recognize").0, Dispatch::Ran);
    assert_eq!(run(&mut s, "stock.from_model").0, Dispatch::Ran);
    assert_eq!(run(&mut s, "plan.auto").0, Dispatch::Ran);
    assert_eq!(run(&mut s, "plan.toolpaths").0, Dispatch::Ran);
    let paths = s.cam.toolpaths.len();
    assert!(paths > 5);
    // No change → nothing removed (also on repeated checks).
    assert_eq!(s.check_path_inputs(), 0);
    assert_eq!(s.check_path_inputs(), 0);
    assert_eq!(s.cam.toolpaths.len(), paths);
    // Tool change: a later operation's tool gets another feed in the table.
    let order = s.cam_engine.operation_order.clone();
    let (pos, tool) = order
        .iter()
        .enumerate()
        .skip(order.len() / 2)
        .find_map(|(i, o)| {
            let op = s.cam_engine.operation(*o)?;
            op.toolpath_id?;
            op.tool_id.map(|t| (i, t))
        })
        .expect("later op with path and tool");
    let first_user = order
        .iter()
        .position(|o| s.cam_engine.operation(*o).is_some_and(|op| op.tool_id == Some(tool) && op.toolpath_id.is_some()))
        .unwrap();
    assert!(first_user <= pos);
    s.cam.tools.get_mut(&tool).unwrap().default_feed += 111.0;
    let removed = s.check_path_inputs();
    assert!(removed > 0, "tool change removes paths");
    for (i, o) in order.iter().enumerate() {
        let op = s.cam_engine.operation(*o).unwrap();
        if i < first_user {
            assert!(
                op.toolpath_id.is_some() || s.cam.outdated_ops.get(o).is_none(),
                "operations before the change stay"
            );
        } else {
            assert!(op.toolpath_id.is_none(), "path from the changed operation on removed");
        }
    }
    // Rebuild, then a stock change removes every path.
    assert_eq!(run(&mut s, "plan.toolpaths").0, Dispatch::Ran);
    assert_eq!(s.check_path_inputs(), 0);
    let mut st = s.cam.stock.clone().unwrap();
    st.margin += 1.0;
    let mut bb = st.aabb;
    bb.max.z += 1.0;
    let _ = s.cam.set_stock_from_aabb(&mut s.scene, bb, 0.0);
    assert!(s.check_path_inputs() > 0);
    assert!(s.cam.toolpaths.is_empty(), "stock change: all paths removed");
}

/// Rohteil-Dialog: „Modell“ opens the dialog; round stock from the workpiece
/// is a cylinder holding the part, its envelope corners are air in the
/// material model (HeightField below the stock top there).
#[test]
fn stock_dialog_round_from_part() {
    use crate::cam::stock::StockShape;
    use glam::dvec3;
    use crate::cam::stock_spec::{StockForm, StockSizing};
    let mut s = headless_state();
    load_gallery(&mut s);
    assert_eq!(run(&mut s, "stock.dialog").0, Dispatch::Ran);
    let dlg = s.stock_dialog.clone().expect("dialog open");
    assert!(dlg.spec.len_x > dlg.part.size().x && dlg.spec.height > dlg.part.size().z);
    s.stock_spec = crate::cam::stock_spec::StockSpec {
        form: StockForm::Round,
        sizing: StockSizing::FromPart,
        radial: 1.0,
        z_pos: 1.0,
        z_neg: 0.0,
        ..dlg.spec.clone()
    };
    commands::create_stock_from_spec(&mut s).unwrap();
    let st = s.cam.stock.clone().unwrap();
    let StockShape::Cylinder { center, radius, half_len, .. } = st.shape else {
        panic!("{:?}", st.shape)
    };
    assert!(st.bottom_flush);
    let part = dlg.part;
    for c in [part.min, dvec3(part.max.x, part.min.y, part.min.z), part.max] {
        assert!((c.x - center.x).hypot(c.y - center.y) <= radius + 1e-6, "part corner inside");
    }
    let hf = s.cam.heightfield.as_ref().expect("heightfield");
    let below_top = center.z + half_len - 1.0;
    assert!(hf.remaining_contains_world(dvec3(center.x, center.y, below_top)));
    let corner = dvec3(st.aabb.min.x + 1.0, st.aabb.min.y + 1.0, below_top);
    assert!(!st.contains_world(corner));
    assert!(!hf.remaining_contains_world(corner), "envelope corner is air");
    // Exact Ø too small → refused, the old stock stays.
    s.stock_spec.sizing = StockSizing::Exact;
    s.stock_spec.diameter = 10.0;
    assert!(commands::create_stock_from_spec(&mut s).unwrap_err().contains("ragt aus"));
    assert!(matches!(s.cam.stock.as_ref().unwrap().shape, StockShape::Cylinder { .. }));
    // Rectangular, exact: centred on the part.
    s.stock_spec = crate::cam::stock_spec::StockSpec { form: StockForm::Rect, ..dlg.spec.clone() };
    s.stock_spec.sizing = StockSizing::Exact;
    commands::create_stock_from_spec(&mut s).unwrap();
    let st = s.cam.stock.clone().unwrap();
    assert!((st.size().x - dlg.spec.len_x).abs() < 1e-9 && (st.size().z - dlg.spec.height).abs() < 1e-9);
    assert!(((st.aabb.min.x + st.aabb.max.x) - (part.min.x + part.max.x)).abs() < 1e-9);
}

/// Round stock through the whole plan: the engine hands the circle to the
/// generators — no clearing / facing feed beyond circle + R.
#[test]
fn round_stock_paths_stay_on_the_circle() {
    use crate::cam::operations::OperationKind;
    use crate::cam::stock::StockShape;
    use crate::cam::stock_spec::{StockForm, StockSizing, StockSpec};
    let mut s = headless_state();
    load_gallery(&mut s);
    assert_eq!(run(&mut s, "feature.recognize").0, Dispatch::Ran);
    s.stock_spec = StockSpec { form: StockForm::Round, sizing: StockSizing::FromPart, ..StockSpec::default() };
    commands::create_stock_from_spec(&mut s).unwrap();
    let StockShape::Cylinder { center, radius, .. } = s.cam.stock.clone().unwrap().shape else {
        panic!()
    };
    assert_eq!(run(&mut s, "plan.auto").0, Dispatch::Ran);
    assert_eq!(run(&mut s, "plan.toolpaths").0, Dispatch::Ran);
    let mut checked = 0;
    for op in &s.cam_engine.operations {
        if !matches!(op.kind, OperationKind::StockClearing | OperationKind::FaceMilling) {
            continue;
        }
        let Some(tp) = op.toolpath_id.and_then(|t| s.cam.toolpaths.get(&t)) else { continue };
        let rt = op.tool_id.and_then(|t| s.cam.tools.get(&t)).map_or(5.0, |t| t.diameter * 0.5);
        for p in tp.points.iter().filter(|p| p.motion == crate::cam::toolpath::MotionType::Feed) {
            let d = (p.position.x - center.x).hypot(p.position.y - center.y);
            assert!(d <= radius + rt + 0.5, "{}: feed {d:.2} from the axis (R {radius:.2})", op.name);
        }
        checked += 1;
    }
    assert!(checked > 0, "{}", s.status);
}

/// Rohteil-Dialog with different allowances per side (the user's values:
/// −X 2, +X 10, −Y 2, +Y 2, −Z 0, +Z 2): every consumer sees exactly that
/// box — stock, scene object, HeightField, RestVolume3D, the jobs of the
/// generated paths (feeds reach the +X allowance).
#[test]
fn stock_dialog_asymmetric_allowances_reach_every_consumer() {
    use crate::cam::stock_spec::StockSpec;
    use glam::dvec3;
    let mut s = headless_state();
    load_gallery(&mut s);
    assert_eq!(run(&mut s, "feature.recognize").0, Dispatch::Ran);
    let part = crate::cam::CamSession::workpiece_world_aabb(&s.scene).unwrap();
    s.stock_spec = StockSpec { x_neg: 2.0, x_pos: 10.0, y_neg: 2.0, y_pos: 2.0, z_neg: 0.0, z_pos: 2.0, ..StockSpec::default() };
    commands::create_stock_from_spec(&mut s).unwrap();
    let st = s.cam.stock.clone().unwrap();
    let want_min = part.min - dvec3(2.0, 2.0, 0.0);
    let want_max = part.max + dvec3(10.0, 2.0, 2.0);
    let near = |a: glam::DVec3, b: glam::DVec3| (a - b).abs().max_element() < 1e-6;
    assert!(near(st.aabb.min, want_min) && near(st.aabb.max, want_max), "stock {:?}, part {:?}", st.aabb, part);
    assert!(st.bottom_flush);
    // Scene object.
    let obj = s.scene.get(s.cam.stock_object.unwrap()).unwrap();
    let ob = obj.bounding_box.unwrap();
    assert!(near(ob.min, want_min) && near(ob.max, want_max), "scene {ob:?}");
    // HeightField: material from −X−2 … +X+10, top at part top + 2.
    let hf = s.cam.heightfield.as_ref().unwrap();
    let wb = hf.world_aabb();
    assert!(wb.min.x <= want_min.x + 1e-6 && wb.max.x >= want_max.x - 1e-6, "hf {wb:?}");
    let z = want_max.z - 0.5;
    assert!(hf.remaining_contains_world(dvec3(want_max.x - 1.0, part.min.y + 1.0, z)), "material in the +X allowance");
    assert!(!hf.remaining_contains_world(dvec3(want_max.x + 1.0, part.min.y + 1.0, z)));
    // RestVolume3D.
    s.cam.rebuild_rest3d_timed();
    let rv = s.cam.rest3d.as_ref().expect("rest3d");
    assert!(rv.bounds.min.x <= want_min.x + 1e-6 && rv.bounds.max.x >= want_max.x - 1e-6, "rest3d {:?}", rv.bounds);
    assert!(rv.contains_world(dvec3(want_max.x - 1.0, part.min.y + 1.0, z)));
    // Generated paths: the top clearing reaches into the +X allowance.
    assert_eq!(run(&mut s, "plan.auto").0, Dispatch::Ran);
    assert_eq!(run(&mut s, "plan.toolpaths").0, Dispatch::Ran);
    let max_x = s.cam.toolpaths.values()
        .flat_map(|tp| tp.points.iter())
        .filter(|p| p.motion == crate::cam::toolpath::MotionType::Feed && p.position.z > part.max.z - 1e-6)
        .map(|p| p.position.x)
        .fold(f64::MIN, f64::max);
    assert!(max_x > part.max.x + 4.0, "feeds above the part reach x = {max_x:.2} (part to {:.2}, stock to {:.2})", part.max.x, want_max.x);
}

/// 2026-12-10 (reported: „nach Anlegen des Rohteils wird der WCS nicht neu
/// ausgerichtet“): a zero on a corner, face centre or the middle of the stock
/// goes to the same place of a new stock, also when the old one was removed
/// first; any other zero stays.
#[test]
fn wcs_follows_a_new_stock() {
    let mut s = headless_state();
    load_gallery(&mut s);
    commands::create_stock_from_spec(&mut s).unwrap();
    let at = |b: crate::geometry::bounding_box::Aabb, k: [f64; 3]| b.min + (b.max - b.min) * glam::DVec3::from_array(k);
    for (i, k) in [[0.0, 0.0, 0.0], [0.5, 0.5, 1.0], [1.0, 0.0, 1.0], [0.5, 0.5, 0.5]].into_iter().enumerate() {
        for remove in [false, true] {
            let o = at(s.cam.stock.as_ref().unwrap().aabb, k);
            s.cam.set_wcs_origin_everywhere(&mut s.cam_engine, o);
            if remove {
                assert_eq!(run(&mut s, "stock.clear").0, Dispatch::Ran);
            }
            s.stock_spec.x_neg += 3.0;
            s.stock_spec.y_pos += 1.0;
            s.stock_spec.z_pos += 2.0;
            commands::create_stock_from_spec(&mut s).unwrap();
            let want = at(s.cam.stock.as_ref().unwrap().aabb, k);
            assert!((s.cam.wcs_origin - want).length() < 1e-9, "{i} {remove}: {:?}, want {want:?}", s.cam.wcs_origin);
            assert_eq!(s.cam_engine.wcs.active_frame().origin, s.cam.wcs_origin);
            assert!((want - o).length() < 1e-9 || s.status.contains("Nullpunkt neu ausgerichtet"), "{}", s.status);
        }
    }
    let o = s.cam.stock.as_ref().unwrap().aabb.min + glam::DVec3::new(7.3, 4.1, 2.2);
    s.cam.set_wcs_origin_everywhere(&mut s.cam_engine, o);
    s.stock_spec.x_neg += 3.0;
    commands::create_stock_from_spec(&mut s).unwrap();
    assert_eq!(s.cam.wcs_origin, o);
}

/// 2026-12-30: the stock is edited in its dialog, which opens with the values
/// of the stock there is — also of one from a loaded project — and not with
/// those typed last. Left as it was it keeps the paths.
#[test]
fn the_stock_is_edited_with_its_own_values() {
    use crate::cam::stock_spec::{StockForm, StockSizing, StockSpec};
    use crate::ui::stock_dialog::accept;
    let mut s = headless_state();
    commands::open_stock_edit(&mut s);
    assert!(s.stock_dialog.is_none() && !s.status.is_empty());
    load_gallery(&mut s);
    commands::open_stock_edit(&mut s);
    assert!(s.stock_dialog.is_none(), "nothing to edit yet");
    let last = s.stock_spec.clone();
    let rect = StockSpec { x_neg: 3.0, y_pos: 4.5, z_pos: 1.5, z_neg: 1.0, ..Default::default() };
    let exact = StockSpec { sizing: StockSizing::Exact, len_x: 400.0, len_y: 300.0, height: 80.0, ..Default::default() };
    let round = StockSpec { form: StockForm::Round, radial: 2.5, z_pos: 3.0, ..Default::default() };
    for (spec, loaded) in [(&rect, false), (&rect, true), (&exact, false), (&exact, true), (&round, false), (&round, true)] {
        commands::create_stock(&mut s, spec.clone()).unwrap();
        if loaded {
            s.stock_origin = None;
        }
        let before = s.cam.stock.clone().unwrap();
        commands::open_stock_edit(&mut s);
        let d = s.stock_dialog.take().unwrap_or_else(|| panic!("{spec:?} {loaded}: {}", s.status));
        assert_eq!(d.spec.form, spec.form);
        if !loaded {
            assert_eq!(d.spec.sizing, spec.sizing);
        }
        // Made again with these values it is the same stock.
        commands::create_stock(&mut s, d.spec.clone()).unwrap();
        let again = s.cam.stock.clone().unwrap();
        assert!((again.aabb.min - before.aabb.min).length() < 1e-5 && (again.aabb.max - before.aabb.max).length() < 1e-5, "{spec:?} {loaded}: {:?} {:?}", again.aabb, before.aabb);
        // The exact sizes are those of the stock too.
        let size = before.size();
        assert!((d.spec.height - size.z).abs() < 1e-5, "{:?} {size:?}", d.spec);
        if spec.form == StockForm::Rect {
            assert!((d.spec.len_x - size.x).abs() < 1e-5 && (d.spec.len_y - size.y).abs() < 1e-5, "{:?} {size:?}", d.spec);
        }
        assert_eq!(s.stock_spec, last);
    }
    // Unchanged: nothing happens. Changed: the new stock, and the values
    // typed last stay for the next part.
    commands::create_stock(&mut s, rect.clone()).unwrap();
    let (before, origin) = (s.cam.stock.clone(), s.stock_origin.clone());
    commands::open_stock_edit(&mut s);
    let mut d = s.stock_dialog.take().unwrap();
    assert_eq!(accept(&mut s, &d), Ok(0));
    assert_eq!((&s.cam.stock, &s.stock_origin), (&before, &origin));
    d.spec.z_pos += 5.0;
    accept(&mut s, &d).unwrap();
    let grown = s.cam.stock.as_ref().unwrap().aabb.max.z - before.as_ref().unwrap().aabb.max.z;
    assert!((grown - 5.0).abs() < 1e-6, "{grown}");
    assert_eq!(s.stock_spec, last);
    assert_eq!(run(&mut s, "edit.undo").0, Dispatch::Ran);
    assert_eq!(s.cam.stock, before);
    // What an earlier clamping left has no values to change.
    let bounds = before.unwrap().aabb;
    s.cam.stock.as_mut().unwrap().shape = crate::cam::stock::StockShape::Columns { bounds, nx: 1, ny: 1, cols: vec![vec![[bounds.min.z, bounds.max.z]]] };
    commands::open_stock_edit(&mut s);
    assert!(s.stock_dialog.is_none());
    assert_eq!(s.status, t!("stock_dialog.own_shape"));
}

/// 2026-12-21: another stock afterwards — every path is outdated, also one
/// from a loaded project (no recorded inputs) and where the part had to be
/// moved, and the vise jaws clamp the new stock, also after the old one was
/// removed. The same stock made again changes nothing.
#[test]
fn a_new_stock_outdates_the_paths_and_is_clamped_again() {
    use crate::app::op_status::{OpStatus, op_status};
    let mut s = headless_state();
    load_gallery(&mut s);
    assert_eq!(run(&mut s, "feature.recognize").0, Dispatch::Ran);
    commands::create_stock_from_spec(&mut s).unwrap();
    assert_eq!(run(&mut s, "machine.fixtures").0, Dispatch::Ran);
    assert_eq!(run(&mut s, "plan.auto").0, Dispatch::Ran);
    let clamped = |s: &AppState| {
        let st = s.cam.stock.as_ref().unwrap().aabb;
        let jaws: Vec<_> = s.cam.fixture_object_ids().iter().map(|id| s.scene.get(*id).unwrap().bounding_box.unwrap()).collect();
        assert_eq!(jaws.len(), 2, "{}", s.status);
        assert!((jaws[0].max.x - st.min.x).abs() < 1e-6 && (jaws[1].min.x - st.max.x).abs() < 1e-6, "{jaws:?} at {st:?}");
        assert!((jaws[0].min.z - st.min.z).abs() < 1e-6, "{jaws:?} at {st:?}");
    };
    // Wider; lower underside (the part moves in Z); removed first.
    for (case, grow) in [("wider", [2.0, 0.0]), ("lower", [0.0, 3.0]), ("removed", [2.0, 0.0])] {
        assert_eq!(run(&mut s, "plan.toolpaths").0, Dispatch::Ran);
        let had: Vec<_> = s.cam_engine.operations.iter().filter(|o| o.toolpath_id.is_some()).map(|o| o.id).collect();
        assert!(had.len() > 5, "{case}: {}", s.status);
        commands::create_stock_from_spec(&mut s).unwrap();
        assert_eq!(s.cam_engine.operations.iter().filter(|o| o.toolpath_id.is_some()).count(), had.len(), "{case}, same stock: {}", s.status);
        // As after loading a project.
        s.cam.path_inputs.clear();
        if case == "removed" {
            assert_eq!(run(&mut s, "stock.clear").0, Dispatch::Ran);
            assert!(s.cam.fixture_object_ids().is_empty());
        }
        s.stock_spec.x_neg += grow[0];
        s.stock_spec.x_pos += grow[0];
        s.stock_spec.z_neg += grow[1];
        commands::create_stock_from_spec(&mut s).unwrap();
        assert!(s.cam.toolpaths.is_empty(), "{case}");
        for id in &had {
            let op = s.cam_engine.operation(*id).unwrap();
            assert!(s.cam.outdated_ops.contains(id), "{case}: {}", op.name);
            assert!(!matches!(op_status(&s.cam, op), OpStatus::NoPath | OpStatus::PathOk), "{case}: {}", op.name);
        }
        assert!(case == "removed" || s.status.contains("veraltet"), "{}", s.status);
        clamped(&s);
    }
}

/// Vorbereiten: the Rohteil nodes (8 corners + 6 face centres) set the WCS —
/// in the session and in the active setup (the export's zero), and the
/// origin survives generating paths.
#[test]
fn wcs_node_sets_session_and_setup_origin() {
    let mut s = headless_state();
    load_gallery(&mut s);
    assert_eq!(run(&mut s, "feature.recognize").0, Dispatch::Ran);
    commands::create_stock_from_spec(&mut s).unwrap();
    let st = s.cam.stock.clone().unwrap();
    let nodes = s.cam.wcs_nodes();
    assert_eq!(nodes.len(), 14);
    assert!(nodes.contains(&st.aabb.min) && nodes.contains(&st.aabb.max));
    let top_centre = glam::DVec3::new(st.aabb.center().x, st.aabb.center().y, st.aabb.max.z);
    assert!(nodes.iter().any(|n| (*n - top_centre).length() < 1e-9));
    assert_eq!(run(&mut s, "plan.auto").0, Dispatch::Ran);
    let sid = s.cam_engine.setups.first().map(|x| x.id).expect("setup");
    s.cam_engine.selected_setup = Some(sid);
    s.cam.set_wcs_origin_everywhere(&mut s.cam_engine, top_centre);
    assert_eq!(s.cam.wcs_origin, top_centre);
    assert_eq!(s.cam_engine.setup(sid).unwrap().frame.origin, top_centre);
    // Generating paths keeps it (the active setup's frame is the authority).
    assert_eq!(run(&mut s, "plan.toolpaths").0, Dispatch::Ran);
    assert_eq!(s.cam.wcs_origin, top_centre);
    // The ribbon buttons set the setup too.
    assert_eq!(run(&mut s, "wcs.stock_min").0, Dispatch::Ran);
    assert_eq!(s.cam_engine.setup(sid).unwrap().frame.origin, st.aabb.min);
    assert_eq!(run(&mut s, "wcs.stock_center").0, Dispatch::Ran);
    assert_eq!(s.cam_engine.setup(sid).unwrap().frame.origin, st.aabb.center());
    assert_eq!(run(&mut s, "wcs.reset").0, Dispatch::Ran);
    assert_eq!(s.cam_engine.setup(sid).unwrap().frame.origin, glam::DVec3::ZERO);
    // Screen pick: the nearest node within the radius.
    let vp = glam::DMat4::IDENTITY;
    let rect = eframe::egui::Rect::from_min_size(eframe::egui::pos2(0.0, 0.0), eframe::egui::vec2(200.0, 200.0));
    let pts = [glam::DVec3::new(0.0, 0.0, 0.0), glam::DVec3::new(0.5, 0.5, 0.0)];
    let hit = crate::viewport::overlays::wcs_node_at(vp, rect, &pts, eframe::egui::pos2(103.0, 98.0));
    assert_eq!(hit, Some(pts[0]));
    assert_eq!(crate::viewport::overlays::wcs_node_at(vp, rect, &pts, eframe::egui::pos2(130.0, 100.0)), None);
}

/// Planfräsen alone on the top face: the auto plan makes one Planfräsen and
/// no Stock-Räumen; it roughs down to the plane in layers ≤ its stepdown.
/// With one finishing stepdown of 0.5 mm the last layer is on the plane and
/// the one above it 0.5 mm higher. „Auto-Plan“ plans at once (no dialog).
#[test]
fn face_milling_roughs_to_plane_with_optional_finishing_stepdowns() {
    use crate::cam::operations::OperationKind as K;
    let mut s = headless_state();
    load_gallery(&mut s);
    assert_eq!(run(&mut s, "feature.recognize").0, Dispatch::Ran);
    commands::create_stock_from_spec(&mut s).unwrap();
    let f5 = s.cam_engine.features.iter().find(|f| f.name.ends_with("F5")).unwrap().id;
    let plane = s.cam_engine.feature(f5).unwrap().position.z;
    assert_eq!(run(&mut s, "plan.dialog").0, Dispatch::Ran);
    let ops: Vec<_> = s.cam_engine.operations.iter().filter(|o| o.feature_id == f5).collect();
    assert_eq!(ops.len(), 1, "{:?}", ops.iter().map(|o| o.kind).collect::<Vec<_>>());
    assert_eq!(ops[0].kind, K::FaceMilling);
    let id = ops[0].id;
    // Feed levels (long horizontal feeds) of the path, top to bottom.
    let levels = |s: &AppState| -> Vec<f64> {
        let op = s.cam_engine.operation(id).unwrap();
        let tp = s.cam.toolpaths.get(&op.toolpath_id.expect("path")).unwrap();
        let mut out: Vec<f64> = Vec::new();
        for w in tp.points.windows(2) {
            let (a, b) = (w[0].position, w[1].position);
            if w[1].motion == crate::cam::toolpath::MotionType::Feed
                && (a.z - b.z).abs() < 1e-9
                && (a - b).length() > 1.0
                && !out.iter().any(|z| (z - b.z).abs() < 1e-6)
            {
                out.push(b.z);
            }
        }
        out.sort_by(|a, b| b.total_cmp(a));
        out
    };
    assert_eq!(run(&mut s, "plan.toolpaths").0, Dispatch::Ran);
    let ap = s.cam_engine.operation(id).unwrap().stepdown;
    let lv = levels(&s);
    assert!((lv.last().unwrap() - plane).abs() < 0.02, "floor {lv:?}, plane {plane:.3}");
    for w in lv.windows(2) {
        assert!(w[0] - w[1] <= ap + 1e-6, "layer {:.3} > ap {ap:.3}: {lv:?}", w[0] - w[1]);
    }
    // One finishing stepdown of 0.5 mm.
    {
        let op = s.cam_engine.operation_mut(id).unwrap();
        op.finish.floor_passes = 1;
        op.finish.floor_step = 0.5;
        op.toolpath_id = None;
    }
    assert_eq!(run(&mut s, "plan.toolpaths").0, Dispatch::Ran);
    let lv = levels(&s);
    let n = lv.len();
    assert!(n >= 2, "{lv:?}");
    assert!((lv[n - 1] - plane).abs() < 0.02, "{lv:?}");
    assert!((lv[n - 2] - (plane + 0.5)).abs() < 0.02, "{lv:?}");
}

/// The clearing of the top face as the chosen tile Stock-Räumen — the auto
/// plan no longer puts one ahead of the Planfräsen (that roughs its overhang
/// itself). Feature: the one of the Planfräsen whose plane lies highest.
fn add_top_face_clearing(s: &mut AppState) -> crate::scene::object_id::OperationId {
    use crate::cam::operations::OperationKind as K;
    let fid = s
        .cam_engine
        .operations
        .iter()
        .filter(|o| o.kind == K::FaceMilling)
        .map(|o| o.feature_id)
        .max_by(|a, b| {
            let z = |f| s.cam_engine.feature(f).unwrap().position.z;
            z(*a).total_cmp(&z(*b))
        })
        .expect("a Planfräsen");
    s.cam_engine.select_feature_only(fid);
    assert_eq!(run(s, "strat.stock").0, Dispatch::Ran);
    s.cam_engine
        .operations
        .iter()
        .find(|o| o.kind == K::StockClearing && o.feature_id == fid)
        .unwrap_or_else(|| panic!("Stock-Räumen tile: {}", s.status))
        .id
}

/// A WCS set by hand applies to every path: all setups take it, existing
/// paths are generated again and start at the new corner, and a run of
/// drillings with one tool starts at the hole nearest to it.
#[test]
fn manual_wcs_applies_to_all_paths() {
    use crate::cam::operations::OperationKind as K;
    let mut s = headless_state();
    load_gallery(&mut s);
    assert_eq!(run(&mut s, "feature.recognize").0, Dispatch::Ran);
    commands::create_stock_from_spec(&mut s).unwrap();
    assert_eq!(run(&mut s, "plan.auto").0, Dispatch::Ran);
    // Rows (zig-zag) start at the corner nearest the WCS.
    let f5 = s.cam_engine.features.iter().find(|f| f.name.ends_with("F5")).unwrap().id;
    let face_id = s.cam_engine.operations.iter().find(|o| o.kind == K::FaceMilling && o.feature_id == f5).unwrap().id;
    s.cam_engine.operation_mut(face_id).unwrap().face_pattern = crate::cam::operations::FacePattern::Zigzag;
    assert_eq!(run(&mut s, "plan.toolpaths").0, Dispatch::Ran);
    let n_paths = s.cam.toolpaths.len();
    let st = s.cam.stock.clone().unwrap();
    let corner = glam::DVec3::new(st.aabb.max.x, st.aabb.max.y, st.aabb.max.z);
    let msg = s.cam.apply_wcs(&mut s.cam_engine, &mut s.scene, s.document.as_ref(), corner);
    assert!(msg.contains("Bahnen neu"), "{msg}");
    assert_eq!(s.cam.toolpaths.len(), n_paths);
    assert!(s.cam_engine.setups.iter().all(|x| x.frame.origin == corner));
    // The facing rows start at the +X/+Y corner now.
    let sc = s.cam_engine.operation(face_id).unwrap();
    let tp = &s.cam.toolpaths[&sc.toolpath_id.unwrap()];
    let p = tp.points.iter().find(|p| p.motion == crate::cam::toolpath::MotionType::Feed).unwrap().position;
    let c = st.aabb.center();
    assert!(p.x > c.x && p.y > c.y, "first facing feed {p:?} not on the WCS side");
    // Drilling runs: nearest hole to the WCS first.
    let order = s.cam_engine.operation_order.clone();
    let op = |id| s.cam_engine.operations.iter().find(|o| o.id == id).unwrap();
    let mut i = 0;
    while i < order.len() {
        let o = op(order[i]);
        if o.kind != K::Drilling {
            i += 1;
            continue;
        }
        let mut j = i + 1;
        while j < order.len() && op(order[j]).kind == K::Drilling && op(order[j]).tool_id == o.tool_id && op(order[j]).setup_id == o.setup_id {
            j += 1;
        }
        let d = |id| (s.cam_engine.feature(op(id).feature_id).unwrap().position - corner).length();
        let first = d(order[i]);
        assert!(order[i..j].iter().all(|id| d(*id) >= first - 1e-9), "drilling run does not start nearest the WCS");
        i = j;
    }
}

/// After a workpiece move the paths are generated like „Bahnen“ (with the
/// CAD document): the same paths, no refused one comes back (without the
/// document a refused facing got a path).
#[test]
fn regeneration_after_move_uses_the_document() {
    use crate::cam::operations::OperationKind as K;
    let mut s = headless_state();
    load_gallery(&mut s);
    assert_eq!(run(&mut s, "feature.recognize").0, Dispatch::Ran);
    commands::create_stock_from_spec(&mut s).unwrap();
    assert_eq!(run(&mut s, "plan.auto").0, Dispatch::Ran);
    assert_eq!(run(&mut s, "plan.toolpaths").0, Dispatch::Ran);
    let with: Vec<String> =
        s.cam_engine.operations.iter().filter(|o| o.toolpath_id.is_some()).map(|o| o.name.clone()).collect();
    s.cam
        .regenerate_after_workpiece_move(&mut s.cam_engine, &mut s.scene, s.document.as_ref(), None)
        .unwrap();
    let after: Vec<String> =
        s.cam_engine.operations.iter().filter(|o| o.toolpath_id.is_some()).map(|o| o.name.clone()).collect();
    // The same paths: none of the refused operations got one.
    assert_eq!(after, with);
    // The slanted face that was a refused (tilted) facing is milled in
    // steps; with the document it has a path.
    assert!(s.cam_engine.operations.iter().any(|o| o.kind == K::StepMilling && o.toolpath_id.is_some()), "the steps of the slanted face");
}

/// The outer contour of a plate is cut down to the part bottom, not just one
/// stepdown below its top face (Sample Plate: face z 8, bottom z 0), and
/// starts below what the stock clearing already removed; with stock left
/// below, the contour is listed as not cutting through.
#[test]
fn outer_contour_reaches_the_part_bottom() {
    use crate::cam::operations::OperationKind as K;
    let mut s = headless_state();
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/Sample Plate.step");
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import(&p, 0.2).unwrap();
    s.replace_model(doc, scene);
    assert_eq!(run(&mut s, "feature.recognize").0, Dispatch::Ran);
    // 2 mm of stock below the part (the default lies flush now).
    s.stock_spec = crate::cam::stock_spec::StockSpec { z_neg: 2.0, ..Default::default() };
    commands::create_stock_from_spec(&mut s).unwrap();
    assert_eq!(run(&mut s, "plan.auto").0, Dispatch::Ran);
    assert_eq!(run(&mut s, "plan.toolpaths").0, Dispatch::Ran);
    let part = s.document.as_ref().unwrap().bounding_box.unwrap();
    // Laid onto the table with the 2 mm below: the part stands that high.
    let lz = glam::DVec3::Z * s.cam_engine.workpiece_z;
    let part = crate::geometry::bounding_box::Aabb { min: part.min + lz, max: part.max + lz };
    let op = s.cam_engine.operations.iter().find(|o| o.kind == K::ContourMilling).expect("contour planned");
    let tp = s.cam.toolpaths.get(&op.toolpath_id.expect("contour path")).unwrap();
    let low = tp
        .points
        .iter()
        .filter(|p| p.motion == crate::cam::toolpath::MotionType::Feed)
        .map(|p| p.position.z)
        .fold(f64::INFINITY, f64::min);
    assert!((low - part.min.z).abs() < 0.05, "contour floor {low:.3}, part bottom {:.3}", part.min.z);
    let high = tp
        .points
        .iter()
        .filter(|p| p.motion == crate::cam::toolpath::MotionType::Feed)
        .map(|p| p.position.z)
        .fold(f64::NEG_INFINITY, f64::max);
    // Stock-Räumen took everything above the face (+0.3) first: the contour
    // starts there, not at the stock top.
    let face = s.cam_engine.features.iter().find(|f| f.name.ends_with("F6")).unwrap().position.z;
    assert!(high < face + 1.0, "contour starts at {high:.3}, cleared down to {:.3}", face + 0.3);
    let (ops, _) = s.cam.ops_stopped_by_bottom_stock(&s.cam_engine, &s.scene).expect("stock below");
    assert!(ops.iter().any(|n| n == &op.name), "{ops:?}");
    // The same for adaptive profiling (M69) around the contour.
    let op_id = op.id;
    s.cam_engine.operation_mut(op_id).unwrap().adaptive_profile = true;
    assert_eq!(run(&mut s, "plan.toolpaths").0, Dispatch::Ran);
    let op = s.cam_engine.operation(op_id).unwrap();
    let tp = s.cam.toolpaths.get(&op.toolpath_id.unwrap_or_else(|| panic!("adaptive profile: {:?}", op.strategy_notes))).unwrap();
    let high = tp
        .points
        .iter()
        .filter(|p| p.motion == crate::cam::toolpath::MotionType::Feed)
        .map(|p| p.position.z)
        .fold(f64::NEG_INFINITY, f64::max);
    assert!(high < face + 1.0, "adaptive profile starts at {high:.3}");
}

#[test]
fn adaptive_clearing_finishes_floor_and_walls_in_its_last_passes() {
    use crate::cam::operations::OperationKind as K;
    use crate::cam::toolpath::MotionType;
    let mut s = headless_state();
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/Sample Plate.step");
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import(&p, 0.2).unwrap();
    s.replace_model(doc, scene);
    assert_eq!(run(&mut s, "feature.recognize").0, Dispatch::Ran);
    s.stock_spec = Default::default();
    commands::create_stock_from_spec(&mut s).unwrap();
    assert_eq!(run(&mut s, "plan.auto").0, Dispatch::Ran);
    let op_id = add_top_face_clearing(&mut s);
    // Returns the feeds and the floor of the clearing.
    let mut generate = |wall_passes: u32| {
        {
            let op = s.cam_engine.operation_mut(op_id).unwrap();
            op.kind = K::AdaptiveClearing;
            op.finish.floor_passes = 2;
            op.finish.floor_step = 0.2;
            op.finish.wall_passes = wall_passes;
            op.finish.wall_step = 0.3;
        }
        assert_eq!(run(&mut s, "plan.toolpaths").0, Dispatch::Ran);
        let op = s.cam_engine.operation(op_id).unwrap();
        let tp = s
            .cam
            .toolpaths
            .get(&op.toolpath_id.unwrap_or_else(|| panic!("no path: {:?}", op.strategy_notes)))
            .unwrap();
        let floor = s.cam_engine.feature(op.feature_id).unwrap().position.z + op.floor_allowance;
        let feeds: Vec<_> =
            tp.points.iter().filter(|p| p.motion == MotionType::Feed).map(|p| p.position).collect();
        (feeds, floor)
    };
    let at = |feeds: &[glam::DVec3], z: f64| feeds.iter().filter(|p| (p.z - z).abs() < 0.02).count();
    let (floor_only, floor) = generate(0);
    // Floor: the clearing ends 0.4 above, then levels at +0.2 and the floor.
    assert!(at(&floor_only, floor + 0.4) > 10, "clearing level at +0.4");
    assert!(at(&floor_only, floor + 0.2) > 10, "floor finishing level at +0.2");
    assert!(at(&floor_only, floor) > 10, "floor finishing level at the floor");
    // Walls: rings along walls and islands down to the floor, never below it.
    let (with_walls, _) = generate(2);
    assert!(
        at(&with_walls, floor) > at(&floor_only, floor),
        "wall rings at the floor: {} vs {}",
        at(&with_walls, floor),
        at(&floor_only, floor)
    );
    let low = with_walls.iter().map(|p| p.z).fold(f64::INFINITY, f64::min);
    assert!(low > floor - 0.02, "below the floor: {low:.3} < {floor:.3}");
}

#[test]
fn path_scan_judges_each_sample_by_the_material_of_its_moment() {
    use crate::cam::operations::OperationKind as K;
    let mut s = headless_state();
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/Sample Plate.step");
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import(&p, 0.2).unwrap();
    s.replace_model(doc, scene);
    assert_eq!(run(&mut s, "feature.recognize").0, Dispatch::Ran);
    s.stock_spec = Default::default();
    commands::create_stock_from_spec(&mut s).unwrap();
    assert_eq!(run(&mut s, "plan.auto").0, Dispatch::Ran);
    let op_id = add_top_face_clearing(&mut s);
    let others: Vec<_> = s.cam_engine.operations.iter().filter(|o| o.id != op_id).map(|o| o.id).collect();
    for o in others {
        s.cam_engine.operation_mut(o).unwrap().enabled = false;
    }
    s.cam_engine.operation_mut(op_id).unwrap().kind = K::AdaptiveClearing;
    assert_eq!(run(&mut s, "plan.toolpaths").0, Dispatch::Ran);
    s.cam.active_toolpath = s.cam_engine.operation(op_id).unwrap().toolpath_id;
    // Playback halfway: the end of the path (retract out of the cleared
    // face) is not simulated yet — the scan must not take that state.
    s.cam.playback.progress = 0.5;
    s.cam.rebuild_heightfield(false);
    let rep = s.cam.scan_active_path_collisions(Some(&s.cam_engine), &s.scene, false).unwrap();
    assert!(rep.hits.is_empty(), "{}", rep.summary());
}

#[test]
fn adaptive_clearing_from_outside_only_has_room_beside_the_stock() {
    use crate::cam::operations::{LeadStrategy, OperationKind as K};
    use crate::cam::toolpath::MotionType;
    let mut s = headless_state();
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/Sample Plate.step");
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import(&p, 0.2).unwrap();
    s.replace_model(doc, scene);
    assert_eq!(run(&mut s, "feature.recognize").0, Dispatch::Ran);
    s.stock_spec = Default::default();
    commands::create_stock_from_spec(&mut s).unwrap();
    assert_eq!(run(&mut s, "plan.auto").0, Dispatch::Ran);
    let op_id = add_top_face_clearing(&mut s);
    {
        let op = s.cam_engine.operation_mut(op_id).unwrap();
        op.kind = K::AdaptiveClearing;
        op.lead_in = LeadStrategy::Outside;
    }
    assert_eq!(run(&mut s, "plan.toolpaths").0, Dispatch::Ran);
    let op = s.cam_engine.operation(op_id).unwrap();
    let tp = s
        .cam
        .toolpaths
        .get(&op.toolpath_id.unwrap_or_else(|| panic!("no path: {:?}", op.strategy_notes)))
        .unwrap();
    // No helix or ramp inside the stock — every entry of the clearing and
    // every re-entry goes down beside it (before: the only entry the core
    // found was a helix inside, so nothing was left). Straight descents inside
    // are the wall finishing rings going down in the cleared area (air): the
    // entry guard refuses any straight descent into material.
    let st = s.cam.stock.as_ref().unwrap().aabb;
    for w in tp.points.windows(2) {
        let (a, b) = (w[0].position, w[1].position);
        if w[1].motion == MotionType::Feed && b.z < a.z - 1e-4 && b.z < st.max.z {
            let inside = b.x > st.min.x && b.x < st.max.x && b.y > st.min.y && b.y < st.max.y;
            let lateral = (b - a).truncate().length();
            assert!(!inside || lateral < 1e-6, "ramp / helix inside the stock at {b:?}");
        }
    }
}

#[test]
fn stock_clearing_around_islands_enters_beside_the_stock() {
    use crate::cam::toolpath::MotionType;
    let mut s = headless_state();
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/Sample Plate.step");
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import(&p, 0.2).unwrap();
    s.replace_model(doc, scene);
    assert_eq!(run(&mut s, "feature.recognize").0, Dispatch::Ran);
    s.stock_spec = Default::default();
    commands::create_stock_from_spec(&mut s).unwrap();
    assert_eq!(run(&mut s, "plan.auto").0, Dispatch::Ran);
    let sc_id = add_top_face_clearing(&mut s);
    assert_eq!(run(&mut s, "plan.toolpaths").0, Dispatch::Ran);
    let op = s.cam_engine.operation(sc_id).unwrap();
    let tp = s
        .cam
        .toolpaths
        .get(&op.toolpath_id.unwrap_or_else(|| panic!("no path: {:?}", op.strategy_notes)))
        .unwrap();
    // The boss makes it adaptive; with room beside the stock it goes down
    // there instead of by a helix in the material.
    let st = s.cam.stock.as_ref().unwrap().aabb;
    let first = tp
        .points
        .windows(2)
        .find(|w| w[1].motion == MotionType::Feed && w[1].position.z < w[0].position.z - 1e-4)
        .map(|w| w[1].position)
        .expect("a descent");
    let inside = first.x > st.min.x && first.x < st.max.x && first.y > st.min.y && first.y < st.max.y;
    assert!(!inside, "first entry inside the stock at {first:?}");
}

#[test]
fn adaptive_clearing_with_islands_finishes_floor_and_island_wall_to_size() {
    use crate::cam::operations::{FinishPasses, OperationKind as K};
    use crate::cam::toolpath::MotionType;
    let mut s = headless_state();
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/Sample Plate.step");
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import(&p, 0.2).unwrap();
    s.replace_model(doc, scene);
    assert_eq!(run(&mut s, "feature.recognize").0, Dispatch::Ran);
    s.stock_spec = Default::default();
    commands::create_stock_from_spec(&mut s).unwrap();
    // The auto plan loads the tools; then plan with the Adaptiv tile only.
    assert_eq!(run(&mut s, "plan.auto").0, Dispatch::Ran);
    let f6 = s.cam_engine.features.iter().find(|f| f.name.ends_with("F6")).unwrap().clone();
    let tools: Vec<_> = s.cam.tools.values().cloned().collect();
    let (origin, stock) = (s.cam.wcs_origin, s.cam.stock.clone());
    s.cam_engine.operations.clear();
    s.cam_engine.run_scoped_plan(&tools, origin, stock.as_ref(), &[f6.id], K::AdaptiveClearing);
    // The boss stands in the region: one finishing pass on floor and wall, no facing.
    let op = s.cam_engine.operations.iter().find(|o| o.kind == K::AdaptiveClearing).expect("adaptive").clone();
    assert_eq!(op.finish, FinishPasses::island_default(), "{:?}", op.strategy_notes);
    assert_eq!(op.floor_allowance, 0.0);
    assert!(!s.cam_engine.operations.iter().any(|o| o.kind == K::FaceMilling));
    let bb = s.document.as_ref().and_then(|d| d.bounding_box);
    s.cam_engine.validate_all(&tools, stock.as_ref(), bb.as_ref());
    let msg = s.cam.generate_planned_toolpaths_ex(&mut s.cam_engine, &mut s.scene, s.document.as_ref());
    let op = s.cam_engine.operation(op.id).unwrap();
    let _ = msg;
    let tp = s
        .cam
        .toolpaths
        .get(&op.toolpath_id.unwrap_or_else(|| panic!("no path: {:?}", op.strategy_notes)))
        .unwrap();
    let face = f6.position.z;
    let feeds: Vec<_> = tp.points.iter().filter(|p| p.motion == MotionType::Feed).map(|p| p.position).collect();
    let low = feeds.iter().map(|p| p.z).fold(f64::INFINITY, f64::min);
    assert!((low - face).abs() < 0.02, "floor to size: {low:.3} vs {face:.3}");
    // The last wall ring runs one tool radius off the real boss wall.
    let (circles, _) =
        crate::cam::validation::facing_obstacle_set_ex(&f6, op.approach, &s.cam_engine.features, 10.0, None)
            .path_keepouts();
    let boss = circles.first().expect("boss");
    let r_tool = s.cam.tools[&op.tool_id.unwrap()].diameter * 0.5;
    let closest = feeds
        .iter()
        .filter(|p| (p.z - face).abs() < 0.02)
        .map(|p| (p.truncate() - boss.center_world.truncate()).length())
        .fold(f64::INFINITY, f64::min);
    let want = boss.radius + r_tool;
    assert!(closest > want - 0.02 && closest < want + 0.2, "ring at {closest:.3}, wall + R = {want:.3}");
    // The stock standing on the boss (Z allowance of the stock) is cleared
    // too: above the boss top its keep-out does not apply, down to that top.
    let top = face + boss.height;
    let over: Vec<f64> = feeds
        .iter()
        .filter(|p| (p.truncate() - boss.center_world.truncate()).length() < boss.radius)
        .map(|p| p.z)
        .collect();
    let lowest = over.iter().copied().fold(f64::INFINITY, f64::min);
    assert!(!over.is_empty() && (lowest - top).abs() < 0.02, "over the boss down to {lowest:.3}, top {top:.3}");
}


/// Chain selection: an outline edge gives its closed chain and a contour —
/// the plate's top edge cuts down to the plate bottom, the boss's top circle
/// down to the plate (the plate stands outside the boss outline); planned
/// with the Kontur tile, both get a path.
#[test]
fn chain_selection_makes_a_contour_the_kontur_tile_plans() {
    use crate::cam::operations::OperationKind as K;
    use crate::viewport::viewport::HoverChain;
    let mut s = headless_state();
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/Sample Plate.step");
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import(&p, 0.2).unwrap();
    s.replace_model(doc, scene);
    assert_eq!(run(&mut s, "feature.recognize").0, Dispatch::Ran);
    s.stock_spec = Default::default();
    commands::create_stock_from_spec(&mut s).unwrap();
    assert_eq!(run(&mut s, "plan.auto").0, Dispatch::Ran);
    let obj = s.scene.objects.iter().find(|o| o.cad_body_id.is_some() && o.mesh_id.is_some()).unwrap().clone();
    let mesh = obj.mesh_id.unwrap();
    let lines = s.scene.edge_lines.get(&mesh).unwrap().clone();
    assert!(lines.iter().all(|l| l.edge_index >= 0), "edge lines carry their B-Rep edge");
    let bb = s.document.as_ref().unwrap().bounding_box.unwrap();
    let at = |z: f64, pred: &dyn Fn(&crate::cad::geometry::EdgeLine) -> bool| {
        lines
            .iter()
            .position(|l| l.points.iter().all(|p| (p.z - z).abs() < 1e-3) && pred(l))
            .unwrap_or_else(|| panic!("no edge at z={z}"))
    };
    let pick = |s: &mut AppState, line: usize, additive: bool| {
        let chain = crate::cam::feature_recognition::edge_chain::chain_from_edge(&lines, line, glam::DVec3::Z).expect("chain");
        let hc = HoverChain {
            body_id: obj.cad_body_id.unwrap(),
            mesh_id: mesh,
            world: s.scene.world_matrix(obj.id).unwrap_or(glam::DMat4::IDENTITY),
            up_local: glam::DVec3::Z,
            chain,
            edge_run: false, round_wall: false,
        };
        s.apply_chain_pick(&hc, additive);
    };
    // Plate: an edge on its right side at the plate top (the boss face F6).
    let plate_top = s.cam_engine.features.iter().find(|f| f.name.ends_with("F6")).unwrap().position.z;
    let outer = at(plate_top, &|l| l.points.iter().all(|p| (p.x - bb.max.x).abs() < 1e-3));
    pick(&mut s, outer, false);
    let plate = s.cam_engine.feature(s.cam_engine.marked_features()[0]).unwrap().clone();
    assert!(plate.name.starts_with("Kontur 80×50"), "{}", plate.name);
    assert!(plate.picked, "only clicked: no feature yet");
    assert!((plate.dimensions.primary - 80.0).abs() < 0.1 && (plate.dimensions.secondary - 50.0).abs() < 0.1);
    assert!((plate.dimensions.depth - (plate_top - bb.min.z)).abs() < 0.05, "plate depth {}", plate.dimensions.depth);
    // The same chain again is the same feature.
    pick(&mut s, outer, false);
    assert_eq!(s.cam_engine.marked_features(), vec![plate.id]);
    // Boss: its top circle, added to the marks.
    let boss_top = bb.max.z;
    let circle = at(boss_top, &|l| l.points.len() > 8);
    pick(&mut s, circle, true);
    let marked = s.cam_engine.marked_features();
    assert_eq!(marked.len(), 2, "{}", s.status);
    let boss = s.cam_engine.feature(marked[1]).unwrap().clone();
    assert!((boss.dimensions.depth - (boss_top - plate_top)).abs() < 0.05, "boss depth {}", boss.dimensions.depth);
    // Kontur tile plans both; paths are generated.
    let tools: Vec<_> = s.cam.tools.values().cloned().collect();
    let (origin, stock) = (s.cam.wcs_origin, s.cam.stock.clone());
    s.cam_engine.run_scoped_plan(&tools, origin, stock.as_ref(), &marked, K::ContourMilling);
    let bbox = s.document.as_ref().and_then(|d| d.bounding_box);
    s.cam_engine.validate_all(&tools, stock.as_ref(), bbox.as_ref());
    let _ = s.cam.generate_planned_toolpaths_ex(&mut s.cam_engine, &mut s.scene, s.document.as_ref());
    for f in [&plate, &boss] {
        let op = s
            .cam_engine
            .operations
            .iter()
            .find(|o| o.feature_id == f.id && o.kind == K::ContourMilling)
            .unwrap_or_else(|| panic!("no contour op for {}", f.name));
        assert!(op.toolpath_id.is_some(), "{}: {:?}", f.name, op.strategy_notes);
        assert!(!s.cam_engine.feature(f.id).unwrap().picked, "{}: a feature with its operation", f.name);
    }
    // … and stays one without it.
    let ids: Vec<_> = s.cam_engine.operations.iter().filter(|o| o.feature_id == boss.id).map(|o| o.id).collect();
    ids.iter().for_each(|id| assert!(s.cam_engine.remove_operation(*id)));
    assert!(s.cam_engine.feature(boss.id).is_some_and(|f| !f.picked));
    // Re-recognition keeps the chosen contours.
    assert_eq!(run(&mut s, "feature.recognize").0, Dispatch::Ran);
    assert!(s.cam_engine.features.iter().any(|f| f.stable_key == plate.stable_key));
}

/// 2027-01-01: a chain clicked in the view is no feature before the user says
/// so: it stands under „Auswahl“ in the browser, the auto plan leaves it out,
/// a button (or its first operation) takes it over, another drops it.
#[test]
fn a_clicked_chain_waits_to_be_taken_over() {
    use crate::viewport::viewport::HoverChain;
    let mut s = headless_state();
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/Sample Plate.step");
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import(&p, 0.2).unwrap();
    s.replace_model(doc, scene);
    assert_eq!(run(&mut s, "feature.recognize").0, Dispatch::Ran);
    commands::create_stock_from_spec(&mut s).unwrap();
    let obj = s.scene.objects.iter().find(|o| o.cad_body_id.is_some() && o.mesh_id.is_some()).unwrap().clone();
    let mesh = obj.mesh_id.unwrap();
    let lines = s.scene.edge_lines.get(&mesh).unwrap().clone();
    let bb = s.document.as_ref().unwrap().bounding_box.unwrap();
    let circle = lines.iter().position(|l| l.points.len() > 8 && l.points.iter().all(|p| (p.z - bb.max.z).abs() < 1e-3)).unwrap();
    let pick = |s: &mut AppState| {
        let chain = crate::cam::feature_recognition::edge_chain::chain_from_edge(&lines, circle, glam::DVec3::Z).expect("chain");
        let world = s.scene.world_matrix(obj.id).unwrap_or(glam::DMat4::IDENTITY);
        s.apply_chain_pick(&HoverChain { body_id: obj.cad_body_id.unwrap(), mesh_id: mesh, world, up_local: glam::DVec3::Z, chain, edge_run: false, round_wall: false }, false);
        s.cam_engine.marked_features()[0]
    };
    // A click on the button called `text` in the browser.
    let click = |s: &mut AppState, text: &str| {
        let ctx = egui::Context::default();
        let frame = |s: &mut AppState, time: f64, events: Vec<egui::Event>| {
            let screen_rect = Some(egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(1200.0, 900.0)));
            ctx.run(egui::RawInput { events, screen_rect, time: Some(time), ..Default::default() }, |ctx| {
                let card = egui::Rect::from_min_size(egui::pos2(10.0, 10.0), egui::vec2(600.0, 800.0));
                crate::ui::model_tree::show(ctx, s, card, 800.0, card)
            })
        };
        s.browser_tab = crate::app::state::BrowserTab::Modell;
        let mut at = None;
        for k in 0..4 {
            let out = frame(s, 0.1 * k as f64, Vec::new());
            at = out.shapes.iter().find_map(|c| match &c.shape {
                egui::Shape::Text(t) if t.galley.text() == text => Some(t.pos + 0.5 * t.galley.size()),
                _ => None,
            });
        }
        let pos = at.unwrap_or_else(|| panic!("no „{text}“ in the browser"));
        let button = |pressed| egui::Event::PointerButton { pos, button: egui::PointerButton::Primary, pressed, modifiers: Default::default() };
        frame(s, 1.0, vec![egui::Event::PointerMoved(pos)]);
        frame(s, 1.1, vec![button(true)]);
        frame(s, 1.2, vec![button(false)]);
    };
    let known = s.cam_engine.features.len();
    let id = pick(&mut s);
    assert_eq!((s.cam_engine.features.len(), s.cam_engine.loose_picks().count()), (known + 1, 1));
    // Not planned, and said so; kept by undo steps, project and recognition.
    assert_eq!(run(&mut s, "plan.auto").0, Dispatch::Ran);
    assert!(s.cam_engine.operations.iter().all(|o| o.feature_id != id) && !s.cam_engine.operations.is_empty());
    assert!(s.cam_engine.feature(id).unwrap().picked);
    let json = serde_json::to_string(&s.cam_engine.snapshot()).unwrap();
    let back: crate::cam::engine::CamEngineSnapshot = serde_json::from_str(&json).unwrap();
    assert_eq!(back.features.iter().filter(|f| f.picked).count(), 1);
    // Dropped, and picked again; taken over, undone.
    click(&mut s, "✕");
    assert!(s.cam_engine.feature(id).is_none());
    let id = pick(&mut s);
    click(&mut s, "Übernehmen");
    assert!(s.cam_engine.feature(id).is_some_and(|f| !f.picked), "{}", s.status);
    assert_eq!(run(&mut s, "edit.undo").0, Dispatch::Ran);
    assert!(s.cam_engine.feature(id).is_some_and(|f| f.picked));
    // Its tile makes it a feature.
    s.cam_engine.select_feature_only(id);
    commands::add_strategy_op(&mut s, crate::cam::operations::OperationKind::ContourMilling);
    assert!(s.cam_engine.operations.iter().any(|o| o.feature_id == id), "{}", s.status);
    assert!(s.cam_engine.feature(id).is_some_and(|f| !f.picked));
}

/// The upper and the lower rim of the same walls are one contour, whichever
/// is picked first; the underside's outer edge is the part's outer contour,
/// not an opening (2026-12-31).
#[test]
fn both_rims_of_a_wall_are_one_contour() {
    use crate::viewport::viewport::HoverChain;
    use glam::DVec3;
    use opencascade::primitives::Shape;
    let dir = tempfile::tempdir().unwrap();
    let step = dir.path().join("platte.step");
    // A plate 80 × 40 × 10, a pocket 20 × 10 × 6 deep, a window 15 × 10
    // through it and a boss 10 × 12 × 5 on top.
    let cut = |s: Shape, a: DVec3, b: DVec3| -> Shape { s.subtract(&Shape::box_from_corners(a, b)).into() };
    let mut part = Shape::box_from_corners(DVec3::ZERO, DVec3::new(80.0, 40.0, 10.0));
    part = part.union(&Shape::box_from_corners(DVec3::new(60.0, 14.0, 5.0), DVec3::new(70.0, 26.0, 15.0))).into();
    part = cut(part, DVec3::new(5.0, 15.0, 4.0), DVec3::new(25.0, 25.0, 20.0));
    part = cut(part, DVec3::new(35.0, 15.0, -5.0), DVec3::new(50.0, 25.0, 20.0));
    Shape::write_all_step(&[part], &step).unwrap();
    for from_below in [false, true] {
        let mut s = headless_state();
        let (doc, scene) = StepImporter::new(OcctKernel::new()).import(&step, 0.2).unwrap();
        s.replace_model(doc, scene);
        assert_eq!(run(&mut s, "feature.recognize").0, Dispatch::Ran);
        let obj = s.scene.objects.iter().find(|o| o.cad_body_id.is_some() && o.mesh_id.is_some()).unwrap().clone();
        let mesh = obj.mesh_id.unwrap();
        let lines = s.scene.edge_lines.get(&mesh).unwrap().clone();
        let mut chains: Vec<_> =
            (0..lines.len()).filter_map(|i| crate::cam::feature_recognition::edge_chain::chain_from_edge(&lines, i, DVec3::Z)).collect();
        chains.sort_by(|a, b| if from_below { a.height.total_cmp(&b.height) } else { b.height.total_cmp(&a.height) });
        let world = s.scene.world_matrix(obj.id).unwrap_or(glam::DMat4::IDENTITY);
        for chain in chains {
            let hc = HoverChain { body_id: obj.cad_body_id.unwrap(), mesh_id: mesh, world, up_local: DVec3::Z, chain, edge_run: false, round_wall: false };
            s.apply_chain_pick(&hc, false);
            assert_eq!(s.cam_engine.marked_features().len(), 1, "{}", s.status);
        }
        let mut made: Vec<(i64, i64, i64, bool)> = s
            .cam_engine
            .features
            .iter()
            .filter(|f| f.stable_key.starts_with("chain."))
            .map(|f| {
                let r = |v: f64| (v * 10.0).round() as i64;
                (r(f.dimensions.primary), r(f.dimensions.secondary), r(f.dimensions.depth), f.inner_contour)
            })
            .collect();
        made.sort();
        assert_eq!(made, [(120, 100, 50, false), (150, 100, 100, true), (200, 100, 60, true), (800, 400, 100, false)], "from below: {from_below}");
    }
}

/// A chain round a window in a tube's top wall is the contour of an opening:
/// Konturfräsen runs inside it with a cutter that fits its width, says the
/// radius its corners keep, and the path is not refused for cutting into the
/// wall round it.
#[test]
fn a_chain_round_a_window_is_cut_inside() {
    use crate::cam::operations::OperationKind as K;
    use crate::viewport::viewport::HoverChain;
    use glam::DVec3;
    use opencascade::primitives::Shape;
    let dir = tempfile::tempdir().unwrap();
    let step = dir.path().join("rohr.step");
    // 90 × 20 × 20, wall 1, a 20 × 10 window on top at x 36…56.
    let outer = Shape::box_from_corners(DVec3::new(-30.0, -10.0, 0.0), DVec3::new(60.0, 10.0, 20.0));
    let inner = Shape::box_from_corners(DVec3::new(-31.0, -9.0, 1.0), DVec3::new(61.0, 9.0, 19.0));
    let mut tube: Shape = outer.subtract(&inner).into();
    tube = tube.subtract(&Shape::box_from_corners(DVec3::new(36.0, -5.0, 15.0), DVec3::new(56.0, 5.0, 25.0))).into();
    Shape::write_all_step(&[tube], &step).unwrap();
    let mut s = headless_state();
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import(&step, 0.2).unwrap();
    s.replace_model(doc, scene);
    assert_eq!(run(&mut s, "feature.recognize").0, Dispatch::Ran);
    s.stock_spec = Default::default();
    commands::create_stock_from_spec(&mut s).unwrap();
    let obj = s.scene.objects.iter().find(|o| o.cad_body_id.is_some() && o.mesh_id.is_some()).unwrap().clone();
    let mesh = obj.mesh_id.unwrap();
    let lines = s.scene.edge_lines.get(&mesh).unwrap().clone();
    let line = lines
        .iter()
        .position(|l| l.points.iter().all(|p| (p.z - 20.0).abs() < 1e-3 && (p.x - 56.0).abs() < 1e-3))
        .expect("window edge at x 56 on top");
    let chain = crate::cam::feature_recognition::edge_chain::chain_from_edge(&lines, line, DVec3::Z).expect("chain");
    let hc = HoverChain {
        body_id: obj.cad_body_id.unwrap(),
        mesh_id: mesh,
        world: s.scene.world_matrix(obj.id).unwrap_or(glam::DMat4::IDENTITY),
        up_local: DVec3::Z,
        chain,
        edge_run: false, round_wall: false,
    };
    s.apply_chain_pick(&hc, false);
    let f = s.cam_engine.feature(s.cam_engine.marked_features()[0]).unwrap().clone();
    assert!(f.inner_contour && !f.is_outer_part_contour(), "{}", f.name);
    assert!(f.name.starts_with("Innenkontur 20×10"), "{}", f.name);
    assert!((f.dimensions.depth - 1.0).abs() < 0.05, "depth {}", f.dimensions.depth);
    // Saved as an outer contour before: picked again, it is the opening.
    s.cam_engine.features.iter_mut().find(|g| g.id == f.id).unwrap().inner_contour = false;
    s.apply_chain_pick(&hc, false);
    assert!(s.cam_engine.feature(f.id).unwrap().inner_contour, "picked again");
    assert_eq!(s.cam_engine.marked_features(), vec![f.id]);
    commands::add_strategy_op(&mut s, K::ContourMilling);
    let op = s
        .cam_engine
        .operations
        .iter()
        .find(|o| o.feature_id == f.id && o.kind == K::ContourMilling)
        .unwrap_or_else(|| panic!("no contour op: {}", s.status))
        .clone();
    let tool = s.cam.tools.values().find(|t| Some(t.id) == op.tool_id).expect("a tool").clone();
    assert!(tool.diameter <= 8.5 + 1e-6, "Ø{} does not fit 10 mm", tool.diameter);
    assert!(op.strategy_notes.iter().any(|n| n.contains("Innenecken")), "{:?}", op.strategy_notes);
    let _ = s.cam.generate_planned_toolpaths_ex(&mut s.cam_engine, &mut s.scene, s.document.as_ref());
    let op = s.cam_engine.operations.iter().find(|o| o.id == op.id).unwrap();
    let tp = s.cam.toolpaths.get(&op.toolpath_id.unwrap_or_else(|| panic!("path: {:?}", op.strategy_notes))).unwrap();
    let r = tool.diameter * 0.5;
    let cut: Vec<DVec3> = tp
        .points
        .iter()
        .filter(|p| p.motion == crate::cam::toolpath::MotionType::Feed && p.position.z < 20.0 - 1e-6)
        .map(|p| p.position)
        .collect();
    assert!(!cut.is_empty(), "the path cuts into the wall");
    for p in &cut {
        assert!(
            p.x >= 36.0 + r - 0.01 && p.x <= 56.0 - r + 0.01 && p.y.abs() <= 5.0 - r + 0.01,
            "tool centre outside the window less its radius: {p:?}"
        );
    }
    // Down through the wall.
    assert!(cut.iter().any(|p| p.z <= 19.0 + 1e-3), "not through the wall");
}

/// An STL of a plate (Ø20 bore, a pocket, a Ø16 boss) becomes a solid with
/// real planes and cylinders: the bore is recognised as a hole, the pocket
/// as a pocket.
#[test]
fn an_stl_plate_is_recognised_like_step() {
    use glam::DVec3;
    use opencascade::primitives::Shape;
    let dir = tempfile::tempdir().unwrap();
    let stl = dir.path().join("platte.stl");
    let mut part: Shape = Shape::box_from_corners(DVec3::new(0.0, 0.0, 0.0), DVec3::new(100.0, 60.0, 10.0));
    part = part.subtract(&Shape::cylinder(DVec3::new(25.0, 30.0, -1.0), 10.0, DVec3::Z, 12.0)).into();
    part = part.subtract(&Shape::box_from_corners(DVec3::new(50.0, 15.0, 5.0), DVec3::new(80.0, 45.0, 11.0))).into();
    part = part.union(&Shape::cylinder(DVec3::new(90.0, 50.0, 10.0), 4.0, DVec3::Z, 6.0)).into();
    part.write_stl_with_tolerance(&stl, 0.01).unwrap();
    let step = crate::cad::stl::step_path(&stl, crate::cad::stl::StlUnit::Mm);
    let summary = crate::cad::stl::stl_to_step(&stl, &step, crate::cad::stl::StlUnit::Mm).unwrap();
    assert_eq!(summary.solids, 1, "{summary:?}");
    assert_eq!(summary.cylinders, 2, "{summary:?}");
    let mut s = headless_state();
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import(&step, 0.2).unwrap();
    s.replace_model(doc, scene);
    let body = &mut s.document.as_mut().unwrap().bodies[0];
    crate::cad::surface_query::classify_body_surfaces(body).unwrap();
    let cyl = body.faces.iter().filter(|f| f.surface_kind == crate::cad::geometry::CadSurfaceKind::Cylinder).count();
    assert_eq!(cyl, 2, "faces {:?}", body.faces.iter().map(|f| f.surface_kind).collect::<Vec<_>>());
    assert_eq!(body.faces.len(), summary.planes + summary.cylinders, "{summary:?}");
    let bb = s.document.as_ref().unwrap().bounding_box.unwrap();
    assert!((bb.max - DVec3::new(100.0, 60.0, 16.0)).length() < 0.01 && bb.min.length() < 0.01, "{bb:?}");
    assert_eq!(run(&mut s, "feature.recognize").0, Dispatch::Ran);
    let list: Vec<String> = s.cam_engine.features.iter().map(|f| format!("{} {:?}", f.name, f.kind)).collect();
    let hole = s
        .cam_engine
        .features
        .iter()
        .find(|f| f.kind == crate::cam::feature::FeatureKind::Hole)
        .unwrap_or_else(|| panic!("no hole: {list:?}"));
    assert!((hole.dimensions.primary - 20.0).abs() < 0.05, "{list:?}");
    assert!(
        s.cam_engine.features.iter().any(|f| f.kind == crate::cam::feature::FeatureKind::Pocket
            && (f.dimensions.primary - 30.0).abs() < 0.1
            && (f.dimensions.secondary - 30.0).abs() < 0.1),
        "pocket: {list:?}"
    );
}

/// An STL drawn in inches (4 × 2 × 0.5 with a bore of 0.5) read in inches:
/// the solid and its hole are in mm, beside the one read in mm.
#[test]
fn an_stl_in_inches_becomes_a_part_in_mm() {
    use crate::cad::stl::{StlUnit, step_path, stl_to_step};
    use glam::DVec3;
    use opencascade::primitives::Shape;
    let dir = tempfile::tempdir().unwrap();
    let stl = dir.path().join("platte.stl");
    let mut part: Shape = Shape::box_from_corners(DVec3::ZERO, DVec3::new(4.0, 2.0, 0.5));
    part = part.subtract(&Shape::cylinder(DVec3::new(1.0, 1.0, -1.0), 0.25, DVec3::Z, 2.0)).into();
    part.write_stl_with_tolerance(&stl, 0.0005).unwrap();
    assert_ne!(step_path(&stl, StlUnit::Inch), step_path(&stl, StlUnit::Mm));
    for unit in [StlUnit::Mm, StlUnit::Inch] {
        stl_to_step(&stl, &step_path(&stl, unit), unit).unwrap();
    }
    for unit in [StlUnit::Mm, StlUnit::Inch] {
        let (doc, _) = StepImporter::new(OcctKernel::new()).import(&step_path(&stl, unit), 0.2).unwrap();
        let bb = doc.bounding_box.unwrap();
        assert!((bb.max - bb.min - unit.mm() * DVec3::new(4.0, 2.0, 0.5)).length() < 0.01, "{unit:?} {bb:?}");
    }
    let mut s = headless_state();
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import(&step_path(&stl, StlUnit::Inch), 0.2).unwrap();
    s.replace_model(doc, scene);
    assert_eq!(run(&mut s, "feature.recognize").0, Dispatch::Ran);
    let holes: Vec<f64> =
        s.cam_engine.features.iter().filter(|f| f.kind == crate::cam::feature::FeatureKind::Hole).map(|f| f.dimensions.primary).collect();
    assert!(holes.len() == 1 && (holes[0] - 12.7).abs() < 0.05, "{holes:?}");
}

/// Two bores meeting in an STL block: both stay cylinders (their meeting
/// curve runs along the mesh corners) and both are recognised as holes.
#[test]
fn an_stl_cross_bore_keeps_both_bores() {
    use glam::DVec3;
    use opencascade::primitives::Shape;
    let dir = tempfile::tempdir().unwrap();
    let stl = dir.path().join("kreuz.stl");
    let mut part: Shape = Shape::box_from_corners(DVec3::ZERO, DVec3::new(40.0, 40.0, 40.0));
    part = part.subtract(&Shape::cylinder(DVec3::new(20.0, 20.0, -1.0), 8.0, DVec3::Z, 42.0)).into();
    part = part.subtract(&Shape::cylinder(DVec3::new(-1.0, 20.0, 20.0), 4.0, DVec3::X, 42.0)).into();
    part.write_stl_with_tolerance(&stl, 0.01).unwrap();
    let step = crate::cad::stl::step_path(&stl, crate::cad::stl::StlUnit::Mm);
    let summary = crate::cad::stl::stl_to_step(&stl, &step, crate::cad::stl::StlUnit::Mm).unwrap();
    // The Ø8 is cut in two by the Ø16.
    assert_eq!((summary.planes, summary.cylinders), (6, 3), "{summary:?}");
    let mut s = headless_state();
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import(&step, 0.2).unwrap();
    s.replace_model(doc, scene);
    assert_eq!(run(&mut s, "feature.recognize").0, Dispatch::Ran);
    let holes: Vec<f64> = s
        .cam_engine
        .features
        .iter()
        .filter(|f| f.kind == crate::cam::feature::FeatureKind::Hole)
        .map(|f| f.dimensions.primary)
        .collect();
    for d in [16.0, 8.0] {
        assert!(holes.iter().any(|h| (h - d).abs() < 0.05), "Ø{d}: {holes:?}");
    }
}

/// „Von außen, sonst Helix“ on the Sample Plate: after a link over material
/// the core's next pass is entered straight down in the area already
/// cleared, not by a ramp or helix in the material.
#[test]
fn adaptive_reentries_go_down_in_cleared_area() {
    use crate::cam::operations::{LeadStrategy, OperationKind as K};
    use crate::cam::toolpath::MotionType;
    let mut s = headless_state();
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/Sample Plate.step");
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import(&p, 0.2).unwrap();
    s.replace_model(doc, scene);
    assert_eq!(run(&mut s, "feature.recognize").0, Dispatch::Ran);
    s.stock_spec = Default::default();
    commands::create_stock_from_spec(&mut s).unwrap();
    assert_eq!(run(&mut s, "plan.auto").0, Dispatch::Ran);
    let op_id = add_top_face_clearing(&mut s);
    {
        let op = s.cam_engine.operation_mut(op_id).unwrap();
        op.kind = K::AdaptiveClearing;
        op.lead_in = LeadStrategy::Plunge;
    }
    assert_eq!(run(&mut s, "plan.toolpaths").0, Dispatch::Ran);
    let op = s.cam_engine.operation(op_id).unwrap();
    let tp = s.cam.toolpaths.get(&op.toolpath_id.unwrap_or_else(|| panic!("no path: {:?}", op.strategy_notes))).unwrap();
    let st = s.cam.stock.as_ref().unwrap().aabb;
    for w in tp.points.windows(2) {
        let (a, b) = (w[0].position, w[1].position);
        if w[1].motion == MotionType::Feed && b.z < a.z - 1e-4 && b.z < st.max.z {
            let inside = b.x > st.min.x && b.x < st.max.x && b.y > st.min.y && b.y < st.max.y;
            assert!(!inside || (b - a).truncate().length() < 1e-6, "ramp / helix inside the stock at {b:?}");
        }
    }
}

/// „Nur von außen“ around the boss of the Sample Plate: the core links over
/// material below the boss top; each re-entry goes down in the area the
/// level has already cleared and the whole region is cleared (before: the
/// region ended at the first such link, a ring around the boss stayed and
/// the wall finishing ran into it with up to φ 141°). Simulated with a flat
/// disc on a 0.25 mm raster: no cutting step with more than 30 % of the tool
/// periphery in material, and at the end nothing above the floor beside the
/// boss.
#[test]
fn adaptive_from_outside_clears_around_the_boss() {
    use crate::cam::operations::{LeadStrategy, OperationKind as K};
    let mut s = headless_state();
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/Sample Plate.step");
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import(&p, 0.2).unwrap();
    s.replace_model(doc, scene);
    assert_eq!(run(&mut s, "feature.recognize").0, Dispatch::Ran);
    s.stock_spec = Default::default();
    commands::create_stock_from_spec(&mut s).unwrap();
    assert_eq!(run(&mut s, "plan.auto").0, Dispatch::Ran);
    let op_id = add_top_face_clearing(&mut s);
    {
        let op = s.cam_engine.operation_mut(op_id).unwrap();
        op.kind = K::AdaptiveClearing;
        op.lead_in = LeadStrategy::Outside;
    }
    assert_eq!(run(&mut s, "plan.toolpaths").0, Dispatch::Ran);
    let op = s.cam_engine.operation(op_id).unwrap().clone();
    let r = s.cam.tools.get(&op.tool_id.unwrap()).unwrap().diameter * 0.5;
    let tp = s.cam.toolpaths.get(&op.toolpath_id.unwrap_or_else(|| panic!("no path: {:?}", op.strategy_notes))).unwrap();
    let st = s.cam.stock.as_ref().unwrap().aabb;
    let floor = s.cam_engine.feature(op.feature_id).unwrap().position.z;
    let c = 0.25;
    let nx = ((st.max.x - st.min.x) / c).ceil() as usize;
    let ny = ((st.max.y - st.min.y) / c).ceil() as usize;
    let mut h = vec![st.max.z; nx * ny];
    let idx = |x: f64, y: f64| -> Option<usize> {
        let (i, j) = (((x - st.min.x) / c).floor(), ((y - st.min.y) / c).floor());
        (i >= 0.0 && j >= 0.0 && (i as usize) < nx && (j as usize) < ny).then(|| j as usize * nx + i as usize)
    };
    for w in tp.points.windows(2) {
        let (a, b) = (w[0].position, w[1].position);
        let n = ((b - a).length() / 0.2).ceil().max(1.0) as usize;
        for k in 1..=n {
            let q = a + (b - a) * (k as f64 / n as f64);
            let engaged = (0..72)
                .filter(|j| {
                    let an = *j as f64 / 72.0 * std::f64::consts::TAU;
                    idx(q.x + (r - 0.05) * an.cos(), q.y + (r - 0.05) * an.sin()).is_some_and(|i| h[i] > q.z + 0.05)
                })
                .count();
            assert!(engaged <= 21, "{}/72 of the periphery in material at {q:?}", engaged);
            let (i0, i1) = (((q.x - r - st.min.x) / c).floor().max(0.0) as usize, (((q.x + r - st.min.x) / c).ceil() as usize).min(nx));
            let (j0, j1) = (((q.y - r - st.min.y) / c).floor().max(0.0) as usize, (((q.y + r - st.min.y) / c).ceil() as usize).min(ny));
            for j in j0..j1 {
                for i in i0..i1 {
                    let (x, y) = (st.min.x + (i as f64 + 0.5) * c, st.min.y + (j as f64 + 0.5) * c);
                    if (x - q.x).hypot(y - q.y) <= r && h[j * nx + i] > q.z {
                        h[j * nx + i] = q.z;
                    }
                }
            }
        }
    }
    // Beside the boss (Ø24 at X40 Y25, allowance ≤ 1 mm) on the part: at the floor.
    for j in 0..ny {
        for i in 0..nx {
            let (x, y) = (st.min.x + (i as f64 + 0.5) * c, st.min.y + (j as f64 + 0.5) * c);
            if x < 1.0 || x > 79.0 || y < 1.0 || y > 49.0 || (x - 40.0).hypot(y - 25.0) < 13.0 {
                continue;
            }
            assert!(h[j * nx + i] < floor + 0.5, "material left at ({x:.2}, {y:.2}): top {:.2}, floor {floor:.2}", h[j * nx + i]);
        }
    }
}

/// Adaptive clearing of the round flange face (Planfläche F4) in a square
/// stock: the room for an entry from outside is only a narrow band beside the
/// stock. A ring as wide as the safety distance around the round face was
/// cleared by the core as if it were material — circles up to 23.6 mm beside
/// the stock on every level.
#[test]
fn adaptive_round_face_in_square_stock_stays_at_the_stock() {
    use crate::cam::operations::OperationKind as K;
    let mut s = headless_state();
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/bolted_flange.step");
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import(&p, 0.2).unwrap();
    s.replace_model(doc, scene);
    assert_eq!(run(&mut s, "feature.recognize").0, Dispatch::Ran);
    s.stock_spec = crate::cam::stock_spec::StockSpec {
        x_neg: 1.0,
        x_pos: 1.0,
        y_neg: 1.0,
        y_pos: 1.0,
        z_neg: 0.0,
        z_pos: 1.0,
        ..Default::default()
    };
    commands::create_stock_from_spec(&mut s).unwrap();
    let f4 = s.cam_engine.features.iter().find(|f| f.name.ends_with("F4")).unwrap().id;
    s.cam_engine.selected_feature = Some(f4);
    assert_eq!(run(&mut s, "strat.adaptive").0, Dispatch::Ran);
    assert_eq!(run(&mut s, "plan.toolpaths").0, Dispatch::Ran);
    let st = s.cam.stock.as_ref().unwrap().aabb;
    let o = s.cam_engine.operations.iter().find(|o| o.kind == K::AdaptiveClearing).unwrap();
    let tp = s.cam.toolpaths.get(&o.toolpath_id.unwrap_or_else(|| panic!("no path: {:?}", o.strategy_notes))).unwrap();
    let r = s.cam.tools.get(&o.tool_id.unwrap()).unwrap().diameter * 0.5;
    // Entry descents keep the safety distance (planned in air); every other
    // feed stays within one tool radius + the band beside the stock — links
    // at depth through cleared space (air beside the stock) clear nothing.
    let beyond = |q: glam::DVec3| {
        (st.min.x - q.x).max(q.x - st.max.x).max(0.0).hypot((st.min.y - q.y).max(q.y - st.max.y).max(0.0))
    };
    let far = tp
        .points
        .iter()
        .filter(|q| {
            q.motion == crate::cam::toolpath::MotionType::Feed
                && !matches!(q.role, crate::cam::toolpath::MoveRole::Plunge | crate::cam::toolpath::MoveRole::Link)
        })
        .map(|q| beyond(q.position))
        .fold(0.0_f64, f64::max);
    assert!(far < r + 2.0, "feed {far:.1} mm beside the stock (tool radius {r})");
    // Below the top layer every level enters from outside the stock, no
    // helix inside it (a helix: a long run of descending points; re-entries
    // into cleared air take two). The chamfered part corners leave the stock
    // corners out of the region, the core's entry ring had vertices only
    // there and it helixed in inside on every level.
    let (mut run, mut longest) = (0usize, 0usize);
    for q in &tp.points {
        let inside = q.role == crate::cam::toolpath::MoveRole::Plunge
            && q.position.z < st.max.z - 1.5
            && beyond(q.position) <= 0.0;
        run = if inside { run + 1 } else { 0 };
        longest = longest.max(run);
    }
    assert!(longest <= 4, "helix inside the stock ({longest} descending points) instead of an entry from outside");
}

#[test]
fn stock_material_recalculates_every_operation_and_is_saved() {
    use crate::cam::tool_library::Material;
    let mut s = headless_state();
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/bolted_flange.step");
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import(&p, 0.2).unwrap();
    s.replace_model(doc, scene);
    assert_eq!(run(&mut s, "feature.recognize").0, Dispatch::Ran);
    commands::create_stock_from_spec(&mut s).unwrap();
    assert_eq!(run(&mut s, "plan.auto").0, Dispatch::Ran);
    let feeds = |s: &AppState| s.cam_engine.operations.iter().map(|o| o.feed_rate).collect::<Vec<_>>();
    let alu = feeds(&s);
    assert!(!alu.is_empty());
    // Steel: every operation takes the steel tool values (vc 75 vs 500 m/min).
    let n = s.set_workpiece_material(Material::S235);
    assert_eq!(n, s.cam_engine.operations.iter().filter(|o| o.tool_id.is_some()).count());
    let steel = feeds(&s);
    assert!(steel.iter().zip(&alu).all(|(st, al)| st < al), "steel {steel:?} alu {alu:?}");
    assert_eq!(s.set_workpiece_material(Material::S235), 0, "same material: nothing to do");
    // Saved with the project and loaded back.
    let file = s.cam.to_project(None, &s.scene);
    assert_eq!(file.material, Some(Material::S235));
    let json = serde_json::to_string(&file).unwrap();
    let back: crate::cam::project::CamProjectFile = serde_json::from_str(&json).unwrap();
    s.cam.library_material = Material::Aluminum;
    s.cam.apply_project(&mut s.scene, &back).unwrap();
    assert_eq!(s.cam.library_material, Material::S235);
}

#[test]
fn facing_spiral_plans_on_the_flange_top() {
    use crate::cam::operations::{FacePattern, OperationKind as K};
    let mut s = headless_state();
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/bolted_flange.step");
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import(&p, 0.2).unwrap();
    s.replace_model(doc, scene);
    assert_eq!(run(&mut s, "feature.recognize").0, Dispatch::Ran);
    s.stock_spec = crate::cam::stock_spec::StockSpec { x_neg: 1.0, x_pos: 1.0, y_neg: 1.0, y_pos: 1.0, z_neg: 0.0, z_pos: 1.0, ..Default::default() };
    commands::create_stock_from_spec(&mut s).unwrap();
    assert_eq!(run(&mut s, "plan.auto").0, Dispatch::Ran);
    let ids: Vec<_> = s.cam_engine.operations.iter().filter(|o| o.kind == K::FaceMilling).map(|o| o.id).collect();
    assert!(!ids.is_empty(), "no facing operation");
    for id in &ids {
        s.cam_engine.operation_mut(*id).unwrap().face_pattern = FacePattern::Spiral;
    }
    assert_eq!(run(&mut s, "plan.toolpaths").0, Dispatch::Ran);
    for id in &ids {
        let o = s.cam_engine.operation(*id).unwrap();
        let tp = o.toolpath_id.and_then(|t| s.cam.toolpaths.get(&t)).unwrap_or_else(|| panic!("no path: {:?}", o.strategy_notes));
        assert!(
            !o.strategy_notes.iter().any(|n| n.contains("Spirale nicht möglich")),
            "fell back to zig-zag: {:?}",
            o.strategy_notes
        );
        assert!(tp.points.iter().any(|q| q.motion == crate::cam::toolpath::MotionType::Feed));
    }
}

/// Adaptive profiling in a thin (1 mm) and a wider (5 mm) stock band: the
/// own core clears both itself, no fallback to the plain contour pass.
#[test]
fn adaptive_profile_in_a_thin_stock_band_is_cleared_by_the_core() {
    use crate::cam::operations::OperationKind as K;
    for al in [1.0, 5.0] {
        let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/Sample Plate.step");
        let mut s = headless_state();
        let (doc, scene) = StepImporter::new(OcctKernel::new()).import(&p, 0.2).unwrap();
        s.replace_model(doc, scene);
        assert_eq!(run(&mut s, "feature.recognize").0, Dispatch::Ran);
        s.stock_spec = crate::cam::stock_spec::StockSpec {
            x_neg: al,
            x_pos: al,
            y_neg: al,
            y_pos: al,
            z_neg: 0.0,
            z_pos: 1.0,
            ..Default::default()
        };
        commands::create_stock_from_spec(&mut s).unwrap();
        let f = s.cam_engine.features.iter().find(|f| f.name.starts_with("Außenkontur")).unwrap().id;
        s.cam_engine.selected_feature = Some(f);
        assert_eq!(run(&mut s, "strat.contour").0, Dispatch::Ran);
        for o in s.cam_engine.operations.iter_mut().filter(|o| o.kind == K::ContourMilling) {
            o.adaptive_profile = true;
        }
        assert_eq!(run(&mut s, "plan.toolpaths").0, Dispatch::Ran);
        let o = s.cam_engine.operations.iter().find(|o| o.kind == K::ContourMilling).unwrap();
        assert!(o.toolpath_id.is_some(), "allowance {al}: no path {:?}", o.strategy_notes);
        let note = o.strategy_notes.iter().any(|n| n.contains("normale Konturbahn"));
        assert!(!note, "allowance {al}: {:?}", o.strategy_notes);
    }
}

/// A 90° chamfer mill (pointed tip, Ø6, flute 6) added to the test library.
fn add_chamfer_mill(s: &mut AppState) {
    let t: crate::cam::tool_library::LibraryTool = serde_json::from_value(serde_json::json!({
        "number": 83, "name": "Fasenfräser D6 90°", "kind": "chamfer_mill", "diameter": 6.0,
        "flutes": 3, "flute_length": 6.0, "overall_length": 50.0, "tip_angle_deg": 90.0
    }))
    .unwrap();
    s.cam.tool_library.tools.push(t);
    s.cam.sync_tools_from_library(&mut s.scene).unwrap();
}

/// Feeds of an operation's path and the horizontal distance of each to the
/// feature's edge chain.
fn feeds_and_edge_distance(s: &AppState, op: &crate::cam::operations::CamOperation) -> Vec<(glam::DVec3, f64)> {
    let f = s.cam_engine.feature(op.feature_id).unwrap();
    let edge: Vec<(f64, f64)> = f.boundary_polyline.iter().map(|p| (p.x, p.y)).collect();
    let n = edge.len();
    let dist = |x: f64, y: f64| {
        (0..n)
            .map(|i| {
                let (a, b) = (edge[i], edge[(i + 1) % n]);
                let (dx, dy) = (b.0 - a.0, b.1 - a.1);
                let l2 = dx * dx + dy * dy;
                let t = if l2 > 1e-18 { (((x - a.0) * dx + (y - a.1) * dy) / l2).clamp(0.0, 1.0) } else { 0.0 };
                (x - a.0 - t * dx).hypot(y - a.1 - t * dy)
            })
            .fold(f64::INFINITY, f64::min)
    };
    let tp = s.cam.toolpaths.get(&op.toolpath_id.unwrap_or_else(|| panic!("no path: {:?}", op.strategy_notes))).unwrap();
    tp.points
        .iter()
        .filter(|p| p.motion == crate::cam::toolpath::MotionType::Feed)
        .map(|p| (p.position, dist(p.position.x, p.position.y)))
        .collect()
}

/// Fasen, Fall A, outer edge: the outer contour of the Sample Plate broken
/// with b 0.5 / e 0.5 and a pointed 90° chamfer mill — the tip 1.0 below the
/// edge, the axis 0.5 beside it; the chamfer it is meant to cut is no part
/// violation, the path is accepted.
#[test]
fn chamfer_breaks_the_outer_edge() {
    use crate::cam::operations::OperationKind as K;
    let mut s = headless_state();
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/Sample Plate.step");
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import(&p, 0.2).unwrap();
    s.replace_model(doc, scene);
    assert_eq!(run(&mut s, "feature.recognize").0, Dispatch::Ran);
    s.stock_spec = Default::default();
    commands::create_stock_from_spec(&mut s).unwrap();
    add_chamfer_mill(&mut s);
    assert_eq!(run(&mut s, "plan.auto").0, Dispatch::Ran);
    let contour = s.cam_engine.operations.iter().find(|o| o.kind == K::ContourMilling).expect("outer contour").feature_id;
    s.cam_engine.select_feature_only(contour);
    assert_eq!(run(&mut s, "strat.chamfer").0, Dispatch::Ran);
    let op = s.cam_engine.operations.iter().find(|o| o.kind == K::Chamfering).unwrap_or_else(|| panic!("{}", s.status)).clone();
    let tool = s.cam.tools[&op.tool_id.expect("a chamfer mill")].clone();
    assert_eq!(tool.kind, crate::cam::tool::ToolKind::ChamferMill);
    let f = s.cam_engine.feature(op.feature_id).unwrap();
    assert!(f.chamfer.is_some_and(|g| g.part_inside && g.model_width.is_none()));
    let edge_z = f.boundary_polyline[0].z;
    assert_eq!(run(&mut s, "plan.toolpaths").0, Dispatch::Ran);
    let op = s.cam_engine.operation(op.id).unwrap().clone();
    assert!(!op.strategy_notes.iter().any(|n| n.starts_with("Bahn verworfen")), "{:?}", op.strategy_notes);
    let feeds = feeds_and_edge_distance(&s, &op);
    let low = feeds.iter().map(|(p, _)| p.z).fold(f64::INFINITY, f64::min);
    assert!((low - (edge_z - 1.0)).abs() < 1e-6, "tip {low:.3}, edge {edge_z:.3}");
    // On the full depth the axis runs 0.5 beside the edge (polygon chords:
    // a little more on arcs).
    for (p, d) in feeds.iter().filter(|(p, _)| (p.z - low).abs() < 1e-6) {
        assert!((0.5 - 1e-6..=0.6).contains(d), "axis {d:.3} from the edge at {p:?}");
    }
}

/// Fasen, Fall A, opening: a pocket's edge is broken from inside (part
/// outside the outline, the outline lifted to the pocket top).
#[test]
fn chamfer_breaks_a_pocket_edge_from_inside() {
    use crate::cam::operations::OperationKind as K;
    let mut s = headless_state();
    load_gallery(&mut s);
    assert_eq!(run(&mut s, "feature.recognize").0, Dispatch::Ran);
    commands::create_stock_from_spec(&mut s).unwrap();
    add_chamfer_mill(&mut s);
    assert_eq!(run(&mut s, "plan.auto").0, Dispatch::Ran);
    // A closed rectangular pocket.
    let pocket = s
        .cam_engine
        .features
        .iter()
        .find(|f| f.kind == crate::cam::feature::FeatureKind::Pocket && f.boundary_polyline.len() >= 4 && f.name.contains("Tasche"))
        .expect("a pocket")
        .clone();
    s.cam_engine.select_feature_only(pocket.id);
    assert_eq!(run(&mut s, "strat.chamfer").0, Dispatch::Ran);
    let op = s.cam_engine.operations.iter().find(|o| o.kind == K::Chamfering).unwrap_or_else(|| panic!("{}", s.status)).clone();
    let f = s.cam_engine.feature(op.feature_id).unwrap().clone();
    assert!(f.chamfer.is_some_and(|g| !g.part_inside));
    let top = pocket.position.z + pocket.dimensions.depth;
    assert!(f.boundary_polyline.iter().all(|p| (p.z - top).abs() < 1e-6), "edge at the pocket top {top}");
    assert_eq!(run(&mut s, "plan.toolpaths").0, Dispatch::Ran);
    let op = s.cam_engine.operation(op.id).unwrap().clone();
    assert!(!op.strategy_notes.iter().any(|n| n.starts_with("Bahn verworfen")), "{:?}", op.strategy_notes);
    // Inside the opening: every feed point inside the outline.
    let edge: Vec<(f64, f64)> = f.boundary_polyline.iter().map(|p| (p.x, p.y)).collect();
    let inside = |x: f64, y: f64| {
        let n = edge.len();
        let mut ins = false;
        for i in 0..n {
            let (a, b) = (edge[i], edge[(i + 1) % n]);
            if (a.1 > y) != (b.1 > y) && x < a.0 + (y - a.1) * (b.0 - a.0) / (b.1 - a.1) {
                ins = !ins;
            }
        }
        ins
    };
    for (p, d) in feeds_and_edge_distance(&s, &op).iter().filter(|(p, _)| p.z < top - 0.9) {
        assert!(inside(p.x, p.y) && *d > 0.45, "feed {p:?} {d:.3}");
    }
}

/// Fasen, Fall B: the chamfers of the model are features of their own (not
/// inclined planar faces); the auto plan chamfers them with a 90° chamfer
/// mill, the paths pass every check (the cone runs on the model's chamfer).
/// Without a fitting chamfer mill a finding says which one is needed.
#[test]
fn model_chamfers_are_recognised_and_planned() {
    use crate::cam::feature::FeatureKind as F;
    use crate::cam::operations::OperationKind as K;
    let mut s = headless_state();
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/chamfer_plate.step");
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import(&p, 0.2).unwrap();
    s.replace_model(doc, scene);
    assert_eq!(run(&mut s, "feature.recognize").0, Dispatch::Ran);
    let chamfers: Vec<_> = s.cam_engine.features.iter().filter(|f| f.kind == F::Chamfer).cloned().collect();
    assert_eq!(chamfers.len(), 2, "{:?}", s.cam_engine.features.iter().map(|f| (f.kind, f.name.clone())).collect::<Vec<_>>());
    let outer = chamfers.iter().find(|f| f.chamfer.unwrap().part_inside).expect("outer chamfer");
    let rim = chamfers.iter().find(|f| !f.chamfer.unwrap().part_inside).expect("pocket rim chamfer");
    let g = outer.chamfer.unwrap();
    assert!((g.model_width.unwrap() - 1.0).abs() < 0.02 && (g.model_half_angle_deg.unwrap() - 45.0).abs() < 0.5, "{g:?}");
    assert!((rim.chamfer.unwrap().model_width.unwrap() - 0.5).abs() < 0.02);
    // The virtual sharp edge: the plate outline at the top.
    assert!(outer.boundary_polyline.iter().all(|p| (p.z - 10.0).abs() < 1e-6));
    let (x0, x1) = outer.boundary_polyline.iter().fold((f64::MAX, f64::MIN), |m, p| (m.0.min(p.x), m.1.max(p.x)));
    assert!((x0 - 0.0).abs() < 0.02 && (x1 - 80.0).abs() < 0.02, "{x0} {x1}");
    // No inclined planar face left over from the chamfer faces.
    assert!(
        !s.cam_engine.features.iter().any(|f| f.kind == F::PlanarFace && f.orientation.z < 0.99 && f.orientation.z > 0.1),
        "chamfer faces taken as inclined planar faces"
    );
    commands::create_stock_from_spec(&mut s).unwrap();
    // Without a chamfer mill: a finding, no path.
    assert_eq!(run(&mut s, "plan.auto").0, Dispatch::Ran);
    let ch: Vec<_> = s.cam_engine.operations.iter().filter(|o| o.kind == K::Chamfering).collect();
    assert_eq!(ch.len(), 2);
    assert!(ch.iter().all(|o| o.tool_id.is_none() && o.strategy_notes.iter().any(|n| n.contains("90°"))), "{:?}", ch.iter().map(|o| &o.strategy_notes).collect::<Vec<_>>());
    // With one: both planned and their paths accepted.
    add_chamfer_mill(&mut s);
    assert_eq!(run(&mut s, "plan.auto").0, Dispatch::Ran);
    assert_eq!(run(&mut s, "plan.toolpaths").0, Dispatch::Ran);
    // The outer contour runs on the walls below the chamfer (80×50) and
    // leaves the chamfer to the Fasen operation.
    let contour = s.cam_engine.operations.iter().find(|o| o.kind == K::ContourMilling).expect("contour op");
    assert!(contour.toolpath_id.is_some(), "contour: {:?}", contour.strategy_notes);
    let cf = s.cam_engine.feature(contour.feature_id).unwrap();
    assert!((cf.dimensions.primary - 80.0).abs() < 0.05 && (cf.dimensions.secondary - 50.0).abs() < 0.05, "{}", cf.name);
    for o in s.cam_engine.operations.iter().filter(|o| o.kind == K::Chamfering) {
        assert!(o.toolpath_id.is_some(), "{}: {:?}", o.name, o.strategy_notes);
        let f = s.cam_engine.feature(o.feature_id).unwrap();
        let g = f.chamfer.unwrap();
        let low = feeds_and_edge_distance(&s, o).iter().map(|(p, _)| p.z).fold(f64::INFINITY, f64::min);
        // Tip: chamfer height (b at 45°) + tip offset 0.5 below the top.
        assert!((low - (10.0 - g.model_width.unwrap() - 0.5)).abs() < 0.03, "{}: tip {low:.3}", o.name);
    }
}

/// Feeds of an operation's path and their horizontal distance to the
/// feature's open edge chain (no closing segment).
fn feeds_and_open_edge_distance(s: &AppState, op: &crate::cam::operations::CamOperation) -> Vec<(glam::DVec3, f64)> {
    let f = s.cam_engine.feature(op.feature_id).unwrap();
    let edge: Vec<(f64, f64)> = f.boundary_polyline.iter().map(|p| (p.x, p.y)).collect();
    let dist = |x: f64, y: f64| {
        edge.windows(2)
            .map(|w| {
                let (a, b) = (w[0], w[1]);
                let (dx, dy) = (b.0 - a.0, b.1 - a.1);
                let l2 = dx * dx + dy * dy;
                let t = if l2 > 1e-18 { (((x - a.0) * dx + (y - a.1) * dy) / l2).clamp(0.0, 1.0) } else { 0.0 };
                (x - a.0 - t * dx).hypot(y - a.1 - t * dy)
            })
            .fold(f64::INFINITY, f64::min)
    };
    let tp = s.cam.toolpaths.get(&op.toolpath_id.unwrap_or_else(|| panic!("no path: {:?}", op.strategy_notes))).unwrap();
    tp.points
        .iter()
        .filter(|p| p.motion == crate::cam::toolpath::MotionType::Feed)
        .map(|p| (p.position, dist(p.position.x, p.position.y)))
        .collect()
}

/// Fasen, Fall B, a wire chamfered in part: the front top edge of a plate
/// (1 × 45°) is an open chamfer feature along the front, part on its right;
/// planned, its path runs past both ends and passes every check.
#[test]
fn partial_model_chamfer_is_an_open_chamfer() {
    use crate::cam::feature::FeatureKind as F;
    use crate::cam::operations::OperationKind as K;
    let mut s = headless_state();
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/chamfer_front.step");
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import(&p, 0.2).unwrap();
    s.replace_model(doc, scene);
    assert_eq!(run(&mut s, "feature.recognize").0, Dispatch::Ran);
    // The outer contour follows the walls below the chamfer (60×40), not
    // the top face (60×39).
    let outer = s.cam_engine.features.iter().find(|f| f.is_outer_part_contour()).expect("outer contour");
    assert!((outer.dimensions.primary - 60.0).abs() < 0.05 && (outer.dimensions.secondary - 40.0).abs() < 0.05, "{}", outer.name);
    assert!(outer.boundary_polyline.iter().all(|p| (p.z - 10.0).abs() < 1e-6));
    assert!((outer.dimensions.depth - 10.0).abs() < 0.05, "depth {}", outer.dimensions.depth);
    let ch: Vec<_> = s.cam_engine.features.iter().filter(|f| f.kind == F::Chamfer).cloned().collect();
    assert_eq!(ch.len(), 1, "{:?}", s.cam_engine.features.iter().map(|f| (f.kind, f.name.clone())).collect::<Vec<_>>());
    let f = &ch[0];
    let g = f.chamfer.unwrap();
    assert!(g.open && (g.model_width.unwrap() - 1.0).abs() < 0.02, "{g:?}");
    // The virtual sharp edge: the front (y 0) at the top, run +X (part on its right... seen from
    // above with +Y away: running −X puts the part (y > 0) on the right).
    let e = &f.boundary_polyline;
    assert!(e.iter().all(|p| p.y.abs() < 0.02 && (p.z - 10.0).abs() < 1e-6), "{e:?}");
    assert!(e[0].x > e[e.len() - 1].x, "run −X: {e:?}");
    commands::create_stock_from_spec(&mut s).unwrap();
    add_chamfer_mill(&mut s);
    assert_eq!(run(&mut s, "plan.auto").0, Dispatch::Ran);
    assert_eq!(run(&mut s, "plan.toolpaths").0, Dispatch::Ran);
    let op = s.cam_engine.operations.iter().find(|o| o.kind == K::Chamfering).unwrap_or_else(|| {
        panic!(
            "chamfer op: ops {:?} findings {:?} status {}",
            s.cam_engine.operations.iter().map(|o| (o.kind, o.name.clone())).collect::<Vec<_>>(),
            s.cam_engine.machine_findings.iter().map(|f| (f.feature_name.clone(), f.reason.clone())).collect::<Vec<_>>(),
            s.status
        )
    }).clone();
    assert!(op.toolpath_id.is_some(), "{:?}", op.strategy_notes);
    let contour = s.cam_engine.operations.iter().find(|o| o.kind == K::ContourMilling).expect("contour op");
    assert!(contour.toolpath_id.is_some(), "contour: {:?}", contour.strategy_notes);
    let feeds = feeds_and_open_edge_distance(&s, &op);
    let low = feeds.iter().map(|(p, _)| p.z).fold(f64::INFINITY, f64::min);
    assert!((low - 8.5).abs() < 0.03, "tip {low:.3}");
    let bottom: Vec<_> = feeds.iter().filter(|(p, _)| (p.z - low).abs() < 1e-6).collect();
    // Axis 0.5 in front of the edge; run past both ends by D_cap/2 + 0.5 = 2.0.
    assert!(bottom.iter().all(|(p, _)| (p.y + 0.5).abs() < 1e-6), "{bottom:?}");
    let (x0, x1) = bottom.iter().fold((f64::MAX, f64::MIN), |m, (p, _)| (m.0.min(p.x), m.1.max(p.x)));
    assert!((x0 + 2.0).abs() < 0.03 && (x1 - 62.0).abs() < 0.03, "{x0} {x1}");
}

/// Fasen, Fall A, open edge chain: Alt pick of the plate's back top edge is
/// that edge alone (corners are not tangent), Alt+Shift on the right top
/// edge joins it; the Fasen tile plans the run and its path passes the
/// checks: axis 0.5 beside the edges, tip 1.0 below, run past both ends.
#[test]
fn alt_picked_edges_are_chamfered_as_an_open_chain() {
    use crate::cam::operations::OperationKind as K;
    use crate::viewport::viewport::HoverChain;
    let mut s = headless_state();
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/chamfer_front.step");
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import(&p, 0.2).unwrap();
    s.replace_model(doc, scene);
    assert_eq!(run(&mut s, "feature.recognize").0, Dispatch::Ran);
    commands::create_stock_from_spec(&mut s).unwrap();
    add_chamfer_mill(&mut s);
    assert_eq!(run(&mut s, "plan.auto").0, Dispatch::Ran);
    let obj = s.scene.objects.iter().find(|o| o.cad_body_id.is_some() && o.mesh_id.is_some()).unwrap().clone();
    let mesh = obj.mesh_id.unwrap();
    let lines = s.scene.edge_lines.get(&mesh).unwrap().clone();
    let at = |pred: &dyn Fn(&glam::DVec3) -> bool| {
        lines.iter().position(|l| l.points.iter().all(|p| (p.z - 10.0).abs() < 1e-3 && pred(p))).expect("edge")
    };
    let pick = |s: &mut AppState, line: usize, additive: bool| {
        let chain = crate::cam::feature_recognition::edge_chain::edge_run(&lines, line, glam::DVec3::Z, true, None).expect("run");
        let hc = HoverChain {
            body_id: obj.cad_body_id.unwrap(),
            mesh_id: mesh,
            world: s.scene.world_matrix(obj.id).unwrap_or(glam::DMat4::IDENTITY),
            up_local: glam::DVec3::Z,
            chain,
            edge_run: true, round_wall: false,
        };
        s.apply_chain_pick(&hc, additive);
    };
    let back = at(&|p| (p.y - 40.0).abs() < 1e-3);
    pick(&mut s, back, false);
    let one = s.cam_engine.feature(s.cam_engine.marked_features()[0]).unwrap().clone();
    assert!(one.chamfer.is_some_and(|g| g.open && g.model_width.is_none()), "{}", s.status);
    assert_eq!(one.boundary_polyline.len(), 2);
    // Part on the right: along the back edge that is running +X.
    assert!(one.boundary_polyline[1].x > one.boundary_polyline[0].x);
    let right = at(&|p| (p.x - 60.0).abs() < 1e-3);
    pick(&mut s, right, true);
    let marked = s.cam_engine.marked_features();
    assert_eq!(marked.len(), 1, "joined: {}", s.status);
    let run_f = s.cam_engine.feature(marked[0]).unwrap().clone();
    assert_eq!(run_f.boundary_polyline.len(), 3, "{:?}", run_f.boundary_polyline);
    assert_eq!(run(&mut s, "strat.chamfer").0, Dispatch::Ran);
    let op = s
        .cam_engine
        .operations
        .iter()
        .find(|o| o.kind == K::Chamfering && o.feature_id == run_f.id)
        .unwrap_or_else(|| panic!("{}", s.status))
        .clone();
    assert_eq!(run(&mut s, "plan.toolpaths").0, Dispatch::Ran);
    let op = s.cam_engine.operation(op.id).unwrap().clone();
    assert!(!op.strategy_notes.iter().any(|n| n.starts_with("Bahn verworfen")), "{:?}", op.strategy_notes);
    let feeds = feeds_and_open_edge_distance(&s, &op);
    let low = feeds.iter().map(|(p, _)| p.z).fold(f64::INFINITY, f64::min);
    assert!((low - 9.0).abs() < 1e-6, "tip {low:.3}");
    let bottom: Vec<_> = feeds.iter().filter(|(p, _)| (p.z - low).abs() < 1e-6).collect();
    for (p, d) in &bottom {
        assert!((0.5 - 1e-6..=0.5 + 1e-6).contains(d) || p.x < 0.0 || p.y < 1.0, "axis {d:.3} at {p:?}");
    }
    // Run-out: D_cap/2 + 0.5 = 1.5 past the back-left and the front-right end.
    assert!(bottom.iter().any(|(p, _)| p.x < -1.4), "no run-out at the left");
    assert!(bottom.iter().any(|(p, _)| p.y < 1.0 - 1.4), "no run-out at the front");
}

/// Playback goes on with the next operation of the plan when a path ends;
/// after the last one it stops, or with loop starts the first again.
#[test]
fn playback_continues_with_the_next_operation() {
    let mut s = headless_state();
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/Sample Plate.step");
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import(&p, 0.2).unwrap();
    s.replace_model(doc, scene);
    assert_eq!(run(&mut s, "feature.recognize").0, Dispatch::Ran);
    commands::create_stock_from_spec(&mut s).unwrap();
    assert_eq!(run(&mut s, "plan.auto").0, Dispatch::Ran);
    assert_eq!(run(&mut s, "plan.toolpaths").0, Dispatch::Ran);
    let order: Vec<_> = s.cam.toolpaths_for_playback(&s.cam_engine).into_iter().map(|(id, _)| id).collect();
    assert!(order.len() >= 2, "{order:?}");
    let _ = s.select_toolpath_gui(order[0]);
    s.cam.playback.loop_playback = false;
    s.cam.playback.progress = 0.999;
    s.cam.playback.playing = true;
    s.cam.playback.speed = 1.0e6;
    s.cam.tick_playback(0.1);
    assert!(std::mem::take(&mut s.cam.playback.reached_end));
    s.play_next_operation();
    assert_eq!(s.cam.active_toolpath, Some(order[1]));
    assert!(s.cam.playback.playing && s.cam.playback.progress == 0.0);
    // Last operation: stops without loop, the first again with it.
    let last = *order.last().unwrap();
    let _ = s.select_toolpath_gui(last);
    s.cam.playback.playing = false;
    s.play_next_operation();
    assert_eq!(s.cam.active_toolpath, Some(last));
    assert!(!s.cam.playback.playing);
    s.cam.playback.loop_playback = true;
    s.play_next_operation();
    assert_eq!(s.cam.active_toolpath, Some(order[0]));
    assert!(s.cam.playback.playing);
}

/// 2026-12-14: Play (Space) from another tab opens the Simulation tab;
/// leaving it stops a running playback where it is.
#[test]
fn playback_stops_when_the_simulation_tab_is_left() {
    let mut s = headless_state();
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/Sample Plate.step");
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import(&p, 0.2).unwrap();
    s.replace_model(doc, scene);
    assert_eq!(run(&mut s, "feature.recognize").0, Dispatch::Ran);
    commands::create_stock_from_spec(&mut s).unwrap();
    assert_eq!(run(&mut s, "plan.auto").0, Dispatch::Ran);
    assert_eq!(run(&mut s, "plan.toolpaths").0, Dispatch::Ran);
    s.ribbon_tab = RibbonTab::Planen;
    assert_eq!(run(&mut s, "sim.play_pause").0, Dispatch::Ran);
    assert!(s.cam.playback.playing);
    assert_eq!(s.ribbon_tab, RibbonTab::Simulation);
    commands::stop_playback_off_simulation(&mut s);
    assert!(s.cam.playback.playing, "stays on in its tab");
    s.cam.playback.progress = 0.4;
    s.ribbon_tab = RibbonTab::Export;
    commands::stop_playback_off_simulation(&mut s);
    assert!(!s.cam.playback.playing);
    assert!((s.cam.playback.progress - 0.4).abs() < 1e-9, "stops where it is");
}

/// After a pause (seek rebuild) the rest material is shown again: what was
/// removed stays visible.
#[test]
fn rest_material_stays_visible_after_a_pause() {
    let mut s = headless_state();
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/Sample Plate.step");
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import(&p, 0.2).unwrap();
    s.replace_model(doc, scene);
    assert_eq!(run(&mut s, "feature.recognize").0, Dispatch::Ran);
    commands::create_stock_from_spec(&mut s).unwrap();
    assert_eq!(run(&mut s, "plan.auto").0, Dispatch::Ran);
    assert_eq!(run(&mut s, "plan.toolpaths").0, Dispatch::Ran);
    s.cam.show_remaining_mesh = true;
    let first = s.cam.toolpaths_for_playback(&s.cam_engine)[0].0;
    let _ = s.select_toolpath_gui(first);
    // Pause half way: the rebuild is requested (hidden while stale) …
    s.cam.request_seek_progress(&mut s.scene, 0.5);
    let oid = s.cam.remaining_object_id().expect("rest object");
    assert!(!s.scene.get(oid).unwrap().visible);
    // … and the rebuilt rest material is visible again.
    assert!(s.cam.flush_pending_seek(&mut s.scene));
    assert!(s.scene.get(oid).unwrap().visible, "rest material hidden after the pause");
}

/// Adaptive clearing around an island (bolted flange F4, stock 2 mm over):
/// the core's clearing left wedges up to ~4 mm before its finishing ring
/// round the boss (ae 4.12 instead of 1.2 over 2 m). Approach rings take
/// them in steps of ae first — no engagement above 1.25 · ae; the planning
/// guards (no plunge, ≤ stepdown, part not touched) accept the path.
#[test]
fn adaptive_takes_rest_wedges_at_an_island_in_steps() {
    let mut s = headless_state();
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/bolted_flange.step");
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import(&p, 0.2).unwrap();
    s.replace_model(doc, scene);
    assert_eq!(run(&mut s, "feature.recognize").0, Dispatch::Ran);
    s.stock_spec = crate::cam::stock_spec::StockSpec {
        x_neg: 2.0, x_pos: 2.0, y_neg: 2.0, y_pos: 2.0, z_neg: 0.0, z_pos: 2.0,
        ..Default::default()
    };
    commands::create_stock_from_spec(&mut s).unwrap();
    let f4 = s.cam_engine.features.iter().find(|f| f.name.ends_with("F4")).unwrap().id;
    s.cam_engine.select_feature_only(f4);
    assert_eq!(run(&mut s, "strat.adaptive").0, Dispatch::Ran, "{}", s.status);
    assert_eq!(run(&mut s, "plan.toolpaths").0, Dispatch::Ran);
    let op = s
        .cam_engine
        .operations
        .iter()
        .find(|o| o.kind == crate::cam::operations::OperationKind::AdaptiveClearing)
        .expect("adaptive operation");
    assert!(op.toolpath_id.is_some(), "no path: {:?}", op.strategy_notes);
    let over: Vec<_> =
        op.strategy_notes.iter().filter(|n| crate::i18n::starts_with_key(n, crate::cam::engagement_angle::NOTE_PREFIX_KEY)).collect();
    assert!(over.is_empty(), "{over:?}");
}

/// Planfräsen „Trochoidal“ beside an island (bolted flange F4): the adaptive
/// core keeps the Planfräsen island distance (tool radius + margin) its
/// keep-out check uses — the path was refused before (0.18 mm inside).
#[test]
fn trochoidal_facing_keeps_the_island_distance_of_planfraesen() {
    use crate::cam::operations::{FacePattern, OperationKind as K};
    let mut s = headless_state();
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/bolted_flange.step");
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import(&p, 0.2).unwrap();
    s.replace_model(doc, scene);
    assert_eq!(run(&mut s, "feature.recognize").0, Dispatch::Ran);
    s.stock_spec = crate::cam::stock_spec::StockSpec {
        x_neg: 2.0, x_pos: 2.0, y_neg: 2.0, y_pos: 2.0, z_neg: 0.0, z_pos: 2.0,
        ..Default::default()
    };
    commands::create_stock_from_spec(&mut s).unwrap();
    let f4 = s.cam_engine.features.iter().find(|f| f.name.ends_with("F4")).unwrap().id;
    s.cam_engine.select_feature_only(f4);
    assert_eq!(run(&mut s, "strat.face").0, Dispatch::Ran, "{}", s.status);
    for o in s.cam_engine.operations.iter_mut().filter(|o| o.kind == K::FaceMilling) {
        o.face_pattern = FacePattern::Trochoidal;
    }
    assert_eq!(run(&mut s, "plan.toolpaths").0, Dispatch::Ran);
    let op = s.cam_engine.operations.iter().find(|o| o.kind == K::FaceMilling).expect("face operation");
    assert!(op.toolpath_id.is_some(), "no path: {:?}", op.strategy_notes);
}

/// A chamfer whose edge still stands in stock (the contour before it has no
/// path) is said when the paths are generated — in the status and on the
/// operation, not only at the export; with the contour milled first, nothing.
#[test]
fn chamfer_in_standing_stock_is_said_at_generation() {
    use crate::cam::operations::OperationKind as K;
    let mut s = headless_state();
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/Sample Plate.step");
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import(&p, 0.2).unwrap();
    s.replace_model(doc, scene);
    assert_eq!(run(&mut s, "feature.recognize").0, Dispatch::Ran);
    s.stock_spec = Default::default();
    commands::create_stock_from_spec(&mut s).unwrap();
    add_chamfer_mill(&mut s);
    assert_eq!(run(&mut s, "plan.auto").0, Dispatch::Ran);
    let contour = s.cam_engine.operations.iter().find(|o| o.kind == K::ContourMilling).expect("outer contour").feature_id;
    s.cam_engine.select_feature_only(contour);
    assert_eq!(run(&mut s, "strat.chamfer").0, Dispatch::Ran);
    assert_eq!(run(&mut s, "plan.toolpaths").0, Dispatch::Ran);
    let note = crate::i18n::tr(crate::cam::session::CHAMFER_NOT_FREE_NOTE);
    let chamfer_op = |s: &AppState| s.cam_engine.operations.iter().find(|o| o.kind == K::Chamfering).unwrap().clone();
    let op = chamfer_op(&s);
    assert!(op.toolpath_id.is_some(), "{} / {:?}", s.status, op.strategy_notes);
    assert!(!op.strategy_notes.iter().any(|n| n.starts_with(note)), "{:?}", op.strategy_notes);
    assert!(!s.status.contains(note), "{}", s.status);
    // The contour's path gone: the stock beside the edge stands.
    for o in s.cam_engine.operations.iter_mut().filter(|o| o.kind != K::Chamfering) {
        o.toolpath_id = None;
    }
    let msg = s.cam.after_generation_inputs(&mut s.cam_engine, String::new());
    assert!(msg.contains(note), "{msg}");
    let op = chamfer_op(&s);
    let n = op.strategy_notes.iter().find(|n| n.starts_with(note)).unwrap_or_else(|| panic!("{:?}", op.strategy_notes));
    assert!(n.contains("Kontur/Planfräsen") && n.contains("Export gesperrt"), "{n}");
    // Once only, also when checked again.
    s.cam.after_generation_inputs(&mut s.cam_engine, String::new());
    assert_eq!(chamfer_op(&s).strategy_notes.iter().filter(|n| n.starts_with(note)).count(), 1);
}

/// lobe_chamfer (top split into three coplanar pieces): the outer contour
/// runs round the whole outline (not only the largest piece), so after the
/// auto plan (facing, contour) the outline chamfer is cut within its depth.
#[test]
fn split_top_contour_then_chamfer() {
    use crate::cam::operations::OperationKind as K;
    use crate::cam::FeatureKind;
    let mut s = headless_state();
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/phase7_1/lobe_chamfer.step");
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import(&p, 0.2).unwrap();
    s.replace_model(doc, scene);
    assert_eq!(run(&mut s, "feature.recognize").0, Dispatch::Ran);
    let c = s.cam_engine.features.iter().find(|f| f.kind == FeatureKind::Contour).unwrap();
    let (x0, x1, y0, y1) = c.boundary_polyline.iter().fold((f64::MAX, f64::MIN, f64::MAX, f64::MIN), |m, p| {
        (m.0.min(p.x), m.1.max(p.x), m.2.min(p.y), m.3.max(p.y))
    });
    assert!(
        (x0 + 30.0).abs() < 0.1 && (x1 - 30.0).abs() < 0.1 && (y0 + 30.0).abs() < 0.1 && (y1 - 80.0).abs() < 0.1,
        "outline of the whole part: x {x0}..{x1} y {y0}..{y1}"
    );
    assert_eq!(run(&mut s, "stock.from_model").0, Dispatch::Ran);
    add_chamfer_mill(&mut s);
    assert_eq!(run(&mut s, "plan.auto").0, Dispatch::Ran);
    let chamfer = s
        .cam_engine
        .features
        .iter()
        .find(|f| f.kind == FeatureKind::Chamfer && f.chamfer.is_some_and(|g| g.part_inside))
        .unwrap()
        .id;
    s.cam_engine.select_feature_only(chamfer);
    assert_eq!(run(&mut s, "strat.chamfer").0, Dispatch::Ran);
    assert_eq!(run(&mut s, "plan.toolpaths").0, Dispatch::Ran);
    let ops: Vec<_> = s.cam_engine.operations.iter().map(|o| (o.kind, o.toolpath_id.is_some())).collect();
    for kind in [K::ContourMilling, K::Chamfering] {
        let o = s
            .cam_engine
            .operations
            .iter()
            .find(|o| o.kind == kind && (kind != K::Chamfering || o.feature_id == chamfer))
            .unwrap_or_else(|| panic!("{kind:?} missing: {ops:?}"));
        assert!(o.toolpath_id.is_some(), "{kind:?}: {} / {:?}", s.status, o.strategy_notes);
        assert!(
            !o.strategy_notes.iter().any(|n| n.starts_with(crate::i18n::tr(crate::cam::session::CHAMFER_NOT_FREE_NOTE))),
            "{:?}",
            o.strategy_notes
        );
    }
}

/// The Gravieren tile plans a marked engraving (and refuses a pocket).
#[test]
fn engrave_tile_plans_the_marked_engraving() {
    use crate::cam::operations::OperationKind as K;
    use crate::cam::FeatureKind;
    let mut s = headless_state();
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/engraved_cylinder.step");
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import(&p, 0.2).unwrap();
    s.replace_model(doc, scene);
    assert_eq!(run(&mut s, "feature.recognize").0, Dispatch::Ran);
    // Operations are planned on a stock.
    assert_eq!(run(&mut s, "stock.from_model").0, Dispatch::Ran);
    let Some(g) = s.cam_engine.features.iter().find(|f| f.kind == FeatureKind::Engraving).map(|f| f.id) else {
        // +Z holds no engraving on this part in file coordinates: nothing to test.
        let kinds: Vec<_> = s.cam_engine.features.iter().map(|f| f.kind).collect();
        panic!("no engraving recognised: {kinds:?}");
    };
    s.cam_engine.select_feature_only(g);
    assert_eq!(run(&mut s, "strat.engrave").0, Dispatch::Ran, "{}", s.status);
    assert!(
        s.cam_engine.operations.iter().any(|o| o.kind == K::Engraving && o.feature_id == g),
        "{}",
        s.status
    );
}

/// Browser multi-selection: several operations deleted at once, with their
/// paths; one status line for all.
#[test]
fn delete_several_operations_at_once() {
    let mut s = headless_state();
    load_gallery(&mut s);
    assert_eq!(run(&mut s, "feature.recognize").0, Dispatch::Ran);
    // Operations are planned on a stock.
    assert_eq!(run(&mut s, "stock.from_model").0, Dispatch::Ran);
    assert_eq!(run(&mut s, "plan.auto").0, Dispatch::Ran);
    assert_eq!(run(&mut s, "plan.toolpaths").0, Dispatch::Ran);
    let ids: Vec<_> = s.cam_engine.operation_order.iter().take(2).copied().collect();
    let n = s.cam_engine.operations.len();
    assert!(n >= 3, "{n} operations");
    let paths: Vec<_> = ids.iter().filter_map(|id| s.cam_engine.operation(*id).and_then(|o| o.toolpath_id)).collect();
    assert_eq!(s.delete_operations(&ids), 2);
    assert_eq!(s.cam_engine.operations.len(), n - 2);
    assert!(ids.iter().all(|id| s.cam_engine.operation(*id).is_none()));
    assert!(paths.iter().all(|t| !s.cam.toolpaths.contains_key(t)), "paths of the deleted operations stay");
    assert!(s.status.starts_with("2 Operationen gelöscht"), "{}", s.status);
}

/// Rubber band: a frame round the whole view takes the features the view
/// shows (not those on the far side), one in a corner beside the part none;
/// the band's features are marked with their faces, Strg/Shift adds them to
/// the marked ones, without it they replace them.
#[test]
fn a_rubber_band_marks_the_features_inside_it() {
    use crate::viewport::viewport::features_in_band;
    let mut s = headless_state();
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/Sample Plate.step");
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import(&p, 0.2).unwrap();
    s.replace_model(doc, scene);
    assert_eq!(run(&mut s, "feature.recognize").0, Dispatch::Ran);
    let n = s.cam_engine.features.len();
    assert!(n >= 3, "Sample Plate has features");
    let scene = s.scene.clone();
    s.viewport.fit_scene(&scene);
    let rect = egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(800.0, 800.0));
    let persp = matches!(s.viewport.camera.projection, crate::renderer::camera::Projection::Perspective);
    let band = |s: &AppState, b: egui::Rect| -> Vec<crate::scene::object_id::FeatureId> {
        features_in_band(&s.scene, &s.cam_engine, s.viewport.camera.view_proj(1.0), persp, glam::DVec3::Z, rect, b).into_iter().map(|(id, _)| id).collect()
    };
    let all = band(&s, rect);
    let names = |ids: &[crate::scene::object_id::FeatureId]| {
        ids.iter().map(|id| s.cam_engine.feature(*id).unwrap().name.clone()).collect::<Vec<_>>()
    };
    assert!(all.len() >= 3 && all.len() < n, "the iso view leaves out the underside: {:?}", names(&all));
    let corner = egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(20.0, 20.0));
    assert!(band(&s, corner).is_empty(), "nothing in the corner");
    // Seen from above: holes, boss, outline and top face — not the underside,
    // nor walls seen edge-on; from below the underside and the through holes.
    let dist = s.viewport.camera.distance();
    s.viewport.camera.set_standard_view(crate::viewport::navigation::StandardView::Top, dist);
    let above = names(&band(&s, rect));
    s.viewport.camera.set_standard_view(crate::viewport::navigation::StandardView::Bottom, dist);
    let below = names(&band(&s, rect));
    let has = |v: &[String], key: &str| v.iter().any(|n| n.contains(key));
    for key in ["F13", "F14", "F17", "Zapfen", "Außenkontur", "F6"] {
        assert!(has(&above, key), "{key} seen from above: {above:?}");
    }
    for key in ["F4", "F8", "F10", "F7"] {
        assert!(!has(&above, key), "{key} not seen from above: {above:?}");
    }
    for key in ["F13", "F14", "F17", "F4"] {
        assert!(has(&below, key), "{key} seen from below: {below:?}");
    }
    for key in ["Zapfen", "F6"] {
        assert!(!has(&below, key), "{key} hidden from below: {below:?}");
    }

    let picks = |s: &AppState, ids: &[crate::scene::object_id::FeatureId]| -> Vec<_> {
        ids.iter().map(|id| (*id, s.cam_engine.feature(*id).unwrap().face_ids.clone())).collect()
    };
    let p = picks(&s, &all[..2]);
    s.apply_box_pick(&p, false);
    assert_eq!(s.cam_engine.marked_features().len(), 2);
    assert!(!s.cam_engine.selected_face_ids.is_empty(), "their faces are picked");
    let p = picks(&s, &all[2..3]);
    s.apply_box_pick(&p, true);
    assert_eq!(s.cam_engine.marked_features().len(), 3, "Strg/Shift adds");
    s.apply_box_pick(&p, false);
    assert_eq!(s.cam_engine.marked_features(), vec![all[2]], "a new band replaces");
}

/// Rubber band on a tube: only the top side — a hole in the bottom wall seen
/// through the window on top, the inside of the bottom wall seen through the
/// window or the open end, the side wall and the end face in view are left
/// out; the top side's hole and the window's walls are marked.
#[test]
fn a_rubber_band_on_a_tube_takes_the_near_side() {
    use glam::DVec3;
    use crate::viewport::viewport::features_in_band;
    use opencascade::primitives::Shape;
    let dir = tempfile::tempdir().unwrap();
    let step = dir.path().join("rohr.step");
    // 200 × 60 × 40, wall 3: Ø20 through both walls, a 30 × 15 window on
    // top, Ø10 in the bottom wall under the window, Ø12 in the −Y side.
    let outer = Shape::box_from_corners(DVec3::new(0.0, -30.0, -20.0), DVec3::new(200.0, 30.0, 20.0));
    let inner = Shape::box_from_corners(DVec3::new(-1.0, -27.0, -17.0), DVec3::new(201.0, 27.0, 17.0));
    let mut tube: Shape = outer.subtract(&inner).into();
    for cutter in [
        Shape::cylinder(DVec3::new(50.0, 0.0, -30.0), 10.0, DVec3::Z, 60.0),
        Shape::box_from_corners(DVec3::new(105.0, -7.5, 10.0), DVec3::new(135.0, 7.5, 30.0)),
        Shape::cylinder(DVec3::new(120.0, 0.0, -30.0), 5.0, DVec3::Z, 20.0),
        Shape::cylinder(DVec3::new(170.0, -40.0, 0.0), 6.0, DVec3::Y, 15.0),
    ] {
        tube = tube.subtract(&cutter).into();
    }
    Shape::write_all_step(&[tube], &step).unwrap();
    let mut s = headless_state();
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import(&step, 0.2).unwrap();
    s.replace_model(doc, scene);
    assert_eq!(run(&mut s, "feature.recognize").0, Dispatch::Ran);
    let scene = s.scene.clone();
    s.viewport.fit_scene(&scene);
    let rect = egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(800.0, 800.0));
    let persp = matches!(s.viewport.camera.projection, crate::renderer::camera::Projection::Perspective);
    let ids: Vec<_> = features_in_band(&s.scene, &s.cam_engine, s.viewport.camera.view_proj(1.0), persp, DVec3::Z, rect, rect).into_iter().map(|(id, _)| id).collect();
    let marked: Vec<&crate::cam::feature::CamFeature> = ids.iter().map(|id| s.cam_engine.feature(*id).unwrap()).collect();
    let list: Vec<String> = marked.iter().map(|f| format!("{} @ {:.1?}", f.name, f.position)).collect();
    // Nothing of the bottom wall (z ≤ -17) nor inside faces.
    for f in &marked {
        let bb = f.bounds.unwrap();
        assert!(bb.max.z > -17.0 + 1e-6, "bottom wall: {list:?}");
        let inside = bb.max.x - bb.min.x > 100.0
            && ((bb.max.z - bb.min.z).abs() < 1e-6 && bb.max.z.abs() < 17.0 + 1e-6
                || (bb.max.y - bb.min.y).abs() < 1e-6 && bb.max.y.abs() < 27.0 + 1e-6);
        assert!(!inside, "inside face {} : {list:?}", f.name);
        // Only the top side: no side wall, no end face.
        let side = (bb.max.y - bb.min.y).abs() < 1e-6 && (bb.max.y.abs() - 30.0).abs() < 1e-6;
        let end = (bb.max.x - bb.min.x).abs() < 1e-6 && (bb.max.x < 1e-6 || bb.max.x > 200.0 - 1e-6);
        assert!(!side && !end, "not on top: {} : {list:?}", f.name);
        assert!(f.position.y > -27.0, "the side's hole is on another side: {list:?}");
    }
    // The top hole and the window's walls.
    assert!(marked.iter().any(|f| (f.position.x - 50.0).abs() < 1e-3 && f.position.z > 15.0), "top hole: {list:?}");
    assert!(marked.iter().filter(|f| f.position.z > 17.0 && (105.0 - 1e-3..=135.0 + 1e-3).contains(&f.position.x)).count() >= 2, "window walls: {list:?}");
    // A band round the top rim of the Ø20 alone takes the hole, though its
    // half in the bottom wall lies outside the band on the screen.
    let vp = s.viewport.camera.view_proj(1.0);
    let rim: Vec<egui::Pos2> = [(39.0, -11.0), (61.0, -11.0), (39.0, 11.0), (61.0, 11.0)]
        .iter()
        .filter_map(|(x, y)| crate::viewport::overlays::project(vp, DVec3::new(*x, *y, 20.0), rect))
        .collect();
    let b = egui::Rect::from_points(&rim);
    let below = crate::viewport::overlays::project(vp, DVec3::new(50.0, -10.0, -20.0), rect).unwrap();
    assert!(!b.contains(below), "the bottom half lies outside the band");
    let picked = features_in_band(&s.scene, &s.cam_engine, vp, persp, DVec3::Z, rect, b);
    let names: Vec<&str> = picked.iter().map(|(id, _)| s.cam_engine.feature(*id).unwrap().name.as_str()).collect();
    let (_, hole_faces) = picked
        .iter()
        .find(|(id, _)| s.cam_engine.feature(*id).is_some_and(|f| f.kind == crate::cam::feature::FeatureKind::Hole && (f.position.x - 50.0).abs() < 1e-3))
        .unwrap_or_else(|| panic!("the Ø20 by its top rim: {names:?}"));
    // Only its top half's faces: planning them cuts the top hole, not the
    // one in the bottom wall too.
    let doc = s.document.as_ref().unwrap();
    let z_of = |id: &crate::scene::object_id::FaceId| doc.bodies.iter().flat_map(|b| b.faces.iter()).find(|f| f.id == *id).unwrap().center.z;
    assert!(!hole_faces.is_empty() && hole_faces.iter().all(|id| z_of(id) > 0.0), "top half only: {:?}", hole_faces.iter().map(z_of).collect::<Vec<_>>());
    // A band round the −Y side alone: its hole and the side wall, nothing
    // of the top.
    let side: Vec<egui::Pos2> = [(140.0, -20.0), (200.0, -20.0), (140.0, 20.0), (200.0, 20.0)]
        .iter()
        .filter_map(|(x, z)| crate::viewport::overlays::project(vp, DVec3::new(*x, -30.0, *z), rect))
        .collect();
    let picked = features_in_band(&s.scene, &s.cam_engine, vp, persp, DVec3::Z, rect, egui::Rect::from_points(&side).expand(4.0));
    let fs: Vec<&crate::cam::feature::CamFeature> = picked.iter().map(|(id, _)| s.cam_engine.feature(*id).unwrap()).collect();
    let names: Vec<String> = fs.iter().map(|f| format!("{} @ {:.1?}", f.name, f.position)).collect();
    assert!(fs.iter().any(|f| f.kind == crate::cam::feature::FeatureKind::Hole && (f.position.x - 170.0).abs() < 1e-3), "the side's hole: {names:?}");
    assert!(fs.iter().all(|f| f.position.z < 19.0), "nothing of the top: {names:?}");
}

/// A closed crystal of 72 sharp facets: as a solid 23 of its
/// 37 operations had no path (2026-12-25), so it is loaded as a relief, roughed and finished in 3D.
#[test]
fn an_edgy_closed_stl_is_planned_as_a_relief() {
    use crate::cad::stl::{Mesh, StlUnit, orient, step_path, stl_to_step, weld};
    use glam::DVec3;
    let n = 6i64;
    let top = |i: i64, j: i64| DVec3::new(10.0 * i as f64, 10.0 * j as f64, 8.0 + 3.0 * ((3 * i * i + 7 * j * j + i * j) % 5) as f64);
    let foot = |p: DVec3| DVec3::new(p.x, p.y, 0.0);
    let mut raw = Vec::new();
    for i in 0..n {
        for j in 0..n {
            let (a, b, c, d) = (top(i, j), top(i + 1, j), top(i + 1, j + 1), top(i, j + 1));
            raw.extend([[a, b, c], [a, c, d], [foot(a), foot(c), foot(b)], [foot(a), foot(d), foot(c)]]);
        }
        for (p, q) in [(top(i, 0), top(i + 1, 0)), (top(n, i), top(n, i + 1)), (top(i + 1, n), top(i, n)), (top(0, i + 1), top(0, i))] {
            raw.extend([[foot(p), foot(q), q], [foot(p), q, p]]);
        }
    }
    let mut mesh: Mesh = weld(&raw);
    orient(&mut mesh).unwrap();
    let dir = tempfile::tempdir().unwrap();
    let stl = dir.path().join("kristall.stl");
    crate::cad::relief::write_binary_stl(&stl, &mesh).unwrap();
    assert!(stl_to_step(&stl, &step_path(&stl, StlUnit::Mm), StlUnit::Mm).is_err());
    let relief = crate::cad::relief::step_path(&stl, StlUnit::Mm);
    crate::cad::relief::stl_to_relief(&stl, &relief, StlUnit::Mm).unwrap();
    let plan = |step: &std::path::Path| {
        let mut s = headless_state();
        let (doc, scene) = StepImporter::new(OcctKernel::new()).import(step, 0.2).unwrap();
        s.apply_import(doc, scene, None);
        commands::create_stock_from_spec(&mut s).unwrap();
        assert_eq!(run(&mut s, "plan.auto").0, Dispatch::Ran);
        assert_eq!(run(&mut s, "plan.toolpaths").0, Dispatch::Ran);
        s
    };
    let s = plan(&relief);
    use crate::cam::OperationKind as K;
    let kinds: Vec<K> = s.cam_engine.operations.iter().map(|o| o.kind).collect();
    assert!(kinds.contains(&K::ThreeDRoughing) && kinds.contains(&K::ThreeDFinishing), "{kinds:?} · {}", s.status);
    for o in &s.cam_engine.operations {
        assert!(o.toolpath_id.is_some_and(|t| s.cam.toolpaths.contains_key(&t)), "{}: {:?}", o.name, o.strategy_notes);
    }
}

/// 2026-12-14: an open free-form STL (a dome of facets without underside)
/// loads as a relief: one free-form feature, roughed and finished from
/// above on its mesh; the finishing never cuts below the surface.
#[test]
fn an_open_stl_relief_is_roughed_and_finished_on_its_mesh() {
    use glam::DVec3;
    let dir = tempfile::tempdir().unwrap();
    let stl = dir.path().join("kuppel.stl");
    let h = |x: f64, y: f64| 2.0 + 8.0 * (1.0 - (x * x + y * y) / 900.0).max(0.0);
    let (n, half) = (40usize, 30.0);
    let mut raw = Vec::new();
    let p = |x: f64, y: f64| DVec3::new(x, y, h(x, y));
    for i in 0..n {
        for j in 0..n {
            let d = 2.0 * half / n as f64;
            let (x0, y0) = (-half + d * i as f64, -half + d * j as f64);
            raw.push([p(x0, y0), p(x0 + d, y0), p(x0 + d, y0 + d)]);
            raw.push([p(x0, y0), p(x0 + d, y0 + d), p(x0, y0 + d)]);
        }
    }
    crate::cad::relief::write_binary_stl(&stl, &crate::cad::stl::weld(&raw)).unwrap();
    assert!(crate::cad::stl::stl_to_step(&stl, &crate::cad::stl::step_path(&stl, crate::cad::stl::StlUnit::Mm), crate::cad::stl::StlUnit::Mm).is_err(), "open: no solid");
    let step = crate::cad::relief::step_path(&stl, crate::cad::stl::StlUnit::Mm);
    crate::cad::relief::stl_to_relief(&stl, &step, crate::cad::stl::StlUnit::Mm).unwrap();
    let mut s = headless_state();
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import(&step, 0.2).unwrap();
    s.apply_import(doc, scene, None);
    let feats: Vec<_> = s.cam_engine.features.iter().map(|f| (f.name.clone(), f.kind)).collect();
    assert_eq!(feats.len(), 1, "{feats:?}");
    assert_eq!(feats[0].1, crate::cam::feature::FeatureKind::Freeform, "{feats:?}");
    // Marked, the mesh lights up — not the box's top face over it.
    let face = s.cam_engine.features[0].face_ids[0];
    let marking = s.scene.render_meshes.values().find(|m| m.cad_face_id == Some(face)).expect("marking mesh");
    let relief = s.document.as_ref().unwrap().bodies[0].relief.clone().unwrap();
    assert_eq!(marking.vertices.len(), relief.verts.len());
    assert_eq!(marking.indices.len(), relief.tris.len() * 3);
    commands::create_stock_from_spec(&mut s).unwrap();
    assert_eq!(run(&mut s, "plan.auto").0, Dispatch::Ran);
    use crate::cam::OperationKind as K;
    let kinds: Vec<K> = s.cam_engine.operations.iter().map(|o| o.kind).collect();
    assert!(kinds.contains(&K::ThreeDRoughing) && kinds.contains(&K::ThreeDFinishing), "{kinds:?} · {}", s.status);
    // Their notes name the mesh, not B-Rep sections.
    for o in &s.cam_engine.operations {
        assert!(o.strategy_notes.iter().all(|n| !n.contains("B-Rep") && !n.contains("B-rep")), "{}: {:?}", o.name, o.strategy_notes);
    }
    let t0 = std::time::Instant::now();
    assert_eq!(run(&mut s, "plan.toolpaths").0, Dispatch::Ran);
    eprintln!("paths {:?}", t0.elapsed());
    // The part where it stands now (placed on the table).
    let world = {
        let doc = s.document.as_ref().unwrap();
        let body = &doc.bodies[0];
        let m = s
            .scene
            .objects
            .iter()
            .find(|o| o.cad_body_id == Some(body.id))
            .and_then(|o| s.scene.world_matrix(o.id))
            .unwrap_or(glam::DMat4::IDENTITY);
        body.relief.as_ref().unwrap().world_triangles(m)
    };
    let map = crate::cam::threed_finishing::top_map::TopMap::from_triangles(&world).unwrap();
    let ball = crate::cam::threed_finishing::ball_drop::BallDrop::new(&world).unwrap();
    for o in &s.cam_engine.operations {
        let tp = o.toolpath_id.and_then(|id| s.cam.toolpaths.get(&id));
        eprintln!("{} {:?}: {:?} points · {:?}", o.name, o.kind, tp.map(|t| t.points.len()), o.strategy_notes);
        let tp = tp.unwrap_or_else(|| panic!("{}: {:?}", o.name, o.strategy_notes));
        let rapids = tp.points.iter().filter(|p| matches!(p.motion, crate::cam::toolpath::MotionType::Rapid)).count();
        eprintln!("{}: {rapids} rapids", o.name);
        // The finishing rows run back and forth, the step to the next row
        // stays down: rapids only to start and end (2026-12-14: one at
        // nearly every row end before).
        if o.kind == K::ThreeDFinishing {
            assert!(rapids <= 10, "{}: {rapids} rapids", o.name);
        }
        let tool = &s.cam.tools[&o.tool_id.unwrap()];
        let (r, rc) = (tool.diameter * 0.5, if tool.kind == crate::cam::tool::ToolKind::BallMill { tool.diameter * 0.5 } else { tool.corner_radius });
        for p in &tp.points {
            // A ball comes down to the mesh itself (2026-12-27); the map it is
            // measured by otherwise is up to 0.1 mm above that.
            let (z, tol) = if rc == r { (ball.tip(p.position.truncate(), r, p.position.truncate()), 1e-3) } else { (map.drop_cutter(p.position.x, p.position.y, r, rc), 0.02) };
            if let Some(z) = z {
                assert!(p.position.z >= z - tol, "{}: below the surface at {:?} (surface {z})", o.name, p.position);
            }
        }
    }
}


/// „Oberfläche messen“ on that relief: after the rest finishing and the
/// inner edges closer to the model than after the large ball alone; the
/// measurement before stays beside the new one, one repeated on the same
/// material does not take its place.
#[test]
fn the_finished_surface_is_measured_in_figures() {
    let (_dir, mut s) = grooved_relief();
    assert!(matches!(run(&mut s, "check.surface").0, Dispatch::Refused(_)), "without a path");
    assert_eq!(run(&mut s, "plan.toolpaths").0, Dispatch::Ran);
    let fin: Vec<_> = s
        .cam_engine
        .operation_order
        .iter()
        .filter_map(|id| s.cam_engine.operation(*id))
        .filter(|o| o.kind == crate::cam::OperationKind::ThreeDFinishing)
        .map(|o| o.toolpath_id.unwrap())
        .collect();
    let at = |s: &mut AppState, t| {
        s.cam.active_toolpath = Some(t);
        s.cam.playback_cumulative = true;
        s.cam.playback.progress = 1.0;
        s.cam.rebuild_heightfield(true);
        assert_eq!(run(s, "check.surface").0, Dispatch::Ran);
        let r = s.cam.surface.now.clone().unwrap_or_else(|| panic!("{}", s.status));
        assert_eq!(r.rows.len(), 1);
        eprintln!("{} · ray {:.2} mm · {:?}", s.status, r.ray_mm, r.rows[0].1);
        r.rows[0].1.clone().unwrap()
    };
    let first = at(&mut s, fin[0]);
    assert!(s.cam.surface.before.is_none() && s.cam.surface.open);
    let last = at(&mut s, *fin.last().unwrap());
    let before = |s: &AppState| s.cam.surface.before.as_ref().unwrap().rows[0].1.clone().unwrap();
    assert_eq!(before(&s), first);
    assert!(last.within[1] > first.within[1] + 0.02 && last.most < first.most, "{first:?}\n{last:?}");
    assert_eq!(last.gouged, 0.0, "{last:?}");
    assert_eq!(run(&mut s, "check.surface").0, Dispatch::Ran);
    assert_eq!(before(&s), first);
    // The window shows both columns; closed it stays closed.
    let ctx = eframe::egui::Context::default();
    let mut texts = Vec::new();
    for _ in 0..2 {
        let out = ctx.run(Default::default(), |ctx| crate::ui::surface_window::show(ctx, &mut s));
        texts = out.shapes.iter().filter_map(|c| if let eframe::egui::Shape::Text(t) = &c.shape { Some(t.galley.job.text.clone()) } else { None }).collect();
    }
    for want in [t!("surface.now"), t!("surface.before"), t!("surface.max")] {
        assert!(texts.iter().any(|x| x == want), "{want}: {texts:?}");
    }
    eprintln!("{texts:?}");
    s.cam.surface.open = false;
    let out = ctx.run(Default::default(), |ctx| crate::ui::surface_window::show(ctx, &mut s));
    assert!(out.shapes.iter().all(|c| !matches!(&c.shape, eframe::egui::Shape::Text(_))));
}

/// 2026-12-27: the finishing of a relief stood 0.03 to 0.1 mm above it (the
/// height map's safe side). Now the ball comes down to it to hundredths, and
/// neither at a point nor between two of them goes into the mesh.
#[test]
fn a_ball_finishes_a_relief_down_to_the_mesh() {
    let (_dir, mut s) = grooved_relief();
    assert_eq!(run(&mut s, "plan.toolpaths").0, Dispatch::Ran);
    let world: Vec<_> = {
        let body = &s.document.as_ref().unwrap().bodies[0];
        let m = s.scene.objects.iter().find(|o| o.cad_body_id == Some(body.id)).and_then(|o| s.scene.world_matrix(o.id)).unwrap();
        body.relief.as_ref().unwrap().world_triangles(m)
    };
    let ball = crate::cam::threed_finishing::ball_drop::BallDrop::new(&world).unwrap();
    let floor = world.iter().flatten().map(|p| p.z).fold(f64::INFINITY, f64::min);
    let mut seen = 0;
    for o in s.cam_engine.operations.iter().filter(|o| o.kind == crate::cam::OperationKind::ThreeDFinishing) {
        let r = 0.5 * s.cam.tools[&o.tool_id.unwrap()].diameter;
        let tp = &s.cam.toolpaths[&o.toolpath_id.unwrap()];
        let above = |p: glam::DVec3| Some(p.z - ball.tip(p.truncate(), r, p.truncate())?.max(floor));
        let cut = || tp.points.windows(2).filter(|w| w[1].role == crate::cam::toolpath::MoveRole::Cut);
        let low = cut()
            .flat_map(|w| {
                let n = (w[0].position.distance(w[1].position) / 0.05).ceil().max(1.0) as usize;
                (0..=n).filter_map(move |k| above(w[0].position.lerp(w[1].position, k as f64 / n as f64)))
            })
            .fold(f64::INFINITY, f64::min);
        let mut at: Vec<f64> = cut().filter_map(|w| above(w[1].position)).collect();
        at.sort_by(f64::total_cmp);
        eprintln!("{} Ø{}: lowest {low:.4}, middle {:.4}", o.name, 2.0 * r, at[at.len() / 2]);
        assert!(low > -1e-3 && at[at.len() / 2] < 0.025, "{}: {low} · {}", o.name, at[at.len() / 2]);
        seen += 1;
    }
    assert_eq!(seen, 3);
}

/// A relief of 40 × 50 with a ridge along X, its flanks at 60°, planned by the
/// auto plan. `share` of its height of 8; `wall`: it runs into an upright wall
/// up to there.
fn ridge_relief(share: f64, wall: Option<f64>) -> (tempfile::TempDir, AppState) {
    use glam::DVec3;
    let dir = tempfile::tempdir().unwrap();
    let stl = dir.path().join("grat.stl");
    // 40 × 50, the ridge 8 high, round over top and foot (R 6).
    let slope = 60f64.to_radians();
    let round = |d: f64| 6.0 - (36.0 - d * d).max(0.0).sqrt();
    let (reach, rise) = (6.0 * slope.sin(), 6.0 - 6.0 * slope.cos());
    let wide = (8.0 - 2.0 * rise) / slope.tan();
    let h = |y: f64| {
        let d = y.abs() - 3.0;
        let z = if d <= 0.0 { 8.0 } else if d <= reach { 8.0 - round(d) } else if d <= reach + wide { 8.0 - rise - (d - reach) * slope.tan() } else if d <= 2.0 * reach + wide { round(2.0 * reach + wide - d) } else { 0.0 };
        2.0 + share * z
    };
    let mut raw = Vec::new();
    let end = if wall.is_some() { 30.13 } else { 40.0 };
    for j in -125..125 {
        let p = |x: f64, j: i32| DVec3::new(x, 0.2 * j as f64, h(0.2 * j as f64));
        let mut face = |a: DVec3, b: DVec3, c: DVec3, d: DVec3| raw.extend([[a, b, c], [a, c, d]]);
        face(p(0.0, j), p(end, j), p(end, j + 1), p(0.0, j + 1));
        if let Some(top) = wall {
            let up = |x: f64, j: i32| DVec3::new(x, 0.2 * j as f64, top);
            face(p(end, j), up(end, j), up(end, j + 1), p(end, j + 1));
            face(up(end, j), up(40.0, j), up(40.0, j + 1), up(end, j + 1));
        }
    }
    crate::cad::relief::write_binary_stl(&stl, &crate::cad::stl::weld(&raw)).unwrap();
    let step = crate::cad::relief::step_path(&stl, crate::cad::stl::StlUnit::Mm);
    crate::cad::relief::stl_to_relief(&stl, &step, crate::cad::stl::StlUnit::Mm).unwrap();
    let mut s = headless_state();
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import(&step, 0.2).unwrap();
    s.apply_import(doc, scene, None);
    commands::create_stock_from_spec(&mut s).unwrap();
    assert_eq!(run(&mut s, "plan.auto").0, Dispatch::Ran);
    (dir, s)
}

/// 2026-12-27: a ridge along the rows, its flanks at 60°: seen from above the
/// rows lie a step-over apart, on the flanks twice that. With the step-over
/// held on the surface more rows go there, and only there; the ridges they
/// leave are as low as on level ground.
#[test]
fn rows_lie_evenly_on_a_reliefs_flanks() {
    let (_dir, mut s) = ridge_relief(1.0, None);
    let id = s.cam_engine.operations.iter().find(|o| o.kind == crate::cam::OperationKind::ThreeDFinishing && !o.rest_finish && !o.pencil).unwrap().id;
    let mut seen = Vec::new();
    for even in [false, true] {
        s.cam_engine.operation_mut(id).unwrap().rows.even = even;
        assert_eq!(run(&mut s, "plan.toolpaths").0, Dispatch::Ran);
        let op = s.cam_engine.operation(id).unwrap().clone();
        let t = op.toolpath_id.unwrap_or_else(|| panic!("{:?}", op.strategy_notes));
        let cut: f64 = s.cam.toolpaths[&t].points.windows(2).filter(|w| w[1].motion != crate::cam::toolpath::MotionType::Rapid).map(|w| w[0].position.distance(w[1].position)).sum();
        s.cam.active_toolpath = Some(t);
        s.cam.playback_cumulative = true;
        s.cam.playback.progress = 1.0;
        s.cam.rebuild_heightfield(true);
        assert_eq!(run(&mut s, "check.surface").0, Dispatch::Ran);
        let f = s.cam.surface.now.as_ref().unwrap().rows[0].1.clone().unwrap();
        eprintln!("even {even}: Ø{} ae {} · {cut:.0} mm · {f:?}", s.cam.tools[&op.tool_id.unwrap()].diameter, op.stepover);
        seen.push((f, cut));
    }
    let ((plain, short), (even, long)) = (&seen[0], &seen[1]);
    assert!(plain.max > 0.3 && even.max < 0.15 && even.gouged == 0.0, "{plain:?}\n{even:?}");
    assert!(*long > 1.1 * short && *long < 1.6 * short, "{short} → {long} mm");
}

/// 2026-12-27: rows that run against an upright wall went up it at a slant
/// between two samples, up to 0.6 mm too deep at its foot; the rows between
/// them too. Now no place of the path lies in the mesh.
#[test]
fn rows_go_up_a_wall_beside_it() {
    let (_dir, mut s) = ridge_relief(1.0, Some(12.0));
    let id = s.cam_engine.operations.iter().find(|o| o.kind == crate::cam::OperationKind::ThreeDFinishing && !o.rest_finish && !o.pencil).unwrap().id;
    let body = &s.document.as_ref().unwrap().bodies[0];
    let m = s.scene.objects.iter().find(|o| o.cad_body_id == Some(body.id)).and_then(|o| s.scene.world_matrix(o.id)).unwrap();
    let world = body.relief.as_ref().unwrap().world_triangles(m);
    let ball = crate::cam::threed_finishing::ball_drop::BallDrop::new(&world).unwrap();
    let floor = world.iter().flatten().map(|p| p.z).fold(f64::INFINITY, f64::min);
    for even in [false, true] {
        s.cam_engine.operation_mut(id).unwrap().rows.even = even;
        assert_eq!(run(&mut s, "plan.toolpaths").0, Dispatch::Ran);
        let o = s.cam_engine.operation(id).unwrap();
        assert_eq!(o.strategy_notes.iter().any(|n| *n == t!("toolpath_gen.relief_even")), even, "{:?}", o.strategy_notes);
        let r = 0.5 * s.cam.tools[&o.tool_id.unwrap()].diameter;
        let mut low = f64::INFINITY;
        for w in s.cam.toolpaths[&o.toolpath_id.unwrap()].points.windows(2) {
            let n = (w[0].position.distance(w[1].position) / 0.05).ceil().max(1.0) as usize;
            for k in 0..=n {
                let p = w[0].position.lerp(w[1].position, k as f64 / n as f64);
                if let Some(z) = ball.tip(p.truncate(), r, p.truncate()) {
                    low = low.min(p.z - z.max(floor));
                }
            }
        }
        eprintln!("even {even}: lowest {low:.4}");
        assert!(low > -1e-3, "even {even}: {low}");
    }
}

/// 2026-12-27: the same with any cutter: how far it reaches into the wall, by
/// its own shape. An end mill cut 0.06 mm into it, or had no path at all (down
/// the wall into what the roughing left, or with rows at an angle).
fn into_the_wall(tool: crate::cam::tool::CuttingToolSpec, angle: f64, share: f64, top: f64) {
    let (_dir, mut s) = ridge_relief(share, Some(top));
    let id = s.cam_engine.operations.iter().find(|o| o.kind == crate::cam::OperationKind::ThreeDFinishing && !o.rest_finish && !o.pencil).unwrap().id;
    let r = 0.5 * tool.diameter;
    let cutter = match crate::cam::heightfield::RemovalProfile::from_tool(&tool).cone_shape() {
        Some(cone) => crate::cam::threed_finishing::top_map::Cutter::Cone { r, cone },
        None => crate::cam::threed_finishing::top_map::Cutter::Round { r, rc: tool.corner_radius },
    };
    s.cam.tools.insert(tool.id, tool.clone());
    let (machine, material) = (s.cam.tool_library.machine.clone(), s.cam.library_material);
    let op = s.cam_engine.operation_mut(id).unwrap();
    crate::cam::cutting_data::change_tool(op, &tool, &machine, material);
    op.stepover = 1.5;
    op.rows.angle_deg = angle;
    assert_eq!(run(&mut s, "plan.toolpaths").0, Dispatch::Ran);
    let body = &s.document.as_ref().unwrap().bodies[0];
    let m = s.scene.objects.iter().find(|o| o.cad_body_id == Some(body.id)).and_then(|o| s.scene.world_matrix(o.id)).unwrap();
    let world = body.relief.as_ref().unwrap().world_triangles(m);
    let top = world.iter().flatten().map(|p| p.z).fold(f64::NEG_INFINITY, f64::max);
    let wall = world.iter().flatten().filter(|p| p.z > top - 1e-3).map(|p| p.x).fold(f64::INFINITY, f64::min);
    let o = s.cam_engine.operation(id).unwrap();
    let t = o.toolpath_id.unwrap_or_else(|| panic!("{:?}", o.strategy_notes));
    // Largest radius of the cutter that stands below the wall's top.
    let wide = |h: f64| (0..=400).map(|k| cutter.radius() * k as f64 / 400.0).filter(|d| cutter.height(*d) < h - 1e-3).fold(0.0, f64::max);
    let (mut deep, mut near, mut at) = (f64::NEG_INFINITY, 0, glam::DVec3::ZERO);
    for w in s.cam.toolpaths[&t].points.windows(2) {
        let n = (w[0].position.distance(w[1].position) / 0.02).ceil().max(1.0) as usize;
        for k in 0..=n {
            let p = w[0].position.lerp(w[1].position, k as f64 / n as f64);
            if p.x < wall && p.z < top && p.y.abs() < 25.0 {
                let d = p.x + wide(top - p.z) - wall;
                near += usize::from(d > -0.3);
                if d > deep {
                    (deep, at) = (d, p);
                }
            }
        }
    }
    eprintln!("WALL {} Ø{} at {angle}°: {deep:.4} mm into the wall at {at:.3} (wall {wall:.3}, top {top:.3}), {near} near it", tool.name, tool.diameter);
    assert!(near > 100 && deep < 0.006, "{}: {deep}", tool.name);
}

#[test]
fn a_ball_goes_up_a_wall_beside_it() {
    let tool = crate::cam::tool::CuttingToolSpec {
        kind: crate::cam::tool::ToolKind::BallMill,
        corner_radius: 3.0,
        ..crate::cam::tool::CuttingToolSpec::end_mill(crate::scene::object_id::ToolId(9001), "K6", 6.0)
    };
    into_the_wall(tool, 45.0, 1.0, 12.0);
}

#[test]
fn an_end_mill_goes_up_a_wall_beside_it() {
    let tool = crate::cam::tool::CuttingToolSpec::end_mill(crate::scene::object_id::ToolId(9001), "E6", 6.0);
    into_the_wall(tool, 0.0, 0.25, 5.0);
}

#[test]
fn an_end_mill_goes_up_a_wall_in_rows_at_an_angle() {
    let tool = crate::cam::tool::CuttingToolSpec::end_mill(crate::scene::object_id::ToolId(9001), "E6", 6.0);
    into_the_wall(tool, 45.0, 0.0, 3.0);
}

#[test]
fn a_bull_nose_goes_up_a_wall_beside_it() {
    let tool = crate::cam::tool::CuttingToolSpec {
        kind: crate::cam::tool::ToolKind::BullNose,
        corner_radius: 1.0,
        ..crate::cam::tool::CuttingToolSpec::end_mill(crate::scene::object_id::ToolId(9001), "R1", 6.0)
    };
    into_the_wall(tool, 0.0, 0.25, 5.0);
}

#[test]
fn an_engraving_point_goes_up_a_wall_beside_it() {
    let tool = crate::cam::tool::CuttingToolSpec {
        kind: crate::cam::tool::ToolKind::ChamferMill,
        tip_angle_deg: Some(20.0),
        tip_diameter: 0.1,
        flute_length: 8.5,
        ..crate::cam::tool::CuttingToolSpec::end_mill(crate::scene::object_id::ToolId(9001), "20°", 3.175)
    };
    into_the_wall(tool, 45.0, 0.0, 3.0);
}

#[test]
fn a_taper_mill_goes_up_a_wall_beside_it() {
    let tool = crate::cam::tool::CuttingToolSpec {
        kind: crate::cam::tool::ToolKind::TaperMill,
        tip_angle_deg: Some(5.0),
        corner_radius: 0.25,
        flute_length: 15.0,
        ..crate::cam::tool::CuttingToolSpec::end_mill(crate::scene::object_id::ToolId(9001), "5° R0,25", 3.175)
    };
    into_the_wall(tool, 0.0, 1.0, 12.0);
}

/// 2026-12-16: a relief finer than the large balls is finished with a
/// smaller one, then the smallest goes only over what that left.
#[test]
fn a_fine_relief_gets_a_rest_finishing() {
    use crate::cam::OperationKind as K;
    let (_dir, mut s) = grooved_relief();
    assert_eq!(run(&mut s, "plan.toolpaths").0, Dispatch::Ran);
    let order = s.cam_engine.operation_order.clone();
    let fin: Vec<_> = order.iter().filter_map(|id| s.cam_engine.operation(*id)).filter(|o| o.kind == K::ThreeDFinishing).collect();
    let d: Vec<f64> = fin.iter().map(|o| s.cam.tools[&o.tool_id.unwrap()].diameter).collect();
    assert_eq!((d.as_slice(), fin.iter().map(|o| (o.rest_finish, o.pencil)).collect::<Vec<_>>()), ([4.0, 2.0, 2.0].as_slice(), vec![(false, false), (true, false), (false, true)]), "{}", s.status);
    let path = |i: usize| s.cam.toolpaths.get(&fin[i].toolpath_id.unwrap_or_else(|| panic!("{}: {:?}", fin[i].name, fin[i].strategy_notes))).unwrap();
    // The rest lies in the grooves: no cut on the flat half.
    let x0 = path(0).points.iter().map(|p| p.position.x).fold(f64::INFINITY, f64::min);
    let cut: Vec<f64> = path(1).points.iter().filter(|p| p.role == crate::cam::toolpath::MoveRole::Cut).map(|p| p.position.x - x0).collect();
    assert!(!cut.is_empty() && cut.iter().all(|x| *x < 27.0), "{:?}", cut.iter().copied().reduce(f64::max));
}

/// 2026-12-27: Kehlen nachfahren on a relief: round the foot of a cross with
/// steep flanks on a floor, by a ball, a flat end mill and an engraving point,
/// each chosen by hand. Every path is made, stays off the surface and comes by
/// the foot of all its corners; no engagement is refused.
#[test]
fn pencil_passes_go_round_a_cross_on_a_relief() {
    use crate::cam::tool::{CuttingToolSpec, ToolKind};
    use glam::DVec3;
    let dir = tempfile::tempdir().unwrap();
    let stl = dir.path().join("kreuz.stl");
    // A cross 28 long and 8 wide, 3 high, its flanks at 72°.
    let h = |x: f64, y: f64| {
        let bar = |x: f64, y: f64| (14.0 - x.abs()).min(4.0 - y.abs());
        2.0 + (3.0 * (bar(x, y).max(bar(y, x)) + 1.0)).clamp(0.0, 3.0)
    };
    let mut raw = Vec::new();
    let p = |i: i32, j: i32| DVec3::new(0.25 * i as f64, 0.25 * j as f64, h(0.25 * i as f64, 0.25 * j as f64));
    for i in -88..88 {
        for j in -88..88 {
            raw.push([p(i, j), p(i + 1, j), p(i + 1, j + 1)]);
            raw.push([p(i, j), p(i + 1, j + 1), p(i, j + 1)]);
        }
    }
    crate::cad::relief::write_binary_stl(&stl, &crate::cad::stl::weld(&raw)).unwrap();
    let step = crate::cad::relief::step_path(&stl, crate::cad::stl::StlUnit::Mm);
    crate::cad::relief::stl_to_relief(&stl, &step, crate::cad::stl::StlUnit::Mm).unwrap();
    let mut s = headless_state();
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import(&step, 0.2).unwrap();
    s.apply_import(doc, scene, None);
    commands::create_stock_from_spec(&mut s).unwrap();
    assert_eq!(run(&mut s, "plan.auto").0, Dispatch::Ran);
    let f = s.cam_engine.features[0].id;
    s.cam_engine.select_feature_only(f);
    assert_eq!(run(&mut s, "strat.pencil").0, Dispatch::Ran);
    let id = s.cam_engine.operations.iter().find(|o| o.pencil).unwrap_or_else(|| panic!("{}", s.status)).id;
    let mill = |n: u64, kind, d: f64, rc: f64| CuttingToolSpec { kind, corner_radius: rc, flute_length: 8.0, ..CuttingToolSpec::end_mill(crate::scene::object_id::ToolId(n), "Hand", d) };
    let tools = [
        mill(9001, ToolKind::BallMill, 3.0, 1.5),
        mill(9002, ToolKind::EndMill, 3.0, 0.0),
        CuttingToolSpec { tip_angle_deg: Some(30.0), tip_diameter: 0.2, ..mill(9003, ToolKind::ChamferMill, 4.0, 0.0) },
    ];
    for tool in tools {
        s.cam.tools.insert(tool.id, tool.clone());
        let (machine, material) = (s.cam.tool_library.machine.clone(), s.cam.library_material);
        crate::cam::cutting_data::change_tool(s.cam_engine.operation_mut(id).unwrap(), &tool, &machine, material);
        assert_eq!(run(&mut s, "plan.toolpaths").0, Dispatch::Ran);
        let op = s.cam_engine.operation(id).unwrap();
        assert_ne!(op.feasibility, crate::cam::FeasibilityStatus::Infeasible, "{:?}", op.strategy_notes);
        let tp = op.toolpath_id.and_then(|t| s.cam.toolpaths.get(&t)).unwrap_or_else(|| panic!("{:?}: {:?}", tool.kind, op.strategy_notes));
        assert!(!op.strategy_notes.iter().any(|n| n.contains("Eingriff größer")), "{:?}", op.strategy_notes);
        let b = s.cam_engine.feature(f).unwrap().bounds.unwrap();
        let (mid, z0) = (0.5 * (b.min + b.max), b.max.z - 5.0);
        let profile = crate::cam::heightfield::RemovalProfile::from_tool(&tool);
        let r = 0.5 * tool.diameter;
        let below = |d: f64| match (tool.kind, profile.cone_shape()) {
            (ToolKind::BallMill, _) => r - (r * r - d * d).max(0.0).sqrt(),
            (_, Some(c)) => c.height_at(d),
            _ => 0.0,
        };
        let cut: Vec<_> = tp.points.windows(2).filter(|w| w[1].motion != crate::cam::toolpath::MotionType::Rapid).map(|w| (w[0].position - mid, w[1].position - mid)).collect();
        let mut worst = f64::NEG_INFINITY;
        let mut near = [f64::INFINITY; 12];
        // The cross's corners at its foot: eight outer, four inner ones.
        let corners: Vec<(f64, f64)> = [(15.0, 5.0), (5.0, 15.0), (5.0, 5.0)].into_iter().flat_map(|(x, y)| [(x, y), (-x, y), (x, -y), (-x, -y)]).collect();
        for (a, c) in &cut {
            let n = (a.distance(*c) / 0.2).ceil().max(1.0) as usize;
            for k in 0..=n {
                let q = a.lerp(*c, k as f64 / n as f64);
                let tip = q.z + mid.z - z0;
                for i in 0..16 {
                    let (sn, cs) = (i as f64 * std::f64::consts::TAU / 16.0).sin_cos();
                    for d in [0.0, 0.5 * r, 0.8 * r, 0.98 * r] {
                        worst = worst.max(h(q.x + d * cs, q.y + d * sn) - tip - below(d));
                    }
                }
                if tip < 2.2 {
                    for (m, c) in near.iter_mut().zip(&corners) {
                        *m = m.min((q.x - c.0).hypot(q.y - c.1));
                    }
                }
            }
        }
        eprintln!("{:?}: {} moves, {worst:.3} into the relief, corners {near:.2?}", tool.kind, cut.len());
        assert!(worst < 0.12, "{:?}: {worst} into the relief", tool.kind);
        assert!(near.iter().all(|d| *d < 1.6 * r), "{:?}: {near:?}", tool.kind);
    }
}

/// Kehlen nachfahren in a pocket of a STEP part: once along the foot of its
/// walls, beside the pocket's own operations, which stay.
#[test]
fn a_pencil_pass_follows_a_pockets_walls() {
    let mut s = headless_state();
    load_gallery(&mut s);
    assert_eq!(run(&mut s, "feature.recognize").0, Dispatch::Ran);
    assert_eq!(run(&mut s, "stock.from_model").0, Dispatch::Ran);
    s.cam_engine.selected_feature = None;
    assert!(matches!(run(&mut s, "strat.pencil").0, Dispatch::Refused(_)), "without a feature");
    let f = s.cam_engine.features.iter().find(|f| f.name.contains("F10")).unwrap().id;
    s.cam_engine.select_feature_only(f);
    assert_eq!(run(&mut s, "strat.pocket").0, Dispatch::Ran);
    let before: Vec<_> = s.cam_engine.operations.iter().map(|o| o.id).collect();
    s.cam_engine.select_feature_only(f);
    assert_eq!(run(&mut s, "strat.pencil").0, Dispatch::Ran);
    assert!(before.iter().all(|id| s.cam_engine.operation(*id).is_some()));
    assert_eq!(run(&mut s, "plan.toolpaths").0, Dispatch::Ran);
    let op = s.cam_engine.operations.iter().find(|o| o.pencil).unwrap_or_else(|| panic!("{}", s.status));
    assert_eq!(s.cam_engine.operation_order.last(), Some(&op.id));
    let tp = op.toolpath_id.and_then(|t| s.cam.toolpaths.get(&t)).unwrap_or_else(|| panic!("{:?}", op.strategy_notes));
    let b = s.cam_engine.feature(f).unwrap().bounds.unwrap();
    let low: Vec<_> = tp.points.iter().map(|p| p.position).filter(|p| p.z < b.min.z + 0.1).collect();
    // (The pocket is open to −Y: three walls.)
    let r = 0.5 * s.cam.tools[&op.tool_id.unwrap()].diameter;
    let (x0, x1, y1) = low.iter().fold((f64::MAX, f64::MIN, f64::MIN), |(a, c, d), p| (a.min(p.x), c.max(p.x), d.max(p.y)));
    for gap in [x0 - b.min.x, b.max.x - x1, b.max.y - y1] {
        assert!(gap > r && gap < r + 0.2, "{gap} mm from a wall, R{r}");
    }
}

/// 2026-12-27: the rows of a relief's finishing in a chosen direction, and
/// once more across them: every path is made, stays off the surface, covers
/// the whole relief and no more, with few lifts.
#[test]
fn the_rows_of_a_relief_run_in_the_chosen_direction() {
    use crate::cam::toolpath::{MotionType, MoveRole};
    let (_dir, mut s) = grooved_relief();
    // The finishing alone after the roughing.
    let id = s.cam_engine.operations.iter().find(|o| o.kind == crate::cam::OperationKind::ThreeDFinishing && !o.rest_finish && !o.pencil).unwrap().id;
    let gone: Vec<_> = s.cam_engine.operations.iter().filter(|o| o.rest_finish || o.pencil).map(|o| o.id).collect();
    s.cam_engine.operations.retain(|o| !gone.contains(&o.id));
    for setup in &mut s.cam_engine.setups {
        setup.operation_ids.retain(|o| !gone.contains(o));
    }
    s.cam_engine.recompute_order();
    for (angle, cross) in [(90.0, false), (30.0, false), (0.0, true), (30.0, true)] {
        s.cam_engine.operation_mut(id).unwrap().rows = crate::cam::operations::RowDirection { angle_deg: angle, cross, even: false };
        assert_eq!(run(&mut s, "plan.toolpaths").0, Dispatch::Ran);
        let op = s.cam_engine.operation(id).unwrap();
        assert_ne!(op.feasibility, crate::cam::FeasibilityStatus::Infeasible, "{:?}", op.strategy_notes);
        let tp = op.toolpath_id.and_then(|t| s.cam.toolpaths.get(&t)).unwrap_or_else(|| panic!("{angle} {cross}: {:?}", op.strategy_notes));
        assert_eq!(op.strategy_notes.iter().filter(|n| n.contains("Zeilen im Winkel")).count(), 1, "{:?}", op.strategy_notes);
        let b = s.cam_engine.feature(op.feature_id).unwrap().bounds.unwrap();
        let (z0, r) = (b.max.z - 5.8, 0.5 * s.cam.tools[&op.tool_id.unwrap()].diameter);
        // Length of the cuts along the rows and across them, over the relief.
        let (sn, cs) = angle.to_radians().sin_cos();
        let (mut along, mut across, mut all, mut worst) = (0.0, 0.0, 0.0, f64::NEG_INFINITY);
        let (mut lo, mut hi) = (glam::DVec3::INFINITY, glam::DVec3::NEG_INFINITY);
        for w in tp.points.windows(2).filter(|w| w[1].motion != MotionType::Rapid) {
            let d = w[1].position - w[0].position;
            if w[1].role == MoveRole::Cut {
                let (u, v, l) = ((d.x * cs + d.y * sn).abs(), (d.y * cs - d.x * sn).abs(), d.truncate().length());
                all += l;
                along += if v < 0.01 * l { l } else { 0.0 };
                across += if u < 0.01 * l { l } else { 0.0 };
                (lo, hi) = (lo.min(w[1].position), hi.max(w[1].position));
            }
            let n = (d.length() / 0.2).ceil().max(1.0) as usize;
            for k in 0..=n {
                let q = w[0].position.lerp(w[1].position, k as f64 / n as f64);
                for i in -10..=10 {
                    let e = 0.098 * r * i as f64;
                    let x = q.x + e - b.min.x;
                    if (0.0..=60.0).contains(&x) && q.y > b.min.y && q.y < b.max.y {
                        worst = worst.max(z0 + grooved_height(x) - (q.z + r - (r * r - e * e).sqrt()));
                    }
                }
            }
        }
        let rapids = tp.points.iter().filter(|p| p.motion == MotionType::Rapid).count();
        eprintln!("{angle} {cross}: {along:.0} along, {across:.0} across of {all:.0} mm, {worst:.3} into the relief, {rapids} rapids, {lo:.1} {hi:.1} in {:.1} {:.1}", b.min, b.max);
        assert!(worst < 0.03, "{angle} {cross}: {worst} into the relief");
        assert!(along > 0.3 * all && (across > 0.3 * all) == cross, "{angle} {cross}: {along} and {across} of {all}");
        for (l, h, bl, bh) in [(lo.x, hi.x, b.min.x, b.max.x), (lo.y, hi.y, b.min.y, b.max.y)] {
            // Up to its edges; beyond them only the way round the outline.
            assert!(l < bl + 0.9 && h > bh - 0.9 && l > bl - 2.0 * r && h < bh + 2.0 * r, "{l} – {h} in {bl} – {bh}");
        }
        assert!(rapids < 40, "{rapids} rapids");
    }
}

/// Height of [`grooved_relief`]: grooves 6 mm apart on one half, flat on the
/// other.
fn grooved_height(x: f64) -> f64 {
    if x < 24.0 { 5.0 + 0.8 * (x * std::f64::consts::TAU / 6.0).cos() } else { 5.8 }
}

/// A relief 60 × 30 with [`grooved_height`], planned with ball mills Ø8, Ø4
/// and Ø2.
fn grooved_relief() -> (tempfile::TempDir, AppState) {
    use glam::DVec3;
    let dir = tempfile::tempdir().unwrap();
    let stl = dir.path().join("rillen.stl");
    // Grooves 6 mm apart on one half, flat on the other.
    let h = |x: f64| if x < 24.0 { 5.0 + 0.8 * (x * std::f64::consts::TAU / 6.0).cos() } else { 5.8 };
    let mut raw = Vec::new();
    for i in 0..240 {
        let (a, b) = (i as f64 * 0.25, (i + 1) as f64 * 0.25);
        let p = |x: f64, y: f64| DVec3::new(x, y, h(x));
        raw.push([p(a, 0.0), p(b, 0.0), p(b, 30.0)]);
        raw.push([p(a, 0.0), p(b, 30.0), p(a, 30.0)]);
    }
    crate::cad::relief::write_binary_stl(&stl, &crate::cad::stl::weld(&raw)).unwrap();
    let step = crate::cad::relief::step_path(&stl, crate::cad::stl::StlUnit::Mm);
    crate::cad::relief::stl_to_relief(&stl, &step, crate::cad::stl::StlUnit::Mm).unwrap();
    let mut s = headless_state();
    // Ball mills Ø8, Ø4 and Ø2.
    let mut ball = s.cam.tool_library.tools.iter().find(|t| t.kind == crate::cam::tool::ToolKind::BallMill).expect("a ball mill").clone();
    s.cam.tool_library.tools.retain(|t| t.kind != crate::cam::tool::ToolKind::BallMill);
    for (n, d) in [(901, 8.0), (902, 4.0), (903, 2.0)] {
        (ball.number, ball.diameter, ball.corner_radius, ball.flute_length) = (n, d, 0.5 * d, 10.0);
        ball.name = format!("Kugel {d}");
        s.cam.tool_library.tools.push(ball.clone());
    }
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import(&step, 0.2).unwrap();
    s.apply_import(doc, scene, None);
    commands::create_stock_from_spec(&mut s).unwrap();
    assert_eq!(run(&mut s, "plan.auto").0, Dispatch::Ran);
    (dir, s)
}

/// The rest finishing of [`grooved_relief`] with a pointed tool (accepted
/// 2026-12-27): it gets a path, rows by its tip; nowhere does the cone reach
/// into the relief, and it comes down into the grooves.
fn a_pointed_rest_finishing(tool: crate::cam::tool::CuttingToolSpec) {
    use crate::cam::toolpath::MoveRole;
    let (_dir, mut s) = grooved_relief();
    let id = s.cam_engine.operations.iter().find(|o| o.rest_finish).expect("a rest finishing").id;
    s.cam.tools.insert(tool.id, tool.clone());
    let (machine, material) = (s.cam.tool_library.machine.clone(), s.cam.library_material);
    crate::cam::cutting_data::change_tool(s.cam_engine.operation_mut(id).unwrap(), &tool, &machine, material);
    let so = s.cam_engine.operation(id).unwrap().stepover;
    assert!(so <= 0.3 + 1e-9, "rows {so} apart");
    assert_eq!(run(&mut s, "plan.toolpaths").0, Dispatch::Ran);
    let op = s.cam_engine.operation(id).unwrap();
    assert_ne!(op.feasibility, crate::cam::FeasibilityStatus::Infeasible, "{:?}", op.strategy_notes);
    let tp = op.toolpath_id.and_then(|t| s.cam.toolpaths.get(&t)).unwrap_or_else(|| panic!("{:?}", op.strategy_notes));
    let b = s.cam_engine.features.iter().find(|f| f.id == op.feature_id).unwrap().bounds.unwrap();
    let (x0, z0) = (b.min.x, b.max.z - 5.8);
    let cone = crate::cam::heightfield::RemovalProfile::from_tool(&tool).cone_shape().unwrap();
    let r = 0.5 * tool.diameter;
    let (mut worst, mut deepest, mut n) = (0.0_f64, f64::INFINITY, 0);
    for w in tp.points.windows(2) {
        let steps = (w[0].position.distance(w[1].position) / 0.05).ceil().clamp(1.0, 400.0) as usize;
        for k in 0..=steps {
            let q = w[0].position.lerp(w[1].position, k as f64 / steps as f64);
            for i in -40..=40 {
                let d = r * i as f64 / 40.0;
                let x = q.x + d - x0;
                if (0.0..=60.0).contains(&x) {
                    worst = worst.max(z0 + grooved_height(x) - (q.z + cone.height_at(d.abs())));
                }
            }
        }
        if w[1].role == MoveRole::Cut {
            n += 1;
            deepest = deepest.min(w[1].position.z - z0);
        }
    }
    eprintln!("{}: {n} cuts, {worst:.3} into the relief, down to {deepest:.3}", tool.name);
    assert!(n > 100 && worst < 0.03, "{n} cuts, {worst} into the relief");
    // As deep as its tip fits between the flanks, and a cell of the map.
    assert!(deepest < grooved_height(3.0 + cone.tip_r) + 0.1, "only down to {deepest}");
}

/// 2026-12-27: a tool chosen by hand gets its path: the engraving point in
/// the finishing of the whole relief too. The Auto-Plan takes ball mills.
#[test]
fn an_engraving_point_chosen_by_hand_finishes_the_whole_relief() {
    use crate::cam::tool::{CuttingToolSpec, ToolKind};
    let (_dir, mut s) = grooved_relief();
    let fin: Vec<_> = s.cam_engine.operations.iter().filter(|o| o.kind == crate::cam::OperationKind::ThreeDFinishing).map(|o| (o.id, o.rest_finish, s.cam.tools[&o.tool_id.unwrap()].kind)).collect();
    assert!(fin.iter().all(|f| f.2 == ToolKind::BallMill), "{fin:?}");
    let id = fin.iter().find(|f| !f.1).unwrap().0;
    let tool = CuttingToolSpec {
        kind: ToolKind::ChamferMill,
        tip_angle_deg: Some(60.0),
        tip_diameter: 0.2,
        flute_length: 2.0,
        ..CuttingToolSpec::end_mill(crate::scene::object_id::ToolId(9001), "60°", 3.175)
    };
    s.cam.tools.insert(tool.id, tool.clone());
    let (machine, material) = (s.cam.tool_library.machine.clone(), s.cam.library_material);
    crate::cam::cutting_data::change_tool(s.cam_engine.operation_mut(id).unwrap(), &tool, &machine, material);
    assert_eq!(run(&mut s, "plan.toolpaths").0, Dispatch::Ran);
    let op = s.cam_engine.operation(id).unwrap();
    assert!(op.toolpath_id.is_some(), "{:?}", op.strategy_notes);
}

#[test]
fn an_engraving_point_finishes_a_relief() {
    a_pointed_rest_finishing(crate::cam::tool::CuttingToolSpec {
        kind: crate::cam::tool::ToolKind::ChamferMill,
        tip_angle_deg: Some(20.0),
        tip_diameter: 0.1,
        flute_length: 8.5,
        ..crate::cam::tool::CuttingToolSpec::end_mill(crate::scene::object_id::ToolId(9001), "20°", 3.175)
    });
}

#[test]
fn a_taper_mill_finishes_a_relief() {
    a_pointed_rest_finishing(crate::cam::tool::CuttingToolSpec {
        kind: crate::cam::tool::ToolKind::TaperMill,
        tip_angle_deg: Some(5.0),
        corner_radius: 0.25,
        flute_length: 15.0,
        ..crate::cam::tool::CuttingToolSpec::end_mill(crate::scene::object_id::ToolId(9001), "5° R0,25", 3.175)
    });
}

/// 2026-12-27: a tool that does not suit the finishing says so, and a rest
/// finishing without a rest too (both read „keine Punkte erzeugt“).
#[test]
fn a_relief_finishing_says_why_there_is_no_path() {
    use crate::cam::tool::{CuttingToolSpec, ToolKind};
    let (_dir, mut s) = grooved_relief();
    let rest = s.cam_engine.operations.iter().find(|o| o.rest_finish).expect("a rest finishing").clone();
    let notes = |s: &mut AppState| {
        assert_eq!(run(s, "plan.toolpaths").0, Dispatch::Ran);
        let o = s.cam_engine.operation(rest.id).unwrap();
        assert!(o.toolpath_id.is_none(), "{:?}", o.strategy_notes);
        o.strategy_notes.join("\n")
    };
    // A chamfer mill without an angle in the table.
    let id = crate::scene::object_id::ToolId(9001);
    s.cam.tools.insert(id, CuttingToolSpec { kind: ToolKind::ChamferMill, tip_angle_deg: None, ..CuttingToolSpec::end_mill(id, "Ohne Winkel", 3.0) });
    s.cam_engine.operation_mut(rest.id).unwrap().tool_id = Some(id);
    let n = notes(&mut s);
    assert!(n.contains("Winkel der Spitze fehlt"), "{n}");
    // The large ball once more finds nothing that the one before left.
    let first = s.cam_engine.operations.iter().find(|o| o.kind == rest.kind && !o.rest_finish).unwrap().tool_id;
    s.cam_engine.operation_mut(rest.id).unwrap().tool_id = first;
    let n = notes(&mut s);
    assert!(n.contains("Nichts mehr zu schlichten"), "{n}");
}

/// 2026-12-16: beside a relief that does not fill its box the finishing
/// stays on the ground the roughing left (it dipped to the lowest point at
/// each row end, a hole each); over a base plate the ground is cut flat to
/// the lowest point. The comparison colours measure against the mesh: no
/// gouge (against the box everything below its top was red).
#[test]
fn the_ground_beside_a_relief_stays_even() {
    use crate::cam::OperationKind as K;
    use glam::DVec3;
    let dir = tempfile::tempdir().unwrap();
    let stl = dir.path().join("scheibe.stl");
    // A round cap, radius 20, 2 mm high at its rim, 6 in the middle.
    let p = |r: f64, k: usize| {
        let a = k as f64 * std::f64::consts::TAU / 72.0;
        DVec3::new(r * a.cos(), r * a.sin(), 6.0 - r * r / 100.0)
    };
    let mut raw = Vec::new();
    for i in 0..40 {
        for k in 0..72 {
            let (r0, r1) = (i as f64 * 0.5, (i + 1) as f64 * 0.5);
            raw.push([p(r0, k), p(r1, k), p(r1, k + 1)]);
            if i > 0 {
                raw.push([p(r0, k), p(r1, k + 1), p(r0, k + 1)]);
            }
        }
    }
    crate::cad::relief::write_binary_stl(&stl, &crate::cad::stl::weld(&raw)).unwrap();
    let step = crate::cad::relief::step_path(&stl, crate::cad::stl::StlUnit::Mm);
    crate::cad::relief::stl_to_relief(&stl, &step, crate::cad::stl::StlUnit::Mm).unwrap();
    for base in [0.0, 5.0] {
        let mut s = headless_state();
        s.stock_spec.z_neg = base;
        let (doc, scene) = StepImporter::new(OcctKernel::new()).import(&step, 0.2).unwrap();
        s.apply_import(doc, scene, None);
        commands::create_stock_from_spec(&mut s).unwrap();
        assert_eq!(run(&mut s, "plan.auto").0, Dispatch::Ran);
        assert_eq!(run(&mut s, "plan.toolpaths").0, Dispatch::Ran);
        let b = s.cam_engine.features[0].bounds.unwrap();
        let (c, floor) = (b.center(), b.min.z);
        let lowest = |kind: K| {
            s.cam_engine
                .operations
                .iter()
                .filter(|o| o.kind == kind)
                .flat_map(|o| &s.cam.toolpaths.get(&o.toolpath_id.unwrap_or_else(|| panic!("{}: {:?}", o.name, o.strategy_notes))).unwrap().points)
                .filter(|q| (q.position - c).truncate().length() > 20.5)
                .map(|q| q.position.z - floor)
                .fold(f64::INFINITY, f64::min)
        };
        let (rough, fin) = (lowest(K::ThreeDRoughing), lowest(K::ThreeDFinishing));
        let ground = if base > 0.0 { 0.0 } else { 0.5 };
        assert!((rough - ground).abs() < 0.02, "base {base}: roughed to {rough}");
        assert!((fin - ground).abs() < 0.05, "base {base}: finished to {fin}");
        // As shown at the end of the simulation.
        s.cam.rest_compare_colors = true;
        s.cam.show_remaining_mesh = true;
        let last = s.cam.toolpaths_for_playback(&s.cam_engine).last().unwrap().0;
        s.select_toolpath_gui(last);
        s.cam.playback.progress = 1.0;
        s.cam.playback.playing = false;
        let _ = s.cam.sync_heightfield(&mut s.scene);
        let _ = s.cam.push_remaining_mesh(&mut s.scene);
        let colours = &s.scene.mesh_colors[&s.cam.remaining_mesh_id_public().unwrap()];
        let of = |k: u8| colours.iter().filter(|x| **x == crate::cam::rest_dexel_mesh::class_color(k)).count();
        use crate::cam::rest_dexel_mesh::class;
        let (red, done) = (of(class::GOUGE), of(class::DONE));
        assert!(red * 100 < colours.len() && done > 0, "base {base}: {red} red, {done} done of {}", colours.len());
    }
}

/// The gallery with stock, its feature of `kind` (name part) marked.
fn gallery_with_marked(kind: crate::cam::feature::FeatureKind, name: &str) -> (AppState, crate::scene::object_id::FeatureId) {
    let mut s = headless_state();
    load_gallery(&mut s);
    assert_eq!(run(&mut s, "feature.recognize").0, Dispatch::Ran);
    commands::create_stock_from_spec(&mut s).unwrap();
    let f = s.cam_engine.features.iter().find(|f| f.kind == kind && f.name.contains(name)).unwrap().id;
    s.cam_engine.select_feature_only(f);
    (s, f)
}

/// 2026-12-16: the 3D finishing tile takes a ball mill as the Auto-Plan does
/// (it made an operation without a tool, so never a path); without one in
/// the table it refuses and says which.
#[test]
fn the_3d_finishing_tile_takes_a_ball() {
    use crate::cam::OperationKind as K;
    let (mut s, f) = gallery_with_marked(crate::cam::feature::FeatureKind::Boss, "");
    run(&mut s, "strat.3d");
    let op = s.cam_engine.operations.iter().find(|o| o.feature_id == f && o.kind == K::ThreeDFinishing).expect("planned").clone();
    assert_eq!(s.cam.tools[&op.tool_id.expect("a tool")].kind, crate::cam::tool::ToolKind::BallMill);
    assert!(op.feed_rate > 0.0 && op.spindle_rpm > 0.0);
    let (mut s, _) = gallery_with_marked(crate::cam::feature::FeatureKind::Boss, "");
    s.cam.tool_library.tools.retain(|t| t.kind != crate::cam::tool::ToolKind::BallMill);
    run(&mut s, "strat.3d");
    assert!(s.cam_engine.operations.is_empty(), "{}", s.status);
    assert!(s.status.contains("Kugel"), "{}", s.status);
}

/// 2026-12-16: the contour of a boss in a pocket runs between the boss and
/// the pocket's wall (the faces round the pocket blocked all of it), with a
/// cutter that fits there; nothing of the part is cut.
#[test]
fn a_boss_in_a_pocket_gets_its_contour() {
    use crate::cam::OperationKind as K;
    let (mut s, f) = gallery_with_marked(crate::cam::feature::FeatureKind::Boss, "16.0");
    let (_, gap) = crate::cam::validation::pocket_around_boss(s.cam_engine.feature(f).unwrap(), &s.cam_engine.features).expect("in a pocket");
    assert!((gap - 12.0).abs() < 0.1, "{gap}");
    run(&mut s, "strat.contour");
    run(&mut s, "plan.toolpaths");
    let op = s.cam_engine.operations.iter().find(|o| o.feature_id == f && o.kind == K::ContourMilling).expect("planned");
    assert!(s.cam.tools[&op.tool_id.unwrap()].diameter < gap, "{:?}", op.strategy_notes);
    assert!(op.toolpath_id.is_some(), "{:?}", op.strategy_notes);
    // Only cutters too thick for the room: that is the reason given.
    let (mut s, _) = gallery_with_marked(crate::cam::feature::FeatureKind::Boss, "16.0");
    s.cam.tool_library.tools.retain(|t| t.diameter >= 12.0);
    run(&mut s, "strat.contour");
    assert!(s.status.contains("Taschenwand"), "{}", s.status);
}

/// 2026-12-16: a chamfer on a contour 25 mm high goes 1 mm deep: the tool
/// need not reach down the contour.
#[test]
fn a_high_contour_can_be_chamfered() {
    use crate::cam::OperationKind as K;
    let (mut s, f) = gallery_with_marked(crate::cam::feature::FeatureKind::Contour, "140");
    let mut t = s.cam.tool_library.tools.iter().find(|t| t.diameter == 6.0).unwrap().clone();
    (t.number, t.name, t.kind, t.tip_angle_deg, t.flute_length, t.stickout) =
        (77, "Fase".into(), crate::cam::tool::ToolKind::ChamferMill, 90.0, 8.0, 23.0);
    s.cam.tool_library.tools.push(t);
    run(&mut s, "plan.auto");
    s.cam_engine.select_feature_only(f);
    run(&mut s, "strat.chamfer");
    run(&mut s, "plan.toolpaths");
    let op = s.cam_engine.operations.iter().find(|o| o.kind == K::Chamfering).expect("planned");
    assert_ne!(op.feasibility, crate::cam::FeasibilityStatus::Infeasible, "{:?}", op.strategy_notes);
    assert!(op.toolpath_id.is_some(), "{:?}", op.strategy_notes);
}

/// 2026-12-16: a face no cutter fits on (islands) says so; it stayed without
/// a tool and without a word.
#[test]
fn a_face_without_a_cutter_says_why() {
    let mut s = headless_state();
    // Round the rim in the big pocket there are 8 mm to the wall.
    s.cam.tool_library.tools.retain(|t| t.diameter >= 10.0);
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import(Path::new("testdata/tasche_2.step"), 0.2).unwrap();
    s.apply_import(doc, scene, None);
    commands::create_stock_from_spec(&mut s).unwrap();
    let faces: Vec<_> = s
        .cam_engine
        .features
        .iter()
        .filter(|f| f.kind == crate::cam::feature::FeatureKind::PlanarFace && f.orientation.z > 0.9)
        .map(|f| f.id)
        .collect();
    let mut without = 0;
    for tile in ["strat.face", "strat.stock", "strat.adaptive"] {
        for f in &faces {
            s.cam_engine.clear_plan();
            s.cam_engine.select_feature_only(*f);
            run(&mut s, tile);
            for op in s.cam_engine.operations.iter().filter(|o| o.tool_id.is_none()) {
                without += 1;
                assert!(op.strategy_notes.iter().any(|n| n.contains("Kein Fräser")), "{tile} {:?}", op.strategy_notes);
            }
        }
    }
    assert!(without >= 3, "{without}");
}

/// 2026-12-16: an inner contour is chamfered at the top of its opening from
/// inside (it lies on the floor and was taken for an outer contour), and the
/// Ø14 counterbore too (its mesh chords counted as part).
#[test]
fn openings_are_chamfered_at_their_top_from_inside() {
    use crate::cam::OperationKind as K;
    for (part, feature) in [("testdata/Milling-test.step", "Innenkontur"), (GALLERY, "Senkstufe Ø14.0")] {
        let mut s = headless_state();
        let (doc, scene) = StepImporter::new(OcctKernel::new()).import(Path::new(part), 0.2).unwrap();
        s.apply_import(doc, scene, None);
        commands::create_stock_from_spec(&mut s).unwrap();
        // The slim one: Ø3.175, 2 mm flute.
        let t: crate::cam::tool_library::LibraryTool = serde_json::from_value(serde_json::json!({
            "number": 84, "name": "Gravierstichel D3.175 90°", "kind": "chamfer_mill", "diameter": 3.175, "tip_diameter": 0.2,
            "flutes": 1, "flute_length": 2.0, "overall_length": 38.0, "tip_angle_deg": 90.0
        }))
        .unwrap();
        s.cam.tool_library.tools.push(t);
        s.cam.sync_tools_from_library(&mut s.scene).unwrap();
        run(&mut s, "plan.auto");
        let f = s.cam_engine.features.iter().find(|f| f.name.starts_with(feature)).unwrap().clone();
        s.cam_engine.select_feature_only(f.id);
        run(&mut s, "strat.chamfer");
        run(&mut s, "plan.toolpaths");
        let op = s.cam_engine.operations.iter().find(|o| o.kind == K::Chamfering).expect("planned").clone();
        let c = s.cam_engine.feature(op.feature_id).unwrap();
        assert!(!c.chamfer.unwrap().part_inside, "{part}");
        assert!(c.boundary_polyline.iter().all(|p| (p.z - 25.0).abs() < 1e-6), "{part}: at the top");
        assert!(op.toolpath_id.is_some(), "{part}: {:?}", op.strategy_notes);
        assert!(!op.strategy_notes.iter().any(|n| n.starts_with(crate::i18n::tr(crate::cam::session::CHAMFER_NOT_FREE_NOTE))), "{part}: {:?}", op.strategy_notes);
    }
}

/// 2026-12-16: the floor of a blind hole is made with the hole: the auto plan
/// leaves it out (every plan had a failed facing there), a tile says why.
#[test]
fn the_floor_of_a_hole_is_not_faced() {
    let load = || {
        let mut s = headless_state();
        let (doc, scene) = StepImporter::new(OcctKernel::new()).import(Path::new("testdata/Milling-test.step"), 0.2).unwrap();
        s.apply_import(doc, scene, None);
        commands::create_stock_from_spec(&mut s).unwrap();
        let floor = s.cam_engine.features.iter().find(|f| f.name.ends_with("F7")).unwrap().id;
        (s, floor)
    };
    let (mut s, floor) = load();
    run(&mut s, "plan.auto");
    run(&mut s, "plan.toolpaths");
    assert!(s.cam_engine.operations.len() >= 3);
    for o in &s.cam_engine.operations {
        assert!(o.feature_id != floor && o.toolpath_id.is_some(), "{}: {:?}", o.name, o.strategy_notes);
    }
    for cmd in ["strat.adaptive", "strat.stock", "strat.face"] {
        let (mut s, floor) = load();
        s.cam_engine.select_feature_only(floor);
        run(&mut s, cmd);
        assert!(s.cam_engine.operations.is_empty(), "{cmd}");
        assert!(s.status.contains("Boden von") && s.status.contains("Ø25"), "{cmd}: {}", s.status);
    }
}

/// 2026-12-16: the rim standing in tasche_2's big pocket, lower than the
/// pocket's wall, is cleared and faced: only what stands in the pocket is in
/// the way, the cutter fits between rim and wall, the holder stays clear.
#[test]
fn a_face_standing_in_a_pocket_is_cleared() {
    for (cmd, stickout) in [("strat.adaptive", 45.0), ("strat.stock", 45.0), ("strat.face", 45.0), ("strat.face", 30.0)] {
        let mut s = headless_state();
        s.cam.tool_library.default_holder = "Spindel ER20 (Spannmutter)".into();
        for t in &mut s.cam.tool_library.tools {
            t.stickout = stickout;
            t.overall_length = t.overall_length.max(stickout + 30.0);
        }
        let (doc, scene) = StepImporter::new(OcctKernel::new()).import(Path::new("testdata/tasche_2.step"), 0.2).unwrap();
        s.apply_import(doc, scene, None);
        commands::create_stock_from_spec(&mut s).unwrap();
        let f = s.cam_engine.features.iter().find(|f| f.name.ends_with("F21")).unwrap().clone();
        let (pocket, gap) = crate::cam::validation::pocket_around_face(&f, glam::DVec3::Z, &s.cam_engine.features).expect("in the pocket");
        assert!(pocket.name.contains("F10") && (gap - 8.1).abs() < 0.1, "{} {gap}", pocket.name);
        s.cam_engine.select_feature_only(f.id);
        run(&mut s, cmd);
        run(&mut s, "plan.toolpaths");
        let op = s.cam_engine.operations.iter().find(|o| o.feature_id == f.id).expect("planned");
        let tool = &s.cam.tools[&op.tool_id.expect("a cutter fits")];
        assert!(tool.diameter < gap);
        let Some(path) = op.toolpath_id else {
            // 40 mm down with 30 mm out of the holder.
            assert!(stickout < 40.0 && op.strategy_notes.iter().any(|n| n.contains("stehendem Material")), "{cmd}: {:?}", op.strategy_notes);
            continue;
        };
        assert!(stickout > 40.0, "too short a tool is refused");
        let r = s.cam.check_path_against_rest(Some(&s.cam_engine), &s.cam.toolpaths[&path], tool, op.approach).unwrap();
        assert_eq!(r.verdict, crate::cam::collision::CollisionVerdict::Clear, "{cmd}: {:?}", r.hits.first());
    }
}

/// Operation window: the strategy list holds what the feature can be planned
/// with; another strategy is planned as its tile does it and replaces the
/// operation, a refused one leaves the plan as it was.
#[test]
fn op_dialog_switches_the_strategy_as_the_tile_plans_it() {
    use crate::cam::feature::FeatureKind;
    use crate::cam::OperationKind as K;
    let mut s = headless_state();
    load_gallery(&mut s);
    assert_eq!(run(&mut s, "feature.recognize").0, Dispatch::Ran);
    assert_eq!(run(&mut s, "stock.from_model").0, Dispatch::Ran);
    assert_eq!(run(&mut s, "plan.auto").0, Dispatch::Ran);
    let pocket = |s: &AppState| {
        s.cam_engine
            .operations
            .iter()
            .find(|o| o.kind == K::PocketMilling && s.cam_engine.feature(o.feature_id).is_some_and(|f| f.kind == FeatureKind::Pocket))
            .cloned()
            .expect("pocket operation")
    };
    let kinds = crate::cam::planning::automatic_planner::switchable_kinds(FeatureKind::Pocket);
    assert!(kinds.contains(&K::PocketMilling) && kinds.contains(&K::ThreeDRoughing), "{kinds:?}");
    assert!(!kinds.contains(&K::Drilling) && !kinds.contains(&K::FaceMilling), "{kinds:?}");
    let hole = crate::cam::planning::automatic_planner::switchable_kinds(FeatureKind::Hole);
    for k in [K::Drilling, K::Reaming, K::Tapping, K::ThreadMilling] {
        assert!(hole.contains(&k), "{k:?} for a hole");
    }

    // Refused (a pocket cannot be drilled): the plan stays as it was.
    let old = pocket(&s);
    let ops_before = s.cam_engine.operations.len();
    s.open_op_dialog(old.id);
    s.op_dialog.as_mut().unwrap().draft.kind = K::Drilling;
    assert!(!s.apply_op_dialog());
    assert_eq!(s.cam_engine.operations.len(), ops_before);
    assert_eq!(s.cam_engine.operation(old.id).map(|o| o.kind), Some(K::PocketMilling));
    assert_eq!(s.op_dialog.as_ref().unwrap().draft.kind, K::PocketMilling, "dialog back on the old strategy");
    s.close_op_dialog(false);

    // 3D roughing instead: a new operation with its own tool, the old one gone.
    s.open_op_dialog(old.id);
    crate::app::op_dialog::set_draft_kind(&mut s.op_dialog.as_mut().unwrap().draft, K::ThreeDRoughing);
    assert!(s.apply_op_dialog(), "{}", s.status);
    assert!(s.cam_engine.operation(old.id).is_none(), "old operation replaced");
    let dlg = s.op_dialog.as_ref().expect("dialog on the new operation");
    let new = s.cam_engine.operation(dlg.op_id).unwrap();
    assert_eq!(new.kind, K::ThreeDRoughing);
    assert_eq!(new.feature_id, old.feature_id);
    assert!(new.tool_id.is_some());
    assert!(!s.op_dialog_dirty());
}

/// Browser „Bahnen erzeugen“: only the chosen operation gets a path; those
/// before it keep theirs (or stay without), outdated ones after it stay
/// outdated.
#[test]
fn browser_makes_the_path_of_one_operation_only() {
    let mut s = headless_state();
    load_gallery(&mut s);
    assert_eq!(run(&mut s, "feature.recognize").0, Dispatch::Ran);
    assert_eq!(run(&mut s, "stock.from_model").0, Dispatch::Ran);
    assert_eq!(run(&mut s, "plan.auto").0, Dispatch::Ran);
    // First all paths, to know which operations get one.
    assert_eq!(run(&mut s, "plan.toolpaths").0, Dispatch::Ran);
    let order = s.cam_engine.operation_order.clone();
    let (pos, id) = order
        .iter()
        .enumerate()
        .skip(order.len() / 2)
        .find(|(_, id)| s.cam_engine.operation(**id).unwrap().toolpath_id.is_some())
        .map(|(i, id)| (i, *id))
        .expect("op with path");
    let had: Vec<_> = order.iter().filter(|o| s.cam_engine.operation(**o).unwrap().toolpath_id.is_some()).copied().collect();
    let path_count = |s: &AppState| s.cam_engine.operations.iter().filter(|o| o.toolpath_id.is_some()).count();

    // From scratch: no paths at all, then only this one.
    for oid in &order {
        s.invalidate_path(*oid);
    }
    assert_eq!(path_count(&s), 0);
    crate::app::commands::request_toolpaths(&mut s, Some(id));
    assert!(s.cam_engine.operation(id).unwrap().toolpath_id.is_some(), "{}", s.status);
    assert_eq!(path_count(&s), 1, "only the chosen operation: {}", s.status);
    assert_eq!(s.cam.toolpaths.len(), 1);
    assert!(!s.cam.outdated_ops.contains(&id));
    for oid in had.iter().filter(|o| **o != id) {
        assert!(s.cam.outdated_ops.contains(oid), "others stay outdated");
    }

    // With the paths before it: they stay, later outdated ones stay outdated.
    assert_eq!(run(&mut s, "plan.toolpaths").0, Dispatch::Ran);
    let with_path: Vec<_> = order.iter().filter(|o| s.cam_engine.operation(**o).unwrap().toolpath_id.is_some()).copied().collect();
    for oid in &order[pos..] {
        s.invalidate_path(*oid);
    }
    crate::app::commands::request_toolpaths(&mut s, Some(id));
    for oid in &order[..pos] {
        let has = s.cam_engine.operation(*oid).unwrap().toolpath_id.is_some();
        assert_eq!(has, with_path.contains(oid), "earlier paths kept");
    }
    assert!(s.cam_engine.operation(id).unwrap().toolpath_id.is_some());
    for oid in &order[pos + 1..] {
        assert!(s.cam_engine.operation(*oid).unwrap().toolpath_id.is_none(), "later ones not computed");
        if with_path.contains(oid) {
            assert!(s.cam.outdated_ops.contains(oid), "later ones stay outdated");
        }
    }
    assert!(s.cam_engine.operations.iter().all(|o| o.enabled || !order.contains(&o.id)), "enabled restored");
}

/// „Abbrechen“ while the paths are computed: the run stops soon (also inside
/// an operation), the paths made stay linked, nothing dangles; a new run
/// makes all of them again.
#[test]
fn cancelling_the_paths_keeps_a_consistent_plan() {
    let mut s = headless_state();
    load_gallery(&mut s);
    assert_eq!(run(&mut s, "feature.recognize").0, Dispatch::Ran);
    assert_eq!(run(&mut s, "stock.from_model").0, Dispatch::Ran);
    assert_eq!(run(&mut s, "plan.auto").0, Dispatch::Ran);
    let t0 = std::time::Instant::now();
    assert_eq!(run(&mut s, "plan.toolpaths").0, Dispatch::Ran);
    let full_secs = t0.elapsed().as_secs_f64();
    let all = s.cam_engine.operations.iter().filter(|o| o.toolpath_id.is_some()).count();
    assert!(all > 3);
    let had: Vec<_> = s.cam_engine.operations.iter().filter(|o| o.toolpath_id.is_some()).map(|o| o.id).collect();

    // Cleaning up carves the rest material again: not cancelled itself
    // (failed now and then, when a path was there to carve, 2026-12-26).
    let last = *had.last().unwrap();
    s.select_operation_gui(last);
    s.cam.forget_kept_rest();
    let removed = s.cam.rest3d.take().unwrap().removed_volume_mm3();
    assert!(removed > 0.0);
    s.cam.clean_up_cancelled(&mut s.cam_engine, &mut s.scene);
    assert_eq!(s.cam.rest3d.as_ref().unwrap().removed_volume_mm3(), removed);

    // As in the application, the material follows in the background.
    s.cam.background_rest = true;
    let progress = std::sync::Arc::new(crate::cam::session::GenProgress::default());
    s.cam.gen_progress = Some(std::sync::Arc::clone(&progress));
    let flag = std::sync::Arc::clone(&progress.cancel);
    let wait = std::time::Duration::from_secs_f64((full_secs * 0.3).max(0.05));
    let setter = std::thread::spawn(move || {
        std::thread::sleep(wait);
        flag.store(true, std::sync::atomic::Ordering::Relaxed);
        std::time::Instant::now()
    });
    let msg = s.cam.generate_planned_toolpaths_ex(&mut s.cam_engine, &mut s.scene, s.document.as_ref()).expect("cancel is no error");
    let done = std::time::Instant::now();
    let asked = setter.join().unwrap();
    s.cam.gen_progress = None;
    let made = s.cam_engine.operations.iter().filter(|o| o.toolpath_id.is_some()).count();
    assert!(made < all, "stopped early: {made} of {all} · {msg}");
    let took = done.saturating_duration_since(asked).as_secs_f64();
    eprintln!("whole run {full_secs:.2} s, stopped {took:.2} s after it was asked to");
    assert!(took < 1.0, "stopped {took:.2} s after it was asked to");
    // Consistent: every link has its path, every path its operation.
    for o in &s.cam_engine.operations {
        if let Some(t) = o.toolpath_id {
            assert!(s.cam.toolpaths.contains_key(&t), "{} links a missing path", o.name);
        }
    }
    assert_eq!(s.cam.toolpaths.len(), made, "no loose paths");
    for o in s.cam_engine.operations.iter().filter(|o| had.contains(&o.id) && o.toolpath_id.is_none()) {
        assert!(s.cam.outdated_ops.contains(&o.id), "{} neither path nor outdated", o.name);
    }
    // A new run makes all again.
    assert_eq!(run(&mut s, "plan.toolpaths").0, Dispatch::Ran);
    assert_eq!(s.cam_engine.operations.iter().filter(|o| o.toolpath_id.is_some()).count(), all);
}

/// Stufenfräsen: the slanted face of the gallery (28° to the spindle, the
/// machine cannot tilt) in horizontal steps a stepdown apart, each up to the
/// face and never into it; Stock-Räumen on it becomes Stufenfräsen.
#[test]
fn slanted_face_is_milled_in_steps() {
    use crate::cam::OperationKind as K;
    let face_of = |s: &AppState| {
        s.cam_engine
            .features
            .iter()
            .find(|f| f.kind == crate::cam::feature::FeatureKind::PlanarFace && (f.dimensions.primary - 22.7).abs() < 0.2)
            .cloned()
            .expect("slanted face")
    };
    assert!(crate::cam::planning::automatic_planner::switchable_kinds(crate::cam::feature::FeatureKind::PlanarFace).contains(&K::StepMilling));
    for cmd in ["strat.steps", "strat.stock"] {
        let mut s = headless_state();
        load_gallery(&mut s);
        assert_eq!(run(&mut s, "feature.recognize").0, Dispatch::Ran);
        assert_eq!(run(&mut s, "stock.from_model").0, Dispatch::Ran);
        let face = face_of(&s);
        s.cam_engine.select_feature_only(face.id);
        assert_eq!(run(&mut s, cmd).0, Dispatch::Ran);
        // The steps, and after them (from the auto-plan's stairs rule) at
        // most a 3D finishing of the face.
        let ops: Vec<_> = s.cam_engine.operations.iter().filter(|o| o.feature_id == face.id && o.kind != K::ThreeDFinishing).cloned().collect();
        assert_eq!(ops.len(), 1, "{cmd}: {}", s.status);
        let op = &ops[0];
        assert_eq!(op.kind, K::StepMilling, "{cmd}: {}", s.status);
        assert!(op.approach.z > 0.999, "vertical spindle");
        assert_eq!(op.floor_allowance, 0.0);
        assert_ne!(op.feasibility, crate::cam::FeasibilityStatus::Limited, "{:?}", op.strategy_notes);
        assert!(s.cam_engine.machine_findings.iter().all(|f| f.feature_id != face.id), "no refusal left");
        assert_eq!(run(&mut s, "plan.toolpaths").0, Dispatch::Ran);
        let op = s.cam_engine.operation(op.id).unwrap();
        let tp = s.cam.toolpaths.get(&op.toolpath_id.expect("path")).unwrap();
        let r = s.cam.tools[&op.tool_id.unwrap()].diameter * 0.5;
        // The face: z = z_hi at its high edge, falling along the normal's
        // horizontal part. Over its width no tool flank may reach below it.
        let n = face.orientation.normalize();
        let horiz = glam::DVec3::new(n.x, n.y, 0.0).normalize();
        let b = face.bounds.unwrap();
        let below_face = |p: glam::DVec3| {
            // Lowest face height under the cutter disc at p (the face is a plane).
            let edge = p - horiz * r;
            let z_face = face.position.z - (edge - face.position).dot(horiz) * n.dot(horiz) / n.z;
            let over = (b.min.y - 0.01..=b.max.y + 0.01).contains(&p.y) && (b.min.x - r..=b.max.x + r).contains(&p.x);
            over && z_face <= b.max.z && p.z < z_face - 0.05
        };
        let feeds: Vec<_> = tp.points.iter().filter(|p| p.motion == crate::cam::toolpath::MotionType::Feed).map(|p| p.position).collect();
        assert!(!feeds.is_empty());
        let bad: Vec<_> = feeds.iter().filter(|p| below_face(**p)).collect();
        assert!(bad.is_empty(), "{cmd}: into the face at {:?}", bad.first());
        // Steps a stepdown (1 mm) apart down to the face's low edge.
        let mut levels: Vec<i64> = feeds.iter().map(|p| (p.z * 100.0).round() as i64).collect();
        levels.sort();
        levels.dedup();
        assert!(levels.iter().any(|z| (*z as f64 / 100.0 - b.min.z).abs() < 0.05), "down to the low edge: {levels:?}");
        assert!(levels.contains(&2200) && levels.contains(&2100), "{levels:?}");
    }
}

/// Stufenfräsen keeps to its face as Stock-Räumen does: the allowance on the
/// sides and on top of the part beside the face stays (2026-12-24).
#[test]
fn step_milling_leaves_the_allowance_of_its_neighbours() {
    use crate::cam::toolpath::MotionType;
    let path_with = |sides: f64, top: f64| {
        let mut s = headless_state();
        load_gallery(&mut s);
        assert_eq!(run(&mut s, "feature.recognize").0, Dispatch::Ran);
        let spec = &mut s.stock_spec;
        (spec.x_neg, spec.x_pos, spec.y_neg, spec.y_pos, spec.z_neg, spec.z_pos) = (sides, sides, sides, sides, 0.0, top);
        crate::app::commands::create_stock_from_spec(&mut s).unwrap();
        let face = s
            .cam_engine
            .features
            .iter()
            .find(|f| f.kind == crate::cam::feature::FeatureKind::PlanarFace && (f.dimensions.primary - 22.7).abs() < 0.2)
            .cloned()
            .expect("slanted face");
        s.cam_engine.select_feature_only(face.id);
        assert_eq!(run(&mut s, "strat.steps").0, Dispatch::Ran);
        assert_eq!(run(&mut s, "plan.toolpaths").0, Dispatch::Ran);
        let op = s.cam_engine.operations.iter().find(|o| o.kind == crate::cam::OperationKind::StepMilling).unwrap();
        let r = s.cam.tools[&op.tool_id.unwrap()].diameter * 0.5;
        let tp = op.toolpath_id.and_then(|t| s.cam.toolpaths.get(&t)).expect("path");
        let feeds: Vec<_> = tp
            .points
            .windows(2)
            .filter(|w| w[1].motion == MotionType::Feed && (w[1].position.z - w[0].position.z).abs() < 1e-6)
            .map(|w| (w[0].position, w[1].position))
            .collect();
        (feeds, face, r)
    };
    let length = |f: &[(glam::DVec3, glam::DVec3)], z: f64| {
        f.iter().filter(|(_, p)| (p.z - z).abs() < 0.01).map(|(a, b)| (*b - *a).length()).sum::<f64>()
    };
    let (feeds, face, r) = path_with(1.0, 2.0);
    let b = face.bounds.unwrap();
    // The face falls towards +x at the corner x 220 / y 140 of the part.
    let bad = feeds.iter().find(|(_, p)| p.x < b.min.x - r - 1.5 || p.y < b.min.y - r - 0.5);
    assert!(bad.is_none(), "over the neighbours at {bad:?}");
    let (under, over) = (length(&feeds, b.max.z - 1.0), length(&feeds, b.max.z + 1.0));
    assert!(under > 100.0 && over < 1.2 * under, "{over:.0} mm over the part's top, {under:.0} mm below it");
}

/// 2026-12-23: after the Stufenfräsen of the slanted face the auto-plan
/// smooths its stairs with a ball (3D-Schlichten) on that face only, down to
/// its low edge; the tile 3D-Schlichten on the face keeps the steps.
#[test]
fn the_stairs_of_a_slanted_face_are_finished() {
    use crate::cam::OperationKind as K;
    let mut s = headless_state();
    load_gallery(&mut s);
    assert_eq!(run(&mut s, "feature.recognize").0, Dispatch::Ran);
    assert_eq!(run(&mut s, "stock.from_model").0, Dispatch::Ran);
    assert_eq!(run(&mut s, "plan.auto").0, Dispatch::Ran);
    let face = s
        .cam_engine
        .features
        .iter()
        .find(|f| f.kind == crate::cam::feature::FeatureKind::PlanarFace && (f.dimensions.primary - 22.7).abs() < 0.2)
        .cloned()
        .expect("slanted face");
    let kinds = |s: &AppState| {
        s.cam_engine.operation_order.iter().filter_map(|id| s.cam_engine.operation(*id)).filter(|o| o.feature_id == face.id).map(|o| o.kind).collect::<Vec<_>>()
    };
    assert_eq!(kinds(&s), vec![K::StepMilling, K::ThreeDFinishing], "{}", s.status);
    let fin = s.cam_engine.operations.iter().find(|o| o.feature_id == face.id && o.kind == K::ThreeDFinishing).unwrap().id;
    let op = s.cam_engine.operation(fin).unwrap();
    assert_eq!(s.cam.tools[&op.tool_id.unwrap()].kind, crate::cam::tool::ToolKind::BallMill);
    assert_ne!(op.feasibility, crate::cam::FeasibilityStatus::Limited, "{:?}", op.strategy_notes);
    assert_eq!(run(&mut s, "plan.toolpaths").0, Dispatch::Ran);
    let op = s.cam_engine.operation(fin).unwrap();
    let tp = s.cam.toolpaths.get(&op.toolpath_id.expect("path")).unwrap();
    let b = face.bounds.unwrap();
    let feeds: Vec<_> = tp.points.iter().filter(|p| p.motion != crate::cam::toolpath::MotionType::Rapid).map(|p| p.position).collect();
    assert!(!feeds.is_empty());
    // On the face only (the ball's radius around it), not over the part.
    let r = s.cam.tools[&op.tool_id.unwrap()].diameter * 0.5;
    let out: Vec<_> = feeds.iter().filter(|p| p.x < b.min.x - r || p.x > b.max.x + r || p.y < b.min.y - r || p.y > b.max.y + r).collect();
    assert!(out.is_empty(), "off the face at {:?}", out.first());
    let z_min = feeds.iter().map(|p| p.z).fold(f64::MAX, f64::min);
    assert!(z_min < b.min.z + 1.0, "down to the low edge: {z_min} · {b:?}");
    // The tile on the face replaces the finishing, not the steps.
    s.cam_engine.select_feature_only(face.id);
    assert_eq!(run(&mut s, "strat.3d").0, Dispatch::Ran);
    assert_eq!(kinds(&s), vec![K::StepMilling, K::ThreeDFinishing], "{}", s.status);
}

/// 2026-12-19: without a stock the planning commands are greyed out (auto
/// plan, plan dialog, strategy tiles, add operation); with one they run.
#[test]
fn no_planning_without_a_stock() {
    let mut s = headless_state();
    load_gallery(&mut s);
    assert_eq!(run(&mut s, "feature.recognize").0, Dispatch::Ran);
    let why = "ohne Rohteil keine Planung — zuerst VORBEREITEN → Rohteil";
    for id in ["plan.auto", "plan.dialog", "op.add"] {
        assert_eq!(run(&mut s, id).0, Dispatch::Refused(why), "{id}");
    }
    let f = s.cam_engine.features[0].id;
    s.cam_engine.selected_feature = Some(f);
    assert_eq!(run(&mut s, "strat.face").0, Dispatch::Refused(why));
    assert_eq!(run(&mut s, "stock.from_model").0, Dispatch::Ran);
    assert_eq!(run(&mut s, "plan.auto").0, Dispatch::Ran);
    assert!(!s.cam_engine.operations.is_empty(), "{}", s.status);
}

/// 2026-12-19: „Modell löschen“ (browser) removes the model everywhere:
/// scene, features, plan, paths and stock; machine and tools stay.
#[test]
fn removing_the_model_removes_it_everywhere() {
    let mut s = headless_state();
    load_gallery(&mut s);
    assert_eq!(run(&mut s, "feature.recognize").0, Dispatch::Ran);
    assert_eq!(run(&mut s, "stock.from_model").0, Dispatch::Ran);
    assert_eq!(run(&mut s, "plan.auto").0, Dispatch::Ran);
    assert!(!s.cam_engine.operations.is_empty() && s.cam.stock.is_some());
    let machine = s.cam.tool_library.machine.clone();
    s.confirm_remove_model = true;
    s.remove_model();
    assert!(!s.confirm_remove_model && s.document.is_none() && s.last_path.is_none());
    assert!(s.scene.model_object_ids().is_empty());
    assert!(s.cam_engine.features.is_empty() && s.cam_engine.operations.is_empty() && s.cam_engine.setups.is_empty());
    assert!(s.cam.toolpaths.is_empty() && s.cam.stock.is_none() && s.cam.stock_object.is_none());
    assert_eq!(s.cam.tool_library.machine, machine);
    assert_eq!(s.status, "Modell gelöscht");
    // Nothing left to plan; a new model can be loaded.
    assert!(matches!(run(&mut s, "plan.auto").0, Dispatch::Refused(_)));
    load_gallery(&mut s);
    assert!(s.document.is_some() && !s.scene.model_object_ids().is_empty());
}

/// The NC program is proposed as .ngc for LinuxCNC and QtPlasmaC (Probe
/// Basic did not open .nc), as .nc for the other controls.
#[test]
fn nc_program_ending_follows_the_control() {
    use crate::cam::plasma::MachineProcess;
    let mut m = crate::cam::tool_library::MachineProfile::default();
    m.post = "linuxcnc".into();
    assert_eq!(commands::nc_extension(&m), "ngc");
    m.post = "grbl".into();
    assert_eq!(commands::nc_extension(&m), "nc");
    // Another ending: only LinuxCNC and QtPlasmaC are warned about.
    let note = |m: &crate::cam::tool_library::MachineProfile, f: &str| commands::nc_ending_note(m, Path::new(f));
    assert_eq!(note(&m, "teil.nc"), None);
    m.post = "linuxcnc".into();
    assert_eq!(note(&m, "teil.ngc"), None);
    assert_eq!(note(&m, "TEIL.NGC"), None);
    assert!(note(&m, "/x/teil.nc").is_some_and(|n| n.contains("„teil.nc“") && n.contains(".ngc")));
    assert!(note(&m, "teil").is_some());
    m.process = MachineProcess::Plasma;
    assert_eq!(commands::nc_extension(&m), "ngc");
    assert!(note(&m, "teil.nc").is_some());
}

/// „Neu beginnen“ asks the app to start over (it asks the user first).
#[test]
fn start_over_asks_the_app_to_restart() {
    let mut s = headless_state();
    let (_, reqs) = run(&mut s, "file.new");
    assert!(matches!(reqs.as_slice(), [UiRequest::Restart]), "{}", reqs.len());
    assert_eq!(crate::ui::toolbar::PROJECT_MENU.first(), Some(&"file.new"));
}

/// 2026-12-27: rows of a flat cutter over a ridge with 60° flanks were refused:
/// down a flank they went into what the roughing left there steeper than an
/// entry may. Now each flank is cut going up; the path is `most` metres long at
/// the most and nowhere below the surface.
fn over_the_ridge(rc: f64, dia: f64, angle: f64, most: f64) {
    let (_dir, mut s) = ridge_relief(1.0, None);
    let id = s.cam_engine.operations.iter().find(|o| o.kind == crate::cam::OperationKind::ThreeDFinishing && !o.rest_finish && !o.pencil).unwrap().id;
    let mut tool = crate::cam::tool::CuttingToolSpec::end_mill(crate::scene::object_id::ToolId(9001), "E", dia);
    if rc > 0.0 {
        tool.kind = crate::cam::tool::ToolKind::BullNose;
        tool.corner_radius = rc;
    }
    s.cam.tools.insert(tool.id, tool.clone());
    let (machine, material) = (s.cam.tool_library.machine.clone(), s.cam.library_material);
    let op = s.cam_engine.operation_mut(id).unwrap();
    crate::cam::cutting_data::change_tool(op, &tool, &machine, material);
    op.stepover = 0.25 * dia;
    op.rows.angle_deg = angle;
    assert_eq!(run(&mut s, "plan.toolpaths").0, Dispatch::Ran);
    let op = s.cam_engine.operation(id).unwrap().clone();
    let t = op.toolpath_id.unwrap_or_else(|| panic!("{:?}", op.strategy_notes));
    let cut: f64 = s.cam.toolpaths[&t].points.windows(2).filter(|w| w[1].motion != crate::cam::toolpath::MotionType::Rapid).map(|w| w[0].position.distance(w[1].position)).sum::<f64>() / 1000.0;
    s.cam.active_toolpath = Some(t);
    s.cam.playback_cumulative = true;
    s.cam.playback.progress = 1.0;
    s.cam.rebuild_heightfield(true);
    assert_eq!(run(&mut s, "check.surface").0, Dispatch::Ran);
    let f = s.cam.surface.now.as_ref().unwrap().rows[0].1.clone().unwrap();
    eprintln!("RIDGE R{rc} Ø{dia} at {angle}°: {cut:.1} m · {f:?}");
    assert!(f.gouged == 0.0 && f.max < op.stepover, "{f:?}");
    assert!(cut < most, "{cut} m");
}

#[test]
fn an_end_mill_goes_over_a_steep_ridge_along_it() {
    over_the_ridge(0.0, 6.0, 0.0, 5.0);
}

#[test]
fn an_end_mill_goes_over_a_steep_ridge_at_an_angle() {
    over_the_ridge(0.0, 6.0, 45.0, 9.0);
}

#[test]
fn a_large_end_mill_goes_over_a_steep_ridge_at_a_small_angle() {
    over_the_ridge(0.0, 10.0, 10.0, 6.0);
}

#[test]
fn a_bull_nose_goes_over_a_steep_ridge_at_an_angle() {
    over_the_ridge(1.0, 6.0, 70.0, 9.0);
}

/// Up the wall in layers a point between two samples is left out: the way
/// back down cut 0.19 mm into its edge.
#[test]
fn an_end_mill_goes_up_a_high_wall_in_rows_at_an_angle() {
    let tool = crate::cam::tool::CuttingToolSpec::end_mill(crate::scene::object_id::ToolId(9001), "E6", 6.0);
    into_the_wall(tool, 20.0, 1.0, 12.0);
}

/// 2026-12-28: the surface of a 3D finishing in three levels: on a ridge along
/// X the rows go across it, each finer level leaves less standing, no more
/// than its ridges on the average, and has a longer path.
#[test]
fn the_surface_levels_of_a_relief() {
    use crate::cam::surface_level::{SurfaceLevel, choose};
    let (_dir, mut s) = ridge_relief(0.5, None);
    let material = s.cam.library_material;
    let id = s.cam_engine.operations.iter().find(|o| o.kind == crate::cam::OperationKind::ThreeDFinishing && !o.rest_finish && !o.pencil).unwrap().id;
    let mut seen: Vec<(f64, f64)> = Vec::new();
    for level in SurfaceLevel::ALL {
        let mut op = s.cam_engine.operation(id).unwrap().clone();
        let tool = s.cam.tools[&op.tool_id.unwrap()].clone();
        let relief = s.relief_from_above(&op).expect("a relief");
        assert!(choose(&mut op, level, &tool, material, Some(&relief)));
        assert!(op.rows.angle_deg == 90.0, "{:?}", op.rows);
        *s.cam_engine.operation_mut(id).unwrap() = op;
        assert_eq!(run(&mut s, "plan.toolpaths").0, Dispatch::Ran);
        let op = s.cam_engine.operation(id).unwrap().clone();
        let t = op.toolpath_id.unwrap_or_else(|| panic!("{:?}", op.strategy_notes));
        let cut: f64 = s.cam.toolpaths[&t].points.windows(2).filter(|w| w[1].motion != crate::cam::toolpath::MotionType::Rapid).map(|w| w[0].position.distance(w[1].position)).sum();
        s.cam.active_toolpath = Some(t);
        s.cam.playback_cumulative = true;
        s.cam.playback.progress = 1.0;
        s.cam.rebuild_heightfield(true);
        assert_eq!(run(&mut s, "check.surface").0, Dispatch::Ran);
        let f = s.cam.surface.now.as_ref().unwrap().rows[0].1.clone().unwrap();
        eprintln!("LEVEL {level:?} {material:?} Ø{} ae {} ridge {}: {cut:.0} mm · {f:?}", tool.diameter, op.stepover, level.ridge_mm(material));
        assert_eq!(f.gouged, 0.0);
        if let Some((most, short)) = seen.last() {
            assert!(f.most <= *most + 1e-3 && cut > 1.2 * short, "{f:?}");
        }
        seen.push((f.most, cut));
    }
}

/// A part made in the tab „Formen“ is planned as one from a CAD file: stock
/// round it, operations, and a path for each. Bars go on the rotary axis:
/// `a_shaft_and_a_tube_made_from_their_sizes_turn_on_the_axis`.
#[test]
fn simple_shapes_are_planned_like_any_other_part() {
    use crate::cad::shapes::{self, ShapeKind, ShapeSpec};
    let dir = tempfile::tempdir().unwrap();
    for kind in ShapeKind::ALL.into_iter().filter(|k| !k.bar()) {
        let step = shapes::make(&ShapeSpec { kind, ..Default::default() }, dir.path()).unwrap();
        let (doc, scene) = StepImporter::new(OcctKernel::new()).import(&step, 0.2).unwrap();
        let mut s = headless_state();
        s.replace_model(doc, scene);
        s.last_path = Some(step);
        for id in ["feature.recognize", "stock.from_model", "plan.auto", "plan.toolpaths"] {
            assert_eq!(run(&mut s, id).0, Dispatch::Ran, "{kind:?} {id}: {}", s.status);
        }
        let ops: Vec<_> = s.cam_engine.operations.iter().map(|o| (o.name.clone(), o.toolpath_id.is_some(), o.strategy_notes.clone())).collect();
        assert!(!ops.is_empty() && ops.iter().all(|o| o.1), "{kind:?}: {ops:?}");
    }
}

/// Plans `cmd` and then Ecken nacharbeiten on every feature `want` takes, and
/// all paths; checks what holds for every corner operation. Their number.
fn with_corners(s: &mut AppState, cmd: &str, want: impl Fn(&crate::cam::feature::CamFeature) -> bool) -> usize {
    for f in s.cam_engine.features.iter().filter(|f| want(f)).map(|f| f.id).collect::<Vec<_>>() {
        for c in [cmd, "strat.corners"] {
            s.cam_engine.select_feature_only(f);
            assert_eq!(run(s, c).0, Dispatch::Ran, "{c}: {}", s.status);
        }
    }
    run(s, "plan.toolpaths");
    let mut n = 0;
    for o in s.cam_engine.operations.iter().filter(|o| o.corners) {
        let before = s.cam_engine.operations.iter().find(|p| p.feature_id == o.feature_id && p.kind == o.kind && !p.corners).expect("the operation before stays");
        let tool = |o: &crate::cam::operations::CamOperation| s.cam.tools[&o.tool_id.expect("a tool")].diameter;
        assert!(tool(o) < tool(before), "{}: Ø{} after Ø{}", o.name, tool(o), tool(before));
        let place = |id| s.cam_engine.operation_order.iter().position(|x| *x == id).unwrap();
        assert!(place(o.id) > place(before.id), "{}: after the larger cutter", o.name);
        let id = o.toolpath_id.unwrap_or_else(|| panic!("{}: no path: {:?}", o.name, o.strategy_notes));
        let path = &s.cam.toolpaths[&id];
        assert!(path.has_cutting_move(), "{}", o.name);
        // Shorter than the operation before: the corners only.
        let feed = |p: &crate::cam::toolpath::Toolpath| -> f64 {
            let cut = p.points.windows(2).filter(|w| w[1].motion == crate::cam::toolpath::MotionType::Feed);
            cut.map(|w| w[0].position.distance(w[1].position)).sum()
        };
        let whole = &s.cam.toolpaths[&before.toolpath_id.expect("the path before")];
        eprintln!("{}: Ø{} {:.0} mm after Ø{} {:.0} mm {:?}", o.name, tool(o), feed(path), tool(before), feed(whole), o.strategy_notes);
        // In layers no deeper than the operation's stepdown.
        let mut z: Vec<f64> = path.points.windows(2)
            .filter(|w| w[1].motion == crate::cam::toolpath::MotionType::Feed && w[0].position.truncate().distance(w[1].position.truncate()) > 1e-6)
            .map(|w| w[1].position.z).collect();
        z.sort_by(f64::total_cmp);
        z.dedup_by(|a, b| (*a - *b).abs() < 1e-6);
        assert!(z.windows(2).all(|w| w[1] - w[0] <= o.stepdown + 1e-6), "{}: layers {z:?}, stepdown {}", o.name, o.stepdown);
        assert_ne!(s.cam.pocket_export_ok.get(&id), Some(&false), "{}: locked {:?}", o.name, o.strategy_notes);
        n += 1;
    }
    n
}

/// Ecken nacharbeiten (2027-01-01): after a pocket with a large cutter only
/// its corners are run along with a smaller one, beside the pocket's own
/// operation, released like it.
#[test]
fn corners_of_a_pocket_are_reworked() {
    let mut s = headless_state();
    load_gallery(&mut s);
    assert_eq!(run(&mut s, "feature.recognize").0, Dispatch::Ran);
    assert_eq!(run(&mut s, "stock.from_model").0, Dispatch::Ran);
    s.cam_engine.selected_feature = None;
    assert!(matches!(run(&mut s, "strat.corners").0, Dispatch::Refused(_)), "without a feature");
    let t = std::time::Instant::now();
    assert_eq!(with_corners(&mut s, "strat.pocket", |f| f.name.contains("Tasche")), 4);
    eprintln!("planned in {:?}", t.elapsed());
    for o in s.cam_engine.operations.iter().filter(|o| o.corners) {
        assert_eq!(s.cam.pocket_export_ok.get(&o.toolpath_id.unwrap()), Some(&true), "{}", o.name);
    }
    // Clicked once more: the same operation again, not a second one.
    let f = s.cam_engine.operations.iter().find(|o| o.corners).unwrap().feature_id;
    s.cam_engine.select_feature_only(f);
    run(&mut s, "strat.corners");
    assert_eq!(s.cam_engine.operations.iter().filter(|o| o.corners && o.feature_id == f).count(), 1);
    assert_eq!(s.cam_engine.operations.iter().filter(|o| !o.corners && o.feature_id == f).count(), 1);
}

/// The auto plan (2027-01-01): between a pocket's roughing and its „Wand
/// schlichten“ the smaller cutter takes only the corners and leaves the
/// allowance, then one pass runs along the whole wall. Where the last cutter
/// leaves its radius, a smaller one follows. Every path released.
#[test]
fn the_auto_plan_reworks_corners() {
    use crate::cam::operations::{OperationKind as K, RoughFinish as R};
    let mut s = headless_state();
    load_gallery(&mut s);
    for c in ["feature.recognize", "stock.from_model", "plan.auto", "plan.toolpaths"] {
        assert_eq!(run(&mut s, c).0, Dispatch::Ran, "{c}: {}", s.status);
    }
    let e = &s.cam_engine;
    let place = |id| e.operation_order.iter().position(|x| *x == id).unwrap();
    let d = |o: &crate::cam::operations::CamOperation| s.cam.tools[&o.tool_id.unwrap()].diameter;
    let (mut between, mut after) = (0, 0);
    for id in &e.operation_order {
        let o = e.operation(*id).unwrap();
        eprintln!("{} Ø{} {:?} {:?} path {} {:?}", o.name, d(o), o.rough_finish, o.finish, o.toolpath_id.is_some(), o.strategy_notes.last());
        if !o.corners {
            continue;
        }
        assert!(o.toolpath_id.is_some(), "{}: {:?}", o.name, o.strategy_notes);
        assert_ne!(s.cam.pocket_export_ok.get(&o.toolpath_id.unwrap()), Some(&false), "{}", o.name);
        let of = |rf| e.operations.iter().find(|p| p.feature_id == o.feature_id && p.kind == K::PocketMilling && !p.corners && p.rough_finish == rf);
        if o.reworks_before_wall() {
            between += 1;
            let (rough, fin) = (of(R::Rough).unwrap(), of(R::Finish).unwrap());
            assert!(place(rough.id) < place(*id) && place(*id) < place(fin.id), "{}", o.name);
            assert!(d(rough) > d(o) && o.tool_id == fin.tool_id);
            let want = if d(fin) >= 4.0 { 1 } else { 2 };
            assert!(fin.finish.wall_passes <= want, "{}: {} passes", fin.name, fin.finish.wall_passes);
            assert!((rough.finish.wall_total() - fin.finish.wall_total()).abs() < 1e-9);
            assert!(fin.toolpath_id.is_some(), "{}", fin.name);
        } else {
            after += 1;
            let along = e.operations.iter().filter(|p| p.feature_id == o.feature_id && p.kind == o.kind && p.id != o.id);
            for p in along {
                assert!(place(p.id) < place(*id) && d(p) > d(o), "{} after {}", o.name, p.name);
            }
        }
    }
    eprintln!("between {between}, after {after}");
    assert!(after > 0);
    // Planned again: the same, none twice.
    let n = e.operations.len();
    run(&mut s, "plan.auto");
    assert_eq!(s.cam_engine.operations.len(), n);
}

/// A pocket with a side arm only a small cutter gets into: roughed with the
/// large one, arm and corners with the small one, then one pass along the
/// whole wall; all released.
#[test]
fn the_auto_plan_reworks_corners_before_the_wall_finishing() {
    use crate::cam::operations::{OperationKind as K, RoughFinish as R};
    use glam::DVec3;
    use opencascade::primitives::{Edge, Face, Shape, Wire};
    let dir = tempfile::tempdir().unwrap();
    let step = dir.path().join("arm.step");
    let body = Shape::box_from_corners(DVec3::ZERO, DVec3::new(120.0, 90.0, 20.0));
    let at = [(15.0, 15.0), (85.0, 15.0), (85.0, 40.0), (100.0, 40.0), (100.0, 50.0), (85.0, 50.0), (85.0, 75.0), (15.0, 75.0)].map(|(x, y)| DVec3::new(x, y, 12.0));
    let edges: Vec<Edge> = (0..at.len()).map(|i| Edge::segment(at[i], at[(i + 1) % at.len()])).collect();
    let room: Shape = Face::from_wire(&Wire::from_edges(&edges)).extrude(DVec3::Z * 10.0).into();
    crate::cad::step_io::write_step(&body.subtract(&room).into(), &step).unwrap();
    let mut s = headless_state();
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import(&step, 0.2).unwrap();
    s.replace_model(doc, scene);
    for c in ["feature.recognize", "stock.from_model", "plan.auto", "plan.toolpaths"] {
        assert_eq!(run(&mut s, c).0, Dispatch::Ran, "{c}: {}", s.status);
    }
    let e = &s.cam_engine;
    let ops: Vec<_> = e.operation_order.iter().filter_map(|id| e.operation(*id)).filter(|o| o.kind == K::PocketMilling).collect();
    for o in &ops {
        let t = &s.cam.tools[&o.tool_id.unwrap()];
        let feed: f64 = o.toolpath_id.map_or(0.0, |p| s.cam.toolpaths[&p].points.windows(2).filter(|w| w[1].motion == crate::cam::toolpath::MotionType::Feed).map(|w| w[0].position.distance(w[1].position)).sum());
        eprintln!("{} Ø{} {:?} {:?} {feed:.0} mm {:#?}", o.name, t.diameter, o.rough_finish, o.finish, o.strategy_notes);
    }
    assert_eq!(ops.iter().take(3).map(|o| (o.corners, o.rough_finish)).collect::<Vec<_>>(), [(false, R::Rough), (true, R::Rough), (false, R::Finish)]);
    assert_eq!(ops[2].finish.wall_passes, 1);
    assert_eq!(ops[1].tool_id, ops[2].tool_id);
    assert!((ops[0].finish.wall_total() - ops[2].finish.wall_total()).abs() < 1e-9);
    for o in &ops {
        assert_eq!(s.cam.pocket_export_ok.get(&o.toolpath_id.expect("a path")), Some(&true), "{}", o.name);
    }
}

/// A pocket with a neck only the small cutter passes: the pair with the
/// corners between; without them (taken out, switched off) the wall
/// finishing takes as many passes as before.
#[test]
fn without_the_corner_operation_the_wall_finishing_takes_the_corners() {
    use crate::cam::operations::{OperationKind as K, RoughFinish as R, defaults_for_kind};
    use crate::cam::tool::CuttingToolSpec;
    use crate::scene::object_id::{OperationId, ToolId};
    let mut s = headless_state();
    load_gallery(&mut s);
    run(&mut s, "feature.recognize");
    let f = s.cam_engine.features.iter().find(|f| f.kind == crate::cam::FeatureKind::Pocket).unwrap().clone();
    let tools = [CuttingToolSpec::end_mill(ToolId(1), "a", 12.0), CuttingToolSpec::end_mill(ToolId(2), "b", 6.0)];
    for (id, tool, rf, corners) in [(901, 1, R::Rough, false), (902, 2, R::Rough, true), (903, 2, R::Finish, false)] {
        let mut o = defaults_for_kind(OperationId(id), f.id, K::PocketMilling);
        (o.tool_id, o.rough_finish, o.corners) = (Some(ToolId(tool)), rf, corners);
        o.approach = f.orientation;
        (o.finish.wall_passes, o.finish.wall_step) = (1, 0.3);
        s.cam_engine.operations.push(o);
    }
    let rough = s.cam_engine.operation(OperationId(901)).unwrap().clone();
    let fin = s.cam_engine.operation_mut(OperationId(903)).unwrap();
    assert_eq!(crate::cam::cutting_data::match_wall_finish(fin, 6.0, &rough, 12.0, true), Some(1));
    s.cam_engine.recompute_order();
    assert_eq!(s.cam_engine.operation_order, [901, 902, 903].map(OperationId));
    let jobs = |s: &AppState| s.cam_engine.toolpath_jobs(&tools, None);
    let j = jobs(&s);
    assert_eq!(j.len(), 3);
    assert_eq!(j[1].corners.as_ref().unwrap().leave, 0.3);
    assert_eq!(j[2].finish.wall_passes, 1);
    s.cam_engine.operation_mut(OperationId(902)).unwrap().enabled = false;
    // 0.3 + 3 · 0.4142 = 1.54 mm in steps of 0.3.
    assert_eq!(jobs(&s).last().unwrap().finish.wall_passes, 6);
    s.cam_engine.remove_operation(OperationId(902));
    assert_eq!(jobs(&s).last().unwrap().finish.wall_passes, 6);
}

/// The inner corner of an angle's outer contour.
#[test]
fn the_inner_corner_of_an_angle_is_reworked() {
    use glam::DVec3;
    use opencascade::primitives::Shape;
    let dir = tempfile::tempdir().unwrap();
    let step = dir.path().join("angle.step");
    let a = Shape::box_from_corners(DVec3::ZERO, DVec3::new(80.0, 30.0, 12.0));
    let b = Shape::box_from_corners(DVec3::ZERO, DVec3::new(30.0, 80.0, 12.0));
    crate::cad::step_io::write_step(&a.union(&b).into(), &step).unwrap();
    let mut s = headless_state();
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import(&step, 0.2).unwrap();
    s.replace_model(doc, scene);
    run(&mut s, "feature.recognize");
    s.stock_spec = crate::cam::stock_spec::StockSpec { x_neg: 3.0, x_pos: 3.0, y_neg: 3.0, y_pos: 3.0, z_neg: 0.0, z_pos: 1.0, ..Default::default() };
    commands::create_stock_from_spec(&mut s).unwrap();
    assert_eq!(with_corners(&mut s, "strat.contour", |f| f.kind == crate::cam::FeatureKind::Contour), 1);
    // The auto plan adds it, too, once.
    run(&mut s, "plan.auto");
    run(&mut s, "plan.toolpaths");
    let contour = |s: &AppState| s.cam_engine.operations.iter().filter(|o| o.kind == crate::cam::operations::OperationKind::ContourMilling).map(|o| (o.corners, o.toolpath_id.is_some())).collect::<Vec<_>>();
    assert_eq!(contour(&s), [(false, true), (true, true)]);
}

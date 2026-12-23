//! G4 — operation status read-out tests (gallery, headless).

use crate::app::op_status::{OpGroup, OpStatus, group_operations, op_findings, op_status};
use crate::cad::kernel::OcctKernel;
use crate::cad::step_importer::StepImporter;
use crate::cam::engine::CamEngine;
use crate::cam::feasibility::FeasibilityStatus;
use crate::cam::session::CamSession;
use crate::scene::scene::Scene;
use crate::ui::theme::ThemeTokens;
use std::path::Path;

fn gallery() -> (CamEngine, CamSession, Scene) {
    let p = Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/testdata/feature_gallery.step"));
    let (mut doc, mut scene) = StepImporter::new(OcctKernel::new()).import(p, 0.2).unwrap();
    let mut engine = CamEngine::new();
    engine.run_recognition(&mut doc).unwrap();
    let mut cam = CamSession::new();
    cam.run_gui_plan_pipeline(&mut engine, &mut scene, doc.bounding_box, true)
        .unwrap();
    (engine, cam, scene)
}

#[test]
fn g4_status_only_green_when_proven() {
    let (mut engine, cam, _) = gallery();
    let t = ThemeTokens::werkstatt();
    let mut n_ok = 0;
    for op in &engine.operations {
        let st = op_status(&cam, op);
        if st == OpStatus::PathOk {
            n_ok += 1;
            assert!(op.toolpath_id.is_some(), "{}", op.name);
            assert_eq!(op.feasibility, FeasibilityStatus::Feasible, "{}", op.name);
            assert_ne!(cam.pocket_export_gate(op.toolpath_id.unwrap()), Some(false));
        } else {
            assert_ne!(st.color(&t), t.ok, "{} {st:?} must not be green", op.name);
        }
        if let OpStatus::Blocked(r) = &st {
            assert!(!r.is_empty(), "{} blocked without reason", op.name);
        }
        if op
            .strategy_notes
            .iter()
            .any(|n| n.starts_with("Bahn verworfen:"))
        {
            assert!(matches!(st, OpStatus::Blocked(_)), "{} {st:?}", op.name);
        }
        if op.toolpath_id.is_some() && op.feasibility == FeasibilityStatus::Unknown {
            assert!(matches!(st, OpStatus::Unknown(_)), "{} {st:?}", op.name);
        }
    }
    assert!(n_ok > 0, "gallery has released paths");
    // The gallery plan has no refused path any more (the Ø12 Senkstufe and
    // the bore below have paths, the outer contour is cut to the bottom): a
    // refused path is blocked with its reason.
    let mut refused = engine.operations[0].clone();
    refused.toolpath_id = None;
    refused.strategy_notes = vec!["Bahn verworfen: Bauteilverletzung (Test)".into()];
    match op_status(&cam, &refused) {
        OpStatus::Blocked(r) => assert!(!r.is_empty()),
        st => panic!("refused path not blocked: {st:?}"),
    }

    // „eingeschränkt“ names what limited it (2026-12-05), not the last note
    // (a key-figure hint): the 8 mm slot with a cutter of its own width. (The
    // plan takes the next smaller one, 2026-12-18: not limited.)
    let slot = engine
        .operations
        .iter()
        .find(|o| {
            o.kind == crate::cam::operations::OperationKind::SlotMilling
                && engine.feature(o.feature_id).is_some_and(|f| (f.dimensions.secondary - 8.0).abs() < 1e-6)
        })
        .unwrap()
        .id;
    assert_eq!(op_status(&cam, engine.operation(slot).unwrap()), OpStatus::PathOk);
    let tools: Vec<_> = cam.tools.values().cloned().collect();
    let full = tools
        .iter()
        .find(|t| t.kind == crate::cam::tool::ToolKind::EndMill && (t.diameter - 8.0).abs() < 1e-6)
        .expect("end mill Ø8");
    engine.operation_mut(slot).unwrap().tool_id = Some(full.id);
    engine.validate_all(&tools, cam.stock.as_ref(), None);
    let slot = &engine.operation(slot).unwrap().clone();
    match op_status(&cam, slot) {
        OpStatus::Limited(r) => assert!(r.starts_with("Werkzeug-Ø 8.00 fast so breit"), "{r}"),
        st => panic!("slot: {st:?} {:?}", slot.strategy_notes),
    }
    // A note that locks the export comes first; more causes are counted;
    // information notes after them never become the reason.
    let mut limited = slot.clone();
    limited.strategy_notes.push("Fase nicht frei (Test) — Export gesperrt".into());
    limited.strategy_notes.push(format!("{} Hinweis (Test)", crate::i18n::tr(crate::cam::entry_calc::KEY_FIGURE_PREFIX_KEY)));
    match op_status(&cam, &limited) {
        OpStatus::Limited(r) => assert_eq!(r, "Fase nicht frei (Test) — Export gesperrt (+1 weitere, siehe Dialog)"),
        st => panic!("{st:?}"),
    }
    let mut info_only = slot.clone();
    info_only.strategy_notes = vec![
        "Maschinenfähigkeit: Approach ≈ Setup-Achse (0.0°)".into(),
        format!("{} Hinweis (Test)", crate::i18n::tr(crate::cam::entry_calc::KEY_FIGURE_PREFIX_KEY)),
    ];
    match op_status(&cam, &info_only) {
        OpStatus::Limited(r) => assert_eq!(r, "Maschinenfähigkeit: Approach ≈ Setup-Achse (0.0°)"),
        st => panic!("{st:?}"),
    }

    // Disabled wins over everything.
    let id = engine.operations[0].id;
    engine.operation_mut(id).unwrap().enabled = false;
    let op = engine.operation(id).unwrap();
    assert_eq!(op_status(&cam, op), OpStatus::Disabled);
    assert_eq!(op_status(&cam, op).color(&t), t.unknown);
}

/// The auto plan of the gallery makes every operation, so no finding is
/// linked to one (the last, on the slanted face, went with Stufenfräsen,
/// 2026-12-18). A counterbore left out blocks the bore below it: that
/// finding belongs to the bore's operation and to no other.
#[test]
fn g4_findings_belong_to_operation_feature() {
    let (mut engine, mut cam, mut scene) = gallery();
    let (bore, step) = engine
        .features
        .iter()
        .find_map(|f| f.counterbore_step.map(|s| (f.id, s)))
        .expect("a bore below a counterbore");
    let linked = |e: &CamEngine| -> Vec<_> { e.operations.iter().filter(|o| !op_findings(e, o).is_empty()).map(|o| o.feature_id).collect() };
    assert!(linked(&engine).is_empty(), "{:?}", engine.machine_findings);
    engine.operations.iter_mut().filter(|o| o.feature_id == step).for_each(|o| o.enabled = false);
    cam.generate_planned_toolpaths(&mut engine, &mut scene).unwrap();
    assert_eq!(linked(&engine), vec![bore], "{:?}", engine.machine_findings);
    let drill = engine.operations.iter().find(|o| o.feature_id == bore).unwrap();
    assert!(op_findings(&engine, drill).iter().all(|f| f.feature_id == bore && f.blocked));
    assert!(matches!(op_status(&cam, drill), OpStatus::Blocked(_)), "{:?}", op_status(&cam, drill));
}

#[test]
fn g4_collision_scan_is_bound_to_its_path() {
    let (engine, mut cam, scene) = gallery();
    let tid = engine
        .operations
        .iter()
        .find_map(|o| o.toolpath_id)
        .expect("a path");
    cam.active_toolpath = Some(tid);
    assert_eq!(cam.last_path_scan_path, None);
    cam.scan_active_path_collisions(Some(&engine), &scene, false)
        .expect("scan");
    assert_eq!(cam.last_path_scan_path, Some(tid));
    cam.clear_collision_diagnostic();
    assert_eq!(cam.last_path_scan_path, None);
    assert!(cam.last_path_scan.is_none());
}

/// M40: the order tree lists only machinable ops; limited and all others get
/// their own trees. Every op appears exactly once, positions keep the order.
#[test]
fn m40_operations_split_into_machinable_limited_other() {
    let (mut engine, cam, _) = gallery();
    let order: Vec<_> = if engine.operation_order.is_empty() {
        engine.operations.iter().map(|o| o.id).collect()
    } else {
        engine.operation_order.clone()
    };
    let [ok, limited, other] = group_operations(&cam, &engine, &order);
    assert_eq!(ok.len() + limited.len() + other.len(), order.len());
    for (list, want) in [
        (&ok, OpGroup::Machinable),
        (&limited, OpGroup::Limited),
        (&other, OpGroup::Other),
    ] {
        assert!(list.windows(2).all(|w| w[0].0 < w[1].0), "order kept");
        for (pos, id) in list {
            assert_eq!(order[*pos], *id);
            let op = engine.operation(*id).unwrap();
            let st = op_status(&cam, op);
            assert_eq!(st.group(), want, "{} {st:?}", op.name);
        }
    }
    eprintln!(
        "M40 groups ok={} limited={} other={}",
        ok.len(),
        limited.len(),
        other.len()
    );
    // Since the gallery fixes of 2026-12-05 no operation is blocked: „other“
    // is filled below by disabling one.
    assert!(!ok.is_empty() && !limited.is_empty());
    // Disabling a machinable op moves it to "other".
    let first_ok = ok[0].1;
    engine.operation_mut(first_ok).unwrap().enabled = false;
    let [ok2, _, other2] = group_operations(&cam, &engine, &order);
    assert!(!ok2.iter().any(|(_, id)| *id == first_ok));
    assert!(other2.iter().any(|(_, id)| *id == first_ok));
}

//! M36 — entry / engagement guard tests.

use crate::cad::kernel::OcctKernel;
use crate::cad::step_importer::StepImporter;
use crate::cam::engagement_guard::{GuardParams, ViolationKind, check_toolpath_engagement};
use crate::cam::engine::CamEngine;
use crate::cam::feature::FeatureKind;
use crate::cam::heightfield::{HeightField, RemovalProfile};
use crate::cam::session::CamSession;
use crate::cam::stock::StockBox;
use crate::cam::toolpath::{MotionType, Toolpath, ToolpathPoint};
use crate::geometry::bounding_box::Aabb;
use crate::scene::object_id::ToolpathId;
use glam::DVec3;
use std::path::Path;

/// Stock 0..100 × 0..100 × 0..20 (top z = 20).
fn stock_field() -> HeightField {
    let stock = StockBox::from_aabb(
        Aabb {
            min: DVec3::ZERO,
            max: DVec3::new(100.0, 100.0, 20.0),
        },
        0.0,
    );
    HeightField::from_stock(&stock, 128)
}

fn params(stepdown: f64, allow_plunge: bool) -> GuardParams {
    GuardParams {
        tool_radius: 5.0,
        stepdown,
        profile: RemovalProfile::FlatEnd,
        tool_axis_world: DVec3::Z,
        removal_step: 0.5,
        allow_plunge,
        max_ramp_tan: 2.0_f64.to_radians().tan(),
        helix_min_ratio: 1.3,
        helix_max_ratio: None,
        outside_clearance: 0.0,
        thread_ring: None,
        row_depth: None,
        strip_depth: None,
    }
}

fn path(moves: &[(MotionType, f64, f64, f64)]) -> Toolpath {
    let pts = moves
        .iter()
        .map(|(m, x, y, z)| ToolpathPoint::xyz(DVec3::new(*x, *y, *z), *m))
        .collect();
    Toolpath::new(ToolpathId(1), "t", pts)
}

use MotionType::{Feed as F, Rapid as R};

#[test]
fn m36_vertical_plunge_into_material_is_rejected() {
    let hf = stock_field();
    let tp = path(&[
        (R, 50.0, 50.0, 30.0),
        (F, 50.0, 50.0, 19.5),
        (F, 60.0, 50.0, 19.5),
    ]);
    let v = check_toolpath_engagement(&tp, &hf, &params(1.0, false)).expect("plunge");
    assert_eq!(v.kind, ViolationKind::PlungeIntoMaterial);
    assert!((v.depth_mm - 0.5).abs() < 0.05, "{v:?}");
    assert!(v.message_de().contains("Eintauchen ohne Einfahrstrategie"));
}

#[test]
fn m36_entry_from_outside_and_ramp_are_allowed() {
    let hf = stock_field();
    // Down beside the stock (tool fully outside), then feed in at stepdown.
    let outside = path(&[
        (R, -10.0, 50.0, 30.0),
        (F, -10.0, 50.0, 19.5),
        (F, 50.0, 50.0, 19.5),
    ]);
    assert_eq!(
        check_toolpath_engagement(&outside, &hf, &params(0.6, false)),
        None
    );
    // Ramp 0.5 mm down over 20 mm inside the stock.
    let ramp = path(&[
        (R, 40.0, 50.0, 21.0),
        (F, 40.0, 50.0, 20.0),
        (F, 60.0, 50.0, 19.5),
    ]);
    assert_eq!(
        check_toolpath_engagement(&ramp, &hf, &params(0.6, false)),
        None
    );
}

#[test]
fn m36_tiny_back_and_forth_ramp_is_still_a_plunge() {
    let hf = stock_field();
    // 0.5 mm down by zig-zagging on a 0.2 mm stroke (tool radius 5).
    let mut moves = vec![(R, 50.0, 50.0, 21.0), (F, 50.0, 50.0, 20.0)];
    let mut z = 20.0;
    let mut x = 50.0;
    while z > 19.5 + 1e-9 {
        x = if x == 50.0 { 50.2 } else { 50.0 };
        z = (z - 0.02_f64).max(19.5);
        moves.push((F, x, 50.0, z));
    }
    let v = check_toolpath_engagement(&path(&moves), &hf, &params(1.0, false)).expect("plunge");
    assert_eq!(v.kind, ViolationKind::PlungeIntoMaterial);
}

#[test]
fn m36_cut_deeper_than_stepdown_is_rejected() {
    let hf = stock_field();
    // Enters from outside, but 2 mm deep with 0.6 stepdown.
    let tp = path(&[
        (R, -10.0, 50.0, 30.0),
        (F, -10.0, 50.0, 18.0),
        (F, 50.0, 50.0, 18.0),
    ]);
    let v = check_toolpath_engagement(&tp, &hf, &params(0.6, false)).expect("over");
    assert_eq!(v.kind, ViolationKind::OverStepdown);
    assert!((v.depth_mm - 2.0).abs() < 0.05, "{v:?}");
    assert!((v.limit_mm - 0.6).abs() < 1e-9);
    // Layered: 0.5 per pass from outside — each pass sees the previous pass removed.
    let mut moves = vec![(R, -10.0, 50.0, 30.0)];
    for k in 1..=4 {
        let z = 20.0 - 0.5 * k as f64;
        moves.push((F, -10.0, 50.0, z));
        moves.push((F, 50.0, 50.0, z));
        moves.push((R, 50.0, 50.0, 30.0));
        moves.push((R, -10.0, 50.0, 30.0));
    }
    assert_eq!(
        check_toolpath_engagement(&path(&moves), &hf, &params(0.6, false)),
        None
    );
}

#[test]
fn m36_drill_plunge_exempt_but_peck_limited() {
    let hf = stock_field();
    let drill = path(&[(R, 50.0, 50.0, 30.0), (F, 50.0, 50.0, 18.0)]);
    // Drilling: axial entry allowed, but not deeper than the peck (stepdown) at once.
    let v = check_toolpath_engagement(&drill, &hf, &params(1.0, true)).expect("peck");
    assert_eq!(v.kind, ViolationKind::OverStepdown);
    assert_eq!(
        check_toolpath_engagement(&drill, &hf, &params(2.5, true)),
        None
    );
}

#[test]
fn m36_gallery_accepted_paths_pass_and_rejections_are_explained() {
    let p = Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/testdata/feature_gallery.step"));
    let (mut doc, mut scene) = StepImporter::new(OcctKernel::new()).import(p, 0.2).unwrap();
    let mut engine = CamEngine::new();
    engine.run_recognition(&mut doc).unwrap();
    let mut cam = CamSession::new();
    cam.run_gui_plan_pipeline(&mut engine, &mut scene, doc.bounding_box, true)
        .unwrap();
    let mut rejected = 0;
    for op in &engine.operations {
        let guard_note = op.strategy_notes.iter().find(|n| {
            n.starts_with("Bahn verworfen:")
                && (n.contains("Eintauchen ohne Einfahrstrategie")
                    || n.contains("Zustellung überschritten"))
        });
        if let Some(n) = guard_note {
            rejected += 1;
            assert!(
                op.toolpath_id.is_none(),
                "{}: rejected but has a path",
                op.name
            );
            let reason = n.trim_start_matches("Bahn verworfen: ");
            assert!(
                engine
                    .machine_findings
                    .iter()
                    .any(|f| f.feature_id == op.feature_id
                        && f.blocked
                        && f.reason.ends_with(reason)
                        && !f.alternatives.is_empty()),
                "{}: no finding for {n}",
                op.name
            );
        }
        eprintln!(
            "M36 {:<14} {:<10} {:<45} path={} {}",
            op.kind.label(),
            format!("{:?}", op.rough_finish),
            engine
                .feature(op.feature_id)
                .map(|f| f.name.as_str())
                .unwrap_or(""),
            op.toolpath_id.is_some(),
            guard_note.map(|s| s.as_str()).unwrap_or("")
        );
        if op.toolpath_id.is_none() && guard_note.is_none() {
            eprintln!(
                "M36-NOPATH {} notes={:?}",
                op.name,
                op.strategy_notes.last()
            );
        }
    }
    // M36 step 2 + M38: every gallery strategy complies — no guard rejection.
    assert_eq!(
        rejected, 0,
        "gallery paths violate the entry/engagement rules"
    );
}

/// M38: the pocket floor is no separate "Innenkontur" any more (it duplicated
/// pocket F10 and its outward contour cut into the wall).
#[test]
fn m38_no_duplicate_inner_contour_on_owned_floor() {
    let p = Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/testdata/feature_gallery.step"));
    let (mut doc, _scene) = StepImporter::new(OcctKernel::new()).import(p, 0.2).unwrap();
    let mut engine = CamEngine::new();
    engine.run_recognition(&mut doc).unwrap();
    let f10 = engine
        .features
        .iter()
        .find(|f| f.name.ends_with("F10"))
        .expect("pocket F10");
    for f in engine
        .features
        .iter()
        .filter(|f| f.kind == FeatureKind::Contour)
    {
        assert!(
            !f.face_ids.iter().all(|id| f10.face_ids.contains(id)),
            "{} duplicates pocket F10",
            f.name
        );
    }
    assert!(
        engine
            .features
            .iter()
            .any(|f| f.name.starts_with("Außenkontur")),
        "outer contour stays"
    );
}

/// M38: a flat-carrier (recess floor) contour gets no automatic strategy.
#[test]
fn m38_inner_floor_contour_blocks_auto_with_reason() {
    use crate::cam::geometry_quality::{evaluate_geometry_for_operation, is_inner_floor_contour};
    use crate::cam::operations::OperationKind;
    let ring: Vec<DVec3> = [
        (0.0, 0.0),
        (20.0, 0.0),
        (20.0, 10.0),
        (0.0, 10.0),
        (0.0, 0.0),
    ]
    .iter()
    .map(|(x, y)| DVec3::new(*x, *y, 17.0))
    .collect();
    let mut inner = crate::cam::feature::CamFeature::contour(
        crate::scene::object_id::FeatureId(1),
        "Innenkontur 14",
        crate::scene::object_id::BodyId(1),
        vec![crate::scene::object_id::FaceId(5)],
        DVec3::new(10.0, 5.0, 17.0),
        DVec3::Z,
        60.0,
        true,
        Some(Aabb {
            min: DVec3::new(0.0, 0.0, 17.0),
            max: DVec3::new(20.0, 10.0, 17.0),
        }),
        0.65,
    );
    inner.boundary_polyline = ring.clone();
    assert!(is_inner_floor_contour(&inner));
    let r = evaluate_geometry_for_operation(&inner, OperationKind::ContourMilling);
    assert!(r.blocks_auto());
    assert!(
        r.reasons()
            .iter()
            .any(|s| s.contains("Material liegt außen"))
    );
    // Outer contour (carrier spans the body height) stays plannable.
    let mut outer = inner.clone();
    outer.bounds = Some(Aabb {
        min: DVec3::new(0.0, 0.0, 0.0),
        max: DVec3::new(20.0, 10.0, 17.0),
    });
    assert!(!is_inner_floor_contour(&outer));
}

/// M81 — helix about (50, 50): tool-centre radius `rh`, from z 20.2 down by
/// `depth` at slope `tan_a` (24 segments / turn), then a flat full turn.
fn helix_moves(rh: f64, depth: f64, tan_a: f64) -> Vec<(MotionType, f64, f64, f64)> {
    let mut m = vec![(R, 50.0 + rh, 50.0, 25.0), (F, 50.0 + rh, 50.0, 20.2)];
    let seg_len = 2.0 * std::f64::consts::PI * rh / 24.0;
    let (mut z, mut k) = (20.2_f64, 0usize);
    let z_end = 20.0 - depth;
    while z > z_end + 1e-9 {
        k += 1;
        z = (z - seg_len * tan_a).max(z_end);
        let a = 2.0 * std::f64::consts::PI * (k % 24) as f64 / 24.0;
        m.push((F, 50.0 + rh * a.cos(), 50.0 + rh * a.sin(), z));
    }
    for i in 1..=24 {
        let a = 2.0 * std::f64::consts::PI * ((k + i) % 24) as f64 / 24.0;
        m.push((F, 50.0 + rh * a.cos(), 50.0 + rh * a.sin(), z_end));
    }
    m
}

#[test]
fn m81_helix_judged_by_ramping_angle_and_helix_diameter() {
    let hf = stock_field();
    let tan2 = 2.0_f64.to_radians().tan();
    // Ø10 tool, Dh = 1.5·Dc (path radius 2.5), 6 mm deep at 2° in one run —
    // the old ¼-extent proxy refused this (6 > 0.25·5); stepdown 6 allows it.
    let ok = path(&helix_moves(2.5, 6.0, tan2 * 0.98));
    assert_eq!(check_toolpath_engagement(&ok, &hf, &params(6.0, false)), None);
    // Same helix at 5° > max 2° → too steep.
    let steep = path(&helix_moves(2.5, 6.0, 5.0_f64.to_radians().tan()));
    let v = check_toolpath_engagement(&steep, &hf, &params(6.0, false)).expect("steep");
    assert_eq!(v.kind, ViolationKind::HelixTooSteep, "{v:?}");
    assert!(v.message_de().contains("max. Rampenwinkel"));
    // Dh = 1.2·Dc < min 130 % → helix Ø out of range.
    let small = path(&helix_moves(1.0, 2.0, tan2 * 0.98));
    let v = check_toolpath_engagement(&small, &hf, &params(6.0, false)).expect("small");
    assert_eq!(v.kind, ViolationKind::HelixDiameter, "{v:?}");
    assert!((v.depth_mm - 120.0).abs() < 1.0, "{v:?}");
    // Stepdown still binding on a valid helix.
    let v = check_toolpath_engagement(&ok, &hf, &params(3.0, false)).expect("stepdown");
    assert_eq!(v.kind, ViolationKind::OverStepdown);
}

/// A helix along an offset ring keeps the ring's slivers: a 0.5 µm step
/// turned a little against the helix, twice a turn (Senkstufe Ø14 with a Ø8,
/// 2026-12-18). It does not turn the helix back: still judged as a helix,
/// not as a plunge.
#[test]
fn a_helix_with_slivers_of_its_ring_stays_a_helix() {
    let hf = stock_field();
    let tan2 = 2.0_f64.to_radians().tan();
    let clean = helix_moves(2.5, 6.0, tan2 * 0.98);
    let mut m = Vec::new();
    for (i, &(k, x, y, z)) in clean.iter().enumerate() {
        m.push((k, x, y, z));
        if i >= 2 && z > 14.0 + 1e-9 && i % 12 == 0 {
            let (_, px, py, _) = clean[i - 1];
            let (dx, dy) = (x - px, y - py);
            let l = dx.hypot(dy);
            // 6° against the (counter-clockwise) helix.
            let (c, sn) = (6f64.to_radians().cos(), -(6f64.to_radians().sin()));
            let (ux, uy) = (dx / l, dy / l);
            m.push((F, x + 0.0005 * (c * ux - sn * uy), y + 0.0005 * (sn * ux + c * uy), z - 1e-5));
        }
    }
    assert_eq!(check_toolpath_engagement(&path(&clean), &hf, &params(6.0, false)), None);
    assert_eq!(check_toolpath_engagement(&path(&m), &hf, &params(6.0, false)), None);
}

#[test]
fn m81_key_figure_notes_report_assumptions_and_inconsistencies() {
    use crate::cam::entry_calc::key_figure_notes;
    let mut tool = crate::cam::tool::CuttingToolSpec::end_mill(crate::scene::object_id::ToolId(1), "T", 12.0);
    tool.flute_length = 5.0;
    let n = key_figure_notes(Some(0.25), 6.0, &tool, true);
    assert!(n.iter().all(|l| l.starts_with("Kennzahl:")), "{n:?}");
    assert!(n.iter().any(|l| l.contains("max. Rampenwinkel") && l.contains("Annahme 2.0°")), "{n:?}");
    assert!(n.iter().any(|l| l.contains("auf 2.0° begrenzt")), "{n:?}");
    assert!(n.iter().any(|l| l.contains("min. Helix-Ø")), "{n:?}");
    assert!(n.iter().any(|l| l.contains("Schneidenlänge")), "{n:?}");
    tool.entry_limits.max_ramp_deg = Some(3.0);
    tool.entry_limits.helix_min_pct = Some(140.0);
    tool.entry_limits.helix_max_pct = Some(120.0);
    tool.flute_length = 30.0;
    let n = key_figure_notes(Some(0.01), 6.0, &tool, true);
    assert_eq!(n.len(), 1, "{n:?}");
    assert!(n[0].contains("unstimmig"), "{n:?}");
}

/// Safety distance for entries from outside: a straight descent beside the
/// stock must keep the tool edge that far from it (tool radius 5).
#[test]
fn outside_descent_keeps_the_safety_distance() {
    let hf = stock_field();
    let with = |c: f64| GuardParams { outside_clearance: c, ..params(0.6, false) };
    // Tool centre 10 mm beside the stock edge x = 0 → edge 5 mm away.
    let tp = path(&[(R, -10.0, 50.0, 30.0), (F, -10.0, 50.0, 19.5), (F, 50.0, 50.0, 19.5)]);
    assert_eq!(check_toolpath_engagement(&tp, &hf, &with(4.0)), None);
    let v = check_toolpath_engagement(&tp, &hf, &with(10.0)).expect("too close");
    assert_eq!(v.kind, ViolationKind::OutsideTooClose);
    assert!(v.message_de().contains("Sicherheitsabstand"), "{}", v.message_de());
    // Far enough out (edge 15 mm away): allowed with 10 mm.
    let far = path(&[(R, -20.0, 50.0, 30.0), (F, -20.0, 50.0, 19.5), (F, 50.0, 50.0, 19.5)]);
    assert_eq!(check_toolpath_engagement(&far, &hf, &with(10.0)), None);
}

/// A straight drop through the air far enough beside the stock, then a flat
/// ramp (0.6 mm over 20 mm) that ends with a wall within the safety distance:
/// allowed — only the straight part of a descent keeps the safety distance
/// (bolted_flange Planfräsen ran towards the finished hub and was rejected).
/// The same drop straight down next to that wall is still rejected.
#[test]
fn flat_ramp_after_an_air_drop_may_run_towards_a_wall() {
    let mut hf = stock_field();
    // Strip X 0..12 along the stock edge cleared to z 15; beyond it z 20.
    let mut y = 0.0;
    while y <= 100.0 {
        let mut x = 0.0;
        while x <= 11.4 {
            hf.mill_disk(x, y, 15.0, 0.6);
            x += 0.5;
        }
        y += 0.5;
    }
    let with = GuardParams { outside_clearance: 10.0, ..params(0.6, false) };
    let ramp = path(&[(R, -20.0, 50.0, 30.0), (F, -20.0, 50.0, 15.2), (F, 0.0, 50.0, 14.6), (F, 6.0, 50.0, 14.6)]);
    assert_eq!(check_toolpath_engagement(&ramp, &hf, &with), None);
    let drop = path(&[(R, -8.0, 50.0, 30.0), (F, -8.0, 50.0, 14.6), (F, 6.0, 50.0, 14.6)]);
    let v = check_toolpath_engagement(&drop, &hf, &with).expect("too close");
    assert_eq!(v.kind, ViolationKind::OutsideTooClose);
}

/// In its own kerf beside a wall (field cleared under the tool, wall within
/// the safety distance): a ramp of one stepdown is fine, a straight drop of
/// the same stepdown is not — the wall top no longer counts as the depth.
#[test]
fn descent_in_the_own_kerf_is_judged_by_its_own_drop() {
    let mut hf = stock_field();
    let with = GuardParams { outside_clearance: 10.0, ..params(0.6, false) };
    // Kerf along the stock edge: tool centre at x = 5 (edge 0..10) cut down to z 15.
    let kerf = path(&[(R, 5.0, -10.0, 30.0), (F, 5.0, -10.0, 15.0), (F, 5.0, 110.0, 15.0)]);
    hf.apply_toolpath(&kerf, 1.0, 5.0, 0.5);
    // Ramp 0.6 mm over 20 mm, starting at the kerf floor.
    let ramp = path(&[(R, 5.0, 40.0, 15.0), (F, 5.0, 60.0, 14.4), (F, 5.0, 40.0, 14.4)]);
    assert_eq!(check_toolpath_engagement(&ramp, &hf, &with), None);
    let drop = path(&[(R, 5.0, 40.0, 15.0), (F, 5.0, 40.0, 14.4), (F, 5.0, 60.0, 14.4)]);
    assert!(check_toolpath_engagement(&drop, &hf, &with).is_some());
}

/// Entry from outside (accepted 2026-12-05): straight down beside the stock
/// only with the safety distance to it (rule 3: material within radius +
/// clearance above the level); over the stock never.
#[test]
fn straight_descent_beside_the_stock_needs_the_safety_distance() {
    use crate::cam::engagement_guard::straight_descent_free;
    let hf = stock_field();
    // Ø12, safety distance 12: edge of the tool 2 mm beyond 6 + 12 from y = 0.
    assert!(straight_descent_free(&hf, DVec3::new(50.0, -20.0, 12.0), 6.0, 12.0));
    // Tool beside the stock, but within the safety distance of it.
    assert!(!straight_descent_free(&hf, DVec3::new(50.0, -10.0, 12.0), 6.0, 12.0));
    // Without a safety distance that spot is free.
    assert!(straight_descent_free(&hf, DVec3::new(50.0, -10.0, 12.0), 6.0, 0.0));
    // Over the stock: material under the tool.
    assert!(!straight_descent_free(&hf, DVec3::new(50.0, 50.0, 12.0), 6.0, 12.0));
    // Above the stock top nothing is in the way.
    assert!(straight_descent_free(&hf, DVec3::new(50.0, 50.0, 20.5), 6.0, 12.0));
}

/// Reiben (accepted 2026-12-07): the reamer Ø10 enters at feed. Into solid
/// stock it is a plunge; into a bore pre-drilled Ø9.75 only the allowance
/// ring is the cut and the path passes; pre-drilled only 8 of 15 mm deep it
/// is refused. (The allowance itself is below the field's cell size: its
/// size is the check's, `reaming::predrill_problem`.)
#[test]
fn reaming_passes_only_a_predrilled_bore() {
    use crate::cam::engagement_guard::ThreadRing;
    let ream = path(&[(R, 50.0, 50.0, 30.0), (R, 50.0, 50.0, 21.0), (F, 50.0, 50.0, 5.0), (F, 50.0, 50.0, 21.0), (R, 50.0, 50.0, 30.0)]);
    let mut p = params(0.0, false);
    p.thread_ring = Some(ThreadRing {
        center_world: DVec3::new(50.0, 50.0, 20.0),
        r_in: 5.0 - 0.5 * crate::cam::reaming::MAX_ALLOWANCE_MM,
        r_out: 5.0,
    });
    let solid = stock_field();
    assert!(check_toolpath_engagement(&ream, &solid, &p).is_some(), "reamer into solid stock");
    for (drilled, ok) in [(15.0, true), (8.0, false)] {
        let mut hf = stock_field();
        for i in 0..=30 {
            hf.mill_disk(50.0, 50.0, 20.0 - drilled * i as f64 / 30.0, 0.5 * 9.75);
        }
        let v = check_toolpath_engagement(&ream, &hf, &p);
        assert_eq!(v.is_none(), ok, "pre-drilled {drilled} mm deep: {v:?}");
    }
}

/// 2026-12-15: a pass cutting sideways through the allowance, 3 µm down
/// over 1.6 mm, is no plunge of the allowance's height; a real drop from
/// the same pass still is one.
#[test]
fn a_pass_sinking_slightly_in_material_is_no_plunge() {
    let hf = stock_field();
    let to = |x: f64, z: f64| path(&[(R, -10.0, 50.0, 30.0), (F, -10.0, 50.0, 19.5), (F, 30.0, 50.0, 19.5), (F, x, 50.0, z)]);
    assert_eq!(check_toolpath_engagement(&to(31.6, 19.497), &hf, &params(2.0, false)), None);
    let v = check_toolpath_engagement(&to(31.6, 18.5), &hf, &params(2.0, false)).expect("drop");
    assert_eq!(v.kind, ViolationKind::PlungeIntoMaterial);
    assert!((v.depth_mm - 1.0).abs() < 0.05, "what it went down: {v:?}");
}

/// 2026-12-15: the rows of a relief's ball finishing go down flanks steeper
/// than 1:4, as deep as the roughing left material; links and ramps stay
/// entries, also right after a row.
#[test]
fn a_finishing_row_follows_a_flank_down_a_link_does_not() {
    use crate::cam::toolpath::MoveRole;
    let hf = stock_field();
    // Down 0.9 over 3.6 mm at the end: 1.4 mm below the stock's top.
    let mut tp = path(&[(R, -10.0, 50.0, 30.0), (F, -10.0, 50.0, 19.5), (F, 30.0, 50.0, 19.5), (F, 33.5, 50.0, 18.6)]);
    let with = |d: f64| GuardParams { row_depth: Some(d), ..params(1.0, false) };
    let kind = |tp: &Toolpath, p: &GuardParams| check_toolpath_engagement(tp, &hf, p).map(|v| v.kind);
    assert_eq!(kind(&tp, &with(1.5)), Some(ViolationKind::PlungeIntoMaterial), "not a row");
    tp.points[3].role = MoveRole::Cut;
    assert_eq!(kind(&tp, &with(1.5)), None);
    assert_eq!(kind(&tp, &with(1.2)), Some(ViolationKind::OverStepdown), "deeper than the roughing left");
    assert_eq!(kind(&tp, &params(2.0, false)), Some(ViolationKind::PlungeIntoMaterial), "other operations");
    // A long row slightly down is no run-up for the drop after it.
    let mut tp = path(&[(R, -10.0, 50.0, 30.0), (F, -10.0, 50.0, 19.5), (F, 30.0, 50.0, 19.4), (F, 30.0, 50.0, 18.6)]);
    tp.points[2].role = MoveRole::Cut;
    assert_eq!(kind(&tp, &with(1.5)), Some(ViolationKind::PlungeIntoMaterial), "drop after a row");
}

/// 2026-12-15: a row that turns back begins anew (two layers are not one), a
/// row is judged uphill too, and for a relief a narrow strip at the rim may
/// stand higher than one stepdown — wide material may not.
#[test]
fn relief_rows_by_layer_and_narrow_strips() {
    use crate::cam::toolpath::MoveRole;
    let hf = stock_field();
    let rows = |pts: &[(MotionType, f64, f64, f64)]| {
        let mut tp = path(pts);
        for p in tp.points.iter_mut().skip(2) {
            p.role = MoveRole::Cut;
        }
        tp
    };
    let p = GuardParams { row_depth: Some(1.0), ..params(1.0, false) };
    // 0.5 down on the way out over the stock, as much again on the way back.
    let two = rows(&[(R, -10.0, 50.0, 30.0), (F, -10.0, 50.0, 20.0), (F, 50.0, 50.0, 19.4), (F, -10.0, 50.0, 18.85)]);
    assert_eq!(check_toolpath_engagement(&two, &hf, &p), None);
    // In short steps 2 mm deep: seen although each step clears the next.
    let mut pts = vec![(R, -10.0, 50.0, 30.0), (F, -10.0, 50.0, 18.0)];
    pts.extend((1..200).map(|i| (F, -10.0 + 0.3 * i as f64, 50.0, 18.0 + 0.0001 * i as f64)));
    let v = check_toolpath_engagement(&rows(&pts), &hf, &p).expect("2 mm deep");
    assert_eq!(v.kind, ViolationKind::OverStepdown);
    // Cleared to z 10 along y 50 (Ø10): beside it the cutter meets a strip
    // as wide as it steps over, 10 mm high.
    let mut cut = stock_field();
    let along = |y: f64| path(&[(R, -20.0, y, 30.0), (F, -20.0, y, 10.0), (F, 120.0, y, 10.0)]);
    cut.apply_toolpath_append_with_profile_ex(&along(50.0), 1.0, 5.0, 0.5, RemovalProfile::FlatEnd, Some(DVec3::Z));
    let kind = |gap: f64, strip: Option<f64>| {
        let p = GuardParams { strip_depth: strip, ..params(1.0, false) };
        check_toolpath_engagement(&along(50.0 + gap), &cut, &p).map(|v| v.kind)
    };
    assert_eq!(kind(1.3, Some(10.0)), None, "narrow");
    assert_eq!(kind(1.3, None), Some(ViolationKind::OverStepdown), "other operations");
    assert_eq!(kind(1.3, Some(8.0)), Some(ViolationKind::OverStepdown), "too high");
    assert_eq!(kind(4.0, Some(10.0)), Some(ViolationKind::OverStepdown), "too wide");
}

/// 2026-12-18: a pocket path the engagement guard refuses is computed again
/// with the next smaller cutter that fits. The Ø8 of the Ø14 counterbore is
/// given a minimum helix of 200 % after planning (its helix there is about
/// 165 %): its path is refused, the Ø7 takes over with its own cutting
/// values and gets a path; the note says why.
#[test]
fn a_refused_pocket_path_is_tried_with_the_next_smaller_cutter() {
    use crate::scene::object_id::ToolId;
    let p = Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/testdata/feature_gallery.step"));
    let (mut doc, mut scene) = StepImporter::new(OcctKernel::new()).import(p, 0.2).unwrap();
    let mut engine = CamEngine::new();
    engine.run_recognition(&mut doc).unwrap();
    let mut cam = CamSession::new();
    cam.run_gui_plan_pipeline(&mut engine, &mut scene, doc.bounding_box, true).unwrap();
    let step = engine.features.iter().find(|f| f.name.starts_with("Senkstufe Ø14")).unwrap().id;
    let op = |e: &CamEngine| e.operations.iter().find(|o| o.feature_id == step).unwrap().clone();
    assert_eq!(op(&engine).tool_id, Some(ToolId(10)), "the plan takes the Ø8");
    let stepdown_d8 = op(&engine).stepdown;
    cam.tools.get_mut(&ToolId(10)).unwrap().entry_limits.helix_min_pct = Some(200.0);
    let msg = cam.generate_planned_toolpaths(&mut engine, &mut scene).unwrap();
    let o = op(&engine);
    assert_eq!(o.tool_id, Some(ToolId(9)), "Ø7 instead: {msg} {:?}", o.strategy_notes);
    assert!(o.toolpath_id.is_some(), "{:?}", o.strategy_notes);
    assert!(o.strategy_notes.iter().any(|n| n.starts_with("Fräser gewechselt: Ø8.0 → Ø7.0")), "{:?}", o.strategy_notes);
    assert!(!o.strategy_notes.iter().any(|n| n.starts_with("Bahn verworfen")), "{:?}", o.strategy_notes);
    assert!(msg.contains("Fräser kleiner gewählt"), "{msg}");
    assert!(o.stepdown < stepdown_d8 + 1e-9, "cutting values of the Ø7: {} vs {stepdown_d8}", o.stepdown);
}

use super::*;
use crate::cad::arrange::record_of;
use crate::cad::step_threads::{StepThread, StepThreadSite, StepThreadSpec};
use glam::DVec3;
use opencascade::primitives::Shape;

const AREA: DVec2 = DVec2::new(400.0, 300.0);

fn wait(w: &mut ArrangeWindow) -> Option<PathBuf> {
    for _ in 0..12_000 {
        if let Some(p) = w.poll(AREA) {
            return Some(p);
        }
        if w.job.is_none() {
            return None;
        }
        std::thread::sleep(std::time::Duration::from_millis(50));
    }
    panic!("the worker hangs");
}

/// A plate with a pocket, standing below Z 0 away from its file's zero, and a
/// lower one with a hole.
fn two_parts(dir: &std::path::Path) -> Vec<PathBuf> {
    let (a, b) = (dir.join("halter.step"), dir.join("deckel.step"));
    let body = Shape::box_from_corners(DVec3::new(50.0, 20.0, -20.0), DVec3::new(130.0, 70.0, 0.0));
    let body: Shape = body.subtract(&Shape::box_from_corners(DVec3::new(65.0, 32.0, -8.0), DVec3::new(115.0, 58.0, 1.0))).into();
    Shape::write_all_step(&[body], &a).unwrap();
    let body = Shape::box_from_corners(DVec3::ZERO, DVec3::new(60.0, 40.0, 12.0));
    let body: Shape = body.subtract(&Shape::cylinder(DVec3::new(15.0, 20.0, -1.0), 4.0, DVec3::Z, 14.0)).into();
    Shape::write_all_step(&[body], &b).unwrap();
    vec![a, b]
}

fn import(path: &std::path::Path) -> AppState {
    let importer = crate::cad::step_importer::StepImporter::new(crate::cad::kernel::OcctKernel::new());
    let (doc, scene) = importer.import_posed(path, 0.2, None).unwrap();
    let mut s = AppState::default();
    s.apply_import(doc, scene, None);
    s
}

fn run(s: &mut AppState, cmd: &str) {
    crate::app::commands::run(cmd, s, &mut crate::app::commands::CommandCtx::new(&mut crate::app::commands::NativeDialogs, false));
}

/// Two files, one of them twice and turned → one STEP → import: every body is
/// a part with its name; one plan, its paths and one program for all, and no
/// path runs into any part.
#[test]
fn arranged_parts_are_planned_in_one_run() {
    let dir = tempfile::tempdir().unwrap();
    let ctx = egui::Context::default();
    let mut w = ArrangeWindow::default();
    w.read(two_parts(dir.path()), false, &ctx);
    wait(&mut w);
    assert_eq!((w.rows.len(), w.pieces.len(), w.message.clone()), (2, 2, None));
    assert!((w.rows[0].part.height - 20.0).abs() < 1e-3);
    w.set_count(1, 2, AREA);
    assert!(!w.in_conflict(AREA).contains(&true), "new pieces go to free places");
    w.pieces[2].angle_deg = 30.0;
    w.pieces[2].middle = DVec2::new(200.0, 150.0);
    let hulls: Vec<_> = w.pieces.iter().map(|p| bounds(w.hull(p).into_iter())).collect();
    w.start_writing(AREA, &ctx);
    let path = wait(&mut w).unwrap_or_else(|| panic!("{:?}", w.message));
    assert!(path.ends_with("halter_anordnung1.step"));

    let mut s = import(&path);
    let doc = s.document.as_ref().unwrap();
    let names: Vec<&str> = doc.bodies.iter().map(|b| b.name.as_str()).collect();
    assert_eq!(names, ["halter", "deckel (1)", "deckel (2)"]);
    // All stand on one level, as far apart as in the window.
    let boxes: Vec<_> = doc.bodies.iter().map(|b| b.bounding_box.unwrap()).collect();
    for (b, h) in boxes.iter().zip(&hulls) {
        assert!((b.min.z - boxes[0].min.z).abs() < 0.02, "{boxes:?}");
        assert!(((b.min - boxes[0].min).truncate() - (h.0 - hulls[0].0)).length() < 0.05, "{boxes:?} {hulls:?}");
    }
    assert_eq!(s.unclassified_notice(), None, "every arranged file of one body is a part");
    assert_eq!(s.scene.part_body_ids().len(), 3);

    let mut part = crate::app::commands::stock_aabb_from_model(&s).unwrap();
    part.min -= DVec3::new(15.0, 15.0, 0.0);
    part.max += DVec3::new(15.0, 15.0, 1.0);
    s.cam.set_stock_from_aabb(&mut s.scene, part, 0.0).unwrap();
    s.after_stock_change(None);
    run(&mut s, "plan.auto");
    run(&mut s, "plan.toolpaths");
    let ops: Vec<_> = s.cam_engine.operation_order.iter().filter_map(|o| s.cam_engine.operation(*o)).cloned().collect();
    let planned = |k: usize| {
        let id = s.document.as_ref().unwrap().bodies[k].id;
        ops.iter().filter(|o| o.toolpath_id.is_some() && s.cam_engine.feature(o.feature_id).is_some_and(|f| f.body_id == id)).count()
    };
    // Facing, pocket / hole and contour of each: also the lower ones beside
    // the higher part, whose top facing has to keep off it.
    assert!(ops.iter().all(|o| o.toolpath_id.is_some()), "{}: {:?}", s.status, ops.iter().map(|o| (&o.name, o.toolpath_id, o.strategy_notes.last())).collect::<Vec<_>>());
    // The corners of the first one's pocket are reworked (2027-01-01).
    assert_eq!((0..3).map(planned).collect::<Vec<_>>(), [4, 3, 3]);
    // Measured on the paths themselves: no cutter in another part.
    let shift = {
        let b = crate::app::commands::stock_aabb_from_model(&s).unwrap();
        b.min.truncate() - hulls.iter().fold(DVec2::INFINITY, |a, h| a.min(h.0))
    };
    let outlines: Vec<Vec<(f64, f64)>> = w.pieces.iter().map(|p| w.hull(p).iter().map(|q| (q.x + shift.x, q.y + shift.y)).collect()).collect();
    let floor = crate::app::commands::stock_aabb_from_model(&s).unwrap().min.z;
    for o in &ops {
        let r = s.cam.tools[&o.tool_id.unwrap()].diameter * 0.5;
        for q in &s.cam.toolpaths[&o.toolpath_id.unwrap()].points {
            for (k, ring) in outlines.iter().enumerate() {
                let own = s.cam_engine.feature(o.feature_id).unwrap().body_id == s.document.as_ref().unwrap().bodies[k].id;
                let top = floor + w.rows[w.pieces[k].row].part.height;
                let at = (q.position.x, q.position.y);
                if own || q.position.z > top - 0.01 {
                    continue;
                }
                let d = if crate::geometry::polygon::contains(ring, at) { 0.0 } else { crate::geometry::polygon::edge_distance(ring, at) };
                assert!(d > r - 0.02, "{} at {:?}: {d} from part {k}", o.name, q.position);
            }
        }
    }
    for o in ops.iter().filter(|o| o.toolpath_id.is_some()) {
        s.cam.active_toolpath = o.toolpath_id;
        let report = s.cam.scan_active_path_collisions(Some(&s.cam_engine), &s.scene, false).unwrap().clone();
        // (Pecking in its own hole, and on the bare table round the parts: as
        // for a single part.)
        use crate::cam::collision::CollisionKind as K;
        let odd: Vec<_> = report.hits.iter().filter(|h| !matches!(h.kind, K::RapidGougeSurface | K::TipInMachineTable)).collect();
        assert!(odd.is_empty(), "{}: {}: {odd:?}", o.name, report.summary());
    }
    let g = crate::app::commands::build_program(&mut s, false).unwrap_or_else(|e| panic!("{e:?}"));
    assert!(g.lines().count() > 50);
    // The next one gets a name of its own.
    w.start_writing(AREA, &ctx);
    assert!(wait(&mut w).unwrap().ends_with("halter_anordnung2.step"));
}

/// Too close, crossing or off the area: marked and not written. Laid out by
/// itself all are right; what finds no room lies beside the area.
#[test]
fn a_wrong_arrangement_is_not_written() {
    let dir = tempfile::tempdir().unwrap();
    let ctx = egui::Context::default();
    let mut w = ArrangeWindow::default();
    w.read(two_parts(dir.path()), false, &ctx);
    wait(&mut w);
    let good = w.pieces.clone();
    let (a, b) = (w.rows[0].bounds(), w.rows[1].bounds());
    let touch = (a.1.x - a.0.x + b.1.x - b.0.x) * 0.5;
    for (off, bad) in [(0.0, true), (touch + 14.9, true), (touch + 15.1, false)] {
        w.pieces[0].middle = DVec2::new(100.0, 100.0);
        w.pieces[1].middle = DVec2::new(100.0 + off, 100.0);
        assert_eq!(w.in_conflict(AREA), [bad; 2], "{off}");
    }
    w.pieces[1].middle = DVec2::new(AREA.x, 200.0);
    assert_eq!(w.in_conflict(AREA), [false, true]);
    w.start_writing(AREA, &ctx);
    assert!(w.job.is_none() && !dir.path().join("halter_anordnung1.step").exists());
    w.pieces = good;
    w.set_count(0, 4, AREA);
    w.start_layout(AREA, &ctx);
    wait(&mut w);
    assert_eq!((w.count(0), w.count(1), w.message.clone()), (4, 1, None));
    assert!(!w.in_conflict(AREA).contains(&true), "{:?}", w.pieces);
    w.set_count(0, 40, AREA);
    w.start_layout(AREA, &ctx);
    wait(&mut w);
    assert!(w.count(0) == 40 && w.in_conflict(AREA).contains(&true) && w.message.is_some());
    // A file changed after it was read is not taken.
    w.set_count(0, 1, AREA);
    w.start_layout(AREA, &ctx);
    wait(&mut w);
    std::fs::copy(dir.path().join("deckel.step"), dir.path().join("halter.step")).unwrap();
    w.start_writing(AREA, &ctx);
    assert!(wait(&mut w).is_none() && w.message.as_ref().is_some_and(|m| m.contains("halter.step")), "{:?}", w.message);
    assert!(!dir.path().join("halter_anordnung1.step").exists());
    w.remove_row(0);
    assert_eq!((w.rows.len(), w.count(0), w.pieces.len()), (1, 1, 1));
}

/// Thread callouts of the files come along to where the parts lie; bodies of
/// a file with several stay for the user to say; an arrangement can itself be
/// arranged; a relief is refused.
#[test]
fn an_arrangement_keeps_threads_and_open_roles() {
    let dir = tempfile::tempdir().unwrap();
    let files = two_parts(dir.path());
    let pair = dir.path().join("paar.step");
    Shape::write_all_step(&[Shape::box_from_corners(DVec3::ZERO, DVec3::splat(10.0)), Shape::box_from_corners(DVec3::new(20.0, 0.0, 0.0), DVec3::new(30.0, 10.0, 10.0))], &pair).unwrap();
    let part = |f: &PathBuf, angle_deg: f64, at: [f64; 2]| PartAt { file: f.clone(), hash: arrange::read_part(f, DQuat::IDENTITY).unwrap().hash, turn: DQuat::IDENTITY, angle_deg, at };
    let inner = arrange::write_parts(vec![part(&files[1], 0.0, [0.0, 0.0])], None).unwrap();
    // A callout as a source file brings it (here in the record of one).
    let mut r = record_of(&inner).unwrap();
    r.threads.threads.push(StepThread {
        spec: StepThreadSpec { series: Default::default(), nominal_d: 8.0, pitch: 1.25, pitch_assumed: false, count: 1, text: Some("M8*/ ü".into()), class: None, right_hand: false },
        sites: vec![StepThreadSite { point: DVec3::new(15.0, 20.0, 12.0), dir: DVec3::Z, radius: 4.0, length: None }],
    });
    let text = std::fs::read_to_string(&inner).unwrap();
    let plain = format!("ISO-10303-21;\n{}", text.split_once("*/\n").unwrap().1);
    std::fs::write(&inner, arrange::with_record(&plain, &r).unwrap()).unwrap();
    assert_eq!(record_of(&inner), Some(r));

    let out = arrange::write_parts(vec![part(&inner, 90.0, [200.0, 100.0]), part(&pair, 0.0, [0.0, 0.0])], None).unwrap();
    let scan = crate::cad::step_threads::scan_file(&out).unwrap();
    assert_eq!(scan.threads.len(), 1);
    assert!((scan.threads[0].sites[0].point - DVec3::new(180.0, 115.0, 12.0)).length() < 1e-9 && !scan.threads[0].spec.right_hand);
    let s = import(&out);
    assert!(s.cam_engine.features.iter().any(|f| f.step_thread.as_ref().is_some_and(|t| t.nominal_d == 8.0 && !t.right_hand)));
    assert_eq!(s.scene.bodies_with_role(crate::scene::object::BodyRole::Unclassified).len(), 2, "the pair");
    // Every other STEP has no record.
    assert_eq!(record_of(&pair), None);

    // A part in an assembly's shell, with thread callouts of its own.
    let nist = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/nist/nist_ctc_04_asme1_ap242-e1.stp");
    let own = crate::cad::step_threads::scan_file(&nist).unwrap().threads;
    let copy = dir.path().join("nist.stp");
    std::fs::copy(&nist, &copy).unwrap();
    let out = arrange::write_parts(vec![part(&copy, 30.0, [0.0, 0.0]), part(&copy, 0.0, [2000.0, 0.0])], None).unwrap();
    assert!(!own.is_empty());
    assert_eq!(crate::cad::step_threads::scan_file(&out).unwrap().threads.len(), 2 * own.len());
    let r = record_of(&out).unwrap();
    assert!(r.bodies.len() == 2 && r.bodies.iter().all(|b| b.part) && r.bodies[1].name == "nist (2)", "{:?}", r.bodies);

    let relief = dir.path().join("bild_relief.step");
    std::fs::copy(&pair, &relief).unwrap();
    std::fs::write(dir.path().join("bild_relief.stl"), b"solid").unwrap();
    assert_eq!(arrange::read_part(&relief, DQuat::IDENTITY).unwrap_err(), t!("arrange.relief").to_string());
}

/// Dragged with the mouse, a piece follows the pointer; by its handle it
/// turns; the window asks for nothing by itself.
#[test]
fn pieces_are_moved_and_turned_with_the_mouse() {
    let dir = tempfile::tempdir().unwrap();
    let ctx = egui::Context::default();
    crate::ui::theme::apply(&ctx);
    let mut s = AppState::default();
    s.arrange.read(two_parts(dir.path()), false, &ctx);
    wait(&mut s.arrange);
    s.arrange.open = true;
    s.arrange.area = Some(AREA);
    s.arrange.pieces[0].middle = DVec2::new(150.0, 150.0);
    s.arrange.pieces[1].middle = DVec2::new(330.0, 250.0);
    let frame = |s: &mut AppState, events: Vec<egui::Event>| {
        let input = egui::RawInput { screen_rect: Some(egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(1400.0, 1000.0))), events, ..Default::default() };
        let mut shapes = Vec::new();
        let out = ctx.run(input, |ctx| assert!(show(ctx, s, false).is_none()));
        shapes.extend(out.shapes);
        shapes
    };
    for _ in 0..3 {
        frame(&mut s, vec![]);
    }
    // Where the pieces are drawn: their filled outlines, in order.
    let drawn = |shapes: &[egui::epaint::ClippedShape]| -> Vec<egui::Rect> {
        shapes
            .iter()
            .filter_map(|c| match &c.shape {
                egui::Shape::Path(p) if p.closed && p.points.len() == 4 && p.fill != egui::Color32::TRANSPARENT => Some(egui::Rect::from_points(&p.points)),
                _ => None,
            })
            .collect()
    };
    let shapes = frame(&mut s, vec![]);
    // The outlines stand out from the ground they are drawn on.
    let ground = ctx.style().visuals.extreme_bg_color;
    let light = |c: egui::Color32| c.r().max(c.g()).max(c.b()) as i32;
    let outlines: Vec<egui::Color32> = shapes
        .iter()
        .filter_map(|c| match &c.shape {
            egui::Shape::Path(p) if p.closed && p.points.len() == 4 && p.fill != egui::Color32::TRANSPARENT => match p.stroke.color {
                egui::epaint::ColorMode::Solid(c) => Some(c),
                _ => None,
            },
            _ => None,
        })
        .collect();
    assert!(outlines.len() >= 2 && outlines.iter().all(|c| light(*c) - light(ground) > 100), "{outlines:?} on {ground:?}");
    let at = drawn(&shapes);
    let big = at.iter().copied().max_by(|a, b| a.area().total_cmp(&b.area())).unwrap();
    let per_mm = big.width() / 80.0;
    let button = |pos, pressed| egui::Event::PointerButton { pos, button: egui::PointerButton::Primary, pressed, modifiers: Default::default() };
    let drag = |s: &mut AppState, from: egui::Pos2, to: egui::Pos2| {
        frame(s, vec![egui::Event::PointerMoved(from)]);
        frame(s, vec![button(from, true)]);
        for k in 1..=5 {
            frame(s, vec![egui::Event::PointerMoved(from + (to - from) * (k as f32 / 5.0))]);
        }
        frame(s, vec![button(to, false)]);
        frame(s, vec![]);
    };
    drag(&mut s, big.center(), big.center() + egui::vec2(20.0, -10.0) * per_mm);
    let p = s.arrange.pieces[0];
    assert!((p.middle - DVec2::new(170.0, 160.0)).length() < 0.5 && s.arrange.marked == [0], "{p:?}");
    let big = big.translate(egui::vec2(20.0, -10.0) * per_mm);
    drag(&mut s, big.center_top() - egui::vec2(0.0, 16.0), big.center() - egui::vec2(90.0, 1.0));
    let q = s.arrange.pieces[0];
    assert!((q.angle_deg - 90.0).abs() < 1e-9 && q.middle == p.middle, "{q:?}");
    // Beside the pieces: nothing moves.
    let before = s.arrange.pieces.clone();
    drag(&mut s, big.center() + egui::vec2(0.0, 100.0) * per_mm, big.center());
    assert_eq!((s.arrange.pieces.clone(), s.arrange.marked.clone()), (before, vec![]));
    assert!(s.arrange.open && s.arrange.job.is_none());
}

/// Only what is marked goes, of whatever files; several are marked with Ctrl,
/// a frame or from the list, and go, move and are duplicated together.
#[test]
fn pieces_are_duplicated_and_removed_by_named_buttons() {
    let dir = tempfile::tempdir().unwrap();
    let ctx = egui::Context::default();
    crate::ui::theme::apply(&ctx);
    let mut s = AppState::default();
    s.arrange.read(two_parts(dir.path()), false, &ctx);
    wait(&mut s.arrange);
    s.arrange.open = true;
    s.arrange.area = Some(AREA);
    let frame = |s: &mut AppState, events: Vec<egui::Event>| -> Vec<(String, egui::Rect)> {
        let input = egui::RawInput { screen_rect: Some(egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(1400.0, 1000.0))), events, ..Default::default() };
        let out = ctx.run(input, |ctx| assert!(show(ctx, s, false).is_none()));
        out.shapes.into_iter().filter_map(|c| if let egui::Shape::Text(t) = c.shape { Some((t.galley.text().to_string(), t.visual_bounding_rect())) } else { None }).collect()
    };
    let ctrl = egui::Modifiers { ctrl: true, command: true, ..Default::default() };
    let press = |s: &mut AppState, from: egui::Pos2, to: egui::Pos2, button: egui::PointerButton, modifiers: egui::Modifiers| {
        let b = |pos, pressed| egui::Event::PointerButton { pos, button, pressed, modifiers };
        let with = |s: &mut AppState, e: egui::Event| {
            let input = egui::RawInput { screen_rect: Some(egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(1400.0, 1000.0))), events: vec![e], modifiers, ..Default::default() };
            let _ = ctx.run(input, |ctx| assert!(show(ctx, s, false).is_none()));
        };
        with(s, egui::Event::PointerMoved(from));
        with(s, b(from, true));
        if from != to {
            for k in 1..=4 {
                with(s, egui::Event::PointerMoved(from + (to - from) * (k as f32 / 4.0)));
            }
        }
        with(s, b(to, false));
    };
    const LEFT: egui::PointerButton = egui::PointerButton::Primary;
    // The `n`-th text `what` from the top, clicked.
    let click = |s: &mut AppState, what: &str, n: usize, modifiers: egui::Modifiers| {
        for _ in 0..3 {
            frame(s, vec![]);
        }
        let mut at: Vec<_> = frame(s, vec![]).into_iter().filter(|t| t.0 == what).map(|t| t.1.center()).collect();
        at.sort_by(|a, b| a.y.total_cmp(&b.y));
        let pos = *at.get(n).unwrap_or_else(|| panic!("{what} {n}: {at:?}"));
        press(s, pos, pos, LEFT, modifiers);
    };
    // Where a point of the area is drawn: the outlines tell.
    let outlines = |s: &mut AppState| -> Vec<egui::Rect> {
        let input = egui::RawInput { screen_rect: Some(egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(1400.0, 1000.0))), ..Default::default() };
        let out = ctx.run(input, |ctx| assert!(show(ctx, s, false).is_none()));
        let want = s.arrange.pieces.len();
        let all: Vec<_> = out.shapes.iter().filter_map(|c| match &c.shape {
            egui::Shape::Path(p) if p.closed && p.points.len() == 4 && p.fill != egui::Color32::TRANSPARENT => Some(egui::Rect::from_points(&p.points)),
            _ => None,
        }).collect();
        assert!(all.len() >= want);
        all[all.len() - want..].to_vec()
    };
    let plain = egui::Modifiers::default();
    let counts = |s: &AppState| (0..s.arrange.rows.len()).map(|i| s.arrange.count(i)).collect::<Vec<_>>();
    let (more, less) = (t!("arrange.duplicate"), t!("arrange.remove"));
    // Nothing marked: nothing to take away.
    click(&mut s, less, 0, plain);
    assert_eq!(counts(&s), [1, 1]);
    // From the list one more of each file, then a layout with room.
    click(&mut s, more, 0, plain);
    click(&mut s, more, 1, plain);
    assert_eq!(counts(&s), [2, 2]);
    for (p, at) in s.arrange.pieces.iter_mut().zip([[60.0, 60.0], [330.0, 60.0], [60.0, 230.0], [330.0, 230.0]]) {
        p.middle = DVec2::from(at);
    }
    s.arrange.pieces[2].angle_deg = 90.0;
    let rows: Vec<usize> = s.arrange.pieces.iter().map(|p| p.row).collect();
    assert_eq!(rows, [0, 1, 0, 1]);
    let at = outlines(&mut s);
    // One, and with Ctrl another of a different file; again takes it out.
    press(&mut s, at[1].center(), at[1].center(), LEFT, plain);
    press(&mut s, at[2].center(), at[2].center(), LEFT, ctrl);
    assert_eq!(s.arrange.marked, [1, 2]);
    press(&mut s, at[1].center(), at[1].center(), LEFT, ctrl);
    assert_eq!(s.arrange.marked, [2]);
    press(&mut s, at[1].center(), at[1].center(), LEFT, ctrl);
    // Dragged by one of them both move, by the same.
    let before = s.arrange.pieces.clone();
    press(&mut s, at[1].center(), at[1].center() + egui::vec2(-20.0, 0.0), LEFT, plain);
    let by: Vec<DVec2> = s.arrange.pieces.iter().zip(&before).map(|(a, b)| a.middle - b.middle).collect();
    assert!(by[0] == DVec2::ZERO && by[3] == DVec2::ZERO && by[1].x < -5.0 && (by[1] - by[2]).length() < 1e-9, "{by:?}");
    // One more of each, turned the same way, marked and free of the others.
    click(&mut s, more, 2, plain);
    assert_eq!((counts(&s), s.arrange.marked.clone()), (vec![3, 3], vec![4, 5]));
    assert!(s.arrange.pieces[5].angle_deg == 90.0 && s.arrange.pieces[4].row == 1 && s.arrange.pieces[5].was.is_none());
    let kept = s.arrange.pieces[..4].to_vec();
    click(&mut s, less, 0, plain);
    assert_eq!((s.arrange.pieces.clone(), s.arrange.marked.clone()), (kept.clone(), vec![]), "only the marked ones go");
    // A frame round the two on the left; the menu of the right button.
    let at = outlines(&mut s);
    press(&mut s, at[2].union(at[0]).left_top() - egui::vec2(3.0, 3.0), at[2].union(at[0]).right_bottom() + egui::vec2(4.0, 4.0), LEFT, plain);
    s.arrange.marked.sort();
    let framed = s.arrange.marked.clone();
    assert!(framed.contains(&0) && !framed.contains(&3), "{framed:?}");
    press(&mut s, at[3].center(), at[3].center(), egui::PointerButton::Secondary, plain);
    assert_eq!(s.arrange.marked, [3]);
    let shown = frame(&mut s, vec![]).iter().filter(|t| t.0 == less).count();
    assert_eq!(shown, 2, "below the view and in the menu");
    click(&mut s, t!("arrange.auto"), 0, plain);
    if s.arrange.job.is_none() {
        // The first click only closed the menu.
        click(&mut s, t!("arrange.auto"), 0, plain);
    }
    wait(&mut s.arrange);
    assert!(counts(&s) == [2, 2] && !s.arrange.in_conflict(AREA).contains(&true));
    // All of a file from its name in the list; the other stays.
    click(&mut s, "deckel.step", 0, plain);
    assert!(s.arrange.marked.len() == 2 && s.arrange.marked.iter().all(|i| s.arrange.pieces[*i].row == 1));
    click(&mut s, less, 0, plain);
    assert_eq!((counts(&s), s.arrange.rows[0].name()), (vec![2], "halter.step".to_string()));
}

/// „Datei hinzufügen“ without the window: a free place beside the part, one
/// file that is written again, roles and the side laid down kept, a second
/// piece of the same file; a file that cannot be read changes nothing.
#[test]
fn a_file_is_added_beside_the_part() {
    struct Pick(Vec<PathBuf>, crate::app::commands::Answer);
    impl crate::app::commands::FileDialogs for Pick {
        fn pick_step(&mut self) -> Option<PathBuf> {
            None
        }
        fn pick_parts(&mut self) -> Vec<PathBuf> {
            self.0.clone()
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
        fn confirm(&mut self, _: &str) -> crate::app::commands::Answer {
            self.1
        }
    }
    use crate::app::commands::{Answer, CommandCtx, UiRequest};
    let dir = tempfile::tempdir().unwrap();
    let files: Vec<PathBuf> = two_parts(dir.path()).iter().map(|f| f.canonicalize().unwrap()).collect();
    let ctx = egui::Context::default();
    let importer = crate::cad::step_importer::StepImporter::new(crate::cad::kernel::OcctKernel::new());
    let load = |s: &mut AppState, path: &std::path::Path, pose: Option<DMat4>| {
        let (doc, scene) = importer.import_posed(path, 0.2, pose).unwrap();
        s.last_path = Some(path.to_path_buf());
        s.apply_import(doc, scene, pose);
    };
    let add = |s: &mut AppState, file: &PathBuf, a: Answer| {
        let mut d = Pick(vec![file.clone()], a);
        let mut c = CommandCtx::new(&mut d, false);
        crate::app::commands::run("file.add_parts", s, &mut c);
        c.requests
    };
    // The frames of the program until all is done.
    let frames = |s: &mut AppState| -> Option<PathBuf> {
        for _ in 0..12_000 {
            let mut out = None;
            let _ = ctx.run(Default::default(), |ctx| out = out.take().or(show(ctx, s, false)));
            if out.is_some() || !s.arrange.busy() {
                return out;
            }
            std::thread::sleep(std::time::Duration::from_millis(20));
        }
        panic!("the worker hangs");
    };
    let names = |s: &AppState| s.document.as_ref().unwrap().bodies.iter().map(|b| b.name.clone()).collect::<Vec<_>>();
    let mut s = AppState::default();
    // Nothing loaded: just opened.
    assert!(matches!(add(&mut s, &files[0], Answer::Yes).as_slice(), [UiRequest::OpenStep(p)] if *p == files[0]));

    // Laid on a side: 80 × 50 × 20 stands 80 × 20 × 50.
    let side = DMat4::from_rotation_x(std::f64::consts::FRAC_PI_2);
    load(&mut s, &files[0], Some(side));
    s.scene.set_body_role(s.scene.objects.iter().find(|o| o.cad_body_id.is_some()).unwrap().id, BodyRole::Fixture);
    assert!(add(&mut s, &files[1], Answer::Yes).is_empty());
    let first = frames(&mut s).unwrap_or_else(|| panic!("{}", s.status));
    assert!(first.ends_with("halter_anordnung1.step") && !s.arrange.open);
    load(&mut s, &first, None);
    assert_eq!(names(&s), ["halter", "deckel"]);
    let boxes: Vec<_> = s.document.as_ref().unwrap().bodies.iter().map(|b| b.bounding_box.unwrap()).collect();
    assert!((boxes[0].max - boxes[0].min - DVec3::new(80.0, 20.0, 50.0)).length() < 0.05, "{boxes:?}");
    let apart = (boxes[0].min - boxes[1].max).max(boxes[1].min - boxes[0].max);
    assert!(apart.x.max(apart.y) > 14.99 && (boxes[0].min.z - boxes[1].min.z).abs() < 0.02, "{boxes:?}");
    let roles = |s: &AppState| s.body_role_records().iter().map(|r| r.role).collect::<Vec<_>>();
    assert_eq!(roles(&s), [BodyRole::Fixture, BodyRole::FinishedPart]);

    // With a stock it asks. Then the same file again, over the same arrangement.
    run(&mut s, "stock.from_model");
    assert!(s.cam.stock.is_some());
    add(&mut s, &files[1], Answer::No);
    assert!(!s.arrange.busy() && s.question.is_none());
    add(&mut s, &files[1], Answer::Ask);
    assert!(!s.arrange.busy() && s.question.is_some());
    s.answer_question(true);
    assert_eq!(frames(&mut s), Some(first.clone()));
    load(&mut s, &first, None);
    assert_eq!(names(&s), ["halter", "deckel (1)", "deckel (2)"]);
    assert_eq!(roles(&s), [BodyRole::Fixture, BodyRole::FinishedPart, BodyRole::FinishedPart]);

    // A file that is none: the error is shown, nothing written.
    let bad = dir.path().join("kaputt.step");
    std::fs::write(&bad, "nichts").unwrap();
    let before = std::fs::read(&first).unwrap();
    add(&mut s, &bad, Answer::Yes);
    assert_eq!(frames(&mut s), None);
    assert!(s.show_error_modal && s.error.as_ref().is_some_and(|e| e.contains("kaputt.step")), "{:?}", s.error);
    assert_eq!(std::fs::read(&first).unwrap(), before);

    // Another session, the arrangement turned a quarter: its pieces come back
    // from the file; that one is not this session's and stays.
    let mut s = AppState::default();
    load(&mut s, &first, Some(DMat4::from_rotation_z(std::f64::consts::FRAC_PI_2)));
    s.arrange.open = true;
    assert_eq!(frames(&mut s), None);
    while s.arrange.job.is_some() {
        assert_eq!(frames(&mut s), None);
        std::thread::sleep(std::time::Duration::from_millis(20));
    }
    assert_eq!(s.arrange.rows.iter().map(|r| r.file.clone()).collect::<Vec<_>>(), files);
    assert_eq!(s.arrange.pieces.iter().map(|p| (p.row, p.was)).collect::<Vec<_>>(), [(0, Some(0)), (1, Some(1)), (1, Some(2))]);
    assert!(s.arrange.pieces.iter().all(|p| (p.angle_deg - 90.0).abs() < 1e-6));
    s.arrange.open = false;
    add(&mut s, &files[0], Answer::Yes);
    let second = frames(&mut s).unwrap();
    assert!(second.ends_with("halter_anordnung2.step"));
    assert_eq!(std::fs::read(&first).unwrap(), before);

    // One part goes, the others stay in their places with their roles.
    load(&mut s, &second, None);
    assert_eq!(names(&s), ["halter (1)", "deckel (1)", "deckel (2)", "halter (2)"]);
    let ids: Vec<_> = s.document.as_ref().unwrap().bodies.iter().map(|b| b.id).collect();
    s.scene.set_body_role(s.scene.objects.iter().find(|o| o.cad_body_id == Some(ids[2])).unwrap().id, BodyRole::Fixture);
    let places: Vec<_> = s.arrange.pieces.iter().map(|p| p.middle).collect();
    s.ask_drop_parts(&ids[..1]);
    s.answer_question(false);
    assert!(!s.arrange.busy() && s.document.is_some());
    s.ask_drop_parts(&ids[..1]);
    assert!(matches!(&s.question, Some(crate::app::state::Question::DropParts { names, .. }) if names == "halter (1)"));
    s.answer_question(true);
    assert_eq!(frames(&mut s), Some(second.clone()));
    load(&mut s, &second, None);
    assert_eq!(names(&s), ["deckel (1)", "deckel (2)", "halter"]);
    assert_eq!(roles(&s), [BodyRole::FinishedPart, BodyRole::Fixture, BodyRole::FinishedPart]);
    assert_eq!(s.arrange.pieces.iter().map(|p| p.middle).collect::<Vec<_>>(), places[1..]);
    // All of them: the question for the whole model.
    let ids: Vec<_> = s.document.as_ref().unwrap().bodies.iter().map(|b| b.id).collect();
    s.ask_drop_parts(&ids);
    assert!(s.confirm_remove_model && s.question.is_none());
}

/// One part planned anew leaves the operations of the others (also the ones
/// changed by hand) and the paths before the first change; part by part the
/// paths are made and exported like by tool.
#[test]
fn one_part_is_planned_and_the_parts_go_one_after_the_other() {
    let dir = tempfile::tempdir().unwrap();
    let files = two_parts(dir.path());
    let part = |f: &PathBuf, at: [f64; 2]| PartAt { file: f.clone(), hash: arrange::read_part(f, DQuat::IDENTITY).unwrap().hash, turn: DQuat::IDENTITY, angle_deg: 0.0, at };
    let path = arrange::write_parts(vec![part(&files[0], [0.0, 0.0]), part(&files[1], [160.0, 20.0])], None).unwrap();
    let mut s = import(&path);
    let mut stock = crate::app::commands::stock_aabb_from_model(&s).unwrap();
    stock.min -= DVec3::new(15.0, 15.0, 0.0);
    stock.max += DVec3::new(15.0, 15.0, 1.0);
    s.cam.set_stock_from_aabb(&mut s.scene, stock, 0.0).unwrap();
    s.after_stock_change(None);
    let bodies: Vec<_> = s.document.as_ref().unwrap().bodies.iter().map(|b| b.id).collect();
    let body_of = |s: &AppState, o: crate::scene::object_id::OperationId| s.cam_engine.feature(s.cam_engine.operation(o).unwrap().feature_id).unwrap().body_id;
    let of = |s: &AppState, k: usize| s.cam_engine.operation_order.iter().copied().filter(|o| body_of(s, *o) == bodies[k]).collect::<Vec<_>>();
    let select = |s: &mut AppState, k: usize| {
        let id = s.scene.objects.iter().find(|o| o.cad_body_id == Some(bodies[k])).unwrap().id;
        s.scene.selection = vec![id];
    };

    // Nothing selected: nothing planned. Then only the second part.
    s.scene.selection.clear();
    run(&mut s, "plan.part");
    assert!(s.cam_engine.operations.is_empty());
    select(&mut s, 1);
    run(&mut s, "plan.part");
    assert_eq!((of(&s, 0).len(), of(&s, 1).len()), (0, 3), "{}", s.status);
    assert_eq!(s.cam_engine.parts_in_plan(), 1);
    select(&mut s, 0);
    run(&mut s, "plan.part");
    // (With Ecken nacharbeiten in its pocket, 2027-01-01.)
    assert_eq!((of(&s, 0).len(), of(&s, 1).len()), (4, 3), "{}", s.status);
    assert!(s.cam_engine.setups.iter().map(|x| x.operation_ids.len()).sum::<usize>() == 7);

    // By tool the parts take turns; part by part they do not.
    let turns = |s: &AppState| s.cam_engine.operation_order.windows(2).filter(|w| body_of(s, w[0]) != body_of(s, w[1])).count();
    assert!(turns(&s) > 1);
    s.order_part_by_part(true);
    assert_eq!(turns(&s), 1);
    let kept = s.cam_engine.snapshot();
    assert!(kept.part_by_part);
    run(&mut s, "plan.toolpaths");
    assert!(s.cam_engine.operations.iter().all(|o| o.toolpath_id.is_some()), "{}: {:?}", s.status, s.cam_engine.operations.iter().map(|o| (&o.name, o.toolpath_id, o.strategy_notes.last())).collect::<Vec<_>>());
    assert_eq!(body_of(&s, s.cam_engine.operation_order[0]), bodies[0], "in the order of the file");
    let program = crate::app::commands::build_program(&mut s, false).unwrap_or_else(|e| panic!("{e:?}"));
    assert!(program.lines().count() > 50);

    // The second part anew: the first one, cut before it, keeps operations,
    // changed values and paths.
    let first = of(&s, 0);
    let old = of(&s, 1);
    s.cam_engine.operation_mut(first[1]).unwrap().feed_rate = 123.0;
    let paths: Vec<_> = first.iter().map(|o| s.cam_engine.operation(*o).unwrap().toolpath_id).collect();
    select(&mut s, 1);
    run(&mut s, "plan.part");
    assert_eq!(of(&s, 0), first);
    assert_eq!(first.iter().map(|o| s.cam_engine.operation(*o).unwrap().toolpath_id).collect::<Vec<_>>(), paths);
    assert_eq!(s.cam_engine.operation(first[1]).unwrap().feed_rate, 123.0);
    let new = of(&s, 1);
    assert!(new.len() == 3 && new.iter().all(|o| !old.contains(o) && s.cam_engine.operation(*o).unwrap().toolpath_id.is_none()));
    // The first part anew: the paths of the one after it are outdated.
    run(&mut s, "plan.toolpaths");
    assert!(new.iter().all(|o| s.cam_engine.operation(*o).unwrap().toolpath_id.is_some()), "{}", s.status);
    select(&mut s, 0);
    run(&mut s, "plan.part");
    assert_eq!(of(&s, 1), new);
    assert!(new.iter().all(|o| s.cam_engine.operation(*o).unwrap().toolpath_id.is_none()), "{}", s.status);
    // Moved by hand, the parts stay one after the other.
    let last = *s.cam_engine.operation_order.last().unwrap();
    let up = of(&s, 1)[1];
    if s.cam_engine.move_operation(last, Some(up)).is_ok() {
        assert!(s.cam_engine.manual_order && turns(&s) == 1);
    }
    s.order_part_by_part(false);
    assert!(!s.cam_engine.manual_order && turns(&s) > 1);

    // In the browser: by tool each row names its part; a click on „Teil für
    // Teil“ puts the rows below a heading per part.
    let ctx = egui::Context::default();
    crate::ui::theme::apply(&ctx);
    s.browser_tab = crate::app::state::BrowserTab::Setup;
    let card = egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(500.0, 1100.0));
    let texts = |s: &mut AppState, events: Vec<egui::Event>| {
        let input = egui::RawInput { screen_rect: Some(egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(900.0, 1200.0))), events, ..Default::default() };
        let out = ctx.run(input, |ctx| crate::ui::model_tree::show(ctx, s, card, 1100.0, card));
        out.shapes
            .into_iter()
            .filter_map(|c| match c.shape {
                egui::Shape::Text(t) => Some((t.galley.text().to_string(), t.visual_bounding_rect())),
                _ => None,
            })
            .collect::<Vec<_>>()
    };
    texts(&mut s, vec![]);
    let seen = texts(&mut s, vec![]);
    let count = |seen: &[(String, egui::Rect)], what: &str| seen.iter().filter(|t| t.0.contains(what)).count();
    let heading = format!("halter ({})", of(&s, 0).len());
    assert_eq!((count(&seen, "halter · "), count(&seen, "deckel · "), count(&seen, &heading)), (4, 3, 0), "{seen:?}");
    let pos = seen.iter().find(|t| t.0 == t!("tree.by_part")).unwrap_or_else(|| panic!("{seen:?}")).1.center();
    let button = |pressed| egui::Event::PointerButton { pos, button: egui::PointerButton::Primary, pressed, modifiers: Default::default() };
    texts(&mut s, vec![egui::Event::PointerMoved(pos)]);
    texts(&mut s, vec![button(true)]);
    texts(&mut s, vec![button(false)]);
    assert!(s.cam_engine.part_by_part && turns(&s) == 1);
    let seen = texts(&mut s, vec![]);
    assert_eq!((count(&seen, &heading), count(&seen, "deckel (3)"), count(&seen, "halter · ")), (1, 1, 0), "{seen:?}");
}

/// A raw block per part: air between them, each operation stays at its own
/// block, jaws on every block, and with a zero per block each is written in
/// its own offset, counted from its own corner.
#[test]
fn every_part_comes_from_its_own_block_with_its_own_zero() {
    let dir = tempfile::tempdir().unwrap();
    let files = two_parts(dir.path());
    let part = |f: &PathBuf, at: [f64; 2]| PartAt { file: f.clone(), hash: arrange::read_part(f, DQuat::IDENTITY).unwrap().hash, turn: DQuat::IDENTITY, angle_deg: 0.0, at };
    let path = arrange::write_parts(vec![part(&files[0], [-50.0, -20.0]), part(&files[1], [105.0, 20.0])], None).unwrap();
    let mut s = import(&path);
    // Allowances that make the blocks meet: refused, no stock.
    s.stock_spec = crate::cam::stock_spec::StockSpec { per_part: true, x_neg: 15.0, x_pos: 15.0, ..Default::default() };
    let e = crate::app::commands::create_stock_from_spec(&mut s).unwrap_err();
    assert!(e.contains("5.0") && s.cam.stock.is_none(), "{e}");
    s.stock_spec = crate::cam::stock_spec::StockSpec { per_part: true, ..Default::default() };
    crate::app::commands::create_stock_from_spec(&mut s).unwrap();
    let stock = s.cam.stock.clone().unwrap();
    let blocks = stock.blocks().expect("blocks").to_vec();
    assert_eq!(blocks.len(), 2);
    let size = |k: usize| blocks[k].stock.size();
    assert!((size(0) - DVec3::new(84.0, 54.0, 22.0)).length() < 1e-6 && (size(1) - DVec3::new(64.0, 44.0, 14.0)).length() < 1e-6, "{blocks:?}");
    assert!((s.block_over_part() - 4.0).abs() < 1e-6);
    let again: crate::cam::stock::StockBox = serde_json::from_str(&serde_json::to_string(&stock).unwrap()).unwrap();
    assert_eq!(again.blocks().unwrap().len(), 2);

    // The rest material starts as the two blocks, not as the box round them.
    let rest = crate::cam::rest_volume3d::RestVolume3D::from_stock(&stock, 0.5);
    let c = rest.cell_size();
    let mut cells = 0;
    rest.for_each_overlapping_cell(&stock.aabb, |_, _, _, full| cells += usize::from(full));
    let volume = cells as f64 * c.x * c.y * c.z;
    assert!((volume / stock.volume() - 1.0).abs() < 0.03, "{volume} {}", stock.volume());
    let gap = DVec3::new(0.5 * (blocks[0].stock.aabb.max.x + blocks[1].stock.aabb.min.x), 0.5 * (stock.aabb.min.y + stock.aabb.max.y), stock.aabb.min.z + 5.0);
    assert!(!rest.contains_world(gap) && !stock.contains_world(gap));

    run(&mut s, "wcs.stock_min");
    assert!((s.cam.wcs_origin - stock.aabb.min).length() < 1e-9, "{}", s.status);
    run(&mut s, "plan.auto");
    run(&mut s, "plan.toolpaths");
    let ops: Vec<_> = s.cam_engine.operation_order.iter().map(|o| s.cam_engine.operation(*o).unwrap().clone()).collect();
    assert!(ops.len() >= 6 && ops.iter().all(|o| o.toolpath_id.is_some()), "{}: {:?}", s.status, ops.iter().map(|o| (&o.name, o.toolpath_id, o.strategy_notes.last())).collect::<Vec<_>>());
    let block_of = |o: &crate::cam::operations::CamOperation| {
        let b = s.cam_engine.feature(o.feature_id).unwrap().body_id;
        blocks.iter().position(|x| x.bodies.contains(&b)).unwrap()
    };
    for o in &ops {
        let other = blocks[1 - block_of(o)].stock.aabb;
        let r = 0.5 * s.cam.tools[&o.tool_id.unwrap()].diameter;
        let feeds = s.cam.toolpaths[&o.toolpath_id.unwrap()].points.iter().filter(|p| p.motion == crate::cam::toolpath::MotionType::Feed);
        for p in feeds.map(|p| p.position) {
            let out = (other.min - p).max(p - other.max);
            assert!(out.x.max(out.y) > r - 1e-6 || out.z > 0.0, "{}: {p} runs into the other block", o.name);
        }
    }

    // Each block its own zero.
    let slots: Vec<usize> = ops.iter().map(block_of).collect();
    let program = crate::app::commands::build_program(&mut s, false).unwrap_or_else(|e| panic!("{e:?}"));
    assert!(program.contains("G54") && program.contains("G55") && !program.contains("G56"), "{program}");
    let line = program.lines().find(|l| l.contains("G55") && l.contains("deckel")).unwrap_or_else(|| panic!("{}", &program[..600]));
    assert!(line.contains("X 105.000 Y 20.000"), "{line}");
    let largest_x = |program: &str| -> Vec<(u32, f64)> {
        let (mut slot, mut out) = (0, Vec::new());
        for l in program.lines().filter(|l| !l.starts_with('(') && !l.contains("G53")) {
            for w in l.split_whitespace() {
                match w.split_at(1) {
                    ("G", n) if matches!(n.parse::<u32>(), Ok(54..=59)) => slot = n.parse().unwrap(),
                    ("X", n) => out.push((slot, n.parse::<f64>().unwrap())),
                    _ => {}
                }
            }
        }
        let max = |k: u32| out.iter().filter(|x| x.0 == k).map(|x| x.1).fold(f64::NEG_INFINITY, f64::max);
        [54, 55].map(|k| (k, max(k))).to_vec()
    };
    let x = largest_x(&program);
    assert!(x[0].1 > 60.0 && x[0].1 < 105.0 && x[1].1 > 40.0 && x[1].1 < 85.0, "{x:?}");
    assert!(slots.contains(&0) && slots.contains(&1));
    // One common zero: the second part counted from the same corner.
    s.cam_engine.zero_per_block = false;
    let program = crate::app::commands::build_program(&mut s, false).unwrap_or_else(|e| panic!("{e:?}"));
    assert!(!program.contains("G55") && largest_x(&program)[0].1 > 145.0, "{:?}", largest_x(&program));
    s.cam_engine.zero_per_block = true;
    assert!(s.cam_engine.snapshot().zero_per_block);

    // A click on a corner of the second block moves its zero only, and its
    // paths stay; with Shift the same corner of every block.
    let origins = |s: &AppState| -> Vec<DVec3> { crate::cam::part_zero::block_zeros(&s.cam_engine, s.cam.stock.as_ref()).unwrap().iter().map(|z| z.frame.origin).collect() };
    let paths = |s: &AppState| -> Vec<_> { s.cam_engine.operations.iter().map(|o| o.toolpath_id).collect() };
    let (a, b) = (blocks[0].stock.aabb, blocks[1].stock.aabb);
    let (zeros, made) = (origins(&s), paths(&s));
    assert_eq!(zeros, [a.min, b.min]);
    let click = |s: &mut AppState, p: DVec3, all: bool| s.cam.put_wcs_on_node(&mut s.cam_engine, &mut s.scene, s.document.as_ref(), p, all);
    let msg = click(&mut s, b.max, false);
    assert!(msg.contains("G55"), "{msg}");
    assert_eq!(origins(&s), [a.min, b.max]);
    assert_eq!(paths(&s), made);
    let program = crate::app::commands::build_program(&mut s, false).unwrap_or_else(|e| panic!("{e:?}"));
    let x = largest_x(&program);
    assert!(x[0].1 > 60.0 && x[1].1 < 20.0, "counted from the far corner: {x:?}");
    // On the first block: the second keeps its own.
    let top = DVec3::new(a.min.x, a.max.y, a.max.z);
    click(&mut s, top, false);
    assert_eq!(origins(&s), [top, b.max]);
    assert!(s.cam_engine.operations.iter().filter(|o| o.enabled).all(|o| o.toolpath_id.is_some()), "{}", s.status);
    // Kept in a project, and with a block that moves.
    let snap = s.cam_engine.snapshot();
    let back: crate::cam::engine::CamEngineSnapshot = serde_json::from_str(&serde_json::to_string(&snap).unwrap()).unwrap();
    assert_eq!(back.block_places, s.cam_engine.block_places);
    let by = DVec3::new(7.0, -3.0, 0.0);
    let mut apart = blocks.clone();
    apart[1].stock.translate(by);
    let apart = crate::cam::stock::StockBox::from_blocks(apart).unwrap();
    let z = crate::cam::part_zero::block_zeros(&s.cam_engine, Some(&apart)).unwrap();
    assert!((z[0].frame.origin - top).length() < 1e-9 && (z[1].frame.origin - b.max - by).length() < 1e-9, "{z:?}");
    click(&mut s, b.min, true);
    assert_eq!(origins(&s), [a.min, b.min]);

    // Nine blocks, the second part in the last: G59.3 in the program, which a
    // control with six zeros does not get. A tenth is refused.
    let of_blocks = |n: usize| {
        let mut many = vec![blocks[0].clone()];
        for k in 1..n - 1 {
            let mut b = blocks[1].clone();
            b.bodies = vec![];
            b.stock.translate(DVec3::X * 100.0 * k as f64);
            many.push(b);
        }
        many.push(blocks[1].clone());
        crate::cam::stock::StockBox::from_blocks(many).unwrap()
    };
    let e = crate::cam::part_zero::block_zeros(&s.cam_engine, Some(&of_blocks(10))).unwrap_err();
    assert!(e.contains("10") && e.contains("RS274NGC"), "{e}");
    let two = s.cam.stock.replace(of_blocks(9));
    let program = crate::app::commands::build_program(&mut s, false).unwrap_or_else(|e| panic!("{e:?}"));
    let words: std::collections::BTreeSet<&str> = program.lines().filter(|l| !l.starts_with('(')).flat_map(str::split_whitespace).filter(|w| w.starts_with("G5") && *w != "G53").collect();
    assert_eq!(words.into_iter().collect::<Vec<_>>(), ["G54", "G59.3"]);
    let post = std::mem::replace(&mut s.cam.tool_library.machine.post, "mach3".into());
    let e = crate::app::commands::build_program(&mut s, false).unwrap_err();
    assert!(e.contains("G59.3") && e.contains("Mach3"), "{e}");
    s.cam.stock = two;
    s.cam.tool_library.machine.post = post;

    // Jaws on both blocks, none in the other block.
    s.cam.add_fixtures(&mut s.scene).unwrap();
    let jaws: Vec<_> = s.cam.fixture_object_ids().iter().map(|id| s.scene.get(*id).unwrap().bounding_box.unwrap()).collect();
    assert_eq!(jaws.len(), 4);
    let meet = |a: &crate::geometry::bounding_box::Aabb, b: &crate::geometry::bounding_box::Aabb| (a.max.min(b.max) - a.min.max(b.min)).min_element() > 1e-6;
    assert!(jaws.iter().all(|j| blocks.iter().all(|b| !meet(j, &b.stock.aabb))));
    assert!((0..4).all(|i| (0..i).all(|j| !meet(&jaws[i], &jaws[j]))));

    // The window: the choice, and what each block measures; the browser names
    // the blocks and their zeros.
    let ctx = egui::Context::default();
    crate::ui::theme::apply(&ctx);
    let screen = egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(1200.0, 1000.0));
    s.stock_dialog = Some(crate::ui::stock_dialog::StockDialog::open(&s, stock.aabb));
    let mut seen = Vec::new();
    for _ in 0..3 {
        let out = ctx.run(egui::RawInput { screen_rect: Some(screen), ..Default::default() }, |ctx| crate::ui::stock_dialog::show(ctx, &mut s));
        seen = out.shapes.into_iter().filter_map(|c| if let egui::Shape::Text(t) = c.shape { Some(t.galley.text().to_string()) } else { None }).collect();
    }
    for want in [t!("stock_dialog.block_each"), t!("stock_dialog.own_zero"), "halter: 84", "deckel: 64"] {
        assert!(seen.iter().any(|t| t.contains(want)), "{want}: {seen:?}");
    }
    s.stock_dialog = None;
    // The blocks there are, edited: also after loading a project.
    for loaded in [false, true] {
        let kept = s.stock_origin.clone();
        if loaded {
            s.stock_origin = None;
        }
        crate::app::commands::open_stock_edit(&mut s);
        let e = s.stock_dialog.take().unwrap_or_else(|| panic!("{}", s.status)).spec;
        assert!(e.per_part && e.own_zero == s.cam_engine.zero_per_block);
        let again = s.cam.blocks_from_spec(&s.scene, &e).unwrap();
        assert!((again.aabb.min - stock.aabb.min).length() < 1e-4 && (again.aabb.max - stock.aabb.max).length() < 1e-4, "{:?} {:?}", again.aabb, stock.aabb);
        s.stock_origin = kept;
    }
    let lines = crate::app::commands::block_zero_lines(&s).unwrap();
    assert!(lines.len() == 2 && lines[0].contains("G54") && lines[1].contains("G55"), "{lines:?}");

    // The list of operations: a node per zero, below it its operations.
    s.browser_tab = crate::app::state::BrowserTab::Setup;
    let tree = |s: &mut AppState| -> Vec<String> {
        let mut seen = Vec::new();
        for _ in 0..3 {
            let card = egui::Rect::from_min_size(egui::pos2(12.0, 12.0), egui::vec2(560.0, 2900.0));
            let input = egui::RawInput { screen_rect: Some(egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(1200.0, 3000.0))), ..Default::default() };
            let out = ctx.run(input, |ctx| crate::ui::model_tree::show(ctx, s, card, 2900.0, card));
            seen = out.shapes.into_iter().filter_map(|c| if let egui::Shape::Text(t) = c.shape { Some(t.galley.text().to_string()) } else { None }).collect();
        }
        seen
    };
    let seen = tree(&mut s);
    let node = |wcs: &str, n: usize| format!("{} ({n})", t!("tree.wcs_node", wcs = wcs));
    // As ordered now: it starts at the zero, which was moved above.
    let slots: Vec<usize> = s.cam_engine.operation_order.iter().map(|o| {
        let b = s.cam_engine.feature(s.cam_engine.operation(*o).unwrap().feature_id).unwrap().body_id;
        blocks.iter().position(|x| x.bodies.contains(&b)).unwrap()
    }).collect();
    let number = |t: &String| t.split_once(". ").filter(|_| t.contains('\n')).and_then(|x| x.0.parse::<usize>().ok());
    let start = |k: usize| seen.iter().position(|t| t.starts_with(&node(["G54", "G55"][k], slots.iter().filter(|s| **s == k).count()))).unwrap_or_else(|| panic!("{k}: {seen:?}"));
    let (one, two) = (start(0), start(1));
    assert!(one < two);
    let of = |k: usize| -> Vec<usize> { slots.iter().enumerate().filter(|x| *x.1 == k).map(|x| x.0 + 1).collect() };
    assert_eq!(seen[one..two].iter().filter_map(number).collect::<Vec<_>>(), of(0), "{seen:?}");
    assert_eq!(seen[two..].iter().filter_map(number).collect::<Vec<_>>(), of(1), "{seen:?}");
    assert_eq!(seen.iter().filter(|t| t.as_str() == t!("tree.properties")).count(), 1);
    // One zero for all: one node.
    s.cam_engine.zero_per_block = false;
    let seen = tree(&mut s);
    assert!(seen.iter().any(|t| t.starts_with(&node("G54", ops.len()))) && !seen.iter().any(|t| t.contains("G55 (")), "{seen:?}");
    s.cam_engine.zero_per_block = true;
}

/// Tapered parts packed head to tail: their boxes overlap, they do not. Each
/// still is a part of its own — no block for several of them, but refused.
/// Laid out with a raw block for each there is one per part.
#[test]
fn parts_packed_closely_do_not_share_a_block() {
    let dir = tempfile::tempdir().unwrap();
    let ctx = egui::Context::default();
    let file = dir.path().join("keil.step");
    let p = |x: f64, y: f64| DVec3::new(x, y, 0.0);
    let wedge = opencascade::workplane::Workplane::xy().sketch().move_to(0.0, 0.0).line_to(100.0, 0.0).line_to(100.0, 10.0).line_to(0.0, 60.0).close();
    let body: Shape = wedge.to_face().extrude(p(0.0, 0.0) + DVec3::Z * 10.0).into();
    Shape::write_all_step(&[body], &file).unwrap();
    let mut w = ArrangeWindow::default();
    w.read(vec![file], false, &ctx);
    wait(&mut w);
    w.gap = 2.0;
    w.set_count(0, 4, AREA);
    // In pairs, point to root.
    for (i, m) in [[80.0, 60.0], [80.0, 90.0], [250.0, 60.0], [250.0, 90.0]].into_iter().enumerate() {
        w.pieces[i].middle = DVec2::from(m);
        w.pieces[i].angle_deg = 180.0 * (i % 2) as f64;
    }
    assert!(!w.in_conflict(AREA).contains(&true));
    w.start_writing(AREA, &ctx);
    let path = wait(&mut w).unwrap_or_else(|| panic!("{:?}", w.message));
    let s = import(&path);
    assert_eq!(s.cam.stock_groups(&s.scene).unwrap().len(), 4);
    let spec = crate::cam::stock_spec::StockSpec { per_part: true, ..Default::default() };
    let e = s.cam.blocks_from_spec(&s.scene, &spec).unwrap_err();
    assert!(e.contains(t!("arrange.own_block")), "{e}");

    w.blocks = Some(spec.clone());
    assert_eq!(w.in_conflict(AREA), [true; 4]);
    w.start_layout(AREA, &ctx);
    wait(&mut w);
    assert!(!w.in_conflict(AREA).contains(&true), "{:?}", w.pieces);
    w.set_count(0, 5, AREA);
    assert!(!w.in_conflict(AREA).contains(&true), "one more finds room for its block: {:?}", w.pieces);
    w.start_writing(AREA, &ctx);
    let path = wait(&mut w).unwrap_or_else(|| panic!("{:?}", w.message));
    let s = import(&path);
    assert_eq!(s.cam.blocks_from_spec(&s.scene, &spec).unwrap().blocks().unwrap().len(), 5);
}

/// More parts with a zero each than there are zero points: both windows say
/// so, the stock is refused; one common zero is the way out.
#[test]
fn more_parts_than_zero_points_are_pointed_out() {
    let dir = tempfile::tempdir().unwrap();
    let ctx = egui::Context::default();
    crate::ui::theme::apply(&ctx);
    let file = dir.path().join("klotz.step");
    Shape::write_all_step(&[Shape::box_from_corners(DVec3::ZERO, DVec3::new(20.0, 20.0, 10.0))], &file).unwrap();
    let laid = |n: usize| {
        let mut w = ArrangeWindow::default();
        w.read(vec![file.clone()], false, &ctx);
        wait(&mut w);
        w.set_count(0, n, AREA);
        for (i, p) in w.pieces.iter_mut().enumerate() {
            p.middle = DVec2::new(40.0 + 60.0 * (i % 4) as f64, 40.0 + 60.0 * (i / 4) as f64);
        }
        w
    };
    let screen = egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(1200.0, 1000.0));
    let texts = |s: &mut AppState, show: &dyn Fn(&egui::Context, &mut AppState)| -> Vec<String> {
        let mut seen = Vec::new();
        for _ in 0..3 {
            let out = ctx.run(egui::RawInput { screen_rect: Some(screen), ..Default::default() }, |ctx| show(ctx, s));
            seen = out.shapes.into_iter().filter_map(|c| if let egui::Shape::Text(t) = c.shape { Some(t.galley.text().to_string()) } else { None }).collect();
        }
        seen
    };
    let nine = |n: usize| t!("block_zero.over_nine", n = n);
    for (n, post, says) in [(9, "linuxcnc", None), (10, "linuxcnc", Some(nine(10))), (6, "mach3", None), (7, "mach3", Some(t!("block_zero.over_six", n = 7, control = "Mach3")))] {
        let mut w = laid(n);
        w.start_writing(AREA, &ctx);
        let path = wait(&mut w).unwrap_or_else(|| panic!("{:?}", w.message));
        let mut s = import(&path);
        // The window alone, without a model: that one would load its own list.
        let mut alone = AppState::default();
        for s in [&mut s, &mut alone] {
            s.cam.tool_library.machine.post = post.into();
            s.stock_spec = crate::cam::stock_spec::StockSpec { per_part: true, own_zero: true, ..Default::default() };
        }
        alone.arrange = laid(n);
        alone.arrange.open = true;
        let seen = texts(&mut alone, &|ctx, s| { show(ctx, s, false); });
        let has = |seen: &[String]| says.as_ref().map(|w: &String| seen.iter().filter(|t| *t == w).count());
        assert_eq!(has(&seen), says.as_ref().map(|_| 1), "{n} {post}: {seen:?}");
        assert!(says.is_some() || !seen.iter().any(|t| t.contains("G59")), "{n} {post}: {seen:?}");

        let made = crate::app::commands::create_stock_from_spec(&mut s);
        assert_eq!(made.as_ref().err(), says.as_ref());
        assert_eq!(s.cam.stock.is_none(), says.is_some());
        let whole = s.cam.stock.as_ref().map_or(crate::geometry::bounding_box::Aabb { min: DVec3::ZERO, max: DVec3::splat(100.0) }, |s| s.aabb);
        s.stock_dialog = Some(crate::ui::stock_dialog::StockDialog::open(&s, whole));
        let seen = texts(&mut s, &|ctx, s| { crate::ui::stock_dialog::show(ctx, s); });
        assert_eq!(has(&seen), says.as_ref().map(|_| 1), "{n} {post}: {seen:?}");
        s.stock_spec.own_zero = false;
        crate::app::commands::create_stock_from_spec(&mut s).unwrap();
        assert_eq!(s.cam.stock.as_ref().unwrap().blocks().unwrap().len(), n);
    }
}

/// Right click on a part in the view: the menu of its browser row, for the
/// part nearest under the pointer; beside the parts no menu.
#[test]
fn a_right_click_in_the_view_opens_the_menu_of_the_part() {
    use crate::geometry::spatial_query::Ray;
    let dir = tempfile::tempdir().unwrap();
    let ctx = egui::Context::default();
    let mut w = ArrangeWindow::default();
    w.read(two_parts(dir.path()), false, &ctx);
    wait(&mut w);
    w.start_writing(AREA, &ctx);
    let path = wait(&mut w).unwrap_or_else(|| panic!("{:?}", w.message));
    let mut s = import(&path);
    let down = |x: f64, y: f64| Ray { origin: DVec3::new(x, y, 500.0), direction: DVec3::NEG_Z };
    let ids: Vec<_> = s.scene.part_object_ids().into_iter().filter(|id| s.scene.get(*id).unwrap().kind != crate::scene::object::ObjectKind::Assembly).collect();
    assert_eq!(ids.len(), 2);
    let edges: Vec<_> = ids.iter().map(|id| s.scene.world_matrix(*id).unwrap().transform_point3(s.scene.get(*id).unwrap().bounding_box.unwrap().min)).collect();
    for (id, b) in ids.iter().zip(&edges) {
        assert_eq!(crate::viewport::viewport::part_under(&s.scene, down(b.x + 3.0, b.y + 3.0), &[]), Some(*id));
    }
    assert_eq!(crate::viewport::viewport::part_under(&s.scene, down(edges[0].x - 50.0, 0.0), &[]), None);

    // One frame of the view: what it finds under a right click, and the menu.
    let ctx = egui::Context::default();
    let frame = |s: &mut AppState, target: Option<crate::scene::object_id::CadObjectId>, events: Vec<egui::Event>| {
        let screen_rect = Some(egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(1200.0, 900.0)));
        let out = ctx.run(egui::RawInput { events, screen_rect, ..Default::default() }, |ctx| {
            egui::CentralPanel::default().show(ctx, |ui| {
                let r = ui.allocate_response(ui.available_size(), egui::Sense::click_and_drag());
                if r.secondary_clicked() {
                    s.viewport.menu_object = target;
                }
                s.viewport.response = Some(r);
            });
            crate::ui::model_tree::view_part_menu(s);
        });
        fn texts(shape: &egui::Shape, out: &mut Vec<(String, egui::Pos2)>) {
            match shape {
                egui::Shape::Text(t) => out.push((t.galley.text().to_string(), t.visual_bounding_rect().center())),
                egui::Shape::Vec(v) => v.iter().for_each(|s| texts(s, out)),
                _ => {}
            }
        }
        let mut found = Vec::new();
        out.shapes.iter().for_each(|c| texts(&c.shape, &mut found));
        found
    };
    let click = |s: &mut AppState, target, pos: egui::Pos2, button| {
        let press = |pressed| egui::Event::PointerButton { pos, button, pressed, modifiers: Default::default() };
        frame(s, target, vec![egui::Event::PointerMoved(pos)]);
        frame(s, target, vec![press(true)]);
        frame(s, target, vec![press(false)]);
        frame(s, target, Vec::new());
        frame(s, target, Vec::new())
    };
    let at = egui::pos2(300.0, 200.0);
    let has = |found: &[(String, egui::Pos2)], text: &str| found.iter().any(|t| t.0 == text);
    let found = click(&mut s, Some(ids[1]), at, egui::PointerButton::Secondary);
    for text in ["deckel", t!("tree.plan_part"), t!("roles.title"), t!("tree.model.remove_part"), t!("tree.model.remove_all")] {
        assert!(has(&found, text), "{text}: {found:?}");
    }
    // No stock yet: said in the menu, with the way to one; then planned.
    assert!(has(&found, t!("tree.plan_all")) && has(&found, t!("commands.why.plan_no_stock")), "{found:?}");
    let pos = found.iter().find(|t| t.0 == t!("tree.make_stock")).unwrap().1;
    click(&mut s, None, pos, egui::PointerButton::Primary);
    assert!(s.stock_dialog.take().is_some());
    run(&mut s, "stock.from_model");
    let found = click(&mut s, Some(ids[1]), at, egui::PointerButton::Secondary);
    assert!(!has(&found, t!("tree.make_stock")) && !has(&found, t!("commands.why.plan_no_stock")), "{found:?}");
    let pos = found.iter().find(|t| t.0 == t!("tree.plan_all")).unwrap().1;
    click(&mut s, None, pos, egui::PointerButton::Primary);
    let planned: std::collections::HashSet<_> = s.cam_engine.operations.iter().filter_map(|o| s.cam_engine.part_of_op(o)).collect();
    assert_eq!(planned.len(), 2, "{}", s.status);
    // Beside the parts: the open menu goes, none comes.
    let beside = click(&mut s, None, egui::pos2(900.0, 700.0), egui::PointerButton::Secondary);
    assert!(beside.is_empty(), "{beside:?}");
    // Chosen: asked for this part, the menu is gone.
    let found = click(&mut s, Some(ids[1]), at, egui::PointerButton::Secondary);
    let pos = found.iter().find(|t| t.0 == t!("tree.model.remove_part")).unwrap().1;
    let after = click(&mut s, None, pos, egui::PointerButton::Primary);
    assert!(after.is_empty(), "{after:?}");
    match &s.question {
        Some(crate::app::state::Question::DropParts { bodies, names, .. }) => assert_eq!((bodies.as_slice(), names.as_str()), ([1].as_slice(), "deckel")),
        _ => panic!("no question"),
    }
    // A single part has the entry as well.
    let mut s = import(&two_parts(dir.path())[0]);
    run(&mut s, "stock.from_model");
    let id = s.scene.part_body_ids()[0];
    let found = click(&mut s, Some(id), at, egui::PointerButton::Secondary);
    assert!(!has(&found, t!("tree.plan_all")), "{found:?}");
    let pos = found.iter().find(|t| t.0 == t!("tree.plan_auto")).unwrap().1;
    click(&mut s, None, pos, egui::PointerButton::Primary);
    assert!(!s.cam_engine.operations.is_empty(), "{}", s.status);
}

/// The program's frames without its window: the view with the mouse, what
/// follows it, and the arrangement being written and imported.
struct View {
    ctx: egui::Context,
    s: AppState,
    path: PathBuf,
}

impl View {
    fn new(path: PathBuf) -> Self {
        let mut v = Self { ctx: egui::Context::default(), s: AppState::default(), path };
        v.load();
        v.frame(Vec::new(), false);
        v.s.viewport.camera.set_standard_view(crate::viewport::navigation::StandardView::Top, 900.0);
        v.frame(Vec::new(), false);
        v
    }

    fn load(&mut self) {
        let importer = crate::cad::step_importer::StepImporter::new(crate::cad::kernel::OcctKernel::new());
        let (doc, scene) = importer.import_posed(&self.path, 0.2, None).unwrap();
        self.s.last_path = Some(self.path.clone());
        self.s.apply_import(doc, scene, None);
    }

    fn frame(&mut self, events: Vec<egui::Event>, shift: bool) -> egui::Rect {
        let modifiers = egui::Modifiers { shift, ..Default::default() };
        let screen_rect = Some(egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(1200.0, 900.0)));
        let (s, mut rect) = (&mut self.s, egui::Rect::NOTHING);
        s.viewport.part_drag = s.part_drag(false);
        let _ = self.ctx.run(egui::RawInput { events, screen_rect, modifiers, ..Default::default() }, |ctx| {
            egui::CentralPanel::default().show(ctx, |ui| {
                let opts = crate::app::application::build_overlay_opts(&s.cam, &s.cam_engine, &s.viewport, &[], None);
                crate::viewport::viewport::show(ui, &mut s.viewport, &mut s.scene, &mut s.cam_engine, &[], None, opts, &mut None, &eframe::Frame::_new_kittest(), true);
                rect = s.viewport.response.as_ref().unwrap().rect;
            });
        });
        let by = std::mem::take(&mut s.viewport.pending_move_delta_xy);
        let dropped = s.viewport.move_end_object.take();
        s.drag_on_table(by, dropped);
        s.drag_piece(false);
        rect
    }

    /// The part of body `k` dragged by about `by`; how it was shown last.
    fn drag(&mut self, k: usize, by: DVec2, shift: bool) -> Option<crate::scene::scene::ShownMoved> {
        let b = self.boxes()[k];
        // Beside the pocket and the hole.
        let from = DVec3::new(b.0.x + 4.0, b.0.y + 4.0, b.1.z);
        let rect = self.frame(Vec::new(), shift);
        let vp = self.s.viewport.camera.view_proj((rect.width() / rect.height()) as f64);
        let at = |p: DVec3| crate::viewport::overlays::project(vp, p, rect).unwrap();
        let button = |pos, pressed| egui::Event::PointerButton { pos, button: egui::PointerButton::Primary, pressed, modifiers: egui::Modifiers { shift, ..Default::default() } };
        self.frame(vec![egui::Event::PointerMoved(at(from))], shift);
        self.frame(vec![button(at(from), true)], shift);
        for t in [0.25, 0.5, 1.0] {
            self.frame(vec![egui::Event::PointerMoved(at(from + (by * t).extend(0.0)))], shift);
        }
        let shown = self.s.scene.shown_moved.clone();
        self.frame(vec![button(at(from + by.extend(0.0)), false)], shift);
        shown
    }

    /// Box of every body on the table.
    fn boxes(&self) -> Vec<(DVec3, DVec3)> {
        let ids: Vec<_> = self.s.document.as_ref().unwrap().bodies.iter().map(|b| b.id).collect();
        ids.iter()
            .map(|id| {
                let o = self.s.scene.objects.iter().find(|o| o.cad_body_id == Some(*id) && o.kind != crate::scene::object::ObjectKind::Assembly).unwrap();
                let b = crate::cam::CamSession::union_cad_aabb(&self.s.scene, &[o.id]).unwrap();
                (b.min, b.max)
            })
            .collect()
    }

    /// Written and imported; false: it ended without.
    fn finish(&mut self) -> bool {
        for _ in 0..6_000 {
            let mut out = None;
            let s = &mut self.s;
            let _ = self.ctx.run(Default::default(), |ctx| out = out.take().or(show(ctx, s, false)));
            if let Some(p) = out {
                self.path = p;
                self.load();
                self.frame(Vec::new(), false);
                return true;
            }
            if !self.s.arrange.busy() {
                self.frame(Vec::new(), false);
                return false;
            }
            std::thread::sleep(std::time::Duration::from_millis(20));
        }
        panic!("the worker hangs");
    }

    fn assert_moved(&self, before: &[(DVec3, DVec3)], moved: &[usize], by: DVec3) {
        for (k, (a, b)) in before.iter().zip(self.boxes()).enumerate() {
            let d = if moved.contains(&k) { by } else { DVec3::ZERO };
            assert!((b.0 - a.0 - d).abs().max_element() < 0.05 && (b.1 - a.1 - d).abs().max_element() < 0.05, "body {k}: {a:?} -> {b:?}, by {d:?}");
        }
    }
}

fn arranged(files: Vec<PathBuf>) -> PathBuf {
    let ctx = egui::Context::default();
    let mut w = ArrangeWindow::default();
    w.read(files, false, &ctx);
    wait(&mut w);
    w.start_writing(AREA, &ctx);
    wait(&mut w).unwrap_or_else(|| panic!("{:?}", w.message))
}

/// Dragged in the view, only the part grabbed moves; with Shift all of them.
/// Too close to another part or off the table it goes back; with a stock or a
/// plan it asks first.
#[test]
fn one_part_is_dragged_in_the_view() {
    use crate::app::state::Question;
    let dir = tempfile::tempdir().unwrap();
    let files = two_parts(dir.path());
    let mut v = View::new(arranged(files.clone()));
    assert_eq!(v.s.viewport.pieces.len(), 2);
    let start = v.boxes();
    let camera = v.s.viewport.camera.eye_in_part();

    let shown = v.drag(1, DVec2::new(45.0, 70.0), false).expect("shown while dragged");
    assert!(!shown.wrong && shown.by.length() > 50.0, "{shown:?}");
    // Nothing in the scene moved yet.
    v.assert_moved(&start, &[], DVec3::ZERO);
    assert!(v.s.arrange.busy() && v.s.question.is_none() && v.s.scene.shown_moved.is_some());
    // Meanwhile nothing can be dragged.
    assert_eq!(v.drag(0, DVec2::new(0.0, 60.0), true), Some(shown.clone()));
    v.assert_moved(&start, &[], DVec3::ZERO);
    assert!(v.finish(), "{}", v.s.status);
    v.assert_moved(&start, &[1], shown.by);
    assert!(v.s.scene.shown_moved.is_none());
    assert!((v.s.viewport.camera.eye_in_part() - camera).length() < 1e-9, "the view stays");

    // Onto the other part, and off the table: red, and back.
    let now = v.boxes();
    for by in [now[0].0 - now[1].0, DVec3::new(0.0, -5000.0, 0.0)] {
        let shown = v.drag(1, by.truncate(), false).unwrap();
        assert!(shown.wrong && !v.s.arrange.busy() && v.s.scene.shown_moved.is_none(), "{shown:?}");
        v.assert_moved(&now, &[], DVec3::ZERO);
    }

    // With Shift the whole workpiece, at once.
    assert_eq!(v.drag(1, DVec2::new(30.0, 20.0), true), None);
    let all = v.boxes()[0].0 - now[0].0;
    assert!(all.length() > 20.0 && !v.s.arrange.busy());
    v.assert_moved(&now, &[0, 1], all);

    // A stock: asked first. No: all stays. Yes: moved, from where all lie now.
    run(&mut v.s, "stock.from_model");
    assert!(v.s.cam.stock.is_some());
    let now = v.boxes();
    v.s.cam.show_stock = false;
    v.drag(0, DVec2::new(-60.0, 10.0), false).unwrap();
    assert!(matches!(&v.s.question, Some(Question::MovePart { bodies, names, .. }) if bodies == &[0] && names == "halter"));
    assert!(v.s.scene.shown_moved.is_some() && !v.s.arrange.busy());
    v.s.answer_question(false);
    v.frame(Vec::new(), false);
    assert!(v.s.scene.shown_moved.is_none() && !v.s.arrange.busy() && v.s.cam.stock.is_some());
    v.assert_moved(&now, &[], DVec3::ZERO);
    let shown = v.drag(0, DVec2::new(-60.0, 10.0), false).unwrap();
    v.s.answer_question(true);
    assert!(v.finish(), "{}", v.s.status);
    assert!(v.s.cam.stock.is_none());
    // Without the stock they stand on the table itself again.
    let down = DVec3::Z * (v.boxes()[1].0.z - now[1].0.z);
    let now: Vec<_> = now.iter().map(|b| (b.0 + down, b.1 + down)).collect();
    v.assert_moved(&now, &[0], shown.by);

    // A file changed since: said so, nothing moved.
    let now = v.boxes();
    std::fs::copy(&files[0], &files[1]).unwrap();
    let mut fresh = View::new(v.path.clone());
    let before = fresh.boxes();
    fresh.drag(0, DVec2::new(-40.0, 0.0), false).unwrap();
    assert!(!fresh.finish());
    assert_eq!(fresh.s.error.as_deref(), Some(t!("arrange.move_unknown")));
    assert!(fresh.s.scene.shown_moved.is_none());
    fresh.assert_moved(&before, &[], DVec3::ZERO);
    assert_eq!(now.len(), before.len());
}

/// The bodies of one file move together, whichever of them is grabbed. Parts
/// closer together than the minimum distance now set do not stop another one.
#[test]
fn bodies_of_one_file_are_dragged_together() {
    let dir = tempfile::tempdir().unwrap();
    let mut files = two_parts(dir.path());
    let pair = dir.path().join("paar.step");
    let plate = |x: f64| Shape::box_from_corners(DVec3::new(x, 0.0, 0.0), DVec3::new(x + 30.0, 40.0, 10.0));
    Shape::write_all_step(&[plate(0.0), plate(45.0)], &pair).unwrap();
    files.push(pair);
    let ctx = egui::Context::default();
    let mut w = ArrangeWindow { gap: 5.0, ..Default::default() };
    w.read(files, false, &ctx);
    wait(&mut w);
    w.start_writing(AREA, &ctx);
    let mut v = View::new(wait(&mut w).unwrap_or_else(|| panic!("{:?}", w.message)));
    assert_eq!(v.s.viewport.pieces.iter().map(|p| (p.bodies.clone(), p.objects.len())).collect::<Vec<_>>(), [(0..1, 1), (1..2, 1), (2..4, 2)]);
    let start = v.boxes();
    let shown = v.drag(3, DVec2::new(40.0, 90.0), false).unwrap();
    assert!(!shown.wrong && shown.objects.len() == 2, "{shown:?} {}", v.s.status);
    assert!(v.finish(), "{} {:?}", v.s.status, v.s.error);
    v.assert_moved(&start, &[2, 3], shown.by);
}

/// The same pocket with an island in two equal parts: both get a path whatever
/// the distance of the parts, and the same one (the cells its material was
/// divided in lay over all parts: up to 20 mm the pocket of the first one was
/// refused).
#[test]
fn a_pocket_with_an_island_is_milled_in_both_of_two_equal_parts() {
    let dir = tempfile::tempdir().unwrap();
    let file = dir.path().join("platte.step");
    let plate = Shape::box_from_corners(DVec3::ZERO, DVec3::new(220.0, 140.0, 25.0));
    let pocket = Shape::box_from_corners(DVec3::new(130.0, 85.0, 15.0), DVec3::new(180.0, 125.0, 26.0));
    let pocket: Shape = pocket
        .subtract(&Shape::cylinder(DVec3::new(155.0, 105.0, 14.0), 8.0, DVec3::Z, 13.0))
        .into();
    let body: Shape = plate.subtract(&pocket).into();
    Shape::write_all_step(&[body], &file).unwrap();
    let hash = arrange::read_part(&file, DQuat::IDENTITY).unwrap().hash;
    for gap in [10.0, 15.0, 20.0, 30.0] {
        let part = |x: f64| PartAt { file: file.clone(), hash: hash.clone(), turn: DQuat::IDENTITY, angle_deg: 0.0, at: [x, 0.0] };
        let mut s = import(&arrange::write_parts(vec![part(0.0), part(220.0 + gap)], None).unwrap());
        s.stock_spec = crate::cam::stock_spec::StockSpec { per_part: true, ..Default::default() };
        crate::app::commands::create_stock_from_spec(&mut s).unwrap();
        run(&mut s, "wcs.stock_min");
        run(&mut s, "plan.auto");
        run(&mut s, "plan.toolpaths");
        let mut paths = Vec::new();
        for body in &s.document.as_ref().unwrap().bodies {
            let left = body.bounding_box.unwrap().min;
            for o in s.cam_engine.operations.iter().filter(|o| o.kind == crate::cam::operations::OperationKind::PocketMilling && !o.corners) {
                if s.cam_engine.feature(o.feature_id).unwrap().body_id != body.id {
                    continue;
                }
                let id = o.toolpath_id.unwrap_or_else(|| panic!("{gap} mm: {} has no path: {}", body.name, s.status));
                paths.push(s.cam.toolpaths[&id].points.iter().map(|p| p.position - left).collect::<Vec<_>>());
            }
        }
        assert_eq!(paths.len(), 2, "{gap} mm: one pocket per part");
        // Closer than this the facing of one part is refused beside the other:
        // its pocket starts at the raw top.
        if gap < 20.0 {
            continue;
        }
        assert_eq!(paths[0].len(), paths[1].len(), "{gap} mm");
        let off = paths[0].iter().zip(&paths[1]).map(|(a, b)| (*a - *b).length()).fold(0.0, f64::max);
        assert!(off < 1e-3, "{gap} mm: the paths differ by {off}");
    }
}

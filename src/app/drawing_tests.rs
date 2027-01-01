//! A drawing on a plate, from the window to the paths: see
//! [`crate::app::drawing`].

use crate::app::commands::{self, CommandCtx, NativeDialogs};
use crate::app::drawing::DrawingUse;
use crate::app::state::AppState;
use crate::cad::kernel::OcctKernel;
use crate::cad::shapes::{self, ShapeSpec};
use crate::cad::step_importer::StepImporter;
use crate::cam::plasma::MachineProcess;
use crate::geometry::bounding_box::Aabb;
use glam::{DMat4, DVec2, DVec3};
use std::path::{Path, PathBuf};

/// 40 × 20 mm: a plate 40 × 20 with a Ø8 hole at (30, 10).
const SIGN: &str = r#"<svg xmlns="http://www.w3.org/2000/svg" width="40mm" height="20mm" viewBox="0 0 40 20">
    <path fill-rule="evenodd" d="M0 0 H40 V20 H0 Z M26 10 A4 4 0 0 0 34 10 A4 4 0 0 0 26 10 Z" fill="black"/></svg>"#;

fn run(s: &mut AppState, id: &str) {
    commands::run(id, s, &mut CommandCtx::new(&mut NativeDialogs, false));
}

fn import(s: &mut AppState, path: &Path, pose: Option<DMat4>) {
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import_posed(path, 0.2, pose).unwrap();
    s.last_path = Some(path.to_path_buf());
    s.apply_import(doc, scene, pose);
    s.stock_from_sheet(path);
    s.stock_of_shape(path);
}

/// A plate 100 × 60 × 10, and the drawing beside it.
fn plate(dir: &Path, process: MachineProcess, pose: Option<DMat4>) -> (AppState, PathBuf) {
    let svg = dir.join("schild.svg");
    std::fs::write(&svg, SIGN).unwrap();
    let step = shapes::make(&ShapeSpec { height: 10.0, ..Default::default() }, dir).unwrap();
    let mut s = AppState::new();
    s.cam.tool_library = crate::cam::tool_library::ToolLibrary::default();
    s.cam.tool_library.machine.process = process;
    // The cut chart line for this plate.
    s.cam.tool_library.machine.plasma.materials[0].thickness = 10.0;
    import(&mut s, &step, pose);
    (s, svg)
}

/// What the window and the application do with „Übernehmen“.
fn apply(s: &mut AppState) -> Result<(), String> {
    let d = s.template_dialog.take().unwrap();
    let (job, model) = s.drawing_job(&d)?;
    let path = crate::cad::drawing::make(&job, &model)?;
    match s.take_drawing(&d, path) {
        Some(p) => import(s, &p, None),
        None => {
            let (p, pose, _) = s.pending_reimport.take().unwrap();
            import(s, &p, (pose != DMat4::IDENTITY).then_some(pose));
        }
    }
    Ok(())
}

fn part(s: &AppState) -> Aabb {
    commands::stock_aabb_from_model(s).unwrap()
}

fn plan(s: &mut AppState) {
    run(s, "plan.auto");
    run(s, "plan.toolpaths");
    let ops = &s.cam_engine.operations;
    assert!(!ops.is_empty(), "{}", s.status);
    for o in ops {
        // The plate's own top is flush with its raw block.
        if o.strategy_notes.iter().any(|n| crate::i18n::contains_key(n, "session.nothing_to_cut_no_material")) {
            continue;
        }
        assert!(o.toolpath_id.is_some(), "{}: {:?} {}", o.name, o.strategy_notes, s.status);
    }
}

fn close(a: DVec3, b: DVec3) -> bool {
    (a - b).abs().max_element() < 0.02
}

/// Milled as a pocket 3 mm deep: it lies where the drawing lay (left of the
/// middle, turned by 90°), its hole stands as an island, the stock is made
/// again and every operation gets a path.
#[test]
fn a_drawing_is_milled_as_a_pocket_where_it_lies() {
    let dir = tempfile::tempdir().unwrap();
    let (mut s, svg) = plate(dir.path(), MachineProcess::Milling, None);
    commands::create_stock_from_spec(&mut s).unwrap();
    s.open_drawing(&svg, DrawingUse::Pocket).unwrap();
    let before = part(&s);
    let d = s.template_dialog.as_mut().unwrap();
    assert!((d.place.width - 40.0).abs() < 1e-4);
    d.place.center = DVec2::new(before.min.x + 30.0, before.min.y + 30.0);
    d.place.angle_deg = 90.0;
    d.depth = 3.0;
    apply(&mut s).unwrap();
    let now = part(&s);
    assert!(close(now.min, before.min) && close(now.max, before.max), "{now:?} {before:?}");
    assert!(s.cam.stock.is_some(), "{}", s.status);
    let f = s.cam_engine.features.iter().find(|f| f.kind == crate::cam::FeatureKind::Pocket).unwrap_or_else(|| panic!("{:?}", s.cam_engine.features.iter().map(|f| &f.name).collect::<Vec<_>>()));
    let bb = f.bounds.unwrap();
    assert!((f.dimensions.depth - 3.0).abs() < 1e-3, "{:?}", f.dimensions);
    assert!((bb.min - DVec3::new(before.min.x + 20.0, before.min.y + 10.0, before.max.z - 3.0)).abs().max_element() < 0.05, "{bb:?} {before:?}");
    assert!((bb.max.x - before.min.x - 40.0).abs() < 0.05 && (bb.max.y - before.min.y - 50.0).abs() < 0.05, "{bb:?}");
    plan(&mut s);
    assert!(s.cam_engine.operations.iter().any(|o| o.kind == crate::cam::OperationKind::PocketMilling), "{}", s.status);
}

/// The same on a plate stood on its edge before (its pose is not the file's):
/// the drawing is cut into the side that is up now.
#[test]
fn a_drawing_goes_into_the_side_that_is_up() {
    let dir = tempfile::tempdir().unwrap();
    let pose = DMat4::from_rotation_x(std::f64::consts::PI) * DMat4::from_rotation_z(0.5 * std::f64::consts::PI);
    let (mut s, svg) = plate(dir.path(), MachineProcess::Milling, Some(pose));
    s.open_drawing(&svg, DrawingUse::Pocket).unwrap();
    let before = part(&s);
    assert!((before.size().y - 100.0).abs() < 0.01, "{before:?}");
    s.template_dialog.as_mut().unwrap().depth = 2.0;
    apply(&mut s).unwrap();
    let f = s.cam_engine.features.iter().find(|f| f.kind == crate::cam::FeatureKind::Pocket).expect("pocket");
    let bb = f.bounds.unwrap();
    assert!((bb.min.z - part(&s).max.z + 2.0).abs() < 0.02 && (f.dimensions.depth - 2.0).abs() < 1e-3, "{bb:?}");
    assert!((bb.center() - before.center()).truncate().length() < 0.05 && (bb.size().x - 40.0).abs() < 0.05, "{bb:?}");
}

/// Cut through: the inside falls out with it.
#[test]
fn a_drawing_is_cut_through_the_plate() {
    let dir = tempfile::tempdir().unwrap();
    let (mut s, svg) = plate(dir.path(), MachineProcess::Milling, None);
    commands::create_stock_from_spec(&mut s).unwrap();
    s.open_drawing(&svg, DrawingUse::Through).unwrap();
    apply(&mut s).unwrap();
    let doc = s.document.as_ref().unwrap();
    // The block's 6 faces and the 4 walls of the opening.
    assert_eq!((doc.bodies.len(), doc.face_count()), (1, 10));
    // As with every opening: something to mill into under the plate.
    run(&mut s, "machine.plate");
    assert!(s.cam.plate().is_some(), "{}", s.status);
    plan(&mut s);
    let low = s.cam.toolpaths.values().flat_map(|t| &t.points).map(|p| p.position.z).fold(f64::INFINITY, f64::min);
    assert!(low < part(&s).min.z, "through: {low}");
}

/// Cut out: the outline is the part with its round hole, the plate its raw
/// block, in the place where the drawing lay on it; milled and by plasma.
#[test]
fn a_drawing_is_cut_out_of_the_plate() {
    for process in [MachineProcess::Milling, MachineProcess::Plasma] {
        let dir = tempfile::tempdir().unwrap();
        let (mut s, svg) = plate(dir.path(), process, None);
        s.open_drawing(&svg, DrawingUse::CutOut).unwrap();
        let min = part(&s).min;
        s.template_dialog.as_mut().unwrap().place.center = DVec2::new(min.x + 35.0, min.y + 25.0);
        apply(&mut s).unwrap();
        let (now, stock) = (part(&s), s.cam.stock.as_ref().expect("the plate").aabb);
        assert!(close(now.size(), DVec3::new(40.0, 20.0, 10.0)) && close(stock.size(), DVec3::new(100.0, 60.0, 10.0)), "{now:?} {stock:?}");
        assert!(close(now.min - stock.min, DVec3::new(15.0, 15.0, 0.0)), "{now:?} {stock:?}");
        let doc = s.document.as_ref().unwrap();
        // A round hole is one round face, not a row of flats.
        assert!((7..=8).contains(&doc.face_count()), "{} faces", doc.face_count());
        assert!(s.unclassified_notice().is_none());
        plan(&mut s);
        if process == MachineProcess::Plasma {
            assert_eq!(s.cam_engine.operations.len(), 2, "{}", s.status);
            let g = commands::build_program(&mut s, false).unwrap();
            assert_eq!(g.matches("M3 $0 S1").count(), 2, "{g}");
        }
    }
}

/// Lettering of curves (the sample templates) comes out as sound bodies.
#[test]
fn sample_drawings_are_cut() {
    let samples = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/vorlagen");
    for (name, regions) in [("schild.svg", 2), ("text.svg", 3), ("rahmen.dxf", 2), ("example.svg", 7)] {
        for what in [DrawingUse::Pocket, DrawingUse::CutOut] {
            let dir = tempfile::tempdir().unwrap();
            let (mut s, _) = plate(dir.path(), MachineProcess::Milling, None);
            s.open_drawing(&samples.join(name), what).unwrap();
            assert_eq!(s.template_dialog.as_ref().unwrap().template.regions.len(), regions, "{name}");
            apply(&mut s).unwrap_or_else(|e| panic!("{name} {what:?}: {e}"));
            let n = s.document.as_ref().unwrap().bodies.len();
            assert_eq!(n, if what == DrawingUse::CutOut { regions } else { 1 }, "{name} {what:?}");
        }
    }
}

#[test]
fn what_cannot_be_done_is_said_before() {
    let dir = tempfile::tempdir().unwrap();
    let (mut s, svg) = plate(dir.path(), MachineProcess::Milling, None);
    s.open_drawing(&svg, DrawingUse::Pocket).unwrap();
    let mut d = s.template_dialog.take().unwrap();
    assert!(s.drawing_check(&d).is_ok());
    d.depth = 10.0;
    assert!(s.drawing_check(&d).is_err(), "through the plate");
    d.what = DrawingUse::CutOut;
    d.place.center.x += 40.0;
    assert_eq!(s.drawing_check(&d).unwrap_err(), t!("drawing.off_plate").to_string());
    d.what = DrawingUse::Through;
    d.place.center.x += 200.0;
    assert_eq!(s.drawing_check(&d).unwrap_err(), t!("drawing.misses").to_string());
    // Right across: the plate would be in two pieces, no file is left.
    d.place.center = part(&s).center().truncate();
    let files = || std::fs::read_dir(dir.path()).unwrap().count();
    let before = files();
    let (mut job, model) = s.drawing_job(&d).unwrap();
    for o in &mut job.outlines {
        *o = crate::cad::drawing::Outline {
            outer: {
                let c = part(&s).center().truncate();
                let p = [(-5.0, -50.0), (5.0, -50.0), (5.0, 50.0), (-5.0, 50.0)].map(|(x, y)| c + DVec2::new(x, y));
                (0..4).map(|i| crate::cad::dxf::Seg::Line(p[i], p[(i + 1) % 4])).collect()
            },
            holes: vec![],
        };
    }
    assert_eq!(crate::cad::drawing::make(&job, &model).unwrap_err(), t!("drawing.falls_apart").to_string());
    assert_eq!(files(), before);
    // No engraving without a stock; none at all by plasma.
    assert!(s.drawing_refused(DrawingUse::Engrave).is_some() && s.drawing_refused(DrawingUse::Through).is_none());
    s.cam.tool_library.machine.process = MachineProcess::Plasma;
    assert!(s.drawing_refused(DrawingUse::Pocket).is_some() && s.drawing_refused(DrawingUse::CutOut).is_none());
}

/// The window: every use can be seen, the mouse moves the drawing, and the
/// written file leads to the import.
#[test]
fn the_window_moves_the_drawing_and_hands_the_part_over() {
    use eframe::egui::{self, Event, PointerButton, Pos2};
    let dir = tempfile::tempdir().unwrap();
    let (mut s, svg) = plate(dir.path(), MachineProcess::Milling, None);
    s.open_drawing(&svg, DrawingUse::CutOut).unwrap();
    let start = s.template_dialog.as_ref().unwrap().place.center;
    let ctx = egui::Context::default();
    let mut text = String::new();
    let mut frame = |s: &mut AppState, events: Vec<Event>| {
        let screen = egui::Rect::from_min_size(Pos2::ZERO, egui::vec2(1200.0, 900.0));
        let mut made = None;
        let out = ctx.run(egui::RawInput { screen_rect: Some(screen), events, ..Default::default() }, |ctx| made = crate::ui::template_window::show(ctx, s, false));
        text.clear();
        for c in out.shapes {
            if let egui::Shape::Text(t) = &c.shape {
                text.push_str(t.galley.text());
                text.push('\n');
            }
        }
        (made, ctx.memory(|m| m.area_rect(egui::Id::new("engrave_template_window"))), text.clone())
    };
    frame(&mut s, vec![]);
    let (_, area, seen) = frame(&mut s, vec![]);
    for u in DrawingUse::ALL {
        assert!(seen.contains(u.label()), "{seen}");
    }
    let area = area.unwrap();
    let from = Pos2::new(area.left() + 150.0, area.center().y + 20.0);
    let button = |pos, pressed| Event::PointerButton { pos, button: PointerButton::Primary, pressed, modifiers: Default::default() };
    frame(&mut s, vec![Event::PointerMoved(from)]);
    frame(&mut s, vec![button(from, true)]);
    frame(&mut s, vec![Event::PointerMoved(from + egui::vec2(20.0, -10.0))]);
    frame(&mut s, vec![button(from + egui::vec2(20.0, -10.0), false)]);
    let by = s.template_dialog.as_ref().unwrap().place.center - start;
    assert!(by.x > 1.0 && by.y > 0.5 && (by.x / by.y - 2.0).abs() < 1e-3, "{by:?}");
    // A failure stays in the window, a file goes on to the import.
    let (tx, rx) = std::sync::mpsc::channel();
    tx.send(Err("disk full".to_string())).unwrap();
    s.drawing_job = Some(rx);
    frame(&mut s, vec![]);
    assert!(frame(&mut s, vec![]).2.contains("disk full"));
    let (tx, rx) = std::sync::mpsc::channel();
    tx.send(Ok(PathBuf::from("neu.step"))).unwrap();
    s.drawing_job = Some(rx);
    assert_eq!(frame(&mut s, vec![]).0, Some(PathBuf::from("neu.step")));
    assert!(s.template_dialog.is_none() && s.pending_sheet.is_some());
}

/// 2026-12-29: engraved, the tool's middle runs on the lines drawn, all of
/// them and nowhere else — not along the middle of the areas between them.
/// By the tile and by the auto plan; the part check lets only the groove be
/// cut, and the program can be written. As areas (lettering) it stays V-carved.
#[test]
fn an_engraving_follows_the_lines_drawn() {
    use crate::cam::toolpath::MotionType;
    use crate::cam::OperationKind as K;
    let sample = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/vorlagen/schild.svg");
    for (cmd, depth) in [("strat.engrave", 0.1), ("plan.auto", 0.04), ("plan.auto", 0.3)] {
        let dir = tempfile::tempdir().unwrap();
        let step = shapes::make(&ShapeSpec { height: 1.0, ..Default::default() }, dir.path()).unwrap();
        let mut s = AppState::new();
        s.cam.tool_library = crate::cam::tool_library::ToolLibrary::default();
        // A pointed tool as in a usual tool table: 90°, Ø4.
        let lib = &mut s.cam.tool_library;
        let mut point = lib.tools.iter().find(|t| t.kind == crate::cam::tool::ToolKind::EndMill).unwrap().clone();
        point.number = 81;
        point.name = "Fasenfräser D4 90 Grad".into();
        point.kind = crate::cam::tool::ToolKind::ChamferMill;
        point.diameter = 4.0;
        point.tip_angle_deg = 90.0;
        point.tip_diameter = 0.0;
        point.corner_radius = 0.0;
        point.flute_length = 6.0;
        point.overall_length = 50.0;
        lib.tools.push(point);
        import(&mut s, &step, None);
        commands::create_stock_from_spec(&mut s).unwrap();
        s.open_drawing(&sample, DrawingUse::Engrave).unwrap();
        let d = s.template_dialog.take().unwrap();
        assert!(d.follow_lines);
        let fid = s.engrave_drawing(&d.name, &d.template, &d.place, depth, d.follow_lines, None).unwrap();
        run(&mut s, cmd);
        run(&mut s, "plan.toolpaths");
        let op = s.cam_engine.operations.iter().find(|o| o.feature_id == fid).unwrap_or_else(|| panic!("{cmd}: {}", s.status)).clone();
        assert_eq!(op.kind, K::Engraving);
        let tp = &s.cam.toolpaths[&op.toolpath_id.unwrap_or_else(|| panic!("{cmd} {depth}: {:?} {}", op.strategy_notes, s.status))];
        let top = part(&s).max.z;
        let rings: Vec<Vec<(f64, f64)>> = d.template.placed_at(&d.place).iter().map(|r| r.iter().map(|p| (p.x, p.y)).collect()).collect();
        let off = |rings: &[Vec<(f64, f64)>], p: (f64, f64)| rings.iter().map(|r| crate::geometry::polygon::edge_distance(r, p)).fold(f64::INFINITY, f64::min);
        let mut cut = Vec::new();
        let mut length = 0.0;
        for w in tp.points.windows(2) {
            let (a, b) = (w[0].position, w[1].position);
            if w[1].motion == MotionType::Rapid || a.z > top + 1e-6 || b.z > top + 1e-6 {
                continue;
            }
            for t in [0.0, 0.5, 1.0] {
                let p = a.lerp(b, t);
                assert!(off(&rings, (p.x, p.y)) < 0.01, "{cmd}: beside the lines at {p:?}");
            }
            if (a.z - top + depth).abs() < 1e-6 && (b.z - top + depth).abs() < 1e-6 {
                cut.push(vec![(a.x, a.y), (b.x, b.y)]);
                length += a.distance(b);
            }
        }
        for p in rings.iter().flatten() {
            assert!(off(&cut, *p) < 0.02, "{cmd}: {p:?} is not engraved, {} off, {} pieces, lowest {}", off(&cut, *p), cut.len(), tp.points.iter().map(|q| q.position.z - top).fold(0.0, f64::min));
        }
        let drawn: f64 = rings.iter().map(|r| (0..r.len()).map(|i| { let (a, b) = (r[i], r[(i + 1) % r.len()]); (b.0 - a.0).hypot(b.1 - a.1) }).sum::<f64>()).sum();
        assert!(length >= drawn - 0.1 && length < drawn + 25.0 * rings.len() as f64, "once round each: {length} of {drawn}");
        if let Ok(f) = std::env::var("ENGRAVE_SVG") {
            let mut o = String::from("<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"1000\" height=\"600\" viewBox=\"0 0 100 60\"><rect width=\"100\" height=\"60\" fill=\"#999\"/>");
            let m = part(&s).min;
            for c in &cut {
                o += &format!("<line x1=\"{}\" y1=\"{}\" x2=\"{}\" y2=\"{}\" stroke=\"#c00\" stroke-width=\".3\"/>", c[0].0 - m.x, 60.0 - c[0].1 + m.y, c[1].0 - m.x, 60.0 - c[1].1 + m.y);
            }
            std::fs::write(f, o + "</svg>").unwrap();
        }
        s.cam.active_toolpath = op.toolpath_id;
        let rep = s.cam.scan_active_path_collisions(Some(&s.cam_engine), &s.scene, false).unwrap();
        assert!(rep.hits.is_empty(), "{cmd}: {}", rep.summary());
        // V-Carving is said to need areas.
        let n = s.cam_engine.operations.len();
        s.cam_engine.select_feature_only(fid);
        run(&mut s, "strat.vcarve");
        assert_eq!(s.cam_engine.operations.len(), n, "{}", s.status);
        // As areas: the auto plan V-carves.
        let areas = s.engrave_drawing(&d.name, &d.template, &d.place, depth.max(0.1), false, None).unwrap();
        run(&mut s, "plan.auto");
        assert!(s.cam_engine.operations.iter().any(|o| o.feature_id == areas && o.kind == K::VCarving), "{}", s.status);
    }
}

/// 2026-12-29: the safe height of the setup is where every sideways rapid
/// runs, of every operation of a plan; a larger clearance of an operation
/// goes first, and switched off the operation's clearance holds alone.
#[test]
fn rapids_run_at_the_safe_height_of_the_setup() {
    use crate::cam::toolpath::MotionType;
    let mut kinds = std::collections::BTreeSet::new();
    let gallery = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/feature_gallery.step");
    let mut s = AppState::new();
    s.cam.tool_library = crate::cam::tool_library::ToolLibrary::default();
    import(&mut s, &gallery, None);
    commands::create_stock_from_spec(&mut s).unwrap();
    run(&mut s, "plan.auto");
    let mut made = Vec::new();
    // Lowest sideways rapid of each path, over the stock's top.
    let mut heights = |s: &mut AppState, over: f64, on: bool| {
        let top = s.cam.stock.as_ref().unwrap().aabb.max.z;
        s.cam.clearance_enabled = on;
        s.cam.clearance_z = top + over;
        run(s, "plan.toolpaths");
        let mut low = f64::INFINITY;
        let mut n = 0;
        for o in &s.cam_engine.operations {
            let Some(tp) = o.toolpath_id.and_then(|t| s.cam.toolpaths.get(&t)) else { continue };
            if o.approach.z < 0.999 {
                continue;
            }
            n += 1;
            kinds.insert(format!("{:?}", o.kind));
            for w in tp.points.windows(2) {
                let (a, b) = (w[0].position, w[1].position);
                if w[1].motion == MotionType::Rapid && (b - a).truncate().length() > 1e-3 {
                    low = low.min(a.z.min(b.z) - top);
                }
            }
            for e in [&tp.points[0], tp.points.last().unwrap()] {
                assert!(!on || e.position.z - top >= over - 1e-6, "{}: starts or ends at {}", o.name, e.position.z - top);
            }
        }
        made.push(n);
        low
    };
    let high = heights(&mut s, 32.0, true);
    let small = heights(&mut s, 1.0, true);
    let off = heights(&mut s, 32.0, false);
    assert!((high - 32.0).abs() < 1e-6, "{high}");
    assert!((1.0 - 1e-6..32.0).contains(&small) && off < 32.0, "{small} {off}");
    assert!(made[0] > 5 && made[0] == made[1] && made[0] == made[2], "no path is lost: {made:?}");
    assert!(kinds.len() >= 4, "{kinds:?}");
}

/// A simple part comes with its raw block, as large as itself: round for a
/// circle, a shaft and a tube (along their axis), else rectangular. It is
/// planned as it is; on the plasma cutter the cuts are those without one.
#[test]
fn a_simple_part_brings_a_stock_of_its_own_size() {
    use crate::cad::shapes::{BarAxis, ShapeKind as K};
    use crate::cam::stock::StockShape;
    let dir = tempfile::tempdir().unwrap();
    let new = |spec: &ShapeSpec, process, stock: bool| {
        let step = shapes::make(spec, dir.path()).unwrap();
        let mut s = AppState::new();
        s.cam.tool_library = crate::cam::tool_library::ToolLibrary::default();
        s.cam.tool_library.machine.process = process;
        s.cam.tool_library.machine.plasma.materials[0].thickness = 10.0;
        s.pending_shape = stock.then(|| (step.clone(), spec.stock()));
        import(&mut s, &step, None);
        s
    };
    let d = ShapeSpec { height: 10.0, ..Default::default() };
    let kinds = K::ALL.map(|kind| ShapeSpec { kind, ..d.clone() });
    let lying = [BarAxis::Y, BarAxis::Z].map(|axis| ShapeSpec { kind: K::Shaft, axis, ..d.clone() });
    // As long as it is thick.
    let short = [BarAxis::X, BarAxis::Y].map(|axis| ShapeSpec { kind: K::Shaft, axis, length: 50.0, ..d.clone() });
    for spec in kinds.iter().chain(&lying).chain(&short) {
        let mut s = new(spec, MachineProcess::Milling, true);
        let stock = s.cam.stock.clone().unwrap_or_else(|| panic!("{spec:?}: {}", s.status));
        let p = part(&s);
        assert!(close(stock.aabb.min, p.min) && close(stock.aabb.max, p.max), "{spec:?}: {:?} {p:?}", stock.aabb);
        let round = matches!(spec.kind, K::Disc | K::Shaft | K::Tube);
        assert_eq!(!matches!(stock.shape, StockShape::Aabb), round, "{spec:?}: {:?}", stock.shape);
        if round {
            let axis = match (spec.kind.bar(), spec.axis) {
                (true, BarAxis::X) => DVec3::X,
                (true, BarAxis::Y) => DVec3::Y,
                _ => DVec3::Z,
            };
            assert!(stock.is_bar_along(axis), "{spec:?}: {:?}", stock.shape);
        }
        assert!((p.min.z - s.cam.stock_floor_z()).abs() < 1e-6 && s.pending_shape.is_none(), "{spec:?}");
        // Turned or clamped in the chuck it is made again the same way.
        assert_eq!(s.stock_origin, Some(crate::app::state::StockOrigin::Dialog(spec.stock())));
        // Its window opens with these values, and with the sizes it has.
        for loaded in [false, true] {
            if loaded {
                s.stock_origin = None;
            }
            crate::app::commands::open_stock_edit(&mut s);
            let e = s.stock_dialog.take().unwrap_or_else(|| panic!("{spec:?}: {}", s.status)).spec;
            assert_eq!(e.form == crate::cam::stock_spec::StockForm::Round, round);
            crate::app::commands::create_stock(&mut s, e).unwrap();
            let again = s.cam.stock.as_ref().unwrap();
            assert!((again.aabb.min - stock.aabb.min).length() < 1e-4 && (again.aabb.max - stock.aabb.max).length() < 1e-4, "{spec:?} {loaded}: {:?}", again.aabb);
        }
        if spec.kind == K::Rect {
            plan(&mut s);
        }
    }
    for kind in [K::Rect, K::Frame, K::Disc] {
        let cuts = |stock| {
            let mut s = new(&ShapeSpec { kind, ..d.clone() }, MachineProcess::Plasma, stock);
            run(&mut s, "plasma.plan");
            run(&mut s, "plan.toolpaths");
            // In the order of the plan (the paths themselves have none).
            let paths = s.cam_engine.operations.iter().filter_map(|o| s.cam.toolpaths.get(&o.toolpath_id?));
            paths.map(|t| t.points.iter().map(|p| p.position).collect::<Vec<_>>()).collect::<Vec<_>>()
        };
        let (with, without) = (cuts(true), cuts(false));
        assert!(!with.is_empty() && with.len() == without.len(), "{kind:?}");
        for (a, b) in with.iter().zip(&without) {
            assert!(a.len() == b.len() && a.iter().zip(b).all(|(p, q)| (*p - *q).length() < 0.05), "{kind:?}: {:?} {:?}", &a[..3], &b[..3]);
        }
    }
}

/// 2026-12-29: lettering starts at the end nearest to the work zero and goes
/// through letter by letter, not from its middle: V-carved, engraved as areas
/// and along the lines drawn.
#[test]
fn an_engraving_starts_near_the_work_zero() {
    use crate::cam::toolpath::MotionType;
    use crate::cam::OperationKind as K;
    let dir = tempfile::tempdir().unwrap();
    let svg = dir.path().join("reihe.svg");
    // Six strokes 1.5 × 8 side by side, 10 mm apart.
    let bars: String = (0..6).map(|i| format!("M{x} 0 h1.5 v8 h-1.5 Z ", x = 10 * i)).collect();
    std::fs::write(&svg, format!(r#"<svg xmlns="http://www.w3.org/2000/svg" width="51.5mm" height="8mm" viewBox="0 0 51.5 8"><path d="{bars}"/></svg>"#)).unwrap();
    let step = shapes::make(&ShapeSpec { height: 5.0, ..Default::default() }, dir.path()).unwrap();
    for (cmd, kind, lines) in [("strat.vcarve", K::VCarving, false), ("strat.engrave", K::Engraving, false), ("strat.engrave", K::Engraving, true)] {
        for right in [false, true] {
            let mut s = AppState::new();
            s.cam.tool_library = crate::cam::tool_library::ToolLibrary::default();
            add_v_cutter(&mut s);
            import(&mut s, &step, None);
            commands::create_stock_from_spec(&mut s).unwrap();
            let bb = part(&s);
            let zero = if right { bb.max } else { DVec3::new(bb.min.x, bb.min.y, bb.max.z) };
            s.cam.set_wcs_origin_everywhere(&mut s.cam_engine, zero);
            s.open_drawing(&svg, DrawingUse::Engrave).unwrap();
            let d = s.template_dialog.take().unwrap();
            let fid = s.engrave_drawing(&d.name, &d.template, &d.place, 0.2, lines, None).unwrap();
            run(&mut s, cmd);
            run(&mut s, "plan.toolpaths");
            let op = s.cam_engine.operations.iter().find(|o| o.feature_id == fid && o.kind == kind).unwrap_or_else(|| panic!("{cmd}: {}", s.status)).clone();
            let tp = &s.cam.toolpaths[&op.toolpath_id.unwrap_or_else(|| panic!("{cmd}: {:?} {}", op.strategy_notes, s.status))];
            let left = d.place.center.x - 0.5 * d.place.width;
            let mut seen: Vec<usize> = Vec::new();
            for p in tp.points.iter().filter(|p| p.motion == MotionType::Feed) {
                let i = ((p.position.x - left) / 10.0).round() as usize;
                if seen.last() != Some(&i) {
                    seen.push(i);
                }
            }
            let mut want: Vec<usize> = (0..6).collect();
            if right {
                want.reverse();
            }
            assert_eq!(seen, want, "{cmd} lines {lines} right {right}");
            // At the near end of the stroke, not in its middle.
            let first = tp.points[0].position;
            assert!((first.y - d.place.center.y) * (zero.y - d.place.center.y) > 0.0, "{cmd} lines {lines} right {right}: {first:?}");
        }
    }
}

/// Ø4, 90°, as in a usual tool table.
fn add_v_cutter(s: &mut AppState) {
    let lib = &mut s.cam.tool_library;
    let mut point = lib.tools.iter().find(|t| t.kind == crate::cam::tool::ToolKind::EndMill).unwrap().clone();
    point.number = 81;
    point.kind = crate::cam::tool::ToolKind::ChamferMill;
    point.diameter = 4.0;
    point.tip_angle_deg = 90.0;
    point.tip_diameter = 0.0;
    point.corner_radius = 0.0;
    point.flute_length = 6.0;
    point.overall_length = 50.0;
    lib.tools.push(point);
}

/// 2026-12-29: a drawing laid on 0.1 mm deep is engraved as deep as the
/// operation says afterwards, deeper or shallower; 0 is the drawing's depth.
#[test]
fn the_depth_of_the_operation_counts_for_a_drawing() {
    use crate::cam::toolpath::MotionType;
    use crate::cam::OperationKind as K;
    let sample = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/vorlagen/schild.svg");
    let dir = tempfile::tempdir().unwrap();
    let step = shapes::make(&ShapeSpec { height: 5.0, ..Default::default() }, dir.path()).unwrap();
    for (cmd, kind, lines) in [("strat.vcarve", K::VCarving, false), ("strat.engrave", K::Engraving, false), ("strat.engrave", K::Engraving, true)] {
        let mut s = AppState::new();
        s.cam.tool_library = crate::cam::tool_library::ToolLibrary::default();
        add_v_cutter(&mut s);
        import(&mut s, &step, None);
        commands::create_stock_from_spec(&mut s).unwrap();
        s.open_drawing(&sample, DrawingUse::Engrave).unwrap();
        let d = s.template_dialog.take().unwrap();
        let fid = s.engrave_drawing(&d.name, &d.template, &d.place, 0.1, lines, None).unwrap();
        run(&mut s, cmd);
        let top = part(&s).max.z;
        // Along the lines nearly down to the table (at 5.0 mm the tool touches it).
        let far = if lines { 4.9 } else { 0.6 };
        for (wanted, deep) in [(0.1, 0.1), (0.3, 0.3), (0.05, 0.05), (0.0, 0.1), (far, far)] {
            let i = s.cam_engine.operations.iter().position(|o| o.feature_id == fid && o.kind == kind).unwrap_or_else(|| panic!("{cmd}: {}", s.status));
            s.cam_engine.operations[i].depth = wanted;
            run(&mut s, "plan.toolpaths");
            let op = s.cam_engine.operations[i].clone();
            let what = format!("{cmd} lines {lines} {wanted}: {:?} {}", op.strategy_notes, s.status);
            let tp = &s.cam.toolpaths[&op.toolpath_id.unwrap_or_else(|| panic!("{what}"))];
            let low = tp.points.iter().filter(|p| p.motion == MotionType::Feed).map(|p| p.position.z - top).fold(0.0, f64::min);
            assert!((low + deep).abs() < 1e-3, "{low} {what}");
            s.cam.active_toolpath = op.toolpath_id;
            let rep = s.cam.scan_active_path_collisions(Some(&s.cam_engine), &s.scene, false).unwrap();
            assert!(rep.hits.is_empty(), "{what}: {}", rep.summary());
        }
        // Only the stock (5 mm) sets a limit.
        let i = s.cam_engine.operations.iter().position(|o| o.feature_id == fid && o.kind == kind).unwrap();
        s.cam_engine.operations[i].depth = 5.5;
        run(&mut s, "plan.toolpaths");
        let op = &s.cam_engine.operations[i];
        assert!(op.toolpath_id.is_none(), "{cmd} {lines}");
        assert!(op.strategy_notes.iter().any(|n| n.contains("5.00 mm")), "{:?} {}", op.strategy_notes, s.status);
        // Less again: nothing of the refusal stays.
        s.cam_engine.operations[i].depth = 0.3;
        run(&mut s, "plan.toolpaths");
        assert!(s.cam_engine.operations[i].toolpath_id.is_some(), "{cmd} {lines}: {}", s.status);
    }
}

/// The same for an engraving of the CAD model (0.8 mm deep): its depth is
/// only where the operation starts from.
#[test]
fn the_depth_of_the_operation_counts_for_the_model() {
    use crate::cam::toolpath::MotionType;
    let step = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/engraved_cylinder.step");
    let mut s = AppState::new();
    s.cam.tool_library = crate::cam::tool_library::ToolLibrary::default();
    let lib = &mut s.cam.tool_library;
    let mut fine = lib.tools.iter().find(|t| t.kind == crate::cam::tool::ToolKind::EndMill).unwrap().clone();
    fine.number = 82;
    fine.diameter = 1.0;
    fine.flute_length = 4.0;
    lib.tools.push(fine);
    import(&mut s, &step, None);
    commands::create_stock_from_spec(&mut s).unwrap();
    let f = s.cam_engine.features.iter().find(|f| f.kind == crate::cam::FeatureKind::Engraving && f.orientation.z > 0.9).unwrap().clone();
    s.cam_engine.select_feature_only(f.id);
    run(&mut s, "strat.engrave");
    let floor = f.bounds.unwrap().min.z;
    for wanted in [f.dimensions.depth, 0.4, 2.0] {
        let i = s.cam_engine.operations.iter().position(|o| o.feature_id == f.id).unwrap_or_else(|| panic!("{}", s.status));
        s.cam_engine.operations[i].depth = wanted;
        run(&mut s, "plan.toolpaths");
        let op = s.cam_engine.operations[i].clone();
        let tp = &s.cam.toolpaths[&op.toolpath_id.unwrap_or_else(|| panic!("{wanted}: {:?} {}", op.strategy_notes, s.status))];
        let low = tp.points.iter().filter(|p| p.motion == MotionType::Feed).map(|p| p.position.z).fold(f64::INFINITY, f64::min);
        assert!((low - floor - f.dimensions.depth + wanted).abs() < 0.02, "{wanted}: {low}, floor {floor}");
    }
}

/// 2026-12-29: laid on a tube, a drawing lay flat on its top. It is wound
/// round the mantle, goes with the part into the chuck and is engraved on
/// the 4th axis: along its lines or as areas, only where it is drawn.
#[test]
fn a_drawing_is_wound_round_a_tube_along_its_lines() {
    wound_round_a_tube("berlin.svg", "strat.engrave", crate::cam::OperationKind::WrappedEngraving, true);
}

#[test]
fn a_drawing_is_wound_round_a_tube_as_areas() {
    wound_round_a_tube("schild.svg", "strat.vcarve", crate::cam::OperationKind::WrappedVCarving, false);
}

/// Areas within the openings of others: refused before, their own openings
/// were cut.
#[test]
fn fine_areas_are_v_carved_round_a_tube() {
    wound_round_a_tube("berlin.svg", "strat.vcarve", crate::cam::OperationKind::WrappedVCarving, false);
}

#[test]
fn a_drawing_wound_round_a_tube_is_planned_by_the_auto_plan() {
    wound_round_a_tube("schild.svg", "plan.auto", crate::cam::OperationKind::WrappedEngraving, true);
}

fn wound_round_a_tube(sample: &str, cmd: &str, kind: crate::cam::OperationKind, lines: bool) {
    wound_round(sample, cmd, kind, lines, false);
}

/// 2027-01-01: a tube drawn with a wall of 1.00 mm was offered one of 1.01,
/// its bore read 0.7 nm too small. A wall really thicker is still rounded up.
#[test]
fn a_tube_is_offered_the_wall_it_is_drawn_with() {
    use crate::cad::shapes::ShapeKind;
    use crate::cam::stock_spec::{StockForm, StockSizing, StockSpec};
    let dir = tempfile::tempdir().unwrap();
    for (diameter, wall) in [(50.0, 1.0), (120.0, 2.25)] {
        let step = shapes::make(&ShapeSpec { kind: ShapeKind::Tube, diameter, tube_wall: wall, length: 260.0, ..Default::default() }, dir.path()).unwrap();
        let mut s = AppState::new();
        import(&mut s, &step, None);
        s.stock_spec = StockSpec { form: StockForm::Round, sizing: StockSizing::PartOnly, wall: 0.0, ..Default::default() };
        let part = crate::cam::CamSession::union_cad_aabb(&s.scene, &s.model_object_ids()).unwrap();
        let mut dlg = crate::ui::stock_dialog::StockDialog::open(&s, part);
        assert!((dlg.spec.wall - wall).abs() < 1e-9, "Ø{diameter} × {wall}: {}", dlg.spec.wall);
        let inner = dlg.inner;
        for (off, more) in [(6.8e-7, 0.0), (-6.8e-7, 0.0), (0.001, 0.01)] {
            dlg.inner = inner.map(|r| r - off);
            let least = dlg.least_wall(None).unwrap();
            assert!((least - wall - more).abs() < 1e-9, "Ø{diameter} × {wall}, {off}: {least}");
        }
        commands::create_stock(&mut s, dlg.spec.clone()).unwrap();
    }
}

/// A tube as stock: only a wall that holds the part, told again when the
/// stock is edited, and an engraving deeper than the wall is warned of.
#[test]
fn a_tube_is_made_of_a_tube_and_a_deep_engraving_is_warned_of() {
    use crate::cad::shapes::ShapeKind;
    use crate::cam::machine_kinematics::{RotaryAxis, RotaryAxisName, RotaryChuck, RotaryConfig};
    use crate::cam::stock_spec::{StockForm, StockSpec};
    let dir = tempfile::tempdir().unwrap();
    let make = |kind| shapes::make(&ShapeSpec { kind, diameter: 50.0, tube_wall: 5.0, length: 150.0, ..Default::default() }, dir.path()).unwrap();
    let sample = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/vorlagen/schild.svg");
    let round = |wall: f64| StockSpec { form: StockForm::Round, radial: 1.0, wall, ..Default::default() };
    let mut s = AppState::new();
    s.cam.tool_library = crate::cam::tool_library::ToolLibrary::default();
    let chuck = RotaryChuck { axis_height: 80.0, axis_cross: 0.0, face_pos: -100.0, chuck_d: 100.0, body_len: 55.0, jaw_len: 30.0, on_table: true };
    s.cam_engine.machine_kinematics.rotary = RotaryConfig::Configured(RotaryAxis { name: RotaryAxisName::A, axis_machine: DVec3::X, limits_deg: None, center_wcs: None, reversed: false, chuck: Some(chuck) });
    s.cam_engine.machine_kinematics.postprocessor_rotary_output = true;
    s.cam.tool_library.machine.kinematics = s.cam_engine.machine_kinematics;

    // A solid shaft needs a solid bar.
    import(&mut s, &make(ShapeKind::Shaft), None);
    assert_eq!(commands::create_stock(&mut s, round(6.0)).unwrap_err(), t!("stock_spec.wall_part_solid"));
    import(&mut s, &make(ShapeKind::Tube), None);
    assert_eq!(commands::create_stock(&mut s, round(5.5)).unwrap_err(), t!("stock_spec.wall_too_thin", need = "6.00"));
    let part = crate::cam::CamSession::union_cad_aabb(&s.scene, &s.model_object_ids()).unwrap();
    // The dialog offers the thinnest wall and shows the tube.
    // A tube is offered as a tube, with the allowance as part of the wall; a
    // shaft and a ring as solid.
    s.stock_spec = round(0.0);
    let dlg = crate::ui::stock_dialog::StockDialog::open(&s, part);
    assert!((dlg.spec.wall - 6.0).abs() < 1e-9 && dlg.wall_auto, "{}", dlg.spec.wall);
    for (kind, length) in [(ShapeKind::Shaft, 150.0), (ShapeKind::Tube, 20.0)] {
        let step = shapes::make(&ShapeSpec { kind, diameter: 50.0, tube_wall: 5.0, length, ..Default::default() }, dir.path()).unwrap();
        let mut other = AppState::new();
        import(&mut other, &step, None);
        other.stock_spec = round(0.0);
        let part = crate::cam::CamSession::union_cad_aabb(&other.scene, &other.model_object_ids()).unwrap();
        assert_eq!(crate::ui::stock_dialog::StockDialog::open(&other, part).spec.wall, 0.0, "{kind:?} {length}");
    }
    let dlg = crate::ui::stock_dialog::StockDialog::open(&s, part);
    assert!((dlg.inner[0] - 20.0).abs() < 1e-3 && dlg.inner[1] < 0.05 && dlg.inner[2] < 0.05, "{:?}", dlg.inner);
    s.stock_dialog = Some(dlg.clone());
    let ctx = eframe::egui::Context::default();
    let mut seen = String::new();
    for _ in 0..3 {
        let out = ctx.run(Default::default(), |ctx| crate::ui::stock_dialog::show(ctx, &mut s));
        seen = out.shapes.iter().filter_map(|c| if let eframe::egui::Shape::Text(t) = &c.shape { Some(t.galley.text().to_string()) } else { None }).collect::<Vec<_>>().join("\n");
    }
    assert!(seen.contains(t!("stock_dialog.wall_fit", need = "6.00").as_str()), "{seen}");
    assert!(seen.contains(t!("stock_dialog.result_tube", d = "52.00", len = "152.00", wall = "6.00", inner = "40.00").as_str()), "{seen}");
    s.stock_dialog = None;
    crate::ui::stock_dialog::accept(&mut s, &dlg).unwrap();
    assert!((s.cam.stock.as_ref().unwrap().bore() - 20.0).abs() < 1e-3);
    assert_eq!(s.stock_spec.wall, 0.0, "the next part starts solid");
    let again = s.cam.spec_of_stock(&s.scene, part, None).unwrap();
    assert!((again.wall - 6.0).abs() < 1e-3, "{again:?}");

    for (depth, through) in [(3.0, false), (5.5, true)] {
        import(&mut s, &make(ShapeKind::Tube), None);
        // The stock as big as the tube: 5 mm of wall under the engraving.
        commands::create_stock(&mut s, StockSpec { radial: 0.0, ..round(5.0) }).unwrap();
        s.open_drawing(&sample, DrawingUse::Engrave).unwrap();
        let mut d = s.template_dialog.take().unwrap();
        d.place.width = 60.0;
        s.engrave_drawing(&d.name, &d.template, &d.place, depth, true, d.mantle()).unwrap();
        let (change, mount) = crate::app::part_pose::mount_on_rotary_pose(&s, 10.0, false).unwrap();
        assert!(s.request_mount(change, mount, |_| true));
        let (path, pose, _) = s.pending_reimport.take().unwrap();
        import(&mut s, &path, Some(pose));
        assert!((s.cam.stock.as_ref().unwrap().bore() - 20.0).abs() < 1e-3, "clamped, the stock stays a tube: {}", s.status);
        let fid = s.cam_engine.features.iter().find(|f| crate::cam::engrave_template::is_template(f) && (f.dimensions.depth - depth).abs() < 1e-6).unwrap().id;
        s.cam_engine.select_feature_only(fid);
        run(&mut s, "strat.engrave");
        run(&mut s, "plan.toolpaths");
        let o = s.cam_engine.operations.iter().find(|o| o.feature_id == fid).unwrap_or_else(|| panic!("{depth}: {}", s.status)).clone();
        assert!(o.toolpath_id.is_some(), "{depth}: {:?} {}", o.strategy_notes, s.status);
        let want = t!("wrap.engrave_through", depth = format!("{depth:.2}"), wall = "5.00");
        assert_eq!(o.strategy_notes.iter().any(|n| n.contains(want.as_str())), through, "{depth}: {:?}", o.strategy_notes);
    }
}

/// 2026-12-29: drawn wider until its ends meet, a drawing goes round exactly
/// once (it jumped back) and is cut all round.
#[test]
fn a_drawing_goes_round_once_and_its_lines_meet() {
    wound_round("schild.svg", "strat.engrave", crate::cam::OperationKind::WrappedEngraving, true, true);
}

#[test]
fn a_drawing_goes_round_once_and_its_areas_meet() {
    wound_round("schild.svg", "strat.vcarve", crate::cam::OperationKind::WrappedVCarving, false, true);
}

fn wound_round(sample: &str, cmd: &str, kind: crate::cam::OperationKind, lines: bool, closed: bool) {
    use crate::cad::shapes::ShapeKind;
    use crate::cam::machine_kinematics::{RotaryAxis, RotaryAxisName, RotaryChuck, RotaryConfig};
    use crate::cam::toolpath::MotionType;
    let text = sample.strip_prefix("text:");
    let sample = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/vorlagen").join(sample);
    let dir = tempfile::tempdir().unwrap();
    let step = shapes::make(&ShapeSpec { kind: ShapeKind::Tube, diameter: 50.0, tube_wall: 5.0, length: 150.0, ..Default::default() }, dir.path()).unwrap();
    let (r, depth) = (25.0, 0.3);
    let mut s = AppState::new();
    s.cam.tool_library = crate::cam::tool_library::ToolLibrary::default();
    add_v_cutter(&mut s);
    let chuck = RotaryChuck { axis_height: 80.0, axis_cross: 0.0, face_pos: -100.0, chuck_d: 100.0, body_len: 55.0, jaw_len: 30.0, on_table: true };
    s.cam_engine.machine_kinematics.rotary = RotaryConfig::Configured(RotaryAxis {
        name: RotaryAxisName::A,
        axis_machine: DVec3::X,
        limits_deg: None,
        center_wcs: None,
        reversed: false,
        chuck: Some(chuck),
    });
    s.cam_engine.machine_kinematics.postprocessor_rotary_output = true;
    s.cam.tool_library.machine.kinematics = s.cam_engine.machine_kinematics;
    import(&mut s, &step, None);
    s.stock_spec = crate::cam::stock_spec::StockSpec { form: crate::cam::stock_spec::StockForm::Round, radial: 0.0, ..Default::default() };
    commands::create_stock_from_spec(&mut s).unwrap();

    match text {
        Some(text) => {
            write(&mut s, text, DrawingUse::Engrave);
            if lines {
                single_line(&mut s, "EMS Tech");
            }
        }
        None => s.open_drawing(&sample, DrawingUse::Engrave).unwrap(),
    }
    // The window offers it and shows the mantle unrolled.
    let ctx = eframe::egui::Context::default();
    let mut seen = String::new();
    for _ in 0..3 {
        let out = ctx.run(Default::default(), |ctx| {
            crate::ui::template_window::show(ctx, &mut s, false);
        });
        seen = out.shapes.iter().filter_map(|c| if let eframe::egui::Shape::Text(t) = &c.shape { Some(t.galley.text().to_string()) } else { None }).collect::<Vec<_>>().join("\n");
    }
    assert!(seen.contains(t!("drawing.wind")) && seen.contains(t!("drawing.unrolled", d = "50.0").as_str()), "{seen}");
    let mut d = s.template_dialog.take().unwrap();
    let m = *d.mantle().expect("round");
    assert!((m.radius - r).abs() < 1e-6 && (m.length - 150.0).abs() < 1e-6, "{m:?}");
    // As high as three quarters of the way round, more than the tube is wide.
    let size = d.template.size();
    d.place.width = 118.0 * size.x / size.y;
    if d.place.width > 100.0 {
        d.place.width = 100.0;
    }
    s.drawing_check(&d).unwrap();
    let mut off = d.clone();
    off.place.center += m.dir.truncate() * 60.0;
    assert_eq!(s.drawing_check(&off).unwrap_err(), t!("drawing.off_mantle"));
    off.wind = false;
    assert!(off.mantle().is_none());
    off = d.clone();
    off.depth = 25.0;
    assert!(s.drawing_check(&off).is_err());
    let mut height = {
        let (lo, hi) = d.template.placed_extent(&d.place).unwrap();
        hi - lo
    };
    let fid = s.engrave_drawing(&d.name, &d.template, &d.place, depth, lines, d.mantle()).unwrap();
    assert_eq!(s.status, t!("template.added_wound", name = &d.name));
    let f = s.cam_engine.feature(fid).unwrap().clone();
    assert_eq!(f.kind, crate::cam::FeatureKind::Wrapped);
    // Its outlines lie on the mantle, as long round it as drawn.
    let g = f.wrap.clone().unwrap();
    for p in f.inner_boundary_polylines.iter().flatten() {
        let q = *p - g.axis_point;
        assert!(((q - g.axis_dir * q.dot(g.axis_dir)).length() - r).abs() < 1e-6);
    }
    assert!((f.dimensions.primary - height.x).abs() < 1e-6 && (f.dimensions.secondary - height.y).abs() < 1e-6, "{:?} {height}", f.dimensions);
    // Pulled wider at the middle of a side: short of it, near it, past it.
    let turn = std::f64::consts::TAU * r;
    if closed {
        use crate::app::template_move::TemplateDrag;
        let sheet = crate::cam::engrave_template::Sheet::of(&f).unwrap();
        let frame = frame_of(&s, fid);
        let from = DVec2::new(0.5 * (frame.0.x + frame.1.x), frame.1.y);
        let drawn = height.y;
        let pulled = |to: f64| TemplateDrag { id: fid, sheet, frame, handle: Some(6), from, now: from + DVec2::new(0.0, to - drawn), off: false, fits: true };
        for (to, want) in [(turn - 3.0, turn - 3.0), (turn - 1.0, turn), (turn + 0.4, turn), (turn + 30.0, turn)] {
            let (lo, hi) = pulled(to).frame_now();
            assert!((hi.y - lo.y - want).abs() < 1e-9 && s.template_lies(&pulled(to)).is_ok(), "{to}: {}", hi.y - lo.y);
        }
        assert!(s.change_template(&pulled(turn + 0.4)), "{}", s.status);
        let (lo, hi) = frame_of(&s, fid);
        height.y = hi.y - lo.y;
        assert!((height.y - turn).abs() < 1e-6, "{height}");
        // At a corner in proportion: no more than once round, too.
        let at = TemplateDrag { handle: Some(2), from: frame.1, now: frame.1 + (frame.1 - frame.0) * 20.0, ..pulled(turn) };
        let (lo, hi) = at.frame_now();
        assert!((hi.y - lo.y - turn).abs() < 1e-9);
    }
    // Seen from above where the window showed it.
    let first = d.template.placed_at(&d.place)[0].clone();
    let near_top = first.iter().min_by(|a, b| (a.y - m.start.y).abs().total_cmp(&(b.y - m.start.y).abs())).unwrap();
    let phi = (near_top.y - m.start.y) / r;
    let there = DVec3::new(near_top.x, m.start.y + r * phi.sin(), m.start.z + r * phi.cos());
    assert!(f.inner_boundary_polylines.iter().flatten().any(|p| (*p - there).length() < 1e-6), "mirrored or moved");

    // Not clamped yet: no path, said why. Then into the chuck.
    s.cam_engine.select_feature_only(fid);
    if cmd != "plan.auto" {
        run(&mut s, cmd);
        assert!(!s.cam_engine.operations.iter().any(|o| o.kind == kind && o.toolpath_id.is_some()), "{}", s.status);
        s.cam_engine.operations.clear();
        s.cam_engine.recompute_order();
    }
    let (change, mount) = crate::app::part_pose::mount_on_rotary_pose(&s, 10.0, false).unwrap();
    assert!(s.request_mount(change, mount, |_| true));
    let (path, pose, _) = s.pending_reimport.take().unwrap();
    import(&mut s, &path, Some(pose));
    let wound: Vec<_> = s.cam_engine.features.iter().filter(|f| crate::cam::engrave_template::is_template(f)).cloned().collect();
    assert_eq!(wound.len(), 1, "it goes with the part: {}", s.status);
    let f = &wound[0];
    let m = s.drawing_mantles()[0];
    let g = f.wrap.clone().unwrap();
    assert!((g.axis_point - m.start).cross(m.dir).length() < 1e-4 && (m.start.z - 80.0).abs() < 1e-6, "{g:?} {m:?}");
    // On this mantle again it is the same.
    let again = crate::cam::engrave_template::wound_again(f, f.body_id, &[m]).unwrap();
    for (a, b) in again.inner_boundary_polylines.iter().flatten().zip(f.inner_boundary_polylines.iter().flatten()) {
        assert!((*a - *b).length() < 1e-6);
    }

    run(&mut s, cmd);
    // The tube's bore is no matter here.
    for o in s.cam_engine.operations.iter_mut().filter(|o| o.feature_id != f.id) {
        o.enabled = false;
    }
    s.cam_engine.recompute_order();
    run(&mut s, "plan.toolpaths");
    let op = s.cam_engine.operations.iter().find(|o| o.feature_id == f.id).unwrap_or_else(|| panic!("{cmd}: {}", s.status)).clone();
    assert_eq!(op.kind, kind, "{cmd}");
    let id = op.toolpath_id.unwrap_or_else(|| panic!("{cmd}: {:?} {}", op.strategy_notes, s.status));
    let tp = s.cam.toolpaths[&id].clone();
    let w = tp.rotary.unwrap();
    let flat: Vec<Vec<(f64, f64)>> = f.inner_boundary_polylines.iter().map(|l| l.iter().map(|p| {
        let c = w.cylindrical(*p);
        (c.0, c.1)
    }).collect()).collect();
    let gap = |u: f64, phi: f64| {
        flat.iter().flat_map(|l| l.windows(2)).map(|s| {
            let v = |p: f64| (p - phi + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU) - std::f64::consts::PI;
            let (a, b) = (DVec2::new(s[0].0 - u, v(s[0].1) * r), DVec2::new(s[1].0 - u, v(s[1].1) * r));
            if (a - b).length() > 100.0 { return f64::INFINITY; }
            let t = (-a.dot(b - a) / (b - a).length_squared().max(1e-18)).clamp(0.0, 1.0);
            (a + (b - a) * t).length()
        }).fold(f64::INFINITY, f64::min)
    };
    let mut low = r;
    let mut turned: (f64, f64) = (0.0, 0.0);
    for (i, p) in tp.points.iter().filter(|p| p.motion == MotionType::Feed).enumerate() {
        let (u, phi, rho) = w.cylindrical(p.position);
        low = low.min(rho);
        turned = (turned.0.min(phi), turned.1.max(phi));
        // Every point against every line would take minutes.
        if lines && i % 37 == 0 {
            assert!(gap(u, phi) < 0.02, "{cmd}: {:.3} beside the lines", gap(u, phi));
        }
    }
    assert!((r - low - depth).abs() < 2e-3, "{cmd}: {} deep", r - low);
    assert!((turned.1 - turned.0) * r > 0.9 * height.y, "all round it: {turned:?} {height}");
    s.cam.active_toolpath = Some(id);
    let rep = s.cam.scan_active_path_collisions(Some(&s.cam_engine), &s.scene, false).unwrap();
    assert!(rep.hits.is_empty(), "{cmd}: {}", rep.summary());
    s.select_toolpath_gui(id);
    let program = commands::build_program(&mut s, false).unwrap_or_else(|e| panic!("{cmd}: {e}"));
    assert!(program.contains(" A") && program.contains("G93"));
    // Deeper than wanted, or beside the drawing: the part is held.
    let tool = s.cam.tools[&op.tool_id.unwrap()].clone();
    for (du, dr) in [(1.5, 0.0), (0.0, -0.5)] {
        let mut wrong = tp.clone();
        for p in wrong.points.iter_mut() {
            let (u, phi, rho) = w.cylindrical(p.position);
            p.position = w.point_at(u + du, phi, rho + dr);
        }
        let e = s.cam.assert_part_intact(&s.cam_engine, &s.scene, s.document.as_ref(), &wrong, &tool, w.up);
        assert!(e.is_err(), "{cmd}: {du} beside, {dr} deeper passed");
    }
}

/// On a mantle of another size the drawing keeps its own; too long for it
/// it is left out. A plate has no mantle.
#[test]
fn a_wound_drawing_keeps_its_size_on_another_mantle() {
    use crate::cam::engrave_template::{Mantle, wound, wound_again};
    use crate::scene::object_id::{BodyId, FeatureId};
    let m = |radius: f64, length: f64| Mantle { start: DVec3::new(5.0, 2.0, radius), dir: DVec3::Y, length, radius };
    let (lo, hi) = m(10.0, 80.0).area();
    let c = 0.5 * (lo + hi);
    let ring = vec![c + DVec2::new(-8.0, -20.0), c + DVec2::new(8.0, -20.0), c + DVec2::new(8.0, 20.0), c + DVec2::new(-8.0, 20.0)];
    let f = wound(FeatureId(1), BodyId(1), "x", "template.1", &[ring], &m(10.0, 80.0), 0.2).unwrap();
    assert!((f.dimensions.primary - 40.0).abs() < 1e-9 && (f.dimensions.secondary - 16.0).abs() < 1e-9);
    assert!(crate::geometry::polygon::signed_area(&f.wrap.as_ref().unwrap().rings[0]) > 0.0);
    let g = wound_again(&f, BodyId(2), &[m(12.5, 80.0)]).unwrap().wrap.unwrap();
    let wide = g.rings[0].iter().map(|p| p.1 * 12.5).fold((f64::INFINITY, f64::NEG_INFINITY), |a, v| (a.0.min(v), a.1.max(v)));
    assert!((wide.1 - wide.0 - 16.0).abs() < 1e-9 && (g.floor_radius - 12.3).abs() < 1e-9);
    assert!(wound_again(&f, BodyId(2), &[m(12.5, 30.0)]).is_none());
    let dir = tempfile::tempdir().unwrap();
    let (s, _) = plate(dir.path(), MachineProcess::Milling, None);
    assert!(s.drawing_mantles().is_empty());
}

/// The mouse on the view from above, as the window drives it.
struct Mouse {
    ctx: eframe::egui::Context,
}

impl Mouse {
    const AREA: eframe::egui::Rect = eframe::egui::Rect { min: eframe::egui::Pos2::ZERO, max: eframe::egui::Pos2 { x: 800.0, y: 600.0 } };

    fn new(s: &mut AppState) -> Mouse {
        let c = part(s).center();
        s.viewport.camera.look_along_feature(c, DVec3::Z, 200.0);
        Mouse { ctx: Default::default() }
    }

    fn vp(s: &AppState) -> DMat4 {
        s.viewport.camera.view_proj((Self::AREA.width() / Self::AREA.height()) as f64)
    }

    fn at(s: &AppState, p: DVec3) -> eframe::egui::Pos2 {
        crate::viewport::overlays::project(Self::vp(s), p, Self::AREA).unwrap()
    }

    /// One frame; returns whether the button was the drawing's.
    fn frame(&self, s: &mut AppState, events: Vec<eframe::egui::Event>, modifiers: eframe::egui::Modifiers) -> bool {
        use crate::renderer::picking::{pointer_to_ndc, ray_from_ndc};
        let (vp, mut busy) = (Self::vp(s), false);
        let perspective = matches!(s.viewport.camera.projection, crate::renderer::camera::Projection::Perspective);
        let input = eframe::egui::RawInput { events, modifiers, screen_rect: Some(Self::AREA), ..Default::default() };
        let _ = self.ctx.run(input, |ctx| {
            eframe::egui::CentralPanel::default().frame(eframe::egui::Frame::NONE).show(ctx, |ui| {
                let (rect, r) = ui.allocate_exact_size(ui.available_size(), eframe::egui::Sense::click_and_drag());
                assert_eq!(rect, Self::AREA);
                let ray = |p: eframe::egui::Pos2| {
                    let ndc = pointer_to_ndc(DVec2::new(p.x as f64, p.y as f64), DVec2::ZERO, DVec2::new(rect.width() as f64, rect.height() as f64));
                    ray_from_ndc(vp.inverse(), ndc, perspective)
                };
                busy = crate::app::template_move::gesture(&mut s.viewport, &s.scene, &s.cam_engine, ui, &r, vp, rect, &ray);
                if r.clicked() {
                    let p = r.interact_pointer_pos().unwrap();
                    s.viewport.template_pick = crate::app::template_move::clicked(&s.viewport, &s.scene, &s.cam_engine, ray(p)).map(|id| (id, false));
                }
                crate::app::template_move::paint(ui.painter(), &s.viewport, &s.scene, &s.cam_engine, vp, rect, &ray);
            });
        });
        s.after_template_gesture();
        busy
    }

    fn drag(&self, s: &mut AppState, from: DVec3, to: DVec3, modifiers: eframe::egui::Modifiers, esc: bool) -> bool {
        use eframe::egui::{Event, Key, PointerButton};
        let (a, b) = (Self::at(s, from), Self::at(s, to));
        let button = |pos, pressed| Event::PointerButton { pos, button: PointerButton::Primary, pressed, modifiers };
        self.frame(s, vec![Event::PointerMoved(a)], modifiers);
        s.gesture_starts();
        self.frame(s, vec![button(a, true)], modifiers);
        self.frame(s, vec![Event::PointerMoved(a.lerp(b, 0.5))], modifiers);
        let busy = self.frame(s, vec![Event::PointerMoved(b)], modifiers);
        if esc {
            self.frame(s, vec![Event::Key { key: Key::Escape, physical_key: None, pressed: true, repeat: false, modifiers }], modifiers);
        }
        self.frame(s, vec![button(b, false)], modifiers);
        self.frame(s, vec![], modifiers);
        assert!(s.viewport.template_drag.is_none() && s.viewport.template_drop.is_none());
        busy
    }

    fn click(&self, s: &mut AppState, p: DVec3) {
        self.drag(s, p, p, Default::default(), false);
    }
}

fn frame_of(s: &AppState, id: crate::scene::object_id::FeatureId) -> (DVec2, DVec2) {
    let f = s.cam_engine.feature(id).unwrap();
    crate::cam::engrave_template::Sheet::of(f).unwrap().frame(f).unwrap()
}

/// 2026-12-29: a drawing laid on the part is marked, moved and made larger
/// with the left button; its paths go and are made at the new place.
#[test]
fn a_laid_on_drawing_is_moved_and_resized_in_the_view() {
    let dir = tempfile::tempdir().unwrap();
    let (mut s, svg) = plate(dir.path(), MachineProcess::Milling, None);
    add_v_cutter(&mut s);
    run(&mut s, "stock.from_model");
    s.open_drawing(&svg, DrawingUse::Engrave).unwrap();
    let d = s.template_dialog.take().unwrap();
    let id = s.engrave_drawing(&d.name, &d.template, &d.place, 0.2, true, None).unwrap();
    let (lo, hi) = frame_of(&s, id);
    assert!((hi - lo - DVec2::new(40.0, 20.0)).length() < 1e-3, "{lo} {hi}");
    let top = part(&s).max.z;
    let mid = (0.5 * (lo + hi)).extend(top);
    run(&mut s, "strat.engrave");
    run(&mut s, "plan.toolpaths");
    // Every cut of the paths lies on the drawing.
    let on_it = |s: &AppState| {
        // (Its part on the plate, 2026-12-29.)
        let (lo, hi) = frame_of(s, id);
        let (lo, hi) = (lo.max(part(s).min.truncate()), hi.min(part(s).max.truncate()));
        let cuts: Vec<_> = s.cam.toolpaths.values().flat_map(|t| t.points.iter()).filter(|p| p.position.z < top - 0.1).map(|p| p.position.truncate()).collect();
        assert!(!cuts.is_empty(), "{}", s.status);
        assert!(cuts.iter().all(|p| p.cmpge(lo - 0.5).all() && p.cmple(hi + 0.5).all()));
        let (a, b) = cuts.iter().fold((DVec2::INFINITY, DVec2::NEG_INFINITY), |e, p| (e.0.min(*p), e.1.max(*p)));
        assert!((a - lo).length() < 1.0 && (b - hi).length() < 1.0, "{a} {b} {lo} {hi}");
    };
    on_it(&s);

    // A click marks it; one beside it is not its.
    let m = Mouse::new(&mut s);
    s.cam_engine.clear_picks();
    m.click(&mut s, mid + DVec3::new(35.0, 0.0, 0.0));
    assert!(s.cam_engine.marked_features().is_empty());
    m.click(&mut s, mid);
    assert_eq!(s.cam_engine.marked_features(), [id]);

    // Moved: the same drawing elsewhere, one step, the paths outdated.
    let none = Default::default();
    let before = s.cam_engine.feature(id).unwrap().clone();
    assert!(m.drag(&mut s, mid, mid + DVec3::new(12.0, -9.0, 0.0), none, false));
    let (a, b) = frame_of(&s, id);
    let by = a - lo;
    assert!((by - DVec2::new(12.0, -9.0)).length() < 0.3 && (b - hi - by).length() < 1e-9, "{by}");
    let now = s.cam_engine.feature(id).unwrap().clone();
    assert_eq!((now.id, &now.name, now.dimensions.depth, now.follow_lines), (before.id, &before.name, before.dimensions.depth, true));
    assert!((now.position - before.position - by.extend(0.0)).length() < 1e-9);
    assert!((now.bounds.unwrap().min.truncate() - a).length() < 1e-9 && now.bounds.unwrap().min.z == before.bounds.unwrap().min.z);
    s.check_path_inputs();
    assert!(s.cam.toolpaths.is_empty() && !s.cam_engine.operations.is_empty());
    run(&mut s, "plan.toolpaths");
    on_it(&s);

    // Its size at the upper right corner: the lower left one stays.
    let to = a + 1.5 * (b - a);
    assert!(m.drag(&mut s, b.extend(top), to.extend(top), none, false));
    let (c, e) = frame_of(&s, id);
    assert!((c - a).length() < 1e-9 && (e - to).length() < 0.4, "{c} {e}");
    assert!(((e - c).x / (e - c).y - (hi - lo).x / (hi - lo).y).abs() < 1e-9, "in proportion");
    let f = s.cam_engine.feature(id).unwrap();
    assert_eq!(f.dimensions.depth, 0.2);
    let name = f.name.clone();
    assert!(name.contains(&format!("({:.1} mm", (e - c).x)), "{name}");
    assert!(s.cam_engine.operations.iter().filter(|o| o.feature_id == id).all(|o| !o.name.contains(&before.name)));
    s.check_path_inputs();
    run(&mut s, "plan.toolpaths");
    on_it(&s);

    // Stretched at the middle of a side: one way, the side across stays.
    let stroke = s.cam_engine.feature(id).unwrap().dimensions.secondary;
    let right = DVec2::new(e.x, 0.5 * (c.y + e.y)).extend(top);
    assert!(m.drag(&mut s, right, right + DVec3::new(-15.0, 8.0, 0.0), none, false));
    let (p, q) = frame_of(&s, id);
    assert!((p - c).length() < 1e-9 && (q.y - e.y).abs() < 1e-9 && (q.x - e.x + 15.0).abs() < 0.4, "{p} {q}");
    let f = s.cam_engine.feature(id).unwrap().clone();
    assert!(f.name.contains(&format!("({:.1} × {:.1} mm", (q - p).x, (q - p).y)), "{}", f.name);
    assert!((f.dimensions.primary - (q - p).max_element()).abs() < 1e-9 && f.dimensions.secondary <= stroke + 1e-6 && f.dimensions.secondary > 0.0);
    s.check_path_inputs();
    run(&mut s, "plan.toolpaths");
    on_it(&s);
    let low = DVec2::new(0.5 * (p.x + q.x), p.y).extend(top);
    assert!(m.drag(&mut s, low, low + DVec3::new(9.0, -5.0, 0.0), none, false));
    let (g, h) = frame_of(&s, id);
    assert!((h - q).length() < 1e-9 && (g.x - p.x).abs() < 1e-9 && (g.y - p.y + 5.0).abs() < 0.4, "{g} {h}");
    assert!(s.undo() && s.undo());
    assert_eq!(frame_of(&s, id), (c, e));

    // Off the part, called off, or with Shift (the whole part): it stays.
    let at = (0.5 * (c + e)).extend(top);
    assert!(m.drag(&mut s, at, at + DVec3::new(-125.0, 0.0, 0.0), none, false));
    assert_eq!(frame_of(&s, id), (c, e));
    assert_eq!(s.status, t!("template.stays", why = t!("drawing.misses")));
    assert!(m.drag(&mut s, at, at + DVec3::new(-10.0, 0.0, 0.0), none, true));
    assert!(!m.drag(&mut s, at, at + DVec3::new(-10.0, 0.0, 0.0), eframe::egui::Modifiers::SHIFT, false));
    assert_eq!(frame_of(&s, id), (c, e));
    // As small as it gets: never turned over.
    assert!(m.drag(&mut s, e.extend(top), (c - 20.0).extend(top), none, false));
    let (g, h) = frame_of(&s, id);
    assert!((g - c).length() < 1e-9 && ((h - g).x - 1.0).abs() < 1e-6, "{g} {h}");
    for _ in 0..3 {
        assert!(s.undo(), "{}", s.status);
    }
    assert_eq!(frame_of(&s, id), (lo, hi));
    assert_eq!(s.cam_engine.feature(id).unwrap().name, before.name);
}

/// The same on a tube: along it and round it, never off its end.
#[test]
fn a_wound_drawing_is_moved_and_resized_on_the_tube() {
    use crate::cad::shapes::ShapeKind;
    use crate::cam::engrave_template::Sheet;
    let dir = tempfile::tempdir().unwrap();
    let step = shapes::make(&ShapeSpec { kind: ShapeKind::Tube, diameter: 50.0, tube_wall: 5.0, length: 150.0, ..Default::default() }, dir.path()).unwrap();
    let svg = dir.path().join("schild.svg");
    std::fs::write(&svg, SIGN).unwrap();
    let mut s = AppState::new();
    import(&mut s, &step, None);
    s.stock_spec = crate::cam::stock_spec::StockSpec { form: crate::cam::stock_spec::StockForm::Round, radial: 0.0, ..Default::default() };
    commands::create_stock_from_spec(&mut s).unwrap();
    s.open_drawing(&svg, DrawingUse::Engrave).unwrap();
    let d = s.template_dialog.take().unwrap();
    let id = s.engrave_drawing(&d.name, &d.template, &d.place, 0.3, true, d.mantle()).unwrap();
    let (lo, hi) = frame_of(&s, id);
    let size = hi - lo;
    let sheet = |s: &AppState| Sheet::of(s.cam_engine.feature(id).unwrap()).unwrap();
    let m = Mouse::new(&mut s);
    let none = Default::default();
    let mid = 0.5 * (lo + hi);

    // 20 along, 15 mm round it.
    let to = mid + DVec2::new(20.0, 15.0);
    let (from, there) = (sheet(&s).world(mid), sheet(&s).world(to));
    assert!(m.drag(&mut s, from, there, none, false));
    let (a, b) = frame_of(&s, id);
    assert!((0.5 * (a + b) - to).length() < 0.4 && (b - a - size).length() < 1e-6, "{a} {b} {}", s.status);
    let f = s.cam_engine.feature(id).unwrap().clone();
    let g = f.wrap.clone().unwrap();
    assert!((f.position - sheet(&s).world(0.5 * (a + b))).length() < 1e-6);
    for p in f.inner_boundary_polylines.iter().flatten() {
        let q = *p - g.axis_point;
        assert!(((q - g.axis_dir * q.dot(g.axis_dir)).length() - 25.0).abs() < 1e-6);
    }
    assert!((g.floor_radius - 24.7).abs() < 1e-9);

    // Larger about the corner across: twice as far as its middle.
    let half = 0.5 * (a + b);
    let (from, there) = (sheet(&s).world(a), sheet(&s).world(b + 1.25 * (a - b)));
    assert!(m.drag(&mut s, from, there, none, false));
    let (c, e) = frame_of(&s, id);
    assert!((e - b).length() < 1e-6 && ((e - c).x / size.x - 1.25).abs() < 0.02 && ((e - c).x / (e - c).y - size.x / size.y).abs() < 1e-6, "{c} {e} {half} {}", s.status);

    // Only longer, then only wider round it.
    let (l, h) = (e - c, 0.5 * (c + e));
    let (from, there) = (DVec2::new(e.x, h.y), DVec2::new(e.x + 10.0, h.y));
    let (from, there) = (sheet(&s).world(from), sheet(&s).world(there));
    assert!(m.drag(&mut s, from, there, none, false));
    let (p, q) = frame_of(&s, id);
    assert!((q.x - p.x - l.x - 10.0).abs() < 0.4 && (q.y - p.y - l.y).abs() < 1e-6 && (p.x - c.x).abs() < 1e-6, "{p} {q} {}", s.status);
    let f = s.cam_engine.feature(id).unwrap();
    assert!((f.dimensions.primary - (q - p).x).abs() < 1e-6 && (f.dimensions.secondary - (q - p).y).abs() < 1e-6);
    let mid = 0.5 * (p.x + q.x);
    let (from, there) = (sheet(&s).world(DVec2::new(mid, p.y)), sheet(&s).world(DVec2::new(mid, p.y + 6.0)));
    assert!(m.drag(&mut s, from, there, none, false));
    let (u, v) = frame_of(&s, id);
    assert!((u.y - p.y - 6.0).abs() < 0.4 && (v - q).length() < 1e-6 && (u.x - p.x).abs() < 1e-6, "{u} {v} {}", s.status);
    assert!(s.undo() && s.undo());
    assert_eq!(frame_of(&s, id), (c, e));

    // Off the end of the tube: it stays.
    let p = 0.5 * (c + e);
    let (from, there) = (sheet(&s).world(p), sheet(&s).world(p + DVec2::new(70.0, 0.0)));
    assert!(m.drag(&mut s, from, there, none, false));
    assert_eq!(frame_of(&s, id), (c, e));
    assert_eq!(s.status, t!("template.stays", why = t!("drawing.off_mantle")));
    assert!(s.undo() && s.undo());
    assert_eq!(frame_of(&s, id), (lo, hi));
}

/// 2026-12-29: a drawing larger than the part (a hexagon in a square stock)
/// is engraved on the part only: no cut goes further beyond its edge than the
/// groove is wide, all of it on the part is cut, and the whole drawing is
/// kept for when it is moved.
#[test]
fn a_drawing_larger_than_the_part_ends_at_its_edge() {
    ends_at_the_edge(SIGN, &[("strat.engrave", true, 0.3), ("strat.engrave", false, 0.3)]);
}

/// Many fine lines, 1 mm deep.
#[test]
fn a_skyline_larger_than_the_part_ends_at_its_edge() {
    let svg = std::fs::read_to_string(Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/vorlagen/berlin.svg")).unwrap();
    ends_at_the_edge(&svg, &[("strat.engrave", true, 1.0)]);
}

#[test]
fn a_v_carving_larger_than_the_part_ends_at_its_edge() {
    ends_at_the_edge(SIGN, &[("strat.vcarve", false, 0.8)]);
}

fn ends_at_the_edge(drawing: &str, cases: &[(&str, bool, f64)]) {
    use crate::cam::toolpath::MotionType;
    use crate::geometry::polygon;
    let dir = tempfile::tempdir().unwrap();
    let svg = dir.path().join("schild.svg");
    std::fs::write(&svg, drawing).unwrap();
    let step = shapes::make(&ShapeSpec { kind: shapes::ShapeKind::Polygon, corners: 6, flats: 50.0, height: 2.0, ..Default::default() }, dir.path()).unwrap();
    for &(cmd, lines, depth) in cases {
        let mut s = AppState::new();
        s.cam.tool_library = crate::cam::tool_library::ToolLibrary::default();
        add_v_cutter(&mut s);
        import(&mut s, &step, None);
        commands::create_stock_from_spec(&mut s).unwrap();
        s.open_drawing(&svg, DrawingUse::Engrave).unwrap();
        let mut d = s.template_dialog.take().unwrap();
        d.place.width = 80.0;
        let id = s.engrave_drawing(&d.name, &d.template, &d.place, depth, lines, None).unwrap();
        let laid = s.cam_engine.feature(id).unwrap().clone();
        run(&mut s, cmd);
        run(&mut s, "plan.toolpaths");
        let op = s.cam_engine.operations.iter().find(|o| o.feature_id == id).unwrap_or_else(|| panic!("{cmd}: {}", s.status)).clone();
        let tp = s.cam.toolpaths[&op.toolpath_id.unwrap_or_else(|| panic!("{cmd} {lines}: {:?} {}", op.strategy_notes, s.status))].clone();
        let tool = s.cam.tools[&op.tool_id.unwrap()].clone();
        assert_eq!(s.cam_engine.feature(id).unwrap().inner_boundary_polylines, laid.inner_boundary_polylines, "kept whole");
        let (c, top) = (part(&s).center(), part(&s).max.z);
        // Distance beyond the six sides.
        let beyond = |p: DVec3| (0..6).map(|k| { let a = std::f64::consts::FRAC_PI_2 + k as f64 * std::f64::consts::FRAC_PI_3; (p.x - c.x) * a.cos() + (p.y - c.y) * a.sin() - 25.0 }).fold(f64::MIN, f64::max);
        let r = 0.5 * tool.diameter;
        let mut cut: Vec<Vec<(f64, f64)>> = Vec::new();
        let mut furthest = f64::MIN;
        for w in tp.points.windows(2) {
            let (a, b) = (w[0].position, w[1].position);
            if w[1].motion == MotionType::Rapid || a.z.min(b.z) > top - 1e-6 {
                continue;
            }
            furthest = furthest.max(beyond(a)).max(beyond(b));
            cut.push(vec![(a.x, a.y), (b.x, b.y)]);
        }
        eprintln!("{cmd} {lines}: Ø{} {} cuts, {furthest:.3} beyond", tool.diameter, cut.len());
        assert!(furthest > -0.3 && furthest < r + 0.05, "{cmd} {lines}: {furthest} beyond the edge, tool Ø{}", tool.diameter);
        let off = |p: DVec3| cut.iter().map(|c| polygon::edge_distance(c, (p.x, p.y))).fold(f64::INFINITY, f64::min);
        for q in laid.inner_boundary_polylines.iter().flat_map(|r| r.windows(2)).flat_map(|w| (0..5).map(move |k| w[0].lerp(w[1], k as f64 / 5.0))) {
            // (Engraved as areas, a pointed tool only runs along their middle.)
            if beyond(q) < -0.01 && (lines || cmd == "strat.vcarve") {
                assert!(off(q) < if lines { 0.02 } else { r + 0.05 }, "{cmd} {lines}: {q} on the part is not cut, {}", off(q));
            }
        }
        // The view: the same lines, up to the edge itself; whole when it lies on the part.
        s.laid_on_lines.follow(&s.cam_engine, &s.scene, s.document.as_ref());
        let seen = s.laid_on_lines.cut_off(id).expect("cut off");
        let far = seen.iter().flatten().map(|p| beyond(*p)).fold(f64::MIN, f64::max);
        assert!(far > -0.01 && far < 0.05, "{far}");
        let part_checked = s.cam.assert_part_intact(&s.cam_engine, &s.scene, s.document.as_ref(), &tp, &tool, DVec3::Z);
        assert!(part_checked.is_ok(), "{part_checked:?}");
        let mut small = d.place;
        small.width = 20.0;
        let whole = s.engrave_drawing(&d.name, &d.template, &small, depth, lines, None).unwrap();
        s.laid_on_lines.follow(&s.cam_engine, &s.scene, s.document.as_ref());
        assert!(s.laid_on_lines.cut_off(whole).is_none() && s.laid_on_lines.cut_off(id).is_some());
    }
}

/// How long it takes where the part's surface is many triangles.
#[test]
fn the_edge_of_a_relief_is_found_quickly() {
    let dir = tempfile::tempdir().unwrap();
    let svg = dir.path().join("schild.svg");
    std::fs::write(&svg, SIGN).unwrap();
    let mut tris = Vec::new();
    const N: usize = 400;
    let at = |i: usize, j: usize| DVec3::new(i as f64 * 0.2, j as f64 * 0.2, 5.0 + (i as f64 * 0.07).sin() * (j as f64 * 0.05).cos());
    for i in 0..N {
        for j in 0..N {
            tris.extend([at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j), at(i + 1, j + 1), at(i, j + 1)]);
        }
    }
    let mesh = crate::cad::calc_mesh::CalcMesh { indices: (0..tris.len() as u32).collect(), vertices: tris, faces: Vec::new(), sheets: Vec::new() };
    let parts = crate::cam::part_edge::Parts(vec![(std::sync::Arc::new(mesh), DMat4::IDENTITY)]);
    let ring = vec![DVec2::new(-20.0, 10.0), DVec2::new(100.0, 10.0), DVec2::new(100.0, 70.0), DVec2::new(-20.0, 70.0)];
    let f = crate::cam::engrave_template::feature(crate::scene::object_id::FeatureId(1), crate::scene::object_id::BodyId(1), "x", "template.1", &[ring], 6.0, 4.0).unwrap();
    let t = std::time::Instant::now();
    let l = crate::cam::part_edge::lines_on(&f, &parts).unwrap();
    let took = t.elapsed();
    eprintln!("{} triangles: {took:?}", 2 * N * N);
    assert_eq!(l.len(), 2);
    assert!(l.iter().flatten().all(|p| p.x > -0.05 && p.x < 80.05));
    assert!(took.as_secs_f64() < 5.0, "{took:?}");
}

/// The same drawing flat on a plate.
#[test]
fn fine_areas_are_v_carved_on_a_plate() {
    let dir = tempfile::tempdir().unwrap();
    let (mut s, _) = plate(dir.path(), MachineProcess::Milling, None);
    add_v_cutter(&mut s);
    commands::create_stock_from_spec(&mut s).unwrap();
    s.open_drawing(&Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/vorlagen/berlin.svg"), DrawingUse::Engrave).unwrap();
    let mut d = s.template_dialog.take().unwrap();
    d.place.width = 90.0;
    let id = s.engrave_drawing(&d.name, &d.template, &d.place, 0.3, false, None).unwrap();
    run(&mut s, "strat.vcarve");
    run(&mut s, "plan.toolpaths");
    let op = s.cam_engine.operations.iter().find(|o| o.feature_id == id).unwrap_or_else(|| panic!("{}", s.status));
    assert!(op.toolpath_id.is_some(), "{:?} {}", op.strategy_notes, s.status);
}

/// The window for `text` in the font built in, its letters 10 mm high.
fn write(s: &mut AppState, text: &str, what: DrawingUse) {
    s.open_text(what).unwrap();
    let d = s.template_dialog.as_mut().unwrap();
    let w = d.text.as_mut().unwrap();
    w.letters.text = text.into();
    w.letters.height = 10.0;
    d.write_text().unwrap();
}

/// A text written here is laid on, engraved along its strokes and V-carved.
#[test]
fn a_text_is_engraved_on_a_plate() {
    use crate::cam::OperationKind as K;
    for (cmd, kind) in [("strat.engrave", K::Engraving), ("strat.vcarve", K::VCarving)] {
        let dir = tempfile::tempdir().unwrap();
        let (mut s, _) = plate(dir.path(), MachineProcess::Milling, None);
        add_v_cutter(&mut s);
        commands::create_stock_from_spec(&mut s).unwrap();
        write(&mut s, "Größe 8\nÄB", DrawingUse::Engrave);
        let d = s.template_dialog.take().unwrap();
        assert!(!d.follow_lines && d.name == "Größe 8 ÄB" && d.template.notes.is_empty(), "{:?}", d.template.notes);
        s.drawing_check(&d).unwrap();
        let id = s.engrave_drawing(&d.name, &d.template, &d.place, 0.3, d.follow_lines, None).unwrap();
        run(&mut s, cmd);
        run(&mut s, "plan.toolpaths");
        let op = s.cam_engine.operations.iter().find(|o| o.feature_id == id).unwrap_or_else(|| panic!("{}", s.status));
        assert_eq!(op.kind, kind);
        assert!(op.toolpath_id.is_some(), "{:?} {}", op.strategy_notes, s.status);
    }
}

#[test]
fn a_text_is_wound_round_a_tube() {
    wound_round_a_tube("text:Ø 8 Äg", "strat.vcarve", crate::cam::OperationKind::WrappedVCarving, false);
}

/// Letters with and without an inside, as pockets and as parts.
#[test]
fn a_text_is_milled_and_cut_out() {
    for (what, faces) in [(DrawingUse::Pocket, 1), (DrawingUse::Through, 1), (DrawingUse::CutOut, 3)] {
        let dir = tempfile::tempdir().unwrap();
        let (mut s, _) = plate(dir.path(), MachineProcess::Milling, None);
        write(&mut s, "O8T", what);
        assert_eq!(s.template_dialog.as_ref().unwrap().template.regions.iter().map(|r| r.holes.len()).sum::<usize>(), 3);
        apply(&mut s).unwrap_or_else(|e| panic!("{what:?}: {e}"));
        assert_eq!(s.document.as_ref().unwrap().bodies.len(), faces, "{what:?}");
    }
}

/// The width set by hand makes the letters higher, typing keeps their
/// height; an empty text is said; the next text is written as the last.
#[test]
fn a_text_follows_its_window() {
    use eframe::egui::{self, Event, Key};
    let dir = tempfile::tempdir().unwrap();
    let (mut s, _) = plate(dir.path(), MachineProcess::Milling, None);
    commands::create_stock_from_spec(&mut s).unwrap();
    run(&mut s, "drawing.text");
    let ctx = egui::Context::default();
    let frame = |s: &mut AppState, events: Vec<Event>| {
        let screen = egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(1200.0, 900.0));
        let out = ctx.run(egui::RawInput { screen_rect: Some(screen), events, ..Default::default() }, |ctx| {
            crate::ui::template_window::show(ctx, s, false);
        });
        let text = |c: egui::epaint::ClippedShape| if let egui::Shape::Text(t) = &c.shape { Some(t.galley.text().to_string()) } else { None };
        out.shapes.into_iter().filter_map(text).collect::<Vec<_>>().join("\n")
    };
    for _ in 0..3 {
        frame(&mut s, vec![]);
    }
    // What stood there is marked: typing replaces it.
    frame(&mut s, vec![Event::Text("Hallo".into())]);
    let d = s.template_dialog.as_ref().unwrap();
    assert_eq!((d.text.as_ref().unwrap().letters.text.as_str(), d.name.as_str(), d.template.regions.len()), ("Hallo", "Hallo", 5));
    let (w, h) = (d.place.width, d.text.as_ref().unwrap().letters.height);
    s.template_dialog.as_mut().unwrap().place.width = 1.5 * w;
    let seen = frame(&mut s, vec![]);
    let d = s.template_dialog.as_ref().unwrap();
    assert!((d.text.as_ref().unwrap().letters.height - 1.5 * h).abs() < 1e-6 && (d.template.size().x - 1.5 * w).abs() < 1e-6);
    let area = ctx.memory(|m| m.area_rect(egui::Id::new("engrave_template_window"))).unwrap();
    assert!(area.width() < 850.0 && area.height() < 700.0, "{area:?}");
    assert!(seen.contains(t!("lettering.title")) && seen.contains(t!("lettering.font")) && !seen.contains(t!("template.scale")), "{seen}");
    // A font not chosen yet has a sign no letter stands for.
    frame(&mut s, vec![Event::Text("\u{4e2d}".into())]);
    assert!(frame(&mut s, vec![]).contains(t!("lettering.missing", c = "\u{4e2d}").as_str()));
    for _ in 0..6 {
        frame(&mut s, vec![Event::Key { key: Key::Backspace, physical_key: None, pressed: true, repeat: false, modifiers: Default::default() }]);
    }
    assert!(s.template_dialog.as_ref().unwrap().template.rings.is_empty());
    assert!(frame(&mut s, vec![]).contains(t!("lettering.empty")));
    let setup = crate::app::drawing::TextSetup {
        letters: crate::cam::lettering::Lettering { text: "neu".into(), height: 4.0, ..Default::default() },
        family: "gone".into(),
        style: crate::app::fonts::Style { name: "Bold".into(), file: Some(dir.path().join("gone.ttf")), index: 0 },
    };
    s.text_setup = Some(serde_json::from_str(&serde_json::to_string(&setup).unwrap()).unwrap());
    s.open_text(DrawingUse::Engrave).unwrap();
    let w = s.template_dialog.as_ref().unwrap().text.as_ref().unwrap();
    assert_eq!((w.letters.text.as_str(), w.letters.height, w.font.family.as_str()), ("neu", 4.0, "Ubuntu"));
}

/// The text in the window in a font of single lines.
fn single_line(s: &mut AppState, family: &str) {
    let d = s.template_dialog.as_mut().unwrap();
    let style = crate::app::fonts::Style { name: "Regular".into(), file: None, index: 0 };
    d.text.as_mut().unwrap().font = crate::app::fonts::load(family, &style).unwrap();
    d.write_text().unwrap();
    assert!(d.template.strokes && d.follow_lines && d.template.regions.is_empty());
}

/// A font of single lines: the tool runs once along every stroke, with any
/// tool that engraves lines, and nowhere else.
#[test]
fn single_line_letters_are_cut_once_along() {
    use crate::cam::toolpath::MotionType;
    for text in ["Hi. 8", "I"] {
        let dir = tempfile::tempdir().unwrap();
        let (mut s, _) = plate(dir.path(), MachineProcess::Milling, None);
        add_v_cutter(&mut s);
        commands::create_stock_from_spec(&mut s).unwrap();
        write(&mut s, text, DrawingUse::Engrave);
        single_line(&mut s, "Relief SingleLine");
        let mut d = s.template_dialog.take().unwrap();
        // Areas it has none.
        for what in [DrawingUse::Pocket, DrawingUse::Through, DrawingUse::CutOut] {
            d.what = what;
            d.depth = 0.3;
            assert_eq!(s.drawing_check(&d).unwrap_err(), t!("lettering.lines_only"));
        }
        d.what = DrawingUse::Engrave;
        s.drawing_check(&d).unwrap();
        // (The dot of the i stands above the capitals.)
        assert!((9.9..12.5).contains(&d.template.size().y), "{}", d.template.size());
        let id = s.engrave_drawing(&d.name, &d.template, &d.place, 0.3, d.follow_lines, None).unwrap();
        run(&mut s, "strat.engrave");
        run(&mut s, "plan.toolpaths");
        let op = s.cam_engine.operations.iter().find(|o| o.feature_id == id).unwrap_or_else(|| panic!("{}", s.status));
        let path = &s.cam.toolpaths[&op.toolpath_id.unwrap_or_else(|| panic!("{:?} {}", op.strategy_notes, s.status))];
        let drawn: Vec<Vec<DVec2>> = d.template.placed_at(&d.place);
        let floor = path.points.iter().map(|p| p.position.z).fold(f64::INFINITY, f64::min);
        assert!((part(&s).max.z - floor - 0.3).abs() < 1e-6, "{floor}");
        // On the lines only, and each of them reached.
        let near = |p: DVec2, l: &[DVec2]| (0..l.len()).map(|i| {
            let (a, b) = (l[i], l[(i + 1) % l.len()]);
            p.distance(a + (b - a) * ((p - a).dot(b - a) / (b - a).length_squared().max(1e-18)).clamp(0.0, 1.0))
        }).fold(f64::INFINITY, f64::min);
        let mut cut = 0.0;
        for w in path.points.windows(2) {
            if w[1].motion != MotionType::Rapid && w[1].position.z < floor + 1e-6 && w[0].position.z < floor + 1e-6 {
                let (a, b) = (w[0].position.truncate(), w[1].position.truncate());
                cut += a.distance(b);
                assert!(drawn.iter().any(|l| near(b, l) < 0.02), "{b}");
            }
        }
        for l in &drawn {
            for p in l {
                assert!(path.points.iter().any(|q| q.position.z < floor + 1e-6 && q.position.truncate().distance(*p) < 0.6), "{text}: {p} not cut");
            }
        }
        // (A ring there and back is twice its line.)
        let ring = |l: &Vec<DVec2>| (0..l.len()).map(|i| l[i].distance(l[(i + 1) % l.len()])).sum::<f64>();
        let once: f64 = drawn.iter().map(|l| if crate::cam::line_font::is_line(&l.iter().map(|p| (p.x, p.y)).collect::<Vec<_>>()) { 0.5 * ring(l) } else { ring(l) }).sum();
        assert!(cut > 0.97 * once && cut < 1.6 * once, "{text}: {cut} of {once}");
    }
}

#[test]
fn single_line_letters_are_wound_round_a_tube() {
    wound_round_a_tube("text:Ø 8 Äg", "strat.engrave", crate::cam::OperationKind::WrappedEngraving, true);
}

/// The window of the drawing laid on as `id`, opened from the browser.
fn edit(s: &mut AppState, id: crate::scene::object_id::FeatureId) -> crate::app::drawing::DrawingDialog {
    s.edit_drawing(id).unwrap();
    let d = s.template_dialog.take().unwrap();
    assert!(d.edit.is_some_and(|e| e.id == id) && d.error.is_none(), "{:?}", d.error);
    d
}

/// Largest distance of the outlines of two features, point by point.
fn apart(a: &crate::cam::feature::CamFeature, b: &crate::cam::feature::CamFeature) -> f64 {
    let (a, b) = (&a.inner_boundary_polylines, &b.inner_boundary_polylines);
    assert_eq!(a.iter().map(Vec::len).collect::<Vec<_>>(), b.iter().map(Vec::len).collect::<Vec<_>>());
    a.iter().flatten().zip(b.iter().flatten()).map(|(p, q)| p.distance(*q)).fold(0.0, f64::max)
}

/// 2026-12-30: „Bearbeiten…“ on a text laid on: its window opens as it was
/// written and lies, taken over unchanged it lies the same, another text
/// takes its place and its operations stay.
#[test]
fn a_text_laid_on_is_edited() {
    use crate::cam::engrave_template::{Change, Sheet, changed};
    let dir = tempfile::tempdir().unwrap();
    let (mut s, _) = plate(dir.path(), MachineProcess::Milling, None);
    add_v_cutter(&mut s);
    commands::create_stock_from_spec(&mut s).unwrap();
    write(&mut s, "Hier\nwohne ick", DrawingUse::Engrave);
    let mut d = s.template_dialog.take().unwrap();
    (d.place.angle_deg, d.place.mirror, d.depth) = (25.0, true, 0.3);
    d.place.center += DVec2::new(4.0, -3.0);
    let id = s.lay_drawing(&d).unwrap();
    let first = s.cam_engine.feature(id).unwrap().clone();
    run(&mut s, "strat.vcarve");
    run(&mut s, "plan.toolpaths");
    assert_eq!(s.cam.toolpaths.len(), 1, "{}", s.status);

    // As it was, also out of a saved project.
    let saved: crate::cam::feature::CamFeature = serde_json::from_str(&serde_json::to_string(&first).unwrap()).unwrap();
    *s.cam_engine.feature_mut(id).unwrap() = saved;
    let e = edit(&mut s, id);
    let w = e.text.as_ref().unwrap();
    assert_eq!((w.letters.text.as_str(), w.font.family.as_str(), e.depth), ("Hier\nwohne ick", "Ubuntu", 0.3));
    assert!((e.place.center - d.place.center).length() < 1e-6 && (e.place.angle_deg - 25.0).abs() < 1e-6 && e.place.mirror, "{:?}", e.place);
    assert_eq!(s.lay_drawing(&e).unwrap(), id);
    assert!(apart(&first, s.cam_engine.feature(id).unwrap()) < 1e-6);

    // Made larger, then stretched in the view: the window shows it so.
    for (scale, stretch) in [(DVec2::splat(1.2), 1.0), (DVec2::new(1.0, 0.7), 0.7)] {
        let f = s.cam_engine.feature(id).unwrap().clone();
        let new = changed(&f, &Sheet::of(&f).unwrap(), &Change { anchor: DVec2::new(3.0, 1.0), scale, by: DVec2::new(1.0, 2.0) });
        *s.cam_engine.feature_mut(id).unwrap() = new;
        let (lo, hi) = frame_of(&s, id);
        let e = edit(&mut s, id);
        assert!((e.place.stretch - stretch).abs() < 1e-9 && (e.text.as_ref().unwrap().letters.height - 12.0).abs() < 1e-6, "{:?}", e.place);
        s.lay_drawing(&e).unwrap();
        let (a, b) = frame_of(&s, id);
        assert!((a - lo).length() < 0.02 && (b - hi).length() < 0.02, "{a} {b} {lo} {hi}");
    }

    // Another text, deeper: the same feature and operation, a new path.
    let op = s.cam_engine.operations[0].clone();
    let before = s.cam_engine.feature(id).unwrap().clone();
    let mut e = edit(&mut s, id);
    e.text.as_mut().unwrap().letters.text = "Neu".into();
    e.write_text().unwrap();
    e.depth = 0.2;
    s.lay_drawing(&e).unwrap();
    let f = s.cam_engine.feature(id).unwrap().clone();
    assert!(f.name.contains("Neu (") && f.stable_key == before.stable_key && s.cam_engine.features.iter().filter(|f| crate::cam::engrave_template::is_template(f)).count() == 1, "{}", f.name);
    let now = s.cam_engine.operations[0].clone();
    assert_eq!((s.cam_engine.operations.len(), now.id, now.tool_id, now.depth), (1, op.id, op.tool_id, 0.2));
    s.check_path_inputs();
    assert!(s.cam.toolpaths.is_empty());
    run(&mut s, "plan.toolpaths");
    assert_eq!(s.cam.toolpaths.len(), 1, "{}", s.status);
    // The depth of the operation is the one shown.
    s.cam_engine.operations[0].depth = 0.15;
    assert_eq!(edit(&mut s, id).depth, 0.15);
    s.cam_engine.operations[0].depth = 0.2;
    assert!(s.undo());
    let f = s.cam_engine.feature(id).unwrap();
    assert!(f.name == before.name && apart(&before, f) < 1e-12);
    assert_eq!(edit(&mut s, id).text.unwrap().letters.text, "Hier\nwohne ick");

    // Single lines have no areas for the V-carving.
    s.edit_drawing(id).unwrap();
    single_line(&mut s, "EMS Tech");
    let e = s.template_dialog.take().unwrap();
    assert_eq!(s.lay_drawing(&e).unwrap_err(), t!("template.v_needs_areas"));
    s.delete_features(&[id]);
    assert_eq!(s.lay_drawing(&e).unwrap_err(), t!("template.gone"));
}

/// The same for a drawing from a file, one laid on by an older version, and
/// round a tube lying along X or Y.
#[test]
fn a_drawing_laid_on_is_edited() {
    use crate::cad::shapes::ShapeKind;
    let dir = tempfile::tempdir().unwrap();
    let (mut s, svg) = plate(dir.path(), MachineProcess::Milling, None);
    commands::create_stock_from_spec(&mut s).unwrap();
    s.open_drawing(&svg, DrawingUse::Engrave).unwrap();
    let mut d = s.template_dialog.take().unwrap();
    d.place.angle_deg = 40.0;
    d.place.width *= 0.5;
    let id = s.lay_drawing(&d).unwrap();
    let first = s.cam_engine.feature(id).unwrap().clone();
    let e = edit(&mut s, id);
    assert!((e.place.width - d.place.width).abs() < 1e-6 && (e.template.size() - d.template.size()).length() < 1e-6 && e.name == d.name, "{:?}", e.place);
    s.lay_drawing(&e).unwrap();
    assert!(apart(&first, s.cam_engine.feature(id).unwrap()) < 1e-6);
    s.cam_engine.feature_mut(id).unwrap().drawn = None;
    let mut e = edit(&mut s, id);
    assert!(e.name == d.name && e.text.is_none() && e.place.angle_deg == 0.0, "{}", e.name);
    s.lay_drawing(&e).unwrap();
    assert!(apart(&first, s.cam_engine.feature(id).unwrap()) < 1e-6);
    e.place.center.x += 5.0;
    s.lay_drawing(&e).unwrap();
    assert!((apart(&first, s.cam_engine.feature(id).unwrap()) - 5.0).abs() < 1e-6);
    // The window says what it does, and offers no other use.
    s.edit_drawing(id).unwrap();
    let ctx = eframe::egui::Context::default();
    let mut seen = String::new();
    for _ in 0..3 {
        let out = ctx.run(Default::default(), |ctx| {
            crate::ui::template_window::show(ctx, &mut s, false);
        });
        seen = out.shapes.iter().filter_map(|c| if let eframe::egui::Shape::Text(t) = &c.shape { Some(t.galley.text().to_string()) } else { None }).collect::<Vec<_>>().join("\n");
    }
    assert!(seen.contains(t!("template.title_edit")) && !seen.contains(DrawingUse::Pocket.label()), "{seen}");

    for turn in [0.0, std::f64::consts::FRAC_PI_2] {
        let step = shapes::make(&ShapeSpec { kind: ShapeKind::Tube, diameter: 50.0, tube_wall: 5.0, length: 150.0, ..Default::default() }, dir.path()).unwrap();
        let mut s = AppState::new();
        import(&mut s, &step, (turn != 0.0).then(|| DMat4::from_rotation_z(turn)));
        s.stock_spec = crate::cam::stock_spec::StockSpec { form: crate::cam::stock_spec::StockForm::Round, radial: 0.0, ..Default::default() };
        commands::create_stock_from_spec(&mut s).unwrap();
        write(&mut s, "Rohr 7", DrawingUse::Engrave);
        let mut d = s.template_dialog.take().unwrap();
        d.place.angle_deg = 15.0;
        d.place.center += DVec2::new(3.0, 5.0);
        let id = s.lay_drawing(&d).unwrap();
        let first = s.cam_engine.feature(id).unwrap().clone();
        assert!(first.wrap.is_some());
        let e = edit(&mut s, id);
        assert!(e.wind && (e.place.center - d.place.center).length() < 1e-6, "{:?} {:?}", e.place, d.place);
        s.lay_drawing(&e).unwrap();
        assert!(apart(&first, s.cam_engine.feature(id).unwrap()) < 1e-6);
        // Stretched along X of the view, whichever way the tube lies.
        use crate::cam::engrave_template::{Change, Sheet, changed};
        let along = if turn == 0.0 { DVec2::new(1.3, 1.0) } else { DVec2::new(1.0, 1.3) };
        let new = changed(&first, &Sheet::of(&first).unwrap(), &Change { scale: along, ..Default::default() });
        *s.cam_engine.feature_mut(id).unwrap() = new.clone();
        let e = edit(&mut s, id);
        assert!((e.place.stretch - 1.0 / 1.3).abs() < 1e-9, "{:?}", e.place);
        s.lay_drawing(&e).unwrap();
        let (a, b) = (new.bounds.unwrap(), s.cam_engine.feature(id).unwrap().bounds.unwrap());
        assert!((a.min - b.min).length() < 0.05 && (a.max - b.max).length() < 0.05, "{a:?} {b:?}");
    }
}

/// 2026-12-31: the laser engraves a text laid on: along its lines and filled,
/// inside the letters, before the cuts and in a program of its own with the
/// engraving's values; „Gravieren“ alone needs no line for the thickness.
#[test]
fn the_laser_engraves_a_text_in_its_own_program() {
    use crate::cam::toolpath::MoveRole;
    struct Files(Vec<PathBuf>, Vec<String>);
    impl commands::FileDialogs for Files {
        fn pick_step(&mut self) -> Option<PathBuf> { None }
        fn pick_toolpath(&mut self) -> Option<PathBuf> { None }
        fn save_toolpath(&mut self) -> Option<PathBuf> { None }
        fn save_program(&mut self, stem: &str, ext: &str) -> Option<PathBuf> {
            self.1.push(format!("{stem}.{ext}"));
            (!self.0.is_empty()).then(|| self.0.remove(0))
        }
        fn save_collision_report(&mut self) -> Option<PathBuf> { None }
        fn pick_project(&mut self) -> Option<PathBuf> { None }
        fn save_project(&mut self) -> Option<PathBuf> { None }
    }
    let dir = tempfile::tempdir().unwrap();
    for areas in [false, true] {
        let (mut s, _) = plate(dir.path(), MachineProcess::Laser, None);
        // The areas on a flush sheet, the lines under 2 mm of stock.
        let over = if areas { 0.0 } else { 2.0 };
        commands::create_stock(&mut s, crate::cam::stock_spec::StockSpec { z_pos: over, ..Default::default() }).unwrap();
        write(&mut s, "Bo", DrawingUse::Engrave);
        let d = s.template_dialog.as_mut().unwrap();
        d.follow_lines = !areas;
        let d = s.template_dialog.take().unwrap();
        s.lay_drawing(&d).unwrap();
        // Beside the sheet: refused.
        let mut off = d;
        off.place.center.x += 60.0;
        assert!(s.drawing_check(&off).is_err());

        // Alone: 10 mm thick, the table's line is for 2 mm.
        run(&mut s, "laser.engrave");
        assert_eq!(s.cam_engine.operations.len(), 1, "{}", s.status);
        run(&mut s, "plan.toolpaths");
        let op = s.cam_engine.operations[0].clone();
        let tp = s.cam.toolpaths[&op.toolpath_id.unwrap_or_else(|| panic!("{:?} {}", op.strategy_notes, s.status))].clone();
        let starts = tp.points.iter().filter(|p| p.role == MoveRole::Plunge).count();
        let top = part(&s).max.z;
        assert!(tp.points.iter().filter(|p| p.role == MoveRole::Cut).all(|p| (p.position.z - (top - 0.1)).abs() < 1e-6));
        let f = s.cam_engine.feature(op.feature_id).unwrap().clone();
        let rings: Vec<Vec<(f64, f64)>> = f.inner_boundary_polylines.iter().map(|r| r.iter().map(|p| (p.x, p.y)).collect()).collect();
        let run_len = |tp: &crate::cam::Toolpath| -> f64 {
            tp.points.windows(2).filter(|w| w[1].role == MoveRole::Cut).map(|w| w[0].position.distance(w[1].position)).sum()
        };
        eprintln!("areas {areas}: {starts} starts, {:.0} mm", run_len(&tp));
        if areas {
            // Every burnt spot inside the letters, half a line off the edge.
            for w in tp.points.windows(2).filter(|w| w[1].role == MoveRole::Cut) {
                for k in 0..=10 {
                    let p = w[0].position.lerp(w[1].position, k as f64 / 10.0);
                    let q = (p.x, p.y);
                    let inside = crate::cam::toolpath_gen::engraving::inside(&rings, q);
                    let edge = crate::cam::toolpath_gen::engraving::edge_dist(&rings, q);
                    assert!(inside && edge > 0.09, "{q:?}: {inside} {edge}");
                }
            }
            // As much as the area holds, with few starts for its many rows.
            let area = rings.iter().map(|r| crate::geometry::polygon::signed_area(&r[..r.len() - 1])).sum::<f64>().abs();
            let burnt = run_len(&tp) * 0.2;
            // Turning rows overlap the outline a little.
            assert!((1.0..1.35).contains(&(burnt / area)), "{burnt} of {area} mm²");
            // Nothing left out inside the letters.
            let cuts: Vec<(glam::DVec3, glam::DVec3)> =
                tp.points.windows(2).filter(|w| w[1].role == MoveRole::Cut).map(|w| (w[0].position, w[1].position)).collect();
            let b = rings.iter().flatten().fold((f64::MAX, f64::MAX, f64::MIN, f64::MIN), |b, p| {
                (b.0.min(p.0), b.1.min(p.1), b.2.max(p.0), b.3.max(p.1))
            });
            let (mut seen, mut bare) = (0, 0);
            for i in 0..=((b.2 - b.0) / 0.05) as usize {
                for j in 0..=((b.3 - b.1) / 0.05) as usize {
                    let q = (b.0 + i as f64 * 0.05, b.1 + j as f64 * 0.05);
                    if !crate::cam::toolpath_gen::engraving::inside(&rings, q) {
                        continue;
                    }
                    seen += 1;
                    let p = glam::DVec3::new(q.0, q.1, top - 0.1);
                    let hit = cuts.iter().any(|(a, c)| {
                        let d = *c - *a;
                        let t = if d.length_squared() > 0.0 { ((p - *a).dot(d) / d.length_squared()).clamp(0.0, 1.0) } else { 0.0 };
                        (*a + d * t).distance(p) <= 0.1 + 0.005
                    });
                    bare += usize::from(!hit);
                }
            }
            eprintln!("bare {bare} of {seen}");
            assert!(seen > 1000 && (bare as f64) < 0.02 * seen as f64, "{bare} of {seen}");
            assert!(starts < 40, "{starts}");
        } else {
            // B: outline and two eyes, o: outline and eye.
            assert_eq!(starts, 5);
        }
        // Down from the first line to the last, only the ends are higher;
        // over higher stock up after every line.
        let high = tp.points.iter().filter(|p| p.position.z > top + over + 0.5).count();
        assert_eq!(high, if areas { 2 } else { 2 * starts }, "areas {areas}");
        assert!(tp.points.iter().filter(|p| p.role == MoveRole::RapidTraverse).all(|p| p.position.z > top + 0.05));
        let report = s.cam.scan_active_path_collisions(Some(&s.cam_engine), &s.scene, false).unwrap().clone();
        assert!(report.hits.is_empty(), "{}: {:?}", report.summary(), report.hits);
        let g = commands::build_program(&mut s, false).unwrap();
        assert!(g.contains("Gravur)") && g.contains("Leistung 10 Prozent, Druckluft") && g.contains("pd=0.000"), "{}", &g[..600]);
        assert_eq!(g.matches("M3 $0 S1").count(), starts);

        // With the cuts: two programs, neither holds the other's work.
        s.cam.tool_library.machine.laser.materials[0].thickness = 10.0;
        plan(&mut s);
        let kinds: Vec<bool> = s.cam_engine.operations.iter().map(|o| o.laser_engrave).collect();
        assert_eq!(kinds, [true, false]);
        assert!(commands::build_program(&mut s, false).is_err(), "never in one program");
        let (a, b) = (dir.path().join(format!("a{areas}.ngc")), dir.path().join(format!("b{areas}.ngc")));
        let mut files = Files(vec![a.clone(), b.clone()], Vec::new());
        commands::run("export.program", &mut s, &mut CommandCtx::new(&mut files, false));
        assert!(files.1[0].ends_with("gravieren.ngc") && files.1[1].ends_with("schneiden.ngc"), "{:?}", files.1);
        let (a, b) = (std::fs::read_to_string(&a).unwrap(), std::fs::read_to_string(&b).unwrap());
        assert!(a.contains("Leistung 10 Prozent") && a.matches("M3 $0 S1").count() == starts);
        assert!(b.contains("Leistung 100 Prozent") && b.matches("M3 $0 S1").count() == 1, "{b}");
        // The same file for both: the cuts do not overwrite the engraving.
        let one = dir.path().join(format!("c{areas}.ngc"));
        let mut files = Files(vec![one.clone(), one.clone()], Vec::new());
        commands::run("export.program", &mut s, &mut CommandCtx::new(&mut files, false));
        assert!(std::fs::read_to_string(&one).unwrap().contains("Leistung 10 Prozent"));
        // Two copies: engraved on both.
        s.cam.tool_library.machine.laser.copies = 2;
        plan(&mut s);
        let tid = s.cam_engine.operations[0].toolpath_id.unwrap();
        assert_eq!(s.cam.toolpaths[&tid].points.iter().filter(|p| p.role == MoveRole::Plunge).count(), 2 * starts);
        // Under the plasma nothing of it goes out.
        run(&mut s, "process.plasma");
        assert!(commands::build_program(&mut s, false).is_err());
    }
}

/// 2026-12-31: the laser engraves round a tube and a solid shaft in the
/// chuck: on the surface, within the drawing, the head straight over every
/// spot, in a program of its own; before the part is clamped it says so.
#[test]
fn the_laser_engraves_round_a_tube_and_a_shaft() {
    use crate::cad::shapes::ShapeKind;
    use crate::cam::machine_kinematics::{RotaryAxis, RotaryAxisName, RotaryChuck, RotaryConfig};
    use crate::cam::plasma::{ENGRAVE_DEPTH_MM, TubeProgram, machine_position};
    use crate::cam::stock_spec::{StockForm, StockSpec};
    use crate::cam::toolpath::MoveRole;
    let dir = tempfile::tempdir().unwrap();
    let berlin = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/vorlagen/schild.svg");
    for (kind, areas, limits) in [(ShapeKind::Tube, false, None), (ShapeKind::Tube, true, Some((-180.0, 180.0))), (ShapeKind::Shaft, true, None)] {
        let what = format!("{kind:?} areas {areas}");
        let step = shapes::make(&ShapeSpec { kind, diameter: 50.0, tube_wall: 5.0, length: 150.0, ..Default::default() }, dir.path()).unwrap();
        let mut s = AppState::new();
        s.cam.tool_library = crate::cam::tool_library::ToolLibrary::default();
        s.cam.tool_library.machine.process = MachineProcess::Laser;
        let chuck = RotaryChuck { axis_height: 80.0, axis_cross: 0.0, face_pos: -100.0, chuck_d: 100.0, body_len: 55.0, jaw_len: 30.0, on_table: true };
        s.cam_engine.machine_kinematics.rotary = RotaryConfig::Configured(RotaryAxis { name: RotaryAxisName::A, axis_machine: DVec3::X, limits_deg: limits, center_wcs: None, reversed: false, chuck: Some(chuck) });
        s.cam_engine.machine_kinematics.postprocessor_rotary_output = true;
        s.cam.tool_library.machine.kinematics = s.cam_engine.machine_kinematics;
        import(&mut s, &step, None);
        let wall = if kind == ShapeKind::Tube { 5.0 } else { 0.0 };
        commands::create_stock(&mut s, StockSpec { form: StockForm::Round, radial: 0.0, wall, ..Default::default() }).unwrap();
        // Laid on before it is clamped: planned only in the chuck.
        s.open_drawing(&berlin, DrawingUse::Engrave).unwrap();
        let d = s.template_dialog.take().unwrap();
        s.lay_drawing(&d).unwrap();
        run(&mut s, "laser.engrave");
        assert!(s.cam_engine.operations.is_empty() && s.status == t!("drawing.laser_clamp_first"), "{}", s.status);
        let (change, mount) = crate::app::part_pose::mount_on_rotary_pose(&s, 10.0, false).unwrap();
        assert!(s.request_mount(change, mount, |_| true));
        let (path, pose, _) = s.pending_reimport.take().unwrap();
        import(&mut s, &path, Some(pose));
        for f in s.cam_engine.features.iter_mut().filter(|f| crate::cam::engrave_template::is_template(f)) {
            f.enabled = false;
        }
        // Laid on in the chuck, as in the window.
        s.open_drawing(&berlin, DrawingUse::Engrave).unwrap();
        let mut d = s.template_dialog.take().unwrap();
        d.follow_lines = !areas;
        d.place.width = 60.0;
        s.drawing_check(&d).unwrap();
        let mut flat = s.template_dialog.take().unwrap_or_else(|| { s.open_drawing(&berlin, DrawingUse::Engrave).unwrap(); s.template_dialog.take().unwrap() });
        flat.wind = false;
        assert!(s.drawing_check(&flat).is_err(), "flat on a round part in the chuck");
        for u in [DrawingUse::Through, DrawingUse::CutOut, DrawingUse::Pocket] {
            assert!(s.drawing_refused(u).is_some());
        }
        let fid = s.lay_drawing(&d).unwrap();
        run(&mut s, "laser.engrave");
        assert_eq!(s.cam_engine.operations.len(), 1, "{what}: {}", s.status);
        run(&mut s, "plan.toolpaths");
        let op = s.cam_engine.operations[0].clone();
        assert_eq!(op.feature_id, fid);
        let tp = s.cam.toolpaths[&op.toolpath_id.unwrap_or_else(|| panic!("{what}: {:?} {}", op.strategy_notes, s.status))].clone();
        eprintln!("{what}: {:?} {:?}", op.feasibility, op.strategy_notes);
        assert!(op.feasibility != crate::cam::FeasibilityStatus::Infeasible);

        let g = s.cam_engine.feature(fid).unwrap().wrap.clone().unwrap();
        let ax = tp.rotary.unwrap();
        let rings: Vec<Vec<(f64, f64)>> =
            crate::cam::wrap::rings_on_axis(&g, &ax).unwrap().iter().map(|r| r.iter().map(|p| (p.0, p.1 * 25.0)).collect()).collect();
        let edge = |p: DVec3| {
            let (u, phi, _) = ax.cylindrical(p);
            [-1.0, 0.0, 1.0].map(|k| (u, (phi + k * std::f64::consts::TAU) * 25.0))
        };
        let mut starts = 0;
        for w in tp.points.windows(2) {
            let (p, a) = (&w[1], w[1].rotary_deg.unwrap());
            assert!(limits.is_none_or(|l: (f64, f64)| a >= l.0 - 1e-6 && a <= l.1 + 1e-6), "{what}: A{a}");
            // On top of the bar, the head straight over it.
            let q = machine_position(&tp, p) - ax.point;
            assert!((q - ax.dir * q.dot(ax.dir)).normalize().dot(DVec3::Z) > 1.0 - 1e-9, "{what}: {q:?}");
            starts += usize::from(p.role == MoveRole::Plunge);
            if p.role == MoveRole::RapidTraverse {
                let mid = ax.cylindrical(0.5 * (w[0].position + p.position)).2;
                assert!(mid > 25.0, "{what}: a rapid through the part at {mid}");
            }
            if p.role != MoveRole::Cut {
                continue;
            }
            for k in 0..=4 {
                let q = w[0].position.lerp(p.position, k as f64 / 4.0);
                let rho = ax.cylindrical(q).2;
                assert!((rho - (25.0 - ENGRAVE_DEPTH_MM)).abs() < 0.011, "{what}: {rho}");
                use crate::cam::toolpath_gen::engraving::{edge_dist, inside};
                let off = edge(q).map(|q| edge_dist(&rings, q));
                if areas {
                    let in_it = (0..3).any(|i| inside(&rings, edge(q)[i]) && off[i] > 0.09);
                    assert!(in_it, "{what}: {q:?} {off:?}");
                } else {
                    assert!(off.iter().any(|d| *d < 0.01), "{what}: {off:?}");
                }
            }
        }
        assert!(starts > 0);
        let report = s.cam.scan_active_path_collisions(Some(&s.cam_engine), &s.scene, false).unwrap().clone();
        assert!(report.hits.is_empty(), "{what}: {}: {:?}", report.summary(), report.hits);

        // The tube mode: the nozzle at the engraving's height over Ø 50.
        let height = s.cam.tool_library.machine.laser.material().unwrap().engraving().cut_height;
        let n = commands::build_program(&mut s, false).unwrap();
        eprintln!("{}", n.lines().take(45).collect::<Vec<_>>().join("\n"));
        assert_eq!(n.matches("M3 $0 S1").count(), starts);
        let probes = n.lines().filter(|l| l.starts_with("G38.2")).count();
        eprintln!("{what}: {starts} starts, {probes} probings");
        assert!(probes >= 1 && probes <= starts && (!areas || probes < starts));
        // Z only to probe, at the start and at the end: down between lines.
        let ups = n.lines().filter(|l| l.starts_with("G0 Z") && !l.contains("#<top>")).count();
        let downs = n.lines().filter(|l| l.starts_with("G0 Z[#<top>")).count();
        assert!(downs == probes && ups <= probes + 2, "{what}: {ups} ups, {downs} downs, {probes} probings");
        assert_eq!(tp.points.iter().filter(|p| ax.cylindrical(p.position).2 > 25.5).count(), 1 + tp.points.iter().take_while(|p| p.role == MoveRole::RapidTraverse).count());
        assert!(n.contains("Leistung 10 Prozent") && n.contains(&format!("G1 Z[#<top>+{height:.3}]")), "{what}");
        // The engraving's feed on the surface, whatever the axis does.
        let feed = s.cam.tool_library.machine.laser.material().unwrap().engraving().feed;
        let word = |l: &str, c: char| l.split_whitespace().find_map(|w| w.strip_prefix(c)?.parse::<f64>().ok());
        let (mut x, mut a, mut inverse, mut turned) = (0.0, 0.0, false, 0);
        for l in n.lines() {
            inverse = if l == "G93" { true } else { inverse && l != "G94" };
            let (nx, na) = (word(l, 'X').unwrap_or(x), word(l, 'A').unwrap_or(a));
            if l.starts_with("G1 X") {
                let way = (nx - x).hypot((na - a).to_radians() * 25.0);
                let f = word(l, 'F').unwrap() * if inverse { way } else { 1.0 };
                assert!(way < 0.05 || (f / feed - 1.0).abs() < 0.05, "{what}: {l} → {f}");
                turned += usize::from(inverse);
            }
            (x, a) = (nx, na);
        }
        assert!(turned > 0);
        s.cam.tool_library.machine.laser.tube_program = TubeProgram::HeightControl;
        let n = commands::build_program(&mut s, false).unwrap();
        assert!(n.matches("M3 $0 S1").count() == starts && !n.lines().any(|l| l.starts_with('G') && l.contains('Z')), "{what}");
        assert!(n.contains("G93\nG1"), "{what}");
        assert!(!n.contains("Safe Height"), "{what}: nothing swings against the head");

        // „Plan“: the plain part has nothing to cut but maybe its ends.
        s.cam.tool_library.machine.laser.materials[0].thickness = 5.0;
        run(&mut s, "plan.auto");
        eprintln!("{what}: {}", s.status);
        assert!(s.cam_engine.operations[0].laser_engrave);
        assert_eq!(s.cam_engine.operations.len() == 1, kind == ShapeKind::Shaft, "{what}: {}", s.status);
        // Under the plasma no engraving.
        run(&mut s, "process.plasma");
        assert!(s.drawing_refused(DrawingUse::Engrave).is_some());
    }
}

/// 2026-12-31: with own tools the auto plan takes those ticked as there and no
/// others; an operation asked for by hand gets any own one, never one of the
/// standard table (2027-01-01).
#[test]
fn the_auto_plan_takes_own_tools_that_are_there() {
    let dir = tempfile::tempdir().unwrap();
    let (mut s, _) = plate(dir.path(), MachineProcess::Milling, None);
    commands::create_stock_from_spec(&mut s).unwrap();
    let used = |s: &AppState| -> std::collections::BTreeSet<u32> {
        s.cam_engine.operations.iter().filter_map(|o| o.tool_id).map(|t| t.0 as u32).collect()
    };
    plan(&mut s);
    let before = used(&s);
    assert!(!before.is_empty(), "no own tool: the whole table, {}", s.status);

    // The standard ones get other numbers inside with the first own one.
    let all: Vec<String> = s.cam.tool_library.tools.iter().filter(|t| t.kind == crate::cam::tool::ToolKind::EndMill).map(|t| t.name.clone()).collect();
    let mut own: Vec<u32> = Vec::new();
    for name in &all {
        let n = s.cam.tool_library.tools.iter().find(|t| !t.own && t.name == *name).unwrap().number;
        own.push(s.cam.tool_library.copy_to_own(n).unwrap());
    }
    plan(&mut s);
    assert!(!used(&s).is_empty() && used(&s).iter().all(|n| own.contains(n)), "{:?} of {own:?}: {}", used(&s), s.status);
    // The one it took is not there: another own one, or none.
    let first = *used(&s).iter().next().unwrap();
    s.cam.tool_library.find_mut(first).unwrap().available = false;
    plan(&mut s);
    assert!(used(&s).iter().all(|n| own.contains(n) && *n != first), "{:?}", used(&s));
    // None there: said, the plan stays.
    let was = used(&s);
    for n in &own {
        s.cam.tool_library.find_mut(*n).unwrap().available = false;
    }
    run(&mut s, "plan.auto");
    assert_eq!(used(&s), was);
    assert!(s.status.contains("Eigene"), "{}", s.status);
    // By hand: an own tool, also one not ticked.
    let f = s.cam_engine.operations[0].clone();
    s.cam_engine.operations.clear();
    s.cam_engine.operation_order.clear();
    let new = commands::plan_strategy_for(&mut s, f.kind, &[f.feature_id]);
    assert_eq!(new.len(), 1, "{}", s.status);
    assert!(!used(&s).is_empty() && used(&s).iter().all(|n| own.contains(n)), "{:?}", used(&s));
}

/// 2027-01-01: the auto plan mills with tools for the material of the stock;
/// without one with those for all; another material's only where there is no
/// other, and says so.
#[test]
fn the_auto_plan_takes_tools_for_the_material() {
    use crate::cam::tool::ToolKind;
    use crate::cam::tool_library::Material;
    let dir = tempfile::tempdir().unwrap();
    let (mut s, _) = plate(dir.path(), MachineProcess::Milling, None);
    commands::create_stock_from_spec(&mut s).unwrap();
    // Own ones: each end mill of the table for wood, for alu and for all.
    let all: Vec<String> = s.cam.tool_library.tools.iter().filter(|t| t.kind == ToolKind::EndMill).map(|t| t.name.clone()).collect();
    for name in &all {
        for of in ["Holz", "Aluminium", ""] {
            let n = s.cam.tool_library.tools.iter().find(|t| !t.own && t.name == *name).unwrap().number;
            let n = s.cam.tool_library.copy_to_own(n).unwrap();
            let t = s.cam.tool_library.find_mut(n).unwrap();
            t.name = format!("{name} {of} DLC");
            t.description.clear();
        }
    }
    let mills = |s: &AppState| -> Vec<String> {
        let tools = s.cam_engine.operations.iter().filter_map(|o| s.cam.tools.get(&o.tool_id?));
        tools.filter(|t| t.kind == ToolKind::EndMill).map(|t| t.name.clone()).collect()
    };
    for (m, of) in [(Material::Al7075, "Aluminium"), (Material::Plywood, "Holz")] {
        s.set_workpiece_material(m);
        plan(&mut s);
        let used = mills(&s);
        assert!(!used.is_empty() && used.iter().all(|n| n.contains(of)), "{m:?}: {used:?}");
        assert!(s.cam_engine.operations.iter().all(|o| o.toolpath_id.is_some()), "{m:?}");
    }
    s.set_workpiece_material(Material::Copper);
    plan(&mut s);
    let used = mills(&s);
    assert!(!used.is_empty() && used.iter().all(|n| !n.contains("Alu") && !n.contains("Holz")), "{used:?}");
    // Only tools for other materials left.
    for t in s.cam.tool_library.tools.iter_mut().filter(|t| t.own && !t.name.contains("Holz")) {
        t.available = false;
    }
    run(&mut s, "plan.auto");
    let used = mills(&s);
    assert!(!used.is_empty() && used.iter().all(|n| n.contains("Holz")), "{used:?}");
    assert!(s.status.contains(Material::Copper.label()), "{}", s.status);
}

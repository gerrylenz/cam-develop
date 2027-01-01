//! M43c — live removal display while playing (display copy only).

use crate::cad::kernel::OcctKernel;
use crate::cad::step_importer::StepImporter;
use crate::cam::engine::CamEngine;
use crate::cam::heightfield::RemovalProfile;
use crate::cam::rest_volume3d::RestVolume3D;
use crate::cam::session::CamSession;
use crate::cam::stock::StockBox;
use crate::cam::toolpath::{MotionType, Toolpath, ToolpathPoint};
use crate::geometry::bounding_box::Aabb;
use crate::scene::object_id::ToolpathId;
use glam::{DVec3, dvec3};
use std::path::Path;
use std::time::Instant;

fn block() -> RestVolume3D {
    let stock = StockBox::from_aabb(
        Aabb {
            min: DVec3::ZERO,
            max: dvec3(40.0, 40.0, 20.0),
        },
        0.0,
    );
    RestVolume3D::from_stock(&stock, 2.0)
}

fn zigzag() -> Toolpath {
    let mut pts = vec![ToolpathPoint::xyz(dvec3(5.0, 5.0, 25.0), MotionType::Rapid)];
    let mut y = 5.0;
    let mut left = true;
    while y <= 35.0 {
        let (x0, x1) = if left { (5.0, 35.0) } else { (35.0, 5.0) };
        pts.push(ToolpathPoint::xyz(dvec3(x0, y, 16.0), MotionType::Feed));
        pts.push(ToolpathPoint::xyz(dvec3(x1, y, 16.0), MotionType::Feed));
        y += 4.0;
        left = !left;
    }
    Toolpath::new(ToolpathId(1), "zigzag", pts)
}

/// `from = 0` is exactly the old full application.
#[test]
fn m43_range_from_zero_equals_append() {
    let path = zigzag();
    for p in [0.0, 0.37, 1.0] {
        let mut a = block();
        let mut b = block();
        a.apply_toolpath_append(&path, p, 3.0, DVec3::Z, RemovalProfile::FlatEnd, 12.0);
        b.apply_toolpath_range(&path, 0.0, p, 3.0, DVec3::Z, RemovalProfile::FlatEnd, 12.0);
        assert_eq!(a.occupancy_snapshot(), b.occupancy_snapshot(), "p={p}");
    }
}

/// Applying in many small steps (as while playing) removes what one full
/// application removes, up to the stamp sampling.
#[test]
fn m43_stepwise_ranges_match_full_application() {
    let path = zigzag();
    for profile in [RemovalProfile::FlatEnd, RemovalProfile::BallNose] {
        let mut full = block();
        full.apply_toolpath_append(&path, 0.8, 3.0, DVec3::Z, profile, 12.0);
        let mut live = block();
        let mut p = 0.0;
        while p < 0.8 {
            let q = (p + 0.0137_f64).min(0.8);
            live.apply_toolpath_range(&path, p, q, 3.0, DVec3::Z, profile, 12.0);
            p = q;
        }
        let (vf, vl) = (full.removed_volume_mm3(), live.removed_volume_mm3());
        assert!(vf > 0.0);
        assert!((vf - vl).abs() <= 0.01 * vf, "{profile:?}: full {vf} live {vl}");
        assert_eq!(live.dexel_invariant_violations(), 0);
    }
}

/// Begun at the known segment the live display cuts exactly what the walk
/// from the path's start cuts.
#[test]
fn live_cut_begun_at_the_known_segment_is_the_same() {
    use crate::cam::path_walk::PathWalk;
    let mut path = zigzag();
    let ends = path.points.clone();
    path.points = ends
        .windows(2)
        .flat_map(|w| {
            (0..1_000).map(move |i| {
                let mut p = w[1].clone();
                p.position = w[0].position.lerp(w[1].position, i as f64 / 1_000.0);
                p
            })
        })
        .chain(ends.last().cloned())
        .collect();
    let walk = PathWalk::of(&path).expect("long enough to be summed up");
    let (mut a, mut b) = (block(), block());
    let mut p = 0.0;
    while p < 1.0 {
        let q = (p + 0.0137_f64).min(1.0);
        a.apply_toolpath_range(&path, p, q, 3.0, DVec3::Z, RemovalProfile::BallNose, 12.0);
        b.apply_toolpath_range_from(&path, p, q, 3.0, DVec3::Z, RemovalProfile::BallNose, 12.0, Some(walk.start_at(p)));
        p = q;
    }
    assert!(a.removed_volume_mm3() > 0.0);
    assert_eq!(a.occupancy_snapshot(), b.occupancy_snapshot());
    assert_eq!(a.removed_volume_mm3().to_bits(), b.removed_volume_mm3().to_bits());
}

/// Session: while playing only the display copy is carved (authority
/// untouched); pause hands back to the exact rebuild.
#[test]
fn m43_live_rest_while_playing_then_exact_on_pause() {
    let p = Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/testdata/feature_gallery.step"));
    let (mut doc, mut scene) = StepImporter::new(OcctKernel::new()).import(p, 0.2).unwrap();
    let mut engine = CamEngine::new();
    engine.run_recognition(&mut doc).unwrap();
    let mut cam = CamSession::new();
    cam.run_gui_plan_pipeline(&mut engine, &mut scene, doc.bounding_box, true)
        .unwrap();
    let order: Vec<_> = if engine.operation_order.is_empty() {
        engine.operations.iter().map(|o| o.id).collect()
    } else {
        engine.operation_order.clone()
    };
    // A pocket roughing path (lots of material).
    let op = order
        .iter()
        .find(|id| {
            engine
                .operation(**id)
                .is_some_and(|o| o.toolpath_id.is_some() && o.name.contains("Tasche"))
        })
        .copied()
        .expect("pocket op");
    assert!(cam.activate_operation_toolpath(&engine, op));
    cam.show_remaining_mesh = true;
    cam.playback.progress = 0.2;
    cam.playback.playing = false;
    let _ = cam.sync_heightfield(&mut scene);
    let _ = cam.push_remaining_mesh(&mut scene);
    let authority = cam.rest3d.as_ref().unwrap().occupancy_snapshot();
    let removed_02 = cam.rest3d.as_ref().unwrap().removed_volume_mm3();

    cam.playback.playing = true;
    let mut worst_ms = 0.0_f64;
    let mut prog = 0.2;
    let mut updates = 0;
    while prog < 0.7 {
        prog = (prog + 0.01_f64).min(0.7);
        cam.playback.progress = prog;
        let t = Instant::now();
        if cam.sync_heightfield(&mut scene) {
            updates += 1;
        }
        worst_ms = worst_ms.max(t.elapsed().as_secs_f64() * 1000.0);
    }
    // The mesh is built in the background: it comes within a few frames.
    let t_wait = Instant::now();
    while (updates == 0 || cam.live_rest_progress() != Some(0.7)) && t_wait.elapsed().as_secs_f64() < 30.0 {
        if cam.sync_heightfield(&mut scene) {
            updates += 1;
        }
        std::thread::sleep(std::time::Duration::from_millis(5));
    }
    eprintln!("M43c worst frame {worst_ms:.1} ms, mesh updates {updates}");
    assert!(updates >= 1, "live display must update while playing");
    assert_eq!(cam.live_rest_progress(), Some(0.7));
    // Authority unchanged while playing.
    assert_eq!(cam.rest3d.as_ref().unwrap().occupancy_snapshot(), authority);
    let live_removed = cam.live_rest_volume().unwrap().removed_volume_mm3();
    assert!(live_removed > removed_02, "live shows new removal");

    // Pause: exact rebuild at 0.7, live copy dropped.
    cam.playback.playing = false;
    assert!(cam.sync_heightfield(&mut scene));
    assert!(cam.live_rest_progress().is_none());
    let exact = cam.rest3d.as_ref().unwrap().removed_volume_mm3();
    eprintln!("M43c removed: live {live_removed:.1} exact {exact:.1}");
    assert!((exact - live_removed).abs() <= 0.02 * exact.max(1.0));
    // Display mesh build time (remesh cost while playing).
    let t = Instant::now();
    let _ = cam
        .rest3d
        .as_ref()
        .unwrap()
        .to_render_mesh(crate::scene::object_id::MeshId(1));
    eprintln!("M43c to_render_mesh {:.1} ms", t.elapsed().as_secs_f64() * 1000.0);
}

// ── M44c — target/actual comparison colours ──

#[test]
fn m44_ray_class_cases() {
    use crate::cam::rest_dexel_mesh::{class, ray_class};
    let part = vec![[0.0, 15.0]];
    assert_eq!(ray_class(&[[0.0, 15.03]], Some(&part), 0.05), class::DONE);
    assert_eq!(ray_class(&[[0.0, 15.1]], Some(&part), 0.05), class::EXCESS_FIRST);
    assert_eq!(ray_class(&[[0.0, 18.0]], Some(&part), 0.05), class::EXCESS_LAST);
    assert_eq!(ray_class(&[[0.0, 14.5]], Some(&part), 0.05), class::GOUGE);
    // Unknown part information is never "done".
    assert_eq!(ray_class(&[[0.0, 15.0]], None, 0.05), class::UNKNOWN);
    // Air above a pocket floor: rest at the floor = done.
    assert_eq!(ray_class(&[[0.0, 10.0]], Some(&vec![[0.0, 10.0]]), 0.05), class::DONE);
}

#[test]
fn m44_part_dexels_of_a_closed_box() {
    use crate::cam::rest_dexel_mesh::part_dexels;
    let rv = block();
    // Closed box 10..30 × 10..30 × 0..12 as 12 triangles (outward winding).
    let (a, b) = (dvec3(10.0, 10.0, 0.0), dvec3(30.0, 30.0, 12.0));
    let c = |x: bool, y: bool, z: bool| {
        dvec3(if x { b.x } else { a.x }, if y { b.y } else { a.y }, if z { b.z } else { a.z })
    };
    let quads = [
        [c(false, false, true), c(true, false, true), c(true, true, true), c(false, true, true)],
        [c(false, true, false), c(true, true, false), c(true, false, false), c(false, false, false)],
        [c(false, false, false), c(true, false, false), c(true, false, true), c(false, false, true)],
        [c(true, true, false), c(false, true, false), c(false, true, true), c(true, true, true)],
        [c(true, false, false), c(true, true, false), c(true, true, true), c(true, false, true)],
        [c(false, true, false), c(false, false, false), c(false, false, true), c(false, true, true)],
    ];
    let mut tris = Vec::new();
    for q in quads {
        tris.push([q[0], q[1], q[2]]);
        tris.push([q[0], q[2], q[3]]);
    }
    let pd = part_dexels(&rv, &tris);
    let (dx, dy) = rv.dexel_cell_size();
    let mut inside = 0;
    for fy in 0..pd.fny {
        for fx in 0..pd.fnx {
            let x = rv.bounds.min.x + (fx as f64 + 0.5) * dx;
            let y = rv.bounds.min.y + (fy as f64 + 0.5) * dy;
            let ray = pd.rays[fx + fy * pd.fnx].as_ref().expect("closed box: even hits");
            if x > 10.0 && x < 30.0 && y > 10.0 && y < 30.0 {
                assert_eq!(ray.len(), 1);
                assert!((ray[0][0] - 0.0).abs() < 1e-9 && (ray[0][1] - 12.0).abs() < 1e-9);
                inside += 1;
            } else if x < 9.9 || x > 30.1 || y < 9.9 || y > 30.1 {
                assert!(ray.is_empty(), "({x},{y}) {ray:?}");
            }
        }
    }
    assert!(inside > 0);
}

/// Gallery at the end of the plan: comparison colours are produced, most of
/// the finished top is "done", nothing is invented.
#[test]
fn m44_gallery_comparison_classes() {
    use crate::cam::rest_dexel_mesh::class;
    let p = Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/testdata/feature_gallery.step"));
    let (mut doc, mut scene) = StepImporter::new(OcctKernel::new()).import(p, 0.2).unwrap();
    let mut engine = CamEngine::new();
    engine.run_recognition(&mut doc).unwrap();
    let mut cam = CamSession::new();
    cam.run_gui_plan_pipeline(&mut engine, &mut scene, doc.bounding_box, true)
        .unwrap();
    let order: Vec<_> = if engine.operation_order.is_empty() {
        engine.operations.iter().map(|o| o.id).collect()
    } else {
        engine.operation_order.clone()
    };
    let last = order
        .iter()
        .rev()
        .find(|id| engine.operation(**id).is_some_and(|o| o.toolpath_id.is_some()))
        .copied()
        .unwrap();
    assert!(cam.activate_operation_toolpath(&engine, last));
    cam.show_remaining_mesh = true;
    cam.playback.progress = 1.0;
    cam.rebuild_heightfield(true);
    let t = Instant::now();
    assert!(cam.push_remaining_mesh(&mut scene));
    eprintln!("M44c push with colours {:.1} ms", t.elapsed().as_secs_f64() * 1000.0);
    let oid = cam.remaining_object_id().unwrap();
    let mid = scene.get(oid).unwrap().mesh_id.unwrap();
    let colors = scene.mesh_colors.get(&mid).expect("comparison colours");
    assert_eq!(colors.len(), scene.render_meshes[&mid].vertices.len());
    // Class histogram over the rays.
    let rv = cam.rest3d.as_ref().unwrap();
    let mut tris = Vec::new();
    for o in scene.objects.iter().filter(|o| matches!(o.kind, crate::scene::object::ObjectKind::Workpiece)) {
        let m = &scene.render_meshes[&o.mesh_id.unwrap()];
        // The mesh in its body's frame; the part stands where it was laid.
        let w = scene.world_matrix(o.id).unwrap_or(glam::DMat4::IDENTITY);
        let v = |i: u32| w.transform_point3(m.vertices[i as usize]);
        for t in m.indices.chunks_exact(3) {
            tris.push([v(t[0]), v(t[1]), v(t[2])]);
        }
    }
    let pd = crate::cam::rest_dexel_mesh::part_dexels(rv, &tris);
    let cl = crate::cam::rest_dexel_mesh::ray_classes(rv, &pd, crate::cam::session::REST_COMPARE_TOL_MM);
    let cl: Vec<u8> = (0..cl.top.len()).map(|i| cl.of_ray(i)).collect();
    let mut hist = [0usize; 8];
    for c in &cl {
        hist[*c as usize] += 1;
    }
    eprintln!("M44c classes unknown {} done {} excess {:?} gouge {}", hist[0], hist[1], &hist[2..7], hist[7]);
    assert!(hist[class::DONE as usize] > cl.len() / 4, "done {hist:?}");
    assert!(hist[class::UNKNOWN as usize] < cl.len() / 100, "unknown {hist:?}");
    // Off: plain mesh, no colours.
    cam.rest_compare_colors = false;
    assert!(cam.push_remaining_mesh(&mut scene));
    assert!(!scene.mesh_colors.contains_key(&mid));
}


/// M46: in the auto plan, slots / contours / drills start at the remaining
/// material of earlier operations (the gallery top is faced to z 25 first).
#[test]
fn m46_auto_plan_starts_at_remaining_material() {
    let p = Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/testdata/feature_gallery.step"));
    let (mut doc, mut scene) = StepImporter::new(OcctKernel::new()).import(p, 0.2).unwrap();
    let mut engine = CamEngine::new();
    engine.run_recognition(&mut doc).unwrap();
    let mut cam = CamSession::new();
    cam.run_gui_plan_pipeline(&mut engine, &mut scene, doc.bounding_box, true)
        .unwrap();
    let mut checked = 0;
    for op in engine.operations.iter() {
        let Some(tp) = op.toolpath_id.and_then(|t| cam.toolpaths.get(&t)) else {
            continue;
        };
        let kind = op.kind;
        if !matches!(
            kind,
            crate::cam::operations::OperationKind::SlotMilling
                | crate::cam::operations::OperationKind::ContourMilling
                | crate::cam::operations::OperationKind::Drilling
        ) {
            continue;
        }
        let first_feed = tp
            .points
            .iter()
            .find(|p| p.motion == MotionType::Feed)
            .map(|p| p.position.z)
            .unwrap();
        let max_feed = tp
            .points
            .iter()
            .filter(|p| p.motion == MotionType::Feed)
            .map(|p| p.position.z)
            .fold(f64::NEG_INFINITY, f64::max);
        eprintln!("M46 {:?} '{}' first feed z {first_feed:.3} max feed z {max_feed:.3}", kind, op.name);
        // Faced top is z 25: no feed starts in the 2 mm of removed stock above
        // (approach 0.2 above the remaining top, which the rest field knows to
        // its height resolution of ≈0.1 mm).
        // Konturfräsen also clears the stock beside the part (wider than one
        // tool Ø): there the stock clearing left its finishing allowance
        // (top 25.3, only the face and its tool margin are faced to 25) —
        // its rings ramp from 0.2 above that.
        let limit = if kind == crate::cam::operations::OperationKind::ContourMilling { 25.5 } else { 25.3 };
        // Laid onto the table the gallery stands higher than imported.
        let limit = limit + engine.workpiece_z;
        assert!(max_feed <= limit + 1e-6, "{} feeds at z {max_feed}", op.name);
        checked += 1;
    }
    assert!(checked >= 3);
}

/// M47: the corrected gallery plan passes the part gouge check (no path
/// refused for a gouge); reports every refusal for diagnosis.
#[test]
fn m47_gallery_plan_has_no_gouge_refusals() {
    let p = Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/testdata/feature_gallery.step"));
    let (mut doc, mut scene) = StepImporter::new(OcctKernel::new()).import(p, 0.2).unwrap();
    let mut engine = CamEngine::new();
    engine.run_recognition(&mut doc).unwrap();
    let mut cam = CamSession::new();
    // The built-in table, not the user's library on disk.
    cam.tool_library = crate::cam::tool_library::ToolLibrary::default();
    let t = Instant::now();
    cam.run_gui_plan_pipeline(&mut engine, &mut scene, doc.bounding_box, true)
        .unwrap();
    eprintln!("M47 plan {:.0} ms", t.elapsed().as_secs_f64() * 1000.0);
    let mut refused = Vec::new();
    for op in &engine.operations {
        for n in &op.strategy_notes {
            if n.contains("Bauteilverletzung") {
                refused.push(format!("{}: {n}", op.name));
            }
        }
    }
    for r in &refused {
        eprintln!("M47 {r}");
    }
    let paths = engine.operations.iter().filter(|o| o.toolpath_id.is_some()).count();
    eprintln!("M47 paths {paths}");
    assert!(refused.is_empty(), "{refused:?}");
    // M49 regression guard: weighing tools must not lose gallery paths.
    // M57: 20 — the Ø6×22 bore under the Ø14 counterbore no longer gets an
    // end mill as drill (not marked centre cutting; Drill 6 reaches 18 mm only).
    // M70: +1 — the Ø10×25 bore (no fitting drill) is helix bored — 21.
    // The facing of F5 takes the finishing allowance (0.3 mm) the clearing
    // leaves above the plane: it has a path again — 21, none without.
    // Without a holder a milling cutter has no length limit: the Ø6×22 bore
    // under the Ø14 counterbore is helix bored with End mill 4 — 22.
    // The Ø12×4 step (one occupancy column) is no "unsichere Geometrie"
    // any more: its rough + finish and the bore under it — 25.
    // Planfräsen roughs its overhang itself: the Stock-Räumen ahead of F5
    // and F37 (the two with a path) are gone — 23.
    let nothing = engine
        .operations
        .iter()
        .filter(|o| crate::cam::session::nothing_to_cut_note(o).is_some())
        .count();
    // Taschenfräsen in one operation: the 7 finishing operations are gone — 16.
    // Bohrungsgrund planen of the Ø8 blind hole (2026-12-08) — 17.
    // The slanted face F12 is Stufenfräsen instead of a tilted facing the
    // 3-axis machine cannot run (2026-12-18); its 3D roughing needs the
    // part's B-Rep, which this pipeline has no document for — 16.
    // Ecken nacharbeiten of four pockets (2027-01-01) — 20.
    assert_eq!((paths, nothing), (20, 0), "gallery paths");
    let f5 = engine.features.iter().find(|f| f.name.ends_with("F5")).unwrap().id;
    assert!(
        engine.operations.iter().any(|o| o.feature_id == f5
            && o.kind == crate::cam::operations::OperationKind::FaceMilling
            && o.toolpath_id.is_some()),
        "F5 facing has a path"
    );
    // M57: every bore has an axially cutting tool or says why not.
    // M70: … or is helix bored with a milling cutter (no axial entry).
    for o in engine.operations.iter().filter(|o| o.kind == crate::cam::operations::OperationKind::Drilling) {
        let f = engine.feature(o.feature_id).unwrap();
        match o.tool_id.and_then(|t| cam.tools.get(&t)) {
            Some(t) if o.helix_bore => assert!(t.diameter < f.dimensions.primary, "{}: helix tool {}", f.name, t.name),
            Some(t) => assert!(t.may_enter_axially(), "{}: tool {}", f.name, t.name),
            None => assert!(
                o.strategy_notes.iter().any(|n| n.starts_with("Kein Bohrwerkzeug")),
                "{}: {:?}",
                f.name,
                o.strategy_notes
            ),
        }
    }
    let bore = engine
        .operations
        .iter()
        .find(|o| {
            o.kind == crate::cam::operations::OperationKind::Drilling
                && engine
                    .feature(o.feature_id)
                    .is_some_and(|f| f.name.contains("unter Senkstufe Ø14"))
        })
        .expect("bore under Ø14 counterbore");
    // An axially cutting tool of the size, else helix bored with a smaller
    // milling cutter (never a silent end mill plunge) — with a path.
    eprintln!(
        "M57 bore tool {:?} feas {:?} path {} notes {:?}",
        bore.tool_id.and_then(|t| cam.tools.get(&t)).map(|t| (&t.name, t.diameter)),
        bore.feasibility,
        bore.toolpath_id.is_some(),
        bore.strategy_notes
    );
    let tool = bore.tool_id.and_then(|t| cam.tools.get(&t)).expect("bore tool");
    assert!(
        if bore.helix_bore { tool.diameter < 6.0 } else { tool.may_enter_axially() },
        "{} Ø{}",
        tool.name,
        tool.diameter
    );
    assert!(bore.toolpath_id.is_some(), "{:?}", bore.strategy_notes);
}

fn m55_gallery() -> (crate::cad::geometry::CadDocument, crate::scene::scene::Scene, CamEngine, CamSession, Vec<crate::cam::tool::CuttingToolSpec>) {
    let p = Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/testdata/feature_gallery.step"));
    let (mut doc, mut scene) = StepImporter::new(OcctKernel::new()).import(p, 0.2).unwrap();
    let mut engine = CamEngine::new();
    engine.run_recognition(&mut doc).unwrap();
    let mut cam = CamSession::new();
    cam.sync_tools_from_library(&mut scene).unwrap();
    cam.set_stock_from_aabb(&mut scene, doc.bounding_box.unwrap(), 2.0).unwrap();
    let tools: Vec<_> = cam.tools.values().cloned().collect();
    (doc, scene, engine, cam, tools)
}

fn m55_feature(engine: &CamEngine, name_part: &str) -> crate::scene::object_id::FeatureId {
    engine
        .features
        .iter()
        .find(|f| f.name.contains(name_part))
        .unwrap_or_else(|| panic!("feature {name_part}"))
        .id
}

/// M55: scoped plan for two marked pockets with „Tasche“ — rough + finish per
/// pocket, operations of these pockets replaced, the rest of the plan kept;
/// a hole in the same selection is refused with a reason.
#[test]
fn m55_scoped_pocket_plan_replaces_only_marked() {
    use crate::cam::operations::{OperationKind as K, RoughFinish};
    let (_doc, _scene, mut engine, cam, tools) = m55_gallery();
    engine.run_automatic_plan_with_stock(&tools, cam.wcs_origin, cam.stock.as_ref());
    let f10 = m55_feature(&engine, "Tasche 35.0×20.0×8.0");
    let f42 = m55_feature(&engine, "Tasche 25.0×25.0×3.0");
    let hole = engine
        .features
        .iter()
        .find(|f| f.kind == crate::cam::FeatureKind::Hole)
        .unwrap()
        .id;
    let marked = [f10, f42, hole];
    let others_before: Vec<_> = engine
        .operations
        .iter()
        .filter(|o| !marked.contains(&o.feature_id))
        .map(|o| o.id)
        .collect();
    let hole_ops = |e: &CamEngine| -> Vec<_> { e.operations.iter().filter(|o| o.feature_id == hole).map(|o| (o.id, o.kind)).collect() };
    let hole_ops_before = hole_ops(&engine);
    let old_marked: Vec<_> = engine
        .operations
        .iter()
        .filter(|o| (o.feature_id == f10 || o.feature_id == f42) && !o.corners)
        .map(|o| o.id)
        .collect();
    let msg = engine.run_scoped_plan(&tools, cam.wcs_origin, cam.stock.as_ref(), &marked, K::PocketMilling);
    eprintln!("M55 {msg}");
    // Other features untouched.
    let others_after: Vec<_> = engine
        .operations
        .iter()
        .filter(|o| !marked.contains(&o.feature_id))
        .map(|o| o.id)
        .collect();
    assert_eq!(others_before, others_after);
    // (Ecken nacharbeiten of the auto plan stays beside it.)
    // Each pocket: exactly one Taschenfräsen (rough + finishing passes), new id.
    for f in [f10, f42] {
        let ops: Vec<_> = engine.operations.iter().filter(|o| o.feature_id == f && !o.corners).collect();
        assert_eq!(ops.len(), 1, "{msg}");
        assert!(ops.iter().all(|o| o.kind == K::PocketMilling && !old_marked.contains(&o.id)));
        assert!(ops.iter().all(|o| o.rough_finish == RoughFinish::Single && o.finish.wall_passes > 0));
    }
    // Hole refused (strategy does not fit): its operations stay as they are,
    // in their setup too.
    assert!(!hole_ops_before.is_empty());
    assert_eq!(hole_ops(&engine), hole_ops_before);
    for (id, _) in &hole_ops_before {
        assert_eq!(engine.setups.iter().flat_map(|s| &s.operation_ids).filter(|o| *o == id).count(), 1);
    }
    assert!(msg.contains("abgelehnt") && msg.contains("passt nicht"), "{msg}");
    // Order covers every operation exactly once.
    assert_eq!(engine.operation_order.len(), engine.operations.len());
}

/// M55: „Adaptiv“ on the top face with 2 mm stock above → adaptive clearing
/// bounded to that face and nothing else; the same for Stock-Räumen. Too little
/// stock above: refused with a reason, no facing instead, the clearing planned
/// before stays.
#[test]
fn m55_scoped_clearing_on_face_plans_only_the_clearing() {
    use crate::cam::operations::OperationKind as K;
    let (_doc, _scene, mut engine, cam, tools) = m55_gallery();
    let f5 = engine.features.iter().find(|f| f.name == "Planfläche F5").unwrap().id;
    for k in [K::AdaptiveClearing, K::StockClearing] {
        let msg = engine.run_scoped_plan(&tools, cam.wcs_origin, cam.stock.as_ref(), &[f5], k);
        let kinds: Vec<_> = engine.operations.iter().map(|o| o.kind).collect();
        assert_eq!(kinds, vec![k], "{msg}");
        assert!(engine.operations[0].feature_bound_region, "bounded to the face");
    }
    let mut thin = cam.stock.clone().unwrap();
    thin.aabb.max.z -= 1.7;
    let before: Vec<_> = engine.operations.iter().map(|o| (o.id, o.kind)).collect();
    let msg = engine.run_scoped_plan(&tools, cam.wcs_origin, Some(&thin), &[f5], K::AdaptiveClearing);
    let after: Vec<_> = engine.operations.iter().map(|o| (o.id, o.kind)).collect();
    assert!(after == before && msg.contains("Aufmaß"), "{msg}");
}

/// M55: a scoped pocket plan without prior facing still removes the stock
/// above the pocket inside its outline (rest-aware start at the stock top).
#[test]
fn m55_scoped_pocket_starts_at_stock_top() {
    use crate::cam::operations::OperationKind as K;
    let (doc, mut scene, mut engine, mut cam, tools) = m55_gallery();
    let f10 = m55_feature(&engine, "F10");
    engine.run_scoped_plan(&tools, cam.wcs_origin, cam.stock.as_ref(), &[f10], K::PocketMilling);
    engine.validate_all(&tools, cam.stock.as_ref(), doc.bounding_box.as_ref());
    let msg = cam
        .generate_planned_toolpaths_ex(&mut engine, &mut scene, Some(&doc))
        .unwrap();
    let stock_top = cam.stock.as_ref().unwrap().aabb.max.z;
    let rough = engine
        .operations
        .iter()
        .find(|o| o.kind == K::PocketMilling && o.feature_id == f10)
        .unwrap();
    let tp = rough
        .toolpath_id
        .and_then(|t| cam.toolpaths.get(&t))
        .unwrap_or_else(|| panic!("no rough path: {msg} · {:?}", rough.strategy_notes));
    let max_feed = tp
        .points
        .iter()
        .filter(|p| p.motion == MotionType::Feed)
        .map(|p| p.position.z)
        .fold(f64::NEG_INFINITY, f64::max);
    // Horizontal cutting levels (consecutive feed points at the same z).
    let mut levels: Vec<f64> = tp
        .points
        .windows(2)
        .filter(|w| {
            w[0].motion == MotionType::Feed
                && w[1].motion == MotionType::Feed
                && (w[0].position.z - w[1].position.z).abs() < 1e-6
                && (w[0].position - w[1].position).length() > 1.0
        })
        .map(|w| (w[0].position.z * 1000.0).round() / 1000.0)
        .collect();
    levels.sort_by(|a, b| b.partial_cmp(a).unwrap());
    levels.dedup();
    eprintln!(
        "M55 pocket rough max feed z {max_feed:.3}, stock top {stock_top:.3}, levels {levels:?}, stepdown {}",
        rough.stepdown
    );
    // The first cutting level lies within one stepdown below the stock top
    // (stock above the pocket is removed), never deeper than one stepdown.
    let top_level = levels[0];
    assert!(
        top_level <= stock_top + 1e-6 && top_level >= stock_top - rough.stepdown - 1e-6,
        "first level {top_level} vs stock {stock_top}"
    );
}

/// M59: the Rohteil lies on the table (table top = Rohteil underside, also for
/// the collision geometry) and the workpiece lies inside the Rohteil. Since
/// 2026-12-12 the table stands fixed with its top at Z 0: the workpiece is
/// laid onto it, the table never moves to the stock.
#[test]
fn m59_stock_lies_on_table_and_encloses_part() {
    let (doc, mut scene, mut engine, mut cam, _tools) = m55_gallery();
    let table_of = |scene: &crate::scene::scene::Scene| {
        scene
            .objects
            .iter()
            .find(|o| o.kind == crate::scene::ObjectKind::MachineTable)
            .and_then(|o| o.bounding_box)
            .expect("table")
    };
    // 2 mm below the part: the workpiece is lifted by 2 mm onto the table.
    let dz = cam.seat_on_table(&mut engine, &mut scene).expect("lifted");
    assert!((dz - 2.0).abs() < 1e-3, "{dz}");
    let stock = cam.stock.as_ref().unwrap().aabb;
    let table = table_of(&scene);
    assert!(table.max.z.abs() < 1e-9 && stock.min.z.abs() < 1e-9, "table top {} vs stock bottom {}", table.max.z, stock.min.z);
    let cad = cam.machine_table_cad_geometry().expect("table geometry");
    assert!(cad.bounds_world.max.z.abs() < 1e-9, "collision table at Z 0");
    // XY pose of the table stays fixed.
    let d = crate::cam::machine::default_machine_table_aabb();
    assert!((table.min.x - d.min.x).abs() < 1e-9 && (table.max.y - d.max.y).abs() < 1e-9);

    // A Rohteil that cuts off the part top is refused; the old one stays.
    let lift = glam::dvec3(0.0, 0.0, engine.workpiece_z);
    let part = doc.bounding_box.unwrap();
    let part = crate::geometry::bounding_box::Aabb { min: part.min + lift, max: part.max + lift };
    let low = crate::geometry::bounding_box::Aabb {
        min: part.min,
        max: glam::dvec3(part.max.x, part.max.y, part.max.z - 3.0),
    };
    let err = cam.set_stock_from_aabb(&mut scene, low, 0.0).unwrap_err().to_string();
    assert!(err.contains("nicht im Rohteil") && err.contains("Z+ 3.00"), "{err}");
    assert_eq!(cam.stock.as_ref().unwrap().aabb.max.z, stock.max.z, "previous Rohteil kept");

    // A taller Rohteil is accepted and laid onto the table: the table stays.
    let tall = crate::geometry::bounding_box::Aabb {
        min: part.min - glam::dvec3(1.0, 1.0, 5.0),
        max: part.max + glam::dvec3(1.0, 1.0, 1.0),
    };
    cam.set_stock_from_aabb(&mut scene, tall, 0.0).unwrap();
    let dz = cam.seat_on_table(&mut engine, &mut scene).expect("moved");
    // Its underside 5 mm below the part, which stood 2 mm above the table.
    assert!((dz - 3.0).abs() < 1e-6, "{dz}");
    assert!(table_of(&scene).max.z.abs() < 1e-9);
    assert!(cam.stock.as_ref().unwrap().aabb.min.z.abs() < 1e-9);
}

/// M65/M68: the trochoid preference of the auto plan is switched off — over
/// planar faces it plans Stock-Räumen again (no comparison run); the choice
/// logic itself still works when asked directly.
#[test]
fn m65_face_clearing_prefers_trochoidal() {
    use crate::cam::operations::OperationKind as K;
    assert!(!crate::cam::planning::automatic_planner::PREFER_TROCHOID_FACE_CLEARING);
    let (doc, mut scene, mut engine, mut cam, tools) = m55_gallery();
    cam.run_gui_plan_pipeline(&mut engine, &mut scene, doc.bounding_box, true)
        .unwrap();
    assert!(
        !engine.operations.iter().any(|o| o.kind == K::AdaptiveClearing),
        "auto plan made an adaptive clearing"
    );
    assert!(
        engine.operations.iter().all(|o| !o
            .strategy_notes
            .iter()
            .any(|n| n.starts_with("Trochoidal"))),
        "no trochoid check notes when the preference is off"
    );
    // The choice logic (kept for re-enabling): F5 passes the strategy check.
    let f5 = engine.features.iter().find(|f| f.name.contains("F5")).unwrap().clone();
    let (k, note) = crate::cam::planning::automatic_planner::choose_face_clearing(
        &tools,
        &f5,
        glam::DVec3::Z,
        None,
    );
    assert_eq!(k, K::AdaptiveClearing, "{note:?}");
}

/// M65: trochoidal clearing enters with a helix (or from outside the stock) —
/// chosen explicitly on F5 its path passes the entry / engagement guard.
#[test]
fn m65_trochoid_helix_entry_passes_guard() {
    use crate::cam::operations::OperationKind as K;
    let (doc, mut scene, mut engine, mut cam, tools) = m55_gallery();
    let f5 = m55_feature(&engine, "F5");
    engine.run_scoped_plan(&tools, cam.wcs_origin, cam.stock.as_ref(), &[f5], K::AdaptiveClearing);
    engine.validate_all(&tools, cam.stock.as_ref(), doc.bounding_box.as_ref());
    let msg = cam
        .generate_planned_toolpaths_ex(&mut engine, &mut scene, Some(&doc))
        .unwrap();
    let op = engine
        .operations
        .iter()
        .find(|o| o.kind == K::AdaptiveClearing)
        .expect("adaptive op");
    assert!(
        op.toolpath_id.is_some(),
        "trochoid path refused: {msg} · {:?}",
        op.strategy_notes
    );
    // The path descends only on helices / from outside: no vertical feed into
    // material is left (the guard would have refused it).
    assert!(
        !op.strategy_notes.iter().any(|n| n.contains("Eintauchen ohne Einfahrstrategie")),
        "{:?}",
        op.strategy_notes
    );
}

/// M69: adaptive profiling outside the flange contour (stock with 15 mm
/// margin): the path passes every check, the tool centre stays ≥ R outside the
/// contour, and it ends on the contour (some feed points at ≈ R).
#[test]
fn m69_adaptive_profiling_outside_contour() {
    use crate::cam::operations::OperationKind as K;
    use crate::cam::toolpath::MotionType;
    let p = Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/testdata/bolted_flange.step"));
    let (mut doc, mut scene) = StepImporter::new(OcctKernel::new()).import(p, 0.2).unwrap();
    let mut engine = CamEngine::new();
    engine.run_recognition(&mut doc).unwrap();
    let mut cam = CamSession::new();
    cam.sync_tools_from_library(&mut scene).unwrap();
    // 15 mm stock beside the part, flush on top, 2 mm below: the profile has
    // the whole stock around the round flange to clear.
    let bb = doc.bounding_box.unwrap();
    let stock = crate::geometry::bounding_box::Aabb {
        min: bb.min - glam::dvec3(15.0, 15.0, 2.0),
        max: bb.max + glam::dvec3(15.0, 15.0, 0.0),
    };
    cam.set_stock_from_aabb(&mut scene, stock, 0.0).unwrap();
    cam.run_gui_plan_pipeline(&mut engine, &mut scene, doc.bounding_box, true).unwrap();
    let id = engine
        .operations
        .iter()
        .find(|o| o.kind == K::ContourMilling)
        .map(|o| o.id)
        .expect("contour op");
    engine.operation_mut(id).unwrap().adaptive_profile = true;
    let msg = cam
        .generate_planned_toolpaths_ex(&mut engine, &mut scene, Some(&doc))
        .unwrap();
    let op = engine.operation(id).unwrap();
    let tid = op.toolpath_id.unwrap_or_else(|| {
        panic!("adaptive profile refused: {msg} · {:?}", op.strategy_notes)
    });
    let tp = cam.toolpaths.get(&tid).unwrap();
    let tool = cam.tools.get(&op.tool_id.unwrap()).unwrap();
    let r = tool.diameter * 0.5;
    let f = engine.feature(op.feature_id).unwrap();
    let outline: Vec<(f64, f64)> = f.boundary_polyline.iter().map(|q| (q.x, q.y)).collect();
    let dist = |x: f64, y: f64| crate::cam::toolpath_gen::test_dist_point_to_poly(x, y, &outline);
    let mut min_d = f64::INFINITY;
    let mut feeds = 0;
    for q in tp.points.iter().filter(|q| q.motion == MotionType::Feed) {
        let inside = crate::cam::toolpath_gen::test_point_in_poly(q.position.x, q.position.y, &outline);
        assert!(!inside, "feed inside the contour at {:?}", q.position);
        min_d = min_d.min(dist(q.position.x, q.position.y));
        feeds += 1;
    }
    assert!(feeds > 100, "feeds {feeds}");
    assert!(min_d >= r - 0.2, "tool centre {min_d:.3} < R {r}");
    assert!(min_d <= r + 0.3, "profile does not reach the contour: {min_d:.3} (R {r})");
}

/// M70: bores without a fitting drill are planned as helix boring with a
/// milling cutter; their paths pass every check where the cutter reaches.
#[test]
fn m70_gallery_bores_without_drill_get_helix_boring() {
    use crate::cam::operations::OperationKind as K;
    let (doc, mut scene, mut engine, mut cam, _tools) = m55_gallery();
    cam.run_gui_plan_pipeline(&mut engine, &mut scene, doc.bounding_box, true).unwrap();
    let msg = cam.generate_planned_toolpaths_ex(&mut engine, &mut scene, Some(&doc)).unwrap();
    let helix: Vec<_> = engine
        .operations
        .iter()
        .filter(|o| o.kind == K::Drilling && o.helix_bore && !o.bore_floor)
        .collect();
    for o in &helix {
        eprintln!(
            "M70 {} path={} last={:?}",
            o.name,
            o.toolpath_id.is_some(),
            o.strategy_notes.iter().rev().find(|n| n.starts_with("Bahn verworfen") || n.starts_with("Kein Bohrer"))
        );
    }
    eprintln!("M70 {msg}");
    assert!(!helix.is_empty(), "no helix boring planned");
    for o in &helix {
        assert!(o.name.starts_with("Helixbohren"), "{}", o.name);
        assert!(o.tool_id.is_some());
    }
}

/// M72: dogbone reliefs on the closed rectangular pocket 40×30 (F46; F10 is
/// open to −Y and runs over that side since 2026-12-05 — no corners there):
/// the path is accepted, every sharp corner is relieved (a feed reaches each
/// relief centre D), the full part check would refuse the reliefs (they
/// really cut past the CAD corner), the exemption covers exactly the corner
/// disks.
#[test]
fn m72_pocket_dogbones_released_per_operation() {
    use crate::cam::operations::OperationKind as K;
    use crate::cam::toolpath::MotionType;
    let (doc, mut scene, mut engine, mut cam, tools) = m55_gallery();
    let f10 = m55_feature(&engine, "F46");
    engine.run_scoped_plan(&tools, cam.wcs_origin, cam.stock.as_ref(), &[f10], K::PocketMilling);
    for o in engine.operations.iter_mut().filter(|o| o.kind == K::PocketMilling) {
        o.dogbone = true;
    }
    engine.validate_all(&tools, cam.stock.as_ref(), doc.bounding_box.as_ref());
    let msg = cam
        .generate_planned_toolpaths_ex(&mut engine, &mut scene, Some(&doc))
        .unwrap();
    let jobs = engine.toolpath_jobs_ex(&tools, cam.stock.as_ref(), None);
    let mut checked = 0;
    for o in engine.operations.iter().filter(|o| o.kind == K::PocketMilling && o.feature_id == f10) {
        let tid = o
            .toolpath_id
            .unwrap_or_else(|| panic!("{} refused: {msg} · {:?}", o.name, o.strategy_notes));
        // Reliefs belong to the pass on the wall (finish / single); a rough
        // pass runs with allowance and never reaches the corner centre.
        if o.rough_finish == crate::cam::operations::RoughFinish::Rough {
            continue;
        }
        let tp = cam.toolpaths.get(&tid).unwrap();
        let job = jobs.iter().find(|j| j.operation_id == o.id).unwrap();
        let zones = crate::cam::toolpath_gen::dogbone_zones_world(job);
        assert_eq!(zones.len(), 4, "rectangular pocket: 4 corners");
        for &(x, y, _) in &zones {
            assert!(
                tp.points.iter().any(|p| p.motion == MotionType::Feed
                    && (p.position.x - x).hypot(p.position.y - y) < 0.05),
                "{}: corner relief at ({x:.2},{y:.2}) not reached",
                o.name
            );
        }
        let stock = cam.stock.as_ref().unwrap().aabb;
        let full = crate::cam::part_gouge::PartGougeChecker::from_scene(&scene, &stock, 2.0).unwrap();
        let args = (
            job.tool.diameter * 0.5,
            crate::cam::toolpath_gen::cut_approach_for_job(job),
            crate::cam::heightfield::RemovalProfile::from_tool(&job.tool),
            job.tool.flute_length,
        );
        assert!(
            full.check(tp, args.0, args.1, args.2, args.3).is_some(),
            "{}: the reliefs must cut past the CAD corner",
            o.name
        );
        assert!(
            full.without_disks(&zones).check(tp, args.0, args.1, args.2, args.3).is_none(),
            "{}: only the corner disks are exempt",
            o.name
        );
        checked += 1;
    }
    assert!(checked >= 1);
}

/// M74: the B-Rep footprint of the hollow Ø44 boss (bore Ø24) is a full
/// keep-out — facing the flange top never runs onto the boss (was: a too
/// small, zig-zag sampled footprint → a facing row at r≈17 on the boss,
/// refused by the entry guard as a plunge).
#[test]
fn m74_flange_facing_keeps_off_hollow_boss() {
    use crate::cam::operations::OperationKind as K;
    use crate::cam::toolpath::MotionType;
    let p = Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/testdata/bolted_flange.step"));
    let (mut doc, mut scene) = StepImporter::new(OcctKernel::new()).import(p, 0.2).unwrap();
    let mut engine = CamEngine::new();
    engine.run_recognition(&mut doc).unwrap();
    let mut cam = CamSession::new();
    cam.sync_tools_from_library(&mut scene).unwrap();
    cam.set_stock_from_aabb(&mut scene, doc.bounding_box.unwrap(), 2.0).unwrap();
    cam.run_gui_plan_pipeline(&mut engine, &mut scene, doc.bounding_box, true).unwrap();
    let msg = cam.generate_planned_toolpaths_ex(&mut engine, &mut scene, Some(&doc)).unwrap();
    let face = engine
        .operations
        .iter()
        .find(|o| o.kind == K::FaceMilling)
        .expect("facing op");
    let tid = face
        .toolpath_id
        .unwrap_or_else(|| panic!("facing refused: {msg} · {:?}", face.strategy_notes));
    let r = cam.tools.get(&face.tool_id.unwrap()).unwrap().diameter * 0.5;
    let tp = cam.toolpaths.get(&tid).unwrap();
    // Below the hub top (z 26) nothing comes near the hub; above it the
    // roughing layers of the Planfräsen clear the stock standing on it
    // (stock top 28), as Stock-Räumen did before.
    for q in tp.points.iter().filter(|q| q.motion == MotionType::Feed && q.position.z < 26.0 - 1e-6) {
        let rr = q.position.truncate().length();
        assert!(rr >= 22.0 + r - 1e-6, "facing feed at r={rr:.2} on the boss (R {r})");
    }
}

/// M78: adaptive clearing of a planar face treats open holes below the face
/// like stock clearing does — the stock above them is cleared (feeds over the
/// Ø8 bores of the sample plate); a bore inside a boss stays excluded (the
/// boss is a keep-out).
#[test]
fn m78_adaptive_clears_over_open_holes() {
    use crate::cam::operations::OperationKind as K;
    use crate::cam::toolpath::MotionType;
    let p = Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/testdata/Sample Plate.step"));
    let (mut doc, mut scene) = StepImporter::new(OcctKernel::new()).import(p, 0.2).unwrap();
    let mut engine = CamEngine::new();
    engine.run_recognition(&mut doc).unwrap();
    let mut cam = CamSession::new();
    cam.sync_tools_from_library(&mut scene).unwrap();
    cam.set_stock_from_aabb(&mut scene, doc.bounding_box.unwrap(), 2.0).unwrap();
    let f6 = engine.features.iter().find(|f| f.name.contains("F6")).unwrap().id;
    let tools: Vec<_> = cam.tools.values().cloned().collect();
    engine.run_scoped_plan(&tools, cam.wcs_origin, cam.stock.as_ref(), &[f6], K::AdaptiveClearing);
    engine.validate_all(&tools, cam.stock.as_ref(), doc.bounding_box.as_ref());
    let msg = cam.generate_planned_toolpaths_ex(&mut engine, &mut scene, Some(&doc)).unwrap();
    let op = engine.operations.iter().find(|o| o.kind == K::AdaptiveClearing).unwrap();
    let tp = cam
        .toolpaths
        .get(&op.toolpath_id.unwrap_or_else(|| panic!("{msg} · {:?}", op.strategy_notes)))
        .unwrap();
    let over = |name: &str, below: f64| {
        let h = engine.features.iter().find(|f| f.name.contains(name)).unwrap();
        tp.points
            .iter()
            .filter(|q| q.motion == MotionType::Feed
                && q.position.z < below
                && (q.position.truncate() - h.position.truncate()).length() < h.dimensions.primary * 0.5)
            .count()
    };
    assert!(over("F13", f64::INFINITY) > 0 && over("F14", f64::INFINITY) > 0, "stock above the open Ø8 bores is cleared");
    // Only the stock standing on the boss is cleared over its bore, down to
    // the boss top (the part top): never below it.
    let boss_top = doc.bounding_box.unwrap().max.z;
    assert_eq!(over("F17", boss_top - 0.01), 0, "the bore inside the boss stays excluded");
}

/// M80: adaptive clearing with a deep stepdown (6 mm, Ø12): the entry helix
/// goes down in steps the entry guard accepts; the path is valid and cuts the
/// full 6 mm level.
#[test]
fn m80_adaptive_deep_stepdown_stepped_helix() {
    use crate::cam::operations::OperationKind as K;
    use crate::cam::toolpath::MotionType;
    let p = Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/testdata/Sample Plate.step"));
    let (mut doc, mut scene) = StepImporter::new(OcctKernel::new()).import(p, 0.2).unwrap();
    let mut engine = CamEngine::new();
    engine.run_recognition(&mut doc).unwrap();
    let mut cam = CamSession::new();
    cam.sync_tools_from_library(&mut scene).unwrap();
    let bb = doc.bounding_box.unwrap();
    let stock = crate::geometry::bounding_box::Aabb {
        min: bb.min - glam::dvec3(2.0, 2.0, 2.0),
        max: bb.max + glam::dvec3(2.0, 2.0, 10.0),
    };
    cam.set_stock_from_aabb(&mut scene, stock, 0.0).unwrap();
    let f6 = engine.features.iter().find(|f| f.name.contains("F6")).unwrap().id;
    let tools: Vec<_> = cam.tools.values().cloned().collect();
    engine.run_scoped_plan(&tools, cam.wcs_origin, cam.stock.as_ref(), &[f6], K::AdaptiveClearing);
    for o in engine.operations.iter_mut().filter(|o| o.kind == K::AdaptiveClearing) {
        o.stepdown = 6.0;
    }
    engine.validate_all(&tools, cam.stock.as_ref(), doc.bounding_box.as_ref());
    let msg = cam.generate_planned_toolpaths_ex(&mut engine, &mut scene, Some(&doc)).unwrap();
    let op = engine.operations.iter().find(|o| o.kind == K::AdaptiveClearing).unwrap();
    let tid = op
        .toolpath_id
        .unwrap_or_else(|| panic!("deep adaptive refused: {msg} · {:?}", op.strategy_notes));
    let tp = cam.toolpaths.get(&tid).unwrap();
    // Two levels below the 10 mm overhang: z 30 (stock top 32? → part top 22+…)
    let mut zs: Vec<i64> = tp
        .points
        .iter()
        .filter(|q| q.motion == MotionType::Feed && q.role != crate::cam::toolpath::MoveRole::Plunge)
        .map(|q| (q.position.z * 100.0).round() as i64)
        .collect();
    zs.sort();
    zs.dedup();
    assert!(zs.len() >= 2, "cutting levels {zs:?}");
    let span = (zs[zs.len() - 1] - zs[0]) as f64 / 100.0;
    assert!(span >= 5.9, "a full 6 mm level is cut (levels {zs:?})");
}


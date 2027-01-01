//! Survey (not a regression test): every STEP part of the repo recognised in
//! its own pose and upside down (180° about X, part on Z 0); every feature
//! matched to its counterpart, differences listed. Never fails.
//! Run: cargo test --release pose_survey -- --ignored --nocapture

use crate::app::state::AppState;
use crate::cad::kernel::OcctKernel;
use crate::cad::step_importer::StepImporter;
use crate::cam::feature::{CamFeature, FeatureKind, HoleKind};
use crate::geometry::bounding_box::Aabb;
use glam::{DMat4, DVec2, DVec3};
use std::path::{Path, PathBuf};

const TOL: f64 = 0.05;

fn parts() -> Vec<PathBuf> {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata");
    let mut out = Vec::new();
    for dir in ["", "phase7_1", "phase8", "nist"] {
        let Ok(rd) = std::fs::read_dir(root.join(dir)) else { continue };
        let mut v: Vec<_> = rd
            .flatten()
            .map(|e| e.path())
            .filter(|p| matches!(p.extension().and_then(|e| e.to_str()), Some("step" | "stp")))
            .collect();
        v.sort();
        out.extend(v);
    }
    out
}

pub(super) fn load(path: &Path, pose: Option<DMat4>) -> Result<AppState, String> {
    load_with(path, pose, |_| {})
}

/// [`load`] with the state prepared before the import (machine data the
/// recognition depends on, e.g. a rotary axis).
fn load_with(path: &Path, pose: Option<DMat4>, prep: impl FnOnce(&mut AppState)) -> Result<AppState, String> {
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import_posed(path, 0.2, pose).map_err(|e| e.to_string())?;
    let mut s = AppState::new();
    s.cam.tool_library = crate::cam::tool_library::ToolLibrary::default();
    prep(&mut s);
    s.last_path = Some(path.to_path_buf());
    s.apply_import(doc, scene, pose);
    Ok(s)
}

fn map_bb(bb: Aabb, m: DMat4) -> Aabb {
    let a = m.transform_point3(bb.min);
    let b = m.transform_point3(bb.max);
    Aabb { min: a.min(b), max: a.max(b) }
}

fn bb_close(a: Aabb, b: Aabb) -> bool {
    (a.min - b.min).abs().max_element() < TOL && (a.max - b.max).abs().max_element() < TOL
}

fn label(f: &CamFeature) -> String {
    format!("{:?} „{}“", f.kind, f.name)
}

/// Differences of one matched pair (expected = mapped original).
fn compare(o: &CamFeature, n: &CamFeature, rot: DMat4) -> Vec<String> {
    let mut d = Vec::new();
    if o.kind != n.kind {
        d.push(format!("Art {:?} → {:?}", o.kind, n.kind));
    }
    for (what, a, b) in [
        ("Ø/Maß1", o.dimensions.primary, n.dimensions.primary),
        ("Maß2", o.dimensions.secondary, n.dimensions.secondary),
        ("Tiefe", o.dimensions.depth, n.dimensions.depth),
    ] {
        if (a - b).abs() > TOL {
            d.push(format!("{what} {a:.2} → {b:.2}"));
        }
    }
    if o.kind == FeatureKind::Hole && o.hole_kind != n.hole_kind {
        d.push(format!("{:?} → {:?}", o.hole_kind, n.hole_kind));
    }
    let want = rot.transform_vector3(o.orientation).normalize_or_zero();
    let got = n.orientation.normalize_or_zero();
    let dot = want.dot(got);
    let blind = n.kind == FeatureKind::Hole && n.hole_kind == HoleKind::Blind;
    if dot.abs() < 0.999 || (blind && dot < 0.999) {
        d.push(format!("Achse erwartet {want:.2?}, ist {got:.2?}"));
    }
    d
}

fn survey_part(path: &Path) -> Result<Vec<String>, String> {
    let a = load(path, None)?;
    let model = a.model_object_ids();
    let bb = crate::cam::CamSession::union_cad_aabb(&a.scene, &model).ok_or("kein Modell")?;
    // Upside down: 180° about X, the old top on Z 0 (Z after the turn = zmax − z).
    let rot = DMat4::from_rotation_x(std::f64::consts::PI);
    let pose = DMat4::from_translation(DVec3::new(0.0, 0.0, bb.max.z)) * rot;
    let b = load(path, Some(pose))?;
    // World A → file → world B (placement moves XY only).
    let wa = a.cam_engine.workpiece_xy;
    let wb = b.cam_engine.workpiece_xy;
    let a_to_b = DMat4::from_translation(DVec3::new(wb.x, wb.y, 0.0)) * pose * DMat4::from_translation(DVec3::new(-wa.x, -wa.y, 0.0));
    let feats = |s: &AppState| -> Vec<CamFeature> {
        s.cam_engine.features.iter().filter(|f| f.kind != FeatureKind::PlanarFace).cloned().collect()
    };
    let (fa, fb) = (feats(&a), feats(&b));
    let planar = |s: &AppState| s.cam_engine.features.iter().filter(|f| f.kind == FeatureKind::PlanarFace).count();
    let mut out = Vec::new();
    let mut used = vec![false; fb.len()];
    for o in &fa {
        let want = o.bounds.map(|bb| map_bb(bb, a_to_b));
        let pos = a_to_b.transform_point3(o.position);
        let hit = fb.iter().enumerate().find(|(i, n)| {
            !used[*i]
                && match (want, n.bounds) {
                    (Some(w), Some(nb)) => bb_close(w, nb),
                    _ => (pos - n.position).length() < TOL,
                }
        });
        match hit {
            Some((i, n)) => {
                used[i] = true;
                let d = compare(o, n, rot);
                if !d.is_empty() {
                    out.push(format!("  ≠ {}: {}", label(o), d.join("; ")));
                }
            }
            None => out.push(format!("  − fehlt kopfüber: {}", label(o))),
        }
    }
    for (i, n) in fb.iter().enumerate() {
        if !used[i] {
            out.push(format!("  + nur kopfüber: {}", label(n)));
        }
    }
    out.insert(0, format!("  Features {} / {} · Planflächen {} / {}", fa.len(), fb.len(), planar(&a), planar(&b)));
    Ok(out)
}

#[test]
#[ignore = "survey, run on request"]
fn pose_survey_upside_down() {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata");
    let mut text = String::new();
    for p in parts() {
        let name = p.strip_prefix(&root).unwrap_or(&p).display().to_string();
        text.push_str(&format!("== {name}\n"));
        match survey_part(&p) {
            Ok(lines) => {
                for l in lines {
                    text.push_str(&l);
                    text.push('\n');
                }
            }
            Err(e) => text.push_str(&format!("  Fehler: {e}\n")),
        }
    }
    eprintln!("{text}");
    if let Ok(out) = std::env::var("POSE_SURVEY_OUT") {
        let _ = std::fs::write(out, &text);
    }
}

/// Upside down (accepted 2026-12-03, „Weg 2“): a round outer contour stays a
/// contour, an outer cone no Senkung, a rim chamfer towards the table no
/// Senkung, an oblique blind hole points out of its mouth in both poses.
#[test]
fn upside_down_keeps_contours_cones_rims_and_oblique_axes() {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata");
    let flipped = |rel: &str| -> AppState {
        let p = root.join(rel);
        let a = load(&p, None).unwrap();
        let bb = crate::cam::CamSession::union_cad_aabb(&a.scene, &a.model_object_ids()).unwrap();
        let pose = DMat4::from_translation(DVec3::new(0.0, 0.0, bb.max.z)) * DMat4::from_rotation_x(std::f64::consts::PI);
        load(&p, Some(pose)).unwrap()
    };
    let names = |s: &AppState| s.cam_engine.features.iter().map(|f| f.name.clone()).collect::<Vec<_>>();
    for rel in ["phase8/plan_circle.step", "bolted_flange.step"] {
        let s = flipped(rel);
        let n = names(&s);
        assert!(!n.iter().any(|x| x.starts_with("Rundtasche")), "{rel}: {n:?}");
        assert!(s.cam_engine.features.iter().any(|f| f.is_outer_part_contour()), "{rel}: {n:?}");
    }
    for rel in ["phase7_1/outer_cone.step", "phase7_1/lobe_chamfer.step"] {
        let n = names(&flipped(rel));
        assert!(!n.iter().any(|x| x.contains("Senkung")), "{rel}: {n:?}");
    }
    // CTC 04: the 30 bore-rim chamfers (Ø20 on Ø14 bores) no Senkung. (Its
    // threaded blind holes read „Senkung Øx/Øx“ in both poses — a separate
    // finding, not a pose one.)
    let n = names(&flipped("nist/nist_ctc_04_asme1_ap242-e1.stp"));
    assert!(!n.iter().any(|x| x.starts_with("Senkung Ø20.0/Ø14.0")), "{n:?}");
    let lobe = flipped("phase7_1/lobe_chamfer.step");
    for d in [20.0, 16.0] {
        assert!(
            lobe.cam_engine.features.iter().any(|f| f.kind == FeatureKind::Hole && (f.dimensions.primary - d).abs() < 0.05),
            "Ø{d}: {:?}",
            names(&lobe)
        );
    }
    let stc = survey_part(&root.join("nist/nist_stc_10_asme1_ap242-e2.stp")).unwrap();
    assert!(!stc.iter().any(|l| l.contains("Ø2.000 Sackloch") && l.contains("Achse")), "{stc:#?}");
}

/// NIST CTC 04: the drilled blind holes (bores and 118° points stored as
/// half shells) are blind holes with their point, pointing out of the mouth —
/// not „Senkung Øx/Øx“ (accepted 2026-12-03).
#[test]
fn ctc04_split_drilled_holes_are_blind_holes() {
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/nist/nist_ctc_04_asme1_ap242-e1.stp");
    let s = load(&p, None).unwrap();
    let doc = s.document.as_ref().unwrap();
    let names: Vec<_> = s.cam_engine.features.iter().map(|f| f.name.clone()).collect();
    assert!(!names.iter().any(|n| n.contains("Senkung")), "{names:?}");
    let pointed: Vec<_> = s.cam_engine.features.iter().filter(|f| f.name.contains("Spitze 118°")).collect();
    assert_eq!(pointed.len(), 22, "{names:?}");
    for h in pointed {
        assert_eq!(h.hole_kind, HoleKind::Blind, "{}", h.name);
        let apex = h
            .face_ids
            .iter()
            .filter_map(|id| doc.bodies.iter().flat_map(|b| b.faces.iter()).find(|f| f.id == *id))
            .find_map(|f| f.cone_apex)
            .expect("point cone owned");
        // CAD faces stay in file coordinates; the features moved onto the table.
        let apex = apex + s.cam_engine.workpiece_xy.extend(s.cam_engine.workpiece_z);
        // The mouth lies away from the point.
        assert!(h.orientation.dot(h.position - apex) > 0.0, "{}: axis {:?} pos {:?} apex {:?}", h.name, h.orientation, h.position, apex);
    }
}

/// tilt_15 / tilt_30 (plate 100 × 70 × 25, slanted top): the outer contour
/// runs along the vertical walls — their footprint, depth 25, axis +Z — and
/// gets a path (accepted 2026-12-03; spindle fixed to +Z).
#[test]
fn slanted_top_outer_contour_follows_the_vertical_walls() {
    // The full bottom 100 × 70 is the walls' footprint (tilt_30: the slant
    // ends at the bottom edge).
    for (name, width) in [("tilt_15.step", 70.0), ("tilt_30.step", 70.0)] {
        let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/phase8").join(name);
        let mut s = load(&p, None).unwrap();
        let outer = s.cam_engine.features.iter().find(|f| f.is_outer_part_contour()).unwrap_or_else(|| panic!("{name}: no outer contour"));
        assert!(
            (outer.dimensions.primary - 100.0).abs() < 0.05 && (outer.dimensions.secondary - width).abs() < 0.1,
            "{name}: {}",
            outer.name
        );
        assert!((outer.dimensions.depth - 25.0).abs() < 0.05, "{name}: depth {}", outer.dimensions.depth);
        assert!(outer.orientation.z > 0.999999, "{name}: axis {:?}", outer.orientation);
        let id = outer.id;
        crate::app::commands::create_stock_from_spec(&mut s).unwrap();
        for cmd in ["plan.auto", "plan.toolpaths"] {
            let mut d = NoDialogs;
            let mut ctx = crate::app::commands::CommandCtx::new(&mut d, false);
            crate::app::commands::run(cmd, &mut s, &mut ctx);
        }
        let op = s.cam_engine.operations.iter().find(|o| o.feature_id == id).unwrap_or_else(|| {
            panic!("{name}: no contour op; findings {:?}", s.cam_engine.machine_findings.iter().map(|f| f.reason.clone()).collect::<Vec<_>>())
        });
        assert!(op.toolpath_id.is_some(), "{name}: {:?}", op.strategy_notes);
    }
}

/// Dialogs of a headless run: nothing picked, every question answered yes.
pub(super) struct NoDialogs;
impl crate::app::commands::FileDialogs for NoDialogs {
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

/// fig8 (testdata/fig8.step, 85 × 196 × 20, bores Ø30 / Ø60, all top
/// edges 1 × 45°): what today's fixes hold on the real part (accepted
/// 2026-12-03) — spindle +Z (top face plannable), no Senkung, the chamfers
/// as Fasen, the outer contour, and the same holes upside down.
#[test]
fn fig8_recognition_and_plan() {
    use crate::cam::operations::OperationKind as K;
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/fig8.step");
    let mut s = load(&p, None).unwrap();
    let bb = crate::cam::CamSession::union_cad_aabb(&s.scene, &s.model_object_ids()).unwrap();
    let names: Vec<_> = s.cam_engine.features.iter().map(|f| f.name.clone()).collect();
    assert!(!names.iter().any(|n| n.contains("Senkung")), "{names:?}");

    // Two through bores Ø30 / Ø60, axis +Z, inside the part.
    let holes: Vec<_> = s.cam_engine.features.iter().filter(|f| f.kind == FeatureKind::Hole).collect();
    let mut ds: Vec<f64> = holes.iter().map(|h| h.dimensions.primary).collect();
    ds.sort_by(f64::total_cmp);
    assert!(ds.len() == 2 && (ds[0] - 30.0).abs() < 0.05 && (ds[1] - 60.0).abs() < 0.05, "{names:?}");
    for h in &holes {
        assert_eq!(h.hole_kind, HoleKind::Through, "{}", h.name);
        assert!(h.orientation.z > 0.999999, "{}: {:?}", h.name, h.orientation);
        assert!(h.position.z > bb.min.z - 1e-3 && h.position.z < bb.max.z + 1e-3, "{}: {:?}", h.name, h.position);
    }

    // Outer contour along the walls: 196 × 85, depth 20, axis +Z.
    let outer = s.cam_engine.features.iter().find(|f| f.is_outer_part_contour()).expect("outer contour");
    // Its carrier's inner wires are the bores — openings, no islands: plain name.
    assert_eq!(outer.name, "Außenkontur 196×85");
    assert!(
        (outer.dimensions.primary - 196.0).abs() < 0.1 && (outer.dimensions.secondary - 85.0).abs() < 0.1,
        "{}",
        outer.name
    );
    assert!((outer.dimensions.depth - 20.0).abs() < 0.05 && outer.orientation.z > 0.999999, "{} {:?}", outer.dimensions.depth, outer.orientation);

    // Three closed 1 × 45° chamfers on the top: outline and both bore rims.
    let ch: Vec<_> = s.cam_engine.features.iter().filter(|f| f.kind == FeatureKind::Chamfer).collect();
    assert_eq!(ch.len(), 3, "{names:?}");
    for c in &ch {
        let g = c.chamfer.expect("chamfer geometry");
        assert!(!g.open && g.model_width.is_some_and(|w| (w - 1.0).abs() < 0.02), "{}: {g:?}", c.name);
        assert!((c.position.z - bb.max.z).abs() < 0.05, "{}: {:?}", c.name, c.position);
    }
    for h in &holes {
        assert!(
            ch.iter().any(|c| (c.position.x - h.position.x).hypot(c.position.y - h.position.y) < 1.0),
            "no rim chamfer at {}",
            h.name
        );
    }

    // Auto plan with a 90° chamfer mill: every op has a path; the top face is
    // planned (no finding), the bottom is a finding „Unterseite“.
    let t: crate::cam::tool_library::LibraryTool = serde_json::from_value(serde_json::json!({
        "number": 83, "name": "Fasenfräser D6 90°", "kind": "chamfer_mill", "diameter": 6.0,
        "flutes": 3, "flute_length": 6.0, "overall_length": 50.0, "tip_angle_deg": 90.0
    }))
    .unwrap();
    s.cam.tool_library.tools.push(t);
    s.cam.sync_tools_from_library(&mut s.scene).unwrap();
    crate::app::commands::create_stock_from_spec(&mut s).unwrap();
    for cmd in ["plan.auto", "plan.toolpaths"] {
        let mut d = NoDialogs;
        let mut ctx = crate::app::commands::CommandCtx::new(&mut d, false);
        crate::app::commands::run(cmd, &mut s, &mut ctx);
    }
    let ops: Vec<_> = s.cam_engine.operations.iter().map(|o| (o.kind, o.name.clone(), o.toolpath_id.is_some())).collect();
    let findings: Vec<_> = s.cam_engine.machine_findings.iter().map(|m| format!("{} — {}", m.feature_name, m.reason)).collect();
    for kind in [K::FaceMilling, K::Drilling, K::ContourMilling, K::Chamfering] {
        assert!(ops.iter().any(|o| o.0 == kind), "{kind:?} missing: {ops:?} {findings:?}");
    }
    assert_eq!(ops.iter().filter(|o| o.0 == K::Drilling).count(), 2, "{ops:?}");
    assert_eq!(ops.iter().filter(|o| o.0 == K::Chamfering).count(), 3, "{ops:?}");
    assert!(ops.iter().all(|o| o.2), "ops without path: {ops:?} findings {findings:?}");
    let top = s
        .cam_engine
        .features
        .iter()
        .filter(|f| f.kind == FeatureKind::PlanarFace && f.orientation.z > 0.999)
        .max_by(|a, b| a.position.z.total_cmp(&b.position.z))
        .expect("top face");
    assert!(!findings.iter().any(|f| f.starts_with(&top.name)), "top face {}: {findings:?}", top.name);
    assert!(findings.iter().any(|f| f.contains("Unterseite")), "{findings:?}");
    // The straight walls of the outline are cut by the contour: no finding.
    assert!(!findings.iter().any(|f| f.contains("Seitenfläche")), "{findings:?}");

    // Upside down: both bores again, no Senkung, the outer contour stays.
    let pose = DMat4::from_translation(DVec3::new(0.0, 0.0, bb.max.z)) * DMat4::from_rotation_x(std::f64::consts::PI);
    let u = load(&p, Some(pose)).unwrap();
    let un: Vec<_> = u.cam_engine.features.iter().map(|f| f.name.clone()).collect();
    assert!(!un.iter().any(|n| n.contains("Senkung")), "{un:?}");
    let mut ud: Vec<f64> = u.cam_engine.features.iter().filter(|f| f.kind == FeatureKind::Hole).map(|f| f.dimensions.primary).collect();
    ud.sort_by(f64::total_cmp);
    assert!(ud.len() == 2 && (ud[0] - 30.0).abs() < 0.05 && (ud[1] - 60.0).abs() < 0.05, "{un:?}");
    assert!(u.cam_engine.features.iter().any(|f| f.is_outer_part_contour()), "{un:?}");
}

/// Upside down (accepted 2026-12-03): the ceiling of a cavity open downward
/// is neither a pocket floor nor an inner contour; a through opening is
/// found in both poses, worked from +Z.
#[test]
fn upside_down_ceilings_are_no_pockets_or_contours() {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata");
    let flipped = |rel: &str| -> AppState {
        let p = root.join(rel);
        let a = load(&p, None).unwrap();
        let bb = crate::cam::CamSession::union_cad_aabb(&a.scene, &a.model_object_ids()).unwrap();
        let pose = DMat4::from_translation(DVec3::new(0.0, 0.0, bb.max.z)) * DMat4::from_rotation_x(std::f64::consts::PI);
        load(&p, Some(pose)).unwrap()
    };
    let names = |s: &AppState| s.cam_engine.features.iter().map(|f| f.name.clone()).collect::<Vec<_>>();
    // Gallery edge pocket / combined pocket: their ceilings no inner contour.
    for rel in ["feature_gallery.step", "phase8/combined.step"] {
        let s = flipped(rel);
        let n = names(&s);
        assert!(!n.iter().any(|x| x.starts_with("Innenkontur")), "{rel}: {n:?}");
    }
    // Deep pockets with a thin floor: no pocket from the ceiling.
    for rel in ["tasche_1.step", "tasche_2.step", "phase8/pocket_island.step"] {
        let s = flipped(rel);
        let shallow: Vec<_> = s
            .cam_engine
            .features
            .iter()
            .filter(|f| f.kind == FeatureKind::Pocket && f.orientation.z < 0.999)
            .map(|f| f.name.clone())
            .collect();
        assert!(shallow.is_empty(), "{rel}: pockets not worked from +Z: {shallow:?}");
        let n = names(&s);
        assert!(!n.iter().any(|x| x.starts_with("Tasche 96.0×46.0×2.0") || x.starts_with("Tasche 56.0×40.0×14.0")), "{rel}: {n:?}");
    }
    // tasche.step: the through opening in both poses, depth 50, axis +Z.
    let p = root.join("tasche.step");
    for s in [load(&p, None).unwrap(), flipped("tasche.step")] {
        let n = names(&s);
        let d = s
            .cam_engine
            .features
            .iter()
            .find(|f| f.name.starts_with("Durchbruch"))
            .unwrap_or_else(|| panic!("no Durchbruch: {n:?}"));
        assert!((d.dimensions.depth - 50.0).abs() < 0.1 && d.orientation.z > 0.999, "{} depth {} axis {:?}", d.name, d.dimensions.depth, d.orientation);
    }
}

/// NIST STC 10 stands upright (thin in Y): seen from +Z it yields no
/// „Tasche (offen)“ across the material and no outer contour of ~0 depth
/// (accepted 2026-12-04).
#[test]
fn upright_part_has_no_false_open_pocket_or_flat_contour() {
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/nist/nist_stc_10_asme1_ap242-e2.stp");
    let s = load(&p, None).unwrap();
    let n: Vec<_> = s.cam_engine.features.iter().map(|f| (f.name.clone(), f.dimensions.depth)).collect();
    assert!(!n.iter().any(|(x, _)| x.starts_with("Tasche (offen)")), "{n:?}");
    for f in s.cam_engine.features.iter().filter(|f| f.is_outer_part_contour()) {
        assert!(f.dimensions.depth >= 1.0, "{}: depth {}", f.name, f.dimensions.depth);
    }
}

/// Inner contours come only from faces recessed below the carrier (not from a
/// rim or island top above a large floor); a recess floor's depth is the height
/// of the walls rising from it (accepted 2026-12-04).
#[test]
fn inner_contour_only_below_carrier_with_wall_depth() {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata");
    for rel in ["tasche.step", "tasche_1.step", "tasche_2.step"] {
        let s = load(&root.join(rel), None).unwrap();
        let n: Vec<_> = s.cam_engine.features.iter().map(|f| f.name.clone()).collect();
        assert!(!n.iter().any(|x| x.starts_with("Innenkontur")), "{rel}: {n:?}");
    }
    // tasche_2: the floor of the 96×46 pocket lies 48 mm below the rim.
    let s = load(&root.join("tasche_2.step"), None).unwrap();
    let doc = s.document.as_ref().unwrap();
    let body = &doc.bodies[0];
    let g = crate::cam::feature_recognition::graph::build_face_graph(body);
    let floor = body
        .faces
        .iter()
        .filter(|f| f.surface_kind.is_planar() && f.normal.z > 0.99)
        .min_by(|a, b| a.center.z.total_cmp(&b.center.z))
        .unwrap();
    let d = crate::cam::feature_recognition::graph::rising_wall_height(floor, body, &g).unwrap();
    assert!((d - 48.0).abs() < 0.05, "floor z {} depth {d}", floor.center.z);
}

/// Inner contour seen by the contour recogniser itself (the analyzer drops it
/// when a pocket owns the floor): its depth from the rising walls equals the
/// pocket depth of the same floor (accepted 2026-12-04). Needs the corrected
/// inner wire count (a top with one opening reported 0 before).
#[test]
fn inner_contour_depth_matches_pocket_of_same_floor() {
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/phase8/pocket_island.step");
    let mut s = load(&p, None).unwrap();
    let names: Vec<_> = s.cam_engine.features.iter().map(|f| f.name.clone()).collect();
    assert!(!names.iter().any(|x| x.starts_with("Innenkontur")), "pocket owns its floor: {names:?}");
    let pocket = s.cam_engine.features.iter().find(|f| f.kind == FeatureKind::Pocket).cloned().expect("pocket");
    let mut doc = s.document.take().unwrap();
    let mut ids = crate::scene::object_id::IdGenerator::new();
    let contours = crate::cam::feature_recognition::contours::recognize_contours(&mut doc, &mut ids).unwrap();
    let inner = contours.iter().find(|c| c.name.starts_with("Innenkontur")).expect("inner contour below the top");
    assert!(pocket.face_ids.contains(&inner.face_ids[0]), "{} faces {:?} vs pocket {:?}", inner.name, inner.face_ids, pocket.face_ids);
    assert!((pocket.dimensions.depth - 10.0).abs() < 0.05, "pocket depth {}", pocket.dimensions.depth);
    assert!(
        (inner.dimensions.depth - pocket.dimensions.depth).abs() < 0.05,
        "inner {} vs pocket {}",
        inner.dimensions.depth,
        pocket.dimensions.depth
    );
}


/// Auto plan of `path` (default library + `extra` tools, stock from spec,
/// paths computed); returns the state.
pub(super) fn plan_with(path: &Path, extra: &[serde_json::Value]) -> AppState {
    let mut s = load(path, None).unwrap();
    for t in extra {
        let t: crate::cam::tool_library::LibraryTool = serde_json::from_value(t.clone()).unwrap();
        s.cam.tool_library.tools.push(t);
    }
    s.cam.sync_tools_from_library(&mut s.scene).unwrap();
    crate::app::commands::create_stock_from_spec(&mut s).unwrap();
    for cmd in ["plan.auto", "plan.toolpaths"] {
        let mut d = NoDialogs;
        let mut ctx = crate::app::commands::CommandCtx::new(&mut d, false);
        crate::app::commands::run(cmd, &mut s, &mut ctx);
    }
    s
}

/// The 48 mm deep pocket of tasche_1 (accepted 2026-12-04); the 2 mm
/// allowance above it goes with the facing before (2026-12-25), so 48 mm of
/// flute are needed, not 50: no default tool has them (Ø12: 42 mm) — the pocket operation says so first, with a blocking finding;
/// with a Ø10 of 55 mm flute in the library the planner takes it and the
/// pocket gets a path.
#[test]
fn deep_pocket_needs_flute_or_neck_length() {
    use crate::cam::operations::OperationKind as K;
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/tasche_1.step");
    let deep = |s: &AppState| {
        let f = s
            .cam_engine
            .features
            .iter()
            .filter(|f| f.kind == FeatureKind::Pocket)
            .max_by(|a, b| a.dimensions.depth.total_cmp(&b.dimensions.depth))
            .expect("pocket")
            .clone();
        let ops: Vec<_> = s.cam_engine.operations.iter().filter(|o| o.feature_id == f.id && o.kind == K::PocketMilling).cloned().collect();
        (f, ops)
    };

    let s = plan_with(&p, &[]);
    let (f, ops) = deep(&s);
    assert!(f.dimensions.depth > 47.0, "{} {}", f.name, f.dimensions.depth);
    assert!(!ops.is_empty(), "no pocket op");
    for o in &ops {
        let n = &o.strategy_notes[0];
        assert!(n.starts_with("Kein Werkzeug mit Schneiden-/Halslänge ≥ 48.0 mm") && n.contains("42.0 mm"), "{:?}", o.strategy_notes);
    }
    let fnd: Vec<_> = s.cam_engine.machine_findings.iter().filter(|m| m.feature_id == f.id).collect();
    assert!(fnd.iter().any(|m| m.blocked && m.reason.contains("≥ 48.0 mm")), "{:?}", fnd.iter().map(|m| &m.reason).collect::<Vec<_>>());

    let long = serde_json::json!({
        "number": 77, "name": "Schaftfräser D10 lang", "kind": "end_mill", "diameter": 10.0,
        "flutes": 3, "flute_length": 55.0, "overall_length": 90.0
    });
    let s = plan_with(&p, &[long]);
    let (f, ops) = deep(&s);
    let t77 = s.cam.tools.values().find(|t| t.name == "Schaftfräser D10 lang").expect("tool").id;
    assert!(!ops.is_empty() && ops.iter().all(|o| o.tool_id == Some(t77)), "{:?}", ops.iter().map(|o| (o.tool_id, &o.strategy_notes)).collect::<Vec<_>>());
    assert!(ops.iter().all(|o| !o.strategy_notes.iter().any(|n| n.starts_with("Kein Werkzeug mit"))));
    assert!(!s.cam_engine.machine_findings.iter().any(|m| m.feature_id == f.id && m.reason.contains("Schneiden-/Halslänge")));
    // The islands (10 mm high) block only the layers below their top: no
    // ring fragment above them, no plunge — the pocket gets a path.
    for o in &ops {
        assert!(!o.strategy_notes.iter().any(|n| n.contains("Schaft ↔ Rohteil")), "{:?}", o.strategy_notes);
        assert!(o.toolpath_id.is_some(), "{:?}", o.strategy_notes);
    }
}

/// NIST ctc_04's 80 mm pocket is open downward as the part comes: material
/// lies over its floor, so it is none; upside down it is one.
#[test]
fn a_pocket_open_downward_is_one_only_upside_down() {
    let file = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/nist/nist_ctc_04_asme1_ap242-e1.stp");
    let deep = |pose: Option<DMat4>| {
        let s = load(&file, pose).unwrap();
        s.cam_engine.features.iter().filter(|f| f.kind == FeatureKind::Pocket && f.dimensions.depth > 79.0).count()
    };
    assert_eq!(deep(None), 0);
    assert_eq!(deep(Some(DMat4::from_rotation_x(std::f64::consts::PI))), 1);
}

/// A blocked pocket names its concrete cause (accepted
/// 2026-12-04): tasche_1's 48 mm pocket — no tool long enough; a released
/// pocket (pocket_island) is not blocked.
#[test]
fn blocked_pocket_status_names_the_cause() {
    use crate::app::op_status::{OpStatus, op_status};
    use crate::cam::operations::OperationKind as K;
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata");
    let s = plan_with(&root.join("tasche_1.step"), &[]);
    let deep = s
        .cam_engine
        .operations
        .iter()
        .filter(|o| o.kind == K::PocketMilling)
        .find(|o| s.cam_engine.features.iter().any(|f| f.id == o.feature_id && f.dimensions.depth > 47.0))
        .expect("48 mm pocket op");
    match op_status(&s.cam, deep) {
        OpStatus::Blocked(r) => assert!(r.starts_with("Kein Werkzeug mit Schneiden-/Halslänge ≥ 48.0 mm"), "{r}"),
        st => panic!("{st:?}"),
    }

    let s = plan_with(&root.join("phase8/pocket_island.step"), &[]);
    let op = s.cam_engine.operations.iter().find(|o| o.kind == K::PocketMilling).expect("pocket op");
    // Released (its own limits, e.g. a full-slot note, stay as they are).
    assert_eq!(s.cam.pocket_export_gate(op.toolpath_id.expect("path")), Some(true));
    assert!(!matches!(op_status(&s.cam, op), OpStatus::Blocked(_)), "{:?}", op.strategy_notes);
}

/// Pocket islands by their footprint (W1.3, accepted 2026-12-04): tasche_1's
/// step face F17 (Ø17 rim around the Ø11 bore, top z 12) is kept out by its
/// outline grown by tool radius + margin, not by a circle — no feed below its
/// top comes closer, and the contour pass runs along it.
#[test]
fn pocket_island_keepout_follows_the_footprint() {
    use crate::cam::operations::OperationKind as K;
    use crate::cam::toolpath::MotionType;
    use crate::cam::toolpath_gen::poly_offset::dist_point_to_poly_boundary;
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/tasche_1.step");
    let long = serde_json::json!({
        "number": 77, "name": "Schaftfräser D10 lang", "kind": "end_mill", "diameter": 10.0,
        "flutes": 3, "flute_length": 55.0, "overall_length": 90.0
    });
    let s = plan_with(&p, &[long]);
    let step = s
        .cam_engine
        .features
        .iter()
        .find(|f| f.kind == FeatureKind::PlanarFace && (f.position.z - 12.0).abs() < 0.01)
        .expect("step face at z 12");
    let outline: Vec<(f64, f64)> = step.boundary_polyline.iter().map(|q| (q.x, q.y)).collect();
    assert!(outline.len() >= 4, "{}", step.name);
    let inside = |x: f64, y: f64| crate::cam::toolpath_gen::region::point_in_poly(x, y, &outline);
    let op = s
        .cam_engine
        .operations
        .iter()
        .filter(|o| o.kind == K::PocketMilling)
        .max_by(|a, b| a.depth.total_cmp(&b.depth))
        .expect("pocket op");
    let tp = s.cam.toolpaths.get(&op.toolpath_id.expect("pocket path")).expect("toolpath");
    // The pocket's obstacle set keeps F17 by its footprint polygon.
    let pocket = s.cam_engine.features.iter().find(|f| f.id == op.feature_id).expect("pocket");
    let set = crate::cam::validation::facing_obstacle_set_ex(pocket, DVec3::Z, &s.cam_engine.features, 10.0, None);
    let (_, polys) = set.path_keepouts();
    assert!(polys.iter().any(|p| p.name.contains(&step.name)), "{:?}", polys.iter().map(|p| &p.name).collect::<Vec<_>>());
    // Tool radius off the footprint (2026-12-18: no fixed margin, the
    // island is finished to size like the wall).
    let keep = 5.0;
    let mut near = 0;
    for q in tp.points.iter().filter(|q| q.motion == MotionType::Feed && q.position.z < 12.0 - 1e-3) {
        let (x, y) = (q.position.x, q.position.y);
        let d = if inside(x, y) { -dist_point_to_poly_boundary(x, y, &outline) } else { dist_point_to_poly_boundary(x, y, &outline) };
        assert!(d >= keep - 0.05, "feed {:?} {d:.2} mm from {} (≥ {keep:.2})", q.position, step.name);
        near += usize::from(d < keep + 0.5);
    }
    // The contour pass runs along the grown outline.
    assert!(near > 0, "no feed along the island outline");
}

/// Pocket spiral inside out (accepted 2026-12-04): the full slot of the
/// gallery's spiral pockets shrinks from the first ring of every layer to the
/// innermost ring (before: Rundtasche Ø32 454 mm, Tasche 40×30 846 mm); the
/// paths stay released.
#[test]
fn pocket_spiral_inside_out_shortens_the_full_slot() {
    use crate::cam::operations::OperationKind as K;
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/feature_gallery.step");
    let s = plan_with(&p, &[]);
    for (name, before) in [("Rundtasche Ø32.0", 454.0), ("Tasche 40.0×30.0", 846.0)] {
        let op = s
            .cam_engine
            .operations
            .iter()
            .find(|o| o.kind == K::PocketMilling && o.name.contains(name))
            .unwrap_or_else(|| panic!("{name}"));
        let tid = op.toolpath_id.unwrap_or_else(|| panic!("{name}: no path {:?}", op.strategy_notes));
        assert_eq!(s.cam.pocket_export_gate(tid), Some(true), "{name}: {:?}", op.strategy_notes);
        let r = s.cam.engagement_reports.get(&op.id).expect("engagement report");
        assert!(r.slot_len < 0.5 * before, "{name}: full slot {:.0} mm (before {before:.0})", r.slot_len);
    }
}

/// No feature of any test part carries „(Inseln)“ (accepted 2026-12-04: the
/// carrier's inner wires are openings, not islands).
#[test]
fn no_outer_contour_named_islands() {
    for p in parts() {
        let Ok((mut doc, _)) = StepImporter::new(OcctKernel::new()).import_posed(&p, 0.2, None) else { continue };
        let mut e = crate::cam::engine::CamEngine::new();
        if e.run_recognition(&mut doc).is_err() {
            continue;
        }
        for f in &e.features {
            assert!(!f.name.contains("(Inseln)"), "{}: {}", p.display(), f.name);
        }
    }
}

/// W1.3 (accepted 2026-12-04): the tool choice of a tilted pocket is made
/// along its axis — pocket_tilt_island_20 (50 × 36 tilted 20°, island Ø14:
/// 11 mm free beside it) no longer gets the nominal Ø12; pocket_tilt_20
/// (no island) keeps the Ø12.
#[test]
fn tilted_pocket_tool_choice_sees_the_island() {
    use crate::cam::operations::OperationKind as K;
    let dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/phase9");
    let tool_of = |f: &str| {
        let s = plan_with(&dir.join(f), &[]);
        let op = s.cam_engine.operations.iter().find(|o| o.kind == K::PocketMilling).expect("pocket op");
        assert!(op.approach.z < 0.99, "{f}: tilted approach expected, {:?}", op.approach);
        let t = op.tool_id.and_then(|id| s.cam.tools.get(&id)).expect("tool").clone();
        (t.diameter, op.strategy_notes.clone())
    };
    let (d, notes) = tool_of("pocket_tilt_island_20.step");
    assert!(d + 1.5 <= 11.0 + 1e-6, "Ø{d} does not pass beside the island: {notes:?}");
    assert!(notes.iter().any(|n| n.starts_with("Werkzeugabwägung Schruppen: Ø")), "{notes:?}");
    let (d, notes) = tool_of("pocket_tilt_20.step");
    assert_eq!(d, 12.0, "{notes:?}");
}

/// NIST CTC 04 as an assembly (built here as STEP text, not in the repo):
/// the part twice — moved, and moved + turned 90° about Z. `broken`: the
/// second placement without its ITEM_DEFINED_TRANSFORMATION.
fn ctc04_assembly(broken: bool) -> String {
    let src = std::fs::read_to_string(Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/nist/nist_ctc_04_asme1_ap242-e1.stp")).unwrap();
    let end = src.rfind("ENDSEC;").unwrap();
    let mut add = String::from(
        "#900001=PRODUCT('ASM','ASM','',(#7));\n#900002=PRODUCT_DEFINITION_FORMATION('','',#900001);\n\
         #900003=PRODUCT_DEFINITION('design','',#900002,#10);\n#900004=PRODUCT_DEFINITION_SHAPE('','',#900003);\n\
         #900005=CARTESIAN_POINT('',(0.,0.,0.));\n#900006=DIRECTION('',(0.,0.,1.));\n#900007=DIRECTION('',(1.,0.,0.));\n\
         #900008=AXIS2_PLACEMENT_3D('',#900005,#900006,#900007);\n#900009=SHAPE_REPRESENTATION('',(#900008),#5);\n\
         #900010=SHAPE_DEFINITION_REPRESENTATION(#900004,#900009);\n",
    );
    for (k, (t, x)) in [((400.0, 0.0, 0.0), (1.0, 0.0, 0.0)), ((0.0, 600.0, 0.0), (0.0, 1.0, 0.0))].into_iter().enumerate() {
        let b = 900100 + 10 * k as u64;
        let idt = if broken && k == 1 { String::new() } else { format!("#{}", b + 6) };
        add.push_str(&format!(
            "#{b}=NEXT_ASSEMBLY_USAGE_OCCURRENCE('{k}','','',#900003,#11,$);\n#{}=PRODUCT_DEFINITION_SHAPE('','',#{b});\n\
             #{}=CARTESIAN_POINT('',({:.1},{:.1},{:.1}));\n#{}=DIRECTION('',(0.,0.,1.));\n#{}=DIRECTION('',({:.1},{:.1},0.));\n\
             #{}=AXIS2_PLACEMENT_3D('',#{},#{},#{});\n#{}=ITEM_DEFINED_TRANSFORMATION('','',#18026,#{});\n\
             #{}=(REPRESENTATION_RELATIONSHIP('','',#18049,#900009)REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION({idt})SHAPE_REPRESENTATION_RELATIONSHIP());\n\
             #{}=CONTEXT_DEPENDENT_SHAPE_REPRESENTATION(#{},#{});\n",
            b + 1,
            b + 2, t.0, t.1, t.2,
            b + 3,
            b + 4, x.0, x.1,
            b + 5, b + 2, b + 3, b + 4,
            b + 6, b + 5,
            b + 7,
            b + 8, b + 7, b + 1,
        ));
    }
    format!("{}{}{}", &src[..end], add, &src[end..])
}

/// STEP threads in an assembly (accepted 2026-12-05): placed per occurrence
/// of the part, both instances get their threads like the single part; a
/// placement that cannot be followed is listed, not guessed.
#[test]
fn step_threads_in_an_assembly() {
    let single = load(&Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/nist/nist_ctc_04_asme1_ap242-e1.stp"), None).unwrap();
    let threads = |s: &AppState| {
        let mut v: Vec<(crate::scene::object_id::BodyId, String)> = s
            .cam_engine
            .features
            .iter()
            .filter_map(|f| f.step_thread.as_ref().map(|t| (f.body_id, crate::cam::thread::designation(t.series, t.nominal_d, t.pitch))))
            .collect();
        v.sort_by(|a, b| a.1.cmp(&b.1));
        v
    };
    let one = threads(&single);
    assert!(!one.is_empty(), "single CTC 04 has threads");

    let dir = tempfile::tempdir().unwrap();
    let p = dir.path().join("ctc04_asm.stp");
    std::fs::write(&p, ctc04_assembly(false)).unwrap();
    let scan = crate::cad::step_threads::scan_file(&p).unwrap();
    assert!(scan.assembly && scan.skipped.iter().all(|w| !w.contains("nicht bestimmbar")), "{:?}", scan.skipped);
    let asm = load(&p, None).unwrap();
    let two = threads(&asm);
    let bodies: std::collections::HashSet<_> = two.iter().map(|t| t.0).collect();
    assert_eq!(bodies.len(), 2, "threads on both instances: {two:?}");
    assert_eq!(two.len(), 2 * one.len(), "single {one:?}\nassembly {two:?}");
    for b in &bodies {
        let mut names: Vec<_> = two.iter().filter(|t| t.0 == *b).map(|t| t.1.clone()).collect();
        names.sort();
        let mut want: Vec<_> = one.iter().map(|t| t.1.clone()).collect();
        want.sort();
        assert_eq!(names, want, "instance {b:?}");
    }

    // The second placement without its transformation: the part is listed
    // with the reason and not matched at all (no partial guess).
    let scan = crate::cad::step_threads::scan_text(&ctc04_assembly(true));
    assert!(scan.skipped.iter().any(|w| w.contains("nicht bestimmbar")), "{:?}", scan.skipped);
    assert!(scan.threads.is_empty(), "{:?}", scan.threads);
}

/// A thin-walled box (accepted 2026-12-05): tasche_1 / tasche_2 (100 × 50
/// × 50, 2 mm walls) — the pocket floor is the largest upward face, yet the
/// outer contour follows the walls' footprint over the full height.
#[test]
fn thin_walled_box_has_its_outer_contour() {
    for f in ["tasche_1.step", "tasche_2.step"] {
        let s = load(&Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata").join(f), None).unwrap();
        let names: Vec<_> = s.cam_engine.features.iter().map(|x| x.name.clone()).collect();
        let c = s.cam_engine.features.iter().find(|x| x.is_outer_part_contour()).unwrap_or_else(|| panic!("{f}: {names:?}"));
        assert!(
            (c.dimensions.primary - 100.0).abs() < 0.1 && (c.dimensions.secondary - 50.0).abs() < 0.1 && (c.dimensions.depth - 50.0).abs() < 0.1,
            "{f}: {} {:?}",
            c.name,
            c.dimensions
        );
        // The pocket keeps its floor.
        assert!(s.cam_engine.features.iter().any(|x| x.kind == FeatureKind::Pocket && x.dimensions.depth > 47.0), "{f}: {names:?}");
    }
}

/// Counterbores at the lower end (accepted 2026-12-05): the gallery upside
/// down — both Ø6 through bores are plain holes from above „(Senkstufe
/// unten)“ and the auto plan drills them (before: „Flachsenkung … /
/// Bohrung“, refused).
#[test]
fn counterbore_below_leaves_a_plain_bore() {
    use crate::cam::operations::OperationKind as K;
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/feature_gallery.step");
    let up = load(&p, None).unwrap();
    let bb = crate::cam::CamSession::union_cad_aabb(&up.scene, &up.model_object_ids()).unwrap();
    let pose = DMat4::from_translation(DVec3::new(0.0, 0.0, bb.max.z)) * DMat4::from_rotation_x(std::f64::consts::PI);
    let mut s = load(&p, Some(pose)).unwrap();
    let names: Vec<_> = s.cam_engine.features.iter().map(|x| x.name.clone()).collect();
    assert!(!names.iter().any(|n| n.contains("Flachsenkung")), "{names:?}");
    let holes: Vec<_> = s.cam_engine.features.iter().filter(|x| x.name.contains("(Senkstufe unten)")).cloned().collect();
    assert_eq!(holes.len(), 2, "{names:?}");
    for h in &holes {
        assert!((h.dimensions.primary - 6.0).abs() < 1e-6 && h.hole_kind == HoleKind::Through && h.hole_steps.len() == 1, "{}: {:?}", h.name, h.hole_steps);
    }
    crate::app::commands::create_stock_from_spec(&mut s).unwrap();
    let mut d = NoDialogs;
    let mut ctx = crate::app::commands::CommandCtx::new(&mut d, false);
    crate::app::commands::run("plan.auto", &mut s, &mut ctx);
    for h in &holes {
        assert!(s.cam_engine.operations.iter().any(|o| o.feature_id == h.id && o.kind == K::Drilling), "{} not drilled", h.name);
    }
}

/// No tool passes tasche_2's 2.35 mm channel (accepted 2026-12-05): of the
/// restricted tools the largest one reaching ≥ 90 % beside the islands is
/// taken — with a long Ø10 and a long Ø6 the Ø6 (the Ø10 left too much for
/// the release), and the pocket is released.
#[test]
fn restricted_pocket_takes_the_tool_that_reaches_enough() {
    use crate::cam::operations::OperationKind as K;
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/tasche_2.step");
    let long = |n: u32, d: f64| serde_json::json!({"number": n, "name": format!("Schaftfräser D{d} lang"), "kind": "end_mill", "diameter": d, "flutes": 3, "flute_length": 55.0, "overall_length": 90.0});
    let s = plan_with(&p, &[long(77, 10.0), long(78, 6.0)]);
    let op = s
        .cam_engine
        .operations
        .iter()
        .filter(|o| o.kind == K::PocketMilling)
        .max_by(|a, b| a.depth.total_cmp(&b.depth))
        .expect("pocket op");
    let t = op.tool_id.and_then(|id| s.cam.tools.get(&id)).expect("tool");
    assert_eq!(t.diameter, 6.0, "{:?}", op.strategy_notes);
    // Round the D-shaped island 7.9 mm are free: the Ø6 gets everywhere but
    // into the narrow gap itself, which stays and is said (2026-12-25; the
    // disc round that island had closed the way, „eingeschränkt“).
    assert!(op.strategy_notes.iter().any(|n| n.contains("Ø6.0 — erreicht 9")), "{:?}", op.strategy_notes);
    assert!(op.strategy_notes.iter().any(|n| n.contains("Restmaterial (nicht erreichbar)")), "{:?}", op.strategy_notes);
    let tid = op.toolpath_id.expect("path");
    assert_eq!(s.cam.pocket_export_gate(tid), Some(true), "{:?}", op.strategy_notes);
}

/// With a spindle power the pocket stepdown grows (gallery, 2.2 kW): the
/// counterbore Ø14 (its upper layers cut nothing) and the 25 × 25 pocket
/// (innermost ring shorter than the ramp) are entered without plunging and
/// released (accepted 2026-12-05).
#[test]
fn pockets_enter_without_plunge_with_spindle_power() {
    use crate::cam::operations::OperationKind as K;
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/feature_gallery.step");
    let mut s = load(&p, None).unwrap();
    s.cam.tool_library.machine.spindle_power_kw = 2.2;
    s.cam.sync_tools_from_library(&mut s.scene).unwrap();
    crate::app::commands::create_stock_from_spec(&mut s).unwrap();
    for cmd in ["plan.auto", "plan.toolpaths"] {
        let mut d = NoDialogs;
        let mut ctx = crate::app::commands::CommandCtx::new(&mut d, false);
        crate::app::commands::run(cmd, &mut s, &mut ctx);
    }
    for name in ["Senkstufe Ø14.0×3.0", "Tasche 25.0×25.0"] {
        let op = s.cam_engine.operations.iter().find(|o| o.kind == K::PocketMilling && o.name.contains(name)).unwrap_or_else(|| panic!("{name}"));
        assert!(op.stepdown > 1.0, "{name}: stepdown {} — the power should raise it", op.stepdown);
        assert!(!op.strategy_notes.iter().any(|n| n.starts_with("Bahn verworfen")), "{name}: {:?}", op.strategy_notes);
        let tid = op.toolpath_id.unwrap_or_else(|| panic!("{name}: no path"));
        assert_eq!(s.cam.pocket_export_gate(tid), Some(true), "{name}: {:?}", op.strategy_notes);
    }
}

/// The gallery end to end (2026-12-05): auto plan, paths and the NC program.
/// (1) the program is written — the helix bore Ø10's shank runs in its own
/// bore, judged against the rest material, not the untouched stock box;
/// (2) no „Vollnut … gelten dort nicht“ on operations laid out for a full
/// slot; (3) the blind hole's floor is no planar face of its own, and the
/// tilted face's operation names the machine as the cause.
#[test]
fn gallery_full_workflow_writes_the_program() {
    struct Save(PathBuf);
    impl crate::app::commands::FileDialogs for Save {
        fn pick_step(&mut self) -> Option<PathBuf> { None }
        fn pick_toolpath(&mut self) -> Option<PathBuf> { None }
        fn save_toolpath(&mut self) -> Option<PathBuf> { Some(self.0.clone()) }
        fn save_collision_report(&mut self) -> Option<PathBuf> { None }
        fn pick_project(&mut self) -> Option<PathBuf> { None }
        fn save_project(&mut self) -> Option<PathBuf> { None }
    }
    use crate::cam::operations::OperationKind as K;
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/feature_gallery.step");
    let s0 = load(&p, None).unwrap();
    // (3) the Ø8 blind hole owns its floor: no planar face 8 × 8 at its bottom.
    let blind = s0.cam_engine.features.iter().find(|f| f.name.contains("Sackloch")).expect("blind hole");
    assert!(
        !s0.cam_engine.features.iter().any(|f| f.kind == FeatureKind::PlanarFace
            && (f.position.x - blind.position.x).hypot(f.position.y - blind.position.y) < 0.1
            && f.dimensions.primary < 8.5),
        "blind hole floor still a planar face"
    );
    let mut s = s0;
    crate::app::commands::create_stock_from_spec(&mut s).unwrap();
    for cmd in ["plan.auto", "plan.toolpaths"] {
        let mut d = NoDialogs;
        let mut ctx = crate::app::commands::CommandCtx::new(&mut d, false);
        crate::app::commands::run(cmd, &mut s, &mut ctx);
    }
    // (2)
    for o in s.cam_engine.operations.iter().filter(|o| matches!(o.kind, K::SlotMilling | K::PocketMilling | K::ContourMilling)) {
        assert!(!o.strategy_notes.iter().any(|n| n.contains("gelten dort nicht")), "{}: {:?}", o.name, o.strategy_notes);
    }
    // (3) the tilted face: its refusal names the machine.
    if let Some(o) = s.cam_engine.operations.iter().find(|o| o.strategy_notes.iter().any(|n| n.starts_with("Bahn verworfen") && n.contains("keine Punkte"))) {
        let n = o.strategy_notes.iter().find(|n| n.starts_with("Bahn verworfen")).unwrap();
        assert!(n.contains("nicht ausführbar"), "{}: {n}", o.name);
    }
    // (1)
    let dir = tempfile::tempdir().unwrap();
    let out = dir.path().join("gallery.ngc");
    let mut d = Save(out.clone());
    let mut ctx = crate::app::commands::CommandCtx::new(&mut d, false);
    crate::app::commands::run("export.program", &mut s, &mut ctx);
    assert!(out.exists(), "no program: {}", s.status);
    assert!(!s.status.contains('\n'));
    let text = std::fs::read_to_string(&out).unwrap();
    assert!(text.lines().count() > 1000, "program too short");
}


/// Accepted 2026-12-05: with a Ø10 end mill in the table (as in the user's
/// library) the counterbores Ø14 / Ø12 get no tool whose entry helix cannot
/// fit — both get a path, the Ø14 op names the rejected Ø10.
#[test]
fn gallery_counterbores_skip_a_tool_without_helix_room() {
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/feature_gallery.step");
    let mut s = load(&p, None).unwrap();
    crate::app::commands::create_stock_from_spec(&mut s).unwrap();
    let mut t10 = s
        .cam
        .tool_library
        .tools
        .iter()
        .filter(|t| t.kind == crate::cam::tool::ToolKind::EndMill && (t.diameter - 8.0).abs() < 1e-9)
        .min_by_key(|t| t.number)
        .expect("Ø8 end mill")
        .clone();
    t10.number = s.cam.tool_library.tools.iter().map(|t| t.number).max().unwrap_or(0) + 1;
    t10.diameter = 10.0;
    t10.name = "Schaftfräser Ø10 (Test)".into();
    s.cam.tool_library.tools.push(t10);
    s.cam.sync_tools_from_library(&mut s.scene).unwrap();
    for cmd in ["plan.auto", "plan.toolpaths"] {
        let mut d = NoDialogs;
        let mut ctx = crate::app::commands::CommandCtx::new(&mut d, false);
        crate::app::commands::run(cmd, &mut s, &mut ctx);
    }
    for name in ["Senkstufe Ø14", "Senkstufe Ø12"] {
        let o = s
            .cam_engine
            .operations
            .iter()
            .find(|o| o.kind == crate::cam::operations::OperationKind::PocketMilling && o.name.contains(name))
            .expect(name);
        let d = o.tool_id.and_then(|id| s.cam.tools.get(&id)).map(|t| t.diameter);
        assert_ne!(d, Some(10.0), "{name}: {:?}", o.strategy_notes);
        assert!(o.toolpath_id.is_some(), "{name}: {:?}", o.strategy_notes);
        assert!(!o.strategy_notes.iter().any(|n| n.contains("Helix-Ø außerhalb")), "{name}: {:?}", o.strategy_notes);
        if name == "Senkstufe Ø14" {
            assert!(o.strategy_notes.iter().any(|n| n.contains("Ø10.0 verworfen — Helix-Einfahrt passt nicht")), "{:?}", o.strategy_notes);
        }
    }
}


/// Accepted 2026-12-05: operations with the same tool follow each other
/// within their strategy — the gallery plan clamps 6 tools instead of 9.
#[test]
fn gallery_plan_bundles_operations_by_tool() {
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/feature_gallery.step");
    let mut s = load(&p, None).unwrap();
    crate::app::commands::create_stock_from_spec(&mut s).unwrap();
    let mut d = NoDialogs;
    let mut ctx = crate::app::commands::CommandCtx::new(&mut d, false);
    crate::app::commands::run("plan.auto", &mut s, &mut ctx);
    let tools: Vec<_> = s
        .cam_engine
        .operation_order
        .iter()
        .filter_map(|id| s.cam_engine.operations.iter().find(|o| o.id == *id))
        .map(|o| o.tool_id)
        .collect();
    let loads = 1 + tools.windows(2).filter(|w| w[0] != w[1]).count();
    // Bohrungsgrund planen (2026-12-08) follows its drilling: the end mill
    // once more at the end — 7.
    // The two slots take different cutters since slot milling uses the next
    // smaller one (2026-12-18): Nutfräsen T9, then T10 with the Senkstufen
    // after it, the helix bore T9 again (bundled within each strategy) — 8.
    // The ball for the stairs of F12 after the pockets (2026-12-23) — 9.
    // Ecken nacharbeiten with Ø6 and Ø4 after the pockets (2027-01-01) — 11.
    assert_eq!(loads, 11, "{tools:?}");
}

/// Accepted 2026-12-05: the open sides of the gallery pockets — 35×20 at the
/// −Y edge (y = 0), 25×25 towards the deeper pocket 50×40 (x = 180) — are
/// run over by the tool centre (sharp corners, no strip); a closed pocket
/// keeps its outline.
#[test]
fn gallery_open_pocket_sides_are_run_over() {
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/feature_gallery.step");
    let mut s = load(&p, None).unwrap();
    crate::app::commands::create_stock_from_spec(&mut s).unwrap();
    for cmd in ["plan.auto", "plan.toolpaths"] {
        let mut d = NoDialogs;
        let mut ctx = crate::app::commands::CommandCtx::new(&mut d, false);
        crate::app::commands::run(cmd, &mut s, &mut ctx);
    }
    let path_of = |name: &str| {
        let o = s
            .cam_engine
            .operations
            .iter()
            .find(|o| o.kind == crate::cam::operations::OperationKind::PocketMilling && o.name.contains(name))
            .expect(name);
        let tp = o
            .toolpath_id
            .and_then(|id| s.cam.toolpaths.get(&id))
            .unwrap_or_else(|| panic!("{name}: no path {:?}", o.strategy_notes));
        let feeds: Vec<DVec3> = tp
            .points
            .iter()
            .filter(|q| q.motion != crate::cam::toolpath::MotionType::Rapid)
            .map(|q| q.position)
            .collect();
        let f = s.cam_engine.features.iter().find(|f| f.id == o.feature_id).unwrap();
        let bb = f.boundary_polyline.iter().fold((f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY), |b, p| {
            (b.0.min(p.x), b.1.max(p.x), b.2.min(p.y), b.3.max(p.y))
        });
        (feeds, o.strategy_notes.clone(), bb)
    };
    // (The part is centred on the table at import: judged against the outlines.)
    let (open_y, notes, bb) = path_of("Tasche 35.0×20.0");
    let ymin = open_y.iter().map(|p| p.y).fold(f64::INFINITY, f64::min);
    assert!(ymin < bb.2, "35×20: centre stays at y {ymin:.2} (edge {:.2}) {notes:?}", bb.2);
    assert!(open_y.iter().all(|p| p.x > bb.0 && p.x < bb.1 && p.y < bb.3));
    let (open_x, notes, bb) = path_of("Tasche 25.0×25.0");
    let xmin = open_x.iter().map(|p| p.x).fold(f64::INFINITY, f64::min);
    assert!(xmin < bb.0, "25×25: centre stays at x {xmin:.2} (edge {:.2}) {notes:?}", bb.0);
    assert!(open_x.iter().all(|p| p.y > bb.2 && p.y < bb.3 && p.x < bb.1));
    // Closed 40×30: the centre stays inside.
    // Cleared over the edge layer by layer, not only by the wall passes at
    // the end: the first point beyond the edge comes before the floor.
    let before_floor = |f: &[DVec3], beyond: &dyn Fn(&DVec3) -> bool| {
        let zmin = f.iter().map(|p| p.z).fold(f64::INFINITY, f64::min);
        let floor = f.iter().position(|p| p.z < zmin + 1e-3).unwrap();
        f.iter().position(|p| beyond(p)).is_some_and(|b| b < floor)
    };
    let (open_y2, _, bby) = path_of("Tasche 35.0×20.0");
    assert!(before_floor(&open_y2, &|p| p.y < bby.2 - 0.01), "35×20: only the wall passes run over the edge");
    let (open_x2, _, bbx) = path_of("Tasche 25.0×25.0");
    assert!(before_floor(&open_x2, &|p| p.x < bbx.0 - 0.01), "25×25: only the wall passes run over the edge");
    let (closed, _, bb) = path_of("Tasche 40.0×30.0");
    assert!(closed.iter().all(|p| p.x > bb.0 && p.x < bb.1 && p.y > bb.2 && p.y < bb.3));
    // Entry from outside (accepted 2026-12-05): the 35×20 (Ø12, open at the
    // part edge) starts every clearing layer beside the edge — straight down
    // through air, then in; the 25×25 keeps the helix (the deeper 50×40
    // behind its open side is not cleared yet when it runs).
    let op = s
        .cam_engine
        .operations
        .iter()
        .find(|o| o.kind == crate::cam::operations::OperationKind::PocketMilling && o.name.contains("Tasche 35.0×20.0"))
        .unwrap();
    assert_eq!(op.lead_in, crate::cam::operations::LeadStrategy::Outside);
    let note = op
        .strategy_notes
        .iter()
        .find(|n| n.starts_with("Einfahrt von außen über die offene Seite:"))
        .unwrap_or_else(|| panic!("{:?}", op.strategy_notes));
    let layers: usize = note.split_whitespace().nth(7).and_then(|n| n.parse().ok()).unwrap_or(0);
    assert!(layers >= 2, "{note}");
    // Planfräsen took the stock allowance before: the layers start at the
    // material left (accepted 2026-12-05), 8 mm deep in steps of ap — no
    // layer through air above it (were 17 from the stock top).
    let need = (8.0 / op.stepdown - 1e-9).ceil() as usize;
    assert!(layers <= need, "{layers} layers > {need} for 8 mm at ap {}", op.stepdown);
    let tp = s.cam.toolpaths.get(&op.toolpath_id.unwrap()).unwrap();
    let beside: Vec<_> = tp
        .points
        .windows(2)
        .filter(|w| {
            w[1].motion == crate::cam::toolpath::MotionType::Feed
                && w[1].position.z < w[0].position.z - 1e-6
                && (w[1].position.truncate() - w[0].position.truncate()).length() < 1e-6
                && w[1].position.y < bby.2 - 6.0
        })
        .collect();
    assert!(beside.len() >= layers, "{} straight descents beside the edge, {layers} layers", beside.len());
    let op25 = s
        .cam_engine
        .operations
        .iter()
        .find(|o| o.kind == crate::cam::operations::OperationKind::PocketMilling && o.name.contains("Tasche 25.0×25.0"))
        .unwrap();
    assert!(!op25.strategy_notes.iter().any(|n| n.starts_with("Einfahrt von außen")), "{:?}", op25.strategy_notes);
}

/// Accepted 2026-12-06: hole_on_pocket_wall.step (own model) — a Ø6 through
/// bore whose axis lies on the wall x = 70 of the 140 × 50 × 4 pocket. The
/// pocket outline bridges the bore's notch (no arc point left), the bore is
/// drilled before the pocket, the pocket gets a released path (it was
/// refused: the miter offset at the notch put the tool 2.5 mm into the wall).
#[test]
fn bore_on_pocket_wall_pocket_is_machined() {
    use crate::app::op_status::{OpStatus, op_status};
    use crate::cam::operations::OperationKind as K;
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/hole_on_pocket_wall.step");
    let s = plan_with(&p, &[]);
    let pocket = s.cam_engine.features.iter().find(|f| f.kind == FeatureKind::Pocket).expect("pocket");
    assert!(
        pocket.boundary_polyline.iter().all(|q| (q.x.abs() - 70.0).abs() < 1e-6 || (q.y.abs() - 25.0).abs() < 1e-6),
        "{:?}",
        pocket.boundary_polyline
    );
    let pos = |k: K| s.cam_engine.operation_order.iter().position(|id| s.cam_engine.operation(*id).unwrap().kind == k).unwrap();
    assert!(pos(K::Drilling) < pos(K::PocketMilling), "{:?}", s.cam_engine.operation_order);
    let op = s.cam_engine.operations.iter().find(|o| o.kind == K::PocketMilling).unwrap();
    assert_eq!(op_status(&s.cam, op), OpStatus::PathOk, "{:?}", op.strategy_notes);
    assert_eq!(s.cam.pocket_export_gate(op.toolpath_id.unwrap()), Some(true));
}

pub(super) struct SaveNc(pub(super) PathBuf);
impl crate::app::commands::FileDialogs for SaveNc {
    fn pick_step(&mut self) -> Option<PathBuf> { None }
    fn pick_toolpath(&mut self) -> Option<PathBuf> { None }
    fn save_toolpath(&mut self) -> Option<PathBuf> { Some(self.0.clone()) }
    fn save_collision_report(&mut self) -> Option<PathBuf> { None }
    fn pick_project(&mut self) -> Option<PathBuf> { None }
    fn save_project(&mut self) -> Option<PathBuf> { None }
}

/// `bar_cross_holes` turned 90° about X before import (the cross hole lies
/// along Y) on a 3+1 machine: A about X, ±180°, M6; Auto-Plan and paths.
fn bar_on_rotary(deg: f64, center_wcs: Option<DVec3>) -> AppState {
    part_on_rotary("testdata/bar_cross_holes.step", deg, center_wcs)
}

/// Any part (repo path) on the 3+1 machine of [`bar_on_rotary`].
pub(super) fn part_on_rotary(rel: &str, deg: f64, center_wcs: Option<DVec3>) -> AppState {
    part_on_rotary_with(rel, deg, center_wcs, |_| {})
}

/// [`part_on_rotary`] with the state prepared before the import (tools).
fn part_on_rotary_with(rel: &str, deg: f64, center_wcs: Option<DVec3>, prep: impl FnOnce(&mut AppState)) -> AppState {
    use crate::cam::machine_kinematics::{RotaryAxis, RotaryAxisName, RotaryConfig};
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join(rel);
    let pose = (deg != 0.0).then(|| DMat4::from_rotation_x(deg.to_radians()));
    // The rotary axis is machine data: set before the import (recognition
    // from every direction it turns up).
    let mut s = load_with(&p, pose, |s| {
        // Held on the axis (rotary positions allowed) without a chuck mount.
        s.test_part_on_axis = true;
        s.cam_engine.machine_kinematics.rotary = RotaryConfig::Configured(RotaryAxis {
            name: RotaryAxisName::A,
            axis_machine: DVec3::X,
            limits_deg: Some((-180.0, 180.0)),
            center_wcs,
            reversed: false,
            chuck: None,
        });
        s.cam_engine.machine_kinematics.postprocessor_rotary_output = true;
    })
    .unwrap();
    prep(&mut s);
    s.cam.tool_library.machine.tool_change = crate::cam::tool_library::ToolChangeMode::M6ToolTable;
    // Machine travel on the table (Setup → Arbeitsraum).
    s.cam.tool_library.machine.work_envelope = Some(crate::cam::tool_library::WorkEnvelope {
        x_min: -300.0,
        x_max: 300.0,
        y_min: -450.0,
        y_max: 450.0,
        z_min: 0.0,
        z_max: 200.0,
    });
    crate::app::commands::create_stock_from_spec(&mut s).unwrap();
    for cmd in ["plan.auto", "plan.toolpaths"] {
        let mut d = NoDialogs;
        let mut ctx = crate::app::commands::CommandCtx::new(&mut d, false);
        crate::app::commands::run(cmd, &mut s, &mut ctx);
    }
    s
}

/// The bore of [`bar_on_rotary`] drilled at A = `deg`: the bar has two
/// blind bores from opposite sides, each its own operation.
fn bar_bore_at(s: &AppState, deg: f64) -> crate::cam::operations::CamOperation {
    let bores: Vec<_> = s.cam_engine.operations.iter().filter(|o| o.name.starts_with("Helixbohren")).collect();
    assert_eq!(bores.len(), 2, "{:?}", bores.iter().map(|o| &o.name).collect::<Vec<_>>());
    bores
        .into_iter()
        .find(|o| {
            o.setup_id.and_then(|i| s.cam_engine.setup(i)).and_then(|x| x.rotary_position).is_some_and(|p| (p.angle_deg - deg).abs() < 1e-6)
        })
        .expect("bore at this angle")
        .clone()
}

/// „NC-Programm“ through the real command; `None` = refused (see status).
fn export_program(s: &mut AppState) -> Option<String> {
    let dir = tempfile::tempdir().unwrap();
    let out = dir.path().join("p.ngc");
    let mut d = SaveNc(out.clone());
    let mut ctx = crate::app::commands::CommandCtx::new(&mut d, false);
    crate::app::commands::run("export.program", s, &mut ctx);
    let text = std::fs::read_to_string(&out).ok()?;
    assert_export_header(&text, None);
    Some(text)
}

/// The program opens with the loaded file's name and the export date
/// ("YYYY-MM-DD HH:MM").
fn assert_export_header(text: &str, file: Option<&str>) {
    let first = text.lines().next().unwrap_or_default();
    assert!(first.starts_with('(') && first.ends_with(')'), "{first}");
    if let Some(f) = file {
        assert!(first.contains(f), "{first}");
    }
    let date: Vec<char> = first[..first.len() - 1].chars().rev().take(16).collect::<Vec<_>>().into_iter().rev().collect();
    let shape: String = date.iter().map(|c| if c.is_ascii_digit() { '9' } else { *c }).collect();
    assert_eq!(shape, "9999-99-99 99:99", "{first}");
}

/// Accepted 2026-12-06: export checks of a 3+1 setup in the machine pose —
/// the work envelope compares the turned tips (centre unknown: only along
/// the axis, said in the program); the table is checked in the machine pose
/// (centre known); the plate does not apply in a rotary position.
#[test]
fn three_plus_one_export_checks_in_machine_pose() {
    // Hole along Y → A=90°; was refused as „outside the work envelope“.
    let mut s = bar_on_rotary(90.0, None);
    // The bore of the other side lies at −90°.
    bar_bore_at(&s, -90.0);
    let drill = bar_bore_at(&s, 90.0);
    for o in s.cam_engine.operations.iter_mut() {
        o.enabled = o.id == drill.id;
    }
    let prog = export_program(&mut s).unwrap_or_else(|| panic!("{}", s.status));
    assert!(prog.contains("G53 G0 Z0.0000\nG0 A90.000\n"), "{prog}");
    assert!(prog.contains("Achsmitte unbekannt") && prog.contains("mitdrehend"), "{prog}");
    // Placement: the setup's approach turns onto the spindle.
    let tp = drill.toolpath_id.unwrap();
    let pl = s.cam.machine_placement(&s.cam_engine, tp);
    let crate::cam::machine_kinematics::MachinePlacement::Turned { q, .. } = pl else { panic!("{pl:?}") };
    assert!((q * drill.approach.normalize() - DVec3::Z).length() < 1e-9, "{:?}", q * drill.approach);
    // Along the axis the envelope still decides.
    let pts: Vec<DVec3> = s.cam.toolpaths[&tp].points.iter().map(|p| p.position).collect();
    let x_max = pts.iter().map(|p| p.x).fold(f64::NEG_INFINITY, f64::max);
    let keep = s.cam.work_envelope;
    let mut env = keep.expect("work envelope");
    env.max.x = x_max - 1.0;
    s.cam.work_envelope = Some(env);
    assert!(export_program(&mut s).is_none());
    assert!(s.status.contains("Arbeitsraum"), "{}", s.status);
    s.cam.work_envelope = keep;

    // Centre known (on the bar axis = stock centre): full envelope in the
    // machine pose, and the table.
    let set_centre = |s: &mut AppState, world: DVec3| {
        let c = s.cam_engine.wcs.frame(crate::cam::wcs::WcsSlot::G54).local_from_world(world);
        if let crate::cam::machine_kinematics::RotaryConfig::Configured(a) = &mut s.cam_engine.machine_kinematics.rotary {
            a.center_wcs = Some(c);
        }
    };
    let mut s = bar_on_rotary(90.0, None);
    let mid = s.cam.stock.as_ref().unwrap().aabb.center();
    set_centre(&mut s, mid);
    let bore = bar_bore_at(&s, 90.0).id;
    for o in s.cam_engine.operations.iter_mut() {
        o.enabled = o.id == bore;
    }
    let prog = export_program(&mut s).unwrap_or_else(|| panic!("{}", s.status));
    assert!(!prog.contains("Achsmitte unbekannt"), "{prog}");
    let tp = s.cam_engine.operations.iter().find(|o| o.enabled).unwrap().toolpath_id.unwrap();
    let pl = s.cam.machine_placement(&s.cam_engine, tp);
    let top = s.cam.toolpaths[&tp].points.iter().filter_map(|p| pl.to_machine(p.position)).map(|m| m.z).fold(f64::NEG_INFINITY, f64::max);
    let keep = s.cam.work_envelope;
    let mut env = keep.expect("work envelope");
    env.max.z = top - 1.0;
    s.cam.work_envelope = Some(env);
    assert!(export_program(&mut s).is_none());
    assert!(s.status.contains("Arbeitsraum"), "{}", s.status);
    s.cam.work_envelope = keep;
    // Axis placed so that, turned, the deepest drill points reach into the
    // table (machine = c + R(p − c), R = 90° about X: z = y − 52, the hole
    // bottom at y ≈ 17 → z ≈ −35, table −45 … −25).
    set_centre(&mut s, DVec3::new(mid.x, 26.0, -26.0));
    s.cam.work_envelope_enabled = false;
    assert!(export_program(&mut s).is_none());
    assert!(s.status.contains("Drehlage"), "{}", s.status);
}

/// Walkthrough (dev, not a regression test): `bar_cross_holes` on a 3+1
/// machine (A about X, ±180°, centre unknown, M6) — Auto-Plan, paths, NC
/// program; prints the plan and writes the program to `$CAM_NC_DUMP`
/// (part: `CAM_PART`, repo path; pose: `CAM_POSE_X_DEG`, rotation about X
/// before import).
/// Run: CAM_NC_DUMP=<dir> cargo test --release three_plus_one_walkthrough -- --ignored --nocapture
#[test]
#[ignore]
fn three_plus_one_walkthrough() {
    let deg: f64 = std::env::var("CAM_POSE_X_DEG").ok().and_then(|v| v.parse().ok()).unwrap_or(0.0);
    let part = std::env::var("CAM_PART").unwrap_or_else(|_| "testdata/bar_cross_holes.step".into());
    let mut s = part_on_rotary(&part, deg, None);
    eprintln!("status: {}", s.status);
    for st in &s.cam_engine.setups {
        eprintln!("S {} slot={} rot={:?}", st.name, st.wcs_slot.label(), st.rotary_position);
    }
    for o in &s.cam_engine.operations {
        let setup = o.setup_id.and_then(|i| s.cam_engine.setup(i)).map_or("-".into(), |x| x.name.clone());
        let why: Vec<&String> = o.strategy_notes.iter().filter(|n| n.contains("verworfen") || n.contains("Fehler") || n.starts_with("Eingeschränkt")).collect();
        eprintln!("O {} | {} | path={} | {:?}", o.name, setup, o.toolpath_id.is_some(), why);
    }
    let prog = export_program(&mut s);
    eprintln!("export.program: {}", s.status);
    if let (Some(text), Ok(dir)) = (prog, std::env::var("CAM_NC_DUMP")) {
        std::fs::write(PathBuf::from(dir).join("walkthrough_3plus1.ngc"), text).unwrap();
    }
}

/// Test part for the rotary axis (own geometry, MIT like the repo): a round
/// bar Ø50 × 100 along X with four words engraved 0.8 mm deep, 1 mm wide,
/// one per rotary position — „CAM“ at 0°, „4TH“ at 90°, „AXIS“ at 180°,
/// „TEST“ at 270° about X. Letters are straight strokes (no font), each a
/// flat-bottomed groove at R − 0.8 below the word's centre line.
/// Writes `testdata/engraved_cylinder.step`.
/// Run: cargo test --release make_engraved_cylinder -- --ignored
#[test]
#[ignore]
fn make_engraved_cylinder() {
    use opencascade::primitives::Shape;
    const R: f64 = 25.0;
    const LEN: f64 = 100.0;
    const DEPTH: f64 = 0.8;
    const WIDTH: f64 = 1.0;
    // Cell 4 × 6 mm (u along the axis, v around), origin bottom left.
    fn glyph(c: char) -> &'static [((f64, f64), (f64, f64))] {
        match c {
            'C' => &[((4., 6.), (0., 6.)), ((0., 6.), (0., 0.)), ((0., 0.), (4., 0.))],
            'A' => &[((0., 0.), (2., 6.)), ((2., 6.), (4., 0.)), ((1., 3.), (3., 3.))],
            'M' => &[((0., 0.), (0., 6.)), ((0., 6.), (2., 3.)), ((2., 3.), (4., 6.)), ((4., 6.), (4., 0.))],
            '4' => &[((3., 0.), (3., 6.)), ((3., 6.), (0., 2.)), ((0., 2.), (4., 2.))],
            'T' => &[((0., 6.), (4., 6.)), ((2., 6.), (2., 0.))],
            'H' => &[((0., 0.), (0., 6.)), ((4., 0.), (4., 6.)), ((0., 3.), (4., 3.))],
            'X' => &[((0., 0.), (4., 6.)), ((0., 6.), (4., 0.))],
            'I' => &[((2., 0.), (2., 6.))],
            'S' => &[((4., 6.), (0., 6.)), ((0., 6.), (0., 3.)), ((0., 3.), (4., 3.)), ((4., 3.), (4., 0.)), ((4., 0.), (0., 0.))],
            'E' => &[((4., 6.), (0., 6.)), ((0., 6.), (0., 0.)), ((0., 0.), (4., 0.)), ((0., 3.), (3., 3.))],
            _ => panic!("no glyph {c}"),
        }
    }
    let mut part = Shape::cylinder(DVec3::new(-LEN / 2.0, 0.0, 0.0), R, DVec3::X, LEN);
    for (word, deg) in [("CAM", 0.0_f64), ("4TH", 90.0), ("AXIS", 180.0), ("TEST", 270.0)] {
        let pitch = 6.0;
        let width = word.len() as f64 * pitch - (pitch - 4.0);
        for (i, ch) in word.chars().enumerate() {
            let u0 = -width / 2.0 + i as f64 * pitch;
            for &((a, b), (c, d)) in glyph(ch) {
                // Stroke in the top frame (u = X, v = Y, surface at z = R).
                let (p, q) = (DVec2::new(u0 + a, b - 3.0), DVec2::new(u0 + c, d - 3.0));
                let len = (q - p).length();
                let h = DEPTH + 3.0;
                let mid = (p + q) * 0.5;
                let stroke = Shape::box_centered(len + WIDTH, WIDTH, h)
                    .rotated(DVec3::Z, (q - p).y.atan2((q - p).x))
                    .translated(DVec3::new(mid.x, mid.y, R - DEPTH + h / 2.0))
                    .rotated(DVec3::X, deg.to_radians());
                part = part.subtract(&stroke).into();
            }
        }
    }
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/engraved_cylinder.step");
    crate::cad::step_io::write_step(&part, &path).unwrap();
    eprintln!("written {}", path.display());
}


/// Accepted 2026-12-06: „Neu erkennen“ after the part was placed on the
/// table keeps the features where the part stands (the document stays in
/// file coordinates; before, every feature lay off by the placement).
#[test]
fn rerecognition_keeps_the_table_placement() {
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/feature_gallery.step");
    let mut s = load(&p, None).unwrap();
    assert!(s.cam_engine.workpiece_xy.length() > 1.0, "placed on the table");
    let before: Vec<(String, DVec3)> = s.cam_engine.features.iter().map(|f| (f.name.clone(), f.position)).collect();
    s.rerecognize_features(false);
    let after: Vec<(String, DVec3)> = s.cam_engine.features.iter().map(|f| (f.name.clone(), f.position)).collect();
    assert_eq!(before.len(), after.len());
    for (b, a) in before.iter().zip(&after) {
        assert_eq!(b.0, a.0);
        assert!((b.1 - a.1).length() < 1e-9, "{}: {:?} → {:?}", b.0, b.1, a.1);
    }
}

/// Accepted 2026-12-06 (3+1 plans 1–3): `feature_gallery` turned 90° about X
/// on a machine with A about X has the pockets, slots, counterbore steps and
/// holes of the upright part — in the rotary position A=−90° — and none of
/// the side views of open pockets / slots; the program exports. Upright the
/// rotary axis changes nothing in the recognition.
#[test]
fn three_plus_one_gallery_turned_like_upright() {
    use crate::cam::feature::FeatureKind as K;
    let names = |s: &AppState, k: K| -> Vec<String> {
        let mut v: Vec<String> = s.cam_engine.features.iter().filter(|f| f.kind == k).map(|f| f.name.clone()).collect();
        v.sort();
        v
    };
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/feature_gallery.step");
    let plain = load(&p, None).unwrap();
    let upright = part_on_rotary("testdata/feature_gallery.step", 0.0, None);
    for k in [K::Pocket, K::Slot, K::Hole, K::Boss] {
        assert_eq!(names(&plain, k), names(&upright, k), "{k:?} upright with rotary axis");
    }
    let mut s = part_on_rotary("testdata/feature_gallery.step", 90.0, None);
    for k in [K::Pocket, K::Slot] {
        assert_eq!(names(&plain, k), names(&s, k), "{k:?} turned");
    }
    for f in s.cam_engine.features.iter().filter(|f| matches!(f.kind, K::Pocket | K::Slot)) {
        let op = s.cam_engine.operations.iter().find(|o| o.feature_id == f.id).unwrap_or_else(|| panic!("{} without op", f.name));
        let pos = op.setup_id.and_then(|i| s.cam_engine.setup(i)).and_then(|x| x.rotary_position);
        assert!(pos.is_some_and(|p| (p.angle_deg + 90.0).abs() < 1e-6), "{}: {pos:?}", f.name);
    }
    // Holes along the old Z: from their own direction, with their steps.
    assert_eq!(names(&plain, K::Hole).len(), names(&s, K::Hole).len());
    let prog = export_program(&mut s).unwrap_or_else(|| panic!("{}", s.status));
    assert!(prog.contains("G0 A-90.000"), "no turned section");
}

/// A rotary axis without travel limits turns endlessly: `engraved_cylinder`
/// on B about −Y (limits not set, bar turned along the axis) shows all four
/// engravings, as on a limited A axis.
#[test]
fn engraved_cylinder_endless_b_axis_finds_all_four() {
    use crate::cam::machine_kinematics::{RotaryAxis, RotaryAxisName, RotaryConfig};
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/engraved_cylinder.step");
    let s = load_with(&p, Some(DMat4::from_rotation_z(90f64.to_radians())), |s| {
        s.test_part_on_axis = true;
        s.cam_engine.machine_kinematics.rotary = RotaryConfig::Configured(RotaryAxis {
            name: RotaryAxisName::B,
            axis_machine: -DVec3::Y,
            limits_deg: None,
            center_wcs: None,
            reversed: false,
            chuck: None,
        });
    })
    .unwrap();
    let n = s.cam_engine.features.iter().filter(|f| f.kind == crate::cam::feature::FeatureKind::Engraving).count();
    assert_eq!(n, 4, "{}", s.status);
}

/// Accepted 2026-12-06 (plan 2): `engraved_cylinder` on A about X — four
/// engravings, one per rotary position (3, 3, 4 and 4 characters, stroke
/// 1.0 × 0.8), none of their faces left as planar faces; with a Ø1 end
/// mill each gets a path in its position that stays on the floor depth and
/// never enters steeper than the ramp; the program has the four positions.
#[test]
fn engraved_cylinder_four_rotary_positions() {
    use crate::cam::feature::FeatureKind as K;
    let mut s = part_on_rotary_with("testdata/engraved_cylinder.step", 0.0, None, |s| {
        let lib = &mut s.cam.tool_library;
        let mut t = lib.tools.iter().find(|t| t.kind == crate::cam::tool::ToolKind::EndMill).expect("end mill").clone();
        t.number = 99;
        t.name = "VHM Ø1".into();
        t.diameter = 1.0;
        t.corner_radius = 0.0;
        t.flute_length = 3.0;
        t.overall_length = 40.0;
        lib.tools.push(t);
    });
    let mut chars: Vec<String> = s.cam_engine.features.iter().filter(|f| f.kind == K::Engraving).map(|f| f.name.clone()).collect();
    chars.sort();
    assert_eq!(chars.len(), 4, "{chars:?}");
    assert!(chars.iter().all(|n| n.contains("Strich 1.0 × 0.8")), "{chars:?}");
    assert_eq!(chars.iter().filter(|n| n.starts_with("Gravur 3 Zeichen")).count(), 2, "{chars:?}");
    assert_eq!(chars.iter().filter(|n| n.starts_with("Gravur 4 Zeichen")).count(), 2, "{chars:?}");
    let engraved: std::collections::HashSet<_> =
        s.cam_engine.features.iter().filter(|f| f.kind == K::Engraving).flat_map(|f| f.face_ids.iter().copied()).collect();
    assert!(
        !s.cam_engine.features.iter().any(|f| f.kind == K::PlanarFace && f.face_ids.iter().any(|x| engraved.contains(x))),
        "stroke faces left as planar faces"
    );
    let mut angles: Vec<i64> = Vec::new();
    for f in s.cam_engine.features.iter().filter(|f| f.kind == K::Engraving) {
        let op = s.cam_engine.operations.iter().find(|o| o.feature_id == f.id).unwrap_or_else(|| panic!("{} without op", f.name));
        assert_eq!(op.kind, crate::cam::OperationKind::Engraving);
        let tp = op.toolpath_id.and_then(|t| s.cam.toolpaths.get(&t)).unwrap_or_else(|| panic!("{}: no path {:?}", f.name, op.strategy_notes));
        // Floor depth along the approach: no tip below the floor.
        let floor = f.boundary_polyline[0].dot(f.orientation);
        let lowest = tp.points.iter().map(|p| p.position.dot(f.orientation)).fold(f64::INFINITY, f64::min);
        assert!((lowest - floor).abs() < 1e-3, "{}: lowest {lowest} floor {floor}", f.name);
        let a = op.setup_id.and_then(|i| s.cam_engine.setup(i)).and_then(|x| x.rotary_position).map_or(0.0, |p| p.angle_deg);
        angles.push(a.round() as i64);
    }
    angles.sort();
    angles.dedup();
    assert_eq!(angles.len(), 4, "{angles:?}");
    let prog = export_program(&mut s).unwrap_or_else(|| panic!("{}", s.status));
    assert!(prog.matches("\nG0 A").count() >= 4, "rotary moves");
}

/// 2026-12-21: a Ø2 ball does not fit the 1 mm strokes of `engraved_cylinder`.
/// Asked for the paths the app asks first; „Trotzdem“ makes them at full
/// depth (the groove 1.96 wide), also from a plan checked before, and the
/// program exports. Without it the refusal names the tool, not the geometry.
/// The part check lets only that groove pass; another tool is asked again.
#[test]
fn an_engraving_with_a_tool_too_wide_is_asked_about() {
    use crate::app::commands::{answer_tool_question, tools_to_ask, request_toolpaths};
    use crate::app::state::ToolAnswer;
    use crate::scene::object_id::ToolId;
    let mut s = part_on_rotary_with("testdata/engraved_cylinder.step", 0.0, None, |s| {
        let lib = &mut s.cam.tool_library;
        let mut t = lib.tools.iter().find(|t| t.kind == crate::cam::tool::ToolKind::EndMill).expect("end mill").clone();
        (t.number, t.name, t.diameter, t.corner_radius) = (98, "Kugel Ø2".into(), 2.0, 1.0);
        t.kind = crate::cam::tool::ToolKind::BallMill;
        t.flute_length = 6.0;
        t.overall_length = 40.0;
        lib.tools.push(t);
    });
    let ball = s.cam.tools.values().find(|t| t.name == "Kugel Ø2").expect("ball in the session").clone();
    let machine = s.cam.tool_library.machine.clone();
    let material = s.cam.library_material;
    let ids: Vec<_> = s.cam_engine.operations.iter().filter(|o| o.kind == crate::cam::OperationKind::Engraving).map(|o| o.id).collect();
    assert_eq!(ids.len(), 4);
    for id in &ids {
        crate::cam::cutting_data::change_tool(s.cam_engine.operation_mut(*id).unwrap(), &ball, &machine, material);
    }
    let paths = |s: &AppState| ids.iter().filter(|id| s.cam_engine.operation(**id).unwrap().toolpath_id.is_some()).count();

    // Without the question (or declined): refused, with the tool as the reason.
    request_toolpaths(&mut s, None);
    assert_eq!(paths(&s), 0, "{}", s.status);
    let notes = &s.cam_engine.operation(ids[0]).unwrap().strategy_notes;
    assert!(notes.iter().any(|n| n.contains("Kugel Ø2 ist kein Gravierwerkzeug")), "{notes:?}");

    // The app asks; „Abbrechen“ makes nothing.
    s.async_plan = true;
    request_toolpaths(&mut s, Some(ids[0]));
    assert_eq!(s.tool_question.as_ref().unwrap().ops.len(), 1);
    answer_tool_question(&mut s, ToolAnswer::Cancel);
    assert!(!s.paths_requested && s.tool_question.is_none());
    request_toolpaths(&mut s, None);
    let q = s.tool_question.clone().expect("asked");
    assert_eq!(q.ops.len(), 4);
    assert!((q.ops[0].cut.groove - 2.0 * (1.0f64 - 0.2 * 0.2).sqrt()).abs() < 1e-3, "{:?}", q.ops[0].cut);
    assert!(!s.paths_requested);

    // Checked before: impossible, no job at all — accepted all the same.
    let tools: Vec<_> = s.cam.tools.values().cloned().collect();
    s.cam_engine.validate_all(&tools, s.cam.stock.as_ref(), None);
    assert_eq!(s.cam_engine.operation(ids[0]).unwrap().feasibility, crate::cam::FeasibilityStatus::Infeasible);
    s.async_plan = false;
    answer_tool_question(&mut s, ToolAnswer::Anyway);
    assert_eq!(paths(&s), 4, "{} {:?}", s.status, s.cam_engine.operations.iter().map(|o| &o.strategy_notes).collect::<Vec<_>>());
    assert!(tools_to_ask(&s, None).is_empty(), "asked once");
    let stock = s.cam.stock.clone().unwrap();
    let checker = crate::cam::part_gouge::PartGougeChecker::from_scene(&s.scene, &stock.aabb, 2.0).unwrap();
    for id in &ids {
        let op = s.cam_engine.operation(*id).unwrap();
        assert_eq!(op.feasibility, crate::cam::FeasibilityStatus::Limited);
        let f = s.cam_engine.feature(op.feature_id).unwrap();
        let tp = &s.cam.toolpaths[&op.toolpath_id.unwrap()];
        let floor = f.boundary_polyline[0].dot(f.orientation);
        let lowest = tp.points.iter().map(|p| p.position.dot(f.orientation)).fold(f64::INFINITY, f64::min);
        assert!((lowest - floor).abs() < 1e-3, "{}: lowest {lowest} floor {floor}", f.name);
        // Only this groove: deeper or beside it is found.
        let tool = &s.cam.tools[&op.tool_id.unwrap()];
        let job = crate::cam::toolpath_job::ToolpathJobSpec::from_parts(op, f, tool, Default::default(), None, Vec::new()).unwrap();
        let zone = crate::cam::tool_anyway::zone(&job).unwrap();
        let c = checker.without_anyway_zone(&zone);
        let side = f.orientation.cross(DVec3::X);
        let hit = |by: DVec3| {
            let mut m = tp.clone();
            m.points.iter_mut().for_each(|p| p.position += by);
            c.check(&m, 1.0, f.orientation, crate::cam::heightfield::RemovalProfile::from_tool(&ball), ball.flute_length)
        };
        assert!(hit(DVec3::ZERO).is_none(), "{}", f.name);
        // (1 mm: across the rays, 0.5 mm apart, less may pass between them)
        assert!(hit(-f.orientation).is_some(), "{}: deeper", f.name);
        assert!(hit(side * 1.5).is_some(), "{}: beside", f.name);
    }
    let prog = export_program(&mut s).unwrap_or_else(|| panic!("{}", s.status));
    assert!(prog.matches("\nG0 A").count() >= 4, "rotary moves");

    // The tool ground to another diameter: a new question.
    s.cam.tools.get_mut(&ToolId(ball.id.0)).unwrap().diameter = 3.0;
    assert_eq!(tools_to_ask(&s, None).len(), 4);
}

/// The part check with the exemption of `op`: its path passes, 1 mm deeper
/// or `beside` further out it does not.
#[cfg(test)]
fn assert_only_the_accepted_cut_passes(s: &AppState, id: crate::scene::object_id::OperationId, beside: f64) {
    let op = s.cam_engine.operation(id).unwrap();
    let f = s.cam_engine.feature(op.feature_id).unwrap();
    let tool = &s.cam.tools[&op.tool_id.unwrap()];
    let tp = op.toolpath_id.and_then(|t| s.cam.toolpaths.get(&t)).unwrap_or_else(|| panic!("{}: no path {:?}", f.name, op.strategy_notes));
    let job = crate::cam::toolpath_job::ToolpathJobSpec::from_parts(op, f, tool, Default::default(), None, Vec::new()).unwrap();
    let zone = crate::cam::tool_anyway::zone(&job).unwrap_or_else(|| panic!("{}: not accepted", f.name));
    let stock = s.cam.stock.clone().unwrap();
    let whole = crate::cam::part_gouge::PartGougeChecker::from_scene(&s.scene, &stock.aabb, 2.0).unwrap();
    let c = whole.without_anyway_zone(&zone);
    let up = zone.frame.z;
    let hit = |by: DVec3| {
        let mut m = tp.clone();
        m.points.iter_mut().for_each(|p| p.position += by);
        c.check(&m, 0.5 * tool.diameter, up, crate::cam::heightfield::RemovalProfile::from_tool(tool), tool.flute_length)
    };
    assert!(hit(DVec3::ZERO).is_none(), "{}: {:?}", f.name, hit(DVec3::ZERO));
    assert!(hit(-up).is_some(), "{}: deeper", f.name);
    assert!(hit(zone.frame.y * beside).is_some() || hit(-zone.frame.y * beside).is_some(), "{}: beside", f.name);
    let lowest = tp.points.iter().map(|p| zone.frame.local(p.position).z).fold(f64::INFINITY, f64::min);
    assert!(lowest > -1e-3, "{}: {lowest} below the floor", f.name);
}

/// 2026-12-21: V-Carving with a ball or an end mill is asked about too and
/// then follows the strokes at full depth, a groove as wide as the tool.
#[test]
fn v_carving_without_a_pointed_tool_is_asked_about() {
    use crate::app::commands::{answer_tool_question, request_toolpaths, tools_to_ask};
    use crate::cam::tool::ToolKind;
    for (kind, name) in [(ToolKind::BallMill, "Kugel Ø2"), (ToolKind::EndMill, "Schaft Ø2")] {
        let mut s = part_on_rotary_with("testdata/engraved_cylinder.step", 0.0, None, |s| {
            let lib = &mut s.cam.tool_library;
            let mut t = lib.tools.iter().find(|t| t.kind == ToolKind::EndMill).expect("end mill").clone();
            (t.number, t.name, t.diameter, t.kind) = (98, name.into(), 2.0, kind);
            t.corner_radius = if kind == ToolKind::BallMill { 1.0 } else { 0.0 };
            t.flute_length = 6.0;
            t.overall_length = 40.0;
            lib.tools.push(t);
        });
        let id = s.cam.tools.values().find(|t| t.name == name).unwrap().id;
        let mut ids = Vec::new();
        for o in s.cam_engine.operations.iter_mut().filter(|o| o.kind == crate::cam::OperationKind::Engraving) {
            let v = crate::cam::operations::vcarving_defaults(o.id, o.feature_id);
            (o.kind, o.name, o.stepdown, o.tool_id) = (v.kind, v.name, 0.1, Some(id));
            ids.push(o.id);
        }
        assert_eq!(ids.len(), 4);
        request_toolpaths(&mut s, None);
        assert!(s.cam_engine.operation(ids[0]).unwrap().toolpath_id.is_none());
        s.async_plan = true;
        request_toolpaths(&mut s, None);
        assert_eq!(s.tool_question.as_ref().expect("asked").ops.len(), 4);
        s.async_plan = false;
        answer_tool_question(&mut s, crate::app::state::ToolAnswer::Anyway);
        assert!(tools_to_ask(&s, None).is_empty());
        for id in &ids {
            assert_only_the_accepted_cut_passes(&s, *id, 1.5);
        }
        assert!(export_program(&mut s).is_some(), "{name}: {}", s.status);
    }
}

/// 2026-12-21: pockets and slots of `feature_gallery` with an end mill 2 mm
/// wider than they are: asked, one cut along each at full depth, the program
/// exports; a part around it stays checked.
#[test]
fn pockets_and_slots_with_a_tool_too_wide_are_asked_about() {
    use crate::app::commands::{answer_tool_question, request_toolpaths};
    use crate::cam::OperationKind as K;
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/feature_gallery.step");
    let mut s = plan_with(&p, &[]);
    let base = s.cam.tools.values().find(|t| t.kind == crate::cam::tool::ToolKind::EndMill).unwrap().clone();
    let (mut asked, mut never) = (Vec::new(), Vec::new());
    let ops: Vec<_> = s.cam_engine.operations.iter().filter(|o| matches!(o.kind, K::PocketMilling | K::SlotMilling) && !o.corners).map(|o| (o.id, o.kind, o.feature_id)).collect();
    for (i, (id, kind, fid)) in ops.into_iter().enumerate() {
        let f = s.cam_engine.feature(fid).unwrap().clone();
        let mut t = base.clone();
        t.id = crate::scene::object_id::ToolId(900 + i as u64);
        t.diameter = f.dimensions.primary.min(f.dimensions.secondary) + 2.0;
        t.name = format!("Schaft Ø{:.1}", t.diameter);
        t.flute_length = 40.0;
        t.overall_length = 90.0;
        t.reach_length = 0.0;
        let o = s.cam_engine.operation(id).unwrap().clone();
        let r = crate::cam::tool_anyway::refusal(&o, &f, &t);
        if let Some(r) = r {
            s.cam_engine.operation_mut(id).unwrap().tool_id = Some(t.id);
            s.cam.tools.insert(t.id, t);
            if r.cut.is_some() { asked.push((id, kind)) } else { never.push(id) }
        }
    }
    for k in [K::PocketMilling, K::SlotMilling] {
        assert!(asked.iter().any(|a| a.1 == k), "{k:?} in the gallery");
    }
    s.async_plan = true;
    request_toolpaths(&mut s, None);
    let q = s.tool_question.clone().expect("asked");
    assert_eq!(q.ops.len(), asked.len());
    s.async_plan = false;
    answer_tool_question(&mut s, crate::app::state::ToolAnswer::Anyway);
    // No way along it (square, round, an island): not asked, the reason shown.
    assert!(!never.is_empty());
    for id in &never {
        let o = s.cam_engine.operation_mut(*id).unwrap();
        assert!(o.toolpath_id.is_none());
        o.enabled = false;
        let mut o = o.clone();
        o.enabled = true;
        match crate::app::op_status::op_status(&s.cam, &o) {
            crate::app::op_status::OpStatus::Blocked(r) => assert!(r.contains("> Breite"), "{}: {r}", o.name),
            st => panic!("{}: {st:?}", o.name),
        }
    }
    for (id, _) in &asked {
        assert_only_the_accepted_cut_passes(&s, *id, 2.0);
        assert_eq!(s.cam_engine.operation(*id).unwrap().feasibility, crate::cam::FeasibilityStatus::Limited);
        let tid = s.cam_engine.operation(*id).unwrap().toolpath_id.unwrap();
        s.cam.assert_pocket_export_allowed(tid, Some(&s.cam_engine)).unwrap();
        // Its own program: every motion check of the export.
        s.cam.active_toolpath = Some(tid);
        s.cam.sync_tool_from_pose_t(&mut s.scene);
        let rep = s.cam.scan_active_path_collisions(Some(&s.cam_engine), &s.scene, false).unwrap();
        assert!(rep.hits.is_empty(), "{:?}", rep.hits);
    }
    assert!(export_program(&mut s).is_some(), "{}", s.status);
}

/// Survey (dev): parts of the repo with an engraving recognised (upright,
/// without rotary axis). Expected: only `engraved_cylinder`.
#[test]
#[ignore]
fn engraving_survey() {
    let mut all = parts();
    // The local model collection (not in the repository) when present.
    let models = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/models");
    let mut m: Vec<PathBuf> = std::fs::read_dir(models).into_iter().flatten().flatten().map(|e| e.path()).filter(|p| p.extension().is_some_and(|e| e == "step")).collect();
    m.sort();
    all.extend(m);
    for p in all {
        let name = p.file_name().unwrap().to_string_lossy().to_string();
        if name.starts_with("tool_csys") {
            continue;
        }
        let Ok(s) = load(&p, None) else { continue };
        for f in s.cam_engine.features.iter().filter(|f| f.kind == crate::cam::feature::FeatureKind::Engraving) {
            eprintln!("ENGRAVING {name}: {}", f.name);
        }
    }
}

/// 2026-12-10: after the import a shaft (wrapped features, or the largest
/// face a cylinder) is offered for the rotary axis when its chuck stands on
/// the table — a block is not, nor without a rotary axis; the clamp length
/// one that fits (none entered: the jaws' length). Taken: clamped, G54 on
/// the axis, no offer any more.
#[test]
fn a_shaft_is_offered_for_the_rotary_axis_after_import() {
    use crate::cam::machine_kinematics::{RotaryAxis, RotaryAxisName, RotaryChuck, RotaryConfig};
    let chuck = RotaryChuck { axis_height: 80.0, axis_cross: 0.0, face_pos: -100.0, chuck_d: 100.0, body_len: 55.0, jaw_len: 30.0, on_table: true };
    let with_axis = |rel: &str, axis: bool| {
        let p = Path::new(env!("CARGO_MANIFEST_DIR")).join(rel);
        load_with(&p, None, |s| {
            if axis {
                s.cam_engine.machine_kinematics.rotary = RotaryConfig::Configured(RotaryAxis {
                    name: RotaryAxisName::A,
                    axis_machine: DVec3::X,
                    limits_deg: Some((-180.0, 180.0)),
                    center_wcs: None,
                    reversed: false,
                    chuck: Some(chuck),
                });
                s.cam.tool_library.machine.kinematics = s.cam_engine.machine_kinematics;
            }
        })
        .unwrap()
    };
    for rel in ["testdata/wrap_cylinder.step", "testdata/engraved_cylinder.step"] {
        let s = with_axis(rel, true);
        assert_eq!(crate::app::part_pose::shaft_mount_offer(&s), Some(30.0), "{rel}");
        assert!(with_axis(rel, false).cam_engine.machine_kinematics.part_off_axis);
        assert_eq!(crate::app::part_pose::shaft_mount_offer(&with_axis(rel, false)), None, "{rel} without an axis");
    }
    assert_eq!(crate::app::part_pose::shaft_mount_offer(&with_axis("testdata/box.step", true)), None);
    // Taken: the command clamps it (as the window's „Ja“ does).
    let mut s = with_axis("testdata/wrap_cylinder.step", true);
    s.mount_clamp_len = crate::app::part_pose::shaft_mount_offer(&s).unwrap();
    let mut d = NoDialogs;
    crate::app::commands::run("part.mount_rotary", &mut s, &mut crate::app::commands::CommandCtx::new(&mut d, false));
    let (path, pose, _) = s.pending_reimport.take().expect("re-pose queued");
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import_posed(&path, 0.2, Some(pose)).unwrap();
    s.apply_import(doc, scene, Some(pose));
    assert!(!s.cam_engine.machine_kinematics.part_off_axis);
    let g54 = s.cam_engine.wcs.frame(crate::cam::wcs::WcsSlot::G54).origin;
    assert!(g54.y.abs() < 1e-6 && (g54.z - 80.0).abs() < 1e-6, "G54 {g54:?}");
    assert_eq!(crate::app::part_pose::shaft_mount_offer(&s), None);
}

/// Accepted 2026-12-06: „Auf 4. Achse spannen“ — the part's axis on the
/// rotary axis at the entered height, `clamp_len` in the jaws, G54 on the
/// axis at the free end face, the axis centre known (no „Achsmitte
/// unbekannt“ note), the chuck as fixtures, the table at Z 0 under the axis
/// (not following the stock), the mount kept by the project.
#[test]
fn part_clamped_on_the_rotary_axis() {
    use crate::cam::machine_kinematics::{RotaryAxis, RotaryAxisName, RotaryChuck, RotaryConfig};
    // The measures of the bundled chuck model (K11-100): the jaws shown are
    // the jaws checked.
    let chuck = RotaryChuck { axis_height: 80.0, axis_cross: 0.0, face_pos: -100.0, chuck_d: 100.0, body_len: 55.0, jaw_len: 30.0, on_table: true };
    for rel in ["testdata/bar_cross_holes.step", "testdata/engraved_cylinder.step"] {
        let p = Path::new(env!("CARGO_MANIFEST_DIR")).join(rel);
        let mut s = load_with(&p, None, |s| {
            s.cam_engine.machine_kinematics.rotary = RotaryConfig::Configured(RotaryAxis {
                name: RotaryAxisName::A,
                axis_machine: DVec3::X,
                limits_deg: Some((-180.0, 180.0)),
                center_wcs: None,
                reversed: false,
                chuck: Some(chuck),
            });
            s.cam_engine.machine_kinematics.postprocessor_rotary_output = true;
            s.cam.tool_library.machine.kinematics = s.cam_engine.machine_kinematics;
        })
        .unwrap();
        // Too long a clamp: refused with the reason.
        assert!(crate::app::part_pose::mount_on_rotary_pose(&s, 35.0, false).unwrap_err().contains("Backenüberstand"));
        let (change, mount) = crate::app::part_pose::mount_on_rotary_pose(&s, 10.0, false).unwrap();
        assert!(s.request_repose(change, |_| true));
        s.pending_mount = Some(mount);
        let (path, pose, _) = s.pending_reimport.take().unwrap();
        let (doc, scene) = StepImporter::new(OcctKernel::new()).import_posed(&path, 0.2, Some(pose)).unwrap();
        s.apply_import(doc, scene, Some(pose));
        let bb = crate::cam::CamSession::union_cad_aabb(&s.scene, &s.model_object_ids()).unwrap();
        let c = bb.center();
        assert!(c.y.abs() < 1e-6 && (c.z - 80.0).abs() < 1e-6, "{rel}: axis at {c:?}");
        assert!((bb.min.x - (-100.0 + 30.0 - 10.0)).abs() < 1e-6, "{rel}: chuck end {}", bb.min.x);
        let g54 = s.cam_engine.wcs.frame(crate::cam::wcs::WcsSlot::G54).origin;
        assert!((g54 - DVec3::new(bb.max.x, 0.0, 80.0)).length() < 1e-6, "{rel}: G54 {g54:?}");
        let RotaryConfig::Configured(a) = s.cam_engine.machine_kinematics.rotary else { panic!() };
        assert_eq!(a.center_wcs, Some(DVec3::ZERO));
        assert_eq!(s.cam.fixture_object_ids().len(), 2, "chuck body and jaws");
        // The chuck is a machine part (like the table): loaded from its STEP,
        // face centre on the axis at the entered place, not draggable; the
        // fixtures are its envelope boxes without a mesh (collision only).
        let chuck = s.scene.objects.iter().find(|o| o.kind == crate::scene::ObjectKind::MachineComponent).expect("chuck object");
        assert!(!chuck.kind.movable_on_table());
        let mesh = chuck.mesh_id.and_then(|m| s.scene.render_meshes.get(&m)).expect("chuck mesh");
        let xs = mesh.vertices.iter().map(|v| v.x);
        let (x0, x1) = (xs.clone().fold(f64::INFINITY, f64::min), xs.fold(f64::NEG_INFINITY, f64::max));
        assert!((x0 - (-100.0 - 55.0)).abs() < 0.5 && (x1 - (-100.0 + 30.0)).abs() < 0.5, "asset chuck at the face: {x0} … {x1}");
        assert!(s.cam.fixture_object_ids().iter().all(|o| s.scene.get(*o).unwrap().mesh_id.is_none()));
        let chuck_bb = chuck.bounding_box;
        // The collision sees the chuck as shown, jaws on the part: a Ø10
        // cutter coming down beside the upper jaw (inside the old envelope
        // box) is clear; over the jaw it touches it — only there.
        {
            use crate::cam::collision::Obstacle;
            let shapes = s.cam.fixture_shapes(&s.scene);
            assert_eq!(shapes.len(), 1, "{rel}: the chuck body");
            let (x, top) = (-100.0 + 20.0, bb.max.z);
            let down = |y: f64| shapes[0].cylinder_contact(DVec3::new(x, y, top + 2.0), DVec3::Z, 100.0, 5.0);
            let env = shapes[0].bounds();
            assert!(env.min.y < 15.0 && env.max.y > 25.0 && env.max.z > top + 2.0, "{rel}: inside the envelope {env:?}");
            assert!(down(20.0).is_none(), "{rel}: beside the jaw {:?}", down(20.0));
            let z = down(0.0).expect("over the jaw");
            assert!(z.min.y >= -7.5 && z.max.y <= 7.5 && z.min.z >= top - 1.0, "{rel}: contact on the jaw only: {z:?}");
        }
        // The jaws hold the clamped length of the part.
        let jaws = s.scene.get(s.cam.fixture_object_ids()[1]).unwrap().bounding_box.unwrap();
        assert!(jaws.min.x <= bb.min.x + 1e-6 && jaws.max.x >= bb.min.x + 10.0 - 1e-6, "{jaws:?}");
        // Stock: the table stays at Z 0.
        crate::app::commands::create_stock_from_spec(&mut s).unwrap();
        assert!(s.cam.table_aabb().max.z.abs() < 1e-9);
        let still = s.scene.objects.iter().find(|o| o.kind == crate::scene::ObjectKind::MachineComponent).unwrap().bounding_box;
        assert_eq!(still, chuck_bb, "the chuck does not follow the stock");
        // The project keeps the mount.
        let json = serde_json::to_string(&s.cam.to_project(None, &s.scene)).unwrap();
        let mut t = AppState::new();
        t.cam.apply_project(&mut t.scene, &serde_json::from_str(&json).unwrap()).unwrap();
        assert_eq!(t.cam.rotary_mount, s.cam.rotary_mount);
        assert!(s.cam.rotary_mount.is_some());
        // Program: one G54 for every rotary position, no unknown-centre note.
        if rel.contains("bar_cross_holes") {
            for cmd in ["plan.auto", "plan.toolpaths"] {
                let mut d = NoDialogs;
                let mut ctx = crate::app::commands::CommandCtx::new(&mut d, false);
                crate::app::commands::run(cmd, &mut s, &mut ctx);
            }
            for o in s.cam_engine.operations.iter_mut() {
                o.enabled = o.toolpath_id.is_some() && o.name.contains("Bohr");
            }
            let prog = export_program(&mut s).unwrap_or_else(|| panic!("{}", s.status));
            assert!(!prog.contains("Achsmitte unbekannt"), "{prog}");
            assert!(prog.contains("G54") && !prog.contains("G55"), "one offset on the axis");
        }
    }
}

/// Accepted 2026-12-06: an own chuck STEP (machine data) is loaded instead
/// of the shipped one; moving the chuck data moves the chuck object.
#[test]
fn chuck_from_own_step_and_moved_by_its_data() {
    use crate::cam::machine_kinematics::{RotaryAxis, RotaryAxisName, RotaryChuck, RotaryConfig};
    let mut s = AppState::new();
    s.cam.tool_library = crate::cam::tool_library::ToolLibrary::default();
    let chuck = RotaryChuck { axis_height: 70.0, axis_cross: 10.0, face_pos: -50.0, chuck_d: 100.0, body_len: 55.0, jaw_len: 30.0, on_table: true };
    s.cam.tool_library.machine.kinematics.rotary = RotaryConfig::Configured(RotaryAxis {
        name: RotaryAxisName::A,
        axis_machine: DVec3::X,
        limits_deg: Some((-180.0, 180.0)),
        center_wcs: None,
        reversed: false,
        chuck: Some(chuck),
    });
    let dir = tempfile::tempdir().unwrap();
    let own = dir.path().join("own.step");
    let shape = crate::cam::chuck_model::chuck_shape(&crate::cam::chuck_model::ChuckDims { d: 160.0, body_len: 80.0, jaw_len: 40.0, ..Default::default() }).unwrap();
    crate::cad::step_io::write_step(&shape, &own).unwrap();
    s.cam.tool_library.machine.chuck_step = own.to_string_lossy().into_owned();
    s.cam.add_machine_table(&mut s.scene).unwrap();
    let bb = |s: &AppState| s.scene.objects.iter().find(|o| o.kind == crate::scene::ObjectKind::MachineComponent).and_then(|o| o.mesh_id).and_then(|m| s.scene.render_meshes.get(&m)).map(|m| {
        m.vertices.iter().fold((DVec3::splat(f64::INFINITY), DVec3::splat(f64::NEG_INFINITY)), |(lo, hi), v| (lo.min(*v), hi.max(*v)))
    }).expect("chuck");
    let (lo, hi) = bb(&s);
    assert!(((hi.y - lo.y) - 160.0).abs() < 1.0, "own file: Ø {}", hi.y - lo.y);
    // Mesh vertices of the cylinder are not symmetric to the tessellation.
    assert!((0.5 * (lo.z + hi.z) - 70.0).abs() < 0.5 && (0.5 * (lo.y + hi.y) - 10.0).abs() < 0.5, "{lo:?} {hi:?}");
    // Moving the data (as the gizmo does) moves the chuck.
    let moved = crate::app::chuck_align::moved(chuck, DVec3::X, DVec3::new(-5.0, 0.0, 2.0));
    if let RotaryConfig::Configured(a) = &mut s.cam.tool_library.machine.kinematics.rotary {
        a.chuck = Some(moved);
    }
    s.cam.sync_chuck_object(&mut s.scene);
    let (lo2, hi2) = bb(&s);
    assert!(((lo2 - lo) - DVec3::new(-5.0, 0.0, 2.0)).length() < 1e-6 && ((hi2 - hi) - DVec3::new(-5.0, 0.0, 2.0)).length() < 1e-6);
    // Without the table the chuck goes too.
    s.cam.clear_machine(&mut s.scene);
    assert!(!s.scene.objects.iter().any(|o| o.kind == crate::scene::ObjectKind::MachineComponent));
}

/// Loading a part keeps the chuck (machine part): the import's new scene
/// gets a new chuck object, no part object is taken for it (2026-12-06).
#[test]
fn chuck_stays_when_a_part_is_loaded() {
    use crate::cam::machine_kinematics::{RotaryAxis, RotaryAxisName, RotaryChuck, RotaryConfig};
    let chuck = RotaryChuck { axis_height: 80.0, axis_cross: 0.0, face_pos: -200.0, chuck_d: 100.0, body_len: 55.0, jaw_len: 30.0, on_table: true };
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/feature_gallery.step");
    let mut s = load_with(&p, None, |s| {
        s.cam.tool_library.machine.kinematics.rotary = RotaryConfig::Configured(RotaryAxis {
            name: RotaryAxisName::A,
            axis_machine: DVec3::X,
            limits_deg: Some((-180.0, 180.0)),
            center_wcs: None,
            reversed: false,
            chuck: Some(chuck),
        });
    })
    .unwrap();
    let chucks = |s: &AppState| s.scene.objects.iter().filter(|o| o.kind == crate::scene::ObjectKind::MachineComponent).count();
    assert_eq!(chucks(&s), 1, "chuck after the first import");
    // A second import (another part / the same again).
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import_posed(&p, 0.2, None).unwrap();
    s.apply_import(doc, scene, None);
    assert_eq!(chucks(&s), 1, "chuck after loading a part");
    let model_meshes: Vec<_> = s.model_object_ids().iter().filter_map(|id| s.scene.get(*id).and_then(|o| o.mesh_id)).collect();
    let chuck_mesh = s.scene.objects.iter().find(|o| o.kind == crate::scene::ObjectKind::MachineComponent).and_then(|o| o.mesh_id);
    assert!(!model_meshes.iter().any(|m| Some(*m) == chuck_mesh), "a part object got the chuck mesh");
}

/// Accepted 2026-12-06: „Dreibackenfutter eingetragen“ takes Ø / length /
/// jaw overhang from the chuck model and puts the chuck at the start
/// position (on the table at the −X edge); since 2026-12-09 the part may be
/// clamped there at once (no alignment gate, no `aligned` flag); a gizmo
/// move shifts the chuck; another file changes only the measures; data
/// saved with the old `aligned` flag still load.
#[test]
fn chuck_measures_from_model_start_position_and_alignment() {
    use crate::cam::machine_kinematics::{RotaryAxis, RotaryAxisName, RotaryChuck, RotaryConfig};
    let asset = crate::cam::machine::chuck_step_path("").expect("asset");
    let (d, l, j) = crate::cam::machine::chuck_dims_from_model(&asset).unwrap();
    assert!((d - 100.0).abs() < 0.3 && (l - 55.0).abs() < 1e-6 && (j - 30.0).abs() < 1e-6, "{d} {l} {j}");
    let start = RotaryChuck::at_start((d, l, j), DVec3::X, crate::cam::machine::default_table_size().into());
    let t = crate::cam::machine::default_machine_table_aabb();
    assert!((start.axis_height - 0.5 * d).abs() < 1e-9);
    // Body on the table, its back at the −X edge.
    assert!((start.face_pos - l - (t.min.x - t.center().x)).abs() < 1e-9);
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/bar_cross_holes.step");
    let mut s = load_with(&p, None, |s| {
        s.cam_engine.machine_kinematics.rotary = RotaryConfig::Configured(RotaryAxis {
            name: RotaryAxisName::A,
            axis_machine: DVec3::X,
            limits_deg: Some((-180.0, 180.0)),
            center_wcs: None,
            reversed: false,
            chuck: Some(start),
        });
        s.cam.tool_library.machine.kinematics = s.cam_engine.machine_kinematics;
    })
    .unwrap();
    // Shown at once (start position) …
    assert!(s.scene.objects.iter().any(|o| o.kind == crate::scene::ObjectKind::MachineComponent), "chuck shown at the start position");
    // … and clamping works there at once (2026-12-09: no alignment gate).
    assert!(crate::app::part_pose::mount_on_rotary_pose(&s, 10.0, false).is_ok());
    // A gizmo move shifts it.
    let aligned = crate::app::chuck_align::moved(start, DVec3::X, DVec3::new(0.0, 0.0, 15.0));
    assert!((aligned.axis_height - (0.5 * d + 15.0)).abs() < 1e-9);
    for kin in [&mut s.cam_engine.machine_kinematics, &mut s.cam.tool_library.machine.kinematics] {
        if let RotaryConfig::Configured(a) = &mut kin.rotary {
            a.chuck = Some(aligned);
        }
    }
    assert!(crate::app::part_pose::mount_on_rotary_pose(&s, 10.0, false).is_ok());
    // Another model: its measures.
    let dir = tempfile::tempdir().unwrap();
    let own = dir.path().join("own.step");
    let shape = crate::cam::chuck_model::chuck_shape(&crate::cam::chuck_model::ChuckDims { d: 160.0, body_len: 80.0, jaw_len: 40.0, ..Default::default() }).unwrap();
    crate::cad::step_io::write_step(&shape, &own).unwrap();
    let (d2, l2, j2) = crate::cam::machine::chuck_dims_from_model(&own).unwrap();
    assert!((d2 - 160.0).abs() < 0.3 && (l2 - 80.0).abs() < 1e-6 && (j2 - 40.0).abs() < 1e-6);
    // Old machine data with the `aligned` flag still load (field ignored).
    let mut v = serde_json::to_value(aligned).unwrap();
    v.as_object_mut().unwrap().insert("aligned".into(), serde_json::Value::Bool(false));
    let old: RotaryChuck = serde_json::from_value(v).unwrap();
    assert_eq!(old, aligned);
}

/// Accepted 2026-12-19: Gravurvorlage — an "O" with a dot (SVG) laid 30 mm
/// wide, 1 mm deep onto the middle of the box's top: an engraving feature
/// without faces that a new recognition keeps; the V-Carving tile plans it
/// with the 90° V-bit, the path passes the guard and the part check (the
/// outline is exempt down to its floor, nothing else) and the program is
/// written.
#[test]
fn engrave_template_v_carved_on_the_box() {
    use crate::cam::tool::ToolKind;
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/box.step");
    let mut s = load_with(&p, None, |s| {
        let lib = &mut s.cam.tool_library;
        let mut v = lib.tools.iter().find(|t| t.kind == ToolKind::EndMill).expect("end mill").clone();
        v.number = 90;
        v.name = "V-Fräser 90°".into();
        v.kind = ToolKind::ChamferMill;
        v.diameter = 6.0;
        v.tip_angle_deg = 90.0;
        v.tip_diameter = 0.1;
        v.corner_radius = 0.0;
        v.flute_length = 4.0;
        v.overall_length = 40.0;
        lib.tools.push(v);
    })
    .unwrap();
    crate::app::commands::create_stock_from_spec(&mut s).unwrap();
    let svg = r#"<svg xmlns="http://www.w3.org/2000/svg" width="40mm" height="20mm" viewBox="0 0 40 20">
        <path d="M5 5 H25 V15 H5 Z M8 8 V12 H22 V8 Z" fill="black"/>
        <circle cx="15" cy="10" r="1.5" fill="black"/></svg>"#;
    let t = crate::cam::engrave_template::parse_svg(svg).unwrap();
    let fid = s.add_engrave_template("O", &t, 30.0, 1.0).unwrap();
    let part = crate::app::commands::stock_aabb_from_model(&s).unwrap();
    let f = s.cam_engine.feature(fid).unwrap().clone();
    let bb = f.bounds.unwrap();
    assert!((bb.max.z - part.max.z).abs() < 1e-6 && (bb.min.z - (part.max.z - 1.0)).abs() < 1e-6, "{bb:?}");
    assert!(((bb.min.x + bb.max.x) * 0.5 - part.center().x).abs() < 1e-6 && (bb.max.x - bb.min.x - 30.0).abs() < 1e-6);
    // A new recognition keeps it.
    let mut doc = s.document.take().unwrap();
    s.cam_engine.run_recognition(&mut doc).unwrap();
    s.document = Some(doc);
    assert!(s.cam_engine.feature(fid).is_some_and(crate::cam::engrave_template::is_template), "template lost");
    s.cam_engine.select_feature_only(fid);
    for cmd in ["strat.vcarve", "plan.toolpaths"] {
        let mut d = NoDialogs;
        let mut ctx = crate::app::commands::CommandCtx::new(&mut d, false);
        crate::app::commands::run(cmd, &mut s, &mut ctx);
    }
    let o = s.cam_engine.operations.iter().find(|o| o.feature_id == fid).unwrap_or_else(|| panic!("no op: {}", s.status)).clone();
    assert_eq!(o.kind, crate::cam::OperationKind::VCarving);
    assert_eq!(s.cam.tools[&o.tool_id.unwrap()].kind, ToolKind::ChamferMill);
    let tp = o.toolpath_id.and_then(|id| s.cam.toolpaths.get(&id)).unwrap_or_else(|| panic!("no path {:?}", o.strategy_notes));
    // At most 1 mm deep; inside the "O"'s bar (3 mm wide at scale 1.5 = 4.5)
    // the V reaches (2.25 − 0.05) / tan 45° = 2.2 > 1: flat at 1 mm.
    let lowest = tp.points.iter().map(|p| p.position.z).fold(f64::INFINITY, f64::min);
    assert!((lowest - (part.max.z - 1.0)).abs() < 1e-3, "lowest {lowest}");
    let prog = export_program(&mut s).unwrap_or_else(|| panic!("{}", s.status));
    assert!(prog.contains("G1"));
}

/// Accepted 2026-12-20: the auto plan V-carves a loaded template when a
/// pointed tool is there, and engraves it otherwise.
#[test]
fn auto_plan_v_carves_a_template() {
    use crate::cam::tool::ToolKind;
    let svg = r#"<svg xmlns="http://www.w3.org/2000/svg" width="40mm" height="20mm" viewBox="0 0 40 20">
        <path d="M5 5 H25 V15 H5 Z M8 8 V12 H22 V8 Z" fill="black"/></svg>"#;
    let t = crate::cam::engrave_template::parse_svg(svg).unwrap();
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/box.step");
    for with_v in [true, false] {
        let mut s = load_with(&p, None, |s| {
            let lib = &mut s.cam.tool_library;
            lib.tools.retain(|t| !matches!(t.kind, ToolKind::ChamferMill | ToolKind::TaperMill));
            if with_v {
                let mut v = lib.tools.iter().find(|t| t.kind == ToolKind::EndMill).expect("end mill").clone();
                v.number = 90;
                v.name = "V-Fräser 90°".into();
                v.kind = ToolKind::ChamferMill;
                v.diameter = 6.0;
                v.tip_angle_deg = 90.0;
                v.tip_diameter = 0.1;
                v.corner_radius = 0.0;
                v.flute_length = 4.0;
                v.overall_length = 40.0;
                lib.tools.push(v);
            }
        })
        .unwrap();
        crate::app::commands::create_stock_from_spec(&mut s).unwrap();
        let fid = s.add_engrave_template("O", &t, 30.0, 1.0).unwrap();
        let mut d = NoDialogs;
        let mut ctx = crate::app::commands::CommandCtx::new(&mut d, false);
        crate::app::commands::run("plan.auto", &mut s, &mut ctx);
        let kinds: Vec<_> = s.cam_engine.operations.iter().filter(|o| o.feature_id == fid).map(|o| o.kind).collect();
        let want = if with_v { crate::cam::OperationKind::VCarving } else { crate::cam::OperationKind::Engraving };
        assert_eq!(kinds, vec![want], "with V-bit {with_v}: {}", s.status);
    }
}

/// Accepted 2026-12-19: V-Carving the four engravings with an engraving
/// point (60°, tip 0.2): the strokes (1.0 × 0.8) are narrower than the cone
/// at 0.8 deep, so along a stroke the centre line runs (0.5 − 0.1) / tan 30°
/// = 0.69 deep, deeper only where strokes meet (wider there), never below
/// the floor; the paths pass the entry guard, the operation says what it did
/// and the program exports in the four rotary positions.
#[test]
fn engraved_cylinder_v_carved() {
    use crate::cam::tool::ToolKind;
    let mut s = part_on_rotary_with("testdata/engraved_cylinder.step", 0.0, None, |s| {
        let lib = &mut s.cam.tool_library;
        let mut point = lib.tools.iter().find(|t| t.kind == ToolKind::EndMill).expect("end mill").clone();
        point.number = 82;
        point.name = "Gravierstichel 60°".into();
        point.kind = ToolKind::ChamferMill;
        point.diameter = 3.175;
        point.tip_angle_deg = 60.0;
        point.tip_diameter = 0.2;
        point.corner_radius = 0.0;
        point.flute_length = 2.0;
        point.overall_length = 40.0;
        lib.tools.push(point);
    });
    let point_id = s.cam.tools.values().find(|t| t.kind == ToolKind::ChamferMill && t.tip_angle_deg == Some(60.0)).unwrap().id;
    let mut n = 0;
    for o in s.cam_engine.operations.iter_mut().filter(|o| o.kind == crate::cam::OperationKind::Engraving) {
        let v = crate::cam::operations::vcarving_defaults(o.id, o.feature_id);
        o.kind = v.kind;
        o.name = v.name;
        o.stepdown = v.stepdown;
        o.tool_id = Some(point_id);
        n += 1;
    }
    assert_eq!(n, 4);
    for cmd in ["plan.validate", "plan.toolpaths"] {
        let mut d = NoDialogs;
        let mut ctx = crate::app::commands::CommandCtx::new(&mut d, false);
        crate::app::commands::run(cmd, &mut s, &mut ctx);
    }
    let want = 0.8 - 0.4 / 30f64.to_radians().tan();
    for o in s.cam_engine.operations.iter().filter(|o| o.kind == crate::cam::OperationKind::VCarving) {
        let f = s.cam_engine.feature(o.feature_id).unwrap().clone();
        let tp = o.toolpath_id.and_then(|id| s.cam.toolpaths.get(&id)).unwrap_or_else(|| panic!("{}: no path {:?}", o.name, o.strategy_notes));
        let floor = f.boundary_polyline[0].dot(f.orientation);
        let lowest = tp.points.iter().map(|p| p.position.dot(f.orientation)).fold(f64::INFINITY, f64::min);
        assert!(lowest > floor - 1e-3 && lowest < floor + 0.8 - want + 0.01, "{}: {:.3} above the floor", o.name, lowest - floor);
        assert!(tp.notes.iter().chain(&o.strategy_notes).any(|n| n.contains("V-Carving")), "{:?} {:?}", tp.notes, o.strategy_notes);
    }
    // No path cuts into the part (the V stays within each stroke).
    let ids: Vec<_> = s.cam_engine.operations.iter().filter(|o| o.kind == crate::cam::OperationKind::VCarving).filter_map(|o| o.toolpath_id).collect();
    for tid in ids {
        s.cam.active_toolpath = Some(tid);
        s.cam.sync_tool_from_pose_t(&mut s.scene);
        let rep = s.cam.scan_active_path_collisions(Some(&s.cam_engine), &s.scene, false).unwrap();
        assert!(rep.hits.is_empty(), "path check: {}", rep.summary());
    }
    let prog = export_program(&mut s).unwrap_or_else(|| panic!("{}", s.status));
    assert!(prog.matches("\nG0 A").count() >= 4);
}

/// Accepted 2026-12-06: engraving with a taper mill (T101-like: 5° half
/// angle, R0.25) and an engraving point (T82-like: 60°, tip 0.2). Auto-Plan
/// takes the taper mill (full depth 0.8); with the point the groove is cut
/// 0.69 deep (as wide as the stroke at the top) and the operation says so;
/// the program exports in the four rotary positions.
#[test]
fn engraved_cylinder_with_taper_mill_and_engraving_point() {
    use crate::cam::feature::FeatureKind as K;
    use crate::cam::tool::ToolKind;
    let mut s = part_on_rotary_with("testdata/engraved_cylinder.step", 0.0, None, |s| {
        let lib = &mut s.cam.tool_library;
        let base = lib.tools.iter().find(|t| t.kind == ToolKind::EndMill).expect("end mill").clone();
        let mut taper = base.clone();
        taper.number = 101;
        taper.name = "Intarsienfräser 10° R0.25".into();
        taper.kind = ToolKind::TaperMill;
        taper.diameter = 3.175;
        taper.tip_angle_deg = 5.0;
        taper.tip_diameter = 0.0;
        taper.corner_radius = 0.25;
        taper.flute_length = 15.0;
        taper.overall_length = 40.0;
        let mut point = base.clone();
        point.number = 82;
        point.name = "Gravierstichel 60°".into();
        point.kind = ToolKind::ChamferMill;
        point.diameter = 3.175;
        point.tip_angle_deg = 60.0;
        point.tip_diameter = 0.2;
        point.corner_radius = 0.0;
        point.flute_length = 2.0;
        point.overall_length = 40.0;
        lib.tools.push(taper);
        lib.tools.push(point);
    });
    let ops: Vec<_> = s.cam_engine.operations.iter().filter(|o| o.kind == crate::cam::OperationKind::Engraving).cloned().collect();
    assert_eq!(ops.len(), 4);
    let tool_of = |s: &AppState, o: &crate::cam::operations::CamOperation| s.cam.tools[&o.tool_id.unwrap()].clone();
    for o in &ops {
        let t = tool_of(&s, o);
        assert_eq!(t.kind, ToolKind::TaperMill, "{}: Auto-Plan takes the taper mill", o.name);
        let f = s.cam_engine.feature(o.feature_id).unwrap().clone();
        assert_eq!(f.kind, K::Engraving);
        let tp = o.toolpath_id.and_then(|id| s.cam.toolpaths.get(&id)).unwrap_or_else(|| panic!("{}: no path {:?}", o.name, o.strategy_notes));
        let floor = f.boundary_polyline[0].dot(f.orientation);
        let lowest = tp.points.iter().map(|p| p.position.dot(f.orientation)).fold(f64::INFINITY, f64::min);
        assert!((lowest - floor).abs() < 1e-3, "taper: full depth");
    }
    // The taper mill's program is written (its cone lies within its Ø).
    let prog = export_program(&mut s).unwrap_or_else(|| panic!("{}", s.status));
    assert!(prog.matches("\nG0 A").count() >= 4);
    // The engraving point on every engraving.
    let point_id = s.cam.tools.values().find(|t| t.kind == ToolKind::ChamferMill && t.tip_angle_deg == Some(60.0)).unwrap().id;
    for o in s.cam_engine.operations.iter_mut().filter(|o| o.kind == crate::cam::OperationKind::Engraving) {
        o.tool_id = Some(point_id);
    }
    for cmd in ["plan.validate", "plan.toolpaths"] {
        let mut d = NoDialogs;
        let mut ctx = crate::app::commands::CommandCtx::new(&mut d, false);
        crate::app::commands::run(cmd, &mut s, &mut ctx);
    }
    for o in s.cam_engine.operations.iter().filter(|o| o.kind == crate::cam::OperationKind::Engraving) {
        let f = s.cam_engine.feature(o.feature_id).unwrap().clone();
        let tp = o.toolpath_id.and_then(|id| s.cam.toolpaths.get(&id)).unwrap_or_else(|| panic!("{}: no path {:?}", o.name, o.strategy_notes));
        let floor = f.boundary_polyline[0].dot(f.orientation);
        let lowest = tp.points.iter().map(|p| p.position.dot(f.orientation)).fold(f64::INFINITY, f64::min);
        let want = 0.8 - 0.4 / 30f64.to_radians().tan();
        assert!((lowest - floor - want).abs() < 1e-3, "point: {:.3} above the floor, want {want:.3}", lowest - floor);
        assert!(o.strategy_notes.iter().any(|n| n.contains("V-Grund")), "{:?}", o.strategy_notes);
    }
    let prog = export_program(&mut s).unwrap_or_else(|| panic!("{}", s.status));
    assert!(prog.matches("\nG0 A").count() >= 4);
}

/// 2026-12-06: „Futter aus“ (ribbon Vorbereiten → Futter) takes the chuck
/// off the table: not shown, clamping refused; on again: shown.
#[test]
fn chuck_off_the_table_is_not_shown_and_not_used() {
    use crate::cam::machine_kinematics::{RotaryAxis, RotaryAxisName, RotaryChuck, RotaryConfig};
    let mut chuck = RotaryChuck { axis_height: 80.0, axis_cross: 0.0, face_pos: -100.0, chuck_d: 100.0, body_len: 55.0, jaw_len: 30.0, on_table: false };
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/bar_cross_holes.step");
    let set = |s: &mut AppState, c: RotaryChuck| {
        let kin = crate::cam::machine_kinematics::MachineKinematics {
            rotary: RotaryConfig::Configured(RotaryAxis {
                name: RotaryAxisName::A,
                axis_machine: DVec3::X,
                limits_deg: Some((-180.0, 180.0)),
                center_wcs: None,
                reversed: false,
                chuck: Some(c),
            }),
            ..s.cam_engine.machine_kinematics
        };
        s.cam_engine.machine_kinematics = kin;
        s.cam.tool_library.machine.kinematics = kin;
    };
    let mut s = load_with(&p, None, |s| set(s, chuck)).unwrap();
    let shown = |s: &AppState| s.scene.objects.iter().any(|o| o.kind == crate::scene::ObjectKind::MachineComponent);
    assert!(!shown(&s), "off the table: not shown");
    assert!(crate::app::part_pose::mount_on_rotary_pose(&s, 10.0, false).unwrap_err().contains("nicht auf dem Tisch"));
    chuck.on_table = true;
    set(&mut s, chuck);
    s.cam.sync_chuck_object(&mut s.scene);
    assert!(shown(&s));
    assert!(crate::app::part_pose::mount_on_rotary_pose(&s, 10.0, false).is_ok());
}

/// 2026-12-06: the engraved bar clamped on the A axis gets a round stock
/// along X (automatic), its radius about the axis; engravings and program
/// as before.
#[test]
fn clamped_bar_gets_round_stock_along_the_axis() {
    use crate::cam::machine_kinematics::{RotaryAxis, RotaryAxisName, RotaryChuck, RotaryConfig};
    let chuck = RotaryChuck { axis_height: 80.0, axis_cross: 0.0, face_pos: -150.0, chuck_d: 100.0, body_len: 55.0, jaw_len: 30.0, on_table: true };
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/engraved_cylinder.step");
    let mut s = load_with(&p, None, |s| {
        s.cam_engine.machine_kinematics.rotary = RotaryConfig::Configured(RotaryAxis {
            name: RotaryAxisName::A,
            axis_machine: DVec3::X,
            limits_deg: Some((-180.0, 180.0)),
            center_wcs: None,
            reversed: false,
            chuck: Some(chuck),
        });
        s.cam_engine.machine_kinematics.postprocessor_rotary_output = true;
        s.cam.tool_library.machine.kinematics = s.cam_engine.machine_kinematics;
        s.stock_spec = crate::cam::stock_spec::StockSpec {
            form: crate::cam::stock_spec::StockForm::Round,
            radial: 1.0,
            z_neg: 0.0,
            z_pos: 2.0,
            ..Default::default()
        };
    })
    .unwrap();
    let (change, mount) = crate::app::part_pose::mount_on_rotary_pose(&s, 10.0, false).unwrap();
    assert!(s.request_repose(change, |_| true));
    s.pending_mount = Some(mount);
    let (path, pose, _) = s.pending_reimport.take().unwrap();
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import_posed(&path, 0.2, Some(pose)).unwrap();
    s.apply_import(doc, scene, Some(pose));
    crate::app::commands::create_stock_from_spec(&mut s).unwrap();
    let st = s.cam.stock.clone().unwrap();
    let crate::cam::stock::StockShape::Cylinder { center, radius, axis, .. } = st.shape else { panic!("{:?}", st.shape) };
    assert_eq!(axis, DVec3::X);
    assert!((radius - 26.0).abs() < 0.05, "Ø50 bar + 1 mm: r {radius}");
    assert!(center.y.abs() < 1e-6 && (center.z - 80.0).abs() < 1e-6, "on the rotary axis: {center:?}");
}

/// 2026-12-10 (reported: „nicht das Rohteil wird gespannt, sondern das
/// Modell“): the chuck holds the stock — its end the clamp length inside the
/// jaws, the jaws open onto its Ø, in the picture and in the collision check;
/// part, features and G54 move along together; without stock the part is held
/// again. Whether the stock is made before or after clamping, on every axis
/// direction.
#[test]
fn chuck_holds_the_stock_not_the_part() {
    use crate::cam::collision::Obstacle;
    use crate::cam::machine_kinematics::{RotaryAxis, RotaryAxisName, RotaryChuck, RotaryConfig};
    use crate::cam::stock_spec::{StockForm, StockSpec};
    let chuck = RotaryChuck { axis_height: 80.0, axis_cross: 0.0, face_pos: -100.0, chuck_d: 100.0, body_len: 55.0, jaw_len: 30.0, on_table: true };
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/wrap_cylinder.step");
    for (name, u) in [(RotaryAxisName::A, DVec3::X), (RotaryAxisName::A, -DVec3::X), (RotaryAxisName::B, -DVec3::Y)] {
        for stock_first in [false, true] {
            let what = format!("{u:?}, stock first {stock_first}");
            let mut s = load_with(&p, None, |s| {
                s.cam_engine.machine_kinematics.rotary = RotaryConfig::Configured(RotaryAxis {
                    name,
                    axis_machine: u,
                    limits_deg: Some((-180.0, 180.0)),
                    center_wcs: None,
                    reversed: false,
                    chuck: Some(chuck),
                });
                s.cam.tool_library.machine.kinematics = s.cam_engine.machine_kinematics;
                // Ø50 → Ø60, 15 mm more at either end.
                s.stock_spec = StockSpec { form: StockForm::Round, radial: 5.0, z_neg: 15.0, z_pos: 15.0, ..Default::default() };
            })
            .unwrap();
            if stock_first {
                crate::app::commands::create_stock_from_spec(&mut s).unwrap();
            }
            let (change, mount) = crate::app::part_pose::mount_on_rotary_pose(&s, 12.0, false).unwrap();
            assert!(s.request_repose(change, |_| true));
            s.pending_mount = Some(mount);
            let (path, pose, _) = s.pending_reimport.take().unwrap();
            let (doc, scene) = StepImporter::new(OcctKernel::new()).import_posed(&path, 0.2, Some(pose)).unwrap();
            s.apply_import(doc, scene, Some(pose));
            // The table plate hidden: the chuck stays shown (2026-12-12).
            s.cam.show_machine_table = false;
            s.cam.sync_machine_visibility(&mut s.scene);
            assert!(s.scene.get(s.cam.chuck_object_id().unwrap()).unwrap().visible, "chuck without the table plate");
            s.cam.tool_library.machine.process = crate::cam::plasma::MachineProcess::Plasma;
            s.cam.sync_machine_visibility(&mut s.scene);
            assert!(s.scene.get(s.cam.chuck_object_id().unwrap()).unwrap().visible, "chuck under the plasma");
            s.cam.tool_library.machine.process = crate::cam::plasma::MachineProcess::Milling;
            s.cam.show_machine_table = true;
            s.cam.sync_machine_visibility(&mut s.scene);
            let jaw_end = mount_end(&s);
            let model = |s: &AppState| crate::cam::CamSession::union_cad_aabb(&s.scene, &s.model_object_ids()).unwrap();
            // Ends of a box along the axis, the chuck's side first.
            let ends = |b: crate::geometry::bounding_box::Aabb| {
                let (a, b) = (b.min.dot(u), b.max.dot(u));
                (a.min(b), a.max(b))
            };
            // Inner end of the jaws as shown.
            let jaw_r = |s: &AppState| {
                let o = s.scene.get(s.cam.chuck_object_id().unwrap()).unwrap();
                let m = &s.scene.render_meshes[&o.mesh_id.unwrap()];
                let c = s.cam.rotary_mount.unwrap().jaw_end();
                m.vertices
                    .iter()
                    .filter(|v| (**v - c).dot(u) > -29.9)
                    .map(|v| (*v - c - u * (*v - c).dot(u)).length())
                    .fold(f64::INFINITY, f64::min)
            };
            let g54 = |s: &AppState| s.cam_engine.wcs.frame(crate::cam::wcs::WcsSlot::G54).origin;
            // A cutter Ø2 beside the stock over the jaw standing up: at
            // `r` from the axis it touches the jaw or not.
            let touched = |s: &AppState, r: f64| {
                let at = s.cam.rotary_mount.unwrap().jaw_end() - u * 10.0 + DVec3::Z * r;
                s.cam.fixture_shapes(&s.scene).iter().any(|f| f.cylinder_contact(at, DVec3::Z, 0.5, 1.0).is_some())
            };
            if !stock_first {
                assert!((ends(model(&s)).0 - (jaw_end - 12.0)).abs() < 1e-6, "{what}: part held");
                assert!((25.0..26.5).contains(&jaw_r(&s)), "{what}: jaws at {}", jaw_r(&s));
                assert!(touched(&s, 27.0), "{what}: jaw on the part");
                crate::app::commands::create_stock_from_spec(&mut s).unwrap();
                assert!(s.status.contains("Rohteil im Futter gespannt"), "{what}: {}", s.status);
            }
            let st = s.cam.stock.clone().unwrap();
            let (lo, hi) = ends(st.aabb);
            assert!((lo - (jaw_end - 12.0)).abs() < 1e-6, "{what}: stock from {lo}, jaws to {jaw_end}");
            let (a, b) = ends(model(&s));
            assert!((a - lo - 15.0).abs() < 1e-6 && (hi - b - 15.0).abs() < 1e-6, "{what}: part {a}…{b} in stock {lo}…{hi}");
            assert!((30.0..31.5).contains(&jaw_r(&s)), "{what}: jaws at {}", jaw_r(&s));
            assert!(!touched(&s, 27.0) && touched(&s, 33.0), "{what}: the check sees the jaws on the stock");
            let crate::cam::stock::StockShape::Cylinder { center, .. } = st.shape else { panic!() };
            assert!((center.dot(u) - 0.5 * (lo + hi)).abs() < 1e-6, "{what}: {center:?}");
            // G54 at the free end of the stock, on the axis.
            let on_axis = |s: &AppState, at: f64| {
                let c = s.cam.rotary_mount.unwrap().jaw_end();
                let want = c + u * (at - c.dot(u));
                assert!((g54(s) - want).length() < 1e-6 && (s.cam.wcs_origin - want).length() < 1e-6, "{what}: G54 {:?}, want {want:?}", g54(s));
            };
            on_axis(&s, hi);
            // The wrapped features lie on the moved part.
            for f in s.cam_engine.features.iter().filter(|f| f.kind == FeatureKind::Wrapped) {
                let w = f.wrap.as_ref().unwrap();
                let at: Vec<f64> = w.rings.iter().flatten().map(|q| (w.axis_point + w.axis_dir * q.0).dot(u)).collect();
                let mid = 0.5 * (at.iter().copied().fold(f64::INFINITY, f64::min) + at.iter().copied().fold(f64::NEG_INFINITY, f64::max));
                assert!((mid - f.position.dot(u)).abs() < 1e-3, "{what} {}: outline at {mid}, feature at {:?}", f.name, f.position);
            }
            // Making it again moves nothing.
            crate::app::commands::create_stock_from_spec(&mut s).unwrap();
            assert!((ends(s.cam.stock.as_ref().unwrap().aabb).0 - lo).abs() < 1e-6 && (ends(model(&s)).0 - a).abs() < 1e-6, "{what}");
            // Without stock the chuck holds the part.
            crate::app::commands::run("stock.clear", &mut s, &mut crate::app::commands::CommandCtx::new(&mut NoDialogs, false));
            assert!((ends(model(&s)).0 - (jaw_end - 12.0)).abs() < 1e-6 && (25.0..26.5).contains(&jaw_r(&s)), "{what}: {}", s.status);
            assert_eq!(s.cam.fixture_object_ids().len(), 2, "{what}");
            on_axis(&s, ends(model(&s)).1);
            // A block: no jaw inside it, said that it is not gripped all round.
            s.stock_spec = StockSpec { z_neg: 2.0, ..Default::default() };
            crate::app::commands::create_stock_from_spec(&mut s).unwrap();
            let half = 0.5 * s.cam.stock.as_ref().unwrap().aabb.size().z;
            assert!(jaw_r(&s) >= half - 1e-6, "{what}: {} in a block of {half}", jaw_r(&s));
            assert!(s.status.contains("nicht rund um die Drehachse"), "{what}: {}", s.status);
            on_axis(&s, ends(s.cam.stock.as_ref().unwrap().aabb).1);
            // A zero put elsewhere stays at its place of the part.
            let inside = g54(&s) - u * 20.0;
            s.cam.set_wcs_origin_everywhere(&mut s.cam_engine, inside);
            let from_part = inside.dot(u) - ends(model(&s)).1;
            s.stock_spec = StockSpec { form: StockForm::Round, radial: 5.0, z_neg: 9.0, z_pos: 9.0, ..Default::default() };
            crate::app::commands::create_stock_from_spec(&mut s).unwrap();
            on_axis(&s, ends(model(&s)).1 + from_part);
        }
    }
}

/// 2026-12-10 (reported: nothing planned until the zero was put on the
/// stock's centre by hand): the shaft's own axis lies on the rotary axis,
/// however the facets of its display mesh lie; the Auto-Plan plans mantle and
/// grooves at once.
#[test]
fn clamped_shaft_lies_exactly_on_the_rotary_axis() {
    use crate::cam::machine_kinematics::{RotaryAxis, RotaryAxisName, RotaryChuck, RotaryConfig};
    use crate::cam::stock_spec::{StockForm, StockSpec};
    let chuck = RotaryChuck { axis_height: 50.0, axis_cross: 0.0, face_pos: -395.0, chuck_d: 100.0, body_len: 55.0, jaw_len: 30.0, on_table: true };
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/wrap_cylinder.step");
    // Turned about its axis (X) and tessellated so that the mesh's box is off.
    for (turn, tol) in [(17.0f64, 1.0), (33.0, 0.05)] {
        let turned = DMat4::from_rotation_x(turn.to_radians());
        let mut s = load_with(&p, None, |s| {
            s.cam_engine.machine_kinematics.rotary = RotaryConfig::Configured(RotaryAxis {
                name: RotaryAxisName::B,
                axis_machine: -DVec3::Y,
                limits_deg: None,
                center_wcs: None,
                reversed: false,
                chuck: Some(chuck),
            });
            s.cam_engine.machine_kinematics.postprocessor_rotary_output = true;
            s.cam.tool_library.machine.kinematics = s.cam_engine.machine_kinematics;
            s.stock_spec = StockSpec { form: StockForm::Round, radial: 2.0, z_neg: 2.0, z_pos: 20.0, ..Default::default() };
        })
        .unwrap();
        let import = |s: &mut AppState, pose: DMat4| {
            let (doc, scene) = StepImporter::new(OcctKernel::new()).import_posed(&p, tol, Some(pose)).unwrap();
            s.apply_import(doc, scene, Some(pose));
        };
        import(&mut s, turned);
        let (change, mount) = crate::app::part_pose::mount_on_rotary_pose(&s, 10.0, false).unwrap();
        assert!(s.request_repose(change, |_| true));
        s.pending_mount = Some(mount);
        let pose = s.pending_reimport.take().unwrap().1;
        import(&mut s, pose);
        crate::app::commands::create_stock_from_spec(&mut s).unwrap();
        let off = |q: DVec3| q.x.hypot(q.z - 50.0);
        for f in s.cam_engine.features.iter().filter_map(|f| f.wrap.as_ref()) {
            assert!(off(f.axis_point) < 1e-6, "{turn}° / {tol}: shaft {} mm off the axis", off(f.axis_point));
        }
        let crate::cam::stock::StockShape::Cylinder { center, .. } = s.cam.stock.as_ref().unwrap().shape else { panic!() };
        assert!(off(center) < 1e-9 && off(s.cam.wcs_origin) < 1e-9, "stock {center:?}, zero {:?}", s.cam.wcs_origin);
        crate::app::commands::run("plan.auto", &mut s, &mut crate::app::commands::CommandCtx::new(&mut NoDialogs, false));
        let wrapped = s.cam_engine.operations.iter().filter(|o| o.kind == crate::cam::OperationKind::Wrapping).count();
        let mantle = s.cam_engine.operations.iter().filter(|o| o.kind == crate::cam::OperationKind::MantleClearing).count();
        assert_eq!((mantle, wrapped), (1, 3), "{turn}° / {tol}: {}", s.status);
    }
}

/// End of the chuck's jaws along the mounting axis.
fn mount_end(s: &AppState) -> f64 {
    let m = s.cam.rotary_mount.unwrap();
    m.jaw_end().dot(m.axis)
}

/// 2026-12-10: a stock made before clamping is not lost — after the re-import
/// on the A axis it is made again the same way round the part in its new
/// pose (the dialog's round stock now along the axis); a stock round the
/// whole model likewise.
#[test]
fn stock_made_before_clamping_is_made_again_on_the_axis() {
    use crate::cam::machine_kinematics::{RotaryAxis, RotaryAxisName, RotaryChuck, RotaryConfig};
    use crate::cam::stock::StockShape;
    let chuck = RotaryChuck { axis_height: 80.0, axis_cross: 0.0, face_pos: -150.0, chuck_d: 100.0, body_len: 55.0, jaw_len: 30.0, on_table: true };
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/engraved_cylinder.step");
    let setup = |s: &mut AppState| {
        s.cam_engine.machine_kinematics.rotary = RotaryConfig::Configured(RotaryAxis {
            name: RotaryAxisName::A,
            axis_machine: DVec3::X,
            limits_deg: Some((-180.0, 180.0)),
            center_wcs: None,
            reversed: false,
            chuck: Some(chuck),
        });
        s.cam_engine.machine_kinematics.postprocessor_rotary_output = true;
        s.cam.tool_library.machine.kinematics = s.cam_engine.machine_kinematics;
    };
    let clamp = |s: &mut AppState| -> String {
        let (change, mount) = crate::app::part_pose::mount_on_rotary_pose(s, 10.0, false).unwrap();
        assert!(s.request_repose(change, |_| true));
        s.pending_mount = Some(mount);
        let (path, pose, _) = s.pending_reimport.take().unwrap();
        let (doc, scene) = StepImporter::new(OcctKernel::new()).import_posed(&path, 0.2, Some(pose)).unwrap();
        s.apply_import(doc, scene, Some(pose))
    };

    // Rohteil dialog, round, before clamping.
    let mut s = load_with(&p, None, |s| {
        setup(s);
        s.stock_spec = crate::cam::stock_spec::StockSpec {
            form: crate::cam::stock_spec::StockForm::Round,
            radial: 1.0,
            z_neg: 0.0,
            z_pos: 2.0,
            ..Default::default()
        };
    })
    .unwrap();
    crate::app::commands::create_stock_from_spec(&mut s).unwrap();
    assert!(s.cam.stock.is_some());
    let msg = clamp(&mut s);
    let st = s.cam.stock.clone().unwrap_or_else(|| panic!("stock lost on clamping: {msg}"));
    let StockShape::Cylinder { center, radius, axis, .. } = st.shape else { panic!("{:?}", st.shape) };
    assert_eq!(axis, DVec3::X, "round stock along the rotary axis");
    assert!((radius - 26.0).abs() < 0.05, "Ø50 bar + 1 mm: r {radius}");
    assert!(center.y.abs() < 1e-6 && (center.z - 80.0).abs() < 1e-6, "on the rotary axis: {center:?}");
    assert!(msg.contains(&t!("state.restocked").to_string()), "{msg}");

    // Stock round the whole model (2 mm), before clamping.
    let mut s = load_with(&p, None, setup).unwrap();
    crate::app::commands::run("stock.from_model", &mut s, &mut crate::app::commands::CommandCtx::new(&mut NoDialogs, false));
    assert!(s.cam.stock.is_some(), "{}", s.status);
    let msg = clamp(&mut s);
    let st = s.cam.stock.clone().unwrap_or_else(|| panic!("stock lost on clamping: {msg}"));
    let part = crate::app::commands::stock_aabb_from_model(&s).unwrap();
    assert!((st.aabb.min - (part.min - DVec3::splat(2.0))).abs().max_element() < 0.05, "{:?} vs {part:?}", st.aabb);
    assert!((st.aabb.max - (part.max + DVec3::splat(2.0))).abs().max_element() < 0.05, "{:?} vs {part:?}", st.aabb);

    // No stock before: none after.
    let mut s = load_with(&p, None, setup).unwrap();
    clamp(&mut s);
    assert!(s.cam.stock.is_none());
}

/// Rotary view (accepted 2026-12-07): the chuck turns the view by hand in
/// every tab; selecting an operation, setup or feature turns it to their A
/// position; without a rotary axis nothing turns.
#[test]
fn chuck_and_selection_turn_the_view() {
    use crate::app::sim_machine_pose::{self as smp, ChuckGesture};
    use crate::app::state::RibbonTab;
    let c = DVec3::new(0.0, 0.0, 10.0);
    let mut s = bar_on_rotary(90.0, Some(c));
    s.ribbon_tab = RibbonTab::Planen;
    s.cam_engine.selected_operation = None;
    s.cam_engine.selected_feature = None;
    s.cam_engine.selected_setup = None;
    smp::frame(&mut s, 0.0);
    s.view_a_deg = 0.0;
    smp::frame(&mut s, 0.1);
    smp::frame(&mut s, 1.0);
    assert_eq!(s.viewport.camera.machine_pose, DMat4::IDENTITY);
    // Click +90°, Shift+click −90°, double-click back.
    smp::chuck_gesture(&mut s, ChuckGesture::Step(1));
    assert_eq!(s.view_a_deg, 90.0);
    smp::frame(&mut s, 2.0);
    smp::frame(&mut s, 2.0 + smp::TURN_SECS);
    let m = s.viewport.camera.machine_pose;
    assert!(m.transform_vector3(DVec3::Y).abs_diff_eq(DVec3::Z, 1e-9), "A+90 turns +Y up: {m:?}");
    assert_eq!(smp::label(&s).as_deref(), Some("A 90°"));
    smp::chuck_gesture(&mut s, ChuckGesture::Step(-1));
    smp::chuck_gesture(&mut s, ChuckGesture::Step(-1));
    assert_eq!(s.view_a_deg, -90.0);
    for _ in 0..3 {
        smp::chuck_gesture(&mut s, ChuckGesture::Step(1));
    }
    assert_eq!(s.view_a_deg, 180.0);
    smp::chuck_gesture(&mut s, ChuckGesture::Step(1));
    assert_eq!(smp::label(&s).as_deref(), Some("A -90°"), "shown wrapped");
    smp::chuck_gesture(&mut s, ChuckGesture::Reset);
    assert_eq!(s.view_a_deg, 360.0, "back to 0° the short way");
    assert!(smp::label(&s).is_none());
    // Drag: follows the pointer at once, 5° raster.
    s.view_a_deg = 0.0;
    smp::chuck_gesture(&mut s, ChuckGesture::Drag { px: 63.0, done: false });
    assert_eq!(s.view_a_deg, 30.0);
    assert!(!smp::frame(&mut s, 10.0));
    assert_eq!(s.sim_turn.shown, 30.0, "no easing while dragged");
    smp::chuck_gesture(&mut s, ChuckGesture::Drag { px: 182.0, done: true });
    assert!((s.view_a_deg - 90.0).abs() < 1e-9, "snaps to the turned setup: {}", s.view_a_deg);
    assert!(s.view_turn_drag.is_none());
    // Follow: an operation of an upright and of a turned setup.
    let angle_of = |s: &AppState, o: &crate::cam::operations::CamOperation| {
        o.setup_id.and_then(|sid| s.cam_engine.setup(sid)).and_then(|x| x.rotary_position).map_or(0.0, |p| p.angle_deg)
    };
    let turned = s.cam_engine.operations.iter().find(|o| angle_of(&s, o).abs() > 1.0).expect("turned op").clone();
    s.view_a_deg = 0.0;
    s.cam_engine.selected_operation = Some(turned.id);
    smp::frame(&mut s, 20.0);
    assert!((s.view_a_deg - angle_of(&s, &turned)).abs() < 1e-9);
    smp::frame(&mut s, 20.0 + smp::TURN_SECS);
    assert!(s.viewport.camera.machine_pose.transform_vector3(turned.approach.normalize()).abs_diff_eq(DVec3::Z, 1e-9));
    // A feature: the position it needs, as the planner found it.
    s.cam_engine.selected_feature = Some(turned.feature_id);
    s.view_a_deg = 0.0;
    smp::frame(&mut s, 30.0);
    assert!((s.view_a_deg - angle_of(&s, &turned)).abs() < 1e-9);
    // Unplanned feature: from its orientation.
    let fid = turned.feature_id;
    s.cam_engine.operations.retain(|o| o.feature_id != fid);
    s.cam_engine.selected_feature = None;
    smp::frame(&mut s, 40.0);
    s.view_a_deg = 0.0;
    s.cam_engine.selected_feature = Some(fid);
    smp::frame(&mut s, 41.0);
    assert!((s.view_a_deg - angle_of(&s, &turned)).abs() < 1e-6, "{} vs {}", s.view_a_deg, angle_of(&s, &turned));
    // No rotary axis: the chuck does nothing, the view stays upright.
    s.cam_engine.machine_kinematics.rotary = crate::cam::machine_kinematics::RotaryConfig::NotPresent;
    s.view_a_deg = 0.0;
    smp::chuck_gesture(&mut s, ChuckGesture::Step(1));
    assert_eq!(s.view_a_deg, 0.0);
    assert!(smp::target(&s).is_none());
}

/// Nothing clamped, chuck on the table: turning the chuck turns the view
/// about the chuck's own axis line — not about the stock centre or a
/// stale axis centre from an earlier clamping.
#[test]
fn unclamped_chuck_turns_about_its_own_axis() {
    use crate::app::sim_machine_pose as smp;
    use crate::cam::machine_kinematics::{RotaryAxis, RotaryAxisName, RotaryChuck, RotaryConfig};
    let chuck = RotaryChuck { axis_height: 65.0, axis_cross: 12.0, face_pos: -100.0, chuck_d: 100.0, body_len: 55.0, jaw_len: 30.0, on_table: true };
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/bar_cross_holes.step");
    let mut s = load_with(&p, None, |s| {
        s.cam_engine.machine_kinematics.rotary = RotaryConfig::Configured(RotaryAxis {
            name: RotaryAxisName::A,
            axis_machine: DVec3::X,
            limits_deg: Some((-180.0, 180.0)),
            center_wcs: Some(DVec3::new(0.0, 0.0, 300.0)), // stale
            reversed: false,
            chuck: Some(chuck),
        });
        s.cam.tool_library.machine.kinematics = s.cam_engine.machine_kinematics;
    })
    .unwrap();
    assert!(s.cam.rotary_mount.is_none());
    let t = crate::cam::machine::default_machine_table_aabb();
    let top = DVec3::new(0.5 * (t.min.x + t.max.x), 0.5 * (t.min.y + t.max.y), t.max.z);
    let face = chuck.face_centre(top, DVec3::X);
    let (u, pivot, guessed) = smp::view_axis(&s).expect("rotary axis");
    assert!(u.abs_diff_eq(DVec3::X, 1e-12) && !guessed);
    assert!(pivot.abs_diff_eq(face, 1e-9), "{pivot} vs {face}");
    // Turned 90°: only the chuck turns, about its own axis (every point of
    // the axis stays put); the part on the table, stock, paths and WCS stay.
    smp::frame(&mut s, 0.0);
    s.view_a_deg = 90.0;
    smp::frame(&mut s, 0.1);
    smp::frame(&mut s, smp::TURN_SECS + 0.2);
    assert_eq!(s.viewport.camera.machine_pose, DMat4::IDENTITY, "the view does not turn");
    let m = s.viewport.camera.chuck_pose;
    assert!(m.transform_vector3(DVec3::Y).abs_diff_eq(DVec3::Z, 1e-9), "the chuck turns: {m:?}");
    for x in [-50.0, 0.0, 80.0] {
        let q = face + DVec3::X * x;
        assert!(m.transform_point3(q).abs_diff_eq(q, 1e-6), "axis point moved: {q}");
    }
}

/// 3+1 simulation view (accepted 2026-12-06): in the Simulation tab the
/// active path's setup turns the view so its approach shows as the spindle
/// (+Z); outside the tab or upright the view is unchanged.
#[test]
fn simulation_view_turns_into_the_machine_position() {
    use crate::app::sim_machine_pose as smp;
    use crate::app::state::RibbonTab;
    let c = DVec3::new(0.0, 0.0, 10.0);
    let mut s = bar_on_rotary(90.0, Some(c));
    let turned = bar_bore_at(&s, 90.0);
    assert!(turned.toolpath_id.is_some());
    s.cam.active_toolpath = turned.toolpath_id;
    // Not in the Simulation tab and nothing selected: upright (the active
    // path drives the view only in Simulation).
    s.ribbon_tab = RibbonTab::Planen;
    s.cam_engine.selected_operation = None;
    s.cam_engine.selected_feature = None;
    s.cam_engine.selected_setup = None;
    smp::frame(&mut s, 0.0);
    assert_eq!(s.viewport.camera.machine_pose, DMat4::IDENTITY);
    assert!(smp::label(&s).is_none());
    // Simulation: turns within TURN_SECS, approach → +Z.
    s.ribbon_tab = RibbonTab::Simulation;
    assert!(smp::frame(&mut s, 1.0));
    assert!(!smp::frame(&mut s, 1.0 + smp::TURN_SECS));
    let m = s.viewport.camera.machine_pose;
    assert!(m.transform_vector3(turned.approach.normalize()).abs_diff_eq(DVec3::Z, 1e-9), "{m:?}");
    let world_c = s.cam_engine.wcs.frame(crate::cam::wcs::WcsSlot::G54).wcs_to_world(c);
    assert!(m.transform_point3(world_c).abs_diff_eq(world_c, 1e-9));
    assert_eq!(smp::label(&s).as_deref(), Some("A 90°"));
    // A path in an upright setup: back to identity.
    if let Some(up) = s.cam_engine.operations.iter().find(|o| {
        o.toolpath_id.is_some() && o.setup_id.and_then(|sid| s.cam_engine.setup(sid)).and_then(|x| x.rotary_position).is_none_or(|p| p.angle_deg.abs() < 1e-9)
    }) {
        s.cam.active_toolpath = up.toolpath_id;
        smp::frame(&mut s, 5.0);
        smp::frame(&mut s, 5.0 + smp::TURN_SECS);
        assert_eq!(s.viewport.camera.machine_pose, DMat4::IDENTITY);
    }
}


/// Auto-Plan progress card (accepted 2026-12-07): in the app the ribbon asks
/// for the plan, a worker makes it while the features are counted, and the
/// result equals the plan made at once.
#[test]
fn auto_plan_on_the_worker_equals_the_plan_at_once() {
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/fig8.step");
    let mut direct = load(&p, None).unwrap();
    crate::app::commands::run_auto_plan(&mut direct);
    let mut s = load(&p, None).unwrap();
    s.async_plan = true;
    crate::app::commands::run_auto_plan(&mut s);
    assert!(s.plan_requested && s.cam_engine.operations.is_empty(), "only asked for");
    let mut run = crate::app::plan_progress::PlanRun::start(&mut s, 0.0).expect("starts");
    let t0 = std::time::Instant::now();
    while run.busy() {
        assert!(t0.elapsed().as_secs() < 60, "worker hangs");
        std::thread::sleep(std::time::Duration::from_millis(2));
        run.poll(&mut s, 0.1);
    }
    let kinds = |s: &AppState| s.cam_engine.operations.iter().map(|o| (o.kind, o.feature_id, o.tool_id, o.setup_id)).collect::<Vec<_>>();
    assert!(!direct.cam_engine.operations.is_empty());
    assert_eq!(kinds(&s), kinds(&direct));
    assert_eq!(s.cam_engine.setups.len(), direct.cam_engine.setups.len());
    assert_eq!(s.status, direct.status);
    let feas = |s: &AppState| s.cam_engine.operations.iter().map(|o| o.feasibility.clone()).collect::<Vec<_>>();
    assert_eq!(format!("{:?}", feas(&s)), format!("{:?}", feas(&direct)));
}

/// „Bahnen berechnen“ on the worker (accepted 2026-12-07): the session goes
/// to the worker and comes back with the same paths as made at once; the
/// progress counts the jobs.
#[test]
fn paths_on_the_worker_equal_the_paths_at_once() {
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/Milling-test.step");
    let prep = || {
        let mut s = load(&p, None).unwrap();
        let bb = crate::app::commands::stock_aabb_from_model(&s).unwrap();
        s.cam.set_stock_from_aabb(&mut s.scene, bb, 2.0).unwrap();
        crate::app::commands::run_auto_plan(&mut s);
        s
    };
    let mut direct = prep();
    let r = direct.cam.generate_planned_toolpaths_ex(&mut direct.cam_engine, &mut direct.scene, direct.document.as_ref());
    let direct_status = r.unwrap();
    let mut s = prep();
    s.async_plan = true;
    let mut d = crate::app::commands::NativeDialogs;
    let mut ctx = crate::app::commands::CommandCtx::new(&mut d, false);
    crate::app::commands::run("plan.toolpaths", &mut s, &mut ctx);
    assert!(s.paths_requested && s.cam.toolpaths.is_empty(), "only asked for");
    let mut run = crate::app::plan_progress::PathsRun::start(&mut s, 0.0);
    assert!(s.document.is_none() && s.cam_engine.operations.is_empty(), "session on the worker");
    let t0 = std::time::Instant::now();
    while run.busy() {
        assert!(t0.elapsed().as_secs() < 300, "worker hangs");
        std::thread::sleep(std::time::Duration::from_millis(5));
        run.poll(&mut s, 1.0);
    }
    assert!(s.document.is_some() && s.cam.gen_progress.is_none());
    assert_eq!(s.status, direct_status);
    let paths = |s: &AppState| {
        s.cam_engine
            .operations
            .iter()
            .map(|o| (o.id, format!("{:?}", o.feasibility), o.toolpath_id.and_then(|t| s.cam.toolpaths.get(&t)).map(|tp| tp.points.len())))
            .collect::<Vec<_>>()
    };
    assert_eq!(paths(&s), paths(&direct));
    assert!(s.cam.toolpaths.len() > 0);
}

/// fig8 on a machine with a configured A axis (accepted 2026-12-08):
/// - the part lies on the table (not clamped in the chuck): no setup in a
///   rotary position — the underside is a finding „nicht im Futter gespannt“;
/// - with rotary positions allowed, the underside A 180° between the top
///   facing and the bores: the bores and the contour still see the faced
///   top (Z 20, not the raw stock at Z 22) and get their paths.
#[test]
fn fig8_rotary_axis_part_on_table_and_turned_setup() {
    use crate::cam::machine_kinematics::{RotaryAxis, RotaryAxisName, RotaryConfig};
    use crate::cam::operations::OperationKind as K;
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/fig8.step");
    let rotary = RotaryConfig::Configured(RotaryAxis {
        name: RotaryAxisName::A,
        axis_machine: DVec3::X,
        limits_deg: Some((-180.0, 180.0)),
        center_wcs: Some(DVec3::ZERO),
        reversed: false,
        chuck: None,
    });
    let plan = |allow_turn: bool| {
        let mut s = load_with(&p, None, |s| {
            s.cam_engine.machine_kinematics.rotary = rotary;
            s.cam_engine.machine_kinematics.postprocessor_rotary_output = true;
            s.cam.tool_library.machine.kinematics = s.cam_engine.machine_kinematics;
        })
        .unwrap();
        assert!(s.cam_engine.machine_kinematics.part_off_axis, "no mount: the part lies on the table");
        s.cam_engine.machine_kinematics.part_off_axis = !allow_turn;
        crate::app::commands::create_stock_from_spec(&mut s).unwrap();
        for cmd in ["plan.auto", "plan.toolpaths"] {
            let mut d = NoDialogs;
            let mut ctx = crate::app::commands::CommandCtx::new(&mut d, false);
            crate::app::commands::run(cmd, &mut s, &mut ctx);
        }
        s
    };
    let path_of = |s: &AppState, k: K| {
        let ops: Vec<_> = s.cam_engine.operations.iter().filter(|o| o.kind == k).collect();
        assert!(!ops.is_empty(), "{k:?}");
        ops.iter().all(|o| o.toolpath_id.is_some())
    };
    let findings = |s: &AppState| s.cam_engine.machine_findings.iter().map(|m| format!("{} — {}", m.feature_name, m.reason)).collect::<Vec<_>>();

    let s = plan(false);
    assert_eq!(s.cam_engine.setups.len(), 1, "{:?}", s.cam_engine.setups.iter().map(|x| x.name.clone()).collect::<Vec<_>>());
    assert!(findings(&s).iter().any(|f| f.contains("nicht im Futter")), "{:?}", findings(&s));
    for k in [K::Drilling, K::ContourMilling] {
        assert!(path_of(&s, k), "{k:?}: {:?}", findings(&s));
    }

    let s = plan(true);
    assert_eq!(s.cam_engine.setups.len(), 2, "the underside in A 180°");
    for k in [K::Drilling, K::ContourMilling] {
        assert!(path_of(&s, k), "{k:?} after the turned setup: {:?}", findings(&s));
    }
}

/// The rotary axis turned on the table (chuck menu, 90° steps): along −Y it
/// is a B axis; the bar is clamped along it and gets its round stock on it.
#[test]
fn bar_clamped_on_an_axis_along_minus_y() {
    use crate::cam::machine_kinematics::{axis_name_for, RotaryAxis, RotaryChuck, RotaryConfig};
    let u = -DVec3::Y;
    let chuck = RotaryChuck { axis_height: 80.0, axis_cross: 0.0, face_pos: -150.0, chuck_d: 100.0, body_len: 55.0, jaw_len: 30.0, on_table: true };
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/engraved_cylinder.step");
    let mut s = load_with(&p, None, |s| {
        s.cam_engine.machine_kinematics.rotary = RotaryConfig::Configured(RotaryAxis {
            name: axis_name_for(u),
            axis_machine: u,
            limits_deg: Some((-180.0, 180.0)),
            center_wcs: None,
            reversed: false,
            chuck: Some(chuck),
        });
        s.cam_engine.machine_kinematics.postprocessor_rotary_output = true;
        s.cam.tool_library.machine.kinematics = s.cam_engine.machine_kinematics;
        s.stock_spec = crate::cam::stock_spec::StockSpec {
            form: crate::cam::stock_spec::StockForm::Round,
            radial: 1.0,
            z_neg: 0.0,
            z_pos: 2.0,
            ..Default::default()
        };
    })
    .unwrap();
    let (change, mount) = crate::app::part_pose::mount_on_rotary_pose(&s, 10.0, false).unwrap();
    assert!(s.request_repose(change, |_| true));
    s.pending_mount = Some(mount);
    let (path, pose, _) = s.pending_reimport.take().unwrap();
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import_posed(&path, 0.2, Some(pose)).unwrap();
    s.apply_import(doc, scene, Some(pose));
    crate::app::commands::create_stock_from_spec(&mut s).unwrap();
    let st = s.cam.stock.clone().unwrap();
    let crate::cam::stock::StockShape::Cylinder { center, radius, axis, .. } = st.shape else { panic!("{:?}", st.shape) };
    assert!(axis.abs().abs_diff_eq(DVec3::Y, 1e-9), "stock along the B axis: {axis}");
    assert!((radius - 26.0).abs() < 0.05, "Ø50 bar + 1 mm: r {radius}");
    assert!(center.x.abs() < 1e-6 && (center.z - 80.0).abs() < 1e-6, "on the rotary axis: {center:?}");
    // The chuck face lies at y = +150 (face_pos along −Y); the part sits
    // 10 mm deep in the 30 mm jaws and sticks out towards −Y.
    let bb = s.cam.stock_aabb().unwrap();
    assert!(bb.max.y <= 150.0 + 1e-6, "not into the chuck body: {bb:?}");
    assert!(bb.max.y >= 150.0 - 30.0 - 1e-6, "held in the jaws: {bb:?}");
    assert!(bb.min.y < 150.0 - 30.0 - 20.0, "sticks out towards −Y: {bb:?}");
}

/// 2026-12-09: the engraved bar in the chuck of a B axis about −Y without
/// travel limits (endless), tools in an ER20 collet straight in the spindle
/// (nut Ø35, housing Ø80). All four engravings are planned; neither the path
/// check nor the live check of the simulation finds a collision: the holder
/// is checked step by step along the tool axis of each setup (not as one
/// Ø81 cylinder standing on +Z in the part frame), table and work envelope
/// are turned back into the part frame, "below the stock" is along the axis.
#[test]
fn engraved_bar_in_b_chuck_er20_no_false_collisions() {
    use crate::cam::machine_kinematics::{RotaryAxis, RotaryAxisName, RotaryChuck, RotaryConfig};
    let chuck = RotaryChuck { axis_height: 50.0, axis_cross: 0.0, face_pos: -395.0, chuck_d: 100.0, body_len: 55.0, jaw_len: 30.0, on_table: true };
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/engraved_cylinder.step");
    let mut s = load_with(&p, None, |s| {
        let lib = &mut s.cam.tool_library;
        lib.machine.spindle_mount = crate::cam::holder_catalog::SpindleMount::DirectEr20;
        lib.machine.spindle_housing_d = 80.0;
        lib.machine.spindle_nose_len = 35.0;
        lib.machine.spindle_housing_len = 200.0;
        lib.default_holder = "Spindel ER20 (Spannmutter)".into();
        let mut t = lib.tools.iter().find(|t| t.kind == crate::cam::tool::ToolKind::EndMill).expect("end mill").clone();
        t.number = 99;
        t.name = "VHM Ø1".into();
        t.diameter = 1.0;
        t.corner_radius = 0.0;
        t.flute_length = 3.0;
        t.overall_length = 40.0;
        lib.tools.push(t);
        lib.machine.kinematics.rotary = RotaryConfig::Configured(RotaryAxis {
            name: RotaryAxisName::B,
            axis_machine: -DVec3::Y,
            limits_deg: None,
            center_wcs: Some(DVec3::ZERO),
            reversed: false,
            chuck: Some(chuck),
        });
        lib.machine.kinematics.postprocessor_rotary_output = true;
        s.cam_engine.machine_kinematics = lib.machine.kinematics;
    })
    .unwrap();
    let (change, mount) = crate::app::part_pose::mount_on_rotary_pose(&s, 10.0, false).unwrap();
    assert!(s.request_repose(change, |_| true));
    s.pending_mount = Some(mount);
    let (path, pose, _) = s.pending_reimport.take().unwrap();
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import_posed(&path, 0.2, Some(pose)).unwrap();
    s.apply_import(doc, scene, Some(pose));
    crate::app::commands::create_stock_from_spec(&mut s).unwrap();
    for cmd in ["plan.auto", "plan.toolpaths"] {
        crate::app::commands::run(cmd, &mut s, &mut crate::app::commands::CommandCtx::new(&mut NoDialogs, false));
    }
    let engr: Vec<_> = s
        .cam_engine
        .operations
        .iter()
        .filter(|o| o.kind == crate::cam::OperationKind::Engraving)
        .filter_map(|o| o.toolpath_id)
        .collect();
    assert_eq!(engr.len(), 4, "{}", s.status);
    for tid in engr {
        s.cam.active_toolpath = Some(tid);
        s.cam.sync_tool_from_pose_t(&mut s.scene);
        let rep = s.cam.scan_active_path_collisions(Some(&s.cam_engine), &s.scene, false).unwrap();
        assert!(rep.hits.is_empty(), "path check: {}", rep.summary());
        // As the app: rest material shown, the field follows the slider.
        s.cam.show_remaining_mesh = true;
        for k in 0..=40 {
            s.cam.playback.progress = k as f64 / 40.0;
            s.cam.sync_heightfield(&mut s.scene);
            s.cam.sync_tool_pose_in(&mut s.scene, Some(&s.cam_engine));
            assert_eq!(s.cam.collision, None, "live check at {k}/40");
        }
    }
}

/// Accepted 2026-12-09: the end face of a bar on the rotary axis (normal
/// along the axis, square to the spindle) is faced in its clamping with the
/// flank — Seitenplanen from above: levels down the whole stock height, the
/// rows beside the stock at both ends, the last row with the flank on the
/// face; it never cuts into the part and exports.
#[test]
fn end_face_of_a_bar_on_the_axis_is_side_faced() {
    use crate::cam::toolpath::MotionType;
    let mut s = part_on_rotary_with("testdata/engraved_cylinder.step", 0.0, Some(DVec3::ZERO), |s| {
        // Round stock 3 mm longer at the free end (+X).
        s.stock_spec = crate::cam::stock_spec::StockSpec {
            form: crate::cam::stock_spec::StockForm::Round,
            radial: 0.0,
            z_neg: 0.0,
            z_pos: 3.0,
            ..Default::default()
        };
    });
    let stock = s.cam.stock.clone().expect("stock");
    assert!((stock.aabb.max.x - 53.0).abs() < 1e-3, "{:?}", stock.aabb);
    let top = s.cam_engine.setups.iter().find(|x| x.tool_axis().z > 0.99).map(|x| x.id).expect("setup from above");
    let end = s
        .cam_engine
        .features
        .iter()
        .find(|f| f.kind == FeatureKind::PlanarFace && f.orientation.x > 0.99)
        .map(|f| f.id)
        .expect("end face +X");
    s.cam_engine.operations.clear();
    for x in &mut s.cam_engine.setups {
        x.operation_ids.clear();
    }
    s.cam_engine.select_feature_only(end);
    s.cam_engine.selected_setup = Some(top);
    let mut d = NoDialogs;
    crate::app::commands::run("strat.side_face", &mut s, &mut crate::app::commands::CommandCtx::new(&mut d, false));
    crate::app::commands::run("plan.toolpaths", &mut s, &mut crate::app::commands::CommandCtx::new(&mut d, false));
    let op = s.cam_engine.operations.iter().find(|o| o.kind == crate::cam::OperationKind::SideFacing).expect("side facing op");
    assert_ne!(op.feasibility, crate::cam::feasibility::FeasibilityStatus::Infeasible, "{:?}", op.strategy_notes);
    assert!((op.approach - DVec3::Z).length() < 1e-9);
    let tool = s.cam.tools.get(&op.tool_id.expect("tool")).expect("tool spec").clone();
    let r = tool.diameter * 0.5;
    let tp = s.cam.toolpaths.get(&op.toolpath_id.unwrap_or_else(|| panic!("no path: {:?}", op.strategy_notes))).expect("path");
    let feeds: Vec<DVec3> = tp.points.iter().filter(|p| p.motion == MotionType::Feed).map(|p| p.position).collect();
    assert!(!feeds.is_empty());
    // Never into the part: the flank at most on the face plane x = 50.
    let min_x = feeds.iter().map(|p| p.x).fold(f64::INFINITY, f64::min);
    assert!((min_x - (50.0 + r)).abs() < 1e-6, "last row flank on the face: {min_x} (r {r})");
    // Down the whole stock height, and every row starts and ends beside it.
    let min_z = feeds.iter().map(|p| p.z).fold(f64::INFINITY, f64::min);
    assert!((min_z + 25.0).abs() < 1e-3, "{min_z}");
    let y_ends = feeds.iter().map(|p| p.y.abs()).fold(0.0, f64::max);
    assert!(y_ends >= 25.0 + r + tool.diameter - 1e-6, "{y_ends}");
    // Every descent runs beside the stock.
    for w in tp.points.windows(2) {
        let (a, b) = (w[0].position, w[1].position);
        if b.z < a.z - 1e-9 && b.z < 25.0 {
            assert!(b.y.abs() > 25.0 + r, "descent at {b:?}");
        }
    }
    let prog = export_program(&mut s).unwrap_or_else(|| panic!("export refused: {}", s.status));
    assert!(prog.contains("G1"), "{prog}");
}

/// Abwickeln in a block (2026-12-10): the Auto-Plan plans the three mantle
/// features of the shaft with Abwickeln; in a rectangular block each cut
/// runs where block stands over its layer (not in the air beside its
/// faces); no 3-axis engagement note on the turning path; the program goes
/// out. Not clamped: the Auto-Plan says to clamp first, the tile refuses
/// in a window.
#[test]
fn auto_plan_wraps_the_mantle_features_in_a_block() {
    use crate::cam::toolpath::MoveRole;
    let mut s = part_on_rotary_with("testdata/wrap_cylinder.step", 0.0, Some(DVec3::ZERO), |s| {
        s.stock_spec = crate::cam::stock_spec::StockSpec { z_neg: 2.0, ..Default::default() };
    });
    let stock = s.cam.stock.clone().expect("stock");
    assert!(!matches!(stock.shape, crate::cam::stock::StockShape::Cylinder { .. }), "{:?}", stock.shape);
    // Without the mantle cut before them (its own test below).
    for o in s.cam_engine.operations.iter_mut().filter(|o| o.kind == crate::cam::OperationKind::MantleClearing) {
        o.enabled = false;
    }
    s.cam_engine.recompute_order();
    let mut d = NoDialogs;
    crate::app::commands::run("plan.toolpaths", &mut s, &mut crate::app::commands::CommandCtx::new(&mut d, false));
    let ops: Vec<_> = s.cam_engine.operations.iter().filter(|o| o.kind == crate::cam::OperationKind::Wrapping).cloned().collect();
    assert_eq!(ops.len(), 3, "{}", s.status);
    let prefix = crate::i18n::tr(crate::cam::engagement_angle::NOTE_PREFIX_KEY);
    for op in &ops {
        assert!(!op.strategy_notes.iter().any(|n| n.starts_with(&prefix)), "{}: {:?}", op.name, op.strategy_notes);
        let feat = s.cam_engine.feature(op.feature_id).unwrap().clone();
        let job = s.cam_engine.wrap_job(&feat, Some(&stock)).expect("wrap job");
        assert!(job.material.is_some(), "{}", feat.name);
        let r = s.cam.tools.get(&op.tool_id.unwrap()).unwrap().diameter * 0.5;
        let tp = s.cam.toolpaths.get(&op.toolpath_id.unwrap_or_else(|| panic!("{}: no path: {:?}", feat.name, op.strategy_notes))).expect("path");
        let w = job.axis;
        let mut air = 0;
        let cuts: Vec<_> = tp.points.iter().filter(|p| p.role == MoveRole::Cut).collect();
        for p in &cuts {
            let (u, phi, rho) = w.cylindrical(p.position);
            if rho <= job.geom.outer_radius + 1e-6 {
                continue;
            }
            // Block within reach (the run widened by r, the map's cells).
            let reach = 2.0 * r + 1.5;
            let near = (-4..=4).any(|i| {
                (-20..=20).any(|k| {
                    let q = w.point_at(u + reach * i as f64 / 4.0, phi + reach / rho * k as f64 / 20.0, rho + 0.01);
                    stock.contains_world(q)
                })
            });
            if !near {
                air += 1;
            }
        }
        assert_eq!(air, 0, "{}: {air} of {} cuts in the air", feat.name, cuts.len());
        // The floor over the feature's whole angle (the ring groove was cut
        // on half its round only).
        if job.geom.full_round {
            let sectors: std::collections::BTreeSet<i64> = cuts
                .iter()
                .map(|p| w.cylindrical(p.position))
                .filter(|q| (q.2 - job.geom.floor_radius).abs() < 1e-6)
                .map(|q| (q.1.to_degrees().rem_euclid(360.0) / 20.0) as i64)
                .collect();
            assert_eq!(sectors.len(), 18, "{}: floor only at {sectors:?} × 20°", feat.name);
        }
    }
    let prog = export_program(&mut s).unwrap_or_else(|| panic!("export refused: {}", s.status));
    assert!(prog.lines().any(|l| l.starts_with("G1 ") && l.contains(" A")), "{prog}");
    // Not clamped on the axis.
    s.cam_engine.machine_kinematics.part_off_axis = true;
    let mut d = NoDialogs;
    crate::app::commands::run("plan.auto", &mut s, &mut crate::app::commands::CommandCtx::new(&mut d, false));
    assert!(!s.cam_engine.operations.iter().any(|o| o.kind == crate::cam::OperationKind::Wrapping));
    let hint: String = t!("commands.wrap_clamp_first", n = 3).into();
    assert!(s.status.contains(&hint), "{}", s.status);
    let f = s.cam_engine.features.iter().find(|f| f.kind == FeatureKind::Wrapped).map(|f| f.id).unwrap();
    s.cam_engine.select_feature_only(f);
    crate::app::commands::run("strat.wrap", &mut s, &mut crate::app::commands::CommandCtx::new(&mut d, false));
    assert!(s.show_error_modal && s.error_title.is_some(), "{}", s.status);
    let why: String = t!("wrap.part_off_axis").into();
    assert!(s.error.as_deref().is_some_and(|e| e.contains(&why)), "{:?}", s.error);
}

/// The bar of the simulation shows the point as the program writes it with the
/// axis at `a_deg` (centre `c` in G54).
fn assert_shown_as_programmed(s: &AppState, at: DVec3, a_deg: f64, c: DVec3) {
    assert!(s.cam.show_wcs);
    let base = *s.cam_engine.wcs.frame(crate::cam::wcs::WcsSlot::G54);
    let nc = crate::cam::nc_program::offset_frame_on_axis(&base, DVec3::X, c, a_deg).world_to_wcs(at);
    let shown = crate::ui::cam_panel::shown_tool_position(s, at);
    assert!(shown.abs_diff_eq(nc, 1e-6), "A {a_deg}: shown {shown:?}, program {nc:?}");
}

/// 2026-12-31: Z in the simulation bar swung through the part with every turn
/// of the rotary axis (the point on the part as modelled was shown).
#[test]
fn simulation_shows_z_of_the_machine_in_a_turned_setup() {
    let c = DVec3::new(0.0, 0.0, 10.0);
    let mut s = bar_on_rotary(90.0, Some(c));
    s.cam.show_wcs = true;
    let op = bar_bore_at(&s, 90.0);
    s.cam.active_toolpath = op.toolpath_id;
    let pts: Vec<DVec3> = s.cam.active_path().expect("path").points.iter().map(|p| p.position).collect();
    let mut turned = false;
    for p in pts {
        assert_shown_as_programmed(&s, p, 90.0, c);
        turned |= (crate::ui::cam_panel::shown_position(&s, p).z - crate::ui::cam_panel::shown_tool_position(&s, p).z).abs() > 1.0;
    }
    assert!(turned, "the turn matters here");
}

/// Abwickeln (accepted 2026-12-09): the three features in the mantle of
/// the shaft on the A axis are planned with the tile, each path turns the
/// axis (every point an angle) with the tool radial, inside the feature.
#[test]
fn shaft_mantle_features_are_wrapped_on_the_rotary_axis() {
    use crate::cam::toolpath::MotionType;
    let mut s = part_on_rotary_with("testdata/wrap_cylinder.step", 0.0, Some(DVec3::ZERO), |_| {});
    let wrapped: Vec<_> = s.cam_engine.features.iter().filter(|f| f.kind == FeatureKind::Wrapped).map(|f| f.id).collect();
    assert_eq!(wrapped.len(), 3, "{:?}", s.cam_engine.features.iter().map(|f| f.name.clone()).collect::<Vec<_>>());
    s.cam_engine.operations.clear();
    for x in &mut s.cam_engine.setups {
        x.operation_ids.clear();
    }
    let mut d = NoDialogs;
    for f in &wrapped {
        s.cam_engine.select_feature_only(*f);
        crate::app::commands::run("strat.wrap", &mut s, &mut crate::app::commands::CommandCtx::new(&mut d, false));
    }
    crate::app::commands::run("plan.toolpaths", &mut s, &mut crate::app::commands::CommandCtx::new(&mut d, false));
    let ops: Vec<_> = s.cam_engine.operations.iter().filter(|o| o.kind == crate::cam::OperationKind::Wrapping).cloned().collect();
    assert_eq!(ops.len(), 3, "{}", s.status);
    for op in &ops {
        let feat = s.cam_engine.feature(op.feature_id).unwrap().clone();
        let g = feat.wrap.clone().unwrap();
        let job = s.cam_engine.wrap_job(&feat, s.cam.stock.as_ref()).expect("wrap job");
        let top = job.stock_radius.max(g.outer_radius);
        let tp = s.cam.toolpaths.get(&op.toolpath_id.unwrap_or_else(|| panic!("{}: no path: {:?} {}", feat.name, op.strategy_notes, s.status))).expect("path");
        assert!(tp.points.iter().all(|p| p.rotary_deg.is_some()), "{}", feat.name);
        for p in tp.points.iter().filter(|p| p.motion == MotionType::Feed) {
            let d = p.position - g.axis_point;
            let rho = (d - g.axis_dir * d.dot(g.axis_dir)).length();
            assert!(rho >= g.floor_radius - 1e-6 && rho <= top + 0.5 + 1e-6, "{}: ρ {rho} (top {top})", feat.name);
        }
    }
    // Simulation: the part turns with the playback position, the tool stands
    // vertical on the machine, its material is gone, and nothing is reported.
    s.cam.show_wcs = true;
    s.ribbon_tab = crate::app::state::RibbonTab::Simulation;
    for op in &ops {
        s.cam.active_toolpath = op.toolpath_id;
        s.cam.active_tool = op.tool_id.or(s.cam.active_tool);
        s.cam.playback_cumulative = false;
        s.cam.playback.progress = 0.0;
        s.cam.rebuild_heightfield(true);
        let full = s.cam.rest3d.as_ref().unwrap().removed_volume_mm3();
        let mut angles = Vec::new();
        for (k, progress) in [0.0, 0.3, 0.6, 0.61, 1.0].into_iter().enumerate() {
            s.cam.playback.progress = progress;
            // The path change turns softly: let it finish.
            let now = 10.0 * k as f64;
            crate::app::sim_machine_pose::frame(&mut s, now);
            if k == 0 {
                crate::app::sim_machine_pose::frame(&mut s, now + 5.0);
                crate::app::sim_machine_pose::frame(&mut s, now + 6.0);
            }
            let pose = s.cam.current_pose().unwrap();
            let a = pose.rotary_deg.expect("angle");
            let cam = &s.viewport.camera;
            let up = cam.machine_pose.transform_vector3(pose.axis);
            assert!(up.abs_diff_eq(DVec3::Z, 1e-6), "{} at {progress}: A {a}, tool {up:?}", op.name);
            assert!(cam.tool_pose.abs_diff_eq(cam.machine_pose, 1e-6), "{} at {progress}", op.name);
            assert_shown_as_programmed(&s, pose.position, a, DVec3::ZERO);
            angles.push(a);
        }
        assert!(angles.iter().any(|a| (a - angles[0]).abs() > 1.0), "{angles:?}");
        s.cam.rebuild_heightfield(false);
        let cut = s.cam.rest3d.as_ref().unwrap().removed_volume_mm3();
        assert!(cut > full + 1.0, "{}: removed {full} → {cut}", op.name);
        let report = s.cam.scan_active_path_collisions(Some(&s.cam_engine), &s.scene, false).unwrap();
        assert!(report.hits.is_empty(), "{}: {:?}", op.name, report.hits);
    }
    // The program: the axis released (not clamped), A words, inverse time.
    let prog = export_program(&mut s).unwrap_or_else(|| panic!("export refused: {}", s.status));
    assert!(prog.contains("G93\n") && prog.contains("G94\n"), "{prog}");
    assert!(prog.lines().any(|l| l.starts_with("G1 ") && l.contains(" A") && l.contains(" F")), "{prog}");
}

/// Highest rest material [mm from the axis] at `u` along it after every
/// path of the plan, in 5° steps.
fn rest_radius_after_plan(s: &mut AppState, w: &crate::cam::wrap::WrapAxis, us: &[f64]) -> Vec<f64> {
    let last = s.cam_engine.operation_order.iter().rev().filter_map(|i| s.cam_engine.operation(*i)).find_map(|o| o.toolpath_id);
    s.cam.active_toolpath = last;
    s.cam.playback_cumulative = true;
    s.cam.playback.progress = 1.0;
    s.cam.rebuild_heightfield(true);
    let v = s.cam.rest3d.as_ref().unwrap();
    us.iter()
        .map(|u| {
            (0..72)
                .map(|k| {
                    let phi = (k as f64 * 5.0).to_radians();
                    (0..500).map(|i| 50.0 - i as f64 * 0.1).find(|r| v.contains_world(w.point_at(*u, phi, *r))).unwrap_or(0.0)
                })
                .fold(0.0, f64::max)
        })
        .collect()
}

/// Mantel abtragen (accepted 2026-12-10): the Auto-Plan takes the stock over
/// the shaft off first — a block and a thicker bar —, the grooves then start
/// at the finished mantle (Ø50) instead of the stock; all goes out as one
/// program. Without the mantle's path the grooves are not exported; a bar of
/// the finished diameter needs no mantle.
#[test]
fn auto_plan_clears_the_mantle_before_the_grooves() {
    use crate::cam::OperationKind as K;
    use crate::cam::stock_spec::{StockForm, StockSpec};
    use crate::cam::toolpath::MotionType;
    for (name, spec) in [
        ("block", StockSpec { z_neg: 2.0, ..Default::default() }),
        ("bar", StockSpec { form: StockForm::Round, ..Default::default() }),
    ] {
        let mut s = part_on_rotary_with("testdata/wrap_cylinder.step", 0.0, Some(DVec3::ZERO), |s| s.stock_spec = spec.clone());
        let order: Vec<_> = s.cam_engine.operation_order.iter().filter_map(|i| s.cam_engine.operation(*i)).cloned().collect();
        let kinds: Vec<_> = order.iter().map(|o| o.kind).collect();
        assert_eq!(kinds, [K::MantleClearing, K::Wrapping, K::Wrapping, K::Wrapping], "{name}: {}", s.status);
        let mut w = None;
        for o in &order {
            let tp = &s.cam.toolpaths[&o.toolpath_id.unwrap_or_else(|| panic!("{name} {}: no path {:?}", o.name, o.strategy_notes))];
            let axis = tp.rotary.unwrap();
            w = Some(axis);
            let top = tp.points.iter().filter(|p| p.motion == MotionType::Feed).map(|p| axis.cylindrical(p.position).2).fold(0.0, f64::max);
            let low = tp.points.iter().map(|p| axis.cylindrical(p.position).2).fold(f64::INFINITY, f64::min);
            if o.kind == K::MantleClearing {
                assert!((low - 25.0).abs() < 1e-6, "{name}: mantle down to {low}");
            } else {
                assert!(top <= 25.5 + 1e-6, "{name} {}: cuts from {top}", o.name);
            }
        }
        let cell = 2.0;
        let rest = rest_radius_after_plan(&mut s, &w.unwrap(), &[-48.0, -20.0, 18.0, 35.0, 48.0]);
        assert!(rest.iter().all(|r| *r < 25.0 + cell), "{name}: rest {rest:?}");
        let prog = export_program(&mut s).unwrap_or_else(|| panic!("{name}: export refused: {}", s.status));
        assert!(prog.lines().any(|l| l.starts_with("G1 ") && l.contains(" A")), "{prog}");
        // The mantle's path gone: the grooves stay in.
        let m = order[0].id;
        s.cam.outdated_ops.insert(m);
        assert!(export_program(&mut s).is_none(), "{name}");
    }
    let s = part_on_rotary_with("testdata/wrap_cylinder.step", 0.0, Some(DVec3::ZERO), |s| {
        s.stock_spec = StockSpec { form: StockForm::Round, radial: 0.0, ..Default::default() };
    });
    assert!(!s.cam_engine.operations.iter().any(|o| o.kind == K::MantleClearing), "{}", s.status);
    assert!(!s.cam_engine.features.iter().any(|f| f.kind == FeatureKind::Mantle));
}

/// `engraved_cylinder` on the A axis in a bar `radial` thicker, with a Ø1
/// end mill in the tool table.
fn engraved_in_a_bar(radial: f64) -> AppState {
    use crate::cam::stock_spec::{StockForm, StockSpec};
    part_on_rotary_with("testdata/engraved_cylinder.step", 0.0, Some(DVec3::ZERO), |s| {
        s.stock_spec = StockSpec { form: StockForm::Round, radial, ..Default::default() };
        let lib = &mut s.cam.tool_library;
        let mut t = lib.tools.iter().find(|t| t.kind == crate::cam::tool::ToolKind::EndMill).expect("end mill").clone();
        (t.number, t.name, t.diameter, t.corner_radius) = (99, "VHM Ø1".into(), 1.0, 0.0);
        t.flute_length = 3.0;
        t.overall_length = 40.0;
        lib.tools.push(t);
    })
}

/// 2026-12-26: a shaft with engravings only (no wrapped feature) in a bar
/// 2 mm thicker got no Mantel abtragen, and the Ø1 cutter went through the
/// 2 mm. The Auto-Plan takes the stock off first, the four engravings start
/// at the finished mantle (Ø50); without the mantle's path they do not go
/// out, and planned again they start at the bar.
#[test]
fn auto_plan_clears_the_mantle_before_the_engravings() {
    use crate::cam::OperationKind as K;
    use crate::cam::toolpath::MotionType;
    // Highest sideways feed of each engraving, along its approach.
    let tops = |s: &AppState| -> Vec<f64> {
        let ops = s.cam_engine.operations.iter().filter(|o| o.kind == K::Engraving);
        ops.map(|o| {
            let up = s.cam_engine.feature(o.feature_id).unwrap().orientation;
            let tp = &s.cam.toolpaths[&o.toolpath_id.unwrap_or_else(|| panic!("no path {:?}", o.strategy_notes))];
            tp.points
                .windows(2)
                .filter(|w| w[1].motion == MotionType::Feed && (w[1].position - w[0].position).reject_from_normalized(up).length() > 1e-6)
                .map(|w| w[1].position.dot(up).max(w[0].position.dot(up)))
                .fold(f64::NEG_INFINITY, f64::max)
        })
        .collect()
    };
    let mut s = engraved_in_a_bar(2.0);
    let order: Vec<_> = s.cam_engine.operation_order.iter().filter_map(|i| s.cam_engine.operation(*i)).map(|o| (o.id, o.kind)).collect();
    let kinds: Vec<_> = order.iter().map(|o| o.1).collect();
    assert_eq!(kinds, [K::MantleClearing, K::Engraving, K::Engraving, K::Engraving, K::Engraving], "{}", s.status);
    let on_mantle = tops(&s);
    assert!(on_mantle.iter().all(|t| *t <= 25.0 + 1e-6 && *t > 24.5), "{on_mantle:?}");
    let prog = export_program(&mut s).unwrap_or_else(|| panic!("export refused: {}", s.status));
    assert!(prog.lines().any(|l| l.starts_with("G1 ") && l.contains(" A")), "the mantle turns the axis");
    // The mantle's path gone: the engravings stay in.
    s.cam.outdated_ops.insert(order[0].0);
    assert!(export_program(&mut s).is_none());
    // Without the mantle: from the bar again.
    s.cam_engine.operation_mut(order[0].0).unwrap().enabled = false;
    s.cam_engine.recompute_order();
    let mut d = NoDialogs;
    crate::app::commands::run("plan.toolpaths", &mut s, &mut crate::app::commands::CommandCtx::new(&mut d, false));
    let from_bar = tops(&s);
    assert!(from_bar.iter().all(|t| *t > 26.5), "{from_bar:?}");
}

/// A bar of the finished diameter needs no mantle. Not clamped on the
/// rotary axis: the Auto-Plan says so where stock stands over the shaft,
/// and says nothing where none does.
#[test]
fn auto_plan_tells_to_clamp_a_shaft_with_stock_over_it() {
    use crate::cam::OperationKind as K;
    let hint: String = t!("commands.mantle_clamp_first").into();
    let mut s = engraved_in_a_bar(0.0);
    let mantle = |s: &AppState| s.cam_engine.operations.iter().any(|o| o.kind == K::MantleClearing);
    assert!(!mantle(&s) && !s.cam_engine.features.iter().any(|f| f.kind == FeatureKind::Mantle), "{}", s.status);
    s.cam_engine.machine_kinematics.part_off_axis = true;
    for (radial, told) in [(0.0, false), (2.0, true)] {
        s.stock_spec.radial = radial;
        crate::app::commands::create_stock_from_spec(&mut s).unwrap();
        let mut d = NoDialogs;
        crate::app::commands::run("plan.auto", &mut s, &mut crate::app::commands::CommandCtx::new(&mut d, false));
        assert!(!mantle(&s));
        assert_eq!(s.status.contains(&hint), told, "{radial}: {}", s.status);
    }
}

/// The same shaft held in the chuck of the A axis: the Auto-Plan plans the
/// mantle beside the jaws before the engravings, all paths made, the
/// program goes out.
#[test]
fn auto_plan_clears_the_mantle_of_an_engraved_shaft_in_the_chuck() {
    use crate::cam::OperationKind as K;
    use crate::cam::machine_kinematics::{RotaryAxis, RotaryAxisName, RotaryChuck, RotaryConfig};
    let chuck = RotaryChuck { axis_height: 80.0, axis_cross: 0.0, face_pos: -100.0, chuck_d: 100.0, body_len: 55.0, jaw_len: 30.0, on_table: true };
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/engraved_cylinder.step");
    let mut s = load_with(&p, None, |s| {
        s.cam_engine.machine_kinematics.rotary = RotaryConfig::Configured(RotaryAxis {
            name: RotaryAxisName::A,
            axis_machine: DVec3::X,
            limits_deg: Some((-180.0, 180.0)),
            center_wcs: None,
            reversed: false,
            chuck: Some(chuck),
        });
        s.cam_engine.machine_kinematics.postprocessor_rotary_output = true;
        s.cam.tool_library.machine.kinematics = s.cam_engine.machine_kinematics;
        let lib = &mut s.cam.tool_library;
        let mut t = lib.tools.iter().find(|t| t.kind == crate::cam::tool::ToolKind::EndMill).expect("end mill").clone();
        (t.number, t.name, t.diameter, t.corner_radius) = (99, "VHM Ø1".into(), 1.0, 0.0);
        t.flute_length = 3.0;
        t.overall_length = 40.0;
        lib.tools.push(t);
    })
    .unwrap();
    s.mount_clamp_len = 12.0;
    let mut d = NoDialogs;
    let mut run = |c: &str, s: &mut AppState| crate::app::commands::run(c, s, &mut crate::app::commands::CommandCtx::new(&mut d, false));
    run("part.mount_rotary", &mut s);
    let (path, pose, _) = s.pending_reimport.take().expect("re-pose queued");
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import_posed(&path, 0.2, Some(pose)).unwrap();
    s.apply_import(doc, scene, Some(pose));
    s.cam.tool_library.machine.tool_change = crate::cam::tool_library::ToolChangeMode::M6ToolTable;
    s.stock_spec = crate::cam::stock_spec::StockSpec { form: crate::cam::stock_spec::StockForm::Round, radial: 2.0, ..Default::default() };
    crate::app::commands::create_stock_from_spec(&mut s).unwrap();
    run("plan.auto", &mut s);
    run("plan.toolpaths", &mut s);
    let ops: Vec<_> = s.cam_engine.operation_order.iter().filter_map(|i| s.cam_engine.operation(*i)).cloned().collect();
    let kinds: Vec<_> = ops.iter().map(|o| o.kind).collect();
    assert_eq!(kinds, [K::MantleClearing, K::Engraving, K::Engraving, K::Engraving, K::Engraving], "{}", s.status);
    for o in &ops {
        assert!(o.toolpath_id.is_some(), "{}: {:?}", o.name, o.strategy_notes);
    }
    // Rapids of the engravings stay out of the rest, the program goes out.
    assert!(export_program(&mut s).is_some(), "export refused: {}", s.status);
}

/// Not only engravings (2026-12-26): everything on a bar 2 mm thicker comes
/// after the mantle and starts at the finished diameter, as on a bar without
/// that stock — the same operations with a path, each from the same height.
#[test]
fn auto_plan_clears_the_mantle_before_the_cross_holes() {
    use crate::cam::OperationKind as K;
    use crate::cam::stock_spec::{StockForm, StockSpec};
    use crate::cam::toolpath::MotionType;
    // Highest feed of each operation along its approach (`None`: no path).
    let starts = |radial: f64| -> Vec<(K, i64, Option<f64>)> {
        let mut s = part_on_rotary_with("testdata/bar_cross_holes.step", 0.0, Some(DVec3::ZERO), |s| {
            s.stock_spec = StockSpec { form: StockForm::Round, radial, ..Default::default() };
        });
        let ops: Vec<_> = s.cam_engine.operation_order.iter().filter_map(|i| s.cam_engine.operation(*i)).cloned().collect();
        assert_eq!(ops[0].kind == K::MantleClearing, radial > 0.0, "{}", s.status);
        assert_eq!(ops.iter().filter(|o| o.kind == K::MantleClearing).count(), usize::from(radial > 0.0));
        let mut out: Vec<_> = ops
            .iter()
            .filter(|o| o.kind != K::MantleClearing)
            .map(|o| {
                let up = o.approach.normalize();
                let at = s.cam_engine.feature(o.feature_id).unwrap().position;
                let top = o.toolpath_id.and_then(|t| s.cam.toolpaths.get(&t)).map(|tp| {
                    tp.points.iter().filter(|p| p.motion == MotionType::Feed).map(|p| p.position.dot(up)).fold(f64::NEG_INFINITY, f64::max)
                });
                (o.kind, (at.x * 1e3 + at.y * 10.0 + at.z).round() as i64, top)
            })
            .collect();
        out.sort_by(|a, b| (a.0 as u8, a.1).cmp(&(b.0 as u8, b.1)));
        assert!(export_program(&mut s).is_some(), "{radial}: export refused: {}", s.status);
        out
    };
    let (bar, thick) = (starts(0.0), starts(2.0));
    assert!(bar.iter().any(|o| o.2.is_some()));
    assert_eq!(bar.len(), thick.len());
    for (b, t) in bar.iter().zip(&thick) {
        assert_eq!((b.0, b.1, b.2.is_some()), (t.0, t.1, t.2.is_some()));
        assert!(t.2.unwrap_or(0.0) <= b.2.unwrap_or(0.0) + 0.1, "bar {b:?}, thicker {t:?}");
    }
}

/// Parts that are no shaft about a level axis get neither the mantle nor
/// the hint.
#[test]
fn auto_plan_says_nothing_about_a_mantle_on_other_parts() {
    for rel in ["testdata/feature_gallery.step", "testdata/bolted_flange.step"] {
        let p = Path::new(env!("CARGO_MANIFEST_DIR")).join(rel);
        let mut s = load(&p, None).unwrap();
        crate::app::commands::create_stock_from_spec(&mut s).unwrap();
        assert!(s.cam.stock.is_some());
        assert!(!crate::app::part_pose::stock_over_shaft(&s), "{rel}");
    }
}

/// Mantel abtragen in the chuck: the tile needs no marked feature, the
/// stretch in the jaws stays, the path clears them and goes out; a second
/// click replaces the operation.
#[test]
fn mantle_in_the_chuck_keeps_off_the_jaws() {
    use crate::cam::OperationKind as K;
    use crate::cam::machine_kinematics::{RotaryAxis, RotaryAxisName, RotaryChuck, RotaryConfig};
    let chuck = RotaryChuck { axis_height: 80.0, axis_cross: 0.0, face_pos: -100.0, chuck_d: 100.0, body_len: 55.0, jaw_len: 30.0, on_table: true };
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/wrap_cylinder.step");
    let mut s = load_with(&p, None, |s| {
        s.cam_engine.machine_kinematics.rotary = RotaryConfig::Configured(RotaryAxis {
            name: RotaryAxisName::A,
            axis_machine: DVec3::X,
            limits_deg: Some((-180.0, 180.0)),
            center_wcs: None,
            reversed: false,
            chuck: Some(chuck),
        });
        s.cam_engine.machine_kinematics.postprocessor_rotary_output = true;
        s.cam.tool_library.machine.kinematics = s.cam_engine.machine_kinematics;
    })
    .unwrap();
    s.mount_clamp_len = 12.0;
    let mut d = NoDialogs;
    let mut run = |c: &str, s: &mut AppState| crate::app::commands::run(c, s, &mut crate::app::commands::CommandCtx::new(&mut d, false));
    // Not clamped yet: refused in a window.
    crate::app::commands::create_stock_from_spec(&mut s).unwrap();
    run("strat.mantle", &mut s);
    assert!(s.show_error_modal && s.cam_engine.operations.is_empty(), "{}", s.status);
    run("part.mount_rotary", &mut s);
    let (path, pose, _) = s.pending_reimport.take().expect("re-pose queued");
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import_posed(&path, 0.2, Some(pose)).unwrap();
    s.apply_import(doc, scene, Some(pose));
    s.cam.tool_library.machine.tool_change = crate::cam::tool_library::ToolChangeMode::M6ToolTable;
    s.stock_spec = crate::cam::stock_spec::StockSpec { form: crate::cam::stock_spec::StockForm::Round, ..Default::default() };
    crate::app::commands::create_stock_from_spec(&mut s).unwrap();
    run("strat.mantle", &mut s);
    run("strat.mantle", &mut s);
    run("plan.toolpaths", &mut s);
    let ops: Vec<_> = s.cam_engine.operations.iter().filter(|o| o.kind == K::MantleClearing).cloned().collect();
    assert_eq!((ops.len(), s.cam_engine.features.iter().filter(|f| f.kind == FeatureKind::Mantle).count()), (1, 1), "{}", s.status);
    let tp = s.cam.toolpaths[&ops[0].toolpath_id.unwrap_or_else(|| panic!("{:?} {}", ops[0].strategy_notes, s.status))].clone();
    let r = s.cam.tools[&ops[0].tool_id.unwrap()].diameter * 0.5;
    // Jaws up to x −70; the bar in them, the part 2 mm further out.
    let jaws = s.cam.rotary_mount.unwrap().jaw_end().x;
    assert!((jaws + 70.0).abs() < 1e-9);
    let low = tp.points.iter().map(|p| p.position.x).fold(f64::INFINITY, f64::min) - r;
    assert!(low >= jaws + 2.0 - 1e-6 && low < jaws + 4.1, "tool down to x {low}, jaws to {jaws}");
    let report = s.cam.scan_active_path_collisions(Some(&s.cam_engine), &s.scene, false).unwrap();
    assert!(report.hits.is_empty(), "{:?}", report.hits);
    let prog = export_program(&mut s).unwrap_or_else(|| panic!("export refused: {}", s.status));
    assert!(prog.contains("G93"), "{prog}");
}

/// 2026-12-10: ER20 collet straight in the spindle (nut Ø35, housing Ø80),
/// the shaft in the chuck of a B axis, clamped at either end: Mantel abtragen
/// and all three Abwickeln operations get a path and the export is not
/// refused for the housing, which stands above the chuck. A nut that does
/// reach into the jaws is refused.
#[test]
fn wrapping_beside_the_chuck_exports_with_a_wide_spindle_housing() {
    use crate::cam::machine_kinematics::{RotaryAxis, RotaryAxisName, RotaryChuck, RotaryConfig};
    use crate::cam::stock_spec::{StockForm, StockSpec};
    let chuck = RotaryChuck { axis_height: 50.0, axis_cross: 0.0, face_pos: -395.0, chuck_d: 100.0, body_len: 55.0, jaw_len: 30.0, on_table: true };
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/wrap_cylinder.step");
    for flip in [false, true] {
        let mut s = load_with(&p, None, |s| {
            let lib = &mut s.cam.tool_library;
            lib.machine.spindle_mount = crate::cam::holder_catalog::SpindleMount::DirectEr20;
            lib.machine.spindle_housing_d = 80.0;
            lib.machine.spindle_nose_len = 35.0;
            lib.machine.spindle_housing_len = 200.0;
            lib.machine.tool_change = crate::cam::tool_library::ToolChangeMode::M6ToolTable;
            lib.default_holder = "Spindel ER20 (Spannmutter)".into();
            lib.machine.kinematics.rotary = RotaryConfig::Configured(RotaryAxis {
                name: RotaryAxisName::B,
                axis_machine: -DVec3::Y,
                limits_deg: None,
                center_wcs: Some(DVec3::ZERO),
                reversed: false,
                chuck: Some(chuck),
            });
            lib.machine.kinematics.postprocessor_rotary_output = true;
            s.cam_engine.machine_kinematics = lib.machine.kinematics;
            s.stock_spec = StockSpec { form: StockForm::Round, radial: 2.0, z_neg: 2.0, z_pos: 20.0, ..Default::default() };
        })
        .unwrap();
        let (change, mount) = crate::app::part_pose::mount_on_rotary_pose(&s, 10.0, flip).unwrap();
        assert!(s.request_repose(change, |_| true));
        s.pending_mount = Some(mount);
        let (path, pose, _) = s.pending_reimport.take().unwrap();
        let (doc, scene) = StepImporter::new(OcctKernel::new()).import_posed(&path, 0.2, Some(pose)).unwrap();
        s.apply_import(doc, scene, Some(pose));
        crate::app::commands::create_stock_from_spec(&mut s).unwrap();
        for cmd in ["plan.auto", "plan.toolpaths"] {
            crate::app::commands::run(cmd, &mut s, &mut crate::app::commands::CommandCtx::new(&mut NoDialogs, false));
        }
        let ops = s.cam_engine.operations.clone();
        assert_eq!(ops.len(), 4, "flip {flip}: {}", s.status);
        for o in &ops {
            assert!(o.toolpath_id.is_some(), "flip {flip}: {} {:?}", o.name, o.strategy_notes);
            let m = s.cam.tools[&o.tool_id.unwrap()].mount.as_ref().expect("mounted");
            assert!(m.segments.iter().any(|g| g.lower_diameter == 80.0), "{m:?}");
        }
        let prog = export_program(&mut s).unwrap_or_else(|| panic!("flip {flip}: export refused: {}", s.status));
        assert!(prog.contains("G93"), "{prog}");
        // The same tools in a nut Ø80: down at the jaws it is in the way.
        for t in s.cam.tools.values_mut() {
            if let Some(m) = t.mount.as_mut() {
                m.segments.iter_mut().for_each(|g| (g.lower_diameter, g.upper_diameter) = (80.0, 80.0));
            }
        }
        assert!(export_program(&mut s).is_none(), "flip {flip}: {}", s.status);
        assert!(s.status.contains("Halter"), "{}", s.status);
    }
}

/// 2026-12-10: an operation without a path is named when the NC program is
/// written without it (window, status, program head); switched off or with
/// nothing left to cut it is not missing, and the message goes away.
#[test]
fn export_names_operations_without_a_path() {
    let mut s = bar_on_rotary(90.0, None);
    let keep = s.cam_engine.operations.iter().find(|o| o.name.starts_with("Helixbohren")).expect("hole op").id;
    let gone = s.cam_engine.operations.iter().find(|o| o.id != keep).expect("second op").id;
    for o in s.cam_engine.operations.iter_mut() {
        o.enabled = o.id == keep || o.id == gone;
    }
    let rejected: String = t!("session.path_rejected", reason = "Testgrund");
    let op = s.cam_engine.operation_mut(gone).unwrap();
    op.name = "Tasche Test".into();
    op.toolpath_id = None;
    op.strategy_notes = vec![rejected];
    let prog = export_program(&mut s).unwrap_or_else(|| panic!("{}", s.status));
    assert!(prog.contains("(FEHLT im Programm, ohne Bahn: Tasche Test)\n"), "{prog}");
    assert!(s.status.starts_with("1 von 2 Operationen fehlen"), "{}", s.status);
    assert!(s.show_error_modal && s.error_title.as_deref() == Some("NC-Programm unvollständig"), "{:?}", s.error_title);
    let msg = s.error.clone().unwrap();
    assert!(msg.contains("• Tasche Test: ") && msg.contains("Testgrund"), "{msg}");

    let complete = |s: &mut AppState| {
        let prog = export_program(s).unwrap_or_else(|| panic!("{}", s.status));
        assert!(!prog.contains("FEHLT") && !s.status.contains("fehlen"), "{}", s.status);
        assert!(!s.show_error_modal && s.error.is_none(), "{:?}", s.error);
    };
    s.cam_engine.operation_mut(gone).unwrap().enabled = false;
    complete(&mut s);
    let nothing: String = t!("session.nothing_to_cut", reason = "schon gefräst");
    let op = s.cam_engine.operation_mut(gone).unwrap();
    op.enabled = true;
    op.feasibility = crate::cam::FeasibilityStatus::Feasible;
    op.strategy_notes = vec![nothing];
    complete(&mut s);
}

/// 2026-12-10: tools of the same Ø (T11 / T43) were chosen at random by
/// Mantel abtragen, Abwickeln and Helixbohren: the lowest T number, whatever
/// the order the tools come in.
#[test]
fn equal_tools_the_lowest_number_is_planned() {
    use crate::cam::{OperationKind as K, feature::FeatureKind};
    let mut s = part_on_rotary("testdata/wrap_cylinder.step", 0.0, Some(DVec3::ZERO));
    // Every tool twice, the copy with a higher number.
    let mut tools: Vec<_> = s.cam.tools.values().cloned().collect();
    assert!(tools.windows(2).all(|w| w[0].id < w[1].id));
    let top = tools.last().unwrap().id.0;
    let copies: Vec<_> = tools
        .iter()
        .cloned()
        .map(|mut t| {
            t.id.0 += top;
            t
        })
        .collect();
    tools.extend(copies);
    let stock = s.cam.stock.clone();
    let mut hole = s.cam_engine.features[0].clone();
    hole.dimensions.primary = 20.0;
    hole.dimensions.depth = 5.0;
    let mut picks = Vec::new();
    for _ in 0..2 {
        let mut ids = Vec::new();
        for (fk, kind) in [(FeatureKind::Wrapped, K::Wrapping), (FeatureKind::Mantle, K::MantleClearing)] {
            let f: Vec<_> = s.cam_engine.features.iter().filter(|f| f.kind == fk).map(|f| f.id).collect();
            assert!(!f.is_empty(), "{fk:?}");
            let msg = s.cam_engine.run_scoped_plan(&tools, DVec3::ZERO, stock.as_ref(), &f, kind);
            let got: Vec<_> = f
                .iter()
                .map(|f| s.cam_engine.operations.iter().find(|o| o.feature_id == *f && o.kind == kind).and_then(|o| o.tool_id).unwrap_or_else(|| panic!("{msg}")))
                .collect();
            ids.extend(got);
        }
        ids.push(crate::cam::planning::automatic_planner::pick_helix_bore_tool(&tools, &hole).expect("helix tool").id);
        for id in &ids {
            let d = tools.iter().find(|t| t.id == *id).unwrap().diameter;
            assert!(id.0 <= top, "T{} Ø{d}: the copy was chosen", id.0);
        }
        picks.push(ids);
        tools.reverse();
    }
    assert_eq!(picks[0], picks[1]);
}

/// The baluster on the rotary axis beside the chuck (as the CNC6090: axis B
/// along −Y, chuck Ø100, jaws 30 mm, ER20 in a Ø80 spindle), round stock,
/// the default tool table.
fn baluster_mounted() -> AppState {
    baluster_mounted_with(2.0, 20.0)
}

/// [`baluster_mounted`] with the stock's allowances at the ends (`z_neg`,
/// `z_pos` of the round stock).
pub(super) fn baluster_mounted_with(z_neg: f64, z_pos: f64) -> AppState {
    bar_mounted("testdata/baluster.step", z_neg, z_pos)
}

/// The bar of the STEP file `rel` clamped in the chuck of the rotary axis.
fn bar_mounted(rel: &str, z_neg: f64, z_pos: f64) -> AppState {
    use crate::cam::machine_kinematics::{RotaryAxis, RotaryAxisName, RotaryChuck, RotaryConfig};
    use crate::cam::stock_spec::{StockForm, StockSpec};
    let chuck = RotaryChuck { axis_height: 50.0, axis_cross: 0.0, face_pos: -395.0, chuck_d: 100.0, body_len: 55.0, jaw_len: 30.0, on_table: true };
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join(rel);
    let mut s = load_with(&p, None, |s| {
        let lib = &mut s.cam.tool_library;
        lib.machine.spindle_mount = crate::cam::holder_catalog::SpindleMount::DirectEr20;
        lib.machine.spindle_housing_d = 80.0;
        lib.machine.spindle_nose_len = 35.0;
        lib.machine.spindle_housing_len = 200.0;
        lib.machine.tool_change = crate::cam::tool_library::ToolChangeMode::M6ToolTable;
        lib.default_holder = "Spindel ER20 (Spannmutter)".into();
        lib.machine.kinematics.rotary = RotaryConfig::Configured(RotaryAxis {
            name: RotaryAxisName::B,
            axis_machine: -DVec3::Y,
            limits_deg: None,
            center_wcs: Some(DVec3::ZERO),
            reversed: false,
            chuck: Some(chuck),
        });
        lib.machine.kinematics.postprocessor_rotary_output = true;
        s.cam_engine.machine_kinematics = lib.machine.kinematics;
        s.stock_spec = StockSpec { form: StockForm::Round, radial: 2.0, z_neg, z_pos, ..Default::default() };
    })
    .unwrap();
    let (change, mount) = crate::app::part_pose::mount_on_rotary_pose(&s, 10.0, false).unwrap();
    assert!(s.request_repose(change, |_| true));
    s.pending_mount = Some(mount);
    let (path, pose, _) = s.pending_reimport.take().unwrap();
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import_posed(&path, 0.2, Some(pose)).unwrap();
    s.apply_import(doc, scene, Some(pose));
    crate::app::commands::create_stock_from_spec(&mut s).unwrap();
    s
}

/// 2026-12-10: Profil drehfräsen on the baluster clamped beside the chuck:
/// roughing with an end mill, finishing with a ball mill, both paths pass
/// their check; the program is written.
#[test]
fn baluster_is_turned_on_the_rotary_axis() {
    let mut s = baluster_mounted();
    let t0 = std::time::Instant::now();
    crate::app::commands::run("strat.turning", &mut s, &mut crate::app::commands::CommandCtx::new(&mut NoDialogs, false));
    let planned = t0.elapsed();
    let ops: Vec<_> = s.cam_engine.operations.iter().filter(|o| o.kind == crate::cam::OperationKind::ProfileTurning).cloned().collect();
    assert_eq!(ops.len(), 2, "{}", s.status);
    let f = s.cam_engine.features.iter().find(|f| f.kind == crate::cam::FeatureKind::Turned).unwrap();
    eprintln!("feature {} · round {:?}", f.name, f.wrap.as_ref().unwrap().profile.as_ref().unwrap().round);
    for o in &ops {
        let t = &s.cam.tools[&o.tool_id.unwrap()];
        eprintln!("{} · {} Ø{} {:?}", o.name, t.name, t.diameter, o.feasibility);
    }
    let t0 = std::time::Instant::now();
    crate::app::commands::run("plan.toolpaths", &mut s, &mut crate::app::commands::CommandCtx::new(&mut NoDialogs, false));
    let generated = t0.elapsed();
    for o in s.cam_engine.operations.iter().filter(|o| o.kind == crate::cam::OperationKind::ProfileTurning) {
        let tp = o.toolpath_id.and_then(|id| s.cam.toolpaths.get(&id));
        eprintln!("{}: {:?} points, {:.0} mm · {:?}", o.name, tp.map(|t| t.points.len()), tp.map_or(0.0, |t| t.total_length()), o.strategy_notes);
        assert!(tp.is_some(), "{}: {:?}", o.name, o.strategy_notes);
    }
    eprintln!("plan {planned:?}, paths {generated:?}");
    let t0 = std::time::Instant::now();
    let prog = export_program(&mut s).unwrap_or_else(|| panic!("export refused: {}", s.status));
    eprintln!("export {:?}, {} lines", t0.elapsed(), prog.lines().count());
    assert!(prog.contains("G93"));
}

/// 2026-12-10: the auto plan turns the baluster's profile (no mantle, none
/// of the faces on the profile as pockets or grooves); the flats of its
/// square ends stay with the other strategies.
#[test]
fn auto_plan_turns_a_baluster() {
    let mut s = baluster_mounted();
    crate::app::commands::run("plan.auto", &mut s, &mut crate::app::commands::CommandCtx::new(&mut NoDialogs, false));
    use crate::cam::OperationKind as K;
    let kinds: Vec<K> = s.cam_engine.operations.iter().map(|o| o.kind).collect();
    assert_eq!(kinds.iter().filter(|k| **k == K::ProfileTurning).count(), 2, "{kinds:?} · {}", s.status);
    assert!(!kinds.contains(&K::MantleClearing) && !kinds.contains(&K::Wrapping), "{kinds:?}");
    let turned = s.cam_engine.features.iter().find(|f| f.kind == crate::cam::FeatureKind::Turned).unwrap().id;
    // Profile first.
    let first: Vec<_> = s.cam_engine.operation_order.iter().take(2).filter_map(|id| s.cam_engine.operation(*id)).map(|o| o.feature_id).collect();
    assert_eq!(first, [turned, turned]);
    for o in s.cam_engine.operations.iter().filter(|o| o.feature_id != turned) {
        let f = s.cam_engine.feature(o.feature_id).unwrap();
        eprintln!("{} on {} ({:?})", o.name, f.name, f.kind);
    }
}

/// 2026-12-11: the sides of the baluster's square ends are planar faces
/// (every edge convex, nothing rises over them), not pockets: the body's
/// box is the square (±25 mm across the axis), not the reach of its turned
/// faces' surfaces (±35.4 mm); the auto plan faces them.
#[test]
fn baluster_square_sides_are_planar_faces() {
    let mut s = baluster_mounted();
    let body = &s.document.as_ref().unwrap().bodies[0];
    let bb = body.bounding_box.unwrap();
    let c = bb.center();
    // Axis along Y: across it X and Z.
    let (hx, hz) = (0.5 * (bb.max.x - bb.min.x), 0.5 * (bb.max.z - bb.min.z));
    assert!((hx - 25.0).abs() < 0.3 && (hz - 25.0).abs() < 0.3, "box {bb:?} (centre {c:?})");
    let kinds: Vec<_> = s.cam_engine.features.iter().map(|f| (f.name.clone(), f.kind)).collect();
    assert!(!kinds.iter().any(|(_, k)| *k == crate::cam::FeatureKind::Pocket), "{kinds:?}");
    let sides = s
        .cam_engine
        .features
        .iter()
        .filter(|f| f.kind == crate::cam::FeatureKind::PlanarFace && f.orientation.y.abs() < 1e-6)
        .count();
    assert_eq!(sides, 8, "{kinds:?}");
    crate::app::commands::run("plan.auto", &mut s, &mut crate::app::commands::CommandCtx::new(&mut NoDialogs, false));
    let faced = s.cam_engine.operations.iter().filter(|o| o.kind == crate::cam::OperationKind::FaceMilling).count();
    assert_eq!(faced, 8, "{}", s.status);
}

/// 2026-12-11: every face of the baluster belongs to a feature (it can be
/// selected); its turned outer cylinders are no bore and no round slot —
/// the faces no recognition takes are grouped as „Fläche …“ features the
/// auto plan leaves to the turning.
#[test]
fn baluster_every_face_is_in_a_feature() {
    use crate::cam::FeatureKind as K;
    let s = baluster_mounted();
    let body = &s.document.as_ref().unwrap().bodies[0];
    let kinds: Vec<_> = s.cam_engine.features.iter().map(|f| (f.name.clone(), f.kind)).collect();
    for f in &body.faces {
        assert!(s.cam_engine.features.iter().any(|x| x.face_ids.contains(&f.id)), "F{} in no feature: {kinds:?}", f.id.0);
        if f.surface_kind == crate::cad::geometry::CadSurfaceKind::Cylinder {
            assert_eq!(f.cylinder_convex, Some(true), "F{}", f.id.0);
        }
    }
    assert!(!kinds.iter().any(|(_, k)| matches!(k, K::Hole | K::Slot)), "{kinds:?}");
    assert!(kinds.iter().any(|(_, k)| *k == K::Other), "{kinds:?}");
}

/// 2026-12-11: the flats of the square ends are faced after the profile is
/// turned — also from above, in the setup without rotation. The turning's
/// material stays for the planning as for the guard (its tool axis turns),
/// so the faces start at the material the guard counts (was: the plan's 3D
/// rest read the bar as turned, the first layer took 1.7 mm at the chuck).
#[test]
fn baluster_flats_are_faced_after_turning() {
    let mut s = baluster_mounted();
    crate::app::commands::run("plan.auto", &mut s, &mut crate::app::commands::CommandCtx::new(&mut NoDialogs, false));
    crate::app::commands::run("plan.toolpaths", &mut s, &mut crate::app::commands::CommandCtx::new(&mut NoDialogs, false));
    let faces: Vec<_> = s.cam_engine.operations.iter().filter(|o| o.kind == crate::cam::OperationKind::FaceMilling).collect();
    assert_eq!(faces.len(), 8, "{}", s.status);
    for o in faces {
        assert!(o.toolpath_id.is_some_and(|id| s.cam.toolpaths.contains_key(&id)), "{}: {:?}", o.name, o.strategy_notes);
    }
}

/// 2026-12-11: an axis without limits is endless; with 40 mm of stock on
/// the chuck side (`z_pos`; the square end 30 mm clear of the jaws) the
/// whole baluster program — turned simultaneously, the flats positioned,
/// each turn the shortest way — is released. (With 20 mm there the flats
/// beside the jaws run into them and the export is refused: clamping the
/// part differently is the user's to do.)
#[test]
fn baluster_program_with_endless_axis() {
    let mut s = baluster_mounted_with(2.0, 40.0);
    crate::app::commands::run("plan.auto", &mut s, &mut crate::app::commands::CommandCtx::new(&mut NoDialogs, false));
    crate::app::commands::run("plan.toolpaths", &mut s, &mut crate::app::commands::CommandCtx::new(&mut NoDialogs, false));
    let prog = export_program(&mut s).unwrap_or_else(|| panic!("export refused: {}", s.status));
    assert!(prog.contains("G93"), "turning missing");
    let turns: Vec<&str> = prog.lines().filter(|l| l.starts_with("G0 B")).collect();
    assert!(turns.len() >= 3, "{turns:?}");
    // The turning runs first (the axis turns on in it); from the flats on,
    // every positioned turn is the shortest way: at most half a turn.
    let after = prog[prog.rfind("G93").expect("turning")..].lines().filter(|l| l.starts_with("G0 B"));
    let angles: Vec<f64> = after.filter_map(|l| l[4..].parse().ok()).collect();
    assert!(angles.len() >= 3, "{turns:?}");
    assert!(angles.windows(2).all(|w| (w[1] - w[0]).abs() <= 180.0 + 1e-6), "{turns:?}");
}

/// 2026-12-11: playback running on into the next operation keeps the
/// material carved so far (no rebuild of every path before it — 9–19 s per
/// switch on the baluster); paused, the exact rebuild agrees with it.
#[test]
fn playback_carries_the_live_material_into_the_next_operation() {
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/feature_gallery.step");
    let mut s = load(&p, None).unwrap();
    crate::app::commands::create_stock_from_spec(&mut s).unwrap();
    crate::app::commands::run("plan.auto", &mut s, &mut crate::app::commands::CommandCtx::new(&mut NoDialogs, false));
    crate::app::commands::run("plan.toolpaths", &mut s, &mut crate::app::commands::CommandCtx::new(&mut NoDialogs, false));
    s.cam.show_remaining_mesh = true;
    let order: Vec<_> = s.cam.toolpaths_for_playback(&s.cam_engine).into_iter().map(|(id, _)| id).collect();
    assert!(order.len() >= 3, "{}", s.status);
    s.select_toolpath_gui(order[1]);
    s.cam.playback.playing = true;
    s.cam.playback.progress = 0.5;
    let _ = s.cam.sync_heightfield(&mut s.scene);
    s.cam.playback.progress = 1.0;
    let _ = s.cam.sync_heightfield(&mut s.scene);
    s.play_next_operation();
    assert_eq!(s.cam.active_toolpath, Some(order[2]));
    assert!(s.cam.playback.playing);
    assert_eq!(s.cam.live_rest_progress(), Some(0.0), "the live copy goes on");
    s.cam.playback.progress = 0.6;
    let _ = s.cam.sync_heightfield(&mut s.scene);
    // The raster chosen for playback; coarser on the fly, without a rebuild.
    assert_eq!(s.cam.live_rest_volume().unwrap().display_rays_per_cell(), s.cam.live_rest_rays);
    s.cam.live_rest_rays = 1;
    // Cut on as soon as the mesh being built in the background is done.
    for _ in 0..3_000 {
        let _ = s.cam.sync_heightfield(&mut s.scene);
        if s.cam.live_rest_progress() == Some(0.6) {
            break;
        }
        std::thread::sleep(std::time::Duration::from_millis(5));
    }
    assert_eq!(s.cam.live_rest_volume().unwrap().display_rays_per_cell(), 1);
    assert_eq!(s.cam.live_rest_progress(), Some(0.6), "thinned, not built again");
    let live = s.cam.live_rest_volume().unwrap().removed_volume_mm3();
    s.cam.playback.playing = false;
    let _ = s.cam.sync_heightfield(&mut s.scene);
    assert!(s.cam.live_rest_progress().is_none());
    let exact = s.cam.rest3d.as_ref().unwrap().removed_volume_mm3();
    eprintln!("removed: live {live:.1} exact {exact:.1}");
    assert!(exact > 1.0 && (exact - live).abs() <= 0.02 * exact, "live {live:.1} exact {exact:.1}");
}

/// 2026-12-11: the comparison colours measure against the part meshed from
/// its B-Rep at 0.01 mm, not against the display mesh (0.2 mm here, whose
/// chords off the curved profile read as gouges up to 0.16 mm): the finished
/// baluster profile shows no gouge (it showed ~2 % of its rays red).
#[test]
fn turned_baluster_shows_no_false_gouge() {
    let mut s = baluster_mounted_with(2.0, 40.0);
    crate::app::commands::run("plan.auto", &mut s, &mut crate::app::commands::CommandCtx::new(&mut NoDialogs, false));
    crate::app::commands::run("plan.toolpaths", &mut s, &mut crate::app::commands::CommandCtx::new(&mut NoDialogs, false));
    s.cam.show_remaining_mesh = true;
    s.cam.rest_compare_colors = true;
    let order: Vec<_> = s.cam.toolpaths_for_playback(&s.cam_engine).into_iter().map(|(id, _)| id).collect();
    // After the finishing (the second turning path).
    s.select_toolpath_gui(order[1]);
    s.cam.playback.progress = 1.0;
    s.cam.playback.playing = false;
    let _ = s.cam.sync_heightfield(&mut s.scene);
    let _ = s.cam.push_remaining_mesh(&mut s.scene);
    let red = |s: &AppState| {
        let c = s.cam.rest_colours(&s.scene);
        let gouge = crate::cam::rest_dexel_mesh::class_color(crate::cam::rest_dexel_mesh::class::GOUGE);
        (c.iter().filter(|x| **x == gouge).count(), c.len())
    };
    let (fine, n) = red(&s);
    // The old way for comparison: the display mesh.
    s.cam.part_compare.set_bodies(None);
    let _ = s.cam.push_remaining_mesh(&mut s.scene);
    let (coarse, _) = red(&s);
    eprintln!("red vertices: fine B-Rep mesh {fine}, display mesh {coarse} of {n}");
    assert!(coarse > 1000, "the display mesh shows the false gouges ({coarse})");
    assert!(fine * 100 < coarse, "fine {fine} vs display {coarse}");
}

/// The plate of `testdata/dxf/platte.dxf` (120 × 80, R5 corners, Ø10 hole,
/// 30 × 30 cut-out) at `thickness`, made as the app does and loaded.
fn dxf_plate_state(thickness: f64) -> (AppState, tempfile::TempDir) {
    let dir = tempfile::tempdir().unwrap();
    let dxf = dir.path().join("platte.dxf");
    std::fs::copy(Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/dxf/platte.dxf"), &dxf).unwrap();
    let drawing = crate::cad::dxf::read_dxf(&dxf).unwrap();
    let step = crate::cad::dxf::plate_step_path(&dxf, thickness);
    opencascade::primitives::Shape::write_all_step(&crate::cad::dxf::plate_shapes(&drawing, thickness).unwrap(), &step).unwrap();
    (load(&step, None).unwrap(), dir)
}

/// 2026-12-12: the table stands fixed with its top at Z 0; the stock is
/// laid onto it, never the table moved to the stock. A stock with 2 mm
/// below the part lifts the whole workpiece (part, features, zero, stock)
/// by 2 mm at once; with a sacrificial plate the stock lies on its top; the
/// move survives a project; the auto plan's own stock is laid on too.
#[test]
fn the_stock_is_laid_onto_the_fixed_table() {
    let (mut s, _dir) = dxf_plate_state(5.0);
    let run = |s: &mut AppState, id: &str| crate::app::commands::run(id, s, &mut crate::app::commands::CommandCtx::new(&mut NoDialogs, false));
    let part = |s: &AppState| crate::cam::CamSession::union_cad_aabb(&s.scene, &s.model_object_ids()).unwrap();
    let z0 = part(&s).min.z;
    let feat_z = |s: &AppState| s.cam_engine.features.iter().map(|f| f.position.z).fold(f64::NEG_INFINITY, f64::max);
    let f0 = feat_z(&s);
    run(&mut s, "stock.from_model");
    let stock = s.cam.stock.as_ref().unwrap().aabb;
    assert!(stock.min.z.abs() < 1e-6, "stock on the table top: {stock:?}");
    assert_eq!(s.cam.table_aabb().max.z, 0.0, "the table does not follow the stock");
    assert!((part(&s).min.z - z0 - 2.0).abs() < 1e-6, "part 2 mm up");
    assert!((feat_z(&s) - f0 - 2.0).abs() < 1e-6, "features with it");
    assert!(s.seat_on_table().is_none(), "lies on it now");
    // A 10 mm sacrificial plate on the table: the stock onto its top.
    run(&mut s, "machine.plate");
    assert_eq!(s.cam.table_aabb().max.z, 0.0);
    let plate_t = s.cam.plate().unwrap().thickness;
    assert!((s.cam.stock.as_ref().unwrap().aabb.min.z - plate_t).abs() < 1e-6, "{}", s.status);
    let plate = s.cam.plate().unwrap().aabb(s.cam.stock.as_ref().unwrap());
    assert!(plate.min.z.abs() < 1e-6, "the plate lies on the table: {plate:?}");
    // Saved and loaded: the part where it was.
    let dir = tempfile::tempdir().unwrap();
    let pp = dir.path().join("p.camproj");
    crate::cam::save_cam_project(&pp, &s.project_for_save(&pp)).unwrap();
    let mut s2 = AppState::new();
    s2.cam.tool_library = crate::cam::tool_library::ToolLibrary::default();
    let mut d = NoDialogs;
    s2.begin_project_load(&pp, crate::cam::load_cam_project(&pp).unwrap(), &mut d);
    let (path, pose, _) = s2.pending_reimport.take().expect("model queued");
    let pose = (pose != DMat4::IDENTITY).then_some(pose);
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import_posed(&path, 0.2, pose).unwrap();
    s2.apply_import(doc, scene, pose);
    s2.finish_project_load().expect("applied");
    assert!((part(&s2).min.z - part(&s).min.z).abs() < 1e-6, "{} vs {}", part(&s2).min.z, part(&s).min.z);
    // The auto plan's own stock (none made before) is laid on as well.
    let (mut s3, _dir3) = dxf_plate_state(5.0);
    let bb = Some(part(&s3));
    s3.cam.run_gui_plan_pipeline(&mut s3.cam_engine, &mut s3.scene, bb, true).unwrap();
    assert!(s3.cam.stock.as_ref().unwrap().aabb.min.z.abs() < 1e-6);
}

/// 2026-12-11: plasma cutting — on a plasma machine the auto plan is one
/// plasma cutting with the torch (Ø = kerf); its path pierces in the scrap,
/// cuts the holes first and the outline last, through the plate; the
/// QtPlasmaC program has no Z and one torch start per contour.
#[test]
fn plasma_plate_is_planned_cut_and_written() {
    let (mut s, _dir) = dxf_plate_state(5.0);
    s.cam.tool_library.machine.process = crate::cam::plasma::MachineProcess::Plasma;
    crate::app::commands::create_stock_from_spec(&mut s).unwrap();
    for cmd in ["plan.auto", "plan.toolpaths"] {
        crate::app::commands::run(cmd, &mut s, &mut crate::app::commands::CommandCtx::new(&mut NoDialogs, false));
        eprintln!("{cmd}: {}", s.status);
    }
    // One plasma cutting per contour: the two holes, the outline last.
    assert_eq!(s.cam_engine.operations.len(), 3, "{}", s.status);
    let holes: Vec<bool> = s.cam_engine.operations.iter().map(|o| o.plasma_contour.expect("its contour").hole).collect();
    assert_eq!(holes, [true, true, false]);
    assert!(s.cam_engine.operations[2].name.contains("Außenkontur"), "{}", s.cam_engine.operations[2].name);
    let op = &s.cam_engine.operations[0];
    assert_eq!(op.kind, crate::cam::OperationKind::PlasmaCutting);
    let torch = s.cam.tools.get(&op.tool_id.unwrap()).unwrap().clone();
    assert_eq!(torch.kind, crate::cam::tool::ToolKind::PlasmaTorch);
    assert!((torch.diameter - 1.0).abs() < 1e-9);
    use crate::cam::toolpath::MoveRole;
    let bottom = s.cam.stock.as_ref().unwrap().aabb.min.z;
    for op in &s.cam_engine.operations {
        let tid = op.toolpath_id.unwrap_or_else(|| panic!("no path: {:?}", op.strategy_notes));
        let tp = &s.cam.toolpaths[&tid];
        assert_eq!(tp.points.iter().filter(|p| p.role == MoveRole::Plunge).count(), 1, "one contour each");
        assert!(tp.points.iter().filter(|p| p.role == MoveRole::Cut).all(|p| p.position.z < bottom + 1e-6), "through the plate");
    }
    let g = crate::app::commands::build_program(&mut s, false).unwrap();
    eprintln!("{}", g.lines().take(12).collect::<Vec<_>>().join("\n"));
    assert_export_header(&g, Some("platte.dxf"));
    assert!(!g.contains('Z'), "no Z");
    assert_eq!(g.matches("M3 $0 S1").count(), 3);
    assert!(g.contains("(o=0, nu=1000000"));
    // The torch instead of holder and spindle: its nozzle at the cut
    // height above the sheet (5 mm + 0.75 cut height + 0.2 through).
    let mount = torch.mount.as_ref().expect("torch mount");
    assert_eq!(mount.segments.len(), 5);
    assert!((mount.holder_z0() - 5.95).abs() < 1e-9, "{}", mount.holder_z0());
    assert!((torch.flute_length - 5.95).abs() < 1e-9, "the arc: {}", torch.flute_length);
    // A plasma cutter shows no table (it made the view restless); milling
    // the T-slot table again.
    crate::app::commands::run("machine.table", &mut s, &mut crate::app::commands::CommandCtx::new(&mut NoDialogs, false));
    let oid = s.cam.machine_table_object_id().expect("table");
    assert!(!s.scene.get(oid).unwrap().visible, "no table under the plasma");
    // The arc leaves the sheet downwards (0.2 mm through): no finding — not
    // below the stock, and no table in the checks (a plasma cutter has none).
    let report = s.cam.scan_active_path_collisions(Some(&s.cam_engine), &s.scene, false).unwrap().clone();
    assert!(report.hits.is_empty(), "{}: {:?}", report.summary(), report.hits);
    crate::app::commands::run("process.milling", &mut s, &mut crate::app::commands::CommandCtx::new(&mut NoDialogs, false));
    assert!(s.scene.get(oid).unwrap().visible, "the T-slot table when milling");
    // The tool shown follows the process: a mill, then the torch again.
    let kind = |s: &AppState| s.cam.active_tool_spec().map(|t| t.kind);
    assert_ne!(kind(&s), Some(crate::cam::tool::ToolKind::PlasmaTorch));
    crate::app::commands::run("process.plasma", &mut s, &mut crate::app::commands::CommandCtx::new(&mut NoDialogs, false));
    assert_eq!(kind(&s), Some(crate::cam::tool::ToolKind::PlasmaTorch));
}

/// 2026-12-31: the laser is a process of its own on the plasma cutter's way:
/// its own table (narrow kerf), its words, its header with what is set at the
/// source; slower places without switching the height control off. The plasma
/// settings and the plasma program stay as they are.
#[test]
fn laser_plate_is_planned_cut_and_written() {
    use crate::cam::plasma::{MachineProcess, PlasmaMaterial};
    let run = |s: &mut AppState, cmd: &'static str| {
        crate::app::commands::run(cmd, s, &mut crate::app::commands::CommandCtx::new(&mut NoDialogs, false));
        eprintln!("{cmd}: {}", s.status);
    };
    let (mut s, _dir) = dxf_plate_state(5.0);
    s.cam.tool_library.machine.process = MachineProcess::Plasma;
    crate::app::commands::create_stock_from_spec(&mut s).unwrap();
    run(&mut s, "plan.auto");
    run(&mut s, "plan.toolpaths");
    let plasma = crate::app::commands::build_program(&mut s, false).unwrap();
    let plasma_settings = s.cam.tool_library.machine.plasma.clone();

    // The laser: the plasma's paths have the wrong kerf, they do not go out.
    run(&mut s, "process.laser");
    assert!(s.cam.is_plasma() && s.cam.is_laser());
    assert!(s.status.contains("Laserschneiden") && s.status.contains("neu planen"), "{}", s.status);
    assert!(crate::app::commands::build_program(&mut s, false).is_err(), "paths of the plasma");
    // Its table has no line for 5 mm: no paths, the notice names its page.
    run(&mut s, "plan.auto");
    assert!(crate::app::commands::build_program(&mut s, false).is_err());
    let why = s.cam.tool_library.machine.cutter().thickness_warning(5.0).unwrap();
    assert!(crate::i18n::with_laser(true, || s.cam.tool_library.machine.cutter().thickness_warning(5.0)).unwrap().contains("Setup → Laser"), "{why}");
    let mut line = PlasmaMaterial { thickness: 5.0, name: "Baustahl 5 mm".into(), ..PlasmaMaterial::laser_example() };
    line.rules.corner_pct = 50.0;
    // Paths there, but another line chosen since: refused as well.
    s.cam.tool_library.machine.laser.materials.push(line);
    s.cam.tool_library.machine.laser.active = 1;
    crate::ui::setup_window::library_changed(&mut s);
    let e = crate::app::commands::build_program(&mut s, false).expect_err("still the plasma's paths");
    eprintln!("refused: {e}");
    let t0 = std::time::Instant::now();
    run(&mut s, "plan.auto");
    run(&mut s, "plan.toolpaths");
    eprintln!("laser paths: {:?}", t0.elapsed());
    assert_eq!(s.cam_engine.operations.len(), 3, "{}", s.status);
    assert!(s.cam_engine.operations.iter().all(|o| o.name.starts_with("Laser")), "{}", s.cam_engine.operations[0].name);
    let torch = s.cam.tools.get(&s.cam_engine.operations[0].tool_id.unwrap()).unwrap().clone();
    assert!((torch.diameter - 0.2).abs() < 1e-9 && torch.name == "Laserkopf", "{} Ø{}", torch.name, torch.diameter);
    let g = crate::app::commands::build_program(&mut s, false).unwrap();
    eprintln!("{}", g.lines().take(40).collect::<Vec<_>>().join("\n"));
    assert!(g.contains("(CAMbene Laser - QtPlasmaC - Baustahl 5 mm)") && g.contains("kw=0.200"), "{g}");
    assert!(g.contains("Leistung 100 Prozent, Sauerstoff 1.0 bar") && g.contains("G64 P0.05"), "{g}");
    assert_eq!(g.matches("M3 $0 S1").count(), 3);
    assert!(g.contains("M67 E3 Q50") && !g.contains("P2\n"), "slower corners, height control on");
    assert!(!g.lines().filter(|l| !l.starts_with('(')).any(|l| l.contains('Z')), "no Z");
    let report = s.cam.scan_active_path_collisions(Some(&s.cam_engine), &s.scene, false).unwrap().clone();
    assert!(report.hits.is_empty(), "{}: {:?}", report.summary(), report.hits);

    // Back: the plasma as it was, its program the same but for the date.
    run(&mut s, "process.plasma");
    assert_eq!(s.cam.tool_library.machine.plasma.materials, plasma_settings.materials);
    assert!(s.cam_engine.operations.iter().all(|o| o.toolpath_id.is_none()), "the laser's paths are gone");
    let e = crate::app::commands::build_program(&mut s, false).expect_err("paths of the laser");
    eprintln!("refused: {e}");
    run(&mut s, "plan.auto");
    run(&mut s, "plan.toolpaths");
    let again = crate::app::commands::build_program(&mut s, false).unwrap();
    let body = |g: &str| g.lines().skip(1).map(str::to_string).collect::<Vec<_>>();
    assert_eq!(body(&again), body(&plasma));
    // Machine data from before the laser get its settings; saved ones stay.
    let m = &s.cam.tool_library.machine;
    let mut v = serde_json::to_value(m).unwrap();
    let back: crate::cam::tool_library::MachineProfile = serde_json::from_value(v.clone()).unwrap();
    assert_eq!(back.laser.materials, m.laser.materials);
    v.as_object_mut().unwrap().remove("laser");
    let old: crate::cam::tool_library::MachineProfile = serde_json::from_value(v.clone()).unwrap();
    assert_eq!(old.laser.materials, crate::cam::plasma::PlasmaSettings::laser().materials);
    assert!(!v["plasma"]["materials"].to_string().contains("laser"), "a plasma line as before");
}

/// 2026-12-13: faces picked before „Planen“ under the plasma plan only the
/// contours they bound — a bore's wall its hole, a side wall the outline;
/// the top face the whole plate.
#[test]
fn plasma_plans_the_picked_contours() {
    use crate::cad::geometry::CadSurfaceKind as K;
    let (mut s, _dir) = dxf_plate_state(5.0);
    s.cam.tool_library.machine.process = crate::cam::plasma::MachineProcess::Plasma;
    crate::app::commands::create_stock_from_spec(&mut s).unwrap();
    let face = |s: &AppState, pick: &dyn Fn(&crate::cad::geometry::CadFace) -> bool| {
        s.document.as_ref().unwrap().bodies.iter().flat_map(|b| b.faces.iter()).find(|f| pick(f)).unwrap().id
    };
    let plan = |s: &mut AppState, faces: Vec<crate::scene::object_id::FaceId>| {
        s.cam_engine.selected_face_ids = faces;
        crate::app::commands::run("plan.auto", s, &mut crate::app::commands::CommandCtx::new(&mut NoDialogs, false));
        s.cam_engine.operations.iter().map(|o| o.plasma_contour.expect("its contour").hole).collect::<Vec<bool>>()
    };
    // The Ø10 bore (the rounded corners are cylinders of the outline).
    let bore = face(&s, &|f| f.surface_kind == K::Cylinder && (f.center.x - 30.0).abs() < 1e-6);
    assert_eq!(plan(&mut s, vec![bore]), [true], "{}", s.status);
    assert!(s.status.contains("1 von 3"), "{}", s.status);
    let wall = face(&s, &|f| f.surface_kind == K::Plane && f.normal.z.abs() < 0.1);
    assert_eq!(plan(&mut s, vec![wall]), [false], "{}", s.status);
    assert_eq!(plan(&mut s, vec![bore, wall]), [true, false], "{}", s.status);
    let top = face(&s, &|f| f.surface_kind == K::Plane && f.normal.z > 0.9);
    assert_eq!(plan(&mut s, vec![top]), [true, true, false], "{}", s.status);
    assert!(s.status.contains("3 von 3"), "{}", s.status);
    // Nothing picked: every contour — also with a stale mark list left
    // without its primary (the tree's „Auswahl aufheben“ cleared only that).
    let any = s.cam_engine.features[0].id;
    s.cam_engine.selected_features = vec![any];
    s.cam_engine.selected_feature = None;
    assert_eq!(plan(&mut s, vec![]).len(), 3, "{}", s.status);
    s.cam_engine.select_feature_only(any);
    s.cam_engine.selected_face_ids = vec![bore];
    s.cam_engine.clear_picks();
    assert!(s.cam_engine.marked_features().is_empty() && s.cam_engine.selected_face_ids.is_empty());
    assert_eq!(plan(&mut s, vec![]).len(), 3, "{}", s.status);
    // A cutting switched off makes no path.
    let first = s.cam_engine.operations[0].id;
    s.cam_engine.operation_mut(first).unwrap().enabled = false;
    crate::app::commands::run("plan.toolpaths", &mut s, &mut crate::app::commands::CommandCtx::new(&mut NoDialogs, false));
    let ops = &s.cam_engine.operations;
    assert!(ops[0].toolpath_id.is_none() && ops[1].toolpath_id.is_some() && ops[2].toolpath_id.is_some(), "{}", s.status);
}

/// 2026-12-17: a rubber band round several plates plans every contour of
/// the plates wholly inside it, outlines too (seen from above their walls
/// are edge-on and only hole walls and top faces are picked); a band round
/// one plate that plate, one round a hole only the hole.
#[test]
fn plasma_band_round_several_plates_plans_their_outlines() {
    use crate::viewport::navigation::StandardView;
    use crate::viewport::viewport::features_in_band;
    use glam::DVec3;
    use opencascade::primitives::Shape;
    let dir = tempfile::tempdir().unwrap();
    let step = dir.path().join("platten.step");
    let plates: Vec<Shape> = (0..3)
        .map(|k| {
            let x = k as f64 * 120.0;
            let body: Shape = Shape::box_from_corners(DVec3::new(x, 0.0, 0.0), DVec3::new(x + 100.0, 60.0, 5.0));
            [30.0, 70.0].iter().fold(body, |b, h| b.subtract(&Shape::cylinder(DVec3::new(x + h, 30.0, -1.0), 8.0, DVec3::Z, 8.0)).into())
        })
        .collect();
    Shape::write_all_step(&plates, &step).unwrap();
    let mut s = AppState::default();
    let importer = crate::cad::step_importer::StepImporter::new(crate::cad::kernel::OcctKernel::new());
    let (doc, scene) = importer.import(&step, 0.2).unwrap();
    s.replace_model(doc, scene);
    s.cam.tool_library.machine.process = crate::cam::plasma::MachineProcess::Plasma;
    let run = |s: &mut AppState, cmd: &str| {
        crate::app::commands::run(cmd, s, &mut crate::app::commands::CommandCtx::new(&mut NoDialogs, false));
    };
    run(&mut s, "feature.recognize");
    crate::app::commands::create_stock_from_spec(&mut s).unwrap();
    let scene = s.scene.clone();
    s.viewport.fit_scene(&scene);
    let rect = egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(800.0, 800.0));
    let persp = matches!(s.viewport.camera.projection, crate::renderer::camera::Projection::Perspective);
    let dist = s.viewport.camera.distance();
    let mut found = Vec::new();
    for view in [None, Some(StandardView::Top)] {
        if let Some(v) = view {
            s.viewport.camera.set_standard_view(v, dist);
        }
        let vp = s.viewport.camera.view_proj(1.0);
        let round = |lo: DVec3, hi: DVec3| {
            let pts: Vec<egui::Pos2> = (0..8)
                .filter_map(|i| {
                    let p = DVec3::new(if i & 1 == 0 { lo.x } else { hi.x }, if i & 2 == 0 { lo.y } else { hi.y }, if i & 4 == 0 { lo.z } else { hi.z });
                    crate::viewport::overlays::project(vp, p, rect)
                })
                .collect();
            egui::Rect::from_points(&pts)
        };
        let bands = [
            rect,
            round(DVec3::new(-2.0, -2.0, 0.0), DVec3::new(102.0, 62.0, 5.0)),
            round(DVec3::new(21.0, 21.0, 5.0), DVec3::new(39.0, 39.0, 5.0)),
        ];
        for band in bands {
            let picks = features_in_band(&s.scene, &s.cam_engine, vp, persp, DVec3::Z, rect, band);
            let names: Vec<_> = picks.iter().map(|(id, f)| format!("{} {}", s.cam_engine.feature(*id).unwrap().name, f.len())).collect();
            s.apply_box_pick(&picks, false);
            run(&mut s, "plan.auto");
            let holes = s.cam_engine.operations.iter().filter(|o| o.plasma_contour.unwrap().hole).count();
            eprintln!("{view:?} {names:?} -> {}", s.status);
            found.push((holes, s.cam_engine.operations.len() - holes));
        }
    }
    assert_eq!(found, [(6, 3), (2, 1), (1, 0), (6, 3), (2, 1), (1, 0)]);
}

/// 2026-12-12: three copies of the plate with a web: the stock (the sheet)
/// grows over all of them, the path pierces every contour of every copy,
/// the program cuts them all.
#[test]
fn plasma_copies_are_planned_on_one_sheet() {
    let (mut s, _dir) = dxf_plate_state(5.0);
    s.cam.tool_library.machine.process = crate::cam::plasma::MachineProcess::Plasma;
    s.cam.tool_library.machine.plasma.copies = 3;
    s.cam.tool_library.machine.plasma.web = 6.0;
    crate::app::commands::create_stock_from_spec(&mut s).unwrap();
    let part = crate::app::commands::stock_aabb_from_model(&s).unwrap();
    for cmd in ["plan.auto", "plan.toolpaths"] {
        crate::app::commands::run(cmd, &mut s, &mut crate::app::commands::CommandCtx::new(&mut NoDialogs, false));
    }
    use crate::cam::toolpath::MoveRole;
    // One cutting per contour, each in every copy.
    assert_eq!(s.cam_engine.operations.len(), 3, "{}", s.status);
    let sheet = s.cam.stock.as_ref().unwrap().aabb;
    let area = |b: &crate::geometry::bounding_box::Aabb| b.size().x * b.size().y;
    assert!(area(&sheet) > 3.0 * area(&part), "the sheet holds three parts: {sheet:?}");
    for op in &s.cam_engine.operations {
        let tp = &s.cam.toolpaths[&op.toolpath_id.unwrap_or_else(|| panic!("no path: {}", s.status))];
        assert_eq!(tp.points.iter().filter(|p| p.role == MoveRole::Plunge).count(), 3, "a contour × 3 copies");
        assert!(
            tp.points.iter().all(|p| p.position.x <= sheet.max.x + 1e-6 && p.position.y <= sheet.max.y + 1e-6),
            "every cut on the sheet: {sheet:?}"
        );
    }
    let g = crate::app::commands::build_program(&mut s, false).unwrap();
    assert_eq!(g.matches("M3 $0 S1").count(), 9);
    // The travel from Setup → Arbeitsraum (machine zero, no table): the
    // sheet inside passes, a machine too small for it blocks the export.
    let ext = sheet.min.abs().max(sheet.max.abs()).max_element() + 50.0;
    s.cam.work_envelope_enabled = true;
    s.cam.tool_library.machine.work_envelope =
        Some(crate::cam::tool_library::WorkEnvelope { x_min: -ext, x_max: ext, y_min: -ext, y_max: ext, z_min: 0.0, z_max: 200.0 });
    s.cam.sync_work_envelope();
    assert_eq!(s.cam.work_envelope.unwrap().min.z, 0.0, "from Z 0, not from a table");
    if let Err(e) = crate::app::commands::build_program(&mut s, false) {
        panic!("{e}");
    }
    s.cam.tool_library.machine.work_envelope = Some(crate::cam::tool_library::WorkEnvelope {
        x_min: -ext,
        x_max: sheet.min.x + 0.5 * sheet.size().x,
        y_min: -ext,
        y_max: ext,
        z_min: 0.0,
        z_max: 200.0,
    });
    s.cam.sync_work_envelope();
    let e = crate::app::commands::build_program(&mut s, false).unwrap_err();
    assert!(e.contains("Arbeitsraum") || e.contains("envelope"), "{e}");
    s.cam.work_envelope_enabled = false;
    // The two copies are drawn on the sheet, shifted as they are cut.
    let copies: Vec<_> = s.scene.objects.iter().filter(|o| o.kind == crate::scene::ObjectKind::MachiningResult).collect();
    assert_eq!(copies.len(), 2);
    let shift = |o: &crate::scene::object::SceneObject| s.scene.world_matrix(o.id).unwrap().transform_point3(glam::DVec3::ZERO);
    let part_obj = s.scene.objects.iter().find(|o| matches!(o.kind, crate::scene::ObjectKind::Solid | crate::scene::ObjectKind::Part | crate::scene::ObjectKind::Workpiece) && o.cad_body_id.is_some()).unwrap();
    let base = shift(part_obj);
    let d: Vec<_> = copies.iter().map(|o| shift(o) - base).collect();
    assert!(d.iter().all(|v| v.z.abs() < 1e-9 && v.length() > part.size().x.min(part.size().y)), "{d:?}");
    assert!(copies.iter().all(|o| o.mesh_id == part_obj.mesh_id));
    // Milling: the copies are gone.
    crate::app::commands::run("process.milling", &mut s, &mut crate::app::commands::CommandCtx::new(&mut NoDialogs, false));
    assert!(!s.scene.objects.iter().any(|o| o.kind == crate::scene::ObjectKind::MachiningResult));
}

/// Reported 2026-12-19: four copies of the plate (R5 corners) with a common
/// cut lie a kerf apart, not a web; the outline's path cuts each common
/// edge once and the program passes its check.
#[test]
fn plasma_copies_with_round_corners_share_their_cuts() {
    let (mut s, _dir) = dxf_plate_state(5.0);
    s.cam.tool_library.machine.process = crate::cam::plasma::MachineProcess::Plasma;
    let p = &mut s.cam.tool_library.machine.plasma;
    (p.copies, p.web, p.common_cut) = (4, 6.0, true);
    let kerf = p.material().map_or(1.0, |m| m.kerf);
    crate::app::commands::create_stock_from_spec(&mut s).unwrap();
    let part = crate::app::commands::stock_aabb_from_model(&s).unwrap();
    for cmd in ["plan.auto", "plan.toolpaths"] {
        crate::app::commands::run(cmd, &mut s, &mut crate::app::commands::CommandCtx::new(&mut NoDialogs, false));
    }
    assert_eq!(s.cam_engine.operations.len(), 3, "{}", s.status);
    // The copies a kerf apart (2 × 2).
    let shift = |o: &crate::scene::object::SceneObject| s.scene.world_matrix(o.id).unwrap().transform_point3(glam::DVec3::ZERO);
    let part_obj = s.scene.objects.iter().find(|o| matches!(o.kind, crate::scene::ObjectKind::Solid | crate::scene::ObjectKind::Part | crate::scene::ObjectKind::Workpiece) && o.cad_body_id.is_some()).unwrap();
    let base = shift(part_obj);
    let mut d: Vec<glam::DVec3> = s.scene.objects.iter().filter(|o| o.kind == crate::scene::ObjectKind::MachiningResult).map(|o| shift(o) - base).collect();
    d.sort_by(|a, b| (a.y, a.x).partial_cmp(&(b.y, b.x)).unwrap());
    let (px, py) = (part.size().x + kerf, part.size().y + kerf);
    let want = [glam::DVec3::new(px, 0.0, 0.0), glam::DVec3::new(0.0, py, 0.0), glam::DVec3::new(px, py, 0.0)];
    assert!(d.len() == 3 && d.iter().zip(want).all(|(a, b)| a.distance(b) < 0.01), "{d:?} want {want:?}");
    // The outline: no note about a web, and shorter than four outlines.
    let outline = s.cam_engine.operations.iter().find(|o| !o.plasma_contour.unwrap().hole).unwrap();
    let tp = &s.cam.toolpaths[&outline.toolpath_id.unwrap_or_else(|| panic!("no path: {}", s.status))];
    assert!(!tp.notes.iter().any(|n| n.contains("Steg")), "{:?}", tp.notes);
    use crate::cam::toolpath::MoveRole;
    let cut: f64 = tp.points.windows(2).filter(|w| w[1].role == MoveRole::Cut).map(|w| w[0].position.distance(w[1].position)).sum();
    let perimeter = 2.0 * (part.size().x + part.size().y);
    assert!(cut < 4.0 * perimeter * 0.85 && cut > 3.0 * perimeter * 0.85, "{cut} for four outlines of {perimeter}");
    if let Err(e) = crate::app::commands::build_program(&mut s, false) {
        panic!("{e}");
    }
    // Right click on a copy in the browser: one copy fewer, then none; the
    // sheet is planned again (as the app does after `plasma_replan`).
    let copies = |s: &AppState| s.scene.objects.iter().filter(|o| o.kind == crate::scene::ObjectKind::MachiningResult).map(|o| o.id).collect::<Vec<_>>();
    let replan = |s: &mut AppState| {
        assert!(std::mem::take(&mut s.plasma_replan));
        for cmd in ["plan.auto", "plan.toolpaths"] {
            crate::app::commands::run(cmd, s, &mut crate::app::commands::CommandCtx::new(&mut NoDialogs, false));
        }
    };
    assert!(copies(&s).iter().all(|id| s.cam.is_part_copy(*id)));
    crate::ui::model_tree::set_copies(&mut s, 3);
    assert_eq!(s.status, "Kopie gelöscht — noch 2 Kopie(n), Tafel wird neu geplant");
    replan(&mut s);
    assert_eq!((s.cam.tool_library.machine.plasma.copies, copies(&s).len()), (3, 2), "{}", s.status);
    crate::ui::model_tree::set_copies(&mut s, 1);
    replan(&mut s);
    assert_eq!((s.cam.tool_library.machine.plasma.copies, copies(&s).len()), (1, 0), "{}", s.status);
}

/// 2026-12-11: a DXF drawing becomes a plate — an outline with round
/// corners (polyline bulges), a Ø10 circle and a rectangular cut-out give a
/// 12 mm plate whose outline is the outer contour, the circle a hole, and
/// the plan makes paths for them (the through cut-out waits for a
/// sacrificial plate, as on any part).
#[test]
fn dxf_plate_is_recognised_and_planned() {
    // 120 × 80 with R5 corners as one closed LWPOLYLINE.
    let b = (std::f64::consts::PI / 8.0).tan();
    let v = [
        (5.0, 0.0, 0.0), (115.0, 0.0, b), (120.0, 5.0, 0.0), (120.0, 75.0, b),
        (115.0, 80.0, 0.0), (5.0, 80.0, b), (0.0, 75.0, 0.0), (0.0, 5.0, b),
    ];
    let mut e = String::from("0\nLWPOLYLINE\n8\n0\n90\n8\n70\n1\n");
    for (x, y, bulge) in v {
        e += &format!("10\n{x}\n20\n{y}\n42\n{bulge}\n");
    }
    e += "0\nCIRCLE\n8\n0\n10\n30\n20\n40\n40\n5\n";
    for (a, c) in [((70.0, 25.0), (100.0, 25.0)), ((100.0, 25.0), (100.0, 55.0)), ((100.0, 55.0), (70.0, 55.0)), ((70.0, 55.0), (70.0, 25.0))] {
        e += &format!("0\nLINE\n8\n0\n10\n{}\n20\n{}\n11\n{}\n21\n{}\n", a.0, a.1, c.0, c.1);
    }
    let text = format!("0\nSECTION\n2\nHEADER\n9\n$INSUNITS\n70\n4\n0\nENDSEC\n0\nSECTION\n2\nENTITIES\n{e}0\nENDSEC\n0\nEOF\n");
    let dir = tempfile::tempdir().unwrap();
    let dxf = dir.path().join("platte.dxf");
    std::fs::write(&dxf, text).unwrap();
    let drawing = crate::cad::dxf::read_dxf(&dxf).unwrap();
    assert_eq!((drawing.regions.len(), drawing.hole_count()), (1, 2));
    let step = crate::cad::dxf::plate_step_path(&dxf, 12.0);
    opencascade::primitives::Shape::write_all_step(&crate::cad::dxf::plate_shapes(&drawing, 12.0).unwrap(), &step).unwrap();
    let mut s = load(&step, None).unwrap();
    let kinds: Vec<_> = s.cam_engine.features.iter().map(label).collect();
    let outer = s.cam_engine.features.iter().find(|f| f.is_outer_part_contour()).unwrap_or_else(|| panic!("no outer contour: {kinds:?}"));
    assert!((outer.dimensions.depth - 12.0).abs() < 0.05, "{}", outer.dimensions.depth);
    assert!(
        s.cam_engine.features.iter().any(|f| f.kind == FeatureKind::Hole && (f.dimensions.primary - 10.0).abs() < 0.05),
        "no Ø10 hole: {kinds:?}"
    );
    crate::app::commands::create_stock_from_spec(&mut s).unwrap();
    for cmd in ["plan.auto", "plan.toolpaths"] {
        crate::app::commands::run(cmd, &mut s, &mut crate::app::commands::CommandCtx::new(&mut NoDialogs, false));
    }
    let made = s.cam_engine.operations.iter().filter(|o| o.toolpath_id.is_some()).count();
    eprintln!("features {kinds:?}, ops with paths {made}/{}", s.cam_engine.operations.len());
    assert!(made >= 2, "ops {:?}", s.cam_engine.operations.iter().map(|o| (&o.name, &o.strategy_notes)).collect::<Vec<_>>());
}

/// 2026-12-12: under the plasma the simulation bar shows the nozzle, not
/// the end of the arc: a 3 mm plate (material 3 mm), the zero on its top —
/// while cutting the nozzle stands at the cut height above the zero, not
/// 3.2 mm below it. The milling planner never runs on the plasma cutter.
#[test]
fn plasma_bar_shows_the_nozzle_height() {
    let (mut s, _dir) = dxf_plate_state(3.0);
    s.cam.tool_library.machine.process = crate::cam::plasma::MachineProcess::Plasma;
    let m = &mut s.cam.tool_library.machine.plasma;
    let i = m.active.min(m.materials.len() - 1);
    m.materials[i].thickness = 3.0;
    let cut_height = m.materials[i].cut_height;
    assert!(crate::app::commands::auto_plan_prepare(&mut s).is_none(), "no milling plan");
    assert!(s.cam_engine.operations.iter().all(|o| o.kind == crate::cam::OperationKind::PlasmaCutting), "{}", s.status);
    crate::app::commands::run("plan.toolpaths", &mut s, &mut crate::app::commands::CommandCtx::new(&mut NoDialogs, false));
    let top = crate::cam::CamSession::union_cad_aabb(&s.scene, &s.model_object_ids()).unwrap().max.z;
    s.cam.set_wcs(glam::DVec3::new(0.0, 0.0, top));
    s.cam.show_wcs = true;
    let tp = s.cam.toolpaths.values().next().expect("plasma path");
    let tip = tp.points.iter().filter(|p| p.role == crate::cam::toolpath::MoveRole::Cut).map(|p| p.position).next().unwrap();
    assert!((s.cam.to_wcs(tip).z + 3.2).abs() < 1e-6, "the arc ends 0.2 under the sheet");
    let shown = s.cam.shown_tool_position(tip).z;
    assert!((shown - cut_height).abs() < 1e-6, "nozzle at the cut height: {shown}");
}

/// 2026-12-17: a plate thicker or thinner than the sheet the material is for
/// (5 mm): the nozzle stands at the cut height over the plate itself, shown
/// in the bar and drawn (the torch's mount) alike.
#[test]
fn plasma_nozzle_stands_over_the_real_plate() {
    for thick in [3.0, 6.0, 12.0] {
        let (mut s, _dir) = dxf_plate_state(thick);
        s.cam.tool_library.machine.process = crate::cam::plasma::MachineProcess::Plasma;
        let m = s.cam.tool_library.machine.plasma.material().unwrap().clone();
        assert!((m.thickness - 5.0).abs() < 1e-9);
        // Planning warns of the chart line for another sheet.
        crate::app::commands::run("plan.auto", &mut s, &mut crate::app::commands::CommandCtx::new(&mut NoDialogs, false));
        let said = s.error.take().unwrap_or_default();
        assert!(s.show_error_modal && said.contains(&format!("{thick:.2} mm")) && said.contains("5.00 mm"), "{said}");
        // A line that fits is named; chosen, the warning is gone.
        let fits = crate::cam::plasma::PlasmaMaterial { name: "passt".into(), thickness: thick, ..m.clone() };
        let paths = |s: &mut AppState| {
            crate::app::commands::run("plan.toolpaths", s, &mut crate::app::commands::CommandCtx::new(&mut NoDialogs, false));
            s.cam_engine.operations.iter().filter(|o| o.toolpath_id.is_some()).count()
        };
        // No paths with it, asked for by the command or any other way.
        assert_eq!(paths(&mut s), 0, "{}", s.status);
        assert!(s.error.take().is_some_and(|e| e.contains("keine Bahnen")) && s.cam.toolpaths.is_empty());
        let _ = s.cam.generate_planned_toolpaths_ex(&mut s.cam_engine, &mut s.scene, s.document.as_ref());
        assert!(s.cam.toolpaths.is_empty());
        s.cam.tool_library.machine.plasma.materials.push(fits);
        assert!(s.cam.tool_library.machine.plasma.thickness_warning(thick).unwrap().contains("passt"));
        s.cam.tool_library.machine.plasma.active = 1;
        crate::app::commands::run("plan.auto", &mut s, &mut crate::app::commands::CommandCtx::new(&mut NoDialogs, false));
        assert!(s.error.is_none(), "{:?}", s.error);
        // Paths and program now; on the wrong line no program is written
        // from them, though nothing was computed again.
        assert_eq!(paths(&mut s), 3, "{}", s.status);
        assert_eq!(s.check_path_inputs(), 0);
        assert!(crate::app::commands::build_program(&mut s, false).is_ok());
        s.cam.tool_library.machine.plasma.active = 0;
        assert!(!s.cam.toolpaths.is_empty());
        let e = crate::app::commands::build_program(&mut s, false).unwrap_err();
        assert!(e.contains("5.00 mm") && e.contains("kein Programm"), "{e}");
        // Another line for this thickness, slower: the paths are outdated.
        let slow = crate::cam::plasma::PlasmaMaterial { feed: 1000.0, ..s.cam.tool_library.machine.plasma.materials[1].clone() };
        s.cam.tool_library.machine.plasma.materials.push(slow);
        s.cam.tool_library.machine.plasma.active = 2;
        assert_eq!(s.check_path_inputs(), 3);
        assert!(crate::app::commands::build_program(&mut s, false).is_err(), "no path left");
        assert_eq!(paths(&mut s), 3, "{}", s.status);
        s.cam.tool_library.machine.plasma.active = 0;
        assert_eq!(paths(&mut s), 0, "{}", s.status);
        assert!(s.cam.toolpaths.is_empty(), "the old ones are gone");
        assert!(crate::app::commands::build_program(&mut s, false).is_err());
        s.error = None;
        s.cam.tool_library.machine.plasma.active = 1;
        for cmd in ["plan.auto", "plan.toolpaths"] {
            crate::app::commands::run(cmd, &mut s, &mut crate::app::commands::CommandCtx::new(&mut NoDialogs, false));
        }
        let top = crate::cam::CamSession::union_cad_aabb(&s.scene, &s.model_object_ids()).unwrap().max.z;
        let tp = s.cam.toolpaths.values().next().expect("plasma path");
        let tip = tp.points.iter().find(|p| p.role == crate::cam::toolpath::MoveRole::Cut).unwrap().position;
        s.cam.show_wcs = false;
        let shown = s.cam.shown_tool_position(tip).z;
        assert!((shown - top - m.cut_height).abs() < 1e-3, "{thick} mm: nozzle {shown}, top {top}");
        let drawn = tip.z + s.cam.active_tool_spec().unwrap().mount.as_ref().expect("torch mount").holder_z0();
        assert!((drawn - shown).abs() < 1e-6, "{thick} mm: drawn {drawn}, shown {shown}");
    }
}

/// 2026-12-13: the clamping axis is chosen by a click on the part — a plane
/// face: its normal is the axis and that face goes into the jaws; a
/// cylinder face: its axis. The viewport shows the axis.
#[test]
fn the_clicked_face_chooses_the_clamping_axis() {
    use crate::cam::machine_kinematics::{RotaryAxis, RotaryAxisName, RotaryChuck, RotaryConfig};
    let chuck = RotaryChuck { axis_height: 80.0, axis_cross: 0.0, face_pos: -100.0, chuck_d: 100.0, body_len: 55.0, jaw_len: 30.0, on_table: true };
    let (mut s, _dir) = dxf_plate_state(20.0);
    s.cam_engine.machine_kinematics.rotary = RotaryConfig::Configured(RotaryAxis {
        name: RotaryAxisName::A,
        axis_machine: DVec3::X,
        limits_deg: Some((-180.0, 180.0)),
        center_wcs: None,
        reversed: false,
        chuck: Some(chuck),
    });
    s.cam.tool_library.machine.kinematics = s.cam_engine.machine_kinematics;
    let face = |s: &AppState, pick: &dyn Fn(&crate::cad::geometry::CadFace) -> bool| {
        s.document.as_ref().unwrap().bodies.iter().flat_map(|b| b.faces.iter()).find(|f| pick(f)).unwrap().id
    };
    // Nothing clicked: no axis shown.
    assert!(crate::app::part_pose::clamp_axis_segment(&s).is_none());
    // The side face at +Y: its normal is the axis, the face into the jaws.
    let side = face(&s, &|f| f.surface_kind == crate::cad::geometry::CadSurfaceKind::Plane && f.normal.dot(DVec3::Y) > 0.99);
    s.cam_engine.selected_face_ids = vec![side];
    let c = crate::app::part_pose::selected_clamp_axis(&s).unwrap();
    assert!(c.clamped_face && (c.dir - DVec3::Y).length() < 1e-6, "{c:?}");
    let (a, b, clamped) = crate::app::part_pose::clamp_axis_segment(&s).unwrap();
    assert!(clamped && a.y > b.y, "drawn from the clamped face: {a:?} → {b:?}");
    // Drawn only while the chuck is: not before it stands there, not hidden,
    // not taken off the table.
    let drawn = |s: &AppState| crate::app::part_pose::clamp_axis_in_view(s).is_some();
    s.ribbon_tab = crate::app::state::RibbonTab::Vorbereiten;
    assert!(!drawn(&s), "no chuck in the scene yet");
    s.cam.sync_chuck_object(&mut s.scene);
    assert!(drawn(&s), "chuck on the table");
    let id = s.cam.chuck_object_id().unwrap();
    s.scene.set_visible(id, false).unwrap();
    assert!(!drawn(&s), "chuck hidden");
    let put = |s: &mut AppState, on_table: bool| {
        if let RotaryConfig::Configured(a) = &mut s.cam.tool_library.machine.kinematics.rotary {
            a.chuck = Some(RotaryChuck { on_table, ..chuck });
        }
        s.cam.sync_chuck_object(&mut s.scene);
    };
    put(&mut s, false);
    assert!(!drawn(&s), "chuck taken off the table");
    put(&mut s, true);
    assert!(drawn(&s), "chuck back on the table");
    // „Andere Seite“ does not apply: the clicked face is the clamped end.
    for flip in [false, true] {
        let (change, _) = crate::app::part_pose::mount_on_rotary_pose(&s, 10.0, flip).unwrap();
        let n = change.pose.transform_vector3(DVec3::Y).normalize();
        assert!((n + DVec3::X).length() < 1e-6, "the face looks into the chuck (−X): {n:?}");
    }
    // A hole's cylinder: its axis (Z of the plate) onto the rotary axis.
    let hole = face(&s, &|f| f.cylinder_axis.is_some_and(|a| a.length_squared() > 0.5));
    s.cam_engine.selected_face_ids = vec![hole];
    let c = crate::app::part_pose::selected_clamp_axis(&s).unwrap();
    assert!(!c.clamped_face && c.dir.cross(DVec3::Z).length() < 1e-6, "{c:?}");
    let (change, _) = crate::app::part_pose::mount_on_rotary_pose(&s, 10.0, false).unwrap();
    assert!(change.pose.transform_vector3(DVec3::Z).normalize().cross(DVec3::X).length() < 1e-6);
}

/// 2026-12-13: indexed tube cutting — a rectangular tube clamped on the
/// rotary axis by a click on its end face; the plasma plan cuts the
/// openings of each flat side with that side turned up: two openings on
/// top (A 0), a hole in the +Y side (turned up by A); the program turns A
/// between the sides, has no Z, one torch start per opening.
#[test]
fn a_tube_is_cut_side_by_side_on_the_rotary_axis() {
    use crate::cam::machine_kinematics::{RotaryAxis, RotaryAxisName, RotaryChuck, RotaryConfig};
    use opencascade::primitives::Shape;
    let dir = tempfile::tempdir().unwrap();
    let step = dir.path().join("rohr.step");
    // 200 × 60 × 40, wall 3: Ø20 and a 30 × 15 window on top, Ø10 and Ø8
    // in +Y.
    let outer = Shape::box_from_corners(DVec3::new(0.0, -30.0, -20.0), DVec3::new(200.0, 30.0, 20.0));
    let inner = Shape::box_from_corners(DVec3::new(-1.0, -27.0, -17.0), DVec3::new(201.0, 27.0, 17.0));
    let mut tube: Shape = outer.subtract(&inner).into();
    for cutter in [
        Shape::cylinder(DVec3::new(50.0, 0.0, 10.0), 10.0, DVec3::Z, 20.0),
        Shape::box_from_corners(DVec3::new(105.0, -7.5, 10.0), DVec3::new(135.0, 7.5, 30.0)),
        Shape::cylinder(DVec3::new(160.0, 20.0, 0.0), 5.0, DVec3::Y, 20.0),
        Shape::cylinder(DVec3::new(180.0, 20.0, 0.0), 4.0, DVec3::Y, 20.0),
    ] {
        tube = tube.subtract(&cutter).into();
    }
    Shape::write_all_step(&[tube], &step).unwrap();
    let chuck = RotaryChuck { axis_height: 80.0, axis_cross: 0.0, face_pos: -100.0, chuck_d: 100.0, body_len: 55.0, jaw_len: 30.0, on_table: true };
    let mut s = load_with(&step, None, |s| {
        s.cam_engine.machine_kinematics.rotary = RotaryConfig::Configured(RotaryAxis {
            name: RotaryAxisName::A,
            axis_machine: DVec3::X,
            limits_deg: None,
            center_wcs: None,
            reversed: false,
            chuck: Some(chuck),
        });
        s.cam.tool_library.machine.kinematics = s.cam_engine.machine_kinematics;
        s.cam.tool_library.machine.process = crate::cam::plasma::MachineProcess::Plasma;
        let m = &mut s.cam.tool_library.machine.plasma;
        m.materials[0].thickness = 3.0;
    })
    .unwrap();
    // The end face at X 0 into the jaws.
    let end = s
        .document
        .as_ref()
        .unwrap()
        .bodies
        .iter()
        .flat_map(|b| b.faces.iter())
        .find(|f| f.surface_kind == crate::cad::geometry::CadSurfaceKind::Plane && f.normal.dot(DVec3::X).abs() > 0.99 && f.center.x < 1.0)
        .unwrap()
        .id;
    s.cam_engine.selected_face_ids = vec![end];
    let (change, mount) = crate::app::part_pose::mount_on_rotary_pose(&s, 10.0, false).unwrap();
    assert!(s.request_repose(change, |_| true));
    s.pending_mount = Some(mount);
    let (path, pose, _) = s.pending_reimport.take().unwrap();
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import_posed(&path, 0.2, Some(pose)).unwrap();
    s.apply_import(doc, scene, Some(pose));
    assert!(s.cam.rotary_mount.is_some());
    assert!(s.cam_engine.selected_face_ids.is_empty(), "the end face clicked for the axis is no pick for the plan");
    let tube = s.cam.plasma_tube(&s.scene, s.document.as_ref().unwrap()).expect("a tube");
    assert_eq!(tube.sides.len(), 4, "{:?}", tube.sides);
    assert!(tube.sides.iter().all(|t| (t.wall - 3.0).abs() < 1e-6), "{:?}", tube.sides);
    for cmd in ["plan.auto", "plan.toolpaths"] {
        crate::app::commands::run(cmd, &mut s, &mut crate::app::commands::CommandCtx::new(&mut NoDialogs, false));
        eprintln!("{cmd}: {}", s.status);
    }
    // One plasma cutting per opening, side by side.
    assert_eq!(s.cam_engine.operations.len(), 4, "{}", s.status);
    let mut tp: Option<crate::cam::Toolpath> = None;
    for op in &s.cam_engine.operations {
        assert!(op.plasma_contour.is_some_and(|c| c.hole) && op.name.contains("Seite"), "{}", op.name);
        let tid = op.toolpath_id.unwrap_or_else(|| panic!("no path: {:?}", op.strategy_notes));
        let p = &s.cam.toolpaths[&tid];
        let mut a: Vec<f64> = p.points.iter().filter_map(|q| q.rotary_deg).collect();
        a.dedup();
        assert_eq!(a.len(), 1, "one opening, one side: {a:?}");
        match tp.as_mut() {
            None => tp = Some(p.clone()),
            Some(t) => t.points.extend(p.points.iter().cloned()),
        }
    }
    let tp = tp.unwrap();
    assert!(tp.rotary.is_some() && tp.points.iter().all(|p| p.rotary_deg.is_some()));
    use crate::cam::toolpath::MoveRole;
    let pierces: Vec<_> = tp.points.iter().filter(|p| p.role == MoveRole::Plunge).collect();
    assert_eq!(pierces.len(), 4, "four openings");
    let mut angles: Vec<f64> = pierces.iter().map(|p| p.rotary_deg.unwrap()).collect();
    angles.dedup();
    assert_eq!(angles.len(), 2, "two sides: {angles:?}");
    // On the machine every cut lies under the side turned up: the top wall
    // (outer 20 above the axis), the +Y wall (outer 30), 3 mm + 0.2 through;
    // the hole of the +Y side straight over the axis.
    let axis_z = s.cam.rotary_mount.unwrap().jaw_end().z;
    for p in tp.points.iter().filter(|p| p.role == MoveRole::Cut) {
        let q = crate::cam::plasma::machine_position(&tp, p);
        let dz = q.z - axis_z;
        assert!((dz - 16.8).abs() < 1e-6 || (dz - 26.8).abs() < 1e-6, "cut at {dz} above the axis");
        if (dz - 26.8).abs() < 1e-6 {
            assert!(q.y.abs() < 6.0, "the side hole turned up over the axis: {q:?}");
        }
    }
    // Turned only from above the circle the tube's edges swing through
    // (60 × 40: √(30² + 20²) from the axis).
    let swing = (30.0f64 * 30.0 + 20.0 * 20.0).sqrt();
    let axis_at = s.cam.rotary_mount.unwrap().jaw_end();
    let from_axis = |p: &crate::cam::toolpath::ToolpathPoint| {
        let d = crate::cam::plasma::machine_position(&tp, p) - axis_at;
        (d - DVec3::X * d.x).length()
    };
    // From one cutting to the next the tube turns with the torch outside
    // that circle.
    let mut turns = 0;
    for w in tp.points.windows(2) {
        if w[0].rotary_deg != w[1].rotary_deg {
            turns += 1;
            assert!(from_axis(&w[0]) > swing + 0.9 && from_axis(&w[1]) > swing + 0.9, "turned at {} / {}", from_axis(&w[0]), from_axis(&w[1]));
        }
    }
    assert_eq!(turns, 1);
    // QtPlasmaC's tube mode: the program moves Z and probes every pierce.
    let g = crate::app::commands::build_program(&mut s, false).unwrap();
    check_tube_mode_program(&g, 4);
    for top in [20.0, 30.0] {
        // Surfaces over the axis (Z 0).
        assert!(g.contains(&format!("#<top>={top:.3}\n")), "{top}: {g}");
    }
    // Turned only above the edges' circle: the nozzle's height at each A.
    let mut z = f64::INFINITY;
    let mut a_now = None;
    for l in g.lines() {
        if let Some(a) = word(l, 'A') {
            if a_now.is_some_and(|n: f64| (n - a).abs() > 1e-6) {
                assert!(z > swing + 0.9, "turned at Z {z}: {l}");
            }
            a_now = Some(a);
        }
        if l.starts_with("G0 Z") {
            z = word(l, 'Z').unwrap_or(z);
        }
    }
    // Height left to QtPlasmaC (2.9): no Z.
    s.cam.tool_library.machine.plasma.tube_program = crate::cam::plasma::TubeProgram::HeightControl;
    let g = crate::app::commands::build_program(&mut s, false).unwrap();
    s.cam.tool_library.machine.plasma.tube_program = Default::default();
    eprintln!("{}", g.lines().filter(|l| l.contains('A')).collect::<Vec<_>>().join("\n"));
    assert!(g.contains("Safe Height mindestens"), "{g}");
    assert!(!g.contains('Z'), "no Z");
    assert_eq!(g.matches("M3 $0 S1").count(), 4);
    assert_eq!(g.lines().filter(|l| l.starts_with("G0 A")).count(), 2, "A turned to each side");
    for tid in s.cam_engine.operations.iter().filter_map(|o| o.toolpath_id).collect::<Vec<_>>() {
        s.cam.active_toolpath = Some(tid);
        let report = s.cam.scan_active_path_collisions(Some(&s.cam_engine), &s.scene, false).unwrap().clone();
        assert!(report.hits.is_empty(), "{}: {:?}", report.summary(), report.hits);
    }
    // Played path by path in the simulation: the view keeps every path's
    // side up, also the second path on the turned side (it had turned back
    // to the setup's 0°), the torch over it.
    s.ribbon_tab = crate::app::state::RibbonTab::Simulation;
    let ops = s.cam_engine.operations.clone();
    for (k, op) in ops.iter().enumerate() {
        s.cam.active_toolpath = op.toolpath_id;
        s.cam.playback.progress = 0.5;
        let now = 10.0 * k as f64;
        crate::app::sim_machine_pose::frame(&mut s, now);
        crate::app::sim_machine_pose::frame(&mut s, now + 5.0);
        let cam = &s.viewport.camera;
        let n = op.plasma_contour.unwrap().normal;
        let up = cam.machine_pose.transform_vector3(n);
        assert!(up.abs_diff_eq(DVec3::Z, 1e-6), "{}: its side shown {up:?}", op.name);
        assert!(cam.tool_pose.abs_diff_eq(cam.machine_pose, 1e-6), "{}: the torch over it", op.name);
    }
    s.ribbon_tab = crate::app::state::RibbonTab::Vorbereiten;
    // One cutting of every opening (the others off): within its path the
    // torch stands still on the machine while the tube turns, in 5° steps.
    let ids: Vec<_> = s.cam_engine.operations.iter().map(|o| o.id).collect();
    for (k, id) in ids.iter().enumerate() {
        let op = s.cam_engine.operation_mut(*id).unwrap();
        op.enabled = k == 0;
        op.plasma_contour = None;
    }
    crate::app::commands::run("plan.toolpaths", &mut s, &mut crate::app::commands::CommandCtx::new(&mut NoDialogs, false));
    let tid = s.cam_engine.operations[0].toolpath_id.unwrap_or_else(|| panic!("{}", s.status));
    let tp = s.cam.toolpaths[&tid].clone();
    let from_axis = |p: &crate::cam::toolpath::ToolpathPoint| {
        let d = crate::cam::plasma::machine_position(&tp, p) - axis_at;
        (d - DVec3::X * d.x).length()
    };
    assert_eq!(tp.points.iter().filter(|p| p.role == MoveRole::Plunge).count(), 4);
    let mut turns = 0;
    for w in tp.points.windows(2) {
        if w[0].rotary_deg != w[1].rotary_deg {
            turns += 1;
            assert!(from_axis(&w[0]) > swing + 0.9 && from_axis(&w[1]) > swing + 0.9, "turned at {} / {}", from_axis(&w[0]), from_axis(&w[1]));
            let (a, b) = (crate::cam::plasma::machine_position(&tp, &w[0]), crate::cam::plasma::machine_position(&tp, &w[1]));
            assert!(a.distance(b) < 1e-6, "the torch moved while turning: {a:?} → {b:?}");
        }
    }
    assert_eq!(turns, 18);
    s.cam.active_toolpath = Some(tid);
    let report = s.cam.scan_active_path_collisions(Some(&s.cam_engine), &s.scene, false).unwrap().clone();
    assert!(report.hits.is_empty(), "{}: {:?}", report.summary(), report.hits);
    // Turned without lifting out of the swing (as before 2026-12-13): the
    // check finds the torch in the tube.
    let mut low = tp.clone();
    low.points.retain(|p| from_axis(p) < swing);
    s.cam.toolpaths.insert(tid, low);
    let report = s.cam.scan_active_path_collisions(Some(&s.cam_engine), &s.scene, false).unwrap().clone();
    assert!(report.hits.iter().any(|h| h.kind == crate::cam::CollisionKind::RapidInsideStock), "{}: {:?}", report.summary(), report.hits);
    // The same tube under the laser: its header, both programs read back.
    let l = &mut s.cam.tool_library.machine.laser;
    l.materials[0].thickness = 3.0;
    for cmd in ["process.laser", "plan.auto", "plan.toolpaths"] {
        crate::app::commands::run(cmd, &mut s, &mut crate::app::commands::CommandCtx::new(&mut NoDialogs, false));
        eprintln!("{cmd}: {}", s.status);
    }
    let g = crate::app::commands::build_program(&mut s, false).unwrap();
    assert!(g.contains("CAMbene Laser - QtPlasmaC") && g.contains("Am Laser einstellen") && g.contains("ohne Laserstrahl"), "{g}");
    assert_eq!(g.matches("M3 $0 S1").count(), 4);
    s.cam.tool_library.machine.laser.tube_program = crate::cam::plasma::TubeProgram::HeightControl;
    let g = crate::app::commands::build_program(&mut s, false).unwrap();
    assert!(g.contains("trifft der Laserkopf") && !g.lines().any(|l| l.starts_with("G") && l.contains('Z')), "{g}");
}

/// The number after the letter `c` in a program line (`None`: none, or an
/// expression).
fn word(l: &str, c: char) -> Option<f64> {
    l.split_whitespace().find_map(|w| w.strip_prefix(c)?.parse().ok())
}

/// What QtPlasmaC's filter and tube mode need of a program: the magic comment
/// with its hyphen, a travel in X/Y seen with the filter's Z handling before
/// each M3, a probing per pierce, no torch on while travelling.
fn check_tube_mode_program(g: &str, cuts: usize) {
    assert!(g.contains("\n#<tube-cut>=1\n"), "{g}");
    assert_eq!(g.matches("M3 $0 S1").count(), cuts, "{g}");
    assert_eq!(g.matches("M5 $0\n").count(), cuts, "{g}");
    assert_eq!(g.matches("G38.2 Z").count(), cuts, "{g}");
    assert!(g.trim_end().ends_with("M2"));
    let (mut filter_z, mut travelled, mut on, mut inverse) = (true, false, false, false);
    for l in g.lines().filter(|l| !l.starts_with('(')) {
        match l {
            "#<keep-z-motion>=0" => filter_z = true,
            "#<keep-z-motion>=1" | "#<tube-cut>=1" => filter_z = false,
            "G93" => inverse = true,
            "G94" => inverse = false,
            _ => {}
        }
        assert!(!(filter_z && l.contains('Z')), "the filter drops {l}");
        if filter_z && l.starts_with("G0 X") {
            travelled = true;
        }
        if l.starts_with("M3 ") {
            assert!(travelled, "M3 without a travel before it");
            on = true;
        }
        if l.starts_with("M5 ") {
            (on, travelled) = (false, false);
        }
        assert!(!(on && l.starts_with("G0")), "rapid with the arc on: {l}");
        if l.starts_with("G1 X") {
            assert_eq!(l.contains('A'), inverse, "{l}");
            assert!(word(l, 'F').is_some_and(|f| f > 0.0), "{l}");
        }
        if l.starts_with("G1 Z") {
            assert!(!inverse, "{l}");
        }
    }
    assert!(!inverse);
}

/// `part` (along X, axis Y 0 Z 0) loaded on a plasma machine with an A axis
/// and clamped at its end face at X 0.
fn clamped_for_plasma(part: opencascade::primitives::Shape, dir: &std::path::Path, limits: Option<(f64, f64)>) -> AppState {
    use crate::cam::machine_kinematics::{RotaryAxis, RotaryAxisName, RotaryChuck, RotaryConfig};
    let step = dir.join("teil.step");
    opencascade::primitives::Shape::write_all_step(&[part], &step).unwrap();
    let chuck = RotaryChuck { axis_height: 80.0, axis_cross: 0.0, face_pos: -100.0, chuck_d: 100.0, body_len: 55.0, jaw_len: 30.0, on_table: true };
    let mut s = load_with(&step, None, |s| {
        s.cam_engine.machine_kinematics.rotary = RotaryConfig::Configured(RotaryAxis {
            name: RotaryAxisName::A,
            axis_machine: DVec3::X,
            limits_deg: limits,
            center_wcs: None,
            reversed: false,
            chuck: Some(chuck),
        });
        s.cam.tool_library.machine.kinematics = s.cam_engine.machine_kinematics;
        s.cam.tool_library.machine.process = crate::cam::plasma::MachineProcess::Plasma;
        s.cam.tool_library.machine.plasma.materials[0].thickness = 3.0;
    })
    .unwrap();
    let end = s
        .document
        .as_ref()
        .unwrap()
        .bodies
        .iter()
        .flat_map(|b| b.faces.iter())
        .find(|f| f.surface_kind == crate::cad::geometry::CadSurfaceKind::Plane && f.normal.dot(DVec3::X).abs() > 0.99 && f.center.x < 1.0)
        .unwrap()
        .id;
    s.cam_engine.selected_face_ids = vec![end];
    let (change, mount) = crate::app::part_pose::mount_on_rotary_pose(&s, 10.0, false).unwrap();
    assert!(s.request_repose(change, |_| true));
    s.pending_mount = Some(mount);
    let (path, pose, _) = s.pending_reimport.take().unwrap();
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import_posed(&path, 0.2, Some(pose)).unwrap();
    s.apply_import(doc, scene, Some(pose));
    assert!(s.cam.rotary_mount.is_some());
    s
}

fn run_commands(s: &mut AppState, cmds: &[&str]) {
    for cmd in cmds {
        crate::app::commands::run(cmd, s, &mut crate::app::commands::CommandCtx::new(&mut NoDialogs, false));
        eprintln!("{cmd}: {}", s.status);
    }
}

/// Ø60 × 3 × 200: Ø20 and a 30 × 15 window on top, Ø10 in +Y.
fn round_tube_with_openings() -> opencascade::primitives::Shape {
    use opencascade::primitives::Shape;
    let outer = Shape::cylinder(DVec3::ZERO, 30.0, DVec3::X, 200.0);
    let mut tube: Shape = outer.subtract(&Shape::cylinder(DVec3::new(-1.0, 0.0, 0.0), 27.0, DVec3::X, 202.0)).into();
    for cutter in [
        Shape::cylinder(DVec3::new(50.0, 0.0, 10.0), 10.0, DVec3::Z, 30.0),
        Shape::box_from_corners(DVec3::new(105.0, -7.5, 10.0), DVec3::new(135.0, 7.5, 40.0)),
        Shape::cylinder(DVec3::new(160.0, 10.0, 0.0), 5.0, DVec3::Y, 30.0),
    ] {
        tube = tube.subtract(&cutter).into();
    }
    tube
}

/// 2026-12-31: a round tube on the rotary axis got the form last used, a
/// block, and so was shown solid. The dialog opens with a round tube for it;
/// the next part starts from the form the user chose. A square tube and a
/// solid shaft keep that form.
#[test]
fn a_round_tube_on_the_axis_gets_round_stock() {
    use crate::cam::stock_spec::StockForm;
    use crate::ui::stock_dialog::{StockDialog, accept};
    use opencascade::primitives::Shape;
    let square: Shape = Shape::box_from_corners(DVec3::new(0.0, -30.0, -30.0), DVec3::new(200.0, 30.0, 30.0))
        .subtract(&Shape::box_from_corners(DVec3::new(-1.0, -27.0, -27.0), DVec3::new(201.0, 27.0, 27.0)))
        .into();
    let shaft = Shape::cylinder(DVec3::ZERO, 30.0, DVec3::X, 200.0);
    for (what, part, round) in [("tube", round_tube_with_openings(), true), ("square", square, false), ("shaft", shaft, false)] {
        let dir = tempfile::tempdir().unwrap();
        let mut s = clamped_for_plasma(part, dir.path(), None);
        assert_eq!(s.stock_spec.form, StockForm::Rect);
        let bb = crate::app::commands::stock_aabb_from_model(&s).unwrap();
        let d = StockDialog::open(&s, bb);
        assert_eq!(d.spec.form == StockForm::Round, round, "{what}");
        accept(&mut s, &d).unwrap();
        assert_eq!(s.cam.stock.as_ref().unwrap().bore() > 26.9, round, "{what}");
        assert_eq!((s.stock_spec.form, s.stock_spec.wall), (StockForm::Rect, 0.0), "{what}");
        if round {
            // Not clamped: as last used.
            s.cam.rotary_mount = None;
            assert_eq!(StockDialog::open(&s, bb).spec.form, StockForm::Rect);
        }
    }
}

/// 2026-12-17: a round tube on the rotary axis was planned as a flat plate
/// (cuts along its middle, the axis standing). Now its openings are cut with
/// the tube turning under the torch: always straight over the axis, at one
/// height, the path on the wall and the openings where they are.
#[test]
fn a_round_tube_turns_under_the_torch() {
    use crate::cam::toolpath::MoveRole;
    let dir = tempfile::tempdir().unwrap();
    let mut s = clamped_for_plasma(round_tube_with_openings(), dir.path(), None);
    let tube = s.cam.plasma_tube(&s.scene, s.document.as_ref().unwrap()).expect("a tube");
    let round = tube.round.expect("round");
    assert!(tube.sides.is_empty() && (round.outer - 30.0).abs() < 1e-6 && (round.wall - 3.0).abs() < 1e-6, "{tube:?}");
    run_commands(&mut s, &["plan.auto", "plan.toolpaths"]);
    assert_eq!(s.cam_engine.operations.len(), 3, "{}", s.status);
    let axis_at = s.cam.rotary_mount.unwrap().jaw_end();
    let kerf = s.cam.tool_library.machine.plasma.material().unwrap().kerf;
    let mut mids = Vec::new();
    for op in s.cam_engine.operations.clone() {
        let tid = op.toolpath_id.unwrap_or_else(|| panic!("{}: {:?}", op.name, op.strategy_notes));
        let tp = s.cam.toolpaths[&tid].clone();
        let mut angles = (f64::INFINITY, f64::NEG_INFINITY);
        let mut off: f64 = 0.0;
        let hole = op.name.contains('Ø');
        // Middle of the opening in the part: the wall's, for the holes.
        let key = op.plasma_contour.unwrap();
        for p in tp.points.iter().filter(|p| p.role == MoveRole::Cut) {
            let q = crate::cam::plasma::machine_position(&tp, p) - axis_at;
            assert!(q.y.abs() < 1e-6, "{}: {} beside the axis", op.name, q.y);
            assert!((q.z - 26.8).abs() < 1e-6, "{}: cut at {}", op.name, q.z);
            let a = p.rotary_deg.unwrap();
            angles = (angles.0.min(a), angles.1.max(a));
            if hole {
                // Distance from the drill's axis, seen at the wall's middle.
                let d = p.position - axis_at;
                let on_wall = DVec3::new(d.x, d.y, d.z) * DVec3::new(1.0, 28.5 / 26.8, 28.5 / 26.8);
                let n = key.normal;
                let c = key.at - axis_at;
                let r = (on_wall - c) - n * (on_wall - c).dot(n);
                off = off.max(r.length());
            }
        }
        if hole {
            let r = if op.name.contains("20") { 10.0 } else { 5.0 };
            assert!((off - (r - 0.5 * kerf)).abs() < 0.15, "{}: {off} from the middle", op.name);
        }
        mids.push((0.5 * (angles.0 + angles.1), angles.1 - angles.0));
        s.cam.active_toolpath = Some(tid);
        let report = s.cam.scan_active_path_collisions(Some(&s.cam_engine), &s.scene, false).unwrap().clone();
        assert!(report.hits.is_empty(), "{}: {}: {:?}", op.name, report.summary(), report.hits);
    }
    eprintln!("{mids:?}");
    assert!(mids.iter().all(|m| m.1 > 5.0), "the tube turns in every cut: {mids:?}");
    assert_eq!(mids.iter().filter(|m| m.0.abs() < 3.0).count(), 2, "two on top: {mids:?}");
    assert_eq!(mids.iter().filter(|m| (m.0.abs() - 90.0).abs() < 3.0).count(), 1, "one turned up: {mids:?}");
    let g = crate::app::commands::build_program(&mut s, false).unwrap();
    check_tube_mode_program(&g, 3);
    assert_eq!(g.matches("#<top>=30.000\n").count(), 3, "{g}");
    // The torch over the axis all the time; the feed on the surface.
    let feed = s.cam.tool_library.machine.plasma.material().unwrap().feed;
    let (mut at, mut y0): (Option<(f64, f64)>, Option<f64>) = (None, None);
    for l in g.lines().filter(|l| l.starts_with("G0 X") || l.starts_with("G1 X")) {
        let (x, y) = (word(l, 'X').unwrap(), word(l, 'Y').unwrap());
        assert!((y - *y0.get_or_insert(y)).abs() < 1e-6, "{l}");
        let a = word(l, 'A').or(at.map(|p| p.1)).unwrap();
        if let (Some((px, pa)), true, Some(v)) = (at, word(l, 'A').is_some() && l.starts_with("G1"), word(l, 'F')) {
            let len = (x - px).hypot((a - pa).to_radians() * 30.0);
            if len > 0.2 {
                assert!(v * len < feed * 1.02 && v * len > feed * 0.55, "{} mm/min: {l}", v * len);
            }
        }
        at = Some((x, a));
    }
    // The program for 2.9: no Z, the cuts with A as well.
    s.cam.tool_library.machine.plasma.tube_program = crate::cam::plasma::TubeProgram::HeightControl;
    let g = crate::app::commands::build_program(&mut s, false).unwrap();
    assert!(!g.contains('Z') && !g.contains("tube-cut"), "{g}");
    assert_eq!(g.matches("M3 $0 S1").count(), 3);
    assert_eq!(g.matches("G93\n").count(), g.matches("G94\n").count(), "{g}");
    assert!(g.lines().any(|l| l.starts_with("G1 X") && l.contains(" A") && l.contains("F[")), "{g}");
    s.cam.tool_library.machine.plasma.tube_program = Default::default();
    // All openings in one cutting: round the tube at the clearance.
    let ids: Vec<_> = s.cam_engine.operations.iter().map(|o| o.id).collect();
    for (k, id) in ids.iter().enumerate() {
        let op = s.cam_engine.operation_mut(*id).unwrap();
        op.enabled = k == 0;
        op.plasma_contour = None;
    }
    run_commands(&mut s, &["plan.toolpaths"]);
    let tid = s.cam_engine.operations[0].toolpath_id.unwrap_or_else(|| panic!("{}", s.status));
    let tp = s.cam.toolpaths[&tid].clone();
    assert_eq!(tp.points.iter().filter(|p| p.role == MoveRole::Plunge).count(), 3);
    for w in tp.points.windows(2) {
        let mid = 0.5 * (w[0].position + w[1].position) - axis_at;
        let r = (mid - DVec3::X * mid.x).length();
        assert!(w[1].role != MoveRole::RapidTraverse || r > 30.5, "a rapid through the tube at {r}");
    }
    s.cam.active_toolpath = Some(tid);
    let report = s.cam.scan_active_path_collisions(Some(&s.cam_engine), &s.scene, false).unwrap().clone();
    assert!(report.hits.is_empty(), "{}: {:?}", report.summary(), report.hits);
    let g = crate::app::commands::build_program(&mut s, false).unwrap();
    check_tube_mode_program(&g, 3);
    // The same 8 mm lower, in the wall: found.
    let mut low = tp.clone();
    let ax = tp.rotary.unwrap();
    for p in low.points.iter_mut().filter(|p| p.role == MoveRole::RapidTraverse) {
        let d = p.position - ax.point;
        let out = (d - ax.dir * d.dot(ax.dir)).normalize();
        p.position -= out * 8.0;
    }
    s.cam.toolpaths.insert(tid, low);
    let report = s.cam.scan_active_path_collisions(Some(&s.cam_engine), &s.scene, false).unwrap().clone();
    assert!(report.hits.iter().any(|h| h.kind == crate::cam::CollisionKind::RapidInsideStock), "{}", report.summary());
}

/// An axis that turns only 0…360°: the openings a whole turn on; one that
/// cannot reach an opening: refused.
#[test]
fn a_round_tube_keeps_to_the_travel_of_the_axis() {
    let dir = tempfile::tempdir().unwrap();
    let mut s = clamped_for_plasma(round_tube_with_openings(), dir.path(), Some((20.0, 400.0)));
    run_commands(&mut s, &["plan.auto", "plan.toolpaths"]);
    for op in &s.cam_engine.operations {
        let tp = &s.cam.toolpaths[&op.toolpath_id.unwrap_or_else(|| panic!("{:?}", op.strategy_notes))];
        assert!(tp.points.iter().filter_map(|p| p.rotary_deg).all(|a| (20.0..=400.0).contains(&a)), "{}", op.name);
    }
    // A control that counts the other way: its angles in the same travel.
    let mut s = clamped_for_plasma(round_tube_with_openings(), dir.path(), Some((20.0, 400.0)));
    if let crate::cam::machine_kinematics::RotaryConfig::Configured(a) = &mut s.cam_engine.machine_kinematics.rotary {
        a.reversed = true;
    }
    s.cam.tool_library.machine.kinematics = s.cam_engine.machine_kinematics;
    run_commands(&mut s, &["plan.auto", "plan.toolpaths"]);
    for op in &s.cam_engine.operations {
        let tp = &s.cam.toolpaths[&op.toolpath_id.unwrap_or_else(|| panic!("{:?}", op.strategy_notes))];
        assert!(tp.points.iter().filter_map(|p| p.rotary_deg).all(|a| (20.0..=400.0).contains(&-a)), "{}", op.name);
    }
    let mut s = clamped_for_plasma(round_tube_with_openings(), dir.path(), Some((-5.0, 5.0)));
    run_commands(&mut s, &["plan.auto", "plan.toolpaths"]);
    assert!(s.cam_engine.operations.iter().all(|o| o.toolpath_id.is_none()), "{}", s.status);
}

/// 2026-12-20: cutting a round tube to length. Without stock (or a stock no
/// longer than the part) only the openings; a raw tube 30 mm longer at the
/// chuck and 15 mm at the free end: both ends parted after the openings —
/// the free end first, the one at the chuck last — once round and a little
/// on, the kerf in the scrap; an axis that cannot turn once round in one go
/// leaves them out with a note.
#[test]
fn a_round_tube_is_cut_to_length() {
    use crate::cam::toolpath::MoveRole;
    let dir = tempfile::tempdir().unwrap();
    let plan = |limits: Option<(f64, f64)>, longer: bool| {
        let mut s = clamped_for_plasma(round_tube_with_openings(), dir.path(), limits);
        if longer {
            let part = crate::cam::CamSession::union_cad_aabb(&s.scene, &s.model_object_ids()).unwrap();
            let raw = Aabb { min: part.min - DVec3::X * 30.0, max: part.max + DVec3::X * 15.0 };
            s.cam.set_stock_from_aabb(&mut s.scene, raw, 0.0).unwrap();
            let _ = s.after_stock_change(None);
        }
        run_commands(&mut s, &["plan.auto", "plan.toolpaths"]);
        s
    };
    let parting = |s: &AppState| s.cam_engine.operations.iter().filter(|o| o.name.contains("Ablängen")).count();
    assert_eq!(parting(&plan(None, false)), 0);
    let mut s = plan(None, true);
    let names: Vec<_> = s.cam_engine.operations.iter().map(|o| o.name.clone()).collect();
    assert_eq!(names.len(), 5, "{names:?} {}", s.status);
    assert!(names[3].contains("Ablängen") && names[4].contains("Ablängen"), "{names:?}");
    let part = crate::cam::CamSession::union_cad_aabb(&s.scene, &s.model_object_ids()).unwrap();
    let jaws = s.cam.rotary_mount.unwrap().jaw_end().x;
    assert!((part.min.x - jaws - 20.0).abs() < 1e-6, "the tube 20 mm out of the jaws: {}", part.min.x - jaws);
    let kerf = s.cam.tool_library.machine.plasma.material().unwrap().kerf;
    for (k, end, side) in [(3, part.max.x, 1.0), (4, part.min.x, -1.0)] {
        let op = s.cam_engine.operations[k].clone();
        let tid = op.toolpath_id.unwrap_or_else(|| panic!("{}: {:?}", op.name, op.strategy_notes));
        let tp = s.cam.toolpaths[&tid].clone();
        let cut: Vec<_> = tp.points.iter().filter(|p| p.role == MoveRole::Cut).collect();
        // In the scrap, half the kerf off the end; the lead-in further out.
        let xs: Vec<f64> = cut.iter().map(|p| crate::cam::plasma::machine_position(&tp, p).x).collect();
        let near = xs.iter().map(|x| side * (x - end)).fold(f64::INFINITY, f64::min);
        assert!((near - 0.5 * kerf).abs() < 0.02, "{}: {near} from the end", op.name);
        let a: Vec<f64> = cut.iter().filter_map(|p| p.rotary_deg).collect();
        let span = a.iter().copied().fold(f64::NEG_INFINITY, f64::max) - a.iter().copied().fold(f64::INFINITY, f64::min);
        assert!(span > 360.0 && span < 380.0, "{}: turns {span}°", op.name);
        assert_eq!(tp.points.iter().filter(|p| p.role == MoveRole::Plunge).count(), 1);
        assert!(tp.notes.iter().chain(&op.strategy_notes).any(|n| n.contains("Trennschnitt")), "{:?} {:?}", tp.notes, op.strategy_notes);
        s.cam.active_toolpath = Some(tid);
        let report = s.cam.scan_active_path_collisions(Some(&s.cam_engine), &s.scene, false).unwrap().clone();
        assert!(report.hits.is_empty(), "{}: {}: {:?}", op.name, report.summary(), report.hits);
    }
    let g = crate::app::commands::build_program(&mut s, false).unwrap();
    check_tube_mode_program(&g, 5);
    // 0…300°: no turn once round in one go.
    let s = plan(Some((0.0, 300.0)), true);
    let parts: Vec<_> = s.cam_engine.operations.iter().filter(|o| o.name.contains("Ablängen")).collect();
    assert_eq!(parts.len(), 2);
    assert!(parts.iter().all(|o| o.toolpath_id.is_none() && o.strategy_notes.iter().any(|n| n.contains("Verfahrweg"))), "{:?}", parts.iter().map(|o| &o.strategy_notes).collect::<Vec<_>>());
}

/// 2026-12-20: a mitre. The tube's free end cut at 45° (X 140…200), the
/// stock its box, 30 mm longer at the chuck: the mitre is parted though the
/// stock stands no further out than its tip, along the whole slant, without
/// cutting into the part; no note of an end left uncut.
#[test]
fn a_round_tube_is_mitred() {
    use crate::cam::toolpath::MoveRole;
    use opencascade::primitives::Shape;
    let dir = tempfile::tempdir().unwrap();
    let outer = Shape::cylinder(DVec3::ZERO, 30.0, DVec3::X, 200.0);
    let tube: Shape = outer.subtract(&Shape::cylinder(DVec3::new(-1.0, 0.0, 0.0), 27.0, DVec3::X, 202.0)).into();
    let tube: Shape = tube.subtract(&Shape::cylinder(DVec3::new(50.0, 0.0, 10.0), 10.0, DVec3::Z, 30.0)).into();
    // Everything beyond the plane through X 170 at 45° to the axis.
    let beyond = Shape::box_from_corners(DVec3::new(0.0, -300.0, -300.0), DVec3::new(300.0, 300.0, 300.0)).rotated(DVec3::Z, 45f64.to_radians()).translated(DVec3::new(170.0, 0.0, 0.0));
    let mitred: Shape = tube.subtract(&beyond).into();
    let mut s = clamped_for_plasma(mitred, dir.path(), None);
    let part = crate::cam::CamSession::union_cad_aabb(&s.scene, &s.model_object_ids()).unwrap();
    assert!((part.max.x - part.min.x - 200.0).abs() < 0.5, "{part:?}");
    let raw = Aabb { min: part.min - DVec3::X * 30.0, max: part.max };
    s.cam.set_stock_from_aabb(&mut s.scene, raw, 0.0).unwrap();
    let _ = s.after_stock_change(None);
    run_commands(&mut s, &["plan.auto", "plan.toolpaths"]);
    let names: Vec<_> = s.cam_engine.operations.iter().map(|o| o.name.clone()).collect();
    assert_eq!(names.len(), 3, "{names:?} {}", s.status);
    let part = crate::cam::CamSession::union_cad_aabb(&s.scene, &s.model_object_ids()).unwrap();
    let op = s.cam_engine.operations[1].clone();
    assert!(op.name.contains("Ablängen"), "{names:?}");
    let tid = op.toolpath_id.unwrap_or_else(|| panic!("{}: {:?}", op.name, op.strategy_notes));
    let tp = s.cam.toolpaths[&tid].clone();
    let xs: Vec<f64> = tp.points.iter().filter(|p| p.role == MoveRole::Cut).map(|p| crate::cam::plasma::machine_position(&tp, p).x - part.max.x).collect();
    let (lo, hi) = xs.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), x| (a.min(*x), b.max(*x)));
    // The slant at the middle of the wall: ±28.5 about X 170.
    assert!(lo < -55.0 && hi > -3.0, "along the slant: {lo:.1}…{hi:.1}");
    let notes: Vec<_> = s.cam_engine.operations.iter().flat_map(|o| o.strategy_notes.iter().chain(o.toolpath_id.map(|t| &s.cam.toolpaths[&t].notes).into_iter().flatten())).collect();
    assert!(notes.iter().all(|n| !n.contains("nicht gerade")), "{notes:?}");
    for op in s.cam_engine.operations.clone() {
        s.cam.active_toolpath = op.toolpath_id;
        let report = s.cam.scan_active_path_collisions(Some(&s.cam_engine), &s.scene, false).unwrap().clone();
        assert!(report.hits.is_empty(), "{}: {}: {:?}", op.name, report.summary(), report.hits);
    }
    let g = crate::app::commands::build_program(&mut s, false).unwrap();
    check_tube_mode_program(&g, 3);
}

/// 2026-12-30: a thin tube (Ø50, wall 0.5) without any opening, its free end
/// cut at 45°, across the chuck's axis: the cut is bound to an end face for
/// want of another feature and was refused because that face does not look
/// at the torch. Picked by its slanted face as well.
#[test]
fn a_mitre_on_a_tube_without_openings_is_cut() {
    use opencascade::primitives::Shape;
    let dir = tempfile::tempdir().unwrap();
    let tube: Shape = Shape::cylinder(DVec3::ZERO, 25.0, DVec3::X, 130.0).subtract(&Shape::cylinder(DVec3::new(-1.0, 0.0, 0.0), 24.5, DVec3::X, 132.0)).into();
    let beyond = Shape::box_from_corners(DVec3::new(0.0, -300.0, -300.0), DVec3::new(300.0, 300.0, 300.0)).rotated(DVec3::Z, 45f64.to_radians()).translated(DVec3::new(105.0, 0.0, 0.0));
    let mut s = clamped_for_plasma(tube.subtract(&beyond).into(), dir.path(), None);
    s.cam.tool_library.machine.plasma.materials[0].thickness = 0.5;
    let part = crate::cam::CamSession::union_cad_aabb(&s.scene, &s.model_object_ids()).unwrap();
    s.cam.set_stock_from_aabb(&mut s.scene, Aabb { min: part.min, max: part.max + DVec3::X * 30.0 }, 0.0).unwrap();
    let _ = s.after_stock_change(None);
    let slanted = s.document.as_ref().unwrap().bodies[0].faces.iter().find(|f| f.surface_kind == crate::cad::geometry::CadSurfaceKind::Plane && f.normal.dot(DVec3::X).abs() < 0.9).unwrap().id;
    for picked in [vec![], vec![slanted]] {
        s.cam_engine.selected_face_ids = picked;
        run_commands(&mut s, &["plan.auto", "plan.toolpaths"]);
        assert_eq!(s.cam_engine.operations.len(), 1, "{}", s.status);
        assert!(!s.status.contains(&*t!("plasma.selection_no_contour").to_string()), "{}", s.status);
        let op = s.cam_engine.operations[0].clone();
        assert!(op.name.contains("Ablängen") && op.strategy_notes.iter().all(|n| !n.contains("Spindel")), "{} {:?}", op.name, op.strategy_notes);
        s.cam.active_toolpath = Some(op.toolpath_id.unwrap_or_else(|| panic!("{:?}", op.strategy_notes)));
        let report = s.cam.scan_active_path_collisions(Some(&s.cam_engine), &s.scene, false).unwrap().clone();
        assert!(report.hits.is_empty(), "{}: {:?}", report.summary(), report.hits);
        let g = crate::app::commands::build_program(&mut s, false).unwrap();
        check_tube_mode_program(&g, 1);
    }
}

/// `step` clamped in the chuck for milling (axis B along −Y as on a router,
/// or `limits`), 30 mm of raw tube beyond its free end; `round`: the stock a
/// round bar so much larger than the tube all round, else its box.
fn tube_clamped_for_milling(step: &Path, limits: Option<(f64, f64)>, round: Option<f64>) -> AppState {
    use crate::cam::machine_kinematics::{RotaryAxis, RotaryAxisName, RotaryChuck, RotaryConfig};
    let chuck = RotaryChuck { axis_height: 80.0, axis_cross: 0.0, face_pos: -100.0, chuck_d: 100.0, body_len: 55.0, jaw_len: 30.0, on_table: true };
    let mut s = load_with(step, None, |s| {
        s.cam_engine.machine_kinematics.rotary = RotaryConfig::Configured(RotaryAxis {
            name: RotaryAxisName::B,
            axis_machine: -DVec3::Y,
            limits_deg: limits,
            center_wcs: None,
            reversed: false,
            chuck: Some(chuck),
        });
        s.cam_engine.machine_kinematics.postprocessor_rotary_output = true;
        s.cam.tool_library.machine.kinematics = s.cam_engine.machine_kinematics;
    })
    .unwrap();
    // The straight end into the jaws.
    let flat = |f: &&crate::cad::geometry::CadFace| f.surface_kind == crate::cad::geometry::CadSurfaceKind::Plane;
    let body = &s.document.as_ref().unwrap().bodies[0];
    let along = body.faces.iter().find_map(|f| f.cylinder_axis).unwrap();
    s.cam_engine.selected_face_ids = body.faces.iter().filter(flat).filter(|f| f.normal.dot(along).abs() > 0.99).map(|f| f.id).take(1).collect();
    let (change, mount) = crate::app::part_pose::mount_on_rotary_pose(&s, 10.0, false).unwrap();
    assert!(s.request_repose(change, |_| true));
    s.pending_mount = Some(mount);
    let (path, pose, _) = s.pending_reimport.take().unwrap();
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import_posed(&path, 0.2, Some(pose)).unwrap();
    s.apply_import(doc, scene, Some(pose));
    raw_tube_beyond(&mut s, 30.0, round);
    s
}

fn raw_tube_beyond(s: &mut AppState, beyond: f64, round: Option<f64>) {
    let away = s.cam.rotary_mount.unwrap().axis;
    let part = crate::cam::CamSession::union_cad_aabb(&s.scene, &s.model_object_ids()).unwrap();
    let stock = Aabb { min: part.min + (away * beyond).min(DVec3::ZERO), max: part.max + (away * beyond).max(DVec3::ZERO) };
    if let Some(over) = round {
        let c = 0.5 * (stock.min + stock.max);
        let d = stock.max.z - stock.min.z + 2.0 * over;
        s.cam.stock = Some(crate::cam::stock::StockBox::cylinder_along(c, away, d, (stock.max - stock.min).dot(away.abs())));
    } else {
        s.cam.set_stock_from_aabb(&mut s.scene, stock, 0.0).unwrap();
    }
    let _ = s.after_stock_change(None);
}

/// 2026-12-30: a round tube with one or two mitres at its free end got no
/// milling operation on the rotary axis. Now the auto-plan mills the end:
/// the path passes every check, nothing of the tube is cut, the program is
/// written; stock over the tube comes off first.
#[test]
fn the_shaped_end_of_a_round_tube_is_milled() {
    shaped_ends_are_milled(&[("rund_45", None, Some(0.0)), ("rund_45x2", None, Some(0.0)), ("rund_45x2", Some((-190.0, 190.0)), Some(0.0))]);
}

/// The same with stock over the tube: a thicker bar, a block.
#[test]
fn a_shaped_tube_end_is_milled_out_of_thicker_stock() {
    shaped_ends_are_milled(&[("rund_45", None, Some(3.0)), ("rund_45", None, None)]);
}

fn shaped_ends_are_milled(cases: &[(&str, Option<(f64, f64)>, Option<f64>)]) {
    use crate::cam::OperationKind as K;
    for &(name, limits, round) in cases {
        let step = Path::new(env!("CARGO_MANIFEST_DIR")).join(format!("testdata/stl/{name}.step"));
        let mut s = tube_clamped_for_milling(&step, limits, round);
        let what = format!("{name} {limits:?} {round:?}");
        run_commands(&mut s, &["plan.auto", "plan.toolpaths"]);
        let ops = s.cam_engine.operations.clone();
        for o in &ops {
            let tp = o.toolpath_id.and_then(|id| s.cam.toolpaths.get(&id));
            eprintln!("{what}: {} {:?} T{:?} {:?} pts {:?} {:?}", o.name, o.feasibility, o.tool_id.map(|t| s.cam.tools[&t].diameter), tp.map(|t| t.points.len()), tp.map(|t| t.notes.clone()), o.strategy_notes);
        }
        let end: Vec<_> = ops.iter().filter(|o| o.kind == K::TubeEnd).collect();
        assert_eq!(end.len(), 1, "{what}: {}", s.status);
        assert_eq!(ops.iter().any(|o| o.kind == K::MantleClearing), round == Some(3.0), "{what}");
        // The mantle cut before: the end starts there.
        let over = |n: &String| n.starts_with(t!("tube_end.stock_over", over = "§").split('§').next().unwrap());
        assert_eq!(end[0].strategy_notes.iter().any(over), round.is_none(), "{what}: {:?}", end[0].strategy_notes);
        assert_eq!(s.cam_engine.operation_order.last(), Some(&end[0].id), "{what}: the end is cut last");
        for o in &ops {
            s.cam.active_toolpath = Some(o.toolpath_id.unwrap_or_else(|| panic!("{what} {}: {:?}", o.name, o.strategy_notes)));
            let report = s.cam.scan_active_path_collisions(Some(&s.cam_engine), &s.scene, false).unwrap().clone();
            assert!(report.hits.is_empty(), "{what} {}: {} {:?}", o.name, report.summary(), report.hits);
        }
        let prog = export_program(&mut s).unwrap_or_else(|| panic!("{what}: export refused: {}", s.status));
        eprintln!("{what}: {} lines", prog.lines().count());
        // Planned once more: still one.
        run_commands(&mut s, &["strat.tube_end"]);
        assert_eq!(s.cam_engine.operations.iter().filter(|o| o.kind == K::TubeEnd).count(), 1, "{what}");
    }
}

/// Out of a tube instead of a solid bar: planned, checked and exported the
/// same, and nothing is left in the bore.
#[test]
fn a_shaped_tube_end_is_milled_out_of_a_tube() {
    for name in ["rund_45", "rund_45x2"] {
        let step = Path::new(env!("CARGO_MANIFEST_DIR")).join(format!("testdata/stl/{name}.step"));
        let mut s = tube_clamped_for_milling(&step, None, Some(0.0));
        let m = s.cam.rotary_mount.unwrap();
        let inner = s.cam.inner_radius(&s.scene, &s.scene.stock_source_ids(), m.jaw_end(), m.axis);
        let outer = 0.5 * s.cam.stock.as_ref().unwrap().size().z;
        assert!(inner > 0.8 * outer && inner < outer, "{name}: {inner} of {outer}");
        s.cam.stock = s.cam.stock.take().map(|b| b.with_bore(inner));
        run_commands(&mut s, &["plan.auto", "plan.toolpaths"]);
        let o = s.cam_engine.operations.iter().find(|o| o.kind == crate::cam::OperationKind::TubeEnd).unwrap_or_else(|| panic!("{name}: {}", s.status)).clone();
        let id = o.toolpath_id.unwrap_or_else(|| panic!("{name}: {:?}", o.strategy_notes));
        s.select_toolpath_gui(id);
        let report = s.cam.scan_active_path_collisions(Some(&s.cam_engine), &s.scene, false).unwrap().clone();
        assert!(report.hits.is_empty(), "{name}: {} {:?}", report.summary(), report.hits);
        s.cam.playback.progress = 1.0;
        let _ = s.cam.sync_heightfield(&mut s.scene);
        let stock = s.cam.stock.clone().unwrap();
        let rest = s.cam.rest3d.as_ref().expect("rest volume");
        let left = rest.dexel_volume_mm3();
        assert!(left > 0.0 && left < stock.volume(), "{name}: {left} of {}", stock.volume());
        for k in 0..=20 {
            let p = stock.aabb.center() + m.axis * (k as f64 / 20.0 - 0.5) * stock.size().dot(m.axis.abs());
            assert!(!rest.contains_world(p), "{name}: a core at {p}");
        }
        assert!(s.cam.radial_rest().is_some(), "{name}: shown all round");
        assert!(export_program(&mut s).is_some(), "{name}: export refused: {}", s.status);
    }
}

/// A straight end is cut only by the tile, with the tool the user picks as
/// with any other; without raw tube beyond it, on a solid bar or on a part
/// that is not clamped the tile says why there is nothing to do.
#[test]
fn a_straight_tube_end_is_milled_by_its_tile() {
    use crate::cam::OperationKind as K;
    use opencascade::primitives::Shape;
    let dir = tempfile::tempdir().unwrap();
    let step = dir.path().join("rohr.step");
    let bar = || Shape::cylinder(DVec3::ZERO, 25.0, DVec3::X, 130.0);
    let tube: Shape = bar().subtract(&Shape::cylinder(DVec3::new(-1.0, 0.0, 0.0), 22.0, DVec3::X, 132.0)).into();
    Shape::write_all_step(&[tube], &step).unwrap();
    let ends = |s: &AppState| s.cam_engine.operations.iter().filter(|o| o.kind == K::TubeEnd).count();
    let mut s = tube_clamped_for_milling(&step, None, Some(0.0));
    run_commands(&mut s, &["plan.auto"]);
    assert_eq!(ends(&s), 0, "{}", s.status);
    run_commands(&mut s, &["strat.tube_end", "plan.toolpaths"]);
    assert_eq!(ends(&s), 1, "{}", s.status);
    let op = s.cam_engine.operations.iter().find(|o| o.kind == K::TubeEnd).unwrap().clone();
    let first = s.cam.toolpaths[&op.toolpath_id.unwrap_or_else(|| panic!("{:?}", op.strategy_notes))].clone();
    // The cutter's flank along the drawn end, all round at the last level.
    let r = 0.5 * s.cam.tools[&op.tool_id.unwrap()].diameter;
    let end = crate::cam::CamSession::union_cad_aabb(&s.scene, &s.model_object_ids()).unwrap().min.y;
    let cuts: Vec<f64> = first.points.iter().filter(|p| p.motion == crate::cam::toolpath::MotionType::Feed).map(|p| p.position.y + r - end).collect();
    assert!(!cuts.is_empty() && cuts.iter().all(|d| d.abs() < 0.01), "{cuts:?}");
    assert!(export_program(&mut s).is_some(), "{}", s.status);
    // Another cutter by hand.
    let other = s.cam.tools.values().find(|t| t.kind == crate::cam::tool::ToolKind::EndMill && t.diameter > 2.0 * r + 0.5 && t.reach_depth() > 4.0).unwrap().clone();
    let o = s.cam_engine.operation_mut(op.id).unwrap();
    (o.tool_id, o.toolpath_id) = (Some(other.id), None);
    run_commands(&mut s, &["plan.toolpaths"]);
    let o = s.cam_engine.operation(op.id).unwrap();
    assert!(o.tool_id == Some(other.id) && o.toolpath_id.is_some(), "Ø{}: {:?}", other.diameter, o.strategy_notes);

    let refused = |s: &mut AppState, why: String| {
        run_commands(s, &["strat.tube_end"]);
        assert!(s.status.contains(&why), "{} · {why}", s.status);
        assert_eq!(ends(s), 0);
    };
    let mut s = tube_clamped_for_milling(&step, None, Some(0.0));
    raw_tube_beyond(&mut s, 0.0, Some(0.0));
    refused(&mut s, t!("tube_end.no_scrap").to_string());
    Shape::write_all_step(&[bar()], &step).unwrap();
    let mut s = tube_clamped_for_milling(&step, None, Some(0.0));
    refused(&mut s, t!("tube_end.no_tube").to_string());
    let mut s = load(&step, None).unwrap();
    run_commands(&mut s, &["stock.from_model"]);
    refused(&mut s, K::TubeEnd.label().to_string());
}

/// 2026-12-30: the machine zero is entered from the table's corner, the
/// plasma cutter's scene starts in the table's middle: the envelope lies
/// about the middle, the rotary axis inside it and not on its edge. A travel
/// that ends short of the cut is still a finding.
#[test]
fn the_plasma_envelope_is_measured_from_the_table_corner() {
    use crate::cam::tool_library::WorkEnvelope;
    let dir = tempfile::tempdir().unwrap();
    let mut s = clamped_for_plasma(round_tube_with_openings(), dir.path(), None);
    let m = &mut s.cam.tool_library.machine;
    m.table_size = [600.0, 900.0, 20.0];
    m.machine_zero = Some([300.0, 450.0, 20.0]);
    m.work_envelope = Some(WorkEnvelope { x_min: -300.0, x_max: 300.0, y_min: -450.0, y_max: 450.0, z_min: 0.0, z_max: 300.0 });
    s.cam.work_envelope_enabled = true;
    s.cam.sync_work_envelope();
    let env = s.cam.work_envelope.unwrap();
    assert!((env.min - DVec3::new(-300.0, -450.0, 0.0)).length() < 1e-9 && (env.max - DVec3::new(300.0, 450.0, 300.0)).length() < 1e-9, "{env:?}");
    run_commands(&mut s, &["plan.auto", "plan.toolpaths"]);
    let outside = |s: &mut AppState| {
        let mut n = 0;
        for op in s.cam_engine.operations.clone() {
            s.cam.active_toolpath = Some(op.toolpath_id.unwrap_or_else(|| panic!("{:?}", op.strategy_notes)));
            let r = s.cam.scan_active_path_collisions(Some(&s.cam_engine), &s.scene, false).unwrap();
            n += r.hits.iter().filter(|h| h.kind == crate::cam::CollisionKind::TipOutsideWorkEnvelope).count();
        }
        n
    };
    assert_eq!(outside(&mut s), 0);
    // The axis outside the travel.
    s.cam.tool_library.machine.work_envelope.as_mut().unwrap().y_min = 20.0;
    s.cam.sync_work_envelope();
    assert!(outside(&mut s) > 0);
    // Milling: the scene starts in the corner itself.
    s.cam.tool_library.machine.process = crate::cam::plasma::MachineProcess::Milling;
    assert_eq!(s.cam.machine_zero_in_scene(), DVec3::new(300.0, 450.0, 20.0));
}

/// 2026-12-20: a rectangular tube cut to length. 200 × 40 × 30, wall 3, Ø10
/// on top, the free end mitred at 45° (X 150…190), the stock its box and
/// 30 mm longer at the chuck: the hole, then the mitre, the straight end at
/// the chuck last — each once round, the torch standing straight over the
/// outer surface all the time (A turning at the corners, Z following them
/// in the tube mode), the kerf in the scrap; without the tube mode not cut.
#[test]
fn a_rectangular_tube_is_cut_to_length() {
    use crate::cam::toolpath::MoveRole;
    use opencascade::primitives::Shape;
    let dir = tempfile::tempdir().unwrap();
    let part = || -> Shape {
        let outer = Shape::box_from_corners(DVec3::new(0.0, -20.0, -15.0), DVec3::new(200.0, 20.0, 15.0));
        let tube: Shape = outer.subtract(&Shape::box_from_corners(DVec3::new(-1.0, -17.0, -12.0), DVec3::new(201.0, 17.0, 12.0))).into();
        let tube: Shape = tube.subtract(&Shape::cylinder(DVec3::new(50.0, 0.0, 5.0), 5.0, DVec3::Z, 20.0)).into();
        let beyond = Shape::box_from_corners(DVec3::new(0.0, -300.0, -300.0), DVec3::new(300.0, 300.0, 300.0)).rotated(DVec3::Z, 45f64.to_radians()).translated(DVec3::new(170.0, 0.0, 0.0));
        tube.subtract(&beyond).into()
    };
    let plan = |mode: crate::cam::plasma::TubeProgram| {
        let mut s = clamped_for_plasma(part(), dir.path(), None);
        s.cam.tool_library.machine.plasma.tube_program = mode;
        let bb = crate::cam::CamSession::union_cad_aabb(&s.scene, &s.model_object_ids()).unwrap();
        let raw = Aabb { min: bb.min - DVec3::X * 30.0, max: bb.max };
        s.cam.set_stock_from_aabb(&mut s.scene, raw, 0.0).unwrap();
        let _ = s.after_stock_change(None);
        run_commands(&mut s, &["plan.auto", "plan.toolpaths"]);
        s
    };
    let mut s = plan(crate::cam::plasma::TubeProgram::TubeMode);
    let tube = s.cam.plasma_tube(&s.scene, s.document.as_ref().unwrap()).unwrap();
    assert_eq!(tube.ends.len(), 2, "{:?}", tube.ends);
    let names: Vec<_> = s.cam_engine.operations.iter().map(|o| o.name.clone()).collect();
    assert_eq!(names.len(), 3, "{names:?} {}", s.status);
    assert!(names[1].contains("Ablängen") && names[2].contains("Ablängen"), "{names:?}");
    let kerf = s.cam.tool_library.machine.plasma.material().unwrap().kerf;
    let ax = tube.axis;
    let bb = crate::cam::CamSession::union_cad_aabb(&s.scene, &s.model_object_ids()).unwrap();
    let chuck_end = (bb.min - ax.point).dot(ax.dir);
    for k in [1, 2] {
        let op = s.cam_engine.operations[k].clone();
        let tid = op.toolpath_id.unwrap_or_else(|| panic!("{}: {:?}", op.name, op.strategy_notes));
        let tp = s.cam.toolpaths[&tid].clone();
        assert_eq!(tp.points.iter().filter(|p| p.role == MoveRole::Plunge).count(), 1, "{}", op.name);
        let cut: Vec<_> = tp.points.iter().filter(|p| p.role == MoveRole::Cut).collect();
        let a: Vec<f64> = cut.iter().filter_map(|p| p.rotary_deg).collect();
        let span = a.iter().copied().fold(f64::NEG_INFINITY, f64::max) - a.iter().copied().fold(f64::INFINITY, f64::min);
        assert!(span > 359.9 && span < 360.1, "{}: turns {span}°", op.name);
        // Under the torch (straight up from the path) the outer surface.
        let mut xs = Vec::new();
        for p in &cut {
            let m = crate::cam::plasma::machine_position(&tp, p) + DVec3::Z * (3.0 + crate::cam::plasma::THROUGH_MM);
            let q = glam::DQuat::from_axis_angle(ax.dir, -p.rotary_deg.unwrap().to_radians()) * (m - ax.point);
            let (y, z) = (q.y, q.z);
            let off = (y.abs() - 20.0).max(z.abs() - 15.0);
            assert!(off.abs() < 0.05 && (y.abs() <= 20.05 && z.abs() <= 15.05), "{}: {off:.3} off the surface at {y:.2} {z:.2}", op.name);
            xs.push(q.dot(ax.dir));
        }
        if k == 2 {
            let near = xs.iter().map(|x| chuck_end - x).fold(f64::INFINITY, f64::min);
            assert!((near - 0.5 * kerf).abs() < 0.02, "{}: {near} from the end", op.name);
        } else {
            let (lo, hi) = xs.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), x| (a.min(*x), b.max(*x)));
            assert!(hi - lo > 38.0, "{}: along the slant {lo:.1}…{hi:.1}", op.name);
        }
        s.cam.active_toolpath = Some(tid);
        let report = s.cam.scan_active_path_collisions(Some(&s.cam_engine), &s.scene, false).unwrap().clone();
        assert!(report.hits.is_empty(), "{}: {}: {:?}", op.name, report.summary(), report.hits);
    }
    let g = crate::app::commands::build_program(&mut s, false).unwrap();
    check_tube_mode_program(&g, 3);
    assert!(g.lines().any(|l| l.starts_with("G1 X") && l.contains("Z[#<top>+") && l.contains(" A")), "Z follows the corners");
    // Under G93 no move shorter than its turn makes: at most the feed over
    // the torch's way at a corner step (2° at ~25 mm).
    let feed = s.cam.tool_library.machine.plasma.material().unwrap().feed;
    let worst = g.lines().filter(|l| l.starts_with("G1 X") && l.contains(" A")).filter_map(|l| word(l, 'F')).fold(0.0, f64::max);
    eprintln!("G93 F at most {worst:.1} (feed {feed})");
    assert!(worst < feed / 0.3, "F{worst}");
    // Without the tube mode: the openings only.
    let s = plan(crate::cam::plasma::TubeProgram::HeightControl);
    let parts: Vec<_> = s.cam_engine.operations.iter().filter(|o| o.name.contains("Ablängen")).collect();
    assert_eq!(parts.len(), 2);
    assert!(parts.iter().all(|o| o.toolpath_id.is_none() && o.strategy_notes.iter().any(|n| n.contains("Tube-Modus"))), "{:?}", parts.iter().map(|o| &o.strategy_notes).collect::<Vec<_>>());
}

/// Clamped, but no tube: no cutting planned, none exported (a round part had
/// been cut as a plate); a bar with a hole in its end as well.
#[test]
fn a_bar_in_the_chuck_is_not_cut() {
    use opencascade::primitives::Shape;
    let dir = tempfile::tempdir().unwrap();
    let bar = || Shape::cylinder(DVec3::ZERO, 20.0, DVec3::X, 150.0);
    let cross = Shape::cylinder(DVec3::new(80.0, 0.0, -30.0), 5.0, DVec3::Z, 60.0);
    let drilled: Shape = bar().subtract(&Shape::cylinder(DVec3::new(120.0, 0.0, 0.0), 8.0, DVec3::X, 40.0)).into();
    for part in [bar().subtract(&cross).into(), drilled.subtract(&cross).into()] {
        let mut s = clamped_for_plasma(part, dir.path(), None);
        assert!(s.cam.plasma_tube(&s.scene, s.document.as_ref().unwrap()).is_none());
        run_commands(&mut s, &["plan.auto"]);
        assert!(s.status.contains("weder ein rundes Rohr"), "{}", s.status);
        assert!(s.cam_engine.operations.is_empty());
        assert!(crate::app::commands::build_program(&mut s, false).is_err());
    }
}

/// A tube with an opening near its clamped end: clamping it warns and names
/// the clamping length that leaves the torch room; clamped that short, the
/// cut finds no jaw. An opening right at the end: no length helps.
#[test]
fn an_opening_at_the_jaws_warns_with_the_clamp_length() {
    use crate::cam::machine_kinematics::{RotaryAxis, RotaryAxisName, RotaryChuck, RotaryConfig};
    use opencascade::primitives::Shape;
    let dir = tempfile::tempdir().unwrap();
    let make = |name: &str, hole_x: f64| {
        let step = dir.path().join(name);
        // 120 × 30 × 30, wall 2, Ø10 on top `hole_x` from the end at X 0.
        let outer = Shape::box_from_corners(DVec3::new(0.0, -15.0, -15.0), DVec3::new(120.0, 15.0, 15.0));
        let inner = Shape::box_from_corners(DVec3::new(-1.0, -13.0, -13.0), DVec3::new(121.0, 13.0, 13.0));
        let tube: Shape = outer.subtract(&inner).into();
        let tube: Shape = tube.subtract(&Shape::cylinder(DVec3::new(hole_x, 0.0, 5.0), 5.0, DVec3::Z, 20.0)).into();
        Shape::write_all_step(&[tube], &step).unwrap();
        step
    };
    let chuck = RotaryChuck { axis_height: 80.0, axis_cross: 0.0, face_pos: -100.0, chuck_d: 100.0, body_len: 55.0, jaw_len: 30.0, on_table: true };
    let clamp = |step: &std::path::Path, len: f64| {
        let mut s = load_with(step, None, |s| {
            s.cam_engine.machine_kinematics.rotary = RotaryConfig::Configured(RotaryAxis {
                name: RotaryAxisName::A,
                axis_machine: DVec3::X,
                limits_deg: None,
                center_wcs: None,
                reversed: false,
                chuck: Some(chuck),
            });
            s.cam.tool_library.machine.kinematics = s.cam_engine.machine_kinematics;
            s.cam.tool_library.machine.process = crate::cam::plasma::MachineProcess::Plasma;
            s.cam.tool_library.machine.plasma.materials[0].thickness = 2.0;
        })
        .unwrap();
        let end = s
            .document
            .as_ref()
            .unwrap()
            .bodies
            .iter()
            .flat_map(|b| b.faces.iter())
            .find(|f| f.surface_kind == crate::cad::geometry::CadSurfaceKind::Plane && f.normal.dot(DVec3::X).abs() > 0.99 && f.center.x < 1.0)
            .unwrap()
            .id;
        s.cam_engine.selected_face_ids = vec![end];
        let (change, mount) = crate::app::part_pose::mount_on_rotary_pose(&s, len, false).unwrap();
        assert!(s.request_repose(change, |_| true));
        s.pending_mount = Some(mount);
        let (path, pose, _) = s.pending_reimport.take().unwrap();
        let (doc, scene) = StepImporter::new(OcctKernel::new()).import_posed(&path, 0.2, Some(pose)).unwrap();
        let out = s.apply_import(doc, scene, Some(pose));
        (s, out)
    };
    // The hole's edge 25 mm from the end: 15 mm out of 10 mm of jaws, the
    // torch (Ø32) needs more.
    let near = make("near.step", 30.0);
    let (s, out) = clamp(&near, 10.0);
    assert!(out.contains('⚠'), "{out}");
    let w = s.error.clone().expect("a notice");
    assert_eq!(s.error_title.as_deref(), Some(t!("plasma.tube_jaws_title").as_ref()));
    let max: f64 = w.split("höchstens ").nth(1).and_then(|r| r.split(' ').next()).and_then(|v| v.parse().ok()).unwrap_or_else(|| panic!("{w}"));
    assert!((3.0..10.0).contains(&max), "{w}");
    // Clamped as told: no warning, and the cut keeps clear of the jaws.
    let (mut s, out) = clamp(&near, max);
    assert!(!out.contains('⚠') && s.error.is_none(), "{out}");
    for cmd in ["plan.auto", "plan.toolpaths"] {
        crate::app::commands::run(cmd, &mut s, &mut crate::app::commands::CommandCtx::new(&mut NoDialogs, false));
    }
    let tid = s.cam_engine.operations[0].toolpath_id.expect("a path");
    assert!(s.cam.toolpaths[&tid].notes.iter().all(|n| !n.contains("Spannbacken")), "{:?}", s.cam.toolpaths[&tid].notes);
    let report = s.cam.scan_active_path_collisions(Some(&s.cam_engine), &s.scene, false).unwrap().clone();
    assert!(report.hits.is_empty(), "{}: {:?}", report.summary(), report.hits);
    // The hole right at the end: no clamping length frees it.
    let end = make("end.step", 8.0);
    let (mut s, _) = clamp(&end, 10.0);
    let w = s.error.clone().expect("a notice");
    assert!(w.contains("andere Rohrende"), "{w}");
    // The stock 20 mm longer at the clamped end: the stock goes into the
    // jaws, the tube 10 mm out of them. A shorter clamp would free the hole,
    // but the tube is cut off there now (2026-12-20): the lead-in of that
    // cut 5 mm before the jaws, no clamping length frees it.
    let at_jaws = |s: &AppState| {
        let m = s.cam.rotary_mount.unwrap();
        let part = crate::cam::CamSession::union_cad_aabb(&s.scene, &s.model_object_ids()).unwrap();
        part.min.dot(m.axis) - m.jaw_end().dot(m.axis)
    };
    assert!((at_jaws(&s) + 10.0).abs() < 1e-6, "the tube 10 mm in the jaws");
    s.error = None;
    let part = crate::cam::CamSession::union_cad_aabb(&s.scene, &s.model_object_ids()).unwrap();
    let longer = Aabb { min: part.min - DVec3::X * 20.0, max: part.max };
    s.cam.set_stock_from_aabb(&mut s.scene, longer, 0.0).unwrap();
    let out = s.after_stock_change(None).unwrap_or_default();
    assert!((at_jaws(&s) - 10.0).abs() < 1e-6, "the tube 10 mm out of the jaws: {out}");
    let w = s.error.clone().unwrap_or_else(|| panic!("a notice: {out}"));
    assert!(w.contains("Trennschnitt am Spannende") && w.contains("5.0 mm vor") && w.contains("mehr Zugabe am Spannende"), "{w}");
    assert_eq!(s.error_title.as_deref(), Some(t!("plasma.tube_jaws_cut_off_title").as_ref()));
    // Without the allowance at the clamped end: as before.
    let (s, _) = clamp(&near, 10.0);
    assert!(s.error.is_some());
}

/// 2026-12-16: a machine with a rotary axis, the part on the table: the same
/// features as without the axis (tasche_2 lost its big pocket to the one in
/// its boss, so the bosses in it got no contour).
#[test]
fn the_rotary_axis_takes_no_feature_of_a_part_on_the_table() {
    use crate::cam::machine_kinematics::{RotaryAxis, RotaryAxisName, RotaryConfig};
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/tasche_2.step");
    let load = |rotary: RotaryConfig| {
        load_with(&p, None, |s| {
            s.cam_engine.machine_kinematics.rotary = rotary;
            s.cam.tool_library.machine.kinematics = s.cam_engine.machine_kinematics;
            s.cam.tool_library.default_holder = "Spindel ER20 (Spannmutter)".into();
            for t in &mut s.cam.tool_library.tools {
                t.stickout = t.flute_length + 5.0;
            }
        })
        .unwrap()
    };
    let names = |s: &AppState| s.cam_engine.features.iter().map(|f| f.name.clone()).collect::<Vec<_>>();
    let mut s = load(RotaryConfig::Configured(RotaryAxis {
        name: RotaryAxisName::B,
        axis_machine: DVec3::NEG_Y,
        limits_deg: None,
        center_wcs: Some(DVec3::ZERO),
        reversed: false,
        chuck: None,
    }));
    assert_eq!(names(&s), names(&load(RotaryConfig::NotPresent)));
    crate::app::commands::create_stock_from_spec(&mut s).unwrap();
    let f = s.cam_engine.features.iter().find(|f| f.name.contains("17.0×10.0")).unwrap().id;
    s.cam_engine.select_feature_only(f);
    for cmd in ["strat.contour", "plan.toolpaths"] {
        let mut d = NoDialogs;
        let mut ctx = crate::app::commands::CommandCtx::new(&mut d, false);
        crate::app::commands::run(cmd, &mut s, &mut ctx);
    }
    // 38 mm of stock stand over it until the big pocket is cleared: refused
    // with that reason, not sent 50 mm down with a cutter that reaches 20.
    let op = s.cam_engine.operations.iter().find(|o| o.feature_id == f).expect("planned");
    assert!(op.tool_id.is_some(), "a cutter fits beside it: {:?}", op.strategy_notes);
    assert!(op.toolpath_id.is_none() && op.strategy_notes.iter().any(|n| n.contains("stehendem Material")), "{:?}", op.strategy_notes);
}

/// 2026-12-16: work about the rotary axis takes a tool whose holder passes
/// the chuck and the stock beside the cut (was: the lowest T number of the
/// largest Ø, the export then refused the path); without one the operation
/// says so.
#[test]
fn rotary_work_takes_a_tool_whose_holder_passes_the_chuck() {
    use crate::cam::tool::ToolKind;
    let run = |s: &mut AppState, cmd: &str| crate::app::commands::run(cmd, s, &mut crate::app::commands::CommandCtx::new(&mut NoDialogs, false));
    // (T, kind, Ø, flutes, overall): 15 mm are clamped, the rest stands out.
    let short = [(11, ToolKind::EndMill, 12.0, 20.0, 45.0), (3, ToolKind::EndMill, 3.0, 9.0, 29.0), (61, ToolKind::BallMill, 6.0, 32.0, 60.0)];
    let long = [(18, ToolKind::EndMill, 3.0, 10.0, 50.0), (43, ToolKind::EndMill, 12.0, 26.0, 83.0)];
    let with = |tools: &[(u32, ToolKind, f64, f64, f64)]| {
        let mut s = baluster_mounted();
        let lib = &mut s.cam.tool_library;
        let base = lib.tools.iter().find(|t| t.kind == ToolKind::EndMill).expect("end mill").clone();
        lib.tools = tools
            .iter()
            .map(|&(n, kind, d, flutes, overall)| {
                let mut t = base.clone();
                (t.number, t.name, t.kind, t.diameter, t.flute_length, t.overall_length) = (n, format!("T{n}"), kind, d, flutes, overall);
                (t.stickout, t.shank_diameter, t.corner_radius) = (0.0, 0.0, if kind == ToolKind::BallMill { 0.5 * d } else { 0.0 });
                t
            })
            .collect();
        s
    };
    let picked = |s: &AppState| -> Vec<Option<u32>> {
        let order = s.cam_engine.operation_order.iter().filter_map(|id| s.cam_engine.operation(*id));
        order.map(|o| o.tool_id.and_then(|t| s.cam.tools[&t].pocket)).collect()
    };
    let tight = |s: &AppState| s.cam_engine.operations.iter().filter(|o| o.strategy_notes.iter().any(|n| n.contains("Auskragung in der Tabelle"))).count();

    let all: Vec<_> = short.iter().chain(&long).copied().collect();
    for (cmd, want) in [("strat.turning", vec![Some(43), Some(61)]), ("strat.mantle", vec![Some(11), Some(11), Some(11), Some(18)])] {
        let mut s = with(&all);
        run(&mut s, cmd);
        assert_eq!(picked(&s), want, "{cmd}: {}", s.status);
        assert_eq!(tight(&s), 0, "{cmd}");
        run(&mut s, "plan.toolpaths");
        assert!(export_program(&mut s).is_some(), "{cmd}: {}", s.status);
    }
    let mut s = with(&short);
    run(&mut s, "strat.turning");
    assert_eq!(picked(&s), [Some(11), Some(61)]);
    assert_eq!(tight(&s), 1, "the roughing says that its holder is too close");
}

/// A dome in an STL plate is made of some 380 facets: they are one free-form
/// feature (it was a facing operation each, and no path for most), roughed
/// and finished in 3D up to its crown; every operation has a path and the
/// program can be exported.
#[test]
fn the_facets_of_an_stl_dome_are_one_free_form_feature() {
    use crate::cam::OperationKind as K;
    let stl = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/stl/platte_kuppe.stl");
    let dir = tempfile::tempdir().unwrap();
    let step = dir.path().join("kuppe.step");
    crate::cad::stl::stl_to_step(&stl, &step, crate::cad::stl::StlUnit::Mm).unwrap();
    let mut s = load(&step, None).unwrap();
    let of = |s: &AppState, k: FeatureKind| s.cam_engine.features.iter().filter(|f| f.kind == k).count();
    let names: Vec<_> = s.cam_engine.features.iter().map(|f| f.name.clone()).collect();
    assert_eq!((of(&s, FeatureKind::Freeform), of(&s, FeatureKind::Hole), names.len()), (1, 1, 9), "{names:?}");
    let run = |s: &mut AppState, cmd: &str| crate::app::commands::run(cmd, s, &mut crate::app::commands::CommandCtx::new(&mut NoDialogs, false));
    for cmd in ["stock.from_model", "plan.auto", "plan.toolpaths"] {
        run(&mut s, cmd);
    }
    let path = |o: &crate::cam::operations::CamOperation| o.toolpath_id.and_then(|t| s.cam.toolpaths.get(&t));
    for o in &s.cam_engine.operations {
        assert!(path(o).is_some(), "{}: {:?}", o.name, o.strategy_notes);
    }
    // The roughing stays over the dome, one tool radius beyond its extent
    // (the entry helix up to half a radius more, depending on which of several
    // equally good places it takes); it cleared the whole plate before.
    let rough = s.cam_engine.operations.iter().find(|o| o.kind == K::ThreeDRoughing).expect("3D roughing");
    let r = s.cam.tools[&rough.tool_id.unwrap()].diameter * 0.5;
    let b = s.cam_engine.feature(rough.feature_id).unwrap().bounds.unwrap();
    let out = path(rough)
        .unwrap()
        .points
        .iter()
        .filter(|p| p.motion == crate::cam::toolpath::MotionType::Feed)
        .map(|p| p.position)
        .map(|p| (b.min.x - p.x).max(p.x - b.max.x).max(b.min.y - p.y).max(p.y - b.max.y))
        .fold(f64::NEG_INFINITY, f64::max);
    assert!(out < 1.5 * r, "roughing {out:.2} mm beside the dome, tool R {r}");
    // Sphere R 3 about 1.5 below the plate's top (world Z 12): the R 3 ball's
    // tip runs on a sphere R 6, never below it, and over the crown.
    let fin = s.cam_engine.operations.iter().find(|o| o.kind == K::ThreeDFinishing).expect("3D finishing");
    let mut crown = f64::INFINITY;
    for p in &path(fin).unwrap().points {
        let d = p.position.truncate().length();
        let tip = (12.0 - 1.5 - 3.0 + (36.0 - d * d).max(0.0).sqrt()).max(12.0);
        assert!(p.position.z > tip - 0.05, "{:?}, dome {tip:.3}", p.position);
        if d < 1.0 {
            crown = crown.min(p.position.z - tip);
        }
    }
    assert!(crown < 0.1, "{crown:.3} above the crown");
    assert!(export_program(&mut s).is_some(), "{}", s.status);
}

/// The dome plate's file has its zero on the plate's top (underside at
/// Z -10): the imported part stood 10 mm in the table until a stock was made.
/// It lies on the table top; with the import placement off, or
/// under the plasma its height stays the file's.
#[test]
fn an_imported_part_lies_on_the_table_without_a_stock() {
    let stl = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/stl/platte_kuppe.stl");
    let dir = tempfile::tempdir().unwrap();
    let step = dir.path().join("kuppe.step");
    crate::cad::stl::stl_to_step(&stl, &step, crate::cad::stl::StlUnit::Mm).unwrap();
    let part = |s: &AppState| crate::cam::CamSession::union_cad_aabb(&s.scene, &s.model_object_ids()).unwrap();
    let mut s = load(&step, None).unwrap();
    assert!(s.cam.stock.is_none());
    assert!(part(&s).min.z.abs() < 1e-6 && (part(&s).max.z - 11.5).abs() < 1e-3, "{:?}", part(&s));
    assert!((s.cam_engine.workpiece_z - 10.0).abs() < 1e-6);
    // A stock flush underneath leaves it there.
    crate::app::commands::create_stock_from_spec(&mut s).unwrap();
    assert!(part(&s).min.z.abs() < 1e-6, "{:?}", part(&s));
    type Prep = fn(&mut AppState);
    let stays: [(&str, Prep); 2] = [
        ("placement off", |s| s.place_on_table_on_import = false),
        ("plasma", |s| s.cam.tool_library.machine.process = crate::cam::plasma::MachineProcess::Plasma),
    ];
    for (what, prep) in stays {
        let s = load_with(&step, None, prep).unwrap();
        assert!((part(&s).min.z + 10.0).abs() < 1e-6, "{what}: {:?}", part(&s));
    }
}

/// 2026-12-18: the program names the file that was loaded, not the STEP the
/// import made of a DXF or STL.
#[test]
fn export_header_names_the_loaded_file() {
    use crate::app::commands::loaded_file_name as n;
    assert_eq!(n("platte_dxf_5mm.step"), "platte.dxf");
    assert_eq!(n("platte_dxf_3_1mm.step"), "platte.dxf");
    assert_eq!(n("waage_relief.step"), "waage.stl");
    assert_eq!(n("wild boar 1_relief.step"), "wild boar 1.stl");
    assert_eq!(n("kreuzbohrung_stl.step"), "kreuzbohrung.stl");
    assert_eq!(n("waage_relief_from_inch.step"), "waage.stl");
    assert_eq!(n("kreuzbohrung_stl_from_inch.step"), "kreuzbohrung.stl");
    assert_eq!(n("halter_from_inch.step"), "halter_from_inch.step");
    assert_eq!(n("rechteckrohr.step"), "rechteckrohr.step");
    assert_eq!(n("halter_dxf_x.step"), "halter_dxf_x.step");
}

/// A bar mesh along X (length 120, a barrel of radius 12..15 with a flat
/// groove), loaded as a relief and clamped on the rotary axis like
/// [`baluster_mounted_with`]. The temp dir must outlive the state.
fn mesh_bar_mounted() -> (AppState, tempfile::TempDir) {
    use std::f64::consts::PI;
    let len = 120.0;
    mesh_bar_mounted_with(len, 96, 121, |x, th| 12.0 + 3.0 * (PI * x / len).sin() - if th.cos() > 0.9 { 1.0 } else { 0.0 })
}

/// [`mesh_bar_mounted`] of a bar `len` long, radius `r(x, θ)`, `ns` facets
/// round and `nx` rows.
fn mesh_bar_mounted_with(len: f64, ns: usize, nx: usize, r: impl Fn(f64, f64) -> f64) -> (AppState, tempfile::TempDir) {
    use std::f64::consts::TAU;
    let dir = tempfile::tempdir().unwrap();
    let stl = dir.path().join("stab.stl");
    let at = |i: usize, j: usize| {
        let th = TAU * (i % ns) as f64 / ns as f64;
        let x = len * j as f64 / (nx - 1) as f64;
        DVec3::new(x, r(x, th) * th.cos(), r(x, th) * th.sin())
    };
    let mut raw = Vec::new();
    for j in 0..nx - 1 {
        for i in 0..ns {
            let (a, b, c, d) = (at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j + 1));
            raw.extend([[a, b, c], [a, c, d]]);
        }
    }
    let (c0, c1) = (DVec3::ZERO, DVec3::new(len, 0.0, 0.0));
    for i in 0..ns {
        raw.push([c0, at(i + 1, 0), at(i, 0)]);
        raw.push([c1, at(i, nx - 1), at(i + 1, nx - 1)]);
    }
    crate::cad::relief::write_binary_stl(&stl, &crate::cad::stl::weld(&raw)).unwrap();
    mesh_bar_mounted_from(&stl, dir)
}

/// The bar along X in the file `stl` (in `dir`) loaded and clamped on the
/// rotary axis, round stock 2 mm over it.
fn mesh_bar_mounted_from(stl: &Path, dir: tempfile::TempDir) -> (AppState, tempfile::TempDir) {
    use crate::cam::machine_kinematics::{RotaryAxis, RotaryAxisName, RotaryChuck, RotaryConfig};
    use crate::cam::stock_spec::{StockForm, StockSpec};
    let step = crate::cad::relief::step_path(stl, crate::cad::stl::StlUnit::Mm);
    crate::cad::relief::stl_to_relief(stl, &step, crate::cad::stl::StlUnit::Mm).unwrap();
    let chuck = RotaryChuck { axis_height: 50.0, axis_cross: 0.0, face_pos: -395.0, chuck_d: 100.0, body_len: 55.0, jaw_len: 30.0, on_table: true };
    let mut s = load_with(&step, None, |s| {
        let lib = &mut s.cam.tool_library;
        lib.machine.spindle_mount = crate::cam::holder_catalog::SpindleMount::DirectEr20;
        lib.machine.spindle_housing_d = 80.0;
        lib.machine.spindle_nose_len = 35.0;
        lib.machine.spindle_housing_len = 200.0;
        lib.machine.tool_change = crate::cam::tool_library::ToolChangeMode::M6ToolTable;
        lib.default_holder = "Spindel ER20 (Spannmutter)".into();
        lib.machine.kinematics.rotary = RotaryConfig::Configured(RotaryAxis {
            name: RotaryAxisName::B,
            axis_machine: -DVec3::Y,
            limits_deg: None,
            center_wcs: Some(DVec3::ZERO),
            reversed: false,
            chuck: Some(chuck),
        });
        lib.machine.kinematics.postprocessor_rotary_output = true;
        s.cam_engine.machine_kinematics = lib.machine.kinematics;
        s.stock_spec = StockSpec { form: StockForm::Round, radial: 2.0, z_neg: 2.0, z_pos: 20.0, ..Default::default() };
    })
    .unwrap();
    let (change, mount) = crate::app::part_pose::mount_on_rotary_pose(&s, 10.0, false).unwrap();
    assert!(s.request_repose(change, |_| true));
    s.pending_mount = Some(mount);
    let (path, pose, _) = s.pending_reimport.take().unwrap();
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import_posed(&path, 0.2, Some(pose)).unwrap();
    s.apply_import(doc, scene, Some(pose));
    assert!(s.document.as_ref().unwrap().bodies[0].relief.is_some(), "relief kept after the repose");
    crate::app::commands::create_stock_from_spec(&mut s).unwrap();
    (s, dir)
}

/// 2026-12-20: Rundum 3D on a mesh bar clamped beside the chuck: roughing
/// and finishing, both paths pass their check, the program is written.
#[test]
fn a_mesh_bar_is_machined_all_round() {
    let (mut s, _dir) = mesh_bar_mounted();
    crate::app::commands::run("strat.round_mesh", &mut s, &mut crate::app::commands::CommandCtx::new(&mut NoDialogs, false));
    use crate::cam::OperationKind as K;
    let ops: Vec<_> = s.cam_engine.operations.iter().filter(|o| o.kind == K::RotaryMesh).cloned().collect();
    assert_eq!(ops.len(), 2, "{}", s.status);
    // Marked, the mesh lights up — not a side of the relief's box beside it.
    let f = s.cam_engine.feature(ops[0].feature_id).unwrap();
    let relief = s.document.as_ref().unwrap().bodies[0].relief.clone().unwrap();
    let marking = s.scene.render_meshes.values().find(|m| m.cad_face_id == Some(f.face_ids[0])).expect("marking mesh");
    assert_eq!(marking.vertices.len(), relief.verts.len(), "the feature's face is a bare side of the box");
    for o in &ops {
        let t = &s.cam.tools[&o.tool_id.unwrap()];
        eprintln!("{} · {} Ø{} {:?}", o.name, t.name, t.diameter, o.feasibility);
    }
    let t0 = std::time::Instant::now();
    crate::app::commands::run("plan.toolpaths", &mut s, &mut crate::app::commands::CommandCtx::new(&mut NoDialogs, false));
    eprintln!("paths {:?}", t0.elapsed());
    for o in s.cam_engine.operations.iter().filter(|o| o.kind == K::RotaryMesh) {
        let tp = o.toolpath_id.and_then(|id| s.cam.toolpaths.get(&id));
        eprintln!("{}: {:?} points, {:.0} mm · {:?}", o.name, tp.map(|t| t.points.len()), tp.map_or(0.0, |t| t.total_length()), o.strategy_notes);
        assert!(tp.is_some(), "{}: {:?}", o.name, o.strategy_notes);
    }
    let prog = export_program(&mut s).unwrap_or_else(|| panic!("export refused: {}", s.status));
    assert!(prog.contains("G93"));
    // Between the sections the endless axis is not wound back over the
    // roughing helix' turns: no rapid turns it by more than half a turn.
    let mut b: Option<f64> = None;
    for line in prog.lines() {
        let Some(v) = line.split_whitespace().find_map(|w| w.strip_prefix('B').and_then(|v| v.parse::<f64>().ok())) else { continue };
        if let (Some(prev), true) = (b, line.trim_start().starts_with("G0")) {
            assert!((v - prev).abs() <= 180.0 + 1e-6, "rapid turns the axis from {prev} to {v}: {line}");
        }
        b = Some(v);
    }
}

/// 2026-12-20: the auto plan machines a clamped mesh bar all round, not
/// from above.
#[test]
fn auto_plan_machines_a_mesh_bar_all_round() {
    let (mut s, _dir) = mesh_bar_mounted();
    crate::app::commands::run("plan.auto", &mut s, &mut crate::app::commands::CommandCtx::new(&mut NoDialogs, false));
    use crate::cam::OperationKind as K;
    let kinds: Vec<K> = s.cam_engine.operations.iter().map(|o| o.kind).collect();
    assert_eq!(kinds.iter().filter(|k| **k == K::RotaryMesh).count(), 2, "{kinds:?} · {}", s.status);
    assert!(!kinds.contains(&K::ThreeDRoughing) && !kinds.contains(&K::ThreeDFinishing), "{kinds:?}");
}

/// 2026-12-20: the bar is the stock (no radial allowance): Rundum 3D only
/// finishes, no roughing levels over a part with nothing on it.
#[test]
fn a_mesh_bar_without_stock_over_it_is_only_finished() {
    let (mut s, _dir) = mesh_bar_mounted();
    s.stock_spec.radial = 0.0;
    crate::app::commands::create_stock_from_spec(&mut s).unwrap();
    crate::app::commands::run("strat.round_mesh", &mut s, &mut crate::app::commands::CommandCtx::new(&mut NoDialogs, false));
    use crate::cam::operations::RoughFinish;
    let ops: Vec<RoughFinish> = s.cam_engine.operations.iter().filter(|o| o.kind == crate::cam::OperationKind::RotaryMesh).map(|o| o.rough_finish).collect();
    assert_eq!(ops, vec![RoughFinish::Finish], "{}", s.status);
}

/// A 90° point (tip Ø0.1) in the tool table.
fn add_v_point(s: &mut AppState) {
    use crate::cam::tool::ToolKind;
    let lib = &mut s.cam.tool_library;
    let mut t = lib.tools.iter().find(|t| t.kind == ToolKind::EndMill).expect("end mill").clone();
    (t.number, t.name, t.kind, t.diameter) = (90, "V-Fräser 90°".into(), ToolKind::ChamferMill, 6.0);
    (t.tip_angle_deg, t.tip_diameter, t.corner_radius, t.flute_length, t.overall_length) = (90.0, 0.1, 0.0, 4.0, 40.0);
    lib.tools.push(t);
}

/// 2026-12-27 (reported: Rundum 3D on a bar whose stock is no thicker): with
/// only lettering in the mantle the auto plan leaves it out and takes out the
/// one planned before; with stock over it, a recess that is no lettering or
/// lettering without a tool it stays; asked for, it is always planned.
#[test]
fn auto_plan_leaves_rundum_3d_out_where_only_lettering_is_cut() {
    use crate::cam::OperationKind as K;
    let r0 = 15.0;
    let bar = |chamfer: bool, bowl: bool| {
        mesh_bar_mounted_with(60.0, 1000, 301, move |x, th| {
            let sv = ((th + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU) - std::f64::consts::PI) * r0;
            let v = (1.0 - (((x - 40.0).abs() - 4.0).max(0.0).powi(2) + (sv - 12.0).powi(2)).sqrt()).max(0.0);
            // At both ends: one of them is in the chuck.
            let end = if chamfer { (x - 59.0).max(1.0 - x).max(0.0) } else { 0.0 };
            let d2 = ((x - 25.0).powi(2) + sv * sv) / 36.0;
            r0 - v.max(end).max(if bowl { 1.5 * (1.0 - d2).max(0.0) } else { 0.0 })
        })
    };
    let stock = |s: &mut AppState, over: f64| {
        s.stock_spec.radial = over;
        crate::app::commands::create_stock_from_spec(s).unwrap();
    };
    let plan = |s: &mut AppState| -> (usize, usize) {
        run_commands(s, &["plan.auto"]);
        let n = |k: K| s.cam_engine.operations.iter().filter(|o| o.kind == k).count();
        (n(K::RotaryMesh), n(K::WrappedVCarving))
    };
    let (mut s, _dir) = bar(false, false);
    add_v_point(&mut s);
    let (round, v) = plan(&mut s);
    assert!(round > 0 && v == 1, "stock over it: {}", s.status);
    stock(&mut s, 0.0);
    assert_eq!(plan(&mut s), (0, 1), "{}", s.status);
    assert!(!s.cam_engine.features.iter().any(|f| f.kind == crate::cam::FeatureKind::RoundMesh));
    let said: &str = t!("round_mesh.only_lettering").as_ref();
    assert!(s.status.contains(said), "{}", s.status);
    run_commands(&mut s, &["plan.toolpaths"]);
    assert!(s.cam_engine.operations.iter().all(|o| o.toolpath_id.is_some()), "{}", s.status);
    run_commands(&mut s, &["strat.round_mesh"]);
    assert!(s.cam_engine.operations.iter().any(|o| o.kind == K::RotaryMesh), "asked for: {}", s.status);
    // No pointed tool: nothing cuts the lettering, Rundum 3D goes over it.
    s.cam.tool_library.tools.retain(|t| matches!(t.kind, crate::cam::tool::ToolKind::EndMill | crate::cam::tool::ToolKind::BallMill));
    assert_eq!(plan(&mut s), (1, 0), "no tool: {}", s.status);
    for (chamfer, bowl) in [(true, false), (false, true)] {
        let (mut s, _dir) = bar(chamfer, bowl);
        add_v_point(&mut s);
        stock(&mut s, 0.0);
        assert_eq!(plan(&mut s).0, 1, "chamfer {chamfer}, bowl {bowl}: {}", s.status);
    }
}

/// 2026-12-27: the reported bar itself (`rundstab_berlin.stl`, 144 letters
/// 1 mm deep): stock of its own diameter, only the lettering is planned.
#[test]
fn auto_plan_of_the_lettered_bar_without_stock_over_it() {
    use crate::cam::OperationKind as K;
    let dir = tempfile::tempdir().unwrap();
    let stl = dir.path().join("stab.stl");
    std::fs::copy(Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/stl/rundstab_berlin.stl"), &stl).unwrap();
    let (mut s, _dir) = mesh_bar_mounted_from(&stl, dir);
    add_v_point(&mut s);
    for (over, round) in [(2.0, true), (0.0, false)] {
        s.stock_spec.radial = over;
        crate::app::commands::create_stock_from_spec(&mut s).unwrap();
        let t = std::time::Instant::now();
        let only = crate::app::part_pose::only_lettering_to_cut(&s);
        eprintln!("over {over}: only lettering {only} in {:?}", t.elapsed());
        run_commands(&mut s, &["plan.auto"]);
        let kinds: Vec<K> = s.cam_engine.operations.iter().map(|o| o.kind).collect();
        eprintln!("{kinds:?} · {}", s.status);
        assert_eq!(kinds.contains(&K::RotaryMesh), round, "over {over}: {kinds:?} · {}", s.status);
        assert!(kinds.contains(&K::WrappedVCarving), "over {over}: {kinds:?} · {}", s.status);
    }
    // With the tools of a new installation the one picked gets its path, and
    // so does a wider flat tip (2026-12-28: refused 0.07 mm into the part).
    let std = Path::new(env!("CARGO_MANIFEST_DIR")).join("appdata/standard/cam_tools.json");
    let lib: crate::cam::tool_library::ToolLibrary = serde_json::from_str(&std::fs::read_to_string(std).unwrap()).unwrap();
    s.cam.tool_library.tools = lib.tools;
    run_commands(&mut s, &["plan.auto", "plan.toolpaths"]);
    let o = s.cam_engine.operations.iter().find(|o| o.kind == K::WrappedVCarving).unwrap_or_else(|| panic!("{}", s.status)).clone();
    assert!(o.toolpath_id.is_some(), "{:?} · {}", o.strategy_notes, s.status);
    let wide = s.cam.tools.values().filter(|t| t.engraving_cone().is_some()).max_by(|a, b| a.tip_diameter.total_cmp(&b.tip_diameter)).unwrap();
    assert!(wide.tip_diameter > 0.5, "{}", wide.name);
    s.cam_engine.operation_mut(o.id).unwrap().tool_id = Some(wide.id);
    run_commands(&mut s, &["plan.toolpaths"]);
    let o = s.cam_engine.operation(o.id).unwrap();
    assert!(o.toolpath_id.is_some(), "{:?} · {}", o.strategy_notes, s.status);
}

/// 2026-12-21 (reported: a red bar with a band along its middle): a round bar
/// given as a mesh was compared as full down to the stock's bottom. Neither
/// the untouched stock nor the finished bar shows a gouge.
#[test]
fn a_mesh_bar_shows_no_false_gouge() {
    use crate::cam::rest_dexel_mesh::{class, class_color};
    let (mut s, _dir) = mesh_bar_mounted();
    crate::app::commands::create_stock_from_spec(&mut s).unwrap();
    s.cam.show_remaining_mesh = true;
    s.cam.rest_compare_colors = true;
    let shares = |s: &mut AppState| {
        let _ = s.cam.sync_heightfield(&mut s.scene);
        let _ = s.cam.push_remaining_mesh(&mut s.scene);
        let c = s.cam.rest_colours(&s.scene);
        let share = |k: u8| c.iter().filter(|x| **x == class_color(k)).count() as f64 / c.len() as f64;
        let r = (share(class::GOUGE), share(class::DONE), share(class::UNKNOWN));
        eprintln!("gouge {:.4}, done {:.4}, unknown {:.4} of {}", r.0, r.1, r.2, c.len());
        r
    };
    let (gouge, _, unknown) = shares(&mut s);
    assert!(gouge == 0.0 && unknown < 0.02, "untouched stock");
    run_commands(&mut s, &["strat.round_mesh", "plan.toolpaths"]);
    let last = s.cam.toolpaths_for_playback(&s.cam_engine).last().expect("a path").0;
    s.select_toolpath_gui(last);
    s.cam.playback.progress = 1.0;
    s.cam.playback.playing = false;
    let (gouge, done, unknown) = shares(&mut s);
    assert!(gouge < 0.05 && done > gouge && unknown < 0.02, "finished bar");
}

/// 2026-12-21 (reported: the chuck swapped in its menu stayed as it was): a
/// model with the same measures (four jaws instead of three) is shown at
/// once; a part clamped in it is clamped in the new chuck, also in a larger
/// one, and its paths are outdated.
#[test]
fn a_swapped_chuck_is_shown_and_holds_the_part() {
    use crate::app::op_status::{OpStatus, op_status};
    let (mut s, _dir) = mesh_bar_mounted();
    crate::app::commands::create_stock_from_spec(&mut s).unwrap();
    run_commands(&mut s, &["strat.round_mesh"]);
    let file = |n: &str| Path::new(env!("CARGO_MANIFEST_DIR")).join("appdata/fixtures").join(n).to_string_lossy().into_owned();
    let shown = |s: &AppState| s.scene.render_meshes[&s.cam.chuck_mesh_id_public().expect("chuck shown")].vertices.clone();
    // The part (its box) against the stock: they stay together.
    let part = |s: &AppState| crate::cam::CamSession::union_cad_aabb(&s.scene, &s.model_object_ids()).unwrap();
    let swap = |s: &mut AppState, name: &str| {
        run_commands(s, &["plan.toolpaths"]);
        let had: Vec<_> = s.cam_engine.operations.iter().filter(|o| o.toolpath_id.is_some()).map(|o| o.id).collect();
        assert!(!had.is_empty(), "{name}: {}", s.status);
        let (mesh, off) = (shown(s), part(s).min - s.cam.stock.as_ref().unwrap().aabb.min);
        let crate::cam::machine_kinematics::RotaryConfig::Configured(a) = s.cam.tool_library.machine.kinematics.rotary else { panic!() };
        let before = (a.chuck.unwrap(), s.cam.tool_library.machine.chuck_step.clone());
        let mut c = before.0;
        s.cam.tool_library.machine.chuck_step = file(name);
        (c.chuck_d, c.body_len, c.jaw_len) = crate::cam::machine::chuck_dims_from_model(Path::new(&file(name))).unwrap();
        crate::ui::chuck_menu::apply(s, c, before);
        assert!(shown(s) != mesh, "{name}: another chuck is shown");
        let m = s.cam.rotary_mount.unwrap();
        assert_eq!(m.chuck, c, "{name}: clamped in it");
        let st = s.cam.stock.as_ref().unwrap().aabb;
        let end = st.min.dot(m.axis).min(st.max.dot(m.axis));
        assert!((m.jaw_end().dot(m.axis) - m.clamp_len - end).abs() < 1e-6, "{name}: {}", s.status);
        assert!((part(s).min - st.min - off).length() < 1e-6, "{name}: part and stock together");
        for id in &had {
            assert_eq!(op_status(&s.cam, s.cam_engine.operation(*id).unwrap()), OpStatus::Outdated, "{name}: {}", s.status);
        }
        eprintln!("{name}: {c:?} · {}", s.status);
        c
    };
    // From the default, three jaws and the same measures.
    let four = swap(&mut s, "futter_k11_100_4backen.step");
    let three = crate::cam::machine::chuck_dims_from_model(Path::new(&file("futter_k11_100.step"))).unwrap();
    assert_eq!(three, (four.chuck_d, four.body_len, four.jaw_len), "same measures");
    let large = swap(&mut s, "futter_k11_160_4backen.step");
    assert!(large.chuck_d > four.chuck_d);
    // Jaws reaching further or less far: the part goes with their end.
    let others = ["futter_k11_250.step", "futter_k11_65.step"].map(|n| swap(&mut s, n));
    assert!(others.iter().any(|c| c.jaw_len != four.jaw_len), "{others:?}");
    // Nothing changed: nothing happens.
    run_commands(&mut s, &["plan.toolpaths"]);
    assert!(s.follow_chuck().is_none());
    assert!(!s.cam.toolpaths.is_empty());
}

/// 2026-12-21: a bar in the chuck gets another stock: thicker (the part stays)
/// or longer at the chuck (it moves) — the path is outdated each time and the
/// stock's end stands the clamp length inside the jaws.
#[test]
fn a_new_stock_in_the_chuck_outdates_the_paths_and_is_clamped() {
    use crate::app::op_status::{OpStatus, op_status};
    use crate::cam::OperationKind as K;
    let (mut s, _dir) = mesh_bar_mounted();
    crate::app::commands::create_stock_from_spec(&mut s).unwrap();
    run_commands(&mut s, &["strat.round_mesh"]);
    for case in ["thicker", "longer"] {
        run_commands(&mut s, &["plan.toolpaths"]);
        let had: Vec<_> = s.cam_engine.operations.iter().filter(|o| o.kind == K::RotaryMesh && o.toolpath_id.is_some()).map(|o| o.id).collect();
        assert!(!had.is_empty(), "{case}: {}", s.status);
        s.cam.path_inputs.clear();
        match case {
            "thicker" => s.stock_spec.radial += 1.0,
            _ => {
                s.stock_spec.z_neg += 4.0;
                s.stock_spec.z_pos += 4.0;
            }
        }
        let old = s.cam.stock.clone();
        crate::app::commands::create_stock_from_spec(&mut s).unwrap();
        assert_ne!(s.cam.stock, old, "{case}");
        for id in &had {
            assert_eq!(op_status(&s.cam, s.cam_engine.operation(*id).unwrap()), OpStatus::Outdated, "{case}: {}", s.status);
        }
        let (m, st) = (s.cam.rotary_mount.unwrap(), s.cam.stock.as_ref().unwrap().aabb);
        let end = st.min.dot(m.axis).min(st.max.dot(m.axis));
        assert!((m.jaw_end().dot(m.axis) - m.clamp_len - end).abs() < 1e-6, "{case}: {}", s.status);
        assert_eq!(s.cam.fixture_object_ids().len(), 2);
    }
}

/// 2026-12-27: Gravieren on lettering in a bar on the rotary axis: once along
/// the centre line at one depth, the set one; the program is written. An end
/// mill wider than the stroke is asked about and then cuts its groove there,
/// deep as set — the part check lets that pass and no wider cut.
#[test]
fn wrapped_engraving_follows_the_centre_line_with_any_tool() {
    use crate::cam::OperationKind as K;
    use crate::cam::feature::FeatureKind;
    use crate::cam::tool::ToolKind;
    let r0 = 15.0;
    let (mut s, _dir) = mesh_bar_mounted_with(60.0, 1000, 301, |x, th| {
        let sv = ((th + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU) - std::f64::consts::PI) * r0;
        let flat = (20.0..=30.0).contains(&x) && (-1.5..=1.5).contains(&sv);
        let v = if (35.0..=45.0).contains(&x) { (1.0 - (sv - 12.0).abs()).max(0.0) } else { 0.0 };
        r0 - if flat { 1.0 } else { v }
    });
    let point = {
        let lib = &mut s.cam.tool_library;
        let mut t = lib.tools.iter().find(|t| t.kind == ToolKind::EndMill).expect("end mill").clone();
        (t.number, t.name, t.kind, t.diameter) = (90, "V-Fräser 90°".into(), ToolKind::ChamferMill, 6.0);
        (t.tip_angle_deg, t.tip_diameter, t.corner_radius, t.flute_length, t.overall_length) = (90.0, 0.1, 0.0, 4.0, 40.0);
        lib.tools.push(t.clone());
        (t.number, t.name, t.kind, t.diameter) = (91, "Schaftfräser Ø2".into(), ToolKind::EndMill, 2.0);
        lib.tools.push(t);
        "V-Fräser 90°"
    };
    let ids: Vec<_> = s.cam_engine.features.iter().filter(|f| f.kind == FeatureKind::Wrapped).map(|f| (f.id, f.wrap.as_ref().unwrap().flanks)).collect();
    assert_eq!(ids.len(), 2, "{}", s.status);
    for (fid, flanks) in ids {
        s.cam_engine.operations.clear();
        s.cam_engine.recompute_order();
        s.cam_engine.select_feature_only(fid);
        run_commands(&mut s, &["strat.engrave"]);
        let o = s.cam_engine.operations.iter().find(|o| o.feature_id == fid).unwrap_or_else(|| panic!("no op: {}", s.status)).clone();
        assert_eq!(o.kind, K::WrappedEngraving);
        assert_eq!(s.cam.tools[&o.tool_id.unwrap()].name, point);
        assert!(o.depth > 0.5 && o.depth <= 1.1, "{}", o.depth);
        // Shallower by hand: that deep and no deeper, all along.
        s.cam_engine.operation_mut(o.id).unwrap().depth = 0.4;
        let wide = s.cam.tools.values().filter(|t| t.kind == ToolKind::EndMill && t.diameter >= 4.0).min_by(|a, b| a.diameter.total_cmp(&b.diameter)).unwrap().clone();
        for tool in [None, Some(&wide)] {
            if let Some(t) = tool {
                s.cam_engine.operation_mut(o.id).unwrap().tool_id = Some(t.id);
                s.cam_engine.operation_mut(o.id).unwrap().stepdown = 0.5;
                let ask = crate::app::commands::tools_to_ask(&s, None);
                assert_eq!(ask.len(), 1, "a Ø{} mill in a stroke", t.diameter);
                assert!((ask[0].cut.groove - t.diameter).abs() < 1e-9, "{:?}", ask[0].cut);
                s.tool_question = Some(crate::app::state::ToolQuestion { ops: ask, only: None });
                crate::app::commands::answer_tool_question(&mut s, crate::app::state::ToolAnswer::Anyway);
            } else {
                assert!(crate::app::commands::tools_to_ask(&s, None).is_empty());
                run_commands(&mut s, &["plan.toolpaths"]);
            }
            let now = s.cam_engine.operation(o.id).unwrap().clone();
            let id = now.toolpath_id.unwrap_or_else(|| panic!("no path ({flanks}, {:?}): {:?} · {}", tool.map(|t| t.diameter), now.strategy_notes, s.status));
            let tp = s.cam.toolpaths[&id].clone();
            let w = tp.rotary.unwrap();
            let lowest = tp.points.iter().map(|p| w.cylindrical(p.position).2).fold(f64::INFINITY, f64::min);
            assert!((r0 - lowest - 0.4).abs() < 0.06, "{flanks}: {:.3} deep", r0 - lowest);
            s.select_toolpath_gui(id);
            let prog = export_program(&mut s).unwrap_or_else(|| panic!("export refused ({flanks}, {:?}): {}", tool.map(|t| t.diameter), s.status));
            assert!(prog.contains("G93"));
            if let Some(t) = tool {
                // Beside the line the part is held as ever.
                let mut off = tp.clone();
                for p in off.points.iter_mut() {
                    let (u, phi, rho) = w.cylindrical(p.position);
                    p.position = w.point_at(u, phi + 3.0 / r0, rho);
                    p.rotary_deg = p.rotary_deg.map(|d| d + w.angle_for(phi + 3.0 / r0) - w.angle_for(phi));
                }
                let e = s.cam.assert_part_intact(&s.cam_engine, &s.scene, s.document.as_ref(), &off, t, w.up);
                assert!(e.is_err(), "a groove 3 mm beside the stroke passed");
            }
        }
        // 2026-12-29: deeper than the model by hand counts as well, a point
        // as deep as the stroke is wide; not down to the bar's middle, and
        // less again is fine again.
        let slim = s.cam.tools.values().find(|t| t.name == "Schaftfräser Ø2").unwrap().clone();
        let v = s.cam.tools.values().find(|t| t.name == point).unwrap().id;
        for (tool, depth, deep) in [(slim.id, 2.0, Some(2.0)), (slim.id, 14.9, None), (slim.id, 1.5, Some(1.5)), (v, 2.0, Some(if flanks { 0.95 } else { 1.45 }))] {
            if flanks && tool == slim.id {
                continue;
            }
            let op = s.cam_engine.operation_mut(o.id).unwrap();
            (op.tool_id, op.depth, op.tool_anyway) = (Some(tool), depth, None);
            run_commands(&mut s, &["plan.toolpaths"]);
            let now = s.cam_engine.operation(o.id).unwrap().clone();
            let what = format!("{flanks} {depth}: {:?} · {}", now.strategy_notes, s.status);
            let Some(deep) = deep else {
                assert!(now.toolpath_id.is_none(), "{what}");
                continue;
            };
            let id = now.toolpath_id.unwrap_or_else(|| panic!("{what}"));
            assert_eq!(now.strategy_notes.iter().filter(|n| n.contains("mm tief;")).count(), 1, "{what}");
            let tp = &s.cam.toolpaths[&id];
            let w = tp.rotary.unwrap();
            let lowest = tp.points.iter().map(|p| w.cylindrical(p.position).2).fold(f64::INFINITY, f64::min);
            assert!((r0 - lowest - deep).abs() < 0.1, "{:.3} deep, {what}", r0 - lowest);
            s.select_toolpath_gui(id);
            assert!(export_program(&mut s).is_some(), "export refused: {} · {what}", s.status);
        }
    }
}

/// 2026-12-20: lettering cut into a bar given as a mesh, clamped on the
/// rotary axis: read as wrapped features — a flat-floored letter (radial
/// walls) and a V-stroke (flanks) apart; Abwickeln does not clear the
/// flanked one to its floor, V-Carving abgewickelt cuts it.
#[test]
fn lettering_in_a_mesh_bar_is_read_when_clamped() {
    use crate::cam::OperationKind as K;
    use crate::cam::feature::FeatureKind;
    let r0 = 15.0;
    let (s, _dir) = mesh_bar_mounted_with(60.0, 1000, 301, |x, th| {
        let sv = ((th + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU) - std::f64::consts::PI) * r0;
        let flat = (20.0..=30.0).contains(&x) && (-4.0..=4.0).contains(&sv);
        let v = if (35.0..=45.0).contains(&x) { (1.0 - (sv - 12.0).abs()).max(0.0) } else { 0.0 };
        r0 - if flat { 1.0 } else { v }
    });
    let wrapped: Vec<_> = s.cam_engine.features.iter().filter(|f| f.kind == FeatureKind::Wrapped).cloned().collect();
    assert_eq!(wrapped.len(), 2, "{} · {:?}", s.status, wrapped.iter().map(|f| &f.name).collect::<Vec<_>>());
    let flat = wrapped.iter().find(|f| !f.wrap.as_ref().unwrap().flanks).expect("radial walls");
    let v = wrapped.iter().find(|f| f.wrap.as_ref().unwrap().flanks).expect("V-flanks");
    for f in [flat, v] {
        let w = f.wrap.as_ref().unwrap();
        assert!((w.outer_radius - r0).abs() < 0.05 && (w.floor_radius - (r0 - 1.0)).abs() < 0.1, "{}: {w:?}", f.name);
    }
    // Its rings lie where the letter was cut: the flat one 10 long, plus
    // up to a mesh row (0.2 mm) each end, where its wall slopes over a row.
    assert!(flat.dimensions.primary > 9.9 && flat.dimensions.primary < 10.45, "{:?}", flat.dimensions);
    let tool_axis = glam::DVec3::Z;
    use crate::cam::strategy::{StrategyVerdict, evaluate_strategy};
    let up = |f: &crate::cam::feature::CamFeature| {
        // The tool radial over the feature (as the rotary axis turns it).
        let mut g = f.clone();
        g.orientation = tool_axis;
        evaluate_strategy(&g, K::Wrapping, tool_axis).verdict
    };
    assert_eq!(up(flat), StrategyVerdict::Suitable);
    assert_eq!(up(v), StrategyVerdict::Unsuitable);
    // V-Carving abgewickelt takes it: the V-bit along its centre line, as
    // deep as its half width asks, the program written.
    let mut g = v.clone();
    g.orientation = tool_axis;
    assert_eq!(evaluate_strategy(&g, K::WrappedVCarving, tool_axis).verdict, StrategyVerdict::Suitable);
    let (mut s, vid) = (s, v.id);
    // Without a pointed tool: the reason and what to do about it in the
    // window, the feature named once; the status line keeps the full text.
    {
        let all = s.cam.tool_library.tools.clone();
        s.cam.tool_library.tools.retain(|t| t.kind == crate::cam::tool::ToolKind::EndMill);
        s.cam_engine.select_feature_only(vid);
        crate::app::commands::run("strat.vcarve", &mut s, &mut crate::app::commands::CommandCtx::new(&mut NoDialogs, false));
        assert!(s.show_error_modal, "{}", s.status);
        let g = crate::cam::refusal::Refusal::grouped(&s.notice_refused);
        assert_eq!(g.len(), 1, "{g:?}");
        assert!(g[0].reason.to_lowercase() == t!("wrap.no_vcarve_tool_brief").to_lowercase(), "{g:?}");
        assert_eq!(g[0].advice, [t!("wrap.add_vcarve_tool").to_string()]);
        assert_eq!(g[0].features.len(), 1);
        let full: &str = t!("wrap.no_vcarve_tool").as_ref();
        assert!(s.status.contains(full), "{}", s.status);
        s.cam.tool_library.tools = all;
        (s.error, s.error_title, s.show_error_modal) = (None, None, false);
    }
    {
        use crate::cam::tool::ToolKind;
        let lib = &mut s.cam.tool_library;
        let mut t = lib.tools.iter().find(|t| t.kind == ToolKind::EndMill).expect("end mill").clone();
        (t.number, t.name, t.kind, t.diameter) = (90, "V-Fräser 90°".into(), ToolKind::ChamferMill, 6.0);
        (t.tip_angle_deg, t.tip_diameter, t.corner_radius, t.flute_length, t.overall_length) = (90.0, 0.1, 0.0, 4.0, 40.0);
        lib.tools.push(t);
    }
    s.cam_engine.select_feature_only(vid);
    for cmd in ["strat.vcarve", "plan.toolpaths"] {
        crate::app::commands::run(cmd, &mut s, &mut crate::app::commands::CommandCtx::new(&mut NoDialogs, false));
    }
    let o = s.cam_engine.operations.iter().find(|o| o.feature_id == vid).unwrap_or_else(|| panic!("no op: {}", s.status)).clone();
    assert_eq!(o.kind, K::WrappedVCarving);
    assert_eq!(s.cam.tools[&o.tool_id.unwrap()].name, "V-Fräser 90°");
    let tp = o.toolpath_id.and_then(|id| s.cam.toolpaths.get(&id)).unwrap_or_else(|| panic!("no path {:?} · {}", o.strategy_notes, s.status));
    assert!(tp.is_simultaneous());
    let w = tp.rotary.unwrap();
    let lowest = tp.points.iter().map(|p| w.cylindrical(p.position).2).fold(f64::INFINITY, f64::min);
    // The stroke 2 wide, 1 deep: a 90° point (tip Ø0.1) reaches 0.95.
    assert!((r0 - lowest - 0.95).abs() < 0.1, "lowest ρ {lowest}");
    // Played to its end the stroke shows in the rest material: less than in
    // the stock by about the V's section (≤ 1 mm²) along its 10 mm, plus what
    // the stock has over the bar there.
    let shown = |s: &mut AppState, progress: f64| {
        s.cam.show_remaining_mesh = true;
        s.select_toolpath_gui(o.toolpath_id.unwrap());
        s.cam.playback.progress = progress;
        s.cam.playback.playing = false;
        let _ = s.cam.sync_heightfield(&mut s.scene);
        s.cam.rest3d.as_ref().expect("rest volume").dexel_volume_mm3()
    };
    let gone = shown(&mut s, 0.0) - shown(&mut s, 1.0);
    eprintln!("V-stroke removes {gone:.1} mm³ in the simulation");
    assert!(gone > 5.0, "the wrapped V-carving shows no removal: {gone:.2} mm³");
    // Shown all round the axis; played in steps it ends as built at rest.
    let id = o.toolpath_id.unwrap();
    let rest = s.cam.radial_rest().expect("shown all round the axis").clone();
    assert!(!s.scene.mesh_patches.is_empty());
    s.select_toolpath_gui(id);
    s.cam.playback.playing = true;
    let mut slowest = 0.0f64;
    for k in 0..=100 {
        s.cam.playback.progress = k as f64 / 100.0;
        std::thread::sleep(std::time::Duration::from_millis(31));
        let t = std::time::Instant::now();
        let _ = s.cam.sync_heightfield(&mut s.scene);
        let ms = t.elapsed().as_secs_f64() * 1e3;
        if k == 0 { eprintln!("start of play {ms:.1} ms") } else { slowest = slowest.max(ms) }
    }
    eprintln!("slowest step while playing {slowest:.1} ms");
    let live = s.cam.radial_rest().unwrap();
    assert!((live.volume() - rest.volume()).abs() < 0.2, "live {} · rest {}", live.volume(), rest.volume());
    s.cam.playback.playing = false;
    let _ = s.cam.sync_heightfield(&mut s.scene);
    // A path of a fixed setup: back to the vertical rays, no patch stays.
    let shown = s.scene.render_meshes.len();
    let patches = s.scene.mesh_patches.values().map(Vec::len).sum::<usize>();
    let path = s.cam.toolpaths[&id].clone();
    s.cam.toolpaths.get_mut(&id).unwrap().rotary = None;
    let _ = s.cam.push_remaining_mesh(&mut s.scene);
    assert!(s.cam.radial_rest().is_none() && s.scene.mesh_patches.is_empty());
    assert_eq!(s.scene.render_meshes.len(), shown - patches, "stale patches");
    s.cam.toolpaths.insert(id, path);
    let _ = s.cam.push_remaining_mesh(&mut s.scene);
    assert_eq!(s.scene.render_meshes.len(), shown);
    let prog = export_program(&mut s).unwrap_or_else(|| panic!("export refused: {}", s.status));
    assert!(prog.contains("G93"));
}

/// The program without its header (file name, date).
fn moves_of(p: &str) -> Vec<&str> {
    p.lines().filter(|l| !l.trim_start().starts_with('(') && !l.trim_start().starts_with(';')).collect()
}

/// The same program line by line: the same words, every number within
/// 0.002 mm (the paths are computed at another place in space, the last
/// digits differ).
#[track_caller]
fn assert_same_moves(a: &str, b: &str) {
    let (a, b) = (moves_of(a), moves_of(b));
    if a.len() != b.len() {
        let k = a.iter().zip(&b).position(|(x, y)| x != y).unwrap_or(0);
        panic!("{} | {} moves, first other one {k}: {:?} | {:?}", a.len(), b.len(), a.get(k), b.get(k));
    }
    let mut most = 0.0_f64;
    for (x, y) in a.iter().zip(&b) {
        let (p, q): (Vec<&str>, Vec<&str>) = (x.split_whitespace().collect(), y.split_whitespace().collect());
        assert_eq!(p.len(), q.len(), "{x} | {y}");
        for (u, v) in p.iter().zip(&q).filter(|(u, v)| u != v) {
            let n = |w: &str| w.get(1..).and_then(|t| t.parse::<f64>().ok());
            let (Some(m), Some(n)) = (n(u), n(v)) else { panic!("{x} | {y}") };
            // A feed or a G/M word must be the very same.
            assert!(u[..1] == v[..1] && "XYZIJKRA".contains(&u[..1]) && (m - n).abs() <= 0.002, "{x} | {y}");
            most = most.max((m - n).abs());
        }
    }
    eprintln!("same moves: {} lines, at most {most:.4} mm apart", a.len());
}

/// 2026-12-21: the table stands with its corner and underside in the
/// machine zero. The part lies on the middle of its top, 20 mm up; the
/// program (in G54) is the one from the table about the origin. A project
/// saved with that table is moved along when it is loaded.
#[test]
fn the_table_stands_in_the_machine_zero() {
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/feature_gallery.step");
    let plan = |s: &mut AppState| {
        crate::app::commands::create_stock_from_spec(s).unwrap();
        run_commands(s, &["plan.auto", "plan.toolpaths"]);
        export_program(s).unwrap_or_else(|| panic!("export refused: {}", s.status))
    };
    let mut old = load(&p, None).unwrap();
    let before = plan(&mut old);
    let mut s = load_with(&p, None, |s| s.cam.put_table_at_zero()).unwrap();
    assert_eq!(s.cam.table_aabb(), Aabb { min: DVec3::ZERO, max: DVec3::new(600.0, 900.0, 20.0) });
    let part = |s: &AppState| crate::cam::CamSession::union_cad_aabb(&s.scene, &s.model_object_ids()).unwrap();
    let on_table = |s: &AppState| {
        let (b, k) = (part(s), s.cam.stock.as_ref().unwrap().aabb);
        let c = (b.min + b.max) * 0.5;
        assert!((c.x - 300.0).abs() < 1e-6 && (c.y - 450.0).abs() < 1e-6, "{c}");
        assert!((k.min.z - 20.0).abs() < 1e-6 && b.min.z >= k.min.z - 1e-6, "stock {} part {}", k.min.z, b.min.z);
    };
    let after = plan(&mut s);
    on_table(&s);
    assert_same_moves(&before, &after);

    // The old project on the table of now.
    let dir = tempfile::tempdir().unwrap();
    let file = dir.path().join("alt.camproj");
    let mut project = serde_json::to_value(old.project_for_save(&file)).unwrap();
    project["machine"].as_object_mut().unwrap().remove("table_top");
    let project: crate::cam::project::CamProjectFile = serde_json::from_value(project).unwrap();
    let mut s = load_with(&p, None, |s| s.cam.put_table_at_zero()).unwrap();
    assert_eq!(s.begin_project_load(&file, project, &mut NoDialogs), crate::app::project_io::ProjectLoad::Applied, "{}", s.status);
    on_table(&s);
    run_commands(&mut s, &["plan.toolpaths"]);
    let loaded = export_program(&mut s).unwrap_or_else(|| panic!("export refused: {}", s.status));
    assert_same_moves(&before, &loaded);
    // Saved now and loaded again: it stays.
    let project = s.project_for_save(&file);
    let at = part(&s);
    let mut t = load_with(&p, None, |s| s.cam.put_table_at_zero()).unwrap();
    t.begin_project_load(&file, project, &mut NoDialogs);
    assert!((part(&t).min - at.min).length() < 1e-6 && !t.cam.toolpaths.is_empty(), "{}", t.status);
    // A thicker table lifts the workpiece.
    t.cam.tool_library.machine.table_size = [600.0, 900.0, 35.0];
    assert!(t.follow_table().is_some());
    assert!((part(&t).min.z - at.min.z - 15.0).abs() < 1e-6 && t.cam.toolpaths.is_empty());
}

/// 2026-12-31: switching the process moves the part with the table; it left
/// the picture, because the view stayed behind.
#[test]
fn the_view_goes_with_the_part_when_the_process_changes() {
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/feature_gallery.step");
    let mut s = load_with(&p, None, |s| s.cam.put_table_at_zero()).unwrap();
    let part = |s: &AppState| crate::cam::CamSession::union_cad_aabb(&s.scene, &s.model_object_ids()).unwrap().center();
    let shown = |s: &AppState| s.viewport.camera.view_proj(1.5).project_point3(part(s));
    let at = part(&s);
    s.viewport.camera.set_pivot(at + DVec3::new(20.0, -10.0, 5.0));
    let (before, dist) = (shown(&s), s.viewport.camera.distance());
    for process in ["process.laser", "process.milling", "process.plasma", "process.milling"] {
        run_commands(&mut s, &[process]);
        let moved = (part(&s) - at).length();
        assert_eq!(moved > 1.0, process != "process.milling", "{process}: moved {moved}");
        assert!((shown(&s) - before).length() < 1e-6, "{process}: {} instead of {before}", shown(&s));
        assert!((s.viewport.camera.distance() - dist).abs() < 1e-6);
    }
}

/// The same for a bar in the chuck of the rotary axis.
#[test]
fn the_chuck_stands_on_the_table_in_the_machine_zero() {
    use crate::cam::machine_kinematics::{RotaryAxis, RotaryAxisName, RotaryChuck, RotaryConfig};
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/bar_cross_holes.step");
    let chuck = RotaryChuck { axis_height: 80.0, axis_cross: 10.0, face_pos: -200.0, chuck_d: 100.0, body_len: 55.0, jaw_len: 30.0, on_table: true };
    let mounted = |at_zero: bool| {
        let mut s = load_with(&p, None, |s| {
            if at_zero {
                s.cam.put_table_at_zero();
            }
            s.cam.tool_library.machine.kinematics.rotary = RotaryConfig::Configured(RotaryAxis {
                name: RotaryAxisName::A,
                axis_machine: DVec3::X,
                limits_deg: None,
                center_wcs: None,
                reversed: false,
                chuck: Some(chuck),
            });
            s.cam.tool_library.machine.kinematics.postprocessor_rotary_output = true;
            s.cam_engine.machine_kinematics = s.cam.tool_library.machine.kinematics;
        })
        .unwrap();
        let (change, mount) = crate::app::part_pose::mount_on_rotary_pose(&s, 10.0, false).unwrap();
        assert!(s.request_repose(change, |_| true));
        s.pending_mount = Some(mount);
        let (path, pose, _) = s.pending_reimport.take().unwrap();
        let (doc, scene) = StepImporter::new(OcctKernel::new()).import_posed(&path, 0.2, Some(pose)).unwrap();
        s.apply_import(doc, scene, Some(pose));
        crate::app::commands::create_stock_from_spec(&mut s).unwrap();
        run_commands(&mut s, &["plan.auto", "plan.toolpaths"]);
        s
    };
    let (mut old, mut new) = (mounted(false), mounted(true));
    let shift = DVec3::new(300.0, 450.0, 20.0);
    let end = |s: &AppState| s.cam.rotary_mount.unwrap().jaw_end();
    let stock = |s: &AppState| s.cam.stock.as_ref().unwrap().aabb.min;
    let shown = |s: &AppState| {
        let o = s.scene.objects.iter().find(|o| o.kind == crate::scene::ObjectKind::MachineComponent).unwrap();
        s.scene.render_meshes[&o.mesh_id.unwrap()].vertices.iter().fold(DVec3::splat(f64::INFINITY), |a, v| a.min(*v))
    };
    for f in [&end as &dyn Fn(&AppState) -> DVec3, &stock, &shown] {
        assert!((f(&new) - f(&old) - shift).length() < 1e-6, "{} · {}", f(&new), f(&old));
    }
    let count = |s: &AppState| s.cam.toolpaths.len();
    assert!(count(&old) > 0 && count(&old) == count(&new), "{} · {}", old.status, new.status);
    let (a, b) = (export_program(&mut old), export_program(&mut new));
    assert_eq!(a.is_some(), b.is_some(), "{} · {}", old.status, new.status);
    if let (Some(a), Some(b)) = (&a, &b) {
        assert_same_moves(a, b);
    }
    eprintln!("chuck: exported {}", a.is_some());
    // The table of before, as a project's: the chuck and the part go along.
    old.cam.put_table_at_zero();
    old.cam.table_base = DVec3::ZERO;
    assert!(old.follow_table().is_some());
    for f in [&end as &dyn Fn(&AppState) -> DVec3, &stock, &shown] {
        assert!((f(&new) - f(&old)).length() < 1e-6, "{} · {}", f(&new), f(&old));
    }
}

/// 2026-12-22 (reported: a large chuck swapped for a small one and the axis
/// height changed, the jaws stood wide open, partly in the table): after
/// every swap and every other axis height the jaws close onto the stock
/// where it stands now, on the new axis.
#[test]
fn a_swapped_chuck_closes_its_jaws_onto_the_moved_stock() {
    let (mut s, _dir) = mesh_bar_mounted_with(180.0, 96, 61, |_, _| 23.0);
    crate::app::commands::create_stock_from_spec(&mut s).unwrap();
    let file = |n: &str| Path::new(env!("CARGO_MANIFEST_DIR")).join("appdata/fixtures").join(n).to_string_lossy().into_owned();
    let rotary = |s: &AppState| {
        let crate::cam::machine_kinematics::RotaryConfig::Configured(a) = s.cam.tool_library.machine.kinematics.rotary else { panic!() };
        a
    };
    // As in the chuck menu: a model, then the axis height, each its own edit.
    let set = |s: &mut AppState, name: &str, height: f64| {
        for step in 0..2 {
            let before = (rotary(s).chuck.unwrap(), s.cam.tool_library.machine.chuck_step.clone());
            let mut c = before.0;
            if step == 0 {
                s.cam.tool_library.machine.chuck_step = file(name);
                (c.chuck_d, c.body_len, c.jaw_len) = crate::cam::machine::chuck_dims_from_model(Path::new(&file(name))).unwrap();
            } else {
                c.axis_height = height;
            }
            crate::ui::chuck_menu::apply(s, c, before);
        }
    };
    let stock_r = |s: &AppState| match s.cam.stock.as_ref().unwrap().shape {
        crate::cam::stock::StockShape::Cylinder { radius, .. } => radius,
        _ => panic!("round stock"),
    };
    for (name, height) in [("futter_k11_160_4backen.step", 120.0), ("futter_k11_100_4backen.step", 65.0), ("futter_k11_100.step", 70.0)] {
        set(&mut s, name, height);
        let a = rotary(&s);
        let c = a.chuck.unwrap();
        let face = c.face_centre(s.cam.table_top(), a.axis_machine.normalize());
        let st = s.cam.stock.as_ref().unwrap().aabb;
        let centre = (st.min + st.max) * 0.5;
        assert!((centre.z - face.z).abs() < 1e-6 && (centre.x - face.x).abs() < 1e-6, "{name}: stock on the axis");
        assert!((s.cam.chuck_jaw_r - stock_r(&s)).abs() < 0.01, "{name}: jaws at {} on a stock of r {}", s.cam.chuck_jaw_r, stock_r(&s));
        let mesh = &s.scene.render_meshes[&s.cam.chuck_mesh_id_public().expect("chuck shown")];
        let low = mesh.vertices.iter().map(|v| v.z).fold(f64::INFINITY, f64::min);
        assert!(low > s.cam.table_top().z - 1e-6, "{name}: chuck above the table ({low:.1})");
    }
}

/// 2026-12-24: letters round a bar („example“). The Auto-Plan took the end
/// mill for the size of the letter, not for its strokes: none had a path.
/// It takes the largest that gets through the strokes; where only a wider
/// one is there the refusal names the width.
#[test]
fn wrapped_letters_take_a_tool_that_fits_their_strokes() {
    use crate::cam::tool::ToolKind;
    let run = |s: &mut AppState, cmd: &str| crate::app::commands::run(cmd, s, &mut crate::app::commands::CommandCtx::new(&mut NoDialogs, false));
    let mut s = bar_mounted("testdata/rundstab_example_helix.step", 2.0, 20.0);
    let base = s.cam.tool_library.tools.iter().find(|t| t.kind == ToolKind::EndMill).expect("end mill").clone();
    // (end mills, those taken for the 7 letters, how many leave narrow places)
    let small = [2.0, 3.0, 4.0, 6.0, 8.0, 12.0];
    for (dia, want, partly) in [
        (&small[..], vec![2.0, 2.0, 2.0, 2.0, 2.0, 3.0, 4.0], 0),
        (&small[2..], vec![4.0; 7], 6),
        (&small[4..], vec![], 0),
    ] {
        s.cam.tool_library.tools = dia
            .iter()
            .enumerate()
            .map(|(i, &d)| {
                let mut t = base.clone();
                (t.number, t.name, t.diameter, t.flute_length, t.overall_length) = (i as u32 + 1, format!("D{d}"), d, 3.0 * d, 50.0 + 2.0 * d);
                (t.stickout, t.shank_diameter, t.corner_radius) = (0.0, 0.0, 0.0);
                t
            })
            .collect();
        run(&mut s, "plan.auto");
        let planned = s.status.clone();
        run(&mut s, "plan.toolpaths");
        let ops: Vec<_> = s.cam_engine.operations.iter().filter(|o| o.kind == crate::cam::OperationKind::Wrapping).collect();
        let mut got: Vec<f64> = ops.iter().map(|o| s.cam.tools[&o.tool_id.unwrap()].diameter).collect();
        got.sort_by(f64::total_cmp);
        assert_eq!(got, want, "{dia:?}: {planned}");
        assert!(ops.iter().all(|o| o.toolpath_id.is_some()), "{dia:?}: {}", s.status);
        assert_eq!(ops.iter().filter(|o| o.strategy_notes.iter().any(|n| n.contains("bleiben stehen"))).count(), partly, "{dia:?}");
        if want.is_empty() {
            assert!(planned.contains("kein Schaftfräser bis Ø"), "{planned}");
        }
    }
}

/// 2026-12-27: V grooves in a shaft from STEP, clamped on the rotary axis:
/// the Auto-Plan cuts them with V-Carving abgewickelt, as deep as they are,
/// the part stays whole and the program goes out. A pointed tool narrower
/// than the groove goes no deeper than its flanks.
#[test]
fn v_grooves_in_a_step_shaft_are_v_carved() {
    use crate::cam::OperationKind as K;
    use crate::cam::tool::ToolKind;
    let dir = tempfile::tempdir().unwrap();
    let step = dir.path().join("shaft.step");
    crate::cam::feature_recognition::wrapped::v_tests::lettered_shaft(&step);
    for angle in [90.0, 60.0] {
        let mut s = part_on_rotary_with(step.to_str().unwrap(), 0.0, Some(DVec3::ZERO), |s| {
            let lib = &mut s.cam.tool_library;
            let mut t = lib.tools.iter().find(|t| t.kind == ToolKind::EndMill).expect("end mill").clone();
            lib.tools.retain(|t| matches!(t.kind, ToolKind::EndMill | ToolKind::BallMill));
            (t.number, t.name, t.kind, t.diameter) = (90, "V-Fräser".into(), ToolKind::ChamferMill, 6.0);
            (t.tip_angle_deg, t.tip_diameter, t.corner_radius, t.flute_length, t.overall_length) = (angle, 0.1, 0.0, 4.0, 60.0);
            lib.tools.push(t);
        });
        let v: Vec<_> = s.cam_engine.operations.iter().filter(|o| o.kind == K::WrappedVCarving).cloned().collect();
        assert_eq!(v.len(), 5, "{angle}: {} · {:?}", s.status, s.cam_engine.features.iter().map(|f| &f.name).collect::<Vec<_>>());
        for o in &v {
            let id = o.toolpath_id.unwrap_or_else(|| panic!("{angle}: {}: {:?} · {}", o.name, o.strategy_notes, s.status));
            let tp = &s.cam.toolpaths[&id];
            let w = tp.rotary.unwrap();
            let lowest = tp.points.iter().map(|p| w.cylindrical(p.position).2).fold(f64::INFINITY, f64::min);
            assert!((0.8..=1.03).contains(&(15.0 - lowest)), "{angle}: {:.3} deep", 15.0 - lowest);
            let narrow = o.strategy_notes.iter().any(|n| crate::i18n::starts_with_key(n, "wrap.vcarve_narrow"));
            assert_eq!(narrow, angle < 90.0, "{:?}", o.strategy_notes);
        }
        let prog = export_program(&mut s).unwrap_or_else(|| panic!("{angle}: export refused: {}", s.status));
        assert!(prog.contains("G93"));
    }
}

/// A shaft and a tube made in the tab „Formen“ are clamped in the chuck, get
/// round stock and are turned down to their diameter; the program goes out.
#[test]
fn a_shaft_and_a_tube_made_from_their_sizes_turn_on_the_axis() {
    use crate::cad::shapes::{self, BarAxis, ShapeKind, ShapeSpec};
    use crate::cam::OperationKind as K;
    use crate::cam::machine_kinematics::{RotaryAxis, RotaryAxisName, RotaryChuck, RotaryConfig};
    use crate::cam::stock_spec::{StockForm, StockSpec};
    let chuck = RotaryChuck { axis_height: 80.0, axis_cross: 0.0, face_pos: -100.0, chuck_d: 100.0, body_len: 55.0, jaw_len: 30.0, on_table: true };
    let dir = tempfile::tempdir().unwrap();
    for (kind, axis) in [(ShapeKind::Shaft, BarAxis::X), (ShapeKind::Tube, BarAxis::Z)] {
        let step = shapes::make(&ShapeSpec { kind, axis, length: 100.0, ..Default::default() }, dir.path()).unwrap();
        let mut s = load_with(&step, None, |s| {
            s.cam_engine.machine_kinematics.rotary = RotaryConfig::Configured(RotaryAxis {
                name: RotaryAxisName::A,
                axis_machine: DVec3::X,
                limits_deg: Some((-180.0, 180.0)),
                center_wcs: None,
                reversed: false,
                chuck: Some(chuck),
            });
            s.cam_engine.machine_kinematics.postprocessor_rotary_output = true;
            s.cam.tool_library.machine.kinematics = s.cam_engine.machine_kinematics;
        })
        .unwrap();
        s.mount_clamp_len = 12.0;
        let mut d = NoDialogs;
        let mut run = |c: &str, s: &mut AppState| crate::app::commands::run(c, s, &mut crate::app::commands::CommandCtx::new(&mut d, false));
        run("part.mount_rotary", &mut s);
        let (path, pose, _) = s.pending_reimport.take().unwrap_or_else(|| panic!("{kind:?}: not clamped: {}", s.status));
        let (doc, scene) = StepImporter::new(OcctKernel::new()).import_posed(&path, 0.2, Some(pose)).unwrap();
        s.apply_import(doc, scene, Some(pose));
        s.cam.tool_library.machine.tool_change = crate::cam::tool_library::ToolChangeMode::M6ToolTable;
        s.stock_spec = StockSpec { form: StockForm::Round, radial: 2.0, ..Default::default() };
        crate::app::commands::create_stock_from_spec(&mut s).unwrap();
        run("strat.mantle", &mut s);
        run("plan.toolpaths", &mut s);
        let op = s.cam_engine.operations.iter().find(|o| o.kind == K::MantleClearing).unwrap_or_else(|| panic!("{kind:?}: {}", s.status));
        let tp = &s.cam.toolpaths[&op.toolpath_id.unwrap_or_else(|| panic!("{kind:?}: {:?} {}", op.strategy_notes, s.status))];
        let low = tp.points.iter().map(|p| tp.rotary.unwrap().cylindrical(p.position).2).fold(f64::INFINITY, f64::min);
        assert!((low - 25.0).abs() < 1e-3, "{kind:?}: down to radius {low}");
        assert!(export_program(&mut s).is_some(), "{kind:?}: export refused: {}", s.status);
    }
}

/// 2027-01-01: the edges of a window in a tube's wall were faced, the whole
/// side of the tube down to them, and the bore was a groove. Now each window
/// is a pocket with the tube turned to it: every path passes the checks, the
/// cutter nowhere stands in the part (measured on the CAD model), it reaches
/// every wall as drawn and goes through. Holes and a flat milled on the
/// outside are planned as ever.
#[test]
fn windows_in_a_round_tube_are_milled() {
    windows_are_milled(&["plain", "flat", "both"]);
}

#[test]
fn turned_and_eccentric_windows_in_a_tube_are_milled() {
    windows_are_milled(&["turned", "beside", "far beside"]);
}

#[test]
fn a_slot_in_a_tube_is_milled_as_a_window() {
    windows_are_milled(&["slot"]);
}

/// 2027-01-01: a hole beside the top was milled from inside the tube, and
/// every hole ended a wall's thickness under the highest point: the curved
/// wall at its sides was not cut through. Now from outside and through, the
/// drill with its full Ø.
#[test]
fn holes_in_a_round_tube_go_through_from_outside() {
    windows_are_milled(&["holes"]);
}

fn windows_are_milled(cases: &[&str]) {
    use crate::cam::OperationKind as K;
    use opencascade::primitives::Shape;
    let dir = tempfile::tempdir().unwrap();
    let bare = || -> Shape { Shape::cylinder(DVec3::ZERO, 30.0, DVec3::X, 200.0).subtract(&Shape::cylinder(DVec3::new(-1.0, 0.0, 0.0), 27.0, DVec3::X, 202.0)).into() };
    let block = |a: [f64; 3], b: [f64; 3]| Shape::box_from_corners(a.into(), b.into());
    for &case in cases {
        // The windows' sizes, sorted; other pockets; limits of the axis.
        let (tube, sizes, pockets, limits): (Shape, Vec<(f64, f64)>, usize, Option<(f64, f64)>) = match case {
            "plain" => (round_tube_with_openings(), vec![(30.0, 15.0)], 0, None),
            // 1.5 mm deep into the wall of 3.
            "flat" => (round_tube_with_openings().subtract(&block([60.0, 28.5, -40.0], [95.0, 40.0, 40.0])).into(), vec![(30.0, 15.0)], 1, None),
            "both" => (bare().subtract(&block([90.0, -10.0, -40.0], [120.0, 10.0, 40.0])).into(), vec![(30.0, 20.0), (30.0, 20.0)], 0, Some((-190.0, 190.0))),
            "turned" => (bare().subtract(&block([90.0, -6.0, 0.0], [110.0, 6.0, 40.0]).rotated(DVec3::X, 130f64.to_radians())).into(), vec![(20.0, 12.0)], 0, Some((-190.0, 190.0))),
            "beside" => (bare().subtract(&block([90.0, 2.0, 0.0], [110.0, 16.0, 40.0])).into(), vec![(20.0, 14.0)], 0, None),
            "far beside" => (bare().subtract(&block([90.0, 8.0, 0.0], [110.0, 20.0, 40.0])).into(), vec![(20.0, 12.0)], 0, None),
            "slot" => {
                let end = |x: f64| Shape::cylinder(DVec3::new(x, 0.0, 0.0), 6.0, DVec3::Z, 40.0);
                let t: Shape = bare().subtract(&block([90.0, -6.0, 0.0], [120.0, 6.0, 40.0])).into();
                let t: Shape = t.subtract(&end(90.0)).into();
                (t.subtract(&end(120.0)).into(), vec![(42.0, 12.0)], 0, None)
            }
            "holes" => {
                // To the side, from below and slanted.
                let hole = |x: f64, r: f64, deg: f64| Shape::cylinder(DVec3::new(x, 0.0, 0.0), r, DVec3::Z, 40.0).rotated(DVec3::X, deg.to_radians());
                let t: Shape = bare().subtract(&hole(30.0, 4.0, 0.0)).into();
                let t: Shape = t.subtract(&hole(60.0, 4.0, 90.0)).into();
                let t: Shape = t.subtract(&hole(90.0, 4.0, 180.0)).into();
                let t: Shape = t.subtract(&hole(120.0, 7.5, 130.0)).into();
                (t.subtract(&hole(150.0, 5.0, -50.0)).into(), vec![], 0, Some((-190.0, 190.0)))
            }
            _ => unreachable!(),
        };
        let step = dir.path().join(format!("{case}.step"));
        Shape::write_all_step(&[tube], &step).unwrap();
        let mut s = tube_clamped_for_milling(&step, limits, Some(0.0));
        raw_tube_beyond(&mut s, 0.0, Some(0.0));
        s.cam.stock = s.cam.stock.take().map(|b| b.with_bore(27.0));
        // Planned twice: once each all the same.
        run_commands(&mut s, &["plan.auto", "plan.auto"]);
        let said = s.status.clone();
        run_commands(&mut s, &["plan.toolpaths"]);
        let ops = s.cam_engine.operations.clone();
        let names: Vec<_> = ops.iter().map(|o| (o.name.clone(), o.kind)).collect();
        let of_window = |o: &&crate::cam::operations::CamOperation| s.cam_engine.feature(o.feature_id).unwrap().is_tube_window();
        let windows: Vec<_> = ops.iter().filter(of_window).cloned().collect();
        let holes = s.cam_engine.features.iter().filter(|f| f.kind == crate::cam::FeatureKind::Hole).count();
        // (Ecken nacharbeiten beside them, 2027-01-01.)
        let count = |k: K| ops.iter().filter(|o| o.kind == k && !o.corners).count();
        assert_eq!((count(K::FaceMilling), count(K::SlotMilling), count(K::PocketMilling)), (0, 0, sizes.len() + pockets), "{case}: {names:?} {said}");
        assert!(count(K::Drilling) >= holes && holes == (if case == "holes" { 5 } else if pockets > 0 || case == "plain" { 2 } else { 0 }), "{case}: {names:?}");
        let breps = crate::cam::session::body_breps(s.document.as_ref(), &s.scene);
        let brep = breps.map.values().next().unwrap().clone();
        for (o, size) in windows.iter().zip(&sizes) {
            let left = window_left(&s, &brep, o, case, *size, false);
            assert!(left.is_empty(), "{case} {}: {} places left: {:?}", o.name, left.len(), &left[..left.len().min(12)]);
        }
        let cleared: std::collections::HashMap<_, _> = windows.iter().map(|o| (o.feature_id, s.cam.toolpaths[&o.toolpath_id.unwrap()].clone())).collect();
        // Little of the way goes through the air (the bore, over the tube).
        for o in &windows {
            let (all, air) = way_through_air(&s, o);
            assert!(air < 0.2 * all, "{case} {}: {air:.0} of {all:.0} mm in the air", o.name);
        }
        assert_eq!(windows.len(), sizes.len(), "{case}");
        // The holes: cut from outside, the full Ø below where the wall ends.
        let center = s.cam.rotary_mount.unwrap().jaw_end();
        for f in s.cam_engine.features.iter().filter(|f| f.kind == crate::cam::FeatureKind::Hole) {
            let made: Vec<_> = ops.iter().filter(|o| o.feature_id == f.id && o.kind == K::Drilling).collect();
            assert!(!made.is_empty(), "{case} {}", f.name);
            let up = f.orientation;
            assert!((f.position - center).dot(up) > 20.0, "{case} {}: from inside", f.name);
            let r = 0.5 * f.dimensions.primary;
            let wall_ends = (27.0f64 * 27.0 - r * r).sqrt();
            for o in made {
                let id = o.toolpath_id.unwrap_or_else(|| panic!("{case} {}: {:?}", o.name, o.strategy_notes));
                let tool = &s.cam.tools[&o.tool_id.unwrap()];
                let point = if o.helix_bore { 0.0 } else { crate::cam::sacrificial_plate::drill_point_length(tool) };
                let tips: Vec<f64> = s.cam.toolpaths[&id].points.iter().filter(|p| p.motion == crate::cam::toolpath::MotionType::Feed).map(|p| (p.position - center).dot(up)).collect();
                let low = tips.iter().copied().fold(f64::INFINITY, f64::min);
                assert!(low + point < wall_ends - 0.1 && low > 0.0, "{case} {}: {low} {point} {wall_ends}", o.name);
            }
        }
        for o in &ops {
            s.cam.active_toolpath = Some(o.toolpath_id.unwrap_or_else(|| panic!("{case} {}: {:?}", o.name, o.strategy_notes)));
            let report = s.cam.scan_active_path_collisions(Some(&s.cam_engine), &s.scene, false).unwrap().clone();
            // (Going back into a hole just drilled: the coarse field of this
            // view shows the drill's cone in steps.)
            let drilled = o.kind == K::Drilling && !o.helix_bore;
            let found = report.hits.iter().filter(|h| !(drilled && h.kind == crate::cam::CollisionKind::RapidGougeSurface)).count();
            assert_eq!(found, 0, "{case} {}: {} {:?}", o.name, report.summary(), report.hits);
        }
        assert!(export_program(&mut s).is_some(), "{case}: export refused: {}", s.status);
        // The same windows cut out along their edge, loose and on tabs.
        for tabs in [None, Some(crate::cam::operations::HoldingTabs::of_tube_window())] {
            if windows.is_empty() {
                break;
            }
            if tabs.is_none() {
                for o in &windows {
                    s.cam_engine.select_feature_only(o.feature_id);
                    run_commands(&mut s, &["strat.contour"]);
                }
            }
            s.cam_engine.operations.iter_mut().filter(|o| o.kind == K::ContourMilling).for_each(|o| o.tabs = tabs);
            run_commands(&mut s, &["plan.toolpaths"]);
            for (w, size) in windows.iter().zip(&sizes) {
                let made: Vec<_> = s.cam_engine.operations.iter().filter(|o| o.feature_id == w.feature_id).cloned().collect();
                let [o] = &made[..] else { panic!("{case}: {} {}", made.len(), s.status) };
                assert_eq!(o.kind, K::ContourMilling);
                assert!(o.toolpath_id.is_some(), "{case} {tabs:?}: {:?}", o.strategy_notes);
                assert_eq!(o.strategy_notes.iter().any(|n| crate::i18n::starts_with_key(n, "session.free_piece")), tabs.is_none(), "{:?}", o.strategy_notes);
                let left = window_left(&s, &brep, o, case, *size, true);
                // Two bridges, each on one place of the edge.
                let (mut rest, mut bridges) = (left.clone(), 0);
                while let Some(first) = rest.pop() {
                    bridges += 1;
                    let mut open = vec![first];
                    while let Some(p) = open.pop() {
                        let (near, far) = rest.into_iter().partition(|q| (p.0 - q.0).hypot(p.1 - q.1) < 0.9);
                        rest = far;
                        open.extend::<Vec<_>>(near);
                    }
                }
                assert_eq!(bridges, if tabs.is_some() { 2 } else { 0 }, "{case} {tabs:?}: {left:?}");
                let (all, air) = way_through_air(&s, o);
                let cleared = way_through_air_of(&s, w, &cleared[&w.feature_id]);
                assert!(air < 0.3 * all && all < cleared.0, "{case} {tabs:?}: {air:.0} of {all:.0} mm in the air");
                s.cam.active_toolpath = o.toolpath_id;
                let report = s.cam.scan_active_path_collisions(Some(&s.cam_engine), &s.scene, false).unwrap();
                assert!(report.hits.is_empty(), "{case} {tabs:?}: {} {:?}", report.summary(), report.hits);
            }
            assert!(export_program(&mut s).is_some(), "{case} {tabs:?}: export refused: {}", s.status);
        }
        // A table standing in the way is found at any angle of the part.
        if case == "turned" {
            let table = s.cam.machine_table_object_id().unwrap();
            let lift = center.z + 40.0 - s.cam.table_top().z;
            let o = s.scene.get_mut(table).unwrap();
            o.transform.pose.translation.z += lift;
            let report = s.cam.scan_active_path_collisions(Some(&s.cam_engine), &s.scene, false).unwrap();
            assert!(report.hits.iter().any(|h| matches!(h.kind, crate::cam::CollisionKind::TipInMachineTable | crate::cam::CollisionKind::HolderInMachineTable)), "{:?}", report.hits);
        }
    }
}

/// A window cleared, or cut out along its edge (`kerf`), stays off the part
/// and to size. Returns the places of the wall left in its way: (along,
/// across) from its middle, height over the axis.
fn window_left(s: &AppState, brep: &Path, o: &crate::cam::operations::CamOperation, case: &str, (length, width): (f64, f64), kerf: bool) -> Vec<(f64, f64, f64)> {
    use crate::cad::occt_cyl::{classify_brep_points, BrepPointClass};
    let f = s.cam_engine.feature(o.feature_id).unwrap().clone();
    assert!((f.dimensions.primary - length).abs() < 0.05 && (f.dimensions.secondary - width).abs() < 0.05, "{case}: {}", f.name);
    let id = o.toolpath_id.unwrap_or_else(|| panic!("{case} {}: {:?}", o.name, o.strategy_notes));
    let r = 0.5 * s.cam.tools[&o.tool_id.unwrap()].diameter;
    assert!(r <= width / 6.0 + 1e-6, "{case}: Ø{}", 2.0 * r);
    let up = f.orientation;
    let along = s.cam.rotary_mount.unwrap().axis.abs();
    let across = up.cross(along);
    let cuts: Vec<DVec3> = s.cam.toolpaths[&id].points.iter().filter(|p| p.motion == crate::cam::toolpath::MotionType::Feed).map(|p| p.position).collect();
    // Each place once, where the cutter stands lowest there.
    let mut places = std::collections::BTreeMap::new();
    for c in &cuts {
        let at = |d: DVec3| (c.dot(d) * 10.0).round() as i64;
        let lowest = places.entry((at(along), at(across))).or_insert(*c);
        if c.dot(up) < lowest.dot(up) {
            *lowest = *c;
        }
    }
    let outline: Vec<(f64, f64)> = f.boundary_polyline.iter().map(|p| (p.dot(along), p.dot(across))).collect();
    let mut probes = Vec::new();
    for c in places.values() {
        for k in 0..12 {
            let a = k as f64 * std::f64::consts::TAU / 12.0;
            let rim = *c + (along * a.cos() + across * a.sin()) * (r - 0.02);
            // (Well inside the window there is no wall to meet.)
            let q = (rim.dot(along), rim.dot(across));
            if !crate::geometry::polygon::contains(&outline, q) || crate::geometry::polygon::edge_distance(&outline, q) < 0.1 {
                probes.extend((0..6).map(|h| rim + up * h as f64));
            }
        }
    }
    assert!(!probes.is_empty(), "{case}");
    let inside = classify_brep_points(brep, &probes, 1e-7).into_iter().filter(|c| *c == BrepPointClass::Inside).count();
    assert_eq!(inside, 0, "{case} {}: the cutter stands in the part", o.name);
    let low = cuts.iter().map(|c| c.dot(up)).fold(f64::INFINITY, f64::min);
    for (d, size) in [(along, length), (across, width)] {
        let (a, b) = cuts.iter().map(|c| c.dot(d)).fold((f64::INFINITY, f64::NEG_INFINITY), |a, x| (a.0.min(x), a.1.max(x)));
        assert!((b - a + 2.0 * r - size).abs() < 0.05, "{case} {}: {} of {size}", o.name, b - a + 2.0 * r);
    }
    let bottom = f.position.dot(up);
    // (A last layer that would only pass under the wall is left out.)
    assert!(low > bottom - 0.02 && low < bottom + o.stepdown, "{case}: {low} {bottom}");
    // Nothing of the wall is left in the window but its four corners'
    // round: each place is passed over at the wall's lowest height.
    let (stock, mid) = (s.cam.stock.as_ref().unwrap(), 0.5 * (outline_box(&f.boundary_polyline, along).0 + outline_box(&f.boundary_polyline, along).1));
    let mid_across = { let (a, b) = outline_box(&f.boundary_polyline, across); 0.5 * (a + b) };
    let axis_at = s.cam.rotary_mount.unwrap().jaw_end().dot(up);
    let feeds: Vec<(DVec3, DVec3)> = s.cam.toolpaths[&id].points.windows(2).filter(|w| w[1].motion == crate::cam::toolpath::MotionType::Feed).map(|w| (w[0].position, w[1].position)).collect();
    let (nl, nw) = ((length / 0.4) as i32, (width / 0.4) as i32);
    let (mut wanted, mut left) = (0, Vec::new());
    for (i, j) in (0..=nl).flat_map(|i| (0..=nw).map(move |j| (i, j))) {
        let (x, y) = ((i as f64 / nl as f64 - 0.5) * (length - 0.06), (j as f64 / nw as f64 - 0.5) * (width - 0.06));
        if (x.abs() - 0.5 * length + r).max(0.0).hypot((y.abs() - 0.5 * width + r).max(0.0)) > r - 0.02 {
            continue;
        }
        let q = along * (mid + x) + across * (mid_across + y) + up * axis_at;
        // (Cut out along its edge: only the cutter's way there.)
        let at = (mid + x, mid_across + y);
        let beside = kerf && crate::geometry::polygon::edge_distance(&outline, at) > 2.0 * r - 0.1;
        if beside || !crate::geometry::polygon::contains(&outline, at) {
            continue;
        }
        let Some((a, _)) = stock.ray_material(q, up).into_iter().filter(|(a, _)| *a > 0.0).next_back() else { continue };
        let p = q + up * a;
        wanted += 1;
        let passed = feeds.iter().any(|(a, b)| {
            let flat = |v: DVec3| glam::DVec2::new(v.dot(along), v.dot(across));
            let (d, w) = (flat(*b - *a), flat(p - *a));
            let t = if d.length_squared() > 1e-12 { (w.dot(d) / d.length_squared()).clamp(0.0, 1.0) } else { 1.0 };
            (w - d * t).length() <= r + 0.01 && a.lerp(*b, t).dot(up) <= p.dot(up) + 0.01
        });
        if !passed {
            left.push((x, y, a));
        }
    }
    assert!(wanted > 200, "{case} {}: {wanted}", o.name);
    left
}

/// The feed way of a window's path and how much of it meets no wall.
fn way_through_air(s: &AppState, o: &crate::cam::operations::CamOperation) -> (f64, f64) {
    way_through_air_of(s, o, &s.cam.toolpaths[&o.toolpath_id.unwrap()])
}

fn way_through_air_of(s: &AppState, o: &crate::cam::operations::CamOperation, tp: &crate::cam::toolpath::Toolpath) -> (f64, f64) {
    let (tp, up) = (tp, s.cam_engine.feature(o.feature_id).unwrap().orientation);
    let (stock, r) = (s.cam.stock.as_ref().unwrap(), 0.5 * s.cam.tools[&o.tool_id.unwrap()].diameter);
    let across = up.cross(s.cam.rotary_mount.unwrap().axis).normalize();
    let along = up.cross(across);
    let (mut all, mut air) = (0.0, 0.0);
    for w in tp.points.windows(2).filter(|w| w[1].motion == crate::cam::toolpath::MotionType::Feed) {
        let (a, b) = (w[0].position, w[1].position);
        let n = ((b - a).length() / 0.5).ceil().max(1.0) as usize;
        for k in 0..n {
            let c = a.lerp(b, (k as f64 + 0.5) / n as f64);
            let meets = (0..24).any(|j| {
                let t = j as f64 * std::f64::consts::TAU / 24.0;
                let q = c + (across * t.cos() + along * t.sin()) * r;
                stock.ray_material(q, up).iter().any(|(a, b)| b.min(o.stepdown + 0.01) - a.max(0.0) > 1e-6)
            });
            all += (b - a).length() / n as f64;
            air += if meets { 0.0 } else { (b - a).length() / n as f64 };
        }
    }
    (all, air)
}

fn outline_box(points: &[DVec3], d: DVec3) -> (f64, f64) {
    points.iter().map(|p| p.dot(d)).fold((f64::INFINITY, f64::NEG_INFINITY), |a, x| (a.0.min(x), a.1.max(x)))
}

/// A click on any edge of an opening in a tube's wall, outside or inside,
/// takes its whole edge: the window or the hole, planned or not. The ends of
/// the tube are none. One window is then cleared by hand, one cut out along
/// its edge.
#[test]
fn the_edges_of_openings_in_a_tube_are_picked() {
    use crate::cam::OperationKind as K;
    use crate::viewport::viewport::HoverChain;
    use opencascade::primitives::Shape;
    let dir = tempfile::tempdir().unwrap();
    let tube: Shape = round_tube_with_openings();
    let slanted = Shape::box_from_corners(DVec3::new(120.0, -6.0, 0.0), DVec3::new(140.0, 6.0, 40.0)).rotated(DVec3::X, 130f64.to_radians());
    let step = dir.path().join("pick.step");
    let tube: Shape = tube.subtract(&slanted).into();
    Shape::write_all_step(&[tube], &step).unwrap();
    let mut s = tube_clamped_for_milling(&step, Some((-190.0, 190.0)), Some(0.0));
    raw_tube_beyond(&mut s, 0.0, Some(0.0));
    s.cam.stock = s.cam.stock.take().map(|b| b.with_bore(27.0));
    let walls = crate::app::part_pose::round_walls(&s).unwrap();
    assert_eq!(walls.faces.len(), 2);
    let obj = s.scene.objects.iter().find(|o| o.cad_body_id.is_some() && o.mesh_id.is_some()).unwrap().clone();
    let (body, mesh, world) = (obj.cad_body_id.unwrap(), obj.mesh_id.unwrap(), s.scene.world_matrix(obj.id).unwrap());
    let lines = s.scene.edge_lines.get(&mesh).unwrap().clone();
    let pick_all = |s: &mut AppState| {
        let mut found = std::collections::HashMap::new();
        for i in 0..lines.len() {
            let Some(chain) = walls.opening(body, &lines, i, world) else { continue };
            s.apply_chain_pick(&HoverChain { body_id: body, mesh_id: mesh, world, up_local: DVec3::Z, chain, edge_run: false, round_wall: true }, false);
            let [id] = s.cam_engine.marked_features()[..] else { panic!("{}", s.status) };
            *found.entry(id).or_insert(0) += 1;
        }
        found
    };
    let found = pick_all(&mut s);
    let kinds: Vec<_> = found.keys().map(|id| { let f = s.cam_engine.feature(*id).unwrap(); (f.name.clone(), f.kind, found[id]) }).collect();
    let of = |k: crate::cam::FeatureKind| kinds.iter().filter(|f| f.1 == k).count();
    assert_eq!((of(crate::cam::FeatureKind::Pocket), of(crate::cam::FeatureKind::Hole), kinds.len()), (2, 2, 4), "{kinds:?}");
    // Four edges outside, four inside; the tube's seam runs through the
    // other window and splits its two ends.
    let mut edges: Vec<_> = kinds.iter().filter(|f| f.1 == crate::cam::FeatureKind::Pocket).map(|f| f.2).collect();
    edges.sort();
    assert_eq!(edges, [8, 12], "{kinds:?}");
    let windows: Vec<_> = found.keys().copied().filter(|id| s.cam_engine.feature(*id).unwrap().kind == crate::cam::FeatureKind::Pocket).collect();
    for id in &windows {
        s.cam_engine.select_feature_only(*id);
        run_commands(&mut s, &["strat.pocket"]);
    }
    run_commands(&mut s, &["strat.contour", "plan.toolpaths"]);
    let last = *windows.last().unwrap();
    for id in &windows {
        let ops: Vec<_> = s.cam_engine.operations.iter().filter(|o| o.feature_id == *id).cloned().collect();
        assert!(!ops.is_empty() && ops.iter().all(|o| o.kind == if *id == last { K::ContourMilling } else { K::PocketMilling }), "{}", s.status);
        for o in ops {
            s.cam.active_toolpath = Some(o.toolpath_id.unwrap_or_else(|| panic!("{}: {:?}", o.name, o.strategy_notes)));
            let report = s.cam.scan_active_path_collisions(Some(&s.cam_engine), &s.scene, false).unwrap();
            assert!(report.hits.is_empty(), "{}: {:?}", o.name, report.hits);
        }
    }
    assert!(export_program(&mut s).is_some(), "{}", s.status);
    // Planned by the auto plan: the same windows, no second ones.
    run_commands(&mut s, &["plan.auto"]);
    let n = s.cam_engine.features.len();
    assert_eq!(pick_all(&mut s).len(), 4);
    assert_eq!(s.cam_engine.features.len(), n);
}

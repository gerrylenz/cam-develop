//! M34 — the roughing of the top face (Planfräsen with Stock-Räumen
//! semantics for its roughing layers) crosses void openings below target Z
//! and ends on its plane. Zig-zag rows so the floor rows can be measured.

use crate::cad::kernel::OcctKernel;
use crate::cad::step_importer::StepImporter;
use crate::cam::engine::{CamEngine, face_is_outermost_with_stock};
use crate::cam::feature::CamFeature;
use crate::cam::operations::{CamOperation, OperationKind};
use crate::cam::session::CamSession;
use crate::cam::toolpath::{MotionType, Toolpath};
use crate::cam::validation::classify_facing_inners;
use crate::geometry::bounding_box::Aabb;
use glam::DVec3;
use std::path::Path;

/// The auto plan's stock reaches 2 mm below the gallery: laid onto the fixed
/// table, the whole workpiece stands that much higher than imported.
const LIFT: f64 = 2.0;

fn gallery() -> (CamEngine, CamSession) {
    let p = Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/testdata/feature_gallery.step"));
    let (mut doc, mut scene) = StepImporter::new(OcctKernel::new()).import(p, 0.2).unwrap();
    let mut engine = CamEngine::new();
    engine.run_recognition(&mut doc).unwrap();
    let mut cam = CamSession::new();
    cam.run_gui_plan_pipeline(&mut engine, &mut scene, doc.bounding_box, true)
        .unwrap();
    assert!((engine.workpiece_z - LIFT).abs() < 1e-3, "{}", engine.workpiece_z);
    for op in engine.operations.iter_mut().filter(|o| o.kind == OperationKind::FaceMilling) {
        op.face_pattern = crate::cam::operations::FacePattern::Zigzag;
    }
    cam.generate_planned_toolpaths(&mut engine, &mut scene).unwrap();
    (engine, cam)
}

fn feat<'a>(e: &'a CamEngine, name: &str) -> &'a CamFeature {
    e.features.iter().find(|f| f.name == name).unwrap()
}

fn op_of<'a>(e: &'a CamEngine, f: &CamFeature, kind: OperationKind) -> &'a CamOperation {
    e.operations
        .iter()
        .find(|o| o.feature_id == f.id && o.kind == kind)
        .unwrap_or_else(|| panic!("{kind:?} for {}", f.name))
}

fn path<'a>(cam: &'a CamSession, op: &CamOperation) -> &'a Toolpath {
    op.toolpath_id
        .and_then(|id| cam.toolpaths.get(&id))
        .unwrap_or_else(|| panic!("no path for {}", op.name))
}

/// Horizontal feed segments (y, x_lo, x_hi) at the lowest feed level of the path.
fn floor_rows(tp: &Toolpath) -> (f64, Vec<(f64, f64, f64)>) {
    let zmin = tp
        .points
        .iter()
        .filter(|p| matches!(p.motion, MotionType::Feed))
        .map(|p| p.position.z)
        .fold(f64::INFINITY, f64::min);
    let mut rows = Vec::new();
    for w in tp.points.windows(2) {
        let (a, b) = (w[0].position, w[1].position);
        if matches!(w[1].motion, MotionType::Feed)
            && (a.z - zmin).abs() < 1e-6
            && (b.z - zmin).abs() < 1e-6
            && (a.y - b.y).abs() < 1e-6
        {
            rows.push((a.y, a.x.min(b.x), a.x.max(b.x)));
        }
    }
    (zmin, rows)
}

fn inner_bb(inner: &[DVec3]) -> (DVec3, DVec3) {
    inner.iter().fold(
        (DVec3::splat(f64::INFINITY), DVec3::splat(f64::NEG_INFINITY)),
        |(a, b), p| (a.min(*p), b.max(*p)),
    )
}

#[test]
fn m34_face_roughing_crosses_void_openings_below_target_z() {
    let (engine, cam) = gallery();
    let f5 = feat(&engine, "Planfläche F5");
    // No Stock-Räumen ahead of the Planfräsen any more.
    assert!(!engine.operations.iter().any(|o| o.feature_id == f5.id && o.kind == OperationKind::StockClearing));
    let sc = op_of(&engine, f5, OperationKind::FaceMilling);
    let tp = path(&cam, sc);
    let (zmin, rows) = floor_rows(tp);
    // Roughing down to the finished plane (no finishing stepdowns set).
    assert!((zmin - (25.0 + LIFT)).abs() < 1e-6, "floor = F5 plane, got {zmin}");
    assert!(
        tp.points.iter().all(|p| p.position.z >= (25.0 + LIFT) - 1e-6),
        "never below target Z"
    );
    let classes = classify_facing_inners(f5, sc.approach, &engine.features);
    let mut checked = 0;
    for (inner, class) in f5.inner_boundary_polylines.iter().zip(&classes) {
        if !class.is_void() {
            continue;
        }
        let (lo, hi) = inner_bb(inner);
        // Every floor row through the opening crosses it in one continuous segment.
        let through: Vec<_> = rows
            .iter()
            .filter(|r| r.0 > lo.y + 0.5 && r.0 < hi.y - 0.5)
            .collect();
        assert!(!through.is_empty(), "no row over {class:?} {lo}..{hi}");
        for r in &through {
            assert!(
                rows.iter()
                    .any(|s| (s.0 - r.0).abs() < 1e-6 && s.1 <= lo.x && s.2 >= hi.x),
                "row y={} interrupted over {class:?} x {}..{}: {:?}",
                r.0,
                lo.x,
                hi.x,
                rows.iter()
                    .filter(|s| (s.0 - r.0).abs() < 1e-6)
                    .collect::<Vec<_>>()
            );
        }
        checked += 1;
    }
    // Pockets 3 and 11 meet: one opening of the top face (with the wedge cut
    // clear of them they no longer run out to the rim).
    assert_eq!(checked, 7, "2 holes + 5 pocket/Senkstufe mouths");
}

#[test]
fn m34_stock_clearing_uses_facing_height_policy() {
    use crate::cam::material_side::{ClearancePolicy, void_skip_mask_for_operation};
    assert_eq!(
        ClearancePolicy::for_operation(OperationKind::StockClearing, 10.0, 0.0),
        ClearancePolicy::Facing
    );
    let (engine, _) = gallery();
    let f5 = feat(&engine, "Planfläche F5");
    let sc = op_of(&engine, f5, OperationKind::FaceMilling);
    let m_sc = void_skip_mask_for_operation(
        OperationKind::StockClearing,
        f5,
        sc.approach,
        &engine.features,
        10.0,
        0.0,
    );
    let m_fm = void_skip_mask_for_operation(
        OperationKind::FaceMilling,
        f5,
        sc.approach,
        &engine.features,
        10.0,
        0.5,
    );
    assert_eq!(m_sc.len(), f5.inner_boundary_polylines.len());
    assert_eq!(m_sc, m_fm, "same height authority as Face Milling");
    // Policies that were never migrated stay fail-closed.
    // M78: Adaptives Räumen uses the Facing height authority (planar faces).
    assert_eq!(
        ClearancePolicy::for_operation(OperationKind::AdaptiveClearing, 10.0, 1.0),
        ClearancePolicy::Facing
    );
    for k in [OperationKind::Drilling] {
        assert_eq!(
            ClearancePolicy::for_operation(k, 10.0, 1.0),
            ClearancePolicy::DenyAll
        );
    }
}

#[test]
fn m34_top_face_milling_ends_on_plane() {
    let (engine, cam) = gallery();
    let f5 = feat(&engine, "Planfläche F5");
    let fm = op_of(&engine, f5, OperationKind::FaceMilling);
    assert!(
        (fm.depth - 0.5).abs() < 1e-9,
        "op depth parameter untouched"
    );
    // Nothing left above the plane: no path, and the operation says so.
    if crate::cam::session::nothing_to_cut_note(fm).is_some() {
        assert!(fm.toolpath_id.is_none());
        return;
    }
    let tp = path(&cam, fm);
    assert!(
        tp.points.iter().all(|p| p.position.z >= (25.0 + LIFT) - 1e-6),
        "F5 facing below Z=25"
    );
    // Roughing layers from the stock top: equal, none thicker than the stepdown,
    // the last on the plane.
    let mut levels: Vec<f64> = Vec::new();
    for w in tp.points.windows(2) {
        let (a, b) = (w[0].position, w[1].position);
        if matches!(w[1].motion, MotionType::Feed) && (a.z - b.z).abs() < 1e-9 && (a - b).length() > 1.0 {
            if !levels.iter().any(|l| (l - b.z).abs() < 1e-6) {
                levels.push(b.z);
            }
        }
    }
    levels.sort_by(|a, b| b.total_cmp(a));
    assert!((levels.last().unwrap() - (25.0 + LIFT)).abs() < 1e-6, "{levels:?}");
    let top = cam.stock.as_ref().unwrap().aabb.max.z;
    let mut prev = top;
    for &z in &levels {
        assert!(prev - z <= fm.stepdown + 1e-6, "layer {prev}→{z} > ap {}: {levels:?}", fm.stepdown);
        prev = z;
    }
}

#[test]
fn m34_floor_at_plane_only_for_outermost_face_with_stock() {
    let (engine, _) = gallery();
    let up = DVec3::Z;
    let f5 = feat(&engine, "Planfläche F5");
    let stock = Aabb {
        min: DVec3::new(-5.0, -5.0, 0.0),
        max: DVec3::new(225.0, 145.0, 26.4 + LIFT),
    };
    assert!(face_is_outermost_with_stock(
        f5,
        up,
        &engine.features,
        Some(&stock)
    ));
    // Not proven → legacy behaviour.
    assert!(!face_is_outermost_with_stock(
        f5,
        up,
        &engine.features,
        None
    ));
    let flush = Aabb {
        max: DVec3::new(225.0, 145.0, 25.0 + LIFT),
        ..stock
    };
    assert!(!face_is_outermost_with_stock(
        f5,
        up,
        &engine.features,
        Some(&flush)
    ));
    // Every other planar face keeps its configured depth below the plane.
    for f in engine
        .features
        .iter()
        .filter(|f| f.kind == crate::cam::feature::FeatureKind::PlanarFace && f.id != f5.id)
    {
        let ops: Vec<_> = engine
            .operations
            .iter()
            .filter(|o| o.feature_id == f.id && o.kind == OperationKind::FaceMilling)
            .collect();
        for o in ops {
            assert!(
                !face_is_outermost_with_stock(f, o.approach, &engine.features, Some(&stock)),
                "{} must keep legacy depth",
                f.name
            );
        }
    }
}

/// M35: the roughing of the outermost face leaves nothing out that lies below
/// target Z — also open pockets / steps that cut into the face outline.
#[test]
fn m35_face_roughing_covers_outline_notches_below_target_z() {
    let (engine, cam) = gallery();
    let f5 = feat(&engine, "Planfläche F5");
    let sc = op_of(&engine, f5, OperationKind::FaceMilling);
    let r = cam.tools[&sc.tool_id.unwrap()].diameter * 0.5;
    let tp = path(&cam, sc);
    let (zmin, rows) = floor_rows(tp);
    // Floor: the plane (roughing goes to the finished size).
    assert!((zmin - (25.0 + LIFT)).abs() < 1e-6);
    assert!(tp.points.iter().all(|p| p.position.z >= (25.0 + LIFT) - 1e-6));
    // (name, x range, y range): the open pocket F10, pockets F48/F49 and the
    // inclined corner F12.
    let notches = [
        ("Tasche F10", 170.0, 205.0, 0.0, 20.0),
        ("Tasche F48", 130.0, 180.0, 85.0, 125.0),
        ("Tasche F49", 180.0, 205.0, 95.0, 120.0),
        ("Ecke F12", 200.0, 220.0, 122.0, 140.0),
    ];
    for (name, x0, x1, y0, y1) in notches {
        let through: Vec<_> = rows
            .iter()
            .filter(|r| r.0 > y0 + 0.5 && r.0 < y1 - 0.5)
            .collect();
        assert!(!through.is_empty(), "{name}: no floor row");
        for row in through {
            assert!(
                rows.iter()
                    .any(|s| (s.0 - row.0).abs() < 1e-6 && s.1 <= x0 && s.2 + r >= x1),
                "{name}: row y={} interrupted over x {x0}..{x1}: {:?}",
                row.0,
                rows.iter()
                    .filter(|s| (s.0 - row.0).abs() < 1e-6)
                    .collect::<Vec<_>>()
            );
        }
    }
}

#[test]
fn m35_hull_only_for_outermost_stock_clearing() {
    use crate::cam::engine::convex_hull_in_plane;
    use crate::cam::tool::CuttingToolSpec;
    use crate::scene::object_id::ToolId;
    // L-shaped outline: hull fills the notch, uses only original vertices, closed.
    let l = [
        DVec3::new(0.0, 0.0, 5.0),
        DVec3::new(10.0, 0.0, 5.0),
        DVec3::new(10.0, 4.0, 5.0),
        DVec3::new(4.0, 4.0, 5.0),
        DVec3::new(4.0, 10.0, 5.0),
        DVec3::new(0.0, 10.0, 5.0),
        DVec3::new(0.0, 0.0, 5.0),
    ];
    let h = convex_hull_in_plane(&l, DVec3::Z).unwrap();
    assert_eq!(h.first(), h.last());
    assert_eq!(h.len(), 6, "{h:?}"); // 5 hull vertices + closing point
    assert!(
        !h.contains(&DVec3::new(4.0, 4.0, 5.0)),
        "notch vertex dropped"
    );
    assert!(h.iter().all(|p| l.contains(p)));

    let (engine, cam) = gallery();
    let tools: Vec<CuttingToolSpec> = cam.tools.values().cloned().collect();
    let _ = ToolId(0);
    let jobs = engine.toolpath_jobs(&tools, cam.stock.as_ref());
    let f5 = feat(&engine, "Planfläche F5");
    for j in &jobs {
        let f = engine
            .features
            .iter()
            .find(|f| f.id == j.feature.feature_id)
            .unwrap();
        // The roughing job of the Planfräsen F5 is the Stock-Räumen job.
        if let Some(rj) = j.face_rough_job.as_deref() {
            assert_eq!(rj.operation_kind, OperationKind::StockClearing);
            let poly = &rj.feature.boundary_polyline;
            if f.id == f5.id {
                // Body footprint 220×140 → rectangle hull (4 corners + closing point).
                assert_eq!(poly.len(), 5, "{poly:?}");
                assert!(poly.iter().all(|p| (p.z - (25.0 + LIFT)).abs() < 1e-6), "hull must lie on the F5 plane");
            } else {
                assert_eq!(poly, &f.boundary_polyline, "{} roughing must keep its outline", f.name);
            }
        }
        // Planfräsen of the outermost face clears the whole stock top
        // (accepted 2026-12-03, face-region-stock); every other job keeps
        // its outline.
        if f.id == f5.id && j.operation_kind == OperationKind::FaceMilling {
            let st = cam.stock.as_ref().unwrap().aabb;
            let poly = &j.feature.boundary_polyline;
            assert_eq!(poly.len(), 5, "stock-top rectangle: {poly:?}");
            assert!(poly.iter().all(|p| (p.z - (25.0 + LIFT)).abs() < 1e-6));
            let (lo, hi) = poly.iter().fold((DVec3::splat(f64::INFINITY), DVec3::splat(f64::NEG_INFINITY)), |(lo, hi), p| (lo.min(*p), hi.max(*p)));
            assert!((lo.x - st.min.x).abs() < 1e-6 && (lo.y - st.min.y).abs() < 1e-6, "{lo:?} vs {:?}", st.min);
            assert!((hi.x - st.max.x).abs() < 1e-6 && (hi.y - st.max.y).abs() < 1e-6, "{hi:?} vs {:?}", st.max);
        } else {
            assert_eq!(
                j.feature.boundary_polyline, f.boundary_polyline,
                "{} {:?} must keep its outline",
                f.name, j.operation_kind
            );
        }
    }
}

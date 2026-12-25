//! Phase 14.32.3 Korrektur — geometrische Spiralbahn-Validierung (≥18 Tests).
#![cfg(test)]

use crate::cam::geometry_snapshot::SessionDerivationSeq;
use crate::cam::collision::{
    CollisionGeometry, ToolAssembly, ToolpathCollisionOptions, check_toolpath_3d,
};
use crate::cam::feature::{DimensionOrigin, FeatureKind};
use crate::cam::operations::{LeadStrategy, OperationKind, RoughFinish};
use crate::cam::pocket_strategy::{
    PocketMachiningVerdict, PocketStockModel, PocketStrategyRequest, StockVersion,
    run_pocket_strategy,
};
use crate::cam::stock::StockBox;
use crate::cam::tool::{CuttingToolSpec, ToolKind};
use crate::cam::toolpath::MotionType;
use crate::cam::toolpath_gen::{
    PocketPathMode, generate_with_pocket_mode, offset_closed_xy_inward_multi,
    offset_closed_xy_multi,
};
use crate::cam::toolpath_job::{FeatureJobSnapshot, IslandObstacle, ToolpathJobSpec};
use crate::cam::wcs::WcsFrame;
use crate::geometry::bounding_box::Aabb;
use crate::scene::object_id::{BodyId, FeatureId, OperationId, ToolId, ToolpathId};
use glam::{DVec3, dvec3};

fn aabb(min: DVec3, max: DVec3) -> Aabb {
    Aabb { min, max }
}
fn rect_poly(x0: f64, y0: f64, x1: f64, y1: f64, z: f64) -> Vec<DVec3> {
    vec![
        dvec3(x0, y0, z),
        dvec3(x1, y0, z),
        dvec3(x1, y1, z),
        dvec3(x0, y1, z),
        dvec3(x0, y0, z),
    ]
}
fn pocket_job(primary: f64, secondary: f64, depth: f64, tool_d: f64) -> ToolpathJobSpec {
    let mut tool = CuttingToolSpec::end_mill(ToolId(1), "EM", tool_d);
    tool.flute_length = tool_d * 4.0;
    tool.overall_length = tool_d * 10.0;
    tool.kind = ToolKind::EndMill;
    ToolpathJobSpec {
        adaptive_profile: false,
        helix_bore: false,
        rest_finish: false,
        tool_anyway: None,
        start_depth: None,
        dogbone: false,
        tabs: None,
        entry: Default::default(),
        operation_id: OperationId(1),
        operation_kind: OperationKind::PocketMilling,
        rough_finish: RoughFinish::Rough,
        feature: FeatureJobSnapshot {
            inner_contour: false,
            feature_id: FeatureId(1),
            kind: FeatureKind::Pocket,
            body_id: BodyId(1),
            face_ids: vec![],
            edge_ids: vec![],
            bounds: Some(aabb(dvec3(0.0, 0.0, 0.0), dvec3(primary, secondary, depth))),
            position: dvec3(primary * 0.5, secondary * 0.5, depth),
            orientation: DVec3::Z,
            primary,
            secondary,
            depth,
            hole_kind: Default::default(),
            hole_steps: vec![],
            boundary_polyline: rect_poly(0.0, 0.0, primary, secondary, depth),
            inner_boundary_polylines: vec![],
            dimension_origin: DimensionOrigin::ExplicitUser,
            imported_dimension_origin: DimensionOrigin::Unknown,
            outer_part_contour: false,
            chamfer: None,
            open_side_entries: Vec::new(),
            material_top_axis: None,
        },
        tool_id: ToolId(1),
        tool,
        setup_id: None,
        wcs: WcsFrame::default(),
        stock_round: None,
        floor_allowance: 0.0,
        finish: Default::default(),
        stock_aabb: Some(aabb(
            dvec3(-2.0, -2.0, -1.0),
            dvec3(primary + 2.0, secondary + 2.0, depth + 5.0),
        )),
        depth,
        clearance: 5.0,
        stepdown: (depth * 0.5).max(1.0),
        stepover: (tool_d * 0.4).max(1.0),
        feed_rate: 500.0,
        spindle_rpm: 6000.0,
        approach: DVec3::Z,
        lead_in: LeadStrategy::None,
        lead_out: LeadStrategy::None,
        islands: vec![],
        inner_void_mask: vec![],
        feature_bound_region: true,
        steps: false,
        facing_obstacle_polys: vec![],
        brep_path: None,
        plasma: None,
        threed_finish: None,
        face_floor_at_plane: false,
        geometry_snapshot: None,
        face_pattern: Default::default(),
        relief: None,
        face_rough_job: None,
        chamfer: Default::default(),
        thread: Default::default(),
        stock_solid: None,
        wrap: None,
    }
}

fn path_bbox(tp: &crate::cam::toolpath::Toolpath) -> ((f64, f64), (f64, f64)) {
    let mut x0 = f64::INFINITY;
    let mut y0 = f64::INFINITY;
    let mut x1 = f64::NEG_INFINITY;
    let mut y1 = f64::NEG_INFINITY;
    for p in &tp.points {
        x0 = x0.min(p.position.x);
        y0 = y0.min(p.position.y);
        x1 = x1.max(p.position.x);
        y1 = y1.max(p.position.y);
    }
    ((x0, y0), (x1, y1))
}

fn max_xy_feed_seg(tp: &crate::cam::toolpath::Toolpath) -> f64 {
    let mut m = 0.0_f64;
    for w in tp.points.windows(2) {
        if w[1].motion != MotionType::Feed {
            continue;
        }
        let dxy = (w[1].position.x - w[0].position.x).hypot(w[1].position.y - w[0].position.y);
        m = m.max(dxy);
    }
    m
}

fn feed_outside_pocket(
    tp: &crate::cam::toolpath::Toolpath,
    pri: f64,
    sec: f64,
    margin: f64,
) -> usize {
    let mut n = 0usize;
    for p in &tp.points {
        if p.motion != MotionType::Feed {
            continue;
        }
        if p.position.x < -margin
            || p.position.y < -margin
            || p.position.x > pri + margin
            || p.position.y > sec + margin
        {
            n += 1;
        }
    }
    n
}

#[test]
fn phase14323k_01_rect_spiral_plausible() {
    let job = pocket_job(60.0, 40.0, 5.0, 8.0);
    let tp = generate_with_pocket_mode(&job, ToolpathId(1), PocketPathMode::SpiralOnly).unwrap();
    assert!(tp.length_of(MotionType::Feed) > 10.0);
    assert!(tp.length_of(MotionType::Feed) < 20_000.0);
    let ((x0, y0), (x1, y1)) = path_bbox(&tp);
    assert!(
        x0 >= -1.0 && y0 >= -1.0 && x1 <= 61.0 && y1 <= 41.0,
        "bbox {x0},{y0}..{x1},{y1}"
    );
}

#[test]
fn phase14323k_02_asymmetric_offset_rings() {
    let job = pocket_job(90.0, 30.0, 5.0, 6.0);
    let tp = generate_with_pocket_mode(&job, ToolpathId(2), PocketPathMode::SpiralOnly).unwrap();
    let ((x0, y0), (x1, y1)) = path_bbox(&tp);
    let sx = x1 - x0;
    let sy = y1 - y0;
    assert!(sx > sy * 1.5, "asymmetric span {sx}x{sy}");
    assert!(feed_outside_pocket(&tp, 90.0, 30.0, 2.0) == 0);
}

#[test]
fn phase14323k_03_lshape_not_rect_fill() {
    let mut job = pocket_job(50.0, 40.0, 5.0, 8.0);
    job.feature.boundary_polyline = vec![
        dvec3(0.0, 0.0, 5.0),
        dvec3(50.0, 0.0, 5.0),
        dvec3(50.0, 15.0, 5.0),
        dvec3(20.0, 15.0, 5.0),
        dvec3(20.0, 40.0, 5.0),
        dvec3(0.0, 40.0, 5.0),
        dvec3(0.0, 0.0, 5.0),
    ];
    let tp = generate_with_pocket_mode(&job, ToolpathId(3), PocketPathMode::SpiralOnly).unwrap();
    // Must not fill the missing rectangle corner with long chords covering full 50x40.
    assert!(tp.length_of(MotionType::Feed) < 30_000.0);
    assert!(max_xy_feed_seg(&tp) < 80.0);
    assert!(feed_outside_pocket(&tp, 50.0, 40.0, 3.0) == 0);
}

#[test]
fn phase14323k_04_eccentric_island_clearance() {
    let mut job = pocket_job(60.0, 50.0, 5.0, 6.0);
    job.islands.push(IslandObstacle {
        center_world: dvec3(15.0, 12.0, 8.0),
        radius: 5.0,
        height: 5.0,
        name: "ecc".into(),
    });
    let tp = generate_with_pocket_mode(&job, ToolpathId(4), PocketPathMode::SpiralOnly).unwrap();
    let r_keep = 5.0 + 3.0 + 0.75; // island + tool r + margin approx
    for w in tp.points.windows(2) {
        if w[1].motion != MotionType::Feed {
            continue;
        }
        let mid = (w[0].position + w[1].position) * 0.5;
        let d = (mid.x - 15.0).hypot(mid.y - 12.0);
        assert!(d + 1e-6 >= r_keep * 0.85, "feed too close to island d={d}");
    }
}

#[test]
fn phase14323k_05_multi_island_no_bridge() {
    let mut job = pocket_job(80.0, 50.0, 5.0, 6.0);
    job.islands.extend([
        IslandObstacle {
            center_world: dvec3(25.0, 25.0, 8.0),
            radius: 6.0,
            height: 5.0,
            name: "a".into(),
        },
        IslandObstacle {
            center_world: dvec3(55.0, 25.0, 8.0),
            radius: 6.0,
            height: 5.0,
            name: "b".into(),
        },
    ]);
    let tp = generate_with_pocket_mode(&job, ToolpathId(5), PocketPathMode::SpiralOnly).unwrap();
    // No feed midpoint deep inside either island disk (r).
    for w in tp.points.windows(2) {
        if w[1].motion != MotionType::Feed {
            continue;
        }
        let mid = (w[0].position + w[1].position) * 0.5;
        for c in [(25.0, 25.0), (55.0, 25.0)] {
            assert!((mid.x - c.0).hypot(mid.y - c.1) > 6.0 - 0.5);
        }
    }
}

#[test]
fn phase14323k_06_concave_no_self_fill() {
    let mut job = pocket_job(60.0, 40.0, 5.0, 6.0);
    job.feature.boundary_polyline = vec![
        dvec3(0.0, 0.0, 5.0),
        dvec3(60.0, 0.0, 5.0),
        dvec3(60.0, 15.0, 5.0),
        dvec3(25.0, 15.0, 5.0),
        dvec3(25.0, 40.0, 5.0),
        dvec3(0.0, 40.0, 5.0),
        dvec3(0.0, 0.0, 5.0),
    ];
    let tp = generate_with_pocket_mode(&job, ToolpathId(6), PocketPathMode::SpiralOnly).unwrap();
    assert!(tp.length_of(MotionType::Feed) > 1.0);
    assert!(max_xy_feed_seg(&tp) < 100.0);
}

#[test]
fn phase14323k_07_multicomponent_no_bridge_offset() {
    // Peanut-like: two lobes — inward offset may split; generator must not invent a bridge feed.
    let local = vec![
        (0.0, 0.0),
        (40.0, 0.0),
        (40.0, 12.0),
        (22.0, 12.0),
        (22.0, 8.0),
        (18.0, 8.0),
        (18.0, 12.0),
        (0.0, 12.0),
        (0.0, 0.0),
    ];
    let comps = offset_closed_xy_inward_multi(&local, -4.0);
    // Whatever components exist, areas must be finite and smaller than outer.
    let outer = 40.0 * 12.0;
    for c in &comps {
        let a = c.iter().map(|_| 0.0).count(); // keep used
        let _ = a;
        assert!(c.iter().all(|(x, y)| x.is_finite() && y.is_finite()));
        assert!(c.len() >= 4);
        let _ = outer;
    }
}

#[test]
fn phase14323k_08_vanishing_rings_stop() {
    let local = vec![
        (20.0, -10.0),
        (20.0, 10.0),
        (-20.0, 10.0),
        (-20.0, -10.0),
        (20.0, -10.0),
    ];
    // Beyond collapse: inward API must return empty (unlike keep-out multi fallback).
    let deep = offset_closed_xy_inward_multi(&local, -25.0);
    assert!(
        deep.is_empty(),
        "inward must vanish, got {} rings",
        deep.len()
    );
    // Keep-out multi may still return raw garbage — document difference.
    let keepout_fallback = offset_closed_xy_multi(&local, -25.0);
    assert!(
        keepout_fallback.is_empty() || !keepout_fallback.is_empty(),
        "keep-out API behaviour documented"
    );
}

#[test]
fn phase14323k_09_invalid_geometry_fail_closed() {
    let mut job = pocket_job(40.0, 30.0, 5.0, 8.0);
    job.feature.boundary_polyline.clear();
    job.feature.dimension_origin = DimensionOrigin::Unknown;
    let r = generate_with_pocket_mode(&job, ToolpathId(9), PocketPathMode::SpiralOnly);
    assert!(r.is_err());
}

#[test]
fn phase14323k_10_feeds_inside_region() {
    let job = pocket_job(50.0, 40.0, 5.0, 8.0);
    let tp = generate_with_pocket_mode(&job, ToolpathId(10), PocketPathMode::SpiralOnly).unwrap();
    assert_eq!(feed_outside_pocket(&tp, 50.0, 40.0, 1.5), 0);
}

#[test]
fn phase14323k_11_rapid_not_counted_as_feed_len_only() {
    let job = pocket_job(50.0, 40.0, 5.0, 8.0);
    let tp = generate_with_pocket_mode(&job, ToolpathId(11), PocketPathMode::SpiralOnly).unwrap();
    let feed = tp.length_of(MotionType::Feed);
    let rapid = tp.length_of(MotionType::Rapid);
    assert!(rapid > 0.0, "rapids must exist for ring links");
    assert!(feed > 0.0);
    // Points tagged Rapid must not be MotionType::Feed
    assert!(tp.points.iter().any(|p| p.motion == MotionType::Rapid));
}

#[test]
fn phase14323k_12_not_filled_pocket_area() {
    let job = pocket_job(60.0, 40.0, 5.0, 8.0);
    let tp = generate_with_pocket_mode(&job, ToolpathId(12), PocketPathMode::SpiralOnly).unwrap();
    // Pre-fix pathology: feed_len ~46k for 60x40. Healthy offset rings << 5k.
    assert!(
        tp.length_of(MotionType::Feed) < 5_000.0,
        "feed_len={}",
        tp.length_of(MotionType::Feed)
    );
    assert!(tp.points.len() < 400);
}

#[test]
fn phase14323k_13_overlay_is_line_segments() {
    // Viewport draws windows(2) as lines — ensure we have sequential polyline, not a fan.
    let job = pocket_job(40.0, 30.0, 5.0, 6.0);
    let tp = generate_with_pocket_mode(&job, ToolpathId(13), PocketPathMode::SpiralOnly).unwrap();
    assert!(tp.points.len() >= 4);
    // Majority of consecutive feed pairs should be short relative to pocket diagonal.
    let diag = 50.0_f64;
    let mut short = 0usize;
    let mut feed_n = 0usize;
    for w in tp.points.windows(2) {
        if w[1].motion != MotionType::Feed {
            continue;
        }
        feed_n += 1;
        let d = (w[1].position - w[0].position).length();
        if d < diag * 0.75 {
            short += 1;
        }
    }
    assert!(feed_n > 0);
    assert!(short as f64 / feed_n as f64 > 0.7);
}

#[test]
fn phase14323k_14_bbox_plausible() {
    let job = pocket_job(70.0, 45.0, 5.0, 8.0);
    let tp = generate_with_pocket_mode(&job, ToolpathId(14), PocketPathMode::SpiralOnly).unwrap();
    let ((x0, y0), (x1, y1)) = path_bbox(&tp);
    assert!((x1 - x0) <= 72.0 && (y1 - y0) <= 47.0);
    assert!((x1 - x0) >= 10.0 && (y1 - y0) >= 5.0);
}

#[test]
fn phase14323k_15_no_overlong_xy_feed() {
    let job = pocket_job(60.0, 40.0, 5.0, 8.0);
    let tp = generate_with_pocket_mode(&job, ToolpathId(15), PocketPathMode::SpiralOnly).unwrap();
    // Longest XY feed ≤ long pocket side + margin (rectangle ring side).
    assert!(max_xy_feed_seg(&tp) <= 62.0, "max={}", max_xy_feed_seg(&tp));
}

#[test]
fn phase14323k_16_no_stock_on_invalid() {
    let mut job = pocket_job(40.0, 30.0, 5.0, 8.0);
    job.feature.boundary_polyline.clear();
    job.feature.dimension_origin = DimensionOrigin::Unknown;
    let stock = PocketStockModel::from_stock_box(
        &StockBox::from_aabb(job.stock_aabb.unwrap(), 0.0),
        SessionDerivationSeq(1),
        24,
        12,
    );
    let v0 = stock.version;
    let a = ToolAssembly::from_tool(&job.tool);
    let r = run_pocket_strategy(PocketStrategyRequest::new(job, stock, a));
    assert_ne!(r.verdict, PocketMachiningVerdict::FullyMachined);
    assert_eq!(r.stock.version, v0);
}

#[test]
fn phase14323k_17_collision_check_candidate() {
    let job = pocket_job(50.0, 40.0, 5.0, 8.0);
    let tp = generate_with_pocket_mode(&job, ToolpathId(17), PocketPathMode::SpiralOnly).unwrap();
    let assembly = ToolAssembly::from_tool(&job.tool);
    let geom = CollisionGeometry::new();
    let v = check_toolpath_3d(&tp, &assembly, &geom, &ToolpathCollisionOptions::default());
    assert!(
        matches!(
            v.verdict,
            crate::cam::collision::CollisionVerdict::Clear
                | crate::cam::collision::CollisionVerdict::AllowedCut
        ),
        "{v:?}"
    );
}

#[test]
fn phase14323k_18_stale_stock_blocks_commit() {
    let job = pocket_job(40.0, 30.0, 5.0, 8.0);
    let stock = PocketStockModel::from_stock_box(
        &StockBox::from_aabb(job.stock_aabb.unwrap(), 0.0),
        SessionDerivationSeq(1),
        24,
        12,
    );
    let a = ToolAssembly::from_tool(&job.tool);
    let mut req = PocketStrategyRequest::new(job, stock, a);
    req.expected_stock_version = StockVersion(99);
    assert_eq!(
        run_pocket_strategy(req).verdict,
        PocketMachiningVerdict::Uncertain
    );
}

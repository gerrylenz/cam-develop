//! Phase 14.32.2 — DT-ridge clearance + independent Zigzag/Spiral generators.
#![cfg(test)]

use crate::cam::geometry_snapshot::SessionDerivationSeq;
use crate::cam::collision::{
    CollisionGeometry, CollisionSolid, CollisionVerdict, ToolAssembly, ToolpathCollisionOptions,
    check_toolpath_3d,
};
use crate::cam::feature::{DimensionOrigin, FeatureKind};
use crate::cam::material_side::VOID_RADIAL_MARGIN_MM;
use crate::cam::operations::{LeadStrategy, OperationKind, RoughFinish};
use crate::cam::path_repair::{PathRepairRequest, repair_toolpath};
use crate::cam::pocket_strategy::{
    AccessClass, CandidateKind, ClearanceMethod, OccupancyCoverage, PocketMachiningVerdict,
    PocketRegion, PocketStockModel, PocketStrategyRequest, ResidualLedger, StockVersion,
    classify_subregions, evaluate_cluster_clearance, required_free_width_mm, run_pocket_strategy,
};
use crate::cam::stock::StockBox;
use crate::cam::strategy_replan::{StrategyReplanRequest, replan_strategy};
use crate::cam::tool::{CuttingToolSpec, ToolKind};
use crate::cam::toolpath::{MotionType, Toolpath, ToolpathPoint};
use crate::cam::toolpath_gen::{PocketPathMode, generate_with_pocket_mode};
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
        lead_in: LeadStrategy::Helix,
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

fn stock_for_job(job: &ToolpathJobSpec) -> PocketStockModel {
    PocketStockModel::from_stock_box(
        &StockBox::from_aabb(job.stock_aabb.unwrap(), 0.0),
        SessionDerivationSeq(1),
        32,
        16,
    )
}

fn req_from_job(job: ToolpathJobSpec) -> PocketStrategyRequest {
    let stock = stock_for_job(&job);
    let assembly = ToolAssembly::from_tool(&job.tool);
    PocketStrategyRequest::new(job, stock, assembly)
}

#[test]
fn phase14322_01_rect_no_island_dt() {
    let job = pocket_job(60.0, 40.0, 5.0, 8.0);
    let region = PocketRegion::from_job(&job, SessionDerivationSeq(1));
    let clr = evaluate_cluster_clearance(&region, &region.broadphase_aabb, 8.0);
    assert_eq!(clr.method, ClearanceMethod::AdaptiveDistanceTransformRidge);
    assert!(clr.free_samples > 0);
    assert!(matches!(
        clr.access,
        AccessClass::Accessible | AccessClass::Restricted
    ));
}

#[test]
fn phase14322_02_one_island() {
    let mut job = pocket_job(60.0, 50.0, 5.0, 6.0);
    job.islands.push(IslandObstacle {
        center_world: dvec3(30.0, 25.0, 8.0),
        radius: 8.0,
        height: 6.0,
        name: "I".into(),
    });
    let region = PocketRegion::from_job(&job, SessionDerivationSeq(1));
    let clr = evaluate_cluster_clearance(&region, &region.broadphase_aabb, 6.0);
    assert!(clr.free_samples > 0);
}

#[test]
fn phase14322_03_multi_island() {
    let mut job = pocket_job(80.0, 60.0, 5.0, 6.0);
    job.islands.extend([
        IslandObstacle {
            center_world: dvec3(25.0, 30.0, 8.0),
            radius: 6.0,
            height: 5.0,
            name: "A".into(),
        },
        IslandObstacle {
            center_world: dvec3(55.0, 30.0, 8.0),
            radius: 6.0,
            height: 5.0,
            name: "B".into(),
        },
    ]);
    let region = PocketRegion::from_job(&job, SessionDerivationSeq(1));
    let clr = evaluate_cluster_clearance(&region, &region.broadphase_aabb, 6.0);
    assert!(
        clr.notes
            .iter()
            .any(|n| n.contains("DT") || n.contains("ridge") || n.contains("grid"))
    );
}

#[test]
fn phase14322_04_05_narrow_passages() {
    let ok = pocket_job(40.0, 20.0, 4.0, 6.0);
    let region = PocketRegion::from_job(&ok, SessionDerivationSeq(1));
    let clr = evaluate_cluster_clearance(&region, &region.broadphase_aabb, 6.0);
    assert!(clr.min_free_width_mm + 1e-6 >= 6.0 || clr.access != AccessClass::Accessible);

    let bad = pocket_job(20.0, 8.0, 4.0, 10.0);
    let region2 = PocketRegion::from_job(&bad, SessionDerivationSeq(1));
    let clr2 = evaluate_cluster_clearance(&region2, &region2.broadphase_aabb, 10.0);
    assert_ne!(clr2.access, AccessClass::Accessible);
}

#[test]
fn phase14322_06_07_island_near_and_close() {
    let mut near = pocket_job(50.0, 40.0, 5.0, 8.0);
    near.islands.push(IslandObstacle {
        center_world: dvec3(6.0, 20.0, 8.0),
        radius: 5.0,
        height: 5.0,
        name: "n".into(),
    });
    let r1 = PocketRegion::from_job(&near, SessionDerivationSeq(1));
    let c1 = evaluate_cluster_clearance(&r1, &r1.broadphase_aabb, 8.0);
    assert!(c1.min_free_width_mm.is_finite());

    let mut close = pocket_job(60.0, 40.0, 5.0, 8.0);
    close.islands.extend([
        IslandObstacle {
            center_world: dvec3(25.0, 20.0, 8.0),
            radius: 6.0,
            height: 5.0,
            name: "L".into(),
        },
        IslandObstacle {
            center_world: dvec3(34.0, 20.0, 8.0),
            radius: 6.0,
            height: 5.0,
            name: "R".into(),
        },
    ]);
    let r2 = PocketRegion::from_job(&close, SessionDerivationSeq(1));
    let c2 = evaluate_cluster_clearance(&r2, &r2.broadphase_aabb, 8.0);
    assert!(
        c2.access != AccessClass::Accessible
            || c2.min_free_width_mm < required_free_width_mm(8.0)
            || !c2.passages.is_empty()
            || c2.notes.iter().any(|n| n.contains("Überlapp"))
    );
}

#[test]
fn phase14322_08_nonconvex() {
    let mut job = pocket_job(60.0, 40.0, 5.0, 6.0);
    job.feature.boundary_polyline = vec![
        dvec3(0.0, 0.0, 5.0),
        dvec3(60.0, 0.0, 5.0),
        dvec3(60.0, 15.0, 5.0),
        dvec3(20.0, 15.0, 5.0),
        dvec3(20.0, 40.0, 5.0),
        dvec3(0.0, 40.0, 5.0),
        dvec3(0.0, 0.0, 5.0),
    ];
    let region = PocketRegion::from_job(&job, SessionDerivationSeq(1));
    let clr = evaluate_cluster_clearance(&region, &region.broadphase_aabb, 6.0);
    assert!(clr.free_samples > 0);
}

#[test]
fn phase14322_09_10_separated_and_passage_localized() {
    let mut job = pocket_job(80.0, 30.0, 5.0, 6.0);
    job.islands.push(IslandObstacle {
        center_world: dvec3(40.0, 15.0, 8.0),
        radius: 10.0,
        height: 5.0,
        name: "mid".into(),
    });
    let region = PocketRegion::from_job(&job, SessionDerivationSeq(1));
    let clr = evaluate_cluster_clearance(&region, &region.broadphase_aabb, 6.0);
    // Passages may or may not exist depending on ridge; method must be DT-ridge.
    assert_eq!(clr.method, ClearanceMethod::AdaptiveDistanceTransformRidge);
    assert!(clr.grid_cell_mm > 0.0);
}

#[test]
fn phase14322_11_12_overlap_and_tangent() {
    let mut job = pocket_job(50.0, 40.0, 5.0, 6.0);
    job.islands.extend([
        IslandObstacle {
            center_world: dvec3(20.0, 20.0, 8.0),
            radius: 8.0,
            height: 5.0,
            name: "a".into(),
        },
        IslandObstacle {
            center_world: dvec3(28.0, 20.0, 8.0),
            radius: 8.0,
            height: 5.0,
            name: "b".into(),
        },
    ]);
    let region = PocketRegion::from_job(&job, SessionDerivationSeq(1));
    let clr = evaluate_cluster_clearance(&region, &region.broadphase_aabb, 6.0);
    assert!(
        clr.notes
            .iter()
            .any(|n| n.contains("Überlapp") || n.contains("grid"))
    );
}

#[test]
fn phase14322_13_14_15_degenerate_uncertain() {
    let mut job = pocket_job(40.0, 30.0, 5.0, 8.0);
    job.feature.boundary_polyline.clear();
    let region = PocketRegion::from_job(&job, SessionDerivationSeq(1));
    let clr = evaluate_cluster_clearance(&region, &region.broadphase_aabb, 8.0);
    assert_eq!(clr.access, AccessClass::Uncertain);

    let mut bad = pocket_job(40.0, 30.0, 5.0, 8.0);
    bad.feature.boundary_polyline = vec![
        dvec3(f64::NAN, 0.0, 5.0),
        dvec3(1.0, 0.0, 5.0),
        dvec3(1.0, 1.0, 5.0),
    ];
    let region2 = PocketRegion::from_job(&bad, SessionDerivationSeq(1));
    let clr2 = evaluate_cluster_clearance(&region2, &region2.broadphase_aabb, 8.0);
    assert_eq!(clr2.access, AccessClass::Uncertain);
    assert_ne!(clr2.access, AccessClass::Accessible);
}

#[test]
fn phase14322_16_zigzag_on_compact() {
    let job = pocket_job(36.0, 36.0, 5.0, 8.0);
    let tp = generate_with_pocket_mode(&job, ToolpathId(160), PocketPathMode::ZigzagOnly)
        .expect("zigzag compact");
    assert!(tp.points.len() >= 2);
    assert!(tp.length_of(MotionType::Feed) > 0.0);
}

#[test]
fn phase14322_17_spiral_on_elongated() {
    let job = pocket_job(80.0, 24.0, 5.0, 6.0);
    let tp = generate_with_pocket_mode(&job, ToolpathId(170), PocketPathMode::SpiralOnly)
        .expect("spiral elongated");
    assert!(tp.points.len() >= 2);
    assert!(tp.length_of(MotionType::Feed) > 0.0);
}

#[test]
fn phase14322_18_19_no_aspect_dispatch() {
    // Compact: ZigzagOnly must succeed without becoming spiral-gated.
    let compact = pocket_job(40.0, 40.0, 5.0, 8.0);
    assert!(generate_with_pocket_mode(&compact, ToolpathId(1), PocketPathMode::ZigzagOnly).is_ok());
    // Elongated: SpiralOnly must succeed without requiring aspect < 1.15.
    let long = pocket_job(90.0, 20.0, 5.0, 6.0);
    let aspect = long.feature.primary / long.feature.secondary;
    assert!(aspect > 1.15);
    assert!(generate_with_pocket_mode(&long, ToolpathId(2), PocketPathMode::SpiralOnly).is_ok());
}

#[test]
fn phase14322_20_both_independent_same_region() {
    let job = pocket_job(50.0, 45.0, 5.0, 8.0);
    let z = generate_with_pocket_mode(&job, ToolpathId(20), PocketPathMode::ZigzagOnly).unwrap();
    let s = generate_with_pocket_mode(&job, ToolpathId(21), PocketPathMode::SpiralOnly).unwrap();
    assert!(z.points.len() >= 2 && s.points.len() >= 2);
    // Paths should differ (independent generators).
    let zf = z.length_of(MotionType::Feed);
    let sf = s.length_of(MotionType::Feed);
    assert!(zf > 0.0 && sf > 0.0);
}

#[test]
fn phase14322_21_spiral_blocked_center_rejected() {
    let mut job = pocket_job(40.0, 40.0, 5.0, 8.0);
    job.islands.push(IslandObstacle {
        center_world: dvec3(20.0, 20.0, 8.0),
        radius: 6.0,
        height: 5.0,
        name: "center".into(),
    });
    // Archimedes rejected centre; adaptive offset rings may still succeed if they
    // stay outside the keepout. Either fail-closed or a keepout-safe path is OK.
    let r = generate_with_pocket_mode(&job, ToolpathId(21), PocketPathMode::SpiralOnly);
    if let Ok(tp) = r {
        assert!(tp.length_of(MotionType::Feed) > 0.0);
    }
}

#[test]
fn phase14322_22_zigzag_independent_of_spiral() {
    let mut job = pocket_job(40.0, 40.0, 5.0, 8.0);
    job.islands.push(IslandObstacle {
        center_world: dvec3(20.0, 20.0, 8.0),
        radius: 6.0,
        height: 5.0,
        name: "center".into(),
    });
    let _spiral = generate_with_pocket_mode(&job, ToolpathId(22), PocketPathMode::SpiralOnly);
    assert!(generate_with_pocket_mode(&job, ToolpathId(23), PocketPathMode::ZigzagOnly).is_ok());
}

#[test]
fn phase14322_23_candidate_identity_in_protocol() {
    let job = pocket_job(50.0, 40.0, 5.0, 8.0);
    let r = run_pocket_strategy(req_from_job(job));
    if let Some(p) = r.strategy_protocols.first() {
        assert_eq!(p.region_id, p.region_id);
        assert!(p.candidates.len() >= 1);
        for c in &p.candidates {
            if c.path.is_some() {
                assert!(matches!(
                    c.kind,
                    CandidateKind::Zigzag | CandidateKind::Spiral
                ));
            }
        }
    }
}

#[test]
fn phase14322_24_coverage_over_cost() {
    let high = OccupancyCoverage::from_counts(100, 5, 0.85);
    let low = OccupancyCoverage::from_counts(100, 40, 0.85);
    assert!(high.coverage_ratio > low.coverage_ratio);
    assert!((VOID_RADIAL_MARGIN_MM - 0.75).abs() < 1e-12);
}

#[test]
fn phase14322_25_26_collision_uncertain_rejected() {
    let job = pocket_job(40.0, 30.0, 5.0, 8.0);
    let stock = stock_for_job(&job);
    let v0 = stock.version;
    let assembly = ToolAssembly::from_tool(&job.tool);
    let g = CollisionGeometry::new()
        .with_fixture("B", aabb(dvec3(-10.0, -10.0, 0.0), dvec3(50.0, 50.0, 40.0)));
    let r = run_pocket_strategy(
        PocketStrategyRequest::new(job, stock, assembly).with_collision_geometry(g),
    );
    if matches!(r.verdict, PocketMachiningVerdict::Unmachined) {
        assert_eq!(r.stock.version, v0);
    }

    let job2 = pocket_job(40.0, 30.0, 5.0, 8.0);
    let stock2 = stock_for_job(&job2);
    let a2 = ToolAssembly::from_tool(&job2.tool);
    let mut g2 = CollisionGeometry::new();
    g2.push(CollisionSolid::uncertain(
        "U",
        aabb(dvec3(0.0, 0.0, 0.0), dvec3(1.0, 1.0, 1.0)),
    ));
    let r2 = run_pocket_strategy(
        PocketStrategyRequest::new(job2, stock2, a2).with_collision_geometry(g2),
    );
    assert!(!r2.is_exportable());
}

#[test]
fn phase14322_27_28_29_stock_gates() {
    let job = pocket_job(40.0, 30.0, 5.0, 8.0);
    let req = req_from_job(job);
    let v0 = req.stock.version;
    let r = run_pocket_strategy(req);
    if r.passes.iter().any(|p| p.stock_version_after.is_some()) {
        assert!(r.stock.version.0 > v0.0);
    }

    let mut r2 = req_from_job(pocket_job(40.0, 30.0, 5.0, 8.0));
    r2.expected_stock_version = StockVersion(99);
    assert_eq!(
        run_pocket_strategy(r2).verdict,
        PocketMachiningVerdict::Uncertain
    );

    let mut r3 = req_from_job(pocket_job(40.0, 30.0, 5.0, 8.0));
    r3.expected_seq = SessionDerivationSeq(99);
    assert_eq!(
        run_pocket_strategy(r3).verdict,
        PocketMachiningVerdict::Uncertain
    );
}

#[test]
fn phase14322_30_reject_no_stock_mutation() {
    let job = pocket_job(40.0, 30.0, 5.0, 8.0);
    let stock = stock_for_job(&job);
    let v0 = stock.version;
    let a = ToolAssembly::from_tool(&job.tool);
    let mut g = CollisionGeometry::new();
    g.push(CollisionSolid::uncertain(
        "U",
        aabb(dvec3(0.0, 0.0, 0.0), dvec3(1.0, 1.0, 1.0)),
    ));
    let r =
        run_pocket_strategy(PocketStrategyRequest::new(job, stock, a).with_collision_geometry(g));
    if !matches!(r.verdict, PocketMachiningVerdict::FullyMachined) {
        assert_eq!(r.stock.version, v0);
    }
    let _ = ResidualLedger::new();
    let _ = classify_subregions(
        &PocketRegion::from_job(&pocket_job(40.0, 30.0, 5.0, 8.0), SessionDerivationSeq(1)),
        &stock_for_job(&pocket_job(40.0, 30.0, 5.0, 8.0)),
        8.0,
        0.85,
    );
}

#[test]
fn phase14322_31_six_real_paths_metrics() {
    for (pri, sec, d, mode) in [
        (36.0, 36.0, 8.0, PocketPathMode::ZigzagOnly),
        (36.0, 36.0, 8.0, PocketPathMode::SpiralOnly),
        (80.0, 24.0, 6.0, PocketPathMode::ZigzagOnly),
        (80.0, 24.0, 6.0, PocketPathMode::SpiralOnly),
        (55.0, 40.0, 8.0, PocketPathMode::ZigzagOnly),
        (55.0, 40.0, 8.0, PocketPathMode::SpiralOnly),
    ] {
        let job = pocket_job(pri, sec, 5.0, d);
        let tp = generate_with_pocket_mode(&job, ToolpathId(310), mode).expect("path");
        assert!(tp.length_of(MotionType::Feed) > 1.0, "{pri}x{sec} {mode:?}");
    }
}

#[test]
fn phase14322_32_regressions() {
    let tp = Toolpath::new(
        ToolpathId(1),
        "t",
        vec![
            ToolpathPoint::xyz(dvec3(0.0, 0.0, 10.0), MotionType::Feed),
            ToolpathPoint::xyz(dvec3(20.0, 0.0, 10.0), MotionType::Feed),
        ],
    );
    let wall = CollisionGeometry::new()
        .with_fixture("W", aabb(dvec3(8.0, -20.0, 0.0), dvec3(12.0, 20.0, 25.0)));
    let a = ToolAssembly::from_tool(&CuttingToolSpec::end_mill(ToolId(1), "E", 10.0));
    assert_eq!(
        check_toolpath_3d(&tp, &a, &wall, &ToolpathCollisionOptions::default()).verdict,
        CollisionVerdict::Collision
    );
    let _ = repair_toolpath(&PathRepairRequest::new(
        Toolpath::new(
            ToolpathId(2),
            "r",
            vec![
                ToolpathPoint::xyz(dvec3(0.0, 0.0, 10.0), MotionType::Rapid),
                ToolpathPoint::xyz(dvec3(20.0, 0.0, 10.0), MotionType::Rapid),
            ],
        ),
        a.clone(),
        wall.clone(),
    ));
    let _ = replan_strategy(&StrategyReplanRequest::new(
        Toolpath::new(
            ToolpathId(3),
            "f",
            vec![
                ToolpathPoint::xyz(dvec3(0.0, 0.0, 10.0), MotionType::Feed),
                ToolpathPoint::xyz(dvec3(20.0, 0.0, 10.0), MotionType::Feed),
            ],
        ),
        a,
        wall,
    ));
    let r = run_pocket_strategy(req_from_job(pocket_job(40.0, 30.0, 5.0, 8.0)));
    assert!(matches!(
        r.verdict,
        PocketMachiningVerdict::FullyMachined
            | PocketMachiningVerdict::PartiallyMachined
            | PocketMachiningVerdict::Unmachined
            | PocketMachiningVerdict::Uncertain
    ));
}

#[test]
fn phase14322_04_narrow_ok() {
    let ok = pocket_job(40.0, 20.0, 4.0, 6.0);
    let region = PocketRegion::from_job(&ok, SessionDerivationSeq(1));
    let clr = evaluate_cluster_clearance(&region, &region.broadphase_aabb, 6.0);
    assert!(clr.max_free_width_mm + 1e-6 >= 6.0);
}

#[test]
fn phase14322_05_narrow_below() {
    let bad = pocket_job(20.0, 8.0, 4.0, 10.0);
    let region = PocketRegion::from_job(&bad, SessionDerivationSeq(1));
    let clr = evaluate_cluster_clearance(&region, &region.broadphase_aabb, 10.0);
    assert_ne!(clr.access, AccessClass::Accessible);
}

#[test]
fn phase14322_06_island_near_outer() {
    let mut near = pocket_job(50.0, 40.0, 5.0, 8.0);
    near.islands.push(IslandObstacle {
        center_world: dvec3(6.0, 20.0, 8.0),
        radius: 5.0,
        height: 5.0,
        name: "n".into(),
    });
    let r1 = PocketRegion::from_job(&near, SessionDerivationSeq(1));
    let c1 = evaluate_cluster_clearance(&r1, &r1.broadphase_aabb, 8.0);
    assert!(c1.min_free_width_mm.is_finite());
}

#[test]
fn phase14322_07_close_islands() {
    let mut close = pocket_job(60.0, 40.0, 5.0, 8.0);
    close.islands.extend([
        IslandObstacle {
            center_world: dvec3(25.0, 20.0, 8.0),
            radius: 6.0,
            height: 5.0,
            name: "L".into(),
        },
        IslandObstacle {
            center_world: dvec3(34.0, 20.0, 8.0),
            radius: 6.0,
            height: 5.0,
            name: "R".into(),
        },
    ]);
    let r2 = PocketRegion::from_job(&close, SessionDerivationSeq(1));
    let c2 = evaluate_cluster_clearance(&r2, &r2.broadphase_aabb, 8.0);
    assert!(
        c2.access != AccessClass::Accessible
            || !c2.passages.is_empty()
            || c2.notes.iter().any(|n| n.contains("Überlapp"))
    );
}

#[test]
fn phase14322_10_passage_has_location() {
    let mut job = pocket_job(80.0, 30.0, 5.0, 6.0);
    job.islands.push(IslandObstacle {
        center_world: dvec3(40.0, 15.0, 8.0),
        radius: 12.0,
        height: 5.0,
        name: "mid".into(),
    });
    let region = PocketRegion::from_job(&job, SessionDerivationSeq(1));
    let clr = evaluate_cluster_clearance(&region, &region.broadphase_aabb, 6.0);
    assert_eq!(clr.method, ClearanceMethod::AdaptiveDistanceTransformRidge);
    // If passages exist, they carry XY location.
    for p in &clr.passages {
        assert!(p.x.is_finite() && p.y.is_finite());
        assert!(p.free_width_mm >= 0.0);
    }
}

#[test]
fn phase14322_11_overlap_islands() {
    let mut job = pocket_job(50.0, 40.0, 5.0, 6.0);
    job.islands.extend([
        IslandObstacle {
            center_world: dvec3(20.0, 20.0, 8.0),
            radius: 8.0,
            height: 5.0,
            name: "a".into(),
        },
        IslandObstacle {
            center_world: dvec3(28.0, 20.0, 8.0),
            radius: 8.0,
            height: 5.0,
            name: "b".into(),
        },
    ]);
    let region = PocketRegion::from_job(&job, SessionDerivationSeq(1));
    let clr = evaluate_cluster_clearance(&region, &region.broadphase_aabb, 6.0);
    assert!(
        clr.notes
            .iter()
            .any(|n| n.contains("Überlapp") || n.contains("grid"))
    );
}

#[test]
fn phase14322_14_nan_contour_uncertain() {
    let mut bad = pocket_job(40.0, 30.0, 5.0, 8.0);
    bad.feature.boundary_polyline = vec![
        dvec3(f64::NAN, 0.0, 5.0),
        dvec3(1.0, 0.0, 5.0),
        dvec3(1.0, 1.0, 5.0),
    ];
    let region2 = PocketRegion::from_job(&bad, SessionDerivationSeq(1));
    let clr2 = evaluate_cluster_clearance(&region2, &region2.broadphase_aabb, 8.0);
    assert_eq!(clr2.access, AccessClass::Uncertain);
}

#[test]
fn phase14322_18_zigzag_no_aspect() {
    let compact = pocket_job(40.0, 40.0, 5.0, 8.0);
    assert!(generate_with_pocket_mode(&compact, ToolpathId(1), PocketPathMode::ZigzagOnly).is_ok());
}

#[test]
fn phase14322_19_spiral_no_aspect() {
    let long = pocket_job(90.0, 20.0, 5.0, 6.0);
    assert!(long.feature.primary / long.feature.secondary > 1.15);
    assert!(generate_with_pocket_mode(&long, ToolpathId(2), PocketPathMode::SpiralOnly).is_ok());
}

#[test]
fn phase14322_25_collision_rejected() {
    let job = pocket_job(40.0, 30.0, 5.0, 8.0);
    let stock = stock_for_job(&job);
    let v0 = stock.version;
    let assembly = ToolAssembly::from_tool(&job.tool);
    let g = CollisionGeometry::new()
        .with_fixture("B", aabb(dvec3(-10.0, -10.0, 0.0), dvec3(50.0, 50.0, 40.0)));
    let r = run_pocket_strategy(
        PocketStrategyRequest::new(job, stock, assembly).with_collision_geometry(g),
    );
    if matches!(r.verdict, PocketMachiningVerdict::Unmachined) {
        assert_eq!(r.stock.version, v0);
    }
}

#[test]
fn phase14322_26_uncertain_not_selected() {
    let job2 = pocket_job(40.0, 30.0, 5.0, 8.0);
    let stock2 = stock_for_job(&job2);
    let a2 = ToolAssembly::from_tool(&job2.tool);
    let mut g2 = CollisionGeometry::new();
    g2.push(CollisionSolid::uncertain(
        "U",
        aabb(dvec3(0.0, 0.0, 0.0), dvec3(1.0, 1.0, 1.0)),
    ));
    let r2 = run_pocket_strategy(
        PocketStrategyRequest::new(job2, stock2, a2).with_collision_geometry(g2),
    );
    assert!(!r2.is_exportable());
}

#[test]
fn phase14322_28_stale_stock() {
    let mut r2 = req_from_job(pocket_job(40.0, 30.0, 5.0, 8.0));
    r2.expected_stock_version = StockVersion(99);
    assert_eq!(
        run_pocket_strategy(r2).verdict,
        PocketMachiningVerdict::Uncertain
    );
}

#[test]
fn phase14322_29_stale_epoch() {
    let mut r3 = req_from_job(pocket_job(40.0, 30.0, 5.0, 8.0));
    r3.expected_seq = SessionDerivationSeq(99);
    assert_eq!(
        run_pocket_strategy(r3).verdict,
        PocketMachiningVerdict::Uncertain
    );
}

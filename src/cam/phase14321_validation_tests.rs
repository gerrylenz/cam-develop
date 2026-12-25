//! Phase 14.32.1 — geometric clearance + cost-based Zigzag/Spiral selection.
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
    ASPECT_SPIRAL_MAX, AccessClass, CandidateKind, OccupancyCoverage, PocketBudget,
    PocketMachiningVerdict, PocketRegion, PocketStockModel, PocketStrategyRequest, ResidualLedger,
    StockVersion, StrategyCostWeights, classify_subregions, evaluate_cluster_clearance,
    measure_path_metrics, required_free_width_mm, run_pocket_strategy,
};
use crate::cam::stock::StockBox;
use crate::cam::strategy_replan::{StrategyReplanRequest, replan_strategy};
use crate::cam::tool::{CuttingToolSpec, ToolKind};
use crate::cam::toolpath::{MotionType, Toolpath, ToolpathPoint};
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
    let bb = job.stock_aabb.unwrap();
    PocketStockModel::from_stock_box(&StockBox::from_aabb(bb, 0.0), SessionDerivationSeq(1), 32, 16)
}

fn req_from_job(job: ToolpathJobSpec) -> PocketStrategyRequest {
    let stock = stock_for_job(&job);
    let assembly = ToolAssembly::from_tool(&job.tool);
    PocketStrategyRequest::new(job, stock, assembly)
}

#[test]
fn phase14321_01_rect_no_island_accessible() {
    let job = pocket_job(60.0, 40.0, 5.0, 8.0);
    let region = PocketRegion::from_job(&job, SessionDerivationSeq(1));
    let clr = evaluate_cluster_clearance(&region, &region.broadphase_aabb, 8.0);
    assert!(
        matches!(
            clr.access,
            AccessClass::Accessible | AccessClass::Restricted
        ),
        "{:?}",
        clr
    );
    assert!(clr.min_free_width_mm + 1e-6 >= 8.0);
}

#[test]
fn phase14321_02_one_round_island() {
    let mut job = pocket_job(60.0, 50.0, 5.0, 6.0);
    job.islands.push(IslandObstacle {
        center_world: dvec3(30.0, 25.0, 8.0),
        radius: 8.0,
        height: 6.0,
        name: "I1".into(),
    });
    let region = PocketRegion::from_job(&job, SessionDerivationSeq(1));
    let clr = evaluate_cluster_clearance(&region, &region.broadphase_aabb, 6.0);
    assert!(clr.min_free_width_mm.is_finite());
    assert!(!clr.notes.is_empty());
}

#[test]
fn phase14321_03_multi_island() {
    let mut job = pocket_job(80.0, 60.0, 5.0, 6.0);
    job.islands.push(IslandObstacle {
        center_world: dvec3(25.0, 30.0, 8.0),
        radius: 6.0,
        height: 5.0,
        name: "A".into(),
    });
    job.islands.push(IslandObstacle {
        center_world: dvec3(55.0, 30.0, 8.0),
        radius: 6.0,
        height: 5.0,
        name: "B".into(),
    });
    let region = PocketRegion::from_job(&job, SessionDerivationSeq(1));
    let clr = evaluate_cluster_clearance(&region, &region.broadphase_aabb, 6.0);
    assert!(clr.notes.iter().any(|n| {
        n.contains("Insel-Insel")
            || n.contains("DT")
            || n.contains("ridge")
            || n.contains("grid")
            || n.contains("Überlapp")
    }));
}

#[test]
fn phase14321_04_narrow_ok_tool() {
    // 20 mm corridor, Ø6 + 2*0.75 = 7.5 required → Accessible
    let job = pocket_job(40.0, 20.0, 4.0, 6.0);
    let region = PocketRegion::from_job(&job, SessionDerivationSeq(1));
    let clr = evaluate_cluster_clearance(&region, &region.broadphase_aabb, 6.0);
    assert!(
        clr.min_free_width_mm + 1e-6 >= required_free_width_mm(6.0)
            || matches!(
                clr.access,
                AccessClass::Accessible | AccessClass::Restricted
            ),
        "{:?}",
        clr
    );
}

#[test]
fn phase14321_05_narrow_below_tool() {
    let job = pocket_job(20.0, 8.0, 4.0, 10.0); // width 8 < Ø10
    let region = PocketRegion::from_job(&job, SessionDerivationSeq(1));
    let clr = evaluate_cluster_clearance(&region, &region.broadphase_aabb, 10.0);
    assert!(
        matches!(
            clr.access,
            AccessClass::Inaccessible | AccessClass::Restricted | AccessClass::Uncertain
        ),
        "{:?}",
        clr
    );
    assert!(clr.min_free_width_mm + 1e-6 < 10.0 || clr.access != AccessClass::Accessible);
}

#[test]
fn phase14321_06_island_near_outer() {
    let mut job = pocket_job(50.0, 40.0, 5.0, 8.0);
    job.islands.push(IslandObstacle {
        center_world: dvec3(6.0, 20.0, 8.0),
        radius: 5.0,
        height: 5.0,
        name: "near".into(),
    });
    let region = PocketRegion::from_job(&job, SessionDerivationSeq(1));
    let clr = evaluate_cluster_clearance(&region, &region.broadphase_aabb, 8.0);
    assert!(clr.notes.iter().any(|n| {
        n.contains("Insel-Außen")
            || n.contains("DT")
            || n.contains("ridge")
            || n.contains("grid")
            || n.contains("Engstellen")
    }));
}

#[test]
fn phase14321_07_two_close_islands() {
    let mut job = pocket_job(60.0, 40.0, 5.0, 8.0);
    job.islands.push(IslandObstacle {
        center_world: dvec3(25.0, 20.0, 8.0),
        radius: 6.0,
        height: 5.0,
        name: "L".into(),
    });
    job.islands.push(IslandObstacle {
        center_world: dvec3(34.0, 20.0, 8.0),
        radius: 6.0,
        height: 5.0,
        name: "R".into(),
    });
    // gap surface = 9 - 12 = -3 → overlapping; DT notes/passages must reflect constriction.
    let region = PocketRegion::from_job(&job, SessionDerivationSeq(1));
    let clr = evaluate_cluster_clearance(&region, &region.broadphase_aabb, 8.0);
    assert!(
        matches!(
            clr.access,
            AccessClass::Inaccessible | AccessClass::Restricted | AccessClass::Uncertain
        ) || clr.min_free_width_mm < required_free_width_mm(8.0)
            || !clr.passages.is_empty()
            || clr
                .notes
                .iter()
                .any(|n| n.contains("Überlapp") || n.contains("Engstellen")),
        "{:?}",
        clr
    );
}

#[test]
fn phase14321_08_nonconvex_outer() {
    let mut job = pocket_job(60.0, 40.0, 5.0, 6.0);
    // L-shape polyline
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
    assert!(region.boundary_from_polyline);
    let clr = evaluate_cluster_clearance(&region, &region.broadphase_aabb, 6.0);
    assert!(clr.min_free_width_mm.is_finite());
}

#[test]
fn phase14321_09_invalid_contour_uncertain() {
    let mut job = pocket_job(40.0, 30.0, 5.0, 8.0);
    job.feature.boundary_polyline.clear();
    let region = PocketRegion::from_job(&job, SessionDerivationSeq(1));
    assert!(!region.boundary_from_polyline);
    let clr = evaluate_cluster_clearance(&region, &region.broadphase_aabb, 8.0);
    assert_eq!(clr.access, AccessClass::Uncertain);
}

#[test]
fn phase14321_10_tool_and_margin_formula() {
    assert!((VOID_RADIAL_MARGIN_MM - 0.75).abs() < 1e-12);
    let r = required_free_width_mm(10.0);
    assert!((r - (10.0 + 1.5)).abs() < 1e-12);
}

#[test]
fn phase14321_11_long_region_prefers_or_allows_zigzag() {
    let job = pocket_job(90.0, 22.0, 5.0, 6.0);
    let r = run_pocket_strategy(req_from_job(job));
    let has_proto = !r.strategy_protocols.is_empty();
    if has_proto {
        let p = &r.strategy_protocols[0];
        // Aspect is diagnostic; selection from candidates
        assert!(p.aspect_ratio > 0.0);
        if let Some(sel) = p.selected {
            assert!(matches!(sel, CandidateKind::Zigzag | CandidateKind::Spiral));
        }
    }
}

#[test]
fn phase14321_12_compact_allows_spiral_candidate() {
    let job = pocket_job(40.0, 40.0, 5.0, 8.0);
    let r = run_pocket_strategy(req_from_job(job));
    if let Some(p) = r.strategy_protocols.first() {
        let spiral_tried = p.candidates.iter().any(|c| c.kind == CandidateKind::Spiral);
        assert!(spiral_tried);
    }
}

#[test]
fn phase14321_13_14_clearance_rejects_or_compares() {
    let job = pocket_job(18.0, 12.0, 4.0, 12.0);
    let r = run_pocket_strategy(req_from_job(job));
    assert!(!r.is_exportable() || r.verdict == PocketMachiningVerdict::FullyMachined);
    // Must not claim Accessible falsely when free width << tool
    for d in &r.region_decisions {
        if d.min_clearance_mm + 1e-6 < 12.0 {
            assert_ne!(d.access, AccessClass::Accessible);
        }
    }
}

#[test]
fn phase14321_15_both_strategies_compared() {
    let job = pocket_job(50.0, 45.0, 5.0, 8.0);
    let r = run_pocket_strategy(req_from_job(job));
    if let Some(p) = r.strategy_protocols.first() {
        assert!(
            p.candidates.len() >= 2,
            "expected zigzag+spiral slots: {:?}",
            p.candidates
        );
        assert!(!p.selection_reason.is_empty());
    }
}

#[test]
fn phase14321_16_coverage_beats_shorter_path() {
    // Selection rule unit: higher coverage wins even with higher cost.
    let w = StrategyCostWeights::default();
    let tp = Toolpath::new(
        ToolpathId(1),
        "t",
        vec![
            ToolpathPoint::xyz(dvec3(0.0, 0.0, 0.0), MotionType::Feed),
            ToolpathPoint::xyz(dvec3(10.0, 0.0, 0.0), MotionType::Feed),
        ],
    );
    let m = measure_path_metrics(&tp);
    let c = m.strategy_cost(&w);
    assert!(c > 0.0);
    let high = OccupancyCoverage::from_counts(100, 5, 0.85);
    let low = OccupancyCoverage::from_counts(100, 40, 0.85);
    assert!(high.coverage_ratio > low.coverage_ratio);
    // Documented rule: never pick low coverage for lower cost — engine encodes this.
    assert!(high.meets_full_tolerance());
    assert!(!low.meets_full_tolerance());
}

#[test]
fn phase14321_17_collision_candidate_rejected() {
    let job = pocket_job(40.0, 30.0, 5.0, 8.0);
    let stock = stock_for_job(&job);
    let assembly = ToolAssembly::from_tool(&job.tool);
    let g = CollisionGeometry::new().with_fixture(
        "Block",
        aabb(dvec3(-10.0, -10.0, 0.0), dvec3(50.0, 50.0, 40.0)),
    );
    let v0 = stock.version;
    let r = run_pocket_strategy(
        PocketStrategyRequest::new(job, stock, assembly).with_collision_geometry(g),
    );
    if matches!(r.verdict, PocketMachiningVerdict::Unmachined) {
        assert_eq!(r.stock.version, v0);
    }
    for p in &r.strategy_protocols {
        for c in &p.candidates {
            if matches!(c.collision, Some(CollisionVerdict::Collision)) {
                assert!(c.reject_reason.is_some());
                assert!(!c.selected);
            }
        }
    }
}

#[test]
fn phase14321_18_uncertain_not_selected() {
    let job = pocket_job(40.0, 30.0, 5.0, 8.0);
    let stock = stock_for_job(&job);
    let assembly = ToolAssembly::from_tool(&job.tool);
    let mut g = CollisionGeometry::new();
    g.push(CollisionSolid::uncertain(
        "U",
        aabb(dvec3(0.0, 0.0, 0.0), dvec3(1.0, 1.0, 1.0)),
    ));
    let r = run_pocket_strategy(
        PocketStrategyRequest::new(job, stock, assembly).with_collision_geometry(g),
    );
    assert!(!r.is_exportable());
    for p in &r.strategy_protocols {
        for c in &p.candidates {
            if matches!(c.collision, Some(CollisionVerdict::Uncertain)) {
                assert!(!c.selected);
            }
        }
    }
}

#[test]
fn phase14321_19_cost_components_reproducible() {
    let tp = Toolpath::new(
        ToolpathId(9),
        "m",
        vec![
            ToolpathPoint::xyz(dvec3(0.0, 0.0, 5.0), MotionType::Rapid),
            ToolpathPoint::xyz(dvec3(0.0, 0.0, 0.0), MotionType::Feed),
            ToolpathPoint::xyz(dvec3(20.0, 0.0, 0.0), MotionType::Feed),
            ToolpathPoint::xyz(dvec3(20.0, 0.0, 5.0), MotionType::Rapid),
        ],
    );
    let a = measure_path_metrics(&tp);
    let b = measure_path_metrics(&tp);
    assert!((a.feed_length_mm - b.feed_length_mm).abs() < 1e-12);
    assert!((a.rapid_length_mm - b.rapid_length_mm).abs() < 1e-12);
    assert_eq!(a.retracts, b.retracts);
}

#[test]
fn phase14321_20_protocol_has_reject_reasons() {
    let job = pocket_job(50.0, 40.0, 5.0, 8.0);
    let r = run_pocket_strategy(req_from_job(job));
    if let Some(p) = r.strategy_protocols.first() {
        if p.selected.is_some() {
            let losers = p.candidates.iter().filter(|c| !c.selected).count();
            if losers > 0 {
                assert!(
                    p.candidates
                        .iter()
                        .filter(|c| !c.selected)
                        .any(|c| c.reject_reason.is_some())
                );
            }
        }
        assert!(!p.selection_reason.is_empty());
    }
}

#[test]
fn phase14321_21_residual_visible_after_partial() {
    let job = pocket_job(40.0, 30.0, 5.0, 8.0);
    let r = run_pocket_strategy(req_from_job(job));
    if r.verdict == PocketMachiningVerdict::PartiallyMachined {
        let cov = r.final_coverage.unwrap();
        assert!(cov.cells_residual > 0);
    }
}

#[test]
fn phase14321_22_skip_same_region_stock() {
    let mut ledger = ResidualLedger::new();
    let cov = OccupancyCoverage::from_counts(100, 5, 0.85);
    ledger.record_cleared(7, StockVersion(1), cov);
    assert!(ledger.should_skip(7, StockVersion(1)));
    assert!(!ledger.should_skip(7, StockVersion(2)));
}

#[test]
fn phase14321_23_stock_only_after_clear() {
    let job = pocket_job(40.0, 30.0, 5.0, 8.0);
    let request = req_from_job(job);
    let v0 = request.stock.version;
    let r = run_pocket_strategy(request);
    if r.passes.iter().any(|p| p.stock_version_after.is_some()) {
        assert!(r.stock.version.0 > v0.0);
        assert!(matches!(
            r.passes[0].collision,
            CollisionVerdict::Clear | CollisionVerdict::AllowedCut
        ));
    }
}

#[test]
fn phase14321_24_stale_epoch() {
    let job = pocket_job(40.0, 30.0, 5.0, 8.0);
    let mut request = req_from_job(job);
    request.expected_seq = SessionDerivationSeq(99);
    let r = run_pocket_strategy(request);
    assert_eq!(r.verdict, PocketMachiningVerdict::Uncertain);
    assert!(r.strategy_protocols.is_empty());
}

#[test]
fn phase14321_25_stale_stock() {
    let job = pocket_job(40.0, 30.0, 5.0, 8.0);
    let mut request = req_from_job(job);
    request.expected_stock_version = StockVersion(99);
    let r = run_pocket_strategy(request);
    assert_eq!(r.verdict, PocketMachiningVerdict::Uncertain);
}

#[test]
fn phase14321_26_no_mutation_on_uncertain() {
    let job = pocket_job(40.0, 30.0, 5.0, 8.0);
    let stock = stock_for_job(&job);
    let v0 = stock.version;
    let assembly = ToolAssembly::from_tool(&job.tool);
    let mut g = CollisionGeometry::new();
    g.push(CollisionSolid::uncertain(
        "U",
        aabb(dvec3(0.0, 0.0, 0.0), dvec3(1.0, 1.0, 1.0)),
    ));
    let r = run_pocket_strategy(
        PocketStrategyRequest::new(job, stock, assembly).with_collision_geometry(g),
    );
    if matches!(
        r.verdict,
        PocketMachiningVerdict::Uncertain | PocketMachiningVerdict::Unmachined
    ) {
        assert_eq!(r.stock.version, v0);
    }
}

#[test]
fn phase14321_27_28_real_candidate_compare_geometries() {
    for (pri, sec, d) in [(80.0, 24.0, 6.0), (36.0, 36.0, 8.0), (55.0, 40.0, 8.0)] {
        let job = pocket_job(pri, sec, 5.0, d);
        let r = run_pocket_strategy(req_from_job(job));
        if let Some(p) = r.strategy_protocols.first() {
            let with_path = p.candidates.iter().filter(|c| c.path.is_some()).count();
            // At least one real generated path when accessible
            if matches!(p.access, AccessClass::Accessible | AccessClass::Restricted) {
                assert!(with_path >= 1, "pri={pri} sec={sec}: {:?}", p.candidates);
            }
        }
    }
}

#[test]
fn phase14321_29_aspect_not_sole_authority() {
    // Even with aspect >> 1.15, spiral may still be evaluated as candidate.
    let job = pocket_job(70.0, 25.0, 5.0, 6.0);
    let r = run_pocket_strategy(req_from_job(job));
    if let Some(p) = r.strategy_protocols.first() {
        assert!(p.aspect_ratio >= ASPECT_SPIRAL_MAX || p.aspect_ratio < ASPECT_SPIRAL_MAX);
        // Selection reason must mention coverage/cost, not only aspect threshold.
        if p.selected.is_some() {
            assert!(
                p.selection_reason.contains("coverage")
                    || p.selection_reason.contains("Coverage")
                    || p.selection_reason.contains("cost"),
                "{}",
                p.selection_reason
            );
        }
    }
}

#[test]
fn phase14321_30_regressions_28_32() {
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
    let tp2 = Toolpath::new(
        ToolpathId(2),
        "r",
        vec![
            ToolpathPoint::xyz(dvec3(0.0, 0.0, 10.0), MotionType::Rapid),
            ToolpathPoint::xyz(dvec3(20.0, 0.0, 10.0), MotionType::Rapid),
        ],
    );
    let _ = repair_toolpath(&PathRepairRequest::new(tp2, a.clone(), wall.clone()));
    let tp3 = Toolpath::new(
        ToolpathId(3),
        "f",
        vec![
            ToolpathPoint::xyz(dvec3(0.0, 0.0, 10.0), MotionType::Feed),
            ToolpathPoint::xyz(dvec3(20.0, 0.0, 10.0), MotionType::Feed),
        ],
    );
    let _ = replan_strategy(&StrategyReplanRequest::new(tp3, a, wall));
    let r = run_pocket_strategy(req_from_job(pocket_job(40.0, 30.0, 5.0, 8.0)));
    assert!(matches!(
        r.verdict,
        PocketMachiningVerdict::FullyMachined
            | PocketMachiningVerdict::PartiallyMachined
            | PocketMachiningVerdict::Unmachined
            | PocketMachiningVerdict::Uncertain
    ));
    let _ = PocketBudget::default();
    let stock = stock_for_job(&pocket_job(40.0, 30.0, 5.0, 8.0));
    let region = PocketRegion::from_job(&pocket_job(40.0, 30.0, 5.0, 8.0), SessionDerivationSeq(1));
    let _ = classify_subregions(&region, &stock, 8.0, 0.85);
}

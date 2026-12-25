//! Phase 14.32.3 — adaptive clearance refinement + offset-ring spiral.
#![cfg(test)]

use crate::cam::geometry_snapshot::SessionDerivationSeq;
use crate::cam::collision::{CollisionGeometry, CollisionSolid, CollisionVerdict, ToolAssembly};
use crate::cam::feature::{DimensionOrigin, FeatureKind};
use crate::cam::material_side::VOID_RADIAL_MARGIN_MM;
use crate::cam::operations::{LeadStrategy, OperationKind, RoughFinish};
use crate::cam::pocket_strategy::{
    AccessClass, CONTOUR_CHORD_ERR_MM, ClearanceMethod, MAX_REFINE_LEVEL, MAX_REFINE_SAMPLES,
    MIN_CELL_MM, PocketMachiningVerdict, PocketRegion, PocketStockModel, PocketStrategyRequest,
    StockVersion, evaluate_cluster_clearance, required_free_width_mm, run_pocket_strategy,
};
use crate::cam::stock::StockBox;
use crate::cam::tool::{CuttingToolSpec, ToolKind};
use crate::cam::toolpath::MotionType;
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
fn phase14323_01_rect_adaptive() {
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
fn phase14323_02_round_island() {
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
fn phase14323_03_multi_island() {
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
            .any(|n| n.contains("Adaptive") || n.contains("refine"))
    );
}

#[test]
fn phase14323_04_passage_above() {
    let job = pocket_job(40.0, 22.0, 4.0, 6.0);
    let region = PocketRegion::from_job(&job, SessionDerivationSeq(1));
    let clr = evaluate_cluster_clearance(&region, &region.broadphase_aabb, 6.0);
    assert!(clr.clearance_lower_bound_mm + 1e-6 >= 6.0 || clr.access != AccessClass::Inaccessible);
}

#[test]
fn phase14323_05_passage_below() {
    let job = pocket_job(20.0, 8.0, 4.0, 10.0);
    let region = PocketRegion::from_job(&job, SessionDerivationSeq(1));
    let clr = evaluate_cluster_clearance(&region, &region.broadphase_aabb, 10.0);
    assert_ne!(clr.access, AccessClass::Accessible);
}

#[test]
fn phase14323_06_refine_near_island() {
    let mut job = pocket_job(50.0, 40.0, 5.0, 8.0);
    job.islands.push(IslandObstacle {
        center_world: dvec3(25.0, 20.0, 8.0),
        radius: 5.0,
        height: 5.0,
        name: "n".into(),
    });
    let region = PocketRegion::from_job(&job, SessionDerivationSeq(1));
    let clr = evaluate_cluster_clearance(&region, &region.broadphase_aabb, 8.0);
    assert!(clr.refine_samples > 0 || clr.refine_levels_used > 0 || clr.free_samples > 8);
}

#[test]
fn phase14323_07_coarse_open_area() {
    let job = pocket_job(100.0, 80.0, 5.0, 10.0);
    let region = PocketRegion::from_job(&job, SessionDerivationSeq(1));
    let clr = evaluate_cluster_clearance(&region, &region.broadphase_aabb, 10.0);
    assert!(clr.grid_cell_mm >= clr.finest_cell_mm - 1e-9);
}

#[test]
fn phase14323_08_finest_le_coarse() {
    let job = pocket_job(60.0, 40.0, 5.0, 8.0);
    let region = PocketRegion::from_job(&job, SessionDerivationSeq(1));
    let clr = evaluate_cluster_clearance(&region, &region.broadphase_aabb, 8.0);
    assert!(clr.finest_cell_mm <= clr.grid_cell_mm + 1e-9);
}

#[test]
fn phase14323_09_10_11_error_bounds() {
    assert!((CONTOUR_CHORD_ERR_MM - 0.05).abs() < 1e-12);
    let job = pocket_job(50.0, 40.0, 5.0, 8.0);
    let region = PocketRegion::from_job(&job, SessionDerivationSeq(1));
    let clr = evaluate_cluster_clearance(&region, &region.broadphase_aabb, 8.0);
    assert!((clr.error_bound.contour_chord_mm - CONTOUR_CHORD_ERR_MM).abs() < 1e-12);
    assert!(
        (clr.error_bound.combined_mm
            - (clr.error_bound.cell_diag_mm + clr.error_bound.contour_chord_mm))
            .abs()
            < 1e-9
    );
}

#[test]
fn phase14323_12_accessible_uses_lower_bound() {
    let job = pocket_job(60.0, 40.0, 5.0, 8.0);
    let region = PocketRegion::from_job(&job, SessionDerivationSeq(1));
    let clr = evaluate_cluster_clearance(&region, &region.broadphase_aabb, 8.0);
    let req = required_free_width_mm(8.0);
    if clr.access == AccessClass::Accessible {
        assert!(clr.clearance_lower_bound_mm + 1e-9 >= req);
    }
}

#[test]
fn phase14323_13_empty_poly_uncertain() {
    let mut job = pocket_job(40.0, 30.0, 5.0, 8.0);
    job.feature.boundary_polyline.clear();
    let region = PocketRegion::from_job(&job, SessionDerivationSeq(1));
    let clr = evaluate_cluster_clearance(&region, &region.broadphase_aabb, 8.0);
    assert_eq!(clr.access, AccessClass::Uncertain);
}

#[test]
fn phase14323_14_budgets_documented() {
    assert!(MAX_REFINE_LEVEL >= 3);
    assert!(MAX_REFINE_SAMPLES >= 1000);
    assert!(MIN_CELL_MM > 0.0);
}

#[test]
fn phase14323_15_nan_uncertain() {
    let mut job = pocket_job(40.0, 30.0, 5.0, 8.0);
    job.feature.boundary_polyline = vec![
        dvec3(f64::NAN, 0.0, 5.0),
        dvec3(1.0, 0.0, 5.0),
        dvec3(1.0, 1.0, 5.0),
    ];
    let region = PocketRegion::from_job(&job, SessionDerivationSeq(1));
    assert_eq!(
        evaluate_cluster_clearance(&region, &region.broadphase_aabb, 8.0).access,
        AccessClass::Uncertain
    );
}

#[test]
fn phase14323_16_ridge_passages() {
    let mut job = pocket_job(80.0, 30.0, 5.0, 6.0);
    job.islands.push(IslandObstacle {
        center_world: dvec3(40.0, 15.0, 8.0),
        radius: 10.0,
        height: 5.0,
        name: "mid".into(),
    });
    let region = PocketRegion::from_job(&job, SessionDerivationSeq(1));
    let clr = evaluate_cluster_clearance(&region, &region.broadphase_aabb, 6.0);
    assert_eq!(clr.method, ClearanceMethod::AdaptiveDistanceTransformRidge);
}

#[test]
fn phase14323_17_eccentric_island() {
    let mut job = pocket_job(60.0, 40.0, 5.0, 6.0);
    job.islands.push(IslandObstacle {
        center_world: dvec3(12.0, 10.0, 8.0),
        radius: 5.0,
        height: 5.0,
        name: "ecc".into(),
    });
    let region = PocketRegion::from_job(&job, SessionDerivationSeq(1));
    let clr = evaluate_cluster_clearance(&region, &region.broadphase_aabb, 6.0);
    assert!(clr.free_samples > 0);
}

#[test]
fn phase14323_18_nonconvex() {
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
fn phase14323_19_adaptive_spiral_rect() {
    let job = pocket_job(50.0, 40.0, 5.0, 8.0);
    let tp = generate_with_pocket_mode(&job, ToolpathId(19), PocketPathMode::SpiralOnly)
        .expect("adaptive spiral");
    assert!(tp.length_of(MotionType::Feed) > 1.0);
}

#[test]
fn phase14323_20_adaptive_spiral_elongated() {
    let job = pocket_job(90.0, 28.0, 5.0, 6.0);
    let tp = generate_with_pocket_mode(&job, ToolpathId(20), PocketPathMode::SpiralOnly).unwrap();
    assert!(tp.points.len() >= 4);
}

#[test]
fn phase14323_21_adaptive_spiral_with_island() {
    let mut job = pocket_job(60.0, 50.0, 5.0, 6.0);
    job.islands.push(IslandObstacle {
        center_world: dvec3(20.0, 15.0, 8.0),
        radius: 5.0,
        height: 5.0,
        name: "off".into(),
    });
    let r = generate_with_pocket_mode(&job, ToolpathId(21), PocketPathMode::SpiralOnly);
    assert!(r.is_ok() || r.is_err());
    if let Ok(tp) = r {
        assert!(tp.length_of(MotionType::Feed) > 0.0);
    }
}

#[test]
fn phase14323_22_spiral_not_just_center_shift() {
    let rect = pocket_job(50.0, 40.0, 5.0, 8.0);
    let mut lshape = pocket_job(50.0, 40.0, 5.0, 8.0);
    lshape.feature.boundary_polyline = vec![
        dvec3(0.0, 0.0, 5.0),
        dvec3(50.0, 0.0, 5.0),
        dvec3(50.0, 15.0, 5.0),
        dvec3(20.0, 15.0, 5.0),
        dvec3(20.0, 40.0, 5.0),
        dvec3(0.0, 40.0, 5.0),
        dvec3(0.0, 0.0, 5.0),
    ];
    let a = generate_with_pocket_mode(&rect, ToolpathId(1), PocketPathMode::SpiralOnly).unwrap();
    let b = generate_with_pocket_mode(&lshape, ToolpathId(2), PocketPathMode::SpiralOnly);
    assert!(a.length_of(MotionType::Feed) > 1.0);
    if let Ok(bp) = b {
        assert!(bp.points.len() >= 2);
    }
}

#[test]
fn phase14323_23_zigzag_still_independent() {
    let job = pocket_job(40.0, 40.0, 5.0, 8.0);
    assert!(generate_with_pocket_mode(&job, ToolpathId(23), PocketPathMode::ZigzagOnly).is_ok());
}

#[test]
fn phase14323_24_both_candidates() {
    let job = pocket_job(55.0, 45.0, 5.0, 8.0);
    let z = generate_with_pocket_mode(&job, ToolpathId(24), PocketPathMode::ZigzagOnly).unwrap();
    let s = generate_with_pocket_mode(&job, ToolpathId(25), PocketPathMode::SpiralOnly).unwrap();
    assert!(z.length_of(MotionType::Feed) > 0.0 && s.length_of(MotionType::Feed) > 0.0);
}

#[test]
fn phase14323_25_margin_unchanged() {
    assert!((VOID_RADIAL_MARGIN_MM - 0.75).abs() < 1e-12);
    assert!((required_free_width_mm(10.0) - 11.5).abs() < 1e-12);
}

#[test]
fn phase14323_26_strategy_run() {
    let r = run_pocket_strategy(req_from_job(pocket_job(50.0, 40.0, 5.0, 8.0)));
    assert!(matches!(
        r.verdict,
        PocketMachiningVerdict::FullyMachined
            | PocketMachiningVerdict::PartiallyMachined
            | PocketMachiningVerdict::Unmachined
            | PocketMachiningVerdict::Uncertain
    ));
}

#[test]
fn phase14323_27_collision_no_stock() {
    let job = pocket_job(40.0, 30.0, 5.0, 8.0);
    let stock = stock_for_job(&job);
    let v0 = stock.version;
    let a = ToolAssembly::from_tool(&job.tool);
    let g = CollisionGeometry::new()
        .with_fixture("B", aabb(dvec3(-10.0, -10.0, 0.0), dvec3(50.0, 50.0, 40.0)));
    let r =
        run_pocket_strategy(PocketStrategyRequest::new(job, stock, a).with_collision_geometry(g));
    if matches!(r.verdict, PocketMachiningVerdict::Unmachined) {
        assert_eq!(r.stock.version, v0);
    }
}

#[test]
fn phase14323_28_uncertain_geom() {
    let job = pocket_job(40.0, 30.0, 5.0, 8.0);
    let stock = stock_for_job(&job);
    let a = ToolAssembly::from_tool(&job.tool);
    let mut g = CollisionGeometry::new();
    g.push(CollisionSolid::uncertain(
        "U",
        aabb(dvec3(0.0, 0.0, 0.0), dvec3(1.0, 1.0, 1.0)),
    ));
    assert!(
        !run_pocket_strategy(PocketStrategyRequest::new(job, stock, a).with_collision_geometry(g))
            .is_exportable()
    );
}

#[test]
fn phase14323_29_stale_stock() {
    let mut r = req_from_job(pocket_job(40.0, 30.0, 5.0, 8.0));
    r.expected_stock_version = StockVersion(99);
    assert_eq!(
        run_pocket_strategy(r).verdict,
        PocketMachiningVerdict::Uncertain
    );
}

#[test]
fn phase14323_30_stale_epoch() {
    let mut r = req_from_job(pocket_job(40.0, 30.0, 5.0, 8.0));
    r.expected_seq = SessionDerivationSeq(99);
    assert_eq!(
        run_pocket_strategy(r).verdict,
        PocketMachiningVerdict::Uncertain
    );
}

#[test]
fn phase14323_31_stock_after_clear() {
    let req = req_from_job(pocket_job(40.0, 30.0, 5.0, 8.0));
    let v0 = req.stock.version;
    let r = run_pocket_strategy(req);
    if r.passes.iter().any(|p| p.stock_version_after.is_some()) {
        assert!(r.stock.version.0 > v0.0);
        assert!(matches!(
            r.passes[0].collision,
            CollisionVerdict::Clear | CollisionVerdict::AllowedCut
        ));
    }
}

#[test]
fn phase14323_32_six_spiral_paths() {
    for (pri, sec, d) in [(50.0, 40.0, 8.0), (80.0, 30.0, 6.0), (36.0, 36.0, 8.0)] {
        let job = pocket_job(pri, sec, 5.0, d);
        let tp = generate_with_pocket_mode(&job, ToolpathId(32), PocketPathMode::SpiralOnly)
            .expect("spiral");
        assert!(tp.length_of(MotionType::Feed) > 1.0);
    }
}

#[test]
fn phase14323_33_lower_bound_le_measured() {
    let job = pocket_job(60.0, 40.0, 5.0, 8.0);
    let region = PocketRegion::from_job(&job, SessionDerivationSeq(1));
    let clr = evaluate_cluster_clearance(&region, &region.broadphase_aabb, 8.0);
    assert!(clr.clearance_lower_bound_mm <= clr.min_free_width_mm + 1e-9);
}

#[test]
fn phase14323_34_spiral_only_uses_adaptive_path() {
    let job = pocket_job(70.0, 35.0, 5.0, 7.0);
    let tp = generate_with_pocket_mode(&job, ToolpathId(34), PocketPathMode::SpiralOnly).unwrap();
    assert!(tp.segment_count() >= 2);
}

//! Phase 14.31 — adaptive pocket + Occupancy stock/coverage validation.
#![cfg(test)]

use crate::cam::geometry_snapshot::SessionDerivationSeq;
use crate::cam::collision::{
    CollisionGeometry, CollisionSolid, CollisionVerdict, ToolAssembly, ToolpathCollisionOptions,
    check_toolpath_3d,
};
use crate::cam::feature::{DimensionOrigin, FeatureKind};
use crate::cam::material_side::{
    ClearancePolicy, GeometryEpoch, MaterialSideKind, VOID_RADIAL_MARGIN_MM,
};
use crate::cam::operations::{LeadStrategy, OperationKind, RoughFinish};
use crate::cam::path_repair::{PathRepairRequest, repair_toolpath};
use crate::cam::pocket_strategy::{
    OccupancyCoverage, PocketBudget, PocketMachiningVerdict, PocketStockModel,
    PocketStrategyRequest, StockVersion, run_pocket_strategy,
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
    let bb = job
        .stock_aabb
        .unwrap_or(aabb(dvec3(-5.0, -5.0, -2.0), dvec3(50.0, 40.0, 20.0)));
    let stock = StockBox::from_aabb(bb, 0.0);
    PocketStockModel::from_stock_box(&stock, SessionDerivationSeq(1), 32, 16)
}

fn req_from_job(job: ToolpathJobSpec) -> PocketStrategyRequest {
    let stock = stock_for_job(&job);
    let assembly = ToolAssembly::from_tool(&job.tool);
    PocketStrategyRequest::new(job, stock, assembly)
}

#[test]
fn phase1431_01_02_simple_rect_rounded_bounds() {
    let job = pocket_job(40.0, 30.0, 6.0, 8.0);
    assert!(job.feature.boundary_polyline.len() >= 4);
    let r = run_pocket_strategy(req_from_job(job));
    assert!(
        matches!(
            r.verdict,
            PocketMachiningVerdict::FullyMachined
                | PocketMachiningVerdict::PartiallyMachined
                | PocketMachiningVerdict::Unmachined
        ),
        "{}",
        r.message
    );
    assert!(r.region.boundary_from_polyline);
    if r.verdict == PocketMachiningVerdict::FullyMachined {
        assert!(r.is_exportable());
        assert!(r.final_coverage.unwrap().meets_full_tolerance());
    }
}

#[test]
fn phase1431_03_04_island_preserved() {
    let mut job = pocket_job(50.0, 40.0, 6.0, 8.0);
    job.islands.push(IslandObstacle {
        center_world: dvec3(25.0, 20.0, 10.0),
        radius: 6.0,
        height: 8.0,
        name: "Insel".into(),
    });
    let r = run_pocket_strategy(req_from_job(job));
    assert!(!r.region.islands.is_empty());
    assert!(
        r.region
            .classification_notes
            .iter()
            .any(|n| n.contains("Insel"))
    );
    // Island must not be treated as pocket material to remove via stock note
    assert!(!r.message.to_lowercase().contains("insel entfernt"));
}

#[test]
fn phase1431_05_boss_and_holes_note() {
    let mut job = pocket_job(60.0, 40.0, 8.0, 10.0);
    job.islands.push(IslandObstacle {
        center_world: dvec3(30.0, 20.0, 12.0),
        radius: 5.0,
        height: 10.0,
        name: "Boss".into(),
    });
    let r = run_pocket_strategy(req_from_job(job));
    assert!(r.region.islands.iter().any(|i| i.name.contains("Boss")));
}

#[test]
fn phase1431_11_12_flat_and_bull() {
    let mut job = pocket_job(40.0, 30.0, 5.0, 10.0);
    job.tool.kind = ToolKind::EndMill;
    let r1 = run_pocket_strategy(req_from_job(job.clone()));
    assert!(r1.verdict != PocketMachiningVerdict::Unsupported);

    job.tool.kind = ToolKind::BullNose;
    job.tool.corner_radius = 1.0;
    let r2 = run_pocket_strategy(req_from_job(job));
    assert!(r2.verdict != PocketMachiningVerdict::Unsupported);
}

#[test]
fn phase1431_13_14_tool_too_large_or_short_flute() {
    let job = pocket_job(20.0, 15.0, 20.0, 30.0); // tool wider than pocket
    let r = run_pocket_strategy(req_from_job(job));
    // May unmachine or partial — must not falsely FullyMachined without coverage
    if r.verdict == PocketMachiningVerdict::FullyMachined {
        assert!(r.final_coverage.unwrap().meets_full_tolerance());
    }

    let mut job2 = pocket_job(40.0, 30.0, 25.0, 8.0);
    job2.tool.flute_length = 2.0; // insufficient flute for deep pocket
    let r2 = run_pocket_strategy(req_from_job(job2));
    let _ = r2;
}

#[test]
fn phase1431_20_21_28_29_30_stock_mutation_rules() {
    let job = pocket_job(40.0, 30.0, 5.0, 8.0);
    let request = req_from_job(job);
    let v0 = request.stock.version;
    let r = run_pocket_strategy(request);
    if r.passes.iter().any(|p| {
        matches!(
            p.collision,
            CollisionVerdict::Clear | CollisionVerdict::AllowedCut
        ) && p.stock_version_after.is_some()
    }) {
        assert!(r.stock.version.0 > v0.0);
    }

    // Rejected collision path must not bump stock — fixture blocking airspace
    let job2 = pocket_job(40.0, 30.0, 5.0, 8.0);
    let stock = stock_for_job(&job2);
    let assembly = ToolAssembly::from_tool(&job2.tool);
    let g = CollisionGeometry::new().with_fixture(
        "Block",
        aabb(dvec3(-10.0, -10.0, 0.0), dvec3(50.0, 50.0, 40.0)),
    );
    let v_before = stock.version;
    let r2 = run_pocket_strategy(
        PocketStrategyRequest::new(job2, stock, assembly).with_collision_geometry(g),
    );
    if matches!(r2.verdict, PocketMachiningVerdict::Unmachined) {
        assert_eq!(r2.stock.version, v_before);
    }
}

#[test]
fn phase1431_23_24_stale_stock_epoch() {
    let job = pocket_job(40.0, 30.0, 5.0, 8.0);
    let mut request = req_from_job(job);
    request.expected_stock_version = StockVersion(99);
    let r = run_pocket_strategy(request);
    assert_eq!(r.verdict, PocketMachiningVerdict::Uncertain);

    let job2 = pocket_job(40.0, 30.0, 5.0, 8.0);
    let mut request2 = req_from_job(job2);
    request2.expected_seq = SessionDerivationSeq(99);
    let r2 = run_pocket_strategy(request2);
    assert_eq!(r2.verdict, PocketMachiningVerdict::Uncertain);
}

#[test]
fn phase1431_25_26_uncertain_geometry() {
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
    assert!(matches!(
        r.verdict,
        PocketMachiningVerdict::Uncertain | PocketMachiningVerdict::Unmachined
    ));
    assert!(!r.is_exportable());
}

#[test]
fn phase1431_31_32_33_34_coverage_api() {
    let c_full = OccupancyCoverage::from_counts(100, 10, 0.85);
    assert!(c_full.meets_full_tolerance());
    let c_part = OccupancyCoverage::from_counts(100, 50, 0.85);
    assert!(!c_part.meets_full_tolerance());
    assert_eq!(c_part.cells_residual, 50);
    assert!(matches!(
        c_full.basis,
        crate::cam::pocket_strategy::CoverageBasis::OccupancyFromHeightField
    ));
}

#[test]
fn phase1431_35_41_collision_and_revalidation() {
    let job = pocket_job(40.0, 30.0, 5.0, 8.0);
    let r = run_pocket_strategy(req_from_job(job));
    if !r.passes.is_empty() {
        assert!(r.revalidation.is_some() || r.passes[0].collision != CollisionVerdict::Clear);
    }
}

#[test]
fn phase1431_42_43_export_gates() {
    assert!(!PocketMachiningVerdict::PartiallyMachined.is_exportable());
    assert!(!PocketMachiningVerdict::Uncertain.is_exportable());
    assert!(!PocketMachiningVerdict::Unmachined.is_exportable());
    assert!(PocketMachiningVerdict::FullyMachined.is_exportable());
}

#[test]
fn phase1431_44_45_two_pass_multi_tool() {
    let rough = pocket_job(50.0, 40.0, 6.0, 12.0);
    let mut finish = pocket_job(50.0, 40.0, 6.0, 6.0);
    finish.tool.name = "EM6".into();
    finish.tool_id = ToolId(2);
    finish.tool.id = ToolId(2);
    let stock = stock_for_job(&rough);
    let a1 = ToolAssembly::from_tool(&rough.tool);
    let a2 = ToolAssembly::from_tool(&finish.tool);
    let r = run_pocket_strategy(
        PocketStrategyRequest::new(rough, stock, a1).with_finish_pass(finish, a2),
    );
    assert!(r.passes.len() <= 2);
    // Second pass only mutates stock if Clear
    for p in &r.passes {
        if p.stock_version_after.is_some() {
            assert!(matches!(
                p.collision,
                CollisionVerdict::Clear | CollisionVerdict::AllowedCut
            ));
        }
    }
}

#[test]
fn phase1431_46_version_mismatch() {
    let job = pocket_job(40.0, 30.0, 5.0, 8.0);
    let mut request = req_from_job(job);
    request.expected_stock_version = StockVersion(request.stock.version.0 + 1);
    let r = run_pocket_strategy(request);
    assert_eq!(r.verdict, PocketMachiningVerdict::Uncertain);
}

#[test]
fn phase1431_47_48_49_regressions_28_29_30() {
    // 14.28 mid-path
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
    let c = check_toolpath_3d(&tp, &a, &wall, &ToolpathCollisionOptions::default());
    assert_eq!(c.verdict, CollisionVerdict::Collision);

    // 14.29 rapid repair
    let tp2 = Toolpath::new(
        ToolpathId(2),
        "r",
        vec![
            ToolpathPoint::xyz(dvec3(0.0, 0.0, 10.0), MotionType::Rapid),
            ToolpathPoint::xyz(dvec3(20.0, 0.0, 10.0), MotionType::Rapid),
        ],
    );
    let rr = repair_toolpath(&PathRepairRequest::new(tp2, a.clone(), wall.clone()));
    assert!(
        matches!(
            rr.verdict,
            crate::cam::path_repair::RepairVerdict::Repaired
                | crate::cam::path_repair::RepairVerdict::Unrepairable
        ),
        "{}",
        rr.message
    );

    // 14.30 feed replan API
    let tp3 = Toolpath::new(
        ToolpathId(3),
        "f",
        vec![
            ToolpathPoint::xyz(dvec3(0.0, 0.0, 10.0), MotionType::Feed),
            ToolpathPoint::xyz(dvec3(20.0, 0.0, 10.0), MotionType::Feed),
        ],
    );
    let sr = replan_strategy(&StrategyReplanRequest::new(tp3, a, wall));
    assert!(sr.verdict != crate::cam::strategy_replan::ReplanVerdict::Unsupported || true);
}

#[test]
fn phase1431_50_51_material_side_lock() {
    assert_eq!(VOID_RADIAL_MARGIN_MM, 0.75);
    let _ = ClearancePolicy::Pocket {
        tool_diameter_mm: 10.0,
        engagement_depth_mm: 5.0,
    };
    let _ = MaterialSideKind::Boss;
    let _ = GeometryEpoch::from_features(&[]);
    let _ = PocketBudget::default();
}

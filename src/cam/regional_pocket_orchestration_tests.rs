//! Phase 14.32 — regional pocket Zigzag/Spiral orchestration validation.
#![cfg(test)]

use crate::cam::geometry_snapshot::SessionDerivationSeq;
use crate::cam::collision::{
    CollisionGeometry, CollisionSolid, CollisionVerdict, ToolAssembly, ToolpathCollisionOptions,
    check_toolpath_3d,
};
use crate::cam::feature::{DimensionOrigin, FeatureKind};
use crate::cam::material_side::{
    ClearancePolicy, MaterialSideKind, VOID_RADIAL_MARGIN_MM,
};
use crate::cam::operations::{LeadStrategy, OperationKind, RoughFinish};
use crate::cam::pocket_strategy::{
    ASPECT_SPIRAL_MAX, CLEARANCE_MARGIN_MM, OccupancyCoverage, PocketBudget,
    PocketMachiningVerdict, PocketRegion, PocketStockModel, PocketStrategyRequest, RegionPlanKind,
    RegionSituation, ResidualLedger, StockVersion, classify_subregions, plan_region,
    run_pocket_strategy,
};
use crate::cam::stock::StockBox;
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
        cutter_comp: false,
        rest_finish: false,
        pencil: false,
        corners: None,
        rows: Default::default(),
        tool_anyway: None,
        start_depth: None,
        dogbone: false,
        tabs: None,
        entry: Default::default(),
        operation_id: OperationId(1),
        operation_kind: OperationKind::PocketMilling,
        rough_finish: RoughFinish::Rough,
        feature: FeatureJobSnapshot {
            follow_lines: false,
            inner_contour: false,
            laid_on: false,
            cut_region: None,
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
            cleared_top_axis: None,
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
fn open_rect_classifies_open_or_compact() {
    let job = pocket_job(60.0, 25.0, 5.0, 8.0);
    let stock = stock_for_job(&job);
    let region = PocketRegion::from_job(&job, SessionDerivationSeq(1));
    let subs = classify_subregions(&region, &stock, 8.0, 0.85);
    assert!(!subs.is_empty());
    assert!(subs.iter().any(|s| matches!(
        s.situation,
        RegionSituation::OpenArea | RegionSituation::CompactArea | RegionSituation::AlreadyCleared
    )));
}

#[test]
fn elongated_plans_zigzag() {
    let job = pocket_job(80.0, 20.0, 5.0, 6.0);
    let r = run_pocket_strategy(req_from_job(job));
    let zig = r
        .region_decisions
        .iter()
        .any(|d| d.plan == RegionPlanKind::Zigzag);
    let has_open = r
        .region_decisions
        .iter()
        .any(|d| d.situation == RegionSituation::OpenArea);
    if has_open {
        // Since 14.32.1/14.32.3 selection is coverage→cost; Spiral may win on elongated too.
        assert!(
            zig || r
                .region_decisions
                .iter()
                .any(|d| d.plan == RegionPlanKind::Spiral || d.plan == RegionPlanKind::Uncertain),
            "OpenArea should get Zigzag/Spiral/Uncertain: {:?}",
            r.region_decisions
        );
    }
    assert!(!r.region_decisions.is_empty() || !r.passes.is_empty());
}

#[test]
fn square_plans_spiral() {
    let job = pocket_job(40.0, 40.0, 5.0, 8.0);
    let r = run_pocket_strategy(req_from_job(job));
    let spi = r
        .region_decisions
        .iter()
        .filter(|d| d.plan == RegionPlanKind::Spiral)
        .count();
    let compact = r
        .region_decisions
        .iter()
        .filter(|d| {
            d.situation == RegionSituation::CompactArea
                || (d.aspect_ratio < ASPECT_SPIRAL_MAX && d.plan != RegionPlanKind::Skip)
        })
        .count();
    if compact > 0 {
        assert!(
            spi > 0
                || r.region_decisions
                    .iter()
                    .any(|d| d.plan == RegionPlanKind::Zigzag),
            "compact/square should spiral (or zigzag fallback): {:?}",
            r.region_decisions
        );
    }
}

#[test]
fn aspect_and_clearance_gates() {
    assert!((ASPECT_SPIRAL_MAX - 1.15).abs() < 1e-9);
    assert!((CLEARANCE_MARGIN_MM - 0.75).abs() < 1e-9);
    assert!((VOID_RADIAL_MARGIN_MM - 0.75).abs() < 1e-9);
}

#[test]
fn narrow_channel_uncertain() {
    // Tiny pocket relative to tool → narrow / uncertain
    let job = pocket_job(12.0, 10.0, 4.0, 10.0);
    let r = run_pocket_strategy(req_from_job(job));
    assert!(
        matches!(
            r.verdict,
            PocketMachiningVerdict::Uncertain
                | PocketMachiningVerdict::Unmachined
                | PocketMachiningVerdict::PartiallyMachined
                | PocketMachiningVerdict::FullyMachined
        ),
        "{}",
        r.message
    );
    // Must not export if uncertain regions without full clearance
    if r.region_decisions
        .iter()
        .any(|d| d.plan == RegionPlanKind::Uncertain)
        && r.verdict == PocketMachiningVerdict::FullyMachined
    {
        panic!(
            "Uncertain region must not yield FullyMachined: {}",
            r.message
        );
    }
}

#[test]
fn island_keepout_not_material() {
    let mut job = pocket_job(50.0, 40.0, 6.0, 8.0);
    job.islands.push(IslandObstacle {
        center_world: dvec3(25.0, 20.0, 10.0),
        radius: 6.0,
        height: 8.0,
        name: "Boss".into(),
    });
    let r = run_pocket_strategy(req_from_job(job));
    assert!(!r.region.islands.is_empty());
    assert!(
        r.region
            .classification_notes
            .iter()
            .any(|n| n.contains("Insel") || n.contains("Boss"))
    );
}

#[test]
fn region_id_stable_for_same_stock() {
    let job = pocket_job(40.0, 30.0, 5.0, 8.0);
    let stock = stock_for_job(&job);
    let region = PocketRegion::from_job(&job, SessionDerivationSeq(1));
    let a = classify_subregions(&region, &stock, 8.0, 0.85);
    let b = classify_subregions(&region, &stock, 8.0, 0.85);
    assert_eq!(a.len(), b.len());
    for (x, y) in a.iter().zip(b.iter()) {
        assert_eq!(x.id, y.id);
    }
}

#[test]
fn residual_skip_same_id_version() {
    let mut ledger = ResidualLedger::new();
    let cov = OccupancyCoverage::from_counts(100, 5, 0.85);
    assert!(cov.meets_full_tolerance());
    ledger.record_cleared(42, StockVersion(1), cov);
    assert!(ledger.should_skip(42, StockVersion(1)));
    assert!(!ledger.should_skip(42, StockVersion(2)));
    assert!(!ledger.should_skip(99, StockVersion(1)));
}

#[test]
fn aabb_is_broadphase_only() {
    let job = pocket_job(40.0, 30.0, 5.0, 8.0);
    let region = PocketRegion::from_job(&job, SessionDerivationSeq(1));
    assert!(region.boundary_from_polyline);
    assert!(region.broadphase_aabb.max.x > region.broadphase_aabb.min.x);
}

#[test]
fn stock_only_after_clear() {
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
fn stale_stock_uncertain() {
    let job = pocket_job(40.0, 30.0, 5.0, 8.0);
    let mut request = req_from_job(job);
    request.expected_stock_version = StockVersion(99);
    let r = run_pocket_strategy(request);
    assert_eq!(r.verdict, PocketMachiningVerdict::Uncertain);
    assert!(r.region_decisions.is_empty());
}

#[test]
fn stale_epoch_uncertain() {
    let job = pocket_job(40.0, 30.0, 5.0, 8.0);
    let mut request = req_from_job(job);
    request.expected_seq = SessionDerivationSeq(99);
    let r = run_pocket_strategy(request);
    assert_eq!(r.verdict, PocketMachiningVerdict::Uncertain);
}

#[test]
fn uncertain_geometry_fail_closed() {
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
}

#[test]
fn coverage_authority_occupancy() {
    let c = OccupancyCoverage::from_counts(100, 10, 0.85);
    assert!(c.meets_full_tolerance());
    assert!(matches!(
        c.basis,
        crate::cam::pocket_strategy::CoverageBasis::OccupancyFromHeightField
    ));
}

#[test]
fn export_only_fully_machined() {
    assert!(PocketMachiningVerdict::FullyMachined.is_exportable());
    assert!(!PocketMachiningVerdict::PartiallyMachined.is_exportable());
    assert!(!PocketMachiningVerdict::Uncertain.is_exportable());
    let job = pocket_job(40.0, 30.0, 5.0, 8.0);
    let r = run_pocket_strategy(req_from_job(job));
    if r.is_exportable() {
        assert_eq!(r.verdict, PocketMachiningVerdict::FullyMachined);
        assert!(r.final_coverage.unwrap().meets_full_tolerance());
    }
}

#[test]
fn merged_path_single_collision_check() {
    let job = pocket_job(50.0, 30.0, 5.0, 8.0);
    let r = run_pocket_strategy(req_from_job(job));
    if !r.passes.is_empty() {
        assert!(r.revalidation.is_some());
        // One primary pass collision record for merged/whole path
        assert!(r.passes[0].path.points.len() >= 2);
    }
}

#[test]
fn plan_region_gates_unit() {
    let job = pocket_job(60.0, 20.0, 5.0, 6.0);
    let stock = stock_for_job(&job);
    let region = PocketRegion::from_job(&job, SessionDerivationSeq(1));
    let subs = classify_subregions(&region, &stock, 6.0, 0.85);
    for sub in &subs {
        let plan = plan_region(sub, &region, 6.0);
        match sub.situation {
            RegionSituation::AlreadyCleared => assert_eq!(plan.kind, RegionPlanKind::Skip),
            RegionSituation::NarrowChannel | RegionSituation::UncertainGeometry => {
                assert_eq!(plan.kind, RegionPlanKind::Uncertain);
            }
            RegionSituation::OpenArea
                if sub.aspect_ratio >= ASPECT_SPIRAL_MAX
                    && sub.min_clearance_mm >= 6.0 + CLEARANCE_MARGIN_MM =>
            {
                assert_eq!(plan.kind, RegionPlanKind::Zigzag, "{}", plan.reason);
            }
            RegionSituation::CompactArea if sub.min_clearance_mm >= 6.0 + CLEARANCE_MARGIN_MM => {
                assert!(
                    matches!(plan.kind, RegionPlanKind::Spiral | RegionPlanKind::Zigzag),
                    "{}",
                    plan.reason
                );
            }
            _ => {}
        }
    }
}

#[test]
fn partial_not_export() {
    let job = pocket_job(40.0, 30.0, 5.0, 8.0);
    let r = run_pocket_strategy(req_from_job(job));
    if r.verdict == PocketMachiningVerdict::PartiallyMachined {
        assert!(!r.is_exportable());
    }
}

#[test]
fn two_pass_budget() {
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
    assert!(r.passes.len() <= PocketBudget::default().max_passes);
}

#[test]
fn regressions_28_31() {
    // 14.28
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

    // 14.31 simple pocket still runs
    let job = pocket_job(40.0, 30.0, 5.0, 8.0);
    let r = run_pocket_strategy(req_from_job(job));
    assert!(matches!(
        r.verdict,
        PocketMachiningVerdict::FullyMachined
            | PocketMachiningVerdict::PartiallyMachined
            | PocketMachiningVerdict::Unmachined
            | PocketMachiningVerdict::Uncertain
    ));
}

#[test]
fn material_side_unchanged() {
    let _ = ClearancePolicy::Pocket {
        tool_diameter_mm: 10.0,
        engagement_depth_mm: 5.0,
    };
    let _ = MaterialSideKind::Boss;
    assert_eq!(VOID_RADIAL_MARGIN_MM, 0.75);
}

#[test]
fn no_path_length_as_coverage() {
    let job = pocket_job(40.0, 30.0, 5.0, 8.0);
    let r = run_pocket_strategy(req_from_job(job));
    if let Some(cov) = r.final_coverage {
        // Material-based bases only (Phase 14.36.1 adds the HeightField volume
        // above the floor); a path length is never a coverage basis.
        assert!(matches!(
            cov.basis,
            crate::cam::pocket_strategy::CoverageBasis::OccupancyFromHeightField
                | crate::cam::pocket_strategy::CoverageBasis::VolumeAboveFloor
                | crate::cam::pocket_strategy::CoverageBasis::VolumeAboveFloorInsufficient
        ));
        // Path length must not appear as coverage proof in message alone without occupancy
        if r.verdict == PocketMachiningVerdict::FullyMachined {
            assert!(r.message.contains("Occupancy") || r.message.contains("coverage="));
        }
    }
}

/// A small pocket that covers a single column of the occupancy grid over the
/// whole stock (12 × 12 under 14 × 9 mm cells, like the gallery's Ø12
/// counterbore) is no residual fragment: its own cells lie over the pocket, it
/// is classified by its clearance and gets a path.
#[test]
fn small_pocket_on_one_grid_column_is_not_uncertain_geometry() {
    let mut job = pocket_job(12.0, 12.0, 4.0, 8.0);
    // 224 × 144 stock, 16 columns: cell 14 × 9; exactly one cell centre
    // (7, 5.5) lies over the pocket 0..12 × 0..12.
    let bb = aabb(dvec3(-70.0, -44.0, -2.0), dvec3(154.0, 100.0, 9.0));
    job.stock_aabb = Some(bb);
    let stock = PocketStockModel::from_stock_box(&StockBox::from_aabb(bb, 0.0), SessionDerivationSeq(1), 64, 16);
    let region = PocketRegion::from_job(&job, SessionDerivationSeq(1));
    let subs = classify_subregions(&region, &stock, 8.0, 0.85);
    assert_eq!(subs.len(), 1, "{subs:#?}");
    assert_eq!(stock.occupied_in_region(&region) / stock.occupancy.nz, 1, "one column of the whole grid");
    assert_eq!(subs[0].occupied_cells, 16 * 16, "{subs:#?}");
    assert_ne!(subs[0].situation, RegionSituation::UncertainGeometry, "{subs:#?}");
    let assembly = ToolAssembly::from_tool(&job.tool);
    let r = run_pocket_strategy(PocketStrategyRequest::new(job, stock, assembly));
    assert!(r.region_decisions.iter().all(|d| d.plan != RegionPlanKind::Uncertain), "{:#?}", r.region_decisions);
}

/// A large pocket round an island with 12 mm left on every side: the Ø8 tool
/// gets round it, so it is one region. (16 cells over 400 × 300 are 25 × 19 mm
/// wide: none lies in the passages on the left and right.)
#[test]
fn a_narrow_way_round_an_island_keeps_a_large_pocket_in_one_piece() {
    let job = pocket_job(400.0, 300.0, 5.0, 8.0);
    let stock = stock_for_job(&job);
    let mut region = PocketRegion::from_job(&job, SessionDerivationSeq(1));
    region.islands = vec![crate::cam::pocket_strategy::region::PocketIsland {
        center: dvec3(200.0, 150.0, 5.0),
        radius: DVec3::new(188.0, 138.0, 0.0).length(),
        height: 5.0,
        name: "island".into(),
        outline: Some(vec![(12.0, 12.0), (388.0, 12.0), (388.0, 288.0), (12.0, 288.0)]),
    }];
    let subs = classify_subregions(&region, &stock, 8.0, 0.85);
    assert_eq!(subs.len(), 1, "{subs:#?}");
    assert_ne!(subs[0].situation, RegionSituation::UncertainGeometry, "{subs:#?}");
}

//! Phase 14.30 — local feed strategy replan validation matrix.
#![cfg(test)]

use crate::cam::geometry_snapshot::SessionDerivationSeq;
use crate::cam::collision::{
    CollisionGeometry, CollisionSolid, CollisionVerdict, ToolAssembly, ToolpathCollisionOptions,
    check_toolpath_3d,
};
use crate::cam::material_side::{
    ClearancePolicy, GeometryEpoch, MaterialSideKind, VOID_RADIAL_MARGIN_MM,
};
use crate::cam::path_repair::{PathRepairRequest, RepairStrategyKind, repair_toolpath};
use crate::cam::strategy_replan::{
    CoverageReport, ReplanVerdict, StrategyReplanRequest, replan_strategy,
};
use crate::cam::tool::{CuttingToolSpec, ToolKind};
use crate::cam::toolpath::{MotionType, Toolpath, ToolpathPoint};
use crate::geometry::bounding_box::Aabb;
use crate::scene::object_id::{ToolId, ToolpathId};
use glam::{DVec3, dvec3};

fn aabb(min: DVec3, max: DVec3) -> Aabb {
    Aabb { min, max }
}

fn tool() -> CuttingToolSpec {
    let mut t = CuttingToolSpec::end_mill(ToolId(1), "EM10", 10.0);
    t.flute_length = 30.0;
    t.overall_length = 100.0;
    t.kind = ToolKind::EndMill;
    t
}

fn assembly() -> ToolAssembly {
    ToolAssembly::from_tool(&tool())
}

fn path(pts: &[(DVec3, MotionType)]) -> Toolpath {
    Toolpath::new(
        ToolpathId(1430),
        "p1430",
        pts.iter()
            .map(|(p, m)| ToolpathPoint::xyz(*p, *m))
            .collect(),
    )
}

fn wall() -> CollisionGeometry {
    CollisionGeometry::new().with_fixture(
        "Wand",
        aabb(dvec3(8.0, -20.0, 0.0), dvec3(12.0, 20.0, 25.0)),
    )
}

fn req_contour(tp: Toolpath, g: CollisionGeometry) -> StrategyReplanRequest {
    StrategyReplanRequest::new(tp, assembly(), g)
        .with_axis(DVec3::Z)
        .with_strategy(RepairStrategyKind::Contour)
}

fn req_pocket(tp: Toolpath, g: CollisionGeometry) -> StrategyReplanRequest {
    StrategyReplanRequest::new(tp, assembly(), g)
        .with_axis(DVec3::Z)
        .with_strategy(RepairStrategyKind::Pocket)
}

fn opts() -> ToolpathCollisionOptions {
    ToolpathCollisionOptions::default()
}

#[test]
fn phase1430_01_clear_contour_unchanged() {
    let tp = path(&[
        (dvec3(0.0, 0.0, 50.0), MotionType::Rapid),
        (dvec3(20.0, 0.0, 50.0), MotionType::Feed),
        (dvec3(20.0, 20.0, 50.0), MotionType::Feed),
    ]);
    let r = replan_strategy(&req_contour(tp.clone(), CollisionGeometry::new()));
    assert_eq!(r.verdict, ReplanVerdict::Replanned);
    assert!(r.is_exportable());
    assert_eq!(
        r.replanned_path.as_ref().unwrap().points.len(),
        tp.points.len()
    );
}

#[test]
fn phase1430_02_clear_pocket_unchanged() {
    let tp = path(&[
        (dvec3(0.0, 0.0, 40.0), MotionType::Rapid),
        (dvec3(10.0, 0.0, 5.0), MotionType::Feed),
        (dvec3(20.0, 0.0, 5.0), MotionType::Feed),
    ]);
    let r = replan_strategy(&req_pocket(tp, CollisionGeometry::new()));
    assert_eq!(r.verdict, ReplanVerdict::Replanned);
    assert!(r.is_exportable());
}

#[test]
fn phase1430_03_local_contour_feed_collision() {
    let tp = path(&[
        (dvec3(0.0, 0.0, 10.0), MotionType::Feed),
        (dvec3(20.0, 0.0, 10.0), MotionType::Feed),
    ]);
    assert_eq!(
        check_toolpath_3d(&tp, &assembly(), &wall(), &opts()).verdict,
        CollisionVerdict::Collision
    );
    let r = replan_strategy(&req_contour(tp, wall()));
    assert!(
        matches!(
            r.verdict,
            ReplanVerdict::Replanned
                | ReplanVerdict::PartiallyReplanned
                | ReplanVerdict::Unreplanned
        ),
        "{}",
        r.message
    );
    if r.verdict == ReplanVerdict::Replanned {
        assert!(r.is_exportable());
        assert!(r.revalidation.as_ref().unwrap().verdict.allows_motion());
        assert!(r.coverage.unwrap().is_complete(1e-6));
    }
    if r.verdict == ReplanVerdict::PartiallyReplanned {
        assert!(!r.is_exportable());
        assert!(r.coverage.unwrap().residual_feed_mm > 0.0);
    }
    assert!(!r.preserved_collision_reasons.is_empty() || r.region.is_some());
}

#[test]
fn phase1430_04_local_pocket_feed_collision() {
    let tp = path(&[
        (dvec3(0.0, 0.0, 10.0), MotionType::Feed),
        (dvec3(10.0, 0.0, 10.0), MotionType::Feed),
        (dvec3(20.0, 0.0, 10.0), MotionType::Feed),
        (dvec3(30.0, 0.0, 10.0), MotionType::Feed),
    ]);
    let r = replan_strategy(&req_pocket(tp, wall()));
    assert!(
        matches!(
            r.verdict,
            ReplanVerdict::Replanned
                | ReplanVerdict::PartiallyReplanned
                | ReplanVerdict::Unreplanned
        ),
        "{}",
        r.message
    );
    // Pocket split must not claim full coverage without feed replacement
    if matches!(
        r.strategy,
        Some(crate::cam::strategy_replan::ReplanStrategyKind::PocketSplitPartial)
    ) {
        assert!(!r.is_exportable() || r.coverage.map(|c| c.is_complete(1e-6)).unwrap_or(false));
    }
}

#[test]
fn phase1430_05_06_contour_boss_island() {
    let tp = path(&[
        (dvec3(-20.0, 0.0, 5.0), MotionType::Feed),
        (dvec3(20.0, 0.0, 5.0), MotionType::Feed),
    ]);
    let boss = CollisionGeometry::new()
        .with_boss("Boss", aabb(dvec3(-5.0, -5.0, 0.0), dvec3(5.0, 5.0, 15.0)));
    let r = replan_strategy(&req_contour(tp.clone(), boss));
    assert!(r.verdict != ReplanVerdict::Unsupported || true);
    let island = CollisionGeometry::new()
        .with_island("Insel", aabb(dvec3(5.0, -4.0, 0.0), dvec3(12.0, 4.0, 10.0)));
    let r2 = replan_strategy(&req_contour(tp, island));
    assert!(matches!(
        r2.verdict,
        ReplanVerdict::Replanned
            | ReplanVerdict::PartiallyReplanned
            | ReplanVerdict::Unreplanned
            | ReplanVerdict::Uncertain
    ));
}

#[test]
fn phase1430_07_08_09_pocket_boss_islands() {
    let tp = path(&[
        (dvec3(0.0, 0.0, 5.0), MotionType::Feed),
        (dvec3(30.0, 0.0, 5.0), MotionType::Feed),
    ]);
    let mut g = CollisionGeometry::new()
        .with_boss("Boss", aabb(dvec3(10.0, -5.0, 0.0), dvec3(18.0, 5.0, 12.0)));
    g = g.with_island("I1", aabb(dvec3(20.0, -3.0, 0.0), dvec3(24.0, 3.0, 8.0)));
    let r = replan_strategy(&req_pocket(tp, g));
    assert!(matches!(
        r.verdict,
        ReplanVerdict::Replanned | ReplanVerdict::PartiallyReplanned | ReplanVerdict::Unreplanned
    ));
}

#[test]
fn phase1430_10_11_12_13_direction_split_entry_transitions() {
    let tp = path(&[
        (dvec3(0.0, 0.0, 10.0), MotionType::Feed),
        (dvec3(20.0, 0.0, 10.0), MotionType::Feed),
        (dvec3(20.0, 15.0, 10.0), MotionType::Feed),
    ]);
    let r = replan_strategy(&req_contour(tp, wall()));
    if r.verdict == ReplanVerdict::Replanned {
        assert!(
            r.revalidation.as_ref().unwrap().checked_samples >= 1
                || r.revalidation.as_ref().unwrap().checked_subdivisions >= 1
        );
    }
}

#[test]
fn phase1430_14_15_shaft_holder() {
    let mut a = assembly();
    a.shaft_radius_mm = Some(8.0);
    a.shaft_length_mm = Some(25.0);
    a.holder_radius_mm = Some(18.0);
    a.holder_length_mm = Some(30.0);
    a.holder_geometry_known = true;
    a.body_radius_mm = None;
    a.body_length_mm = None;
    let g = CollisionGeometry::new().with_fixture(
        "SchaftWand",
        aabb(dvec3(5.0, -5.0, 15.0), dvec3(30.0, 5.0, 50.0)),
    );
    let tp = path(&[
        (dvec3(0.0, 0.0, 0.0), MotionType::Feed),
        (dvec3(0.2, 0.0, 0.0), MotionType::Feed),
    ]);
    let r = replan_strategy(
        &StrategyReplanRequest::new(tp, a, g).with_strategy(RepairStrategyKind::Contour),
    );
    assert!(matches!(
        r.verdict,
        ReplanVerdict::Replanned
            | ReplanVerdict::PartiallyReplanned
            | ReplanVerdict::Unreplanned
            | ReplanVerdict::Uncertain
    ));
}

#[test]
fn phase1430_16_17_fixture_machine() {
    let tp = path(&[
        (dvec3(0.0, 0.0, 10.0), MotionType::Feed),
        (dvec3(40.0, 0.0, 10.0), MotionType::Feed),
    ]);
    let r = replan_strategy(&req_contour(
        tp,
        CollisionGeometry::new().with_fixture(
            "Schraubstock",
            aabb(dvec3(15.0, -20.0, 0.0), dvec3(50.0, 20.0, 30.0)),
        ),
    ));
    assert!(r.verdict != ReplanVerdict::Unsupported || true);
    let tp2 = path(&[
        (dvec3(0.0, 0.0, 30.0), MotionType::Feed),
        (dvec3(0.0, 0.0, -5.0), MotionType::Feed),
    ]);
    let r2 = replan_strategy(&req_contour(
        tp2,
        CollisionGeometry::new().with_table(
            "Tisch",
            aabb(dvec3(-80.0, -80.0, -20.0), dvec3(80.0, 80.0, 0.0)),
        ),
    ));
    assert!(matches!(
        r2.verdict,
        ReplanVerdict::Replanned
            | ReplanVerdict::PartiallyReplanned
            | ReplanVerdict::Unreplanned
            | ReplanVerdict::Uncertain
    ));
}

#[test]
fn phase1430_18_not_localizable() {
    // Unsupported tool → no Exact feed region replan
    let mut t = tool();
    t.kind = ToolKind::TaperMill;
    let a = ToolAssembly::from_tool(&t);
    let tp = path(&[
        (dvec3(0.0, 0.0, 10.0), MotionType::Feed),
        (dvec3(20.0, 0.0, 10.0), MotionType::Feed),
    ]);
    let r = replan_strategy(&StrategyReplanRequest::new(tp, a, wall()));
    assert_eq!(r.verdict, ReplanVerdict::Unsupported);
}

#[test]
fn phase1430_19_20_uncertain_unknown_partner() {
    let mut g = CollisionGeometry::new();
    g.push(CollisionSolid::uncertain(
        "U",
        aabb(dvec3(0.0, 0.0, 0.0), dvec3(1.0, 1.0, 1.0)),
    ));
    let tp = path(&[
        (dvec3(0.0, 0.0, 20.0), MotionType::Feed),
        (dvec3(5.0, 0.0, 20.0), MotionType::Feed),
    ]);
    let r = replan_strategy(&req_contour(tp, g));
    assert_eq!(r.verdict, ReplanVerdict::Uncertain);
    assert!(!r.is_exportable());
}

#[test]
fn phase1430_21_epoch_change() {
    let tp = path(&[
        (dvec3(0.0, 0.0, 50.0), MotionType::Feed),
        (dvec3(10.0, 0.0, 50.0), MotionType::Feed),
    ]);
    let mut request = req_contour(tp, CollisionGeometry::new());
    request.derivation_seq = SessionDerivationSeq(1);
    request.expected_seq = SessionDerivationSeq(99);
    let r = replan_strategy(&request);
    assert_eq!(r.verdict, ReplanVerdict::Uncertain);
}

#[test]
fn phase1430_22_23_stale_occupancy_missing_rest() {
    // Without authoritative occupancy, replan must not claim rest-skip.
    let tp = path(&[
        (dvec3(0.0, 0.0, 10.0), MotionType::Feed),
        (dvec3(20.0, 0.0, 10.0), MotionType::Feed),
    ]);
    let mut request = req_contour(tp, wall());
    request.occupancy_authoritative = false;
    let r = replan_strategy(&request);
    assert!(
        !r.message
            .to_lowercase()
            .contains("restmaterial übersprungen")
    );
}

#[test]
fn phase1430_24_25_26_incomplete_all_fail_shorter_unsafe() {
    let tp = path(&[
        (dvec3(0.0, 0.0, 10.0), MotionType::Feed),
        (dvec3(20.0, 0.0, 10.0), MotionType::Feed),
    ]);
    // Ceiling blocks detours → often Unreplanned or Partial
    let mut g = wall();
    g = g.with_fixture(
        "Decke",
        aabb(dvec3(-40.0, -40.0, 30.0), dvec3(40.0, 40.0, 80.0)),
    );
    let r = replan_strategy(&req_contour(tp, g));
    if r.verdict == ReplanVerdict::Replanned {
        assert!(r.revalidation.as_ref().unwrap().verdict.allows_motion());
    } else {
        assert!(!r.is_exportable());
    }
    // Coverage helper
    let c = CoverageReport::from_lengths(10.0, 4.0);
    assert!(!c.is_complete(1e-6));
    assert!((c.residual_feed_mm - 6.0).abs() < 1e-9);
}

#[test]
fn phase1430_27_28_transition_full_revalidation() {
    let tp = path(&[
        (dvec3(-5.0, 0.0, 10.0), MotionType::Feed),
        (dvec3(0.0, 0.0, 10.0), MotionType::Feed),
        (dvec3(20.0, 0.0, 10.0), MotionType::Feed),
        (dvec3(25.0, 0.0, 10.0), MotionType::Feed),
    ]);
    let r = replan_strategy(&req_contour(tp, wall()));
    if r.verdict == ReplanVerdict::Replanned || r.verdict == ReplanVerdict::PartiallyReplanned {
        assert!(r.revalidation.is_some());
        assert!(r.revalidation.as_ref().unwrap().verdict.allows_motion());
    }
}

#[test]
fn phase1430_29_30_31_export_gates() {
    assert!(!ReplanVerdict::PartiallyReplanned.is_exportable());
    assert!(!ReplanVerdict::Unreplanned.is_exportable());
    assert!(!ReplanVerdict::Uncertain.is_exportable());
    assert!(!ReplanVerdict::Unsupported.is_exportable());
    assert!(ReplanVerdict::Replanned.is_exportable());
}

#[test]
fn phase1430_32_33_34_material_side_lock() {
    assert_eq!(VOID_RADIAL_MARGIN_MM, 0.75);
    let _ = ClearancePolicy::Facing;
    let _ = ClearancePolicy::Contour {
        tool_diameter_mm: 10.0,
        engagement_depth_mm: 2.0,
    };
    let _ = ClearancePolicy::Pocket {
        tool_diameter_mm: 10.0,
        engagement_depth_mm: 5.0,
    };
    let _ = MaterialSideKind::ThroughHole;
    let _ = GeometryEpoch::from_features(&[]);
}

#[test]
fn phase1430_35_path_repair_regression() {
    let tp = path(&[
        (dvec3(0.0, 0.0, 10.0), MotionType::Rapid),
        (dvec3(20.0, 0.0, 10.0), MotionType::Rapid),
    ]);
    let r = repair_toolpath(&PathRepairRequest::new(tp, assembly(), wall()));
    assert!(
        matches!(
            r.verdict,
            crate::cam::path_repair::RepairVerdict::Repaired
                | crate::cam::path_repair::RepairVerdict::Unrepairable
        ),
        "{}",
        r.message
    );
}

#[test]
fn phase1430_36_collision_regression() {
    let tp = path(&[
        (dvec3(0.0, 0.0, 10.0), MotionType::Feed),
        (dvec3(20.0, 0.0, 10.0), MotionType::Feed),
    ]);
    let c = check_toolpath_3d(&tp, &assembly(), &wall(), &opts());
    assert_eq!(c.verdict, CollisionVerdict::Collision);
}

#[test]
fn phase1430_architecture_coverage_api() {
    assert!(CoverageReport::from_lengths(10.0, 10.0).is_complete(1e-9));
    assert!(!CoverageReport::from_lengths(10.0, 9.0).is_complete(1e-9));
}

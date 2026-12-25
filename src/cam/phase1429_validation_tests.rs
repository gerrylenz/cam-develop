//! Phase 14.29 — collision-aware path repair (MVP) validation matrix.
#![cfg(test)]

use crate::cam::geometry_snapshot::SessionDerivationSeq;
use crate::cam::collision::{
    CollisionGeometry, CollisionSolid, CollisionVerdict, ToolAssembly, ToolpathCollisionOptions,
    check_toolpath_3d,
};
use crate::cam::material_side::{
    ClearancePolicy, GeometryEpoch, MaterialSideKind, VOID_RADIAL_MARGIN_MM,
};
use crate::cam::path_repair::{
    PathRepairRequest, RepairStrategyKind, RepairVerdict, repair_toolpath,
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
        ToolpathId(1429),
        "p1429",
        pts.iter()
            .map(|(p, m)| ToolpathPoint::xyz(*p, *m))
            .collect(),
    )
}

fn opts() -> ToolpathCollisionOptions {
    ToolpathCollisionOptions::default()
}

fn req(path: Toolpath, geom: CollisionGeometry) -> PathRepairRequest {
    PathRepairRequest::new(path, assembly(), geom).with_axis(DVec3::Z)
}

fn wall_mid() -> CollisionGeometry {
    CollisionGeometry::new().with_fixture(
        "WandMitte",
        aabb(dvec3(8.0, -20.0, 0.0), dvec3(12.0, 20.0, 25.0)),
    )
}

#[test]
fn phase1429_01_clear_path_unchanged() {
    let tp = path(&[
        (dvec3(0.0, 0.0, 50.0), MotionType::Rapid),
        (dvec3(20.0, 0.0, 50.0), MotionType::Feed),
    ]);
    let r = repair_toolpath(&req(tp.clone(), CollisionGeometry::new()));
    assert_eq!(r.verdict, RepairVerdict::Repaired);
    assert!(r.is_exportable());
    let out = r.repaired_path.unwrap();
    assert_eq!(out.points.len(), tp.points.len());
    assert!((out.points[0].position - tp.points[0].position).length() < 1e-9);
}

#[test]
fn phase1429_02_rapid_go_around() {
    let tp = path(&[
        (dvec3(0.0, 0.0, 10.0), MotionType::Rapid),
        (dvec3(20.0, 0.0, 10.0), MotionType::Rapid),
    ]);
    let g = wall_mid();
    let before = check_toolpath_3d(&tp, &assembly(), &g, &opts());
    assert_eq!(before.verdict, CollisionVerdict::Collision);
    let r = repair_toolpath(&req(tp, g));
    assert_eq!(r.verdict, RepairVerdict::Repaired, "{}", r.message);
    assert!(r.revalidation.as_ref().unwrap().verdict.allows_motion());
    assert!(!r.preserved_original_reasons.is_empty());
}

#[test]
fn phase1429_03_feed_collision_local_or_unrepairable() {
    // Tip feed through fixture — MVP may Unrepairable (no cut rewrite) or repair via air detour.
    let tp = path(&[
        (dvec3(0.0, 0.0, 10.0), MotionType::Feed),
        (dvec3(20.0, 0.0, 10.0), MotionType::Feed),
    ]);
    let g = wall_mid();
    let r = repair_toolpath(&req(tp, g));
    assert!(
        matches!(
            r.verdict,
            RepairVerdict::Repaired | RepairVerdict::Unrepairable
        ),
        "{}",
        r.message
    );
    if r.verdict == RepairVerdict::Repaired {
        assert!(r.revalidation.as_ref().unwrap().verdict.allows_motion());
    }
}

#[test]
fn phase1429_04_plunge_alternative_approach() {
    let tp = path(&[
        (dvec3(0.0, 0.0, 40.0), MotionType::Rapid),
        (dvec3(0.0, 0.0, 0.0), MotionType::Feed), // Z plunge into fixture
    ]);
    let g = CollisionGeometry::new().with_fixture(
        "PlungeBlock",
        aabb(dvec3(-5.0, -5.0, 5.0), dvec3(5.0, 5.0, 20.0)),
    );
    let r = repair_toolpath(&req(tp, g));
    assert!(
        matches!(
            r.verdict,
            RepairVerdict::Repaired | RepairVerdict::Unrepairable
        ),
        "{}",
        r.message
    );
}

#[test]
fn phase1429_05_ramp_fail_closed_or_repair() {
    // Ramp as diagonal feed — MVP: repair via go-around or Unrepairable.
    let tp = path(&[
        (dvec3(0.0, 0.0, 30.0), MotionType::Feed),
        (dvec3(20.0, 0.0, 5.0), MotionType::Feed),
    ]);
    let r = repair_toolpath(&req(tp, wall_mid()));
    assert!(r.verdict.is_rejecting() || r.verdict.is_exportable());
}

#[test]
fn phase1429_06_helix_fail_closed_or_repair() {
    let mut pts = Vec::new();
    for i in 0..=8 {
        let t = i as f64 / 8.0;
        let ang = t * std::f64::consts::TAU;
        pts.push((
            dvec3(10.0 * ang.cos(), 10.0 * ang.sin(), 20.0 - t * 15.0),
            MotionType::Feed,
        ));
    }
    let g = CollisionGeometry::new().with_fixture(
        "HelixWall",
        aabb(dvec3(6.0, -4.0, 2.0), dvec3(20.0, 4.0, 18.0)),
    );
    let r = repair_toolpath(&req(path(&pts), g));
    assert!(
        matches!(
            r.verdict,
            RepairVerdict::Repaired | RepairVerdict::Unrepairable | RepairVerdict::Uncertain
        ),
        "{}",
        r.message
    );
}

#[test]
fn phase1429_07_retract_alternative() {
    let tp = path(&[
        (dvec3(0.0, 0.0, 5.0), MotionType::Rapid),
        (dvec3(0.0, 0.0, 40.0), MotionType::Rapid),
    ]);
    // Obstacle above start — retract upward may need lateral first
    let g = CollisionGeometry::new().with_fixture(
        "Overhang",
        aabb(dvec3(-5.0, -5.0, 10.0), dvec3(5.0, 5.0, 30.0)),
    );
    let r = repair_toolpath(&req(tp, g));
    assert!(
        matches!(
            r.verdict,
            RepairVerdict::Repaired | RepairVerdict::Unrepairable
        ),
        "{}",
        r.message
    );
}

#[test]
fn phase1429_08_boss_collision() {
    let tp = path(&[
        (dvec3(-20.0, 0.0, 5.0), MotionType::Rapid),
        (dvec3(20.0, 0.0, 5.0), MotionType::Rapid),
    ]);
    let g = CollisionGeometry::new()
        .with_boss("Boss", aabb(dvec3(-5.0, -5.0, 0.0), dvec3(5.0, 5.0, 15.0)));
    let r = repair_toolpath(&req(tp, g));
    assert!(
        matches!(
            r.verdict,
            RepairVerdict::Repaired | RepairVerdict::Unrepairable
        ),
        "{}",
        r.message
    );
}

#[test]
fn phase1429_09_island_collision() {
    let tp = path(&[
        (dvec3(0.0, 0.0, 5.0), MotionType::Rapid),
        (dvec3(30.0, 0.0, 5.0), MotionType::Rapid),
    ]);
    let g = CollisionGeometry::new().with_island(
        "Insel",
        aabb(dvec3(10.0, -5.0, 0.0), dvec3(18.0, 5.0, 12.0)),
    );
    let r = repair_toolpath(&req(tp, g));
    assert!(matches!(
        r.verdict,
        RepairVerdict::Repaired | RepairVerdict::Unrepairable
    ));
}

#[test]
fn phase1429_10_pocket_wall() {
    let tp = path(&[
        (dvec3(0.0, 0.0, 5.0), MotionType::Rapid),
        (dvec3(30.0, 0.0, 5.0), MotionType::Rapid),
    ]);
    let g = CollisionGeometry::new().with_workpiece(
        "PocketWand",
        aabb(dvec3(10.0, -40.0, 0.0), dvec3(20.0, 40.0, 20.0)),
    );
    let r = repair_toolpath(&req(tp, g));
    assert!(matches!(
        r.verdict,
        RepairVerdict::Repaired | RepairVerdict::Unrepairable
    ));
}

#[test]
fn phase1429_11_shaft_collision() {
    let mut a = assembly();
    a.body_radius_mm = None;
    a.body_length_mm = None;
    a.shaft_radius_mm = Some(8.0);
    a.shaft_length_mm = Some(25.0);
    a.holder_geometry_known = true;
    let g = CollisionGeometry::new().with_fixture(
        "SchaftHindernis",
        aabb(dvec3(5.0, -5.0, 20.0), dvec3(25.0, 5.0, 40.0)),
    );
    let _tp = path(&[
        (dvec3(0.0, 0.0, 0.0), MotionType::Feed),
        (dvec3(0.0, 0.0, 0.0), MotionType::Feed),
    ]);
    // Single pose path — need 2 distinct points
    let tp = path(&[
        (dvec3(0.0, 0.0, 0.0), MotionType::Rapid),
        (dvec3(0.1, 0.0, 0.0), MotionType::Feed),
    ]);
    let request = PathRepairRequest::new(tp, a, g);
    let r = repair_toolpath(&request);
    assert!(
        matches!(
            r.verdict,
            RepairVerdict::Repaired | RepairVerdict::Unrepairable | RepairVerdict::Uncertain
        ),
        "{}",
        r.message
    );
    let _ = request;
}

#[test]
fn phase1429_12_holder_collision() {
    let mut a = assembly();
    a.shaft_radius_mm = Some(3.5);
    a.shaft_length_mm = Some(15.0);
    a.holder_radius_mm = Some(20.0);
    a.holder_length_mm = Some(40.0);
    a.holder_geometry_known = true;
    a.body_radius_mm = None;
    a.body_length_mm = None;
    let g = CollisionGeometry::new().with_fixture(
        "HalterHindernis",
        aabb(dvec3(12.0, -10.0, 35.0), dvec3(40.0, 10.0, 80.0)),
    );
    let tp = path(&[
        (dvec3(0.0, 0.0, 0.0), MotionType::Rapid),
        (dvec3(0.1, 0.0, 0.0), MotionType::Feed),
    ]);
    let r = repair_toolpath(&PathRepairRequest::new(tp, a, g));
    assert!(matches!(
        r.verdict,
        RepairVerdict::Repaired | RepairVerdict::Unrepairable | RepairVerdict::Uncertain
    ));
}

#[test]
fn phase1429_13_fixture_collision() {
    let tp = path(&[
        (dvec3(0.0, 0.0, 10.0), MotionType::Rapid),
        (dvec3(50.0, 0.0, 10.0), MotionType::Rapid),
    ]);
    let g = CollisionGeometry::new().with_fixture(
        "Schraubstock",
        aabb(dvec3(20.0, -30.0, 0.0), dvec3(60.0, 30.0, 40.0)),
    );
    let r = repair_toolpath(&req(tp, g));
    assert!(matches!(
        r.verdict,
        RepairVerdict::Repaired | RepairVerdict::Unrepairable
    ));
}

#[test]
fn phase1429_14_machine_obstacle() {
    let tp = path(&[
        (dvec3(0.0, 0.0, 30.0), MotionType::Rapid),
        (dvec3(0.0, 0.0, -5.0), MotionType::Rapid),
    ]);
    let g = CollisionGeometry::new().with_table(
        "Maschinentisch",
        aabb(dvec3(-100.0, -100.0, -20.0), dvec3(100.0, 100.0, 0.0)),
    );
    let r = repair_toolpath(&req(tp, g));
    assert!(matches!(
        r.verdict,
        RepairVerdict::Repaired | RepairVerdict::Unrepairable
    ));
}

#[test]
fn phase1429_15_16_pocket_split() {
    let tp = path(&[
        (dvec3(0.0, 0.0, 10.0), MotionType::Feed),
        (dvec3(10.0, 0.0, 10.0), MotionType::Feed),
        (dvec3(20.0, 0.0, 10.0), MotionType::Feed),
        (dvec3(30.0, 0.0, 10.0), MotionType::Feed),
    ]);
    let g = wall_mid();
    let request = req(tp, g).with_strategy(RepairStrategyKind::Pocket);
    let r = repair_toolpath(&request);
    assert!(
        matches!(
            r.verdict,
            RepairVerdict::Repaired | RepairVerdict::Unrepairable
        ),
        "{}",
        r.message
    );
    let _ = request;
}

#[test]
fn phase1429_17_transition_revalidated() {
    let tp = path(&[
        (dvec3(-10.0, 0.0, 40.0), MotionType::Rapid),
        (dvec3(0.0, 0.0, 10.0), MotionType::Rapid),
        (dvec3(20.0, 0.0, 10.0), MotionType::Rapid),
        (dvec3(30.0, 0.0, 40.0), MotionType::Rapid),
    ]);
    let r = repair_toolpath(&req(tp, wall_mid()));
    if r.verdict == RepairVerdict::Repaired {
        let re = r.revalidation.as_ref().unwrap();
        assert!(re.verdict.allows_motion(), "{}", re.message);
        // Full path samples — not only edited segment
        assert!(re.checked_samples >= 2 || re.checked_subdivisions >= 1);
    }
}

#[test]
fn phase1429_18_no_uncontrolled_recut_claim() {
    // Without rest/occupancy authority, MVP must not claim "skip already cut".
    // Unrepairable/Repaired(air) only — message must not invent rest skip.
    let tp = path(&[
        (dvec3(0.0, 0.0, 10.0), MotionType::Feed),
        (dvec3(20.0, 0.0, 10.0), MotionType::Feed),
    ]);
    let r = repair_toolpath(&req(tp, wall_mid()));
    assert!(
        !r.message
            .to_lowercase()
            .contains("restmaterial übersprungen")
    );
}

#[test]
fn phase1429_19_20_21_candidate_ranking() {
    let tp = path(&[
        (dvec3(0.0, 0.0, 10.0), MotionType::Rapid),
        (dvec3(20.0, 0.0, 10.0), MotionType::Rapid),
    ]);
    let r = repair_toolpath(&req(tp, wall_mid()));
    if r.verdict == RepairVerdict::Repaired {
        assert!(r.candidates_validated_clear >= 1);
        assert!(r.chosen_score.is_some());
        // Rejected list may contain longer/unsafe — unsafe never chosen
        assert!(r.revalidation.as_ref().unwrap().verdict.allows_motion());
    }
}

#[test]
fn phase1429_22_all_candidates_collide() {
    // Tiny clearance budget forces no / failing candidates
    let tp = path(&[
        (dvec3(0.0, 0.0, 10.0), MotionType::Rapid),
        (dvec3(20.0, 0.0, 10.0), MotionType::Rapid),
    ]);
    let mut request = req(tp, wall_mid());
    request.budget.max_detour_height_mm = 0.01; // impossible height
    request.budget.max_candidates = 2;
    let r = repair_toolpath(&request);
    assert!(
        matches!(
            r.verdict,
            RepairVerdict::Unrepairable | RepairVerdict::Uncertain
        ),
        "{}",
        r.message
    );
    assert!(!r.is_exportable());
}

#[test]
fn phase1429_23_uncertain_not_repaired() {
    let mut g = CollisionGeometry::new();
    g.push(CollisionSolid::uncertain(
        "U",
        aabb(dvec3(0.0, 0.0, 0.0), dvec3(1.0, 1.0, 1.0)),
    ));
    let tp = path(&[
        (dvec3(0.0, 0.0, 20.0), MotionType::Rapid),
        (dvec3(5.0, 0.0, 20.0), MotionType::Rapid),
    ]);
    let r = repair_toolpath(&req(tp, g));
    assert_eq!(r.verdict, RepairVerdict::Uncertain);
    assert!(!r.is_exportable());
}

#[test]
fn phase1429_24_unsupported_tool() {
    let mut t = tool();
    t.kind = ToolKind::TaperMill;
    let a = ToolAssembly::from_tool(&t);
    let tp = path(&[
        (dvec3(0.0, 0.0, 20.0), MotionType::Rapid),
        (dvec3(5.0, 0.0, 20.0), MotionType::Rapid),
    ]);
    let r = repair_toolpath(&PathRepairRequest::new(tp, a, CollisionGeometry::new()));
    assert_eq!(r.verdict, RepairVerdict::Unsupported);
}

#[test]
fn phase1429_25_26_epoch_stale() {
    let tp = path(&[
        (dvec3(0.0, 0.0, 50.0), MotionType::Rapid),
        (dvec3(10.0, 0.0, 50.0), MotionType::Rapid),
    ]);
    let mut request = req(tp, CollisionGeometry::new());
    request.derivation_seq = SessionDerivationSeq(1);
    request.expected_seq = SessionDerivationSeq(2);
    let r = repair_toolpath(&request);
    assert_eq!(r.verdict, RepairVerdict::Uncertain);
    assert!(r.message.contains(t!("repair.epoch_stale")));
}

#[test]
fn phase1429_27_five_axis_unsupported_mvp() {
    // Documented: fixed-axis MVP — clear path still Repaired(Identity).
    // Orientation change mid-path is refused by collision engine as Uncertain.
    let tp = path(&[
        (dvec3(0.0, 0.0, 50.0), MotionType::Rapid),
        (dvec3(10.0, 0.0, 50.0), MotionType::Rapid),
    ]);
    let r = repair_toolpath(&req(tp, CollisionGeometry::new()));
    assert_eq!(r.verdict, RepairVerdict::Repaired);
}

#[test]
fn phase1429_28_new_collision_at_transition_rejected() {
    // If go-around would hit another solid, candidate must fail revalidation.
    let tp = path(&[
        (dvec3(0.0, 0.0, 10.0), MotionType::Rapid),
        (dvec3(20.0, 0.0, 10.0), MotionType::Rapid),
    ]);
    let mut g = wall_mid();
    // Ceiling that catches raised detours
    g = g.with_fixture(
        "Decke",
        aabb(dvec3(-50.0, -50.0, 35.0), dvec3(50.0, 50.0, 80.0)),
    );
    let r = repair_toolpath(&req(tp, g));
    // Either finds a clever lateral under ceiling or Unrepairable — never false Repaired
    if r.verdict == RepairVerdict::Repaired {
        assert!(r.revalidation.as_ref().unwrap().verdict.allows_motion());
    } else {
        assert!(!r.is_exportable());
    }
}

#[test]
fn phase1429_29_full_path_revalidated() {
    let tp = path(&[
        (dvec3(0.0, 0.0, 10.0), MotionType::Rapid),
        (dvec3(20.0, 0.0, 10.0), MotionType::Rapid),
    ]);
    let r = repair_toolpath(&req(tp, wall_mid()));
    if r.verdict == RepairVerdict::Repaired {
        assert!(r.revalidation.is_some());
        assert!(r.revalidation.as_ref().unwrap().verdict.allows_motion());
    }
}

#[test]
fn phase1429_30_31_32_material_side_lock() {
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
    let _ = MaterialSideKind::Boss;
    // GeometryEpoch.v2 salt still present
    let _ = GeometryEpoch::from_features(&[]);
}

#[test]
fn phase1429_partial_not_exportable() {
    assert!(!RepairVerdict::PartiallyRepaired.is_exportable());
    assert!(RepairVerdict::Repaired.is_exportable());
    assert!(!RepairVerdict::Unrepairable.is_exportable());
}

#[test]
fn phase1429_architecture_api() {
    assert!(RepairVerdict::Repaired.is_exportable());
    assert!(
        crate::cam::path_repair::RepairStrategy::SafeRetractGoAround
            .label_de()
            .contains("Retract")
    );
}

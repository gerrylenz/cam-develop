//! Phase 14.28 — 3D tool / shaft / holder collision along full toolpath motion.
#![cfg(test)]

use crate::cam::collision::{
    CollisionGeometry, CollisionQuery, CollisionTolerances, CollisionVerdict, MotionContext,
    ToolAssembly, ToolPose3d, ToolpathCollisionOptions, check_query, check_toolpath_3d,
    tip_segment_hits_expanded_aabb,
};
use crate::cam::material_side::{
    ClearancePolicy, GeometryEpoch, MaterialSideIndex, MaterialSideKind, VOID_RADIAL_MARGIN_MM,
};
use crate::cam::tool::{CuttingToolSpec, ToolKind};
use crate::cam::toolpath::{MotionType, Toolpath, ToolpathPoint};
use crate::geometry::bounding_box::Aabb;
use crate::scene::object_id::{ToolId, ToolpathId};
use glam::{DVec3, dvec3};

fn aabb(min: DVec3, max: DVec3) -> Aabb {
    Aabb { min, max }
}

fn tool_flat(d: f64) -> CuttingToolSpec {
    let mut t = CuttingToolSpec::end_mill(ToolId(1), "EM", d);
    t.kind = ToolKind::EndMill;
    t.corner_radius = 0.0;
    t.flute_length = d * 3.0;
    t.overall_length = d * 10.0;
    t
}

fn tool_ball(d: f64) -> CuttingToolSpec {
    let mut t = tool_flat(d);
    t.kind = ToolKind::BallMill;
    t.corner_radius = d * 0.5;
    t.name = "Ball".into();
    t
}

fn tool_bull(d: f64) -> CuttingToolSpec {
    let mut t = tool_flat(d);
    t.kind = ToolKind::BullNose;
    t.corner_radius = d * 0.2;
    t.name = "Bull".into();
    t
}

fn tool_face(d: f64) -> CuttingToolSpec {
    CuttingToolSpec::face_mill(ToolId(2), "Face", d)
}

fn tool_drill(d: f64) -> CuttingToolSpec {
    CuttingToolSpec::drill(ToolId(3), "Drill", d)
}

fn assembly_explicit(
    tool: &CuttingToolSpec,
    shaft_r: f64,
    shaft_l: f64,
    holder_r: f64,
    holder_l: f64,
) -> ToolAssembly {
    let mut a = ToolAssembly::from_tool(tool);
    a.body_radius_mm = None;
    a.body_length_mm = None;
    a.shaft_radius_mm = Some(shaft_r);
    a.shaft_length_mm = Some(shaft_l);
    a.holder_radius_mm = Some(holder_r);
    a.holder_length_mm = Some(holder_l);
    a.holder_geometry_known = true;
    a.overall_length_mm = a.flute_length_mm + shaft_l + holder_l;
    a
}

fn empty_air() -> CollisionGeometry {
    CollisionGeometry::new()
}

fn path_line(points: &[(DVec3, MotionType)]) -> Toolpath {
    let pts: Vec<_> = points
        .iter()
        .map(|(p, m)| ToolpathPoint::xyz(*p, *m))
        .collect();
    Toolpath::new(ToolpathId(1428), "phase1428", pts)
}

fn opts() -> ToolpathCollisionOptions {
    ToolpathCollisionOptions::default()
}

// ── 1–5: cutter families clear in free space ────────────────────────────────

#[test]
fn phase1428_01_flat_end_mill_clear() {
    let a = ToolAssembly::from_tool(&tool_flat(10.0));
    let g = empty_air();
    let tp = path_line(&[
        (dvec3(0.0, 0.0, 50.0), MotionType::Rapid),
        (dvec3(20.0, 0.0, 50.0), MotionType::Feed),
    ]);
    let r = check_toolpath_3d(&tp, &a, &g, &opts());
    assert_eq!(r.verdict, CollisionVerdict::Clear, "{}", r.message);
}

#[test]
fn phase1428_02_ball_nose_clear() {
    let a = ToolAssembly::from_tool(&tool_ball(10.0));
    let r = check_toolpath_3d(
        &path_line(&[
            (dvec3(0.0, 0.0, 40.0), MotionType::Rapid),
            (dvec3(10.0, 0.0, 40.0), MotionType::Feed),
        ]),
        &a,
        &empty_air(),
        &opts(),
    );
    assert_eq!(r.verdict, CollisionVerdict::Clear, "{}", r.message);
}

#[test]
fn phase1428_03_bull_nose_clear() {
    let a = ToolAssembly::from_tool(&tool_bull(10.0));
    let r = check_toolpath_3d(
        &path_line(&[
            (dvec3(0.0, 0.0, 40.0), MotionType::Rapid),
            (dvec3(10.0, 0.0, 40.0), MotionType::Feed),
        ]),
        &a,
        &empty_air(),
        &opts(),
    );
    assert_eq!(r.verdict, CollisionVerdict::Clear, "{}", r.message);
}

#[test]
fn phase1428_04_face_mill_clear() {
    let a = ToolAssembly::from_tool(&tool_face(50.0));
    let r = check_toolpath_3d(
        &path_line(&[
            (dvec3(0.0, 0.0, 30.0), MotionType::Rapid),
            (dvec3(40.0, 0.0, 30.0), MotionType::Feed),
        ]),
        &a,
        &empty_air(),
        &opts(),
    );
    assert_eq!(r.verdict, CollisionVerdict::Clear, "{}", r.message);
}

#[test]
fn phase1428_05_drill_clear() {
    let a = ToolAssembly::from_tool(&tool_drill(8.0));
    let r = check_toolpath_3d(
        &path_line(&[
            (dvec3(0.0, 0.0, 40.0), MotionType::Rapid),
            (dvec3(0.0, 0.0, 5.0), MotionType::Feed),
        ]),
        &a,
        &empty_air(),
        &opts(),
    );
    assert_eq!(r.verdict, CollisionVerdict::Clear, "{}", r.message);
}

// ── 6–8: body / shaft / holder collide ──────────────────────────────────────

#[test]
fn phase1428_06_tool_body_collides() {
    let mut a = ToolAssembly::from_tool(&tool_flat(6.0));
    a.body_radius_mm = Some(8.0);
    a.body_length_mm = Some(10.0);
    a.shaft_radius_mm = None;
    a.shaft_length_mm = None;
    a.holder_radius_mm = Some(12.0);
    a.holder_length_mm = Some(20.0);
    a.holder_geometry_known = true;
    // Obstacle beside tip but intersecting body cylinder above flute
    let g = CollisionGeometry::new().with_fixture(
        "Körperhindernis",
        aabb(dvec3(5.0, -5.0, 10.0), dvec3(15.0, 5.0, 25.0)),
    );
    let q = CollisionQuery::pose(
        &a,
        &g,
        ToolPose3d::new(dvec3(0.0, 0.0, 0.0), DVec3::Z),
        MotionContext::Feed,
    );
    let r = check_query(&q);
    assert_eq!(r.verdict, CollisionVerdict::Collision, "{}", r.message);
    assert!(
        r.hits
            .iter()
            .any(|h| matches!(h.tool_part, crate::cam::collision::AssemblyPart::ToolBody))
    );
}

#[test]
fn phase1428_07_shaft_collides() {
    let a = assembly_explicit(&tool_flat(6.0), 5.0, 20.0, 12.0, 25.0);
    // Shaft starts at z=flute=18; obstacle at radial offset hitting shaft only
    let g = CollisionGeometry::new().with_fixture(
        "Schafthindernis",
        aabb(dvec3(4.0, -5.0, 20.0), dvec3(20.0, 5.0, 35.0)),
    );
    let q = CollisionQuery::pose(
        &a,
        &g,
        ToolPose3d::new(dvec3(0.0, 0.0, 0.0), DVec3::Z),
        MotionContext::Feed,
    );
    let r = check_query(&q);
    assert_eq!(r.verdict, CollisionVerdict::Collision, "{}", r.message);
    assert!(
        r.hits
            .iter()
            .any(|h| matches!(h.tool_part, crate::cam::collision::AssemblyPart::Shaft))
    );
}

#[test]
fn phase1428_08_holder_collides() {
    let a = assembly_explicit(&tool_flat(6.0), 3.5, 15.0, 18.0, 30.0);
    // Holder above shaft — large radius hits fixture
    let g = CollisionGeometry::new().with_fixture(
        "Halterhindernis",
        aabb(dvec3(10.0, -10.0, 35.0), dvec3(40.0, 10.0, 70.0)),
    );
    let q = CollisionQuery::pose(
        &a,
        &g,
        ToolPose3d::new(dvec3(0.0, 0.0, 0.0), DVec3::Z),
        MotionContext::Feed,
    );
    let r = check_query(&q);
    assert_eq!(r.verdict, CollisionVerdict::Collision, "{}", r.message);
    assert!(
        r.hits
            .iter()
            .any(|h| matches!(h.tool_part, crate::cam::collision::AssemblyPart::Holder))
    );
}

// ── 9–11: pocket wall ───────────────────────────────────────────────────────

#[test]
fn phase1428_09_tool_hits_pocket_wall() {
    let a = ToolAssembly::from_tool(&tool_flat(10.0));
    let wall = aabb(dvec3(20.0, -50.0, -5.0), dvec3(40.0, 50.0, 20.0));
    let g = CollisionGeometry::new().with_workpiece("PocketWand", wall);
    let tp = path_line(&[
        (dvec3(0.0, 0.0, 5.0), MotionType::Feed),
        (dvec3(25.0, 0.0, 5.0), MotionType::Feed), // tip into wall
    ]);
    let mut o = opts();
    o.allow_cutting_engagement = false; // wall = workpiece reject
    let r = check_toolpath_3d(&tp, &a, &g, &o);
    assert_eq!(r.verdict, CollisionVerdict::Collision, "{}", r.message);
}

#[test]
fn phase1428_10_shaft_hits_pocket_wall() {
    let a = assembly_explicit(&tool_flat(6.0), 8.0, 25.0, 15.0, 30.0);
    // Narrow pocket: tip Ø6 clear at center; shaft Ø16 hits wall
    let wall = aabb(dvec3(5.0, -30.0, 10.0), dvec3(30.0, 30.0, 40.0));
    let g = CollisionGeometry::new().with_workpiece("PocketWandSchaft", wall);
    let q = CollisionQuery::pose(
        &a,
        &g,
        ToolPose3d::new(dvec3(0.0, 0.0, 0.0), DVec3::Z),
        MotionContext::Feed,
    )
    .with_allow_cutting(false);
    let r = check_query(&q);
    assert_eq!(r.verdict, CollisionVerdict::Collision, "{}", r.message);
    assert!(
        r.hits
            .iter()
            .any(|h| matches!(h.tool_part, crate::cam::collision::AssemblyPart::Shaft))
    );
}

#[test]
fn phase1428_11_holder_hits_pocket_wall() {
    let a = assembly_explicit(&tool_flat(6.0), 3.5, 10.0, 20.0, 40.0);
    let wall = aabb(dvec3(12.0, -40.0, 20.0), dvec3(50.0, 40.0, 80.0));
    let g = CollisionGeometry::new().with_workpiece("PocketWandHalter", wall);
    let q = CollisionQuery::pose(
        &a,
        &g,
        ToolPose3d::new(dvec3(0.0, 0.0, 0.0), DVec3::Z),
        MotionContext::Feed,
    );
    let r = check_query(&q);
    assert_eq!(r.verdict, CollisionVerdict::Collision, "{}", r.message);
    assert!(
        r.hits
            .iter()
            .any(|h| matches!(h.tool_part, crate::cam::collision::AssemblyPart::Holder))
    );
}

// ── 12–16: boss / island / vise / clamp / table ─────────────────────────────

#[test]
fn phase1428_12_boss_collision() {
    let a = ToolAssembly::from_tool(&tool_flat(8.0));
    let g = CollisionGeometry::new()
        .with_boss("Boss", aabb(dvec3(-5.0, -5.0, 0.0), dvec3(5.0, 5.0, 15.0)));
    let tp = path_line(&[
        (dvec3(-20.0, 0.0, 5.0), MotionType::Feed),
        (dvec3(20.0, 0.0, 5.0), MotionType::Feed),
    ]);
    let r = check_toolpath_3d(&tp, &a, &g, &opts());
    assert_eq!(r.verdict, CollisionVerdict::Collision, "{}", r.message);
}

#[test]
fn phase1428_13_material_island_collision() {
    let a = ToolAssembly::from_tool(&tool_flat(8.0));
    let g = CollisionGeometry::new()
        .with_island("Insel", aabb(dvec3(8.0, -4.0, 0.0), dvec3(16.0, 4.0, 10.0)));
    let tp = path_line(&[
        (dvec3(0.0, 0.0, 3.0), MotionType::Feed),
        (dvec3(20.0, 0.0, 3.0), MotionType::Feed),
    ]);
    let r = check_toolpath_3d(&tp, &a, &g, &opts());
    assert_eq!(r.verdict, CollisionVerdict::Collision, "{}", r.message);
}

#[test]
fn phase1428_14_vise_collision() {
    let a = ToolAssembly::from_tool(&tool_flat(10.0));
    let g = CollisionGeometry::new().with_fixture(
        "Schraubstock",
        aabb(dvec3(30.0, -40.0, 0.0), dvec3(80.0, 40.0, 50.0)),
    );
    let tp = path_line(&[
        (dvec3(0.0, 0.0, 10.0), MotionType::Feed),
        (dvec3(50.0, 0.0, 10.0), MotionType::Feed),
    ]);
    let r = check_toolpath_3d(&tp, &a, &g, &opts());
    assert_eq!(r.verdict, CollisionVerdict::Collision, "{}", r.message);
}

#[test]
fn phase1428_15_clamp_collision() {
    let a = ToolAssembly::from_tool(&tool_flat(8.0));
    let g = CollisionGeometry::new().with_fixture(
        "Spannpratze",
        aabb(dvec3(-5.0, 20.0, 5.0), dvec3(5.0, 40.0, 25.0)),
    );
    let tp = path_line(&[
        (dvec3(0.0, 0.0, 15.0), MotionType::Feed),
        (dvec3(0.0, 30.0, 15.0), MotionType::Feed),
    ]);
    let r = check_toolpath_3d(&tp, &a, &g, &opts());
    assert_eq!(r.verdict, CollisionVerdict::Collision, "{}", r.message);
}

#[test]
fn phase1428_16_machine_table_collision() {
    let a = ToolAssembly::from_tool(&tool_flat(10.0));
    let g = CollisionGeometry::new().with_table(
        "Maschinentisch",
        aabb(dvec3(-100.0, -100.0, -20.0), dvec3(100.0, 100.0, 0.0)),
    );
    let tp = path_line(&[
        (dvec3(0.0, 0.0, 30.0), MotionType::Rapid),
        (dvec3(0.0, 0.0, -5.0), MotionType::Rapid), // into table
    ]);
    let r = check_toolpath_3d(&tp, &a, &g, &opts());
    assert_eq!(r.verdict, CollisionVerdict::Collision, "{}", r.message);
}

// ── 17–22: tilted / feed / rapid / plunge / helix / mid-path ────────────────

#[test]
fn phase1428_17_tilted_pose_collision() {
    let a = ToolAssembly::from_tool(&tool_flat(8.0));
    let g = CollisionGeometry::new().with_fixture(
        "Hindernis",
        aabb(dvec3(5.0, -5.0, 5.0), dvec3(25.0, 5.0, 25.0)),
    );
    let axis = dvec3(0.3, 0.0, 1.0).normalize();
    let q = CollisionQuery::pose(
        &a,
        &g,
        ToolPose3d::new(dvec3(0.0, 0.0, 0.0), axis),
        MotionContext::Feed,
    );
    let r = check_query(&q);
    assert_eq!(r.verdict, CollisionVerdict::Collision, "{}", r.message);
}

#[test]
fn phase1428_18_linear_feed_collision() {
    let a = ToolAssembly::from_tool(&tool_flat(8.0));
    let g = CollisionGeometry::new().with_fixture(
        "FeedHindernis",
        aabb(dvec3(8.0, -5.0, 0.0), dvec3(20.0, 5.0, 15.0)),
    );
    let tp = path_line(&[
        (dvec3(0.0, 0.0, 5.0), MotionType::Feed),
        (dvec3(30.0, 0.0, 5.0), MotionType::Feed),
    ]);
    let r = check_toolpath_3d(&tp, &a, &g, &opts());
    assert_eq!(r.verdict, CollisionVerdict::Collision, "{}", r.message);
}

#[test]
fn phase1428_19_rapid_collision() {
    let a = ToolAssembly::from_tool(&tool_flat(8.0));
    let g = CollisionGeometry::new().with_fixture(
        "RapidHindernis",
        aabb(dvec3(-5.0, -5.0, 10.0), dvec3(5.0, 5.0, 30.0)),
    );
    let tp = path_line(&[
        (dvec3(0.0, 0.0, 50.0), MotionType::Rapid),
        (dvec3(0.0, 0.0, 0.0), MotionType::Rapid),
    ]);
    let r = check_toolpath_3d(&tp, &a, &g, &opts());
    assert_eq!(r.verdict, CollisionVerdict::Collision, "{}", r.message);
}

#[test]
fn phase1428_20_plunge_collision() {
    let a = ToolAssembly::from_tool(&tool_flat(8.0));
    let g = CollisionGeometry::new().with_fixture(
        "PlungeHindernis",
        aabb(dvec3(-5.0, -5.0, 5.0), dvec3(5.0, 5.0, 20.0)),
    );
    // Plunge modelled as Feed with MotionContext::Plunge via query
    let q = CollisionQuery::segment(
        &a,
        &g,
        ToolPose3d::new(dvec3(0.0, 0.0, 40.0), DVec3::Z),
        ToolPose3d::new(dvec3(0.0, 0.0, 0.0), DVec3::Z),
        MotionContext::Plunge,
    );
    let r = check_query(&q);
    assert_eq!(r.verdict, CollisionVerdict::Collision, "{}", r.message);
}

#[test]
fn phase1428_21_helix_entry_collision() {
    let a = ToolAssembly::from_tool(&tool_flat(8.0));
    let g = CollisionGeometry::new().with_fixture(
        "HelixHindernis",
        aabb(dvec3(6.0, -4.0, 2.0), dvec3(20.0, 4.0, 18.0)),
    );
    // Approximate helix as several linear chords
    let mut pts = Vec::new();
    for i in 0..=16 {
        let t = i as f64 / 16.0;
        let ang = t * std::f64::consts::TAU * 2.0;
        let r = 10.0;
        pts.push((
            dvec3(r * ang.cos(), r * ang.sin(), 20.0 - t * 20.0),
            MotionType::Feed,
        ));
    }
    let tp = path_line(&pts);
    let o = opts();
    // Helix context on segments via default Feed — obstacle still hit
    let r = check_toolpath_3d(&tp, &a, &g, &o);
    assert_eq!(r.verdict, CollisionVerdict::Collision, "{}", r.message);
    let _ = o;
}

#[test]
fn phase1428_22_midpath_collision_clear_endpoints() {
    // Classic: both endpoints clear above a block; mid-path dips through it.
    let a = ToolAssembly::from_tool(&tool_flat(6.0));
    let block = aabb(dvec3(-10.0, -10.0, 5.0), dvec3(10.0, 10.0, 15.0));
    let _g = CollisionGeometry::new().with_fixture("Mittelblock", block);
    let _p0 = dvec3(0.0, 0.0, 30.0);
    let _p1 = dvec3(0.0, 0.0, 0.0); // ends below; wait — end is NOT clear
    // Better: horizontal path over a tall thin wall between two clear points
    let wall = aabb(dvec3(8.0, -20.0, 0.0), dvec3(12.0, 20.0, 25.0));
    let g = CollisionGeometry::new().with_fixture("WandMitte", wall);
    let p0 = dvec3(0.0, 0.0, 10.0);
    let p1 = dvec3(20.0, 0.0, 10.0);
    // Endpoints: tip at x=0 and x=20, wall at x=8..12 — endpoints clear for Ø6
    assert!(tip_segment_hits_expanded_aabb(p0, p0, &wall, 3.0).is_none());
    assert!(tip_segment_hits_expanded_aabb(p1, p1, &wall, 3.0).is_none());
    assert!(tip_segment_hits_expanded_aabb(p0, p1, &wall, 3.0).is_some());
    let tp = path_line(&[(p0, MotionType::Feed), (p1, MotionType::Feed)]);
    let r = check_toolpath_3d(&tp, &a, &g, &opts());
    assert_eq!(r.verdict, CollisionVerdict::Collision, "{}", r.message);
    let _ = (block, g, p0, p1);
}

// ── 23–26: tolerance / incomplete / unknown / uncertain B-Rep ───────────────

#[test]
fn phase1428_23_short_move_near_tolerance() {
    let a = ToolAssembly::from_tool(&tool_flat(10.0));
    let g = empty_air();
    let tol = CollisionTolerances {
        collision_tol_mm: 0.01,
        ..Default::default()
    };
    let q = CollisionQuery::segment(
        &a,
        &g,
        ToolPose3d::new(dvec3(0.0, 0.0, 10.0), DVec3::Z),
        ToolPose3d::new(dvec3(0.02, 0.0, 10.0), DVec3::Z),
        MotionContext::Feed,
    )
    .with_tolerances(tol);
    let r = check_query(&q);
    assert_eq!(r.verdict, CollisionVerdict::Clear, "{}", r.message);
}

#[test]
fn phase1428_24_incomplete_tool_geometry() {
    // diameter ≤ 0 must not be silently treated as a default Clear cylinder.
    let mut t = tool_flat(10.0);
    t.diameter = 0.0;
    t.flute_length = 0.0;
    let a = ToolAssembly::from_tool(&t);
    assert!(!a.cutting_geometry_supported());
    let r = check_toolpath_3d(
        &path_line(&[
            (dvec3(0.0, 0.0, 10.0), MotionType::Feed),
            (dvec3(5.0, 0.0, 10.0), MotionType::Feed),
        ]),
        &a,
        &empty_air(),
        &opts(),
    );
    assert!(
        matches!(
            r.verdict,
            CollisionVerdict::Unsupported | CollisionVerdict::Uncertain
        ),
        "{}",
        r.message
    );
}

/// A taper mill is known when its cone lies within its Ø; not when the Ø is
/// the tip's (wider above) or the angle is missing.
#[test]
fn taper_mill_within_its_diameter_is_modelled() {
    let mut t = tool_flat(3.175);
    t.kind = ToolKind::TaperMill;
    t.corner_radius = 0.25;
    t.flute_length = 15.0;
    assert!(ToolAssembly::from_tool(&t).family.is_none(), "no angle");
    t.tip_angle_deg = Some(5.0);
    assert!(ToolAssembly::from_tool(&t).cutting_geometry_supported());
    t.tip_angle_deg = Some(10.0);
    assert!(ToolAssembly::from_tool(&t).family.is_none(), "wider than its diameter");
}

#[test]
fn phase1428_25_unknown_tool_component() {
    let mut t = tool_flat(10.0);
    t.kind = ToolKind::TaperMill; // unsupported family for Clear
    let a = ToolAssembly::from_tool(&t);
    assert!(a.family.is_none());
    let r = check_toolpath_3d(
        &path_line(&[
            (dvec3(0.0, 0.0, 10.0), MotionType::Feed),
            (dvec3(5.0, 0.0, 10.0), MotionType::Feed),
        ]),
        &a,
        &empty_air(),
        &opts(),
    );
    assert_eq!(r.verdict, CollisionVerdict::Unsupported, "{}", r.message);
}

#[test]
fn phase1428_26_uncertain_brep_partner() {
    let a = ToolAssembly::from_tool(&tool_flat(8.0));
    let mut g = CollisionGeometry::new();
    g.push(crate::cam::collision::CollisionSolid::uncertain(
        "Unsicher",
        aabb(dvec3(0.0, 0.0, 0.0), dvec3(1.0, 1.0, 1.0)),
    ));
    let r = check_toolpath_3d(
        &path_line(&[
            (dvec3(0.0, 0.0, 20.0), MotionType::Feed),
            (dvec3(5.0, 0.0, 20.0), MotionType::Feed),
        ]),
        &a,
        &g,
        &opts(),
    );
    assert_eq!(r.verdict, CollisionVerdict::Uncertain, "{}", r.message);
}

// ── 27–29: through-hole shaft clearance / deep pocket holder ────────────────

#[test]
fn phase1428_27_through_hole_insufficient_shaft_clearance() {
    // Through-hole is NOT a free pass for shaft: shaft wider than hole wall gap.
    let a = assembly_explicit(&tool_flat(6.0), 9.0, 40.0, 15.0, 30.0);
    // Hole wall ring approximated as boss/workpiece beside hole at shaft height
    let wall = aabb(dvec3(5.0, -20.0, 15.0), dvec3(30.0, 20.0, 50.0));
    let g = CollisionGeometry::new().with_workpiece("Bohrungswand", wall);
    let q = CollisionQuery::pose(
        &a,
        &g,
        ToolPose3d::new(dvec3(0.0, 0.0, 0.0), DVec3::Z),
        MotionContext::Feed,
    )
    .with_allow_cutting(true); // cutting allowed; shaft still rejects
    let r = check_query(&q);
    assert_eq!(r.verdict, CollisionVerdict::Collision, "{}", r.message);
    assert!(
        r.hits
            .iter()
            .any(|h| matches!(h.tool_part, crate::cam::collision::AssemblyPart::Shaft))
    );
}

#[test]
fn phase1428_28_through_hole_sufficient_shaft_clearance() {
    let a = assembly_explicit(&tool_flat(6.0), 3.2, 40.0, 12.0, 30.0);
    // Wall far enough that shaft Ø6.4 clears
    let wall = aabb(dvec3(20.0, -20.0, 15.0), dvec3(40.0, 20.0, 50.0));
    let g = CollisionGeometry::new().with_workpiece("BohrungswandFrei", wall);
    let q = CollisionQuery::pose(
        &a,
        &g,
        ToolPose3d::new(dvec3(0.0, 0.0, 0.0), DVec3::Z),
        MotionContext::Feed,
    );
    let r = check_query(&q);
    assert_eq!(r.verdict, CollisionVerdict::Clear, "{}", r.message);
}

#[test]
fn phase1428_29_holder_clearance_deep_pocket() {
    let a = assembly_explicit(&tool_flat(6.0), 3.5, 20.0, 25.0, 40.0);
    // Deep pocket walls close in at holder height → reject
    let wall = aabb(dvec3(10.0, -40.0, 30.0), dvec3(50.0, 40.0, 90.0));
    let g = CollisionGeometry::new().with_workpiece("TiefeTasche", wall);
    let q = CollisionQuery::pose(
        &a,
        &g,
        ToolPose3d::new(dvec3(0.0, 0.0, 0.0), DVec3::Z),
        MotionContext::Feed,
    );
    let r = check_query(&q);
    assert_eq!(r.verdict, CollisionVerdict::Collision, "{}", r.message);
    assert!(
        r.hits
            .iter()
            .any(|h| matches!(h.tool_part, crate::cam::collision::AssemblyPart::Holder))
    );
}

// ── 30: geometry epoch / cache invalidation (material_side untouched) ───────

#[test]
fn phase1428_30_geometry_epoch_and_margin_untouched() {
    assert_eq!(VOID_RADIAL_MARGIN_MM, 0.75);
    // Epoch fingerprint still uses GeometryEpoch.v2 salt (see identity.rs).
    let e_empty = GeometryEpoch::from_features(&[]);
    let mut idx = MaterialSideIndex::new(e_empty);
    assert!(idx.is_valid_for(&[]));
    idx.ensure_epoch(&[]); // no-op when compatible
    assert_eq!(idx.epoch, e_empty);
    // ClearancePolicy kinds unchanged — collision must not redefine classification
    let _ = ClearancePolicy::Contour {
        tool_diameter_mm: 10.0,
        engagement_depth_mm: 5.0,
    };
    let _ = MaterialSideKind::ThroughHole;
    let _ = MaterialSideKind::Boss;
}

#[test]
fn phase1428_architecture_api_surface() {
    // Façade types exist and map Clear ≠ AllowedCut ≠ Collision
    assert!(CollisionVerdict::Clear.allows_motion());
    assert!(CollisionVerdict::AllowedCut.allows_motion());
    assert!(CollisionVerdict::Collision.is_rejecting());
    assert!(CollisionVerdict::Uncertain.is_rejecting());
    assert!(CollisionVerdict::Unsupported.is_rejecting());
}

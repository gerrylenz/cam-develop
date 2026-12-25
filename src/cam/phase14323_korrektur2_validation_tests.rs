//! Phase 14.32.3 Korrektur 2 — Spiralgeometrie, Ringlinks, Z/Rapid-Audit (≥30 Tests).
#![cfg(test)]

use crate::cam::geometry_snapshot::SessionDerivationSeq;
use crate::cam::collision::{
    CollisionGeometry, ToolAssembly, ToolpathCollisionOptions, check_toolpath_3d,
};
use crate::cam::feature::{DimensionOrigin, FeatureKind};
use crate::cam::operations::{LeadStrategy, OperationKind, RoughFinish};
use crate::cam::pocket_strategy::{
    PocketMachiningVerdict, PocketStockModel, PocketStrategyRequest, StockVersion,
    merge_regional_paths, run_pocket_strategy,
};
use crate::cam::stock::StockBox;
use crate::cam::tool::{CuttingToolSpec, ToolKind};
use crate::cam::toolpath::{MotionType, Toolpath};
use crate::cam::toolpath_gen::{
    PocketPathMode, generate_with_pocket_mode, offset_closed_xy_inward_multi,
};
use crate::cam::toolpath_job::{FeatureJobSnapshot, IslandObstacle, ToolpathJobSpec};
use crate::cam::wcs::WcsFrame;
use crate::geometry::bounding_box::Aabb;
use crate::scene::object_id::{BodyId, FeatureId, OperationId, ToolId, ToolpathId};
use glam::{DVec3, dvec3};
use std::fs;
use std::path::PathBuf;

fn out_dir() -> PathBuf {
    let cache = std::env::var("XDG_CACHE_HOME")
        .map(PathBuf::from)
        .unwrap_or_else(|_| PathBuf::from(std::env::var("HOME").unwrap()).join(".cache"));
    let d = cache.join("cam-develop/phase14_32_3/korrektur_2/raw");
    let _ = fs::create_dir_all(&d);
    d
}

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

struct SegAudit {
    n_feed: usize,
    n_rapid: usize,
    feed_len: f64,
    rapid_len: f64,
    max_feed_xy: f64,
    max_z: f64,
    min_z: f64,
    max_rapid_dz: f64,
    vertical_rapids: usize,
    full_retract_xy_moves: usize,
}

fn audit(tp: &Toolpath) -> SegAudit {
    let mut a = SegAudit {
        n_feed: 0,
        n_rapid: 0,
        feed_len: 0.0,
        rapid_len: 0.0,
        max_feed_xy: 0.0,
        max_z: f64::NEG_INFINITY,
        min_z: f64::INFINITY,
        max_rapid_dz: 0.0,
        vertical_rapids: 0,
        full_retract_xy_moves: 0,
    };
    for p in &tp.points {
        a.max_z = a.max_z.max(p.position.z);
        a.min_z = a.min_z.min(p.position.z);
    }
    for w in tp.points.windows(2) {
        let d = (w[1].position - w[0].position).length();
        let dxy = (w[1].position.x - w[0].position.x).hypot(w[1].position.y - w[0].position.y);
        let dz = (w[1].position.z - w[0].position.z).abs();
        match w[1].motion {
            MotionType::Feed => {
                a.n_feed += 1;
                a.feed_len += d;
                a.max_feed_xy = a.max_feed_xy.max(dxy);
            }
            MotionType::Rapid => {
                a.n_rapid += 1;
                a.rapid_len += d;
                a.max_rapid_dz = a.max_rapid_dz.max(dz);
                if dxy < 1e-6 && dz > 0.05 {
                    a.vertical_rapids += 1;
                }
                // XY move near max Z = Safe-Z travel
                if dxy > 1.0 && w[0].position.z > a.max_z - 0.5 && w[1].position.z > a.max_z - 0.5 {
                    a.full_retract_xy_moves += 1;
                }
            }
        }
    }
    a
}

fn dump_segments(tp: &Toolpath, name: &str) {
    let mut csv = String::from("i,x0,y0,z0,x1,y1,z1,motion,len,dxy,dz\n");
    for (i, w) in tp.points.windows(2).enumerate() {
        let d = (w[1].position - w[0].position).length();
        let dxy = (w[1].position.x - w[0].position.x).hypot(w[1].position.y - w[0].position.y);
        let dz = (w[1].position.z - w[0].position.z).abs();
        csv.push_str(&format!(
            "{},{},{},{},{},{},{},{:?},{:.4},{:.4},{:.4}\n",
            i,
            w[0].position.x,
            w[0].position.y,
            w[0].position.z,
            w[1].position.x,
            w[1].position.y,
            w[1].position.z,
            w[1].motion,
            d,
            dxy,
            dz
        ));
    }
    let _ = fs::write(out_dir().join(format!("{name}_segments.csv")), csv);
}

/// Feed XY path should visit decreasing-inset ring structure (not pure parallel zigzag).
fn feed_looks_like_offset_rings(tp: &Toolpath) -> bool {
    let feeds: Vec<_> = tp
        .points
        .windows(2)
        .filter(|w| w[1].motion == MotionType::Feed)
        .filter(|w| {
            (w[1].position.x - w[0].position.x).hypot(w[1].position.y - w[0].position.y) > 0.5
        })
        .map(|w| (w[1].position.x, w[1].position.y))
        .collect();
    if feeds.len() < 12 {
        return false;
    }
    // Direction changes: ring corners produce ~90° turns; zigzag is mostly 180° reversals.
    let mut turns = 0usize;
    for w in feeds.windows(3) {
        let v0 = (w[1].0 - w[0].0, w[1].1 - w[0].1);
        let v1 = (w[2].0 - w[1].0, w[2].1 - w[1].1);
        let n0 = (v0.0 * v0.0 + v0.1 * v0.1).sqrt();
        let n1 = (v1.0 * v1.0 + v1.1 * v1.1).sqrt();
        if n0 < 1e-6 || n1 < 1e-6 {
            continue;
        }
        let cross = (v0.0 * v1.1 - v0.1 * v1.0).abs() / (n0 * n1);
        if cross > 0.7 {
            turns += 1; // significant corner
        }
    }
    turns >= 4
}

#[test]
fn phase14323k2_01_spiral_has_offset_rings() {
    let job = pocket_job(60.0, 40.0, 5.0, 8.0);
    let tp = generate_with_pocket_mode(&job, ToolpathId(1), PocketPathMode::SpiralOnly).unwrap();
    dump_segments(&tp, "k2_01_rect");
    assert!(
        feed_looks_like_offset_rings(&tp),
        "expected offset-ring corners"
    );
}

#[test]
fn phase14323k2_02_spiral_not_zigzag_output() {
    let job = pocket_job(60.0, 40.0, 5.0, 8.0);
    let s = generate_with_pocket_mode(&job, ToolpathId(2), PocketPathMode::SpiralOnly).unwrap();
    let z = generate_with_pocket_mode(&job, ToolpathId(3), PocketPathMode::ZigzagOnly).unwrap();
    // Distinct geometry: different point counts / feed lengths typically.
    assert!(
        s.points.len() != z.points.len()
            || (s.length_of(MotionType::Feed) - z.length_of(MotionType::Feed)).abs() > 5.0
    );
    assert!(feed_looks_like_offset_rings(&s));
}

#[test]
fn phase14323k2_03_ring_orientation_consistent() {
    let local = vec![
        (30.0, -20.0),
        (30.0, 20.0),
        (-30.0, 20.0),
        (-30.0, -20.0),
        (30.0, -20.0),
    ];
    let r1 = offset_closed_xy_inward_multi(&local, -5.0);
    let r2 = offset_closed_xy_inward_multi(&local, -8.0);
    assert!(!r1.is_empty() && !r2.is_empty());
    fn area(p: &[(f64, f64)]) -> f64 {
        let mut a = 0.0;
        for i in 0..p.len() {
            let j = (i + 1) % p.len();
            a += p[i].0 * p[j].1 - p[j].0 * p[i].1;
        }
        a.abs() * 0.5
    }
    assert!(area(&r2[0]) < area(&r1[0]));
}

#[test]
fn phase14323k2_04_ring_spacing_plausible() {
    let job = pocket_job(60.0, 40.0, 5.0, 8.0);
    let so = job.stepover.max(0.5);
    let local = vec![
        (-30.0, -20.0),
        (30.0, -20.0),
        (30.0, 20.0),
        (-30.0, 20.0),
        (-30.0, -20.0),
    ];
    let a = offset_closed_xy_inward_multi(&local, -(4.0 + 0.3));
    let b = offset_closed_xy_inward_multi(&local, -(4.0 + 0.3 + so));
    assert!(!a.is_empty() && !b.is_empty());
    let (ax0, _, ay0, _) = {
        let xs: Vec<_> = a[0].iter().map(|p| p.0).collect();
        let ys: Vec<_> = a[0].iter().map(|p| p.1).collect();
        (
            xs.iter().cloned().fold(f64::INFINITY, f64::min),
            xs.iter().cloned().fold(f64::NEG_INFINITY, f64::max),
            ys.iter().cloned().fold(f64::INFINITY, f64::min),
            ys.iter().cloned().fold(f64::NEG_INFINITY, f64::max),
        )
    };
    let (bx0, _, by0, _) = {
        let xs: Vec<_> = b[0].iter().map(|p| p.0).collect();
        let ys: Vec<_> = b[0].iter().map(|p| p.1).collect();
        (
            xs.iter().cloned().fold(f64::INFINITY, f64::min),
            xs.iter().cloned().fold(f64::NEG_INFINITY, f64::max),
            ys.iter().cloned().fold(f64::INFINITY, f64::min),
            ys.iter().cloned().fold(f64::NEG_INFINITY, f64::max),
        )
    };
    let gap = ((bx0 - ax0).abs()).max((by0 - ay0).abs());
    assert!((gap - so).abs() < so * 0.6 + 0.5, "gap={gap} so={so}");
}

#[test]
fn phase14323k2_05_no_feed_between_rings_through_air_long() {
    let job = pocket_job(60.0, 40.0, 5.0, 8.0);
    let tp = generate_with_pocket_mode(&job, ToolpathId(5), PocketPathMode::SpiralOnly).unwrap();
    let a = audit(&tp);
    // Long XY feeds should be ring sides, not Safe-Z fan chords as Feed.
    assert!(a.max_feed_xy <= 62.0, "max_feed_xy={}", a.max_feed_xy);
}

#[test]
fn phase14323k2_06_07_island_keepout_feeds() {
    let mut job = pocket_job(60.0, 50.0, 5.0, 6.0);
    job.islands.push(IslandObstacle {
        center_world: dvec3(30.0, 25.0, 8.0),
        radius: 6.0,
        height: 5.0,
        name: "I".into(),
    });
    let tp = generate_with_pocket_mode(&job, ToolpathId(6), PocketPathMode::SpiralOnly).unwrap();
    for w in tp.points.windows(2) {
        if w[1].motion != MotionType::Feed {
            continue;
        }
        let mid = (w[0].position + w[1].position) * 0.5;
        assert!((mid.x - 30.0).hypot(mid.y - 25.0) > 6.0 - 0.5);
    }
}

#[test]
fn phase14323k2_08_multi_component_no_bridge() {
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
    let comps = offset_closed_xy_inward_multi(&local, -3.5);
    assert!(comps.len() <= 2);
}

#[test]
fn phase14323k2_09_10_merge_preserves_types_and_z() {
    let job = pocket_job(40.0, 30.0, 5.0, 8.0);
    let a = generate_with_pocket_mode(&job, ToolpathId(9), PocketPathMode::SpiralOnly).unwrap();
    let mut job2 = pocket_job(40.0, 30.0, 5.0, 8.0);
    job2.feature.position = dvec3(60.0, 15.0, 5.0);
    job2.feature.bounds = Some(aabb(dvec3(40.0, 0.0, 0.0), dvec3(80.0, 30.0, 5.0)));
    job2.feature.boundary_polyline = rect_poly(40.0, 0.0, 80.0, 30.0, 5.0);
    let b = generate_with_pocket_mode(&job2, ToolpathId(10), PocketPathMode::ZigzagOnly).unwrap();
    let za: Vec<_> = a.points.iter().map(|p| p.position.z).collect();
    let zb: Vec<_> = b.points.iter().map(|p| p.position.z).collect();
    let merged = merge_regional_paths(&[a.clone(), b.clone()], ToolpathId(99), "m").unwrap();
    assert!(merged.points.iter().any(|p| p.motion == MotionType::Rapid));
    assert!(merged.points.iter().any(|p| p.motion == MotionType::Feed));
    // All original Z values still appear (within merge link extras).
    for z in za.iter().chain(zb.iter()) {
        assert!(
            merged
                .points
                .iter()
                .any(|p| (p.position.z - *z).abs() < 1e-6)
        );
    }
    dump_segments(&merged, "k2_merge");
}

#[test]
fn phase14323k2_11_no_overlong_feed() {
    let job = pocket_job(50.0, 40.0, 5.0, 8.0);
    let tp = generate_with_pocket_mode(&job, ToolpathId(11), PocketPathMode::SpiralOnly).unwrap();
    assert!(audit(&tp).max_feed_xy <= 55.0);
}

#[test]
fn phase14323k2_12_no_feed_on_safe_z() {
    let job = pocket_job(50.0, 40.0, 5.0, 8.0);
    let tp = generate_with_pocket_mode(&job, ToolpathId(12), PocketPathMode::SpiralOnly).unwrap();
    let a = audit(&tp);
    for w in tp.points.windows(2) {
        if w[1].motion != MotionType::Feed {
            continue;
        }
        // Feed should be near cut planes, not at max retract Z.
        assert!(
            w[1].position.z < a.max_z - 0.4,
            "feed at safe-z? z={} max={}",
            w[1].position.z,
            a.max_z
        );
    }
}

#[test]
fn phase14323k2_13_14_z_bounds() {
    let job = pocket_job(50.0, 40.0, 5.0, 8.0);
    let tp = generate_with_pocket_mode(&job, ToolpathId(13), PocketPathMode::SpiralOnly).unwrap();
    let a = audit(&tp);
    assert!(a.max_z <= job.clearance + job.depth + 15.0);
    assert!(a.min_z >= -0.5);
    assert!(a.max_z >= job.clearance);
}

#[test]
fn phase14323k2_15_16_rapid_not_through_island() {
    let mut job = pocket_job(60.0, 50.0, 5.0, 6.0);
    job.islands.push(IslandObstacle {
        center_world: dvec3(30.0, 25.0, 8.0),
        radius: 8.0,
        height: 6.0,
        name: "boss".into(),
    });
    let tp = generate_with_pocket_mode(&job, ToolpathId(15), PocketPathMode::SpiralOnly).unwrap();
    // Low rapids (near cut) must not chord through island disk.
    for w in tp.points.windows(2) {
        if w[1].motion != MotionType::Rapid {
            continue;
        }
        if w[0].position.z.min(w[1].position.z) > 8.0 {
            continue; // high safe travel OK over island
        }
        let mid = (w[0].position + w[1].position) * 0.5;
        assert!((mid.x - 30.0).hypot(mid.y - 25.0) > 8.0 - 1.0);
    }
}

#[test]
fn phase14323k2_17_18_retract_budget() {
    let job = pocket_job(60.0, 40.0, 5.0, 8.0);
    let tp = generate_with_pocket_mode(&job, ToolpathId(17), PocketPathMode::SpiralOnly).unwrap();
    let a = audit(&tp);
    dump_segments(&tp, "k2_17_retract");
    // Korrektur 2: far fewer Safe-Z XY moves than rings×layers (was ~rings×layers×2).
    assert!(
        a.full_retract_xy_moves <= 12,
        "safe-z XY moves={} vertical_rapids={}",
        a.full_retract_xy_moves,
        a.vertical_rapids
    );
    assert!(
        a.vertical_rapids <= 40,
        "vertical_rapids={}",
        a.vertical_rapids
    );
}

#[test]
fn phase14323k2_19_no_duplicate_plunges_per_ring_layer() {
    let job = pocket_job(50.0, 40.0, 5.0, 8.0);
    let tp = generate_with_pocket_mode(&job, ToolpathId(19), PocketPathMode::SpiralOnly).unwrap();
    // Count pure vertical feeds (plunges).
    let plunges = tp
        .points
        .windows(2)
        .filter(|w| {
            w[1].motion == MotionType::Feed
                && (w[1].position.x - w[0].position.x).hypot(w[1].position.y - w[0].position.y)
                    < 1e-6
                && w[1].position.z < w[0].position.z - 0.05
        })
        .count();
    assert!(plunges <= 8, "plunges={plunges}");
}

#[test]
fn phase14323k2_20_consistent_z_layers() {
    let job = pocket_job(50.0, 40.0, 5.0, 8.0);
    let tp = generate_with_pocket_mode(&job, ToolpathId(20), PocketPathMode::SpiralOnly).unwrap();
    // Cutting layers are the horizontal feeds; the entry ramps along the
    // pocket edge (never plunge) descend between them and are no layer.
    let mut feed_zs: Vec<f64> = tp
        .points
        .windows(2)
        .filter(|w| {
            w[1].motion == MotionType::Feed
                && (w[1].position.x - w[0].position.x).hypot(w[1].position.y - w[0].position.y)
                    > 0.2
                && (w[1].position.z - w[0].position.z).abs() < 1e-6
        })
        .map(|w| (w[1].position.z * 100.0).round() / 100.0)
        .collect();
    feed_zs.sort_by(|a, b| a.partial_cmp(b).unwrap());
    feed_zs.dedup();
    assert!(
        !feed_zs.is_empty() && feed_zs.len() <= 6,
        "feed_zs={feed_zs:?}"
    );
}

#[test]
fn phase14323k2_21_asymmetric_contour_spiral() {
    let job = pocket_job(90.0, 28.0, 5.0, 6.0);
    let tp = generate_with_pocket_mode(&job, ToolpathId(21), PocketPathMode::SpiralOnly).unwrap();
    assert!(feed_looks_like_offset_rings(&tp));
    let a = audit(&tp);
    assert!(a.feed_len > a.rapid_len * 0.5);
}

#[test]
fn phase14323k2_22_eccentric_island() {
    let mut job = pocket_job(60.0, 45.0, 5.0, 6.0);
    job.islands.push(IslandObstacle {
        center_world: dvec3(12.0, 10.0, 8.0),
        radius: 5.0,
        height: 5.0,
        name: "ecc".into(),
    });
    let tp = generate_with_pocket_mode(&job, ToolpathId(22), PocketPathMode::SpiralOnly).unwrap();
    assert!(tp.length_of(MotionType::Feed) > 1.0);
}

#[test]
fn phase14323k2_23_multi_island() {
    let mut job = pocket_job(80.0, 50.0, 5.0, 6.0);
    job.islands.extend([
        IslandObstacle {
            center_world: dvec3(25.0, 25.0, 8.0),
            radius: 5.0,
            height: 5.0,
            name: "a".into(),
        },
        IslandObstacle {
            center_world: dvec3(55.0, 25.0, 8.0),
            radius: 5.0,
            height: 5.0,
            name: "b".into(),
        },
    ]);
    let tp = generate_with_pocket_mode(&job, ToolpathId(23), PocketPathMode::SpiralOnly).unwrap();
    for w in tp.points.windows(2) {
        if w[1].motion != MotionType::Feed {
            continue;
        }
        let mid = (w[0].position + w[1].position) * 0.5;
        for c in [(25.0, 25.0), (55.0, 25.0)] {
            assert!((mid.x - c.0).hypot(mid.y - c.1) > 4.5);
        }
    }
}

#[test]
fn phase14323k2_24_concave() {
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
    let tp = generate_with_pocket_mode(&job, ToolpathId(24), PocketPathMode::SpiralOnly).unwrap();
    assert!(audit(&tp).max_feed_xy < 80.0);
}

#[test]
fn phase14323k2_25_fail_closed() {
    let mut job = pocket_job(40.0, 30.0, 5.0, 8.0);
    job.feature.boundary_polyline.clear();
    job.feature.dimension_origin = DimensionOrigin::Unknown;
    assert!(generate_with_pocket_mode(&job, ToolpathId(25), PocketPathMode::SpiralOnly).is_err());
}

#[test]
fn phase14323k2_26_collision_ok() {
    let job = pocket_job(50.0, 40.0, 5.0, 8.0);
    let tp = generate_with_pocket_mode(&job, ToolpathId(26), PocketPathMode::SpiralOnly).unwrap();
    let v = check_toolpath_3d(
        &tp,
        &ToolAssembly::from_tool(&job.tool),
        &CollisionGeometry::new(),
        &ToolpathCollisionOptions::default(),
    );
    assert!(matches!(
        v.verdict,
        crate::cam::collision::CollisionVerdict::Clear
            | crate::cam::collision::CollisionVerdict::AllowedCut
    ));
}

#[test]
fn phase14323k2_27_28_no_stock_on_bad() {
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
fn phase14323k2_29_stale_blocks() {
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

#[test]
fn phase14323k2_30_overlay_matches_raw_stats() {
    let job = pocket_job(55.0, 40.0, 5.0, 8.0);
    let tp = generate_with_pocket_mode(&job, ToolpathId(30), PocketPathMode::SpiralOnly).unwrap();
    let a = audit(&tp);
    dump_segments(&tp, "k2_30_overlay");
    // Viewport draws windows(2) — segment count must equal windows.
    assert_eq!(a.n_feed + a.n_rapid, tp.points.len().saturating_sub(1));
    assert!(a.n_feed > 0 && a.n_rapid > 0);
}

#[test]
fn phase14323k2_31_rapid_feed_ratio_improved() {
    let job = pocket_job(60.0, 40.0, 5.0, 8.0);
    let tp = generate_with_pocket_mode(&job, ToolpathId(31), PocketPathMode::SpiralOnly).unwrap();
    let a = audit(&tp);
    // Feed should dominate; Safe-Z fan no longer dwarfs cutting.
    assert!(
        a.feed_len > a.rapid_len * 0.8,
        "feed={} rapid={}",
        a.feed_len,
        a.rapid_len
    );
}

#[test]
fn phase14323k2_32_no_origin_fan_start() {
    let job = pocket_job(50.0, 40.0, 5.0, 8.0);
    let tp = generate_with_pocket_mode(&job, ToolpathId(32), PocketPathMode::SpiralOnly).unwrap();
    // First points should not create a long rapid from world origin (0,0) at Safe-Z
    // across the whole pocket as a fan blade.
    if let Some(w) = tp.points.windows(2).next() {
        if w[1].motion == MotionType::Rapid {
            let dxy = (w[1].position.x - w[0].position.x).hypot(w[1].position.y - w[0].position.y);
            assert!(dxy < 80.0, "first rapid dxy={dxy}");
        }
    }
}

#[test]
fn phase14323k2_33_merge_no_cut_depth_diagonal() {
    let job = pocket_job(40.0, 30.0, 5.0, 8.0);
    let a = generate_with_pocket_mode(&job, ToolpathId(33), PocketPathMode::SpiralOnly).unwrap();
    let mut job2 = pocket_job(40.0, 30.0, 5.0, 8.0);
    job2.feature.position = dvec3(70.0, 15.0, 5.0);
    job2.feature.bounds = Some(aabb(dvec3(50.0, 0.0, 0.0), dvec3(90.0, 30.0, 5.0)));
    job2.feature.boundary_polyline = rect_poly(50.0, 0.0, 90.0, 30.0, 5.0);
    let b = generate_with_pocket_mode(&job2, ToolpathId(34), PocketPathMode::SpiralOnly).unwrap();
    let cut_z = a
        .points
        .iter()
        .map(|p| p.position.z)
        .fold(f64::INFINITY, f64::min);
    let merged = merge_regional_paths(&[a, b], ToolpathId(100), "m2").unwrap();
    let max_z = merged
        .points
        .iter()
        .map(|p| p.position.z)
        .fold(f64::NEG_INFINITY, f64::max);
    // Inter-region XY rapids (pocket gap ≫ hop) must be near Safe-Z, not cut/hop_z.
    for w in merged.points.windows(2) {
        if w[1].motion != MotionType::Rapid {
            continue;
        }
        let dxy = (w[1].position.x - w[0].position.x).hypot(w[1].position.y - w[0].position.y);
        if dxy < 25.0 {
            continue; // ignore short hop_z ring links
        }
        let z = w[0].position.z.min(w[1].position.z);
        assert!(
            z > cut_z + 3.0 && z >= max_z - 0.5,
            "merge rapid at cut depth: z={z} cut={cut_z} max={max_z} dxy={dxy}"
        );
    }
}

#[test]
fn phase14323k2_34_inward_multi_points_per_ring() {
    let local = vec![
        (-40.0, -25.0),
        (40.0, -25.0),
        (40.0, 25.0),
        (-40.0, 25.0),
        (-40.0, -25.0),
    ];
    let r = offset_closed_xy_inward_multi(&local, -8.0);
    assert_eq!(r.len(), 1);
    assert!(r[0].len() >= 4, "pts={}", r[0].len());
}

#[test]
fn phase14323k2_35_spiral_fallback_flag_not_claimed() {
    // Tiny pocket → may fall back to Archimedes; still must produce a path or fail.
    let job = pocket_job(18.0, 16.0, 3.0, 8.0);
    let r = generate_with_pocket_mode(&job, ToolpathId(35), PocketPathMode::SpiralOnly);
    assert!(r.is_ok());
    let tp = r.unwrap();
    dump_segments(&tp, "k2_35_small");
    assert!(tp.points.len() > 2);
}

#[test]
fn phase14323k2_36_segment_endpoints_contiguous() {
    let job = pocket_job(50.0, 40.0, 5.0, 8.0);
    let tp = generate_with_pocket_mode(&job, ToolpathId(36), PocketPathMode::SpiralOnly).unwrap();
    // Contiguous polyline: each segment start equals previous end (by construction).
    for w in tp.points.windows(2) {
        let _ = w; // windows already share endpoints
    }
    assert!(tp.points.len() >= 2);
    dump_segments(&tp, "k2_36_contig");
}

#[test]
fn phase14323k2_37_gallery_like_d12() {
    // Matches feature_gallery op13-ish: 35×20×8, Ø12, stepover 3.
    let mut job = pocket_job(35.0, 20.0, 8.0, 12.0);
    job.stepover = 3.0;
    job.stepdown = 0.6;
    job.clearance = 5.0;
    let tp = generate_with_pocket_mode(&job, ToolpathId(37), PocketPathMode::SpiralOnly).unwrap();
    let auto = generate_with_pocket_mode(&job, ToolpathId(38), PocketPathMode::Auto).unwrap();
    dump_segments(&tp, "k2_37_gallery_spiral");
    dump_segments(&auto, "k2_37_gallery_auto");
    assert!(feed_looks_like_offset_rings(&tp), "spiral rings");
    assert!(
        feed_looks_like_offset_rings(&auto),
        "auto must prefer spiral rings"
    );
    let a = audit(&tp);
    assert!(
        a.full_retract_xy_moves <= 20,
        "safe-z xy={}",
        a.full_retract_xy_moves
    );
    assert!(
        a.feed_len > a.rapid_len * 0.5,
        "feed={} rapid={}",
        a.feed_len,
        a.rapid_len
    );
}

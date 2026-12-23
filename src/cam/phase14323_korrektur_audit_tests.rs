//! Phase 14.32.3 Korrektur — raw toolpath / offset-ring audit (diagnostic + gates).
#![cfg(test)]

use crate::cam::feature::{DimensionOrigin, FeatureKind};
use crate::cam::operations::{LeadStrategy, OperationKind, RoughFinish};
use crate::cam::tool::{CuttingToolSpec, ToolKind};
use crate::cam::toolpath::MotionType;
use crate::cam::toolpath_gen::{PocketPathMode, generate_with_pocket_mode, offset_closed_xy_multi};
use crate::cam::toolpath_job::{FeatureJobSnapshot, ToolpathJobSpec};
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
    let d = cache.join("cam-develop/phase14_32_3/korrektur/raw");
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

#[derive(Debug)]
#[allow(dead_code)] // fields are only reported via {:?}
struct PathAudit {
    n_points: usize,
    n_feed: usize,
    n_rapid: usize,
    feed_len: f64,
    rapid_len: f64,
    max_feed_seg: f64,
    min_xy: (f64, f64),
    max_xy: (f64, f64),
    nan_count: usize,
    dup_count: usize,
    long_feed_count: usize,
}

fn audit_path(tp: &crate::cam::toolpath::Toolpath, pocket_diag: f64) -> PathAudit {
    let mut n_feed = 0usize;
    let mut n_rapid = 0usize;
    let mut feed_len = 0.0;
    let mut rapid_len = 0.0;
    let mut max_feed_seg: f64 = 0.0;
    let mut min_x = f64::INFINITY;
    let mut min_y = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut max_y = f64::NEG_INFINITY;
    let mut nan_count = 0usize;
    let mut dup_count = 0usize;
    let mut long_feed_count = 0usize;
    for p in &tp.points {
        if !p.position.x.is_finite() || !p.position.y.is_finite() || !p.position.z.is_finite() {
            nan_count += 1;
        }
        min_x = min_x.min(p.position.x);
        min_y = min_y.min(p.position.y);
        max_x = max_x.max(p.position.x);
        max_y = max_y.max(p.position.y);
    }
    for w in tp.points.windows(2) {
        let d = (w[1].position - w[0].position).length();
        if (w[1].position - w[0].position).length() < 1e-12 {
            dup_count += 1;
        }
        match w[1].motion {
            MotionType::Feed => {
                n_feed += 1;
                feed_len += d;
                max_feed_seg = max_feed_seg.max(d);
                // Diagonal-scale trips are suspicious for offset rings.
                if d > pocket_diag * 0.55 {
                    long_feed_count += 1;
                }
            }
            MotionType::Rapid => {
                n_rapid += 1;
                rapid_len += d;
            }
        }
    }
    PathAudit {
        n_points: tp.points.len(),
        n_feed,
        n_rapid,
        feed_len,
        rapid_len,
        max_feed_seg,
        min_xy: (min_x, min_y),
        max_xy: (max_x, max_y),
        nan_count,
        dup_count,
        long_feed_count,
    }
}

#[test]
fn phase14323k_audit_rect_spiral_raw() {
    let job = pocket_job(60.0, 40.0, 5.0, 8.0);
    let tp = generate_with_pocket_mode(&job, ToolpathId(9001), PocketPathMode::SpiralOnly)
        .expect("spiral");
    let diag = 60.0_f64.hypot(40.0);
    let a = audit_path(&tp, diag);
    let local = vec![
        (30.0, -20.0),
        (30.0, 20.0),
        (-30.0, 20.0),
        (-30.0, -20.0),
        (30.0, -20.0),
    ];
    // Approximate rings like generator: inset from r_tool+0.3
    let mut ring_lens = Vec::new();
    let mut inset = 4.0 + 0.3;
    for _ in 0..64 {
        let comps = offset_closed_xy_multi(&local, -inset);
        if comps.is_empty() {
            break;
        }
        ring_lens.push(comps.iter().map(|c| c.len()).collect::<Vec<_>>());
        inset += job.stepover.max(0.5_f64);
    }
    let report = format!(
        "rect 60x40 tool8\n{a:?}\nrings={}\nring_point_counts={ring_lens:?}\npoints={}\n",
        ring_lens.len(),
        tp.points.len()
    );
    // Dump first 40 feed segments
    let mut segs = String::new();
    let mut i = 0;
    for w in tp.points.windows(2) {
        if w[1].motion != MotionType::Feed {
            continue;
        }
        let d = (w[1].position - w[0].position).length();
        segs.push_str(&format!(
            "F {:.3},{:.3},{:.3} -> {:.3},{:.3},{:.3} len={:.3}\n",
            w[0].position.x,
            w[0].position.y,
            w[0].position.z,
            w[1].position.x,
            w[1].position.y,
            w[1].position.z,
            d
        ));
        i += 1;
        if i >= 80 {
            break;
        }
    }
    let dir = out_dir();
    fs::write(
        dir.join("rect_spiral_audit.txt"),
        format!("{report}\n{segs}"),
    )
    .unwrap();
    // Also dump all points as CSV
    let mut csv = String::from("i,x,y,z,motion\n");
    for (i, p) in tp.points.iter().enumerate() {
        csv.push_str(&format!(
            "{},{},{},{},{:?}\n",
            i, p.position.x, p.position.y, p.position.z, p.motion
        ));
    }
    fs::write(dir.join("rect_spiral_points.csv"), csv).unwrap();
    eprintln!("{report}");
    assert!(a.nan_count == 0);
    assert!(a.n_feed > 0);
}

#[test]
fn phase14323k_audit_gallery_scale() {
    // Large planar-like pocket similar to gallery face extents
    let job = pocket_job(160.0, 110.0, 5.0, 12.0);
    let tp = generate_with_pocket_mode(&job, ToolpathId(9002), PocketPathMode::SpiralOnly)
        .expect("spiral large");
    let a = audit_path(&tp, 160.0_f64.hypot(110.0));
    let report = format!("large 160x110 tool12\n{a:?}\n");
    fs::write(out_dir().join("large_spiral_audit.txt"), &report).unwrap();
    eprintln!("{report}");
}

//! Execute a feasible rest-machining candidate via the existing toolpath generator.

use crate::cam::heightfield::RemovalProfile;
use crate::cam::operations::{self, CamOperation, LeadStrategy, OperationKind, RoughFinish};
use crate::cam::rest_machining::candidate::{
    RestMachiningCandidate, RestMachiningStatus, adaptive_max_engage_mm,
};
use crate::cam::rest_volume3d::RestVolume3D;
use crate::cam::tool::CuttingToolSpec;
use crate::cam::toolpath::Toolpath;
use crate::cam::toolpath_gen::{ToolpathGenError, generate};
use crate::cam::toolpath_job::{IslandObstacle, ToolpathJobSpec};
use crate::cam::feature::{CamFeature, FeatureKind};
use crate::cam::validation::facing_obstacle_set_ex;
use crate::cam::wcs::WcsFrame;
use crate::geometry::bounding_box::Aabb;
use crate::scene::object_id::{OperationId, ToolpathId};
use glam::DVec3;
use std::time::Instant;

/// [`build_rest_toolpath_job_ex`] without the part's features.
#[cfg(test)]
pub fn build_rest_toolpath_job(
    candidate: &RestMachiningCandidate,
    tool: &CuttingToolSpec,
    stock_aabb: Option<Aabb>,
    op_id: OperationId,
) -> Result<(CamOperation, ToolpathJobSpec), String> {
    build_rest_toolpath_job_ex(candidate, tool, stock_aabb, op_id, &[])
}

/// Build a [`ToolpathJobSpec`] for a feasible rest candidate (StockClearing or
/// Pocket). `part`: the recognised features; its bosses are obstacles as for
/// the planned operations (B6, 2026-12-25; the list was empty). Not its planar
/// faces: rest material lies against them, the candidate's own outline keeps
/// the path off them.
pub fn build_rest_toolpath_job_ex(
    candidate: &RestMachiningCandidate,
    tool: &CuttingToolSpec,
    stock_aabb: Option<Aabb>,
    op_id: OperationId,
    part: &[CamFeature],
) -> Result<(CamOperation, ToolpathJobSpec), String> {
    if !matches!(
        candidate.status,
        RestMachiningStatus::Feasible | RestMachiningStatus::Limited
    ) {
        return Err(t!(
            "rest.execute.not_executable",
            status = candidate.status.label_de()
        ));
    }
    let feature = candidate
        .feature
        .as_ref()
        .ok_or_else(|| t!("rest.execute.no_feature").to_string())?;
    let kind = candidate
        .operation_kind
        .unwrap_or(OperationKind::StockClearing);
    let mut op = operations::defaults_for_kind(op_id, feature.id, kind);
    op.name = t!("rest.execute.op_name", id = candidate.component_id.0);
    op.tool_id = candidate.tool_id;
    op.approach = candidate.approach;
    op.depth = feature.dimensions.depth;
    op.stepdown = (tool.diameter * 0.4).clamp(0.5, 3.0);
    op.stepover = (tool.diameter * 0.6).clamp(0.5, 8.0);
    op.clearance = 5.0;
    op.feed_rate = tool.default_feed.max(100.0);
    op.spindle_rpm = tool.default_rpm.max(500.0);

    let bosses: Vec<CamFeature> = part.iter().filter(|f| f.kind == FeatureKind::Boss).cloned().collect();
    let (circles, polygons) = facing_obstacle_set_ex(feature, candidate.approach, &bosses, tool.diameter, None).path_keepouts();
    let islands = match kind {
        OperationKind::PocketMilling => {
            // Full clear: no rough wall stock left in rest machining.
            op.rough_finish = RoughFinish::Single;
            op.feature_bound_region = false;
            // Helix at pocket centre collides with islands — plunge at clear XY.
            if !feature.inner_boundary_polylines.is_empty() {
                op.lead_in = LeadStrategy::Plunge;
            }
            let mut islands = circles;
            // Circumscribed keep-out disks for every inner wire (belt-and-braces).
            // keepouts_xy adds R+0.75 again on IslandObstacle.radius.
            for (i, inner) in feature.inner_boundary_polylines.iter().enumerate() {
                if inner.len() < 3 {
                    continue;
                }
                let n = inner.len().saturating_sub(1).max(1);
                let c = inner.iter().take(n).fold(DVec3::ZERO, |a, p| a + *p) / n as f64;
                let mut rad = 0.0_f64;
                for p in inner.iter().take(n) {
                    rad = rad.max((*p - c).length());
                }
                // Already-grown inner + full diameter margin before keepouts_xy grow.
                rad += tool.diameter;
                islands.push(IslandObstacle {
                    center_world: c,
                    radius: rad,
                    height: feature.dimensions.depth.max(1.0),
                    name: t!("rest.execute.rest_island", i = i),
                });
            }
            islands
        }
        OperationKind::ContourMilling => {
            op.rough_finish = RoughFinish::Finish;
            op.feature_bound_region = false;
            op.stepover = 0.0;
            // Contour defaults use Ramp; keep Plunge when islands block the start.
            if !feature.inner_boundary_polylines.is_empty() {
                op.lead_in = LeadStrategy::Plunge;
            }
            // Keep-outs from feature inners / bosses (no Pocket island-grow disks).
            circles
        }
        OperationKind::AdaptiveClearing => {
            // Trochoid planner: stepover ≡ planned radial engagement. U4 (a):
            // the candidate's provable engagement (limit minus gate bound);
            // fallback = configured maximum.
            op.rough_finish = RoughFinish::Rough;
            op.feature_bound_region = true;
            op.stepover = candidate
                .adaptive_engage_mm
                .unwrap_or_else(|| adaptive_max_engage_mm(tool.diameter))
                .min(adaptive_max_engage_mm(tool.diameter));
            op.stepdown = (tool.diameter * 0.35).clamp(0.5, 2.5);
            if !feature.inner_boundary_polylines.is_empty() {
                op.lead_in = LeadStrategy::Plunge;
            }
            let mut islands = circles;
            for (i, inner) in feature.inner_boundary_polylines.iter().enumerate() {
                if inner.len() < 3 {
                    continue;
                }
                let n = inner.len().saturating_sub(1).max(1);
                let c = inner.iter().take(n).fold(DVec3::ZERO, |a, p| a + *p) / n as f64;
                let mut rad = 0.0_f64;
                for p in inner.iter().take(n) {
                    rad = rad.max((*p - c).length());
                }
                rad += tool.diameter * 0.5;
                islands.push(IslandObstacle {
                    center_world: c,
                    radius: rad,
                    height: feature.dimensions.depth.max(1.0),
                    name: t!("rest.execute.adaptive_island", i = i),
                });
            }
            islands
        }
        OperationKind::StockClearing => {
            op.feature_bound_region = true;
            if bosses.is_empty() { Vec::new() } else { circles }
        }
        _ => {
            op.feature_bound_region = false;
            Vec::new()
        }
    };

    let wcs = WcsFrame::from_origin_z(candidate.cut_frame_origin, candidate.approach);
    let mut job = ToolpathJobSpec::from_parts(&op, feature, tool, wcs, stock_aabb, islands)
        .ok_or_else(|| t!("rest.execute.job_failed").to_string())?;
    if !bosses.is_empty() {
        job.facing_obstacle_polys = polygons;
    }
    Ok((op, job))
}

/// M78 — rest machining generates adaptive clearing with the trochoid
/// planner (its candidate / coverage analyses are built on it); everything
/// else as the planned operations.
fn rest_generate(job: &ToolpathJobSpec, path_id: ToolpathId) -> Result<Toolpath, ToolpathGenError> {
    if job.operation_kind == crate::cam::operations::OperationKind::AdaptiveClearing {
        crate::cam::toolpath_gen::generate_with_rest_ex(
            job,
            path_id,
            None,
            crate::cam::toolpath_gen::AdaptiveRestHfMode::RestTrochoid,
        )
    } else {
        generate(job, path_id)
    }
}

pub fn generate_rest_toolpath(
    job: &ToolpathJobSpec,
    path_id: ToolpathId,
) -> Result<(Toolpath, f64), ToolpathGenError> {
    let t0 = Instant::now();
    let tp = rest_generate(job, path_id)?;
    Ok((tp, t0.elapsed().as_secs_f64() * 1000.0))
}

/// Phase 13.14.1 — Adaptive rest generate with optional conservative HeightField band filter.
///
/// `band_floor_z` is world Z of the Z-band floor. HeightField is a candidate/path
/// filter only; Occupancy remains authoritative for material removal.
pub fn generate_rest_toolpath_with_hf(
    job: &ToolpathJobSpec,
    path_id: ToolpathId,
    rest_vol: Option<&RestVolume3D>,
    band_floor_z: Option<f64>,
    hf_resolution: usize,
) -> Result<(Toolpath, f64, usize, usize), ToolpathGenError> {
    use crate::cam::heightfield::HeightField;
    use crate::cam::toolpath_gen::{
        AdaptiveRestHfMode, generate_with_rest_ex, reset_adaptive_hf_stats, take_adaptive_hf_stats,
    };
    let t0 = Instant::now();
    reset_adaptive_hf_stats();
    let tp = if let (Some(vol), Some(floor)) = (rest_vol, band_floor_z) {
        if matches!(
            job.operation_kind,
            crate::cam::operations::OperationKind::AdaptiveClearing
        ) {
            let hf = HeightField::from_rest_volume3d(vol, hf_resolution);
            generate_with_rest_ex(
                job,
                path_id,
                Some(&hf),
                AdaptiveRestHfMode::BandFloor {
                    band_floor_z: floor,
                },
            )?
        } else {
            rest_generate(job, path_id)?
        }
    } else {
        rest_generate(job, path_id)?
    };
    let (queries, skips) = take_adaptive_hf_stats();
    Ok((tp, t0.elapsed().as_secs_f64() * 1000.0, queries, skips))
}

/// Remove consecutive duplicate toolpath points (identical position + motion).
/// Does not alter geometry of distinct moves — only collapses zero-length repeats.
pub fn optimize_rest_toolpath_duplicates(tp: &mut crate::cam::toolpath::Toolpath) -> usize {
    if tp.points.len() < 2 {
        return 0;
    }
    let mut out: Vec<crate::cam::toolpath::ToolpathPoint> = Vec::with_capacity(tp.points.len());
    let mut removed = 0usize;
    for p in tp.points.drain(..) {
        if let Some(last) = out.last() {
            if last.motion == p.motion && (last.position - p.position).length_squared() < 1e-20 {
                removed += 1;
                continue;
            }
        }
        out.push(p);
    }
    tp.points = out;
    removed
}

/// Flute engagement for rest Occupancy sweeps: the catalogue cutting length.
///
/// U4: FlatEnd carves from the tip along +axis (toward the shank) like
/// BallNose, so the real flute length never removes material below the tip.
/// The former FlatEnd cap to ½·cell_z (a workaround against the old
/// tip→tip−flute·axis model punching through floors) is gone.
pub fn rest_simulation_flute_mm(_rest: &RestVolume3D, tool: &CuttingToolSpec) -> f64 {
    tool.flute_length.max(0.0)
}

#[cfg(test)]
pub fn simulate_rest_toolpath(
    rest: &RestVolume3D,
    tp: &Toolpath,
    tool: &CuttingToolSpec,
) -> (RestVolume3D, f64, usize) {
    let t0 = Instant::now();
    crate::cam::rest_volume3d::begin_sim_carve_profile();
    let mut vol = rest.clone();
    let radius = tool.diameter * 0.5;
    let profile = RemovalProfile::from_tool(tool);
    let flute = rest_simulation_flute_mm(rest, tool);
    let carved = vol.apply_toolpath_append(tp, 1.0, radius, DVec3::Z, profile, flute);
    let _sim_prof = crate::cam::rest_volume3d::end_sim_carve_profile();
    let ms = t0.elapsed().as_secs_f64() * 1000.0;
    // Profile is consumed by callers via begin/end around simulate when needed;
    // stash last profile on a thread-local would couple poorly — re-run counters
    // are available when begin is called by the A/B harness before simulate.
    let _ = _sim_prof;
    (vol, ms, carved)
}

/// Like [`simulate_rest_toolpath`] but returns the carve profile from this run.
pub fn simulate_rest_toolpath_profiled(
    rest: &RestVolume3D,
    tp: &Toolpath,
    tool: &CuttingToolSpec,
) -> (
    RestVolume3D,
    f64,
    usize,
    crate::cam::rest_volume3d::SimCarveProfile,
) {
    let t0 = Instant::now();
    crate::cam::rest_volume3d::begin_sim_carve_profile();
    let mut vol = rest.clone();
    let radius = tool.diameter * 0.5;
    let profile = RemovalProfile::from_tool(tool);
    let flute = rest_simulation_flute_mm(rest, tool);
    let carved = vol.apply_toolpath_append(tp, 1.0, radius, DVec3::Z, profile, flute);
    let sim_prof = crate::cam::rest_volume3d::end_sim_carve_profile();
    let ms = t0.elapsed().as_secs_f64() * 1000.0;
    (vol, ms, carved, sim_prof)
}

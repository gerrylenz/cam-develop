//! Top-level ThreeD_Finishing generation (Phase 14.0).

use super::classify::{SlopeClass, SlopeClassification, classify_brep_slopes};
use super::merge::{MergedFinishingPath, merge_finishing_passes_ex};
use super::parallel::generate_parallel;
use super::params::ThreeDFinishingParams;
use super::validate::{FinishingValidation, validate_finishing};
use crate::cam::cut_frame::CutFrame;
use crate::cam::heightfield::RemovalProfile;
use crate::cam::tool::CuttingToolSpec;
use crate::scene::object_id::ToolpathId;
use glam::DVec3;
use std::path::Path;

#[derive(Debug, Clone)]
pub struct ThreeDFinishingReport {
    pub classification: SlopeClassification,
    pub merged: MergedFinishingPath,
    pub validation: FinishingValidation,
    /// Phase 14.1 — independent B-Rep quality (optional; filled by caller / tests).
    pub quality: Option<crate::cam::threed_finishing::quality::FinishingQualityReport>,
    /// Phase 14.3 — quality-driven refinement (optional).
    pub refinement: Option<crate::cam::threed_finishing::refine::RefinementReport>,
    /// Phase 14.4 — surface-domain plan (faces/regions/reachability).
    pub domain: Option<crate::cam::threed_finishing::surface_domain::SurfaceDomainPlan>,
    pub tool_supported: bool,
    pub incomplete: bool,
    pub notes: Vec<String>,
}

#[derive(Debug, Clone)]
pub enum ThreeDFinishingError {
    UnsupportedTool(String),
    InvalidBrep(String),
    Classification(String),
    Empty(String),
}

impl std::fmt::Display for ThreeDFinishingError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let text = match self {
            Self::UnsupportedTool(r) => t!("finish3d.error.unsupported_tool", reason = r),
            Self::InvalidBrep(r) => t!("finish3d.error.invalid_brep", reason = r),
            Self::Classification(r) => t!("finish3d.error.classification", reason = r),
            Self::Empty(r) => t!("finish3d.error.empty", reason = r),
        };
        f.write_str(&text)
    }
}

impl std::error::Error for ThreeDFinishingError {}

fn tool_ok(tool: &CuttingToolSpec) -> Result<(f64, RemovalProfile), ThreeDFinishingError> {
    let profile = RemovalProfile::from_tool(tool);
    match profile {
        RemovalProfile::BallNose => {
            let r = (tool.diameter * 0.5).max(0.05);
            if tool.flute_length + 1e-9 < r {
                return Err(ThreeDFinishingError::UnsupportedTool(format!(
                    "BallNose flute_length {:.3} < R {:.3}",
                    tool.flute_length, r
                )));
            }
            Ok((r, profile))
        }
        RemovalProfile::FlatEnd => {
            // FlatEnd only for shallow-dominant finishing; still allowed geometrically
            // when the caller accepts planar-ish coverage. Radius = tool radius.
            Ok(((tool.diameter * 0.5).max(0.05), profile))
        }
        RemovalProfile::Unsupported => Err(ThreeDFinishingError::UnsupportedTool(
            t!("finish3d.generate.no_silent_fallback").into(),
        )),
        RemovalProfile::Cone { .. } => Err(ThreeDFinishingError::UnsupportedTool(
            t!("finish3d.generate.chamfer_tool").into(),
        )),
        // Bull nose: tips from its corner (`cutter_tip_from_contact`).
        RemovalProfile::Torus { .. } => Ok(((tool.diameter * 0.5).max(0.05), profile)),
    }
}

fn bounds_from_classification(
    c: &SlopeClassification,
    frame: &CutFrame,
) -> (f64, f64, f64, f64, f64, f64) {
    let mut xmin = f64::INFINITY;
    let mut xmax = f64::NEG_INFINITY;
    let mut ymin = f64::INFINITY;
    let mut ymax = f64::NEG_INFINITY;
    let mut zmin = f64::INFINITY;
    let mut zmax = f64::NEG_INFINITY;
    for s in &c.samples {
        let l = frame.local(s.point);
        xmin = xmin.min(l.x);
        xmax = xmax.max(l.x);
        ymin = ymin.min(l.y);
        ymax = ymax.max(l.y);
        zmin = zmin.min(l.z);
        zmax = zmax.max(l.z);
    }
    if !xmin.is_finite() {
        return (-10.0, 10.0, -10.0, 10.0, -5.0, 5.0);
    }
    (xmin, xmax, ymin, ymax, zmin, zmax)
}

/// Local bounds of a region filter's samples (corners of its world box).
fn region_bounds(r: &super::region::RegionFilter, frame: &CutFrame) -> (f64, f64, f64, f64, f64, f64) {
    let (mut lo, mut hi) = (DVec3::splat(f64::INFINITY), DVec3::splat(f64::NEG_INFINITY));
    for i in 0..8 {
        let c = DVec3::new(
            if i & 1 == 0 { r.min.x } else { r.max.x },
            if i & 2 == 0 { r.min.y } else { r.max.y },
            if i & 4 == 0 { r.min.z } else { r.max.z },
        );
        let l = frame.local(c);
        lo = lo.min(l);
        hi = hi.max(l);
    }
    (lo.x, hi.x, lo.y, hi.y, lo.z, hi.z)
}

/// Generate combined Z-Level + Parallel finishing on a B-Rep file.
pub fn generate_threed_finishing(
    brep: &Path,
    frame: &CutFrame,
    tool: &CuttingToolSpec,
    params: &ThreeDFinishingParams,
    id: ToolpathId,
    name: &str,
    feed: f64,
    spindle: f64,
) -> Result<ThreeDFinishingReport, ThreeDFinishingError> {
    let mut notes = Vec::new();
    let (radius, profile) = tool_ok(tool)?;
    // The cutter's corner for the tip positions (ball nose: none set).
    let mut own = params.clone();
    own.corner_radius_mm = match profile {
        RemovalProfile::FlatEnd => Some(0.0),
        RemovalProfile::Torus { .. } => Some(tool.corner_radius.clamp(0.0, radius)),
        _ => None,
    };
    let params = &own;
    if matches!(profile, RemovalProfile::FlatEnd) {
        notes.push(t!("finish3d.generate.flat_end").into());
    }

    // Phase 14.4 — prefer B-Rep surface-domain planning when enabled.
    if params.enable_surface_domain && params.region_faces.is_empty() {
        let plan = crate::cam::threed_finishing::surface_domain::plan_surface_domain(
            crate::cam::threed_finishing::surface_domain::DomainPlanInput {
                brep,
                frame,
                tool,
                params,
                id,
                name,
                feed,
                spindle,
                stock: None,
                keepouts: &[],
                run_quality: false,
                run_refine: false,
            },
        )
        .map_err(ThreeDFinishingError::Classification)?;
        notes.extend(plan.notes.iter().cloned());
        notes.push(t!(
            "finish3d.generate.surface_domain",
            faces = plan.analysis.n_faces,
            regions = plan.partition.regions.len(),
            reachable = plan.partition.n_reachable
        ));
        if plan
            .merged
            .toolpath
            .points
            .iter()
            .all(|p| p.motion != crate::cam::toolpath::MotionType::Feed)
        {
            return Err(ThreeDFinishingError::Empty(
                plan.merged.notes.join("; ").if_empty(t!("finish3d.generate.no_feed_points")),
            ));
        }
        let incomplete = plan.incomplete;
        return Ok(ThreeDFinishingReport {
            classification: plan.classification.clone(),
            merged: plan.merged.clone(),
            validation: plan.validation.clone(),
            quality: None,
            refinement: None,
            domain: Some(plan),
            tool_supported: true,
            incomplete,
            notes,
        });
    }

    let classification =
        classify_brep_slopes(brep, frame.z, params.thresholds, params.classify_uv_frac)
            .map_err(ThreeDFinishingError::Classification)?;

    let unclass = classification
        .samples
        .iter()
        .filter(|s| s.class == SlopeClass::Unclassified)
        .count();
    if unclass > 0 {
        notes.push(t!("finish3d.generate.unclassified", n = unclass));
    }
    let mixed = classification.faces.iter().filter(|f| f.mixed).count();
    if mixed > 0 {
        notes.push(t!("finish3d.generate.mixed_faces", n = mixed));
    }

    // Only the faces of a free-form feature (accepted 2026-12-08): passes
    // over the region's bounds, cut to its faces below.
    let region = if params.region_faces.is_empty() {
        None
    } else {
        Some(
            super::region::RegionFilter::from_brep(brep, &params.region_faces)
                .ok_or_else(|| ThreeDFinishingError::Empty(t!("finish3d.generate.region_empty").into()))?,
        )
    };
    let (xmin, xmax, ymin, ymax, zmin, zmax) = match &region {
        Some(r) => region_bounds(r, frame),
        None => bounds_from_classification(&classification, frame),
    };
    let pad = radius + params.transition_overlap_mm;
    let overlap = params.transition_overlap_mm.max(0.3);
    let zlevel = super::zlevel::generate_zlevel_in(
        brep,
        frame,
        &classification,
        params,
        radius,
        zmin - pad * 0.1,
        zmax + pad * 0.1,
        region.as_ref().map(|r| (r, overlap)),
    );
    let z_seed = zmax + params.retract_clearance_mm.max(1.0);
    let mut parallel = generate_parallel(
        brep,
        frame,
        &classification,
        params,
        radius,
        (xmin - pad, ymin - pad),
        (xmax + pad, ymax + pad),
        z_seed,
    );

    if let Some(r) = &region {
        // (Z-level sections were cut to the region before refining.)
        let mut kept = Vec::new();
        for p in parallel.passes.drain(..) {
            for (contact, tip, _) in r.split(&p.contact, &p.tip, false, overlap) {
                kept.push(super::parallel::ParallelPass { line_index: p.line_index, contact, tip });
            }
        }
        parallel.passes = kept;
        notes.push(t!("finish3d.generate.region", n = params.region_faces.len()));
    }
    let retract = zmax + params.retract_clearance_mm.max(1.0);
    let merged = merge_finishing_passes_ex(
        id,
        name,
        frame,
        &zlevel,
        &parallel,
        retract,
        feed.max(1.0),
        spindle.max(0.0),
        tool.pocket,
        params.transition_overlap_mm.max(0.2),
        params.entry_ramp_slope,
        params.rest_above_part_mm.and_then(|t| {
            Some(super::merge::EntryFloor {
                map: std::sync::Arc::new(super::top_map::TopMap::from_brep(brep, frame)?),
                radius: radius + t,
                above: t,
                tool_radius: radius,
                corner: params.corner(radius),
            })
        }),
    );

    let parallel_mids: Vec<(DVec3, DVec3)> = parallel
        .passes
        .iter()
        .filter(|p| p.tip.len() >= 2)
        .map(|p| (p.tip[0], *p.tip.last().unwrap()))
        .collect();

    let validation = validate_finishing(&merged, &classification, params, radius, &parallel_mids);
    let incomplete = !validation.ok
        || (zlevel.passes.is_empty()
            && classification
                .samples
                .iter()
                .any(|s| matches!(s.class, SlopeClass::Steep)))
        || (parallel.passes.is_empty()
            && classification
                .samples
                .iter()
                .any(|s| matches!(s.class, SlopeClass::Shallow)));

    if merged
        .toolpath
        .points
        .iter()
        .all(|p| p.motion != crate::cam::toolpath::MotionType::Feed)
    {
        return Err(ThreeDFinishingError::Empty(
            merged.notes.join("; ").if_empty(t!("finish3d.generate.no_feed_points")),
        ));
    }

    let mut all_notes = notes;
    all_notes.extend(merged.notes.iter().cloned());
    all_notes.extend(validation.messages.iter().cloned());

    Ok(ThreeDFinishingReport {
        classification,
        merged,
        validation,
        quality: None,
        refinement: None,
        domain: None,
        tool_supported: true,
        incomplete,
        notes: all_notes,
    })
}

#[cfg(test)]
/// Attach Phase 14.1 independent quality assessment (does not mutate Occupancy).
pub fn attach_finishing_quality(
    report: &mut ThreeDFinishingReport,
    brep: &Path,
    frame: &CutFrame,
    params: &ThreeDFinishingParams,
    profile: RemovalProfile,
    tool_radius: f64,
    flute_length: f64,
    stock: Option<&crate::cam::stock::StockBox>,
    keepouts: &[(DVec3, f64)],
) {
    let q = crate::cam::threed_finishing::quality::assess_finishing_quality(
        crate::cam::threed_finishing::quality::FinishingQualityInput {
            brep,
            toolpath: &report.merged.toolpath,
            frame,
            params,
            profile,
            tool_radius,
            flute_length,
            stock,
            keepouts,
        },
    );
    if !q.ok {
        report.incomplete = true;
        report.notes.extend(q.messages.iter().cloned());
    }
    report.quality = Some(q);

    if params.enable_quality_refine {
        let mut limits = crate::cam::threed_finishing::refine::RefinementLimits::default();
        limits.enabled = true;
        let rr = crate::cam::threed_finishing::refine::refine_finishing(
            crate::cam::threed_finishing::refine::RefineInput {
                brep,
                toolpath: &report.merged.toolpath,
                frame,
                params,
                limits: &limits,
                profile,
                tool_radius,
                flute_length,
                feed: report
                    .merged
                    .toolpath
                    .points
                    .iter()
                    .find_map(|p| p.feed_rate)
                    .unwrap_or(600.0),
                spindle_rpm: report
                    .merged
                    .toolpath
                    .points
                    .iter()
                    .find_map(|p| p.spindle_rpm)
                    .unwrap_or(12_000.0),
                stock,
                keepouts,
            },
        );
        if matches!(
            rr.outcome,
            crate::cam::threed_finishing::refine::RefineOutcome::TargetReached
                | crate::cam::threed_finishing::refine::RefineOutcome::ImprovedButIncomplete
        ) {
            report.merged.toolpath = rr.refined_toolpath.clone();
            report.quality = Some(rr.final_quality.clone());
            report.notes.push(format!(
                "14.3 Verfeinerung: {} (+{} Spuren)",
                rr.outcome.label(),
                rr.total_added_tracks
            ));
        } else {
            report.notes.push(format!(
                "14.3 Verfeinerung: {} — {}",
                rr.outcome.label(),
                rr.abort_reason
            ));
        }
        report.refinement = Some(rr);
    }
}

trait IfEmpty {
    fn if_empty(self, alt: &str) -> String;
}
impl IfEmpty for String {
    fn if_empty(self, alt: &str) -> String {
        if self.trim().is_empty() {
            alt.into()
        } else {
            self
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cam::tool::{CuttingToolSpec, ToolKind};
    use crate::cam::toolpath::MotionType;
    use crate::scene::object_id::ToolId;

    /// Distance from `c` to a cutter (radius `r`, corner `rc`) standing with
    /// its tip at `t` on the vertical axis.
    fn dist_to_cutter(c: DVec3, t: DVec3, r: f64, rc: f64) -> f64 {
        let dh = (c.truncate() - t.truncate()).length();
        let zc = t.z + rc;
        if c.z >= zc {
            // Beside the shank (cylinder R above the corner centres).
            return (dh - r).max(0.0);
        }
        let out = (dh - (r - rc)).max(0.0);
        out.hypot(zc - c.z) - rc
    }

    /// 3D finishing of a sphere R20 with a bull nose Ø10 r2, a flat end mill
    /// and a ball nose Ø10 as the app runs it (surface domains): on the upper
    /// half no tool position cuts into the sphere (links and entry ramps
    /// included), and the cutter touches it.
    #[test]
    fn bull_nose_and_flat_end_follow_a_sphere() {
        let dir = tempfile::tempdir().unwrap();
        let brep = dir.path().join("sphere.brep");
        assert!(crate::cad::occt_cyl::write_sphere_solid_brep(&brep, DVec3::ZERO, 20.0));
        let frame = CutFrame::from_approach(DVec3::new(0.0, 0.0, 20.0), DVec3::Z);
        for (rc, kind) in [(2.0, ToolKind::BullNose), (0.0, ToolKind::EndMill), (5.0, ToolKind::BallMill)] {
            let mut tool = CuttingToolSpec::end_mill(ToolId(1), "T", 10.0);
            tool.kind = kind;
            tool.corner_radius = rc;
            tool.flute_length = 30.0;
            tool.overall_length = 80.0;
            let mut params = ThreeDFinishingParams::default();
            params.z_step_mm = 1.0;
            params.stepover_mm = Some(1.5);
            params.enable_surface_domain = true;
            let rep = generate_threed_finishing(&brep, &frame, &tool, &params, ToolpathId(1), "t", 600.0, 9000.0)
                .unwrap_or_else(|e| panic!("{kind:?}: {e}"));
            let tips: Vec<DVec3> = rep
                .merged
                .toolpath
                .points
                .iter()
                .filter(|p| p.motion == MotionType::Feed && p.position.z > 1.0)
                .map(|p| p.position)
                .collect();
            assert!(tips.len() > 50, "{kind:?}: {} feeds", tips.len());
            let mut touching = 0;
            for t in &tips {
                let d = dist_to_cutter(DVec3::ZERO, *t, 5.0, rc);
                assert!(d >= 20.0 - 0.05, "{kind:?}: tool at {t:?} cuts {:.3} mm into the sphere", 20.0 - d);
                if d < 20.0 + 0.05 {
                    touching += 1;
                }
            }
            // On the surface (the rest: entry ramps, links, passes between).
            assert!(touching * 4 > tips.len(), "{kind:?}: only {touching} of {} positions touch", tips.len());
        }
    }
}

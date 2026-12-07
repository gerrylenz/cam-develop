//! Top-level ThreeD_Finishing generation (Phase 14.0).

use super::classify::{SlopeClass, SlopeClassification, classify_brep_slopes};
use super::merge::{MergedFinishingPath, merge_finishing_passes};
use super::parallel::generate_parallel;
use super::params::ThreeDFinishingParams;
use super::validate::{FinishingValidation, validate_finishing};
use super::zlevel::generate_zlevel;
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
        // 3D finishing with a bull nose: not supported (only its material
        // removal is modelled).
        RemovalProfile::Torus { .. } => Err(ThreeDFinishingError::UnsupportedTool(
            t!("finish3d.generate.bull_nose").into(),
        )),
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
    if matches!(profile, RemovalProfile::FlatEnd) {
        notes.push(t!("finish3d.generate.flat_end").into());
    }

    // Phase 14.4 — prefer B-Rep surface-domain planning when enabled.
    if params.enable_surface_domain {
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

    let (xmin, xmax, ymin, ymax, zmin, zmax) = bounds_from_classification(&classification, frame);
    let pad = radius + params.transition_overlap_mm;
    let zlevel = generate_zlevel(
        brep,
        frame,
        &classification,
        params,
        radius,
        zmin - pad * 0.1,
        zmax + pad * 0.1,
    );
    let z_seed = zmax + params.retract_clearance_mm.max(1.0);
    let parallel = generate_parallel(
        brep,
        frame,
        &classification,
        params,
        radius,
        (xmin - pad, ymin - pad),
        (xmax + pad, ymax + pad),
        z_seed,
    );

    let retract = zmax + params.retract_clearance_mm.max(1.0);
    let merged = merge_finishing_passes(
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

//! Surface-domain planning orchestration (Phase 14.4).

use super::analyze::{SURFACE_DOMAIN_VERSION, SurfaceDomainAnalysis, analyze_brep_surfaces};
use super::partition::{
    MachiningRegion, RegionPartition, partition_regions, region_xy_bounds, tip_allowed_in_regions,
};
use super::region_quality::{RegionQualitySummary, summarize_region_quality};
use super::strategy::RegionStrategy;
use crate::cam::cut_frame::CutFrame;
use crate::cam::heightfield::RemovalProfile;
use crate::cam::stock::StockBox;
use crate::cam::threed_finishing::classify::{SlopeClassification, classify_brep_slopes};
use crate::cam::threed_finishing::merge::{MergedFinishingPath, merge_finishing_passes_ex};
use crate::cam::threed_finishing::parallel::{ParallelPass, ParallelResult, generate_parallel};
use crate::cam::threed_finishing::params::ThreeDFinishingParams;
use crate::cam::threed_finishing::quality::{
    FinishingQualityInput, FinishingQualityReport, assess_finishing_quality,
};
use crate::cam::threed_finishing::refine::{
    RefineInput, RefineOutcome, RefinementLimits, RefinementReport, refine_finishing,
};
use crate::cam::threed_finishing::validate::{FinishingValidation, validate_finishing};
use crate::cam::threed_finishing::zlevel::{ZLevelPass, ZLevelResult, generate_zlevel};
use crate::cam::tool::CuttingToolSpec;
use crate::scene::object_id::ToolpathId;
use glam::DVec3;
use serde::{Deserialize, Serialize};
use std::path::Path;
use std::time::Instant;

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DomainTimingsMs {
    pub analyze_ms: f64,
    pub partition_ms: f64,
    pub reach_ms: f64,
    pub strategy_ms: f64,
    pub path_ms: f64,
    pub quality_ms: f64,
    pub refine_ms: f64,
    pub total_ms: f64,
}

#[derive(Debug, Clone)]
pub struct SurfaceDomainPlan {
    pub version: String,
    pub analysis: SurfaceDomainAnalysis,
    pub partition: RegionPartition,
    pub classification: SlopeClassification,
    pub merged: MergedFinishingPath,
    pub validation: FinishingValidation,
    pub quality_before: Option<FinishingQualityReport>,
    pub quality_after: Option<FinishingQualityReport>,
    pub refinement: Option<RefinementReport>,
    pub region_quality: Option<RegionQualitySummary>,
    pub timings: DomainTimingsMs,
    pub notes: Vec<String>,
    pub incomplete: bool,
}

fn filter_zlevel(
    z: ZLevelResult,
    regions: &[MachiningRegion],
    analysis: &SurfaceDomainAnalysis,
    frame: &CutFrame,
) -> ZLevelResult {
    let mut passes = Vec::new();
    let mut notes = z.notes;
    for p in z.passes {
        let tips: Vec<DVec3> = p
            .tip
            .iter()
            .copied()
            .filter(|t| tip_allowed_in_regions(*t, regions, analysis, frame))
            .collect();
        let contact: Vec<DVec3> = if tips.len() == p.tip.len() {
            p.contact
        } else {
            // Keep contact aligned loosely by nearest tip filter — use tip-only pass.
            tips.clone()
        };
        if tips.len() >= 2 {
            passes.push(ZLevelPass {
                z_local: p.z_local,
                closed: p.closed,
                contact,
                tip: tips,
            });
        }
    }
    if passes.is_empty() {
        notes.push(t!("finish3d.domain.no_zlevel_tips").into());
    }
    ZLevelResult {
        passes,
        rejected_empty_levels: z.rejected_empty_levels,
        notes,
    }
}

fn filter_parallel(
    par: ParallelResult,
    regions: &[MachiningRegion],
    analysis: &SurfaceDomainAnalysis,
    frame: &CutFrame,
) -> ParallelResult {
    let mut passes = Vec::new();
    let mut notes = par.notes;
    for p in par.passes {
        let mut tip = Vec::new();
        let mut contact = Vec::new();
        for (t, c) in p.tip.iter().zip(p.contact.iter()) {
            if tip_allowed_in_regions(*t, regions, analysis, frame) {
                tip.push(*t);
                contact.push(*c);
            } else if tip.len() >= 2 {
                // Split run — flush contiguous allowed segment.
                passes.push(ParallelPass {
                    line_index: p.line_index,
                    contact: std::mem::take(&mut contact),
                    tip: std::mem::take(&mut tip),
                });
            } else {
                tip.clear();
                contact.clear();
            }
        }
        if tip.len() >= 2 {
            passes.push(ParallelPass {
                line_index: p.line_index,
                contact,
                tip,
            });
        }
    }
    if passes.is_empty() {
        notes.push(t!("finish3d.domain.no_parallel_tips").into());
    }
    ParallelResult { passes, notes }
}

/// Need Z-Level / Parallel based on region strategies.
fn strategy_needs(regions: &[MachiningRegion]) -> (bool, bool) {
    let mut need_z = false;
    let mut need_p = false;
    for r in regions.iter().filter(|r| r.reach.status.is_machinable()) {
        match r.strategy {
            RegionStrategy::ZLevel => need_z = true,
            RegionStrategy::Parallel | RegionStrategy::BoundaryFinishing => need_p = true,
            RegionStrategy::ZLevelAndParallel => {
                need_z = true;
                need_p = true;
            }
            RegionStrategy::Unmachinable | RegionStrategy::Uncertain => {}
        }
    }
    // If nothing selected but reachable regions exist, keep both (safe).
    if !need_z && !need_p && regions.iter().any(|r| r.reach.status.is_machinable()) {
        return (true, true);
    }
    (need_z, need_p)
}

pub struct DomainPlanInput<'a> {
    pub brep: &'a Path,
    pub frame: &'a CutFrame,
    pub tool: &'a CuttingToolSpec,
    pub params: &'a ThreeDFinishingParams,
    pub id: ToolpathId,
    pub name: &'a str,
    pub feed: f64,
    pub spindle: f64,
    pub stock: Option<&'a StockBox>,
    pub keepouts: &'a [(DVec3, f64)],
    pub run_quality: bool,
    pub run_refine: bool,
}

/// Full surface-domain planning cycle.
pub fn plan_surface_domain(input: DomainPlanInput<'_>) -> Result<SurfaceDomainPlan, String> {
    let t0 = Instant::now();
    let mut notes = Vec::new();
    let profile = RemovalProfile::from_tool(input.tool);
    if matches!(profile, RemovalProfile::Unsupported) {
        return Err(t!("finish3d.domain.unsupported_profile").into());
    }

    let ta = Instant::now();
    let analysis = analyze_brep_surfaces(
        input.brep,
        input.params.classify_uv_frac,
        input.params.chord_tol_mm.max(0.1),
    );
    let analyze_ms = ta.elapsed().as_secs_f64() * 1000.0;
    notes.extend(analysis.messages.iter().cloned());

    let tp = Instant::now();
    let partition = partition_regions(
        &analysis,
        input.frame,
        input.tool,
        profile,
        input.params.thresholds,
        input.keepouts,
    );
    let partition_ms = tp.elapsed().as_secs_f64() * 1000.0;
    // reach+strategy folded into partition.
    let reach_ms = partition_ms * 0.4;
    let strategy_ms = partition_ms * 0.2;
    notes.extend(partition.messages.iter().cloned());

    let classification = classify_brep_slopes(
        input.brep,
        input.frame.z,
        input.params.thresholds,
        input.params.classify_uv_frac,
    )
    .map_err(|e| e)?;

    let radius = (input.tool.diameter * 0.5).max(0.05);
    let bounds = region_xy_bounds(&partition.regions, input.frame).unwrap_or_else(|| {
        // Fallback to classification bounds.
        let mut xmin = f64::INFINITY;
        let mut xmax = f64::NEG_INFINITY;
        let mut ymin = f64::INFINITY;
        let mut ymax = f64::NEG_INFINITY;
        let mut zmin = f64::INFINITY;
        let mut zmax = f64::NEG_INFINITY;
        for s in &classification.samples {
            let l = input.frame.local(s.point);
            xmin = xmin.min(l.x);
            xmax = xmax.max(l.x);
            ymin = ymin.min(l.y);
            ymax = ymax.max(l.y);
            zmin = zmin.min(l.z);
            zmax = zmax.max(l.z);
        }
        if !xmin.is_finite() {
            (-10.0, 10.0, -10.0, 10.0, -5.0, 5.0)
        } else {
            (xmin, xmax, ymin, ymax, zmin, zmax)
        }
    });
    let (xmin, xmax, ymin, ymax, zmin, zmax) = bounds;
    let pad = radius + input.params.transition_overlap_mm;
    let (need_z, need_p) = strategy_needs(&partition.regions);

    let tpath = Instant::now();
    let zlevel_raw = if need_z {
        generate_zlevel(
            input.brep,
            input.frame,
            &classification,
            input.params,
            radius,
            zmin - pad * 0.1,
            zmax + pad * 0.1,
        )
    } else {
        ZLevelResult {
            passes: Vec::new(),
            rejected_empty_levels: 0,
            notes: vec![t!("finish3d.domain.no_zlevel_regions").into()],
        }
    };
    let z_seed = zmax + input.params.retract_clearance_mm.max(1.0);
    let parallel_raw = if need_p {
        generate_parallel(
            input.brep,
            input.frame,
            &classification,
            input.params,
            radius,
            (xmin - pad, ymin - pad),
            (xmax + pad, ymax + pad),
            z_seed,
        )
    } else {
        ParallelResult {
            passes: Vec::new(),
            notes: vec![t!("finish3d.domain.no_parallel_regions").into()],
        }
    };

    let zlevel = filter_zlevel(zlevel_raw, &partition.regions, &analysis, input.frame);
    let parallel = filter_parallel(parallel_raw, &partition.regions, &analysis, input.frame);

    let retract = zmax + input.params.retract_clearance_mm.max(1.0);
    let merged = merge_finishing_passes_ex(
        input.id,
        input.name,
        input.frame,
        &zlevel,
        &parallel,
        retract,
        input.feed.max(1.0),
        input.spindle.max(0.0),
        input.tool.pocket,
        input.params.transition_overlap_mm.max(0.2),
        input.params.entry_ramp_slope,
        input.params.rest_above_part_mm.and_then(|t| {
            Some(crate::cam::threed_finishing::merge::EntryFloor {
                map: std::sync::Arc::new(crate::cam::threed_finishing::top_map::TopMap::from_brep(input.brep, input.frame)?),
                radius: radius + t,
                above: t,
                tool_radius: radius,
                corner: input.params.corner(radius),
            })
        }),
    );
    let path_ms = tpath.elapsed().as_secs_f64() * 1000.0;
    notes.extend(merged.notes.iter().cloned());

    let parallel_mids: Vec<(DVec3, DVec3)> = parallel
        .passes
        .iter()
        .filter(|p| p.tip.len() >= 2)
        .map(|p| (p.tip[0], *p.tip.last().unwrap()))
        .collect();
    let validation = validate_finishing(
        &merged,
        &classification,
        input.params,
        radius,
        &parallel_mids,
    );
    notes.extend(validation.messages.iter().cloned());

    let mut quality_before = None;
    let mut quality_after = None;
    let mut refinement = None;
    let mut region_quality = None;
    let mut quality_ms = 0.0;
    let mut refine_ms = 0.0;

    let mut toolpath = merged.toolpath.clone();
    let mut incomplete = !validation.ok;

    if input.run_quality {
        let tq = Instant::now();
        let q = assess_finishing_quality(FinishingQualityInput {
            brep: input.brep,
            toolpath: &toolpath,
            frame: input.frame,
            params: input.params,
            profile,
            tool_radius: radius,
            flute_length: input.tool.flute_length.max(0.0),
            stock: input.stock,
            keepouts: input.keepouts,
        });
        quality_ms = tq.elapsed().as_secs_f64() * 1000.0;
        region_quality = Some(summarize_region_quality(
            &partition.regions,
            &q,
            radius * 2.0,
        ));
        if !q.ok {
            incomplete = true;
        }
        quality_before = Some(q.clone());
        quality_after = Some(q);

        if input.run_refine {
            let tr = Instant::now();
            let mut limits = RefinementLimits::default();
            limits.enabled = true;
            let rr = refine_finishing(RefineInput {
                brep: input.brep,
                toolpath: &toolpath,
                frame: input.frame,
                params: input.params,
                limits: &limits,
                profile,
                tool_radius: radius,
                flute_length: input.tool.flute_length.max(0.0),
                feed: input.feed,
                spindle_rpm: input.spindle,
                stock: input.stock,
                keepouts: input.keepouts,
            });
            refine_ms = tr.elapsed().as_secs_f64() * 1000.0;
            if matches!(
                rr.outcome,
                RefineOutcome::TargetReached | RefineOutcome::ImprovedButIncomplete
            ) {
                toolpath = rr.refined_toolpath.clone();
                quality_after = Some(rr.final_quality.clone());
                if let Some(qa) = &quality_after {
                    region_quality = Some(summarize_region_quality(
                        &partition.regions,
                        qa,
                        radius * 2.0,
                    ));
                }
                notes.push(t!(
                    "finish3d.domain.refine_tracks",
                    outcome = rr.outcome.label(),
                    n = rr.total_added_tracks
                ));
            } else {
                notes.push(format!(
                    "14.3 refine: {} — {}",
                    rr.outcome.label(),
                    rr.abort_reason
                ));
            }
            refinement = Some(rr);
        }
    }

    // Rebuild merged with possibly refined toolpath
    let mut merged = merged;
    merged.toolpath = toolpath;

    Ok(SurfaceDomainPlan {
        version: SURFACE_DOMAIN_VERSION.into(),
        analysis,
        partition,
        classification,
        merged,
        validation,
        quality_before,
        quality_after,
        refinement,
        region_quality,
        timings: DomainTimingsMs {
            analyze_ms,
            partition_ms,
            reach_ms,
            strategy_ms,
            path_ms,
            quality_ms,
            refine_ms,
            total_ms: t0.elapsed().as_secs_f64() * 1000.0,
        },
        notes,
        incomplete,
    })
}

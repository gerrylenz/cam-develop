//! Phase 14.3/14.8 — quality-driven local finishing path refinement.
//!
//! Quality authority: `quality.continuous.v1` + `quality.surface_norm.v2`.
//! Phase 14.8 adds a geometric quality map for local targeting.
//! Does not mutate Occupancy / ExportSafetyPermit / ReleaseClass.

#[cfg(test)]
mod adaptive_path;
mod candidate;
mod curvature;
#[cfg(test)]
mod error_breakdown;
#[cfg(test)]
mod error_region_guide;
mod evaluate;
mod limits;
mod merge_append;
mod plan;
mod provenance;
mod quality_map;
mod refine_loop;
mod regional;
mod targets;

#[cfg(test)]
pub use adaptive_path::{ADAPTIVE_PATH_VERSION, AdaptivePathMode, AdaptivePathResult, plan_adaptive_ballnose_path};
pub use curvature::{CurvatureReliability, analyze_curvature_at, curvature_adaptive_stepover, summarize_region_curvature};
pub(crate) use curvature::{LocalCurvatureSample, SolidAssignment, analyze_curvature_at_ex};
#[cfg(test)]
pub use curvature::{CurvatureClass, MaterialSideStatus, RegionCurvatureSummary, analyze_curvature_at_ex2, classify_curvature, material_probe_eps_ladder, material_side_consensus, material_side_from_probes, orient_sample_to_material, relative_ballnose_radius, theoretical_scallop_stepover, tool_view_kappa};
#[cfg(test)]
pub use error_breakdown::{ErrorAreaBreakdown, ParetoMetricStatus, breakdown_with_map, compare_metric_pareto, evaluate_candidate_multidim};
#[cfg(test)]
pub use error_region_guide::{ERROR_REGION_GUIDE_VERSION, analyze_error_regions};
pub use evaluate::RefineOutcome;
#[cfg(test)]
pub use evaluate::{QualitySnapshot, is_geometric_improvement, snapshot};
pub use limits::RefinementLimits;
#[cfg(test)]
pub use plan::{CandidatePlanReport, RegionPlanPriority, StepoverPlanMode, adaptive_local_stepover, attach_envelope_diagnostics, plan_refinement_targets, plan_refinement_targets_ex};
#[cfg(test)]
pub use provenance::{diagnosis_stale, quality_report_fingerprint, toolpath_content_fingerprint};
#[cfg(test)]
pub use quality_map::{QualityErrorClass, QualityErrorRegion, QualityMap, QualityMapEntry, ReachabilityStatus, build_quality_map};
pub use refine_loop::{RefineInput, RefinementReport, refine_finishing};
#[cfg(test)]
pub use regional::{REG_ERR_AREA_ABS_MM2, REG_ERR_AREA_REL, RegionalDeltaStatus, accept_refinement_with_regional_balance, compare_regional_quality};
#[cfg(test)]
pub use targets::{DeficitClass, extract_refinement_targets};

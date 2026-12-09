//! Phase 13.1–13.6 — Restmaterial components, candidates, transactional preflight,
//! multi-strategy global planning, adaptive classification.
//!
//! Strategies: StockClearing, Pocket, Contour. No second CAM engine or Occupancy.

pub mod accessibility;
pub mod adaptive_audit;
pub mod brep_collision;
pub mod candidate;
pub mod classify;
pub mod collision_accel;
pub mod components;
pub mod contour_rest;
pub mod execute;
pub mod global_plan;
#[cfg(test)]
pub mod motion_coverage;
pub mod obstacles;
pub mod preflight;
pub mod prismatic_analytic;
pub mod silhouette;

pub use accessibility::{AccessibilityContext, CollisionStatus};
#[cfg(test)]
pub use accessibility::{AccessibilityFinding, RestAccessStatus, SweptCollisionReport, ToolAssemblyProfile, ToolComponent, assess_assembly_motion, assess_axis_occupancy_clearance, assess_swept_assembly_collision, assess_toolpath_accessibility, collect_obstacles, merge_findings};
pub use adaptive_audit::preflight_adaptive_engage_gate;
#[cfg(test)]
pub use adaptive_audit::{EngageRefKind, audit_engage, audit_engage_with_ref, band_region_has_occupancy, count_trochoid_loops, engage_terms_from_configured, estimate_trochoid_guide_spacing_mm, exact_planar_wall_engage_mm, filter_adaptive_candidates_heightfield, geometric_guide_stepover_from_engage_mm, geometric_loop_radius_from_engage_mm, independent_disk_radial_engage_upper_mm, independent_engage_crescent_along_tips, independent_engage_from_toolpath, independent_trochoid_guide_engage_upper_mm};
#[cfg(test)]
pub use brep_collision::{BrepCollisionResult, analytic_aabb_distance, classify_cylinder_vs_brep, distance_between_shapes, materialize_aabb_box_brep, step_to_brep_file, validate_shape};
pub use candidate::{RestMachiningCandidate, RestMachiningStatus, evaluate_rest_candidates};
#[cfg(test)]
pub use candidate::{RestCandidateReject, adaptive_loop_radius_mm, adaptive_max_engage_mm, contour_erode_mm, independent_engage_from_loop_radius_mm, independent_engage_from_stepover_mm, independent_radial_engage_vs_occupancy_mm, pocket_erode_mm, safe_erode_mm};
pub use classify::{RestComponentFeatures3D, RestReachability, component_reachability};
#[cfg(test)]
pub use classify::{RestSurfaceClass, classify_from_features, extract_component_features, flute_reaches_depth};
pub use collision_accel::{begin_collision_profile, end_collision_profile, reset_shape_cache, set_shape_cache_enabled};
#[cfg(test)]
pub use collision_accel::{analytic_point_to_swept_cylinder_separation, axes_orientation_compatible, bump_collision_session_epoch, conservative_swept_broad_aabb, conservative_swept_cylinder_params, conservative_swept_radius_mm, cylinder_world_aabb, fixed_axis_precondition, may_skip_brep_narrow, mid_cylinder_contains_swept_sample, reset_bounding_cache, resolve_cad_bounds_world, set_envelope_endpoint_check, set_force_cutting_narrow, set_legacy_narrow_phase, set_prismatic_analytic_narrow, set_swept_lazy_subdivide, set_tight_swept_broad_phase};
pub use components::{Connectivity, RestMaterialComponent, extract_rest_components};
#[cfg(test)]
pub use components::RestComponentId;
#[cfg(test)]
pub use components::RestMaterialFingerprint;
#[cfg(test)]
pub use contour_rest::{Z_BAND_MERGE_IOU, parallel_inset_outer_world, partition_z_bands, plan_contour_depths, topology_counts};
pub use execute::rest_simulation_flute_mm;
#[cfg(test)]
pub use execute::{build_rest_toolpath_job, generate_rest_toolpath, generate_rest_toolpath_with_hf, optimize_rest_toolpath_duplicates, simulate_rest_toolpath, simulate_rest_toolpath_profiled};
pub use global_plan::{
    GlobalRestAbortReason, GlobalRestPlan, GlobalRestPlanStepAudit, RestPlanCandidateStage,
    RestPlanScoreWeights, preflight_has_progress, rank_and_sequence, select_next_candidate_index,
};
pub use obstacles::GeometryQuality;
#[cfg(test)]
pub use obstacles::{CadObstacleGeometry, ObstacleKind};
pub use preflight::{RestMachiningPreflightStatus, RestPreflightPackage, run_rest_preflight_with_export_wcs};
#[cfg(test)]
pub use preflight::{RestMachiningPreflight, evaluate_preflight_diagnosis, measure_toolpath_economics, preflight_existing_toolpath, run_rest_preflight, run_rest_preflight_ex};
#[cfg(test)]
pub use silhouette::extract_rest_region;

//! CAM foundation — toolpaths, tools, playback, 2.5D removal + SDF sample.
//!
//! Owns toolpath / tool / stock session data independently of OCCT and wgpu.
//! Scene nodes reference these IDs; the renderer draws toolpaths as overlays.
//!
//! Prompt 8: [`engine`] + [`feature_recognition`] + planning / setups / validation.

pub mod cancel;
pub mod chamfer;
pub mod nest;
pub mod part_zero;
pub mod plasma;
pub mod shared_cuts;
pub mod surface_level;
pub mod chuck_model;
pub mod engraving_tool;
pub mod engrave_template;
pub mod lettering;
pub mod line_font;
pub mod collision;
pub mod collision_diagnostic;
pub mod cut_frame;
pub mod engagement_guard;
pub mod cutting_data;
pub mod engagement_angle;
pub mod entry_calc;
pub mod engine;
pub mod export_fidelity;
pub mod export_safety;
pub mod face_mapped_mesh;
pub mod feasibility;
pub mod feature;
pub mod feature_recognition;
pub mod finding_classification;
#[cfg(test)]
mod finding_classification_tests;
#[cfg(test)]
mod m34_face_stock_clearing_tests;
#[cfg(test)]
mod m36_engagement_guard_tests;
pub mod geometry_coverage_policy;
pub mod geometry_prep;
pub mod geometry_quality;
pub mod geometry_snapshot;
pub mod heightfield;
pub mod identity_hash;
pub mod job_identity;
pub mod machine;
pub mod mantle;
pub mod machine_kinematics;
#[cfg(test)]
mod machine_kinematics_tests;
pub mod material_side;
pub mod occupancy;
pub mod octree;
pub mod octree_async;
pub mod operations;
pub mod path_check;
pub mod pocket_open_sides;
pub mod center_drilling;
pub mod reaming;
pub mod tapping;
pub mod cutter_comp;
pub mod drill_cycle;
pub mod arc_fit;
#[cfg(test)]
mod tool_sweep_accuracy_tests;
#[cfg(test)]
mod ball_nose_sweep_completeness_tests;
#[cfg(test)]
mod flute_and_bull_mill_sweep_tests;
#[cfg(test)]
mod rest_mesh_gpu_upload_tests;
#[cfg(test)]
mod frame_sync_world_fixed_rest_tests;
#[cfg(test)]
mod rest_volume_vs_heightfield_tests;
#[cfg(test)]
mod adaptive_octree_spec_measurement_tests;
#[cfg(test)]
mod occupancy_conservative_integrity_tests;
#[cfg(test)]
mod octree_query_semantics_tests;
#[cfg(test)]
mod rest_material_3d_e2e_tests;
#[cfg(test)]
mod rest_cell_size_and_seek_tests;
#[cfg(test)]
mod sweep_reference_and_seek_profile_tests;
#[cfg(test)]
mod rest_volume_deviation_seek_budget_tests;
#[cfg(test)]
mod octree_lazy_lifecycle_tests;
#[cfg(test)]
mod octree_async_build_tests;
#[cfg(test)]
mod octree_request_generation_tests;
#[cfg(test)]
mod raster_resolution_error_bound_tests;
#[cfg(test)]
mod rest_resolution_profile_budget_tests;
#[cfg(test)]
mod target_geometry_vs_rest_volume_tests;
#[cfg(test)]
mod brep_swept_collision_tests;
#[cfg(test)]
mod brep_swept_optimisation_safety_tests;
#[cfg(test)]
mod swept_geometry_preflight_identity_tests;
#[cfg(test)]
mod brep_swept_broad_phase_cache_tests;
#[cfg(test)]
mod broad_phase_cylinder_enclosure_tests;
#[cfg(test)]
mod broad_phase_vs_narrow_reference_tests;
#[cfg(test)]
mod contour_rest_multi_band_tests;
#[cfg(test)]
mod contour_rest_machining_3d_tests;
#[cfg(test)]
mod occupancy_remaining_balance_tests;
#[cfg(test)]
mod rest_engage_matrix_filter_tests;
#[cfg(test)]
mod rest_engage_reference_filter_tests;
#[cfg(test)]
mod adaptive_rest_machining_3d_tests;
#[cfg(test)]
mod swept_lazy_subdivision_safety_tests;
#[cfg(test)]
mod rest_diagnose_occupancy_identity_tests;
#[cfg(test)]
mod tip_stamp_preflight_profile_tests;
#[cfg(test)]
mod center_inside_candidates_scanline_tests;
#[cfg(test)]
mod gui_preflight_stage_profile_tests;
#[cfg(test)]
mod rest_components_machining_tests;
#[cfg(test)]
mod geometry_hardening_occt_differential_tests;
#[cfg(test)]
mod motion_chain_coverage_tests;
#[cfg(test)]
mod gcode_export_fidelity_tests;
#[cfg(test)]
mod wcs_consistent_export_tests;
#[cfg(test)]
mod prepared_export_unified_tests;
#[cfg(test)]
mod job_identity_seal_stale_tests;
#[cfg(test)]
mod blake3_identity_binding_tests;
#[cfg(test)]
mod geometry_coverage_policy_tests;
#[cfg(test)]
mod release_semantics_e2e_tests;
#[cfg(test)]
mod gcode_export_safety_all_paths_tests;
#[cfg(test)]
mod transactional_preflight_gate_tests;
#[cfg(test)]
mod classical_swept_export_clearance_tests;
#[cfg(test)]
mod tool_assembly_coverage_stock_tests;
#[cfg(test)]
mod exact_brep_tool_envelope_tests;
#[cfg(test)]
mod certified_cad_enclosure_tests;
#[cfg(test)]
mod release_certificate_adversarial_tests;
#[cfg(test)]
mod classical_export_realistic_tools_e2e_tests;
#[cfg(test)]
mod coverage_provenance_export_api_tests;
#[cfg(test)]
mod pocket_rest_machining_tests;
#[cfg(test)]
mod contour_rest_strategy_flute_tests;
#[cfg(test)]
mod global_rest_planning_tests;
#[cfg(test)]
mod rest_classification_reachability_tests;
#[cfg(test)]
mod tool_assembly_access_preflight_tests;
#[cfg(test)]
mod swept_volume_collision_shaft_tests;
#[cfg(test)]
mod machine_space_obstacles_tests;
#[cfg(test)]
mod finishing_3d_zlevel_parallel_tests;
mod region_correspondence_tests;
mod quality_map_candidate_tests;
#[cfg(test)]
mod ball_nose_curvature_stepover_tests;
#[cfg(test)]
mod curvature_material_side_tests;
#[cfg(test)]
mod material_side_probe_robustness_tests;
#[cfg(test)]
mod multi_solid_material_side_tests;
#[cfg(test)]
mod ball_nose_scallop_envelope_tests;
#[cfg(test)]
mod brep_finishing_quality_tests;
#[cfg(test)]
mod facing_void_island_classification_tests;
#[cfg(test)]
mod facing_material_side_robustness_tests;
#[cfg(test)]
mod face_milling_viewport_tests;
#[cfg(test)]
mod keepout_overlay_tests;
#[cfg(test)]
mod contour_void_keepout_release_tests;
#[cfg(test)]
mod geometry_epoch_cache_tests;
#[cfg(test)]
mod material_side_authority_tests;
#[cfg(test)]
mod pocket_clearance_material_side_tests;
mod tool_holder_motion_collision_tests;
#[cfg(test)]
mod finishing_track_scallop_tests;
#[cfg(test)]
mod adaptive_pocket_coverage_tests;
#[cfg(test)]
mod pocket_clearance_cost_selection_tests;
#[cfg(test)]
mod pocket_ridge_clearance_generators_tests;
#[cfg(test)]
mod spiral_ring_link_audit_tests;
#[cfg(test)]
mod offset_ring_raw_audit_tests;
#[cfg(test)]
mod spiral_path_geometry_tests;
#[cfg(test)]
mod offset_ring_spiral_tests;
mod gui_pocket_strategy_path_tests;
#[cfg(test)]
mod regional_pocket_orchestration_tests;
#[cfg(test)]
mod face_milling_material_clearance_tests;
#[cfg(test)]
mod brep_facing_path_coverage_tests;
#[cfg(test)]
mod face_coverage_keepout_origin_tests;
#[cfg(test)]
mod face_milling_height_keepout_tests;
#[cfg(test)]
mod geometry_snapshot_identity_tests;
mod pocket_topology_tests;
#[cfg(test)]
mod local_finishing_refinement_tests;
#[cfg(test)]
mod surface_domain_partition_tests;
#[cfg(test)]
mod surface_quality_metrics_tests;
#[cfg(test)]
mod jacobian_surface_integration_tests;
#[cfg(test)]
mod jacobian_quadrature_adversarial_tests;
mod quality_map_refinement_tests;
mod regional_quality_balance_tests;
#[cfg(test)]
mod tilted_face_facing_tests;
#[cfg(test)]
mod countersink_uncertain_gate_tests;
#[cfg(test)]
mod cone_ellipse_recognition_tests;
#[cfg(test)]
mod gui_plan_data_path_tests;
#[cfg(test)]
mod step_import_removal_tests;
#[cfg(test)]
mod playback_heightfield_sync_tests;
#[cfg(test)]
mod removal_metrics_tests;
#[cfg(test)]
mod cell_removal_metrics_tests;
#[cfg(test)]
mod inclined_feature_frame_tests;
pub mod planning;
pub mod path_walk;
pub mod playback;
mod pocket_links_validation_tests;
pub mod pocket_strategy;
pub mod project;
pub mod reference;
pub mod rest_machining;
pub mod rest_material_compare;
pub mod rest_material_display;
pub mod rest_dexel;
pub mod rest_dexel_mesh;
pub mod rest_radial;
pub mod surface_measure;
pub mod part_details;
pub(crate) mod part_edge;
pub mod part_gouge;
#[cfg(test)]
mod m42_dexel_tests;
#[cfg(test)]
mod m43_live_rest_tests;
#[cfg(test)]
mod rim_notch_faced_pocket_tests;
#[cfg(test)]
mod m45_tool_reach_tests;
pub mod rest_volume3d;
pub mod rest_motion_check;
pub mod confirmation;
pub mod sacrificial_plate;
pub mod refusal;
pub mod touching_bodies;
pub mod relief_grooves;
pub mod rotary_mesh;
pub mod turning;
pub mod tube_end;
pub mod tube_window;
pub mod holder_room;
pub mod wrap;
pub mod linuxcnc_post;
pub mod nc_post;
pub mod safe_height;
pub mod safety_overlay;
pub mod display_settings;
pub mod session;
pub mod setup;
pub mod stock;
pub mod stock_spec;
pub mod work_material;
pub mod holder_catalog;
pub mod nc_program;
pub mod thread;
pub mod strategy;
pub mod threed_finishing;
pub mod tolerance;
pub mod tool;
pub mod tool_anyway;
pub mod tool_assembly_cad;
pub mod tool_library;
pub mod tool_mesh;
pub mod tool_sensor;
pub mod toolpath;
pub mod toolpath_arc;
pub mod toolpath_export;
pub mod toolpath_gen;
pub mod toolpath_import;
pub mod toolpath_job;
#[cfg(test)]
mod u2_tilt_facing_tests;
#[cfg(test)]
mod u4_flatend_geometry_tests;
pub mod validation;
#[cfg(test)]
mod w1_2_material_balance_tests;
#[cfg(test)]
mod w1_3_facing_keepout_tests;
pub mod wcs;

pub use collision::CollisionKind;
pub use collision_diagnostic::CollisionCheckStatus;
pub use engine::CamEngine;
pub use export_fidelity::parse_cam_develop_export;
pub use feasibility::FeasibilityStatus;
pub use feature::FeatureKind;
pub use operations::OperationKind;
pub use path_check::save_collision_report;
pub use project::{load_cam_project, save_cam_project};
pub use rest_material_display::RestMaterialDisplayKind;
pub use session::CamSession;
pub use toolpath::{DEFAULT_RAPID_RATE, Toolpath, format_cycle_time};
pub use wcs::WcsFrame;

/// The program's cache folder (`$XDG_CACHE_HOME/cam-develop`, else
/// `~/.cache/cam-develop`): diagnostics and demo artefacts, never a fixed
/// user path in the code.
pub fn cache_dir() -> std::path::PathBuf {
    std::env::var_os("XDG_CACHE_HOME")
        .map(std::path::PathBuf::from)
        .or_else(|| std::env::var_os("HOME").map(|h| std::path::PathBuf::from(h).join(".cache")))
        .unwrap_or_else(std::env::temp_dir)
        .join("cam-develop")
}
#[cfg(test)]
mod mesh_measure_tests;

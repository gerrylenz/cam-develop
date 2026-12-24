//! CAM foundation — toolpaths, tools, playback, 2.5D removal + SDF sample.
//!
//! Owns toolpath / tool / stock session data independently of OCCT and wgpu.
//! Scene nodes reference these IDs; the renderer draws toolpaths as overlays.
//!
//! Prompt 8: [`engine`] + [`feature_recognition`] + planning / setups / validation.

pub mod cancel;
#[cfg(test)]
pub mod adaptive_mesh_validate;
#[cfg(test)]
pub mod adaptive_rest_mesh;
pub mod chamfer;
pub mod nest;
pub mod plasma;
pub mod shared_cuts;
pub mod chuck_model;
pub mod engraving_tool;
pub mod engrave_template;
pub mod collision;
pub mod collision_diagnostic;
pub mod cut_frame;
pub mod derived_mesh;
pub mod engagement_guard;
pub mod cutting_data;
pub mod engagement_angle;
pub mod entry_calc;
pub mod engine;
pub mod export_fidelity;
pub mod export_safety;
#[cfg(test)]
pub mod face_deviation;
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
#[cfg(test)]
pub mod mesh_deviation;
pub mod occupancy;
#[cfg(test)]
pub mod occupancy_leaf_index;
pub mod octree;
pub mod octree_async;
pub mod operations;
pub mod path_check;
pub mod pocket_open_sides;
#[cfg(test)]
pub mod path_repair;
pub mod center_drilling;
pub mod reaming;
pub mod tapping;
pub mod drill_cycle;
pub mod arc_fit;
#[cfg(test)]
mod phase10_1_sweep_tests;
#[cfg(test)]
mod phase10_2_profile_tests;
#[cfg(test)]
mod phase10_3_validation_tests;
#[cfg(test)]
mod phase10_4_gpu_tests;
#[cfg(test)]
mod phase10_5_validation_tests;
#[cfg(test)]
mod phase10_rest3d_tests;
#[cfg(test)]
mod phase11_0_spec_tests;
#[cfg(test)]
mod phase11_2_validation_tests;
#[cfg(test)]
mod phase11_3_query_tests;
#[cfg(test)]
mod phase11_4_mesh_tests;
#[cfg(test)]
mod phase11_5_validation_tests;
#[cfg(test)]
mod phase11_6_perf_tests;
#[cfg(test)]
mod phase11_7_index_tests;
#[cfg(test)]
mod phase12_0_e2e_tests;
#[cfg(test)]
mod phase12_1_validation_tests;
#[cfg(test)]
mod phase12_2_validation_tests;
#[cfg(test)]
mod phase12_3_validation_tests;
#[cfg(test)]
mod phase12_4_validation_tests;
#[cfg(test)]
mod phase12_5_validation_tests;
#[cfg(test)]
mod phase12_6_validation_tests;
#[cfg(test)]
mod phase12_7_validation_tests;
#[cfg(test)]
mod phase12_8_validation_tests;
#[cfg(test)]
mod phase130_validation_tests;
#[cfg(test)]
mod phase1310_validation_tests;
#[cfg(test)]
mod phase13111_validation_tests;
#[cfg(test)]
mod phase13112_validation_tests;
#[cfg(test)]
mod phase1311_validation_tests;
#[cfg(test)]
mod phase13121_validation_tests;
#[cfg(test)]
mod phase1312_validation_tests;
#[cfg(test)]
mod phase13131_validation_tests;
#[cfg(test)]
mod phase1313_validation_tests;
#[cfg(test)]
mod phase13141_validation_tests;
#[cfg(test)]
mod phase13142_validation_tests;
#[cfg(test)]
mod phase13143_validation_tests;
#[cfg(test)]
mod phase1314_validation_tests;
#[cfg(test)]
mod phase1315_validation_tests;
#[cfg(test)]
mod phase1316_validation_tests;
#[cfg(test)]
mod phase1317_validation_tests;
#[cfg(test)]
mod phase1318_validation_tests;
#[cfg(test)]
mod phase1319_validation_tests;
#[cfg(test)]
mod phase131_validation_tests;
#[cfg(test)]
mod phase1320_validation_tests;
#[cfg(test)]
mod phase1321_validation_tests;
#[cfg(test)]
mod phase1322_validation_tests;
#[cfg(test)]
mod phase1323_validation_tests;
#[cfg(test)]
mod phase1324_validation_tests;
#[cfg(test)]
mod phase1325_validation_tests;
#[cfg(test)]
mod phase1326_validation_tests;
#[cfg(test)]
mod phase1327_validation_tests;
#[cfg(test)]
mod phase1328_validation_tests;
#[cfg(test)]
mod phase1329_validation_tests;
#[cfg(test)]
mod phase132_validation_tests;
#[cfg(test)]
mod phase1330_validation_tests;
#[cfg(test)]
mod phase1331_validation_tests;
#[cfg(test)]
mod phase1332_validation_tests;
#[cfg(test)]
mod phase1333_validation_tests;
#[cfg(test)]
mod phase1334_validation_tests;
#[cfg(test)]
mod phase1335_validation_tests;
#[cfg(test)]
mod phase1336_validation_tests;
#[cfg(test)]
mod phase133_validation_tests;
#[cfg(test)]
mod phase134_validation_tests;
#[cfg(test)]
mod phase135_validation_tests;
#[cfg(test)]
mod phase136_validation_tests;
#[cfg(test)]
mod phase137_validation_tests;
#[cfg(test)]
mod phase138_validation_tests;
#[cfg(test)]
mod phase139_validation_tests;
#[cfg(test)]
mod phase140_validation_tests;
mod phase1411_validation_tests;
mod phase1412_validation_tests;
#[cfg(test)]
mod phase1413_validation_tests;
#[cfg(test)]
mod phase1414_validation_tests;
#[cfg(test)]
mod phase1415_validation_tests;
#[cfg(test)]
mod phase1416_validation_tests;
#[cfg(test)]
mod phase1417_validation_tests;
#[cfg(test)]
mod phase1418_validation_tests;
#[cfg(test)]
mod phase1419_validation_tests;
#[cfg(test)]
mod phase141_validation_tests;
#[cfg(test)]
mod phase1420_validation_tests;
#[cfg(test)]
mod phase1421_validation_tests;
#[cfg(test)]
mod phase1422_validation_tests;
#[cfg(test)]
mod phase1423_validation_tests;
#[cfg(test)]
mod phase1424_validation_tests;
#[cfg(test)]
mod phase1425_validation_tests;
#[cfg(test)]
mod phase14261_validation_tests;
#[cfg(test)]
mod phase1426_validation_tests;
#[cfg(test)]
mod phase1427_validation_tests;
mod phase1428_validation_tests;
#[cfg(test)]
mod phase1429_validation_tests;
#[cfg(test)]
mod phase142_validation_tests;
#[cfg(test)]
mod phase1430_validation_tests;
#[cfg(test)]
mod phase1431_validation_tests;
#[cfg(test)]
mod phase14321_validation_tests;
#[cfg(test)]
mod phase14322_validation_tests;
#[cfg(test)]
mod phase14323_korrektur2_validation_tests;
#[cfg(test)]
mod phase14323_korrektur_audit_tests;
#[cfg(test)]
mod phase14323_korrektur_validation_tests;
#[cfg(test)]
mod phase14323_validation_tests;
mod phase14325_validation_tests;
#[cfg(test)]
mod phase1432_validation_tests;
#[cfg(test)]
mod phase14331_validation_tests;
#[cfg(test)]
mod phase14332_validation_tests;
#[cfg(test)]
mod phase14333_validation_tests;
#[cfg(test)]
mod phase1433_validation_tests;
#[cfg(test)]
mod phase14341_validation_tests;
#[cfg(test)]
mod phase14350_validation_tests;
#[cfg(test)]
mod phase14351_validation_tests;
#[cfg(test)]
mod phase14352_validation_tests;
mod phase1436_validation_tests;
#[cfg(test)]
mod phase143_validation_tests;
#[cfg(test)]
mod phase144_validation_tests;
#[cfg(test)]
mod phase145_validation_tests;
#[cfg(test)]
mod phase146_validation_tests;
#[cfg(test)]
mod phase147_validation_tests;
mod phase148_validation_tests;
mod phase149_validation_tests;
#[cfg(test)]
mod phase6_tilt_tests;
#[cfg(test)]
mod phase7_1_validation_tests;
#[cfg(test)]
mod phase7_geometry_tests;
#[cfg(test)]
mod phase8_1_gui_flow_tests;
#[cfg(test)]
mod phase8_verification_tests;
#[cfg(test)]
mod phase9_2_playback_tests;
#[cfg(test)]
mod phase9_3_metrics_tests;
#[cfg(test)]
mod phase9_4_cell_metrics_tests;
#[cfg(test)]
mod phase9_verification_tests;
pub mod planning;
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
pub mod part_details;
pub mod part_gouge;
#[cfg(test)]
mod m42_dexel_tests;
#[cfg(test)]
mod m43_live_rest_tests;
#[cfg(test)]
mod m45_tool_reach_tests;
pub mod rest_volume3d;
pub mod rest_motion_check;
pub mod confirmation;
pub mod sacrificial_plate;
pub mod relief_grooves;
pub mod rotary_mesh;
pub mod turning;
pub mod holder_room;
pub mod wrap;
pub mod linuxcnc_post;
pub mod nc_post;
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
#[cfg(test)]
pub mod strategy_replan;
pub mod threed_finishing;
pub mod tolerance;
pub mod tool;
pub mod tool_anyway;
pub mod tool_assembly_cad;
pub mod tool_library;
pub mod tool_mesh;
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

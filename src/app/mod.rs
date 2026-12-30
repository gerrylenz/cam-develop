//! Application shell: egui/eframe host and shared UI state.

pub mod application;
pub mod build_info;
pub mod chuck_align;
pub mod body_roles;
pub mod model_reload;
pub mod clamping;
#[cfg(test)]
mod clamping_tests;
pub mod commands;
pub mod op_dialog;
pub mod op_status;
pub mod part_move;
pub mod part_pose;
pub mod project_io;
pub mod demo_recorder;
pub mod drawing;
pub mod fonts;
pub mod template_move;
#[cfg(test)]
mod drawing_tests;
pub mod plan_progress;
pub mod sim_machine_pose;
#[cfg(test)]
mod sim_machine_pose_tests;
#[cfg(test)]
mod pose_survey_tests;
#[cfg(test)]
mod op_status_tests;
#[cfg(test)]
mod export_collision_tests;
#[cfg(test)]
mod body_role_tests;
#[cfg(test)]
mod calc_mesh_tests;
#[cfg(test)]
mod fail_closed_tests;
#[cfg(test)]
mod one_obstacle_set_tests;
#[cfg(test)]
mod rest_follow_tests;
#[cfg(test)]
mod commands_tests;
pub mod state;
pub mod undo;
#[cfg(test)]
mod undo_tests;
pub mod setup_presets;
pub mod updater;
pub mod running;
pub mod appdata;

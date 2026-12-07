//! Automatic and manual machining planners.

pub(crate) mod automatic_planner;
mod dependency_graph;
mod manual_planner;

#[cfg(test)]
pub(crate) use automatic_planner::pick_pocket_tool_by_clearance;
pub use automatic_planner::{
    AutoPlanInput, PlanScope, is_trochoid_chosen_note, apply_tool_defaults, plan_automatic,
};
pub use dependency_graph::{build_edges_ex, build_edges_with, order_operations, order_operations_ex, order_operations_with};
pub use manual_planner::ManualPlanner;

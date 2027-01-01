//! Automatic and manual machining planners.

pub(crate) mod auto_corners;
pub(crate) mod automatic_planner;
mod dependency_graph;
mod manual_planner;
pub(crate) mod relief_detail;

#[cfg(test)]
pub(crate) use automatic_planner::pick_pocket_tool_by_clearance;
pub use automatic_planner::{
    AutoPlanInput, PlanScope, is_trochoid_chosen_note, apply_tool_defaults, plan_automatic,
};
pub use dependency_graph::{WHOLE_STOCK, build_edges_ex, DependencyEdge, order_operations_ex, shorten_travel, OuterContourOrder, WorkPlace};
pub(crate) use dependency_graph::short_tour;
pub use manual_planner::ManualPlanner;

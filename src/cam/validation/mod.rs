//! Geometric / tool / stock feasibility checks (Prompt 8).

mod geometry_validation;
mod island_validation;
mod stock_validation;
pub(crate) mod tool_validation;

#[cfg(test)]
mod tests;

pub use geometry_validation::check_geometry_with_body;
#[cfg(test)]
pub use geometry_validation::check_geometry;
pub use island_validation::{FacingInnerClass, check_islands, has_inside_outer_contour_tag, holds_at_every_height, classify_facing_inners, face_clearing_has_islands, facing_islands, facing_obstacle_set_ex, hole_of_floor, max_facing_tool_diameter, pocket_around_boss, pocket_around_face};
#[cfg(test)]
pub use island_validation::{CONTOUR_VOID_RADIAL_MARGIN_MM, classify_facing_inner, contour_inner_void_mask, facing_inner_void_mask, facing_islands_ex, polygonal_inner_keepouts_ex};
pub(crate) use stock_validation::aabb_max_along;
pub use stock_validation::{check_material_above_face, check_stock};
pub use tool_validation::check_tool;

use crate::cam::feasibility::{FeasibilityReport, FeasibilityStatus};
use crate::cam::feature::CamFeature;
use crate::cam::operations::CamOperation;
use crate::cam::setup::CamSetup;
use crate::cam::stock::StockBox;
use crate::cam::tool::CuttingToolSpec;
use crate::geometry::bounding_box::Aabb;

pub struct ValidationContext<'a> {
    pub feature: &'a CamFeature,
    pub operation: &'a CamOperation,
    pub tool: Option<&'a CuttingToolSpec>,
    pub setup: Option<&'a CamSetup>,
    pub stock: Option<&'a StockBox>,
    /// Optional CAD body AABB when stock missing.
    pub body_bounds: Option<&'a Aabb>,
    /// All features on the part (for island / boss interference).
    pub all_features: &'a [CamFeature],
}

/// Run all feasibility checks for one operation.
pub fn validate_operation(ctx: ValidationContext<'_>) -> FeasibilityReport {
    let mut report = FeasibilityReport::ok();

    let g = check_geometry_with_body(ctx.feature, ctx.operation, ctx.body_bounds);
    report.absorb(g);

    let t = check_tool(ctx.feature, ctx.operation, ctx.tool);
    report.absorb(t);

    let s = check_stock(ctx.feature, ctx.stock.map(|s| s.of_body(ctx.feature.body_id)), ctx.body_bounds);
    report.absorb(s);

    let above = check_material_above_face(
        ctx.feature,
        ctx.operation,
        ctx.stock.map(|s| s.of_body(ctx.feature.body_id)),
        ctx.body_bounds,
        ctx.tool,
    );
    report.absorb(above);

    let i = check_islands(ctx.feature, ctx.operation, ctx.all_features);
    report.absorb(i);

    // Machine capability: approach vs setup spindle (Phase 6 — not silent 3+2).
    if let Some(setup) = ctx.setup {
        let machine = crate::cam::strategy::evaluate_machine_capability(
            ctx.operation.approach,
            setup.tool_axis(),
        );
        report.absorb(machine.to_feasibility_report());
    } else {
        report.push(FeasibilityStatus::Unknown, "Kein Setup zugeordnet");
    }

    report
}

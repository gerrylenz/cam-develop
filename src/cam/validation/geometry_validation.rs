use crate::cam::feasibility::{FeasibilityReport, FeasibilityStatus};
use crate::cam::feature::{CamFeature, FeatureKind};
use crate::cam::operations::{CamOperation, OperationKind};
use crate::cam::strategy::evaluate_operation;
use crate::geometry::bounding_box::Aabb;

#[cfg(test)]
pub fn check_geometry(feature: &CamFeature, op: &CamOperation) -> FeasibilityReport {
    check_geometry_with_body(feature, op, None)
}

pub fn check_geometry_with_body(
    feature: &CamFeature,
    op: &CamOperation,
    body_bounds: Option<&Aabb>,
) -> FeasibilityReport {
    let mut report = FeasibilityReport::ok();
    let _ = body_bounds;

    if feature.dimensions.primary <= 0.0 && feature.dimensions.secondary <= 0.0 {
        report.push(FeasibilityStatus::Unknown, t!("validation.dims_missing"));
        return report;
    }

    // Shared geometric strategy gate (Phase 14) — same rules as Auto-Plan.
    let tool_axis = if op.approach.length_squared() > 1e-12 {
        op.approach
    } else {
        glam::DVec3::Z
    };
    let decision = evaluate_operation(feature, op, tool_axis);
    let strat = decision.to_feasibility_report();
    // (The B-Rep passes are not how a rest finishing or a pencil pass runs; its note says it.)
    for m in strat.messages.into_iter().filter(|m| !((op.rest_finish || op.pencil) && m == t!("strategy.threed.ok"))) {
        report.messages.push(m);
    }
    report.status = report.status.merge(strat.status);

    match (feature.kind, op.kind) {
        (FeatureKind::Hole, OperationKind::Drilling | OperationKind::CenterDrilling | OperationKind::Reaming | OperationKind::Tapping) => {
            if feature.dimensions.primary <= 0.0 {
                report.push(FeasibilityStatus::Unknown, t!("validation.hole_diameter_unknown"));
            }
            if feature.dimensions.depth <= 0.0
                && !matches!(feature.hole_kind, crate::cam::feature::HoleKind::Through)
            {
                report.push(FeasibilityStatus::Unknown, t!("validation.hole_depth_unknown"));
            }
        }
        (FeatureKind::Pocket, OperationKind::PocketMilling)
        | (FeatureKind::Slot, OperationKind::SlotMilling) => {
            let width = feature.dimensions.secondary.min(feature.dimensions.primary);
            if width <= 0.0 {
                report.push(FeasibilityStatus::Unknown, t!("validation.width_unknown"));
            }
            if feature.dimensions.depth <= 0.0 {
                report.push(FeasibilityStatus::Unknown, t!("validation.depth_unknown"));
            }
        }
        (FeatureKind::PlanarFace, OperationKind::FaceMilling)
        | (FeatureKind::PlanarFace, OperationKind::StockClearing)
        | (FeatureKind::PlanarFace, OperationKind::AdaptiveClearing)
        | (FeatureKind::PlanarFace, OperationKind::SideFacing)
        | (FeatureKind::PlanarFace, OperationKind::StepMilling)
        // The stairs of a step milling smoothed on the face.
        | (FeatureKind::PlanarFace, OperationKind::ThreeDFinishing)
        | (FeatureKind::Wrapped, OperationKind::Wrapping | OperationKind::WrappedVCarving | OperationKind::WrappedEngraving)
        | (FeatureKind::Mantle, OperationKind::MantleClearing)
        | (FeatureKind::TubeEnd, OperationKind::TubeEnd)
        | (FeatureKind::Pocket, OperationKind::AdaptiveClearing)
        | (FeatureKind::Contour | FeatureKind::Boss, OperationKind::ContourMilling)
        | (FeatureKind::Freeform, OperationKind::ThreeDRoughing | OperationKind::ThreeDFinishing)
        // Plasma: the operation cuts the whole plate, whichever feature holds it.
        | (_, OperationKind::PlasmaCutting) => {}
        (FeatureKind::Engraving, OperationKind::Engraving | OperationKind::VCarving) => {
            if feature.dimensions.secondary <= 0.0 || feature.dimensions.depth <= 0.0 {
                report.push(FeasibilityStatus::Unknown, t!("validation.stroke_unknown"));
            }
        }
        (FeatureKind::Pocket, OperationKind::ContourMilling) if feature.is_tube_window() => {}
        _ => {
            // Unusual pairs already flagged by strategy; keep a soft note if still Feasible.
            if matches!(report.status, FeasibilityStatus::Feasible) {
                report.push(
                    FeasibilityStatus::Limited,
                    t!("validation.unusual_pair", feature = feature.kind.label(), op = op.kind.label()),
                );
            }
        }
    }

    if op.approach.length_squared() < 1e-12 {
        report.push(FeasibilityStatus::Unknown, t!("validation.direction_missing"));
    }

    report
}

use crate::cam::feasibility::{FeasibilityReport, FeasibilityStatus};
use crate::cam::feature::{CamFeature, FeatureKind};
use crate::cam::operations::{CamOperation, OperationKind};
use crate::cam::stock::StockBox;
use crate::cam::tool::CuttingToolSpec;
use crate::geometry::bounding_box::Aabb;
use glam::DVec3;

pub fn check_stock(
    feature: &CamFeature,
    stock: Option<&StockBox>,
    body_bounds: Option<&Aabb>,
) -> FeasibilityReport {
    let mut report = FeasibilityReport::ok();
    let Some(bounds) = feature.bounds.as_ref() else {
        report.push(FeasibilityStatus::Unknown, t!("validation.feature_bbox_missing"));
        return report;
    };

    let stock_aabb = stock.map(|s| &s.aabb).or(body_bounds);
    let Some(stock_aabb) = stock_aabb else {
        report.push(
            FeasibilityStatus::Unknown,
            t!("validation.no_stock_for_check"),
        );
        return report;
    };

    let margin = 1e-3;
    let inside = bounds.min.x >= stock_aabb.min.x - margin
        && bounds.min.y >= stock_aabb.min.y - margin
        && bounds.min.z >= stock_aabb.min.z - margin
        && bounds.max.x <= stock_aabb.max.x + margin
        && bounds.max.y <= stock_aabb.max.y + margin
        && bounds.max.z <= stock_aabb.max.z + margin;

    if !inside {
        report.push(
            FeasibilityStatus::Limited,
            t!("validation.feature_outside_stock"),
        );
    }

    report
}

/// Face milling: stock/body protruding above the cut plane into the tool hemisphere.
/// Stock-aware facing clears overhang with stepdown; Limited only when overhang exceeds flute length.
pub fn check_material_above_face(
    feature: &CamFeature,
    op: &CamOperation,
    stock: Option<&StockBox>,
    body_bounds: Option<&Aabb>,
    tool: Option<&CuttingToolSpec>,
) -> FeasibilityReport {
    let mut report = FeasibilityReport::ok();
    if !matches!(op.kind, OperationKind::FaceMilling) {
        return report;
    }
    if !matches!(feature.kind, FeatureKind::PlanarFace) {
        return report;
    }
    let approach = op.approach.normalize_or_zero();
    if approach.length_squared() < 1e-12 {
        return report;
    }
    let face_h = feature.position.dot(approach);
    let mut material_hi = f64::NEG_INFINITY;
    let mut source = "";
    if let Some(s) = stock {
        let hi = aabb_max_along(&s.aabb, approach);
        if hi > material_hi {
            material_hi = hi;
            source = t!("validation.source_stock");
        }
    }
    if let Some(bb) = body_bounds {
        let hi = aabb_max_along(bb, approach);
        if hi > material_hi {
            material_hi = hi;
            source = t!("validation.source_body");
        }
    }
    if !material_hi.is_finite() {
        return report;
    }
    let overhang = material_hi - face_h;
    let skin = op.depth.max(0.5) + crate::geometry::tolerances::FACE_HEIGHT_EPS_MM;
    if overhang <= skin {
        return report;
    }
    let flute = tool.map(|t| t.flute_length.max(0.0)).unwrap_or(0.0);
    let removable = overhang + op.depth.max(0.0);
    if flute > 1e-6 && removable <= flute + 1e-6 {
        // Stock-aware facing can clear this with axial stepdown.
        return report;
    }
    report.push(
        FeasibilityStatus::Limited,
        t!(
            "validation.material_above_face",
            source = source,
            overhang = format!("{overhang:.1}"),
            flute = format!("{flute:.1}")
        ),
    );
    report
}

pub(crate) fn aabb_max_along(bb: &Aabb, axis: DVec3) -> f64 {
    let a = axis.normalize_or_zero();
    let corners = [
        DVec3::new(bb.min.x, bb.min.y, bb.min.z),
        DVec3::new(bb.min.x, bb.min.y, bb.max.z),
        DVec3::new(bb.min.x, bb.max.y, bb.min.z),
        DVec3::new(bb.min.x, bb.max.y, bb.max.z),
        DVec3::new(bb.max.x, bb.min.y, bb.min.z),
        DVec3::new(bb.max.x, bb.min.y, bb.max.z),
        DVec3::new(bb.max.x, bb.max.y, bb.min.z),
        DVec3::new(bb.max.x, bb.max.y, bb.max.z),
    ];
    corners
        .iter()
        .map(|c| c.dot(a))
        .fold(f64::NEG_INFINITY, f64::max)
}

//! Level-D helpers: void-skip masks and classify+clearance pairing (Phase 14.26).

use super::classify::classify_face_inners;
use super::clearance::{ClearancePolicy, void_skip_mask};
#[cfg(test)]
use super::clearance::VOID_RADIAL_MARGIN_MM;
#[cfg(test)]
use super::clearance::{CONTOUR_VOID_RADIAL_MARGIN_MM};
#[cfg(test)]
use super::clearance::ToolClearanceDecision;
#[cfg(test)]
use super::entry::MaterialSideEntry;
use super::identity::GeometryEpoch;
use crate::cam::feature::CamFeature;
use crate::cam::operations::OperationKind;
use glam::DVec3;

/// FaceMilling void-skip mask via central clearance (Facing policy).
#[cfg(test)]
pub fn facing_inner_void_mask(
    feature: &CamFeature,
    approach: DVec3,
    all: &[CamFeature],
) -> Vec<bool> {
    let epoch = GeometryEpoch::from_features(all);
    let entries = classify_face_inners(feature, approach, all, epoch);
    void_skip_mask(&entries, ClearancePolicy::Facing, all, approach, feature)
}

/// Contour void-skip mask via central clearance (Contour policy + 0.75 mm margin).
#[cfg(test)]
pub fn contour_inner_void_mask(
    feature: &CamFeature,
    approach: DVec3,
    all: &[CamFeature],
    tool_diameter_mm: f64,
    contour_depth_mm: f64,
) -> Vec<bool> {
    debug_assert!((CONTOUR_VOID_RADIAL_MARGIN_MM - VOID_RADIAL_MARGIN_MM).abs() < 1e-15);
    let epoch = GeometryEpoch::from_features(all);
    let entries = classify_face_inners(feature, approach, all, epoch);
    void_skip_mask(
        &entries,
        ClearancePolicy::Contour {
            tool_diameter_mm,
            engagement_depth_mm: contour_depth_mm,
        },
        all,
        approach,
        feature,
    )
}

#[cfg(test)]
/// Pocket void-skip mask via central clearance (Phase 14.27).
pub fn pocket_inner_void_mask(
    feature: &CamFeature,
    approach: DVec3,
    all: &[CamFeature],
    tool_diameter_mm: f64,
    pocket_depth_mm: f64,
) -> Vec<bool> {
    let epoch = GeometryEpoch::from_features(all);
    let entries = classify_face_inners(feature, approach, all, epoch);
    void_skip_mask(
        &entries,
        ClearancePolicy::Pocket {
            tool_diameter_mm,
            engagement_depth_mm: pocket_depth_mm,
        },
        all,
        approach,
        feature,
    )
}

/// Unified Level-D entry used by `CamEngine::toolpath_jobs`.
///
/// Face / Contour / Pocket share classification; only clearance policy differs.
/// `DenyAll` strategies still get an empty mask (legacy fail-closed).
pub fn void_skip_mask_for_operation(
    op_kind: OperationKind,
    feature: &CamFeature,
    approach: DVec3,
    all: &[CamFeature],
    tool_diameter_mm: f64,
    depth_mm: f64,
) -> Vec<bool> {
    let policy = ClearancePolicy::for_operation(op_kind, tool_diameter_mm, depth_mm);
    match policy {
        ClearancePolicy::DenyAll => Vec::new(),
        other => {
            let epoch = GeometryEpoch::from_features(all);
            let entries = classify_face_inners(feature, approach, all, epoch);
            void_skip_mask(&entries, other, all, approach, feature)
        }
    }
}

#[cfg(test)]
/// Classify + clearance decisions without mutating kinds (diagnostics / tests).
pub fn classify_and_clearance(
    feature: &CamFeature,
    approach: DVec3,
    all: &[CamFeature],
    policy: ClearancePolicy,
) -> Vec<(MaterialSideEntry, ToolClearanceDecision)> {
    let epoch = GeometryEpoch::from_features(all);
    let entries = classify_face_inners(feature, approach, all, epoch);
    entries
        .into_iter()
        .map(|e| {
            let hole = e
                .matched_feature_id
                .and_then(|id| all.iter().find(|f| f.id == id));
            let d = super::clearance::evaluate_tool_clearance_with_face(
                &e,
                policy,
                hole,
                Some(feature),
                approach,
                all,
            );
            debug_assert_eq!(d.geometry_kind, e.kind);
            (e, d)
        })
        .collect()
}

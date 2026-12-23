//! Material-side classification entry (Phase 14.26 Level B).

use super::identity::{GeometryEpoch, MaterialSideId};
use super::kinds::{MaterialSideKind, MaterialSideProvenance, MaterialSideStatus};
use crate::scene::object_id::FeatureId;
use glam::DVec3;
use serde::{Deserialize, Serialize};

/// One strategy-independent material-side classification result.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MaterialSideEntry {
    pub id: MaterialSideId,
    pub kind: MaterialSideKind,
    pub status: MaterialSideStatus,
    pub provenance: MaterialSideProvenance,
    /// Parent face / contour / pocket feature.
    pub parent_feature_id: FeatureId,
    /// Matched Hole/Boss/Pocket feature when provenance is a feature match.
    pub matched_feature_id: Option<FeatureId>,
    pub position: DVec3,
    pub axis: Option<DVec3>,
    pub radius_mm: Option<f64>,
    pub diameter_mm: Option<f64>,
    /// Free cylindrical radii along depth (mouth / steps), when known.
    pub free_radii_mm: Vec<f64>,
    /// Proven free axial depth [mm]; `None` if unknown / through without limit.
    pub proven_depth_mm: Option<f64>,
    pub confidence: f64,
    pub epoch: GeometryEpoch,
    pub notes: Vec<String>,
}

impl MaterialSideEntry {
    pub fn uncertain(
        id: MaterialSideId,
        parent: FeatureId,
        position: DVec3,
        epoch: GeometryEpoch,
        note: impl Into<String>,
    ) -> Self {
        Self {
            id,
            kind: MaterialSideKind::Uncertain,
            status: MaterialSideStatus::Rejected,
            provenance: MaterialSideProvenance::Unmatched,
            parent_feature_id: parent,
            matched_feature_id: None,
            position,
            axis: None,
            radius_mm: None,
            diameter_mm: None,
            free_radii_mm: Vec::new(),
            proven_depth_mm: None,
            confidence: 0.0,
            epoch,
            notes: vec![note.into()],
        }
    }
}

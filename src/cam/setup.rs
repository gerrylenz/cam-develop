//! Indexed 3+2 machining setups (Aufspannungen).

use crate::cam::wcs::{WcsFrame, WcsSlot};
use crate::scene::object_id::{CadObjectId, FeatureId, OperationId, SetupId};
use glam::DVec3;
use serde::{Deserialize, Serialize};

/// One indexed machining position: rotary axes fixed, then 3-axis linear cutting.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CamSetup {
    pub id: SetupId,
    pub name: String,
    /// Optional workpiece scene object.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub workpiece_object: Option<CadObjectId>,
    /// Optional stock scene object.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stock_object: Option<CadObjectId>,
    /// Optional machine table / fixture root.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub machine_object: Option<CadObjectId>,
    /// G54–G59 slot used for this setup.
    pub wcs_slot: WcsSlot,
    /// Explicit frame in CAD world (must not be derived from unchecked machine chains).
    pub frame: WcsFrame,
    /// Features assigned to this indexed orientation.
    pub feature_ids: Vec<FeatureId>,
    /// Operations assigned to this setup.
    pub operation_ids: Vec<OperationId>,
    pub enabled: bool,
    /// Positioned 3+1: rotary position (then clamped) that aligns this setup's
    /// tool axis with the machine spindle. `None` = no rotary positioning.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rotary_position: Option<crate::cam::machine_kinematics::RotaryPosition>,
}

impl CamSetup {
    pub fn new(id: SetupId, name: impl Into<String>, frame: WcsFrame) -> Self {
        Self {
            id,
            name: name.into(),
            workpiece_object: None,
            stock_object: None,
            machine_object: None,
            wcs_slot: WcsSlot::G54,
            frame,
            feature_ids: Vec::new(),
            operation_ids: Vec::new(),
            enabled: true,
            rotary_position: None,
        }
    }

    pub fn with_slot(mut self, slot: WcsSlot) -> Self {
        self.wcs_slot = slot;
        self
    }

    pub fn tool_axis(&self) -> DVec3 {
        self.frame.tool_axis()
    }

    pub fn origin(&self) -> DVec3 {
        self.frame.origin
    }
}

use super::operation::{CamOperation, LeadStrategy, OperationKind, RoughFinish};
use crate::scene::object_id::{FeatureId, OperationId};

pub fn facing_defaults(id: OperationId, feature_id: FeatureId) -> CamOperation {
    let mut op = CamOperation::base(id, OperationKind::FaceMilling, OperationKind::FaceMilling.label(), feature_id);
    op.depth = 0.5;
    op.stepdown = 0.5;
    op.stepover = 8.0;
    op.feed_rate = 800.0;
    op.spindle_rpm = 4500.0;
    op.lead_in = LeadStrategy::None;
    op.rough_finish = RoughFinish::Single;
    // New operations face in a spiral from outside in (even load); stored
    // operations without the field keep zig-zag (serde default).
    op.face_pattern = crate::cam::operations::FacePattern::Spiral;
    op
}

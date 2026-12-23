use super::operation::{CamOperation, LeadStrategy, OperationKind, RoughFinish};
use crate::scene::object_id::{FeatureId, OperationId};

pub fn slot_defaults(id: OperationId, feature_id: FeatureId) -> CamOperation {
    let mut op = CamOperation::base(id, OperationKind::SlotMilling, OperationKind::SlotMilling.label(), feature_id);
    op.stepdown = 1.0;
    op.stepover = 0.0;
    op.feed_rate = 400.0;
    op.spindle_rpm = 5000.0;
    op.lead_in = LeadStrategy::Plunge;
    op.rough_finish = RoughFinish::Single;
    op
}

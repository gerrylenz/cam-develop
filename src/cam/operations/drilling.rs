use super::operation::{CamOperation, LeadStrategy, OperationKind, RoughFinish};
use crate::scene::object_id::{FeatureId, OperationId};

pub fn drilling_defaults(id: OperationId, feature_id: FeatureId) -> CamOperation {
    let mut op = CamOperation::base(id, OperationKind::Drilling, OperationKind::Drilling.label(), feature_id);
    op.stepdown = 0.0;
    op.stepover = 0.0;
    op.feed_rate = 120.0;
    op.spindle_rpm = 2500.0;
    op.lead_in = LeadStrategy::Plunge;
    op.rough_finish = RoughFinish::Single;
    op
}

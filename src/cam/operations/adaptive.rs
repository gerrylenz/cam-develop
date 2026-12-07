use super::operation::{CamOperation, LeadStrategy, OperationKind, RoughFinish};
use crate::scene::object_id::{FeatureId, OperationId};

pub fn adaptive_clearing_defaults(id: OperationId, feature_id: FeatureId) -> CamOperation {
    let mut op = CamOperation::base(
        id,
        OperationKind::AdaptiveClearing,
        OperationKind::AdaptiveClearing.label(),
        feature_id,
    );
    op.depth = 0.0;
    op.stepdown = 2.0;
    op.stepover = 2.0; // max radial engagement
    op.feed_rate = 1000.0;
    op.spindle_rpm = 5000.0;
    op.lead_in = LeadStrategy::None;
    op.rough_finish = RoughFinish::Rough;
    op
}

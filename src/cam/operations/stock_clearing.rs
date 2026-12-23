use super::operation::{CamOperation, LeadStrategy, OperationKind, RoughFinish};
use crate::scene::object_id::{FeatureId, OperationId};

pub fn stock_clearing_defaults(id: OperationId, feature_id: FeatureId) -> CamOperation {
    let mut op = CamOperation::base(id, OperationKind::StockClearing, OperationKind::StockClearing.label(), feature_id);
    op.depth = 0.0; // floor = feature plane
    op.stepdown = 2.0;
    op.stepover = 6.0;
    op.feed_rate = 900.0;
    op.spindle_rpm = 4500.0;
    op.lead_in = LeadStrategy::None;
    op.rough_finish = RoughFinish::Rough;
    op
}

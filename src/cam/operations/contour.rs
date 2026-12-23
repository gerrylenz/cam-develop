use super::operation::{CamOperation, LeadStrategy, OperationKind, RoughFinish};
use crate::scene::object_id::{FeatureId, OperationId};

pub fn contour_defaults(id: OperationId, feature_id: FeatureId) -> CamOperation {
    let mut op = CamOperation::base(
        id,
        OperationKind::ContourMilling,
        OperationKind::ContourMilling.label(),
        feature_id,
    );
    op.stepdown = 2.0;
    op.stepover = 0.0;
    op.feed_rate = 500.0;
    op.spindle_rpm = 5500.0;
    op.lead_in = LeadStrategy::Ramp;
    op.rough_finish = RoughFinish::Finish;
    op
}

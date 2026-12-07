use super::operation::{CamOperation, LeadStrategy, OperationKind, RoughFinish};
use crate::scene::object_id::{FeatureId, OperationId};

pub fn pocket_defaults(id: OperationId, feature_id: FeatureId) -> CamOperation {
    let mut op = CamOperation::base(
        id,
        OperationKind::PocketMilling,
        OperationKind::PocketMilling.label(),
        feature_id,
    );
    op.stepdown = 1.5;
    op.stepover = 3.0;
    op.feed_rate = 600.0;
    op.spindle_rpm = 6000.0;
    op.lead_in = LeadStrategy::Helix;
    // One operation: clearing to the allowances, then the finishing passes
    // (wall ae 5 % of Ø6 until a tool is set — see `pocket_finish_defaults`).
    op.rough_finish = RoughFinish::Single;
    op.finish = crate::cam::cutting_data::pocket_finish_defaults(6.0);
    op
}

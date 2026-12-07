use super::operation::{CamOperation, LeadStrategy, OperationKind, RoughFinish};
use crate::scene::object_id::{FeatureId, OperationId};

pub fn threed_finishing_defaults(id: OperationId, feature_id: FeatureId) -> CamOperation {
    let mut op = CamOperation::base(
        id,
        OperationKind::ThreeDFinishing,
        "3D-Schlichten",
        feature_id,
    );
    op.depth = 0.2;
    op.stepdown = 0.5;
    op.stepover = 0.5;
    op.feed_rate = 600.0;
    op.spindle_rpm = 12000.0;
    op.lead_in = LeadStrategy::None;
    op.lead_out = LeadStrategy::None;
    op.rough_finish = RoughFinish::Finish;
    op.strategy_notes = vec!["Z-Level für steile, Parallel für flache Bereiche (B-Rep)".into()];
    op
}

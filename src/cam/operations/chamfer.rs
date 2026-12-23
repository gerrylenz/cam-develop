use super::operation::{CamOperation, LeadStrategy, OperationKind, RoughFinish};
use crate::scene::object_id::{FeatureId, OperationId};

/// Fasen: one pass on the (virtual) sharp edge with a chamfer mill; the
/// chamfer depth is taken in levels ≤ the stepdown. Entry by ramp along the
/// path. Width / tip offset from [`super::ChamferParams`] (0.5 / 0.5 mm).
pub fn chamfer_defaults(id: OperationId, feature_id: FeatureId) -> CamOperation {
    let mut op = CamOperation::base(id, OperationKind::Chamfering, OperationKind::Chamfering.label(), feature_id);
    op.depth = 0.0;
    op.stepdown = 1.0;
    op.stepover = 0.0;
    op.feed_rate = 600.0;
    op.spindle_rpm = 8000.0;
    op.lead_in = LeadStrategy::Ramp;
    op.rough_finish = RoughFinish::Finish;
    op
}

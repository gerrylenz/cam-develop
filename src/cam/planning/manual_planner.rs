//! Manual operation CRUD helpers (used by CamEngine / UI).

use crate::cam::operations::{CamOperation, OperationKind, defaults_for_kind};
use crate::scene::object_id::{FeatureId, IdGenerator, OperationId, SetupId, ToolId};

pub struct ManualPlanner;

impl ManualPlanner {
    pub fn add_operation(
        ids: &mut IdGenerator,
        ops: &mut Vec<CamOperation>,
        feature_id: FeatureId,
        kind: OperationKind,
        tool_id: Option<ToolId>,
        setup_id: Option<SetupId>,
    ) -> OperationId {
        let id = OperationId(ids.next());
        let mut op = defaults_for_kind(id, feature_id, kind);
        op.tool_id = tool_id;
        op.setup_id = setup_id;
        op.sequence = ops
            .iter()
            .map(|o| o.sequence)
            .max()
            .unwrap_or(0)
            .saturating_add(1);
        ops.push(op);
        id
    }

    pub fn remove_operation(ops: &mut Vec<CamOperation>, id: OperationId) -> bool {
        let before = ops.len();
        ops.retain(|o| o.id != id);
        before != ops.len()
    }
}

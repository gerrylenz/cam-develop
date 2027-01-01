//! Ecken nacharbeiten in the auto plan. A pocket roughed with a large cutter
//! and finished with a smaller one gets the corners between both: only there
//! the smaller one works deep, then one pass along the whole wall brings it
//! to size. Where the last cutter of a pocket or a contour still leaves its
//! radius in corners, a smaller one of the table reworks them.

use super::automatic_planner::{as_corners, corner_outline, corner_tool, extra};
use crate::cam::cutting_data as cd;
use crate::cam::feature::CamFeature;
use crate::cam::operations::{self, CamOperation, OperationKind, RoughFinish};
use crate::cam::setup::CamSetup;
use crate::cam::stock::StockBox;
use crate::cam::tool::CuttingToolSpec;
use crate::scene::object_id::{FeatureId, IdGenerator, OperationId};

/// Less than this to take in all corners of a feature together is not worth
/// an operation of its own [mm²].
const WORTH_MM2: f64 = 1.0;

/// Marks an operation the auto plan added: left out again when its path is
/// refused.
const AUTO_NOTE: &str = "planning.corners_auto";

/// Did the auto plan add this Ecken nacharbeiten, unchanged since?
pub fn added_by_plan(op: &CamOperation) -> bool {
    op.corners && op.strategy_notes.iter().any(|n| crate::i18n::starts_with_key(n, AUTO_NOTE))
}

/// The user changed it: theirs from now on.
pub fn now_the_users(op: &mut CamOperation) {
    op.strategy_notes.retain(|n| !crate::i18n::starts_with_key(n, AUTO_NOTE));
}

/// Adds them to the operations of a whole auto plan.
pub(super) fn add_corners(ops: &mut Vec<CamOperation>, features: &[CamFeature], tools: &[CuttingToolSpec], stock: Option<&StockBox>, setups: &mut [CamSetup], ids: &mut IdGenerator) {
    let mut fids: Vec<FeatureId> = Vec::new();
    for o in ops.iter().filter(|o| matches!(o.kind, OperationKind::PocketMilling | OperationKind::ContourMilling)) {
        if !fids.contains(&o.feature_id) {
            fids.push(o.feature_id);
        }
    }
    for fid in fids {
        let Some(feat) = features.iter().find(|f| f.id == fid) else { continue };
        between(ops, feat, tools, setups, ids);
        after_last(ops, feat, tools, stock, setups, ids);
    }
    for (i, o) in ops.iter_mut().enumerate() {
        o.sequence = i as u32;
    }
}

fn tool_of<'a>(o: &CamOperation, tools: &'a [CuttingToolSpec]) -> Option<&'a CuttingToolSpec> {
    o.tool_id.and_then(|id| tools.iter().find(|t| t.id == id))
}

/// The corners between the roughing of a pocket and its „Wand schlichten“.
fn between(ops: &mut Vec<CamOperation>, feat: &CamFeature, tools: &[CuttingToolSpec], setups: &mut [CamSetup], ids: &mut IdGenerator) {
    let at = |rf| ops.iter().position(|o| o.feature_id == feat.id && o.kind == OperationKind::PocketMilling && !o.corners && o.rough_finish == rf);
    let (Some(rough), Some(fin)) = (at(RoughFinish::Rough), at(RoughFinish::Finish)) else { return };
    let (Some(large), Some(small)) = (tool_of(&ops[rough], tools), tool_of(&ops[fin], tools)) else { return };
    if small.diameter > large.diameter - 0.05 {
        return;
    }
    let Some(outline) = corner_outline(feat, &ops[rough]) else { return };
    if outline.left_for(0.5 * large.diameter, 0.5 * small.diameter) < WORTH_MM2 {
        return;
    }
    // The roughing leaves what one pass of the small cutter takes.
    (ops[rough].finish.wall_passes, ops[rough].finish.wall_step) = cd::allowance_for_wall_pass(small.diameter);
    let before = ops[rough].clone();
    cd::match_wall_finish(&mut ops[fin], small.diameter, &before, large.diameter, true);
    let mut op = corners_op(feat, small, &before, large.diameter, ids);
    op.rough_finish = RoughFinish::Rough;
    op.finish = before.finish;
    op.finish.floor_passes = 0;
    insert(ops, rough, op, setups);
}

/// The corners the last cutter along the outline leaves.
fn after_last(ops: &mut Vec<CamOperation>, feat: &CamFeature, tools: &[CuttingToolSpec], stock: Option<&StockBox>, setups: &mut [CamSetup], ids: &mut IdGenerator) {
    let along = |o: &CamOperation| o.feature_id == feat.id && matches!(o.kind, OperationKind::PocketMilling | OperationKind::ContourMilling);
    let Some(last) = ops.iter().rposition(along) else { return };
    let Some(d) = ops.iter().filter(|o| along(o)).filter_map(|o| tool_of(o, tools)).map(|t| t.diameter).reduce(f64::min) else { return };
    let Some(first) = tool_of(&ops[last], tools) else { return };
    let Some(outline) = corner_outline(feat, &ops[last]) else { return };
    let tools: Vec<CuttingToolSpec> = tools.iter().filter(|t| extra(t, first)).cloned().collect();
    let Ok(tool) = corner_tool(&tools, feat, &ops[last], d, stock) else { return };
    if outline.left_for(0.5 * d, 0.5 * tool.diameter) < WORTH_MM2 {
        return;
    }
    let before = ops[last].clone();
    // (Its corners do not stay any more.)
    ops[last].strategy_notes.retain(|n| !crate::i18n::starts_with_key(n, "planning.inner_contour_corners"));
    insert(ops, last, corners_op(feat, tool, &before, d, ids), setups);
}

fn corners_op(feat: &CamFeature, tool: &CuttingToolSpec, last: &CamOperation, before: f64, ids: &mut IdGenerator) -> CamOperation {
    let mut op = operations::defaults_for_feature_as(OperationId(ids.next()), feat, last.kind, Some(tool.id), last.setup_id);
    as_corners(&mut op, feat, tool, last, before);
    op.strategy_notes.push(t!("planning.corners_auto").into());
    op
}

/// Puts `op` behind the operation at `after`, in its setup too.
fn insert(ops: &mut Vec<CamOperation>, after: usize, op: CamOperation, setups: &mut [CamSetup]) {
    let before = ops[after].id;
    for s in setups.iter_mut() {
        if let Some(i) = s.operation_ids.iter().position(|id| *id == before) {
            s.operation_ids.insert(i + 1, op.id);
        }
    }
    ops.insert(after + 1, op);
}

//! Machining operations — parameters consumed by Phase-9 toolpath generation.

mod adaptive;
mod chamfer;
mod contour;
mod drilling;
mod entry;
mod facing;
mod operation;
mod pocket;
mod slot;
mod stock_clearing;
mod threed_finishing;

pub use adaptive::adaptive_clearing_defaults;
pub use contour::contour_defaults;
pub use drilling::drilling_defaults;
pub use entry::{EntryOption, current_entry, entry_options};
pub use facing::facing_defaults;
pub use operation::{BoreFinish, CamOperation, ChamferParams, FacePattern, FaceRegion, EntryParams, EntrySide, FinishPasses, HoldingTabs, RoughRegion, LeadStrategy, OperationKind, RoughFinish, RowDirection};
pub use pocket::pocket_defaults;
pub use slot::slot_defaults;
pub use stock_clearing::stock_clearing_defaults;
pub use threed_finishing::threed_finishing_defaults;
pub use chamfer::chamfer_defaults;

use crate::cam::feature::{CamFeature, FeatureKind};
use crate::scene::object_id::{FeatureId, OperationId, SetupId, ToolId};

/// Build a default operation for a recognized feature kind.
pub fn defaults_for_feature(
    id: OperationId,
    feature: &CamFeature,
    tool_id: Option<ToolId>,
    setup_id: Option<SetupId>,
) -> CamOperation {
    let kind = match feature.kind {
        FeatureKind::PlanarFace => OperationKind::FaceMilling,
        FeatureKind::Pocket => OperationKind::PocketMilling,
        FeatureKind::Contour => OperationKind::ContourMilling,
        FeatureKind::Slot => OperationKind::SlotMilling,
        FeatureKind::Hole => OperationKind::Drilling,
        FeatureKind::Chamfer => OperationKind::Chamfering,
        FeatureKind::Engraving => OperationKind::Engraving,
        FeatureKind::Freeform => OperationKind::ThreeDFinishing,
        // Lettering with V flanks: cleared to its floor the flanks would go.
        FeatureKind::Wrapped if feature.wrap.as_ref().is_some_and(|w| w.flanks) => OperationKind::WrappedVCarving,
        FeatureKind::Wrapped => OperationKind::Wrapping,
        FeatureKind::Mantle => OperationKind::MantleClearing,
        FeatureKind::Turned => OperationKind::ProfileTurning,
        FeatureKind::RoundMesh => OperationKind::RotaryMesh,
        FeatureKind::TubeEnd => OperationKind::TubeEnd,
        FeatureKind::Boss | FeatureKind::Other => OperationKind::ContourMilling,
    };
    defaults_for_feature_as(id, feature, kind, tool_id, setup_id)
}

/// [`defaults_for_feature`] with a chosen kind (a strategy tile, e.g.
/// Gewindefräsen on a hole).
pub fn defaults_for_feature_as(
    id: OperationId,
    feature: &CamFeature,
    kind: OperationKind,
    tool_id: Option<ToolId>,
    setup_id: Option<SetupId>,
) -> CamOperation {
    let mut op = defaults_for_kind(id, feature.id, kind);
    op.tool_id = tool_id;
    op.setup_id = setup_id;
    // Zentrieren finds its spot depth itself (0: as wide as the hole); the
    // hole's depth would send the centre drill all the way down.
    if feature.dimensions.depth > 0.0 && kind != OperationKind::CenterDrilling {
        op.depth = feature.dimensions.depth;
    }
    op.approach = feature.orientation.normalize_or_zero();
    op
}

/// Convenience when only the feature id/kind are known.
pub fn defaults_for_kind(
    id: OperationId,
    feature_id: FeatureId,
    kind: OperationKind,
) -> CamOperation {
    match kind {
        OperationKind::FaceMilling => facing_defaults(id, feature_id),
        OperationKind::PocketMilling => pocket_defaults(id, feature_id),
        OperationKind::ContourMilling => contour_defaults(id, feature_id),
        OperationKind::SlotMilling => slot_defaults(id, feature_id),
        OperationKind::Drilling => drilling_defaults(id, feature_id),
        OperationKind::StockClearing => stock_clearing_defaults(id, feature_id),
        OperationKind::AdaptiveClearing => adaptive_clearing_defaults(id, feature_id),
        OperationKind::ThreeDFinishing => threed_finishing_defaults(id, feature_id),
        OperationKind::Chamfering => chamfer_defaults(id, feature_id),
        OperationKind::ThreadMilling => thread_defaults(id, feature_id),
        OperationKind::Engraving => engraving_defaults(id, feature_id),
        OperationKind::VCarving => vcarving_defaults(id, feature_id),
        OperationKind::Reaming => reaming_defaults(id, feature_id),
        OperationKind::CenterDrilling => center_drilling_defaults(id, feature_id),
        OperationKind::Tapping => tapping_defaults(id, feature_id),
        OperationKind::ThreeDRoughing => threed_roughing_defaults(id, feature_id),
        OperationKind::StepMilling => step_milling_defaults(id, feature_id),
        OperationKind::SideFacing => side_facing_defaults(id, feature_id),
        OperationKind::Wrapping => wrapping_defaults(id, feature_id),
        OperationKind::WrappedVCarving => wrapped_vcarving_defaults(id, feature_id),
        OperationKind::WrappedEngraving => wrapped_engraving_defaults(id, feature_id),
        OperationKind::MantleClearing => mantle_defaults(id, feature_id),
        OperationKind::TubeEnd => tube_end_defaults(id, feature_id),
        OperationKind::ProfileTurning => turning_defaults(id, feature_id, RoughFinish::Rough),
        OperationKind::RotaryMesh => round_mesh_defaults(id, feature_id, RoughFinish::Rough),
        OperationKind::PlasmaCutting => plasma_defaults(id, feature_id, None),
    }
}

/// Abwickeln: layers of 0.5 mm into the mantle, rings 40 % of the tool
/// diameter apart, ramped in along the chains.
pub fn wrapping_defaults(id: OperationId, feature_id: FeatureId) -> CamOperation {
    let mut op = CamOperation::base(id, OperationKind::Wrapping, OperationKind::Wrapping.label(), feature_id);
    op.stepdown = 0.5;
    op.stepover = 0.0;
    op.feed_rate = 600.0;
    op.spindle_rpm = 8000.0;
    op.lead_in = LeadStrategy::Ramp;
    op.rough_finish = RoughFinish::Single;
    op
}

/// Mantel abtragen: layers of 0.5 mm down to the cylinder, passes 40 % of
/// the tool diameter apart, ramped in along the passes.
pub fn mantle_defaults(id: OperationId, feature_id: FeatureId) -> CamOperation {
    let mut op = wrapping_defaults(id, feature_id);
    op.kind = OperationKind::MantleClearing;
    op.name = OperationKind::MantleClearing.label().into();
    op
}

/// Rohrende fräsen: levels of 0.5 mm through the wall, a full slot along the
/// edge.
pub fn tube_end_defaults(id: OperationId, feature_id: FeatureId) -> CamOperation {
    let mut op = wrapping_defaults(id, feature_id);
    op.kind = OperationKind::TubeEnd;
    op.name = OperationKind::TubeEnd.label().into();
    op
}

/// Plasmaschneiden: one pass through the plate, the feed of the cut chart
/// (`None`: the example material's), no spindle.
pub fn plasma_defaults(id: OperationId, feature_id: FeatureId, m: Option<&crate::cam::plasma::PlasmaMaterial>) -> CamOperation {
    let mut op = CamOperation::base(id, OperationKind::PlasmaCutting, OperationKind::PlasmaCutting.label(), feature_id);
    op.depth = 0.0;
    op.stepdown = 0.0;
    op.stepover = 0.0;
    op.feed_rate = m.map(|m| m.feed).unwrap_or_else(|| crate::cam::plasma::PlasmaMaterial::example().feed);
    op.spindle_rpm = 0.0;
    op.lead_in = LeadStrategy::None;
    op.rough_finish = RoughFinish::Single;
    op
}

/// Rundum 3D: roughing in radial levels of 2 mm with
/// [`crate::cam::turning::DEFAULT_ALLOWANCE_MM`] left, the helix 60 % of
/// the tool diameter per turn; finishing (`RoughFinish::Finish`) with rings
/// a third of the ball's diameter apart (`stepover` 0: by the tool).
pub fn round_mesh_defaults(id: OperationId, feature_id: FeatureId, rf: RoughFinish) -> CamOperation {
    let mut op = CamOperation::base(id, OperationKind::RotaryMesh, OperationKind::RotaryMesh.label(), feature_id);
    op.depth = 0.0;
    op.feed_rate = 1200.0;
    op.spindle_rpm = 12000.0;
    op.lead_in = LeadStrategy::Ramp;
    op.rough_finish = rf;
    op.stepover = 0.0;
    if rf == RoughFinish::Finish {
        op.stepdown = 1.0;
        op.floor_allowance = 0.0;
        op.name = format!("{} ({})", OperationKind::RotaryMesh.label(), t!("turning.finish"));
    } else {
        op.stepdown = 2.0;
        op.floor_allowance = crate::cam::turning::DEFAULT_ALLOWANCE_MM;
        op.name = format!("{} ({})", OperationKind::RotaryMesh.label(), t!("turning.rough"));
    }
    op
}

/// Profil drehfräsen: roughing in levels of 2 mm with
/// [`crate::cam::turning::DEFAULT_ALLOWANCE_MM`] left, stations 60 % of the
/// tool diameter apart; finishing (`RoughFinish::Finish`) with rings spaced
/// by a scallop of 0.02 mm (`stepover` 0) and levels of 1 mm where much is
/// left.
pub fn turning_defaults(id: OperationId, feature_id: FeatureId, rf: RoughFinish) -> CamOperation {
    let mut op = CamOperation::base(id, OperationKind::ProfileTurning, OperationKind::ProfileTurning.label(), feature_id);
    op.depth = 0.0;
    op.feed_rate = 1200.0;
    op.spindle_rpm = 12000.0;
    op.lead_in = LeadStrategy::Ramp;
    op.rough_finish = rf;
    if rf == RoughFinish::Finish {
        op.stepdown = 1.0;
        op.stepover = 0.0;
        op.floor_allowance = 0.0;
        op.name = format!("{} ({})", OperationKind::ProfileTurning.label(), t!("turning.finish"));
    } else {
        op.stepdown = 2.0;
        op.stepover = 0.0;
        op.floor_allowance = crate::cam::turning::DEFAULT_ALLOWANCE_MM;
        op.name = format!("{} ({})", OperationKind::ProfileTurning.label(), t!("turning.rough"));
    }
    op
}

/// Seitenplanen: levels of 2 mm along the tool axis, the stock beyond the
/// face taken off in radial steps from outside, the last on the face.
pub fn side_facing_defaults(id: OperationId, feature_id: FeatureId) -> CamOperation {
    let mut op = CamOperation::base(id, OperationKind::SideFacing, OperationKind::SideFacing.label(), feature_id);
    op.depth = 0.0;
    op.stepdown = 2.0;
    op.stepover = 2.0;
    op.feed_rate = 800.0;
    op.spindle_rpm = 5000.0;
    op.lead_in = LeadStrategy::None;
    op.rough_finish = RoughFinish::Single;
    op
}

/// 3D-Schruppen: adaptive levels down to the lowest point of the marked
/// surface, 0.5 mm allowance on the part (`floor_allowance`) for the 3D
/// finishing.
pub fn threed_roughing_defaults(id: OperationId, feature_id: FeatureId) -> CamOperation {
    let mut op = CamOperation::base(id, OperationKind::ThreeDRoughing, OperationKind::ThreeDRoughing.label(), feature_id);
    op.depth = 0.0;
    op.stepdown = 2.0;
    op.stepover = 2.0;
    op.feed_rate = 1000.0;
    op.spindle_rpm = 5000.0;
    op.lead_in = LeadStrategy::None;
    op.rough_finish = RoughFinish::Rough;
    op.floor_allowance = crate::cam::toolpath_gen::rough3d::DEFAULT_ALLOWANCE_MM;
    op
}

/// Stufenfräsen: levels a stair height (`stepdown`, 1 mm) apart over the
/// face only, up to the face (`floor_allowance` 0).
pub fn step_milling_defaults(id: OperationId, feature_id: FeatureId) -> CamOperation {
    let mut op = threed_roughing_defaults(id, feature_id);
    op.kind = OperationKind::StepMilling;
    op.name = OperationKind::StepMilling.label().to_string();
    op.stepdown = 1.0;
    op.floor_allowance = 0.0;
    op.rough_region = crate::cam::operations::RoughRegion::Feature;
    op.feature_bound_region = true;
    op
}

/// Reiben: one pass in and out at feed; speed and feed from the reamer
/// (about a third of the drilling speed, two to three times its feed).
pub fn reaming_defaults(id: OperationId, feature_id: FeatureId) -> CamOperation {
    let mut op = CamOperation::base(id, OperationKind::Reaming, OperationKind::Reaming.label(), feature_id);
    op.stepdown = 0.0;
    op.stepover = 0.0;
    op.feed_rate = 150.0;
    op.spindle_rpm = 600.0;
    op.lead_in = LeadStrategy::Plunge;
    op.rough_finish = RoughFinish::Finish;
    op
}

/// Zentrieren: one pass in at feed to the spot depth and out (as G81).
pub fn center_drilling_defaults(id: OperationId, feature_id: FeatureId) -> CamOperation {
    let mut op = CamOperation::base(id, OperationKind::CenterDrilling, OperationKind::CenterDrilling.label(), feature_id);
    op.stepdown = 0.0;
    op.stepover = 0.0;
    op.feed_rate = 100.0;
    op.spindle_rpm = 2000.0;
    op.lead_in = LeadStrategy::Plunge;
    op.rough_finish = RoughFinish::Single;
    op
}

/// Gewindebohren: one pass in at rpm × pitch, spindle reversed, out; the
/// feed follows from the tap's pitch (the operation's feed is not used).
pub fn tapping_defaults(id: OperationId, feature_id: FeatureId) -> CamOperation {
    let mut op = CamOperation::base(id, OperationKind::Tapping, OperationKind::Tapping.label(), feature_id);
    op.stepdown = 0.0;
    op.stepover = 0.0;
    op.feed_rate = 300.0;
    op.spindle_rpm = 300.0;
    op.lead_in = LeadStrategy::Plunge;
    op.rough_finish = RoughFinish::Finish;
    op
}

/// Gravieren: along the stroke centre lines, layers ≤ ap, pendulum ramp
/// along the stroke (accepted 2026-12-06); cutting values by formula.
pub fn engraving_defaults(id: OperationId, feature_id: FeatureId) -> CamOperation {
    let mut op = CamOperation::base(id, OperationKind::Engraving, OperationKind::Engraving.label(), feature_id);
    op.stepdown = 0.2;
    op.stepover = 0.0;
    op.feed_rate = 300.0;
    op.spindle_rpm = 12000.0;
    op.lead_in = LeadStrategy::Ramp;
    op.rough_finish = RoughFinish::Single;
    op
}

/// V-Carving: as engraving, layers of 1 mm (the V's flanks take only a
/// band of each layer); ring spacing from the tool (stepover 0 = auto).
pub fn vcarving_defaults(id: OperationId, feature_id: FeatureId) -> CamOperation {
    let mut op = engraving_defaults(id, feature_id);
    op.kind = OperationKind::VCarving;
    op.name = OperationKind::VCarving.label().to_string();
    op.stepdown = 1.0;
    op
}

/// V-Carving abgewickelt: as V-Carving, about the rotary axis.
pub fn wrapped_vcarving_defaults(id: OperationId, feature_id: FeatureId) -> CamOperation {
    let mut op = vcarving_defaults(id, feature_id);
    op.kind = OperationKind::WrappedVCarving;
    op.name = OperationKind::WrappedVCarving.label().to_string();
    op
}

/// Gravieren abgewickelt: as engraving, about the rotary axis.
pub fn wrapped_engraving_defaults(id: OperationId, feature_id: FeatureId) -> CamOperation {
    let mut op = engraving_defaults(id, feature_id);
    op.kind = OperationKind::WrappedEngraving;
    op.name = OperationKind::WrappedEngraving.label().to_string();
    op
}

/// Gewindefräsen: one ride per radial pass; feed and speed from the tool.
pub fn thread_defaults(id: OperationId, feature_id: FeatureId) -> CamOperation {
    let mut op = CamOperation::base(id, OperationKind::ThreadMilling, OperationKind::ThreadMilling.label(), feature_id);
    op.stepdown = 0.0;
    op.stepover = 0.0;
    op.feed_rate = 300.0;
    op.spindle_rpm = 6000.0;
    op.lead_in = LeadStrategy::Helix;
    op.rough_finish = RoughFinish::Single;
    op
}

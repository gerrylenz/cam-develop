//! M67 — entry (Eintauchen) options per operation: only the entries the
//! toolpath generator actually implements for that strategy are offered. A
//! vertical plunge into material is never offered for milling (binding rule:
//! ramp / helix / from outside / pre-drilled; axial only when drilling with
//! an axially cutting tool, M57).

use super::{LeadStrategy, OperationKind};
use crate::cam::tool::CuttingToolSpec;

/// One selectable (or the only, fixed) entry of an operation.
#[derive(Debug, Clone, PartialEq)]
pub struct EntryOption {
    /// Stored in `CamOperation::lead_in` (selectable entries only).
    pub lead: LeadStrategy,
    pub label: &'static str,
    pub detail: &'static str,
}

/// Entry choices of an operation kind. One entry = fixed by the strategy;
/// empty = no admissible entry (drilling with a tool that does not cut over
/// centre).
pub fn entry_options(kind: OperationKind, tool: Option<&CuttingToolSpec>) -> Vec<EntryOption> {
    use LeadStrategy as L;
    use OperationKind as K;
    let one = |label, detail| {
        vec![EntryOption {
            lead: L::Plunge,
            label,
            detail,
        }]
    };
    match kind {
        K::PocketMilling => vec![
            EntryOption {
                lead: L::Outside,
                label: t!("operations.entry.outside_open"),
                detail: t!("operations.entry.outside_open_detail"),
            },
            EntryOption {
                lead: L::Helix,
                label: t!("operations.entry.helix_center"),
                detail: t!("operations.entry.helix_center_detail"),
            },
            EntryOption {
                lead: L::Ramp,
                label: t!("operations.entry.ramp_center"),
                detail: t!("operations.entry.ramp_center_detail"),
            },
            EntryOption {
                lead: L::Plunge,
                label: t!("operations.entry.auto"),
                detail: t!("operations.entry.auto_detail"),
            },
        ],
        K::ContourMilling => vec![
            EntryOption {
                lead: L::Ramp,
                label: t!("operations.entry.contour_ramp"),
                detail: t!("operations.entry.contour_ramp_detail"),
            },
            EntryOption {
                lead: L::Arc,
                label: t!("operations.entry.arc"),
                detail: t!("operations.entry.arc_detail"),
            },
        ],
        K::SlotMilling => vec![
            EntryOption {
                lead: L::Plunge,
                label: t!("operations.entry.slot_zigzag"),
                detail: t!("operations.entry.slot_zigzag_detail"),
            },
            EntryOption {
                lead: L::Ramp,
                label: t!("operations.entry.slot_ramp"),
                detail: t!("operations.entry.slot_ramp_detail"),
            },
            EntryOption {
                lead: L::Helix,
                label: t!("operations.entry.slot_helix"),
                detail: t!("operations.entry.slot_helix_detail"),
            },
        ],
        K::FaceMilling | K::StockClearing => vec![
            EntryOption {
                lead: L::Plunge,
                label: t!("operations.entry.row_ramp"),
                detail: t!("operations.entry.row_ramp_detail"),
            },
            EntryOption {
                lead: L::Outside,
                label: t!("operations.entry.outside"),
                detail: t!("operations.entry.outside_detail"),
            },
        ],
        // 3D-Schruppen runs the adaptive core level by level: the same entries.
        K::AdaptiveClearing | K::ThreeDRoughing | K::StepMilling => vec![
            EntryOption {
                lead: L::Plunge,
                label: t!("operations.entry.outside_else_helix"),
                detail: t!("operations.entry.outside_else_helix_detail"),
            },
            EntryOption {
                lead: L::Helix,
                label: t!("operations.entry.helix_only"),
                detail: t!("operations.entry.helix_only_detail"),
            },
            EntryOption {
                lead: L::Outside,
                label: t!("operations.entry.outside_only"),
                detail: t!("operations.entry.outside_only_detail"),
            },
        ],
        K::ThreadMilling => one(
            t!("operations.entry.thread"),
            t!("operations.entry.thread_detail"),
        ),
        K::Engraving | K::VCarving | K::WrappedVCarving | K::WrappedEngraving => one(
            t!("operations.entry.engrave"),
            t!("operations.entry.engrave_detail"),
        ),
        K::Chamfering => one(
            t!("operations.entry.chamfer"),
            t!("operations.entry.chamfer_detail"),
        ),
        K::ThreeDFinishing => one(
            t!("operations.entry.threed"),
            t!("operations.entry.threed_detail"),
        ),
        K::CenterDrilling => one(
            t!("operations.entry.center"),
            t!("operations.entry.center_detail"),
        ),
        K::Reaming => one(
            t!("operations.entry.ream"),
            t!("operations.entry.ream_detail"),
        ),
        K::Tapping => one(
            t!("operations.entry.tap"),
            t!("operations.entry.tap_detail"),
        ),
        K::Wrapping | K::MantleClearing | K::ProfileTurning | K::RotaryMesh | K::TubeEnd => one(
            t!("operations.entry.wrap"),
            t!("operations.entry.wrap_detail"),
        ),
        K::PlasmaCutting => one(
            t!("operations.entry.plasma"),
            t!("operations.entry.plasma_detail"),
        ),
        K::SideFacing => one(
            t!("operations.entry.side_face"),
            t!("operations.entry.side_face_detail"),
        ),
        K::Drilling => match tool {
            Some(t) if t.may_enter_axially() => one(
                t!("operations.entry.drill"),
                t!("operations.entry.drill_detail"),
            ),
            Some(_) => Vec::new(),
            None => one(
                t!("operations.entry.drill"),
                t!("operations.entry.drill_no_tool_detail"),
            ),
        },
    }
}

/// The option an operation currently uses (pockets: by `lead_in`, `None`
/// counts as automatic; others: their fixed entry).
pub fn current_entry(
    kind: OperationKind,
    lead_in: LeadStrategy,
    tool: Option<&CuttingToolSpec>,
) -> Option<EntryOption> {
    let opts = entry_options(kind, tool);
    let want = if lead_in == LeadStrategy::None {
        LeadStrategy::Plunge
    } else {
        lead_in
    };
    opts.iter()
        .find(|o| o.lead == want)
        .or(opts.first())
        .cloned()
}

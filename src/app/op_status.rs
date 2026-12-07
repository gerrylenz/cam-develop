//! G4 — display status of an operation, derived only from existing engine /
//! session results. Nothing here decides or releases anything: the status is a
//! read-out of feasibility, the planner's rejection note and the regional pocket
//! gate (RestVolume3D). The NC export permit is still issued only at export time.
//!
//! Green requires proof (feasibility `Feasible` + a path + no failed gate);
//! anything not proven is grey (unknown), never green.

use crate::cam::engine::CamEngine;
use crate::cam::feasibility::FeasibilityStatus;
use crate::cam::machine_kinematics::MachineFinding;
use crate::cam::operations::CamOperation;
use crate::cam::session::CamSession;
use crate::ui::theme::ThemeTokens;
use eframe::egui::Color32;

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum OpStatus {
    /// Path present, feasibility proven, no failed gate.
    PathOk,
    /// Path present, but feasibility limited.
    Limited(String),
    /// Rejected / infeasible / pocket gate refused.
    Blocked(String),
    /// No path yet (not computed / no tool) — no rejection recorded.
    NoPath,
    /// Computed, but every cut was already made by earlier operations.
    NothingToCut(String),
    /// Operation switched off.
    Disabled,
    /// Path present but feasibility not proven.
    Unknown(String),
    /// M56/M79 — parameters changed after the path was made; the path was
    /// removed, „Bahnen“ rebuilds it.
    Outdated,
}

impl OpStatus {
    pub fn label(&self) -> &'static str {
        match self {
            OpStatus::PathOk => t!("op_status.path_ok"),
            OpStatus::Limited(_) => t!("op_status.limited"),
            OpStatus::Blocked(_) => t!("op_status.blocked"),
            OpStatus::NoPath => t!("op_status.no_path"),
            OpStatus::NothingToCut(_) => t!("op_status.nothing_to_cut"),
            OpStatus::Disabled => t!("op_status.disabled"),
            OpStatus::Unknown(_) => t!("op_status.unknown"),
            OpStatus::Outdated => t!("op_status.outdated"),
        }
    }

    pub fn reason(&self) -> Option<&str> {
        match self {
            OpStatus::Limited(r)
            | OpStatus::Blocked(r)
            | OpStatus::Unknown(r)
            | OpStatus::NothingToCut(r) => Some(r),
            _ => None,
        }
    }

    /// Fixed colour by meaning (green / yellow / red / grey).
    pub fn color(&self, t: &ThemeTokens) -> Color32 {
        match self {
            OpStatus::PathOk => t.ok,
            OpStatus::Limited(_) => t.warning,
            OpStatus::Blocked(_) => t.error,
            OpStatus::Outdated => t.warning,
            OpStatus::NoPath
            | OpStatus::NothingToCut(_)
            | OpStatus::Disabled
            | OpStatus::Unknown(_) => t.unknown,
        }
    }
}

/// Notes that only inform (cutting values, key figures, tool weighing,
/// engagement measurement) — never the reason of a status.
fn info_note(n: &str) -> bool {
    crate::i18n::starts_with_key(n, crate::cam::session::BORE_FINISH_NOTE)
        || crate::i18n::starts_with_key(n, "planning.tradeoff")
        || [
            crate::cam::cutting_data::FORMULA_NOTE_KEY,
            crate::cam::cutting_data::FACE_NOTE_KEY,
            crate::cam::cutting_data::CHAMFER_NOTE_KEY,
            crate::cam::entry_calc::KEY_FIGURE_PREFIX_KEY,
            crate::cam::engagement_angle::NOTE_PREFIX_KEY,
        ]
        .iter()
        .any(|k| crate::i18n::starts_with_key(n, k))
}

/// Why the operation is limited / not machinable (2026-12-05), most
/// concrete first: a note that locks the export; else what the check
/// limited it for ([`strip_limit_note`]); else the last note that is not
/// only information. More such reasons: „(+n weitere, siehe Dialog)“.
///
/// [`strip_limit_note`]: crate::cam::feasibility::strip_limit_note
fn status_reason(op: &CamOperation) -> Option<String> {
    let mut causes: Vec<&str> = op
        .strategy_notes
        .iter()
        .filter(|n| {
            crate::i18n::contains_key(n, "commands.export.blocked")
                || crate::i18n::contains_key(n, crate::cam::export_safety::EXPORT_LOCKED_KEY)
        })
        .map(|n| n.as_str())
        .collect();
    causes.extend(
        op.strategy_notes
            .iter()
            .filter_map(|n| crate::cam::feasibility::strip_limit_note(n)),
    );
    if let Some(first) = causes.first() {
        let more = causes.len() - 1;
        return Some(if more > 0 {
            t!("op_status.more_causes", first = first, more = more)
        } else {
            first.to_string()
        });
    }
    op.strategy_notes
        .iter()
        .rev()
        .map(|n| n.as_str())
        .find(|n| !n.is_empty() && !info_note(n))
        .map(str::to_string)
}

/// The planner's note that no tool reaches the pocket floor with its flute /
/// neck (see `pocket_flute_findings`).
fn flute_note(op: &CamOperation) -> Option<&str> {
    op.strategy_notes
        .iter()
        .find(|n| crate::i18n::starts_with_key(n, "planning.flute_too_short"))
        .map(|n| n.as_str())
}

/// Why the pocket release was refused, most concrete cause first (accepted
/// 2026-12-04): no tool long enough for the walls; else the pocket engine's
/// own verdict when it is not „complete“; else the release gate itself.
fn pocket_block_reason(cam: &CamSession, op: &CamOperation) -> String {
    if let Some(n) = flute_note(op) {
        return n.to_string();
    }
    if let Some(d) = cam.pocket_diagnoses.get(&op.id) {
        if !d.engine_verdict.is_exportable() {
            return t!(
                "op_status.pocket_engine",
                verdict = d.engine_verdict.label_de(),
                summary = &d.strategy_summary
            );
        }
    }
    t!("op_status.pocket_not_released").to_string()
}

pub fn op_status(cam: &CamSession, op: &CamOperation) -> OpStatus {
    if !op.enabled {
        return OpStatus::Disabled;
    }
    if let Some(n) = op
        .strategy_notes
        .iter()
        .find(|n| crate::i18n::starts_with_key(n, crate::cam::session::PATH_REJECTED_NOTE))
    {
        // A pocket without a tool long enough: that is the cause (2026-12-04).
        if let Some(f) = flute_note(op) {
            return OpStatus::Blocked(f.to_string());
        }
        return OpStatus::Blocked(crate::cam::session::path_rejected_reason(n).unwrap_or_default().to_string());
    }
    if matches!(op.feasibility, FeasibilityStatus::Infeasible) {
        return OpStatus::Blocked(status_reason(op).unwrap_or_else(|| t!("op_status.not_machinable").to_string()));
    }
    // M79: an outdated path is removed from the viewport — the status still
    // says why the path is missing.
    if cam.outdated_ops.contains(&op.id) {
        return OpStatus::Outdated;
    }
    if let Some(why) = crate::cam::session::nothing_to_cut_note(op) {
        return OpStatus::NothingToCut(why.to_string());
    }
    let Some(tid) = op.toolpath_id else {
        return OpStatus::NoPath;
    };
    if cam.pocket_export_gate(tid) == Some(false) {
        return OpStatus::Blocked(pocket_block_reason(cam, op));
    }
    match op.feasibility {
        FeasibilityStatus::Feasible => OpStatus::PathOk,
        FeasibilityStatus::Limited => OpStatus::Limited(
            status_reason(op).unwrap_or_else(|| t!("op_status.limited_machinable").to_string()),
        ),
        FeasibilityStatus::Unknown => {
            OpStatus::Unknown(t!("op_status.feasibility_unproven").to_string())
        }
        FeasibilityStatus::Infeasible => unreachable!("handled above"),
    }
}

/// Browser tree an operation is listed in (M40). Only `PathOk` counts as
/// machinable; everything not proven goes to `Other`, never to `Machinable`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OpGroup {
    /// Path present and proven feasible.
    Machinable,
    /// Path present, feasibility limited.
    Limited,
    /// Blocked, no path, disabled or not proven.
    Other,
}

impl OpStatus {
    pub fn group(&self) -> OpGroup {
        match self {
            OpStatus::PathOk => OpGroup::Machinable,
            OpStatus::Limited(_) => OpGroup::Limited,
            OpStatus::Blocked(_)
            | OpStatus::NoPath
            | OpStatus::NothingToCut(_)
            | OpStatus::Disabled
            | OpStatus::Unknown(_)
            | OpStatus::Outdated => OpGroup::Other,
        }
    }
}

/// Operations of `order` split by [`OpGroup`]: each entry is
/// (position in the full machining order, operation id); order is kept.
pub fn group_operations(
    cam: &CamSession,
    engine: &CamEngine,
    order: &[crate::scene::object_id::OperationId],
) -> [Vec<(usize, crate::scene::object_id::OperationId)>; 3] {
    let mut out: [Vec<_>; 3] = Default::default();
    for (i, oid) in order.iter().enumerate() {
        let Some(op) = engine.operation(*oid) else {
            continue;
        };
        let slot = match op_status(cam, op).group() {
            OpGroup::Machinable => 0,
            OpGroup::Limited => 1,
            OpGroup::Other => 2,
        };
        out[slot].push((i, *oid));
    }
    out
}

/// Machine findings that belong to the operation's feature.
pub fn op_findings<'a>(engine: &'a CamEngine, op: &CamOperation) -> Vec<&'a MachineFinding> {
    engine
        .machine_findings
        .iter()
        .filter(|f| f.feature_id == op.feature_id)
        .collect()
}

//! Phase 14.28 — map CollisionResult → CamCollisionDiagnostic (no second engine).

use crate::cam::collision_diagnostic::{
    CamCollisionDiagnostic, CollisionCheckStatus, CollisionClassification, CollisionDiagnosticItem,
    CollisionGeometryReference, CollisionGeometryRole, CollisionPosition,
    CollisionSegmentReference, CollisionSeverity, CollisionSourceKind, CollisionSourceReference,
    CollisionToolComponentRef,
};
use crate::cam::rest_machining::accessibility::CollisionStatus;
use crate::scene::object_id::{OperationId, ToolId, ToolpathId};

use super::result::CollisionResult;
use super::types::{AssemblyPart, CollisionPartnerKind, CollisionVerdict};

fn severity(v: CollisionVerdict) -> CollisionSeverity {
    match v {
        CollisionVerdict::Collision => CollisionSeverity::ConfirmedCollision,
        CollisionVerdict::Uncertain | CollisionVerdict::Unsupported => CollisionSeverity::Uncertain,
        CollisionVerdict::AllowedCut => CollisionSeverity::NearMissClearance,
        CollisionVerdict::Clear => CollisionSeverity::NearMissClearance,
    }
}

fn role(p: CollisionPartnerKind) -> CollisionGeometryRole {
    match p {
        CollisionPartnerKind::MachineTable => CollisionGeometryRole::MachineTable,
        CollisionPartnerKind::Fixture => CollisionGeometryRole::Fixture,
        CollisionPartnerKind::Stock => CollisionGeometryRole::Stock,
        CollisionPartnerKind::RestMaterial => CollisionGeometryRole::RestMaterial,
        CollisionPartnerKind::Workpiece => CollisionGeometryRole::Workpiece,
        CollisionPartnerKind::KeepOut => CollisionGeometryRole::KeepOutObstacle,
        CollisionPartnerKind::Boss | CollisionPartnerKind::MaterialIsland => {
            CollisionGeometryRole::Other {
                label: p.label_de().into(),
            }
        }
        CollisionPartnerKind::MachineObstacle => CollisionGeometryRole::Other {
            label: t!("collision.partner.machine_obstacle").into(),
        },
        CollisionPartnerKind::UncertainGeometry | CollisionPartnerKind::Unknown => {
            CollisionGeometryRole::Unknown
        }
    }
}

fn tool_comp(p: AssemblyPart) -> CollisionToolComponentRef {
    match p {
        AssemblyPart::Cutting => CollisionToolComponentRef::Cutting,
        AssemblyPart::ToolBody => CollisionToolComponentRef::Neck,
        AssemblyPart::Shaft => CollisionToolComponentRef::Shaft,
        AssemblyPart::Holder => CollisionToolComponentRef::Holder,
        AssemblyPart::ToolHolder => CollisionToolComponentRef::ToolHolder,
        AssemblyPart::Unknown => CollisionToolComponentRef::WholeToolUndifferentiated,
    }
}

fn assembly_status(v: CollisionVerdict) -> CollisionStatus {
    match v {
        CollisionVerdict::Clear => CollisionStatus::Clear,
        CollisionVerdict::AllowedCut => CollisionStatus::CuttingContact,
        CollisionVerdict::Collision => CollisionStatus::WorkpieceCollision,
        CollisionVerdict::Uncertain | CollisionVerdict::Unsupported => CollisionStatus::Unknown,
    }
}

/// Build a viewport diagnostic snapshot from an authoritative Phase-14.28 result.
pub fn diagnostic_from_collision_result(
    result: &CollisionResult,
    toolpath_id: ToolpathId,
    operation_id: Option<OperationId>,
    tool_id: Option<ToolId>,
    point_count: usize,
) -> CamCollisionDiagnostic {
    let source = CollisionSourceReference {
        kind: CollisionSourceKind::SweptAssembly,
        toolpath_id: Some(toolpath_id),
        operation_id,
        tool_id,
        toolpath_point_count: Some(point_count),
    };
    let mut items = Vec::new();
    for hit in &result.hits {
        // Clear hits are never stored; AllowedCut is optional visual (clearance-style).
        if matches!(hit.verdict, CollisionVerdict::Clear) {
            continue;
        }
        if matches!(hit.verdict, CollisionVerdict::AllowedCut) {
            continue; // AllowedCut is not a collision marker
        }
        items.push(CollisionDiagnosticItem {
            severity: severity(hit.verdict),
            classification: CollisionClassification::AssemblyStatus(assembly_status(hit.verdict)),
            position: hit.position_mm.map(|p| CollisionPosition { world_mm: p }),
            segment: CollisionSegmentReference {
                segment_index: hit.segment_index,
                progress: None,
            },
            tool_component: Some(tool_comp(hit.tool_part)),
            geometry: CollisionGeometryReference {
                role: role(hit.partner),
                name: Some(hit.partner_name.clone()),
                zone_aabb: None,
            },
            source: source.clone(),
            distance_mm: hit.min_distance_mm,
            penetration_mm: None,
            uncertainty_reason: if hit.verdict.is_rejecting()
                && !matches!(hit.verdict, CollisionVerdict::Collision)
            {
                Some(hit.reason.clone())
            } else {
                None
            },
            message: hit.reason.clone(),
            holder_involved: matches!(
                hit.tool_part,
                AssemblyPart::Holder | AssemblyPart::ToolHolder
            ),
        });
    }

    let check_status = if result.checked_samples == 0 && result.hits.is_empty() {
        CollisionCheckStatus::NotChecked
    } else if items.is_empty()
        && matches!(
            result.verdict,
            CollisionVerdict::Clear | CollisionVerdict::AllowedCut
        )
    {
        CollisionCheckStatus::CheckedClear
    } else if items.is_empty() && result.verdict.is_rejecting() {
        // Unsupported/Uncertain without positional hits — still findings.
        items.push(CollisionDiagnosticItem {
            severity: CollisionSeverity::Uncertain,
            classification: CollisionClassification::AssemblyStatus(CollisionStatus::Unknown),
            position: None,
            segment: CollisionSegmentReference {
                segment_index: None,
                progress: None,
            },
            tool_component: None,
            geometry: CollisionGeometryReference {
                role: CollisionGeometryRole::Unknown,
                name: None,
                zone_aabb: None,
            },
            source: source.clone(),
            distance_mm: None,
            penetration_mm: None,
            uncertainty_reason: Some(result.message.clone()),
            message: result.message.clone(),
            holder_involved: false,
        });
        CollisionCheckStatus::CheckedWithFindings
    } else {
        CollisionCheckStatus::CheckedWithFindings
    };

    CamCollisionDiagnostic {
        check_status,
        operation_id,
        toolpath_id: Some(toolpath_id),
        tool_id,
        toolpath_point_count: Some(point_count),
        items,
        source_summary: t!(
            "collision.assembly_summary",
            verdict = result.verdict.label_de(),
            samples = result.checked_samples,
            subs = result.checked_subdivisions,
            ms = format!("{:.2}", result.analyze_ms)
        ),
    }
}

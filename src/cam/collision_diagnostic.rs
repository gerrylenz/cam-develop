//! Phase 14.25 — integrated collision diagnostic snapshot for the 3D viewport.
//!
//! **Integration only:** maps authoritative results from [`crate::cam::collision`],
//! [`crate::cam::path_check`], and optionally swept/B-Rep assembly checks
//! ([`crate::cam::rest_machining::accessibility`]). Does **not** run a second
//! collision engine and never invents distance / penetration / positions.

use crate::cam::collision::CollisionKind;
use crate::cam::path_check::{PathCollisionEvent, PathCollisionReport};
use crate::cam::rest_machining::accessibility::CollisionStatus;
#[cfg(test)]
use crate::cam::rest_machining::accessibility::{SweptCollisionReport, ToolComponent};
#[cfg(test)]
use crate::cam::rest_machining::obstacles::ObstacleKind;
use crate::geometry::bounding_box::Aabb;
use crate::scene::object_id::{OperationId, ToolId, ToolpathId};
use glam::DVec3;

/// Viewport / GUI severity — strictly separated from keep-out / island overlays.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CollisionSeverity {
    /// Authoritative check confirmed geometric (or soft-limit) collision.
    ConfirmedCollision,
    /// Clearance / safe-Z style warning — **not** a confirmed solid collision.
    NearMissClearance,
    /// Check could not prove safety (incomplete geometry / Unknown).
    Uncertain,
}

impl CollisionSeverity {
    pub fn label_de(self) -> &'static str {
        match self {
            Self::ConfirmedCollision => t!("collision.severity.confirmed"),
            Self::NearMissClearance => t!("collision.severity.near_miss"),
            Self::Uncertain => t!("collision.severity.uncertain"),
        }
    }
}

/// Whether an authoritative check was performed for the bound toolpath.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum CollisionCheckStatus {
    /// No scan / swept / live binding — must **not** show “collision-free”.
    #[default]
    NotChecked,
    /// Authoritative path/swept check finished with zero rejecting findings.
    CheckedClear,
    /// Authoritative check finished and produced one or more diagnostic items.
    CheckedWithFindings,
}

impl CollisionCheckStatus {
    pub fn label_de(self) -> &'static str {
        match self {
            Self::NotChecked => t!("collision.check.not_checked"),
            Self::CheckedClear => t!("collision.check.clear"),
            Self::CheckedWithFindings => t!("collision.check.findings"),
        }
    }
}

/// Tool-assembly region involved, only when the source distinguishes it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CollisionToolComponentRef {
    Cutting,
    Neck,
    Shaft,
    Holder,
    ToolHolder,
    /// Flute/tip hit; holder also overlapped (same event).
    CuttingAndHolder,
    /// Source only distinguishes tip/flute cylinder vs holder cylinder.
    FluteOrTip,
    /// Source checked an undifferentiated tool solid.
    WholeToolUndifferentiated,
}

impl CollisionToolComponentRef {
    pub fn label_de(self) -> &'static str {
        match self {
            Self::Cutting => t!("collision.component.cutting"),
            Self::Neck => t!("collision.component.neck"),
            Self::Shaft => t!("collision.component.shaft"),
            Self::Holder => t!("collision.component.holder"),
            Self::ToolHolder => t!("collision.component.tool_holder"),
            Self::CuttingAndHolder => t!("collision.component.cutting_and_holder"),
            Self::FluteOrTip => t!("collision.component.flute_or_tip"),
            Self::WholeToolUndifferentiated => t!("collision.component.whole_tool"),
        }
    }

    #[cfg(test)]
    pub fn from_tool_component(c: ToolComponent) -> Self {
        match c {
            ToolComponent::Cutting => Self::Cutting,
            ToolComponent::Neck => Self::Neck,
            ToolComponent::Shaft => Self::Shaft,
            ToolComponent::Holder => Self::Holder,
            ToolComponent::ToolHolder => Self::ToolHolder,
        }
    }
}

/// Obstacle / geometry role copied from the collision source (no reclassify).
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum CollisionGeometryRole {
    MachineTable,
    Fixture,
    Stock,
    HeightFieldSurface,
    WorkEnvelope,
    ClearancePlane,
    RestMaterial,
    Workpiece,
    KeepOutObstacle,
    Other { label: String },
    Unknown,
}

impl CollisionGeometryRole {
    pub fn label_de(&self) -> String {
        match self {
            Self::MachineTable => t!("collision.role.machine_table").into(),
            Self::Fixture => t!("collision.role.fixture").into(),
            Self::Stock => t!("collision.role.stock").into(),
            Self::HeightFieldSurface => t!("collision.role.heightfield").into(),
            Self::WorkEnvelope => t!("collision.role.work_envelope").into(),
            Self::ClearancePlane => t!("collision.role.clearance_plane").into(),
            Self::RestMaterial => t!("collision.role.rest_material").into(),
            Self::Workpiece => t!("collision.role.workpiece").into(),
            Self::KeepOutObstacle => t!("collision.role.keep_out").into(),
            Self::Other { label } => label.clone(),
            Self::Unknown => t!("collision.role.unknown").into(),
        }
    }

    #[cfg(test)]
    pub fn from_obstacle_kind(k: ObstacleKind) -> Self {
        match k {
            ObstacleKind::MachineTable => Self::MachineTable,
            ObstacleKind::Fixture => Self::Fixture,
            ObstacleKind::StockEnvelope => Self::Stock,
            ObstacleKind::KeepOut => Self::KeepOutObstacle,
            ObstacleKind::MachineStructure => Self::Other {
                label: "Maschinenstruktur".into(),
            },
            ObstacleKind::Workpiece => Self::Workpiece,
        }
    }
}

#[derive(Debug, Clone)]
pub struct CollisionGeometryReference {
    pub role: CollisionGeometryRole,
    pub name: Option<String>,
    /// Obstacle AABB from the check when provided (world mm).
    pub zone_aabb: Option<Aabb>,
}

#[derive(Debug, Clone, Copy)]
pub struct CollisionPosition {
    /// World millimetres — copied verbatim from the collision source.
    pub world_mm: DVec3,
}

#[derive(Debug, Clone, Copy)]
pub struct CollisionSegmentReference {
    pub segment_index: Option<usize>,
    /// Arc-length progress \[0,1\] when the source sampled by progress.
    pub progress: Option<f64>,
}

/// Which authoritative pipeline produced the item.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CollisionSourceKind {
    /// Offline path scan (`path_check` → same heuristics as live playback).
    PathScanHeuristic,
    /// Live tip/flute/holder check during playback (`collision::check_tip_full_with_tool_ex`).
    LiveTipHeuristic,
    /// Swept assembly + Occupancy / machine obstacles (Phase 13.7–13.10).
    SweptAssembly,
    /// B-Rep narrow phase result folded into swept/accessibility.
    BrepNarrow,
}

impl CollisionSourceKind {
    pub fn label_de(self) -> &'static str {
        match self {
            Self::PathScanHeuristic => t!("collision.source.path_scan"),
            Self::LiveTipHeuristic => t!("collision.source.live_tip"),
            Self::SweptAssembly => t!("collision.source.swept"),
            Self::BrepNarrow => t!("collision.source.brep_narrow"),
        }
    }
}

#[derive(Debug, Clone)]
pub struct CollisionSourceReference {
    pub kind: CollisionSourceKind,
    pub toolpath_id: Option<ToolpathId>,
    pub operation_id: Option<OperationId>,
    pub tool_id: Option<ToolId>,
    /// Cheap stale stamp: number of toolpath points at capture time.
    pub toolpath_point_count: Option<usize>,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum CollisionClassification {
    /// Playback / path-scan [`CollisionKind`].
    PathKind(CollisionKind),
    /// Rest/assembly [`CollisionStatus`].
    AssemblyStatus(CollisionStatus),
}

impl CollisionClassification {
    pub fn label_de(&self) -> String {
        match self {
            Self::PathKind(k) => k.label().to_string(),
            Self::AssemblyStatus(s) => s.label_de().to_string(),
        }
    }
}

#[derive(Debug, Clone)]
pub struct CollisionDiagnosticItem {
    pub severity: CollisionSeverity,
    pub classification: CollisionClassification,
    pub position: Option<CollisionPosition>,
    pub segment: CollisionSegmentReference,
    pub tool_component: Option<CollisionToolComponentRef>,
    pub geometry: CollisionGeometryReference,
    pub source: CollisionSourceReference,
    /// Authoritative clearance / distance [mm] when the source provided one.
    pub distance_mm: Option<f64>,
    /// Authoritative penetration [mm] — only if the source supplied it (never estimated).
    pub penetration_mm: Option<f64>,
    pub uncertainty_reason: Option<String>,
    pub message: String,
    pub holder_involved: bool,
}

/// Snapshot of collision diagnostics for one toolpath / operation binding.
#[derive(Debug, Clone, Default)]
pub struct CamCollisionDiagnostic {
    pub check_status: CollisionCheckStatus,
    pub operation_id: Option<OperationId>,
    pub toolpath_id: Option<ToolpathId>,
    pub tool_id: Option<ToolId>,
    pub toolpath_point_count: Option<usize>,
    pub items: Vec<CollisionDiagnosticItem>,
    pub source_summary: String,
}

impl CamCollisionDiagnostic {
    pub fn clear(&mut self) {
        *self = Self::default();
    }

    /// Reject snapshot if it does not match the currently active toolpath identity.
    pub fn is_stale_for(&self, toolpath_id: ToolpathId, point_count: usize) -> bool {
        match (self.toolpath_id, self.toolpath_point_count) {
            (Some(id), Some(n)) => id != toolpath_id || n != point_count,
            (Some(id), None) => id != toolpath_id,
            (None, _) => {
                // Bound diagnostic without toolpath id is unusable for “clear” claims.
                !matches!(self.check_status, CollisionCheckStatus::NotChecked)
            }
        }
    }

    /// Build from an offline path-scan report (authoritative for playback heuristics).
    pub fn from_path_scan(
        report: &PathCollisionReport,
        toolpath_id: ToolpathId,
        operation_id: Option<OperationId>,
        tool_id: Option<ToolId>,
        point_count: usize,
    ) -> Self {
        let source = CollisionSourceReference {
            kind: CollisionSourceKind::PathScanHeuristic,
            toolpath_id: Some(toolpath_id),
            operation_id,
            tool_id,
            toolpath_point_count: Some(point_count),
        };
        let mut items = Vec::with_capacity(report.hits.len());
        for hit in &report.hits {
            items.push(item_from_path_event(hit, source.clone()));
        }
        let check_status = if report.samples == 0 {
            CollisionCheckStatus::NotChecked
        } else if items.is_empty() {
            CollisionCheckStatus::CheckedClear
        } else {
            CollisionCheckStatus::CheckedWithFindings
        };
        Self {
            check_status,
            operation_id,
            toolpath_id: Some(toolpath_id),
            tool_id,
            toolpath_point_count: Some(point_count),
            items,
            source_summary: t!(
                "collision.path_scan_summary",
                samples = report.samples,
                hits = report.hits.len(),
                status = check_status.label_de()
            ),
        }
    }

    #[cfg(test)]
    /// Merge / replace with swept-assembly finding (Phase 13.7–13.10).
    pub fn from_swept(
        report: &SweptCollisionReport,
        toolpath_id: Option<ToolpathId>,
        operation_id: Option<OperationId>,
        tool_id: Option<ToolId>,
        point_count: Option<usize>,
    ) -> Self {
        let source = CollisionSourceReference {
            kind: CollisionSourceKind::SweptAssembly,
            toolpath_id,
            operation_id,
            tool_id,
            toolpath_point_count: point_count,
        };
        let (check_status, items) = match report.status {
            CollisionStatus::Clear | CollisionStatus::CuttingContact => {
                (CollisionCheckStatus::CheckedClear, Vec::new())
            }
            CollisionStatus::Unknown => {
                let item = CollisionDiagnosticItem {
                    severity: CollisionSeverity::Uncertain,
                    classification: CollisionClassification::AssemblyStatus(report.status),
                    position: report
                        .collision_position
                        .map(|p| CollisionPosition { world_mm: p }),
                    segment: CollisionSegmentReference {
                        segment_index: None,
                        progress: None,
                    },
                    tool_component: report
                        .collision_component
                        .map(CollisionToolComponentRef::from_tool_component),
                    geometry: CollisionGeometryReference {
                        role: report
                            .obstacle_kind
                            .map(CollisionGeometryRole::from_obstacle_kind)
                            .unwrap_or(CollisionGeometryRole::Unknown),
                        name: report.obstacle_name.clone(),
                        zone_aabb: None,
                    },
                    source: source.clone(),
                    // Never invent clearance; only copy if source set a value for Unknown.
                    distance_mm: report.minimum_clearance_mm.filter(|d| d.is_finite()),
                    penetration_mm: None,
                    uncertainty_reason: report.uncertainty_reason.clone(),
                    message: report.message.clone(),
                    holder_involved: matches!(
                        report.collision_component,
                        Some(ToolComponent::Holder | ToolComponent::ToolHolder)
                    ),
                };
                (CollisionCheckStatus::CheckedWithFindings, vec![item])
            }
            other => {
                let severity = CollisionSeverity::ConfirmedCollision;
                let distance = report.minimum_clearance_mm.filter(|d| d.is_finite());
                // Swept sets minimum_clearance_mm = Some(0.0) on reject — that is contact, not a
                // measured penetration depth. Do not publish as penetration_mm.
                let item = CollisionDiagnosticItem {
                    severity,
                    classification: CollisionClassification::AssemblyStatus(other),
                    position: report
                        .collision_position
                        .map(|p| CollisionPosition { world_mm: p }),
                    segment: CollisionSegmentReference {
                        segment_index: None,
                        progress: None,
                    },
                    tool_component: report
                        .collision_component
                        .map(CollisionToolComponentRef::from_tool_component),
                    geometry: CollisionGeometryReference {
                        role: report
                            .obstacle_kind
                            .map(CollisionGeometryRole::from_obstacle_kind)
                            .unwrap_or(CollisionGeometryRole::Unknown),
                        name: report.obstacle_name.clone(),
                        zone_aabb: None,
                    },
                    source: source.clone(),
                    distance_mm: distance,
                    penetration_mm: None,
                    uncertainty_reason: report.uncertainty_reason.clone(),
                    message: report.message.clone(),
                    holder_involved: matches!(
                        report.collision_component,
                        Some(ToolComponent::Holder | ToolComponent::ToolHolder)
                    ),
                };
                (CollisionCheckStatus::CheckedWithFindings, vec![item])
            }
        };
        Self {
            check_status,
            operation_id,
            toolpath_id,
            tool_id,
            toolpath_point_count: point_count,
            items,
            source_summary: report.message.clone(),
        }
    }
}

fn item_from_path_event(
    hit: &PathCollisionEvent,
    source: CollisionSourceReference,
) -> CollisionDiagnosticItem {
    item_from_collision_kind(
        hit.kind,
        hit.holder_involved,
        Some(hit.position),
        hit.segment_index,
        Some(hit.progress),
        None,
        source,
        None,
        None,
    )
}

fn item_from_collision_kind(
    kind: CollisionKind,
    holder_involved: bool,
    position: Option<DVec3>,
    segment_index: Option<usize>,
    progress: Option<f64>,
    zone: Option<Aabb>,
    source: CollisionSourceReference,
    distance_mm: Option<f64>,
    penetration_mm: Option<f64>,
) -> CollisionDiagnosticItem {
    let severity = severity_for_path_kind(kind);
    let (role, tool_comp) = geometry_and_component(kind, holder_involved);
    CollisionDiagnosticItem {
        severity,
        classification: CollisionClassification::PathKind(kind),
        position: position.map(|p| CollisionPosition { world_mm: p }),
        segment: CollisionSegmentReference {
            segment_index,
            progress,
        },
        tool_component: Some(tool_comp),
        geometry: CollisionGeometryReference {
            role,
            name: None,
            zone_aabb: zone,
        },
        source,
        distance_mm,
        penetration_mm,
        uncertainty_reason: None,
        message: kind.label().to_string(),
        holder_involved,
    }
}

/// Map path-scan / live kinds → severity. Clearance is never ConfirmedCollision.
pub fn severity_for_path_kind(kind: CollisionKind) -> CollisionSeverity {
    match kind {
        CollisionKind::RapidBelowClearance => CollisionSeverity::NearMissClearance,
        CollisionKind::RapidInsideStock
        | CollisionKind::RapidGougeSurface
        | CollisionKind::TipBelowStock
        | CollisionKind::FeedOutsideStockXy
        | CollisionKind::TipInMachineTable
        | CollisionKind::TipInFixture
        | CollisionKind::HolderInMachineTable
        | CollisionKind::HolderInFixture
        | CollisionKind::TipOutsideWorkEnvelope => CollisionSeverity::ConfirmedCollision,
    }
}

fn geometry_and_component(
    kind: CollisionKind,
    holder_involved: bool,
) -> (CollisionGeometryRole, CollisionToolComponentRef) {
    let role = match kind {
        CollisionKind::TipInMachineTable | CollisionKind::HolderInMachineTable => {
            CollisionGeometryRole::MachineTable
        }
        CollisionKind::TipInFixture | CollisionKind::HolderInFixture => {
            CollisionGeometryRole::Fixture
        }
        CollisionKind::RapidInsideStock
        | CollisionKind::TipBelowStock
        | CollisionKind::FeedOutsideStockXy => CollisionGeometryRole::Stock,
        CollisionKind::RapidGougeSurface => CollisionGeometryRole::HeightFieldSurface,
        CollisionKind::RapidBelowClearance => CollisionGeometryRole::ClearancePlane,
        CollisionKind::TipOutsideWorkEnvelope => CollisionGeometryRole::WorkEnvelope,
    };
    let tool = match kind {
        CollisionKind::HolderInMachineTable | CollisionKind::HolderInFixture => {
            CollisionToolComponentRef::Holder
        }
        CollisionKind::TipInMachineTable | CollisionKind::TipInFixture if holder_involved => {
            CollisionToolComponentRef::CuttingAndHolder
        }
        CollisionKind::TipInMachineTable | CollisionKind::TipInFixture => {
            CollisionToolComponentRef::FluteOrTip
        }
        _ => CollisionToolComponentRef::FluteOrTip,
    };
    (role, tool)
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::dvec3;

    #[test]
    fn clearance_is_near_miss_not_collision() {
        assert_eq!(
            severity_for_path_kind(CollisionKind::RapidBelowClearance),
            CollisionSeverity::NearMissClearance
        );
        assert_eq!(
            severity_for_path_kind(CollisionKind::TipInFixture),
            CollisionSeverity::ConfirmedCollision
        );
    }

    #[test]
    fn holder_not_labelled_as_cutting() {
        let item = item_from_collision_kind(
            CollisionKind::HolderInFixture,
            true,
            Some(dvec3(1.0, 2.0, 3.0)),
            Some(4),
            Some(0.5),
            None,
            CollisionSourceReference {
                kind: CollisionSourceKind::PathScanHeuristic,
                toolpath_id: Some(ToolpathId(1)),
                operation_id: None,
                tool_id: None,
                toolpath_point_count: Some(3),
            },
            None,
            None,
        );
        assert_eq!(item.tool_component, Some(CollisionToolComponentRef::Holder));
        assert_eq!(item.severity, CollisionSeverity::ConfirmedCollision);
        assert!(item.distance_mm.is_none());
        assert!(item.penetration_mm.is_none());
        assert_eq!(item.position.unwrap().world_mm, dvec3(1.0, 2.0, 3.0));
        assert_eq!(item.segment.segment_index, Some(4));
    }

    #[test]
    fn path_scan_clear_is_checked_clear_not_unchecked() {
        let report = PathCollisionReport {
            samples: 32,
            beside_stock: 0,
            hits: vec![],
        };
        let d = CamCollisionDiagnostic::from_path_scan(
            &report,
            ToolpathId(7),
            Some(OperationId(1)),
            None,
            10,
        );
        assert_eq!(d.check_status, CollisionCheckStatus::CheckedClear);
        assert!(d.items.is_empty());
    }

    #[test]
    fn not_checked_default_is_not_collision_free() {
        let d = CamCollisionDiagnostic::default();
        assert_eq!(d.check_status, CollisionCheckStatus::NotChecked);
        assert_ne!(d.check_status, CollisionCheckStatus::CheckedClear);
    }

    #[test]
    fn stale_identity_rejected() {
        let report = PathCollisionReport {
            samples: 16,
            beside_stock: 0,
            hits: vec![],
        };
        let d = CamCollisionDiagnostic::from_path_scan(&report, ToolpathId(1), None, None, 5);
        assert!(d.is_stale_for(ToolpathId(2), 5));
        assert!(d.is_stale_for(ToolpathId(1), 9));
        assert!(!d.is_stale_for(ToolpathId(1), 5));
    }

    #[test]
    fn uncertain_assembly_not_confirmed() {
        let report = SweptCollisionReport {
            status: CollisionStatus::Unknown,
            checked_segments: 0,
            checked_subdivisions: 0,
            collision_component: Some(ToolComponent::Holder),
            collision_position: None,
            minimum_clearance_mm: None,
            uncertainty_reason: Some("Haltergeometrie unvollständig".into()),
            tolerance_mm: 0.5,
            analyze_ms: 1.0,
            message: "Unknown".into(),
            obstacle_kind: None,
            obstacle_name: None,
            geometry_quality: None,
            collision_profile: None,
        };
        let d = CamCollisionDiagnostic::from_swept(&report, None, None, None, None);
        assert_eq!(d.items.len(), 1);
        assert_eq!(d.items[0].severity, CollisionSeverity::Uncertain);
        assert!(d.items[0].penetration_mm.is_none());
        assert!(d.items[0].distance_mm.is_none());
    }

    #[test]
    fn position_copied_verbatim() {
        let hit = PathCollisionEvent {
            progress: 0.25,
            kind: CollisionKind::TipInFixture,
            holder_involved: false,
            position: dvec3(10.5, -3.0, 7.25),
            segment_index: Some(2),
        };
        let report = PathCollisionReport {
            samples: 64,
            beside_stock: 0,
            hits: vec![hit],
        };
        let d = CamCollisionDiagnostic::from_path_scan(&report, ToolpathId(3), None, None, 8);
        assert_eq!(
            d.items[0].position.unwrap().world_mm,
            dvec3(10.5, -3.0, 7.25)
        );
        assert_eq!(d.items[0].segment.segment_index, Some(2));
    }
}

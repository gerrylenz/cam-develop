//! Phase 14.28 — CollisionResult with full diagnostic payload.

use glam::DVec3;

use super::types::{
    AssemblyPart, CollisionPartnerKind, CollisionTolerances, CollisionVerdict, MotionContext,
    ToolPose3d,
};

/// One documented contact / rejection reason.
#[derive(Debug, Clone)]
pub struct CollisionHitDetail {
    pub verdict: CollisionVerdict,
    pub partner: CollisionPartnerKind,
    pub partner_name: String,
    pub tool_part: AssemblyPart,
    pub position_mm: Option<DVec3>,
    pub pose: Option<ToolPose3d>,
    pub segment_index: Option<usize>,
    pub min_distance_mm: Option<f64>,
    pub safety_clearance_mm: f64,
    pub geometry_tol_mm: f64,
    pub reason: String,
}

/// Aggregate result of a query or full toolpath scan.
#[derive(Debug, Clone)]
pub struct CollisionResult {
    pub verdict: CollisionVerdict,
    pub hits: Vec<CollisionHitDetail>,
    pub checked_samples: usize,
    pub checked_subdivisions: usize,
    pub motion: MotionContext,
    pub tolerances: CollisionTolerances,
    /// Partners that were actually tested (names).
    pub partners_checked: Vec<String>,
    pub assembly_parts_checked: Vec<AssemblyPart>,
    pub message: String,
    pub analyze_ms: f64,
}

impl CollisionResult {
    pub fn clear(
        samples: usize,
        subs: usize,
        motion: MotionContext,
        tol: CollisionTolerances,
        partners: Vec<String>,
        parts: Vec<AssemblyPart>,
        ms: f64,
    ) -> Self {
        Self {
            verdict: CollisionVerdict::Clear,
            hits: Vec::new(),
            checked_samples: samples,
            checked_subdivisions: subs,
            motion,
            tolerances: tol,
            partners_checked: partners,
            assembly_parts_checked: parts,
            message: "Clear: vollständige 3D-Assembly-Prüfung ohne Treffer".into(),
            analyze_ms: ms,
        }
    }

    pub fn rejecting(
        verdict: CollisionVerdict,
        hit: CollisionHitDetail,
        samples: usize,
        subs: usize,
        motion: MotionContext,
        tol: CollisionTolerances,
        partners: Vec<String>,
        parts: Vec<AssemblyPart>,
        ms: f64,
    ) -> Self {
        let message = hit.reason.clone();
        Self {
            verdict,
            hits: vec![hit],
            checked_samples: samples,
            checked_subdivisions: subs,
            motion,
            tolerances: tol,
            partners_checked: partners,
            assembly_parts_checked: parts,
            message,
            analyze_ms: ms,
        }
    }

    pub fn is_rejecting(&self) -> bool {
        self.verdict.is_rejecting()
    }
}

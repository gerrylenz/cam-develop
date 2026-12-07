//! Phase 14.28 — central 3D collision engine façade.
//!
//! Reuses catalogue assembly profiles and AABB/cylinder heuristics; adds
//! continuous/adaptive segment coverage and Clear/AllowedCut/Collision/
//! Uncertain/Unsupported verdicts. Does **not** reclassify MaterialSide.

use std::time::Instant;

use crate::cam::toolpath::{MotionType, Toolpath};
use glam::DVec3;

use super::assembly::ToolAssembly;
use super::continuous::{check_pose_assembly, check_segment_continuous};
use super::geometry::CollisionGeometry;
use super::query::CollisionQuery;
use super::result::{CollisionHitDetail, CollisionResult};
use super::types::{
    AssemblyPart, CollisionPartnerKind, CollisionTolerances, CollisionVerdict, MotionContext,
    ToolPose3d,
};

/// Map toolpath motion to collision motion context.
pub fn motion_context_from_toolpath(m: MotionType) -> MotionContext {
    match m {
        MotionType::Rapid => MotionContext::Rapid,
        MotionType::Feed => MotionContext::Feed,
    }
}

fn parts_checked(assembly: &ToolAssembly) -> Vec<AssemblyPart> {
    let mut p = vec![AssemblyPart::Cutting];
    if assembly.body_radius_mm.is_some() {
        p.push(AssemblyPart::ToolBody);
    }
    if assembly.shaft_radius_mm.is_some() {
        p.push(AssemblyPart::Shaft);
    }
    if assembly.holder_geometry_known {
        p.push(AssemblyPart::Holder);
    }
    p
}

fn partners_checked(geometry: &CollisionGeometry) -> Vec<String> {
    geometry
        .solids
        .iter()
        .map(|s| format!("{} ({})", s.name, s.kind.label_de()))
        .collect()
}

fn unsupported_or_uncertain_preflight(
    assembly: &ToolAssembly,
    geometry: &CollisionGeometry,
    tol: CollisionTolerances,
    motion: MotionContext,
) -> Option<CollisionResult> {
    let partners = partners_checked(geometry);
    let parts = parts_checked(assembly);
    if !assembly.cutting_geometry_supported() {
        let reason = if assembly.family.is_none() {
            "Unsupported: Werkzeugfamilie nicht modelliert — keine Clear-Freigabe"
        } else {
            "Unsupported: Schneidengeometrie unvollständig — keine Clear-Freigabe"
        };
        return Some(CollisionResult::rejecting(
            if assembly.family.is_none() {
                CollisionVerdict::Unsupported
            } else {
                CollisionVerdict::Unsupported
            },
            CollisionHitDetail {
                verdict: CollisionVerdict::Unsupported,
                partner: CollisionPartnerKind::Unknown,
                partner_name: "Werkzeug".into(),
                tool_part: AssemblyPart::Cutting,
                position_mm: None,
                pose: None,
                segment_index: None,
                min_distance_mm: None,
                safety_clearance_mm: tol.safety_clearance_mm,
                geometry_tol_mm: tol.contact_pad_mm(),
                reason: reason.into(),
            },
            0,
            0,
            motion,
            tol,
            partners,
            parts,
            0.0,
        ));
    }
    if let Some(msg) = geometry.clear_claim_blocked() {
        return Some(CollisionResult::rejecting(
            CollisionVerdict::Uncertain,
            CollisionHitDetail {
                verdict: CollisionVerdict::Uncertain,
                partner: CollisionPartnerKind::Unknown,
                partner_name: "Szene".into(),
                tool_part: AssemblyPart::Unknown,
                position_mm: None,
                pose: None,
                segment_index: None,
                min_distance_mm: None,
                safety_clearance_mm: tol.safety_clearance_mm,
                geometry_tol_mm: tol.contact_pad_mm(),
                reason: format!("Uncertain: {msg}"),
            },
            0,
            0,
            motion,
            tol,
            partners,
            parts,
            0.0,
        ));
    }
    // Full-assembly Clear requires known holder when overall > flute.
    if !assembly.full_assembly_clear_supported() {
        return Some(CollisionResult::rejecting(
            CollisionVerdict::Uncertain,
            CollisionHitDetail {
                verdict: CollisionVerdict::Uncertain,
                partner: CollisionPartnerKind::Unknown,
                partner_name: "Halter/Schaft".into(),
                tool_part: AssemblyPart::Holder,
                position_mm: None,
                pose: None,
                segment_index: None,
                min_distance_mm: None,
                safety_clearance_mm: tol.safety_clearance_mm,
                geometry_tol_mm: tol.contact_pad_mm(),
                reason: "Uncertain: Halter-/Schaftgeometrie unvollständig — keine Clear-Freigabe"
                    .into(),
            },
            0,
            0,
            motion,
            tol,
            partners,
            parts,
            0.0,
        ));
    }
    None
}

/// Evaluate a single CollisionQuery (pose or linear segment).
pub fn check_query(query: &CollisionQuery<'_>) -> CollisionResult {
    let t0 = Instant::now();
    let tol = query.tolerances;
    let motion = query.motion;
    let partners = partners_checked(query.geometry);
    let parts = parts_checked(query.assembly);

    if let Some(mut pre) =
        unsupported_or_uncertain_preflight(query.assembly, query.geometry, tol, motion)
    {
        pre.analyze_ms = t0.elapsed().as_secs_f64() * 1000.0;
        return pre;
    }

    let out = if let Some(end) = query.end {
        check_segment_continuous(
            query.assembly,
            query.geometry,
            query.start,
            end,
            motion,
            query.allow_cutting_engagement,
            tol,
            query.segment_index,
        )
    } else {
        check_pose_assembly(
            query.assembly,
            query.geometry,
            query.start,
            motion,
            query.allow_cutting_engagement,
            tol,
            query.segment_index,
        )
    };

    let ms = t0.elapsed().as_secs_f64() * 1000.0;
    match out.verdict {
        CollisionVerdict::Clear => CollisionResult::clear(
            out.samples,
            out.subdivisions,
            motion,
            tol,
            partners,
            parts,
            ms,
        ),
        CollisionVerdict::AllowedCut => {
            let hit = out.hit.unwrap_or(CollisionHitDetail {
                verdict: CollisionVerdict::AllowedCut,
                partner: CollisionPartnerKind::Stock,
                partner_name: "Material".into(),
                tool_part: AssemblyPart::Cutting,
                position_mm: Some(query.start.tip_mm),
                pose: Some(query.start),
                segment_index: query.segment_index,
                min_distance_mm: Some(0.0),
                safety_clearance_mm: tol.safety_clearance_mm,
                geometry_tol_mm: tol.contact_pad_mm(),
                reason: "AllowedCut: Schneide im erlaubten Materialeingriff".into(),
            });
            CollisionResult {
                verdict: CollisionVerdict::AllowedCut,
                hits: vec![hit],
                checked_samples: out.samples,
                checked_subdivisions: out.subdivisions,
                motion,
                tolerances: tol,
                partners_checked: partners,
                assembly_parts_checked: parts,
                message: "AllowedCut: zulässiger Schneiden-Eingriff".into(),
                analyze_ms: ms,
            }
        }
        v => {
            let hit = out.hit.unwrap_or(CollisionHitDetail {
                verdict: v,
                partner: CollisionPartnerKind::Unknown,
                partner_name: "?".into(),
                tool_part: AssemblyPart::Unknown,
                position_mm: None,
                pose: Some(query.start),
                segment_index: query.segment_index,
                min_distance_mm: None,
                safety_clearance_mm: tol.safety_clearance_mm,
                geometry_tol_mm: tol.contact_pad_mm(),
                reason: v.label_de().into(),
            });
            CollisionResult::rejecting(
                v,
                hit,
                out.samples,
                out.subdivisions,
                motion,
                tol,
                partners,
                parts,
                ms,
            )
        }
    }
}

/// Options for a full toolpath 3D assembly scan.
#[derive(Debug, Clone)]
pub struct ToolpathCollisionOptions {
    pub tolerances: CollisionTolerances,
    pub default_axis: DVec3,
    /// When true, Feed/Plunge cutting into Stock/Workpiece → AllowedCut.
    pub allow_cutting_engagement: bool,
}

impl Default for ToolpathCollisionOptions {
    fn default() -> Self {
        Self {
            tolerances: CollisionTolerances::default(),
            default_axis: DVec3::Z,
            allow_cutting_engagement: true,
        }
    }
}

/// Walk every toolpath edge with continuous/adaptive assembly checks.
pub fn check_toolpath_3d(
    path: &Toolpath,
    assembly: &ToolAssembly,
    geometry: &CollisionGeometry,
    opts: &ToolpathCollisionOptions,
) -> CollisionResult {
    let t0 = Instant::now();
    let tol = opts.tolerances;
    let partners = partners_checked(geometry);
    let parts = parts_checked(assembly);

    if path.points.len() < 2 {
        return CollisionResult::rejecting(
            CollisionVerdict::Uncertain,
            CollisionHitDetail {
                verdict: CollisionVerdict::Uncertain,
                partner: CollisionPartnerKind::Unknown,
                partner_name: "Bahn".into(),
                tool_part: AssemblyPart::Unknown,
                position_mm: None,
                pose: None,
                segment_index: None,
                min_distance_mm: None,
                safety_clearance_mm: tol.safety_clearance_mm,
                geometry_tol_mm: tol.contact_pad_mm(),
                reason: "Uncertain: Werkzeugbahn hat weniger als 2 Punkte".into(),
            },
            0,
            0,
            MotionContext::Unknown,
            tol,
            partners,
            parts,
            t0.elapsed().as_secs_f64() * 1000.0,
        );
    }

    if let Some(mut pre) =
        unsupported_or_uncertain_preflight(assembly, geometry, tol, MotionContext::Unknown)
    {
        pre.analyze_ms = t0.elapsed().as_secs_f64() * 1000.0;
        return pre;
    }

    let mut total_samples = 0usize;
    let mut total_subs = 0usize;
    let mut worst = CollisionResult::clear(
        0,
        0,
        MotionContext::Unknown,
        tol,
        partners.clone(),
        parts.clone(),
        0.0,
    );

    for i in 0..path.points.len().saturating_sub(1) {
        let a = &path.points[i];
        let b = &path.points[i + 1];
        let motion = motion_context_from_toolpath(b.motion);
        let start = ToolPose3d::new(a.position, opts.default_axis);
        let end = ToolPose3d::new(b.position, opts.default_axis);
        let q = CollisionQuery::segment(assembly, geometry, start, end, motion)
            .with_tolerances(tol)
            .with_segment_index(i)
            .with_allow_cutting(
                opts.allow_cutting_engagement && motion.allows_cutting_engagement(),
            );
        // Skip preflight inside check_query (already done) — call continuous directly
        // via check_query which re-runs preflight (cheap).
        {
            // Bypass double preflight: use continuous only
            let out = check_segment_continuous(
                assembly,
                geometry,
                start,
                end,
                motion,
                q.allow_cutting_engagement,
                tol,
                Some(i),
            );
            total_samples += out.samples;
            total_subs += out.subdivisions;
            match out.verdict {
                CollisionVerdict::Clear => continue,
                CollisionVerdict::AllowedCut => {
                    // Soft: keep scanning for hard rejects
                    if matches!(worst.verdict, CollisionVerdict::Clear) {
                        worst.verdict = CollisionVerdict::AllowedCut;
                        if let Some(h) = out.hit {
                            worst.hits.push(h);
                            worst.message = "AllowedCut entlang der Bahn".into();
                        }
                    }
                    continue;
                }
                v => {
                    let hit = out.hit.unwrap_or(CollisionHitDetail {
                        verdict: v,
                        partner: CollisionPartnerKind::Unknown,
                        partner_name: "?".into(),
                        tool_part: AssemblyPart::Unknown,
                        position_mm: Some(a.position),
                        pose: Some(start),
                        segment_index: Some(i),
                        min_distance_mm: None,
                        safety_clearance_mm: tol.safety_clearance_mm,
                        geometry_tol_mm: tol.contact_pad_mm(),
                        reason: v.label_de().into(),
                    });
                    let mut rej = CollisionResult::rejecting(
                        v,
                        hit,
                        total_samples,
                        total_subs,
                        motion,
                        tol,
                        partners.clone(),
                        parts.clone(),
                        t0.elapsed().as_secs_f64() * 1000.0,
                    );
                    // Merge with any AllowedCut notes
                    if !worst.hits.is_empty()
                        && matches!(worst.verdict, CollisionVerdict::AllowedCut)
                    {
                        rej.hits.extend(worst.hits.drain(..));
                    }
                    return rej;
                }
            }
        }
    }

    worst.checked_samples = total_samples;
    worst.checked_subdivisions = total_subs;
    worst.analyze_ms = t0.elapsed().as_secs_f64() * 1000.0;
    if matches!(worst.verdict, CollisionVerdict::Clear) {
        worst.message = format!(
            "Clear: {} Segmente · {} Samples · {} Unterteilungen · 3D-Assembly",
            path.points.len().saturating_sub(1),
            total_samples,
            total_subs
        );
    }
    worst
}

//! Phase 14.29 — MVP repair candidate generation (air moves / split).
//!
//! Feed cutting re-plan and 5-axis orientation changes are **not** invented:
//! they yield no candidates here (caller → Unrepairable / Unsupported).

use crate::cam::collision::{CollisionGeometry, CollisionSolid, ToolAssembly};
use crate::cam::toolpath::{MotionType, Toolpath, ToolpathPoint};
use crate::scene::object_id::ToolpathId;
use glam::{DVec3, dvec3};

use super::analysis::CollisionAnalysis;
use super::candidate::PathRepairCandidate;
use super::request::PathRepairRequest;
use super::types::{CandidateScore, CollisionSegmentInfo, RepairStrategy};

fn path_length(path: &Toolpath) -> f64 {
    path.points
        .windows(2)
        .map(|w| (w[1].position - w[0].position).length())
        .sum()
}

fn clone_point(p: &ToolpathPoint, pos: DVec3, motion: MotionType) -> ToolpathPoint {
    let mut q = p.clone();
    q.position = pos;
    q.motion = motion;
    q
}

/// Clearance height along tool axis from obstacle AABBs + assembly (no global Safe-Z invent).
pub fn derived_clearance_height(
    geometry: &CollisionGeometry,
    assembly: &ToolAssembly,
    axis: DVec3,
    tip_ref: DVec3,
    pad_mm: f64,
) -> Option<f64> {
    let axis = {
        let a = axis.normalize_or_zero();
        if a.length_squared() < 1e-18 {
            DVec3::Z
        } else {
            a
        }
    };
    // Project partner max extent along axis; require at least one solid.
    let mut max_along = tip_ref.dot(axis);
    let mut any = false;
    for s in &geometry.solids {
        if !s.geometry_valid {
            continue;
        }
        any = true;
        // Conservative: max of all 8 corners along axis
        let bb = &s.aabb;
        for &(x, y, z) in &[
            (bb.min.x, bb.min.y, bb.min.z),
            (bb.max.x, bb.min.y, bb.min.z),
            (bb.min.x, bb.max.y, bb.min.z),
            (bb.max.x, bb.max.y, bb.min.z),
            (bb.min.x, bb.min.y, bb.max.z),
            (bb.max.x, bb.min.y, bb.max.z),
            (bb.min.x, bb.max.y, bb.max.z),
            (bb.max.x, bb.max.y, bb.max.z),
        ] {
            max_along = max_along.max(dvec3(x, y, z).dot(axis));
        }
    }
    if !any {
        return None;
    }
    // Vertical assembly: tip above obstacle top clears the stack (holder sits above tip).
    // Pad includes tool geometry uncertainty — not material_side 0.75.
    let _ = assembly;
    Some(max_along + pad_mm.max(1.0))
}

fn tip_at_height(tip: DVec3, axis: DVec3, height_along: f64) -> DVec3 {
    // Place tip so tip·axis == height_along (axis unit).
    let a = axis.normalize_or_zero();
    let cur = tip.dot(a);
    tip + a * (height_along - cur)
}

fn obstacle_for_segment<'a>(
    geometry: &'a CollisionGeometry,
    info: &CollisionSegmentInfo,
) -> Option<&'a CollisionSolid> {
    geometry
        .solids
        .iter()
        .find(|s| s.name == info.partner_name)
        .or_else(|| {
            geometry
                .solids
                .iter()
                .find(|s| s.kind == info.partner && s.geometry_valid)
        })
}

fn lateral_offsets(axis: DVec3, step: f64, n: usize) -> Vec<DVec3> {
    let a = axis.normalize_or_zero();
    let side = if a.x.abs() < 0.9 {
        a.cross(DVec3::X).normalize_or_zero()
    } else {
        a.cross(DVec3::Y).normalize_or_zero()
    };
    let up = a.cross(side).normalize_or_zero();
    let mut out = Vec::new();
    for i in 1..=n {
        let d = step * i as f64;
        out.push(side * d);
        out.push(side * -d);
        out.push(up * d);
        out.push(up * -d);
        out.push((side + up).normalize_or_zero() * d);
        out.push((side - up).normalize_or_zero() * d);
    }
    out
}

/// Rapid / air go-around: stop before hit → raise → lateral → descend → continue.
pub fn generate_go_around_candidates(
    req: &PathRepairRequest,
    analysis: &CollisionAnalysis,
) -> Vec<PathRepairCandidate> {
    let Some(info) = analysis.first_collision_segment() else {
        return Vec::new();
    };
    let path = &req.original;
    if path.points.len() < 2 || info.segment_index + 1 >= path.points.len() {
        return Vec::new();
    }
    // Only repair Rapid or plunge-like (Z) as air detours in MVP.
    let end_motion = path.points[info.segment_index + 1].motion;
    let is_air = matches!(end_motion, MotionType::Rapid)
        || matches!(info.motion, crate::cam::collision::MotionContext::Plunge);
    // Feed collisions: allow go-around only as air link replacement (no cut rewrite).
    let allow = is_air
        || matches!(end_motion, MotionType::Feed)
            && matches!(
                info.tool_part,
                crate::cam::collision::AssemblyPart::Shaft
                    | crate::cam::collision::AssemblyPart::Holder
                    | crate::cam::collision::AssemblyPart::ToolBody
                    | crate::cam::collision::AssemblyPart::ToolHolder
            );

    if !allow {
        // Cutting feed tip collision → no MVP candidate (needs strategy replan).
        if matches!(end_motion, MotionType::Feed)
            && matches!(info.tool_part, crate::cam::collision::AssemblyPart::Cutting)
        {
            return Vec::new();
        }
    }

    let Some(clear_h) = derived_clearance_height(
        &req.geometry,
        &req.assembly,
        req.axis,
        path.points[info.segment_index].position,
        req.tolerances.contact_pad_mm().max(2.0),
    ) else {
        return Vec::new();
    };
    if clear_h.is_nan()
        || (clear_h - path.points[info.segment_index].position.dot(req.axis)).abs()
            > req.budget.max_detour_height_mm
    {
        // Height jump too large vs budget
        if (clear_h - path.points[info.segment_index].position.dot(req.axis)).abs()
            > req.budget.max_detour_height_mm
        {
            return Vec::new();
        }
    }

    let p0 = path.points[info.segment_index].position;
    let p1 = path.points[info.segment_index + 1].position;
    let axis = req.axis;
    let raise0 = tip_at_height(p0, axis, clear_h.max(p0.dot(axis) + 2.0));
    let raise1 = tip_at_height(p1, axis, clear_h.max(p1.dot(axis) + 2.0));

    let obst = obstacle_for_segment(&req.geometry, info);
    let step = obst
        .map(|o| {
            let dx = (o.aabb.max.x - o.aabb.min.x).max(o.aabb.max.y - o.aabb.min.y);
            (dx * 0.5 + req.assembly.flute_radius_mm + 2.0).max(5.0)
        })
        .unwrap_or(req.assembly.diameter_mm.max(10.0));

    let mut cands = Vec::new();
    let offsets = lateral_offsets(axis, step, req.budget.max_lateral_offsets.min(3));
    let orig_len = path_length(path);

    for (oi, off) in offsets.into_iter().enumerate() {
        if cands.len() >= req.budget.max_candidates {
            break;
        }
        let mid0 = raise0 + off;
        let mid1 = raise1 + off;
        // Build: ... prefix | p0 --Rapid--> raise0 --Rapid--> mid0 --Rapid--> mid1 --Rapid--> raise1 --Rapid--> p1 | suffix
        let mut pts: Vec<ToolpathPoint> = Vec::new();
        for i in 0..=info.segment_index {
            pts.push(path.points[i].clone());
        }
        let template = &path.points[info.segment_index];
        pts.push(clone_point(template, raise0, MotionType::Rapid));
        pts.push(clone_point(template, mid0, MotionType::Rapid));
        pts.push(clone_point(template, mid1, MotionType::Rapid));
        pts.push(clone_point(template, raise1, MotionType::Rapid));
        // Resume original end of colliding segment with original motion type.
        pts.push(clone_point(
            &path.points[info.segment_index + 1],
            p1,
            end_motion,
        ));
        for i in (info.segment_index + 2)..path.points.len() {
            pts.push(path.points[i].clone());
        }
        let new_path = Toolpath::new(
            ToolpathId(path.id.0.wrapping_add(1000 + oi as u64)),
            format!("{}·repair", path.name),
            pts,
        );
        let new_len = path_length(&new_path);
        cands.push(PathRepairCandidate {
            strategy: if matches!(end_motion, MotionType::Rapid) {
                RepairStrategy::SafeRetractGoAround
            } else {
                RepairStrategy::LocalLinkCorrection
            },
            path: new_path,
            score: CandidateScore {
                extra_length_mm: (new_len - orig_len).max(0.0),
                extra_retracts: 1,
                changed_segments: 1,
            },
            notes: vec![t!(
                "repair.go_around_note",
                offset = oi,
                clear_h = format!("{clear_h:.3}"),
                partner = info.partner_name
            )],
            replaced_original_segments: vec![info.segment_index],
        });
    }
    cands
}

/// Split at collision: prefix (validated) + air bridge + suffix from after collision.
pub fn generate_split_candidates(
    req: &PathRepairRequest,
    analysis: &CollisionAnalysis,
) -> Vec<PathRepairCandidate> {
    let Some(info) = analysis.first_collision_segment() else {
        return Vec::new();
    };
    let path = &req.original;
    if info.segment_index == 0 || info.segment_index + 1 >= path.points.len() {
        return Vec::new();
    }
    // Only when strategy is Pocket (or Unknown) and we have clearance height.
    if !matches!(
        req.strategy,
        super::request::RepairStrategyKind::Pocket | super::request::RepairStrategyKind::Unknown
    ) {
        return Vec::new();
    }
    let Some(clear_h) = derived_clearance_height(
        &req.geometry,
        &req.assembly,
        req.axis,
        path.points[info.segment_index].position,
        req.tolerances.contact_pad_mm().max(2.0),
    ) else {
        return Vec::new();
    };

    let axis = req.axis;
    let p_before = path.points[info.segment_index].position;
    let p_after = path.points[info.segment_index + 1].position;
    let raise_a = tip_at_height(p_before, axis, clear_h.max(p_before.dot(axis) + 2.0));
    let raise_b = tip_at_height(p_after, axis, clear_h.max(p_after.dot(axis) + 2.0));

    let mut pts: Vec<ToolpathPoint> = Vec::new();
    for i in 0..=info.segment_index {
        pts.push(path.points[i].clone());
    }
    let t = &path.points[info.segment_index];
    pts.push(clone_point(t, raise_a, MotionType::Rapid));
    pts.push(clone_point(t, raise_b, MotionType::Rapid));
    pts.push(clone_point(
        &path.points[info.segment_index + 1],
        p_after,
        MotionType::Rapid,
    ));
    for i in (info.segment_index + 2)..path.points.len() {
        pts.push(path.points[i].clone());
    }
    let orig_len = path_length(path);
    let new_path = Toolpath::new(
        ToolpathId(path.id.0.wrapping_add(2000)),
        format!("{}·split", path.name),
        pts,
    );
    let new_len = path_length(&new_path);
    vec![PathRepairCandidate {
        strategy: RepairStrategy::PocketRegionSplit,
        path: new_path,
        score: CandidateScore {
            extra_length_mm: (new_len - orig_len).max(0.0),
            extra_retracts: 1,
            changed_segments: 1,
        },
        notes: vec![t!("repair.split_note", seg = info.segment_index, clear_h = format!("{clear_h:.3}"))],
        replaced_original_segments: vec![info.segment_index],
    }]
}

/// Alternative approach: raise at start of colliding segment, lateral, descend to end.
pub fn generate_alternative_approach(
    req: &PathRepairRequest,
    analysis: &CollisionAnalysis,
) -> Vec<PathRepairCandidate> {
    let Some(info) = analysis.first_collision_segment() else {
        return Vec::new();
    };
    if !matches!(
        info.motion,
        crate::cam::collision::MotionContext::Plunge | crate::cam::collision::MotionContext::Rapid
    ) {
        return Vec::new();
    }
    // Reuse go-around with AlternativeApproach label for plunge-like.
    let mut cands = generate_go_around_candidates(req, analysis);
    for c in &mut cands {
        c.strategy = RepairStrategy::AlternativeApproach;
        c.notes.push(t!("repair.alt_approach_note").into());
    }
    cands
}

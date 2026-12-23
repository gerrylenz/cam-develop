//! Phase 14.28 — continuous / adaptive collision along a linear tip motion.
//!
//! Guarantee: sampling step ≤ `max_step_mm` derived from tool diameter and
//! geometric tolerance. Additionally, tip vs expanded AABB uses an exact
//! segment–AABB test so mid-path collisions between clear endpoints are caught
//! even when both ends are free.
//!
//! If the subdivision budget is exhausted before the step bound is met, the
//! segment is reported as Uncertain (fail-closed).

use crate::geometry::bounding_box::Aabb;
use glam::DVec3;

use super::assembly::ToolAssembly;
use super::geometry::{CollisionGeometry, CollisionSolid};
use super::result::CollisionHitDetail;
use super::types::{
    AssemblyPart, CollisionPartnerKind, CollisionTolerances, CollisionVerdict, MotionContext,
    ToolPose3d,
};

const MAX_SUBDIVISIONS: usize = 4096;

#[derive(Debug, Clone)]
pub struct SegmentCheckOutcome {
    pub verdict: CollisionVerdict,
    pub hit: Option<CollisionHitDetail>,
    pub samples: usize,
    pub subdivisions: usize,
}

/// Exact tip-point segment vs AABB expanded by `radius` (Minkowski sum in all axes).
/// Returns first hit parameter t ∈ [0,1] when the segment intersects the expanded box.
pub fn tip_segment_hits_expanded_aabb(
    p0: DVec3,
    p1: DVec3,
    bb: &Aabb,
    radius: f64,
) -> Option<(f64, DVec3)> {
    let r = radius.max(0.0);
    let expanded = Aabb {
        min: DVec3::new(bb.min.x - r, bb.min.y - r, bb.min.z - r),
        max: DVec3::new(bb.max.x + r, bb.max.y + r, bb.max.z + r),
    };
    segment_aabb_first_hit(p0, p1, &expanded)
}

/// Tip path vs a solid for the cutting part of a tool standing on its tip:
/// the cutter reaches `radius` sideways and upwards from the tip, but not
/// below it — so with the tool axis +Z the solid's top grows only by `pad`
/// (a tip 2 mm above the table is no collision for a Ø12 cutter). Other
/// axes: grown by `radius` on every side (conservative, as before).
/// [`tip_segment_hits_cutter`] against a solid: its displayed body when it
/// has one (the tip's disc of `radius`, `pad` high, every half millimetre of
/// the way), else its box.
fn solid_tip_path_hit(
    solid: &crate::cam::collision::CollisionSolid,
    p0: DVec3,
    p1: DVec3,
    radius: f64,
    pad: f64,
    axis: DVec3,
) -> Option<(f64, DVec3)> {
    let Some(body) = &solid.body else {
        return tip_segment_hits_cutter(p0, p1, &solid.aabb, radius, pad, axis);
    };
    // Samples at most SAMPLE_MM apart; the cylinder grows by half the step
    // on every side, so the tip between two samples is covered too.
    let n = (((p1 - p0).length() / crate::cam::collision::fixture_body::SAMPLE_MM).ceil() as usize).max(1);
    let half = 0.5 * (p1 - p0).length() / n as f64;
    (0..=n).map(|i| i as f64 / n as f64).find_map(|t| {
        let p = p0 + (p1 - p0) * t;
        body.cylinder_contact(p - axis * (pad + half), axis, 2.0 * (pad + half), radius + half).map(|_| (t, p))
    })
}

pub fn tip_segment_hits_cutter(
    p0: DVec3,
    p1: DVec3,
    bb: &Aabb,
    radius: f64,
    pad: f64,
    axis: DVec3,
) -> Option<(f64, DVec3)> {
    let r = radius.max(0.0);
    if axis.normalize_or_zero().z < 0.9999 {
        return tip_segment_hits_expanded_aabb(p0, p1, bb, r);
    }
    let expanded = Aabb {
        min: DVec3::new(bb.min.x - r, bb.min.y - r, bb.min.z - r),
        max: DVec3::new(bb.max.x + r, bb.max.y + r, bb.max.z + pad.max(0.0)),
    };
    segment_aabb_first_hit(p0, p1, &expanded)
}

/// Liang–Barsky style segment–AABB intersection; first hit along [0,1].
pub fn segment_aabb_first_hit(p0: DVec3, p1: DVec3, bb: &Aabb) -> Option<(f64, DVec3)> {
    let d = p1 - p0;
    let mut t0 = 0.0_f64;
    let mut t1 = 1.0_f64;
    for i in 0..3 {
        let p = [-d[i], d[i]];
        let q = [p0[i] - bb.min[i], bb.max[i] - p0[i]];
        for k in 0..2 {
            if p[k].abs() < 1e-18 {
                if q[k] < 0.0 {
                    return None;
                }
            } else {
                let t = q[k] / p[k];
                if p[k] < 0.0 {
                    if t > t1 {
                        return None;
                    }
                    if t > t0 {
                        t0 = t;
                    }
                } else {
                    if t < t0 {
                        return None;
                    }
                    if t < t1 {
                        t1 = t;
                    }
                }
            }
        }
    }
    if t0 <= t1 {
        let t = t0.clamp(0.0, 1.0);
        Some((t, p0 + d * t))
    } else {
        None
    }
}

fn classify_cutting_vs_collision(
    solid: &CollisionSolid,
    motion: MotionContext,
    allow_cut: bool,
) -> CollisionVerdict {
    if !solid.geometry_valid || matches!(solid.kind, CollisionPartnerKind::UncertainGeometry) {
        return CollisionVerdict::Uncertain;
    }
    let material_like = matches!(
        solid.kind,
        CollisionPartnerKind::Stock
            | CollisionPartnerKind::Workpiece
            | CollisionPartnerKind::RestMaterial
    );
    if material_like && allow_cut && motion.allows_cutting_engagement() {
        CollisionVerdict::AllowedCut
    } else {
        CollisionVerdict::Collision
    }
}

fn hit_detail(
    verdict: CollisionVerdict,
    solid: &CollisionSolid,
    part: AssemblyPart,
    pos: DVec3,
    pose: ToolPose3d,
    seg_i: Option<usize>,
    reason: impl Into<String>,
) -> CollisionHitDetail {
    CollisionHitDetail {
        verdict,
        partner: solid.kind,
        partner_name: solid.name.clone(),
        tool_part: part,
        position_mm: Some(pos),
        pose: Some(pose),
        segment_index: seg_i,
        min_distance_mm: Some(0.0),
        reason: reason.into(),
    }
}

/// Check flute / body / shaft / holder at a single pose against all solids.
pub fn check_pose_assembly(
    assembly: &ToolAssembly,
    geometry: &CollisionGeometry,
    pose: ToolPose3d,
    motion: MotionContext,
    allow_cut: bool,
    tol: CollisionTolerances,
    seg_i: Option<usize>,
) -> SegmentCheckOutcome {
    let pad = tol.contact_pad_mm();
    let samples = 1usize;
    let mut allowed: Option<CollisionHitDetail> = None;
    let holder = assembly.holder_cylinders();

    for solid in &geometry.solids {
        // Cutting flute cylinder
        let flute_hit = solid.cylinder_hits(pose.tip_mm, pose.axis, assembly.flute_length_mm, assembly.flute_radius_mm + pad);
        if flute_hit {
            let v = classify_cutting_vs_collision(solid, motion, allow_cut);
            // Non-cutting partners (fixture/table/boss) always Collision even for flute.
            let v = if matches!(
                solid.kind,
                CollisionPartnerKind::Fixture
                    | CollisionPartnerKind::MachineTable
                    | CollisionPartnerKind::Boss
                    | CollisionPartnerKind::MaterialIsland
            ) {
                CollisionVerdict::Collision
            } else {
                v
            };
            if v.is_rejecting() {
                return SegmentCheckOutcome {
                    verdict: v,
                    hit: Some(hit_detail(
                        v,
                        solid,
                        AssemblyPart::Cutting,
                        pose.tip_mm,
                        pose,
                        seg_i,
                        t!(
                            "collision.cutting_hit",
                            verdict = v.label_de(),
                            name = solid.name,
                            kind = solid.kind.label_de()
                        ),
                    )),
                    samples,
                    subdivisions: 0,
                };
            }
            if matches!(v, CollisionVerdict::AllowedCut) && allowed.is_none() {
                allowed = Some(hit_detail(
                    CollisionVerdict::AllowedCut,
                    solid,
                    AssemblyPart::Cutting,
                    pose.tip_mm,
                    pose,
                    seg_i,
                    t!("collision.allowed_cut_hit", name = solid.name, kind = solid.kind.label_de()),
                ));
            }
        }

        // Tool body (neck)
        if let (Some(br), Some(bl)) = (assembly.body_radius_mm, assembly.body_length_mm) {
            if bl > 1e-9 && br > 1e-9 {
                let origin = pose.tip_mm + pose.axis * assembly.flute_length_mm;
                if solid.cylinder_hits(origin, pose.axis, bl, br + pad) {
                    return SegmentCheckOutcome {
                        verdict: CollisionVerdict::Collision,
                        hit: Some(hit_detail(
                            CollisionVerdict::Collision,
                            solid,
                            AssemblyPart::ToolBody,
                            origin,
                            pose,
                            seg_i,
                            t!("collision.body_hit", name = solid.name, kind = solid.kind.label_de()),
                        )),
                        samples,
                        subdivisions: 0,
                    };
                }
            }
        }

        // Shaft
        if let (Some(sr), Some(sl)) = (assembly.shaft_radius_mm, assembly.shaft_length_mm) {
            if sl > 1e-9 && sr > 1e-9 {
                let z0 = assembly.flute_length_mm + assembly.body_length_mm.unwrap_or(0.0);
                let origin = pose.tip_mm + pose.axis * z0;
                if solid.cylinder_hits(origin, pose.axis, sl, sr + pad) {
                    return SegmentCheckOutcome {
                        verdict: CollisionVerdict::Collision,
                        hit: Some(hit_detail(
                            CollisionVerdict::Collision,
                            solid,
                            AssemblyPart::Shaft,
                            origin,
                            pose,
                            seg_i,
                            t!("collision.shaft_hit", name = solid.name, kind = solid.kind.label_de()),
                        )),
                        samples,
                        subdivisions: 0,
                    };
                }
            }
        }

        // Holder, step by step: a wide housing high up does not count at the nut.
        if assembly.holder_geometry_known {
            for h in &holder {
                let origin = pose.tip_mm + pose.axis * h.z0;
                if solid.cylinder_hits(origin, pose.axis, h.length, h.radius + pad) {
                    return SegmentCheckOutcome {
                        verdict: CollisionVerdict::Collision,
                        hit: Some(hit_detail(
                            CollisionVerdict::Collision,
                            solid,
                            AssemblyPart::Holder,
                            origin,
                            pose,
                            seg_i,
                            t!("collision.holder_hit", name = solid.name, kind = solid.kind.label_de()),
                        )),
                        samples,
                        subdivisions: 0,
                    };
                }
            }
        }
    }

    // Exact tip vs fixture/table/boss (point + flute radius) — catches edge cases
    for solid in &geometry.solids {
        if matches!(
            solid.kind,
            CollisionPartnerKind::Fixture
                | CollisionPartnerKind::MachineTable
                | CollisionPartnerKind::Boss
                | CollisionPartnerKind::MaterialIsland
        ) {
            if solid_tip_path_hit(
                solid,
                pose.tip_mm,
                pose.tip_mm,
                assembly.flute_radius_mm + pad,
                pad,
                pose.axis,
            )
            .is_some()
            {
                return SegmentCheckOutcome {
                    verdict: CollisionVerdict::Collision,
                    hit: Some(hit_detail(
                        CollisionVerdict::Collision,
                        solid,
                        AssemblyPart::Cutting,
                        pose.tip_mm,
                        pose,
                        seg_i,
                        t!("collision.tip_hit", name = solid.name, kind = solid.kind.label_de()),
                    )),
                    samples,
                    subdivisions: 0,
                };
            }
        }
    }

    if let Some(hit) = allowed {
        return SegmentCheckOutcome {
            verdict: CollisionVerdict::AllowedCut,
            hit: Some(hit),
            samples,
            subdivisions: 0,
        };
    }
    SegmentCheckOutcome {
        verdict: CollisionVerdict::Clear,
        hit: None,
        samples,
        subdivisions: 0,
    }
}

/// Continuous check along tip motion `start` → `end` (linear).
pub fn check_segment_continuous(
    assembly: &ToolAssembly,
    geometry: &CollisionGeometry,
    start: ToolPose3d,
    end: ToolPose3d,
    motion: MotionContext,
    allow_cut: bool,
    tol: CollisionTolerances,
    seg_i: Option<usize>,
) -> SegmentCheckOutcome {
    // Orientation change: refuse Clear unless axes match.
    if (start.axis - end.axis).length() > 1e-6 {
        return SegmentCheckOutcome {
            verdict: CollisionVerdict::Uncertain,
            hit: Some(CollisionHitDetail {
                verdict: CollisionVerdict::Uncertain,
                partner: CollisionPartnerKind::Unknown,
                partner_name: t!("collision.partner_orientation").into(),
                tool_part: AssemblyPart::Unknown,
                position_mm: Some(start.tip_mm),
                pose: Some(start),
                segment_index: seg_i,
                min_distance_mm: None,
                reason: t!("collision.axis_change").into(),
            }),
            samples: 0,
            subdivisions: 0,
        };
    }

    let max_step = assembly.max_step_mm(tol.contact_pad_mm());
    let travel = (end.tip_mm - start.tip_mm).length();
    let pad = tol.contact_pad_mm();

    // Exact tip-path vs non-cutting solids (mid-path guarantee).
    for solid in &geometry.solids {
        if !matches!(
            solid.kind,
            CollisionPartnerKind::Fixture
                | CollisionPartnerKind::MachineTable
                | CollisionPartnerKind::Boss
                | CollisionPartnerKind::MaterialIsland
        ) {
            continue;
        }
        if let Some((t, pos)) = solid_tip_path_hit(
            solid,
            start.tip_mm,
            end.tip_mm,
            assembly.flute_radius_mm + pad,
            pad,
            start.axis,
        ) {
            let pose = ToolPose3d::new(pos, start.axis);
            return SegmentCheckOutcome {
                verdict: CollisionVerdict::Collision,
                hit: Some(hit_detail(
                    CollisionVerdict::Collision,
                    solid,
                    AssemblyPart::Cutting,
                    pos,
                    pose,
                    seg_i,
                    t!(
                        "collision.tip_hit_motion",
                        t = format!("{t:.3}"),
                        name = solid.name,
                        kind = solid.kind.label_de()
                    ),
                )),
                samples: 2,
                subdivisions: 1,
            };
        }
    }

    // Adaptive pose sampling for shaft/holder (and material AllowedCut/Collision).
    let n = if travel <= 1e-12 {
        1usize
    } else {
        ((travel / max_step).ceil() as usize).clamp(2, MAX_SUBDIVISIONS)
    };
    if travel > 1e-12
        && n >= MAX_SUBDIVISIONS
        && travel / (MAX_SUBDIVISIONS as f64) > max_step + 1e-9
    {
        return SegmentCheckOutcome {
            verdict: CollisionVerdict::Uncertain,
            hit: Some(CollisionHitDetail {
                verdict: CollisionVerdict::Uncertain,
                partner: CollisionPartnerKind::Unknown,
                partner_name: t!("collision.partner_segmentation").into(),
                tool_part: AssemblyPart::Unknown,
                position_mm: Some(start.tip_mm),
                pose: Some(start),
                segment_index: seg_i,
                min_distance_mm: None,
                reason: t!(
                    "collision.segment_too_long",
                    len = format!("{travel:.3}"),
                    max = format!("{max_step:.3}")
                ),
            }),
            samples: 0,
            subdivisions: 0,
        };
    }

    let mut samples = 0usize;
    let mut allowed: Option<CollisionHitDetail> = None;
    for i in 0..n {
        let t = if n <= 1 {
            0.0
        } else {
            i as f64 / (n - 1) as f64
        };
        let tip = start.tip_mm.lerp(end.tip_mm, t);
        let pose = ToolPose3d::new(tip, start.axis);
        let out = check_pose_assembly(assembly, geometry, pose, motion, allow_cut, tol, seg_i);
        samples += out.samples;
        match out.verdict {
            CollisionVerdict::Clear => {}
            CollisionVerdict::AllowedCut => {
                if allowed.is_none() {
                    allowed = out.hit;
                }
            }
            other if other.is_rejecting() => {
                return SegmentCheckOutcome {
                    verdict: other,
                    hit: out.hit,
                    samples,
                    subdivisions: n.saturating_sub(1),
                };
            }
            _ => {}
        }
    }

    if let Some(hit) = allowed {
        return SegmentCheckOutcome {
            verdict: CollisionVerdict::AllowedCut,
            hit: Some(hit),
            samples,
            subdivisions: n.saturating_sub(1),
        };
    }

    SegmentCheckOutcome {
        verdict: CollisionVerdict::Clear,
        hit: None,
        samples,
        subdivisions: n.saturating_sub(1),
    }
}

#[cfg(test)]
mod cutter_tip_tests {
    use super::*;
    use glam::dvec3;

    #[test]
    fn cutter_does_not_reach_below_its_tip() {
        let table = Aabb { min: dvec3(-300.0, -300.0, -22.0), max: dvec3(300.0, 300.0, -2.0) };
        let (r, pad, z) = (6.0, 0.05, DVec3::Z);
        // Feed 2 mm above the table: a Ø12 cutter does not touch it.
        let above = tip_segment_hits_cutter(dvec3(-6.0, 0.0, 0.0), dvec3(-6.0, 20.0, 0.0), &table, r, pad, z);
        assert!(above.is_none(), "{above:?}");
        // Into the table: hit.
        assert!(tip_segment_hits_cutter(dvec3(0.0, 0.0, 0.0), dvec3(0.0, 0.0, -3.0), &table, r, pad, z).is_some());
        // Beside a jaw (sideways the cutter reaches its radius): hit.
        let jaw = Aabb { min: dvec3(10.0, -5.0, -2.0), max: dvec3(20.0, 5.0, 20.0) };
        assert!(tip_segment_hits_cutter(dvec3(5.0, 0.0, 5.0), dvec3(5.0, 0.0, 4.0), &jaw, r, pad, z).is_some());
        // Tilted axis: conservative as before.
        let tilted = dvec3(0.0, 0.6, 0.8);
        assert!(tip_segment_hits_cutter(dvec3(-6.0, 0.0, 0.0), dvec3(-6.0, 20.0, 0.0), &table, r, pad, tilted).is_some());
    }
}

#[cfg(test)]
mod stepped_holder_tests {
    use super::*;
    use crate::cam::tool::{CuttingToolSpec, HolderSegment, ToolMount};
    use glam::dvec3;

    /// 2026-12-10: ER20 nut Ø35 from 19 mm, spindle housing Ø80 from 55 mm
    /// above the tip. Each step counts at its own height: a jaw beside the
    /// nut is clear, a jaw in reach of the nut or of the housing is not.
    #[test]
    fn each_holder_step_counts_at_its_height() {
        let seg = |height: f64, d: f64| HolderSegment { height, lower_diameter: d, upper_diameter: d };
        let mut t = CuttingToolSpec::end_mill(crate::scene::object_id::ToolId(1), "t", 5.0);
        t.flute_length = 12.0;
        t.overall_length = 50.0;
        t.mount = Some(ToolMount { holder: "ER20".into(), stickout: 20.0, shank_diameter: 5.0, segments: vec![seg(19.5, 35.0), seg(15.5, 35.0), seg(200.0, 80.0)] });
        let a = ToolAssembly::from_tool(&t);
        assert!(a.holder_geometry_known);
        // Nut (its two steps have the same Ø) and housing.
        let holder: Vec<_> = a.segments.iter().filter(|s| s.z0_mm > 18.0).map(|s| (s.z0_mm, s.z1_mm, s.radius_mm)).collect();
        assert_eq!(holder, [(19.0, 55.0, 18.0), (55.0, 255.0, 40.5)]);
        let hit = |x: f64, top: f64| {
            let jaw = Aabb { min: dvec3(x, -10.0, -5.0), max: dvec3(x + 30.0, 10.0, top) };
            let out = check_segment_continuous(
                &a,
                &CollisionGeometry::new().with_fixture("jaw", jaw),
                ToolPose3d::new(DVec3::ZERO, DVec3::Z),
                ToolPose3d::new(dvec3(0.0, 5.0, 0.0), DVec3::Z),
                MotionContext::Feed,
                true,
                CollisionTolerances::default(),
                None,
            );
            out.verdict.is_rejecting().then(|| out.hit.unwrap().tool_part)
        };
        assert_eq!(hit(25.0, 50.0), None, "beside the nut, below the housing");
        assert_eq!(hit(15.0, 50.0), Some(AssemblyPart::Holder), "in the nut");
        assert_eq!(hit(25.0, 60.0), Some(AssemblyPart::Holder), "up into the housing");
    }
}

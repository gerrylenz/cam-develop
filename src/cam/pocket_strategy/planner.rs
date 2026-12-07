//! Phase 14.32.2 — Sub-Jobs without aspect-forced generator dispatch.

use crate::cam::toolpath::{Toolpath, ToolpathPoint};
use crate::cam::toolpath_job::ToolpathJobSpec;
use crate::geometry::bounding_box::Aabb;
use crate::scene::object_id::ToolpathId;
use glam::DVec3;

use super::classifier::{MachiningSubRegion, RegionSituation};
use super::clearance::AccessClass;
use super::region::PocketRegion;

#[cfg(test)]
/// Diagnostic only — not selection or generator authority (14.32.2).
pub const ASPECT_SPIRAL_MAX: f64 = 1.15;
#[cfg(test)]
pub const CLEARANCE_MARGIN_MM: f64 = 0.75;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RegionPlanKind {
    Zigzag,
    Spiral,
    Skip,
    Uncertain,
}

#[derive(Debug, Clone)]
pub struct RegionPlan {
    pub region_id: u64,
    pub kind: RegionPlanKind,
    pub reason: String,
}

pub fn plan_region_from_access(sub: &MachiningSubRegion, access: AccessClass) -> RegionPlan {
    match sub.situation {
        RegionSituation::AlreadyCleared => RegionPlan {
            region_id: sub.id,
            kind: RegionPlanKind::Skip,
            reason: "AlreadyCleared".into(),
        },
        RegionSituation::UncertainGeometry => RegionPlan {
            region_id: sub.id,
            kind: RegionPlanKind::Uncertain,
            reason: t!("pocket.planner.uncertain_geometry").into(),
        },
        _ => match access {
            AccessClass::Uncertain => RegionPlan {
                region_id: sub.id,
                kind: RegionPlanKind::Uncertain,
                reason: "Clearance Uncertain".into(),
            },
            AccessClass::Inaccessible => RegionPlan {
                region_id: sub.id,
                kind: RegionPlanKind::Uncertain,
                reason: format!("Inaccessible free_width={:.2}", sub.min_clearance_mm),
            },
            AccessClass::Restricted | AccessClass::Accessible => RegionPlan {
                region_id: sub.id,
                kind: RegionPlanKind::Zigzag,
                reason: t!("pocket.planner.independent", access = access.label_de()),
            },
        },
    }
}

#[cfg(test)]
pub fn plan_region(
    sub: &MachiningSubRegion,
    _pocket: &PocketRegion,
    tool_diameter_mm: f64,
) -> RegionPlan {
    let access = if sub.situation == RegionSituation::AlreadyCleared {
        AccessClass::Accessible
    } else if sub.situation == RegionSituation::UncertainGeometry {
        AccessClass::Uncertain
    } else if sub.min_clearance_mm + 1e-9 < tool_diameter_mm {
        AccessClass::Inaccessible
    } else if sub.min_clearance_mm + 1e-9
        < super::clearance::required_free_width_mm(tool_diameter_mm)
    {
        AccessClass::Restricted
    } else {
        AccessClass::Accessible
    };
    let mut p = plan_region_from_access(sub, access);
    if p.kind == RegionPlanKind::Uncertain && access == AccessClass::Inaccessible {
        p.reason = format!(
            "Inaccessible free={:.2} < Ø{:.2}",
            sub.min_clearance_mm, tool_diameter_mm
        );
    }
    p
}

fn rect_poly(bb: &Aabb, z: f64) -> Vec<DVec3> {
    vec![
        DVec3::new(bb.min.x, bb.min.y, z),
        DVec3::new(bb.max.x, bb.min.y, z),
        DVec3::new(bb.max.x, bb.max.y, z),
        DVec3::new(bb.min.x, bb.max.y, z),
        DVec3::new(bb.min.x, bb.min.y, z),
    ]
}

/// Sub-Job geometry for a cluster — **no** aspect-ratio forcing (14.32.2).
///
/// Phase 14.36.1: the sub-job keeps the **real pocket outline**, clipped to
/// the cluster bounds. It used to replace the outline by the cluster's
/// rectangle (coarse stock cells): round / L-shaped pockets got a rectangular
/// region whose corners lie in part material (a Ø32 round pocket was cut
/// 2.8 mm into its wall), and rectangular pockets lost a wall band of up to
/// one stock cell. Without an outer wire the rectangle remains the fallback.
pub fn subjob_for_region(
    base: &ToolpathJobSpec,
    pocket: &PocketRegion,
    sub: &MachiningSubRegion,
) -> ToolpathJobSpec {
    let min_x = pocket.broadphase_aabb.min.x.max(sub.bounds.min.x);
    let max_x = pocket.broadphase_aabb.max.x.min(sub.bounds.max.x);
    let min_y = pocket.broadphase_aabb.min.y.max(sub.bounds.min.y);
    let max_y = pocket.broadphase_aabb.max.y.min(sub.bounds.max.y);
    let z = pocket.broadphase_aabb.max.z;
    let mut job = base.clone();
    // Taschenfräsen: a cluster only clears (to the allowances); the wall
    // passes run once for the whole pocket after the merge (its clipped
    // outline is no wall).
    if job.rough_finish == crate::cam::operations::RoughFinish::Single {
        job.rough_finish = crate::cam::operations::RoughFinish::Rough;
    }
    let outline = if base.feature.boundary_polyline.len() >= 3 {
        clip_ring_to_rect(&base.feature.boundary_polyline, min_x, max_x, min_y, max_y)
    } else {
        Vec::new()
    };
    let poly = if outline.len() >= 3 {
        outline
    } else {
        let bb = Aabb {
            min: DVec3::new(min_x, min_y, pocket.broadphase_aabb.min.z),
            max: DVec3::new(max_x.max(min_x + 1e-3), max_y.max(min_y + 1e-3), z),
        };
        rect_poly(&bb, z)
    };
    let (mut lo, mut hi) = (poly[0], poly[0]);
    for p in &poly {
        lo = lo.min(*p);
        hi = hi.max(*p);
    }
    let bounds = Aabb {
        min: DVec3::new(lo.x, lo.y, pocket.broadphase_aabb.min.z),
        max: DVec3::new(hi.x, hi.y, pocket.broadphase_aabb.max.z),
    };
    // True geometric extents — aspect is diagnostic only.
    job.feature.primary = (hi.x - lo.x).max(1e-3);
    job.feature.secondary = (hi.y - lo.y).max(1e-3);
    job.feature.bounds = Some(bounds);
    job.feature.position = DVec3::new((lo.x + hi.x) * 0.5, (lo.y + hi.y) * 0.5, z);
    job.feature.boundary_polyline = poly;
    job
}

/// Sutherland–Hodgman clip of a closed XY ring (constant z) to a rectangle.
/// Returns a closed ring (first point repeated) or empty.
fn clip_ring_to_rect(ring: &[DVec3], x0: f64, x1: f64, y0: f64, y1: f64) -> Vec<DVec3> {
    let mut pts: Vec<DVec3> = ring.to_vec();
    if pts.len() > 1 && (pts[0] - pts[pts.len() - 1]).length() < 1e-9 {
        pts.pop();
    }
    // (axis, bound, keep >=)
    for (axis, bound, keep_ge) in [(0, x0, true), (0, x1, false), (1, y0, true), (1, y1, false)] {
        if pts.len() < 3 {
            return Vec::new();
        }
        let coord = |p: &DVec3| if axis == 0 { p.x } else { p.y };
        let inside = |p: &DVec3| {
            if keep_ge {
                coord(p) >= bound - 1e-9
            } else {
                coord(p) <= bound + 1e-9
            }
        };
        let mut out = Vec::with_capacity(pts.len() + 4);
        let n = pts.len();
        for i in 0..n {
            let cur = pts[i];
            let nxt = pts[(i + 1) % n];
            let (ci, ni) = (inside(&cur), inside(&nxt));
            if ci {
                out.push(cur);
            }
            if ci != ni {
                let (a, b) = (coord(&cur), coord(&nxt));
                let t = (bound - a) / (b - a);
                out.push(cur + (nxt - cur) * t);
            }
        }
        pts = out;
    }
    if pts.len() < 3 {
        return Vec::new();
    }
    let first = pts[0];
    pts.push(first);
    pts
}

pub fn merge_regional_paths(paths: &[Toolpath], id: ToolpathId, name: &str) -> Option<Toolpath> {
    if paths.is_empty() {
        return None;
    }
    // Safe link Z = max Z already present (retract/clearance), never cut-depth diagonal.
    let safe_z = paths
        .iter()
        .flat_map(|p| p.points.iter().map(|pt| pt.position.z))
        .fold(f64::NEG_INFINITY, f64::max);
    let mut points: Vec<ToolpathPoint> = Vec::new();
    for (i, p) in paths.iter().enumerate() {
        if p.points.is_empty() {
            continue;
        }
        if i > 0 {
            if let (Some(last), Some(first)) = (points.last(), p.points.first()) {
                let lx = last.position.x;
                let ly = last.position.y;
                let lz = last.position.z;
                let fx = first.position.x;
                let fy = first.position.y;
                let link_z = if safe_z.is_finite() {
                    safe_z.max(lz).max(first.position.z)
                } else {
                    lz.max(first.position.z)
                };
                // Retract at last XY → rapid at safe Z → approach first XY (no cut-Z shortcut).
                if (lz - link_z).abs() > 1e-6 {
                    let mut up = last.clone();
                    up.position.z = link_z;
                    up.motion = crate::cam::toolpath::MotionType::Rapid;
                    points.push(up);
                }
                if (lx - fx).hypot(ly - fy) > 1e-6 {
                    let mut across = first.clone();
                    across.position.x = fx;
                    across.position.y = fy;
                    across.position.z = link_z;
                    across.motion = crate::cam::toolpath::MotionType::Rapid;
                    points.push(across);
                }
            }
        }
        points.extend(p.points.iter().cloned());
    }
    if points.is_empty() {
        return None;
    }
    let mut tp = Toolpath::new(id, name, points);
    // The regions' generator notes (entry from outside, rest left, …).
    for n in paths.iter().flat_map(|p| p.notes.iter()) {
        if !tp.notes.contains(n) {
            tp.notes.push(n.clone());
        }
    }
    Some(tp)
}

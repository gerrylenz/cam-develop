//! Z-Level finishing on B-Rep plane sections (Phase 14.0).

use super::classify::{SlopeClassification, class_near, zlevel_eligible};
use super::params::ThreeDFinishingParams;
use crate::cad::occt_cyl::brep_plane_section;
use crate::cam::cut_frame::CutFrame;
use glam::DVec3;
use std::path::Path;

/// One Z-Level contour polyline in world coordinates (contact points).
#[derive(Debug, Clone)]
pub struct ZLevelPass {
    pub z_local: f64,
    pub closed: bool,
    pub contact: Vec<DVec3>,
    pub tip: Vec<DVec3>,
}

#[derive(Debug, Clone)]
pub struct ZLevelResult {
    pub passes: Vec<ZLevelPass>,
    pub rejected_empty_levels: usize,
    pub notes: Vec<String>,
}

/// BallNose tip from surface contact: tip = P + R·n̂_tool − R·ŝ
/// with n̂_tool oriented toward the spindle (out of material when possible).
pub fn ball_tip_from_contact(contact: DVec3, normal: DVec3, spindle: DVec3, radius: f64) -> DVec3 {
    cutter_tip_from_contact(contact, normal, spindle, radius, radius)
}

/// Tip of a cutter with radius `radius` and corner radius `corner` touching
/// the surface at `contact` (normal `normal`, oriented out of the material
/// toward the spindle): the corner circle's centre lies `corner` off the
/// contact along the normal, the axis `radius − corner` beyond it along the
/// normal's horizontal part, the tip `corner` below. Ball nose: corner =
/// radius; flat end mill: corner = 0 (its edge touches); on flat ground
/// (normal along the spindle) the tip is the contact.
pub fn cutter_tip_from_contact(contact: DVec3, normal: DVec3, spindle: DVec3, radius: f64, corner: f64) -> DVec3 {
    let s = spindle.normalize_or_zero();
    let mut n = normal.normalize_or_zero();
    if n.length_squared() < 1e-12 {
        n = s;
    }
    // Orient normal toward tool approach (same half-space as spindle) — not
    // on a vertical wall, where the sign of n·s is rounding noise and a flip
    // puts the cutter inside the part.
    if n.dot(s) < -UNDERCUT_COS {
        n = -n;
    }
    let corner = corner.clamp(0.0, radius);
    let centre = contact + n * corner;
    let h = n - s * n.dot(s);
    let axis = if h.length_squared() > 1e-18 { centre + h.normalize() * (radius - corner) } else { centre };
    axis - s * corner
}

fn estimate_normal(classification: &SlopeClassification, p: DVec3, spindle: DVec3) -> DVec3 {
    let mut best_n = spindle;
    let mut best_d2 = f64::INFINITY;
    for s in &classification.samples {
        let d2 = (s.point - p).length_squared();
        if d2 < best_d2 {
            best_d2 = d2;
            best_n = s.normal;
        }
    }
    best_n
}

/// A contact whose outward normal points this far against the spindle
/// (cos, ≈ 6°) lies under an overhang. Less is the noise of tangent faces
/// (a fillet's untrimmed surface continued past the wall it meets); a
/// fillet r 8 then lets the cutter stand at most 0.04 mm into the wall above.
const UNDERCUT_COS: f64 = 0.1;

fn polyline_closed(pts: &[DVec3], tol: f64) -> bool {
    pts.len() >= 3 && (pts[0] - pts[pts.len() - 1]).length() <= tol
}

fn filter_and_resample(
    pts: &[DVec3],
    classification: &SlopeClassification,
    chord: f64,
    max_seg: f64,
    near_r: f64,
) -> Vec<DVec3> {
    if pts.len() < 2 {
        return Vec::new();
    }
    let mut kept = Vec::new();
    for p in pts {
        let c = class_near(classification, *p, near_r);
        if zlevel_eligible(c) {
            kept.push(*p);
        } else if !kept.is_empty() {
            // Break at ineligible gaps — do not bridge.
            break;
        }
    }
    if kept.len() < 2 {
        return Vec::new();
    }
    // Chord / max-segment densify
    let mut out = vec![kept[0]];
    for w in kept.windows(2) {
        let a = w[0];
        let b = w[1];
        let len = (b - a).length();
        let n = ((len / max_seg.max(chord)).ceil() as usize).max(1);
        for i in 1..=n {
            let t = i as f64 / n as f64;
            out.push(a + (b - a) * t);
        }
    }
    out
}

/// Generate Z-Level passes for steep/transition regions.
pub fn generate_zlevel(
    brep: &Path,
    frame: &CutFrame,
    classification: &SlopeClassification,
    params: &ThreeDFinishingParams,
    tool_radius: f64,
    z_min_local: f64,
    z_max_local: f64,
) -> ZLevelResult {
    generate_zlevel_in(brep, frame, classification, params, tool_radius, z_min_local, z_max_local, None)
}

/// [`generate_zlevel`] on a region only (free-form feature, accepted
/// 2026-12-08): each section is cut to the region (with `overlap`) before
/// its points are refined — the refinement is the expensive part.
pub fn generate_zlevel_in(
    brep: &Path,
    frame: &CutFrame,
    classification: &SlopeClassification,
    params: &ThreeDFinishingParams,
    tool_radius: f64,
    z_min_local: f64,
    z_max_local: f64,
    region: Option<(&super::region::RegionFilter, f64)>,
) -> ZLevelResult {
    let mut notes = Vec::new();
    let mut passes = Vec::new();
    let spindle = frame.z;
    let step = params.z_step_mm.max(0.05);
    let chord = params.chord_tol_mm.max(1e-4);
    let near_r = (tool_radius * 2.0)
        .max(params.transition_overlap_mm * 2.0)
        .max(1.0);

    if z_max_local < z_min_local + 1e-9 {
        notes.push(t!("finish3d.zlevel.empty_z").into());
        return ZLevelResult {
            passes,
            rejected_empty_levels: 0,
            notes,
        };
    }

    // Sections of every level first, then one exact refinement for all
    // their points: each refinement call loads the B-Rep again.
    let mut levels: Vec<f64> = Vec::new();
    let mut pieces_all: Vec<(usize, Vec<DVec3>)> = Vec::new();
    let mut z = z_max_local;
    loop {
        let origin = frame.world(DVec3::new(0.0, 0.0, z));
        let level = levels.len();
        levels.push(z);
        match brep_plane_section(brep, origin, spindle, chord) {
            Ok(polys) => {
                for poly in polys {
                    let contact = filter_and_resample(
                        &poly.points,
                        classification,
                        chord,
                        params.max_segment_mm,
                        near_r,
                    );
                    let pieces: Vec<Vec<DVec3>> = match region {
                        None => vec![contact],
                        Some((r, overlap)) => {
                            let closed = polyline_closed(&contact, chord * 2.0);
                            r.split(&contact, &contact, closed, overlap).into_iter().map(|(c, _, _)| c).collect()
                        }
                    };
                    pieces_all.extend(pieces.into_iter().filter(|c| c.len() >= 2).map(|c| (level, c)));
                }
            }
            Err(e) => {
                notes.push(format!("Z-Level z={z:.3}: Section {e:?}"));
            }
        }
        if z <= z_min_local + 1e-9 {
            break;
        }
        z = (z - step).max(z_min_local);
    }

    // Exact surface point and normal nearest each contact: the section's
    // points between its vertices lie on chords (inside a convex wall); the
    // classification sample nearest to it only orients the normal. Bull nose
    // and flat end mill shift their axis along the normal's horizontal part —
    // a coarse normal would shift it sideways.
    let seeds: Vec<DVec3> = pieces_all.iter().flat_map(|(_, c)| c.iter().copied()).collect();
    let exact_all = exact_surface_points(brep, &seeds);
    // Height map of the part: a tip from its contact alone may put the
    // cutter into another face (a channel beside a fillet's foot).
    let top = super::top_map::TopMap::from_brep(brep, frame);
    let mut level_has_pass = vec![false; levels.len()];
    let mut offset = 0usize;
    for (level, contact) in pieces_all {
        crate::cam::cancel::check();
        let z = levels[level];
        let exact = exact_all.get(offset..offset + contact.len()).unwrap_or(&[]);
        offset += contact.len();
        // `None` under an overhang: the outward normal points away from the
        // spindle (a fillet at the bottom edge) — no cutter from above
        // reaches it; the pass is split there.
        let points: Vec<Option<(DVec3, DVec3)>> = contact
            .iter()
            .enumerate()
            .map(|(i, p)| {
                let est = estimate_normal(classification, *p, spindle);
                // Out of the material by probing the solid; the nearest
                // classification sample only where that is ambiguous (its
                // faces are not always outward).
                let (q, n) = match exact.get(i) {
                    Some(&(q, n, oriented)) if n.length_squared() > 1e-12 && (q - *p).length() < 1.0 => {
                        let n = if oriented || n.dot(est) >= 0.0 { n } else { -n };
                        // On the level: the nearest surface point lies a
                        // little above or below it — a pass that wavers
                        // by hundredths counts as plunging into the
                        // allowance.
                        (q + spindle * (*p - q).dot(spindle), n)
                    }
                    _ => (*p, est),
                };
                let tip = cutter_tip_from_contact(q, n, spindle, tool_radius, params.corner(tool_radius));
                let l = frame.local(tip);
                let corner = params.corner(tool_radius);
                let into_part = top
                    .as_ref()
                    .and_then(|m| m.penetration(l.x, l.y, l.z, tool_radius, corner, GOUGE_LATERAL_TOL_MM))
                    .is_some_and(|d| d > GOUGE_SPLIT_TOL_MM);
                // Less deep: lifted onto the other face (a wall's slanted
                // foot on a flat floor, 2026-12-15: 0.46 mm into the floor).
                let lift = top
                    .as_ref()
                    .filter(|_| !into_part)
                    .and_then(|m| m.reach_in(l.x, l.y, l.z, tool_radius, corner, GOUGE_LATERAL_TOL_MM))
                    .filter(|d| *d > LIFT_TOL_MM)
                    .unwrap_or(0.0);
                let tip = tip + spindle * lift;
                (n.normalize_or_zero().dot(spindle) > -UNDERCUT_COS && !into_part).then_some((q, tip))
            })
            .collect();
        let whole = points.iter().all(|p| p.is_some());
        for run in points.split(|p| p.is_none()) {
            if run.len() < 2 {
                continue;
            }
            let (contact, tip): (Vec<DVec3>, Vec<DVec3>) = run.iter().map(|p| p.unwrap()).unzip();
            let closed = whole && polyline_closed(&contact, chord * 2.0);
            passes.push(ZLevelPass {
                z_local: z,
                closed,
                contact,
                tip,
            });
            level_has_pass[level] = true;
        }
    }
    let rejected = level_has_pass.iter().filter(|h| !**h).count();

    if passes.is_empty() {
        notes.push(t!("finish3d.zlevel.no_sections").into());
    }
    ZLevelResult {
        passes,
        rejected_empty_levels: rejected,
        notes,
    }
}

/// The part reaching this far into the cutter at a Z-level tip (along the
/// axis) cuts into another face: the pass is split there [mm] (the map
/// stands proud of steep walls by tenths).
const GOUGE_SPLIT_TOL_MM: f64 = 0.5;

/// A Z-level tip is lifted out of another face from this depth on [mm].
const LIFT_TOL_MM: f64 = 0.04;

/// Outer ring of the cutter the split check leaves out [mm]: the face the
/// pass runs along (a wall touched by the side of the ball) lies there, and
/// the map's cells reach into it by their size.
const GOUGE_LATERAL_TOL_MM: f64 = 0.3;

/// Probed points per face for its material side.
const SIDE_PROBES_PER_FACE: usize = 3;

/// Exact surface point and normal nearest each seed; `true`: the normal
/// points out of the material for sure.
///
/// The material side holds for a whole face of a solid, and probing it —
/// classifying points beside the surface — is slow on free-form faces
/// (tens of ms a point): only a few points per face are probed, their
/// verdict turns the normals of all points on that face. With more than
/// one solid every point is probed (a point may lie inside another solid).
fn exact_surface_points(brep: &Path, seeds: &[DVec3]) -> Vec<(DVec3, DVec3, bool)> {
    use super::refine::SolidAssignment;
    use std::collections::HashMap;
    let full = |s: &[super::refine::LocalCurvatureSample]| -> Vec<(DVec3, DVec3, bool)> {
        s.iter().map(|e| (e.point, e.normal, e.material_side.unambiguous())).collect()
    };
    let (raw, _) = super::refine::analyze_curvature_at_ex(brep, seeds, false);
    let mut solids: Vec<i32> = raw.iter().filter(|e| e.solid_assignment == SolidAssignment::Unique).map(|e| e.solid_index).collect();
    solids.sort_unstable();
    solids.dedup();
    if solids.len() > 1 || raw.len() != seeds.len() {
        return full(&super::refine::analyze_curvature_at(brep, seeds).0);
    }
    let mut by_face: HashMap<i32, Vec<usize>> = HashMap::new();
    for (i, e) in raw.iter().enumerate() {
        if e.face_index >= 0 && e.solid_assignment == SolidAssignment::Unique && e.normal.length_squared() > 1e-12 {
            by_face.entry(e.face_index).or_default().push(i);
        }
    }
    // A few points spread over each face's samples.
    let mut probe: Vec<usize> = Vec::new();
    for idx in by_face.values() {
        let k = SIDE_PROBES_PER_FACE.min(idx.len());
        for j in 0..k {
            let at = if k == 1 { 0 } else { j * (idx.len() - 1) / (k - 1) };
            probe.push(idx[at]);
        }
    }
    probe.sort_unstable();
    probe.dedup();
    let pts: Vec<DVec3> = probe.iter().map(|&i| raw[i].point).collect();
    let (oriented, _) = super::refine::analyze_curvature_at(brep, &pts);
    // Per face: +1 keep the raw normal, −1 turn it; mixed or no verdict: none.
    let mut votes: HashMap<i32, (usize, usize)> = HashMap::new();
    for (k, &i) in probe.iter().enumerate() {
        let Some(o) = oriented.get(k) else { continue };
        if o.face_index != raw[i].face_index || !o.material_side.unambiguous() {
            continue;
        }
        let v = votes.entry(raw[i].face_index).or_default();
        if o.normal.dot(raw[i].normal) >= 0.0 {
            v.0 += 1;
        } else {
            v.1 += 1;
        }
    }
    raw.iter()
        .map(|e| match votes.get(&e.face_index) {
            Some(&(keep, 0)) if keep > 0 => (e.point, e.normal, true),
            Some(&(0, turn)) if turn > 0 => (e.point, -e.normal, true),
            _ => (e.point, e.normal, false),
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: DVec3, b: DVec3) -> bool {
        (a - b).length() < 1e-9
    }

    /// Ball nose, bull nose and flat end mill on flat ground, on a 45° slope
    /// and on a vertical wall.
    #[test]
    fn cutter_tip_for_every_corner() {
        let (s, p) = (DVec3::Z, DVec3::new(1.0, 2.0, 3.0));
        // Flat ground: the tip is the contact for every cutter.
        for c in [0.0, 1.0, 3.0] {
            assert!(close(cutter_tip_from_contact(p, s, s, 3.0, c), p));
        }
        // The ball nose keeps the old formula.
        let n = DVec3::new(1.0, 0.0, 1.0).normalize();
        assert!(close(ball_tip_from_contact(p, n, s, 3.0), p + n * 3.0 - s * 3.0));
        // Vertical wall (normal +X): the axis R off the wall, the tip a
        // corner radius below the contact.
        let x = DVec3::X;
        assert!(close(cutter_tip_from_contact(p, x, s, 3.0, 1.0), p + x * 3.0 - s * 1.0));
        assert!(close(cutter_tip_from_contact(p, x, s, 3.0, 0.0), p + x * 3.0));
        // 45° slope, flat end mill: its edge touches, the axis R out along
        // the slope's horizontal direction, the tip at the contact height.
        assert!(close(cutter_tip_from_contact(p, n, s, 3.0, 0.0), p + x * 3.0));
        // Bull nose R3 r1 on the slope: corner centre p + n, axis 2 further out.
        assert!(close(cutter_tip_from_contact(p, n, s, 3.0, 1.0), p + n + x * 2.0 - s));
        // A normal pointing into the material is turned toward the spindle.
        assert!(close(cutter_tip_from_contact(p, -n, s, 3.0, 1.0), p + n + x * 2.0 - s));
    }
}

//! Central B-Rep material-side classification (Phase 14.26 Level B).
//!
//! Strategy-independent: FaceMilling, Contour, and Pocket consume the same kinds.

use super::entry::MaterialSideEntry;
use super::identity::{GeometryEpoch, MaterialSideId};
use super::kinds::{MaterialSideKind, MaterialSideProvenance, MaterialSideStatus};
use crate::cam::feature::{CamFeature, FeatureKind, HoleKind};
use glam::DVec3;

/// Classify every inner of `feature` against Hole / Boss / Pocket features.
pub fn classify_face_inners(
    feature: &CamFeature,
    approach: DVec3,
    all: &[CamFeature],
    epoch: GeometryEpoch,
) -> Vec<MaterialSideEntry> {
    feature
        .inner_boundary_polylines
        .iter()
        .enumerate()
        .map(|(i, inner)| classify_inner(inner, i, feature, approach, all, epoch))
        .collect()
}

/// Classify one inner polyline. Circle geometry alone is **not** MaterialIsland.
pub fn classify_inner(
    inner: &[DVec3],
    inner_index: usize,
    face: &CamFeature,
    approach: DVec3,
    all: &[CamFeature],
    epoch: GeometryEpoch,
) -> MaterialSideEntry {
    let approach = approach.normalize_or_zero();
    let id_unknown = MaterialSideId::from_inner(face, None, None, inner_index);
    if inner.len() < 3 || approach.length_squared() < 1e-12 {
        return MaterialSideEntry::uncertain(
            id_unknown,
            face.id,
            face.position,
            epoch,
            "degenerate inner or approach",
        );
    }

    let circle = crate::cam::feature_recognition::wire_poly::fit_circle_polyline(inner, 0.05);
    let (c, r) = match circle {
        Some(cr) => cr,
        None => {
            if let Some(entry) = match_pocket_inner(inner, inner_index, face, approach, all, epoch)
            {
                return entry;
            }
            let n = inner.len().saturating_sub(1).max(1);
            let cen = inner.iter().take(n).fold(DVec3::ZERO, |a, p| a + *p) / n as f64;
            let mut rad = 0.0_f64;
            for p in inner.iter().take(n) {
                let d = *p - cen;
                rad = rad.max((d - approach * d.dot(approach)).length());
            }
            let mut e = MaterialSideEntry::uncertain(
                MaterialSideId::from_inner(face, Some(cen), None, inner_index),
                face.id,
                cen,
                epoch,
                "non-circular inner without pocket match",
            );
            // Preserve footprint radius so Facing can prove a topological opening.
            if rad > 1e-6 {
                e.radius_mm = Some(rad);
                e.diameter_mm = Some(rad * 2.0);
            }
            return e;
        }
    };

    let id = MaterialSideId::from_inner(face, Some(c), Some(r), inner_index);

    if let Some(boss) = match_boss_circle(c, r, face, approach, all) {
        if boss_protrudes_into_facing(face, boss, approach) {
            return MaterialSideEntry {
                id,
                kind: MaterialSideKind::Boss,
                status: MaterialSideStatus::Confirmed,
                provenance: MaterialSideProvenance::BossFeature,
                parent_feature_id: face.id,
                matched_feature_id: Some(boss.id),
                position: c,
                axis: Some(boss.orientation.normalize_or_zero()),
                radius_mm: Some(r),
                diameter_mm: Some(r * 2.0),
                free_radii_mm: Vec::new(),
                proven_depth_mm: Some(boss.dimensions.depth.max(0.0)),
                confidence: boss.confidence,
                epoch,
                notes: vec!["boss footprint".into()],
            };
        }
        // Phase 14.33: matched boss at/below facing plane — keep Level-B kind as
        // MaterialIsland with match so Facing clearance can release by height.
        // Contour/Pocket still deny MaterialIsland (unchanged).
        let rel = super::height_relation::relate_feature_to_facing_plane(face, boss, approach);
        return MaterialSideEntry {
            id,
            kind: MaterialSideKind::MaterialIsland,
            status: MaterialSideStatus::Confirmed,
            provenance: MaterialSideProvenance::BossFeature,
            parent_feature_id: face.id,
            matched_feature_id: Some(boss.id),
            position: c,
            axis: Some(boss.orientation.normalize_or_zero()),
            radius_mm: Some(r),
            diameter_mm: Some(r * 2.0),
            free_radii_mm: Vec::new(),
            proven_depth_mm: Some(boss.dimensions.depth.max(0.0)),
            confidence: boss.confidence,
            epoch,
            notes: vec![format!(
                "boss matched; axial {} vs facing plane (not raised at target_z)",
                rel.label()
            )],
        };
    }

    if let Some(hole) = match_hole_circle(c, r, face, approach, all) {
        let kind = match hole.hole_kind {
            HoleKind::Through => MaterialSideKind::ThroughHole,
            HoleKind::Blind => MaterialSideKind::BlindHole,
            HoleKind::Unknown => MaterialSideKind::HoleUnknown,
        };
        let mut free_radii = hole_match_radii(hole);
        free_radii.push(r);
        free_radii.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
        free_radii.dedup_by(|a, b| (*a - *b).abs() < 1e-9);
        let proven_depth = match hole.hole_kind {
            HoleKind::Through => None,
            HoleKind::Blind | HoleKind::Unknown => {
                if hole.dimensions.depth.is_finite() && hole.dimensions.depth > 1e-6 {
                    Some(hole.dimensions.depth)
                } else {
                    None
                }
            }
        };
        return MaterialSideEntry {
            id,
            kind,
            status: MaterialSideStatus::Confirmed,
            provenance: MaterialSideProvenance::HoleFeature,
            parent_feature_id: face.id,
            matched_feature_id: Some(hole.id),
            position: c,
            axis: Some(hole.orientation.normalize_or_zero()),
            radius_mm: Some(r),
            diameter_mm: Some(r * 2.0),
            free_radii_mm: free_radii,
            proven_depth_mm: proven_depth,
            confidence: hole.confidence,
            epoch,
            notes: vec![format!("hole_kind={:?}", hole.hole_kind)],
        };
    }

    if let Some(entry) = match_pocket_circle(c, r, inner_index, face, approach, all, epoch) {
        return entry;
    }

    let mut e = MaterialSideEntry::uncertain(
        id,
        face.id,
        c,
        epoch,
        "circular inner without hole/boss/pocket match",
    );
    e.radius_mm = Some(r);
    e.diameter_mm = Some(r * 2.0);
    e
}

fn lateral_dist(a: DVec3, b: DVec3, axis: DVec3) -> f64 {
    let d = a - b;
    (d - axis * d.dot(axis)).length()
}

pub(crate) fn hole_match_radii(h: &CamFeature) -> Vec<f64> {
    let mut rs = vec![(h.dimensions.primary * 0.5).max(1e-6)];
    for step in &h.hole_steps {
        let sr = (step.diameter * 0.5).max(1e-6);
        if rs.iter().all(|x| (sr - *x).abs() > 1e-6) {
            rs.push(sr);
        }
    }
    rs
}

pub(crate) fn match_hole_circle<'a>(
    c: DVec3,
    r: f64,
    face: &CamFeature,
    approach: DVec3,
    all: &'a [CamFeature],
) -> Option<&'a CamFeature> {
    let mut best: Option<(&CamFeature, f64)> = None;
    for h in all
        .iter()
        .filter(|f| f.enabled && f.kind == FeatureKind::Hole)
    {
        if h.body_id != face.body_id {
            continue;
        }
        let hax = h.orientation.normalize_or_zero();
        if hax.length_squared() > 1e-12 && approach.length_squared() > 1e-12 {
            if hax.dot(approach).abs() < 0.75 {
                continue;
            }
        }
        let d = lateral_dist(c, h.position, approach);
        let mut matched_r: Option<f64> = None;
        for hole_r in hole_match_radii(h) {
            let r_tol = (0.15 * hole_r).max(0.75);
            if (r - hole_r).abs() > r_tol {
                continue;
            }
            let d_tol = (0.35 * hole_r).max(1.5);
            if d > d_tol {
                continue;
            }
            matched_r = Some(matched_r.map(|m| m.min(hole_r)).unwrap_or(hole_r));
        }
        let Some(hole_r) = matched_r else {
            continue;
        };
        let score = d + (r - hole_r).abs();
        if best.map(|(_, s)| score < s).unwrap_or(true) {
            best = Some((h, score));
        }
    }
    best.map(|(h, _)| h)
}

fn match_boss_circle<'a>(
    c: DVec3,
    r: f64,
    face: &CamFeature,
    approach: DVec3,
    all: &'a [CamFeature],
) -> Option<&'a CamFeature> {
    let mut best: Option<(&CamFeature, f64)> = None;
    for b in all
        .iter()
        .filter(|f| f.enabled && f.kind == FeatureKind::Boss)
    {
        if b.body_id != face.body_id {
            continue;
        }
        let boss_r = (b.dimensions.primary * 0.5).max(1e-6);
        let r_tol = (0.20 * boss_r).max(1.0);
        if (r - boss_r).abs() > r_tol {
            continue;
        }
        let d = lateral_dist(c, b.position, approach);
        let d_tol = (0.40 * boss_r).max(2.0);
        if d > d_tol {
            continue;
        }
        let score = d + (r - boss_r).abs();
        if best.map(|(_, s)| score < s).unwrap_or(true) {
            best = Some((b, score));
        }
    }
    best.map(|(b, _)| b)
}

/// Min/max of feature extent projected onto a *signed* unit axis (Phase 14.21).
fn axial_span(f: &CamFeature, axis: DVec3) -> (f64, f64) {
    let axis = axis.normalize_or_zero();
    if let Some(bb) = f.bounds {
        let c = bb.center();
        let h = bb.size() * 0.5;
        let mid = c.dot(axis);
        let ext = h.x * axis.x.abs() + h.y * axis.y.abs() + h.z * axis.z.abs();
        (mid - ext, mid + ext)
    } else {
        let c = f.position.dot(axis);
        let half = f.dimensions.depth.max(0.0) * 0.5;
        (c - half, c + half)
    }
}

fn boss_protrudes_into_facing(face: &CamFeature, boss: &CamFeature, approach: DVec3) -> bool {
    let axis = approach.normalize_or_zero();
    // Phase 14.33: height relation in approach basis + lateral overlap.
    if !super::height_relation::protrudes_into_facing(face, boss, axis) {
        return false;
    }
    lateral_overlap(face, boss, axis)
}

pub(crate) fn lateral_overlap(a: &CamFeature, b: &CamFeature, axis: DVec3) -> bool {
    let Some(ab) = a.bounds else {
        let delta = b.position - a.position;
        let radial = (delta - axis * delta.dot(axis)).length();
        let r_face = a.dimensions.primary.max(a.dimensions.secondary) * 0.5;
        let r_boss = b.dimensions.primary * 0.5;
        return radial < r_face + r_boss;
    };
    let Some(bb) = b.bounds else {
        let delta = b.position - a.position;
        let radial = (delta - axis * delta.dot(axis)).length();
        let r_face = a.dimensions.primary.max(a.dimensions.secondary) * 0.5;
        let r_boss = b.dimensions.primary * 0.5;
        return radial < r_face + r_boss;
    };
    let ax = axis.abs();
    let (amin, amax, bmin, bmax) = if ax.z >= ax.x && ax.z >= ax.y {
        (
            (ab.min.x, ab.min.y),
            (ab.max.x, ab.max.y),
            (bb.min.x, bb.min.y),
            (bb.max.x, bb.max.y),
        )
    } else if ax.y >= ax.x {
        (
            (ab.min.x, ab.min.z),
            (ab.max.x, ab.max.z),
            (bb.min.x, bb.min.z),
            (bb.max.x, bb.max.z),
        )
    } else {
        (
            (ab.min.y, ab.min.z),
            (ab.max.y, ab.max.z),
            (bb.min.y, bb.min.z),
            (bb.max.y, bb.max.z),
        )
    };
    amin.0 <= bmax.0 + 1e-3
        && bmin.0 <= amax.0 + 1e-3
        && amin.1 <= bmax.1 + 1e-3
        && bmin.1 <= amax.1 + 1e-3
}

fn match_pocket_circle(
    c: DVec3,
    r: f64,
    inner_index: usize,
    face: &CamFeature,
    approach: DVec3,
    all: &[CamFeature],
    epoch: GeometryEpoch,
) -> Option<MaterialSideEntry> {
    for p in all
        .iter()
        .filter(|f| f.enabled && f.kind == FeatureKind::Pocket)
    {
        if p.body_id != face.body_id {
            continue;
        }
        let d = lateral_dist(c, p.position, approach);
        let pref = p.dimensions.primary.max(p.dimensions.secondary) * 0.5;
        if pref < 1e-6 {
            continue;
        }
        if d > pref.max(r) + 2.0 {
            continue;
        }
        if (r - pref).abs() > (0.35 * pref).max(2.0) && d > 3.0 {
            continue;
        }
        let face_h = face.position.dot(approach);
        let (plo, _phi) = axial_span(p, approach);
        if plo < face_h - 0.2 {
            return Some(MaterialSideEntry {
                id: MaterialSideId::from_inner(face, Some(c), Some(r), inner_index),
                kind: MaterialSideKind::PocketVoid,
                status: MaterialSideStatus::Confirmed,
                provenance: MaterialSideProvenance::PocketFeature,
                parent_feature_id: face.id,
                matched_feature_id: Some(p.id),
                position: c,
                axis: Some(p.orientation.normalize_or_zero()),
                radius_mm: Some(r),
                diameter_mm: Some(r * 2.0),
                free_radii_mm: vec![r],
                proven_depth_mm: if p.dimensions.depth > 1e-6 {
                    Some(p.dimensions.depth)
                } else {
                    None
                },
                confidence: p.confidence,
                epoch,
                notes: vec!["pocket depression".into()],
            });
        }
    }
    None
}

fn match_pocket_inner(
    inner: &[DVec3],
    inner_index: usize,
    face: &CamFeature,
    approach: DVec3,
    all: &[CamFeature],
    epoch: GeometryEpoch,
) -> Option<MaterialSideEntry> {
    let n = inner.len().saturating_sub(1).max(1);
    let c = inner.iter().take(n).fold(DVec3::ZERO, |a, p| a + *p) / n as f64;
    let mut rad = 0.0_f64;
    for p in inner.iter().take(n) {
        rad = rad.max((*p - c).length());
    }
    if let Some(e) = match_pocket_circle(c, rad, inner_index, face, approach, all, epoch) {
        return Some(e);
    }
    // Phase 14.33: rectangular / irregular openings — match by lateral overlap
    // with a Pocket whose floor lies below the facing plane (not circumradius alone).
    match_pocket_by_overlap(c, rad, inner_index, face, approach, all, epoch)
}

fn match_pocket_by_overlap(
    c: DVec3,
    r: f64,
    inner_index: usize,
    face: &CamFeature,
    approach: DVec3,
    all: &[CamFeature],
    epoch: GeometryEpoch,
) -> Option<MaterialSideEntry> {
    let axis = approach.normalize_or_zero();
    let face_h = face.position.dot(axis);
    let mut best: Option<(&CamFeature, f64)> = None;
    for p in all
        .iter()
        .filter(|f| f.enabled && f.kind == FeatureKind::Pocket)
    {
        if p.body_id != face.body_id {
            continue;
        }
        let (plo, _phi) = axial_span(p, axis);
        if plo >= face_h - 0.2 {
            continue;
        }
        let d = lateral_dist(c, p.position, axis);
        let pref = p.dimensions.primary.max(p.dimensions.secondary) * 0.5;
        // Centroid inside / near pocket footprint (generous for slots).
        let reach = pref.max(r) + (0.25 * pref).max(3.0);
        if d > reach {
            continue;
        }
        let score = d;
        if best.map(|(_, s)| score < s).unwrap_or(true) {
            best = Some((p, score));
        }
    }
    let (p, _) = best?;
    Some(MaterialSideEntry {
        id: MaterialSideId::from_inner(face, Some(c), Some(r), inner_index),
        kind: MaterialSideKind::PocketVoid,
        status: MaterialSideStatus::Confirmed,
        provenance: MaterialSideProvenance::PocketFeature,
        parent_feature_id: face.id,
        matched_feature_id: Some(p.id),
        position: c,
        axis: Some(p.orientation.normalize_or_zero()),
        radius_mm: Some(r),
        diameter_mm: Some(r * 2.0),
        free_radii_mm: vec![r],
        proven_depth_mm: if p.dimensions.depth > 1e-6 {
            Some(p.dimensions.depth)
        } else {
            None
        },
        confidence: p.confidence,
        epoch,
        notes: vec!["pocket depression (overlap match)".into()],
    })
}

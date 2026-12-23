//! Boss / island recognition (Phase 51 / Prompt 8).
//!
//! Cylindrical bosses: full lateral cylinder + solid end cap ≈ πr²,
//! or annular cap π(R²−r²) when a coaxial bore is present (flange hub).

use crate::cad::geometry::{CadBody, CadDocument, CadFace};
use crate::cad::surface_query::classify_document_surfaces;
use crate::cam::feature::CamFeature;
use crate::geometry::bounding_box::Aabb;
use crate::scene::object_id::{FeatureId, IdGenerator};
use glam::DVec3;

pub fn recognize_bosses(
    doc: &mut CadDocument,
    ids: &mut IdGenerator,
) -> Result<Vec<CamFeature>, String> {
    let _ = classify_document_surfaces(doc).map_err(|e| e.to_string())?;
    let mut features = Vec::new();
    for body in &doc.bodies {
        for face in &body.faces {
            if let Some(feat) = cylindrical_boss_from_face(face, body, ids) {
                features.push(feat);
            }
        }
    }
    Ok(features)
}

fn cylindrical_boss_from_face(
    face: &CadFace,
    body: &CadBody,
    ids: &mut IdGenerator,
) -> Option<CamFeature> {
    if !face.surface_kind.is_cylinder() {
        return None;
    }
    let r = face.cylinder_radius.filter(|r| *r > 1e-9)?;
    let axis = face
        .cylinder_axis
        .map(|a| a.normalize_or_zero())
        .unwrap_or(DVec3::Z);
    let depth = face.cylinder_depth.filter(|d| *d > 1e-9)?;
    // Full lateral area (not a slot-end arc).
    let full = 2.0 * std::f64::consts::PI * r * depth;
    if face.area < full * 0.75 {
        return None;
    }
    // Outer silhouette of the whole body is a contour, not a boss.
    if let Some(bb) = body.bounding_box {
        let body_r = 0.5 * bb.size().x.max(bb.size().y).max(bb.size().z);
        // Only reject when this cylinder is the outer OD (≈ body radius).
        let lateral = {
            let s = bb.size();
            let a = axis.abs();
            if a.z >= a.x && a.z >= a.y {
                0.5 * s.x.max(s.y)
            } else if a.y >= a.x {
                0.5 * s.x.max(s.z)
            } else {
                0.5 * s.y.max(s.z)
            }
        };
        if lateral > 1e-9 && r >= lateral * 0.85 {
            return None;
        }
        let _ = body_r;
    }
    let (cap, inner_r) = boss_end_cap(face, body, r, axis)?;
    let diameter = r * 2.0;
    let id = FeatureId(ids.next());
    let name = if let Some(ir) = inner_r {
        t!(
            "recognition.boss_with_hole",
            d = format!("{diameter:.1}"),
            depth = format!("{depth:.1}"),
            hole = format!("{:.1}", ir * 2.0)
        )
    } else {
        t!("recognition.boss", d = format!("{diameter:.1}"), depth = format!("{depth:.1}"))
    };
    let mut face_ids = vec![face.id, cap.id];
    face_ids.sort_by_key(|f| f.0);
    face_ids.dedup();
    let bounds = match (face.bounding_box, cap.bounding_box) {
        (Some(a), Some(b)) => Some(Aabb {
            min: a.min.min(b.min),
            max: a.max.max(b.max),
        }),
        (a, b) => a.or(b),
    };
    Some(CamFeature::boss(
        id,
        name,
        body.id,
        face_ids,
        face.center,
        axis,
        diameter,
        diameter,
        depth,
        bounds,
        if inner_r.is_some() { 0.9 } else { 0.88 },
    ))
}

/// Solid disk ≈ πR², or annulus π(R²−r²) when a coaxial bore is present (flange hub).
fn boss_end_cap<'a>(
    cyl: &CadFace,
    body: &'a CadBody,
    radius: f64,
    axis: DVec3,
) -> Option<(&'a CadFace, Option<f64>)> {
    let axis = axis.normalize_or_zero();
    let Some(cyl_bb) = cyl.bounding_box else {
        return None;
    };
    let a = axis.abs();
    let (lo, hi) = if a.z >= a.x && a.z >= a.y {
        (cyl_bb.min.z, cyl_bb.max.z)
    } else if a.y >= a.x {
        (cyl_bb.min.y, cyl_bb.max.y)
    } else {
        (cyl_bb.min.x, cyl_bb.max.x)
    };
    let eps = ((hi - lo) * 0.1).max(0.35);
    let hi_h = hi;
    let inner_r = body
        .faces
        .iter()
        .filter(|f| f.id != cyl.id && f.surface_kind.is_cylinder())
        .filter_map(|f| {
            let r = f
                .cylinder_radius
                .filter(|r| *r > 1e-9 && *r < radius * 0.95)?;
            let fax = f.cylinder_axis.map(|v| v.normalize_or_zero())?;
            if fax.dot(axis).abs() < 0.98 {
                return None;
            }
            let delta = f.center - cyl.center;
            let radial = (delta - axis * delta.dot(axis)).length();
            if radial > (radius - r).max(0.5) * 0.5 + 0.5 {
                return None;
            }
            Some(r)
        })
        .min_by(|a, b| a.partial_cmp(b).unwrap());

    let full = std::f64::consts::PI * radius * radius;
    let annular = inner_r.map(|ir| std::f64::consts::PI * (radius * radius - ir * ir));

    for face in &body.faces {
        if !face.surface_kind.is_planar() {
            continue;
        }
        let n = face.normal.normalize_or_zero();
        if n.dot(axis).abs() < 0.9 {
            continue;
        }
        let h = face.center.dot(axis);
        // Only the protruding high end — counterbore floors sit at the low end.
        if (h - hi_h).abs() > eps {
            continue;
        }
        let _ = lo;
        let to = face.center - cyl.center;
        let radial = (to - axis * to.dot(axis)).length();
        if radial > radius * 0.45 {
            continue;
        }
        if let Some(exp) = annular {
            if face.area >= exp * 0.7 && face.area <= exp * 1.35 {
                return Some((face, inner_r));
            }
        }
        if face.area >= full * 0.8 && face.area <= full * 1.25 {
            return Some((face, None));
        }
    }
    None
}

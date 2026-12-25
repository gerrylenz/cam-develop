//! Through openings (Durchbrüche): an inner wire of an upper face that goes with
//! straight walls down to the same wire in the bottom face of the body.
//!
//! Its rims may be broken (chamfer or rounding): the outline is then the one of
//! the straight walls between them.
//!
//! Round wires are holes and stay with the hole recognition.

use crate::cad::geometry::{CadBody, CadFace};
use crate::cam::feature::{CamFeature, DimensionOrigin};
use crate::cad::topology_query::face_wire_polylines;
use crate::cam::feature_recognition::wire_poly::{DEFAULT_CHORD_TOL_MM, fit_circle_polyline};
use crate::geometry::bounding_box::Aabb;
use crate::scene::object_id::{FeatureId, IdGenerator};
use glam::DVec3;

/// Wires match when centre and extents agree this well [mm].
const MATCH_TOL_MM: f64 = 0.05;
/// Relative area difference of matching wires (different tessellation).
const AREA_TOL: f64 = 0.01;
const MIN_WIDTH_MM: f64 = 1.0;
/// The straight walls reach over at least this share of the depth; more rim
/// than that is a funnel, not an edge break.
const MIN_WALL_SHARE: f64 = 0.5;

struct Wire {
    pts: Vec<DVec3>,
    height: f64,
    lo: DVec3,
    hi: DVec3,
    area: f64,
}

fn wire(pts: Vec<DVec3>, up: DVec3) -> Option<Wire> {
    let n = pts.len();
    if n < 3 {
        return None;
    }
    let (mut lo, mut hi) = (pts[0], pts[0]);
    let mut twice = DVec3::ZERO;
    for i in 0..n {
        lo = lo.min(pts[i]);
        hi = hi.max(pts[i]);
        twice += (pts[i] - pts[0]).cross(pts[(i + 1) % n] - pts[0]);
    }
    Some(Wire {
        height: pts[0].dot(up),
        area: 0.5 * twice.dot(up).abs(),
        pts,
        lo,
        hi,
    })
}

/// Drop the component along `up`.
fn flat(v: DVec3, up: DVec3) -> DVec3 {
    v - up * v.dot(up)
}

fn same_wire(a: &Wire, b: &Wire, up: DVec3) -> bool {
    flat(a.lo - b.lo, up).length() <= MATCH_TOL_MM
        && flat(a.hi - b.hi, up).length() <= MATCH_TOL_MM
        && (a.area - b.area).abs() <= AREA_TOL * a.area.max(b.area)
}

fn inner_wires(body: &CadBody, face: &CadFace, up: DVec3) -> Vec<Wire> {
    face_wire_polylines(body, face.local_index, DEFAULT_CHORD_TOL_MM)
        .map(|(_, inners)| inners.into_iter().filter_map(|w| wire(w, up)).collect())
        .unwrap_or_default()
}

/// Side faces of the opening; `None` when one of them is not a straight wall.
fn straight_walls<'a>(body: &'a CadBody, w: &Wire, floor: f64, up: DVec3) -> Option<Vec<&'a CadFace>> {
    // Face boxes of curved walls are slightly inflated.
    let tol = DVec3::splat(0.5);
    let mut walls = Vec::new();
    for f in &body.faces {
        let Some(bb) = f.bounding_box else {
            continue;
        };
        let (flo, fhi) = (bb.min.dot(up), bb.max.dot(up));
        // Within the opening sideways and between its two wires.
        let side = flat(bb.min - w.lo + tol, up).min_element() >= -1e-9
            && flat(w.hi - bb.max + tol, up).min_element() >= -1e-9;
        if !side || fhi <= floor + MATCH_TOL_MM || flo >= w.height - MATCH_TOL_MM {
            continue;
        }
        let straight = if f.surface_kind.is_planar() {
            f.normal.normalize_or_zero().dot(up).abs() < 0.02
        } else if f.surface_kind.is_cylinder() {
            f.cylinder_axis
                .is_some_and(|a| a.normalize_or_zero().dot(up).abs() > 0.9998)
        } else {
            // Free-form: not proven straight.
            false
        };
        // A wall must reach from wire to wire: a step or an island is no plain
        // opening.
        if !straight || flo > floor + MATCH_TOL_MM || fhi < w.height - MATCH_TOL_MM {
            return None;
        }
        walls.push(f);
    }
    (!walls.is_empty()).then_some(walls)
}

/// The opening between the wires `top` and `bottom` when its rims are broken:
/// the outline of its straight walls (at the height of `top`) and the walls.
/// `None` unless every face in there is a straight wall of one common height
/// or a slanted or rounded face of the rim above or below them.
fn broken_rim_opening<'a>(body: &'a CadBody, top: &Wire, bottom: &Wire, floor: f64, up: DVec3) -> Option<(Wire, Vec<&'a CadFace>)> {
    use crate::cad::geometry::CadSurfaceKind as S;
    let tol = DVec3::splat(0.5);
    let (lo, hi) = (top.lo.min(bottom.lo), top.hi.max(bottom.hi));
    let mut walls: Vec<(&CadFace, f64, f64)> = Vec::new();
    let mut rims: Vec<(f64, f64)> = Vec::new();
    for f in &body.faces {
        let Some(bb) = f.bounding_box else {
            continue;
        };
        let (flo, fhi) = (bb.min.dot(up), bb.max.dot(up));
        let side = flat(bb.min - lo + tol, up).min_element() >= -1e-9 && flat(hi - bb.max + tol, up).min_element() >= -1e-9;
        if !side || fhi <= floor + MATCH_TOL_MM || flo >= top.height - MATCH_TOL_MM {
            continue;
        }
        let along = |a: Option<DVec3>| a.map(|a| a.normalize_or_zero().dot(up).abs());
        let slope = f.normal.normalize_or_zero().dot(up).abs();
        match f.surface_kind {
            S::Plane if slope < 0.02 => walls.push((f, flo, fhi)),
            S::Cylinder if along(f.cylinder_axis).is_some_and(|c| c > 0.9998) => walls.push((f, flo, fhi)),
            S::Plane if slope < 0.98 => rims.push((flo, fhi)),
            S::Cylinder if along(f.cylinder_axis).is_some_and(|c| c < 0.02) => rims.push((flo, fhi)),
            S::Cone | S::Torus => rims.push((flo, fhi)),
            // A step, or not proven to be a rim.
            _ => return None,
        }
    }
    let wlo = walls.iter().map(|w| w.1).fold(f64::INFINITY, f64::min);
    let whi = walls.iter().map(|w| w.2).fold(f64::NEG_INFINITY, f64::max);
    if rims.is_empty()
        || whi - wlo < MIN_WALL_SHARE * (top.height - floor)
        || walls.iter().any(|w| w.1 > wlo + MATCH_TOL_MM || w.2 < whi - MATCH_TOL_MM)
        || rims.iter().any(|r| r.1 > wlo + MATCH_TOL_MM && r.0 < whi - MATCH_TOL_MM)
    {
        return None;
    }
    // The walls' own outline: the body cut half way up them.
    let dir = tempfile::tempdir().ok()?;
    let path = dir.path().join("body.brep");
    std::fs::write(&path, body.occt_shape.brep_bytes()).ok()?;
    let mid = 0.5 * (wlo + whi);
    let origin = top.lo + up * (mid - top.lo.dot(up));
    let pieces = crate::cad::occt_cyl::brep_plane_section(&path, origin, up, DEFAULT_CHORD_TOL_MM).ok()?;
    let boxes = || walls.iter().filter_map(|w| w.0.bounding_box);
    let wall_lo = boxes().map(|b| b.min).reduce(DVec3::min)?;
    let wall_hi = boxes().map(|b| b.max).reduce(DVec3::max)?;
    let outline = super::contours::join_loops(pieces.into_iter().map(|p| p.points).collect())
        .into_iter()
        .filter_map(|l| wire(l.iter().map(|p| *p + up * (top.height - p.dot(up))).collect(), up))
        .find(|w| flat(w.lo - wall_lo, up).length() <= MATCH_TOL_MM && flat(w.hi - wall_hi, up).length() <= MATCH_TOL_MM)?;
    // Both rims open outwards.
    let x = up.any_orthonormal_vector();
    let y = up.cross(x);
    let uv = |p: &DVec3| (p.dot(x), p.dot(y));
    let holds = |w: &Wire| {
        let poly: Vec<(f64, f64)> = w.pts.iter().map(uv).collect();
        outline.pts.iter().all(|p| super::contours::inside_or_on(&poly, uv(p), MATCH_TOL_MM))
    };
    (holds(top) && holds(bottom)).then(|| (outline, walls.into_iter().map(|w| w.0).collect()))
}

pub fn through_openings(
    body: &CadBody,
    body_bb: Aabb,
    up: DVec3,
    ids: &mut IdGenerator,
) -> Vec<CamFeature> {
    let floor = body_bb.min.dot(up);
    let planar = |dir: f64| {
        body.faces.iter().filter(move |f| {
            f.surface_kind.is_planar() && f.normal.normalize_or_zero().dot(up) * dir > 0.9998
        })
    };
    let bottom: Vec<Wire> = planar(-1.0)
        .filter(|f| (f.center.dot(up) - floor).abs() <= MATCH_TOL_MM)
        .flat_map(|f| inner_wires(body, f, up))
        .collect();
    if bottom.is_empty() {
        return Vec::new();
    }
    let mut out = Vec::new();
    for top in planar(1.0).flat_map(|f| inner_wires(body, f, up)) {
        if top.height <= floor + MIN_WIDTH_MM || fit_circle_polyline(&top.pts, 0.02).is_some() {
            continue;
        }
        let plain = bottom.iter().any(|b| same_wire(&top, b, up)).then(|| straight_walls(body, &top, floor, up)).flatten();
        let (top, walls) = match plain {
            Some(walls) => (top, walls),
            None => match bottom.iter().find_map(|b| broken_rim_opening(body, &top, b, floor, up)) {
                Some(o) => o,
                None => continue,
            },
        };
        let size = flat(top.hi - top.lo, up);
        let mut ext = [size.x, size.y, size.z];
        ext.sort_by(f64::total_cmp);
        let (length, width) = (ext[2], ext[1]);
        if width < MIN_WIDTH_MM {
            continue;
        }
        let depth = top.height - floor;
        let down = up * -depth;
        let centre = (top.lo + top.hi) * 0.5;
        let bounds = Aabb {
            min: top.lo.min(top.lo + down),
            max: top.hi.max(top.hi + down),
        };
        let mut feat = CamFeature::pocket(
            FeatureId(ids.next()),
            t!(
                "recognition.through_opening",
                length = format!("{length:.1}"),
                width = format!("{width:.1}"),
                depth = format!("{depth:.1}"),
                face = walls[0].id.0
            ),
            body.id,
            walls[0].id,
            centre + down,
            up,
            length,
            width,
            depth,
            Some(bounds),
            0.9,
        );
        feat.face_ids = walls.iter().map(|f| f.id).collect();
        feat.boundary_polyline = top.pts.iter().map(|p| *p + down).collect();
        feat.note_imported_dimensions(DimensionOrigin::Wire);
        out.push(feat);
    }
    out
}

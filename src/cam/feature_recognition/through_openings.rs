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
use crate::cam::feature_recognition::own_axes::OwnAxes;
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
/// `box_of`: the box of a face in the coordinates of `w`.
fn straight_walls<'a>(body: &'a CadBody, w: &Wire, floor: f64, up: DVec3, box_of: impl Fn(&CadFace) -> Option<Aabb>) -> Option<Vec<&'a CadFace>> {
    // Face boxes of curved walls are slightly inflated.
    let tol = DVec3::splat(0.5);
    let mut walls = Vec::new();
    for f in &body.faces {
        let Some(bb) = box_of(f) else {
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
        let plain = bottom.iter().any(|b| same_wire(&top, b, up)).then(|| straight_walls(body, &top, floor, up, |f| f.bounding_box)).flatten();
        let (top, walls) = match plain {
            Some(walls) => (top, walls),
            None => match bottom.iter().find_map(|b| broken_rim_opening(body, &top, b, floor, up)) {
                Some(o) => o,
                None => continue,
            },
        };
        let Some((_, length, width)) = super::wire_poly::outline_box(&top.pts, up) else {
            continue;
        };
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

/// The outline of a pocket open to one side and without a floor.
pub(super) struct OpenOutline<'a> {
    /// Closed across the open side, at the height of the floor.
    pub outline: Vec<DVec3>,
    pub walls: Vec<&'a CadFace>,
    pub length: f64,
    pub width: f64,
    pub centre: DVec3,
}

/// The notch in the outline of a plate: the stretch of the wire of its only
/// upper face that leaves one side of the body's own box (`own_box`) and
/// comes back to the same side. `None` unless there is exactly one, the lower
/// face has the same wire and every wall in there goes straight through.
pub(super) fn open_notch<'a>(body: &'a CadBody, own: &OwnAxes, own_box: Aabb, up: DVec3) -> Option<OpenOutline<'a>> {
    let (lo, hi) = (own_box.min.dot(up), own_box.max.dot(up));
    let (floor, top) = (lo.min(hi), lo.max(hi));
    let only_wire = |dir: f64, height: f64| {
        let mut at = body.faces.iter().filter(|f| {
            f.surface_kind.is_planar() && f.normal.normalize_or_zero().dot(up) * dir > 0.9998 && (f.center.dot(up) - height).abs() <= MATCH_TOL_MM
        });
        let face = at.next()?;
        if at.next().is_some() {
            return None;
        }
        let (outer, _) = face_wire_polylines(body, face.local_index, DEFAULT_CHORD_TOL_MM).ok()?;
        wire(outer, up)
    };
    let upper = only_wire(1.0, top)?;
    if !same_wire(&upper, &only_wire(-1.0, floor)?, up) {
        return None;
    }
    let mut ring = upper.pts;
    if ring.len() > 1 && ring[0].distance(ring[ring.len() - 1]) < 1e-6 {
        ring.pop();
    }
    // Sides of the box a point lies on, one bit each.
    let sides = |p: DVec3| {
        let q = own.straightened(p);
        (0..3).filter(|&k| up[k].abs() < 0.5).fold(0u8, |s, k| {
            s | u8::from((q[k] - own_box.min[k]).abs() <= MATCH_TOL_MM) << (2 * k) | u8::from((q[k] - own_box.max[k]).abs() <= MATCH_TOL_MM) << (2 * k + 1)
        })
    };
    let start = ring.iter().position(|p| sides(*p) != 0)?;
    ring.rotate_left(start);
    ring.push(ring[0]);
    let mut notches: Vec<Vec<DVec3>> = Vec::new();
    let mut from = 0;
    for i in 1..ring.len() {
        if sides(ring[i]) == 0 {
            continue;
        }
        if i > from + 1 && sides(ring[from]) & sides(ring[i]) != 0 {
            notches.push(ring[from..=i].to_vec());
        }
        from = i;
    }
    let [mut outline] = <[Vec<DVec3>; 1]>::try_from(notches).ok()?;
    let walls = straight_walls(body, &wire(outline.iter().map(|p| own.straightened(*p)).collect(), up)?, floor, up, |f| own.face_box(f))?;
    outline.push(outline[0]);
    let (dir, length, width) = super::wire_poly::outline_box(&outline, up)?;
    let side = up.cross(dir);
    let mid = |d: DVec3| {
        let (a, b) = outline.iter().map(|p| p.dot(d)).fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), t| (a.min(t), b.max(t)));
        d * 0.5 * (a + b)
    };
    let centre = mid(dir) + mid(side) + up * floor;
    outline.iter_mut().for_each(|p| *p += up * (floor - p.dot(up)));
    (width >= MIN_WIDTH_MM).then_some(OpenOutline { outline, walls, length, width, centre })
}

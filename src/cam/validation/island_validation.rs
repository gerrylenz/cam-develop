//! Island / boss interference with facing and contour ops.
//!
//! Phase 14.21 — inner contours are classified before becoming keep-outs:
//! voids (holes / depressions) must not be treated as raised material islands.

use crate::cam::feasibility::{FeasibilityReport, FeasibilityStatus};
use crate::cam::feature::{CamFeature, FeatureKind};
use crate::cam::operations::{CamOperation, OperationKind};
use crate::cam::toolpath_job::IslandObstacle;
use glam::DVec3;
use serde::{Deserialize, Serialize};

/// Classification of a planar-face inner contour for facing / linking (Phase 14.21).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum FacingInnerClass {
    /// Matched through hole — void in the facing plane.
    VoidThroughHole,
    /// Matched blind hole — void opening (floor below plane).
    VoidBlindHole,
    /// Matched hole with unknown kind — still a void opening, not a raised island.
    VoidHoleUnknown,
    /// Matched pocket rim — depression / void in the facing plane.
    VoidPocket,
    /// Inner coincides with a protruding boss footprint (covered by boss island).
    BossFootprint,
    /// Raised material island from geometry (rare for pure inners).
    MaterialIsland,
    /// Material side / topology not proven — fail-closed keep-out.
    Uncertain,
}

impl FacingInnerClass {
    pub fn label(self) -> &'static str {
        match self {
            Self::VoidThroughHole => "VoidThroughHole",
            Self::VoidBlindHole => "VoidBlindHole",
            Self::VoidHoleUnknown => "VoidHoleUnknown",
            Self::VoidPocket => "VoidPocket",
            Self::BossFootprint => "BossFootprint",
            Self::MaterialIsland => "MaterialIsland",
            Self::Uncertain => "Uncertain",
        }
    }

    /// True → no facing keep-out / no Safe-Z solely due to this contour.
    pub fn is_void(self) -> bool {
        matches!(
            self,
            Self::VoidThroughHole
                | Self::VoidBlindHole
                | Self::VoidHoleUnknown
                | Self::VoidPocket
                | Self::BossFootprint
        )
    }

    #[cfg(test)]
    /// True → must remain a tool-centre exclusion (raised or fail-closed).
    pub fn requires_keepout(self) -> bool {
        matches!(self, Self::MaterialIsland | Self::Uncertain)
    }
}

#[cfg(test)]
/// Phase 14.26 — thin adapter: central [`crate::cam::material_side`] → [`FacingInnerClass`].
pub fn classify_facing_inner(
    inner: &[DVec3],
    face: &CamFeature,
    approach: DVec3,
    all: &[CamFeature],
) -> FacingInnerClass {
    let epoch = crate::cam::material_side::GeometryEpoch::from_features(all);
    let idx = face
        .inner_boundary_polylines
        .iter()
        .position(|p| p.as_slice() == inner)
        .unwrap_or(0);
    let entry = crate::cam::material_side::classify_inner(inner, idx, face, approach, all, epoch);
    facing_class_from_kind(entry.kind)
}

/// Parallel classification for every inner of `feature` (central authority).
pub fn classify_facing_inners(
    feature: &CamFeature,
    approach: DVec3,
    all: &[CamFeature],
) -> Vec<FacingInnerClass> {
    let epoch = crate::cam::material_side::GeometryEpoch::from_features(all);
    crate::cam::material_side::classify_face_inners(feature, approach, all, epoch)
        .into_iter()
        .map(|e| facing_class_from_kind(e.kind))
        .collect()
}

fn facing_class_from_kind(kind: crate::cam::material_side::MaterialSideKind) -> FacingInnerClass {
    use crate::cam::material_side::MaterialSideKind as K;
    match kind {
        K::ThroughHole => FacingInnerClass::VoidThroughHole,
        K::BlindHole => FacingInnerClass::VoidBlindHole,
        K::HoleUnknown => FacingInnerClass::VoidHoleUnknown,
        K::PocketVoid => FacingInnerClass::VoidPocket,
        K::Boss => FacingInnerClass::BossFootprint,
        K::MaterialIsland => FacingInnerClass::MaterialIsland,
        K::Uncertain | K::Unknown => FacingInnerClass::Uncertain,
    }
}

/// True for each inner that must not become a facing keep-out (void / boss foot).
/// Phase 14.26: Facing clearance policy on central classification.
#[cfg(test)]
pub fn facing_inner_void_mask(
    feature: &CamFeature,
    approach: DVec3,
    all: &[CamFeature],
) -> Vec<bool> {
    crate::cam::material_side::facing_inner_void_mask(feature, approach, all)
}

/// Radial safety margin — single source with keep-out [`VOID_RADIAL_MARGIN_MM`].
#[cfg(test)]
pub const CONTOUR_VOID_RADIAL_MARGIN_MM: f64 =
    crate::cam::material_side::CONTOUR_VOID_RADIAL_MARGIN_MM;

/// Phase 14.25/14.26 — Contour void mask via central clearance (tool radius + depth).
#[cfg(test)]
pub fn contour_inner_void_mask(
    feature: &CamFeature,
    approach: DVec3,
    all: &[CamFeature],
    tool_diameter_mm: f64,
    contour_depth_mm: f64,
) -> Vec<bool> {
    crate::cam::material_side::contour_inner_void_mask(
        feature,
        approach,
        all,
        tool_diameter_mm,
        contour_depth_mm,
    )
}

/// Bosses / pads protruding into a facing region, plus fail-closed inners.
///
/// Phase 14.33.1: built from [`crate::cam::material_side::facing_geometry`] so
/// Kanal 2 matches Kanal 1 (void-skip). Feature type alone is not a keep-out.
pub fn facing_islands(
    feature: &CamFeature,
    approach: DVec3,
    all: &[CamFeature],
) -> Vec<IslandObstacle> {
    facing_islands_ex(feature, approach, all, 10.0, None)
}

/// Like [`facing_islands`] with tool diameter + optional B-Rep for local samples.
pub fn facing_islands_ex(
    feature: &CamFeature,
    approach: DVec3,
    all: &[CamFeature],
    tool_diameter_mm: f64,
    brep_path: Option<&std::path::Path>,
) -> Vec<IslandObstacle> {
    facing_obstacle_set_ex(feature, approach, all, tool_diameter_mm, brep_path).islands
}

/// Adaptive clearing of a planar face has islands in its region — the same
/// obstacle set its path uses (flat footprints at the face height do not
/// stand in the way). Then it roughs with a finishing allowance and finishes
/// floor and walls in its last passes.
pub fn face_clearing_has_islands(feature: &CamFeature, approach: DVec3, all: &[CamFeature]) -> bool {
    let (circles, polys) = facing_obstacle_set_ex(feature, approach, all, 10.0, None).path_keepouts();
    let eps = crate::cam::material_side::FACE_HEIGHT_EPS_MM;
    !circles.is_empty() || polys.iter().any(|p| p.height > eps || holds_at_every_height(&p.name))
}

/// Language key of the name tag of an island inside an outer contour's
/// outline: it only lifts the retract height (see [`facing_obstacle_set_ex`]).
/// Test names with [`has_inside_outer_contour_tag`].
pub const INSIDE_OUTER_CONTOUR_TAG_KEY: &str = "validation.inside_outer_contour";

/// `name` carries the tag of [`INSIDE_OUTER_CONTOUR_TAG_KEY`] (any language).
pub fn has_inside_outer_contour_tag(name: &str) -> bool {
    crate::i18n::contains_key(name, INSIDE_OUTER_CONTOUR_TAG_KEY)
}

/// Language key of an inner contour's island name („Innenkontur 2 (…)“);
/// match names with `crate::i18n::contains_key`.
pub const INNER_CONTOUR_KEY: &str = "validation.inner_contour";

/// Language key of the name of an obstacle whose height is unknown.
const UNKNOWN_HEIGHT_KEY: &str = "validation.unknown_height_tag";

/// The obstacle of this name (island or polygon) holds at every height: an
/// inner contour not proven open, or a solid of unknown height. Its height
/// says nothing (0).
pub fn holds_at_every_height(name: &str) -> bool {
    crate::i18n::contains_key(name, INNER_CONTOUR_KEY) || crate::i18n::contains_key(name, UNKNOWN_HEIGHT_KEY)
}

/// The footprint of `solid` (its outline, else its bounds) lies inside the
/// outline of the outer contour `contour`, projected along `approach`
/// (0.05 mm tolerance). Same body only; unknown footprint → `false`.
fn inside_outer_outline(contour: &CamFeature, solid: &CamFeature, approach: DVec3) -> bool {
    const TOL_MM: f64 = 0.05;
    if solid.id == contour.id || solid.body_id != contour.body_id {
        return false;
    }
    let pts: Vec<DVec3> = if solid.boundary_polyline.len() >= 3 {
        solid.boundary_polyline.clone()
    } else if let Some(c) = solid.boss_outline() {
        c
    } else if let Some(b) = solid.bounds {
        (0..8)
            .map(|i| {
                DVec3::new(
                    if i & 1 == 0 { b.min.x } else { b.max.x },
                    if i & 2 == 0 { b.min.y } else { b.max.y },
                    if i & 4 == 0 { b.min.z } else { b.max.z },
                )
            })
            .collect()
    } else {
        return false;
    };
    let n = approach.normalize_or_zero();
    let u = n.any_orthonormal_vector();
    let v = n.cross(u);
    let uv = |p: &DVec3| (p.dot(u), p.dot(v));
    let outline: Vec<(f64, f64)> = contour.boundary_polyline.iter().map(uv).collect();
    pts.iter().map(uv).all(|(x, y)| {
        crate::cam::toolpath_gen::region::point_in_poly(x, y, &outline)
            || crate::cam::toolpath_gen::poly_offset::dist_point_to_poly_boundary(x, y, &outline) <= TOL_MM
    })
}

/// The pocket a boss stands in (its island), and the room between the boss
/// and the pocket's wall [mm]. `None`: the boss stands free.
pub fn pocket_around_boss<'a>(boss: &CamFeature, all: &'a [CamFeature]) -> Option<(&'a CamFeature, f64)> {
    const FLOOR_TOL_MM: f64 = 0.5;
    let circle = boss.boss_outline()?;
    let a = boss.orientation.normalize_or_zero();
    let u = a.any_orthonormal_vector();
    let v = a.cross(u);
    let low = |pts: &[DVec3]| pts.iter().map(|p| p.dot(a)).fold(f64::INFINITY, f64::min);
    let foot = {
        let b = boss.bounds?;
        let pts: Vec<DVec3> = (0..8)
            .map(|i| {
                let pick = |k: usize, lo: f64, hi: f64| if i & k == 0 { lo } else { hi };
                DVec3::new(pick(1, b.min.x, b.max.x), pick(2, b.min.y, b.max.y), pick(4, b.min.z, b.max.z))
            })
            .collect();
        low(&pts)
    };
    let c = boss.position;
    all.iter()
        .filter(|p| p.kind == FeatureKind::Pocket && p.body_id == boss.body_id && p.boundary_polyline.len() >= 3)
        .filter(|p| p.orientation.normalize_or_zero().dot(a) > 0.999 && (low(&p.boundary_polyline) - foot).abs() < FLOOR_TOL_MM)
        .filter_map(|p| {
            let wall: Vec<(f64, f64)> = p.boundary_polyline.iter().map(|q| (q.dot(u), q.dot(v))).collect();
            let inside = |q: &DVec3| crate::cam::toolpath_gen::region::point_in_poly(q.dot(u), q.dot(v), &wall);
            if !circle.iter().all(inside) {
                return None;
            }
            let d = crate::cam::toolpath_gen::poly_offset::dist_point_to_poly_boundary(c.dot(u), c.dot(v), &wall);
            Some((p, d - boss.dimensions.primary * 0.5))
        })
        .min_by(|a, b| a.1.total_cmp(&b.1))
}

/// The pocket a planar face stands in (the top of a boss or a rim lower than
/// the pocket's wall), and the room between the face's outline and the wall
/// [mm]. `None`: the face is not inside a pocket, or is its floor.
pub fn pocket_around_face<'a>(face: &CamFeature, approach: DVec3, all: &'a [CamFeature]) -> Option<(&'a CamFeature, f64)> {
    /// Higher than this it is no longer the floor itself.
    const ABOVE_FLOOR_MM: f64 = crate::geometry::tolerances::MODEL_TOL_MM;
    const BELOW_TOP_MM: f64 = 0.1;
    if face.kind != FeatureKind::PlanarFace || face.boundary_polyline.len() < 3 {
        return None;
    }
    let a = approach.normalize_or_zero();
    if face.orientation.normalize_or_zero().dot(a) < 0.999 {
        return None;
    }
    let u = a.any_orthonormal_vector();
    let v = a.cross(u);
    let uv = |p: &DVec3| (p.dot(u), p.dot(v));
    let outline: Vec<(f64, f64)> = face.boundary_polyline.iter().map(uv).collect();
    let h = face.position.dot(a);
    all.iter()
        .filter(|p| p.enabled && p.kind == FeatureKind::Pocket && p.body_id == face.body_id && p.boundary_polyline.len() >= 3)
        .filter(|p| p.orientation.normalize_or_zero().dot(a) > 0.999)
        .filter(|p| {
            let floor = p.boundary_polyline.iter().map(|q| q.dot(a)).fold(f64::INFINITY, f64::min);
            floor + ABOVE_FLOOR_MM < h && h + BELOW_TOP_MM < floor + p.dimensions.depth
        })
        .filter_map(|p| {
            let wall: Vec<(f64, f64)> = p.boundary_polyline.iter().map(uv).collect();
            if !outline.iter().all(|&(x, y)| crate::cam::toolpath_gen::region::point_in_poly(x, y, &wall)) {
                return None;
            }
            // Between two outlines the shortest way starts at a corner of one.
            use crate::cam::toolpath_gen::poly_offset::dist_point_to_poly_boundary as dist;
            let gap = outline
                .iter()
                .map(|&(x, y)| dist(x, y, &wall))
                .chain(wall.iter().map(|&(x, y)| dist(x, y, &outline)))
                .fold(f64::INFINITY, f64::min);
            Some((p, gap))
        })
        .min_by(|a, b| a.1.total_cmp(&b.1))
}

/// The hole whose floor this planar face is: drilling or boring the hole makes
/// it, no facing tool fits in.
pub fn hole_of_floor<'a>(face: &CamFeature, all: &'a [CamFeature]) -> Option<&'a CamFeature> {
    const TOL_MM: f64 = 0.1;
    if face.kind != FeatureKind::PlanarFace || face.boundary_polyline.len() < 3 {
        return None;
    }
    let n = face.orientation.normalize_or_zero();
    all.iter().find(|h| {
        let Some(b) = h.bounds.filter(|_| h.enabled && h.kind == FeatureKind::Hole && h.body_id == face.body_id) else {
            return false;
        };
        if h.orientation.normalize_or_zero().dot(n).abs() < 0.999 {
            return false;
        }
        let bottom = (0..8)
            .map(|i| {
                let pick = |k: usize, lo: f64, hi: f64| if i & k == 0 { lo } else { hi };
                DVec3::new(pick(1, b.min.x, b.max.x), pick(2, b.min.y, b.max.y), pick(4, b.min.z, b.max.z)).dot(n)
            })
            .fold(f64::INFINITY, f64::min);
        let r = h.dimensions.primary * 0.5;
        face.boundary_polyline.iter().all(|p| {
            let d = *p - h.position;
            (p.dot(n) - bottom).abs() < TOL_MM && ((d - n * d.dot(n)).length() - r).abs() < TOL_MM
        })
    })
}

/// What stands above a face inside `pocket`: the pocket's own obstacles
/// higher than the face. (The faces round the pocket, each a disc over all of
/// it, left no way to the face.)
fn obstacles_in_pocket(
    face: &CamFeature,
    pocket: &CamFeature,
    approach: DVec3,
    all: &[CamFeature],
    tool_diameter_mm: f64,
    brep_path: Option<&std::path::Path>,
) -> crate::cam::material_side::FacingObstacleSet {
    use crate::cam::material_side::{FACE_HEIGHT_EPS_MM, FacingObstacleSet, IslandKeepout};
    let set = crate::cam::material_side::facing_obstacles_from_geometry(pocket, approach, all, tool_diameter_mm, brep_path);
    let floor = pocket.boundary_polyline.iter().map(|q| q.dot(approach)).fold(f64::INFINITY, f64::min);
    let up = face.position.dot(approach) - floor;
    let mut out = FacingObstacleSet::default();
    let lower = |p: &crate::cam::toolpath_job::FacingObstaclePoly| {
        let mut p = p.clone();
        if !holds_at_every_height(&p.name) {
            p.height -= up;
        }
        p.bottom = p.bottom.map(|b| b - up);
        p
    };
    for (i, isl) in set.islands.iter().enumerate() {
        let every = holds_at_every_height(&isl.name);
        if !every && isl.height - up <= FACE_HEIGHT_EPS_MM {
            continue;
        }
        let mut isl = isl.clone();
        if !every {
            isl.height -= up;
        }
        out.islands.push(isl);
        out.island_central.push(set.island_central.get(i).copied().unwrap_or(true));
        out.island_keepout.push(match set.island_keepout.get(i) {
            Some(IslandKeepout::Polygon(p)) => IslandKeepout::Polygon(lower(p)),
            Some(k) => k.clone(),
            None => IslandKeepout::Circle,
        });
    }
    out.polygons = set.polygons.iter().map(lower).filter(|p| p.height > FACE_HEIGHT_EPS_MM || holds_at_every_height(&p.name)).collect();
    out
}

/// Phase 14.33.2 — islands + polygonal facing obstacles from the same authority.
pub fn facing_obstacle_set_ex(
    feature: &CamFeature,
    approach: DVec3,
    all: &[CamFeature],
    tool_diameter_mm: f64,
    brep_path: Option<&std::path::Path>,
) -> crate::cam::material_side::FacingObstacleSet {
    let approach = approach.normalize_or_zero();
    if approach.length_squared() < 1e-12 {
        return crate::cam::material_side::FacingObstacleSet::default();
    }
    let mut out = match pocket_around_face(feature, approach, all) {
        Some((pocket, _)) => obstacles_in_pocket(feature, pocket, approach, all, tool_diameter_mm, brep_path),
        None => crate::cam::material_side::facing_obstacles_from_geometry(
            feature,
            approach,
            all,
            tool_diameter_mm,
            brep_path,
        ),
    };
    // An outer part contour runs outside its outline: material of the part
    // lying wholly inside it (its top above a lower contour level, a hub on
    // the plate) cannot be reached in XY. It stays an island — rapids still
    // clear its height — tagged so it is no keep-out, no overlay disc and no
    // restriction. What overhangs the outline stays a keep-out.
    if feature.is_outer_part_contour() && feature.boundary_polyline.len() >= 3 {
        let inside: Vec<String> = all
            .iter()
            .filter(|s| inside_outer_outline(feature, s, approach))
            .map(|s| format!("{} [14.33.2]", s.name))
            .collect();
        for isl in out.islands.iter_mut() {
            if inside.contains(&isl.name) {
                isl.name = format!("{} {}", isl.name, crate::i18n::tr(INSIDE_OUTER_CONTOUR_TAG_KEY));
            }
        }
    }
    // Fail-closed circular inners when facing_geometry denies void_skip.
    let epoch = crate::cam::material_side::GeometryEpoch::from_features(all);
    let entries = crate::cam::material_side::classify_face_inners(feature, approach, all, epoch);
    for (i, (inner, entry)) in feature
        .inner_boundary_polylines
        .iter()
        .zip(entries.iter())
        .enumerate()
    {
        if inner.len() < 3 {
            continue;
        }
        let d = crate::cam::material_side::classify_facing_inner_region(
            entry,
            feature,
            approach,
            all,
            tool_diameter_mm,
            Some(inner.as_slice()),
            brep_path,
        );
        if d.void_skip || !d.emit_keepout {
            continue;
        }
        // Material the B-Rep shows over the opening is an obstacle of its own:
        // the silhouette of all above the face, up to the stock top
        // (`rough3d::free_form_obstacles`, from above). No second, coarser one.
        let shown = d.class == crate::cam::material_side::facing_geometry::FacingLocalClass::ObstacleAbove;
        let silhouette = feature.kind == FeatureKind::PlanarFace && brep_path.is_some() && feature.bounds.is_some();
        if shown && silhouette && approach.z > 0.999 {
            continue;
        }
        if let Some((c, r)) =
            crate::cam::feature_recognition::wire_poly::fit_circle_polyline(inner, 0.05)
        {
            out.islands.push(IslandObstacle {
                center_world: c,
                radius: r,
                height: 0.0,
                name: t!(
                    "validation.inner_contour",
                    n = i + 1,
                    class = facing_class_from_kind(entry.kind).label()
                ),
            });
            // Inner contour lies inside the face outline: central.
            out.island_central.push(true);
            out.island_keepout
                .push(crate::cam::material_side::IslandKeepout::Circle);
        } else {
            // Not round: its outline, at every height.
            out.polygons.push(crate::cam::toolpath_job::FacingObstaclePoly {
                name: t!("validation.inner_contour", n = i + 1, class = d.class.label()),
                height: 0.0,
                points_world: inner.clone(),
                bottom: None,
            });
        }
    }
    out
}

/// Like [`polygonal_inner_keepouts`] with approach + feature list for void classification.
///
/// Phase 14.33.1: skip/emit from the same [`classify_facing_inner_region`] authority
/// as void-skip and island keepouts (not feature-kind alone).
pub fn polygonal_inner_keepouts_ex(
    feature: &CamFeature,
    approach: DVec3,
    all: &[CamFeature],
) -> Vec<(String, Vec<DVec3>)> {
    let mut out = Vec::new();
    if all.is_empty() {
        // No geometry context → fail-closed: keep non-circular inners.
        for (i, inner) in feature.inner_boundary_polylines.iter().enumerate() {
            if inner.len() < 3 {
                continue;
            }
            if crate::cam::feature_recognition::wire_poly::fit_circle_polyline(inner, 0.05)
                .is_some()
            {
                continue;
            }
            out.push((t!("validation.inner_contour", n = i + 1, class = "Uncertain"), inner.clone()));
        }
        return out;
    }
    let epoch = crate::cam::material_side::GeometryEpoch::from_features(all);
    let entries = crate::cam::material_side::classify_face_inners(feature, approach, all, epoch);
    for (i, (inner, entry)) in feature
        .inner_boundary_polylines
        .iter()
        .zip(entries.iter())
        .enumerate()
    {
        if inner.len() < 3 {
            continue;
        }
        if crate::cam::feature_recognition::wire_poly::fit_circle_polyline(inner, 0.05).is_some() {
            continue;
        }
        let d = crate::cam::material_side::classify_facing_inner_region(
            entry,
            feature,
            approach,
            all,
            0.0,
            Some(inner.as_slice()),
            None,
        );
        // Same authority as void-skip: skip released openings; emit local shape.
        if d.void_skip && !d.emit_keepout {
            continue;
        }
        if let crate::cam::material_side::FacingKeepoutShape::Polygon { points } = &d.keepout {
            if points.len() >= 3 {
                out.push((
                    t!("validation.inner_contour", n = i + 1, class = d.class.label()),
                    points.clone(),
                ));
                continue;
            }
        }
        if d.emit_keepout || !d.void_skip {
            out.push((
                t!("validation.inner_contour", n = i + 1, class = d.class.label()),
                inner.clone(),
            ));
        }
    }
    out
}

/// Face milling / contour over a plane must not be marked Feasible when a boss
/// protrudes into the tool envelope (naive AABB path would collide).
pub fn check_islands(
    feature: &CamFeature,
    op: &CamOperation,
    all: &[CamFeature],
) -> FeasibilityReport {
    let mut report = FeasibilityReport::ok();
    let needs = matches!(
        op.kind,
        OperationKind::FaceMilling
            | OperationKind::StockClearing
            | OperationKind::AdaptiveClearing
            | OperationKind::ContourMilling
            | OperationKind::PocketMilling
    );
    if !needs {
        return report;
    }
    if !matches!(
        feature.kind,
        FeatureKind::PlanarFace | FeatureKind::Contour | FeatureKind::Pocket
    ) {
        return report;
    }

    let set = facing_obstacle_set_ex(feature, op.approach, all, 10.0, None);
    for isl in set
        .islands
        .iter()
        .enumerate()
        // Shown not to stand above the plane: no path keeps off it either.
        .filter(|(i, _)| !matches!(set.island_keepout.get(*i), Some(crate::cam::material_side::IslandKeepout::NotAbove)))
        .map(|(_, isl)| isl)
        .filter(|i| !has_inside_outer_contour_tag(&i.name))
    {
        let msg = if isl.height > 1e-3 {
            t!("validation.boss_above_face", name = isl.name, h = format!("{:.1}", isl.height))
        } else {
            t!("validation.circular_keepout", name = isl.name)
        };
        report.push(FeasibilityStatus::Limited, msg);
    }
    for (name, poly) in polygonal_inner_keepouts_ex(feature, op.approach, all) {
        report.push(
            FeasibilityStatus::Limited,
            t!("validation.polygon_keepout", name = name, n = poly.len()),
        );
    }
    // Diagnose voids (holes) — Limited only for info, not as material islands.
    for (i, class) in classify_facing_inners(feature, op.approach, all)
        .into_iter()
        .enumerate()
    {
        if class.is_void() && !matches!(class, FacingInnerClass::BossFootprint) {
            report.push(
                FeasibilityStatus::Feasible,
                t!("validation.inner_void", n = i + 1, class = class.label()),
            );
        }
    }
    report
}

/// Max tool Ø that still leaves an annular facing path around islands (mm).
/// `None` = no island constraint. `brep_path`: the part as the path asks it
/// (a conical boss is no disc of its foot).
pub fn max_facing_tool_diameter(
    feature: &CamFeature,
    approach: DVec3,
    all: &[CamFeature],
    brep_path: Option<&std::path::Path>,
) -> Option<f64> {
    use crate::cam::material_side::IslandKeepout;
    // U2: only central obstacles need an annular ring around them. Edge walls
    // (material above the plane only beside the face / on its outline) stay
    // keep-outs for path generation and 14.28, but do not limit Ø here.
    let set = facing_obstacle_set_ex(feature, approach, all, 10.0, brep_path);
    // In a pocket the cutter runs out over the edge between face and wall.
    // An open side of it is no wall: there the part's own outline at the height
    // of the face counts (2026-12-28).
    let room = pocket_around_face(feature, approach, all)
        .and_then(|(_, gap)| match brep_path.and_then(|p| gap_to_the_part(feature, approach, p)) {
            Some(seen) => Some(gap.max(seen)).filter(|g| g.is_finite()),
            None => Some(gap),
        })
        .map(|gap| (gap - 2.0 * crate::cam::toolpath_gen::keepout::KEEP_MARGIN_MM).max(0.5));
    let face_r = face_half_extent(feature, approach);
    // keep_out = boss_r + D/2 + 0.5 must stay inside face_r − D/2
    // ⇒ D < face_r − boss_r − 0.5
    // The outline the path keeps off, where there is one: a long thin wall is
    // no disc of its length (B4, 2026-12-25).
    let ring = set
        .central_islands()
        .filter_map(|(isl, keepout)| match keepout {
            IslandKeepout::NotAbove => None,
            IslandKeepout::Circle => Some(face_r - isl.radius),
            IslandKeepout::Polygon(p) => Some(gap_beside_outline(feature, approach, &p.points_world).unwrap_or(face_r - isl.radius)),
        })
        .reduce(f64::min)
        .map(|gap| (gap - 0.5).max(0.5));
    match (ring, room) {
        (Some(a), Some(b)) => Some(a.min(b)),
        (a, b) => a.or(b),
    }
}

/// Least distance of the face's outline from the part standing higher beside
/// it [mm], infinite where nothing does. `None`: not seen from above, or the
/// part's sections cannot be made.
fn gap_to_the_part(face: &CamFeature, approach: DVec3, brep: &std::path::Path) -> Option<f64> {
    use crate::cam::toolpath_gen::poly_offset::dist_point_to_poly_boundary as dist;
    /// Heights above the face looked at: just over it, then so far apart.
    const OVER_MM: f64 = 0.2;
    const STEP_MM: f64 = 2.0;
    if approach.normalize_or_zero().z < 0.999 {
        return None;
    }
    let mesh = crate::cad::calc_mesh::of_file(brep).ok()?;
    let top = mesh.vertices.iter().map(|p| p.z).fold(f64::NEG_INFINITY, f64::max);
    let z0 = face.boundary_polyline.iter().map(|p| p.z).fold(f64::NEG_INFINITY, f64::max) + OVER_MM;
    let outline: Vec<(f64, f64)> = face.boundary_polyline.iter().map(|p| (p.x, p.y)).collect();
    let mut gap = f64::INFINITY;
    let mut z = z0;
    while z < top - 0.01 {
        for ring in mesh.section(z)? {
            let ring: Vec<(f64, f64)> = ring.iter().map(|p| (p.x, p.y)).collect();
            if ring.len() < 3 {
                continue;
            }
            // Between two outlines the shortest way starts at a corner of one.
            gap = outline.iter().map(|&(x, y)| dist(x, y, &ring)).chain(ring.iter().map(|&(x, y)| dist(x, y, &outline))).fold(gap, f64::min);
        }
        z += STEP_MM;
    }
    Some(gap)
}

/// Half width of the face less that of the outline, the smaller one of the
/// two directions in the face (for a circle: the face's half width less its
/// radius). `None` without the face's bounds.
fn gap_beside_outline(feature: &CamFeature, approach: DVec3, outline: &[DVec3]) -> Option<f64> {
    let size = feature.bounds?.size() * 0.5;
    let (mut lo, mut hi) = (DVec3::splat(f64::INFINITY), DVec3::splat(f64::NEG_INFINITY));
    for p in outline {
        lo = lo.min(*p);
        hi = hi.max(*p);
    }
    let gap = size - (hi - lo) * 0.5;
    let ax = approach.normalize_or_zero().abs();
    let gap = if ax.z >= ax.x && ax.z >= ax.y {
        gap.x.min(gap.y)
    } else if ax.y >= ax.x {
        gap.x.min(gap.z)
    } else {
        gap.y.min(gap.z)
    };
    gap.is_finite().then_some(gap)
}

fn face_half_extent(feature: &CamFeature, approach: DVec3) -> f64 {
    if let Some(bb) = feature.bounds {
        let s = bb.size();
        let ax = approach.normalize_or_zero().abs();
        let (hx, hy) = if ax.z >= ax.x && ax.z >= ax.y {
            (s.x * 0.5, s.y * 0.5)
        } else if ax.y >= ax.x {
            (s.x * 0.5, s.z * 0.5)
        } else {
            (s.y * 0.5, s.z * 0.5)
        };
        return hx.min(hy).max(1.0);
    }
    feature
        .dimensions
        .primary
        .max(feature.dimensions.secondary)
        .max(2.0)
        * 0.5
}

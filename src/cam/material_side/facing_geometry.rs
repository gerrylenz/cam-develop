//! Authoritative Face-Milling local material / clearance classification (Phase 14.33.1).
//!
//! Feature kinds ([`MaterialSideKind`]) are **hints for matching only**. The facing
//! decision for a local XY region is derived from geometry vs. CutFrame `target_z`
//! (approach axis), tool radius, and margin — never from the kind name alone.
//!
//! Both Face keepout channels (void-skip mask and Island/KeepOut build) must consume
//! [`FacingRegionDecision`] from this module.

use super::entry::MaterialSideEntry;
use super::height_relation::{
    FACE_HEIGHT_EPS_MM, MaterialHeightRelation, facing_target_z, feature_axial_span,
    protrudes_into_facing, relate_axial_span, relate_feature_to_facing_plane,
};
use super::identity::GeometryEpoch;
use super::kinds::MaterialSideKind;
use crate::cam::feature::{CamFeature, FeatureKind};
use crate::cam::material_side::VOID_RADIAL_MARGIN_MM;
use glam::DVec3;
use serde::{Deserialize, Serialize};

/// Local geometric state at the facing plane for one XY region / inner / obstacle.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum FacingLocalClass {
    /// Stock material at/near the plane that Face Milling may cut.
    MillableStock,
    /// Solid above `target_z` that the tool must not collide with.
    ObstacleAbove,
    /// No solid at the plane (hole / pocket mouth / topological face opening).
    VoidOpening,
    /// Solid exists only below the plane — not an obstacle at target_z.
    ClearBelow,
    /// Not proven — fail-closed for safety-critical facing decisions.
    Uncertain,
}

impl FacingLocalClass {
    pub fn label(self) -> &'static str {
        match self {
            Self::MillableStock => "MillableStock",
            Self::ObstacleAbove => "ObstacleAbove",
            Self::VoidOpening => "VoidOpening",
            Self::ClearBelow => "ClearBelow",
            Self::Uncertain => "Uncertain",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum FacingGeomProvenance {
    TopologicalFaceInner,
    MatchedFeatureHeight,
    FeatureBroadphase,
    BrepNarrowphase,
    UncertainFailClosed,
}

impl FacingGeomProvenance {}

/// Keep-out shape in world mm (projected later into CutFrame).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub enum FacingKeepoutShape {
    /// Full disk (only when geometry proves uniform obstacle over the disk).
    Circle {
        center: DVec3,
        radius: f64,
    },
    /// Local obstacle footprint (partial intersect / irregular).
    Polygon {
        points: Vec<DVec3>,
    },
    None,
}

/// Unified decision for void-skip (Kanal 1) and keepout emit (Kanal 2).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct FacingRegionDecision {
    pub class: FacingLocalClass,
    /// Kanal 1: `true` → do not treat inner as keep-out (void / clear / millable opening).
    pub void_skip: bool,
    /// Kanal 2: emit a keep-out for path clipping.
    pub emit_keepout: bool,
    pub keepout: FacingKeepoutShape,
    pub reason: String,
    pub provenance: FacingGeomProvenance,
    pub height_relation: Option<MaterialHeightRelation>,
    pub epoch: GeometryEpoch,
}

impl FacingRegionDecision {
    fn make(
        class: FacingLocalClass,
        void_skip: bool,
        emit_keepout: bool,
        keepout: FacingKeepoutShape,
        reason: impl Into<String>,
        provenance: FacingGeomProvenance,
        height: Option<MaterialHeightRelation>,
        epoch: GeometryEpoch,
    ) -> Self {
        Self {
            class,
            void_skip,
            emit_keepout,
            keepout,
            reason: reason.into(),
            provenance,
            height_relation: height,
            epoch,
        }
    }
}

/// Sampling pitch for local intersect differentiation [mm].
/// Clamped relative to tool diameter; never unbounded.
pub fn facing_sample_pitch_mm(tool_diameter_mm: f64) -> f64 {
    let d = tool_diameter_mm.max(1.0);
    (d * 0.25).clamp(0.5, 4.0)
}

/// Classify one face-inner region for Face Milling (authoritative for both channels).
pub fn classify_facing_inner_region(
    entry: &MaterialSideEntry,
    face: &CamFeature,
    approach: DVec3,
    all: &[CamFeature],
    tool_diameter_mm: f64,
    inner_poly: Option<&[DVec3]>,
    brep_path: Option<&std::path::Path>,
) -> FacingRegionDecision {
    let epoch = entry.epoch;
    let axis = approach.normalize_or_zero();
    if axis.length_squared() < 1e-12 {
        return FacingRegionDecision::make(
            FacingLocalClass::Uncertain,
            false,
            true,
            FacingKeepoutShape::None,
            "facing_geometry: no approach",
            FacingGeomProvenance::UncertainFailClosed,
            None,
            epoch,
        );
    }
    let target_z = facing_target_z(face, axis);
    let margin = VOID_RADIAL_MARGIN_MM;
    let tool_r = (tool_diameter_mm * 0.5).max(0.0);

    // --- Matched void openings (hole / pocket): geometry is empty at the mouth ---
    // Kind labels only apply after classify matched a Hole/Pocket feature. Height of
    // the hole/pocket body itself is not an obstacle at the facing plane.
    if entry.matched_feature_id.is_some()
        && matches!(
            entry.kind,
            MaterialSideKind::ThroughHole
                | MaterialSideKind::BlindHole
                | MaterialSideKind::HoleUnknown
                | MaterialSideKind::PocketVoid
        )
    {
        // Still block if a protruding boss overlaps this opening.
        if let Some(blocker) = protruding_solid_overlapping_opening(face, entry, axis, all) {
            let shape = local_obstacle_keepout(
                face, blocker, axis, target_z, tool_r, margin, inner_poly, brep_path,
            );
            return FacingRegionDecision::make(
                FacingLocalClass::ObstacleAbove,
                true,
                !matches!(shape, FacingKeepoutShape::None),
                shape,
                format!(
                    "facing_geometry: void mouth blocked by protruding {}",
                    blocker.name
                ),
                FacingGeomProvenance::FeatureBroadphase,
                Some(MaterialHeightRelation::Intersects),
                epoch,
            );
        }
        // Nor may anything else of the part stand in it: a detail nobody
        // recognised as a boss.
        if let Some(path) = brep_path {
            let clear = brep_opening_is_clear(path, entry.position, axis, target_z, inner_poly, entry.radius_mm);
            if clear != Some(true) {
                let (class, height) = match clear {
                    None => (FacingLocalClass::Uncertain, MaterialHeightRelation::Uncertain),
                    Some(_) => (FacingLocalClass::ObstacleAbove, MaterialHeightRelation::Intersects),
                };
                return FacingRegionDecision::make(
                    class,
                    false,
                    true,
                    keepout_from_inner_or_radius(entry, inner_poly, tool_r, margin),
                    "facing_geometry: B-Rep does not show the void mouth clear → keepout",
                    FacingGeomProvenance::BrepNarrowphase,
                    Some(height),
                    epoch,
                );
            }
        }
        return FacingRegionDecision::make(
            FacingLocalClass::VoidOpening,
            true,
            false,
            FacingKeepoutShape::None,
            format!(
                "facing_geometry: matched void opening ({})",
                entry.kind.label()
            ),
            FacingGeomProvenance::MatchedFeatureHeight,
            Some(MaterialHeightRelation::EmptySpace),
            epoch,
        );
    }

    // --- Matched solid (Boss / MaterialIsland / raised PlanarFace): height is primary ---
    if let Some(mid) = entry.matched_feature_id {
        if let Some(solid) = all.iter().find(|f| f.id == mid) {
            // Only solids participate in height-obstacle logic here.
            if matches!(solid.kind, FeatureKind::Boss | FeatureKind::PlanarFace)
                || matches!(
                    entry.kind,
                    MaterialSideKind::Boss | MaterialSideKind::MaterialIsland
                )
            {
                let rel = relate_feature_to_facing_plane(face, solid, axis);
                match rel {
                    MaterialHeightRelation::FullyBelow | MaterialHeightRelation::EmptySpace => {
                        return FacingRegionDecision::make(
                            FacingLocalClass::ClearBelow,
                            true,
                            false,
                            FacingKeepoutShape::None,
                            format!(
                                "facing_geometry: matched {} → {}",
                                solid.kind.label(),
                                rel.label()
                            ),
                            FacingGeomProvenance::MatchedFeatureHeight,
                            Some(rel),
                            epoch,
                        );
                    }
                    MaterialHeightRelation::FullyAbove | MaterialHeightRelation::Intersects => {
                        let shape = local_obstacle_keepout(
                            face, solid, axis, target_z, tool_r, margin, inner_poly, brep_path,
                        );
                        let emit = !matches!(shape, FacingKeepoutShape::None);
                        return FacingRegionDecision::make(
                            FacingLocalClass::ObstacleAbove,
                            true, // mouth/foot skip; obstacle shape carries keepout
                            emit,
                            shape,
                            format!(
                                "facing_geometry: matched {} → {} (local obstacle)",
                                solid.kind.label(),
                                rel.label()
                            ),
                            if brep_path.is_some() {
                                FacingGeomProvenance::BrepNarrowphase
                            } else {
                                FacingGeomProvenance::MatchedFeatureHeight
                            },
                            Some(rel),
                            epoch,
                        );
                    }
                    MaterialHeightRelation::Uncertain => {
                        return FacingRegionDecision::make(
                            FacingLocalClass::Uncertain,
                            false,
                            true,
                            keepout_from_inner_or_radius(entry, inner_poly, tool_r, margin),
                            "facing_geometry: matched solid height Uncertain → fail-closed",
                            FacingGeomProvenance::UncertainFailClosed,
                            Some(rel),
                            epoch,
                        );
                    }
                }
            }
        }
    }

    // --- Topological face inner: opening in the milled planar face at target_z ---
    // This is geometric (wire of the face), not a feature-name guess. Still fail-closed
    // if any solid protrudes into the opening.
    if let Some(blocker) = protruding_solid_overlapping_opening(face, entry, axis, all) {
        let shape = local_obstacle_keepout(
            face, blocker, axis, target_z, tool_r, margin, inner_poly, brep_path,
        );
        return FacingRegionDecision::make(
            FacingLocalClass::ObstacleAbove,
            true,
            !matches!(shape, FacingKeepoutShape::None),
            shape,
            format!(
                "facing_geometry: face-inner opening blocked by protruding {}",
                blocker.name
            ),
            FacingGeomProvenance::FeatureBroadphase,
            Some(MaterialHeightRelation::Intersects),
            epoch,
        );
    }

    // Optional B-Rep: confirm the whole opening is empty above the plane.
    if let Some(path) = brep_path {
        match brep_opening_is_clear(path, entry.position, axis, target_z, inner_poly, entry.radius_mm) {
            Some(true) => {
                return FacingRegionDecision::make(
                    FacingLocalClass::VoidOpening,
                    true,
                    false,
                    FacingKeepoutShape::None,
                    "facing_geometry: B-Rep confirms clear above plane in opening",
                    FacingGeomProvenance::BrepNarrowphase,
                    Some(MaterialHeightRelation::EmptySpace),
                    epoch,
                );
            }
            Some(false) => {
                return FacingRegionDecision::make(
                    FacingLocalClass::ObstacleAbove,
                    false,
                    true,
                    keepout_from_inner_or_radius(entry, inner_poly, tool_r, margin),
                    "facing_geometry: B-Rep solid above plane in opening → keepout",
                    FacingGeomProvenance::BrepNarrowphase,
                    Some(MaterialHeightRelation::FullyAbove),
                    epoch,
                );
            }
            // Asked and not answered: no proof that it is clear.
            None => {
                return FacingRegionDecision::make(
                    FacingLocalClass::Uncertain,
                    false,
                    true,
                    keepout_from_inner_or_radius(entry, inner_poly, tool_r, margin),
                    "facing_geometry: B-Rep gives no answer in opening → fail-closed",
                    FacingGeomProvenance::UncertainFailClosed,
                    Some(MaterialHeightRelation::Uncertain),
                    epoch,
                );
            }
        }
    }

    // Topological inner without protruding solid match → VoidOpening (face has no material).
    if inner_poly.map(|p| p.len() >= 3).unwrap_or(false)
        || entry.radius_mm.map(|r| r > 1e-6).unwrap_or(false)
    {
        return FacingRegionDecision::make(
            FacingLocalClass::VoidOpening,
            true,
            false,
            FacingKeepoutShape::None,
            "facing_geometry: topological face-inner opening (no protruding solid)",
            FacingGeomProvenance::TopologicalFaceInner,
            Some(MaterialHeightRelation::EmptySpace),
            epoch,
        );
    }

    FacingRegionDecision::make(
        FacingLocalClass::Uncertain,
        false,
        true,
        FacingKeepoutShape::None,
        "facing_geometry: insufficient geometric evidence → fail-closed",
        FacingGeomProvenance::UncertainFailClosed,
        None,
        epoch,
    )
}

/// Obstacles for Face Milling from the same authority as void-skip.
///
/// Phase 14.33.2: polygonal Above-Plane footprints stay polygons (no Circumdisk
/// when a local contour exists). Circles only when the geometry is naturally
/// circular / secondary-cap / last-resort fallback.
#[derive(Debug, Clone, Default)]
pub struct FacingObstacleSet {
    pub islands: Vec<crate::cam::toolpath_job::IslandObstacle>,
    pub polygons: Vec<crate::cam::toolpath_job::FacingObstaclePoly>,
    /// U2 — parallel to `islands`: `true` = central obstacle (its material above
    /// the facing plane reaches strictly into the face outline, or not provable
    /// otherwise); `false` = edge wall (material above the plane only beside the
    /// face or touching its outline). Edge walls stay keep-outs for the path but
    /// do not demand an annular ring around them (tool-diameter limit).
    pub island_central: Vec<bool>,
    /// W1.3 — parallel to `islands`: how the island is kept out of the facing
    /// path. `islands` itself stays the U2 sizing / diagnosis model (circle).
    pub island_keepout: Vec<IslandKeepout>,
}

/// W1.3 — path keep-out of one obstacle in [`FacingObstacleSet::islands`].
#[derive(Debug, Clone)]
pub enum IslandKeepout {
    /// Keep the circle of the island (bosses, inner contours, fail-closed).
    Circle,
    /// Precise footprint: the obstacle face's material above the facing plane,
    /// projected along the tool axis (tool grow applied at path build).
    Polygon(crate::cam::toolpath_job::FacingObstaclePoly),
    /// Proven: no material of this face above the facing plane — no keep-out.
    NotAbove,
}

impl FacingObstacleSet {
    /// W1.3 — keep-outs for the facing path: islands that keep their circle,
    /// plus the precise planar-face polygons, plus the existing polygons.
    pub fn path_keepouts(
        &self,
    ) -> (
        Vec<crate::cam::toolpath_job::IslandObstacle>,
        Vec<crate::cam::toolpath_job::FacingObstaclePoly>,
    ) {
        let mut circles = Vec::new();
        let mut polys = Vec::new();
        for (i, isl) in self.islands.iter().enumerate() {
            match self.island_keepout.get(i) {
                Some(IslandKeepout::Polygon(p)) => polys.push(p.clone()),
                Some(IslandKeepout::NotAbove) => {}
                Some(IslandKeepout::Circle) | None => circles.push(isl.clone()),
            }
        }
        polys.extend(self.polygons.iter().cloned());
        (circles, polys)
    }

    /// Islands that constrain the tool diameter (central obstacles only).
    pub fn central_islands(
        &self,
    ) -> impl Iterator<Item = &crate::cam::toolpath_job::IslandObstacle> {
        self.islands
            .iter()
            .enumerate()
            .filter(|(i, _)| self.island_central.get(*i).copied().unwrap_or(true))
            .map(|(_, isl)| isl)
    }
}

pub fn facing_obstacles_from_geometry(
    face: &CamFeature,
    approach: DVec3,
    all: &[CamFeature],
    tool_diameter_mm: f64,
    brep_path: Option<&std::path::Path>,
) -> FacingObstacleSet {
    use crate::cam::toolpath_job::{FacingObstaclePoly, IslandObstacle};
    let axis = approach.normalize_or_zero();
    if axis.length_squared() < 1e-12 {
        return FacingObstacleSet::default();
    }
    let target_z = facing_target_z(face, axis);
    let tool_r = (tool_diameter_mm * 0.5).max(0.0);
    let margin = VOID_RADIAL_MARGIN_MM;
    let mut out = FacingObstacleSet::default();
    let diag = std::env::var_os("CAM_FACING_DIAG").is_some();

    for solid in all.iter().filter(|f| {
        f.enabled
            && f.body_id == face.body_id
            && matches!(f.kind, FeatureKind::Boss | FeatureKind::PlanarFace)
    }) {
        if solid.kind == FeatureKind::PlanarFace {
            let rel = relate_feature_to_facing_plane(face, solid, axis);
            if !rel.facing_is_obstacle() || solid.id == face.id {
                continue;
            }
            if !planar_material_reaches_target_interior(face, solid, axis) {
                continue;
            }
        } else if !protrudes_into_facing(face, solid, axis) {
            continue;
        } else if face.kind != FeatureKind::PlanarFace
            && !super::classify::lateral_overlap(face, solid, axis)
        {
            // Wall-bounded target (pocket, slot, …): its path is clipped to its own
            // outline, so a boss whose footprint does not overlap the target's
            // footprint (projected along the axis) can never be reached. Without
            // this a boss anywhere on the body became an island of every pocket.
            // Face Milling keeps every protruding boss: its path may run beyond the
            // face up to the stock silhouette.
            continue;
        }

        let shape =
            local_obstacle_keepout(face, solid, axis, target_z, tool_r, margin, None, brep_path);
        // Height unknown: 0, and the name says so — a keep-out at every
        // height (no number to retract to, the stock top decides there).
        let known = super::height_relation::protrusion_height_mm(face, solid, axis);
        let h = known.map_or(0.0, |h| h.max(FACE_HEIGHT_EPS_MM + 1e-3));
        let label = match known {
            Some(_) => solid.name.clone(),
            None => t!("validation.unknown_height", name = solid.name),
        };
        match shape {
            FacingKeepoutShape::Circle { center, radius } => {
                let material_r = (radius - tool_r - margin).max(0.5);
                if diag {
                    eprintln!(
                        "CAM_FACING_DIAG obstacle={} path={} shape=Circle r_mat={material_r:.3} h={h:.3} brep={}",
                        solid.name,
                        if brep_path.is_some() {
                            "narrow"
                        } else {
                            "broad"
                        },
                        brep_path.is_some()
                    );
                }
                out.islands.push(IslandObstacle {
                    center_world: center,
                    radius: material_r,
                    height: h,
                    name: format!("{label} [14.33.2]"),
                });
                // Bosses keep the previous (central) behaviour; planar obstacles
                // are central only when their material above the plane enters
                // the face outline (fail-closed: central when not provable).
                out.island_central.push(
                    solid.kind != FeatureKind::PlanarFace
                        || planar_material_inside_outline(face, solid, axis),
                );
                out.island_keepout
                    .push(if solid.kind == FeatureKind::PlanarFace {
                        match planar_obstacle_footprint(face, solid, axis) {
                            PlanarFootprint::NotAbove => IslandKeepout::NotAbove,
                            PlanarFootprint::Polygon {
                                points_world,
                                height,
                            } => IslandKeepout::Polygon(FacingObstaclePoly {
                                name: format!("{label} [W1.3 poly]"),
                                height,
                                points_world,
                                bottom: None,
                            }),
                            // Not robustly projectable: keep the conservative circle.
                            PlanarFootprint::Unknown => IslandKeepout::Circle,
                        }
                    } else {
                        IslandKeepout::Circle
                    });
            }
            FacingKeepoutShape::Polygon { points } => {
                if points.len() < 3 {
                    continue;
                }
                if diag {
                    eprintln!(
                        "CAM_FACING_DIAG obstacle={} path={} shape=Polygon n={} h={h:.3} brep={}",
                        solid.name,
                        if brep_path.is_some() {
                            "narrow"
                        } else {
                            "broad"
                        },
                        points.len(),
                        brep_path.is_some()
                    );
                }
                // Prefer polygon — do not collapse to Circumdisk.
                out.polygons.push(FacingObstaclePoly {
                    name: format!("{label} [14.33.2 poly]"),
                    height: h,
                    points_world: points,
                    bottom: None,
                });
            }
            FacingKeepoutShape::None => continue,
        }
    }
    out
}

/// Tolerance for "on the outline" when relating projected wires [mm].
const OUTLINE_TOUCH_TOL_MM: f64 = 0.05;

/// Whether a PlanarFace obstacle's material (outer wire minus inner wires,
/// projected along `axis`) reaches into the interior of a wall-bounded target
/// (pocket, slot, contour …).
///
/// Face-Milling targets ([`FeatureKind::PlanarFace`]) keep the previous
/// behaviour (always `true`). For wall-bounded targets the surrounding top face
/// and the part's side faces lie outside the target outline — their material
/// never enters the region the toolpath is clipped to, so a disk keep-out from
/// their AABB would only erase the whole target. Fail-closed: without usable
/// wires on either side the obstacle is kept.
fn planar_material_reaches_target_interior(
    face: &CamFeature,
    solid: &CamFeature,
    axis: DVec3,
) -> bool {
    if face.kind == FeatureKind::PlanarFace {
        return true;
    }
    planar_material_inside_outline(face, solid, axis)
}

/// Geometric core of [`planar_material_reaches_target_interior`] for any target
/// kind (U2): `true` when the obstacle face's material above the target plane,
/// projected along `axis`, reaches strictly into the target outline (vertex
/// inside, target vertex inside the material, or a proper edge crossing).
/// Material only beside the outline or touching it (within
/// `OUTLINE_TOUCH_TOL_MM`) is an edge wall → `false`. Fail-closed: without
/// usable wires on either side → `true`.
pub(crate) fn planar_material_inside_outline(
    face: &CamFeature,
    solid: &CamFeature,
    axis: DVec3,
) -> bool {
    if face.boundary_polyline.len() < 3 || solid.boundary_polyline.len() < 3 {
        return true;
    }
    let a = axis.normalize_or_zero();
    let tmp = if a.z.abs() < 0.9 { DVec3::Z } else { DVec3::X };
    let u = a.cross(tmp).normalize_or_zero();
    let v = a.cross(u).normalize_or_zero();
    let proj = |w: &[DVec3]| -> Vec<(f64, f64)> {
        let mut out: Vec<(f64, f64)> = w.iter().map(|p| (p.dot(u), p.dot(v))).collect();
        if out.len() > 1 {
            let (f, l) = (out[0], out[out.len() - 1]);
            if (f.0 - l.0).hypot(f.1 - l.1) < 1e-9 {
                out.pop();
            }
        }
        out
    };
    // Only the part of the obstacle face above the target plane can collide
    // (Phase 14.36 A): an inclined / overhanging face that dips below the
    // pocket floor inside the outline is no island there.
    let level = facing_target_z(face, a) + FACE_HEIGHT_EPS_MM;
    let above = |w: &[DVec3]| clip_polygon_above(w, a, level);
    let outer_above = above(&solid.boundary_polyline);
    if outer_above.len() < 2 {
        return false;
    }
    let target = proj(&face.boundary_polyline);
    let outer = proj(&outer_above);
    let inners: Vec<Vec<(f64, f64)>> = solid
        .inner_boundary_polylines
        .iter()
        .filter(|w| w.len() >= 3)
        .map(|w| above(w))
        .filter(|w| w.len() >= 3)
        .map(|w| proj(&w))
        .collect();
    if target.len() < 3 || outer.len() < 2 {
        return true;
    }
    let tol = OUTLINE_TOUCH_TOL_MM;
    let strictly_inside = |p: (f64, f64), poly: &[(f64, f64)]| -> bool {
        poly.len() >= 3 && ring_contains(poly, p) && ring_distance(poly, p) > tol
    };
    let strictly_outside = |p: (f64, f64), poly: &[(f64, f64)]| -> bool {
        poly.len() < 3 || (!ring_contains(poly, p) && ring_distance(poly, p) > tol)
    };
    // 1) A material vertex strictly inside the target.
    if outer.iter().any(|&p| strictly_inside(p, &target)) {
        return true;
    }
    // 2) A target vertex strictly inside the material (inside outer, outside all inners).
    if target
        .iter()
        .any(|&p| strictly_inside(p, &outer) && inners.iter().all(|h| strictly_outside(p, h)))
    {
        return true;
    }
    // 3) Proper edge crossings between the target and any material wire.
    let rings = std::iter::once(&outer).chain(inners.iter());
    for ring in rings {
        if ring.len() < 2 {
            continue;
        }
        for i in 0..target.len() {
            let (a0, a1) = (target[i], target[(i + 1) % target.len()]);
            for j in 0..ring.len() {
                let (b0, b1) = (ring[j], ring[(j + 1) % ring.len()]);
                if segments_cross_properly(a0, a1, b0, b1, tol) {
                    return true;
                }
            }
        }
    }
    false
}

/// W1.3 — material footprint of a planar obstacle face above the facing plane.
#[derive(Debug, Clone)]
pub(crate) enum PlanarFootprint {
    /// No wire point above `target + FACE_HEIGHT_EPS_MM`: cannot collide.
    NotAbove,
    /// World points whose projection along the axis is the keep-out region
    /// (before tool grow); `height` = max protrusion above the facing plane.
    Polygon {
        points_world: Vec<DVec3>,
        height: f64,
    },
    /// Missing / non-finite wire: caller keeps the conservative circle.
    Unknown,
}

/// Minimum projected area [mm²] for the exact clipped ring; below that the
/// footprint is treated as a (thickened) segment.
const FOOTPRINT_MIN_AREA_MM2: f64 = 1e-3;
/// Half width of a thickened segment footprint [mm] (tool grow comes on top).
const FOOTPRINT_SEGMENT_HALF_MM: f64 = 0.05;

/// Same clip as Phase 14.36 A2: the obstacle face's outer wire is clipped to
/// the half-space above `target + FACE_HEIGHT_EPS_MM` and projected along the
/// tool axis. Every point of the obstacle *solid* above the plane lies under
/// some boundary face above the plane (a ray along +axis must leave the solid
/// there), so the union of these face footprints covers the solid footprint.
///
/// Shape (projected): the exact clipped ring when it is simple with area; else
/// its convex hull (never smaller); else — a face seen edge-on (wall parallel
/// to the axis) — the segment thickened by `FOOTPRINT_SEGMENT_HALF_MM`. Inner
/// wires are ignored (conservative: holes stay blocked).
pub(crate) fn planar_obstacle_footprint(
    face: &CamFeature,
    solid: &CamFeature,
    axis: DVec3,
) -> PlanarFootprint {
    let a = axis.normalize_or_zero();
    if a.length_squared() < 1e-12 || solid.boundary_polyline.len() < 3 {
        return PlanarFootprint::Unknown;
    }
    if solid
        .boundary_polyline
        .iter()
        .any(|p| !p.x.is_finite() || !p.y.is_finite() || !p.z.is_finite())
    {
        return PlanarFootprint::Unknown;
    }
    let target = facing_target_z(face, a);
    let level = target + FACE_HEIGHT_EPS_MM;
    let above = clip_polygon_above(&solid.boundary_polyline, a, level);
    if above.len() < 2 {
        return PlanarFootprint::NotAbove;
    }
    let height = above
        .iter()
        .map(|p| p.dot(a) - target)
        .fold(f64::NEG_INFINITY, f64::max);
    if !(height > FACE_HEIGHT_EPS_MM) {
        return PlanarFootprint::NotAbove;
    }
    let tmp = if a.z.abs() < 0.9 { DVec3::Z } else { DVec3::X };
    let u = a.cross(tmp).normalize_or_zero();
    let v = a.cross(u).normalize_or_zero();
    let to2 = |p: &DVec3| (p.dot(u), p.dot(v));
    let to3 = |q: (f64, f64)| u * q.0 + v * q.1 + a * level;
    let ring: Vec<(f64, f64)> = above.iter().map(to2).collect();
    let area = |r: &[(f64, f64)]| -> f64 {
        let n = r.len();
        let mut s = 0.0;
        for i in 0..n {
            let (p, q) = (r[i], r[(i + 1) % n]);
            s += p.0 * q.1 - q.0 * p.1;
        }
        0.5 * s.abs()
    };
    let simple = |r: &[(f64, f64)]| -> bool {
        let n = r.len();
        for i in 0..n {
            for j in (i + 2)..n {
                if i == 0 && j == n - 1 {
                    continue;
                }
                if segments_cross_properly(r[i], r[(i + 1) % n], r[j], r[(j + 1) % n], 1e-9) {
                    return false;
                }
            }
        }
        true
    };
    if ring.len() >= 3 && area(&ring) > FOOTPRINT_MIN_AREA_MM2 && simple(&ring) {
        return PlanarFootprint::Polygon {
            points_world: above,
            height,
        };
    }
    let hull = convex_hull_2d(&ring);
    if hull.len() >= 3 && area(&hull) > FOOTPRINT_MIN_AREA_MM2 {
        return PlanarFootprint::Polygon {
            points_world: hull.into_iter().map(to3).collect(),
            height,
        };
    }
    // Edge-on face: farthest pair → thin rectangle.
    let (mut best, mut pa, mut pb) = (0.0_f64, ring[0], ring[0]);
    for i in 0..ring.len() {
        for j in (i + 1)..ring.len() {
            let d = (ring[i].0 - ring[j].0).hypot(ring[i].1 - ring[j].1);
            if d > best {
                best = d;
                pa = ring[i];
                pb = ring[j];
            }
        }
    }
    let h = FOOTPRINT_SEGMENT_HALF_MM;
    let (dx, dy) = if best > 1e-9 {
        ((pb.0 - pa.0) / best, (pb.1 - pa.1) / best)
    } else {
        (1.0, 0.0)
    };
    let (nx, ny) = (-dy * h, dx * h);
    let (ex, ey) = (dx * h, dy * h);
    let rect = [
        (pa.0 - ex + nx, pa.1 - ey + ny),
        (pb.0 + ex + nx, pb.1 + ey + ny),
        (pb.0 + ex - nx, pb.1 + ey - ny),
        (pa.0 - ex - nx, pa.1 - ey - ny),
    ];
    PlanarFootprint::Polygon {
        points_world: rect.into_iter().map(to3).collect(),
        height,
    }
}

/// Andrew monotone chain (counter-clockwise, no duplicate end point).
fn convex_hull_2d(pts: &[(f64, f64)]) -> Vec<(f64, f64)> {
    let mut p: Vec<(f64, f64)> = pts.to_vec();
    p.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    p.dedup_by(|a, b| (a.0 - b.0).abs() < 1e-12 && (a.1 - b.1).abs() < 1e-12);
    if p.len() < 3 {
        return p;
    }
    let cross = |o: (f64, f64), a: (f64, f64), b: (f64, f64)| {
        (a.0 - o.0) * (b.1 - o.1) - (a.1 - o.1) * (b.0 - o.0)
    };
    let mut lower: Vec<(f64, f64)> = Vec::new();
    for &q in &p {
        while lower.len() >= 2 && cross(lower[lower.len() - 2], lower[lower.len() - 1], q) <= 0.0 {
            lower.pop();
        }
        lower.push(q);
    }
    let mut upper: Vec<(f64, f64)> = Vec::new();
    for &q in p.iter().rev() {
        while upper.len() >= 2 && cross(upper[upper.len() - 2], upper[upper.len() - 1], q) <= 0.0 {
            upper.pop();
        }
        upper.push(q);
    }
    lower.pop();
    upper.pop();
    lower.extend(upper);
    lower
}

/// Sutherland–Hodgman clip of a (closed or open) 3D polygon to the half-space
/// `p · axis >= level`. Returns the clipped ring without a closing duplicate.
fn clip_polygon_above(poly: &[DVec3], axis: DVec3, level: f64) -> Vec<DVec3> {
    let mut pts: Vec<DVec3> = poly.to_vec();
    if pts.len() > 1 && (pts[0] - pts[pts.len() - 1]).length() < 1e-9 {
        pts.pop();
    }
    let n = pts.len();
    let mut out = Vec::with_capacity(n + 2);
    for i in 0..n {
        let cur = pts[i];
        let nxt = pts[(i + 1) % n];
        let dc = cur.dot(axis) - level;
        let dn = nxt.dot(axis) - level;
        if dc >= 0.0 {
            out.push(cur);
        }
        if (dc >= 0.0) != (dn >= 0.0) {
            let t = dc / (dc - dn);
            out.push(cur + (nxt - cur) * t);
        }
    }
    out
}

fn ring_contains(poly: &[(f64, f64)], p: (f64, f64)) -> bool {
    let n = poly.len();
    let mut inside = false;
    let mut j = n - 1;
    for i in 0..n {
        let (xi, yi) = poly[i];
        let (xj, yj) = poly[j];
        if ((yi > p.1) != (yj > p.1)) && (p.0 < (xj - xi) * (p.1 - yi) / (yj - yi) + xi) {
            inside = !inside;
        }
        j = i;
    }
    inside
}

fn ring_distance(poly: &[(f64, f64)], p: (f64, f64)) -> f64 {
    let n = poly.len();
    let mut best = f64::INFINITY;
    for i in 0..n {
        best = best.min(segment_distance(poly[i], poly[(i + 1) % n], p));
    }
    best
}

fn segment_distance(a: (f64, f64), b: (f64, f64), p: (f64, f64)) -> f64 {
    let (dx, dy) = (b.0 - a.0, b.1 - a.1);
    let len2 = dx * dx + dy * dy;
    let t = if len2 < 1e-24 {
        0.0
    } else {
        (((p.0 - a.0) * dx + (p.1 - a.1) * dy) / len2).clamp(0.0, 1.0)
    };
    (p.0 - (a.0 + t * dx)).hypot(p.1 - (a.1 + t * dy))
}

/// Interior crossing of two segments (no touching, no collinear overlap).
fn segments_cross_properly(
    a0: (f64, f64),
    a1: (f64, f64),
    b0: (f64, f64),
    b1: (f64, f64),
    tol: f64,
) -> bool {
    let cross = |o: (f64, f64), p: (f64, f64), q: (f64, f64)| {
        (p.0 - o.0) * (q.1 - o.1) - (p.1 - o.1) * (q.0 - o.0)
    };
    let la = (a1.0 - a0.0).hypot(a1.1 - a0.1);
    let lb = (b1.0 - b0.0).hypot(b1.1 - b0.1);
    if la < tol || lb < tol {
        return false;
    }
    // Signed distances (cross / length) so `tol` is in mm.
    let d1 = cross(b0, b1, a0) / lb;
    let d2 = cross(b0, b1, a1) / lb;
    let d3 = cross(a0, a1, b0) / la;
    let d4 = cross(a0, a1, b1) / la;
    ((d1 > tol && d2 < -tol) || (d1 < -tol && d2 > tol))
        && ((d3 > tol && d4 < -tol) || (d3 < -tol && d4 > tol))
}

fn keepout_from_inner_or_radius(
    entry: &MaterialSideEntry,
    inner_poly: Option<&[DVec3]>,
    tool_r: f64,
    margin: f64,
) -> FacingKeepoutShape {
    if let Some(poly) = inner_poly {
        if poly.len() >= 3 {
            return FacingKeepoutShape::Polygon {
                points: poly.to_vec(),
            };
        }
    }
    if let Some(r) = entry.radius_mm {
        return FacingKeepoutShape::Circle {
            center: entry.position,
            radius: r + tool_r + margin,
        };
    }
    FacingKeepoutShape::None
}

fn protruding_solid_overlapping_opening<'a>(
    face: &CamFeature,
    entry: &MaterialSideEntry,
    approach: DVec3,
    all: &'a [CamFeature],
) -> Option<&'a CamFeature> {
    let axis = approach.normalize_or_zero();
    let entry_r = entry.radius_mm.unwrap_or(0.0).max(0.0);
    let mut best: Option<(&CamFeature, f64)> = None;
    for solid in all
        .iter()
        .filter(|f| f.enabled && f.body_id == face.body_id && matches!(f.kind, FeatureKind::Boss))
    {
        if !protrudes_into_facing(face, solid, axis) {
            continue;
        }
        let solid_r = (solid.dimensions.primary * 0.5).max(0.5);
        let d = {
            let delta = entry.position - solid.position;
            (delta - axis * delta.dot(axis)).length()
        };
        if d <= solid_r + entry_r + 1.0 {
            let score = d;
            if best.map(|(_, s)| score < s).unwrap_or(true) {
                best = Some((solid, score));
            }
        }
    }
    best.map(|(s, _)| s)
}

/// Build a keepout for material above `target_z` — locally sampled when possible.
fn local_obstacle_keepout(
    face: &CamFeature,
    solid: &CamFeature,
    axis: DVec3,
    target_z: f64,
    tool_r: f64,
    margin: f64,
    _inner_poly: Option<&[DVec3]>,
    brep_path: Option<&std::path::Path>,
) -> FacingKeepoutShape {
    let pitch = facing_sample_pitch_mm(tool_r * 2.0);
    let grow = tool_r + margin;

    // B-Rep narrowphase: sample solid lateral footprint, keep points with hit above target_z.
    if let Some(path) = brep_path {
        if let Some(poly) = brep_obstacle_polygon(path, face, solid, axis, target_z, pitch) {
            if poly.len() >= 3 {
                return FacingKeepoutShape::Polygon { points: poly };
            }
        }
    }

    // Feature broadphase with local differentiation via sampling the AABB footprint
    // against axial span — for vertical prismatic solids this yields the full
    // footprint; for explicitly smaller top extent use secondary when present.
    let Some((lo, hi)) = feature_axial_span(solid, axis) else {
        return footprint_of_unknown_height(face, solid, axis, grow);
    };
    let rel = relate_axial_span(lo, hi, target_z, FACE_HEIGHT_EPS_MM);
    if !rel.facing_is_obstacle() {
        return FacingKeepoutShape::None;
    }

    // Partial footprint: if Intersects and solid has a clearly smaller "cap"
    // (secondary << primary), use secondary radius for the above-plane disk.
    let primary_r = (solid.dimensions.primary * 0.5).max(0.5);
    let secondary_r = (solid.dimensions.secondary * 0.5).max(0.0);
    let radius = if matches!(rel, MaterialHeightRelation::Intersects)
        && secondary_r > 1e-3
        && secondary_r + 0.5 < primary_r
    {
        // Local cap above plane — not the full boss foot.
        secondary_r + grow
    } else if matches!(rel, MaterialHeightRelation::Intersects) {
        // Sample a ring grid; without B-Rep heights are uniform → full disk, but
        // record provenance via polygon of the footprint so callers can refine.
        let samples = sample_disk_obstacle_points(solid, axis, target_z, pitch, primary_r);
        if samples.len() >= 3 && samples.len() < 16 {
            // Sparse/partial sample set → polygon (local).
            return FacingKeepoutShape::Polygon { points: samples };
        }
        primary_r + grow
    } else {
        primary_r + grow
    };

    FacingKeepoutShape::Circle {
        center: solid.position,
        radius,
    }
}

/// Keep-out of a solid whose height is unknown: its circle about its place, or
/// the one round its outline; without either everything (no path there).
fn footprint_of_unknown_height(face: &CamFeature, solid: &CamFeature, axis: DVec3, grow: f64) -> FacingKeepoutShape {
    const EVERYWHERE_MM: f64 = 1.0e5;
    let r = solid.dimensions.primary.max(solid.dimensions.secondary) * 0.5;
    let centre = if solid.position.is_finite() { Some(solid.position) } else { None };
    if let Some(center) = centre.filter(|_| r.is_finite() && r > 1e-3) {
        return FacingKeepoutShape::Circle { center, radius: r.max(0.5) + grow };
    }
    let ring = &solid.boundary_polyline;
    if ring.len() >= 3 && ring.iter().all(|p| p.is_finite()) {
        let center = ring.iter().copied().sum::<DVec3>() / ring.len() as f64;
        let radius = ring
            .iter()
            .map(|p| {
                let d = *p - center;
                (d - axis * d.dot(axis)).length()
            })
            .fold(0.5_f64, f64::max);
        return FacingKeepoutShape::Circle { center, radius: radius + grow };
    }
    FacingKeepoutShape::Circle { center: face.position, radius: EVERYWHERE_MM }
}

fn sample_disk_obstacle_points(
    solid: &CamFeature,
    axis: DVec3,
    target_z: f64,
    pitch: f64,
    radius: f64,
) -> Vec<DVec3> {
    // Build an orthonormal frame around approach.
    let a = axis.normalize_or_zero();
    let tmp = if a.z.abs() < 0.9 { DVec3::Z } else { DVec3::X };
    let x = a.cross(tmp).normalize_or_zero();
    let y = a.cross(x).normalize_or_zero();
    let Some((_lo, hi)) = feature_axial_span(solid, a) else {
        return Vec::new();
    };
    if hi <= target_z + FACE_HEIGHT_EPS_MM {
        return Vec::new();
    }
    let mut pts = Vec::new();
    let n = ((radius * 2.0) / pitch).ceil().max(1.0) as i32;
    let n = n.min(12); // hard cap — no unbounded sampling
    for ix in -n..=n {
        for iy in -n..=n {
            let lx = ix as f64 * pitch;
            let ly = iy as f64 * pitch;
            if lx * lx + ly * ly > radius * radius + 1e-6 {
                continue;
            }
            let p = solid.position + x * lx + y * ly;
            // Without B-Rep, entire disk above plane is obstacle when hi > target.
            pts.push(p);
        }
    }
    pts
}

fn brep_obstacle_polygon(
    path: &std::path::Path,
    face: &CamFeature,
    solid: &CamFeature,
    axis: DVec3,
    target_z: f64,
    pitch: f64,
) -> Option<Vec<DVec3>> {
    use crate::cad::occt_cyl::brep_project_along_axis;
    let a = axis.normalize_or_zero();
    let tmp = if a.z.abs() < 0.9 { DVec3::Z } else { DVec3::X };
    let x = a.cross(tmp).normalize_or_zero();
    let y = a.cross(x).normalize_or_zero();
    let radius = (solid.dimensions.primary * 0.5).max(0.5);
    // M74: the grid must span the whole footprint. With at most ±10 steps a
    // fine pitch covered only part of it (Ø44 boss → r ≤ 15): the keep-out
    // was too small and facing rows ran onto the boss.
    let pitch = pitch.max(radius / 10.0);
    let n = (radius / pitch).ceil().max(1.0) as i32;
    let mut seeds = Vec::new();
    for ix in -n..=n {
        for iy in -n..=n {
            let lx = ix as f64 * pitch;
            let ly = iy as f64 * pitch;
            if lx * lx + ly * ly > radius * radius + 1e-6 {
                continue;
            }
            // Seed from above the face toward −approach.
            let p = solid.position + x * lx + y * ly + a * 50.0;
            seeds.push(p);
        }
    }
    if seeds.is_empty() {
        return None;
    }
    let hits = brep_project_along_axis(path, &seeds, -a).ok()?;
    let mut above = Vec::new();
    // No answer over the solid's own extent: taken for material above.
    let own = |p: DVec3| {
        solid.bounds.is_none_or(|b| {
            let (c, h) = (b.center(), b.size() * 0.5);
            let d = p - c;
            [x, y].iter().all(|e| d.dot(*e).abs() <= h.x * e.x.abs() + h.y * e.y.abs() + h.z * e.z.abs())
        })
    };
    if hits.len() != seeds.len() {
        return None;
    }
    for (h, seed) in hits.iter().zip(&seeds) {
        if !h.ok || !h.point.is_finite() {
            if own(*seed) {
                above.push(*seed - a * (seed.dot(a) - facing_target_z(face, a)));
            }
            continue;
        }
        let hz = h.point.dot(a);
        if hz > target_z + FACE_HEIGHT_EPS_MM {
            // Project hit to face plane for keepout ring.
            let on_plane = h.point - a * (hz - facing_target_z(face, a));
            above.push(on_plane);
        }
    }
    if above.len() < 3 {
        return None;
    }
    // M74: outline = convex hull of every hit above the plane, grown by one
    // grid pitch (the true edge may lie up to a pitch beyond the last hit).
    // Was: all hits (interior ones too) sorted by angle → a zig-zag polygon
    // that missed parts of the footprint. A hull is conservative (never
    // smaller than the material); keep-outs err on the safe side.
    let origin = above[0];
    let pts2: Vec<(f64, f64)> = above
        .iter()
        .map(|p| ((*p - origin).dot(x), (*p - origin).dot(y)))
        .collect();
    let hull = convex_hull_2d(&pts2);
    if hull.len() < 3 {
        return None;
    }
    let cx = hull.iter().map(|p| p.0).sum::<f64>() / hull.len() as f64;
    let cy = hull.iter().map(|p| p.1).sum::<f64>() / hull.len() as f64;
    let plane_off = a * (facing_target_z(face, a) - origin.dot(a));
    let ring = hull
        .iter()
        .map(|&(u, v)| {
            let (du, dv) = (u - cx, v - cy);
            let l = du.hypot(dv).max(1e-9);
            let (u2, v2) = (u + du / l * pitch, v + dv / l * pitch);
            origin + x * u2 + y * v2 + plane_off
        })
        .collect();
    Some(ring)
}


/// Nothing of the B-Rep stands above the plane `target_z` over the opening
/// (`outline`, else the circle about `center`): every triangle of its
/// tessellation is looked at, and a ray along the axis through the centre
/// tells whether a surface is missing. `None`: the B-Rep gives no
/// answer (unreadable, not tessellated, a surface missing on the ray). (Until 2026-12-24 the
/// nearest point of the B-Rep to a place a little above the plane: a tower
/// over the opening was farther away than its floor, and no answer counted as
/// clear; then a ray through the centre alone: a rib beside it was missed.)
fn brep_opening_is_clear(
    path: &std::path::Path,
    center: DVec3,
    axis: DVec3,
    target_z: f64,
    outline: Option<&[DVec3]>,
    radius: Option<f64>,
) -> Option<bool> {
    let a = axis.normalize_or_zero();
    if !center.is_finite() || !target_z.is_finite() || a.length_squared() < 0.5 {
        return None;
    }
    let tris = opening_triangles(path)?;
    let tmp = if a.z.abs() < 0.9 { DVec3::Z } else { DVec3::X };
    let u = a.cross(tmp).normalize_or_zero();
    let v = a.cross(u);
    // Off the centre by a hair: not along an edge of the tessellation.
    let (cu, cv) = (center.dot(u) + 1.234e-5, center.dot(v) + 2.345e-5);
    let hits: Vec<f64> = tris.iter().filter_map(|t| {
        let p = t.map(|p| (p.dot(u) - cu, p.dot(v) - cv, p.dot(a)));
        let w = |i: usize, j: usize| p[i].0 * p[j].1 - p[i].1 * p[j].0;
        let (w0, w1, w2) = (w(1, 2), w(2, 0), w(0, 1));
        let sum = w0 + w1 + w2;
        let inside = (w0 >= 0.0 && w1 >= 0.0 && w2 >= 0.0) || (w0 <= 0.0 && w1 <= 0.0 && w2 <= 0.0);
        (inside && sum.abs() > 1e-14).then(|| (w0 * p[0].2 + w1 * p[1].2 + w2 * p[2].2) / sum)
    }).collect();
    let limit = target_z + FACE_HEIGHT_EPS_MM;
    let circle = |r: f64| (0..32).map(|k| (k as f64 * std::f64::consts::TAU / 32.0).sin_cos()).map(|(s, c)| (cu + r * c, cv + r * s)).collect();
    let region: Vec<(f64, f64)> = match (outline.filter(|o| o.len() >= 3), radius.filter(|r| *r > 1e-6)) {
        (Some(o), _) => o.iter().map(|p| (p.dot(u), p.dot(v))).collect(),
        (None, Some(r)) => circle(r),
        _ => Vec::new(),
    };
    let above = hits.iter().any(|z| *z > limit) || (!region.is_empty() && anything_over(&tris, (u, v, a), limit, &region));
    if std::env::var_os("CAM_FACING_DIAG").is_some() {
        eprintln!("CAM_FACING_DIAG opening at {center} plane {target_z:.3} meets {hits:?}");
    }
    // An odd number of surfaces: one is missing on this line.
    if !above && hits.len() % 2 == 1 {
        return None;
    }
    Some(!above)
}

/// Does a triangle reach above `limit` (along the third of `frame`) over
/// the outline `region` (in the first two)? What touches the outline alone, the
/// wall round the opening, does not count.
fn anything_over(tris: &[[DVec3; 3]], (u, v, a): (DVec3, DVec3, DVec3), limit: f64, region: &[(f64, f64)]) -> bool {
    /// The walls of a round opening run in chords beside its outline.
    const RIM_MM: f64 = 0.12;
    const STEP_MM: f64 = 0.1;
    let n = region.len();
    let edges = || (0..n).map(|i| (region[i], region[(i + 1) % n]));
    let bounds = region.iter().fold((f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY), |b, p| {
        (b.0.min(p.0), b.1.min(p.1), b.2.max(p.0), b.3.max(p.1))
    });
    let within = |x: f64, y: f64| {
        x > bounds.0
            && x < bounds.2
            && y > bounds.1
            && y < bounds.3
            && edges().fold(false, |ins, (p, q)| ins != ((p.1 > y) != (q.1 > y) && x < p.0 + (y - p.1) * (q.0 - p.0) / (q.1 - p.1)))
            && edges().all(|(p, q)| {
                let (dx, dy) = (q.0 - p.0, q.1 - p.1);
                let t = (((x - p.0) * dx + (y - p.1) * dy) / (dx * dx + dy * dy).max(1e-18)).clamp(0.0, 1.0);
                (x - p.0 - t * dx).hypot(y - p.1 - t * dy) > RIM_MM
            })
    };
    // Places inside the outline: for a face that covers it all, whose own
    // edges lie outside.
    let inner: Vec<(f64, f64)> = edges()
        .flat_map(|(p, q)| {
            let (dx, dy) = (q.0 - p.0, q.1 - p.1);
            let l = dx.hypot(dy).max(1e-9);
            let (mx, my, s) = ((p.0 + q.0) * 0.5, (p.1 + q.1) * 0.5, 1.5 * RIM_MM / l);
            [(mx - dy * s, my + dx * s), (mx + dy * s, my - dx * s)]
        })
        .filter(|p| within(p.0, p.1))
        .collect();
    tris.iter().any(|t| {
        let p = t.map(|p| DVec3::new(p.dot(u), p.dot(v), p.dot(a)));
        // The part of the triangle above the limit.
        let mut top: Vec<DVec3> = Vec::with_capacity(4);
        for i in 0..3 {
            let (b, c) = (p[i], p[(i + 1) % 3]);
            if b.z > limit {
                top.push(b);
            }
            if (b.z > limit) != (c.z > limit) {
                top.push(b + (c - b) * ((limit - b.z) / (c.z - b.z)));
            }
        }
        if top.len() < 3 {
            return false;
        }
        let off = |f: fn(f64, f64) -> f64, i: usize, start: f64| top.iter().map(|p| p[i]).fold(start, f);
        if off(f64::max, 0, f64::NEG_INFINITY) <= bounds.0
            || off(f64::min, 0, f64::INFINITY) >= bounds.2
            || off(f64::max, 1, f64::NEG_INFINITY) <= bounds.1
            || off(f64::min, 1, f64::INFINITY) >= bounds.3
        {
            return false;
        }
        let m = top.len();
        let on_edges = (0..m).any(|i| {
            let (b, c) = (top[i], top[(i + 1) % m]);
            let k = ((c - b).truncate().length() / STEP_MM).ceil().clamp(1.0, 20_000.0) as usize;
            (0..=k).map(|j| b + (c - b) * (j as f64 / k as f64)).any(|q| within(q.x, q.y))
        });
        on_edges
            || inner.iter().any(|&(x, y)| {
                let side = |i: usize| {
                    let (b, c) = (top[i], top[(i + 1) % m]);
                    (c.x - b.x) * (y - b.y) - (c.y - b.y) * (x - b.x)
                };
                (0..m).all(|i| side(i) > 0.0) || (0..m).all(|i| side(i) < 0.0)
            })
    })
}

/// Triangles of a B-Rep file for [`brep_opening_is_clear`]; the last file is
/// kept (every opening of a face asks the same one).
fn opening_triangles(path: &std::path::Path) -> Option<std::sync::Arc<Vec<[DVec3; 3]>>> {
    type Kept = (std::path::PathBuf, u64, std::time::SystemTime, std::sync::Arc<Vec<[DVec3; 3]>>);
    static LAST: std::sync::Mutex<Option<Kept>> = std::sync::Mutex::new(None);
    let meta = std::fs::metadata(path).ok()?;
    let (len, time) = (meta.len(), meta.modified().ok()?);
    if let Ok(last) = LAST.lock() {
        if let Some(k) = last.as_ref().filter(|k| k.0 == path && k.1 == len && k.2 == time) {
            return Some(k.3.clone());
        }
    }
    let flat = crate::cad::occt_cyl::mesh_brep_faces_raw(path, 0.1, 0.3, false, true, -1);
    let mesh = crate::cam::face_mapped_mesh::decode_bridge_mesh(&flat).ok()?;
    let mut tris = Vec::new();
    for f in &mesh.faces {
        for t in &f.raw_triangles {
            let get = |i: i64| usize::try_from(i - 1).ok().and_then(|i| f.nodes.get(i)).copied().filter(|p| p.is_finite());
            tris.push([get(t[0])?, get(t[1])?, get(t[2])?]);
        }
    }
    if tris.is_empty() {
        return None;
    }
    let tris = std::sync::Arc::new(tris);
    if let Ok(mut last) = LAST.lock() {
        *last = Some((path.to_path_buf(), len, time, tris.clone()));
    }
    Some(tris)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cam::feature::FeatureDimensions;
    use crate::geometry::bounding_box::Aabb;
    use crate::scene::object_id::{BodyId, FaceId, FeatureId};
    use glam::dvec3;

    fn face_z(z: f64) -> CamFeature {
        CamFeature::planar_face(
            FeatureId(1),
            "face",
            BodyId(1),
            FaceId(1),
            dvec3(0.0, 0.0, z),
            DVec3::Z,
            100.0,
            Some(Aabb {
                min: dvec3(-50.0, -50.0, z - 0.5),
                max: dvec3(50.0, 50.0, z + 0.5),
            }),
            1.0,
        )
    }

    #[test]
    fn below_boss_is_clear_below() {
        let face = face_z(10.0);
        let boss = CamFeature::boss(
            FeatureId(2),
            "b",
            BodyId(1),
            vec![FaceId(2)],
            dvec3(0.0, 0.0, 4.0),
            DVec3::Z,
            20.0,
            20.0,
            8.0,
            Some(Aabb {
                min: dvec3(-10.0, -10.0, 0.0),
                max: dvec3(10.0, 10.0, 8.0),
            }),
            0.95,
        );
        let entry = MaterialSideEntry {
            id: crate::cam::material_side::MaterialSideId("t-below".into()),
            kind: MaterialSideKind::MaterialIsland,
            status: super::super::kinds::MaterialSideStatus::Confirmed,
            provenance: super::super::kinds::MaterialSideProvenance::BossFeature,
            parent_feature_id: face.id,
            matched_feature_id: Some(boss.id),
            position: dvec3(0.0, 0.0, 10.0),
            axis: Some(DVec3::Z),
            radius_mm: Some(10.0),
            diameter_mm: Some(20.0),
            free_radii_mm: vec![],
            proven_depth_mm: Some(8.0),
            confidence: 1.0,
            epoch: GeometryEpoch(1),
            notes: vec![],
        };
        let d = classify_facing_inner_region(
            &entry,
            &face,
            DVec3::Z,
            &[face.clone(), boss],
            10.0,
            None,
            None,
        );
        assert!(d.void_skip);
        assert!(!d.emit_keepout);
        assert_eq!(d.class, FacingLocalClass::ClearBelow);
    }

    #[test]
    fn above_boss_emits_obstacle() {
        let face = face_z(10.0);
        let boss = CamFeature::boss(
            FeatureId(2),
            "hub",
            BodyId(1),
            vec![FaceId(2)],
            dvec3(0.0, 0.0, 16.0),
            DVec3::Z,
            24.0,
            24.0,
            12.0,
            Some(Aabb {
                min: dvec3(-12.0, -12.0, 10.0),
                max: dvec3(12.0, 12.0, 22.0),
            }),
            0.95,
        );
        let entry = MaterialSideEntry {
            id: crate::cam::material_side::MaterialSideId("t-above".into()),
            kind: MaterialSideKind::Boss,
            status: super::super::kinds::MaterialSideStatus::Confirmed,
            provenance: super::super::kinds::MaterialSideProvenance::BossFeature,
            parent_feature_id: face.id,
            matched_feature_id: Some(boss.id),
            position: dvec3(0.0, 0.0, 10.0),
            axis: Some(DVec3::Z),
            radius_mm: Some(12.0),
            diameter_mm: Some(24.0),
            free_radii_mm: vec![],
            proven_depth_mm: Some(12.0),
            confidence: 1.0,
            epoch: GeometryEpoch(1),
            notes: vec![],
        };
        let d = classify_facing_inner_region(
            &entry,
            &face,
            DVec3::Z,
            &[face.clone(), boss],
            10.0,
            None,
            None,
        );
        assert!(d.void_skip); // foot skip
        assert!(d.emit_keepout);
        assert_eq!(d.class, FacingLocalClass::ObstacleAbove);
    }

    #[test]
    fn intersect_with_smaller_secondary_uses_cap_radius() {
        let face = face_z(10.0);
        let mut boss = CamFeature::boss(
            FeatureId(2),
            "step",
            BodyId(1),
            vec![FaceId(2)],
            dvec3(0.0, 0.0, 12.0),
            DVec3::Z,
            40.0, // primary foot
            16.0, // secondary = cap
            8.0,
            Some(Aabb {
                min: dvec3(-20.0, -20.0, 5.0),
                max: dvec3(20.0, 20.0, 15.0),
            }),
            0.95,
        );
        // Ensure secondary is stored
        boss.dimensions = FeatureDimensions {
            primary: 40.0,
            secondary: 16.0,
            depth: 8.0,
        };
        let shape = local_obstacle_keepout(&face, &boss, DVec3::Z, 10.0, 5.0, 0.75, None, None);
        match shape {
            FacingKeepoutShape::Circle { radius, .. } => {
                // cap 8 + tool 5 + margin 0.75 = 13.75; full would be 20+5+0.75=25.75
                assert!(
                    radius < 18.0,
                    "intersect+smaller secondary must not use full primary keepout r={radius}"
                );
            }
            FacingKeepoutShape::Polygon { points } => {
                assert!(points.len() >= 3);
            }
            FacingKeepoutShape::None => panic!("expected keepout"),
        }
    }

    fn boss_at(id: u64, x: f64, y: f64) -> CamFeature {
        CamFeature::boss(
            FeatureId(id),
            format!("boss{id}"),
            BodyId(1),
            vec![FaceId(id)],
            dvec3(x, y, 13.0),
            DVec3::Z,
            10.0,
            10.0,
            6.0,
            Some(Aabb {
                min: dvec3(x - 5.0, y - 5.0, 10.0),
                max: dvec3(x + 5.0, y + 5.0, 16.0),
            }),
            0.95,
        )
    }

    fn pocket_floor_z10() -> CamFeature {
        let mut p = CamFeature::pocket(
            FeatureId(10),
            "pocket",
            BodyId(1),
            FaceId(10),
            dvec3(0.0, 0.0, 10.0),
            DVec3::Z,
            40.0,
            30.0,
            10.0,
            Some(Aabb {
                min: dvec3(-20.0, -15.0, 10.0),
                max: dvec3(20.0, 15.0, 10.0),
            }),
            0.9,
        );
        p.boundary_polyline = vec![
            dvec3(-20.0, -15.0, 10.0),
            dvec3(20.0, -15.0, 10.0),
            dvec3(20.0, 15.0, 10.0),
            dvec3(-20.0, 15.0, 10.0),
            dvec3(-20.0, -15.0, 10.0),
        ];
        p
    }

    fn island_names(set: &FacingObstacleSet) -> Vec<String> {
        set.islands.iter().map(|i| i.name.clone()).collect()
    }

    #[test]
    fn pocket_gets_only_bosses_inside_its_footprint() {
        let pocket = pocket_floor_z10();
        let inside = boss_at(2, 0.0, 0.0);
        let outside = boss_at(3, 60.0, 0.0);
        let all = vec![pocket.clone(), inside, outside];
        let set = facing_obstacles_from_geometry(&pocket, DVec3::Z, &all, 6.0, None);
        let names = island_names(&set);
        assert!(names.iter().any(|n| n.starts_with("boss2")), "{names:?}");
        assert!(!names.iter().any(|n| n.starts_with("boss3")), "{names:?}");
    }

    #[test]
    fn facing_keeps_protruding_boss_beside_the_face() {
        // Face Milling may run beyond the face up to the stock silhouette: a
        // protruding boss next to the face stays an obstacle.
        let face = face_z(10.0);
        let beside = boss_at(4, 60.0, 0.0);
        let all = vec![face.clone(), beside];
        let set = facing_obstacles_from_geometry(&face, DVec3::Z, &all, 6.0, None);
        let names = island_names(&set);
        assert!(names.iter().any(|n| n.starts_with("boss4")), "{names:?}");
    }

    fn inclined_face(id: u64, z_at_x0: f64, z_at_x1: f64) -> CamFeature {
        // Planar face over x 0..40, y -10..10, linear in x from z_at_x0 to z_at_x1.
        let poly = vec![
            dvec3(0.0, -10.0, z_at_x0),
            dvec3(40.0, -10.0, z_at_x1),
            dvec3(40.0, 10.0, z_at_x1),
            dvec3(0.0, 10.0, z_at_x0),
            dvec3(0.0, -10.0, z_at_x0),
        ];
        let lo = z_at_x0.min(z_at_x1);
        let hi = z_at_x0.max(z_at_x1);
        let mut f = CamFeature::planar_face(
            FeatureId(id),
            format!("schraeg{id}"),
            BodyId(1),
            FaceId(id),
            dvec3(20.0, 0.0, 0.5 * (lo + hi)),
            dvec3(-(z_at_x1 - z_at_x0), 0.0, 40.0).normalize(),
            40.0,
            Some(Aabb {
                min: dvec3(0.0, -10.0, lo),
                max: dvec3(40.0, 10.0, hi),
            }),
            1.0,
        );
        f.boundary_polyline = poly;
        f
    }

    #[test]
    fn inclined_face_below_floor_inside_outline_is_no_island() {
        // Pocket floor z=10 over x -20..20. Face dips to z=6 inside the outline
        // and only rises above the floor at x > 25 (outside the pocket).
        let pocket = pocket_floor_z10();
        let face = inclined_face(5, 6.0, 14.0); // z>10.35 only for x > ~21.7
        let all = vec![pocket.clone(), face];
        let set = facing_obstacles_from_geometry(&pocket, DVec3::Z, &all, 6.0, None);
        assert!(
            set.islands.is_empty() && set.polygons.is_empty(),
            "{:?}",
            island_names(&set)
        );
    }

    #[test]
    fn inclined_face_above_floor_inside_outline_stays_island() {
        // Same face shifted up: above the floor already well inside the outline.
        let pocket = pocket_floor_z10();
        let face = inclined_face(6, 11.0, 19.0);
        let all = vec![pocket.clone(), face];
        let set = facing_obstacles_from_geometry(&pocket, DVec3::Z, &all, 6.0, None);
        assert!(!(set.islands.is_empty() && set.polygons.is_empty()));
    }
}

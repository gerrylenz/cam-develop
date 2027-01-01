//! Phase 14.31 — PocketRegion from job polylines + islands (AABB = broadphase only).

use crate::geometry::portable::PlaneLength;
use crate::geometry::polygon;
use crate::cam::geometry_snapshot::SessionDerivationSeq;
use crate::cam::toolpath_job::{FacingObstaclePoly, IslandObstacle, ToolpathJobSpec};
use crate::geometry::bounding_box::Aabb;
use glam::DVec3;

#[derive(Debug, Clone)]
pub struct PocketIsland {
    pub center: DVec3,
    /// Radius of the circle; with an outline that of the circle round it.
    pub radius: f64,
    pub height: f64,
    pub name: String,
    /// World XY outline of an island that is no circle (B3, 2026-12-25).
    pub outline: Option<Vec<(f64, f64)>>,
}

impl PocketIsland {
    fn circle(i: &IslandObstacle) -> Self {
        Self { center: i.center_world, radius: i.radius, height: i.height, name: i.name.clone(), outline: None }
    }

    /// The outline of an obstacle the path keeps off; `None` for one that does
    /// not stand above the floor (as in the path's keep-outs).
    fn polygon(p: &FacingObstaclePoly) -> Option<Self> {
        let stands = p.height > crate::cam::material_side::FACE_HEIGHT_EPS_MM || crate::cam::validation::holds_at_every_height(&p.name);
        if !stands || p.points_world.len() < 3 {
            return None;
        }
        let center = p.points_world.iter().copied().sum::<DVec3>() / p.points_world.len() as f64;
        let radius = p.points_world.iter().map(|q| (q.x - center.x).plane_len(q.y - center.y)).fold(0.0, f64::max);
        Some(Self {
            center,
            radius,
            height: p.height,
            name: p.name.clone(),
            outline: Some(p.points_world.iter().map(|q| (q.x, q.y)).collect()),
        })
    }

    /// The islands of a pocket: circles and outlines.
    fn all(circles: &[IslandObstacle], polygons: &[FacingObstaclePoly]) -> Vec<Self> {
        circles.iter().map(Self::circle).chain(polygons.iter().filter_map(Self::polygon)).collect()
    }

    /// Distance of a world XY point from the island, negative inside; not
    /// finite when its geometry is not.
    pub fn distance(&self, x: f64, y: f64) -> f64 {
        let Some(ring) = &self.outline else {
            return (x - self.center.x).plane_len(y - self.center.y) - self.radius;
        };
        if ring.iter().any(|p| !p.0.is_finite() || !p.1.is_finite()) {
            return f64::NAN;
        }
        let d = super::stock::ring_boundary_distance(ring, x, y);
        if polygon::contains(ring, (x, y)) { -d } else { d }
    }
}

#[derive(Debug, Clone)]
#[cfg_attr(not(test), allow(dead_code))]
pub struct PocketRegion {
    /// Outer boundary in world mm (closed preferred). Empty → bounds fallback flagged.
    pub outer_polyline: Vec<DVec3>,
    pub islands: Vec<PocketIsland>,
    pub approach: DVec3,
    /// Broadphase only — never sole geometric authority.
    pub broadphase_aabb: Aabb,
    pub derivation_seq: SessionDerivationSeq,
    /// True when outer came from real polyline, not invented from AABB.
    pub boundary_from_polyline: bool,
    pub classification_notes: Vec<String>,
}

impl PocketRegion {
    pub fn from_job(job: &ToolpathJobSpec, seq: SessionDerivationSeq) -> Self {
        let mut notes = Vec::new();
        let poly = job.feature.boundary_polyline.clone();
        let boundary_from_polyline = poly.len() >= 3;
        if !boundary_from_polyline {
            notes.push(t!("pocket.region.no_outer").into());
        }
        let islands = PocketIsland::all(&job.islands, &job.facing_obstacle_polys);
        for isl in &islands {
            notes.push(t!(
                "pocket.region.island",
                name = isl.name,
                r = format!("{:.2}", isl.radius),
                h = format!("{:.2}", isl.height)
            ));
        }
        let broadphase_aabb = if let Some(bb) = job.feature.bounds {
            bb
        } else if boundary_from_polyline {
            aabb_from_poly(&poly)
        } else {
            // Synthetic primary×secondary box around feature position (broadphase).
            let hx = job.feature.primary * 0.5;
            let hy = job.feature.secondary.max(job.feature.primary) * 0.5;
            let c = job.feature.position;
            Aabb {
                min: DVec3::new(c.x - hx, c.y - hy, c.z - job.depth.max(job.feature.depth)),
                max: DVec3::new(c.x + hx, c.y + hy, c.z + 1.0),
            }
        };
        Self {
            outer_polyline: poly,
            islands,
            approach: job.approach.normalize_or_zero(),
            broadphase_aabb,
            derivation_seq: seq,
            boundary_from_polyline,
            classification_notes: notes,
        }
    }

    /// Planning-time region from a recognized pocket feature and its islands
    /// (the same obstacle set as the job's). Phase 14.36 C.
    pub fn from_feature(
        feature: &crate::cam::feature::CamFeature,
        islands: &[IslandObstacle],
        polygons: &[FacingObstaclePoly],
        approach: DVec3,
    ) -> Self {
        let poly = feature.boundary_polyline.clone();
        let boundary_from_polyline = poly.len() >= 3;
        let broadphase_aabb = if let Some(bb) = feature.bounds {
            bb
        } else if boundary_from_polyline {
            aabb_from_poly(&poly)
        } else {
            let hx = feature.dimensions.primary * 0.5;
            let hy = feature.dimensions.secondary.max(feature.dimensions.primary) * 0.5;
            let c = feature.position;
            Aabb {
                min: DVec3::new(c.x - hx, c.y - hy, c.z - feature.dimensions.depth),
                max: DVec3::new(c.x + hx, c.y + hy, c.z + 1.0),
            }
        };
        Self {
            outer_polyline: poly,
            islands: PocketIsland::all(islands, polygons),
            approach: approach.normalize_or_zero(),
            broadphase_aabb,
            derivation_seq: SessionDerivationSeq(0),
            boundary_from_polyline,
            classification_notes: Vec::new(),
        }
    }

    /// The region an operation works that leaves `by` on walls and islands
    /// for a later one (in the region's own plane). Where the outline falls
    /// apart or vanishes the region stays as it is.
    pub fn without_allowance(mut self, by: f64) -> Self {
        use crate::cam::toolpath_gen::offset_closed_xy_inward_multi_miter as inward;
        if by <= 1e-9 || self.outer_polyline.len() < 3 {
            return self;
        }
        let z = self.outer_polyline[0].z;
        let ring: Vec<(f64, f64)> = self.outer_polyline.iter().map(|p| (p.x, p.y)).collect();
        let [inner] = &inward(&ring, -by)[..] else { return self };
        if inner.len() < 3 {
            return self;
        }
        self.outer_polyline = inner.iter().map(|p| DVec3::new(p.0, p.1, z)).collect();
        // (Circles only: an island's outline keeps the allowance counted.)
        for i in self.islands.iter_mut().filter(|i| i.outline.is_none()) {
            i.radius += by;
        }
        self
    }

    pub fn contains_xy_approx(&self, p: DVec3) -> bool {
        let bb = &self.broadphase_aabb;
        p.x >= bb.min.x && p.x <= bb.max.x && p.y >= bb.min.y && p.y <= bb.max.y
    }
}

fn aabb_from_poly(pts: &[DVec3]) -> Aabb {
    let mut min = pts[0];
    let mut max = pts[0];
    for p in pts.iter().skip(1) {
        min = min.min(*p);
        max = max.max(*p);
    }
    Aabb { min, max }
}

//! Phase 14.31 — PocketRegion from job polylines + islands (AABB = broadphase only).

use crate::cam::material_side::GeometryEpoch;
use crate::cam::toolpath_job::{IslandObstacle, ToolpathJobSpec};
use crate::geometry::bounding_box::Aabb;
use glam::DVec3;

#[derive(Debug, Clone)]
pub struct PocketIsland {
    pub center: DVec3,
    pub radius: f64,
    pub height: f64,
    pub name: String,
}

#[derive(Debug, Clone)]
pub struct PocketRegion {
    /// Outer boundary in world mm (closed preferred). Empty → bounds fallback flagged.
    pub outer_polyline: Vec<DVec3>,
    pub islands: Vec<PocketIsland>,
    pub depth_mm: f64,
    pub approach: DVec3,
    /// Broadphase only — never sole geometric authority.
    pub broadphase_aabb: Aabb,
    pub geometry_epoch: GeometryEpoch,
    /// True when outer came from real polyline, not invented from AABB.
    pub boundary_from_polyline: bool,
    pub classification_notes: Vec<String>,
}

impl PocketRegion {
    pub fn from_job(job: &ToolpathJobSpec, epoch: GeometryEpoch) -> Self {
        let mut notes = Vec::new();
        let poly = job.feature.boundary_polyline.clone();
        let boundary_from_polyline = poly.len() >= 3;
        if !boundary_from_polyline {
            notes.push(
                "Keine Outer-Polyline — Broadphase aus Feature-Bounds/Primary (nicht als exakte Kontur)"
                    .into(),
            );
        }
        let islands: Vec<_> = job
            .islands
            .iter()
            .map(|i: &IslandObstacle| PocketIsland {
                center: i.center_world,
                radius: i.radius,
                height: i.height,
                name: i.name.clone(),
            })
            .collect();
        for isl in &islands {
            notes.push(format!(
                "Insel/Boss '{}' r={:.2} h={:.2} — Keepout, kein Pocket-Material",
                isl.name, isl.radius, isl.height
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
            depth_mm: job.depth.max(job.feature.depth).max(0.2),
            approach: job.approach.normalize_or_zero(),
            broadphase_aabb,
            geometry_epoch: epoch,
            boundary_from_polyline,
            classification_notes: notes,
        }
    }

    /// Planning-time region from a recognized pocket feature and its islands
    /// (same island authority as the job: `facing_islands`). Phase 14.36 C.
    pub fn from_feature(
        feature: &crate::cam::feature::CamFeature,
        islands: &[IslandObstacle],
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
            islands: islands
                .iter()
                .map(|i| PocketIsland {
                    center: i.center_world,
                    radius: i.radius,
                    height: i.height,
                    name: i.name.clone(),
                })
                .collect(),
            depth_mm: feature.dimensions.depth.max(0.2),
            approach: approach.normalize_or_zero(),
            broadphase_aabb,
            geometry_epoch: GeometryEpoch(0),
            boundary_from_polyline,
            classification_notes: Vec::new(),
        }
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

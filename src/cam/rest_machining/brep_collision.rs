//! Phase 13.10 — B-Rep narrow-phase helpers for machine-space obstacles.
//!
//! Uses existing OCCT bindings (`classify_brep_points`, `BRepExtrema_DistShapeShape`).
//! Does **not** touch `RestVolume3D.occupied[]`. Kernel errors → Unknown, never Clear.

use crate::cad::occt_cyl::{BrepValidation, brep_cache_invalidate_path, validate_brep, write_box_solid_brep, write_cylinder_solid_brep};
#[cfg(test)]
use crate::cad::occt_cyl::{BrepDistStatus, dist_brep_brep};
use crate::cam::rest_machining::obstacles::GeometryQuality;
use glam::DVec3;
use std::path::{Path, PathBuf};

/// Outcome of a B-Rep obstacle/tool query (narrow phase).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BrepCollisionResult {
    Clear,
    Collision,
    Unknown,
    InvalidGeometry,
}

impl BrepCollisionResult {
    #[cfg(test)]
    pub fn allows_clear_claim(self) -> bool {
        matches!(self, Self::Clear)
    }

    #[cfg(test)]
    pub fn is_rejecting(self) -> bool {
        matches!(self, Self::Collision | Self::InvalidGeometry)
    }
}

#[derive(Debug, Clone)]
pub struct BrepDistanceResult {
    pub result: BrepCollisionResult,
    pub distance_mm: Option<f64>,
    pub point_on_tool: Option<DVec3>,
    pub point_on_obstacle: Option<DVec3>,
    pub reason: String,
}

/// Validate shape for solid collision use.
pub fn validate_shape(path: &Path) -> (BrepCollisionResult, String, GeometryQuality) {
    match validate_brep(path) {
        BrepValidation::Ok { solids, faces } => (
            BrepCollisionResult::Clear,
            format!("gültig: {solids} Solids, {faces} Faces"),
            GeometryQuality::ExactKnown,
        ),
        BrepValidation::FacesOnly { faces } => (
            BrepCollisionResult::Unknown,
            format!("nur Faces ({faces}) — kein prüfbares Solid"),
            GeometryQuality::Incomplete,
        ),
        BrepValidation::NullOrEmpty => (
            BrepCollisionResult::InvalidGeometry,
            "leerer/null Shape".into(),
            GeometryQuality::Unknown,
        ),
        BrepValidation::KernelError => (
            BrepCollisionResult::InvalidGeometry,
            "Kernel-Fehler bei Validierung".into(),
            GeometryQuality::Unknown,
        ),
    }
}

#[cfg(test)]
/// Distance between two BREP files in the same coordinate frame.
pub fn distance_between_shapes(
    first: &Path,
    second: &Path,
    contact_tol_mm: f64,
) -> BrepDistanceResult {
    let d = dist_brep_brep(first, second, 0.0);
    match d.status {
        BrepDistStatus::Ok => {
            let hit = d.distance_mm <= contact_tol_mm.max(0.0);
            BrepDistanceResult {
                result: if hit {
                    BrepCollisionResult::Collision
                } else {
                    BrepCollisionResult::Clear
                },
                distance_mm: Some(d.distance_mm),
                point_on_tool: Some(d.point_on_a),
                point_on_obstacle: Some(d.point_on_b),
                reason: if hit {
                    format!(
                        "Abstand {:.4} mm ≤ Toleranz {:.4} mm",
                        d.distance_mm, contact_tol_mm
                    )
                } else {
                    format!("Abstand {:.4} mm", d.distance_mm)
                },
            }
        }
        BrepDistStatus::NullShape => BrepDistanceResult {
            result: BrepCollisionResult::InvalidGeometry,
            distance_mm: None,
            point_on_tool: None,
            point_on_obstacle: None,
            reason: "BREP null/leer".into(),
        },
        BrepDistStatus::NoSolution | BrepDistStatus::KernelError => BrepDistanceResult {
            result: BrepCollisionResult::Unknown,
            distance_mm: None,
            point_on_tool: None,
            point_on_obstacle: None,
            reason: "DistShapeShape ohne zuverlässige Lösung".into(),
        },
    }
}

#[cfg(test)]
/// Classify cylinder vs obstacle: DistShapeShape + tip classify (penetration).
///
/// Phase 13.11 routes through the accelerated path (shape/query cache, Dist-first)
/// unless legacy narrow-phase mode is active for baseline profiling.
pub fn classify_cylinder_vs_brep(
    obst_path: &Path,
    origin: DVec3,
    axis: DVec3,
    radius: f64,
    height: f64,
    contact_tol_mm: f64,
) -> BrepDistanceResult {
    crate::cam::rest_machining::collision_accel::classify_cylinder_vs_brep_accel(
        obst_path,
        origin,
        axis,
        radius,
        height,
        contact_tol_mm,
        0,
        0,
        0,
        obst_path
            .file_name()
            .and_then(|s| s.to_str())
            .unwrap_or("brep"),
    )
}

/// Write an AABB as a solid box BREP (ExactKnown prismatic solid).
pub fn materialize_aabb_box_brep(
    dir: &Path,
    name: &str,
    min: DVec3,
    max: DVec3,
) -> Option<PathBuf> {
    let path = dir.join(format!("{name}.brep"));
    // Phase 13.12 — overwrite must drop any cached TopoDS for this path.
    brep_cache_invalidate_path(&path);
    if write_box_solid_brep(&path, min, max) {
        brep_cache_invalidate_path(&path);
        match validate_brep(&path) {
            BrepValidation::Ok { .. } => Some(path),
            _ => None,
        }
    } else {
        None
    }
}

/// Write a tool-component cylinder BREP at a pose (for CAD↔CAD distance tests).
pub fn materialize_cylinder_brep(
    dir: &Path,
    name: &str,
    origin: DVec3,
    axis: DVec3,
    radius: f64,
    height: f64,
) -> Option<PathBuf> {
    let path = dir.join(format!("{name}.brep"));
    if write_cylinder_solid_brep(&path, origin, axis, radius, height) {
        Some(path)
    } else {
        None
    }
}

/// Convert STEP → BREP text file via existing `Shape::read_step` + write_brep.
pub fn step_to_brep_file(step: &Path, out_brep: &Path) -> Result<(), String> {
    let shape = crate::cad::step_io::read_step(step).map_err(|e| format!("STEP lesen: {e}"))?;
    shape
        .write_brep_text(out_brep)
        .map_err(|e| format!("BREP schreiben: {e}"))?;
    match validate_brep(out_brep) {
        BrepValidation::Ok { .. } => Ok(()),
        BrepValidation::FacesOnly { faces } => Err(format!(
            "STEP ohne Solid ({faces} Faces) — keine ExactKnown-Kollision"
        )),
        other => Err(format!("BREP-Validierung fehlgeschlagen: {other:?}")),
    }
}

#[cfg(test)]
/// Independent analytic reference: distance between two axis-aligned boxes (not OCCT).
pub fn analytic_aabb_distance(a_min: DVec3, a_max: DVec3, b_min: DVec3, b_max: DVec3) -> f64 {
    let dx = (a_min.x - b_max.x).max(b_min.x - a_max.x).max(0.0);
    let dy = (a_min.y - b_max.y).max(b_min.y - a_max.y).max(0.0);
    let dz = (a_min.z - b_max.z).max(b_min.z - a_max.z).max(0.0);
    (dx * dx + dy * dy + dz * dz).sqrt()
}

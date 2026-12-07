//! Phase 13.9/13.10 — unified machine-space obstacle model for rest accessibility.
//!
//! All geometries are expressed in **world** coordinates (same as toolpath points),
//! or as BREP in a documented local frame with `local_origin_world` translation.
//! Does not invent missing CAD; quality flags prevent Clear on incomplete data.
//! B-Rep never replaces `RestVolume3D.occupied[]`.

use crate::geometry::bounding_box::Aabb;
use glam::DVec3;
use std::path::PathBuf;

/// Kind of machine / stock environment obstacle.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ObstacleKind {
    StockEnvelope,
    MachineTable,
    Fixture,
    MachineStructure,
    KeepOut,
    Workpiece,
}

impl ObstacleKind {
    pub fn label_de(self) -> &'static str {
        match self {
            Self::StockEnvelope => "Stock-Envelope",
            Self::MachineTable => t!("rest.obstacles.machine_table"),
            Self::Fixture => t!("rest.obstacles.fixture"),
            Self::MachineStructure => t!("rest.obstacles.machine_structure"),
            Self::KeepOut => "Keep-out",
            Self::Workpiece => t!("rest.obstacles.workpiece"),
        }
    }
}

/// How trustworthy the obstacle geometry is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GeometryQuality {
    /// Complete, valid, solid-checkable CAD geometry.
    ExactKnown,
    /// Conservative AABB / bounding volume.
    ConservativeBoundingVolume,
    /// Simplified cylinder / prism placeholder.
    SimplifiedCylinder,
    /// Known incomplete — must not claim Clear for required checks.
    Incomplete,
    /// Unknown / missing.
    Unknown,
}

impl GeometryQuality {
    pub fn label_de(self) -> &'static str {
        match self {
            Self::ExactKnown => t!("rest.obstacles.exact"),
            Self::ConservativeBoundingVolume => t!("rest.obstacles.conservative"),
            Self::SimplifiedCylinder => t!("rest.obstacles.simplified"),
            Self::Incomplete => t!("rest.obstacles.incomplete"),
            Self::Unknown => t!("rest.obstacles.unknown"),
        }
    }

    pub fn allows_clear_claim(self) -> bool {
        matches!(
            self,
            Self::ExactKnown | Self::ConservativeBoundingVolume | Self::SimplifiedCylinder
        )
    }
}

/// CAD/B-Rep reference for an obstacle (Phase 13.10).
/// BREP coordinates = local; world = local + `local_origin_world` (translation).
#[derive(Debug, Clone)]
pub struct CadObstacleGeometry {
    pub brep_path: PathBuf,
    /// Translation from BREP-local to world (rotation not modelled — 3-axis table).
    pub local_origin_world: DVec3,
    pub bounds_world: Aabb,
    pub geometry_quality: GeometryQuality,
    /// Phase 13.11 — bumps when the BREP file / solid is replaced.
    pub geometry_version: u64,
    /// Phase 13.11 — bumps when `local_origin_world` / placement changes.
    pub transform_version: u64,
    /// Phase 13.19 — BREP is an axis-aligned box identical to `bounds_world`.
    /// Narrow phase may use analytic cylinder↔AABB (≡ DistShapeShape on that box).
    pub prismatic_aabb_solid: bool,
}

/// Optional geometry payload beyond the mandatory world AABB.
#[derive(Debug, Clone)]
pub enum ObstacleGeometry {
    /// World AABB only (Phase 13.9 fallback).
    Aabb,
    /// Exact or prismatic CAD solid (BREP file).
    CadBRep(CadObstacleGeometry),
    /// Multiple solids — all must be checked; worst result wins.
    Composite(Vec<CadObstacleGeometry>),
}

/// World-space obstacle used by swept machine-space checks.
#[derive(Debug, Clone)]
pub struct Obstacle {
    pub kind: ObstacleKind,
    pub aabb: Aabb,
    pub quality: GeometryQuality,
    pub name: String,
    pub tolerance_mm: f64,
    /// Cutting segment may contact without reject (stock / table top only).
    pub allow_cutting_contact: bool,
    /// Phase 13.10 CAD payload (optional).
    pub geometry: ObstacleGeometry,
}

impl Obstacle {
    pub fn stock_envelope(aabb: Aabb, tol: f64) -> Self {
        Self {
            kind: ObstacleKind::StockEnvelope,
            aabb,
            quality: GeometryQuality::ConservativeBoundingVolume,
            name: "Stock-Envelope".into(),
            tolerance_mm: tol,
            allow_cutting_contact: true,
            geometry: ObstacleGeometry::Aabb,
        }
    }

    pub fn machine_table(aabb: Aabb, tol: f64) -> Self {
        Self {
            kind: ObstacleKind::MachineTable,
            aabb,
            quality: GeometryQuality::ConservativeBoundingVolume,
            name: t!("rest.obstacles.machine_table").into(),
            tolerance_mm: tol,
            allow_cutting_contact: true,
            geometry: ObstacleGeometry::Aabb,
        }
    }

    pub fn machine_table_cad(aabb: Aabb, cad: CadObstacleGeometry, tol: f64) -> Self {
        let q = cad.geometry_quality;
        Self {
            kind: ObstacleKind::MachineTable,
            aabb,
            quality: q,
            name: t!("rest.obstacles.machine_table_cad").into(),
            tolerance_mm: tol,
            allow_cutting_contact: true,
            geometry: ObstacleGeometry::CadBRep(cad),
        }
    }

    pub fn fixture(aabb: Aabb, name: impl Into<String>, tol: f64) -> Self {
        Self {
            kind: ObstacleKind::Fixture,
            aabb,
            quality: GeometryQuality::SimplifiedCylinder,
            name: name.into(),
            tolerance_mm: tol,
            allow_cutting_contact: false,
            geometry: ObstacleGeometry::Aabb,
        }
    }

    pub fn fixture_cad(
        aabb: Aabb,
        name: impl Into<String>,
        cad: CadObstacleGeometry,
        tol: f64,
    ) -> Self {
        let q = cad.geometry_quality;
        Self {
            kind: ObstacleKind::Fixture,
            aabb,
            quality: q,
            name: name.into(),
            tolerance_mm: tol,
            allow_cutting_contact: false,
            geometry: ObstacleGeometry::CadBRep(cad),
        }
    }

    pub fn keepout(aabb: Aabb, name: impl Into<String>, tol: f64) -> Self {
        Self {
            kind: ObstacleKind::KeepOut,
            aabb,
            quality: GeometryQuality::ConservativeBoundingVolume,
            name: name.into(),
            tolerance_mm: tol,
            allow_cutting_contact: false,
            geometry: ObstacleGeometry::Aabb,
        }
    }

    pub fn keepout_cad(
        aabb: Aabb,
        name: impl Into<String>,
        cad: CadObstacleGeometry,
        tol: f64,
    ) -> Self {
        let q = cad.geometry_quality;
        Self {
            kind: ObstacleKind::KeepOut,
            aabb,
            quality: q,
            name: name.into(),
            tolerance_mm: tol,
            allow_cutting_contact: false,
            geometry: ObstacleGeometry::CadBRep(cad),
        }
    }

    pub fn machine_envelope(aabb: Aabb, quality: GeometryQuality, tol: f64) -> Self {
        Self {
            kind: ObstacleKind::MachineStructure,
            aabb,
            quality,
            name: t!("rest.obstacles.machine_envelope").into(),
            tolerance_mm: tol,
            allow_cutting_contact: false,
            geometry: ObstacleGeometry::Aabb,
        }
    }

    pub fn cad_parts(&self) -> Vec<&CadObstacleGeometry> {
        match &self.geometry {
            ObstacleGeometry::Aabb => Vec::new(),
            ObstacleGeometry::CadBRep(c) => vec![c],
            ObstacleGeometry::Composite(v) => v.iter().collect(),
        }
    }
}

/// Expand a stock-derived travel envelope in +Z so tool stickout fits (still BoundingVolume).
pub fn expand_envelope_for_stickout(env: &Aabb, stickout_mm: f64) -> Aabb {
    let mut out = *env;
    out.max.z = out.max.z.max(env.max.z + stickout_mm.max(0.0));
    out
}

/// True if two AABBs overlap (closed faces with tolerance).
pub fn aabb_overlap(a: &Aabb, b: &Aabb, tol: f64) -> bool {
    a.min.x <= b.max.x + tol
        && a.max.x + tol >= b.min.x
        && a.min.y <= b.max.y + tol
        && a.max.y + tol >= b.min.y
        && a.min.z <= b.max.z + tol
        && a.max.z + tol >= b.min.z
}

/// Point outside envelope (soft-limit violation).
pub fn point_outside_envelope(p: DVec3, env: &Aabb, tol: f64) -> bool {
    p.x < env.min.x - tol
        || p.y < env.min.y - tol
        || p.z < env.min.z - tol
        || p.x > env.max.x + tol
        || p.y > env.max.y + tol
        || p.z > env.max.z + tol
}

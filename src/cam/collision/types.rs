//! Phase 14.28 — shared collision verdicts, partners, and tolerances.
//!
//! Classification (`MaterialSideKind`) is never mutated here. Physical clearance
//! and collision stay separate from material-side decisions.

use glam::DVec3;

/// Authoritative outcome of a 3D assembly collision query.
///
/// Fail-closed: `Uncertain` / `Unsupported` must not be treated as free motion.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum CollisionVerdict {
    /// No intersection of any checked tool component with any partner.
    Clear,
    /// Cutting region only intersects material in an allowed engagement context.
    AllowedCut,
    /// Non-cutting component or disallowed cutting contact.
    Collision,
    /// Geometry or numerics insufficient to prove safety.
    Uncertain,
    /// Tool / partner type not supported by the engine for a Clear claim.
    Unsupported,
}

impl CollisionVerdict {
    pub fn label_de(self) -> &'static str {
        match self {
            Self::Clear => t!("collision.verdict.clear"),
            Self::AllowedCut => t!("collision.verdict.allowed_cut"),
            Self::Collision => t!("collision.verdict.collision"),
            Self::Uncertain => t!("collision.verdict.uncertain"),
            Self::Unsupported => t!("collision.verdict.unsupported"),
        }
    }

    /// True when the motion must be rejected for CAM safety.
    pub fn is_rejecting(self) -> bool {
        matches!(self, Self::Collision | Self::Uncertain | Self::Unsupported)
    }

    pub fn allows_motion(self) -> bool {
        matches!(self, Self::Clear | Self::AllowedCut)
    }
}

/// Which part of the tool assembly was involved.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum AssemblyPart {
    Cutting,
    ToolBody,
    Shaft,
    Holder,
    ToolHolder,
    Unknown,
}

/// Collision partner role (does not reclassify material-side kinds).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum CollisionPartnerKind {
    Workpiece,
    Stock,
    RestMaterial,
    Boss,
    MaterialIsland,
    Fixture,
    MachineTable,
    MachineObstacle,
    KeepOut,
    UncertainGeometry,
    Unknown,
}

impl CollisionPartnerKind {
    pub fn label_de(self) -> &'static str {
        match self {
            Self::Workpiece => t!("collision.partner.workpiece"),
            Self::Stock => t!("collision.partner.stock"),
            Self::RestMaterial => t!("collision.partner.rest_material"),
            Self::Boss => t!("collision.partner.boss"),
            Self::MaterialIsland => t!("collision.partner.material_island"),
            Self::Fixture => t!("collision.partner.fixture"),
            Self::MachineTable => t!("collision.partner.machine_table"),
            Self::MachineObstacle => t!("collision.partner.machine_obstacle"),
            Self::KeepOut => t!("collision.partner.keep_out"),
            Self::UncertainGeometry => t!("collision.partner.uncertain_geometry"),
            Self::Unknown => t!("collision.partner.unknown"),
        }
    }
}

/// Central tolerance / clearance budget — apply once, never stack silently.
#[derive(Debug, Clone, Copy)]
pub struct CollisionTolerances {
    /// B-Rep / model numeric tolerance [mm].
    pub model_tol_mm: f64,
    /// Collision computation epsilon [mm].
    pub collision_tol_mm: f64,
    /// Tool geometry uncertainty [mm].
    pub tool_geom_tol_mm: f64,
    /// General safety clearance [mm] (not stacked with material_side 0.75).
    pub safety_clearance_mm: f64,
    /// Fixture / clamp preferred clearance [mm].
    pub fixture_clearance_mm: f64,
}

impl Default for CollisionTolerances {
    fn default() -> Self {
        Self {
            model_tol_mm: 1e-3,
            collision_tol_mm: 1e-4,
            tool_geom_tol_mm: 1e-3,
            // Deliberately 0: material_side VOID_RADIAL_MARGIN_MM (0.75) stays
            // the sole keepout/clearance margin for void masks; this engine does
            // not re-apply it.
            safety_clearance_mm: 0.0,
            fixture_clearance_mm: 0.0,
        }
    }
}

impl CollisionTolerances {
    /// Effective numeric pad for contact tests (single application).
    pub fn contact_pad_mm(self) -> f64 {
        self.collision_tol_mm
            .max(self.model_tol_mm)
            .max(self.tool_geom_tol_mm)
    }
}

/// Tool pose for a query (tip position + axis toward spindle).
#[derive(Debug, Clone, Copy)]
pub struct ToolPose3d {
    pub tip_mm: DVec3,
    /// Unit axis from tip toward spindle (usually +Z in CAM).
    pub axis: DVec3,
}

impl ToolPose3d {
    pub fn new(tip_mm: DVec3, axis: DVec3) -> Self {
        let a = axis.normalize_or_zero();
        Self {
            tip_mm,
            axis: if a.length_squared() < 1e-18 {
                DVec3::Z
            } else {
                a
            },
        }
    }
}

/// Motion kind for AllowedCut vs Collision discrimination.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MotionContext {
    Feed,
    Rapid,
    Plunge,
    Ramp,
    Helix,
    Retract,
    Link,
    Unknown,
}

impl MotionContext {
    pub fn allows_cutting_engagement(self) -> bool {
        matches!(self, Self::Feed | Self::Plunge | Self::Ramp | Self::Helix)
    }
}

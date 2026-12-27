//! Parameters for `ThreeD_Finishing` (Phase 14.0).

use glam::DVec3;
use serde::{Deserialize, Serialize};

/// Slope classification thresholds [degrees].
///
/// α = arccos(|n · s|) with n = face normal, s = spindle axis.
/// Flat faces → α ≈ 0°, vertical walls → α ≈ 90°.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct SlopeThresholds {
    /// α ≤ this → Shallow (Parallel).
    pub shallow_max_deg: f64,
    /// α ≥ this → Steep (Z-Level).
    pub steep_min_deg: f64,
}

impl Default for SlopeThresholds {
    fn default() -> Self {
        Self {
            shallow_max_deg: 35.0,
            steep_min_deg: 55.0,
        }
    }
}

/// Configurable finishing parameters (GUI + job).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ThreeDFinishingParams {
    pub thresholds: SlopeThresholds,
    /// Parallel machining direction in CutFrame XY (unit). Default +X.
    pub parallel_dir_local: DVec3,
    /// Lateral stepover [mm]. If `None` and scallop set, derived from ball formula.
    pub stepover_mm: Option<f64>,
    /// Target theoretical scallop height [mm] for BallNose (optional).
    pub scallop_mm: Option<f64>,
    /// Axial Z step for Z-Level [mm].
    pub z_step_mm: f64,
    /// Max chordal deviation along surface [mm].
    pub chord_tol_mm: f64,
    /// Max segment length [mm].
    pub max_segment_mm: f64,
    /// Overlap band width in slope-space [deg] already covered by thresholds;
    /// geometric overlap distance along surface [mm].
    pub transition_overlap_mm: f64,
    /// UV sampling fraction for local slope classification (0.05–0.5).
    pub classify_uv_frac: f64,
    /// Clearance / retract above stock top in CutFrame Z [mm].
    pub retract_clearance_mm: f64,
    /// Phase 14.3 — run quality-driven local refinement after generation.
    #[serde(default)]
    pub enable_quality_refine: bool,
    /// Phase 14.4 — B-Rep surface-domain partition + region-filtered planning.
    #[serde(default = "default_true")]
    pub enable_surface_domain: bool,
    /// M73 — entry ramp slope override (None = 1:10).
    #[serde(default)]
    pub entry_ramp_slope: Option<f64>,
    /// Corner radius of the cutter [mm]: `None` = ball nose (the tool
    /// radius), 0 = flat end mill, between = bull nose. Set by the generator
    /// from the tool.
    #[serde(default)]
    pub corner_radius_mm: Option<f64>,
    /// Material left on the part by a 3D roughing before [mm] (allowance
    /// plus its steps): entry ramps start above it. `None`: none.
    #[serde(default)]
    pub rest_above_part_mm: Option<f64>,
    /// Only these faces of the B-Rep (index in face order) are finished —
    /// the faces of a free-form feature; empty: the whole part (accepted
    /// 2026-12-08). Set per job from the feature, never stored.
    #[serde(skip)]
    pub region_faces: Vec<i32>,
    /// Those faces as triangles (world), when they are the facets of a mesh:
    /// the finishing then runs in rows over the part's triangles
    /// ([`crate::cam::toolpath_gen::relief`]) and keeps to these. Set per job.
    #[serde(skip)]
    pub region_mesh: Option<std::sync::Arc<Vec<[DVec3; 3]>>>,
    /// 3D-Restschlichten: material over the tip that counts as a rest [mm]
    /// (`None`: the usual least height).
    pub rest_min_mm: Option<f64>,
}

fn default_true() -> bool {
    true
}

impl Default for ThreeDFinishingParams {
    fn default() -> Self {
        Self {
            entry_ramp_slope: None,
            corner_radius_mm: None,
            rest_above_part_mm: None,
            region_faces: Vec::new(),
            region_mesh: None,
            rest_min_mm: None,
            thresholds: SlopeThresholds::default(),
            parallel_dir_local: DVec3::X,
            stepover_mm: Some(0.5),
            scallop_mm: None,
            z_step_mm: 0.5,
            chord_tol_mm: 0.05,
            max_segment_mm: 2.0,
            transition_overlap_mm: 0.3,
            classify_uv_frac: 0.15,
            retract_clearance_mm: 5.0,
            enable_quality_refine: false,
            // Opt-in: classic 14.0–14.3 path remains default for regression stability.
            enable_surface_domain: false,
        }
    }
}

impl ThreeDFinishingParams {
    /// BallNose stepover from scallop: h = R − √(R² − (a/2)²) ⇒ a = 2√(2Rh − h²).
    ///
    /// Returns `None` when geometry preconditions fail (h ≥ R, R ≤ 0, h ≤ 0).
    pub fn stepover_from_scallop(radius_mm: f64, scallop_mm: f64) -> Option<f64> {
        if radius_mm <= 1e-9 || scallop_mm <= 1e-12 || scallop_mm >= radius_mm {
            return None;
        }
        let inner = 2.0 * radius_mm * scallop_mm - scallop_mm * scallop_mm;
        if inner <= 0.0 {
            return None;
        }
        Some(2.0 * inner.sqrt())
    }

    /// Corner radius of the cutter for tool radius `r` (ball nose: `r`).
    pub fn corner(&self, r: f64) -> f64 {
        self.corner_radius_mm.map_or(r, |c| c.clamp(0.0, r))
    }

    /// Radius the scallop between two passes follows: the corner radius
    /// (the flat bottom of a bull nose leaves no scallop on flat ground; on
    /// slopes its corner cuts) — a flat end mill falls back to `r`.
    pub fn scallop_radius(&self, r: f64) -> f64 {
        let c = self.corner(r);
        if c > 1e-6 { c } else { r }
    }

    /// Effective lateral stepover [mm].
    pub fn effective_stepover(&self, tool_radius_mm: f64) -> f64 {
        if let Some(s) = self.stepover_mm.filter(|v| *v > 1e-9) {
            return s;
        }
        if let Some(h) = self.scallop_mm {
            if let Some(a) = Self::stepover_from_scallop(tool_radius_mm, h) {
                return a;
            }
        }
        (tool_radius_mm * 0.2).max(0.1)
    }
}

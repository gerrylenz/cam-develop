//! Phase 14.28 — ToolAssembly: full cutter / body / shaft / holder description.
//!
//! Wraps catalogue [`CuttingToolSpec`] + optional CAD assembly. Incomplete
//! geometry must surface as Unsupported/Uncertain — never as a default cylinder
//! Clear claim.

use crate::cam::rest_machining::accessibility::{AssemblySegment, ToolAssemblyProfile};
use crate::cam::tool::{CuttingToolSpec, ToolKind};


/// Supported cutter families for Phase 14.28 Clear claims.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SupportedCutterFamily {
    FlatEndMill,
    BallNose,
    BullNose,
    FaceMill,
    Drill,
    Chamfer,
}

impl SupportedCutterFamily {
    pub fn from_tool_kind(kind: ToolKind, corner_radius: f64, diameter: f64) -> Option<Self> {
        let k = kind.normalize(corner_radius);
        match k {
            ToolKind::EndMill => Some(Self::FlatEndMill),
            ToolKind::BallMill => Some(Self::BallNose),
            ToolKind::BullNose => Some(Self::BullNose),
            ToolKind::FaceMill => Some(Self::FaceMill),
            ToolKind::Drill | ToolKind::CenterDrill => Some(Self::Drill),
            ToolKind::ChamferMill => Some(Self::Chamfer),
            // The teeth as the cylinder of their tip Ø (encloses the profile).
            ToolKind::ThreadMill => Some(Self::FlatEndMill),
            // Flat end with a short lead chamfer: the cylinder of its Ø encloses it.
            ToolKind::Reamer => Some(Self::FlatEndMill),
            // The thread teeth: the cylinder of the nominal Ø encloses them.
            ToolKind::Tap => Some(Self::FlatEndMill),
            // The kerf as a flat cylinder.
            ToolKind::PlasmaTorch => Some(Self::FlatEndMill),
            ToolKind::TaperMill => {
                let _ = diameter;
                None // not fully modelled for Clear claims
            }
        }
    }
}

/// A taper mill of known angle whose cone stays within its Ø over the whole
/// flutes: the cylinder of that Ø encloses it. (Some tables give the tip's Ø
/// of a taper mill as its diameter: wider above, not enclosed.)
pub(crate) fn taper_in_its_cylinder(tool: &CuttingToolSpec) -> bool {
    tool.kind.normalize(tool.corner_radius) == ToolKind::TaperMill
        && tool.engraving_cone().is_some_and(|(tip_r, tan)| tip_r + tool.flute_length * tan <= 0.5 * tool.diameter + 0.01)
}

/// Complete tool build-up for collision queries.
#[derive(Debug, Clone)]
pub struct ToolAssembly {
    pub family: Option<SupportedCutterFamily>,
    pub diameter_mm: f64,
    pub flute_radius_mm: f64,
    pub flute_length_mm: f64,
    pub overall_length_mm: f64,
    pub shaft_radius_mm: Option<f64>,
    pub shaft_length_mm: Option<f64>,
    pub holder_radius_mm: Option<f64>,
    pub holder_length_mm: Option<f64>,
    /// A mounted holder step by step, from the tip; empty: the one cylinder above.
    pub holder_steps: Vec<super::HolderStep>,
    pub holder_geometry_known: bool,
    pub body_radius_mm: Option<f64>,
    pub body_length_mm: Option<f64>,
    /// Axial segments tip → spindle (catalogue / CAD).
    pub segments: Vec<AssemblySegment>,
}

impl ToolAssembly {
    /// Build from a cutting-tool catalogue entry. Does **not** invent missing
    /// shaft/holder dimensions as trustworthy Clear geometry.
    pub fn from_tool(tool: &CuttingToolSpec) -> Self {
        let profile = ToolAssemblyProfile::from_tool(tool);
        let family = SupportedCutterFamily::from_tool_kind(tool.kind, tool.corner_radius, tool.diameter)
            .or_else(|| taper_in_its_cylinder(tool).then_some(SupportedCutterFamily::Chamfer));
        let mut notes = profile.notes.clone();
        if family.is_none() {
            notes.push(t!("collision.family_not_modelled", kind = format!("{:?}", tool.kind)));
        }
        if tool.diameter <= 0.0 || !tool.diameter.is_finite() {
            notes.push(t!("collision.diameter_invalid").into());
        }
        if tool.flute_length <= 0.0 || !tool.flute_length.is_finite() {
            notes.push(t!("collision.flute_invalid").into());
        }
        Self {
            family,
            diameter_mm: tool.diameter,
            flute_radius_mm: profile.flute_radius_mm,
            flute_length_mm: profile.flute_length_mm,
            overall_length_mm: tool.overall_length,
            shaft_radius_mm: profile.shaft_radius_mm,
            shaft_length_mm: profile.shaft_length_mm,
            holder_radius_mm: profile.holder_radius_mm,
            holder_length_mm: profile.holder_length_mm,
            holder_steps: profile.holder_steps.clone(),
            holder_geometry_known: profile.holder_geometry_known,
            body_radius_mm: profile.neck_radius_mm,
            body_length_mm: profile.neck_length_mm,
            segments: profile.segments(),
        }
    }

    /// True when cutter family + flute dimensions are sufficient for a Clear claim
    /// on the **cutting** region alone. Shaft/holder still need their own flags.
    pub fn cutting_geometry_supported(&self) -> bool {
        self.family.is_some()
            && self.diameter_mm > 1e-9
            && self.flute_length_mm > 1e-9
            && self.flute_radius_mm > 1e-9
            && self.diameter_mm.is_finite()
            && self.flute_length_mm.is_finite()
    }

    /// Incomplete non-cutting regions → cannot claim Clear for the full assembly.
    pub fn full_assembly_clear_supported(&self) -> bool {
        if !self.cutting_geometry_supported() {
            return false;
        }
        // A given holder must be known completely. No holder given: none is
        // checked — the tool (flutes + shank up to its overall length) is.
        let holder_given = self.holder_radius_mm.is_some() || self.holder_length_mm.is_some();
        if holder_given && self.overall_length_mm > self.flute_length_mm + 1e-6 && !self.holder_geometry_known {
            return false;
        }
        true
    }

    /// The holder's cylinders from the tip (z0, length, radius): its steps, else
    /// the one enclosing cylinder above flutes, body and shaft.
    pub fn holder_cylinders(&self) -> Vec<super::HolderStep> {
        if !self.holder_steps.is_empty() {
            return self.holder_steps.clone();
        }
        let (Some(r), Some(l)) = (self.holder_radius_mm, self.holder_length_mm) else {
            return Vec::new();
        };
        let z0 = self.flute_length_mm
            + self.body_length_mm.unwrap_or(0.0)
            + self.shaft_length_mm.unwrap_or(0.0);
        super::HolderStep::single(z0.max(self.flute_length_mm), l, r)
    }

    /// Conservative max axial step for adaptive subdivision [mm].
    pub fn max_step_mm(&self, geometric_tol_mm: f64) -> f64 {
        let d = self.diameter_mm.max(0.1);
        let from_diam = d * 0.25;
        let from_tol = (geometric_tol_mm * 2.0).max(0.05);
        // Never coarser than half flute radius for mid-path guarantee vs thin walls.
        let from_flute = (self.flute_radius_mm * 0.5).max(0.05);
        from_diam.min(from_tol.max(from_flute)).clamp(0.05, 2.0)
    }
}

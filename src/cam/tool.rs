//! Cutting-tool specifications (geometry for collision / stock removal / planning).

use crate::cam::tool_assembly_cad::ToolAssemblyCad;
use crate::scene::object_id::ToolId;
use serde::{Deserialize, Serialize};

/// Tool family for planning / feasibility / library.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ToolKind {
    FaceMill,
    /// Flat end mill (legacy name kept for serde / existing projects).
    #[default]
    #[serde(alias = "flat_end_mill", alias = "endmill", alias = "EndMill")]
    EndMill,
    BullNose,
    #[serde(alias = "ball_end_mill", alias = "BallMill")]
    BallMill,
    ChamferMill,
    TaperMill,
    Drill,
    CenterDrill,
    /// Thread mill (helical interpolation): single profile or multi-form.
    ThreadMill,
    /// Machine reamer: brings a pre-drilled bore to size; cuts only at its
    /// lead chamfer, never into solid material.
    Reamer,
    /// Machine tap: cuts an internal thread into a drilled core hole; its Ø
    /// is the nominal Ø, its pitch `thread_pitch`. Feed = rpm × pitch.
    Tap,
    /// Plasma torch: its Ø is the kerf; it cuts through the plate.
    PlasmaTorch,
}

impl ToolKind {
    pub fn label(self) -> &'static str {
        match self.normalize(0.0) {
            Self::FaceMill => t!("tool.kind.face_mill"),
            Self::EndMill => t!("tool.kind.end_mill"),
            Self::BullNose => t!("tool.kind.bull_nose"),
            Self::BallMill => t!("tool.kind.ball_mill"),
            Self::ChamferMill => t!("tool.kind.chamfer_mill"),
            Self::TaperMill => t!("tool.kind.taper_mill"),
            Self::Drill => t!("tool.kind.drill"),
            Self::CenterDrill => t!("tool.kind.center_drill"),
            Self::ThreadMill => t!("tool.kind.thread_mill"),
            Self::Reamer => t!("tool.kind.reamer"),
            Self::Tap => t!("tool.kind.tap"),
            Self::PlasmaTorch => t!("tool.kind.plasma_torch"),
        }
    }

    pub fn short_label(self) -> &'static str {
        match self.normalize(0.0) {
            Self::FaceMill => t!("tool.kind_short.face_mill"),
            Self::EndMill => t!("tool.kind_short.end_mill"),
            Self::BullNose => t!("tool.kind_short.bull_nose"),
            Self::BallMill => t!("tool.kind_short.ball_mill"),
            Self::ChamferMill => t!("tool.kind_short.chamfer_mill"),
            Self::TaperMill => t!("tool.kind_short.taper_mill"),
            Self::Drill => t!("tool.kind_short.drill"),
            Self::CenterDrill => t!("tool.kind_short.center_drill"),
            Self::ThreadMill => t!("tool.kind_short.thread_mill"),
            Self::Reamer => t!("tool.kind_short.reamer"),
            Self::Tap => t!("tool.kind_short.tap"),
            Self::PlasmaTorch => t!("tool.kind_short.plasma_torch"),
        }
    }

    pub fn parse(s: &str) -> Option<Self> {
        match s.trim().to_ascii_lowercase().as_str() {
            "face_mill" | "facemill" | "face" => Some(Self::FaceMill),
            "flat_end_mill" | "flat" | "endmill" | "end_mill" | "mill" => Some(Self::EndMill),
            "bull_nose" | "bullnose" | "radius" => Some(Self::BullNose),
            "ball_end_mill" | "ball" | "ballnose" | "ball_mill" => Some(Self::BallMill),
            "chamfer_mill" | "chamfer" => Some(Self::ChamferMill),
            "taper_mill" | "taper" | "tapered" => Some(Self::TaperMill),
            "drill" => Some(Self::Drill),
            "center_drill" | "centerdrill" | "centre_drill" | "spot" => Some(Self::CenterDrill),
            "thread_mill" | "threadmill" | "thread mill" | "thread" => Some(Self::ThreadMill),
            "reamer" | "reibahle" | "ream" => Some(Self::Reamer),
            "tap" | "gewindebohrer" | "tapping" => Some(Self::Tap),
            "plasma_torch" | "plasma" | "plasmabrenner" => Some(Self::PlasmaTorch),
            _ => None,
        }
    }

    pub fn is_mill(self) -> bool {
        !self.is_axial()
    }

    /// Drills: may enter solid material axially.
    pub fn is_drill(self) -> bool {
        matches!(self, Self::Drill | Self::CenterDrill)
    }

    /// Cuts only along its axis, feed given per revolution: drills, the
    /// reamer and the tap (both need a pre-drilled bore).
    pub fn is_axial(self) -> bool {
        self.is_drill() || matches!(self, Self::Reamer | Self::Tap)
    }

    pub fn normalize(self, corner_radius: f64) -> Self {
        match self {
            Self::EndMill if corner_radius > 1e-6 => Self::BullNose,
            other => other,
        }
    }

    /// Preferred tool-number block (inclusive), size 20.
    pub fn number_block(self) -> (u32, u32) {
        match self.normalize(0.0) {
            Self::FaceMill => (1, 20),
            Self::EndMill => (21, 40),
            Self::BullNose => (41, 60),
            Self::BallMill => (61, 80),
            Self::ChamferMill => (81, 100),
            Self::TaperMill => (101, 120),
            Self::Drill => (121, 140),
            Self::CenterDrill => (141, 160),
            Self::ThreadMill => (161, 180),
            Self::Reamer => (181, 200),
            // Thread tools share the block (tool numbers end at 199).
            Self::Tap => (161, 180),
            Self::PlasmaTorch => (181, 200),
        }
    }

    pub const ALL: [ToolKind; 11] = [
        ToolKind::FaceMill,
        ToolKind::EndMill,
        ToolKind::BullNose,
        ToolKind::BallMill,
        ToolKind::ChamferMill,
        ToolKind::TaperMill,
        ToolKind::Drill,
        ToolKind::CenterDrill,
        ToolKind::ThreadMill,
        ToolKind::Reamer,
        ToolKind::Tap,
    ];
}

/// M81 — entry limits of a tool from the manufacturer's data sheet
/// (helical / ramp entry). `None` = not given → the documented assumption
/// is used and reported.
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub struct ToolEntryLimits {
    /// Maximum ramping angle [°] (ramp and helix).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_ramp_deg: Option<f64>,
    /// Minimum helix outer Ø (= bore Ø Dh) as % of the cutter Ø Dc.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub helix_min_pct: Option<f64>,
    /// Maximum helix outer Ø as % of Dc (helical interpolation range).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub helix_max_pct: Option<f64>,
}

impl ToolEntryLimits {
    /// Assumed maximum ramping angle when the data sheet value is missing
    /// (user decision 2026-11-25; cf. Tungaloy example 2.3°, Seco 0.5–1°).
    pub const ASSUMED_MAX_RAMP_DEG: f64 = 2.0;
    /// Assumed minimum helix outer Ø: 130 % of Dc (Seco: smallest hole for
    /// helical interpolation ≈ 1.3 × Dc; Helical Solutions: helix > 110–120 %).
    pub const ASSUMED_HELIX_MIN_PCT: f64 = 130.0;

    /// (max ramp angle [°], assumed?)
    pub fn max_ramp_deg(&self) -> (f64, bool) {
        match self.max_ramp_deg {
            Some(a) if a > 0.0 && a < 90.0 => (a, false),
            _ => (Self::ASSUMED_MAX_RAMP_DEG, true),
        }
    }

    /// (min helix outer Ø as a share of Dc, assumed?)
    pub fn helix_min_ratio(&self) -> (f64, bool) {
        match self.helix_min_pct {
            Some(p) if p > 100.0 => (p / 100.0, false),
            _ => (Self::ASSUMED_HELIX_MIN_PCT / 100.0, true),
        }
    }
}

/// One step of a holder contour, spindle nose downwards end first.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct HolderSegment {
    pub height: f64,
    pub lower_diameter: f64,
    pub upper_diameter: f64,
}

/// Tool clamped in a holder. Dimensions are the user's; they are not a proof
/// (export release rules are unchanged by a mount).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ToolMount {
    pub holder: String,
    /// Tip → lower end of the holder [mm].
    pub stickout: f64,
    pub shank_diameter: f64,
    pub segments: Vec<HolderSegment>,
}

impl ToolMount {
    /// Allowance on the holder radius / on the stickout [mm].
    pub const RADIAL_ALLOWANCE_MM: f64 = 0.5;
    pub const STICKOUT_ALLOWANCE_MM: f64 = 1.0;

    /// Lower end of the holder as used for collision, from the tip [mm].
    pub fn holder_z0(&self) -> f64 {
        self.stickout - Self::STICKOUT_ALLOWANCE_MM
    }
    /// Holder length as used for collision (upper end unchanged) [mm].
    pub fn holder_length(&self) -> f64 {
        self.segments.iter().map(|s| s.height).sum::<f64>() + Self::STICKOUT_ALLOWANCE_MM
    }
    /// One enclosing cylinder: widest step plus allowance [mm].
    pub fn holder_radius(&self) -> f64 {
        let d = self
            .segments
            .iter()
            .map(|s| s.lower_diameter.max(s.upper_diameter))
            .fold(0.0, f64::max);
        d * 0.5 + Self::RADIAL_ALLOWANCE_MM
    }

    /// `body_end`: end of the flutes / measured neck from the tip [mm].
    pub fn validate(&self, body_end: f64, overall: f64) -> Result<(), String> {
        validate_holder_segments(&self.segments)?;
        let ok = |v: f64| v.is_finite() && v > 0.0;
        if !ok(self.shank_diameter) {
            return Err(t!("tool.shank_missing").into());
        }
        if !ok(self.stickout) {
            return Err(t!("tool.stickout_missing").into());
        }
        // The shank sits inside the holder.
        let nose = self.segments[0].lower_diameter;
        if self.shank_diameter >= nose {
            return Err(t!(
                "tool.shank_not_in_holder",
                shank = format!("{:.2}", self.shank_diameter),
                nose = format!("{nose:.2}")
            ));
        }
        if self.holder_z0() < body_end - 1e-9 {
            return Err(t!(
                "tool.stickout_too_short",
                stickout = format!("{:.2}", self.stickout),
                body_end = format!("{body_end:.2}"),
                allowance = format!("{:.1}", Self::STICKOUT_ALLOWANCE_MM)
            ));
        }
        if self.stickout >= overall {
            return Err(t!(
                "tool.stickout_over_length",
                stickout = format!("{:.2}", self.stickout),
                overall = format!("{overall:.2}")
            ));
        }
        Ok(())
    }
}

pub fn validate_holder_segments(segments: &[HolderSegment]) -> Result<(), String> {
    let ok = |v: f64| v.is_finite() && v > 0.0;
    if segments.is_empty()
        || !segments
            .iter()
            .all(|s| ok(s.height) && ok(s.lower_diameter) && ok(s.upper_diameter))
    {
        return Err(t!("tool.holder_incomplete").into());
    }
    Ok(())
}

/// Cutting material of the tool edge (Kienzle factor K_sch).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ToolMaterial {
    /// Cemented carbide (also coated).
    #[default]
    Carbide,
    /// High-speed steel.
    Hss,
    /// Cutting ceramic.
    Ceramic,
}

impl ToolMaterial {
    /// From the library text (`carbide`, `hss`, `ceramic`, German names,
    /// Fusion catalog words); unknown → carbide (the factor 1 of the
    /// reference values).
    pub fn parse(s: &str) -> Self {
        let k = s.trim().to_ascii_lowercase();
        if k.contains("hss") || k.contains("high speed") || k.contains("schnellarbeit") || k.contains("hsse") {
            Self::Hss
        } else if k.contains("ceramic") || k.contains("keramik") {
            Self::Ceramic
        } else {
            Self::Carbide
        }
    }

    pub fn label(self) -> &'static str {
        match self {
            Self::Carbide => t!("tool.material.carbide"),
            Self::Hss => t!("tool.material.hss"),
            Self::Ceramic => t!("tool.material.ceramic"),
        }
    }

    /// Kienzle correction for the cutting material, K_sch: HSS 1,2 ·
    /// Hartmetall 1,0 · Schneidkeramik 0,9 (H. Tschätsch, „Praxis der
    /// Zerspantechnik“, 10. Aufl. 2011, S. 18; H. Schönherr, „Spanende
    /// Fertigung“, 2002, S. 16–22).
    pub fn k_factor(self) -> f64 {
        match self {
            Self::Carbide => 1.0,
            Self::Hss => 1.2,
            Self::Ceramic => 0.9,
        }
    }
}

/// Cylindrical cutter — display + collision / planning input.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CuttingToolSpec {
    pub id: ToolId,
    pub name: String,
    /// Cutting diameter [mm].
    pub diameter: f64,
    /// Flute / cutting length.
    pub flute_length: f64,
    /// Overall length including shank.
    pub overall_length: f64,
    /// Magazin- / T-Nummer. Matches NC `T` word when set.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pocket: Option<u32>,
    #[serde(default)]
    pub kind: ToolKind,
    /// Default feed [mm/min] for planning.
    #[serde(default = "default_feed")]
    pub default_feed: f64,
    /// Default spindle [rpm] for planning.
    #[serde(default = "default_rpm")]
    pub default_rpm: f64,
    #[serde(default)]
    pub corner_radius: f64,
    #[serde(default = "default_flutes")]
    pub flutes: u32,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tip_angle_deg: Option<f64>,
    /// Chamfer mill: diameter of the flat tip [mm] (0 = pointed).
    #[serde(default)]
    pub tip_diameter: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stepdown: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stepover: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub plunge: Option<f64>,
    /// Phase 13.31 — optional CAD/B-Rep assembly (runtime; not project-serde).
    #[serde(skip)]
    pub assembly_cad: Option<ToolAssemblyCad>,
    /// M45 — l3: length from the tip to the end of the relieved neck
    /// (catalogue `shoulder-length`, measured from the tip) [mm]. 0 = unknown.
    #[serde(default)]
    pub reach_length: f64,
    /// M45 — neck (relief) diameter [mm] (catalogue `shoulder-diameter`).
    #[serde(default)]
    pub neck_diameter: Option<f64>,
    /// M57 — end mill cuts over centre (may enter axially in a drilling
    /// operation). false = not stated → axial entry refused (fail-closed).
    #[serde(default)]
    pub center_cutting: bool,
    /// M81 — entry limits from the data sheet (ramp angle, helix Ø range).
    #[serde(default)]
    pub entry_limits: ToolEntryLimits,
    /// Holder, stickout and shank; `None` = heuristic holder.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mount: Option<ToolMount>,
    /// Cutting material of the edge (Kienzle K_sch).
    #[serde(default)]
    pub tool_material: ToolMaterial,
    /// Thread mill: fixed pitch of a multi-form mill [mm]; 0 = single profile.
    #[serde(default, skip_serializing_if = "is_zero")]
    pub thread_pitch: f64,
    /// Thread mill: tooth rows (1 = single profile).
    #[serde(default = "one_row", skip_serializing_if = "is_one")]
    pub thread_rows: u32,
    /// Centre drill with a pilot; `diameter` is then that of its body, which
    /// the cone runs out to. `None`: pointed up to its Ø.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub centre: Option<CentreForm>,
    /// How it suits the material of the stock (from the tool table, never
    /// stored: the material may change).
    #[serde(skip)]
    pub work_fit: WorkFit,
    /// A chamfer mill that is an engraving point (from the tool table, never
    /// stored): for chamfers it comes after the real chamfer mills.
    #[serde(skip)]
    pub engraving_point: bool,
}

/// How a tool suits the work material, best first. The choice of a tool
/// takes the first that does the job in this order, before its size counts.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Default)]
pub enum WorkFit {
    /// Made for it.
    Meant,
    /// For all materials, or none is said.
    #[default]
    General,
    /// Made for others only.
    Other,
}

impl WorkFit {
    pub const ALL: [WorkFit; 3] = [Self::Meant, Self::General, Self::Other];
}

/// Greater: `a` suits the work material better than `b`.
pub fn by_work(a: &CuttingToolSpec, b: &CuttingToolSpec) -> std::cmp::Ordering {
    b.work_fit.cmp(&a.work_fit)
}

/// `tools` without the milling cutters made for other materials, unless
/// there is no other milling cutter.
pub fn suited(tools: &[CuttingToolSpec]) -> Vec<CuttingToolSpec> {
    let other = |t: &CuttingToolSpec| t.work_fit == WorkFit::Other && !t.kind.is_axial();
    let any = tools.iter().any(|t| !t.kind.is_axial() && !other(t));
    tools.iter().filter(|t| !any || !other(t)).cloned().collect()
}

/// Point of a centre drill (DIN 333 form A): a thin pilot with a drill point,
/// then the cone up to the body.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct CentreForm {
    /// Pilot Ø [mm], the nominal size.
    pub diameter: f64,
    /// Tip to the foot of the cone [mm].
    pub length: f64,
}

impl CentreForm {
    /// Point angle of the pilot [°].
    pub const POINT_DEG: f64 = 118.0;
    /// Included angle of the cone [°].
    pub const CONE_DEG: f64 = 60.0;
    /// Form A: pilot Ø, body Ø, shortest pilot [mm].
    const SIZES: [(f64, f64, f64); 11] = [
        (1.0, 3.15, 1.3),
        (1.25, 3.15, 1.6),
        (1.6, 4.0, 2.0),
        (2.0, 5.0, 2.5),
        (2.5, 6.3, 3.1),
        (3.15, 8.0, 3.9),
        (4.0, 10.0, 5.0),
        (5.0, 12.5, 6.3),
        (6.3, 16.0, 8.0),
        (8.0, 20.0, 10.1),
        (10.0, 25.0, 12.8),
    ];

    /// (pilot length, body Ø) of the nominal size `d`: a size between takes
    /// the body of the next larger one and its pilot by proportion.
    pub fn usual(d: f64) -> (f64, f64) {
        let s = Self::SIZES.iter().find(|s| d <= s.0 + 0.01).unwrap_or(&Self::SIZES[10]);
        let body = if d > s.0 + 0.01 { s.1 * d / s.0 } else { s.1 };
        (s.2 * (d / s.0), body)
    }

    /// Height of the pilot's point.
    pub fn point_height(&self) -> f64 {
        0.5 * self.diameter / (0.5 * Self::POINT_DEG).to_radians().tan()
    }

    /// Height above the tip where the cone is `d` wide (at least the pilot).
    pub fn height_at(&self, d: f64) -> f64 {
        if d <= self.diameter {
            return 0.5 * d.max(0.0) / (0.5 * Self::POINT_DEG).to_radians().tan();
        }
        self.length + 0.5 * (d - self.diameter) / (0.5 * Self::CONE_DEG).to_radians().tan()
    }
}

fn is_zero(v: &f64) -> bool {
    *v == 0.0
}
fn one_row() -> u32 {
    1
}
fn is_one(v: &u32) -> bool {
    *v == 1
}

fn default_feed() -> f64 {
    500.0
}

fn default_rpm() -> f64 {
    6000.0
}

fn default_flutes() -> u32 {
    2
}

/// Widest included angle of an engraving point / V-bit [°].
pub const MAX_ENGRAVING_ANGLE_DEG: f64 = 150.0;

impl CuttingToolSpec {
    /// Engraving with a pointed tool (accepted 2026-12-06): (tip radius,
    /// tan of the half angle). Chamfer mill = engraving point / V-bit: its
    /// stored angle is the included angle, up to 150° (the usual V-bits of
    /// 120° and 150°, accepted 2026-12-19); taper mill: the half angle, its tip the
    /// larger of tip Ø / 2 and the corner radius (ball tip as a flat tip of
    /// that radius — assumption). `None`: not a cone (end mill: cylinder).
    pub fn engraving_cone(&self) -> Option<(f64, f64)> {
        let a = self.tip_angle_deg.filter(|a| *a > 0.5)?;
        match self.kind.normalize(self.corner_radius) {
            ToolKind::ChamferMill if a <= MAX_ENGRAVING_ANGLE_DEG + 1e-9 => Some((0.5 * self.tip_diameter, (0.5 * a).to_radians().tan())),
            ToolKind::TaperMill if a < 45.0 => {
                Some(((0.5 * self.tip_diameter).max(self.corner_radius), a.to_radians().tan()))
            }
            _ => None,
        }
    }

    /// M57 — may this tool enter material axially (vertical feed)? Drills
    /// and centre drills by design; milling cutters only when stated as
    /// cutting over centre. Unknown = no (fail-closed).
    pub fn may_enter_axially(&self) -> bool {
        self.kind.is_drill() || self.center_cutting
    }

    /// The Ø the tool is called by: a centre drill's pilot.
    pub fn nominal_diameter(&self) -> f64 {
        self.centre.map_or(self.diameter, |c| c.diameter)
    }

    pub fn end_mill(id: ToolId, name: impl Into<String>, diameter: f64) -> Self {
        Self {
            id,
            name: name.into(),
            diameter,
            flute_length: diameter * 3.0,
            overall_length: diameter * 8.0,
            pocket: Some(1),
            kind: ToolKind::EndMill,
            default_feed: 500.0,
            default_rpm: 6000.0,
            corner_radius: 0.0,
            flutes: if diameter < 4.0 { 2 } else { 3 },
            tip_angle_deg: None,
            tip_diameter: 0.0,
            stepdown: None,
            stepover: None,
            plunge: None,
            assembly_cad: None,
            reach_length: 0.0,
            neck_diameter: None,
            center_cutting: false,
            entry_limits: ToolEntryLimits::default(),
            mount: None,
            tool_material: ToolMaterial::Carbide,
            thread_pitch: 0.0,
            thread_rows: 1,
            centre: None,
            work_fit: WorkFit::General,
            engraving_point: false,
        }
    }

    #[cfg(test)]
    pub fn drill(id: ToolId, name: impl Into<String>, diameter: f64) -> Self {
        Self {
            id,
            name: name.into(),
            diameter,
            flute_length: diameter * 5.0,
            overall_length: diameter * 10.0,
            pocket: Some(1),
            kind: ToolKind::Drill,
            default_feed: 120.0,
            default_rpm: 2500.0,
            corner_radius: 0.0,
            flutes: 2,
            tip_angle_deg: Some(118.0),
            tip_diameter: 0.0,
            stepdown: None,
            stepover: None,
            plunge: None,
            assembly_cad: None,
            reach_length: 0.0,
            neck_diameter: None,
            center_cutting: false,
            entry_limits: ToolEntryLimits::default(),
            mount: None,
            tool_material: ToolMaterial::Carbide,
            thread_pitch: 0.0,
            thread_rows: 1,
            centre: None,
            work_fit: WorkFit::General,
            engraving_point: false,
        }
    }

    #[cfg(test)]
    pub fn face_mill(id: ToolId, name: impl Into<String>, diameter: f64) -> Self {
        Self {
            id,
            name: name.into(),
            diameter,
            flute_length: diameter * 0.4,
            overall_length: diameter * 2.5,
            pocket: Some(1),
            kind: ToolKind::FaceMill,
            default_feed: 800.0,
            default_rpm: 4500.0,
            corner_radius: 0.0,
            flutes: 4,
            tip_angle_deg: None,
            tip_diameter: 0.0,
            stepdown: None,
            stepover: None,
            plunge: None,
            assembly_cad: None,
            reach_length: 0.0,
            neck_diameter: None,
            center_cutting: false,
            entry_limits: ToolEntryLimits::default(),
            mount: None,
            tool_material: ToolMaterial::Carbide,
            thread_pitch: 0.0,
            thread_rows: 1,
            centre: None,
            work_fit: WorkFit::General,
            engraving_point: false,
        }
    }

    /// M45 — usable axial depth: l3 (tip → end of the relieved neck) when the
    /// neck is measured and thinner than the cutting diameter, else the flute
    /// length l2 (a non-relieved body would rub the wall below the flutes).
    pub fn usable_depth(&self) -> f64 {
        match self.neck_diameter {
            Some(d) if d > 0.0 && d < self.diameter - 1e-9 && self.reach_length > self.flute_length => {
                self.reach_length
            }
            _ => self.flute_length,
        }
    }

    /// Depth the tool can reach. Milling cutters: the free length below the
    /// holder (its stick-out); without a holder no limit — whether the tool
    /// passes the walls is the collision check's call, the flute length only
    /// bounds the stepdown. Drills: the flute length.
    pub fn reach_depth(&self) -> f64 {
        if self.kind.is_axial() {
            return self.usable_depth();
        }
        match &self.mount {
            Some(m) => m.stickout.max(self.usable_depth()),
            None => f64::INFINITY,
        }
    }

    pub fn with_pocket(mut self, pocket: u32) -> Self {
        self.pocket = Some(pocket);
        self
    }

    #[cfg(test)]
    pub fn holder_radius(&self) -> f64 {
        if let Some(m) = &self.mount {
            return m.holder_radius();
        }
        (self.diameter * 0.5 * 1.8).max(self.diameter * 0.5 + 1.0)
    }

}

//! Core machining operation data model.

use crate::cam::feasibility::FeasibilityStatus;
use crate::scene::object_id::{FeatureId, OperationId, SetupId, ToolId, ToolpathId};
use glam::DVec3;
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum OperationKind {
    FaceMilling,
    PocketMilling,
    ContourMilling,
    SlotMilling,
    Drilling,
    /// Clear stock AABB down to the feature plane (Prompt 10, no HSM).
    StockClearing,
    /// Engagement-limited clearing (trochoid-style) with optional rest-height filtering.
    AdaptiveClearing,
    /// Phase 14.0 — integrated 3-axis 3D finishing (Z-Level + Parallel on B-Rep).
    ThreeDFinishing,
    /// Chamfer along an edge chain with a chamfer mill (sharp edge broken, or
    /// a chamfer face of the model).
    Chamfering,
    /// Helical thread milling of a hole (internal) or a boss (external).
    ThreadMilling,
    /// Engraving along the centre line of each stroke (end mill Ø ≤ width).
    Engraving,
    /// Reaming a pre-drilled bore to size with a machine reamer: in and out
    /// at feed, no pecking.
    Reaming,
    /// 3D roughing of freeform parts: the stock cleared level by level with
    /// the adaptive core, the part silhouette above each level plus the
    /// allowance kept as an island (terraces).
    ThreeDRoughing,
    /// Tapping a drilled core hole with a machine tap: in at rpm × pitch,
    /// spindle reversed, out (rigid G33.1 or a floating tap holder, by the
    /// machine profile).
    Tapping,
    /// Facing a part face that stands parallel to the tool axis (an end face
    /// along a rotary axis, a side wall) with the cutter's periphery: the
    /// stock beyond the face cleared in levels along the tool axis, the last
    /// pass with the flank on the face.
    SideFacing,
    /// Abwickeln (4-axis simultaneous, accepted 2026-12-09): a groove,
    /// pocket or stroke in a shaft's mantle cut with the rotary axis
    /// turning, the tool radial; the outline unrolled about the axis, cut
    /// along centre lines and rings in layers down to the floor.
    Wrapping,
    /// Mantel abtragen: the stock over a shaft's outer cylinder, the rotary
    /// axis turning (accepted 2026-12-10).
    MantleClearing,
    /// Profil drehfräsen (4-axis simultaneous, accepted 2026-12-10): the
    /// outside of a turned part, the rotary axis turning under a radial
    /// tool that follows the profile ring by ring — roughed in levels with
    /// an end mill (`floor_allowance` left), finished with a ball mill.
    ProfileTurning,
    /// Plasma cutting (accepted 2026-12-11): every contour of a plate cut
    /// through with the torch — holes first, kerf on the scrap side, lead-in
    /// arcs; see [`crate::cam::plasma`].
    PlasmaCutting,
    /// Stufenfräsen (accepted 2026-12-18): a planar face inclined to the
    /// spindle on a machine that cannot tilt — horizontal levels a stair
    /// height apart down to the face, each cleared up to the face (its
    /// allowance, default 0); the stairs between the levels stay. Computed
    /// by the 3D roughing over the face only.
    StepMilling,
    /// V-Carving (accepted 2026-12-19): an engraving cut with a pointed
    /// tool along its centre line, the depth following the local width (V
    /// flanks, sharp corners); where it is wider than the cone reaches at the
    /// maximum depth, the floor is cleared flat. See
    /// `toolpath_gen::vcarve`.
    VCarving,
    /// Rundum 3D (4-axis simultaneous, 2026-12-20): a part given by its
    /// triangles machined all round, the tool radial — roughed in radial
    /// levels with an end mill (`floor_allowance` left), finished with a
    /// ball mill in rings (one helix on an endless axis). See
    /// [`crate::cam::rotary_mesh`].
    RotaryMesh,
    /// V-Carving abgewickelt (4-axis simultaneous, 2026-12-20): a wrapped
    /// feature (lettering in a shaft's mantle) cut with a pointed tool
    /// standing radial along its unrolled centre lines, the depth following
    /// the local width, the rotary axis turning. See
    /// [`crate::cam::wrap::wrap_vcarve_toolpath`].
    WrappedVCarving,
    /// Gravieren abgewickelt (4-axis simultaneous, 2026-12-27): once along
    /// the centre line of a wrapped feature at one depth (`depth`), less only
    /// where the stroke is narrower than the cut; nothing is cleared. See
    /// [`crate::cam::engraving_tool::wrapped_plan`].
    WrappedEngraving,
    /// Zentrieren (2026-12-22): a hole spotted with a centre drill before it
    /// is drilled, so the drill does not wander: rapid over the hole, at
    /// feed down until the cone is as wide as the hole (or the centre
    /// drill), rapid out. Its own operation, or planned for every drilled
    /// hole at once before the drilling (Setup → Machining).
    CenterDrilling,
    /// Rohrende fräsen (4-axis simultaneous, 2026-12-30): the free end of a
    /// round tube cut off the raw tube with a radial end mill along its edge,
    /// the rotary axis turning. See [`crate::cam::tube_end`].
    TubeEnd,
}

impl OperationKind {
    pub fn label(self) -> &'static str {
        match self {
            Self::FaceMilling => t!("operations.kind.face"),
            Self::PocketMilling => t!("operations.kind.pocket"),
            Self::ContourMilling => t!("operations.kind.contour"),
            Self::SlotMilling => t!("operations.kind.slot"),
            Self::Drilling => t!("operations.kind.drill"),
            Self::StockClearing => t!("operations.kind.stock"),
            Self::AdaptiveClearing => t!("operations.kind.adaptive"),
            Self::ThreeDFinishing => t!("operations.kind.threed"),
            Self::Chamfering => t!("operations.kind.chamfer"),
            Self::ThreadMilling => t!("operations.kind.thread"),
            Self::Engraving => t!("operations.kind.engrave"),
            Self::Reaming => t!("operations.kind.ream"),
            Self::ThreeDRoughing => t!("operations.kind.rough3d"),
            Self::Tapping => t!("operations.kind.tap"),
            Self::SideFacing => t!("operations.kind.side_face"),
            Self::Wrapping => t!("operations.kind.wrap"),
            Self::MantleClearing => t!("operations.kind.mantle"),
            Self::ProfileTurning => t!("operations.kind.turning"),
            Self::RotaryMesh => t!("operations.kind.round_mesh"),
            Self::PlasmaCutting => t!("operations.kind.plasma"),
            Self::StepMilling => t!("operations.kind.steps"),
            Self::VCarving => t!("operations.kind.vcarve"),
            Self::WrappedVCarving => t!("operations.kind.wrap_vcarve"),
            Self::WrappedEngraving => t!("operations.kind.wrap_engrave"),
            Self::CenterDrilling => t!("operations.kind.center"),
            Self::TubeEnd => t!("operations.kind.tube_end"),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum RoughFinish {
    #[default]
    Rough,
    Finish,
    Single,
}

impl RoughFinish {}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum LeadStrategy {
    #[default]
    Plunge,
    Ramp,
    Helix,
    None,
    /// M71 — tangential quarter-arc lead-in / lead-out (contour), entered
    /// only where no material stands; otherwise the contour ramp.
    Arc,
    /// M73 — enter from outside the stock (facing rows / adaptive regions);
    /// where that is impossible: facing falls back to the ramp, adaptive
    /// leaves the region out.
    Outside,
}

impl LeadStrategy {}

/// How an intentionally undersized bore gets its size after drilling.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum BoreFinish {
    Reaming,
    /// Metric thread whose nominal diameter is the modelled bore.
    Thread,
}

impl BoreFinish {
    pub fn label_de(self) -> &'static str {
        match self {
            Self::Reaming => t!("operations.bore_finish.reaming"),
            Self::Thread => t!("operations.bore_finish.thread"),
        }
    }

    /// Plausibility of drill Ø `drill` for a bore Ø `bore`: a warning, if any.
    pub fn warning(self, drill: f64, bore: f64) -> Option<String> {
        match self {
            // Usual reaming allowances stay below 0.5 mm on the diameter.
            Self::Reaming => (bore - drill > 0.5 + 1e-6).then(|| {
                t!("operations.bore_finish.ream_allowance", a = format!("{:.2}", bore - drill))
            }),
            // Core drill = nominal diameter − pitch (DIN 336), coarse pitch ISO 261.
            Self::Thread => {
                const COARSE: [(f64, f64); 13] = [
                    (2.0, 0.4),
                    (2.5, 0.45),
                    (3.0, 0.5),
                    (4.0, 0.7),
                    (5.0, 0.8),
                    (6.0, 1.0),
                    (8.0, 1.25),
                    (10.0, 1.5),
                    (12.0, 1.75),
                    (14.0, 2.0),
                    (16.0, 2.0),
                    (20.0, 2.5),
                    (24.0, 3.0),
                ];
                match COARSE.iter().find(|(d, _)| (d - bore).abs() <= 0.05) {
                    None => Some(t!("operations.bore_finish.not_coarse", d = format!("{bore:.2}"))),
                    Some((d, p)) => {
                        // Tables round the core drill to 0.05 mm (M4: 3.3, M8: 6.8, M12: 10.2).
                        let core = d - p;
                        ((drill - core).abs() > 0.1 + 1e-6).then(|| {
                            t!("operations.bore_finish.core_mismatch", d = format!("{d:.1}"), p = p, core = format!("{core:.2}"), drill = format!("{drill:.2}"))
                        })
                    }
                }
            }
        }
    }
}

/// Bridges left between part and surrounding stock, measured from the stock
/// underside.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct HoldingTabs {
    pub count: u32,
    /// Width of the remaining bridge along the contour [mm].
    pub width: f64,
    pub height: f64,
}

impl Default for HoldingTabs {
    fn default() -> Self {
        Self {
            count: 4,
            width: 5.0,
            height: 1.5,
        }
    }
}

impl HoldingTabs {
    /// For a window in a tube: two that are quickly broken out of a thin wall.
    pub fn of_tube_window() -> Self {
        Self { count: 2, width: 2.0, height: 0.5 }
    }
}

/// Direction of the rows of a 3D finishing.
#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
pub struct RowDirection {
    /// Angle of the rows to X, about the tool axis [°].
    pub angle_deg: f64,
    /// Then once more at right angles to them.
    pub cross: bool,
    /// On a relief: more rows between them where it falls away sideways, so
    /// that the step-over holds on the surface, not only seen from above.
    #[serde(default)]
    pub even: bool,
}

impl RowDirection {
    pub fn is_default(&self) -> bool {
        *self == Self::default()
    }

    /// Along X, once.
    pub fn along_x(&self) -> bool {
        self.angle_deg == 0.0 && !self.cross
    }
}

/// Editable machining operation — parameters for Phase-9 toolpath generation.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CamOperation {
    pub id: OperationId,
    pub kind: OperationKind,
    pub name: String,
    pub feature_id: FeatureId,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tool_id: Option<ToolId>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub setup_id: Option<SetupId>,
    /// Cutting depth [mm].
    pub depth: f64,
    /// Safe retract / clearance above top [mm].
    pub clearance: f64,
    /// Axial stepdown [mm].
    pub stepdown: f64,
    /// Radial stepover [mm] (0 for drilling).
    pub stepover: f64,
    /// Feed rate [mm/min].
    pub feed_rate: f64,
    /// Spindle speed [rpm].
    pub spindle_rpm: f64,
    /// Tool approach / machining direction (unit, CAD world).
    pub approach: DVec3,
    pub lead_in: LeadStrategy,
    pub lead_out: LeadStrategy,
    pub rough_finish: RoughFinish,
    pub enabled: bool,
    #[serde(default)]
    pub feasibility: FeasibilityStatus,
    /// Feasibility before the last path generation lowered it; restored when
    /// the paths are generated again (`None` after a new validation).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub feasibility_before_paths: Option<FeasibilityStatus>,
    /// Filled in Phase 9 when a path is generated.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub toolpath_id: Option<ToolpathId>,
    /// Sort key within the plan (lower first).
    pub sequence: u32,
    /// Geometric strategy rationale (Phase 14).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub strategy_notes: Vec<String>,
    /// StockClearing: when true, XY region follows the linked feature (+ lead), not full stock.
    /// Set by the auto-planner for overhang clears tied to a PlanarFace.
    #[serde(default)]
    pub feature_bound_region: bool,
    /// M69 — ContourMilling: adaptive profiling (adaptive core, engagement
    /// controlled) — clears the stock outside the contour, ends on it.
    #[serde(default)]
    pub adaptive_profile: bool,
    /// M70 — Drilling: helix boring with a milling cutter (circular helix
    /// interpolation, levels ≤ the entry rule) instead of an axial drill cycle.
    #[serde(default)]
    pub helix_bore: bool,
    /// 3D finishing of a relief with a smaller ball after another one
    /// (3D-Restschlichten, accepted 2026-12-16): only where that left
    /// material.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub rest_finish: bool,
    /// 3D finishing only along the inner edges the cutter touches on two
    /// sides (Kehlen nachfahren / pencil, 2026-12-27).
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub pencil: bool,
    /// Ecken nacharbeiten (2027-01-01): only the corners a larger cutter of
    /// the operations before on this pocket or contour did not get into.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub corners: bool,
    /// Runs after this operation of the same feature and kind: a copy after
    /// its original, a finer pencil pass after the coarser one.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub runs_after: Option<OperationId>,
    /// 3D finishing in rows: their direction (2026-12-27).
    #[serde(default, skip_serializing_if = "RowDirection::is_default")]
    pub rows: RowDirection,
    /// 3D finishing: the surface chosen in levels (2026-12-28); the step-over
    /// follows it with every tool and material.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub surface_level: Option<crate::cam::surface_level::SurfaceLevel>,
    /// Rest of a later clamping (2026-12-23): what an earlier clamping
    /// milled here with a larger tool left standing ("Einspannung 1:
    /// Taschenfräsen … (Ø6)"); its path cuts only where that stock is.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rest_of: Option<String>,
    /// Bohrungsgrund planen (accepted 2026-12-08): helix boring only of the
    /// drill point left at the bottom of a drilled blind hole with a flat
    /// floor, from where the bore has its full Ø (after the drilling).
    #[serde(default)]
    pub bore_floor: bool,
    /// M72 — PocketMilling: dogbone reliefs in sharp inner corners (cut past
    /// the CAD corner on purpose; the part check exempts exactly these zones).
    #[serde(default)]
    pub dogbone: bool,
    /// Drilling — counterbore / countersink of this hole is made elsewhere (by
    /// hand, other setup): its absence does not block the export.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub steps_elsewhere: bool,
    /// Drilling — the bore is brought to size elsewhere; the drill is meant to be
    /// smaller.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bore_finish: Option<BoreFinish>,
    /// Contour milling and helical boring: radius compensation at the
    /// control for the wear (G41/G42), the correction per side in the
    /// program [mm] ([`crate::cam::cutter_comp`]).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cutter_comp: Option<f64>,
    /// ContourMilling that cuts the part free: holding tabs.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tabs: Option<HoldingTabs>,
    /// M73 — entry parameters (ramp / helix slope, entry feed).
    #[serde(default)]
    pub entry: EntryParams,
    /// Planfräsen: path pattern.
    #[serde(default)]
    pub face_pattern: FacePattern,
    /// Planfräsen: area it faces (default the whole stock top).
    #[serde(default)]
    pub face_region: FaceRegion,
    /// 3D-Schruppen: the area it clears.
    #[serde(default)]
    pub rough_region: RoughRegion,
    /// 3D-Schruppen: no deeper than this below the stock top [mm]; 0: down
    /// to the lowest point of the feature / part.
    #[serde(default)]
    pub rough_depth: f64,
    /// Stock / adaptive clearing of a face: stop this far above the target
    /// plane [mm] — the finishing allowance a following Planfräsen takes.
    #[serde(default)]
    pub floor_allowance: f64,
    /// Adaptive clearing: allowance left on floor and walls, finished in the
    /// last passes of this operation (count × mm per pass).
    #[serde(default)]
    pub finish: FinishPasses,
    /// Fasen: chamfer width and tip offset.
    #[serde(default)]
    pub chamfer: ChamferParams,
    /// Gewindefräsen: the thread.
    #[serde(default)]
    pub thread: crate::cam::thread::ThreadSpec,
    /// Plasma cutting: the one contour it cuts (`None`: every contour of the
    /// part).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub plasma_contour: Option<crate::cam::plasma::PlasmaContour>,
    /// The laser engraves the drawing of the feature instead of cutting.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub laser_engrave: bool,
    /// A tool that does not fit the feature, wanted all the same.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tool_anyway: Option<crate::cam::tool_anyway::ToolAnyway>,
}

/// Fasen: width of the chamfer (horizontal leg, sharp edge broken) and how
/// far the tool tip goes below the chamfer (so the tip does not cut its
/// bottom edge). Defaults 0.5 / 0.5 mm (settings, not manufacturer values).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct ChamferParams {
    #[serde(default = "ChamferParams::default_width")]
    pub width: f64,
    #[serde(default = "ChamferParams::default_tip_offset")]
    pub tip_offset: f64,
}

impl ChamferParams {
    fn default_width() -> f64 {
        0.5
    }
    fn default_tip_offset() -> f64 {
        0.5
    }
}

impl Default for ChamferParams {
    fn default() -> Self {
        Self { width: Self::default_width(), tip_offset: Self::default_tip_offset() }
    }
}

/// Finishing passes at the end of an adaptive clearing: the clearing leaves
/// `passes × step` on the floor (axial) and on the walls (radial); each
/// finishing pass then takes `step`. 0 passes = off.
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub struct FinishPasses {
    #[serde(default)]
    pub floor_passes: u32,
    #[serde(default)]
    pub floor_step: f64,
    #[serde(default)]
    pub wall_passes: u32,
    #[serde(default)]
    pub wall_step: f64,
}

impl FinishPasses {
    /// Axial allowance the clearing leaves on the floor [mm].
    pub fn floor_total(&self) -> f64 {
        self.floor_passes as f64 * self.floor_step.max(0.0)
    }
    /// Radial allowance the clearing leaves on the walls [mm].
    pub fn wall_total(&self) -> f64 {
        self.wall_passes as f64 * self.wall_step.max(0.0)
    }

    /// Smallest allowance with islands in the region [mm]: the adaptive core
    /// works on an integer grid and lets the tool edge come up to ~0.25 mm
    /// closer than planned (measured on the gallery) — less would rough into
    /// the island; and a finishing pass needs a layer it really cuts.
    pub const ISLAND_MIN_MM: f64 = 0.3;

    /// Wall passes only where some are set, with [`Self::ISLAND_MIN_MM`] in
    /// total at least (the step is raised, never lowered).
    pub fn with_wall_minimum(self) -> Self {
        if self.wall_passes == 0 {
            return self;
        }
        let full = self.with_island_minimum();
        Self { wall_step: full.wall_step, ..self }
    }

    /// Auto-plan default with islands: one finishing pass of the minimum on
    /// floor and walls.
    pub fn island_default() -> Self {
        Self {
            floor_passes: 1,
            floor_step: Self::ISLAND_MIN_MM,
            wall_passes: 1,
            wall_step: Self::ISLAND_MIN_MM,
        }
    }

    /// With islands: at least one pass and `ISLAND_MIN_MM` in total on floor
    /// and walls (the step is raised, never lowered).
    pub fn with_island_minimum(self) -> Self {
        let fix = |n: u32, step: f64| {
            let n = n.max(1);
            let min_step = ((Self::ISLAND_MIN_MM / n as f64) * 100.0).ceil() / 100.0;
            (n, step.max(min_step))
        };
        let (floor_passes, floor_step) = fix(self.floor_passes, self.floor_step);
        let (wall_passes, wall_step) = fix(self.wall_passes, self.wall_step);
        Self { floor_passes, floor_step, wall_passes, wall_step }
    }
}

#[cfg(test)]
mod finish_passes_tests {
    use super::FinishPasses;

    #[test]
    fn island_minimum_is_never_undercut() {
        let f = FinishPasses::default().with_island_minimum();
        assert_eq!((f.floor_passes, f.wall_passes), (1, 1));
        assert!(f.floor_total() >= 0.3 - 1e-9 && f.wall_total() >= 0.3 - 1e-9);
        // 3 × 0.05 → 3 × 0.1; more stays as it is.
        let f = FinishPasses { floor_passes: 3, floor_step: 0.05, wall_passes: 2, wall_step: 0.5 }
            .with_island_minimum();
        assert!((f.floor_step - 0.1).abs() < 1e-9 && (f.wall_step - 0.5).abs() < 1e-9);
        assert_eq!(FinishPasses::island_default(), FinishPasses::island_default().with_island_minimum());
    }
}

/// Planfräsen path pattern. `Spiral`: closed rings from outside to inside
/// with corner radii of ¼ Dc for an even load (practice guidance given by
/// the user: „Spirale von außen nach innen mit Eckenradien ca. ¼–½ D“ —
/// no primary manufacturer source checked yet); `Zigzag`: rows back and
/// forth; `Trochoidal`: engagement-controlled clearing (the adaptive core,
/// HEM cutting values) on every layer.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum FacePattern {
    #[default]
    Zigzag,
    Spiral,
    Trochoidal,
}

impl FacePattern {
    pub const ALL: [FacePattern; 3] = [FacePattern::Spiral, FacePattern::Zigzag, FacePattern::Trochoidal];

    pub fn label(self) -> &'static str {
        match self {
            Self::Zigzag => "Zickzack",
            Self::Spiral => "Spirale außen → innen",
            Self::Trochoidal => "Trochoidal (Wirbelfräsen)",
        }
    }
}

/// Planfräsen: the area faced. `Stock` (default, as common CAM face
/// operations): the stock outline on the face plane plus the lead of one
/// tool radius beyond its edge — the whole stock top comes down to the
/// plane. Only when the face is the outermost of the part (nothing of it
/// above the plane); otherwise the face's own outline. `PartHull`: the
/// convex hull of the part footprint (stock beside it stays standing).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum FaceRegion {
    #[default]
    Stock,
    PartHull,
}

impl FaceRegion {
    pub const ALL: [FaceRegion; 2] = [FaceRegion::Stock, FaceRegion::PartHull];

    pub fn label(self) -> &'static str {
        match self {
            Self::Stock => "Ganzes Rohteil",
            Self::PartHull => "Bauteil-Umriss (Hülle)",
        }
    }
}

/// 3D-Schruppen: the area cleared (two tiles since 2026-12-17).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum RoughRegion {
    /// Operations from before the choice, and every free-form surface: a
    /// free-form feature only over itself, any other feature the whole stock
    /// down to the feature's lowest point.
    #[default]
    Auto,
    /// Over the feature, one tool radius beyond its extent.
    Feature,
    /// The whole stock around the part, down to the part's lowest point.
    Part,
}

impl RoughRegion {
    pub fn label(self) -> &'static str {
        match self {
            Self::Auto => t!("rough3d.region_auto"),
            Self::Feature => t!("rough3d.region_feature"),
            Self::Part => t!("rough3d.region_part"),
        }
    }

    /// „Only the feature“ for a feature of this kind (a free-form surface is
    /// cleared so without a choice).
    pub fn feature_only(kind: crate::cam::feature::FeatureKind) -> Self {
        if kind == crate::cam::feature::FeatureKind::Freeform { Self::Auto } else { Self::Feature }
    }

    /// Clears only over a feature of this kind.
    pub fn is_feature_only(self, kind: crate::cam::feature::FeatureKind) -> bool {
        self == Self::Feature || self == Self::feature_only(kind)
    }
}

/// M73 — entry parameters of an operation. `None` = strategy default.
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub struct EntryParams {
    /// Ramp / helix slope (rise over run); clamped to ≤ 0.25 (1:4, the limit
    /// of the entry guard) and ≥ 0.01.
    #[serde(default)]
    pub slope: Option<f64>,
    /// Entry feed as a fraction of the path feed (0.05 … 1.0).
    #[serde(default)]
    pub feed_factor: Option<f64>,
    /// Adaptive clearing: stock side the entry from outside starts at.
    #[serde(default)]
    pub side: EntrySide,
    /// Safety distance tool edge → stock for an entry from outside [mm]
    /// (the blank is never exactly to size); `None` = the session value, by
    /// default one tool diameter.
    #[serde(default)]
    pub outside_clearance: Option<f64>,
}

impl EntryParams {
    /// Safety distance tool edge → stock for entering from outside [mm].
    pub fn outside_clearance_mm(&self, tool_diameter: f64) -> f64 {
        self.outside_clearance.unwrap_or(tool_diameter).max(0.0)
    }
}

/// Stock side of the entry from outside (adaptive clearing). `Wcs` (default):
/// nearest to the work zero; `Auto`: the side without clamping (jaws), else
/// the core's own choice.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum EntrySide {
    Auto,
    XNeg,
    XPos,
    YNeg,
    YPos,
    /// Nearest to the work zero (WCS origin) — the default: paths start at
    /// the WCS as far as the entry rules allow.
    #[default]
    Wcs,
}

impl EntrySide {
    pub const ALL: [EntrySide; 6] = [Self::Wcs, Self::Auto, Self::XNeg, Self::XPos, Self::YNeg, Self::YPos];

    pub fn label(self) -> &'static str {
        match self {
            Self::Auto => "Automatisch (Seite ohne Spannmittel)",
            Self::XNeg => "−X",
            Self::XPos => "+X",
            Self::YNeg => "−Y",
            Self::YPos => "+Y",
            Self::Wcs => "Am Nullpunkt (WCS)",
        }
    }

    /// Unit direction (world XY) from the stock centre to this side.
    pub fn dir(self) -> Option<(f64, f64)> {
        match self {
            Self::Auto | Self::Wcs => None,
            Self::XNeg => Some((-1.0, 0.0)),
            Self::XPos => Some((1.0, 0.0)),
            Self::YNeg => Some((0.0, -1.0)),
            Self::YPos => Some((0.0, 1.0)),
        }
    }
}

impl EntryParams {
    pub const MAX_SLOPE: f64 = 0.25;
    pub fn feed_factor(&self) -> Option<f64> {
        self.feed_factor.map(|f| f.clamp(0.05, 1.0))
    }
}

impl CamOperation {
    /// Radius compensation for the wear on or off. A contour gets the lead-in
    /// arc with it: a ramp runs back and forth, there it cannot go on.
    pub fn set_cutter_comp(&mut self, on: bool) {
        self.cutter_comp = on.then_some(0.0);
        if on && self.kind == OperationKind::ContourMilling {
            self.lead_in = LeadStrategy::Arc;
        }
    }

    /// Operations that can carry the radius compensation for the wear: they
    /// run along the finished edge with a way in from the side.
    pub fn can_compensate(&self) -> bool {
        match self.kind {
            OperationKind::ContourMilling => !self.adaptive_profile && self.tabs.is_none(),
            OperationKind::Drilling => self.helix_bore && !self.bore_floor,
            _ => false,
        }
    }

    /// Ecken nacharbeiten between the roughing of a pocket and its „Wand
    /// schlichten“: it leaves the allowance on the walls.
    pub fn reworks_before_wall(&self) -> bool {
        self.corners && self.rough_finish == RoughFinish::Rough
    }

    /// 3D-Schruppen of the whole part (no feature's own operation).
    pub fn roughs_whole_part(&self) -> bool {
        self.kind == OperationKind::ThreeDRoughing && self.rough_region == RoughRegion::Part
    }

    pub fn base(
        id: OperationId,
        kind: OperationKind,
        name: impl Into<String>,
        feature_id: FeatureId,
    ) -> Self {
        Self {
            id,
            kind,
            name: name.into(),
            feature_id,
            tool_id: None,
            setup_id: None,
            depth: 0.0,
            clearance: 5.0,
            stepdown: 1.0,
            stepover: 2.0,
            feed_rate: 500.0,
            spindle_rpm: 6000.0,
            approach: DVec3::Z,
            lead_in: LeadStrategy::Plunge,
            lead_out: LeadStrategy::None,
            rough_finish: RoughFinish::Single,
            enabled: true,
            feasibility: FeasibilityStatus::Unknown,
            feasibility_before_paths: None,
            toolpath_id: None,
            sequence: 0,
            strategy_notes: Vec::new(),
            feature_bound_region: false,
            adaptive_profile: false,
            helix_bore: false,
            rest_finish: false,
            pencil: false,
            corners: false,
            rows: Default::default(),
            surface_level: None,
            rest_of: None,
            tool_anyway: None,
            bore_floor: false,
            cutter_comp: None,
            dogbone: false,
            tabs: None,
            steps_elsewhere: false,
            runs_after: None,
            bore_finish: None,
            entry: EntryParams::default(),
            face_pattern: FacePattern::default(),
            face_region: FaceRegion::default(),
            rough_region: RoughRegion::default(),
            rough_depth: 0.0,
            floor_allowance: 0.0,
            finish: Default::default(),
            chamfer: Default::default(),
            thread: Default::default(),
            plasma_contour: None,
            laser_engrave: false,
        }
    }
}

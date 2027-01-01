//! Feature → operation mapping and tool/setup assignment.

use crate::geometry::portable::PlaneLength;
use crate::cam::feature::{CamFeature, FeatureKind};
use crate::cam::operations::{self, CamOperation, OperationKind, RoughFinish};
use crate::cam::setup::CamSetup;
use crate::cam::stock::StockBox;
use crate::cam::strategy::{StrategyVerdict, evaluate_strategy};
use crate::cam::tolerance::dirs_codirectional;
use crate::cam::tool::{CuttingToolSpec, ToolKind, WorkFit, by_work};
use crate::cam::validation::max_facing_tool_diameter;
use crate::cam::wcs::WcsFrame;
use crate::scene::object_id::{FeatureId, IdGenerator, OperationId, SetupId, ToolId};
use glam::DVec3;

pub struct AutoPlanInput<'a> {
    pub features: &'a [CamFeature],
    pub tools: &'a [CuttingToolSpec],
    pub setups: &'a mut Vec<CamSetup>,
    /// World origin hint for new setups (e.g. stock min or WCS).
    pub origin_hint: DVec3,
    /// Optional Rohteil — triggers StockClearing before facing when overhang.
    pub stock: Option<&'a StockBox>,
    /// Central machine capability (max 3+1, rotary positioning only).
    pub kinematics: &'a crate::cam::machine_kinematics::MachineKinematics,
    /// M55 — plan only these features with this main strategy (None = all
    /// features, strategy by feature kind as before).
    pub scope: Option<&'a PlanScope>,
    /// B-Rep of each body (world pose) — pockets with an open side whose
    /// entry from outside is certain need no helix room (2026-12-05).
    /// `None`: not known, every pocket needs its helix.
    pub body_brep: Option<&'a std::collections::HashMap<crate::scene::object_id::BodyId, std::path::PathBuf>>,
    /// Meshes of the relief bodies: the finishing ball follows how fine the
    /// relief is. `None`: not known, the largest ball.
    pub reliefs: Option<&'a super::relief_detail::Reliefs>,
    /// Counts the features worked through (progress display); `None`: not shown.
    pub progress: Option<&'a std::sync::atomic::AtomicUsize>,
    /// Zentrieren before drilling (Setup → Machine): every hole drilled with
    /// a drill gets a centre drilling before it, all of them in a row.
    pub center_drill: bool,
    /// A later clamping (2026-12-23): the part lies as it is clamped, the
    /// spindle works what faces it. A feature it cannot reach is for another
    /// clamping: left out, no path along a normal the spindle cannot take.
    pub reachable_only: bool,
}

/// M55 — scoped auto plan: the marked features and the strategy the user
/// chose on the ribbon. The planner adds the steps the strategy needs
/// (rough / finish, clearing above a face) itself.
#[derive(Debug, Clone)]
pub struct PlanScope {
    pub features: Vec<FeatureId>,
    pub strategy: OperationKind,
}

/// What to do instead of a strategy that does not fit the feature.
fn scoped_hint(kind: FeatureKind) -> String {
    let tile = match kind {
        FeatureKind::PlanarFace => t!("planning.tile.face_tiles"),
        FeatureKind::Pocket => t!("planning.tile.pocket"),
        FeatureKind::Contour | FeatureKind::Boss => t!("planning.tile.contour"),
        FeatureKind::Slot => t!("planning.tile.slot"),
        FeatureKind::Hole => t!("planning.tile.drill"),
        FeatureKind::Chamfer => t!("planning.tile.chamfer"),
        FeatureKind::Engraving => t!("planning.tile.engrave"),
        FeatureKind::Freeform => t!("planning.tile.threed"),
        FeatureKind::Wrapped => t!("planning.tile.wrap"),
        FeatureKind::Mantle => t!("planning.tile.mantle"),
        FeatureKind::Turned => t!("planning.tile.turning"),
        FeatureKind::RoundMesh => t!("planning.tile.round_mesh"),
        FeatureKind::TubeEnd => t!("planning.tile.tube_end"),
        FeatureKind::Other => return t!("planning.no_tile_for_feature").into(),
    };
    t!("planning.choose_tile", tile = tile)
}

/// M55 — does the chosen strategy fit the feature? Returns the planner's base
/// operation kind for the feature, or the reason why the strategy does not
/// fit (the request is refused, never silently replaced).
pub fn scoped_base_kind(
    feature_kind: FeatureKind,
    strategy: OperationKind,
) -> Result<OperationKind, String> {
    use OperationKind as K;
    let ok = match (feature_kind, strategy) {
        (FeatureKind::PlanarFace, K::FaceMilling | K::StockClearing | K::AdaptiveClearing) => {
            Some(K::FaceMilling)
        }
        (FeatureKind::PlanarFace, K::SideFacing) => Some(K::SideFacing),
        (FeatureKind::PlanarFace, K::StepMilling) => Some(K::StepMilling),
        (FeatureKind::Wrapped, K::Wrapping) => Some(K::Wrapping),
        (FeatureKind::Wrapped, K::WrappedVCarving) => Some(K::WrappedVCarving),
        (FeatureKind::Wrapped, K::WrappedEngraving) => Some(K::WrappedEngraving),
        (FeatureKind::Mantle, K::MantleClearing) => Some(K::MantleClearing),
        (FeatureKind::Turned, K::ProfileTurning) => Some(K::ProfileTurning),
        (FeatureKind::RoundMesh, K::RotaryMesh) => Some(K::RotaryMesh),
        (FeatureKind::TubeEnd, K::TubeEnd) => Some(K::TubeEnd),
        (FeatureKind::Pocket, K::PocketMilling) => Some(K::PocketMilling),
        (FeatureKind::Contour | FeatureKind::Boss, K::ContourMilling) => Some(K::ContourMilling),
        (FeatureKind::Slot, K::SlotMilling) => Some(K::SlotMilling),
        (FeatureKind::Hole, K::Drilling) => Some(K::Drilling),
        (FeatureKind::Hole | FeatureKind::Boss, K::ThreadMilling) => Some(K::ThreadMilling),
        (FeatureKind::Hole, K::Reaming) => Some(K::Reaming),
        (FeatureKind::Hole, K::CenterDrilling) => Some(K::CenterDrilling),
        (FeatureKind::Hole, K::Tapping) => Some(K::Tapping),
        (FeatureKind::Chamfer, K::Chamfering) => Some(K::Chamfering),
        (FeatureKind::Engraving, K::Engraving) => Some(K::Engraving),
        (FeatureKind::Engraving, K::VCarving) => Some(K::VCarving),
        (FeatureKind::Freeform, K::ThreeDRoughing | K::ThreeDFinishing) => Some(strategy),
        _ => None,
    };
    ok.ok_or_else(|| {
        let fits = match feature_kind {
            FeatureKind::PlanarFace => t!("planning.fits.face"),
            FeatureKind::Pocket => t!("planning.fits.pocket"),
            FeatureKind::Contour => t!("planning.fits.contour"),
            FeatureKind::Slot => t!("planning.fits.slot"),
            FeatureKind::Hole => t!("planning.fits.hole"),
            FeatureKind::Boss => t!("planning.fits.boss"),
            FeatureKind::Chamfer => t!("planning.fits.chamfer"),
            FeatureKind::Engraving => t!("planning.fits.engrave"),
            FeatureKind::Freeform => t!("planning.fits.freeform"),
            FeatureKind::Wrapped => t!("planning.fits.wrapped"),
            FeatureKind::Mantle => t!("planning.fits.mantle"),
            FeatureKind::Turned => t!("planning.fits.turned"),
            FeatureKind::RoundMesh => t!("planning.fits.round_mesh"),
            FeatureKind::TubeEnd => t!("planning.fits.tube_end"),
            FeatureKind::Other => t!("planning.fits.other"),
        };
        t!(
            "planning.strategy_mismatch",
            strategy = strategy.label(),
            kind = feature_kind.label(),
            fits = fits
        )
    })
}

/// [`scoped_base_kind`] of one feature: a window in a round tube is cleared
/// or cut out along its edge.
pub fn scoped_base_kind_of(feat: &CamFeature, strategy: OperationKind) -> Result<OperationKind, String> {
    if feat.is_tube_window() && strategy == OperationKind::ContourMilling {
        return Ok(strategy);
    }
    scoped_base_kind(feat.kind, strategy)
}

/// A contour inside its outline: an opening, a window in a round tube.
fn cuts_inside(feat: &CamFeature, kind: OperationKind) -> bool {
    kind == OperationKind::ContourMilling && (feat.inner_contour || feat.is_tube_window())
}

/// Strategies a feature of `feature_kind` can be planned with, as its tile
/// would plan them (operation window: switching an operation's strategy).
pub fn switchable_kinds(feature_kind: FeatureKind) -> Vec<OperationKind> {
    use OperationKind as K;
    // 3D roughing / finishing take any 3-axis feature (the tiles do).
    let three_d = matches!(
        feature_kind,
        FeatureKind::PlanarFace
            | FeatureKind::Pocket
            | FeatureKind::Contour
            | FeatureKind::Boss
            | FeatureKind::Slot
            | FeatureKind::Hole
            | FeatureKind::Freeform
    );
    [
        K::FaceMilling,
        K::SideFacing,
        K::StockClearing,
        K::AdaptiveClearing,
        K::PocketMilling,
        K::ContourMilling,
        K::SlotMilling,
        K::CenterDrilling,
        K::Drilling,
        K::Reaming,
        K::Tapping,
        K::ThreadMilling,
        K::Chamfering,
        K::Engraving,
        K::VCarving,
        K::StepMilling,
        K::ThreeDRoughing,
        K::ThreeDFinishing,
        K::Wrapping,
        K::WrappedVCarving,
        K::WrappedEngraving,
        K::MantleClearing,
        K::ProfileTurning,
        K::RotaryMesh,
        K::TubeEnd,
    ]
    .into_iter()
    .filter(|k| {
        scoped_base_kind(feature_kind, *k).is_ok()
            || (three_d && matches!(k, K::ThreeDRoughing | K::ThreeDFinishing))
    })
    .collect()
}

/// Strategies that are added beside an operation of `old` instead of
/// replacing it (the drilled core hole stays for reaming, tapping and thread
/// milling; the 3D roughing stays before the 3D finishing).
pub fn switch_keeps(old: OperationKind, new: OperationKind) -> bool {
    use OperationKind as K;
    matches!(
        (old, new),
        (K::Drilling, K::Reaming | K::Tapping | K::ThreadMilling) | (K::ThreeDRoughing, K::ThreeDFinishing)
    )
}

#[cfg_attr(not(test), allow(dead_code))]
pub struct AutoPlanResult {
    pub operations: Vec<CamOperation>,
    pub summary: String,
    /// Features skipped because no geometrically suitable auto strategy.
    pub excluded: usize,
    /// Feature + concrete reason for exclusions / non-executable orientations,
    /// with the alternatives searched.
    pub findings: Vec<crate::cam::machine_kinematics::MachineFinding>,
}

fn tool_kind_ok(want: ToolKind, tool_kind: ToolKind, feature: &CamFeature) -> bool {
    match want {
        ToolKind::Drill => {
            tool_kind == ToolKind::Drill
                || (tool_kind == ToolKind::EndMill && feature.kind == FeatureKind::Hole)
                || (tool_kind == ToolKind::BullNose && feature.kind == FeatureKind::Hole)
        }
        ToolKind::FaceMill => matches!(
            tool_kind,
            ToolKind::FaceMill | ToolKind::EndMill | ToolKind::BullNose
        ),
        // Pocket / contour / slot: shaft mills from the library table (not face mills).
        ToolKind::EndMill => matches!(
            tool_kind,
            ToolKind::EndMill | ToolKind::BullNose | ToolKind::BallMill
        ),
        other => tool_kind == other,
    }
}

use crate::geometry::tolerances::INNER_CONTOUR_CLEARANCE_MM;

/// Largest cutter Ø for Konturfräsen inside an opening: the widest circle
/// that still runs round inside its outline, less the room on both sides
/// (a slanted slot is as narrow as it is across, not as its box).
fn inner_contour_max_tool_d(feat: &CamFeature) -> f64 {
    inner_contour_width(feat) - 2.0 * INNER_CONTOUR_CLEARANCE_MM
}

/// Narrowest width of an opening: twice the largest inward offset of its
/// outline that leaves a ring; without an outline its smaller size.
fn inner_contour_width(feat: &CamFeature) -> f64 {
    let boxed = feat.dimensions.primary.min(feat.dimensions.secondary);
    let up = feat.orientation.normalize_or_zero();
    let x_hat = if up.z.abs() < 0.9 { up.cross(DVec3::Z) } else { up.cross(DVec3::X) }.normalize_or_zero();
    let y_hat = up.cross(x_hat).normalize_or_zero();
    let ring: Vec<(f64, f64)> = feat.boundary_polyline.iter().map(|p| (p.dot(x_hat), p.dot(y_hat))).collect();
    if ring.len() < 3 {
        return boxed;
    }
    let fits = |r: f64| !crate::cam::toolpath_gen::poly_offset::offset_closed_xy_inward_multi(&ring, -r).is_empty();
    let (mut lo, mut hi) = (0.0, boxed * 0.5);
    for _ in 0..30 {
        let mid = 0.5 * (lo + hi);
        if fits(mid) {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    2.0 * lo
}

/// Corners of an opening's outline the cutter cannot reach (turning by more
/// than 30° with the material on their outside): it leaves its radius there.
pub(crate) fn inner_corner_count(poly: &[DVec3], axis: DVec3) -> usize {
    let up = axis.normalize_or_zero();
    let x_hat = if up.z.abs() < 0.9 { up.cross(DVec3::Z) } else { up.cross(DVec3::X) }.normalize_or_zero();
    let y_hat = up.cross(x_hat).normalize_or_zero();
    let mut ring: Vec<(f64, f64)> = poly.iter().map(|p| (p.dot(x_hat), p.dot(y_hat))).collect();
    if ring.len() > 1 && ring.first() == ring.last() {
        ring.pop();
    }
    let n = ring.len();
    if n < 3 {
        return 0;
    }
    let area: f64 = (0..n).map(|i| ring[i].0 * ring[(i + 1) % n].1 - ring[(i + 1) % n].0 * ring[i].1).sum();
    (0..n)
        .filter(|&i| {
            let (a, p, c) = (ring[(i + n - 1) % n], ring[i], ring[(i + 1) % n]);
            let (e1, e2) = ((p.0 - a.0, p.1 - a.1), (c.0 - p.0, c.1 - p.1));
            let (l1, l2) = (e1.0.plane_len(e1.1), e2.0.plane_len(e2.1));
            if l1 < 1e-9 || l2 < 1e-9 {
                return false;
            }
            let cross = e1.0 * e2.1 - e1.1 * e2.0;
            let cos_t = ((e1.0 * e2.0 + e1.1 * e2.1) / (l1 * l2)).clamp(-1.0, 1.0);
            // A convex corner of the outline is a corner of the material
            // round the opening.
            cross * area > 0.0 && cos_t.acos() > 30f64.to_radians()
        })
        .count()
}

/// How well a cutter suits the work material where a flat one is asked for:
/// a ball mill made for it is no reason to leave a flat one.
fn flat_fit(t: &CuttingToolSpec) -> WorkFit {
    if t.kind == ToolKind::BallMill { t.work_fit.max(WorkFit::General) } else { t.work_fit }
}

/// The best answer of `pick` among the tools made for the work material,
/// else among those for all, else among those for others: the first that is
/// `good`. Without a good one: `pick` among all tools.
fn first_by_work<T>(
    tools: &[CuttingToolSpec],
    pick: impl Fn(&[CuttingToolSpec]) -> Option<T>,
    good: impl Fn(&T) -> bool,
) -> Option<T> {
    if tools.iter().any(|t| flat_fit(t) != flat_fit(&tools[0])) {
        for fit in WorkFit::ALL {
            let some: Vec<CuttingToolSpec> = tools.iter().filter(|t| flat_fit(t) == fit).cloned().collect();
            if let Some(r) = (!some.is_empty()).then(|| pick(&some)).flatten().filter(&good) {
                return Some(r);
            }
        }
    }
    pick(tools)
}

fn pick_tool(
    tools: &[CuttingToolSpec],
    kind: OperationKind,
    feature: &CamFeature,
    max_diameter: Option<f64>,
) -> Option<ToolId> {
    let want = match kind {
        OperationKind::Drilling => ToolKind::Drill,
        OperationKind::FaceMilling
        | OperationKind::StockClearing
        | OperationKind::AdaptiveClearing => ToolKind::FaceMill,
        OperationKind::ThreeDFinishing => ToolKind::BallMill,
        // Nut mit rundem Grund: the ball forms the bottom (≤ its Ø).
        OperationKind::SlotMilling if feature.round_bottom_radius.is_some() => ToolKind::BallMill,
        _ => ToolKind::EndMill,
    };
    let width = match feature.kind {
        FeatureKind::Pocket | FeatureKind::Slot => {
            feature.dimensions.secondary.min(feature.dimensions.primary)
        }
        FeatureKind::Hole => feature.dimensions.primary,
        // Gravur: end mill Ø ≤ stroke width, the largest (accepted 2026-12-06).
        FeatureKind::Engraving => feature.dimensions.secondary,
        _ => f64::INFINITY,
    };
    let depth = feature.dimensions.depth;
    let hole_target = if matches!(kind, OperationKind::Drilling) && width.is_finite() {
        Some(width)
    } else {
        None
    };

    // (Made for the work material first: a whole number, the score counts
    // among equals.)
    let mut best: Option<(ToolId, (i32, f64))> = None;
    for t in tools {
        // Gravieren (accepted 2026-12-07): an engraving point or taper mill
        // that roughly fits (the deepest), an end mill only without one;
        // see `engrave_rank`.
        // V-Carving: a pointed tool only (see `vcarve_rank`).
        if kind == OperationKind::VCarving {
            let d = feature.dimensions.depth;
            let Some(score) = crate::cam::engraving_tool::vcarve_rank(t, d) else {
                continue;
            };
            if t.reach_depth() + 1e-6 < crate::cam::engraving_tool::vcarve_depth(t, d).unwrap_or(0.0) {
                continue;
            }
            let better = match best {
                None => true,
                Some((bid, (_, s))) => score > s || (score == s && t.id.0 < bid.0),
            };
            if better {
                best = Some((t.id, (0, score)));
            }
            continue;
        }
        if kind == OperationKind::Engraving {
            let (w, d) = (feature.dimensions.secondary, feature.dimensions.depth);
            let Ok(p) = crate::cam::engraving_tool::plan_for(t, feature.follow_lines, w, d) else {
                continue;
            };
            if d > 0.0 && t.reach_depth() + 1e-6 < p.depth {
                continue;
            }
            let rank = if feature.follow_lines { crate::cam::engraving_tool::line_rank(t, d) } else { crate::cam::engraving_tool::engrave_rank(t, w, d) };
            let Some(score) = rank else {
                continue;
            };
            let better = match best {
                None => true,
                Some((bid, (_, s))) => score > s || (score == s && t.id.0 < bid.0),
            };
            if better {
                best = Some((t.id, (0, score)));
            }
            continue;
        }
        if !tool_kind_ok(want, t.kind, feature) {
            continue;
        }
        // M57: drilling enters axially — only drills or centre-cutting mills.
        // (Ø stays "closest"; validation marks a wrong Ø as before.)
        if matches!(kind, OperationKind::Drilling) && !t.may_enter_axially() {
            continue;
        }
        // Reach: free length below the holder (milling); axial drilling: the
        // flute length (chip evacuation), for every tool.
        let reach = if matches!(kind, OperationKind::Drilling) { t.usable_depth() } else { t.reach_depth() };
        if depth > 0.0 && reach + 1e-6 < depth {
            continue;
        }
        if let Some(max_d) = max_diameter {
            if t.diameter > max_d + 1e-6 {
                continue;
            }
        }
        let score = if let Some(target) = hole_target {
            // Closest Ø to the hole; prefer Drill over EndMill on ties.
            let mismatch = (t.diameter - target).abs();
            let kind_bonus = if t.kind == ToolKind::Drill { 0.01 } else { 0.0 };
            // (The Ø first; of the same one that for the work material.)
            (0, -(mismatch) + kind_bonus - 1e-3 * f64::from(t.work_fit as u8))
        } else {
            // Milling: largest tool that still fits.
            if width.is_finite() && t.diameter > width + 1e-6 {
                continue;
            }
            // Prefer FaceMill for facing, flat EndMill for pockets (over ball / face).
            let kind_bonus = match (want, t.kind) {
                (ToolKind::FaceMill, ToolKind::FaceMill) => 0.02,
                (ToolKind::EndMill, ToolKind::EndMill) => 0.02,
                (ToolKind::EndMill, ToolKind::BullNose) => 0.01,
                _ => 0.0,
            };
            // Nutfräsen with a flat floor: a cutter narrower than the slot
            // (it widens the slot in rings to its walls, true width, no full
            // engagement); one as wide as the slot only when there is none.
            let full_width = kind == OperationKind::SlotMilling
                && feature.round_bottom_radius.is_none()
                && width.is_finite()
                && t.diameter > width * crate::cam::validation::tool_validation::NEARLY_WIDE_SHARE;
            let fit = if want == ToolKind::BallMill { t.work_fit } else { flat_fit(t) };
            (-i32::from(fit as u8) - if full_width { 10 } else { 0 }, t.diameter + kind_bonus)
        };
        // The better suited wins, then the higher score; equal scores → lowest ToolId (deterministic,
        // whatever the order of `tools`).
        let better = match best {
            None => true,
            Some((bid, s)) => score > s || (score == s && t.id.0 < bid.0),
        };
        if better {
            best = Some((t.id, score));
        }
    }
    best.map(|(id, _)| id)
}

/// The B-Rep of the feature's body, where the plan was given one.
fn brep_of<'a>(
    map: Option<&'a std::collections::HashMap<crate::scene::object_id::BodyId, std::path::PathBuf>>,
    feature: &CamFeature,
) -> Option<&'a std::path::Path> {
    map?.get(&feature.body_id).map(|p| p.as_path())
}

/// W1.3 (accepted 2026-12-04) — a pocket as seen along its tool axis: for a
/// tilted axis the feature (outline, inner wires, position, bounds) and its
/// islands are rotated rigidly about the pocket position so the axis becomes
/// +Z; the world-XY clearance then applies as for a vertical pocket. Vertical
/// pockets (±Z) come back unchanged. Returns (feature, islands, axis).
fn pocket_seen_along_axis(
    feature: &CamFeature,
    a: DVec3,
    all: &[CamFeature],
    brep: Option<&std::path::Path>,
) -> (CamFeature, PocketObstacles, DVec3) {
    // What the pocket's path keeps off: outlines, not the discs round them.
    let islands = crate::cam::validation::facing_obstacle_set_ex(feature, a, all, 10.0, brep).path_keepouts();
    if 1.0 - a.z.abs() <= 1e-6 {
        return (feature.clone(), islands, a);
    }
    let q = glam::DQuat::from_rotation_arc(a, DVec3::Z);
    let pivot = feature.position;
    let rot = |p: DVec3| pivot + q * (p - pivot);
    let mut f = feature.clone();
    f.boundary_polyline = f.boundary_polyline.iter().map(|&p| rot(p)).collect();
    f.inner_boundary_polylines = f
        .inner_boundary_polylines
        .iter()
        .map(|w| w.iter().map(|&p| rot(p)).collect())
        .collect();
    f.orientation = DVec3::Z;
    if let Some(&p0) = f.boundary_polyline.first() {
        let (mut lo, mut hi) = (p0, p0);
        for &p in &f.boundary_polyline {
            lo = lo.min(p);
            hi = hi.max(p);
        }
        let d = f.dimensions.depth.max(0.0);
        f.bounds = Some(crate::geometry::bounding_box::Aabb {
            min: DVec3::new(lo.x, lo.y, lo.z - d),
            max: DVec3::new(hi.x, hi.y, hi.z + d),
        });
    }
    let (mut circles, mut polygons) = islands;
    for i in &mut circles {
        i.center_world = rot(i.center_world);
    }
    for q in polygons.iter_mut().flat_map(|p| p.points_world.iter_mut()) {
        *q = rot(*q);
    }
    (f, (circles, polygons), DVec3::Z)
}

/// A pocket for the tool choice: what its path keeps off is asked once for
/// all tools (with the B-Rep `brep`, as the path itself asks).
struct SeenPocket<'a> {
    /// As it stands in the part.
    feature: &'a CamFeature,
    /// Along its axis ([`pocket_seen_along_axis`], W1.3, accepted 2026-12-04).
    seen: CamFeature,
    islands: PocketObstacles,
    axis: DVec3,
    /// See [`pocket_wall_depth_after_facing`].
    faced_wall: Option<f64>,
}

impl<'a> SeenPocket<'a> {
    /// `None`: no usable outline or axis.
    fn new(feature: &'a CamFeature, approach: DVec3, all: &[CamFeature], brep: Option<&std::path::Path>) -> Option<Self> {
        let a = approach.normalize_or_zero();
        if feature.boundary_polyline.len() < 3 || a.length_squared() < 0.5 {
            return None;
        }
        let (seen, islands, axis) = pocket_seen_along_axis(feature, a, all, brep);
        let faced_wall = pocket_wall_depth_after_facing(feature, approach, all, &|_| true);
        Some(Self { feature, seen, islands, axis, faced_wall })
    }

    fn region(&self) -> crate::cam::pocket_strategy::PocketRegion {
        crate::cam::pocket_strategy::PocketRegion::from_feature(&self.seen, &self.islands.0, &self.islands.1, self.axis)
    }
}

/// Circles and outlines a pocket's path keeps off.
type PocketObstacles = (Vec<crate::cam::toolpath_job::IslandObstacle>, Vec<crate::cam::toolpath_job::FacingObstaclePoly>);

/// Result of the clearance-based pocket tool choice (Phase 14.36 C).
#[derive(Debug, Clone)]
pub(crate) struct PocketToolChoice {
    pub tool_id: ToolId,
    pub diameter: f64,
    pub access: crate::cam::pocket_strategy::AccessClass,
    pub note: String,
}

/// Largest pocket tool whose required free width (Ø + 2·0.75 mm) fits the real
/// passages of the pocket (saddles, islands as its path sees them).
///
/// Order: largest `Accessible` tool; otherwise the largest `Restricted` one
/// (tool-feasible areas machined, too narrow passages stay rest material).
/// `None` (keep the nominal choice) when no candidate fits at all or the
/// pocket has no usable outer wire. A tilted pocket is seen along its axis
/// ([`pocket_seen_along_axis`], W1.3).
///
/// Tools whose usable length (flute / relieved neck) reaches the wall depth
/// from the stock top come first, then those that reach it once the face
/// round the pocket is milled; only when none of them fits, the others
/// (their shank would run below the stock top — the planner says so).
pub(crate) fn pick_pocket_tool_by_clearance(
    tools: &[CuttingToolSpec],
    feature: &CamFeature,
    approach: DVec3,
    all: &[CamFeature],
    brep: Option<&std::path::Path>,
    stock: Option<&crate::cam::stock::StockBox>,
) -> Option<PocketToolChoice> {
    let pocket = SeenPocket::new(feature, approach, all, brep)?;
    pick_for_seen_pocket(tools, &pocket, approach, stock)
}

fn pick_for_seen_pocket(
    tools: &[CuttingToolSpec],
    pocket: &SeenPocket<'_>,
    approach: DVec3,
    stock: Option<&crate::cam::stock::StockBox>,
) -> Option<PocketToolChoice> {
    let feature = pocket.feature;
    let deep = pocket_tools_reaching(tools, feature, pocket_wall_depth(feature, approach, stock));
    if !deep.is_empty() {
        if let Some(c) = pick_pocket_tool_by_clearance_any(&deep, pocket) {
            return Some(c);
        }
    }
    if let Some(wall) = pocket.faced_wall {
        if let Some(c) = pick_pocket_tool_by_clearance_any(&pocket_tools_reaching(tools, feature, wall + SHANK_CLEAR_MM), pocket) {
            return Some(c);
        }
    }
    pick_pocket_tool_by_clearance_any(tools, pocket)
}

/// Depth of a pocket's walls from the stock [mm]: the stock's reach along
/// the tool axis `approach` − floor (lowest point of the feature along it),
/// at least the feature depth (a pocket in the floor of another one counts
/// the upper one too).
pub(crate) fn pocket_wall_depth(feature: &CamFeature, approach: DVec3, stock: Option<&crate::cam::stock::StockBox>) -> f64 {
    let d = feature.dimensions.depth.max(0.0);
    // Along the tool axis (a pocket in a side of a part on the rotary axis
    // is cut turned: its walls reach to the stock on that side, not to the
    // stock top in world Z).
    let n = approach.try_normalize().unwrap_or(DVec3::Z);
    match (stock, feature.bounds) {
        (Some(s), Some(b)) => {
            let floor = (0..8)
                .map(|i| {
                    DVec3::new(
                        if i & 1 == 0 { b.min.x } else { b.max.x },
                        if i & 2 == 0 { b.min.y } else { b.max.y },
                        if i & 4 == 0 { b.min.z } else { b.max.z },
                    )
                    .dot(n)
                })
                .fold(f64::INFINITY, f64::min);
            d.max(s.of_body(feature.body_id).extent_along(n) - floor)
        }
        _ => d,
    }
}

/// The wall depth left once the face round the pocket's mouth is milled [mm]:
/// `Some` when a flat face of the part, seen from the tool, lies at the
/// height of the mouth and its outline holds the whole pocket — its facing
/// comes before the pockets and takes the stock above. (A path that needs it
/// is checked against the material really left there.)
fn pocket_wall_depth_after_facing(feature: &CamFeature, approach: DVec3, all: &[CamFeature], faced: &dyn Fn(&CamFeature) -> bool) -> Option<f64> {
    /// The face's height may differ this much from the pocket's mouth [mm].
    const SAME_HEIGHT_MM: f64 = 0.05;
    let depth = feature.dimensions.depth;
    if approach.try_normalize()?.z < 1.0 - 1e-6 || depth <= 0.0 || feature.boundary_polyline.len() < 3 {
        return None;
    }
    let mouth = feature.bounds?.min.z + depth;
    all.iter()
        .filter(|f| {
            f.kind == FeatureKind::PlanarFace
                && f.body_id == feature.body_id
                && f.orientation.normalize_or_zero().z > 1.0 - 1e-6
                && f.boundary_polyline.len() >= 3
                && (f.position.z - mouth).abs() <= SAME_HEIGHT_MM
        })
        .any(|f| {
            let ring: Vec<(f64, f64)> = f.boundary_polyline.iter().map(|p| (p.x, p.y)).collect();
            feature.boundary_polyline.iter().all(|p| crate::cam::toolpath_gen::region::point_in_poly(p.x, p.y, &ring)) && faced(f)
        })
        .then_some(depth)
}

/// Reserve on the length a tool needs in a pocket whose stock above the
/// mouth is milled away [mm]: a shank ending exactly at the mouth touches it.
const SHANK_CLEAR_MM: f64 = 0.01;

/// Pocket tools whose usable length (flute, or the length of a relieved
/// neck) reaches `wall` [mm]: only their shank stays above the stock top —
/// cutting length ≥ axial depth of cut (Harvey Tool, reached tools; Sandvik
/// Coromant, solid end mills, a_p ≤ l_c).
fn pocket_tools_reaching(tools: &[CuttingToolSpec], feature: &CamFeature, wall: f64) -> Vec<CuttingToolSpec> {
    tools
        .iter()
        .filter(|t| tool_kind_ok(ToolKind::EndMill, t.kind, feature))
        .filter(|t| wall <= 0.0 || t.usable_depth() + 1e-6 >= wall)
        .cloned()
        .collect()
}

fn pick_pocket_tool_by_clearance_any(
    tools: &[CuttingToolSpec],
    pocket: &SeenPocket<'_>,
) -> Option<PocketToolChoice> {
    first_by_work(tools, |t| pick_pocket_tool_of(t, pocket), |(_, share)| *share >= ROUGH_MIN_REACH - 1e-9).map(|(c, _)| c)
}

/// The choice among `tools`, whatever they are made for, and the share of
/// the pocket it reaches (1: gets everywhere).
fn pick_pocket_tool_of(tools: &[CuttingToolSpec], pocket: &SeenPocket<'_>) -> Option<(PocketToolChoice, f64)> {
    use crate::cam::pocket_strategy::{AccessClass, evaluate_cluster_clearance, required_free_width_mm};
    let feature = &pocket.seen;
    let region = pocket.region();
    let width = feature.dimensions.secondary.min(feature.dimensions.primary);
    let depth = feature.dimensions.depth;
    let mut cands: Vec<&CuttingToolSpec> = tools
        .iter()
        .filter(|t| tool_kind_ok(ToolKind::EndMill, t.kind, feature))
        .filter(|t| !(depth > 0.0 && t.reach_depth() + 1e-6 < depth))
        .filter(|t| t.diameter > 0.0 && t.diameter <= width + 1e-6)
        .collect();
    let kind_rank = |k: ToolKind| match k {
        ToolKind::EndMill => 0,
        ToolKind::BullNose => 1,
        _ => 2,
    };
    cands.sort_by(|x, y| {
        y.diameter
            .partial_cmp(&x.diameter)
            .unwrap_or(std::cmp::Ordering::Equal)
            .then(kind_rank(x.kind).cmp(&kind_rank(y.kind)))
            // Deterministic tie-break: equal Ø/kind tools → lowest ToolId,
            // whatever the order of `tools`.
            .then(x.id.0.cmp(&y.id.0))
    });
    // Restricted tools with their reachable share (accepted 2026-12-05).
    let mut restricted: Vec<(PocketToolChoice, f64)> = Vec::new();
    for t in cands {
        let clr = evaluate_cluster_clearance(&region, &region.broadphase_aabb, t.diameter);
        let make = |access: AccessClass| PocketToolChoice {
            tool_id: t.id,
            diameter: t.diameter,
            access,
            note: t!(
                "planning.clearance_choice",
                d = format!("{:.1}", t.diameter),
                access = access.label_de(),
                need = format!("{:.2}", required_free_width_mm(t.diameter)),
                narrow = format!("{:.2}", clr.clearance_lower_bound_mm),
                margin = format!("{:.2}", clr.error_bound.combined_mm),
                passages = if clr.passages.is_empty() {
                    String::new()
                } else {
                    t!("planning.clearance_passages", n = clr.passages.len())
                }
            ),
        };
        // M45: a dead-end leg narrower than the tool is no "passage" for the
        // cluster clearance but stays unreachable — such a tool is Restricted.
        let access = if matches!(clr.access, AccessClass::Accessible)
            && region.islands.is_empty()
            && pocket_area_unreachable(feature, t.diameter * 0.5 + POCKET_ROUGH_WALL_MM)
        {
            AccessClass::Restricted
        } else {
            clr.access
        };
        match access {
            AccessClass::Accessible => return Some((make(AccessClass::Accessible), 1.0)),
            AccessClass::Restricted => {
                let r = t.diameter * 0.5 + POCKET_ROUGH_WALL_MM;
                let frac = if region.islands.is_empty() {
                    pocket_reach_fraction(feature, r)
                } else {
                    pocket_reach_fraction_with_islands(feature, &region.islands, r)
                };
                restricted.push((make(AccessClass::Restricted), frac.unwrap_or(0.0)));
            }
            _ => {}
        }
    }
    // No tool passes everywhere: the largest one that still reaches ≥ 90 %
    // of the area (the roughing threshold); none does: the one reaching the
    // most. (Before: always the largest — tasche_2: Ø10 reached too little
    // beside its islands for the release, a Ø6 would have.)
    let best = restricted
        .iter()
        .find(|(_, f)| *f >= ROUGH_MIN_REACH - 1e-9)
        .or_else(|| restricted.iter().max_by(|a, b| a.1.total_cmp(&b.1)))?;
    let (mut c, f) = best.clone();
    c.note.push_str(&t!("planning.reaches_area", pct = format!("{:.0}", f * 100.0)));
    Some((c, f))
}

/// Reachable share of a pocket with islands for a tool of radius `r`: the
/// free area (outline minus the islands grown by the keep-out margin),
/// opened by `r` (inward, back outward, round joins) over the free area.
/// `None` when the outline is unusable.
pub(crate) fn pocket_reach_fraction_with_islands(
    feature: &CamFeature,
    islands: &[crate::cam::pocket_strategy::PocketIsland],
    r: f64,
) -> Option<f64> {
    use crate::cam::toolpath_gen::adaptive as ad;
    let mut xy: Vec<(f64, f64)> = feature.boundary_polyline.iter().map(|p| (p.x, p.y)).collect();
    if xy.len() >= 2 && (xy[0].0 - xy[xy.len() - 1].0).plane_len(xy[0].1 - xy[xy.len() - 1].1) < 1e-9 {
        xy.pop();
    }
    if xy.len() < 3 {
        return None;
    }
    let signed = |p: &[(f64, f64)]| -> f64 {
        let n = p.len();
        (0..n).map(|i| p[i].0 * p[(i + 1) % n].1 - p[(i + 1) % n].0 * p[i].1).sum::<f64>() * 0.5
    };
    if signed(&xy) < 0.0 {
        xy.reverse();
    }
    let margin = crate::cam::material_side::VOID_RADIAL_MARGIN_MM;
    let disks: Vec<Vec<(f64, f64)>> = islands
        .iter()
        .flat_map(|i| {
            if let Some(ring) = &i.outline {
                let mut ring = ring.clone();
                if signed(&ring) < 0.0 {
                    ring.reverse();
                }
                return ad::offset(&[ring], margin, true);
            }
            let rr = (i.radius + margin) / (std::f64::consts::PI / 64.0).cos();
            vec![
                (0..64)
                    .map(|k| {
                        let a = std::f64::consts::TAU * k as f64 / 64.0;
                        (i.center.x + rr * a.cos(), i.center.y + rr * a.sin())
                    })
                    .collect(),
            ]
        })
        .collect();
    let free = if disks.is_empty() { vec![xy] } else { ad::difference(&[xy], &disks) };
    let net = |rings: &[Vec<(f64, f64)>]| rings.iter().map(|r| signed(r)).sum::<f64>().abs();
    let a0 = net(&free);
    if a0 < 1e-6 {
        return None;
    }
    let inner = ad::offset(&free, -r, true);
    if inner.is_empty() {
        return Some(0.0);
    }
    let opened = ad::offset(&inner, r, true);
    Some((net(&opened) / a0).clamp(0.0, 1.0))
}

/// M45: wall stock of pocket roughing [mm] (see `pocket_spiral_adaptive`).
const POCKET_ROUGH_WALL_MM: f64 = 0.3;

/// M45: the part of a pocket (world XY outline) a tool of radius `r` cannot
/// reach — morphological opening: inward by `r`, back outward by `r` (miter
/// joins keep sharp corners, so only too-narrow parts are lost). `true` when
/// more than 2 % of the area is lost, or nothing is reachable.
pub(crate) fn pocket_area_unreachable(feature: &CamFeature, r: f64) -> bool {
    pocket_reach_fraction(feature, r).is_some_and(|f| f < 0.98)
}

/// M49: reachable fraction (0…1) of a pocket outline for a tool of radius
/// `r` (morphological opening, see [`pocket_area_unreachable`]); `None` when
/// the outline is unusable.
pub(crate) fn pocket_reach_fraction(feature: &CamFeature, r: f64) -> Option<f64> {
    use crate::cam::toolpath_gen::{offset_closed_xy_inward_multi_miter as offset_closed_xy_inward_multi, offset_closed_xy_multi};
    let mut xy: Vec<(f64, f64)> = feature.boundary_polyline.iter().map(|p| (p.x, p.y)).collect();
    if xy.len() >= 2 {
        let (a, b) = (xy[0], xy[xy.len() - 1]);
        if (a.0 - b.0).plane_len(a.1 - b.1) < 1e-9 {
            xy.pop();
        }
    }
    if xy.len() < 3 {
        return None;
    }
    let area = |p: &[(f64, f64)]| -> f64 {
        let n = p.len();
        (0..n)
            .map(|i| {
                let (a, b) = (p[i], p[(i + 1) % n]);
                a.0 * b.1 - b.0 * a.1
            })
            .sum::<f64>()
            .abs()
            * 0.5
    };
    let open_ring = |p: &[(f64, f64)]| -> Vec<(f64, f64)> {
        let mut v = p.to_vec();
        if v.len() >= 2 && (v[0].0 - v[v.len() - 1].0).plane_len(v[0].1 - v[v.len() - 1].1) < 1e-9 {
            v.pop();
        }
        v
    };
    let a0 = area(&xy);
    if a0 < 1e-6 {
        return None;
    }
    let inner = offset_closed_xy_inward_multi(&xy, -r);
    if inner.is_empty() {
        return Some(0.0);
    }
    let reached: f64 = inner
        .iter()
        .flat_map(|ring| offset_closed_xy_multi(ring, r))
        .map(|ring| area(&open_ring(&ring)))
        .sum();
    Some((reached / a0).clamp(0.0, 1.0))
}

/// M49 — tool change time charged to a tool not yet used in the plan [s].
pub(crate) const TOOL_CHANGE_S: f64 = 10.0;
/// M49 — minimum reachable area fraction for a roughing tool.
pub(crate) const ROUGH_MIN_REACH: f64 = 0.90;

/// M49 — rough and finish tool of a pocket, with the reasoning.
#[derive(Debug, Clone)]
pub(crate) struct PocketToolPlan {
    pub rough: PocketToolChoice,
    pub finish: PocketToolChoice,
    pub note: String,
}

/// M49 — estimated roughing time [s] for `volume` with the tool's default
/// engagement (stepover × stepdown × feed).
fn rough_time_s(tool: &CuttingToolSpec, volume_mm3: f64) -> f64 {
    let ae = tool.stepover.filter(|v| *v > 0.0).unwrap_or(tool.diameter * 0.4).max(0.05);
    let ap = tool.stepdown.filter(|v| *v > 0.0).unwrap_or(tool.diameter * 0.5).max(0.05);
    let vf = tool.default_feed.max(1.0) / 60.0; // mm/s
    volume_mm3 / (ae * ap * vf)
}

/// Can `tool` enter this pocket from outside through an open side, for
/// sure already at planning time (see [`plan_automatic`])?
pub(crate) type OutsideEntryCheck<'a> = &'a dyn Fn(&CamFeature, &CuttingToolSpec) -> bool;

/// No pocket is known to be enterable from outside.
#[cfg(test)]
pub(crate) fn no_outside_entry(_: &CamFeature, _: &CuttingToolSpec) -> bool {
    false
}

/// M49 — weigh the pocket tools: finishing takes the largest tool reaching
/// the whole pocket (a smaller already-used one when ≥ 75 % of its Ø — one
/// change less); roughing takes the tool with the least estimated time
/// (volume / removal rate + change time for a new tool) among those reaching
/// ≥ 90 % of the area. `None` when no tool fits at all.
///
/// Only tools reaching the wall depth from the stock top with their usable
/// length, when they give a plan; otherwise all (see
/// [`pick_pocket_tool_by_clearance`]).
pub(crate) fn pocket_tool_plan(
    tools: &[CuttingToolSpec],
    feature: &CamFeature,
    approach: DVec3,
    all: &[CamFeature],
    brep: Option<&std::path::Path>,
    used: &[ToolId],
    stock: Option<&crate::cam::stock::StockBox>,
    outside: OutsideEntryCheck<'_>,
) -> Option<PocketToolPlan> {
    let pocket = SeenPocket::new(feature, approach, all, brep)?;
    let deep = pocket_tools_reaching(tools, feature, pocket_wall_depth(feature, approach, stock));
    if !deep.is_empty() {
        if let Some(p) = pocket_tool_plan_any(&deep, &pocket, used, outside) {
            return Some(p);
        }
    }
    if let Some(wall) = pocket.faced_wall {
        let long = pocket_tools_reaching(tools, feature, wall + SHANK_CLEAR_MM);
        if let Some(p) = pocket_tool_plan_any(&long, &pocket, used, outside) {
            return Some(p);
        }
        // One of them fits, if only just: it stays the choice, no weighing of
        // tools too short.
        if pick_pocket_tool_by_clearance_any(&long, &pocket).is_some() {
            return None;
        }
    }
    pocket_tool_plan_any(tools, &pocket, used, outside)
}

fn pocket_tool_plan_any(
    tools: &[CuttingToolSpec],
    pocket: &SeenPocket<'_>,
    used: &[ToolId],
    outside: OutsideEntryCheck<'_>,
) -> Option<PocketToolPlan> {
    first_by_work(tools, |t| pocket_tool_plan_of(t, pocket, used, outside), |(_, good)| *good).map(|(p, _)| p)
}

/// The plan with `tools`, whatever they are made for, and whether it is a
/// good one: a cutter that gets in clears at least [`ROUGH_MIN_REACH`].
fn pocket_tool_plan_of(
    tools: &[CuttingToolSpec],
    pocket: &SeenPocket<'_>,
    used: &[ToolId],
    outside: OutsideEntryCheck<'_>,
) -> Option<(PocketToolPlan, bool)> {
    use crate::cam::pocket_strategy::AccessClass;
    let feature = pocket.feature;
    // Candidates with their access class (same rules as the clearance pick).
    // Roughing may only use tools the free-width clearance (14.36, Ø + margin)
    // accepts: a tool restricted there cannot enter (helix room) — only a tool
    // restricted solely by an unreachable dead-end leg (M45) may rough.
    let region = pocket.region();
    let mut access: Vec<(&CuttingToolSpec, AccessClass)> = Vec::new();
    for t in tools {
        if let Some(c) = pick_pocket_tool_by_clearance_any(std::slice::from_ref(t), pocket)
        {
            let clr = crate::cam::pocket_strategy::evaluate_cluster_clearance(
                &region,
                &region.broadphase_aabb,
                t.diameter,
            );
            if matches!(clr.access, AccessClass::Accessible) {
                access.push((t, c.access));
            }
        }
    }
    if access.is_empty() {
        return None;
    }
    let finish_choice = pick_pocket_tool_by_clearance_any(tools, pocket)?;
    // Finish: prefer an already-used accessible tool close in size.
    let mut finish = finish_choice.clone();
    if matches!(finish.access, AccessClass::Accessible) {
        if let Some((t, _)) = access
            .iter()
            .filter(|(t, ac)| {
                matches!(ac, AccessClass::Accessible)
                    && used.contains(&t.id)
                    && t.diameter >= 0.75 * finish_choice.diameter - 1e-9
                    && t.id != finish_choice.tool_id
            })
            .max_by(|x, y| x.0.diameter.total_cmp(&y.0.diameter).then(y.0.id.0.cmp(&x.0.id.0)))
        {
            if !used.contains(&finish_choice.tool_id) {
                finish = PocketToolChoice {
                    tool_id: t.id,
                    diameter: t.diameter,
                    access: AccessClass::Accessible,
                    note: t!(
                        "planning.tradeoff_in_plan",
                        note = finish_choice.note,
                        d = format!("{:.1}", t.diameter),
                        instead = format!("{:.1}", finish_choice.diameter)
                    ),
                };
            }
        }
    }
    // Rough: least estimated time among tools reaching ≥ 90 %.
    let area = feature.dimensions.primary.max(0.0) * feature.dimensions.secondary.max(0.0);
    let depth = feature.dimensions.depth.max(0.0);
    // Accepted 2026-12-05: a closed pocket is entered by a helix — a tool
    // whose largest possible helix stays below its minimum helix Ø is no
    // roughing candidate (when another one is; else the plan stays and says
    // so).
    let mut entry_rejected: Vec<String> = Vec::new();
    let entry_ok: Vec<bool> = access
        .iter()
        .map(|(t, _)| {
            if !region.islands.is_empty() {
                return true;
            }
            // Entry from outside through an open side (2026-12-05): no helix.
            if outside(feature, t) {
                return true;
            }
            match pocket_entry_helix_rejection(&pocket.seen, t) {
                Some(n) => {
                    entry_rejected.push(n);
                    false
                }
                None => true,
            }
        })
        .collect();
    let any_entry = entry_ok.iter().any(|ok| *ok);
    if !any_entry {
        entry_rejected.push(
            "kein Werkzeug mit passender Helix-Einfahrt — kleineres Werkzeug anlegen oder \
             Mindest-Helix aus dem Datenblatt eintragen"
                .into(),
        );
    }
    let mut best: Option<(f64, &CuttingToolSpec, AccessClass, f64)> = None;
    for (k, (t, ac)) in access.iter().enumerate() {
        if any_entry && !entry_ok[k] {
            continue;
        }
        let frac = if region.islands.is_empty() {
            match pocket_reach_fraction(&pocket.seen, t.diameter * 0.5 + POCKET_ROUGH_WALL_MM) {
                Some(f) => f,
                None => continue,
            }
        } else if matches!(ac, AccessClass::Accessible) {
            // Its share beside the islands: a gap too narrow for it stays.
            match pocket_reach_fraction_with_islands(&pocket.seen, &region.islands, t.diameter * 0.5 + POCKET_ROUGH_WALL_MM) {
                Some(f) => f,
                None => continue,
            }
        } else {
            continue; // islands + restricted: reach unknown → not for roughing
        };
        if frac < ROUGH_MIN_REACH {
            continue;
        }
        let change = if used.contains(&t.id) || t.id == finish.tool_id {
            0.0
        } else {
            TOOL_CHANGE_S
        };
        let time = rough_time_s(t, area * depth * frac) + change;
        let better = match best {
            None => true,
            Some((bt, bt_tool, ..)) => {
                time < bt - 1e-9 || ((time - bt).abs() <= 1e-9 && t.id.0 < bt_tool.id.0)
            }
        };
        if better {
            best = Some((time, t, *ac, frac));
        }
    }
    // The roughing tool reaches the whole pocket (≥ 98 % of the area; with
    // islands only accessible tools count as full reach): it also finishes —
    // no change between rough and finish.
    if let Some((_, t, _, frac)) = best {
        if frac >= 0.98 && t.id != finish.tool_id {
            finish = PocketToolChoice {
                tool_id: t.id,
                diameter: t.diameter,
                access: AccessClass::Accessible,
                note: t!(
                    "planning.tradeoff_finish_with_rough",
                    note = finish_choice.note,
                    d = format!("{:.1}", t.diameter)
                ),
            };
        }
    }
    let good = any_entry && best.is_some();
    let rough = match best {
        Some((time, t, ac, frac)) => PocketToolChoice {
            tool_id: t.id,
            diameter: t.diameter,
            access: ac,
            note: t!(
                "planning.tradeoff_rough",
                d = format!("{:.1}", t.diameter),
                pct = format!("{:.0}", frac * 100.0),
                time = format!("{time:.0}"),
                rest = if t.id == finish.tool_id {
                    ""
                } else {
                    t!("planning.tradeoff_rest_smaller")
                }
            ),
        },
        None => finish.clone(),
    };
    let mut note = t!(
        "planning.tradeoff_summary",
        rough = format!("{:.1}", rough.diameter),
        finish = format!("{:.1}", finish.diameter)
    );
    for n in &entry_rejected {
        note.push_str(&t!("planning.tradeoff_item", item = n));
    }
    Some((PocketToolPlan { rough, finish, note }, good))
}

/// A pocket path the engagement guard refused (2026-12-18): the next cutter
/// smaller than `below_d` that fits the pocket as the plan chooses one
/// (clearance, reach) and, preferably, holds a helix in it (closed pocket);
/// when none of them does, the largest that fits (an open side may still be
/// entered from outside — the guard judges the new path). `None`: no
/// smaller cutter fits.
pub(crate) fn next_smaller_pocket_tool(
    tools: &[CuttingToolSpec],
    feature: &CamFeature,
    approach: DVec3,
    all: &[CamFeature],
    brep: Option<&std::path::Path>,
    stock: Option<&crate::cam::stock::StockBox>,
    below_d: f64,
) -> Option<ToolId> {
    let pocket = SeenPocket::new(feature, approach, all, brep)?;
    let (seen, islands) = (&pocket.seen, &pocket.islands);
    let mut pool: Vec<CuttingToolSpec> = tools.iter().filter(|t| t.diameter < below_d - 1e-6).cloned().collect();
    let mut first: Option<ToolId> = None;
    while !pool.is_empty() {
        let Some(c) = pick_for_seen_pocket(&pool, &pocket, approach, stock) else { break };
        let Some(t) = pool.iter().find(|t| t.id == c.tool_id).cloned() else { break };
        first.get_or_insert(t.id);
        if !(islands.0.is_empty() && islands.1.is_empty()) || pocket_entry_helix_rejection(seen, &t).is_none() {
            return Some(t.id);
        }
        pool.retain(|x| x.id != t.id);
    }
    first
}

/// Reserve on the helix Ø [mm] against the discretised helix the engagement
/// guard measures.
const ENTRY_HELIX_RESERVE_MM: f64 = 0.02;

/// Accepted 2026-12-05 — the largest helix a closed pocket holds for tool
/// `t`: the ring the pocket path offsets inward by Dc/2 + the wall allowance
/// the plan sets for `t` (one pass of 5 % Dc). Its Ø as the engagement guard
/// measures it (farthest point from the start within half a turn): Dc + max(short
/// side, long side / 2) of the ring. `Some(note)` when it stays below the
/// tool's minimum helix Ø (data sheet, else the assumed 130 % — Seco).
fn pocket_entry_helix_rejection(seen: &CamFeature, t: &CuttingToolSpec) -> Option<String> {
    let mut xy: Vec<(f64, f64)> = seen.boundary_polyline.iter().map(|p| (p.x, p.y)).collect();
    if xy.len() >= 2 {
        let (a, b) = (xy[0], xy[xy.len() - 1]);
        if (a.0 - b.0).plane_len(a.1 - b.1) < 1e-9 {
            xy.pop();
        }
    }
    if xy.len() < 3 || t.diameter <= 0.0 {
        return None;
    }
    let dc = t.diameter;
    let wall = crate::cam::cutting_data::pocket_finish_defaults(dc).wall_step;
    let (ratio, assumed) = t.entry_limits.helix_min_ratio();
    let rings = crate::cam::toolpath_gen::offset_closed_xy_inward_multi_miter(&xy, -(0.5 * dc + wall));
    let width = rings
        .iter()
        .map(|r| {
            let (mut x0, mut x1, mut y0, mut y1) = (f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY);
            for &(x, y) in r {
                x0 = x0.min(x);
                x1 = x1.max(x);
                y0 = y0.min(y);
                y1 = y1.max(y);
            }
            let (a, b) = (x1 - x0, y1 - y0);
            a.min(b).max(0.5 * a.max(b))
        })
        .fold(0.0_f64, f64::max);
    let dh = dc + width;
    if dh + 1e-9 >= ratio * dc + ENTRY_HELIX_RESERVE_MM {
        return None;
    }
    Some(t!(
        "planning.helix_reject",
        dc = format!("{dc:.1}"),
        dh = format!("{dh:.1}"),
        pct = format!("{:.0}", (100.0 * dh / dc).floor()),
        min = format!("{:.0}", ratio * 100.0),
        assumed = if assumed { t!("planning.helix_reject_assumed") } else { "" }
    ))
}

/// Pocket tool whose usable length (flute / relieved neck) is shorter than
/// the wall depth from the stock top: its shank would run below the stock top
/// and rub the finished wall — say so (note + finding) instead of leaving
/// only the path's „keine gültige regionale Bahn“.
fn pocket_flute_findings(
    operations: &mut [CamOperation],
    features: &[CamFeature],
    tools: &[CuttingToolSpec],
    stock: Option<&crate::cam::stock::StockBox>,
    findings: &mut Vec<crate::cam::machine_kinematics::MachineFinding>,
) {
    let faced: std::collections::HashSet<FeatureId> = operations
        .iter()
        .filter(|o| o.kind == OperationKind::FaceMilling && o.enabled && o.tool_id.is_some())
        .map(|o| o.feature_id)
        .collect();
    for op in operations.iter_mut().filter(|o| o.kind == OperationKind::PocketMilling) {
        let Some(feat) = features.iter().find(|f| f.id == op.feature_id) else {
            continue;
        };
        let Some(t) = op.tool_id.and_then(|id| tools.iter().find(|t| t.id == id)) else {
            continue;
        };
        let wall = pocket_wall_depth_after_facing(feat, op.approach, features, &|f| faced.contains(&f.id))
            .map(|w| w + SHANK_CLEAR_MM)
            .unwrap_or_else(|| pocket_wall_depth(feat, op.approach, stock));
        if wall <= 0.0 || t.usable_depth() + 1e-6 >= wall {
            continue;
        }
        let what = if t.usable_depth() > t.flute_length + 1e-9 {
            t!("planning.neck_length")
        } else {
            t!("planning.flute_length")
        };
        let reason = t!(
            "planning.flute_too_short",
            wall = format!("{wall:.1}"),
            tool = t.name,
            what = what,
            len = format!("{:.1}", t.usable_depth())
        );
        op.strategy_notes.retain(|n| !crate::i18n::starts_with_key(n, "planning.flute_too_short"));
        op.strategy_notes.insert(0, reason.clone());
        if findings.iter().any(|f| f.feature_id == feat.id && f.reason == reason) {
            continue;
        }
        findings.push(crate::cam::machine_kinematics::MachineFinding {
            feature_id: feat.id,
            feature_name: feat.name.clone(),
            operation: Some(OperationKind::PocketMilling),
            reason,
            alternatives: vec![
                t!("planning.add_long_flute", wall = format!("{wall:.1}")),
                t!("planning.add_neck_tool", wall = format!("{wall:.1}")),
            ],
            blocked: true,
            from_path: false,
        });
    }
}

/// M49 — re-run [`pocket_tool_plan`] per pocket with the tools of all other
/// operations as "used"; updates the rough / finish tool, defaults and notes.
fn reweigh_pocket_tools(
    operations: &mut [CamOperation],
    features: &[CamFeature],
    tools: &[CuttingToolSpec],
    body_brep: Option<&std::collections::HashMap<crate::scene::object_id::BodyId, std::path::PathBuf>>,
    stock: Option<&crate::cam::stock::StockBox>,
    outside: OutsideEntryCheck<'_>,
) {
    let pockets: Vec<usize> = operations
        .iter()
        .enumerate()
        .filter(|(_, o)| o.kind == OperationKind::PocketMilling)
        .map(|(i, _)| i)
        .collect();
    let mut done: Vec<crate::scene::object_id::FeatureId> = Vec::new();
    for &i in &pockets {
        let fid = operations[i].feature_id;
        if done.contains(&fid) {
            continue;
        }
        done.push(fid);
        let Some(feat) = features.iter().find(|f| f.id == fid) else {
            continue;
        };
        let approach = operations[i].approach;
        let used: Vec<ToolId> = operations
            .iter()
            .filter(|o| o.feature_id != fid)
            .filter_map(|o| o.tool_id)
            .collect();
        let Some(plan) = pocket_tool_plan(tools, feat, approach, features, brep_of(body_brep, feat), &used, stock, outside) else {
            continue;
        };
        for op in operations.iter_mut().filter(|o| {
            o.feature_id == fid && o.kind == OperationKind::PocketMilling && !o.corners
        }) {
            let (choice, finish) = match op.rough_finish {
                RoughFinish::Finish => (&plan.finish, true),
                _ => (&plan.rough, false),
            };
            if op.tool_id == Some(choice.tool_id) {
                continue;
            }
            op.tool_id = Some(choice.tool_id);
            if let Some(t) = tools.iter().find(|t| t.id == choice.tool_id) {
                apply_tool_defaults(op, t);
                // Taschenfräsen: the finishing passes follow the tool (5 % Dc).
                if finish {
                    op.finish.wall_step = crate::cam::cutting_data::pocket_finish_defaults(t.diameter).wall_step;
                } else {
                    let keep_walls = op.finish.wall_passes;
                    op.finish = crate::cam::cutting_data::pocket_finish_defaults(t.diameter);
                    op.finish.wall_passes = keep_walls.max(1);
                }
            }
            op.strategy_notes
                .retain(|n| {
                    !crate::i18n::contains_key(n, "planning.tradeoff")
                        && !crate::i18n::starts_with_key(n, "planning.clearance_choice")
                });
            if finish {
                op.strategy_notes.push(choice.note.clone());
            } else {
                op.strategy_notes.push(format!("{} · {}", choice.note, plan.note));
            }
        }
        // „Wand schlichten“ after a re-weighed roughing tool: its passes
        // cover the allowance and the corners the large tool leaves.
        let rough = operations
            .iter()
            .find(|o| o.feature_id == fid && o.kind == OperationKind::PocketMilling && o.rough_finish == RoughFinish::Rough)
            .map(|o| (o.tool_id, o.finish.wall_total()));
        let d_of = |id: Option<ToolId>| id.and_then(|id| tools.iter().find(|t| t.id == id)).map(|t| t.diameter);
        if let Some((rt, wall_left)) = rough {
            let rough_d = d_of(rt).unwrap_or(0.0);
            for op in operations.iter_mut().filter(|o| {
                o.feature_id == fid && o.kind == OperationKind::PocketMilling && !o.corners && o.rough_finish == RoughFinish::Finish
            }) {
                let finish_d = d_of(op.tool_id).unwrap_or(rough_d);
                op.finish.wall_passes = crate::cam::cutting_data::pocket_wall_finish_passes(
                    wall_left,
                    rough_d,
                    finish_d,
                    op.finish.wall_step,
                );
            }
        }
    }
}

/// The thread a tapping operation cuts in `feat`: from the STEP file, else
/// the table thread whose core drill the hole is (metric first). `None`
/// for a taper or external thread, or a hole of no table core Ø.
pub fn tap_thread_of(feat: &CamFeature) -> Option<crate::cam::thread::ThreadSpec> {
    use crate::cam::thread::{ThreadSeries, ThreadSpec};
    let (series, d, p, length) = match feat.step_thread.as_ref() {
        Some(t) => (t.internal.then_some(t.series)?, t.nominal_d, t.pitch, t.length),
        None => {
            let (s, d, p) = crate::cam::thread::core_hole_hint(feat)?;
            (s, d, p, 0.0)
        }
    };
    (series != ThreadSeries::Npt && d > 0.0 && p > 0.0).then_some(ThreadSpec {
        series,
        nominal_d: d,
        pitch: p,
        internal: true,
        right_hand: feat.step_thread.as_ref().is_none_or(|t| t.right_hand),
        length: length.min(feat.dimensions.depth.max(0.0)),
        ..ThreadSpec::default()
    })
}

/// The tap for thread `spec` in `feat` (its length, else the hole depth,
/// plus the lead). None for a left-hand thread: the taps of the table are
/// right-hand ones.
pub fn tap_for<'a>(tools: &'a [CuttingToolSpec], feat: &CamFeature, spec: &crate::cam::thread::ThreadSpec) -> Option<&'a CuttingToolSpec> {
    if !spec.right_hand {
        return None;
    }
    let len = if spec.length > 0.0 { spec.length } else { feat.dimensions.depth };
    // A blind hole: the tap goes at most to its bottom anyway.
    let len = if feat.hole_kind == crate::cam::feature::HoleKind::Blind {
        len.min((feat.dimensions.depth - crate::cam::tapping::LEAD_PITCHES * spec.pitch).max(0.0))
    } else {
        len
    };
    crate::cam::tapping::pick_tap(tools, spec.nominal_d, spec.pitch, len)
}

/// Gewindebohren: one pass, the tap's speed, feed = speed × pitch.
pub fn tap_defaults(op: &mut CamOperation, tap: &CuttingToolSpec) {
    apply_tool_defaults(op, tap);
    op.stepdown = 0.0;
    op.stepover = 0.0;
    if op.spindle_rpm <= 0.0 {
        op.spindle_rpm = crate::cam::tapping::start_rpm(tap.diameter, 0.0, 0.0);
    }
    op.feed_rate = op.spindle_rpm * tap.thread_pitch;
}

/// Why a face gets no cutter: none in the table, or none up to the largest Ø
/// that passes its islands.
fn no_face_tool(max_d: Option<f64>) -> String {
    match max_d {
        Some(d) => t!("planning.no_face_tool_d", d = format!("{:.1}", d.max(0.0))),
        None => t!("planning.no_face_tool").into(),
    }
}

/// May `t` do more than asked for after `first`? Not one made for another
/// material, where `first` is not.
pub(super) fn extra(t: &CuttingToolSpec, first: &CuttingToolSpec) -> bool {
    t.work_fit <= first.work_fit.max(WorkFit::General)
}

/// Ball mill(s) of a 3D finishing ([`choose_finish_ball`]).
pub(crate) struct FinishBall {
    /// `None`: no ball mill reaches the feature's depth.
    pub ball: Option<ToolId>,
    /// Why this Ø (relief).
    pub note: Option<String>,
    /// 3D-Restschlichten: a smaller ball, and what for (note).
    pub rest: Option<(ToolId, String)>,
}

/// The largest ball; on a relief the largest that still shows it, and the
/// smallest one for what that leaves. On a free-form surface of a part
/// (`parts`, tool along the axis) a smaller one for the inner corners and
/// hollows the largest does not reach (accepted 2026-12-27).
pub(crate) fn choose_finish_ball(
    tools: &[CuttingToolSpec],
    reliefs: Option<&super::relief_detail::Reliefs>,
    parts: Option<(&super::relief_detail::PartMaps, DVec3)>,
    feat: &CamFeature,
) -> FinishBall {
    let mut out = FinishBall { ball: pick_tool(tools, OperationKind::ThreeDFinishing, feat, None), note: None, rest: None };
    let Some(t) = out.ball.and_then(|tid| tools.iter().find(|t| t.id == tid)) else { return out };
    // Smaller ones must cut down to the surface's lowest point; they are
    // extra, so none made for another material.
    let reaches = |s: &&CuttingToolSpec| s.kind == ToolKind::BallMill && s.usable_depth() + 1e-6 >= feat.dimensions.depth && extra(s, t);
    let of = |d: f64| tools.iter().filter(reaches).filter(|s| (s.diameter - d).abs() < 1e-6).min_by_key(|s| (s.work_fit, s.id.0)).map(|s| s.id);
    let smaller = tools.iter().filter(reaches).map(|s| s.diameter).filter(|d| *d < t.diameter - 1e-6);
    if !crate::cam::feature_recognition::freeform::is_relief(feat) {
        out.rest = parts
            .filter(|_| feat.kind == FeatureKind::Freeform)
            .and_then(|(p, axis)| p.rest_ball(feat, axis, t.diameter, smaller.collect()))
            .and_then(|r| {
                let (area, high) = (format!("{:.0}", r.area), format!("{:.1}", r.height));
                Some((of(r.diameter)?, t!("planning.rest_finish3d_part_note", d = format!("{}", t.diameter), area = area, high = high)))
            });
        return out;
    }
    let Some(mesh) = reliefs.and_then(|r| r.get(&feat.body_id)) else { return out };
    let mut ds = vec![t.diameter];
    ds.extend(smaller);
    if let Some(c) = super::relief_detail::choose_ball(&mesh.world_triangles(glam::DMat4::IDENTITY), ds) {
        if c.diameter < t.diameter - 1e-6 {
            out.ball = of(c.diameter).or(out.ball);
        }
        let (d, left) = (format!("{}", c.diameter), format!("{:.2}", c.left));
        out.rest = c.finest.and_then(|(fd, fl)| Some((of(fd)?, t!("planning.rest_finish3d_note", d = format!("{}", c.diameter), left = format!("{fl:.2}")))));
        out.note = Some(match c.finest {
            Some((fd, _)) => t!("planning.relief_ball_rest", d = d, left = left, fd = format!("{fd}")),
            None => t!("planning.relief_ball", d = d, left = left),
        });
    }
    out
}

/// Turns a 3D finishing into the 3D-Restschlichten with `tool`: only where
/// the ball before left material (`note`).
pub(crate) fn as_rest_finishing(op: &mut CamOperation, feat: &CamFeature, tool: &CuttingToolSpec, note: String) {
    op.name = t!("planning.op_name", op = t!("planning.rest_finish3d_op"), feature = feat.name);
    op.rough_finish = RoughFinish::Finish;
    op.rest_finish = true;
    op.strategy_notes = vec![note];
    apply_tool_defaults(op, tool);
}

/// Turns a 3D finishing into the pass along the inner edges with `tool`.
pub(crate) fn as_pencil(op: &mut CamOperation, feat: &CamFeature, tool: &CuttingToolSpec) {
    op.name = t!("planning.op_name", op = t!("planning.pencil_op"), feature = feat.name);
    op.rough_finish = RoughFinish::Finish;
    op.pencil = true;
    op.strategy_notes = vec![t!("planning.pencil_note").into()];
    apply_tool_defaults(op, tool);
}

/// Turns a pocket or contour operation into Ecken nacharbeiten with `tool`,
/// after `last`; the smallest cutter before has Ø `before`.
pub(crate) fn as_corners(op: &mut CamOperation, feat: &CamFeature, tool: &CuttingToolSpec, last: &CamOperation, before: f64) {
    op.name = t!("planning.op_name", op = t!("planning.corners_op"), feature = feat.name);
    op.corners = true;
    op.rough_finish = RoughFinish::Finish;
    (op.approach, op.depth, op.floor_allowance, op.clearance) = (last.approach, last.depth, last.floor_allowance, last.clearance);
    op.finish = crate::cam::cutting_data::pocket_finish_defaults(tool.diameter);
    op.finish.floor_passes = 0;
    op.strategy_notes.push(t!("planning.corners_note", d = format!("{:.1}", tool.diameter), before = format!("{before:.1}")));
    apply_tool_defaults(op, tool);
}

/// The outline of `feat` the operation `last` runs along, as its cutters see
/// it.
pub(crate) fn corner_outline(feat: &CamFeature, last: &CamOperation) -> Option<crate::cam::toolpath_gen::corners::Outline> {
    let frame = crate::cam::cut_frame::CutFrame::from_approach(feat.position, last.approach);
    let ring = feat.boundary_polyline.iter().map(|p| frame.local_xy(*p)).collect();
    let outside = last.kind == OperationKind::ContourMilling && !feat.inner_contour && !feat.is_tube_window();
    crate::cam::toolpath_gen::corners::Outline::new(ring, outside)
}

/// The cutter for the corners a cutter of Ø `before` left in `feat` (`last`:
/// the operation it ran in): the largest that gets into rounded corners
/// completely, in sharp ones the largest up to half that Ø, else the smallest;
/// one for the work material before the others.
pub(crate) fn corner_tool<'a>(
    tools: &'a [CuttingToolSpec],
    feat: &CamFeature,
    last: &CamOperation,
    before: f64,
    stock: Option<&crate::cam::stock::StockBox>,
) -> Result<&'a CuttingToolSpec, crate::cam::refusal::Refusal> {
    use crate::cam::refusal::Refusal;
    /// Less than this left in all corners together is nothing [mm²].
    const NOTHING_MM2: f64 = 0.2;
    /// This share may stay for a still smaller cutter.
    const ALL_BUT: f64 = 0.02;
    let Some(outline) = corner_outline(feat, last) else {
        return Err(Refusal::new(&feat.name, t!("toolpath_gen.contour_line_missing")));
    };
    let r0 = 0.5 * before;
    if outline.left_for(r0, 0.25 * r0) < NOTHING_MM2 {
        return Err(Refusal::new(&feat.name, t!("toolpath_gen.corners_nothing_left", d = format!("{before:.1}"))));
    }
    let smaller = |t: &&CuttingToolSpec| matches!(t.kind.normalize(t.corner_radius), ToolKind::EndMill | ToolKind::BullNose) && t.diameter > 1e-6 && t.diameter < before - 0.05;
    let wall = pocket_wall_depth(feat, last.approach, stock);
    let deep = |d: f64| tools.iter().filter(smaller).filter(|t| t.usable_depth() + 1e-6 >= d).collect::<Vec<_>>();
    // Its shank above the stock; else once the face round it is milled.
    let mut fit = deep(wall);
    if fit.is_empty() {
        fit = deep(feat.dimensions.depth.max(last.depth));
    }
    fit.sort_by(|a, b| {
        let flat = |t: &CuttingToolSpec| t.kind.normalize(t.corner_radius) == ToolKind::EndMill;
        b.diameter.total_cmp(&a.diameter).then(flat(b).cmp(&flat(a))).then(a.id.0.cmp(&b.id.0))
    });
    let complete = |t: &&&CuttingToolSpec| {
        let r = 0.5 * t.diameter;
        outline.left_for(r, 0.5 * r) <= ALL_BUT * outline.left_for(r0, 0.5 * r)
    };
    let smallest = fit.last().map(|t| t.diameter);
    WorkFit::ALL
        .iter()
        .find_map(|w| {
            let of = || fit.iter().filter(|t| t.work_fit == *w);
            of().find(complete).or_else(|| of().find(|t| t.diameter <= 0.5 * before + 1e-6))
        })
        .or_else(|| fit.iter().find(|t| Some(t.diameter) == smallest))
        .copied()
        .ok_or_else(|| {
            let why = t!("planning.corners_no_tool", before = format!("{before:.1}"), depth = format!("{:.1}", feat.dimensions.depth));
            Refusal::new(&feat.name, why).advise(t!("planning.alt.smaller_mill"))
        })
}

/// The ball for the inner edges of `feat`: the one that takes the rest there,
/// else the largest smaller than the finishing's that reaches, else that one.
pub(crate) fn pencil_ball(tools: &[CuttingToolSpec], choice: &FinishBall, feat: &CamFeature) -> Option<ToolId> {
    let first = tools.iter().find(|t| Some(t.id) == choice.ball)?;
    let smaller = tools
        .iter()
        .filter(|t| t.kind == ToolKind::BallMill && t.diameter < first.diameter - 1e-6 && t.usable_depth() + 1e-6 >= feat.dimensions.depth && extra(t, first))
        .max_by(|a, b| by_work(a, b).then(a.diameter.total_cmp(&b.diameter)).then(b.id.0.cmp(&a.id.0)));
    Some(choice.rest.as_ref().map(|(id, _)| *id).or(smaller.map(|t| t.id)).unwrap_or(first.id))
}

/// Kehlen nachfahren in the auto plan: the ball and the length of the inner
/// edges [mm], where they are worth it — the ball is the one that takes the
/// rest, or no smaller one is there.
fn pencil_worth(
    tools: &[CuttingToolSpec],
    reliefs: Option<&super::relief_detail::Reliefs>,
    parts: Option<(&super::relief_detail::PartMaps, DVec3)>,
    feat: &CamFeature,
    choice: &FinishBall,
) -> Option<(ToolId, f64)> {
    let id = pencil_ball(tools, choice, feat)?;
    if choice.rest.is_none() && choice.ball != Some(id) {
        return None;
    }
    let d = tools.iter().find(|t| t.id == id)?.diameter;
    let length = if crate::cam::feature_recognition::freeform::is_relief(feat) {
        super::relief_detail::relief_edges(&reliefs?.get(&feat.body_id)?.world_triangles(glam::DMat4::IDENTITY), d)
    } else {
        parts.and_then(|(p, axis)| p.edges(feat, axis, d))
    };
    Some((id, length?))
}

/// Tool table values → operation (F, S, stepdown, stepover).
pub fn apply_tool_defaults(op: &mut CamOperation, tool: &CuttingToolSpec) {
    op.feed_rate = tool.default_feed;
    op.spindle_rpm = tool.default_rpm;
    if let Some(sd) = tool.stepdown.filter(|v| *v > 0.0) {
        op.stepdown = sd;
    }
    if op.stepover > 0.0 {
        op.stepover = tool
            .stepover
            .filter(|v| *v > 0.0)
            .unwrap_or((tool.diameter * 0.4).max(0.1));
        // A pointed tool finishes with its tip: rows by that, not by its Ø.
        if op.kind == OperationKind::ThreeDFinishing {
            if let Some(so) = crate::cam::toolpath_gen::cone_stepover(tool) {
                op.stepover = op.stepover.min(so);
            }
        }
    }
}

fn find_or_create_setup(
    setups: &mut Vec<CamSetup>,
    ids: &mut IdGenerator,
    approach: DVec3,
    origin: DVec3,
    created: &mut Vec<SetupId>,
) -> SetupId {
    let approach = approach.normalize_or_zero();
    for s in setups.iter() {
        // +Z vs −Z are different setups (flip), not the same indexed frame.
        if dirs_codirectional(s.tool_axis(), approach) {
            return s.id;
        }
    }
    let id = SetupId(ids.next());
    let frame = WcsFrame::from_origin_z(origin, approach);
    let slot = crate::cam::wcs::WcsSlot::from_index(setups.len().min(5))
        .unwrap_or(crate::cam::wcs::WcsSlot::G54);
    let name = format!("Setup {} ({})", setups.len() + 1, slot.label());
    setups.push(CamSetup::new(id, name, frame).with_slot(slot));
    created.push(id);
    id
}

/// Positioned 3+1 setup: workpiece rotated by the rotary position so that the
/// required `approach` becomes the machine spindle. Reuses a setup with the
/// same tool axis and rotary position.
fn find_or_create_positioned_setup(
    setups: &mut Vec<CamSetup>,
    ids: &mut IdGenerator,
    approach: DVec3,
    origin: DVec3,
    orientation: glam::DQuat,
    pos: crate::cam::machine_kinematics::RotaryPosition,
    created: &mut Vec<SetupId>,
) -> SetupId {
    let approach = approach.normalize_or_zero();
    for s in setups.iter() {
        if let Some(p) = s.rotary_position {
            if p.axis == pos.axis
                && (p.angle_deg - pos.angle_deg).abs() < 1e-6
                && dirs_codirectional(s.tool_axis(), approach)
            {
                return s.id;
            }
        }
    }
    let id = SetupId(ids.next());
    let frame = WcsFrame {
        origin,
        orientation,
    };
    let slot = crate::cam::wcs::WcsSlot::from_index(setups.len().min(5))
        .unwrap_or(crate::cam::wcs::WcsSlot::G54);
    let name = format!(
        "Setup {} ({}) · 3+1 {}={:.3}°",
        setups.len() + 1,
        slot.label(),
        pos.axis.label(),
        pos.angle_deg
    );
    let mut setup = CamSetup::new(id, name, frame).with_slot(slot);
    setup.rotary_position = Some(pos);
    setups.push(setup);
    created.push(id);
    id
}

/// Slot cut approach: floor-plane normal from the boundary wire when available,
/// towards the open side.
/// Falls back to world +Z (or Y/X) when the length direction is roughly horizontal.
fn slot_cut_approach(feat: &CamFeature) -> DVec3 {
    if let Some(n) = crate::cam::feature_recognition::wire_poly::plane_normal_from_polyline(
        &feat.boundary_polyline,
    ) {
        // The open side: the walls (in the bounds) rise from the floor wire.
        // The sign of n.z alone is rounding noise for a slot in an upright
        // side (90° on the rotary axis) and the wrong side for one underneath.
        let up = match feat.bounds {
            Some(b) => {
                let p = &feat.boundary_polyline;
                (b.center() - p.iter().sum::<DVec3>() / p.len() as f64).dot(n)
            }
            None => 0.0,
        };
        let up = if up.abs() > 0.1 { up } else { n.z };
        return if up >= 0.0 { n } else { -n };
    }
    let length = feat.orientation.normalize_or_zero();
    if length.z.abs() < 0.75 {
        DVec3::Z
    } else if length.y.abs() < 0.75 {
        DVec3::Y
    } else {
        DVec3::X
    }
}

/// M32: manual alternatives for a feature whose strategy check blocked Auto-Plan.
/// Wording only — nothing here is planned automatically.
fn strategy_block_alternatives(feat: &CamFeature, kind: OperationKind) -> Vec<String> {
    use crate::cam::finding_classification::Counterbore;
    if let Some(cb) = Counterbore::from_feature(feat) {
        return vec![
            t!(
                "planning.alt.counterbore",
                bore = format!("{:.1}", cb.bore_diameter),
                sink = format!("{:.1}", cb.sink_diameter),
                depth = format!("{:.1}", cb.sink_depth)
            ),
            t!("planning.alt.counterbore_cad").into(),
        ];
    }
    if kind == OperationKind::Drilling
        && feat.taper_angle_deg.is_none()
        && crate::i18n::contains_key(&feat.name, "recognition.countersink")
    {
        return vec![
            t!("planning.alt.countersink_step").into(),
            t!("planning.alt.countersink_manual").into(),
        ];
    }
    if kind == OperationKind::ContourMilling
        && crate::cam::geometry_quality::is_inner_floor_contour(feat)
    {
        return vec![
            t!("planning.alt.recess_as_pocket").into(),
            if feat.dimensions.depth > 1e-6 {
                t!("planning.alt.inner_contour_depth", depth = format!("{:.1}", feat.dimensions.depth))
            } else {
                t!("planning.alt.inner_contour").into()
            },
        ];
    }
    vec![
        t!("planning.alt.check_cad").into(),
        t!("planning.alt.create_manually", op = kind.label()),
    ]
}

/// Distance in XY from `q` to the closed polyline `poly`.
fn xy_distance_to_ring(q: (f64, f64), poly: &[DVec3]) -> f64 {
    let n = poly.len();
    (0..n)
        .map(|i| {
            let (a, b) = (poly[i], poly[(i + 1) % n]);
            let (dx, dy) = (b.x - a.x, b.y - a.y);
            let l2 = dx * dx + dy * dy;
            let t = if l2 > 1e-18 { (((q.0 - a.x) * dx + (q.1 - a.y) * dy) / l2).clamp(0.0, 1.0) } else { 0.0 };
            (q.0 - a.x - t * dx).plane_len(q.1 - a.y - t * dy)
        })
        .fold(f64::INFINITY, f64::min)
}

/// A vertical planar wall lying on the outline of an enabled contour or
/// pocket of the same body: both ends of its base line within 0.1 mm of the
/// outline in XY, its height within that feature's machining depth.
fn wall_on_outline(wall: &CamFeature, features: &[CamFeature]) -> bool {
    const ON_MM: f64 = 0.1;
    let Some(bb) = wall.bounds else {
        return false;
    };
    let n = DVec3::new(wall.orientation.x, wall.orientation.y, 0.0).normalize_or_zero();
    if n.length_squared() < 0.5 {
        return false;
    }
    let d = DVec3::new(-n.y, n.x, 0.0);
    let c = bb.center();
    let half = 0.5 * ((bb.max.x - bb.min.x) * d.x.abs() + (bb.max.y - bb.min.y) * d.y.abs());
    let ends = [(c.x - d.x * half, c.y - d.y * half), (c.x + d.x * half, c.y + d.y * half)];
    features.iter().filter(|f| f.enabled && f.body_id == wall.body_id).any(|f| {
        if !matches!(f.kind, FeatureKind::Contour | FeatureKind::Pocket) {
            return false;
        }
        let rings = std::iter::once(&f.boundary_polyline).chain(f.inner_boundary_polylines.iter());
        let top = f.boundary_polyline.iter().map(|p| p.z).fold(f64::NEG_INFINITY, f64::max);
        if !top.is_finite() {
            return false;
        }
        let low = top - f.dimensions.depth;
        if bb.max.z > top + ON_MM || bb.min.z < low - ON_MM {
            return false;
        }
        rings.filter(|r| r.len() >= 2).any(|r| ends.iter().all(|q| xy_distance_to_ring(*q, r) <= ON_MM))
    })
}

/// Create operations for all enabled features; group into 3+2 setups by approach.
pub fn plan_automatic(input: AutoPlanInput<'_>, ids: &mut IdGenerator) -> AutoPlanResult {
    let mut operations = Vec::new();
    let mut created_setup_ids = Vec::new();
    let mut seq = 0u32;
    let mut center_missing_said = false;
    let mut excluded = 0usize;
    // The spindle comes from world +Z, the table lies below (accepted
    // 2026-12-03): which side is up is the user's choice (Seite auf Tisch /
    // Z ±90°). No longer guessed from the feature axes — a part with
    // chamfers on both sides tipped that average to −Z.
    let primary = DVec3::Z;
    let kin = input.kinematics;
    // Machine axes in world: known only for a world-Z base spindle.
    let base_frame = crate::cam::machine_kinematics::machine_frame_for_spindle(primary);
    let mut findings: Vec<crate::cam::machine_kinematics::MachineFinding> = Vec::new();
    // 3D roughing: depth counted from the stock top (pockets: along their
    // tool axis, `pocket_wall_depth`).
    let stock_top = input.stock.map(|s| s.aabb.max.z);
    // Entry from outside, certain at planning time (accepted 2026-12-05):
    // an open side whose corridor (part air) reaches beside the stock box
    // with radius + safety distance (Dc). Cached per pocket and tool.
    let outside_cache: std::cell::RefCell<std::collections::HashMap<(FeatureId, ToolId), bool>> =
        Default::default();
    let (brep_map, whole_stock) = (input.body_brep, input.stock);
    let part_maps = brep_map.map(super::relief_detail::PartMaps::new);
    let outside = |f: &CamFeature, t: &CuttingToolSpec| -> bool {
        let (Some(map), Some(bb)) = (brep_map, whole_stock.map(|s| s.of_body(f.body_id).aabb)) else {
            return false;
        };
        let Some(path) = map.get(&f.body_id) else {
            return false;
        };
        *outside_cache.borrow_mut().entry((f.id, t.id)).or_insert_with(|| {
            let mut is_air = |pts: &[DVec3]| -> Vec<bool> {
                crate::cad::occt_cyl::classify_brep_points(path, pts, 1e-7)
                    .into_iter()
                    .map(|c| c == crate::cad::occt_cyl::BrepPointClass::Outside)
                    .collect()
            };
            crate::cam::pocket_open_sides::outside_entry_beside_stock(f, t.diameter, t.diameter, &bb, &mut is_air)
        })
    };

    for feat in input.features.iter().filter(|f| f.enabled) {
        if let Some(p) = input.progress {
            p.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        }
        // M55: scoped plan — only the marked features, strategy must fit.
        let scoped_kind = match input.scope {
            Some(sc) if !sc.features.contains(&feat.id) => continue,
            Some(sc) => match scoped_base_kind_of(feat, sc.strategy) {
                Ok(k) => Some(k),
                Err(reason) => {
                    findings.push(crate::cam::machine_kinematics::MachineFinding {
                        feature_id: feat.id,
                        feature_name: feat.name.clone(),
                        operation: Some(sc.strategy),
                        reason,
                        alternatives: vec![scoped_hint(feat.kind)],
                        blocked: true,
                        from_path: false,
                    });
                    excluded += 1;
                    continue;
                }
            },
            None => None,
        };
        if scoped_kind.is_none() && matches!(feat.kind, FeatureKind::Boss | FeatureKind::Other) {
            continue;
        }
        // Slot.orientation is length direction (not tool axis). Prefer the floor
        // plane normal from the boundary wire (Phase 9 inclined slots); else +Z
        // when the length lies roughly in XY.
        let approach = match feat.kind {
            FeatureKind::Slot => slot_cut_approach(feat),
            // A through hole is open on both ends: the CAD cylinder axis has
            // any sign, so it is worked from the spindle side.
            FeatureKind::Hole
                if feat.hole_kind == crate::cam::feature::HoleKind::Through
                    && feat.orientation.dot(primary) < 0.0 =>
            {
                -feat.orientation.normalize()
            }
            _ if feat.orientation.length_squared() > 1e-12 => feat.orientation.normalize(),
            _ => DVec3::Z,
        };
        // A tile chooses the kind (Gewindefräsen on a hole); the auto plan
        // takes the feature's base kind.
        let kind = match scoped_kind {
            Some(k) => k,
            None => match feat.kind {
            FeatureKind::PlanarFace => OperationKind::FaceMilling,
            FeatureKind::Pocket => OperationKind::PocketMilling,
            FeatureKind::Contour => OperationKind::ContourMilling,
            FeatureKind::Slot => OperationKind::SlotMilling,
            FeatureKind::Hole => OperationKind::Drilling,
            // Only on request (tile); skipped above for the auto plan.
            FeatureKind::Boss => OperationKind::ContourMilling,
            FeatureKind::Chamfer => OperationKind::Chamfering,
            // A loaded template (DXF/SVG) is V-carved when a pointed tool
            // can do it; an engraving from the model keeps its walls.
            FeatureKind::Engraving
                if crate::cam::engrave_template::is_template(feat)
                    && !feat.follow_lines
                    && pick_tool(input.tools, OperationKind::VCarving, feat, None).is_some() =>
            {
                OperationKind::VCarving
            }
            FeatureKind::Engraving => OperationKind::Engraving,
            // 3D roughing here, the 3D finishing is added after it.
            FeatureKind::Freeform => OperationKind::ThreeDRoughing,
            FeatureKind::Wrapped | FeatureKind::Mantle | FeatureKind::Turned | FeatureKind::RoundMesh | FeatureKind::TubeEnd | FeatureKind::Other => continue,
            },
        };
        let finding = |reason: String, alternatives: Vec<String>, blocked: bool| {
            crate::cam::machine_kinematics::MachineFinding {
                feature_id: feat.id,
                feature_name: feat.name.clone(),
                operation: Some(kind),
                reason,
                alternatives,
                blocked,
                from_path: false,
            }
        };

        // The floor of a hole is made with the hole: nothing to face there. The
        // auto plan leaves it out, a tile says so.
        if matches!(kind, OperationKind::FaceMilling) {
            if let Some(hole) = crate::cam::validation::hole_of_floor(feat, input.features) {
                if scoped_kind.is_some() {
                    findings.push(finding(
                        t!("planning.floor_of_hole", hole = hole.name),
                        vec![t!("planning.alt.drill_hole").into()],
                        true,
                    ));
                    excluded += 1;
                }
                continue;
            }
        }

        // Central machine model: strategy axes are checked before planning.
        if let Err(e) =
            crate::cam::machine_kinematics::check_strategy_axes(kind.axis_requirement(), kin)
        {
            findings.push(finding(
                e,
                vec![t!("planning.alt.no_xyz_strategy").into()],
                true,
            ));
            excluded += 1;
            continue;
        }
        // Required tool orientation vs machine (3-axis, or one rotary position).
        let reach =
            crate::cam::machine_kinematics::orientation_reach(approach, primary, base_frame, kin);
        let positioned = match reach {
            Some(crate::cam::machine_kinematics::OrientationReach::Positioned {
                axis,
                angle_deg,
                ..
            }) => Some(crate::cam::machine_kinematics::RotaryPosition { axis, angle_deg }),
            _ => None,
        };
        let reach_reason = reach
            .map(|r| r.reason_de())
            .unwrap_or_else(|| t!("planning.orientation_unknown").into());
        let kin_alternatives = || -> Vec<String> {
            let mut v = Vec::new();
            match kin.rotary {
                crate::cam::machine_kinematics::RotaryConfig::Unconfigured => v.push(t!("planning.alt.configure_rotary").into()),
                crate::cam::machine_kinematics::RotaryConfig::NotPresent => {
                    v.push(t!("planning.alt.no_rotary").into())
                }
                crate::cam::machine_kinematics::RotaryConfig::Configured(_) => {}
            }
            v.push(t!("planning.alt.reclamp").into());
            v
        };
        // M32: what the finding is about (wording only — exclusion rules unchanged).
        let face_class = if matches!(feat.kind, FeatureKind::PlanarFace) {
            crate::cam::finding_classification::FaceOrientationClass::classify(approach, primary)
        } else {
            None
        };
        let face_class_label = || -> String {
            match face_class {
                Some(c) => c.label_de(),
                None if matches!(feat.kind, FeatureKind::PlanarFace) => {
                    t!("planning.face_orientation_unknown").into()
                }
                None => t!("planning.op_tool_axis", op = kind.label()),
            }
        };
        let face_alternatives = || -> Vec<String> {
            let mut v = face_class.map(|c| c.alternatives_de()).unwrap_or_default();
            for a in kin_alternatives() {
                if !(crate::i18n::starts_with_key(&a, "planning.alt.reclamp") && !v.is_empty()) {
                    v.push(a);
                }
            }
            v
        };

        // A vertical wall on the outline of a contour or pocket is cut by that
        // operation with the tool's periphery: no finding for it (accepted
        // 2026-12-03 — it was reported „3-Achs nicht ausführbar“).
        if matches!(face_class, Some(crate::cam::finding_classification::FaceOrientationClass::Side { .. }))
            && scoped_kind.is_none()
            && wall_on_outline(feat, input.features)
        {
            continue;
        }
        if input.reachable_only
            && positioned.is_none()
            && !matches!(reach, Some(crate::cam::machine_kinematics::OrientationReach::ThreeAxis { .. }))
        {
            findings.push(finding(
                format!("{}: {reach_reason}", face_class_label()),
                vec![t!("planning.alt.reclamp").into()],
                true,
            ));
            excluded += 1;
            continue;
        }

        // A face the part covers from above (the wall of a cavity open to
        // the side, 2026-12-23): no facing from above in this pose.
        if matches!(feat.kind, FeatureKind::PlanarFace) && feat.covered_above && scoped_kind.is_none() {
            findings.push(finding(
                t!("planning.face_covered", face = feat.name),
                vec![t!("planning.alt.reclamp").into()],
                true,
            ));
            excluded += 1;
            continue;
        }

        // Unterseite / abgewandte Planfläche: nicht automatisch planfräsen
        // (Tischseite — nur manuell nach Umspannen), außer eine positionierte
        // 3+1-Lage ist nachweislich erreichbar.
        if matches!(feat.kind, FeatureKind::PlanarFace)
            && approach.dot(primary) < 0.35
            && positioned.is_none()
        {
            findings.push(finding(
                format!("{}: {reach_reason}", face_class_label()),
                face_alternatives(),
                true,
            ));
            excluded += 1;
            continue;
        }

        // Phase 6: Face/Stock/Adaptive plan along the **feature normal** (CutFrame).
        // Machine 3-axis capability vs primary spindle is evaluated separately — no silent 3+2.
        let cut_approach = approach;
        let decision = evaluate_strategy(feat, kind, cut_approach);
        if !decision.allows_auto_create() {
            findings.push(finding(
                t!("planning.strategy_not_applicable", why = decision.messages.join(" · ")),
                strategy_block_alternatives(feat, kind),
                true,
            ));
            excluded += 1;
            continue;
        }
        let tol = crate::cam::strategy::StrategyTolerances::global();
        let machine_primary = crate::cam::strategy::evaluate_machine_capability_kin(
            cut_approach,
            primary,
            base_frame,
            kin,
            tol,
        );
        let use_positioned =
            positioned.filter(|_| !matches!(machine_primary.verdict, StrategyVerdict::Suitable));
        let (setup_id, machine) = if let (Some(pos), Some(frame0)) = (use_positioned, base_frame) {
            // Alternative: positioned 3+1 setup (rotary positioned, then clamped).
            let u_world = match kin.rotary {
                crate::cam::machine_kinematics::RotaryConfig::Configured(a) => {
                    frame0 * a.axis_machine
                }
                _ => unreachable!("positioned reach needs configured rotary"),
            };
            let orient = crate::cam::machine_kinematics::positioned_setup_orientation(
                frame0,
                u_world,
                pos.angle_deg,
            );
            let sid = find_or_create_positioned_setup(
                input.setups,
                ids,
                cut_approach,
                input.origin_hint,
                orient,
                pos,
                &mut created_setup_ids,
            );
            let axis = input
                .setups
                .iter()
                .find(|s| s.id == sid)
                .map(|s| s.tool_axis())
                .unwrap_or(cut_approach);
            let mut m = crate::cam::strategy::evaluate_machine_capability_kin(
                cut_approach,
                axis,
                None,
                kin,
                tol,
            );
            m.messages.push(t!(
                "planning.positioned_chosen",
                axis = pos.axis.label(),
                angle = format!("{:.3}", pos.angle_deg)
            ));
            (sid, m)
        } else {
            if matches!(
                machine_primary.verdict,
                StrategyVerdict::Unsuitable | StrategyVerdict::InsufficientlyChecked
            ) {
                findings.push(finding(
                    format!(
                        "{}: {} · {reach_reason}",
                        face_class_label(),
                        machine_primary
                            .messages
                            .first()
                            .cloned()
                            .unwrap_or_default()
                    ),
                    face_alternatives(),
                    true,
                ));
                excluded += 1;
                continue;
            }
            if matches!(machine_primary.verdict, StrategyVerdict::Limited) {
                // Path stays visible as Limited; export stays refused.
                findings.push(finding(
                    format!("{}: {reach_reason}", face_class_label()),
                    face_alternatives(),
                    true,
                ));
            }
            // Setup WCS / spindle stays on the primary 3-axis frame.
            let sid = find_or_create_setup(
                input.setups,
                ids,
                primary,
                input.origin_hint,
                &mut created_setup_ids,
            );
            (sid, machine_primary)
        };
        // Register feature on setup.
        if let Some(s) = input.setups.iter_mut().find(|s| s.id == setup_id) {
            if !s.feature_ids.contains(&feat.id) {
                s.feature_ids.push(feat.id);
            }
        }

        // Island-aware facing: Ø must fit the ring outside the boss keep-out.
        let max_d = if kind == OperationKind::FaceMilling {
            max_facing_tool_diameter(feat, cut_approach, input.features, brep_of(brep_map, feat))
        } else if cuts_inside(feat, kind) {
            // Inside an opening: the cutter must fit its narrowest width. A
            // window in a tube: a slim one where there is, as for clearing it.
            let slim = Some(crate::cam::tube_window::slim_tool_d(feat)).filter(|d| feat.is_tube_window() && pick_tool(&crate::cam::tool::suited(input.tools), kind, feat, Some(*d)).is_some());
            Some(slim.unwrap_or_else(|| inner_contour_max_tool_d(feat)))
        } else if let Some((_, gap)) =
            (kind == OperationKind::ContourMilling).then(|| crate::cam::validation::pocket_around_boss(feat, input.features)).flatten()
        {
            // Round a boss in a pocket: between the boss and the wall.
            Some(gap - 2.0 * crate::cam::toolpath_gen::keepout::KEEP_MARGIN_MM)
        } else {
            None
        };
        let mut tool_id = if kind == OperationKind::ThreadMilling {
            // Gewindefräsen: the largest thread mill whose ride fits this
            // thread (core hole, neck, reach, pitch); none → a finding.
            let site = crate::cam::thread::site_of(feat.kind, feat.dimensions.primary, feat.dimensions.depth, feat.hole_kind);
            let spec = crate::cam::thread::ThreadSpec { internal: feat.kind != crate::cam::feature::FeatureKind::Boss, ..Default::default() };
            crate::cam::thread::pick_tool(&spec, &site, input.tools)
        } else if kind == OperationKind::ThreeDRoughing {
            // 3D-Schruppen: the roughing cutter that reaches from the stock
            // top to the surface's lowest point (as the 3D roughing tile).
            let depth = match (stock_top, feat.bounds) {
                (Some(top), Some(b)) => (top - b.min.z).max(0.0),
                _ => feat.dimensions.depth,
            };
            crate::cam::toolpath_gen::rough3d::pick_tool(input.tools, depth).map(|t| t.id)
        } else if kind == OperationKind::CenterDrilling {
            // Zentrieren: a centre drill as wide as the hole; none → a finding.
            let bore = crate::cam::center_drilling::bore_of(feat.dimensions.primary, &feat.hole_steps);
            crate::cam::center_drilling::pick(input.tools, bore).map(|t| t.id)
        } else if kind == OperationKind::Reaming {
            // Reiben: a reamer of the bore's size, long enough; none → a finding.
            crate::cam::reaming::pick_reamer(input.tools, feat.dimensions.primary, feat.dimensions.depth).map(|t| t.id)
        } else if kind == OperationKind::Tapping {
            // Gewindebohren: a tap of the hole's thread; none → a finding.
            tap_thread_of(feat).and_then(|s| tap_for(input.tools, feat, &s)).map(|t| t.id)
        } else if kind == OperationKind::Chamfering {
            // Fasen: the smallest chamfer mill that cuts this chamfer (angle,
            // flute, effective Ø); none → a finding, no substitute tool.
            let params = crate::cam::operations::ChamferParams::default();
            input
                .tools
                .iter()
                .filter(|t| crate::cam::chamfer::chamfer_cut(t, &params, feat.chamfer.as_ref()).is_ok())
                .min_by(|a, b| a.work_fit.cmp(&b.work_fit).then(a.diameter.total_cmp(&b.diameter)).then(a.id.0.cmp(&b.id.0)))
                .map(|t| t.id)
        } else {
            pick_tool(input.tools, kind, feat, max_d)
        };
        // Phase 14.36 C: pocket tool by real free width (passages incl. margin),
        // not by nominal pocket width.
        let mut clearance_note: Option<String> = None;
        // M49: rough / finish tools weighed separately for pockets.
        let mut finish_tool: Option<(ToolId, String)> = None;
        if kind == OperationKind::PocketMilling {
            let used: Vec<ToolId> = operations.iter().filter_map(|o: &CamOperation| o.tool_id).collect();
            if let Some(plan) =
                pocket_tool_plan(input.tools, feat, cut_approach, input.features, brep_of(brep_map, feat), &used, input.stock, &outside)
            {
                tool_id = Some(plan.rough.tool_id);
                clearance_note = Some(format!("{} · {}", plan.rough.note, plan.note));
                finish_tool = Some((plan.finish.tool_id, plan.finish.note));
            } else if let Some(choice) =
                pick_pocket_tool_by_clearance(input.tools, feat, cut_approach, input.features, brep_of(brep_map, feat), input.stock)
            {
                tool_id = Some(choice.tool_id);
                clearance_note = Some(choice.note);
            }
        }
        let picked = tool_id.and_then(|tid| input.tools.iter().find(|t| t.id == tid));
        let mut op = operations::defaults_for_feature_as(
            OperationId(ids.next()),
            feat,
            kind,
            tool_id,
            Some(setup_id),
        );
        // Cut approach = feature normal for facing; slot override uses planner approach.
        op.approach = cut_approach;
        op.strategy_notes = decision.messages.clone();
        // Taschenfräsen: entry from outside through an open side where the
        // corridor is free, else the helix in the middle (accepted 2026-12-05).
        if kind == OperationKind::PocketMilling {
            op.lead_in = crate::cam::operations::LeadStrategy::Outside;
        }
        // M70: no axially cutting tool for the hole → helix boring with the
        // largest milling cutter that fits (ring outside its dead centre,
        // usable length ≥ hole depth).
        // Also when the closest drill does not fit the hole Ø (oversized, or off
        // by more than the validation tolerance 5 % + 0.05 mm).
        let mut helix_tool: Option<&CuttingToolSpec> = None;
        let drill_fits = picked.is_some_and(|t| {
            let d = feat.dimensions.primary;
            d <= 0.0 || (t.diameter <= d + 1e-6 && (t.diameter - d).abs() <= d * 0.05 + 0.05)
        });
        // Reiben: no drill of the bore's size, but a reamer of it and a
        // drill a reaming allowance smaller → drill undersize, then ream
        // (a second operation after this one). Not for threaded holes.
        let ream: Option<(&CuttingToolSpec, &CuttingToolSpec)> = (kind == OperationKind::Drilling
            && feat.step_thread.is_none()
            && feat.dimensions.primary > 0.0
            && !picked.is_some_and(|t| t.kind == ToolKind::Drill && (t.diameter - feat.dimensions.primary).abs() <= 0.05))
        .then(|| {
            let (d, depth) = (feat.dimensions.primary, feat.dimensions.depth);
            Some((crate::cam::reaming::pick_predrill(input.tools, d, depth)?, crate::cam::reaming::pick_reamer(input.tools, d, depth)?))
        })
        .flatten();
        if let Some((pre, reamer)) = ream {
            op.tool_id = Some(pre.id);
            op.bore_finish = Some(crate::cam::operations::BoreFinish::Reaming);
            op.strategy_notes.push(t!(
                "planning.predrill_for_ream",
                drill = pre.name,
                d = format!("{:.2}", pre.diameter),
                reamer = reamer.name,
                hole = format!("{:.2}", feat.dimensions.primary),
                a = format!("{:.2}", feat.dimensions.primary - pre.diameter)
            ));
        }
        if kind == OperationKind::Drilling && !drill_fits && ream.is_none() {
            helix_tool = pick_helix_bore_tool(input.tools, feat);
        }
        if let Some(t) = helix_tool {
            if let Some(dr) = picked {
                op.strategy_notes.push(t!(
                    "planning.drill_mismatch",
                    drill = dr.name,
                    d = format!("{:.1}", dr.diameter),
                    hole = format!("{:.2}", feat.dimensions.primary)
                ));
            }
            op.tool_id = Some(t.id);
            op.helix_bore = true;
            op.name = t!("planning.helix_bore_name", feature = feat.name);
            op.strategy_notes.push(t!(
                "planning.helix_bore_note",
                hole = format!("{:.2}", feat.dimensions.primary),
                tool = t.name,
                d = format!("{:.1}", t.diameter)
            ));
        }
        // M57: no axially cutting tool for the hole → say why (fail-closed).
        if kind == OperationKind::Drilling && tool_id.is_none() && helix_tool.is_none() && ream.is_none() {
            let reason = t!(
                "planning.no_drill_tool",
                hole = format!("{:.2}", feat.dimensions.primary),
                depth = format!("{:.1}", feat.dimensions.depth)
            );
            op.strategy_notes.push(reason.clone());
            findings.push(finding(
                reason,
                vec![
                    t!("planning.alt.longer_drill").into(),
                    t!("planning.alt.mark_center_cutting").into(),
                    t!("planning.alt.drill_both_sides").into(),
                ],
                true,
            ));
        }
        // A hole the STEP file threads, modelled at the nominal Ø: the core
        // hole is drilled (the feature's Ø already is the core Ø).
        if kind == OperationKind::Drilling {
            if let Some(t) = feat.step_thread.as_ref() {
                if let Some(m) = t.modeled_d {
                    op.strategy_notes.push(t!(
                        "planning.core_hole_note",
                        core = format!("{:.2}", feat.dimensions.primary),
                        des = t.designation(),
                        nominal = format!("{m:.2}"),
                        rule = if t.series == crate::cam::thread::ThreadSeries::Npt { "ASME B1.20.1, E0 − 0,8·P" } else { "DIN 336: D − P" }
                    ));
                }
            }
        }
        // A left-hand thread: never tapped, the core hole only.
        if kind == OperationKind::Drilling && input.scope.is_none() {
            if let Some(t) = feat.step_thread.as_ref().filter(|t| t.internal && !t.right_hand) {
                let reason = t!("planning.left_hand_thread", des = t.designation());
                op.strategy_notes.push(reason.clone());
                findings.push(finding(reason, vec![t!("planning.alt.mill_the_thread").into()], false));
            }
        }
        // Fasen of a model chamfer: its width is the operation's.
        if kind == OperationKind::Chamfering {
            if let Some(w) = feat.chamfer.and_then(|g| g.model_width) {
                op.chamfer.width = w;
            }
        }
        // Gewindefräsen: internal on a hole, external on a boss; no fitting
        // thread mill → a finding.
        if kind == OperationKind::ThreadMilling {
            op.thread.internal = feat.kind != crate::cam::feature::FeatureKind::Boss;
            op.thread.right_hand = feat.step_thread.as_ref().is_none_or(|t| t.right_hand);
            if op.tool_id.is_none() {
                let site = crate::cam::thread::site_of(feat.kind, feat.dimensions.primary, feat.dimensions.depth, feat.hole_kind);
                let reason = match op.thread.resolve(&site) {
                    Err(e) => e,
                    Ok(t) => t!("planning.no_thread_mill", des = t.designation()),
                };
                op.strategy_notes.push(reason.clone());
                findings.push(finding(reason, vec![t!("planning.alt.add_thread_mill").into()], true));
            }
        }
        // Gewindebohren: the thread of the hole; without a fitting tap say
        // which one is needed.
        if kind == OperationKind::Tapping {
            match tap_thread_of(feat) {
                Some(s) => op.thread = s,
                None => {
                    let reason = t!("planning.no_thread_for_tap", d = format!("{:.2}", feat.dimensions.primary));
                    op.strategy_notes.push(reason.clone());
                    findings.push(finding(reason, vec![t!("planning.alt.add_tap").into()], true));
                }
            }
            if op.tool_id.is_none() && tap_thread_of(feat).is_some() {
                let des = crate::cam::thread::designation(op.thread.series, op.thread.nominal_d, op.thread.pitch);
                let (reason, way_out) = if op.thread.right_hand {
                    (t!("planning.no_tap", des = des), t!("planning.alt.add_tap"))
                } else {
                    (t!("tapping.left_hand").to_string(), t!("planning.alt.mill_the_thread"))
                };
                op.strategy_notes.push(reason.clone());
                findings.push(finding(reason, vec![way_out.into()], true));
            }
        }
        // Zentrieren without a centre drill: say so.
        if kind == OperationKind::CenterDrilling && op.tool_id.is_none() {
            let reason = t!("planning.no_center_drill");
            op.strategy_notes.push(reason.into());
            findings.push(finding(reason.into(), vec![t!("planning.alt.add_center_drill").into()], true));
        }
        // Reiben without a reamer of the bore's size: say which one is needed.
        if kind == OperationKind::Reaming && op.tool_id.is_none() {
            let reason = t!(
                "planning.no_reamer",
                hole = format!("{:.3}", feat.dimensions.primary),
                depth = format!("{:.1}", feat.dimensions.depth)
            );
            op.strategy_notes.push(reason.clone());
            findings.push(finding(reason, vec![t!("planning.alt.add_reamer").into()], true));
        }
        // Fasen without a fitting chamfer mill: say which one is needed.
        if kind == OperationKind::Chamfering && op.tool_id.is_none() {
            let params = crate::cam::operations::ChamferParams::default();
            let angle = feat.chamfer.and_then(|g| g.model_half_angle_deg).map(|a| 2.0 * a);
            let why = input
                .tools
                .iter()
                .find_map(|t| crate::cam::chamfer::chamfer_cut(t, &params, feat.chamfer.as_ref()).err().filter(|_| {
                    t.kind.normalize(t.corner_radius) == crate::cam::tool::ToolKind::ChamferMill
                }));
            let reason = match (angle, why) {
                (Some(a), _) => t!("planning.no_chamfer_mill_angle", a = format!("{a:.0}")),
                (None, Some(w)) => t!("planning.no_fitting_chamfer_mill", why = w),
                (None, None) => t!("planning.no_chamfer_mill").into(),
            };
            op.strategy_notes.push(reason.clone());
            findings.push(finding(reason, vec![t!("planning.alt.add_chamfer_mill").into()], true));
        }
        // Inside an opening: no cutter fits → which one is needed; else the
        // radius its corners keep.
        let inner_contour = cuts_inside(feat, kind);
        if inner_contour {
            match picked {
                None => {
                    let width = inner_contour_width(feat);
                    let reason = t!(
                        "planning.inner_contour_no_tool",
                        w = format!("{width:.1}"),
                        d = format!("{:.1}", inner_contour_max_tool_d(feat).max(0.0))
                    );
                    op.strategy_notes.push(reason.clone());
                    findings.push(finding(reason, vec![t!("planning.alt.smaller_mill").into()], true));
                }
                Some(t) if inner_corner_count(&feat.boundary_polyline, feat.orientation) > 0 => {
                    op.strategy_notes.push(t!(
                        "planning.inner_contour_corners",
                        r = format!("{:.1}", t.diameter * 0.5),
                        d = format!("{:.1}", t.diameter)
                    ));
                }
                Some(_) => {}
            }
        }
        // No milling cutter reaches the depth: say why instead of leaving the
        // operation silently without a tool.
        if !inner_contour
            && kind != OperationKind::Drilling
            && kind != OperationKind::Chamfering
            && kind != OperationKind::ThreadMilling
            && kind != OperationKind::Reaming
            && kind != OperationKind::CenterDrilling
            && kind != OperationKind::Tapping
            && op.tool_id.is_none()
            && feat.dimensions.depth > 0.0
        {
            let depth = feat.dimensions.depth;
            let longest = input
                .tools
                .iter()
                .filter(|t| !t.kind.is_axial() && t.reach_depth().is_finite())
                .max_by(|a, b| a.reach_depth().total_cmp(&b.reach_depth()).then(b.id.0.cmp(&a.id.0)));
            // Round a boss in a pocket the room beside it can be what is short.
            let room = max_d.filter(|d| {
                kind == OperationKind::ContourMilling
                    && input.tools.iter().any(|t| {
                        tool_kind_ok(ToolKind::EndMill, t.kind, feat) && t.diameter > d + 1e-6 && t.reach_depth() + 1e-6 >= depth
                    })
            });
            let reason = match longest {
                _ if room.is_some() => t!(
                    "planning.no_boss_tool_d",
                    d = format!("{:.1}", room.unwrap_or_default().max(0.0)),
                    depth = format!("{depth:.1}")
                ),
                Some(t) => t!(
                    "planning.no_reach",
                    depth = format!("{depth:.1}"),
                    tool = t.name,
                    reach = format!("{:.1}", t.reach_depth())
                ),
                None => t!("planning.no_mill_for_depth", depth = format!("{depth:.1}")),
            };
            op.strategy_notes.push(reason.clone());
            findings.push(finding(
                reason,
                if room.is_some() {
                    vec![t!("planning.alt.smaller_mill").into()]
                } else {
                    vec![
                        t!("planning.alt.enter_stickout").into(),
                        t!("planning.alt.longer_tool").into(),
                        t!("planning.alt.from_back").into(),
                    ]
                },
                true,
            ));
        }
        // A face has no depth: what keeps every cutter away is the room beside
        // its islands.
        if kind == OperationKind::FaceMilling && op.tool_id.is_none() && feat.dimensions.depth <= 0.0 {
            let reason = no_face_tool(max_d);
            op.strategy_notes.push(reason.clone());
            findings.push(finding(reason, vec![t!("planning.alt.smaller_mill").into()], true));
        }
        if let Some(n) = &clearance_note {
            op.strategy_notes.push(n.clone());
        }
        for m in &machine.messages {
            if !op.strategy_notes.iter().any(|x| x == m) {
                op.strategy_notes.push(m.clone());
            }
        }
        if matches!(decision.verdict, StrategyVerdict::Limited)
            || matches!(machine.verdict, StrategyVerdict::Limited)
        {
            use crate::cam::feasibility::FeasibilityStatus;
            op.feasibility = FeasibilityStatus::Limited;
        }
        if let Some(tool) = helix_tool.or(ream.map(|(pre, _)| pre)).or(picked) {
            apply_tool_defaults(&mut op, tool);
        }
        // Gewindebohren: the tap's speed (feed = speed × pitch).
        if kind == OperationKind::Tapping {
            if let Some(t) = picked {
                tap_defaults(&mut op, t);
            }
        }
        // Reiben, Zentrieren: one pass; no stepdown lets material in the core
        // pass the engagement guard.
        if matches!(kind, OperationKind::Reaming | OperationKind::CenterDrilling) {
            op.stepdown = 0.0;
            op.stepover = 0.0;
        }
        // Taschenfräsen: one operation — clearing to the allowances, then the
        // floor and wall finishing passes (defaults: Harvey / Sandvik, see
        // `cutting_data::pocket_finish_defaults`). Only when the tool that
        // reaches the corners and passages is smaller than the roughing tool, a
        // second operation „Wand schlichten“ with it runs the wall passes (the
        // first leaves the wall allowance).
        if kind == OperationKind::PocketMilling {
            let rough_d = picked.map(|t| t.diameter).unwrap_or(0.0);
            let finish_tool_id = finish_tool.as_ref().map(|(t, _)| *t).or(tool_id);
            let finish_picked =
                finish_tool_id.and_then(|tid| input.tools.iter().find(|t| t.id == tid));
            let finish_d = finish_picked.map(|t| t.diameter).unwrap_or(rough_d);
            let two_tools = finish_picked.is_some() && finish_tool_id != tool_id && finish_d < rough_d - 1e-9;
            op.finish = crate::cam::cutting_data::pocket_finish_defaults(rough_d);
            op.rough_finish = if two_tools { RoughFinish::Rough } else { RoughFinish::Single };
            op.name = t!("planning.op_name", op = OperationKind::PocketMilling.label(), feature = feat.name);
            op.sequence = seq;
            seq += 1;
            let rough_id = op.id;
            let wall_left = op.finish.wall_total();
            if let Some(s) = input.setups.iter_mut().find(|s| s.id == setup_id) {
                s.operation_ids.push(rough_id);
            }
            operations.push(op);
            if !two_tools {
                continue;
            }
            let mut finish = operations::defaults_for_feature(
                OperationId(ids.next()),
                feat,
                finish_tool_id,
                Some(setup_id),
            );
            finish.approach = cut_approach;
            finish.strategy_notes = decision.messages.clone();
            if let Some((_, n)) = &finish_tool {
                finish.strategy_notes.push(n.clone());
            }
            if let Some(tool) = finish_picked {
                apply_tool_defaults(&mut finish, tool);
            }
            // Wall passes of the small tool: the allowance the large one left
            // plus what it leaves in the corners — (R − r)(√2 − 1) on the
            // bisector of a right-angled corner — in steps of 5 % Dc.
            let mut f = crate::cam::cutting_data::pocket_finish_defaults(finish_d);
            f.floor_passes = 0;
            let corner = (rough_d - finish_d).max(0.0) * 0.5 * (std::f64::consts::SQRT_2 - 1.0);
            f.wall_passes = crate::cam::cutting_data::pocket_wall_finish_passes(wall_left, rough_d, finish_d, f.wall_step);
            finish.finish = f;
            finish.rough_finish = RoughFinish::Finish;
            finish.name = t!("planning.wall_finish_name", feature = feat.name);
            finish.strategy_notes.push(t!(
                "planning.wall_finish_note",
                finish = format!("{finish_d:.1}"),
                rough = format!("{rough_d:.1}"),
                n = f.wall_passes,
                step = format!("{:.2}", f.wall_step),
                left = format!("{wall_left:.2}"),
                corner = format!("{corner:.2}")
            ));
            finish.sequence = seq;
            seq += 1;
            if let Some(s) = input.setups.iter_mut().find(|s| s.id == setup_id) {
                s.operation_ids.push(finish.id);
            }
            operations.push(finish);
            continue;
        }

        // Freiform (accepted 2026-12-08): 3D roughing of the surface, then
        // 3D finishing with a ball mill, both limited to its faces.
        if kind == OperationKind::ThreeDRoughing && feat.kind == FeatureKind::Freeform {
            op.name = t!("planning.op_name", op = OperationKind::ThreeDRoughing.label(), feature = feat.name);
            // (No roughing cutter: the reach finding above says why.)
            op.strategy_notes.push(t!("engine.rough3d_note").into());
            op.sequence = seq;
            seq += 1;
            if let Some(s) = input.setups.iter_mut().find(|s| s.id == setup_id) {
                s.operation_ids.push(op.id);
            }
            let rough_d = op.tool_id.and_then(|tid| input.tools.iter().find(|t| t.id == tid)).map(|t| t.diameter);
            operations.push(op);
            let choice = choose_finish_ball(input.tools, input.reliefs, part_maps.as_ref().map(|m| (m, cut_approach)), feat);
            let pencil = pencil_worth(input.tools, input.reliefs, part_maps.as_ref().map(|m| (m, cut_approach)), feat, &choice);
            let FinishBall { ball, note: detail_note, rest: rest_ball } = choice;
            // 3D-Restschruppen (accepted 2026-12-08): a roughing cutter wider
            // than the ball leaves hollows and steps the ball would take in
            // one go — a smaller cutter (at most the ball's Ø) roughs them
            // first.
            let ball_spec = ball.and_then(|tid| input.tools.iter().find(|t| t.id == tid));
            let ball_d = ball_spec.map(|t| t.diameter);
            if let (Some(rd), Some(bd)) = (rough_d, ball_d) {
                if rd > bd + 1e-6 {
                    let depth = match (stock_top, feat.bounds) {
                        (Some(top), Some(b)) => (top - b.min.z).max(0.0),
                        _ => feat.dimensions.depth,
                    };
                    let small: Vec<crate::cam::tool::CuttingToolSpec> =
                        input.tools.iter().filter(|t| t.diameter <= bd + 1e-6 && ball_spec.is_none_or(|b| extra(t, b))).cloned().collect();
                    if let Some(tool) = crate::cam::toolpath_gen::rough3d::pick_tool(&small, depth) {
                        let mut rest = operations::defaults_for_feature_as(
                            OperationId(ids.next()),
                            feat,
                            OperationKind::ThreeDRoughing,
                            Some(tool.id),
                            Some(setup_id),
                        );
                        rest.approach = cut_approach;
                        rest.name = t!("planning.op_name", op = t!("planning.rest3d_op"), feature = feat.name);
                        rest.strategy_notes = vec![t!("engine.rough3d_note").into(), t!("planning.rest3d_note", d = format!("{rd:.0}")).into()];
                        apply_tool_defaults(&mut rest, tool);
                        rest.sequence = seq;
                        seq += 1;
                        if let Some(s) = input.setups.iter_mut().find(|s| s.id == setup_id) {
                            s.operation_ids.push(rest.id);
                        }
                        operations.push(rest);
                    }
                }
            }
            let mut fin = operations::defaults_for_feature_as(
                OperationId(ids.next()),
                feat,
                OperationKind::ThreeDFinishing,
                ball,
                Some(setup_id),
            );
            fin.approach = cut_approach;
            fin.name = t!("planning.op_name", op = OperationKind::ThreeDFinishing.label(), feature = feat.name);
            fin.rough_finish = RoughFinish::Finish;
            let note = if crate::cam::feature_recognition::freeform::is_relief(feat) { t!("engine.finish3d_relief_note") } else if crate::cam::feature_recognition::freeform::is_faceted(feat) { t!("engine.finish3d_faceted_note") } else { t!("engine.finish3d_note") };
            fin.strategy_notes = vec![note.into()];
            fin.strategy_notes.extend(detail_note);
            match ball.and_then(|tid| input.tools.iter().find(|t| t.id == tid)) {
                Some(tool) => apply_tool_defaults(&mut fin, tool),
                None => {
                    let reason: String = t!("planning.no_ball_mill", depth = format!("{:.1}", feat.dimensions.depth));
                    fin.strategy_notes.push(reason.clone());
                    findings.push(crate::cam::machine_kinematics::MachineFinding {
                        operation: Some(OperationKind::ThreeDFinishing),
                        ..finding(reason, vec![t!("planning.alt.add_ball_mill").into()], true)
                    });
                }
            }
            fin.sequence = seq;
            seq += 1;
            if let Some(s) = input.setups.iter_mut().find(|s| s.id == setup_id) {
                s.operation_ids.push(fin.id);
            }
            operations.push(fin);
            // 3D-Restschlichten (accepted 2026-12-16): a smaller ball only
            // where the one before left material.
            if let Some((tool, note)) = rest_ball.and_then(|(tid, note)| Some((input.tools.iter().find(|t| t.id == tid)?, note))) {
                let mut rest = operations::defaults_for_feature_as(
                    OperationId(ids.next()),
                    feat,
                    OperationKind::ThreeDFinishing,
                    Some(tool.id),
                    Some(setup_id),
                );
                rest.approach = cut_approach;
                as_rest_finishing(&mut rest, feat, tool, note);
                rest.sequence = seq;
                seq += 1;
                if let Some(s) = input.setups.iter_mut().find(|s| s.id == setup_id) {
                    s.operation_ids.push(rest.id);
                }
                operations.push(rest);
            }
            // Kehlen nachfahren: last, along the inner edges.
            if let Some((tool, length)) = pencil.and_then(|(tid, l)| Some((input.tools.iter().find(|t| t.id == tid)?, l))) {
                let mut last = operations::defaults_for_feature_as(
                    OperationId(ids.next()),
                    feat,
                    OperationKind::ThreeDFinishing,
                    Some(tool.id),
                    Some(setup_id),
                );
                last.approach = cut_approach;
                as_pencil(&mut last, feat, tool);
                last.strategy_notes.push(t!("planning.pencil_worth", length = format!("{length:.0}")));
                last.sequence = seq;
                seq += 1;
                if let Some(s) = input.setups.iter_mut().find(|s| s.id == setup_id) {
                    s.operation_ids.push(last.id);
                }
                operations.push(last);
            }
            continue;
        }

        if kind == OperationKind::FaceMilling {
            op.name = t!("planning.op_name", op = OperationKind::FaceMilling.label(), feature = feat.name);
            if let Some(stock) = input.stock {
                let approach_n = cut_approach.normalize_or_zero();
                let face_h = feat.position.dot(approach_n);
                let stock_hi = crate::cam::validation::aabb_max_along(&stock.of_body(feat.body_id).aabb, approach_n);
                let overhang = stock_hi - face_h;
                // A chosen clearing tile plans the clearing and nothing else; the
                // facing pass is added on request (operation window).
                let chosen_clearing = input.scope.map(|s| s.strategy).filter(|k| {
                    matches!(k, OperationKind::AdaptiveClearing | OperationKind::StockClearing)
                });
                // M55: a chosen clearing strategy (Adaptiv / Stock-Räumen) is kept.
                // M65: otherwise trochoidal clearing (Adaptives Räumen) is checked
                // first — strategy verdict + a tool — and Stock-Räumen is the
                // fallback; the reason is recorded in the operation notes.
                let (clear_kind, clear_choice_note) = match input.scope.map(|s| s.strategy) {
                    Some(OperationKind::AdaptiveClearing) => (OperationKind::AdaptiveClearing, None),
                    Some(OperationKind::StockClearing) => (OperationKind::StockClearing, None),
                    _ if PREFER_TROCHOID_FACE_CLEARING => {
                        choose_face_clearing(input.tools, feat, cut_approach, max_d)
                    }
                    _ => (OperationKind::StockClearing, None),
                };
                // Without a chosen clearing tile the Planfräsen itself roughs the
                // overhang down to the plane (layers ≤ its stepdown, optional
                // finishing stepdowns) — no Stock-Räumen in front of it.
                if chosen_clearing.is_some() && overhang > op.depth.max(0.5) + 0.35 {
                    let clear_dec = evaluate_strategy(feat, clear_kind, cut_approach);
                    if clear_dec.allows_auto_create() {
                        let clear_tool = pick_tool(input.tools, clear_kind, feat, max_d);
                        let clear_picked =
                            clear_tool.and_then(|tid| input.tools.iter().find(|t| t.id == tid));
                        let mut clear = operations::defaults_for_kind(
                            OperationId(ids.next()),
                            feat.id,
                            clear_kind,
                        );
                        clear.feature_id = feat.id;
                        clear.tool_id = clear_tool;
                        clear.setup_id = Some(setup_id);
                        clear.approach = cut_approach;
                        // Bound XY to this planar feature — not the full stock silhouette.
                        clear.feature_bound_region = true;
                        clear.name = format!("{} — {}", clear_kind.label(), feat.name);
                        clear.strategy_notes = clear_dec.messages.clone();
                        if let Some(n) = &clear_choice_note {
                            clear.strategy_notes.insert(0, n.clone());
                        }
                        for m in &machine.messages {
                            if !clear.strategy_notes.iter().any(|x| x == m) {
                                clear.strategy_notes.push(m.clone());
                            }
                        }
                        if matches!(machine.verdict, StrategyVerdict::Limited) {
                            use crate::cam::feasibility::FeasibilityStatus;
                            clear.feasibility = FeasibilityStatus::Limited;
                        }
                        match clear_picked {
                            Some(tool) => apply_tool_defaults(&mut clear, tool),
                            None => clear.strategy_notes.push(no_face_tool(max_d)),
                        }
                        clear.sequence = seq;
                        seq += 1;
                        if let Some(s) = input.setups.iter_mut().find(|s| s.id == setup_id) {
                            s.operation_ids.push(clear.id);
                        }
                        // Adaptive clearing finishes in its own last passes:
                        // with islands floor and walls (allowance ≥ the
                        // minimum), without straight to size — no Planfräsen.
                        if clear_kind == OperationKind::AdaptiveClearing {
                            let islands = crate::cam::validation::face_clearing_has_islands(
                                feat,
                                cut_approach,
                                input.features,
                            );
                            clear.floor_allowance = 0.0;
                            clear.finish = if islands {
                                crate::cam::operations::FinishPasses::island_default()
                            } else {
                                Default::default()
                            };
                            clear.strategy_notes.push(if islands {
                                t!(
                                    "planning.islands_finish",
                                    mm = format!("{:.2}", crate::cam::operations::FinishPasses::ISLAND_MIN_MM)
                                )
                            } else {
                                t!("planning.no_islands").into()
                            });
                            operations.push(clear);
                            continue;
                        }
                        operations.push(clear);
                        continue;
                    }
                }
                if let Some(k) = chosen_clearing {
                    let min = op.depth.max(0.5) + 0.35;
                    let reason = if overhang > min {
                        let dec = evaluate_strategy(feat, k, cut_approach);
                        dec.messages.last().cloned().unwrap_or_else(|| t!("planning.strategy_check_negative").into())
                    } else {
                        t!(
                            "planning.too_little_stock",
                            op = k.label(),
                            have = format!("{:.2}", overhang.max(0.0)),
                            min = format!("{min:.2}")
                        )
                    };
                    findings.push(finding(reason, vec![t!("planning.alt.choose_facing").into()], true));
                    excluded += 1;
                    continue;
                }
            } else if let Some(k) = input.scope.map(|s| s.strategy).filter(|k| {
                matches!(k, OperationKind::AdaptiveClearing | OperationKind::StockClearing)
            }) {
                findings.push(finding(
                    t!("planning.no_stock", op = k.label()),
                    vec![t!("planning.alt.create_stock").into()],
                    true,
                ));
                excluded += 1;
                continue;
            }
        }

        // Zentrieren before the drilling: only where a drill really drills
        // (not where the hole is milled on a helix for want of a drill).
        let drill = op.tool_id.and_then(|t| input.tools.iter().find(|x| x.id == t)).filter(|t| t.kind == ToolKind::Drill);
        if input.center_drill && op.kind == OperationKind::Drilling && !op.helix_bore && drill.is_some() {
            let bore = crate::cam::center_drilling::bore_of(feat.dimensions.primary, &feat.hole_steps);
            match crate::cam::center_drilling::pick(input.tools, bore) {
                Some(c) => {
                    let mut r = operations::defaults_for_feature_as(
                        OperationId(ids.next()),
                        feat,
                        OperationKind::CenterDrilling,
                        Some(c.id),
                        Some(setup_id),
                    );
                    r.approach = cut_approach;
                    apply_tool_defaults(&mut r, c);
                    r.stepdown = 0.0;
                    r.stepover = 0.0;
                    r.name = t!("planning.op_name", op = OperationKind::CenterDrilling.label(), feature = feat.name);
                    r.sequence = seq;
                    seq += 1;
                    if let Some(s) = input.setups.iter_mut().find(|s| s.id == setup_id) {
                        s.operation_ids.push(r.id);
                    }
                    operations.push(r);
                }
                None if !center_missing_said => {
                    center_missing_said = true;
                    findings.push(finding(t!("planning.no_center_drill").into(), vec![t!("planning.alt.add_center_drill").into()], false));
                }
                None => {}
            }
        }
        op.sequence = seq;
        seq += 1;
        if let Some(s) = input.setups.iter_mut().find(|s| s.id == setup_id) {
            s.operation_ids.push(op.id);
        }
        let ream_after = (op.kind == OperationKind::Drilling).then_some(ream).flatten();
        // Gewindebohren after the core hole: the STEP file names the
        // thread and a tap for it is in the table (otherwise the thread is
        // milled on request, as before).
        let tap_after = (op.kind == OperationKind::Drilling && !op.helix_bore && input.scope.is_none())
            .then(|| {
                feat.step_thread.as_ref().filter(|t| t.internal)?;
                let spec = tap_thread_of(feat)?;
                Some((spec, tap_for(input.tools, feat, &spec)?))
            })
            .flatten();
        // Bohrungsgrund planen: a blind hole with a flat floor, drilled with
        // a drill (its point stays at the bottom) → helix boring with a flat
        // end mill from where the bore has its full Ø (after the drilling).
        let mut floor_after: Option<&CuttingToolSpec> = None;
        if op.kind == OperationKind::Drilling && !op.helix_bore && feat.flat_floor && feat.hole_kind == crate::cam::feature::HoleKind::Blind {
            if let Some(drill) = op.tool_id.and_then(|t| input.tools.iter().find(|x| x.id == t)).filter(|t| t.kind.is_drill()) {
                floor_after = pick_bore_floor_tool(input.tools, feat, drill.diameter);
                if floor_after.is_none() {
                    op.strategy_notes.push(t!("planning.bore_floor_no_tool", hole = format!("{:.2}", feat.dimensions.primary)).into());
                }
            }
        }
        let drill_notes = op.strategy_notes.clone();
        operations.push(op);
        if let Some(mill) = floor_after {
            let mut r = operations::defaults_for_feature_as(
                OperationId(ids.next()),
                feat,
                OperationKind::Drilling,
                Some(mill.id),
                Some(setup_id),
            );
            r.approach = cut_approach;
            r.helix_bore = true;
            r.bore_floor = true;
            apply_tool_defaults(&mut r, mill);
            r.name = t!("planning.bore_floor_name", feature = feat.name).into();
            r.strategy_notes.push(t!("planning.bore_floor_note", tool = mill.name, d = format!("{:.1}", mill.diameter)).into());
            r.sequence = seq;
            seq += 1;
            if let Some(s) = input.setups.iter_mut().find(|s| s.id == setup_id) {
                s.operation_ids.push(r.id);
            }
            operations.push(r);
        }
        if let Some((spec, tap)) = tap_after {
            let mut r = operations::defaults_for_feature_as(
                OperationId(ids.next()),
                feat,
                OperationKind::Tapping,
                Some(tap.id),
                Some(setup_id),
            );
            r.approach = cut_approach;
            r.thread = spec;
            r.strategy_notes = drill_notes.iter().filter(|n| decision.messages.contains(n)).cloned().collect();
            tap_defaults(&mut r, tap);
            r.name = t!("planning.op_name", op = OperationKind::Tapping.label(), feature = feat.name);
            r.sequence = seq;
            seq += 1;
            if let Some(s) = input.setups.iter_mut().find(|s| s.id == setup_id) {
                s.operation_ids.push(r.id);
            }
            operations.push(r);
        }
        // Reiben after the undersized drilling, same setup and approach.
        if let Some((_, reamer)) = ream_after {
            let mut r = operations::defaults_for_feature_as(
                OperationId(ids.next()),
                feat,
                OperationKind::Reaming,
                Some(reamer.id),
                Some(setup_id),
            );
            r.approach = cut_approach;
            r.strategy_notes = drill_notes.iter().filter(|n| decision.messages.contains(n)).cloned().collect();
            apply_tool_defaults(&mut r, reamer);
            r.stepdown = 0.0;
            r.stepover = 0.0;
            r.name = t!("planning.op_name", op = OperationKind::Reaming.label(), feature = feat.name);
            r.sequence = seq;
            seq += 1;
            if let Some(s) = input.setups.iter_mut().find(|s| s.id == setup_id) {
                s.operation_ids.push(r.id);
            }
            operations.push(r);
        }
    }

    // M49 — second pass: weigh every pocket again knowing all tools the rest of
    // the plan uses (the first pass sees only features planned before it).
    reweigh_pocket_tools(&mut operations, input.features, input.tools, brep_map, input.stock, &outside);
    // Ecken nacharbeiten (a strategy chosen on the ribbon stays just that).
    if input.scope.is_none() {
        super::auto_corners::add_corners(&mut operations, input.features, input.tools, input.stock, input.setups, ids);
    }
    pocket_flute_findings(&mut operations, input.features, input.tools, input.stock, &mut findings);

    let assigned = operations.iter().filter(|o| o.tool_id.is_some()).count();
    let summary = t!(
        "planning.summary",
        ops = operations.len(),
        excluded = excluded,
        assigned = assigned,
        setups = created_setup_ids.len(),
        features = input.features.iter().filter(|f| f.enabled).count(),
        tools = input.tools.len(),
    );
    AutoPlanResult {
        operations,
        summary,
        excluded,
        findings,
    }
}

/// M70 — largest milling cutter for helix boring a hole: smaller than the
/// hole, helix ring (hole radius − R) outside the cutter's dead centre unless
/// it cuts over centre, usable length ≥ hole depth.
pub(crate) fn pick_helix_bore_tool<'a>(
    tools: &'a [CuttingToolSpec],
    feat: &CamFeature,
) -> Option<&'a CuttingToolSpec> {
    let d = feat.dimensions.primary;
    let depth = feat.dimensions.depth;
    if d <= 0.0 {
        return None;
    }
    tools
        .iter()
        .filter(|t| matches!(t.kind, ToolKind::EndMill | ToolKind::BullNose))
        .filter(|t| depth <= 0.0 || t.reach_depth() + 1e-6 >= depth)
        .filter(|t| {
            let r = 0.5 * t.diameter;
            let ring = 0.5 * d - r;
            let min_ring = if t.may_enter_axially() {
                0.05
            } else {
                crate::cam::toolpath_gen::HELIX_BORE_MIN_RING_SHARE * r
            }
            // M81: the tool's minimum helix Ø (Dh ≥ min ratio · Dc).
            .max(crate::cam::entry_calc::min_helix_path_r(t));
            t.diameter > 0.5 && ring >= min_ring
        })
        // One for the work material first; same Ø: the lowest T number.
        .max_by(|a, b| by_work(a, b).then(a.diameter.total_cmp(&b.diameter)).then(b.id.0.cmp(&a.id.0)))
}

/// Bohrungsgrund planen: the largest flat end mill (no corner radius) that
/// helix-bores the hole (see [`pick_helix_bore_tool`]) and goes down the
/// middle of the drilled bore (Ø ≤ drill Ø − 0.1 mm).
pub(crate) fn pick_bore_floor_tool<'a>(
    tools: &'a [CuttingToolSpec],
    feat: &CamFeature,
    drill_d: f64,
) -> Option<&'a CuttingToolSpec> {
    let fits: Vec<CuttingToolSpec> = tools
        .iter()
        .filter(|t| t.kind == ToolKind::EndMill && t.corner_radius <= 1e-6 && t.diameter <= drill_d - 0.1)
        .cloned()
        .collect();
    let id = pick_helix_bore_tool(&fits, feat)?.id;
    tools.iter().find(|t| t.id == id)
}

/// M65 — the auto plan tries trochoidal clearing (Adaptives Räumen) before
/// Stock-Räumen over planar faces. Off since M68 (user decision 2026-11-24):
/// the engagement-controlled core still leaves rest at region edges / notches,
/// so the plan comparison kept Stock-Räumen anyway at 3–4× the generation
/// time. Adaptive stays available via the „Adaptiv“ tile.
pub const PREFER_TROCHOID_FACE_CLEARING: bool = false;

/// M65 — is `note` the first note of a clearing the auto plan made
/// trochoidal (in any language)? Path generation falls back to Stock-Räumen
/// when that path is refused.
pub fn is_trochoid_chosen_note(note: &str) -> bool {
    crate::i18n::starts_with_key(note, "planning.trochoid_chosen")
}

/// M65 — clearing above a planar face: trochoidal (Adaptives Räumen) when the
/// strategy check allows it and a tool is available, else Stock-Räumen.
/// Returns the kind and the note explaining the choice.
pub(crate) fn choose_face_clearing(
    tools: &[CuttingToolSpec],
    feat: &CamFeature,
    cut_approach: DVec3,
    max_d: Option<f64>,
) -> (OperationKind, Option<String>) {
    let dec = evaluate_strategy(feat, OperationKind::AdaptiveClearing, cut_approach);
    let reason = if !dec.allows_auto_create() {
        Some(
            dec.messages
                .last()
                .cloned()
                .unwrap_or_else(|| t!("planning.strategy_check_negative").into()),
        )
    } else if pick_tool(tools, OperationKind::AdaptiveClearing, feat, max_d).is_none() {
        Some(t!("planning.no_fitting_tool").into())
    } else {
        None
    };
    match reason {
        None => (
            OperationKind::AdaptiveClearing,
            Some(t!("planning.trochoid_chosen").to_string()),
        ),
        Some(r) => (
            OperationKind::StockClearing,
            Some(t!("planning.trochoid_rejected", why = r)),
        ),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A slot is cut from its open side in every pose; in an upright side
    /// the sign of n.z is rounding noise (the slot of feature_gallery turned
    /// by 90° got A=+90° instead of −90° now and then, 2026-12-24).
    #[test]
    fn a_slot_is_cut_from_its_open_side() {
        for turn in [0.0, 90.0 - 1e-13, 90.0, 90.0 + 1e-13, 180.0, 270.0 - 1e-13, 270.0 + 1e-13] {
            let q = glam::DQuat::from_rotation_x(f64::to_radians(turn));
            let floor = [(-15.0, -5.0), (15.0, -5.0), (15.0, 5.0), (-15.0, 5.0), (-15.0, -5.0)];
            let pts = [DVec3::new(-20.0, -5.0, 0.0), DVec3::new(20.0, 5.0, 6.0)].map(|p| q * p);
            let mut f = CamFeature::slot(
                FeatureId(1),
                "Nut",
                crate::scene::object_id::BodyId(1),
                Vec::new(),
                DVec3::ZERO,
                DVec3::X,
                40.0,
                10.0,
                6.0,
                Some(crate::geometry::bounding_box::Aabb { min: pts[0].min(pts[1]), max: pts[0].max(pts[1]) }),
                1.0,
            );
            for back in [false, true] {
                f.boundary_polyline = floor.iter().map(|&(x, y)| q * DVec3::new(x, y, 0.0)).collect();
                if back {
                    f.boundary_polyline.reverse();
                }
                let a = slot_cut_approach(&f);
                assert!(a.dot(q * DVec3::Z) > 0.999, "{turn}°: {a:?}");
            }
        }
    }

    use crate::cam::tool::CuttingToolSpec;
    use crate::cam::tool_library::{Material, ToolLibrary};
    use crate::scene::object_id::{BodyId, FaceId, FeatureId, ToolId};

    /// Nutfräsen takes the next smaller cutter (it widens the slot to its
    /// walls), one as wide as the slot only when there is no other; a round
    /// bottom keeps its ball.
    #[test]
    fn a_slot_takes_the_next_smaller_cutter() {
        let slot = CamFeature::slot(FeatureId(3), "Nut", BodyId(1), Vec::new(), DVec3::new(0.0, 0.0, 10.0), DVec3::X, 53.0, 8.0, 6.0, None, 1.0);
        let em = |id: u64, d: f64| CuttingToolSpec::end_mill(ToolId(id), format!("EM{d}"), d);
        let tools = vec![em(1, 8.0), em(2, 6.0), em(3, 4.0), em(4, 10.0)];
        assert_eq!(pick_tool(&tools, OperationKind::SlotMilling, &slot, None), Some(ToolId(2)));
        assert_eq!(pick_tool(&tools[..1], OperationKind::SlotMilling, &slot, None), Some(ToolId(1)));
        let mut round = slot.clone();
        round.round_bottom_radius = Some(4.0);
        let ball = |id: u64, d: f64| CuttingToolSpec { kind: ToolKind::BallMill, ..em(id, d) };
        let balls = vec![ball(5, 8.0), ball(6, 6.0)];
        assert_eq!(pick_tool(&balls, OperationKind::SlotMilling, &round, None), Some(ToolId(5)));
    }

    /// 2027-01-01: a cutter for the work material before a larger one for
    /// all, that before one for another material; the next group only where
    /// none of the one before does it.
    #[test]
    fn a_cutter_for_the_work_material_comes_first() {
        let tool = |id: u64, d: f64, flute: f64, work_fit: WorkFit| CuttingToolSpec {
            flute_length: flute,
            overall_length: 90.0,
            work_fit,
            ..CuttingToolSpec::end_mill(ToolId(id), format!("EM{d}"), d)
        };
        let tools = [tool(1, 12.0, 30.0, WorkFit::Other), tool(2, 10.0, 30.0, WorkFit::General), tool(3, 6.0, 15.0, WorkFit::Meant), tool(4, 4.0, 12.0, WorkFit::Meant)];
        let pocket = |w: f64, h: f64, depth: f64| {
            let mut f = pocket_with(&[(0.0, 0.0), (w, 0.0), (w, h), (0.0, h), (0.0, 0.0)]);
            (f.dimensions.primary, f.dimensions.secondary, f.dimensions.depth) = (w, h, depth);
            f
        };
        let plan = |tools: &[CuttingToolSpec], f: &CamFeature| {
            let p = pocket_tool_plan(tools, f, DVec3::Z, &[f.clone()], None, &[], None, &no_outside_entry).unwrap();
            (p.rough.tool_id.0, p.finish.tool_id.0)
        };
        let wide = pocket(60.0, 40.0, 6.0);
        assert_eq!(plan(&tools, &wide), (3, 3));
        // Too deep for those made for it.
        let deep = pocket(60.0, 40.0, 20.0);
        assert_eq!(plan(&tools, &deep), (2, 2));
        // None for it, none for all.
        assert_eq!(plan(&tools[..2], &wide), (2, 2));
        assert_eq!(plan(&tools[..1], &wide), (1, 1));
        // Contour and slot.
        let pick = |tools: &[CuttingToolSpec], k, f: &CamFeature| pick_tool(tools, k, f, None).map(|t| t.0);
        assert_eq!(pick(&tools, OperationKind::ContourMilling, &pocket(60.0, 40.0, 6.0)), Some(3));
        let slot = CamFeature::slot(FeatureId(3), "Nut", BodyId(1), Vec::new(), DVec3::new(0.0, 0.0, 10.0), DVec3::X, 53.0, 12.0, 6.0, None, 1.0);
        assert_eq!(pick(&tools, OperationKind::SlotMilling, &slot), Some(3));
        // A ball made for it is no reason to leave a flat one.
        let ball = CuttingToolSpec { kind: ToolKind::BallMill, ..tool(5, 6.0, 15.0, WorkFit::Meant) };
        assert_eq!(pick(&[tools[1].clone(), ball], OperationKind::ContourMilling, &wide), Some(2));
        // A hole keeps the drill of its size.
        let mut hole = pocket(6.0, 6.0, 10.0);
        hole.kind = FeatureKind::Hole;
        let drill = CuttingToolSpec::drill(ToolId(9), "Drill 6", 6.0);
        assert_eq!(pick(&[tools[2].clone(), drill], OperationKind::Drilling, &hole), Some(9));
    }

    /// A slanted slot is as narrow as it is across, not as its box: the
    /// cutter for its inside fits that width.
    #[test]
    fn an_opening_is_as_wide_as_its_outline_across() {
        let (c, s) = (40f64.to_radians().cos(), 40f64.to_radians().sin());
        let rot = |x: f64, y: f64| DVec3::new(x * c - y * s, x * s + y * c, 20.0);
        let mut f = CamFeature::contour(FeatureId(7), "slot", crate::scene::object_id::BodyId(1), Vec::new(), DVec3::new(0.0, 0.0, 20.0), DVec3::Z, 13.0, true, None, 1.0);
        f.inner_contour = true;
        f.boundary_polyline = vec![rot(-6.5, -0.85), rot(6.5, -0.85), rot(6.5, 0.85), rot(-6.5, 0.85)];
        f.dimensions.primary = 10.5;
        f.dimensions.secondary = 9.0;
        let w = inner_contour_width(&f);
        assert!((w - 1.7).abs() < 0.01, "width {w}");
        assert!(inner_contour_max_tool_d(&f) < 0.3);
        assert_eq!(inner_corner_count(&f.boundary_polyline, DVec3::Z), 4);
    }

    fn pocket_with(outline: &[(f64, f64)]) -> CamFeature {
        let mut f = CamFeature::pocket(
            FeatureId(42),
            "L",
            BodyId(1),
            FaceId(1),
            DVec3::ZERO,
            DVec3::Z,
            25.0,
            25.0,
            3.0,
            None,
            0.9,
        );
        f.boundary_polyline = outline.iter().map(|&(x, y)| DVec3::new(x, y, 22.0)).collect();
        f
    }

    /// M45: a 10 mm dead-end leg is unreachable for Ø12 / Ø10 (+0.3 wall),
    /// reachable for Ø8; a plain square loses only its corners (not counted).
    #[test]
    fn m45_pocket_area_unreachable_detects_narrow_leg() {
        let l = [
            (180.0, 95.0),
            (180.0, 120.0),
            (195.1, 120.0),
            (195.1, 105.0),
            (205.0, 105.0),
            (205.0, 95.0),
            (180.0, 95.0),
        ];
        let rev: Vec<_> = l.iter().rev().copied().collect();
        for poly in [l.to_vec(), rev] {
            let f = pocket_with(&poly);
            assert!(pocket_area_unreachable(&f, 6.3), "Ø12");
            assert!(pocket_area_unreachable(&f, 5.3), "Ø10");
            assert!(!pocket_area_unreachable(&f, 4.3), "Ø8");
        }
        let sq = pocket_with(&[(0.0, 0.0), (25.0, 0.0), (25.0, 25.0), (0.0, 25.0), (0.0, 0.0)]);
        assert!(!pocket_area_unreachable(&sq, 6.3));
    }

    /// M49: rough with the fast large tool reaching ≥ 90 %, finish with the
    /// tool that reaches the narrow dead-end leg; plain pocket → one tool.
    #[test]
    fn m49_pocket_tool_plan_rough_large_finish_small() {
        let mut notch = pocket_with(&[
            (0.0, 0.0),
            (60.0, 0.0),
            (60.0, 40.0),
            (40.0, 40.0),
            (40.0, 48.0),
            (30.0, 48.0),
            (30.0, 40.0),
            (0.0, 40.0),
            (0.0, 0.0),
        ]);
        notch.dimensions.primary = 60.0;
        notch.dimensions.secondary = 48.0;
        notch.dimensions.depth = 6.0;
        let tool = |id: u64, d: f64, feed: f64| {
            let mut t = CuttingToolSpec::end_mill(ToolId(id), format!("EM{d}"), d);
            t.flute_length = 30.0;
            t.overall_length = 80.0;
            t.default_feed = feed;
            t.stepover = Some(d * 0.4);
            t.stepdown = Some(1.0);
            t
        };
        let tools = [tool(1, 12.0, 2000.0), tool(2, 8.0, 1500.0)];
        let all = [notch.clone()];
        let plan = pocket_tool_plan(&tools, &notch, DVec3::Z, &all, None, &[], None, &no_outside_entry).unwrap();
        assert_eq!(plan.rough.tool_id, ToolId(1), "{}", plan.rough.note);
        assert_eq!(plan.finish.tool_id, ToolId(2), "{}", plan.finish.note);
        let sq = pocket_with(&[(0.0, 0.0), (60.0, 0.0), (60.0, 40.0), (0.0, 40.0), (0.0, 0.0)]);
        let plan = pocket_tool_plan(&tools, &sq, DVec3::Z, &[sq.clone()], None, &[], None, &no_outside_entry).unwrap();
        assert_eq!(plan.rough.tool_id, plan.finish.tool_id);
    }

    /// Accepted 2026-12-05: a closed Ø14 pocket holds no 130 % helix for Ø10
    /// (allowance 0.5 → 129 %): Ø8 roughs, with the reason; a data sheet
    /// minimum of 120 % keeps Ø10; a long 14 × 40 pocket keeps Ø10.
    #[test]
    fn pocket_tool_needs_room_for_the_entry_helix() {
        let circle = |r: f64, n: usize| -> Vec<(f64, f64)> {
            (0..=n).map(|k| {
                let a = std::f64::consts::TAU * k as f64 / n as f64;
                (r * a.cos(), r * a.sin())
            }).collect()
        };
        let mut f = pocket_with(&circle(7.0, 28));
        f.dimensions.primary = 14.0;
        f.dimensions.secondary = 14.0;
        let tool = |id: u64, d: f64| {
            let mut t = CuttingToolSpec::end_mill(ToolId(id), format!("EM{d}"), d);
            t.flute_length = 20.0;
            t.overall_length = 60.0;
            t.default_feed = 1500.0;
            t.stepover = Some(d * 0.4);
            t.stepdown = Some(1.0);
            t
        };
        let tools = [tool(1, 10.0), tool(2, 8.0)];
        let plan = pocket_tool_plan(&tools, &f, DVec3::Z, &[f.clone()], None, &[], None, &no_outside_entry).unwrap();
        assert_eq!(plan.rough.tool_id, ToolId(2), "{}", plan.note);
        assert!(plan.note.contains("Ø10.0 verworfen — Helix-Einfahrt passt nicht (Dh 12.9 mm = 129 % < 130 %"), "{}", plan.note);
        let mut sheet = tools.clone();
        sheet[0].entry_limits.helix_min_pct = Some(120.0);
        let plan = pocket_tool_plan(&sheet, &f, DVec3::Z, &[f.clone()], None, &[], None, &no_outside_entry).unwrap();
        assert_eq!(plan.rough.tool_id, ToolId(1), "{}", plan.note);
        // Only Ø10: the plan stays and says so.
        let plan = pocket_tool_plan(&tools[..1], &f, DVec3::Z, &[f.clone()], None, &[], None, &no_outside_entry).unwrap();
        assert_eq!(plan.rough.tool_id, ToolId(1));
        assert!(plan.note.contains("kein Werkzeug mit passender Helix-Einfahrt"), "{}", plan.note);
        let mut long = pocket_with(&[(0.0, 0.0), (40.0, 0.0), (40.0, 14.0), (0.0, 14.0), (0.0, 0.0)]);
        long.dimensions.primary = 40.0;
        long.dimensions.secondary = 14.0;
        let plan = pocket_tool_plan(&tools, &long, DVec3::Z, &[long.clone()], None, &[], None, &no_outside_entry).unwrap();
        assert!(!plan.note.contains("verworfen"), "{}", plan.note);
        // Entry from outside certain (2026-12-05): the helix room of Ø10
        // does not count any more.
        let outside = |_: &CamFeature, t: &CuttingToolSpec| t.diameter > 9.0;
        let plan = pocket_tool_plan(&tools, &f, DVec3::Z, &[f.clone()], None, &[], None, &outside).unwrap();
        assert_eq!(plan.rough.tool_id, ToolId(1), "{}", plan.note);
        assert!(!plan.note.contains("verworfen"), "{}", plan.note);
    }

    /// Auto-Plan's „entry from outside certain“ (2026-12-05): a 40 × 14
    /// pocket open to −Y (part edge y = 0, air beyond): with 2 mm stock
    /// allowance Ø10 stands beside the stock at 2 + 5 + 10 mm ≤ the corridor;
    /// with 40 mm stock beyond the edge the corridor (≤ r + c + 30) ends
    /// before; a closed pocket never.
    #[test]
    fn outside_entry_beside_stock_needs_the_stock_edge_within_the_corridor() {
        use crate::cam::pocket_open_sides::outside_entry_beside_stock;
        use crate::geometry::bounding_box::Aabb;
        let mut f = pocket_with(&[(0.0, 0.0), (40.0, 0.0), (40.0, 14.0), (0.0, 14.0), (0.0, 0.0)]);
        f.dimensions.depth = 5.0;
        let inside = |p: &DVec3| p.x > 0.0 && p.x < 40.0 && p.y > 0.0 && p.y < 14.0;
        let mut open = |pts: &[DVec3]| -> Vec<bool> { pts.iter().map(|p| p.y < 0.0 || inside(p)).collect() };
        let stock = |ymin: f64| Aabb { min: DVec3::new(-2.0, ymin, 0.0), max: DVec3::new(60.0, 30.0, 29.0) };
        assert!(outside_entry_beside_stock(&f, 10.0, 10.0, &stock(-2.0), &mut open));
        assert!(!outside_entry_beside_stock(&f, 10.0, 10.0, &stock(-40.0), &mut open));
        let mut closed = |pts: &[DVec3]| -> Vec<bool> { pts.iter().map(|p| inside(p)).collect() };
        assert!(!outside_entry_beside_stock(&f, 10.0, 10.0, &stock(-2.0), &mut closed));
        // Too far inside the stock for any corridor: the kernel is not asked.
        let mut unasked = |_: &[DVec3]| -> Vec<bool> { panic!("asked") };
        assert!(!outside_entry_beside_stock(&f, 10.0, 10.0, &Aabb { min: DVec3::splat(-500.0), max: DVec3::splat(500.0) }, &mut unasked));
    }

    /// M45: a pocket deeper than l2 is planned with a relieved tool whose l3
    /// reaches the floor; without relief the tool is not chosen.
    #[test]
    fn m45_tool_choice_uses_l3() {
        let mut deep = pocket_with(&[(0.0, 0.0), (40.0, 0.0), (40.0, 30.0), (0.0, 30.0), (0.0, 0.0)]);
        deep.dimensions.primary = 40.0;
        deep.dimensions.secondary = 30.0;
        deep.dimensions.depth = 25.0;
        let tool = |id: u64, l3: f64, neck: Option<f64>| {
            let mut t = CuttingToolSpec::end_mill(ToolId(id), "N", 10.0);
            t.flute_length = 11.0;
            t.overall_length = 100.0;
            t.reach_length = l3;
            t.neck_diameter = neck;
            t
        };
        // Clamped right above the flutes / the neck: the holder limits the reach.
        let held = |mut t: CuttingToolSpec| {
            t.mount = Some(crate::cam::tool::ToolMount {
                holder: "H".into(),
                stickout: t.usable_depth() + 1.0,
                shank_diameter: 10.0,
                segments: vec![crate::cam::tool::HolderSegment { height: 40.0, lower_diameter: 20.0, upper_diameter: 20.0 }],
            });
            t
        };
        let short = held(tool(1, 0.0, None));
        let reach = held(tool(2, 30.0, Some(9.5)));
        let all = [deep.clone()];
        let pick = pick_pocket_tool_by_clearance(&[short.clone(), reach], &deep, DVec3::Z, &all, None, None)
            .expect("a tool reaching 25 mm");
        assert_eq!(pick.tool_id, ToolId(2));
        assert!(pick_pocket_tool_by_clearance(&[short], &deep, DVec3::Z, &all, None, None).is_none());
        // Without a holder there is no length limit.
        assert!(pick_pocket_tool_by_clearance(&[tool(1, 0.0, None)], &deep, DVec3::Z, &all, None, None).is_some());
    }

    #[test]
    fn auto_plan_picks_from_library_catalog() {
        let lib = ToolLibrary::default();
        let tools = lib.to_session_tools(Material::Aluminum);
        assert!(tools.len() >= 5);

        let features = vec![
            CamFeature::pocket(
                FeatureId(1),
                "Tasche",
                BodyId(1),
                FaceId(1),
                DVec3::ZERO,
                DVec3::Z,
                40.0,
                25.0,
                8.0,
                None,
                0.9,
            ),
            CamFeature::hole(
                FeatureId(2),
                "Bohrung",
                BodyId(1),
                FaceId(2),
                DVec3::X * 10.0,
                DVec3::Z,
                8.0,
                12.0,
                None,
                crate::cam::feature::HoleKind::Through,
                0.9,
            ),
        ];
        let mut setups = Vec::new();
        let mut ids = IdGenerator::new();
        let result = plan_automatic(
            AutoPlanInput {
                reliefs: None,
                body_brep: None,
                kinematics: &crate::cam::machine_kinematics::MachineKinematics::default(),
                features: &features,
                tools: &tools,
                setups: &mut setups,
                origin_hint: DVec3::ZERO,
                stock: None,
                scope: None,
                progress: None,
                center_drill: false,
                reachable_only: false,
            },
            &mut ids,
        );
        assert!(!result.operations.is_empty());
        for op in &result.operations {
            let tid = op.tool_id.expect("library tool assigned");
            assert!(
                tools.iter().any(|t| t.id == tid),
                "op {} tool {:?} not in library",
                op.name,
                tid
            );
        }
        let drill = result
            .operations
            .iter()
            .find(|o| o.kind == OperationKind::Drilling)
            .expect("drill op");
        let drill_tool = tools
            .iter()
            .find(|t| t.id == drill.tool_id.unwrap())
            .unwrap();
        assert_eq!(drill_tool.kind, ToolKind::Drill);
        assert!((drill_tool.diameter - 8.0).abs() < 1e-6);
    }

    /// 2026-12-22: Zentrieren before drilling — every hole drilled with a
    /// drill gets a centre drilling (the library's centre drill), none where
    /// the hole is milled for want of a drill; in the automatic order all
    /// centre drillings come in a row before the drillings.
    #[test]
    fn center_drilling_before_every_drilled_hole_all_in_a_row() {
        let lib = ToolLibrary::default();
        let tools = lib.to_session_tools(Material::Aluminum);
        let hole = |id: u64, d: f64| {
            CamFeature::hole(
                FeatureId(id),
                "Bohrung",
                BodyId(1),
                FaceId(id),
                DVec3::new(30.0 * id as f64, 0.0, 0.0),
                DVec3::Z,
                d,
                12.0,
                None,
                crate::cam::feature::HoleKind::Through,
                0.9,
            )
        };
        let features = vec![hole(1, 8.0), hole(2, 8.0), hole(3, 37.0)];
        let plan = |center: bool| {
            let mut setups = Vec::new();
            let mut ids = IdGenerator::new();
            plan_automatic(
                AutoPlanInput {
                    reliefs: None,
                    body_brep: None,
                    kinematics: &crate::cam::machine_kinematics::MachineKinematics::default(),
                    features: &features,
                    tools: &tools,
                    setups: &mut setups,
                    origin_hint: DVec3::ZERO,
                    stock: None,
                    scope: None,
                    progress: None,
                    center_drill: center,
                    reachable_only: false,
                },
                &mut ids,
            )
        };
        let off = plan(false);
        assert!(!off.operations.iter().any(|o| o.kind == OperationKind::CenterDrilling));
        let on = plan(true);
        let ops = &on.operations;
        let centers: Vec<_> = ops.iter().filter(|o| o.kind == OperationKind::CenterDrilling).collect();
        let fids: Vec<_> = centers.iter().map(|o| o.feature_id).collect();
        assert_eq!(fids, vec![FeatureId(1), FeatureId(2)], "only the drilled holes: {:?}", ops.iter().map(|o| (&o.name, o.kind)).collect::<Vec<_>>());
        for c in &centers {
            let t = tools.iter().find(|t| Some(t.id) == c.tool_id).expect("centre drill");
            assert_eq!(t.kind, ToolKind::CenterDrill);
            assert_eq!(c.depth, 0.0, "the spot depth from the cone, not the hole depth");
        }
        let order = crate::cam::planning::dependency_graph::order_operations(ops);
        let kind = |id| ops.iter().find(|o| o.id == id).unwrap().kind;
        let pos = |k| order.iter().position(|id| kind(*id) == k).unwrap();
        let last_center = order.iter().rposition(|id| kind(*id) == OperationKind::CenterDrilling).unwrap();
        assert!(last_center < pos(OperationKind::Drilling), "all centre drillings before the first drilling");
        assert_eq!(last_center - pos(OperationKind::CenterDrilling), 1, "in a row");
    }

    /// A through hole whose CAD cylinder axis points down (sign is arbitrary)
    /// is drilled from the spindle side, not refused as "Umspannen".
    #[test]
    fn through_hole_axis_down_is_drilled_from_above() {
        let lib = ToolLibrary::default();
        let tools = lib.to_session_tools(Material::Aluminum);
        let mk = |id: u64, kind| {
            CamFeature::hole(
                FeatureId(id),
                "Bohrung",
                BodyId(1),
                FaceId(id),
                DVec3::new(10.0 * id as f64, 0.0, 10.0),
                -DVec3::Z,
                8.0,
                20.0,
                None,
                kind,
                0.9,
            )
        };
        let features = vec![mk(1, crate::cam::feature::HoleKind::Through), mk(2, crate::cam::feature::HoleKind::Blind)];
        let mut setups = Vec::new();
        let mut ids = IdGenerator::new();
        let result = plan_automatic(
            AutoPlanInput {
                reliefs: None,
                body_brep: None,
                kinematics: &crate::cam::machine_kinematics::MachineKinematics::default(),
                features: &features,
                tools: &tools,
                setups: &mut setups,
                origin_hint: DVec3::ZERO,
                stock: None,
                scope: None,
                progress: None,
                center_drill: false,
                reachable_only: false,
            },
            &mut ids,
        );
        let drill = result
            .operations
            .iter()
            .find(|o| o.kind == OperationKind::Drilling && o.feature_id == FeatureId(1))
            .unwrap_or_else(|| panic!("{:?}", result.findings.iter().map(|f| &f.reason).collect::<Vec<_>>()));
        assert!(drill.approach.dot(DVec3::Z) > 0.999, "{:?}", drill.approach);
        // A blind hole opening down still needs the part turned over.
        assert!(!result.operations.iter().any(|o| o.feature_id == FeatureId(2)));
    }

    /// The spindle is world +Z (accepted 2026-12-03): a part whose hole
    /// features point down more often than up (chamfers on both sides, as
    /// fig8) still faces its top from above; the bottom stays a finding.
    #[test]
    fn spindle_is_world_z_not_the_feature_majority() {
        let tools = vec![CuttingToolSpec::face_mill(ToolId(1), "FM40", 40.0)];
        let top = CamFeature::planar_face(FeatureId(1), "Planfläche F21", BodyId(1), FaceId(1), DVec3::Z * 20.0, DVec3::Z, 5_000.0, None, 0.95);
        let bottom = CamFeature::planar_face(FeatureId(2), "Planfläche F26", BodyId(1), FaceId(2), DVec3::ZERO, -DVec3::Z, 5_000.0, None, 0.95);
        let mut features = vec![top, bottom];
        // 5 chamfer holes opening down, 4 opening up.
        for i in 0..9u64 {
            let up = i >= 5;
            features.push(CamFeature::hole(
                FeatureId(10 + i),
                "Senkung",
                BodyId(1),
                FaceId(10 + i),
                DVec3::new(10.0 * i as f64, 0.0, if up { 20.0 } else { 0.0 }),
                if up { DVec3::Z } else { -DVec3::Z },
                40.0,
                1.0,
                None,
                crate::cam::feature::HoleKind::Through,
                0.9,
            ));
        }
        let mut setups = Vec::new();
        let mut ids = IdGenerator::new();
        let scope = crate::cam::planning::PlanScope { features: vec![FeatureId(1), FeatureId(2)], strategy: OperationKind::FaceMilling };
        let result = plan_automatic(
            AutoPlanInput {
                reliefs: None,
                body_brep: None,
                kinematics: &crate::cam::machine_kinematics::MachineKinematics::default(),
                features: &features,
                tools: &tools,
                setups: &mut setups,
                origin_hint: DVec3::ZERO,
                stock: None,
                scope: Some(&scope),
                progress: None,
                center_drill: false,
                reachable_only: false,
            },
            &mut ids,
        );
        let ops: Vec<_> = result.operations.iter().filter(|o| o.kind == OperationKind::FaceMilling).collect();
        assert_eq!(ops.len(), 1, "{} {:?}", result.summary, result.findings.iter().map(|f| &f.reason).collect::<Vec<_>>());
        assert_eq!(ops[0].feature_id, FeatureId(1));
        assert!(!result.findings.iter().any(|f| f.feature_id == FeatureId(1)));
        let under = result.findings.iter().find(|f| f.feature_id == FeatureId(2)).expect("bottom is a finding");
        assert!(under.reason.starts_with("Unterseite"), "{}", under.reason);
    }

    /// A vertical wall on the outer contour's outline is cut by the contour:
    /// no „Seitenfläche“ finding; a wall on no outline keeps it.
    #[test]
    fn wall_on_contour_outline_is_no_finding() {
        use crate::geometry::bounding_box::Aabb;
        let tools = vec![CuttingToolSpec::end_mill(ToolId(1), "EM10", 10.0)];
        let mut outer = CamFeature::contour(FeatureId(1), "Außenkontur 100×50", BodyId(1), vec![FaceId(1)], DVec3::new(50.0, 25.0, 20.0), DVec3::Z, 300.0, true, None, 0.9);
        outer.boundary_polyline = vec![
            DVec3::new(0.0, 0.0, 20.0),
            DVec3::new(100.0, 0.0, 20.0),
            DVec3::new(100.0, 50.0, 20.0),
            DVec3::new(0.0, 50.0, 20.0),
        ];
        outer.dimensions.depth = 20.0;
        let wall = |id: u64, x: f64| {
            CamFeature::planar_face(
                FeatureId(id),
                format!("Planfläche F{id}"),
                BodyId(1),
                FaceId(id),
                DVec3::new(x, 25.0, 10.0),
                DVec3::X,
                1_000.0,
                Some(Aabb { min: DVec3::new(x, 0.0, 0.0), max: DVec3::new(x, 50.0, 20.0) }),
                0.95,
            )
        };
        let features = vec![outer, wall(2, 100.0), wall(3, 150.0)];
        let mut setups = Vec::new();
        let mut ids = IdGenerator::new();
        let result = plan_automatic(
            AutoPlanInput {
                reliefs: None,
                body_brep: None,
                kinematics: &crate::cam::machine_kinematics::MachineKinematics::default(),
                features: &features,
                tools: &tools,
                setups: &mut setups,
                origin_hint: DVec3::ZERO,
                stock: None,
                scope: None,
                progress: None,
                center_drill: false,
                reachable_only: false,
            },
            &mut ids,
        );
        let reasons: Vec<_> = result.findings.iter().map(|f| (f.feature_id, f.reason.clone())).collect();
        assert!(!result.findings.iter().any(|f| f.feature_id == FeatureId(2)), "{reasons:?}");
        let free = result.findings.iter().find(|f| f.feature_id == FeatureId(3)).unwrap_or_else(|| panic!("{reasons:?}"));
        assert!(free.reason.starts_with("Seitenfläche"), "{}", free.reason);
    }

    #[test]
    fn auto_plan_tilted_planar_facing_is_limited_not_skipped() {
        use crate::cam::feasibility::FeasibilityStatus;
        let tools = vec![CuttingToolSpec::face_mill(ToolId(1), "FM40", 40.0)];
        let flat = CamFeature::planar_face(
            FeatureId(1),
            "Planfläche F1",
            BodyId(1),
            FaceId(1),
            DVec3::ZERO,
            DVec3::Z,
            5_000.0,
            None,
            0.95,
        );
        let tilted_n = DVec3::new(0.0, 0.5, 0.866);
        let tilted = CamFeature::planar_face(
            FeatureId(2),
            "Schräg 30°",
            BodyId(1),
            FaceId(2),
            DVec3::Y,
            tilted_n,
            2_000.0,
            None,
            0.9,
        );
        let mut setups = Vec::new();
        let mut ids = IdGenerator::new();
        let result = plan_automatic(
            AutoPlanInput {
                reliefs: None,
                body_brep: None,
                kinematics: &crate::cam::machine_kinematics::MachineKinematics::default(),
                features: &[flat, tilted],
                tools: &tools,
                setups: &mut setups,
                origin_hint: DVec3::ZERO,
                stock: None,
                scope: None,
                progress: None,
                center_drill: false,
                reachable_only: false,
            },
            &mut ids,
        );
        // Phase 6: both faces get FaceMilling; tilted uses feature normal + Limited.
        let tilted_ops: Vec<_> = result
            .operations
            .iter()
            .filter(|o| o.feature_id == FeatureId(2))
            .collect();
        assert_eq!(tilted_ops.len(), 1, "summary={}", result.summary);
        let top = tilted_ops[0];
        assert_eq!(top.kind, OperationKind::FaceMilling);
        assert!((top.approach - tilted_n.normalize()).length() < 1e-6);
        assert_eq!(top.feasibility, FeasibilityStatus::Limited);
        assert!(
            top.strategy_notes
                .iter()
                .any(|m| m.contains("3-Achs") || m.contains("3+2")),
            "notes={:?}",
            top.strategy_notes
        );
        // Setup spindle remains primary (+Z), not an indexed face-normal setup.
        assert_eq!(setups.len(), 1);
        assert!(setups[0].tool_axis().dot(DVec3::Z) > 0.99);
    }
}

//! M36 — entry / engagement guard (binding rule, same rank as Phase 14.28).
//!
//! Two hard rules for every productive milling path:
//! 1. Never cut deeper than the operation's stepdown into existing material.
//! 2. Never enter material without an entry strategy: a (near) vertical feed
//!    that ends inside material is a forbidden plunge. Ramps / helices (feeds
//!    with lateral travel) and entries from outside the material are allowed.
//!    Exempt from rule 2 only: operation Bohren with a tool that may cut
//!    axially — a drill / centre drill, or a milling cutter marked as cutting
//!    over centre in the tool table (M57; unknown = not allowed).
//!
//! Material = the cumulative planning height field in the path's cut frame (stock
//! minus every path accepted before, plus this path's own progress). The field
//! has continuous height, so 0.4–0.6 mm stepdowns can be measured; the
//! RestVolume3D grid (≈2 mm cells) cannot resolve them. A violating path is
//! rejected with its location and depth — nothing is clamped or repaired here.

use crate::cam::heightfield::{HeightField, RemovalProfile};
use crate::cam::toolpath::{MotionType, MoveRole, Toolpath};
use glam::DVec3;

/// Height tolerance [mm] (numerical slack of the continuous field height).
pub const DEPTH_TOL_MM: f64 = 0.1;
/// Sampling pitch along feed moves [mm].
const SAMPLE_PITCH_MM: f64 = 0.5;
/// A descent into material is a plunge when it is steeper than this: depth below
/// the material that stood under the tool before the descending run began
/// divided by the run's lateral extent (distance from its start). Ramps (1:10) and helices of
/// sensible radius pass; vertical feeds and back-and-forth strokes on a tiny
/// length do not (≈ 14°).
pub const MAX_ENTRY_SLOPE: f64 = 0.25;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ViolationKind {
    PlungeIntoMaterial,
    OverStepdown,
    /// M81 — helical entry steeper than the tool's maximum ramping angle.
    HelixTooSteep,
    /// M81 — helical entry outside the tool's helix Ø range (Dh / Dc).
    HelixDiameter,
    /// Descent beside the stock with the tool edge closer to the stock than
    /// the safety distance (the blank is never exactly to size).
    OutsideTooClose,
}

/// M81 — a descending run is judged as a helix once it turned this far in
/// one sense (half a revolution): then its tool-centre path Ø is known.
const HELIX_MIN_TURN_RAD: f64 = std::f64::consts::PI;
/// Direction change [rad] above which a run is a reversal (back-and-forth
/// stroke), never a helix.
const HELIX_MAX_KINK_RAD: f64 = 2.0 * std::f64::consts::FRAC_PI_3;
/// Shortest step whose direction counts for the helix recognition [mm].
const HELIX_DIR_MIN_MM: f64 = 0.01;
/// Relative slack on the ramping angle (discretised helix, numerics).
const HELIX_SLOPE_SLACK: f64 = 1.05;

#[derive(Debug, Clone, PartialEq)]
pub struct EngagementViolation {
    pub kind: ViolationKind,
    pub at_world: DVec3,
    pub depth_mm: f64,
    pub limit_mm: f64,
}

impl EngagementViolation {
    pub fn message_de(&self) -> String {
        let p = self.at_world;
        let (x, y, z) = (format!("{:.1}", p.x), format!("{:.1}", p.y), format!("{:.1}", p.z));
        match self.kind {
            ViolationKind::PlungeIntoMaterial => {
                t!("engagement.plunge", depth = format!("{:.2}", self.depth_mm), x = x, y = y, z = z)
            }
            ViolationKind::OverStepdown => t!(
                "engagement.over_stepdown",
                depth = format!("{:.2}", self.depth_mm),
                limit = format!("{:.2}", self.limit_mm),
                x = x,
                y = y,
                z = z
            ),
            // depth_mm = actual angle [°], limit_mm = tool maximum [°].
            ViolationKind::HelixTooSteep => t!(
                "engagement.helix_steep",
                angle = format!("{:.2}", self.depth_mm),
                limit = format!("{:.2}", self.limit_mm),
                x = x,
                y = y,
                z = z
            ),
            // limit_mm = safety distance tool edge → stock.
            ViolationKind::OutsideTooClose => {
                t!("engagement.outside_close", limit = format!("{:.1}", self.limit_mm), x = x, y = y, z = z)
            }
            // depth_mm = actual Dh/Dc [%], limit_mm = limit [%].
            ViolationKind::HelixDiameter => t!(
                "engagement.helix_diameter",
                pct = format!("{:.0}", self.depth_mm),
                limit = format!("{:.0}", self.limit_mm),
                x = x,
                y = y,
                z = z
            ),
        }
    }
}

/// Widest strip of material at the cutter's rim judged as side milling, as a
/// share of its diameter: well inside the HEM range (ae 7–30 % of Dc with ap
/// up to 2 × Dc, see `cutting_data`).
pub const STRIP_AE_SHARE: f64 = 0.10;

/// Engagement guard parameters for one path.
#[derive(Debug, Clone, Copy)]
pub struct GuardParams {
    pub tool_radius: f64,
    pub stepdown: f64,
    pub profile: RemovalProfile,
    pub tool_axis_world: DVec3,
    /// Removal stamp step (same value the planner uses for this field).
    pub removal_step: f64,
    /// Axial entry allowed: operation Bohren with an axially cutting tool
    /// (M57), or V-Carving with a pointed tool (accepted 2026-12-19).
    pub allow_plunge: bool,
    /// M81 — tool's maximum ramping angle as tan α (data sheet / assumption).
    pub max_ramp_tan: f64,
    /// M81 — helix outer Ø range Dh/Dc of the tool (min, optional max).
    pub helix_min_ratio: f64,
    pub helix_max_ratio: Option<f64>,
    /// Safety distance tool edge → stock for a descent beside the stock [mm].
    pub outside_clearance: f64,
    /// Gewindefräsen: the thread ring (world point on the axis, radii
    /// [mm]) — material there is the thread the tool is meant to cut; the
    /// rest (the core hole above all) is judged as always.
    pub thread_ring: Option<ThreadRing>,
    /// Ball finishing of a relief (accepted 2026-12-15): material its rows
    /// ([`MoveRole::Cut`]) may go down through while they follow the surface
    /// [mm]; what stands higher is taken in layers before. Ramps and
    /// links stay entries. `None`: every descent is judged as an entry.
    pub row_depth: Option<f64>,
    /// Relief, 3D finishing (accepted 2026-12-15): a strip of material at the rim of the
    /// cutter no wider than [`STRIP_AE_SHARE`] of its diameter may stand this
    /// high [mm] instead of one stepdown (side milling with a small radial
    /// engagement). `None`: the stepdown holds for every material.
    pub strip_depth: Option<f64>,
}

/// The ring a thread mill cuts: between `r_in` and `r_out` about the
/// (vertical) axis through `center_world`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ThreadRing {
    pub center_world: DVec3,
    pub r_in: f64,
    pub r_out: f64,
}

impl GuardParams {
    /// M81 — entry limits of `tool` (data sheet values or the assumptions).
    pub fn with_tool_limits(mut self, tool: &crate::cam::tool::CuttingToolSpec) -> Self {
        let l = tool.entry_limits;
        self.max_ramp_tan = l.max_ramp_deg().0.to_radians().tan();
        self.helix_min_ratio = l.helix_min_ratio().0;
        self.helix_max_ratio = l.helix_max_pct.filter(|p| *p > 100.0).map(|p| p / 100.0);
        self
    }
}

/// Bottom of a cutter that is not flat: a chamfer mill's cone, or the
/// rounded bottom of a ball (corner = radius) or bull nose.
#[derive(Debug, Clone, Copy)]
enum Bottom {
    Cone(crate::cam::heightfield::ConeShape),
    Round { r: f64, corner: f64 },
}

impl Bottom {
    fn of(profile: RemovalProfile, r: f64) -> Option<Self> {
        match profile {
            RemovalProfile::BallNose => Some(Self::Round { r, corner: r }),
            RemovalProfile::Torus { .. } => {
                profile.torus_shape().map(|t| Self::Round { r, corner: t.corner_r.min(r) })
            }
            _ => profile.cone_shape().map(Self::Cone),
        }
    }

    /// Height of the bottom above the tip at radial distance `d`.
    fn height_at(&self, d: f64) -> f64 {
        match self {
            Self::Cone(c) => c.height_at(d),
            Self::Round { r, corner } => crate::cam::threed_finishing::top_map::profile_height(d, *r, *corner),
        }
    }
}

/// Highest material top under the tool footprint (field coords), or `None`
/// when no part of the footprint lies on the field (outside the stock).
///
/// Chamfer mill, ball and bull nose (`cone`): the material counts above the
/// cutter's bottom — each sample is lowered by the bottom's height at its
/// radius, so `top − tip` is the real axial engagement (rings dense enough
/// for the contact near the tip). Flat tools: the disk.
fn material_top(
    hf: &HeightField,
    x: f64,
    y: f64,
    r: f64,
    cone: Option<Bottom>,
    ring: Option<(f64, f64, f64, f64)>,
) -> Option<f64> {
    material_top_inside(hf, x, y, r, 0.0, cone, ring)
}

/// Highest strip at the rim of a 3D job's cutter ([`GuardParams::strip_depth`])
/// [mm]: 2 × Dc, at most its flute length.
pub(crate) fn strip_depth_mm(tool: &crate::cam::tool::CuttingToolSpec) -> f64 {
    let d = crate::cam::cutting_data::HEM_AP_MAX_D * tool.diameter;
    if tool.flute_length > 1e-6 { d.min(tool.flute_length) } else { d }
}

/// Height (field) of the tip of a cutter (`profile`, radius `r`) at which it
/// just touches the material at the field point (`x`, `y`) — as the guard
/// measures it.
pub(crate) fn touch_height(hf: &HeightField, x: f64, y: f64, r: f64, profile: RemovalProfile) -> Option<f64> {
    material_top(hf, x, y, r, Bottom::of(profile, r), None)
}

/// Material [mm] above the tip `f` (field) of a cutter (`profile`, radius
/// `r`), as the guard measures it: a strip at the rim up to `strip` high
/// counts as `limit` — half as wide as the guard's at most (between two
/// points of the path it must still pass there).
pub(crate) fn deep_material(hf: &HeightField, f: DVec3, r: f64, profile: RemovalProfile, limit: f64, strip: f64) -> f64 {
    let cone = Bottom::of(profile, r);
    let d = material_top(hf, f.x, f.y, r, cone, None).map_or(0.0, |t| t - f.z);
    if d > limit && d <= strip {
        // The guard's own width too: the footprint is sampled on rings, a
        // narrower rim moves them and may miss what the guard then sees (a
        // Ø6 ball in a rosette's middle, 2026-12-16).
        let inner = |rim: f64| material_top_inside(hf, f.x, f.y, r, rim, cone, None).map_or(0.0, |t| t - f.z);
        return inner(r * STRIP_AE_SHARE).max(inner(2.0 * r * STRIP_AE_SHARE)).max(limit);
    }
    d
}

/// [`material_top`] without the outer `rim` [mm] of the cutter.
fn material_top_inside(
    hf: &HeightField,
    x: f64,
    y: f64,
    r: f64,
    rim: f64,
    cone: Option<Bottom>,
    ring: Option<(f64, f64, f64, f64)>,
) -> Option<f64> {
    // Footprint rings shrunk by one cell diagonal: a finished wall that only
    // touches the tool rim must not count as cut material (grid quantisation).
    // A tool within one cell of its centre is judged by the centre alone (a
    // floor of 0.3 R let a cell reaching over a Ø6 bore wall count as
    // material under a Ø4 helix — every level after the first a "plunge").
    let (cx, cy) = hf.cell_size_xy();
    let shrink = (cx * cx + cy * cy).sqrt();
    let r_out = (r - shrink - rim).max(0.0);
    let mut top: Option<f64> = None;
    // The thread ring (field coords: centre, inner, outer radius): its
    // material is the thread being cut. No cell slack inwards — the core
    // hole is always judged (a coarse field must not exempt the centre);
    // one cell outwards (the major Ø lies inside a wall cell).
    let in_ring = |sx: f64, sy: f64| {
        ring.is_some_and(|(cx, cy, lo, hi)| {
            let d = (sx - cx).hypot(sy - cy);
            d >= lo - 0.05 && d <= hi + shrink
        })
    };
    let mut take = |z: Option<f64>| {
        if let Some(z) = z {
            top = Some(top.map_or(z, |t: f64| t.max(z)));
        }
    };
    if let Some(c) = cone {
        // Rings every half cell (at least 8), each sample less the cone height
        // one cell diagonal further out: a cell's height may stand for
        // material up to that much further away (the same grid allowance as
        // the shrunk footprint of a flat tool).
        if !in_ring(x, y) {
            take(hf.sample_z(x, y).map(|z| z - c.height_at(shrink)));
        }
        let step = (shrink * 0.5).max(0.05);
        let n = ((r_out / step).ceil() as usize).clamp(8, 200);
        for i in 1..=n {
            let ring = r_out * i as f64 / n as f64;
            let lower = c.height_at(ring + shrink);
            for k in 0..24 {
                let a = k as f64 * std::f64::consts::TAU / 24.0;
                let (sx, sy) = (x + ring * a.cos(), y + ring * a.sin());
                if !in_ring(sx, sy) {
                    take(hf.sample_z(sx, sy).map(|z| z - lower));
                }
            }
        }
        return top;
    }
    if !in_ring(x, y) {
        take(hf.sample_z(x, y));
    }
    for rr in [r_out * 0.5, r_out].into_iter().filter(|r| *r > 1e-9) {
        for k in 0..16 {
            let a = k as f64 * std::f64::consts::TAU / 16.0;
            let (sx, sy) = (x + rr * a.cos(), y + rr * a.sin());
            if !in_ring(sx, sy) {
                take(hf.sample_z(sx, sy));
            }
        }
    }
    top
}

/// Entry from outside (accepted 2026-12-05): may a flat tool of radius `r`
/// go straight down at `world` (tip; its z = the deepest level) under rules
/// 2 and 3? Beside the stock (no field under the tool): no material within
/// `r + clearance` above that level; on the field: none under the tool. The
/// same footprint as the guard itself.
pub fn straight_descent_free(hf: &HeightField, world: DVec3, r: f64, clearance: f64) -> bool {
    let f = hf.world_tip_to_field(world);
    let top = match material_top(hf, f.x, f.y, r, None, None) {
        None => material_top(hf, f.x, f.y, r + clearance.max(0.0), None, None),
        under => under,
    };
    top.is_none_or(|t| t <= f.z + 1e-3)
}

/// Check `tp` against the material state `before` (not modified).
/// Returns the first violation found.
pub fn check_toolpath_engagement(
    tp: &Toolpath,
    before: &HeightField,
    p: &GuardParams,
) -> Option<EngagementViolation> {
    check_toolpath_engagement_rules(tp, before, p, GuardRules::ALL)
}

/// Which rules a guard run judges (all for [`check_toolpath_engagement`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct GuardRules {
    /// Rule 1: axial engagement ≤ stepdown along every move.
    pub stepdown: bool,
    /// Rules 2 and 3: entries into the material (plunge, ramp, helix,
    /// descent beside the stock).
    pub entry: bool,
}

impl GuardRules {
    pub const ALL: Self = Self { stepdown: true, entry: true };
    pub const STEPDOWN: Self = Self { stepdown: true, entry: false };
    pub const ENTRY: Self = Self { stepdown: false, entry: true };
}

/// [`check_toolpath_engagement`] judging only `rules` (accepted
/// 2026-12-08: a 3D finishing measures its stepdown on a fine field around
/// the feature, its entries on the shared one).
pub fn check_toolpath_engagement_rules(
    tp: &Toolpath,
    before: &HeightField,
    p: &GuardParams,
    rules: GuardRules,
) -> Option<EngagementViolation> {
    let mut hf = before.clone();
    let r = p.tool_radius.max(0.01);
    let cone = Bottom::of(p.profile, r);
    let ring = p.thread_ring.map(|t| {
        let c = hf.world_tip_to_field(t.center_world);
        (c.x, c.y, t.r_in, t.r_out)
    });
    // Start (field XY), material top under the tool at the start (before the
    // run removed anything) and lateral extent of the current descending run.
    let mut run_start: Option<(f64, f64)> = None;
    let mut run_top: Option<f64> = None;
    // Height (field) the tool stood at when the run began.
    let mut run_z0 = f64::INFINITY;
    let mut run_extent = 0.0_f64;
    // M81 — helix recognition of the run: XY path length, signed turning,
    // last XY direction, reversal seen.
    let mut run_len = 0.0_f64;
    let mut run_turn = 0.0_f64;
    let mut run_dir: Option<(f64, f64)> = None;
    let mut run_kinked = false;
    // The run started beside the stock (no material under the tool).
    let mut run_off_field = false;
    // Material as it was when the current descending run began: `hf` less
    // the removals still pending (applied at the next run start). A descent
    // is judged against what stood under the tool *where it is now* before
    // the run — its own removals do not hide a plunge, and a pass running
    // down a slope is not measured against the material at its start.
    let mut base = hf.clone();
    let mut pending: Vec<Toolpath> = Vec::new();
    let mut was_row = false;
    let mut row_dir: Option<(f64, f64)> = None;
    for w in tp.points.windows(2) {
        // A row is no run-up for the link or ramp after it.
        let row = p.row_depth.filter(|_| w[1].role == MoveRole::Cut);
        let row_begins = !was_row;
        if was_row && row.is_none() {
            run_start = None;
            run_top = None;
            run_extent = 0.0;
            run_len = 0.0;
            run_turn = 0.0;
            run_dir = None;
            run_kinked = false;
        }
        was_row = row.is_some();
        if !matches!(w[1].motion, MotionType::Feed) {
            run_start = None;
            run_top = None;
            run_extent = 0.0;
            run_len = 0.0;
            run_turn = 0.0;
            run_dir = None;
            run_kinked = false;
            continue;
        }
        let a = hf.world_tip_to_field(w[0].position);
        let b = hf.world_tip_to_field(w[1].position);
        let dz = b.z - a.z;
        let lateral = ((b.x - a.x).powi(2) + (b.y - a.y).powi(2)).sqrt();
        if row.is_some() {
            // A row is judged against the material that stood when it began
            // (its own short steps take away what is ahead of the next one);
            // where it turns back, a new one begins.
            let dir = (lateral > 1e-6).then(|| ((b.x - a.x) / lateral, (b.y - a.y) / lateral));
            let turned = matches!((row_dir, dir), (Some(p), Some(d)) if p.0 * d.0 + p.1 * d.1 < 0.0);
            if row_begins || turned {
                for seg in pending.drain(..) {
                    base.apply_toolpath_append_with_profile_ex(&seg, 1.0, r, p.removal_step, p.profile, Some(p.tool_axis_world));
                }
            }
            row_dir = if row_begins { dir } else { dir.or(row_dir) };
        } else if dz < -1e-6 {
            if run_start.is_none() {
                for seg in pending.drain(..) {
                    base.apply_toolpath_append_with_profile_ex(&seg, 1.0, r, p.removal_step, p.profile, Some(p.tool_axis_world));
                }
                run_start = Some((a.x, a.y));
                run_z0 = a.z;
                run_top = material_top(&hf, a.x, a.y, r, cone, ring);
                run_off_field = run_top.is_none();
            }
            let s0 = run_start.unwrap_or((a.x, a.y));
            run_extent = run_extent.max((b.x - s0.0).hypot(b.y - s0.1));
            // A step shorter than HELIX_DIR_MIN_MM (a sliver an offset
            // ring keeps at a vertex, 0.5 µm) says nothing about the
            // direction: its length counts, its turning not.
            if lateral > 1e-6 && lateral < HELIX_DIR_MIN_MM {
                run_len += lateral;
            } else if lateral > 1e-6 {
                let d = ((b.x - a.x) / lateral, (b.y - a.y) / lateral);
                if let Some(p0) = run_dir {
                    let turn = (p0.0 * d.1 - p0.1 * d.0).atan2(p0.0 * d.0 + p0.1 * d.1);
                    if turn.abs() > HELIX_MAX_KINK_RAD
                        || (run_turn.abs() > 1e-6 && turn.abs() > 1e-6 && turn.signum() != run_turn.signum())
                    {
                        run_kinked = true;
                    }
                    run_turn += turn;
                }
                run_dir = Some(d);
                run_len += lateral;
            }
        } else {
            run_start = None;
            run_top = None;
            run_extent = 0.0;
            run_len = 0.0;
            run_turn = 0.0;
            run_dir = None;
            run_kinked = false;
        }

        // Rule 3 — a descent that starts beside the stock keeps the safety
        // distance: material within radius + clearance counts as if it were
        // under the tool (a blank that is a little larger). Only the straight
        // part is judged (steeper than 1:4): a straight stretch must not end
        // below that top. Flat ramp stretches are rule 2's (material under
        // the tool) — counting the drop through the air into a later ramp
        // rejected a 2° ramp that ran towards a finished wall.
        let steep = -dz > MAX_ENTRY_SLOPE * lateral;
        // Once the tool stands over the stock, rule 2 judges the descent
        // (a ramp from beside the stock onto a finishing pass).
        if rules.entry && row.is_none() && !p.allow_plunge && steep && run_off_field && p.outside_clearance > 1e-6
            && material_top(&hf, b.x, b.y, r, cone, ring).is_none()
        {
            if let Some(top) = material_top(&hf, b.x, b.y, r + p.outside_clearance, None, ring) {
                // A stretch that begins below that top (in its own kerf beside
                // a wall) is judged by what it descends itself.
                let d = top.min(a.z) - b.z;
                if d > DEPTH_TOL_MM {
                    return Some(EngagementViolation {
                        kind: ViolationKind::OutsideTooClose,
                        at_world: w[1].position,
                        depth_mm: d,
                        limit_mm: p.outside_clearance,
                    });
                }
            }
        }

        // Rule 2 — entry into material without a real ramp / helix.
        // A row follows the surface: rule 1 judges its depth.
        if rules.entry && !p.allow_plunge && dz < -1e-6 && row.is_none() {
            // Depth below the material that stood under the tool here when
            // the descent began (the run's own removals must not hide a
            // plunge).
            let top = material_top(&base, b.x, b.y, r, cone, ring).or(run_top);
            // M81 — a recognised helix is judged by the accepted criteria
            // (Tungaloy / Kennametal: pitch = π(Dh − Dc)·tan α ⇒ descent ≤
            // tan α_max · path length; helix Ø within the tool's Dh/Dc range)
            // instead of the ¼-extent proxy. Straight ramps / plunges /
            // back-and-forth strokes keep the proxy. Stepdown (rule 1) applies
            // to both.
            let helix = !run_kinked && run_turn.abs() >= HELIX_MIN_TURN_RAD - 1e-3;
            if let (Some(top), true) = (top, helix) {
                let d = top - b.z;
                // Binding rule: one helical descent goes at most one stepdown
                // into the material (the per-turn engagement is only the pitch,
                // so rule 1 alone would not bound it).
                if d > p.stepdown + DEPTH_TOL_MM {
                    return Some(EngagementViolation {
                        kind: ViolationKind::OverStepdown,
                        at_world: w[1].position,
                        depth_mm: d,
                        limit_mm: p.stepdown,
                    });
                }
                if d > DEPTH_TOL_MM {
                    let dc = 2.0 * r;
                    let ratio = (run_extent + dc) / dc;
                    let lim_min = p.helix_min_ratio.max(1.0);
                    if ratio + 1e-3 < lim_min || p.helix_max_ratio.is_some_and(|m| ratio > m + 1e-3) {
                        return Some(EngagementViolation {
                            kind: ViolationKind::HelixDiameter,
                            at_world: w[1].position,
                            depth_mm: ratio * 100.0,
                            limit_mm: if ratio < lim_min { lim_min } else { p.helix_max_ratio.unwrap_or(lim_min) } * 100.0,
                        });
                    }
                    // Local slope of this move and mean slope of the run.
                    let local = if lateral > 1e-9 { -dz / lateral } else { f64::INFINITY };
                    let mean = d / run_len.max(1e-9);
                    let lim = p.max_ramp_tan.max(1e-4) * HELIX_SLOPE_SLACK;
                    if local > lim || mean > lim + DEPTH_TOL_MM / run_len.max(1e-9) {
                        return Some(EngagementViolation {
                            kind: ViolationKind::HelixTooSteep,
                            at_world: w[1].position,
                            depth_mm: local.max(mean).atan().to_degrees(),
                            limit_mm: p.max_ramp_tan.atan().to_degrees(),
                        });
                    }
                }
            } else if let Some(top) = top {
                // Only what the run descended counts: material ahead that
                // stands above the height the run began at is met sideways
                // (a finishing row cutting through its allowance, 3 µm down
                // over 1.6 mm, was a 0.41 mm "plunge"); the stepdown rule
                // judges that engagement.
                let d = top.min(run_z0) - b.z;
                if d > DEPTH_TOL_MM && d > MAX_ENTRY_SLOPE * run_extent {
                    return Some(EngagementViolation {
                        kind: ViolationKind::PlungeIntoMaterial,
                        at_world: w[1].position,
                        depth_mm: d,
                        limit_mm: 0.0,
                    });
                }
            }
        }

        // Rule 1 — axial engagement ≤ stepdown along the whole move.
        let limit = row.map_or(p.stepdown, |m| m.max(p.stepdown));
        let n = if rules.stepdown { (lateral.max(dz.abs()) / SAMPLE_PITCH_MM).ceil().max(1.0) as usize } else { 0 };
        for s in 1..=n {
            let t = s as f64 / n as f64;
            let q = a + (b - a) * t;
            let field = if row.is_some() { &base } else { &hf };
            if let Some(top) = material_top(field, q.x, q.y, r, cone, ring) {
                let d = top - q.z;
                // A narrow strip at the rim: side milling, judged by its height.
                let strip = || {
                    p.strip_depth.is_some_and(|m| {
                        d <= m
                            && material_top_inside(field, q.x, q.y, r, 2.0 * r * STRIP_AE_SHARE, cone, ring)
                                .is_none_or(|t| t - q.z <= limit + DEPTH_TOL_MM)
                    })
                };
                if d > limit + DEPTH_TOL_MM && !strip() {
                    let world = w[0].position + (w[1].position - w[0].position) * t;
                    return Some(EngagementViolation {
                        kind: ViolationKind::OverStepdown,
                        at_world: world,
                        depth_mm: d,
                        limit_mm: limit,
                    });
                }
            }
        }
        // This feed's removal is material state for the following moves.
        let seg = Toolpath::new(tp.id, "", vec![w[0].clone(), w[1].clone()]);
        hf.apply_toolpath_append_with_profile_ex(
            &seg,
            1.0,
            r,
            p.removal_step,
            p.profile,
            Some(p.tool_axis_world),
        );
        pending.push(seg);
    }
    None
}

//! Operation dependency ordering (rough before finish, facing before pockets, …).

use crate::cam::operations::{CamOperation, OperationKind, RoughFinish, RoughRegion};
use crate::scene::object_id::OperationId;
use crate::geometry::bounding_box::Aabb;
use glam::DVec3;
use std::collections::{HashMap, HashSet, VecDeque};

/// Where the part's outer contour goes in the order (machine profile,
/// Setup → Maschine und Achsen).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum OuterContourOrder {
    /// After the drilling of its setup: the part is still held in the stock.
    #[default]
    AfterDrilling,
    /// After every other operation of its setup but the chamfers (they need
    /// its finished edge).
    Last,
    /// No rule: placed by its kind like any contour.
    Free,
}

impl OuterContourOrder {
    pub const ALL: [Self; 3] = [Self::AfterDrilling, Self::Last, Self::Free];
    pub fn label(self) -> &'static str {
        match self {
            Self::AfterDrilling => t!("planning.outer_order.after_drilling"),
            Self::Last => t!("planning.outer_order.last"),
            Self::Free => t!("planning.outer_order.free"),
        }
    }
}

#[derive(Debug, Clone, Copy)]
pub struct DependencyEdge {
    /// Must finish before `dependent`.
    pub prerequisite: OperationId,
    pub dependent: OperationId,
    /// Why (shown when a manual reorder would break it): a language key,
    /// shown with `crate::i18n::tr`.
    pub reason: &'static str,
}

const R_ROUGH: &str = "planning.dep.rough";
const R_REST_FINISH: &str = "planning.dep.rest_finish";
const R_PENCIL: &str = "planning.dep.pencil";
const R_CORNERS: &str = "planning.dep.corners";
const R_COPY: &str = "planning.dep.copy";
const R_STOCK: &str = "planning.dep.stock";
const R_FACE: &str = "planning.dep.face";
const R_DRILL: &str = "planning.dep.drill";
const R_OUTER: &str = "planning.dep.outer";
const R_OUTER_LAST: &str = "planning.dep.outer_last";
const R_WALL_BORE: &str = "planning.dep.wall_bore";
const R_MANTLE: &str = "planning.dep.mantle";
const R_TURNED: &str = "planning.dep.turned";
const R_CENTER: &str = "planning.dep.center";
const R_CORE_HOLE: &str = "planning.dep.core_hole";

fn priority(op: &CamOperation) -> u32 {
    let kind_rank = match op.kind {
        OperationKind::StockClearing | OperationKind::AdaptiveClearing => 0,
        OperationKind::FaceMilling => 1,
        OperationKind::PocketMilling | OperationKind::SlotMilling => 2,
        OperationKind::ContourMilling => 3,
        OperationKind::Drilling | OperationKind::CenterDrilling => 4,
        OperationKind::ThreeDFinishing => 5,
        // The stock around the whole part first, a single feature's before
        // what is finished on it.
        OperationKind::ThreeDRoughing if op.rough_region == RoughRegion::Part => 0,
        OperationKind::ThreeDRoughing if op.rough_region == RoughRegion::Feature => 1,
        // Stufenfräsen: as facing (a face, before what is cut below it).
        OperationKind::StepMilling => 1,
        // Before the 3D finishing of its surface (same rank, rough first).
        OperationKind::ThreeDRoughing => 5,
        // Last: the edge must have its final faces on both sides.
        OperationKind::Chamfering => 6,
        // After drilling the core hole, before chamfering its edge.
        OperationKind::ThreadMilling => 5,
        // On the finished faces (after facing / contouring), before chamfers.
        OperationKind::Engraving | OperationKind::VCarving => 5,
        // After drilling its bore (same rank, finish after rough/single).
        OperationKind::Reaming => 4,
        // After drilling the core hole, as thread milling.
        OperationKind::Tapping => 5,
        // The stock beyond an end face: with the facing, before the features on it.
        OperationKind::SideFacing => 1,
        // The stock over the shaft first, all else on the finished mantle.
        OperationKind::MantleClearing => 0,
        // The turned profile first: everything else is cut into it.
        OperationKind::ProfileTurning | OperationKind::RotaryMesh => 0,
        // Last of all: the scrap falls off, the free end loses its hold.
        OperationKind::TubeEnd => 8,
        // One operation cuts the whole plate.
        OperationKind::PlasmaCutting => 3,
        // In the finished mantle, as engraving.
        OperationKind::Wrapping | OperationKind::WrappedVCarving | OperationKind::WrappedEngraving => 5,
    };
    let rf = match op.rough_finish {
        // Zentrieren just before the drilling of the same rank: all holes
        // spotted with one tool, then drilled.
        _ if op.kind == OperationKind::CenterDrilling => 0,
        RoughFinish::Rough => 0,
        RoughFinish::Single => 1,
        RoughFinish::Finish => 2,
    };
    kind_rank * 10 + rf
}

/// The part of an operation that works on all of them, and of every one where
/// the order does not go by parts.
pub const WHOLE_STOCK: usize = 0;

/// Dependency edges: same-feature rough→finish; facing before pocket/contour/slot on
/// the same setup; drilling after the operations that change the surface it starts on
/// (facing, clearing, pockets, slots, 3D finishing), not after contours. `outer`:
/// operations on the part's outer contour — they come after drilling (the part is
/// still held fully); `outer_order` [`OuterContourOrder::Last`] puts them
/// after all but the chamfers, [`OuterContourOrder::Free`] drops the rule.
/// `drill_first(drill, pocket)`: a bore on that
/// pocket's wall (accepted 2026-12-06) — drilled before the pocket, the
/// usual „pocket before drilling“ is reversed for that pair only.
/// `part`: the part an operation belongs to where the plan goes part by part
/// ([`WHOLE_STOCK`]: it reaches over all of them) — what lies on different
/// parts does not wait for each other then.
pub fn build_edges_ex(
    ops: &[CamOperation],
    outer: &dyn Fn(&CamOperation) -> bool,
    outer_order: OuterContourOrder,
    drill_first: &dyn Fn(&CamOperation, &CamOperation) -> bool,
    part: &dyn Fn(&CamOperation) -> usize,
) -> Vec<DependencyEdge> {
    let mut edges = Vec::new();
    for (i, a) in ops.iter().enumerate() {
        if !a.enabled {
            continue;
        }
        for b in ops.iter().skip(i + 1) {
            if !b.enabled {
                continue;
            }
            let (pa, pb) = (part(a), part(b));
            if pa != pb && pa != WHOLE_STOCK && pb != WHOLE_STOCK {
                continue;
            }
            // Same feature: rough before finish.
            if a.feature_id == b.feature_id {
                match (a.rough_finish, b.rough_finish) {
                    (RoughFinish::Rough, RoughFinish::Finish) => {
                        edges.push(DependencyEdge {
                            prerequisite: a.id,
                            dependent: b.id,
                            reason: R_ROUGH,
                        });
                    }
                    (RoughFinish::Finish, RoughFinish::Rough) => {
                        edges.push(DependencyEdge {
                            prerequisite: b.id,
                            dependent: a.id,
                            reason: R_ROUGH,
                        });
                    }
                    _ => {}
                }
            }
            // Zentrieren before every other operation in the same hole
            // (drilling, reaming, tapping, thread milling).
            for (c, o) in [(a, b), (b, a)] {
                if c.feature_id == o.feature_id && c.kind == OperationKind::CenterDrilling && o.kind != OperationKind::CenterDrilling {
                    edges.push(DependencyEdge { prerequisite: c.id, dependent: o.id, reason: R_CENTER });
                }
            }
            // What finishes a hole after its drilling. The kind priority alone
            // let it go first where the drilling still waited for a surface
            // (a 3D finishing in the setup, 2026-12-24).
            for (d, f) in [(a, b), (b, a)] {
                if d.feature_id == f.feature_id
                    && d.kind == OperationKind::Drilling
                    && !d.bore_floor
                    // (The floor of a bore too: with the cutter of another
                    // operation it went before the drill, 2027-01-01.)
                    && (f.bore_floor || matches!(f.kind, OperationKind::Reaming | OperationKind::Tapping | OperationKind::ThreadMilling))
                {
                    edges.push(DependencyEdge { prerequisite: d.id, dependent: f.id, reason: R_CORE_HOLE });
                }
            }
            // 3D-Restschlichten: after the finishing whose rest it takes.
            for (f, r) in [(a, b), (b, a)] {
                if f.feature_id == r.feature_id && f.kind == OperationKind::ThreeDFinishing && !f.rest_finish && !f.pencil && r.rest_finish {
                    edges.push(DependencyEdge { prerequisite: f.id, dependent: r.id, reason: R_REST_FINISH });
                }
            }
            // Kehlen nachfahren: after all other finishing of the surface.
            for (f, p) in [(a, b), (b, a)] {
                if f.feature_id == p.feature_id && f.kind == OperationKind::ThreeDFinishing && !f.pencil && p.pencil {
                    edges.push(DependencyEdge { prerequisite: f.id, dependent: p.id, reason: R_PENCIL });
                }
            }
            // Ecken nacharbeiten: after all other cuts along the outline, or
            // between roughing and „Wand schlichten“ (rough before finish).
            for (f, c) in [(a, b), (b, a)] {
                let along = |o: &CamOperation| matches!(o.kind, OperationKind::PocketMilling | OperationKind::ContourMilling);
                if f.feature_id == c.feature_id && along(f) && along(c) && !f.corners && c.corners && !(c.reworks_before_wall() && f.rough_finish == RoughFinish::Finish) {
                    edges.push(DependencyEdge { prerequisite: f.id, dependent: c.id, reason: R_CORNERS });
                }
            }
            // A copy after its original (while both still are the same work:
            // changed into another, the rules above say the order).
            for (o, c) in [(a, b), (b, a)] {
                if c.runs_after == Some(o.id)
                    && (o.feature_id, o.setup_id, o.kind, o.rough_finish) == (c.feature_id, c.setup_id, c.kind, c.rough_finish)
                    && (o.rest_finish, o.pencil, o.corners) == (c.rest_finish, c.pencil, c.corners)
                {
                    edges.push(DependencyEdge { prerequisite: o.id, dependent: c.id, reason: R_COPY });
                }
            }
            // The stock over the mantle before everything else (it all
            // starts at the finished mantle), whatever the setup.
            for (m, w) in [(a, b), (b, a)] {
                if m.kind == OperationKind::MantleClearing
                    && !matches!(w.kind, OperationKind::MantleClearing | OperationKind::ProfileTurning | OperationKind::RotaryMesh)
                {
                    edges.push(DependencyEdge { prerequisite: m.id, dependent: w.id, reason: R_MANTLE });
                }
            }
            // The turned profile before everything cut into it (Rundum 3D
            // likewise: the part all round before the details).
            for (p, o) in [(a, b), (b, a)] {
                let round = |k: OperationKind| matches!(k, OperationKind::ProfileTurning | OperationKind::RotaryMesh);
                if round(p.kind) && !round(o.kind) {
                    edges.push(DependencyEdge { prerequisite: p.id, dependent: o.id, reason: R_TURNED });
                }
            }
            // Stock clear before facing; facing before other milling on same setup.
            if a.setup_id.is_some() && a.setup_id == b.setup_id {
                if a.kind == OperationKind::StockClearing
                    && b.kind == OperationKind::FaceMilling
                    && a.feature_id == b.feature_id
                {
                    edges.push(DependencyEdge {
                        prerequisite: a.id,
                        dependent: b.id,
                        reason: R_STOCK,
                    });
                } else if b.kind == OperationKind::StockClearing
                    && a.kind == OperationKind::FaceMilling
                    && a.feature_id == b.feature_id
                {
                    edges.push(DependencyEdge {
                        prerequisite: b.id,
                        dependent: a.id,
                        reason: R_STOCK,
                    });
                }
                if a.kind == OperationKind::FaceMilling
                    && matches!(
                        b.kind,
                        OperationKind::PocketMilling
                            | OperationKind::ContourMilling
                            | OperationKind::SlotMilling
                    )
                {
                    edges.push(DependencyEdge {
                        prerequisite: a.id,
                        dependent: b.id,
                        reason: R_FACE,
                    });
                } else if b.kind == OperationKind::FaceMilling
                    && matches!(
                        a.kind,
                        OperationKind::PocketMilling
                            | OperationKind::ContourMilling
                            | OperationKind::SlotMilling
                    )
                {
                    edges.push(DependencyEdge {
                        prerequisite: b.id,
                        dependent: a.id,
                        reason: R_FACE,
                    });
                }
                // Drilling on the finished surface; the outer contour after drilling.
                let surface = |o: &CamOperation| {
                    matches!(
                        o.kind,
                        OperationKind::FaceMilling
                            | OperationKind::StockClearing
                            | OperationKind::AdaptiveClearing
                            | OperationKind::PocketMilling
                            | OperationKind::SlotMilling
                            | OperationKind::ThreeDFinishing
                    )
                };
                for (d, m) in [(a, b), (b, a)] {
                    if !matches!(d.kind, OperationKind::Drilling | OperationKind::CenterDrilling) {
                        continue;
                    }
                    if m.kind == OperationKind::PocketMilling && drill_first(d, m) {
                        edges.push(DependencyEdge { prerequisite: d.id, dependent: m.id, reason: R_WALL_BORE });
                    } else if surface(m) {
                        edges.push(DependencyEdge { prerequisite: m.id, dependent: d.id, reason: R_DRILL });
                    } else if m.kind == OperationKind::ContourMilling && outer(m) && outer_order == OuterContourOrder::AfterDrilling {
                        edges.push(DependencyEdge { prerequisite: d.id, dependent: m.id, reason: R_OUTER });
                    }
                }
                // The outer contour last: everything else of the setup before
                // it, the chamfers after it.
                if outer_order == OuterContourOrder::Last {
                    for (o, m) in [(a, b), (b, a)] {
                        if m.kind == OperationKind::ContourMilling && outer(m) && !outer(o) && o.kind != OperationKind::Chamfering {
                            edges.push(DependencyEdge { prerequisite: o.id, dependent: m.id, reason: R_OUTER_LAST });
                        }
                    }
                }
            }
        }
    }
    edges
}

/// Topological order; tie-break by kind priority then sequence then id.
#[cfg(test)]
pub fn order_operations(ops: &[CamOperation]) -> Vec<OperationId> {
    order_operations_with(ops, false, &|_| false)
}

/// [`order_operations`]; `manual`: the user's order (`sequence`) breaks the
/// ties instead of the kind priority — the dependencies still hold.
#[cfg(test)]
pub fn order_operations_with(
    ops: &[CamOperation],
    manual: bool,
    outer: &dyn Fn(&CamOperation) -> bool,
) -> Vec<OperationId> {
    order_operations_ex(ops, manual, outer, OuterContourOrder::default(), &|_, _| false, &|_| WHOLE_STOCK)
}

/// [`order_operations_with`] with the bores drilled before their pocket
/// and part by part (see [`build_edges_ex`]): what reaches over all parts
/// first, then all of one part, then the next.
pub fn order_operations_ex(
    ops: &[CamOperation],
    manual: bool,
    outer: &dyn Fn(&CamOperation) -> bool,
    outer_order: OuterContourOrder,
    drill_first: &dyn Fn(&CamOperation, &CamOperation) -> bool,
    part: &dyn Fn(&CamOperation) -> usize,
) -> Vec<OperationId> {
    let enabled: Vec<&CamOperation> = ops.iter().filter(|o| o.enabled).collect();
    let edges = build_edges_ex(ops, outer, outer_order, drill_first, part);
    let mut indeg: HashMap<OperationId, usize> = HashMap::new();
    let mut adj: HashMap<OperationId, Vec<OperationId>> = HashMap::new();
    for o in &enabled {
        indeg.entry(o.id).or_insert(0);
        adj.entry(o.id).or_default();
    }
    let mut seen = HashSet::new();
    for e in &edges {
        if !indeg.contains_key(&e.prerequisite) || !indeg.contains_key(&e.dependent) {
            continue;
        }
        let key = (e.prerequisite.0, e.dependent.0);
        if !seen.insert(key) {
            continue;
        }
        adj.entry(e.prerequisite).or_default().push(e.dependent);
        *indeg.entry(e.dependent).or_insert(0) += 1;
    }

    let by_id: HashMap<OperationId, &CamOperation> = enabled.iter().map(|o| (o.id, *o)).collect();

    let mut ready: VecDeque<OperationId> = indeg
        .iter()
        .filter(|(_, d)| **d == 0)
        .map(|(id, _)| *id)
        .collect();

    let sort_ready = |q: &mut VecDeque<OperationId>| {
        let mut v: Vec<_> = q.drain(..).collect();
        v.sort_by_key(|id| {
            let o = by_id[id];
            (if manual { (0, 0) } else { (part(o), priority(o)) }, o.sequence, id.0)
        });
        for id in v {
            q.push_back(id);
        }
    };
    sort_ready(&mut ready);

    let mut out = Vec::new();
    // Accepted 2026-12-05: among the ready operations of the front one's
    // priority, the next keeps the tool of the previous one (no needless
    // tool change); the user's own order (`manual`) stays as it is.
    let mut last_tool = None;
    while !ready.is_empty() {
        let at = match (manual, last_tool) {
            (false, Some(t)) => {
                let rank = |id: &OperationId| (part(by_id[id]), priority(by_id[id]));
                let p = rank(&ready[0]);
                ready
                    .iter()
                    .position(|id| rank(id) == p && by_id[id].tool_id == Some(t))
                    .unwrap_or(0)
            }
            _ => 0,
        };
        let Some(id) = ready.remove(at) else {
            break;
        };
        last_tool = by_id[&id].tool_id;
        out.push(id);
        if let Some(nexts) = adj.get(&id) {
            for n in nexts {
                if let Some(d) = indeg.get_mut(n) {
                    *d = d.saturating_sub(1);
                    if *d == 0 {
                        ready.push_back(*n);
                    }
                }
            }
            sort_ready(&mut ready);
        }
    }

    // Append any leftover (cycle) by priority.
    if out.len() < enabled.len() {
        let mut rest: Vec<_> = enabled
            .iter()
            .map(|o| o.id)
            .filter(|id| !out.contains(id))
            .collect();
        rest.sort_by_key(|id| {
            let o = by_id[id];
            (if manual { (0, 0) } else { (part(o), priority(o)) }, o.sequence, id.0)
        });
        out.extend(rest);
    }
    out
}

/// Where an operation works, for [`shorten_travel`].
#[derive(Clone, Copy, Debug)]
pub struct WorkPlace {
    /// Hole position, else the middle of the feature.
    pub at: DVec3,
    /// `None`: unknown extent, the operation keeps its place among the others.
    pub bounds: Option<Aabb>,
}

/// Features closer than this beside each other keep their order [mm].
const TOUCH_MM: f64 = 0.5;
/// Turning the part or the head counts as this much travel [mm]: operations
/// of one direction stay together.
const TURN_MM: f64 = 10_000.0;

fn makes_hole(k: OperationKind) -> bool {
    matches!(
        k,
        OperationKind::Drilling
            | OperationKind::CenterDrilling
            | OperationKind::Reaming
            | OperationKind::Tapping
            | OperationKind::ThreadMilling
    )
}

/// Cut round the rotary axis, each from the mantle down on its own.
fn is_wrapped(k: OperationKind) -> bool {
    matches!(k, OperationKind::Wrapping | OperationKind::WrappedVCarving | OperationKind::WrappedEngraving)
}

/// Work on one place of the part, free to change places with its like.
/// Clearing, facing and 3D work reach over the part: they keep their order.
fn is_local(k: OperationKind) -> bool {
    makes_hole(k)
        || is_wrapped(k)
        || matches!(
            k,
            OperationKind::PocketMilling
                | OperationKind::SlotMilling
                | OperationKind::ContourMilling
                | OperationKind::Engraving
                | OperationKind::VCarving
                | OperationKind::Chamfering
        )
}

fn axis(o: &CamOperation) -> DVec3 {
    let a = o.approach.normalize_or_zero();
    if a.length_squared() < 0.5 { DVec3::Z } else { a }
}

/// One above, inside or against the other, seen along `dir`.
fn overlap_along(a: &Aabb, b: &Aabb, dir: DVec3) -> bool {
    let u = dir.any_orthonormal_vector();
    let span = |x: &Aabb, d: DVec3| {
        let (c, h) = ((x.min + x.max) * 0.5, (x.max - x.min) * 0.5);
        let r = h.dot(d.abs());
        (c.dot(d) - r, c.dot(d) + r)
    };
    // The box's own axes too: a turned `u` alone would call neighbours of an
    // upright part overlapping.
    let mut dirs = vec![u, dir.cross(u)];
    dirs.extend([DVec3::X, DVec3::Y, DVec3::Z].into_iter().filter(|d| d.dot(dir).abs() < 1e-6));
    dirs.into_iter().all(|d| {
        let ((a0, a1), (b0, b1)) = (span(a, d), span(b, d));
        a0 <= b1 + TOUCH_MM && b0 <= a1 + TOUCH_MM
    })
}

/// Short ways between the operations (2026-12-24): within a run of
/// consecutive operations with the same tool, setup and rank, the next is the
/// nearest one, then the run is straightened (2-opt). The
/// tool changes stay as they are. `edges` hold, and features that lie over or
/// against each other keep their order (a pocket in a pocket: the upper one
/// first). A run starts from the operation before it, after a tool change
/// from `zero` (the work zero of the setup).
pub fn shorten_travel(
    order: &mut [OperationId],
    ops: &[CamOperation],
    edges: &[DependencyEdge],
    place: &dyn Fn(&CamOperation) -> WorkPlace,
    zero: &dyn Fn(&CamOperation) -> DVec3,
    part: &dyn Fn(&CamOperation) -> usize,
) {
    let by_id: HashMap<OperationId, &CamOperation> = ops.iter().map(|o| (o.id, o)).collect();
    if order.iter().any(|id| !by_id.contains_key(id)) {
        return;
    }
    let edges: HashSet<(OperationId, OperationId)> = edges.iter().map(|e| (e.prerequisite, e.dependent)).collect();
    let key = |id: OperationId| {
        let o = by_id[&id];
        is_local(o.kind).then(|| (o.tool_id, o.setup_id, priority(o), part(o)))
    };
    let mut i = 0;
    while i < order.len() {
        let Some(k) = key(order[i]) else {
            i += 1;
            continue;
        };
        let mut j = i + 1;
        while j < order.len() && key(order[j]) == Some(k) {
            j += 1;
        }
        if j - i > 1 {
            let run: Vec<&CamOperation> = order[i..j].iter().map(|id| by_id[id]).collect();
            let places: Vec<WorkPlace> = run.iter().map(|o| place(o)).collect();
            let start = match i.checked_sub(1).map(|p| by_id[&order[p]]) {
                Some(p) if p.tool_id == k.0 && p.setup_id == k.1 => place(p).at,
                _ => zero(run[0]),
            };
            for (n, m) in short_way(&run, &places, &edges, start).into_iter().enumerate() {
                order[i + n] = run[m].id;
            }
        }
        i = j;
    }
}

/// The run's indices in the order they are cut.
fn short_way(
    run: &[&CamOperation],
    places: &[WorkPlace],
    edges: &HashSet<(OperationId, OperationId)>,
    start: DVec3,
) -> Vec<usize> {
    let n = run.len();
    // before[b]: what must be cut before b (always an earlier index, or an edge).
    let bound = |a: usize, b: usize| {
        if edges.contains(&(run[a].id, run[b].id)) {
            return true;
        }
        let both = |f: fn(OperationKind) -> bool| f(run[a].kind) && f(run[b].kind);
        if a > b || edges.contains(&(run[b].id, run[a].id)) || both(makes_hole) || both(is_wrapped) {
            return false;
        }
        match (&places[a].bounds, &places[b].bounds) {
            (Some(x), Some(y)) => overlap_along(x, y, axis(run[a])) || overlap_along(x, y, axis(run[b])),
            _ => true,
        }
    };
    let before: Vec<Vec<usize>> = (0..n).map(|b| (0..n).filter(|&a| a != b && bound(a, b)).collect()).collect();
    let way = |a: usize, b: usize| {
        (places[a].at - places[b].at).length() + if axis(run[a]).dot(axis(run[b])) < 0.9999 { TURN_MM } else { 0.0 }
    };
    // A run of holes keeps the one nearest to its start first.
    let first = usize::from(run.iter().all(|o| makes_hole(o.kind)));
    short_tour(&before, first, &|b| (places[b].at - start).length(), &way)
}

/// Ways that differ by less than this [mm] count as equally long: rounding,
/// which differs between systems, must not decide the order.
const SAME_WAY_MM: f64 = 1e-3;

/// Order in which the places 0…n are visited on a short way: the nearest
/// next one (of equally near ones the first), then stretches turned round where that is shorter (2-opt, from
/// position `first` on). `before[b]`: what must come before b; `start`: the
/// way to the first one; `way`: between two, the same both ways.
pub(crate) fn short_tour(
    before: &[Vec<usize>],
    first: usize,
    start: &dyn Fn(usize) -> f64,
    way: &dyn Fn(usize, usize) -> f64,
) -> Vec<usize> {
    let n = before.len();
    let mut out: Vec<usize> = Vec::with_capacity(n);
    let mut done = vec![false; n];
    while out.len() < n {
        let ways: Vec<(usize, f64)> = (0..n)
            .filter(|&b| !done[b] && before[b].iter().all(|&a| done[a]))
            .map(|b| (b, out.last().map_or_else(|| start(b), |&l| way(l, b))))
            .collect();
        let least = ways.iter().map(|w| w.1).min_by(f64::total_cmp);
        let next = least.and_then(|m| ways.iter().find(|w| w.1 <= m + SAME_WAY_MM).or(ways.first()));
        // A circle in the rules: leave the order as it is.
        let Some(&(b, _)) = next else { return (0..n).collect() };
        done[b] = true;
        out.push(b);
    }
    // Nearest-first leaves far ones for the end.
    let from = |out: &[usize], a: usize, b: usize| if a == 0 { start(b) } else { way(out[a - 1], b) };
    for _ in 0..20 {
        let mut better = false;
        for a in first..n {
            for b in a + 1..n {
                let old = from(&out, a, out[a]) + out.get(b + 1).map_or(0.0, |&x| way(out[b], x));
                let new = from(&out, a, out[b]) + out.get(b + 1).map_or(0.0, |&x| way(out[a], x));
                if new < old - SAME_WAY_MM && !(a..=b).any(|y| before[out[y]].iter().any(|x| out[a..y].contains(x))) {
                    out[a..=b].reverse();
                    better = true;
                }
            }
        }
        if !better {
            break;
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Two equal parts. By tool: no more tool changes than one part has.
    /// Part by part: the second starts when the first is done, what clears
    /// the whole stock stays in front, the rules within a part hold.
    #[test]
    fn two_parts_by_tool_or_one_after_the_other() {
        let op = |id: u64, kind: OperationKind, tool: u64| {
            let mut o = CamOperation::base(OperationId(id), kind, "O", FeatureId(id));
            o.tool_id = Some(ToolId(tool));
            o.setup_id = Some(SetupId(1));
            o
        };
        // Facing Ø12, pocket Ø8, hole Ø5, chamfer.
        let one = |k: u64| {
            vec![
                op(k + 4, OperationKind::Chamfering, 9),
                op(k + 3, OperationKind::Drilling, 5),
                op(k + 2, OperationKind::PocketMilling, 8),
                op(k + 1, OperationKind::FaceMilling, 12),
            ]
        };
        let mut ops = [one(20), one(10)].concat();
        ops.push(op(30, OperationKind::StockClearing, 12));
        let part = |o: &CamOperation| match o.id.0 {
            30 => WHOLE_STOCK,
            i => (i / 10) as usize,
        };
        let order = |ops: &[CamOperation], part: &dyn Fn(&CamOperation) -> usize| {
            order_operations_ex(ops, false, &|_| false, OuterContourOrder::default(), &|_, _| false, part)
        };
        let changes = |ops: &[CamOperation], v: &[OperationId]| {
            let tool = |id: &OperationId| ops.iter().find(|o| o.id == *id).unwrap().tool_id;
            v.windows(2).filter(|w| tool(&w[0]) != tool(&w[1])).count()
        };
        let by_tool = order(&ops, &|_| WHOLE_STOCK);
        assert_eq!(changes(&ops, &by_tool), changes(&one(10), &order(&one(10), &|_| WHOLE_STOCK)), "{by_tool:?}");
        let ids = |v: &[u64]| v.iter().map(|i| OperationId(*i)).collect::<Vec<_>>();
        assert_eq!(order(&ops, &part), ids(&[30, 11, 12, 13, 14, 21, 22, 23, 24]));
        let edges = |part: &dyn Fn(&CamOperation) -> usize| build_edges_ex(&ops, &|_| false, OuterContourOrder::default(), &|_, _| false, part);
        // Facing one part no longer waits for by the pocket of the other.
        let has = |e: &[DependencyEdge], a: u64, b: u64| e.iter().any(|e| (e.prerequisite.0, e.dependent.0) == (a, b));
        assert!(has(&edges(&|_| WHOLE_STOCK), 21, 12) && !has(&edges(&part), 21, 12));
        assert!(has(&edges(&part), 11, 12) && has(&edges(&part), 30, 13));
    }
    use crate::cam::operations::CamOperation;
    use crate::scene::object_id::{FeatureId, OperationId, SetupId, ToolId};

    /// Accepted 2026-12-05: pockets with Ø8 / Ø12 / Ø8 are bundled by tool
    /// (the facing tool first); rough → finish still holds; a manual order
    /// stays as set.
    #[test]
    fn same_tool_operations_follow_each_other() {
        let op = |id: u64, kind: OperationKind, feat: u64, tool: u64, seq: u32| {
            let mut o = CamOperation::base(OperationId(id), kind, "O", FeatureId(feat));
            o.tool_id = Some(ToolId(tool));
            o.sequence = seq;
            o
        };
        let face = op(1, OperationKind::FaceMilling, 10, 12, 0);
        let p8a = op(2, OperationKind::PocketMilling, 11, 8, 1);
        let p12 = op(3, OperationKind::PocketMilling, 12, 12, 2);
        let p8b = op(4, OperationKind::PocketMilling, 13, 8, 3);
        let drill = op(5, OperationKind::Drilling, 14, 12, 4);
        let ops = [face.clone(), p8a.clone(), p12.clone(), p8b.clone(), drill.clone()];
        let ids = |v: &[u64]| v.iter().map(|i| OperationId(*i)).collect::<Vec<_>>();
        // Ø12 from facing goes on with the Ø12 pocket, then both Ø8; the
        // drilling (Ø12 too) stays after the pockets.
        assert_eq!(order_operations(&ops), ids(&[1, 3, 2, 4, 5]));
        // Manual order: unchanged.
        assert_eq!(order_operations_with(&ops, true, &|_| false), ids(&[1, 2, 3, 4, 5]));
        // Rough → finish of one feature holds although the tool differs.
        let mut rough = op(6, OperationKind::PocketMilling, 20, 12, 0);
        rough.rough_finish = RoughFinish::Rough;
        let mut fin = op(7, OperationKind::PocketMilling, 20, 8, 1);
        fin.rough_finish = RoughFinish::Finish;
        let mut other = op(8, OperationKind::PocketMilling, 21, 8, 2);
        other.rough_finish = RoughFinish::Rough;
        let order = order_operations(&[rough, fin, other]);
        let pos = |i: u64| order.iter().position(|x| *x == OperationId(i)).unwrap();
        assert!(pos(6) < pos(7), "{order:?}");
    }

    /// Accepted 2026-12-06: a bore on a pocket wall is drilled before that
    /// pocket (after facing); any other bore stays after the pocket; without
    /// the pair everything is as before.
    #[test]
    fn bore_on_pocket_wall_is_drilled_before_the_pocket() {
        let op = |id: u64, kind: OperationKind, feat: u64, tool: u64| {
            let mut o = CamOperation::base(OperationId(id), kind, "O", FeatureId(feat));
            o.tool_id = Some(ToolId(tool));
            o.setup_id = Some(SetupId(1));
            o.sequence = id as u32;
            o
        };
        let ops = [
            op(1, OperationKind::FaceMilling, 10, 12),
            op(2, OperationKind::PocketMilling, 11, 12),
            op(5, OperationKind::Drilling, 14, 6),
            op(6, OperationKind::Drilling, 15, 6),
        ];
        let ids = |v: &[u64]| v.iter().map(|i| OperationId(*i)).collect::<Vec<_>>();
        let wall = |d: &CamOperation, p: &CamOperation| d.id == OperationId(5) && p.id == OperationId(2);
        assert_eq!(order_operations_ex(&ops, false, &|_| false, OuterContourOrder::default(), &wall, &|_| WHOLE_STOCK), ids(&[1, 5, 2, 6]));
        assert_eq!(order_operations(&ops), ids(&[1, 2, 5, 6]));
        let edges = build_edges_ex(&ops, &|_| false, OuterContourOrder::default(), &wall, &|_| WHOLE_STOCK);
        assert!(edges.iter().any(|e| e.prerequisite == OperationId(5) && e.dependent == OperationId(2) && e.reason == R_WALL_BORE));
        assert!(!edges.iter().any(|e| e.prerequisite == OperationId(2) && e.dependent == OperationId(5)));
        assert!(edges.iter().any(|e| e.prerequisite == OperationId(1) && e.dependent == OperationId(5)));
    }

    /// Reaming, tapping and thread milling wait for the drilling of their hole
    /// although that waits for a 3D finishing; also in the user's order.
    #[test]
    fn a_hole_is_drilled_before_it_is_finished() {
        for kind in [OperationKind::Reaming, OperationKind::Tapping, OperationKind::ThreadMilling] {
            let op = |id: u64, kind: OperationKind, feat: u64| {
                let mut o = CamOperation::base(OperationId(id), kind, "O", FeatureId(feat));
                o.tool_id = Some(ToolId(id));
                o.setup_id = Some(SetupId(1));
                o.sequence = id as u32;
                o
            };
            let ops = [op(1, kind, 10), op(2, OperationKind::ThreeDFinishing, 11), op(3, OperationKind::Drilling, 10)];
            let ids = |v: &[u64]| v.iter().map(|i| OperationId(*i)).collect::<Vec<_>>();
            assert_eq!(order_operations(&ops), ids(&[2, 3, 1]), "{kind:?}");
            assert_eq!(order_operations_with(&ops, true, &|_| false), ids(&[2, 3, 1]), "{kind:?}");
        }
    }

    /// The floor of a bore is planed after its drilling, also where the
    /// operation before uses the same cutter (2027-01-01: it went first and
    /// met the full hole).
    #[test]
    fn a_bore_is_drilled_before_its_floor() {
        let op = |id: u64, kind: OperationKind, feat: u64, tool: u64| {
            let mut o = CamOperation::base(OperationId(id), kind, "O", FeatureId(feat));
            o.tool_id = Some(ToolId(tool));
            o.setup_id = Some(SetupId(1));
            o.sequence = id as u32;
            o
        };
        let mut floor = op(3, OperationKind::Drilling, 10, 6);
        (floor.helix_bore, floor.bore_floor) = (true, true);
        let ops = [op(1, OperationKind::PocketMilling, 11, 6), op(2, OperationKind::Drilling, 10, 8), floor];
        let ids = |v: &[u64]| v.iter().map(|i| OperationId(*i)).collect::<Vec<_>>();
        assert_eq!(order_operations(&ops), ids(&[1, 2, 3]));
    }

    /// The outer contour: after drilling (as shipped), at the very end with
    /// only the chamfers after it, or placed by its kind (before drilling).
    #[test]
    fn the_outer_contour_goes_where_the_setting_says() {
        let op = |id: u64, kind: OperationKind| {
            let mut o = CamOperation::base(OperationId(id), kind, "O", FeatureId(10 + id));
            o.tool_id = Some(ToolId(id));
            o.setup_id = Some(SetupId(1));
            o.sequence = id as u32;
            o
        };
        let ops = [
            op(1, OperationKind::FaceMilling),
            op(2, OperationKind::PocketMilling),
            op(3, OperationKind::ContourMilling),
            op(4, OperationKind::Drilling),
            op(5, OperationKind::Engraving),
            op(6, OperationKind::Chamfering),
            op(7, OperationKind::ThreadMilling),
        ];
        let outer = |o: &CamOperation| o.id == OperationId(3);
        let ids = |v: &[u64]| v.iter().map(|i| OperationId(*i)).collect::<Vec<_>>();
        let order = |w| order_operations_ex(&ops, false, &outer, w, &|_, _| false, &|_| WHOLE_STOCK);
        assert_eq!(order(OuterContourOrder::AfterDrilling), ids(&[1, 2, 4, 3, 5, 7, 6]));
        assert_eq!(order(OuterContourOrder::Last), ids(&[1, 2, 4, 5, 7, 3, 6]));
        assert_eq!(order(OuterContourOrder::Free), ids(&[1, 2, 3, 4, 5, 7, 6]));
        // The user's own order keeps the rule: engraving after the contour
        // is refused with its reason when the contour is to come last.
        let last = build_edges_ex(&ops, &outer, OuterContourOrder::Last, &|_, _| false, &|_| WHOLE_STOCK);
        assert!(last.iter().any(|e| e.prerequisite == OperationId(5) && e.dependent == OperationId(3) && e.reason == R_OUTER_LAST));
        assert!(!last.iter().any(|e| e.prerequisite == OperationId(6) && e.dependent == OperationId(3)));
        let free = build_edges_ex(&ops, &outer, OuterContourOrder::Free, &|_, _| false, &|_| WHOLE_STOCK);
        assert!(!free.iter().any(|e| e.dependent == OperationId(3) && matches!(e.reason, R_OUTER | R_OUTER_LAST)));
    }

    #[test]
    fn facing_before_pocket_same_setup() {
        let mut face = CamOperation::base(
            OperationId(1),
            OperationKind::FaceMilling,
            "F",
            FeatureId(10),
        );
        face.setup_id = Some(SetupId(1));
        let mut pocket = CamOperation::base(
            OperationId(2),
            OperationKind::PocketMilling,
            "P",
            FeatureId(11),
        );
        pocket.setup_id = Some(SetupId(1));
        let order = order_operations(&[pocket.clone(), face.clone()]);
        assert_eq!(order, vec![OperationId(1), OperationId(2)]);
    }

    #[test]
    fn rough_before_finish_same_feature() {
        let mut rough = CamOperation::base(
            OperationId(1),
            OperationKind::PocketMilling,
            "R",
            FeatureId(5),
        );
        rough.rough_finish = RoughFinish::Rough;
        let mut finish = CamOperation::base(
            OperationId(2),
            OperationKind::PocketMilling,
            "F",
            FeatureId(5),
        );
        finish.rough_finish = RoughFinish::Finish;
        let order = order_operations(&[finish, rough]);
        assert_eq!(order[0], OperationId(1));
        assert_eq!(order[1], OperationId(2));
    }

    /// Pockets with one tool lying left, right, left, right are cut left then
    /// right; the tool changes and a pocket within a pocket keep their order.
    #[test]
    fn operations_with_one_tool_take_short_ways() {
        // id, tool, x, half width; y = 0.
        let list = [(1, 8, 0.0, 5.0), (2, 8, 100.0, 5.0), (3, 8, 20.0, 5.0), (4, 8, 80.0, 5.0), (5, 12, 0.0, 5.0), (6, 12, 60.0, 5.0)];
        let ops: Vec<CamOperation> = list
            .iter()
            .map(|&(id, tool, ..)| {
                let mut o = CamOperation::base(OperationId(id), OperationKind::PocketMilling, "O", FeatureId(id));
                (o.tool_id, o.setup_id, o.sequence, o.approach) = (Some(ToolId(tool)), Some(SetupId(1)), id as u32, DVec3::Z);
                o
            })
            .collect();
        let run = |wide: u64, zero: DVec3| {
            let place = |o: &CamOperation| {
                let (id, _, x, r) = list[o.id.0 as usize - 1];
                let r = if id == wide { 30.0 } else { r };
                let (c, h) = (DVec3::new(x, 0.0, 0.0), DVec3::new(r, 5.0, 5.0));
                WorkPlace { at: c, bounds: Some(Aabb { min: c - h, max: c + h }) }
            };
            let mut order = order_operations(&ops);
            shorten_travel(&mut order, &ops, &[], &place, &|_| zero, &|_| WHOLE_STOCK);
            order.iter().map(|o| o.0).collect::<Vec<_>>()
        };
        assert_eq!(run(0, DVec3::ZERO), [1, 3, 4, 2, 5, 6]);
        assert_eq!(run(0, DVec3::X * 110.0), [2, 4, 3, 1, 6, 5]);
        // Pocket 2 reaches over pocket 4: it stays before it.
        assert_eq!(run(2, DVec3::ZERO), [1, 3, 2, 4, 5, 6]);
    }

    /// Equally long ways, off by rounding one way or the other: the order is
    /// the same, the earlier place first. A really shorter way still wins.
    #[test]
    fn rounding_does_not_decide_the_order() {
        // The corners of a square: from each one two others are equally near.
        let at = [DVec3::ZERO, DVec3::X * 50.0, DVec3::Y * 50.0, DVec3::new(50.0, 50.0, 0.0)];
        let free = vec![Vec::new(); 4];
        let tour = |off: [f64; 4]| {
            let p = |i: usize| at[i] * (1.0 + off[i]);
            short_tour(&free, 0, &|b| (p(b) - DVec3::new(25.0, 25.0, 0.0)).length(), &|a, b| (p(a) - p(b)).length())
        };
        let exact = tour([0.0; 4]);
        assert_eq!(exact, [0, 1, 3, 2]);
        for i in 0..4 {
            for d in [-1e-12, 1e-12, -1e-7, 1e-7] {
                let mut off = [0.0; 4];
                off[i] = d;
                assert_eq!(tour(off), exact, "place {i} off by {d}");
            }
        }
        // Place 2 nearer by 0.05 mm than place 1: taken first.
        assert_eq!(tour([0.0, 0.0, -1e-3, 0.0])[..2], [2, 0]);
    }

    /// Letters round a shaft (2026-12-24): sorted like the rest although they
    /// overlap seen from above.
    #[test]
    fn wrapped_letters_take_short_ways() {
        for kind in [OperationKind::Wrapping, OperationKind::WrappedVCarving] {
            let u = [0.0, 100.0, 20.0, 80.0];
            let ops: Vec<CamOperation> = (0..4)
                .map(|i| {
                    let mut o = CamOperation::base(OperationId(i + 1), kind, "O", FeatureId(i + 1));
                    (o.tool_id, o.setup_id, o.sequence) = (Some(ToolId(1)), Some(SetupId(1)), i as u32);
                    o
                })
                .collect();
            let place = |o: &CamOperation| WorkPlace { at: DVec3::X * u[o.id.0 as usize - 1], bounds: None };
            let mut order = order_operations(&ops);
            shorten_travel(&mut order, &ops, &[], &place, &|_| DVec3::ZERO, &|_| WHOLE_STOCK);
            assert_eq!(order.iter().map(|o| o.0).collect::<Vec<_>>(), [1, 3, 4, 2], "{kind:?}");
        }
    }
}

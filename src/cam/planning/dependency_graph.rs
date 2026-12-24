//! Operation dependency ordering (rough before finish, facing before pockets, …).

use crate::cam::operations::{CamOperation, OperationKind, RoughFinish, RoughRegion};
use crate::scene::object_id::OperationId;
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
        // One operation cuts the whole plate.
        OperationKind::PlasmaCutting => 3,
        // In the finished mantle, as engraving.
        OperationKind::Wrapping | OperationKind::WrappedVCarving => 5,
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

/// Dependency edges: same-feature rough→finish; facing before pocket/contour/slot on
/// the same setup; drilling after the operations that change the surface it starts on
/// (facing, clearing, pockets, slots, 3D finishing), not after contours. `outer`:
/// operations on the part's outer contour — they come after drilling (the part is
/// still held fully); `outer_order` [`OuterContourOrder::Last`] puts them
/// after all but the chamfers, [`OuterContourOrder::Free`] drops the rule.
/// `drill_first(drill, pocket)`: a bore on that
/// pocket's wall (accepted 2026-12-06) — drilled before the pocket, the
/// usual „pocket before drilling“ is reversed for that pair only.
pub fn build_edges_ex(
    ops: &[CamOperation],
    outer: &dyn Fn(&CamOperation) -> bool,
    outer_order: OuterContourOrder,
    drill_first: &dyn Fn(&CamOperation, &CamOperation) -> bool,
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
                    && matches!(f.kind, OperationKind::Reaming | OperationKind::Tapping | OperationKind::ThreadMilling)
                {
                    edges.push(DependencyEdge { prerequisite: d.id, dependent: f.id, reason: R_CORE_HOLE });
                }
            }
            // 3D-Restschlichten: after the finishing whose rest it takes.
            for (f, r) in [(a, b), (b, a)] {
                if f.feature_id == r.feature_id && f.kind == OperationKind::ThreeDFinishing && !f.rest_finish && r.rest_finish {
                    edges.push(DependencyEdge { prerequisite: f.id, dependent: r.id, reason: R_REST_FINISH });
                }
            }
            // The stock over the mantle before the grooves in it (they start
            // at the finished mantle).
            for (m, w) in [(a, b), (b, a)] {
                if m.kind == OperationKind::MantleClearing && matches!(w.kind, OperationKind::Wrapping | OperationKind::WrappedVCarving) {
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
    order_operations_ex(ops, manual, outer, OuterContourOrder::default(), &|_, _| false)
}

/// [`order_operations_with`] with the bores drilled before their pocket
/// (see [`build_edges_ex`]).
pub fn order_operations_ex(
    ops: &[CamOperation],
    manual: bool,
    outer: &dyn Fn(&CamOperation) -> bool,
    outer_order: OuterContourOrder,
    drill_first: &dyn Fn(&CamOperation, &CamOperation) -> bool,
) -> Vec<OperationId> {
    let enabled: Vec<&CamOperation> = ops.iter().filter(|o| o.enabled).collect();
    let edges = build_edges_ex(ops, outer, outer_order, drill_first);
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
            (if manual { 0 } else { priority(o) }, o.sequence, id.0)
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
                let p = priority(by_id[&ready[0]]);
                ready
                    .iter()
                    .position(|id| priority(by_id[id]) == p && by_id[id].tool_id == Some(t))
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
            (if manual { 0 } else { priority(o) }, o.sequence, id.0)
        });
        out.extend(rest);
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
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
        assert_eq!(order_operations_ex(&ops, false, &|_| false, OuterContourOrder::default(), &wall), ids(&[1, 5, 2, 6]));
        assert_eq!(order_operations(&ops), ids(&[1, 2, 5, 6]));
        let edges = build_edges_ex(&ops, &|_| false, OuterContourOrder::default(), &wall);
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
        let order = |w| order_operations_ex(&ops, false, &outer, w, &|_, _| false);
        assert_eq!(order(OuterContourOrder::AfterDrilling), ids(&[1, 2, 4, 3, 5, 7, 6]));
        assert_eq!(order(OuterContourOrder::Last), ids(&[1, 2, 4, 5, 7, 3, 6]));
        assert_eq!(order(OuterContourOrder::Free), ids(&[1, 2, 3, 4, 5, 7, 6]));
        // The user's own order keeps the rule: engraving after the contour
        // is refused with its reason when the contour is to come last.
        let last = build_edges_ex(&ops, &outer, OuterContourOrder::Last, &|_, _| false);
        assert!(last.iter().any(|e| e.prerequisite == OperationId(5) && e.dependent == OperationId(3) && e.reason == R_OUTER_LAST));
        assert!(!last.iter().any(|e| e.prerequisite == OperationId(6) && e.dependent == OperationId(3)));
        let free = build_edges_ex(&ops, &outer, OuterContourOrder::Free, &|_, _| false);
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
}

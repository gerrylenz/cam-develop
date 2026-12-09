//! Adaptive octree over remaining stock (Phase 24 / Phase 10 / Phase 11.1–11.2).
//!
//! # Architecture (Variant A)
//!
//! - Built as a **derived** structure from authoritative [`RestVolume3D`] occupancy
//!   (`occupied[]`) or from a HeightField SDF (legacy overlay path).
//! - Does **not** mutate material state and is not a second material truth.
//! - RestVolume3D path classifies nodes by **all overlapping source cells**.
//! - Optional **2:1 face balance** after occupancy builds (`Result` on non-convergence).
//! - Midplane convention: `point >= center` selects the high child on each axis.
//! - Root AABB containment is inclusive on all faces.

use crate::cam::geometry_prep::{SignedDistanceField};
#[cfg(test)]
use crate::cam::geometry_prep::{SpatialVolume};
use crate::cam::heightfield::HeightField;
use crate::cam::rest_volume3d::RestVolume3D;
use crate::geometry::bounding_box::Aabb;
use glam::{DVec3, dvec3};
use std::collections::HashMap;
use std::time::Instant;

/// Stable index into [`AdaptiveOctree::nodes`] (deterministic allocation order).
pub type NodeId = u32;

/// Homogeneous leaf states, Mixed for internals or unresolved max-depth leaves.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NodeState {
    Empty,
    Full,
    /// Internal node with children, **or** a max-depth leaf that could not be
    /// resolved to Full/Empty. Mixed is never silently coerced to Full/Empty
    /// on the occupancy path (Phase 11.2).
    Mixed,
}

/// Exact material answer (Phase 11.3). Always mirrors [`RestVolume3D`] authority.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg(test)]
pub enum MaterialOccupancy {
    Occupied,
    Empty,
}

/// How an exact query was resolved.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg(test)]
pub enum MaterialQuerySource {
    /// Leaf classified Full — safe abbreviation.
    OctreeFull,
    /// Leaf classified Empty — safe abbreviation.
    OctreeEmpty,
    /// Leaf Mixed (or unsafe edge) — answered via [`RestVolume3D`].
    RestVolumeFallback,
    /// Point outside octree root / RestVolume domain.
    OutsideRoot,
}

/// Result of [`AdaptiveOctree::query_material_exact`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg(test)]
pub struct MaterialQueryResult {
    pub material: MaterialOccupancy,
    pub source: MaterialQuerySource,
    pub leaf: Option<NodeId>,
}

#[cfg(test)]
impl MaterialQueryResult {
    #[cfg(test)]
    pub fn is_occupied(&self) -> bool {
        self.material == MaterialOccupancy::Occupied
    }
}

/// Counters for exact-query performance (Phase 11.3).
#[derive(Debug, Clone, Default)]
#[cfg(test)]
pub struct ExactQueryStats {
    pub total: usize,
    pub full_shortcuts: usize,
    pub empty_shortcuts: usize,
    pub mixed_fallbacks: usize,
    pub outside_root: usize,
    pub total_ns: u128,
    pub max_ns: u128,
    /// Reservoir of recent sample times for p95 (capped).
    samples_ns: Vec<u64>,
}

#[cfg(test)]
impl ExactQueryStats {
    #[cfg(test)]
    pub fn record(&mut self, ns: u128, source: MaterialQuerySource) {
        self.total += 1;
        self.total_ns = self.total_ns.saturating_add(ns);
        self.max_ns = self.max_ns.max(ns);
        match source {
            MaterialQuerySource::OctreeFull => self.full_shortcuts += 1,
            MaterialQuerySource::OctreeEmpty => self.empty_shortcuts += 1,
            MaterialQuerySource::RestVolumeFallback => self.mixed_fallbacks += 1,
            MaterialQuerySource::OutsideRoot => self.outside_root += 1,
        }
        if self.samples_ns.len() < 10_000 {
            self.samples_ns.push(ns.min(u64::MAX as u128) as u64);
        }
    }

    #[cfg(test)]
    pub fn mean_ns(&self) -> f64 {
        if self.total == 0 {
            return 0.0;
        }
        self.total_ns as f64 / self.total as f64
    }

    #[cfg(test)]
    pub fn p95_ns(&self) -> u64 {
        if self.samples_ns.is_empty() {
            return 0;
        }
        let mut v = self.samples_ns.clone();
        v.sort_unstable();
        let i = ((v.len() as f64) * 0.95).floor() as usize;
        v[i.min(v.len() - 1)]
    }
}

/// Arena node (Phase 11.1 / 11.2).
#[derive(Debug, Clone)]
#[cfg_attr(not(test), allow(dead_code))]
pub struct AdaptiveNode {
    pub bounds: Aabb,
    pub depth: u8,
    pub state: NodeState,
    pub children: Option<[NodeId; 8]>,
    pub parent: Option<NodeId>,
    /// Display / legacy-query hint only.
    ///
    /// - `Full` → true, `Empty` → false
    /// - `Mixed` leaf → true (conservative: may contain material)
    ///
    /// **Never** interpret `occupied == true` as proof of [`NodeState::Full`].
    /// Authoritative material is always [`RestVolume3D::occupied`].
    pub occupied: bool,
    /// Face neighbors: +X, −X, +Y, −Y, +Z, −Z (possibly many per face).
    pub face_neighbors: [Vec<NodeId>; 6],
}

fn empty_face_neighbors() -> [Vec<NodeId>; 6] {
    [
        Vec::new(),
        Vec::new(),
        Vec::new(),
        Vec::new(),
        Vec::new(),
        Vec::new(),
    ]
}

/// Face-2:1 balance failed to clear all violations within the pass limit.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct BalanceError {
    pub remaining_violations: usize,
    pub passes: u32,
    pub max_depth_delta: u8,
}

/// Successful balance summary.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct BalanceReport {
    pub subdivisions: usize,
    pub passes: u32,
    pub violations_before: usize,
    pub violations_after: usize,
    pub max_depth_delta_after: u8,
}

/// Build / memory metrics (derived structure only — not authoritative occupancy).
#[derive(Debug, Clone, Default)]
pub struct OctreeBuildMetrics {
    pub build_ms: f64,
    pub balance_ms: f64,
    pub link_ms: f64,
    pub node_count: usize,
    pub leaf_count: usize,
    pub occupied_leaves: usize,
    pub leaf_full: usize,
    pub leaf_empty: usize,
    pub leaf_mixed: usize,
    pub internal_nodes: usize,
    pub max_depth_reached: u8,
    pub balance_subdivisions: usize,
    /// Face-2:1 violation **count** before balance (independent geometric pairs).
    pub face_2to1_violations_before: usize,
    /// Face-2:1 violation **count** after balance (acceptance target: 0).
    pub face_2to1_violations_after: usize,
    pub face_neighbor_refs: usize,
    pub link_candidates_checked: usize,
    pub link_pairs_found: usize,
    /// Capacity-based estimate of node arena (not exact heap).
    pub m_nodes: usize,
    pub m_face_neighbor_capacity: usize,
    pub m_other_owned_buffers: usize,
    pub m_octree_estimated: usize,
    pub authoritative_occ_bytes: usize,
    pub m_total_estimated: usize,
    /// Legacy alias: same as `m_octree_estimated`.
    pub approx_octree_bytes: usize,
    pub source_cells: usize,
    pub balanced_2to1: bool,
}

#[derive(Debug, Clone)]
#[cfg_attr(not(test), allow(dead_code))]
pub struct AdaptiveOctree {
    pub aabb: Aabb,
    pub max_depth: u8,
    nodes: Vec<AdaptiveNode>,
    root: NodeId,
    pub leaf_count: usize,
    pub occupied_leaves: usize,
    pub generation: u64,
    pub metrics: OctreeBuildMetrics,
    /// Set when requested 2:1 balance did not converge.
    pub balance_error: Option<BalanceError>,
}

impl AdaptiveOctree {
    /// Build from height-field SDF. `max_depth` clamped to 2…7.
    ///
    /// Uses 3³ SDF sampling (legacy). Prefer [`Self::from_rest_volume3d`] when a
    /// RestVolume3D is available — that path proves Full/Empty from occupancy.
    pub fn from_heightfield(hf: &HeightField, max_depth: u8) -> Self {
        let t0 = Instant::now();
        let max_depth = max_depth.clamp(2, 7);
        let mut tree = Self::empty(hf.world_aabb(), max_depth);
        tree.generation = 1;
        let root = tree.alloc_node(AdaptiveNode {
            bounds: hf.world_aabb(),
            depth: 0,
            state: NodeState::Mixed,
            children: None,
            parent: None,
            occupied: false,
            face_neighbors: empty_face_neighbors(),
        });
        tree.root = root;
        tree.build_sdf_recursive(hf, root, max_depth);
        tree.recount_leaves();
        let _ = tree.link_face_neighbors();
        tree.metrics.build_ms = t0.elapsed().as_secs_f64() * 1000.0;
        tree.metrics.balanced_2to1 = false;
        tree.fill_metrics();
        tree
    }

    /// Build from Phase-10 world [`RestVolume3D`] with 2:1 face balance.
    ///
    /// On balance non-convergence the tree is still returned but
    /// [`Self::balance_error`] is `Some` and `metrics.balanced_2to1` is false —
    /// callers must not treat it as validated-balanced.
    pub fn from_rest_volume3d(vol: &RestVolume3D, max_depth: u8) -> Self {
        Self::from_rest_volume3d_ex(vol, max_depth, true)
    }

    /// Like [`Self::from_rest_volume3d`] with optional 2:1 balance.
    pub fn from_rest_volume3d_ex(vol: &RestVolume3D, max_depth: u8, balance_2to1: bool) -> Self {
        let t0 = Instant::now();
        let max_depth = max_depth.clamp(2, 9);
        let mut tree = Self::empty(vol.bounds, max_depth);
        tree.generation = 1;
        tree.metrics.source_cells = vol.nx * vol.ny * vol.nz;
        tree.metrics.authoritative_occ_bytes = vol.approx_memory_bytes();
        let root = tree.alloc_node(AdaptiveNode {
            bounds: vol.bounds,
            depth: 0,
            state: NodeState::Mixed,
            children: None,
            parent: None,
            occupied: false,
            face_neighbors: empty_face_neighbors(),
        });
        tree.root = root;
        tree.build_occupancy_recursive(vol, root, max_depth);
        tree.recount_leaves();
        let build_ms = t0.elapsed().as_secs_f64() * 1000.0;

        let t_bal = Instant::now();
        if balance_2to1 {
            match tree.enforce_face_balance_2to1(vol, max_depth) {
                Ok(rep) => {
                    tree.metrics.balance_subdivisions = rep.subdivisions;
                    tree.metrics.face_2to1_violations_before = rep.violations_before;
                    tree.metrics.face_2to1_violations_after = rep.violations_after;
                    tree.metrics.balanced_2to1 = true;
                    tree.balance_error = None;
                }
                Err(err) => {
                    tree.metrics.face_2to1_violations_after = err.remaining_violations;
                    tree.metrics.balanced_2to1 = false;
                    tree.balance_error = Some(err);
                }
            }
            tree.recount_leaves();
        } else {
            let _ = tree.link_face_neighbors();
            tree.metrics.face_2to1_violations_before = tree.count_face_2to1_violations();
            tree.metrics.face_2to1_violations_after = tree.metrics.face_2to1_violations_before;
            tree.metrics.balanced_2to1 = false;
        }
        let balance_ms = t_bal.elapsed().as_secs_f64() * 1000.0;

        let t_link = Instant::now();
        let _ = tree.link_face_neighbors();
        let link_ms = t_link.elapsed().as_secs_f64() * 1000.0;

        tree.metrics.build_ms = build_ms;
        tree.metrics.balance_ms = balance_ms;
        tree.metrics.link_ms = link_ms;
        tree.fill_metrics();
        tree
    }

    fn empty(aabb: Aabb, max_depth: u8) -> Self {
        Self {
            aabb,
            max_depth,
            nodes: Vec::new(),
            root: 0,
            leaf_count: 0,
            occupied_leaves: 0,
            generation: 0,
            metrics: OctreeBuildMetrics::default(),
            balance_error: None,
        }
    }

    fn alloc_node(&mut self, node: AdaptiveNode) -> NodeId {
        let id = self.nodes.len() as NodeId;
        self.nodes.push(node);
        id
    }

    #[cfg(test)]
    pub fn node(&self, id: NodeId) -> &AdaptiveNode {
        &self.nodes[id as usize]
    }

    pub fn node_count(&self) -> usize {
        self.nodes.len()
    }

    #[cfg(test)]
    pub fn root_id(&self) -> NodeId {
        self.root
    }

    #[cfg(test)]
    pub fn nodes(&self) -> &[AdaptiveNode] {
        &self.nodes
    }

    #[cfg(test)]
    pub fn is_balance_validated(&self) -> bool {
        self.metrics.balanced_2to1 && self.balance_error.is_none()
    }

    fn build_occupancy_recursive(&mut self, vol: &RestVolume3D, id: NodeId, max_depth: u8) {
        let depth = self.nodes[id as usize].depth;
        let bounds = self.nodes[id as usize].bounds;
        let class = classify_from_occupancy(vol, &bounds);
        match class {
            NodeState::Empty => {
                let n = &mut self.nodes[id as usize];
                n.state = NodeState::Empty;
                n.occupied = false;
                n.children = None;
            }
            NodeState::Full => {
                let n = &mut self.nodes[id as usize];
                n.state = NodeState::Full;
                n.occupied = true;
                n.children = None;
            }
            NodeState::Mixed => {
                if depth >= max_depth {
                    // Phase 11.2: keep Mixed — do not coerce to Full/Empty.
                    let n = &mut self.nodes[id as usize];
                    n.state = NodeState::Mixed;
                    n.occupied = true; // conservative display hint only
                    n.children = None;
                    return;
                }
                let child_bounds = octants_partition(&bounds);
                let mut child_ids = [0u32; 8];
                for (i, cb) in child_bounds.iter().enumerate() {
                    let cid = self.alloc_node(AdaptiveNode {
                        bounds: *cb,
                        depth: depth + 1,
                        state: NodeState::Mixed,
                        children: None,
                        parent: Some(id),
                        occupied: false,
                        face_neighbors: empty_face_neighbors(),
                    });
                    child_ids[i] = cid;
                }
                self.nodes[id as usize].state = NodeState::Mixed;
                self.nodes[id as usize].occupied = false;
                self.nodes[id as usize].children = Some(child_ids);
                for &cid in &child_ids {
                    self.build_occupancy_recursive(vol, cid, max_depth);
                }
            }
        }
    }

    fn build_sdf_recursive(&mut self, sdf: &impl SignedDistanceField, id: NodeId, max_depth: u8) {
        let depth = self.nodes[id as usize].depth;
        let bounds = self.nodes[id as usize].bounds;
        let class = classify_from_sdf_samples(sdf, &bounds);
        match class {
            NodeState::Empty => {
                let n = &mut self.nodes[id as usize];
                n.state = NodeState::Empty;
                n.occupied = false;
                n.children = None;
            }
            NodeState::Full => {
                let n = &mut self.nodes[id as usize];
                n.state = NodeState::Full;
                n.occupied = true;
                n.children = None;
            }
            NodeState::Mixed => {
                if depth >= max_depth {
                    // Legacy HF path: resolve by center sample (not occupancy authority).
                    let occ = sdf.sample(bounds.center()) <= 0.0;
                    let n = &mut self.nodes[id as usize];
                    n.state = if occ {
                        NodeState::Full
                    } else {
                        NodeState::Empty
                    };
                    n.occupied = occ;
                    n.children = None;
                    return;
                }
                let child_bounds = octants_partition(&bounds);
                let mut child_ids = [0u32; 8];
                for (i, cb) in child_bounds.iter().enumerate() {
                    let cid = self.alloc_node(AdaptiveNode {
                        bounds: *cb,
                        depth: depth + 1,
                        state: NodeState::Mixed,
                        children: None,
                        parent: Some(id),
                        occupied: false,
                        face_neighbors: empty_face_neighbors(),
                    });
                    child_ids[i] = cid;
                }
                self.nodes[id as usize].state = NodeState::Mixed;
                self.nodes[id as usize].children = Some(child_ids);
                for &cid in &child_ids {
                    self.build_sdf_recursive(sdf, cid, max_depth);
                }
            }
        }
    }

    fn recount_leaves(&mut self) {
        let mut leaves = 0usize;
        let mut occ = 0usize;
        let mut max_d = 0u8;
        let mut internal = 0usize;
        let mut full = 0usize;
        let mut empty = 0usize;
        let mut mixed = 0usize;
        for n in &self.nodes {
            max_d = max_d.max(n.depth);
            if n.children.is_some() {
                internal += 1;
            } else {
                leaves += 1;
                if n.occupied {
                    occ += 1;
                }
                match n.state {
                    NodeState::Full => full += 1,
                    NodeState::Empty => empty += 1,
                    NodeState::Mixed => mixed += 1,
                }
            }
        }
        self.leaf_count = leaves;
        self.occupied_leaves = occ;
        self.metrics.leaf_count = leaves;
        self.metrics.occupied_leaves = occ;
        self.metrics.leaf_full = full;
        self.metrics.leaf_empty = empty;
        self.metrics.leaf_mixed = mixed;
        self.metrics.internal_nodes = internal;
        self.metrics.max_depth_reached = max_d;
        self.metrics.node_count = self.nodes.len();
    }

    fn fill_metrics(&mut self) {
        self.metrics.node_count = self.nodes.len();
        self.metrics.leaf_count = self.leaf_count;
        self.metrics.occupied_leaves = self.occupied_leaves;
        let (m_nodes, m_face, m_other, m_oct) = self.estimate_memory_parts();
        self.metrics.m_nodes = m_nodes;
        self.metrics.m_face_neighbor_capacity = m_face;
        self.metrics.m_other_owned_buffers = m_other;
        self.metrics.m_octree_estimated = m_oct;
        self.metrics.approx_octree_bytes = m_oct;
        self.metrics.m_total_estimated = self.metrics.authoritative_occ_bytes.saturating_add(m_oct);
        let mut refs = 0usize;
        for n in &self.nodes {
            for f in &n.face_neighbors {
                refs += f.len();
            }
        }
        self.metrics.face_neighbor_refs = refs;
    }

    /// Capacity-based memory parts (allocator overhead not included).
    pub fn estimate_memory_parts(&self) -> (usize, usize, usize, usize) {
        let m_nodes = self.nodes.capacity() * std::mem::size_of::<AdaptiveNode>();
        let mut m_face = 0usize;
        for n in &self.nodes {
            for f in &n.face_neighbors {
                m_face += f.capacity() * std::mem::size_of::<NodeId>();
            }
        }
        let m_other = 0usize;
        let m_oct = m_nodes + m_face + m_other + std::mem::size_of::<Self>();
        (m_nodes, m_face, m_other, m_oct)
    }

    /// Subdivide coarser face-adjacent leaves until |depth_a − depth_b| ≤ 1.
    pub fn enforce_face_balance_2to1(
        &mut self,
        vol: &RestVolume3D,
        max_depth: u8,
    ) -> Result<BalanceReport, BalanceError> {
        self.enforce_face_balance_2to1_passes(vol, max_depth, 256)
    }

    /// Like [`Self::enforce_face_balance_2to1`] with an explicit pass cap
    /// (testable non-convergence when `max_passes` is too small).
    pub fn enforce_face_balance_2to1_passes(
        &mut self,
        vol: &RestVolume3D,
        max_depth: u8,
        max_passes: u32,
    ) -> Result<BalanceReport, BalanceError> {
        let max_passes = max_passes.max(1);
        self.link_face_neighbors();
        let violations_before = self.count_face_2to1_violations();
        let mut subdivisions = 0usize;
        let mut passes_done = 0u32;

        for pass in 0..max_passes {
            passes_done = pass + 1;
            self.link_face_neighbors();
            let to_split = self.collect_balance_split_candidates(max_depth);
            if to_split.is_empty() {
                let after = self.count_face_2to1_violations();
                let max_d = self.max_face_depth_delta();
                if after == 0 {
                    return Ok(BalanceReport {
                        subdivisions,
                        passes: passes_done,
                        violations_before,
                        violations_after: 0,
                        max_depth_delta_after: max_d,
                    });
                }
                // No split candidates but violations remain.
                return Err(BalanceError {
                    remaining_violations: after,
                    passes: passes_done,
                    max_depth_delta: max_d,
                });
            }
            for id in to_split {
                if self.nodes[id as usize].children.is_some() {
                    continue;
                }
                if self.nodes[id as usize].depth >= max_depth {
                    continue;
                }
                self.subdivide_leaf_from_occupancy(vol, id, max_depth);
                subdivisions += 1;
            }
        }

        self.link_face_neighbors();
        let after = self.count_face_2to1_violations();
        let max_d = self.max_face_depth_delta();
        if after == 0 {
            Ok(BalanceReport {
                subdivisions,
                passes: passes_done,
                violations_before,
                violations_after: 0,
                max_depth_delta_after: max_d,
            })
        } else {
            Err(BalanceError {
                remaining_violations: after,
                passes: passes_done,
                max_depth_delta: max_d,
            })
        }
    }

    /// Leaves that must split — uses productive face_neighbors lists.
    fn collect_balance_split_candidates(&self, max_depth: u8) -> Vec<NodeId> {
        let mut to_split: Vec<NodeId> = Vec::new();
        for (i, n) in self.nodes.iter().enumerate() {
            if n.children.is_some() {
                continue;
            }
            let id = i as NodeId;
            let depth = n.depth;
            for face in &n.face_neighbors {
                for &nid in face {
                    let other = &self.nodes[nid as usize];
                    if other.children.is_some() {
                        continue;
                    }
                    if other.depth > depth + 1 && depth < max_depth {
                        to_split.push(id);
                    }
                    if depth > other.depth + 1 && other.depth < max_depth {
                        to_split.push(nid);
                    }
                }
            }
        }
        to_split.sort_unstable();
        to_split.dedup();
        to_split
    }

    fn subdivide_leaf_from_occupancy(&mut self, vol: &RestVolume3D, id: NodeId, max_depth: u8) {
        let depth = self.nodes[id as usize].depth;
        let bounds = self.nodes[id as usize].bounds;
        let parent_state = self.nodes[id as usize].state;
        let child_bounds = octants_partition(&bounds);
        let mut child_ids = [0u32; 8];
        for (i, cb) in child_bounds.iter().enumerate() {
            let class = match parent_state {
                NodeState::Full => NodeState::Full,
                NodeState::Empty => NodeState::Empty,
                NodeState::Mixed => classify_from_occupancy(vol, cb),
            };
            let (state, occupied) = match class {
                NodeState::Empty => (NodeState::Empty, false),
                NodeState::Full => (NodeState::Full, true),
                // Phase 11.2: Mixed at depth cap stays Mixed.
                NodeState::Mixed if depth + 1 >= max_depth => (NodeState::Mixed, true),
                NodeState::Mixed => (NodeState::Mixed, false),
            };
            let cid = self.alloc_node(AdaptiveNode {
                bounds: *cb,
                depth: depth + 1,
                state,
                children: None,
                parent: Some(id),
                occupied,
                face_neighbors: empty_face_neighbors(),
            });
            child_ids[i] = cid;
            if state == NodeState::Mixed && depth + 1 < max_depth {
                self.build_occupancy_recursive(vol, cid, max_depth);
            }
        }
        let n = &mut self.nodes[id as usize];
        n.state = NodeState::Mixed;
        n.occupied = false;
        n.children = Some(child_ids);
        n.face_neighbors = empty_face_neighbors();
    }

    /// Link face-adjacent leaves via scale-tolerant AABB geometry + spatial buckets.
    ///
    /// Returns `(candidates_checked, pairs_found)`.
    pub fn link_face_neighbors(&mut self) -> (usize, usize) {
        for n in &mut self.nodes {
            n.face_neighbors = empty_face_neighbors();
        }
        let leaf_ids: Vec<NodeId> = self
            .nodes
            .iter()
            .enumerate()
            .filter(|(_, n)| n.children.is_none())
            .map(|(i, _)| i as NodeId)
            .collect();
        if leaf_ids.is_empty() {
            self.metrics.link_candidates_checked = 0;
            self.metrics.link_pairs_found = 0;
            return (0, 0);
        }

        let mut min_ext = f64::INFINITY;
        for &id in &leaf_ids {
            let s = self.nodes[id as usize].bounds.size();
            min_ext = min_ext.min(s.x).min(s.y).min(s.z);
        }
        if !min_ext.is_finite() || min_ext <= 0.0 {
            min_ext = self.aabb.size().max_element().max(1e-6) / 8.0;
        }
        let cell = min_ext.max(1e-12);
        let origin = self.aabb.min;

        let mut buckets: HashMap<(i32, i32, i32), Vec<NodeId>> = HashMap::new();
        for &id in &leaf_ids {
            let bb = self.nodes[id as usize].bounds;
            let (i0, j0, k0) = grid_index(bb.min, origin, cell);
            let (i1, j1, k1) = grid_index(bb.max, origin, cell);
            for k in k0..=k1 {
                for j in j0..=j1 {
                    for i in i0..=i1 {
                        buckets.entry((i, j, k)).or_default().push(id);
                    }
                }
            }
        }

        let mut checked = 0usize;
        let mut pairs = 0usize;
        let mut seen_pairs: HashMap<(NodeId, NodeId), ()> = HashMap::new();

        for &id in &leaf_ids {
            let bb = self.nodes[id as usize].bounds;
            let pad = face_contact_eps_for_bounds(&bb, &bb) * 4.0 + cell * 0.5;
            let (i0, j0, k0) = grid_index(bb.min - DVec3::splat(pad), origin, cell);
            let (i1, j1, k1) = grid_index(bb.max + DVec3::splat(pad), origin, cell);
            let mut candidates: Vec<NodeId> = Vec::new();
            for k in k0..=k1 {
                for j in j0..=j1 {
                    for i in i0..=i1 {
                        if let Some(v) = buckets.get(&(i, j, k)) {
                            candidates.extend(v.iter().copied());
                        }
                    }
                }
            }
            candidates.sort_unstable();
            candidates.dedup();
            for &oid in &candidates {
                if oid <= id {
                    continue;
                }
                checked += 1;
                let ob = self.nodes[oid as usize].bounds;
                if let Some((fa, fb)) = face_adjacency(&bb, &ob) {
                    let key = (id, oid);
                    if seen_pairs.insert(key, ()).is_some() {
                        continue;
                    }
                    pairs += 1;
                    self.nodes[id as usize].face_neighbors[fa as usize].push(oid);
                    self.nodes[oid as usize].face_neighbors[fb as usize].push(id);
                }
            }
        }

        for n in &mut self.nodes {
            for f in &mut n.face_neighbors {
                f.sort_unstable();
                f.dedup();
            }
        }

        self.metrics.link_candidates_checked = checked;
        self.metrics.link_pairs_found = pairs;
        (checked, pairs)
    }

    /// Count face-2:1 violations using productive neighbor lists (after link).
    pub fn count_face_2to1_violations(&self) -> usize {
        let mut count = 0usize;
        let mut seen = HashMap::new();
        for (i, n) in self.nodes.iter().enumerate() {
            if n.children.is_some() {
                continue;
            }
            let id = i as NodeId;
            for face in &n.face_neighbors {
                for &nid in face {
                    let a = id.min(nid);
                    let b = id.max(nid);
                    if seen.insert((a, b), ()).is_some() {
                        continue;
                    }
                    let da = self.nodes[a as usize].depth;
                    let db = self.nodes[b as usize].depth;
                    if da.abs_diff(db) > 1 {
                        count += 1;
                    }
                }
            }
        }
        count
    }

    /// Maximum |depth_a − depth_b| over linked face-adjacent leaf pairs.
    pub fn max_face_depth_delta(&self) -> u8 {
        let mut max_d = 0u8;
        for n in &self.nodes {
            if n.children.is_some() {
                continue;
            }
            for face in &n.face_neighbors {
                for &nid in face {
                    let other = &self.nodes[nid as usize];
                    if other.children.is_some() {
                        continue;
                    }
                    max_d = max_d.max(n.depth.abs_diff(other.depth));
                }
            }
        }
        max_d
    }

    pub fn occupancy_fraction(&self) -> f64 {
        if self.leaf_count == 0 {
            return 0.0;
        }
        self.occupied_leaves as f64 / self.leaf_count as f64
    }

    /// Wireframe edges for leaves that may contain material (`occupied` hint).
    ///
    /// Mixed leaves may appear here; that does **not** mean they are Full.
    pub fn occupied_wire_segments(&self, max_leaves: usize) -> Vec<(DVec3, DVec3)> {
        let mut segs = Vec::new();
        let mut drawn = 0usize;
        self.collect_wires(self.root, &mut segs, &mut drawn, max_leaves);
        segs
    }

    fn collect_wires(
        &self,
        id: NodeId,
        segs: &mut Vec<(DVec3, DVec3)>,
        drawn: &mut usize,
        max_leaves: usize,
    ) {
        if *drawn >= max_leaves {
            return;
        }
        let n = &self.nodes[id as usize];
        if let Some(ch) = n.children {
            for cid in ch {
                self.collect_wires(cid, segs, drawn, max_leaves);
                if *drawn >= max_leaves {
                    return;
                }
            }
        } else if n.occupied {
            // occupied hint only — Mixed leaves may draw; state remains Mixed.
            push_aabb_edges(segs, &n.bounds);
            *drawn += 1;
        }
    }

    /// Conservative broadphase / overlay query (Phase 11.3).
    ///
    /// - `Full` → true
    /// - `Empty` → false
    /// - `Mixed` → true (may contain material; **not** exact)
    /// - outside root → false
    ///
    /// Must not be used as exact material truth. Prefer
    /// [`Self::query_material_exact`] with a [`RestVolume3D`] reference.
    #[cfg(test)]
    pub fn may_contain_material(&self, world_point: DVec3) -> bool {
        match self.find_leaf_id(world_point) {
            None => false,
            Some(id) => match self.nodes[id as usize].state {
                NodeState::Full | NodeState::Mixed => true,
                NodeState::Empty => false,
            },
        }
    }

    /// Exact material query accelerated by the derived octree (Phase 11.3).
    ///
    /// `Full`/`Empty` leaves short-circuit; `Mixed` falls back to
    /// [`RestVolume3D::contains_world`]. Never treats `occupied` hint as Full.
    #[cfg(test)]
    pub fn query_material_exact(
        &self,
        rest_volume: &RestVolume3D,
        world_point: DVec3,
    ) -> MaterialQueryResult {
        self.query_material_exact_stats(rest_volume, world_point, None)
    }

    /// Like [`Self::query_material_exact`] while accumulating [`ExactQueryStats`].
    #[cfg(test)]
    pub fn query_material_exact_stats(
        &self,
        rest_volume: &RestVolume3D,
        world_point: DVec3,
        mut stats: Option<&mut ExactQueryStats>,
    ) -> MaterialQueryResult {
        let t0 = Instant::now();
        let result = self.query_material_exact_inner(rest_volume, world_point);
        if let Some(s) = stats.as_mut() {
            s.record(t0.elapsed().as_nanos(), result.source);
        }
        result
    }

    #[cfg(test)]
    fn query_material_exact_inner(
        &self,
        rest_volume: &RestVolume3D,
        world_point: DVec3,
    ) -> MaterialQueryResult {
        let Some(leaf) = self.find_leaf_id(world_point) else {
            // Outside octree root: RestVolume also reports empty outside domain.
            let occ = rest_volume.contains_world(world_point);
            return MaterialQueryResult {
                material: if occ {
                    MaterialOccupancy::Occupied
                } else {
                    MaterialOccupancy::Empty
                },
                source: MaterialQuerySource::OutsideRoot,
                leaf: None,
            };
        };
        let n = &self.nodes[leaf as usize];
        // On shared faces/edges/corners, RestVolume cell mapping can disagree with
        // midplane leaf assignment — fall back to authority for exact match.
        let on_boundary = point_on_aabb_boundary(world_point, &n.bounds);
        match n.state {
            NodeState::Full if !on_boundary => MaterialQueryResult {
                material: MaterialOccupancy::Occupied,
                source: MaterialQuerySource::OctreeFull,
                leaf: Some(leaf),
            },
            NodeState::Empty if !on_boundary => MaterialQueryResult {
                material: MaterialOccupancy::Empty,
                source: MaterialQuerySource::OctreeEmpty,
                leaf: Some(leaf),
            },
            NodeState::Full | NodeState::Empty | NodeState::Mixed => {
                // Mixed always; Full/Empty on boundary band — RestVolume authority.
                // `occupied` hint is never used for the exact answer.
                let occ = rest_volume.contains_world(world_point);
                MaterialQueryResult {
                    material: if occ {
                        MaterialOccupancy::Occupied
                    } else {
                        MaterialOccupancy::Empty
                    },
                    source: MaterialQuerySource::RestVolumeFallback,
                    leaf: Some(leaf),
                }
            }
        }
    }

    pub fn find_leaf_id(&self, point: DVec3) -> Option<NodeId> {
        if !aabb_contains_inclusive(&self.aabb, point) {
            return None;
        }
        Some(self.find_leaf_id_node(self.root, point))
    }

    fn find_leaf_id_node(&self, id: NodeId, point: DVec3) -> NodeId {
        let n = &self.nodes[id as usize];
        match n.children {
            None => id,
            Some(ch) => {
                let idx = octant_index(&n.bounds, point);
                self.find_leaf_id_node(ch[idx], point)
            }
        }
    }

    /// Determinism fingerprint: leaf count + sorted leaf center/state hash.
    #[cfg(test)]
    pub fn structure_fingerprint(&self) -> u64 {
        let mut leaves: Vec<(u8, i64, i64, i64, u8, u8)> = Vec::new();
        for n in &self.nodes {
            if n.children.is_some() {
                continue;
            }
            let c = n.bounds.center();
            let st = match n.state {
                NodeState::Empty => 0u8,
                NodeState::Full => 1u8,
                NodeState::Mixed => 2u8,
            };
            leaves.push((
                n.depth,
                (c.x * 1e6).round() as i64,
                (c.y * 1e6).round() as i64,
                (c.z * 1e6).round() as i64,
                st,
                n.occupied as u8,
            ));
        }
        leaves.sort_unstable();
        let mut h: u64 = 0xcbf29ce484222325;
        for (d, x, y, z, st, o) in leaves {
            h ^= d as u64;
            h = h.wrapping_mul(0x100000001b3);
            h ^= x as u64;
            h = h.wrapping_mul(0x100000001b3);
            h ^= y as u64;
            h = h.wrapping_mul(0x100000001b3);
            h ^= z as u64;
            h = h.wrapping_mul(0x100000001b3);
            h ^= st as u64;
            h = h.wrapping_mul(0x100000001b3);
            h ^= o as u64;
            h = h.wrapping_mul(0x100000001b3);
        }
        h ^ (self.leaf_count as u64).wrapping_mul(0x9e3779b97f4a7c15)
    }

    /// Every occupied RestVolume3D cell center must map to a leaf with
    /// `occupied` hint true (no material understatement by the derived tree).
    ///
    /// This does **not** require the leaf to be `Full` — Mixed leaves with
    /// `occupied=true` are acceptable.
    #[cfg(test)]
    pub fn occupancy_understate_count(&self, vol: &RestVolume3D) -> usize {
        let mut bad = 0usize;
        for iz in 0..vol.nz {
            for iy in 0..vol.ny {
                for ix in 0..vol.nx {
                    if !vol.is_occupied(ix, iy, iz) {
                        continue;
                    }
                    let p = vol.cell_center(ix, iy, iz);
                    match self.find_leaf_id(p) {
                        Some(id) if self.nodes[id as usize].occupied => {}
                        _ => bad += 1,
                    }
                }
            }
        }
        bad
    }

    /// Count leaves wrongly stored as Full when occupancy reference is Mixed.
    #[cfg(test)]
    pub fn false_full_leaf_count(&self, vol: &RestVolume3D) -> usize {
        let mut bad = 0usize;
        for n in &self.nodes {
            if n.children.is_some() {
                continue;
            }
            if n.state != NodeState::Full {
                continue;
            }
            if classify_from_occupancy(vol, &n.bounds) != NodeState::Full {
                bad += 1;
            }
        }
        bad
    }

    /// Child AABBs of `id` cover parent without gaps/overlaps (interior).
    #[cfg(test)]
    pub fn children_cover_parent(&self, id: NodeId) -> bool {
        let n = &self.nodes[id as usize];
        let Some(ch) = n.children else {
            return true;
        };
        let parent = n.bounds;
        let kids: Vec<Aabb> = ch.iter().map(|&c| self.nodes[c as usize].bounds).collect();
        let mut umin = kids[0].min;
        let mut umax = kids[0].max;
        for k in &kids[1..] {
            umin = umin.min(k.min);
            umax = umax.max(k.max);
        }
        let eps = face_contact_eps_for_bounds(&parent, &parent);
        if (umin - parent.min).abs().max_element() > eps
            || (umax - parent.max).abs().max_element() > eps
        {
            return false;
        }
        for i in 0..8 {
            for j in (i + 1)..8 {
                let a = &kids[i];
                let b = &kids[j];
                let overlap_x = (a.max.x.min(b.max.x) - a.min.x.max(b.min.x)).max(0.0);
                let overlap_y = (a.max.y.min(b.max.y) - a.min.y.max(b.min.y)).max(0.0);
                let overlap_z = (a.max.z.min(b.max.z) - a.min.z.max(b.min.z)).max(0.0);
                if overlap_x * overlap_y * overlap_z > eps * eps * eps {
                    return false;
                }
            }
        }
        true
    }

    #[cfg(test)]
    pub fn validate_partitions(&self) -> bool {
        for (i, n) in self.nodes.iter().enumerate() {
            if n.children.is_some() && !self.children_cover_parent(i as NodeId) {
                return false;
            }
        }
        true
    }

    /// Parent/child consistency, no orphans relative to root, no cycles.
    #[cfg(test)]
    pub fn validate_parent_child_graph(&self) -> bool {
        if self.nodes.is_empty() {
            return false;
        }
        if self.root as usize >= self.nodes.len() {
            return false;
        }
        if self.nodes[self.root as usize].parent.is_some() {
            return false;
        }
        let mut reachable = vec![false; self.nodes.len()];
        let mut stack = vec![self.root];
        while let Some(id) = stack.pop() {
            let i = id as usize;
            if reachable[i] {
                return false; // cycle / revisit
            }
            reachable[i] = true;
            let n = &self.nodes[i];
            if let Some(ch) = n.children {
                for (slot, &cid) in ch.iter().enumerate() {
                    if cid as usize >= self.nodes.len() {
                        return false;
                    }
                    for (s2, &c2) in ch.iter().enumerate() {
                        if s2 != slot && c2 == cid {
                            return false;
                        }
                    }
                    let child = &self.nodes[cid as usize];
                    if child.parent != Some(id) {
                        return false;
                    }
                    stack.push(cid);
                }
            }
        }
        // Every node must be reachable from root (no orphans).
        reachable.iter().all(|&r| r)
    }

    /// Face-neighbor lists are symmetric and IDs valid.
    #[cfg(test)]
    pub fn validate_face_neighbor_symmetry(&self) -> bool {
        let opp = [1u8, 0, 3, 2, 5, 4];
        for (i, n) in self.nodes.iter().enumerate() {
            if n.children.is_some() {
                continue;
            }
            let id = i as NodeId;
            for (fi, face) in n.face_neighbors.iter().enumerate() {
                for &nid in face {
                    if nid as usize >= self.nodes.len() {
                        return false;
                    }
                    let other = &self.nodes[nid as usize];
                    if other.children.is_some() {
                        return false;
                    }
                    let back = &other.face_neighbors[opp[fi] as usize];
                    if !back.contains(&id) {
                        return false;
                    }
                }
            }
        }
        true
    }
}

/// Scale-dependent contact epsilon for two AABBs.
///
/// `eps = max(ABS_FLOOR, REL * scale)` where `scale` covers extents and
/// absolute coordinates. Compensates rounding only.
#[cfg(test)]
pub fn face_contact_eps(a: &Aabb, b: &Aabb) -> f64 {
    face_contact_eps_for_bounds(a, b)
}

fn face_contact_eps_for_bounds(a: &Aabb, b: &Aabb) -> f64 {
    const REL: f64 = 1e-12;
    const ABS_FLOOR: f64 = 1e-15;
    let scale = a
        .size()
        .max_element()
        .max(b.size().max_element())
        .max(a.min.abs().max_element())
        .max(a.max.abs().max_element())
        .max(b.min.abs().max_element())
        .max(b.max.abs().max_element())
        .max(1e-30);
    ABS_FLOOR.max(REL * scale)
}

/// If `a` and `b` share a face with positive area overlap, return
/// `(face_index_on_a, face_index_on_b)` with faces +X=0,−X=1,+Y=2,−Y=3,+Z=4,−Z=5.
pub fn face_adjacency(a: &Aabb, b: &Aabb) -> Option<(u8, u8)> {
    let eps = face_contact_eps_for_bounds(a, b);
    let oy = overlap_1d(a.min.y, a.max.y, b.min.y, b.max.y);
    let oz = overlap_1d(a.min.z, a.max.z, b.min.z, b.max.z);
    let ox = overlap_1d(a.min.x, a.max.x, b.min.x, b.max.x);
    // +X of a touches −X of b
    if (a.max.x - b.min.x).abs() <= eps && oy > eps && oz > eps {
        return Some((0, 1));
    }
    if (a.min.x - b.max.x).abs() <= eps && oy > eps && oz > eps {
        return Some((1, 0));
    }
    let ox2 = ox;
    let oz2 = oz;
    if (a.max.y - b.min.y).abs() <= eps && ox2 > eps && oz2 > eps {
        return Some((2, 3));
    }
    if (a.min.y - b.max.y).abs() <= eps && ox2 > eps && oz2 > eps {
        return Some((3, 2));
    }
    if (a.max.z - b.min.z).abs() <= eps && ox > eps && oy > eps {
        return Some((4, 5));
    }
    if (a.min.z - b.max.z).abs() <= eps && ox > eps && oy > eps {
        return Some((5, 4));
    }
    None
}

fn overlap_1d(a0: f64, a1: f64, b0: f64, b1: f64) -> f64 {
    a1.min(b1) - a0.max(b0)
}

fn grid_index(p: DVec3, origin: DVec3, cell: f64) -> (i32, i32, i32) {
    let q = (p - origin) / cell;
    (q.x.floor() as i32, q.y.floor() as i32, q.z.floor() as i32)
}

/// Deterministic octant partition of a (possibly non-cubic) AABB.
fn octants_partition(bb: &Aabb) -> [Aabb; 8] {
    let c = bb.center();
    [
        Aabb {
            min: dvec3(bb.min.x, bb.min.y, bb.min.z),
            max: dvec3(c.x, c.y, c.z),
        },
        Aabb {
            min: dvec3(c.x, bb.min.y, bb.min.z),
            max: dvec3(bb.max.x, c.y, c.z),
        },
        Aabb {
            min: dvec3(bb.min.x, c.y, bb.min.z),
            max: dvec3(c.x, bb.max.y, c.z),
        },
        Aabb {
            min: dvec3(c.x, c.y, bb.min.z),
            max: dvec3(bb.max.x, bb.max.y, c.z),
        },
        Aabb {
            min: dvec3(bb.min.x, bb.min.y, c.z),
            max: dvec3(c.x, c.y, bb.max.z),
        },
        Aabb {
            min: dvec3(c.x, bb.min.y, c.z),
            max: dvec3(bb.max.x, c.y, bb.max.z),
        },
        Aabb {
            min: dvec3(bb.min.x, c.y, c.z),
            max: dvec3(c.x, bb.max.y, bb.max.z),
        },
        Aabb {
            min: dvec3(c.x, c.y, c.z),
            max: dvec3(bb.max.x, bb.max.y, bb.max.z),
        },
    ]
}

fn octant_index(bb: &Aabb, point: DVec3) -> usize {
    let c = bb.center();
    let ix = if point.x >= c.x { 1 } else { 0 };
    let iy = if point.y >= c.y { 1 } else { 0 };
    let iz = if point.z >= c.z { 1 } else { 0 };
    ix | (iy << 1) | (iz << 2)
}

fn aabb_contains_inclusive(bb: &Aabb, p: DVec3) -> bool {
    p.x >= bb.min.x
        && p.x <= bb.max.x
        && p.y >= bb.min.y
        && p.y <= bb.max.y
        && p.z >= bb.min.z
        && p.z <= bb.max.z
}

#[cfg(test)]
fn point_on_aabb_boundary(p: DVec3, bb: &Aabb) -> bool {
    let eps = face_contact_eps_for_bounds(bb, bb);
    let dx = (p.x - bb.min.x).abs().min((bb.max.x - p.x).abs());
    let dy = (p.y - bb.min.y).abs().min((bb.max.y - p.y).abs());
    let dz = (p.z - bb.min.z).abs().min((bb.max.z - p.z).abs());
    dx <= eps || dy <= eps || dz <= eps
}

/// Occupancy-exact classification (Phase 11.1 / 11.2).
fn classify_from_occupancy(vol: &RestVolume3D, bb: &Aabb) -> NodeState {
    let mut any_occ = false;
    let mut any_empty = false;
    let mut any_cell = false;
    vol.for_each_overlapping_cell(bb, |_ix, _iy, _iz, occ| {
        any_cell = true;
        if occ {
            any_occ = true;
        } else {
            any_empty = true;
        }
    });
    if !any_cell {
        return NodeState::Empty;
    }
    if any_occ && any_empty {
        NodeState::Mixed
    } else if any_occ {
        NodeState::Full
    } else {
        NodeState::Empty
    }
}

/// Legacy 3³ SDF sampling (HeightField path only).
fn classify_from_sdf_samples(sdf: &impl SignedDistanceField, bb: &Aabb) -> NodeState {
    let mut any_in = false;
    let mut any_out = false;
    for iz in 0..3 {
        for iy in 0..3 {
            for ix in 0..3 {
                let fx = ix as f64 * 0.5;
                let fy = iy as f64 * 0.5;
                let fz = iz as f64 * 0.5;
                let p = dvec3(
                    bb.min.x + (bb.max.x - bb.min.x) * fx,
                    bb.min.y + (bb.max.y - bb.min.y) * fy,
                    bb.min.z + (bb.max.z - bb.min.z) * fz,
                );
                if sdf.sample(p) <= 0.0 {
                    any_in = true;
                } else {
                    any_out = true;
                }
                if any_in && any_out {
                    return NodeState::Mixed;
                }
            }
        }
    }
    if any_in {
        NodeState::Full
    } else {
        NodeState::Empty
    }
}

fn push_aabb_edges(segs: &mut Vec<(DVec3, DVec3)>, bb: &Aabb) {
    let c = [
        dvec3(bb.min.x, bb.min.y, bb.min.z),
        dvec3(bb.max.x, bb.min.y, bb.min.z),
        dvec3(bb.max.x, bb.max.y, bb.min.z),
        dvec3(bb.min.x, bb.max.y, bb.min.z),
        dvec3(bb.min.x, bb.min.y, bb.max.z),
        dvec3(bb.max.x, bb.min.y, bb.max.z),
        dvec3(bb.max.x, bb.max.y, bb.max.z),
        dvec3(bb.min.x, bb.max.y, bb.max.z),
    ];
    for (i, j) in [
        (0, 1),
        (1, 2),
        (2, 3),
        (3, 0),
        (4, 5),
        (5, 6),
        (6, 7),
        (7, 4),
        (0, 4),
        (1, 5),
        (2, 6),
        (3, 7),
    ] {
        segs.push((c[i], c[j]));
    }
}

fn dist_point_aabb(p: DVec3, bb: &Aabb) -> f64 {
    let dx = if p.x < bb.min.x {
        bb.min.x - p.x
    } else if p.x > bb.max.x {
        p.x - bb.max.x
    } else {
        0.0
    };
    let dy = if p.y < bb.min.y {
        bb.min.y - p.y
    } else if p.y > bb.max.y {
        p.y - bb.max.y
    } else {
        0.0
    };
    let dz = if p.z < bb.min.z {
        bb.min.z - p.z
    } else if p.z > bb.max.z {
        p.z - bb.max.z
    } else {
        0.0
    };
    (dx * dx + dy * dy + dz * dz).sqrt()
}

fn dist_inside_aabb(p: DVec3, bb: &Aabb) -> f64 {
    (p.x - bb.min.x)
        .min(bb.max.x - p.x)
        .min(p.y - bb.min.y)
        .min(bb.max.y - p.y)
        .min(p.z - bb.min.z)
        .min(bb.max.z - p.z)
}

#[cfg(test)]
impl SpatialVolume for AdaptiveOctree {
    /// **Conservative** broadphase query — delegates to
    /// [`AdaptiveOctree::may_contain_material`].
    ///
    /// Mixed → true. Not exact material. Use
    /// [`AdaptiveOctree::query_material_exact`] for RestVolume-accurate answers.
    fn contains(&self, point: DVec3) -> bool {
        self.may_contain_material(point)
    }
}

impl SignedDistanceField for AdaptiveOctree {
    /// Coarse conservative SDF for overlay / broadphase only.
    ///
    /// Uses [`AdaptiveOctree::may_contain_material`] (Mixed treated as inside).
    /// Not an exact RestVolume SDF — HeightField / RestVolume3D remain the
    /// productive distance fields.
    fn sample(&self, point: DVec3) -> f64 {
        match self.find_leaf_id(point) {
            Some(id) => {
                let n = &self.nodes[id as usize];
                match n.state {
                    NodeState::Empty => dist_point_aabb(point, &n.bounds).max(1e-6),
                    NodeState::Full | NodeState::Mixed => -dist_inside_aabb(point, &n.bounds),
                }
            }
            None => dist_point_aabb(point, &self.aabb).max(1e-6),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cam::heightfield::RemovalProfile;
    use crate::cam::stock::StockBox;
    use crate::cam::toolpath::{MotionType, Toolpath, ToolpathPoint};
    use crate::scene::object_id::ToolpathId;
    use std::io::Write;
    use std::path::PathBuf;

    fn out_dir() -> PathBuf {
        crate::cam::cache_dir().join("phase11_1")
    }

    fn write_line(name: &str, line: &str) {
        let _ = std::fs::create_dir_all(out_dir());
        let mut f = std::fs::OpenOptions::new()
            .create(true)
            .append(true)
            .open(out_dir().join(name))
            .unwrap();
        let _ = writeln!(f, "{line}");
    }

    fn box_stock() -> StockBox {
        StockBox::from_aabb(
            Aabb {
                min: dvec3(0.0, 0.0, 0.0),
                max: dvec3(40.0, 40.0, 20.0),
            },
            0.0,
        )
    }

    #[test]
    fn full_stock_mostly_occupied_leaves() {
        let stock = StockBox::from_aabb(
            Aabb {
                min: dvec3(0.0, 0.0, 0.0),
                max: dvec3(10.0, 10.0, 10.0),
            },
            0.0,
        );
        let hf = HeightField::from_stock(&stock, 16);
        let tree = AdaptiveOctree::from_heightfield(&hf, 4);
        assert!(tree.leaf_count > 0);
        assert!(tree.contains(dvec3(5.0, 5.0, 5.0)));
        assert!(!tree.contains(dvec3(5.0, 5.0, 15.0)));
        assert!(tree.sample(dvec3(5.0, 5.0, 5.0)) <= 0.0);
        assert!(tree.sample(dvec3(5.0, 5.0, 15.0)) > 0.0);
        let wires = tree.occupied_wire_segments(500);
        assert!(!wires.is_empty());
    }

    #[test]
    fn mixed_surface_subdivides() {
        let stock = StockBox::from_aabb(
            Aabb {
                min: dvec3(0.0, 0.0, 0.0),
                max: dvec3(20.0, 20.0, 10.0),
            },
            0.0,
        );
        let mut hf = HeightField::from_stock(&stock, 24);
        for iy in 2..22 {
            for ix in 2..22 {
                let i = iy * hf.nx + ix;
                hf.heights[i] = 2.0;
            }
        }
        let shallow = AdaptiveOctree::from_heightfield(&hf, 2);
        let deep = AdaptiveOctree::from_heightfield(&hf, 5);
        assert!(
            deep.leaf_count > shallow.leaf_count,
            "shallow={} deep={}",
            shallow.leaf_count,
            deep.leaf_count
        );
    }

    #[test]
    fn phase111_occupancy_classification_no_understate() {
        let mut vol = RestVolume3D::from_stock(&box_stock(), 2.5);
        vol.carve_flat_cylinder(dvec3(20.0, 20.0, 10.0), DVec3::Z, 5.0, 10.0);
        let tree = AdaptiveOctree::from_rest_volume3d(&vol, 5);
        let under = tree.occupancy_understate_count(&vol);
        write_line(
            "classification.txt",
            &format!(
                "understate={under} leaves={} occ_leaves={} nodes={} max_depth={} \
                 balance_subs={} face_delta={} false_full={} occ_mem={} oct_bytes={}",
                tree.leaf_count,
                tree.occupied_leaves,
                tree.node_count(),
                tree.metrics.max_depth_reached,
                tree.metrics.balance_subdivisions,
                tree.metrics.face_2to1_violations_after,
                tree.false_full_leaf_count(&vol),
                tree.metrics.authoritative_occ_bytes,
                tree.metrics.approx_octree_bytes
            ),
        );
        assert_eq!(
            under, 0,
            "derived octree must not understate occupied cells"
        );
        assert_eq!(tree.false_full_leaf_count(&vol), 0);
        assert!(tree.metrics.authoritative_occ_bytes > 0);
        assert!(tree.metrics.approx_octree_bytes > 0);
    }

    #[test]
    fn phase111_children_cover_parent_no_overlap() {
        let vol = RestVolume3D::from_stock(&box_stock(), 2.5);
        let tree = AdaptiveOctree::from_rest_volume3d(&vol, 4);
        assert!(tree.validate_partitions());
        assert!(tree.validate_parent_child_graph());
    }

    #[test]
    fn phase111_deterministic_fingerprint() {
        let mut vol = RestVolume3D::from_stock(&box_stock(), 1.25);
        let tp = Toolpath::new(
            ToolpathId(1),
            "L",
            vec![
                ToolpathPoint::xyz(dvec3(10.0, 20.0, 10.0), MotionType::Feed),
                ToolpathPoint::xyz(dvec3(20.0, 20.0, 10.0), MotionType::Feed),
                ToolpathPoint::xyz(dvec3(20.0, 30.0, 10.0), MotionType::Feed),
            ],
        );
        vol.apply_toolpath_append(&tp, 1.0, 5.0, DVec3::Z, RemovalProfile::FlatEnd, 10.0);
        let a = AdaptiveOctree::from_rest_volume3d(&vol, 5);
        let b = AdaptiveOctree::from_rest_volume3d(&vol, 5);
        assert_eq!(a.structure_fingerprint(), b.structure_fingerprint());
        assert_eq!(a.leaf_count, b.leaf_count);
        assert_eq!(a.node_count(), b.node_count());
        write_line(
            "determinism.txt",
            &format!(
                "fp={:016x} leaves={} nodes={} build_ms={:.3} balance_ms={:.3}",
                a.structure_fingerprint(),
                a.leaf_count,
                a.node_count(),
                a.metrics.build_ms,
                a.metrics.balance_ms
            ),
        );
    }

    #[test]
    fn phase111_face_balance_2to1() {
        let mut vol = RestVolume3D::from_stock(&box_stock(), 1.25);
        vol.carve_flat_cylinder(dvec3(20.0, 20.0, 10.0), DVec3::Z, 5.0, 10.0);
        let unbalanced = AdaptiveOctree::from_rest_volume3d_ex(&vol, 6, false);
        let balanced = AdaptiveOctree::from_rest_volume3d_ex(&vol, 6, true);
        write_line(
            "balance.txt",
            &format!(
                "unbalanced_delta={} balanced_delta={} bal_subs={} \
                 unbalanced_leaves={} balanced_leaves={} balance_ok={} err={:?}",
                unbalanced.metrics.face_2to1_violations_after,
                balanced.metrics.face_2to1_violations_after,
                balanced.metrics.balance_subdivisions,
                unbalanced.leaf_count,
                balanced.leaf_count,
                balanced.is_balance_validated(),
                balanced.balance_error
            ),
        );
        assert!(
            balanced.is_balance_validated(),
            "balance must converge: {:?}",
            balanced.balance_error
        );
        assert_eq!(
            balanced.metrics.face_2to1_violations_after, 0,
            "2:1 face balance violations remain"
        );
        assert_eq!(balanced.occupancy_understate_count(&vol), 0);
        assert!(balanced.validate_face_neighbor_symmetry());
    }

    #[test]
    fn phase111_non_cubic_root_partition() {
        let vol = RestVolume3D::from_stock(&box_stock(), 2.5);
        assert!((vol.bounds.size().x - vol.bounds.size().z).abs() > 1.0);
        let tree = AdaptiveOctree::from_rest_volume3d(&vol, 3);
        assert!(tree.children_cover_parent(tree.root_id()));
    }

    #[test]
    fn phase111_metrics_separate_authoritative_memory() {
        let _ = std::fs::remove_file(out_dir().join("metrics.txt"));
        let mut vol = RestVolume3D::from_stock(&box_stock(), 0.625);
        vol.carve_ball_nose(dvec3(20.0, 20.0, 10.0), DVec3::Z, 5.0, 5.0);
        let tree = AdaptiveOctree::from_rest_volume3d(&vol, 5);
        write_line(
            "metrics.txt",
            &format!(
                "source_cells={} M_occ={} M_nodes={} M_face={} M_oct={} M_total={} \
                 leaves={} nodes={} build_ms={:.3} balance_ms={:.3} link_ms={:.3} \
                 NOTE=octree_does_not_free_auth allocator_overhead_not_included",
                tree.metrics.source_cells,
                tree.metrics.authoritative_occ_bytes,
                tree.metrics.m_nodes,
                tree.metrics.m_face_neighbor_capacity,
                tree.metrics.m_octree_estimated,
                tree.metrics.m_total_estimated,
                tree.leaf_count,
                tree.node_count(),
                tree.metrics.build_ms,
                tree.metrics.balance_ms,
                tree.metrics.link_ms
            ),
        );
        assert_eq!(
            tree.metrics.authoritative_occ_bytes,
            vol.approx_memory_bytes()
        );
        assert!(tree.metrics.source_cells == vol.nx * vol.ny * vol.nz);
    }
}

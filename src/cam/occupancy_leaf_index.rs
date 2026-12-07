//! Occupancy ↔ Octree-Leaf spatial index (Phase 11.7).
//!
//! Maps each occupancy cell to the **set of leaves whose AABBs have positive
//! volume overlap** with the cell AABB. Mergeability for adaptive meshing
//! requires the cell to be covered exclusively by [`NodeState::Full`] leaves.
//!
//! This replaces the Phase-11.4/11.6 centre→single-leaf shortcut, which could
//! mark a boundary-straddling cell as fully mergeable when only the centre
//! lay in a Full leaf.

use crate::cam::octree::{AdaptiveOctree, NodeId, NodeState};
use crate::cam::rest_volume3d::{OccupancySourceId, RestVolume3D};
use crate::geometry::bounding_box::Aabb;
use std::time::Instant;

/// CSR occupancy→leaf index bound to a specific occupancy source + tree fingerprint.
#[derive(Debug, Clone)]
pub struct OccupancyToLeafIndex {
    pub source: OccupancySourceId,
    pub tree_fingerprint: u64,
    pub n_cells: usize,
    /// `offsets[i]..offsets[i+1]` indexes into [`Self::leaf_ids`] for cell `i`.
    pub offsets: Vec<u32>,
    pub leaf_ids: Vec<NodeId>,
    /// Cell is mergeable iff every overlapping leaf is Full (and ≥1 overlap).
    fully_full: Vec<bool>,
    pub build_ms: f64,
    pub approx_bytes: usize,
    pub multi_leaf_cells: usize,
    pub empty_overlap_cells: usize,
    pub fully_full_cells: usize,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum IndexStaleError {
    OccupancySourceMismatch,
    TreeFingerprintMismatch,
}

impl OccupancyToLeafIndex {
    /// Build index: leaf-driven sweep via [`RestVolume3D::for_each_overlapping_cell`].
    pub fn build(vol: &RestVolume3D, tree: &AdaptiveOctree) -> Self {
        let t0 = Instant::now();
        let n_cells = vol.nx * vol.ny * vol.nz;
        let mut lists: Vec<Vec<NodeId>> = vec![Vec::new(); n_cells];

        for (i, node) in tree.nodes().iter().enumerate() {
            if node.children.is_some() {
                continue;
            }
            let lid = i as NodeId;
            vol.for_each_overlapping_cell(&node.bounds, |ix, iy, iz, _occ| {
                let li = vol.cell_linear_index(ix, iy, iz);
                lists[li].push(lid);
            });
        }

        let mut offsets = Vec::with_capacity(n_cells + 1);
        let mut leaf_ids: Vec<NodeId> = Vec::new();
        let mut fully_full = vec![false; n_cells];
        let mut multi_leaf_cells = 0usize;
        let mut empty_overlap_cells = 0usize;
        let mut fully_full_cells = 0usize;

        offsets.push(0);
        for (ci, list) in lists.iter_mut().enumerate() {
            list.sort_unstable();
            list.dedup();
            if list.len() > 1 {
                multi_leaf_cells += 1;
            }
            if list.is_empty() {
                empty_overlap_cells += 1;
                fully_full[ci] = false;
            } else {
                let all_full = list
                    .iter()
                    .all(|&lid| tree.node(lid).state == NodeState::Full);
                fully_full[ci] = all_full;
                if all_full {
                    fully_full_cells += 1;
                }
            }
            leaf_ids.extend_from_slice(list);
            offsets.push(leaf_ids.len() as u32);
        }

        let build_ms = t0.elapsed().as_secs_f64() * 1000.0;
        let approx_bytes =
            offsets.len() * 4 + leaf_ids.len() * 4 + fully_full.len() + std::mem::size_of::<Self>();

        Self {
            source: vol.occupancy_source_id(),
            tree_fingerprint: tree.structure_fingerprint(),
            n_cells,
            offsets,
            leaf_ids,
            fully_full,
            build_ms,
            approx_bytes,
            multi_leaf_cells,
            empty_overlap_cells,
            fully_full_cells,
        }
    }

    pub fn validate_against(
        &self,
        vol: &RestVolume3D,
        tree: &AdaptiveOctree,
    ) -> Result<(), IndexStaleError> {
        if vol.occupancy_source_id() != self.source {
            return Err(IndexStaleError::OccupancySourceMismatch);
        }
        if tree.structure_fingerprint() != self.tree_fingerprint {
            return Err(IndexStaleError::TreeFingerprintMismatch);
        }
        Ok(())
    }

    pub fn leaves_for_cell(
        &self,
        vol: &RestVolume3D,
        ix: usize,
        iy: usize,
        iz: usize,
    ) -> &[NodeId] {
        let i = vol.cell_linear_index(ix, iy, iz);
        self.leaves_for_linear(i)
    }

    pub fn leaves_for_linear(&self, cell: usize) -> &[NodeId] {
        if cell >= self.n_cells {
            return &[];
        }
        let a = self.offsets[cell] as usize;
        let b = self.offsets[cell + 1] as usize;
        &self.leaf_ids[a..b]
    }

    /// True iff the cell AABB overlaps only Full leaves (conservative merge gate).
    pub fn is_fully_full_cell(&self, vol: &RestVolume3D, ix: usize, iy: usize, iz: usize) -> bool {
        let i = vol.cell_linear_index(ix, iy, iz);
        self.fully_full.get(i).copied().unwrap_or(false)
    }
}

/// Bound octree + leaf index with source identity (safe reuse).
#[derive(Debug, Clone)]
pub struct BoundAdaptiveOctree {
    pub tree: AdaptiveOctree,
    pub index: OccupancyToLeafIndex,
    pub source: OccupancySourceId,
    pub max_depth: u8,
    pub balance_2to1: bool,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum BoundOctreeError {
    StaleOccupancy,
}

impl BoundAdaptiveOctree {
    pub fn build(vol: &RestVolume3D, max_depth: u8, balance_2to1: bool) -> Self {
        let tree = if balance_2to1 {
            AdaptiveOctree::from_rest_volume3d(vol, max_depth)
        } else {
            AdaptiveOctree::from_rest_volume3d_ex(vol, max_depth, false)
        };
        let index = OccupancyToLeafIndex::build(vol, &tree);
        let source = vol.occupancy_source_id();
        Self {
            tree,
            index,
            source,
            max_depth,
            balance_2to1,
        }
    }

    /// Rebuild only when occupancy source identity or build params differ.
    /// Returns `true` if a rebuild occurred.
    pub fn refresh_if_stale(&mut self, vol: &RestVolume3D) -> bool {
        let id = vol.occupancy_source_id();
        if id == self.source && self.index.validate_against(vol, &self.tree).is_ok() {
            return false;
        }
        *self = Self::build(vol, self.max_depth, self.balance_2to1);
        true
    }

    pub fn ensure_fresh(&self, vol: &RestVolume3D) -> Result<(), BoundOctreeError> {
        if vol.occupancy_source_id() != self.source {
            return Err(BoundOctreeError::StaleOccupancy);
        }
        self.index
            .validate_against(vol, &self.tree)
            .map_err(|_| BoundOctreeError::StaleOccupancy)
    }
}

/// Independent AABB volume overlap (De Morgan / separation form).
/// Not used by [`OccupancyToLeafIndex::build`] — reference tests only.
pub fn aabb_overlap_volume_independent(a: &Aabb, b: &Aabb) -> bool {
    let sep = a.max.x <= b.min.x
        || b.max.x <= a.min.x
        || a.max.y <= b.min.y
        || b.max.y <= a.min.y
        || a.max.z <= b.min.z
        || b.max.z <= a.min.z;
    !sep
}

/// Brute-force overlapping leaves for one cell (independent of CSR build).
pub fn reference_overlapping_leaves(
    vol: &RestVolume3D,
    tree: &AdaptiveOctree,
    ix: usize,
    iy: usize,
    iz: usize,
) -> Vec<NodeId> {
    let ca = vol.cell_aabb(ix, iy, iz);
    let mut out = Vec::new();
    for (i, node) in tree.nodes().iter().enumerate() {
        if node.children.is_some() {
            continue;
        }
        if aabb_overlap_volume_independent(&ca, &node.bounds) {
            out.push(i as NodeId);
        }
    }
    out.sort_unstable();
    out.dedup();
    out
}

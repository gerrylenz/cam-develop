//! Phase 10 / 10.1 — world-space 3D remaining material (mutable Occupancy).
//!
//! # Architecture decision (hybrid)
//!
//! | Layer | Role |
//! |-------|------|
//! | [`RestVolume3D`] | **Authoritative** remaining solid: world voxel Occupancy |
//! | [`HeightField`] | Fast 2.5D surface / planning / planar metrics (unchanged) |
//! | Session OccupancyGrid / Octree | Display + tip SDF derived from 3D when present |
//!
//! CutFrames transform tool poses into world; they do **not** redefine the stock
//! solid. Cumulative multi-direction machining is a world-space append — no
//! framed→frameless material loss.
//!
//! # Cell states
//!
//! - `occupied[i] == true`  → material present (inside virgin stock, not carved)
//! - `occupied[i] == false` → empty (carved or outside virgin solid)
//! - Outside `bounds`       → outside original stock
//!
//! # SDF convention (approximate)
//!
//! `signed_distance(p) ≤ 0` inside remaining material (same as HeightField).
//!
//! # Voxel classification (Phase 10.1)
//!
//! Default: [`VoxelCarveClass::CenterInside`] — cell removed iff its **center**
//! lies inside the analytic tool volume. Conservative intersection mode expands
//! the radius by half the cell diagonal (measured; over-removes; not claimed as
//! exact). Carve grid stays uniform; Octree/SDF are derived only.
//!
//! # Tool bodies (Phase 10.2)
//!
//! - **FlatEnd**: finite cylinder; tip = flat face centre; flute along −axis;
//!   no spherical caps / no capsule.
//! - **BallNose**: south-hemisphere (tip = south pole, centre = tip+R·axis)
//!   **plus** cylindrical flute of radius R from the equator toward +axis for
//!   `max(0, flute_length − R)`. Continuous at the equator (union, no gap/double
//!   contour). Not a full sphere.
//! - **Torus** (bull nose): flat bottom to `R − r`, the corner radius r,
//!   cylinder above ([`Self::carve_torus`]).
//! - Shank/holder are never cutting geometry.
//!
//! # Sweep step
//!
//! `step = min(½·cell_min, max(0.2·R, 0.15))` — never exceeds half a cell, so
//! large radii cannot open gaps larger than the voxel grid.

use crate::cad::geometry::RenderMeshData;
use crate::cam::geometry_prep::{SignedDistanceField};
#[cfg(test)]
use crate::cam::geometry_prep::{SpatialVolume};
use crate::cam::heightfield::RemovalProfile;
use crate::cam::stock::StockBox;
use crate::cam::toolpath::{MotionType, Toolpath};
use crate::geometry::bounding_box::Aabb;
use crate::scene::object_id::MeshId;
#[cfg(test)]
use crate::scene::object_id::BodyId;
use glam::{DVec3, dvec3};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::time::Instant;

static OCCUPANCY_REVISION_SEED: AtomicU64 = AtomicU64::new(1);

/// Phase 13.17 — single `Arc::make_mut` per stamp AABB walk (default on).
/// Semantically identical occupied[] writes; only borrow/organisation changes.
static STAMP_MAKE_MUT_ONCE: AtomicBool = AtomicBool::new(true);

/// Phase 13.18 — CenterInside candidate AABB uses cylinder pad `R+ε` (not `R+cell`).
/// Z-aligned FlatEnd also uses XY circle scanlines. Cleared set must match legacy.
static STAMP_TIGHT_CANDIDATES: AtomicBool = AtomicBool::new(true);

#[cfg(test)]
pub fn set_stamp_make_mut_once(on: bool) {
    STAMP_MAKE_MUT_ONCE.store(on, Ordering::SeqCst);
}

pub fn stamp_make_mut_once() -> bool {
    STAMP_MAKE_MUT_ONCE.load(Ordering::SeqCst)
}

#[cfg(test)]
pub fn set_stamp_tight_candidates(on: bool) {
    STAMP_TIGHT_CANDIDATES.store(on, Ordering::SeqCst);
}

pub fn stamp_tight_candidates() -> bool {
    STAMP_TIGHT_CANDIDATES.load(Ordering::SeqCst)
}

/// Productive carve counters (Phase 13.17). Nested wall times are not summed into preflight.
#[derive(Debug, Clone, Default)]
pub struct SimCarveProfile {
    pub tip_stamps: u64,
    /// Phase 13.17/18 — cells in the search box (legacy AABB or tight candidates).
    pub stamp_aabb_cells: u64,
    pub cells_visited: u64,
    pub cells_skipped_empty: u64,
    pub cells_tested_geom: u64,
    pub cells_cleared: u64,
    pub make_mut_calls: u64,
    pub feed_segments: u64,
    pub rapid_segments_skipped: u64,
    pub carve_geom_ms: f64,
    pub max_stamp_aabb_cells: u64,
    /// Phase 13.18 — cells omitted by tight/scanline vs full legacy box (estimated).
    pub candidates_omitted: u64,
}

impl SimCarveProfile {
    pub fn format_line(&self) -> String {
        format!(
            "tips={} aabb_cells={} visited={} skip_empty={} geom_tests={} cleared={} \
             make_mut={} feed_seg={} rapid_skip={} carve_geom_ms={:.3} max_aabb={} omitted={}",
            self.tip_stamps,
            self.stamp_aabb_cells,
            self.cells_visited,
            self.cells_skipped_empty,
            self.cells_tested_geom,
            self.cells_cleared,
            self.make_mut_calls,
            self.feed_segments,
            self.rapid_segments_skipped,
            self.carve_geom_ms,
            self.max_stamp_aabb_cells,
            self.candidates_omitted
        )
    }
}

/// Active profile uses atomics so hot stamp loops never take a Mutex.
static SIM_PROF_ACTIVE: AtomicBool = AtomicBool::new(false);
static SIM_TIP_STAMPS: AtomicU64 = AtomicU64::new(0);
static SIM_AABB_CELLS: AtomicU64 = AtomicU64::new(0);
static SIM_VISITED: AtomicU64 = AtomicU64::new(0);
static SIM_SKIP_EMPTY: AtomicU64 = AtomicU64::new(0);
static SIM_GEOM_TESTS: AtomicU64 = AtomicU64::new(0);
static SIM_CLEARED: AtomicU64 = AtomicU64::new(0);
static SIM_MAKE_MUT: AtomicU64 = AtomicU64::new(0);
static SIM_FEED_SEG: AtomicU64 = AtomicU64::new(0);
static SIM_RAPID_SKIP: AtomicU64 = AtomicU64::new(0);
static SIM_MAX_AABB: AtomicU64 = AtomicU64::new(0);
static SIM_OMITTED: AtomicU64 = AtomicU64::new(0);
/// carve_geom_ms accumulated only at apply_toolpath level (not per stamp).
static SIM_CARVE_GEOM_MS_BITS: AtomicU64 = AtomicU64::new(0);

pub fn begin_sim_carve_profile() {
    SIM_PROF_ACTIVE.store(true, Ordering::SeqCst);
    SIM_TIP_STAMPS.store(0, Ordering::Relaxed);
    SIM_AABB_CELLS.store(0, Ordering::Relaxed);
    SIM_VISITED.store(0, Ordering::Relaxed);
    SIM_SKIP_EMPTY.store(0, Ordering::Relaxed);
    SIM_GEOM_TESTS.store(0, Ordering::Relaxed);
    SIM_CLEARED.store(0, Ordering::Relaxed);
    SIM_MAKE_MUT.store(0, Ordering::Relaxed);
    SIM_FEED_SEG.store(0, Ordering::Relaxed);
    SIM_RAPID_SKIP.store(0, Ordering::Relaxed);
    SIM_MAX_AABB.store(0, Ordering::Relaxed);
    SIM_OMITTED.store(0, Ordering::Relaxed);
    SIM_CARVE_GEOM_MS_BITS.store(0, Ordering::Relaxed);
}

pub fn end_sim_carve_profile() -> SimCarveProfile {
    SIM_PROF_ACTIVE.store(false, Ordering::SeqCst);
    SimCarveProfile {
        tip_stamps: SIM_TIP_STAMPS.load(Ordering::Relaxed),
        stamp_aabb_cells: SIM_AABB_CELLS.load(Ordering::Relaxed),
        cells_visited: SIM_VISITED.load(Ordering::Relaxed),
        cells_skipped_empty: SIM_SKIP_EMPTY.load(Ordering::Relaxed),
        cells_tested_geom: SIM_GEOM_TESTS.load(Ordering::Relaxed),
        cells_cleared: SIM_CLEARED.load(Ordering::Relaxed),
        make_mut_calls: SIM_MAKE_MUT.load(Ordering::Relaxed),
        feed_segments: SIM_FEED_SEG.load(Ordering::Relaxed),
        rapid_segments_skipped: SIM_RAPID_SKIP.load(Ordering::Relaxed),
        carve_geom_ms: f64::from_bits(SIM_CARVE_GEOM_MS_BITS.load(Ordering::Relaxed)),
        max_stamp_aabb_cells: SIM_MAX_AABB.load(Ordering::Relaxed),
        candidates_omitted: SIM_OMITTED.load(Ordering::Relaxed),
    }
}

#[inline]
fn sim_prof_on() -> bool {
    SIM_PROF_ACTIVE.load(Ordering::Relaxed)
}

#[inline]
fn sim_add(counter: &AtomicU64, v: u64) {
    if sim_prof_on() {
        counter.fetch_add(v, Ordering::Relaxed);
    }
}

#[inline]
fn cell_center_at(bounds_min: DVec3, cell: DVec3, ix: usize, iy: usize, iz: usize) -> DVec3 {
    dvec3(
        bounds_min.x + (ix as f64 + 0.5) * cell.x,
        bounds_min.y + (iy as f64 + 0.5) * cell.y,
        bounds_min.z + (iz as f64 + 0.5) * cell.z,
    )
}

fn fresh_occupancy_revision() -> u64 {
    OCCUPANCY_REVISION_SEED.fetch_add(1, Ordering::Relaxed)
}

fn aabb_volumes_intersect(a: &Aabb, b: &Aabb) -> bool {
    a.min.x < b.max.x
        && a.max.x > b.min.x
        && a.min.y < b.max.y
        && a.max.y > b.min.y
        && a.min.z < b.max.z
        && a.max.z > b.min.z
}

fn quantize_dvec3(p: DVec3) -> [i64; 3] {
    [
        (p.x * 1e9).round() as i64,
        (p.y * 1e9).round() as i64,
        (p.z * 1e9).round() as i64,
    ]
}

/// How a voxel is classified against the analytic tool volume.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(not(test), allow(dead_code))]
pub enum VoxelCarveClass {
    /// Remove when cell **center** is inside the tool (default).
    #[default]
    CenterInside,
    /// Remove when center is within `R + ½·cell_diag` (conservative over-removal).
    ConservativeIntersect,
}

/// Identity of occupancy + grid geometry for derived-structure invalidation (Phase 11.7).
///
/// Compares revision **and** bounds/dimensions so public-field edits to `bounds`/`nx`
/// cannot silently reuse a stale octree/index.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct OccupancySourceId {
    pub revision: u64,
    pub nx: usize,
    pub ny: usize,
    pub nz: usize,
    /// Quantized bounds (1e9) for stable equality.
    pub bounds_min: [i64; 3],
    pub bounds_max: [i64; 3],
}

/// Mutable 3D remaining stock as a world-axis occupancy grid.
#[derive(Debug, Clone)]
pub struct RestVolume3D {
    pub bounds: Aabb,
    pub nx: usize,
    pub ny: usize,
    pub nz: usize,
    /// Row-major `ix + iy*nx + iz*nx*ny`. `true` = material remaining.
    ///
    /// Phase 12.6: `Arc` so `RestVolume3D::clone` shares occupancy for async
    /// octree snapshots; writers use [`Arc::make_mut`].
    occupied: Arc<Vec<bool>>,
    /// Occupied count at init (virgin material cells).
    virgin_occupied: usize,
    /// Cells cleared by tool sweeps since init / last reset (unique clears).
    pub carved_cells: usize,
    /// Classification used by carve routines.
    pub carve_class: VoxelCarveClass,
    /// Monotonic counter bumped on every `occupied[]` mutation (Phase 11.7).
    occupancy_revision: u64,
    /// M42: Z-dexel per column (`ix + iy*nx`), continuous material intervals
    /// along the ray through the cell centres. Display refinement only —
    /// `occupied[]` stays the authority (see [`crate::cam::rest_dexel`]).
    ///
    /// M44: `dexel_k × dexel_k` rays per cell (`fx + fy*nx*k`), `k` odd, so the
    /// middle ray of every cell is its centre ray (the M42 column).
    dexels: Arc<Vec<crate::cam::rest_dexel::Column>>,
    /// M44: top of the material per display ray (−∞ when empty) — flat copy
    /// for a cache-friendly "nothing to cut here" test.
    dexel_top: Arc<Vec<f64>>,
    /// M44: display rays per cell and axis (odd, ≥ 1).
    dexel_k: usize,
    /// M44: while a toolpath segment is stamped, the dexels are updated once
    /// per segment by the analytic sweep instead of per stamp.
    dexel_defer: bool,
    /// M42: largest shift [mm] applied to keep the dexel ⊇ authority centres.
    pub dexel_max_repair_mm: f64,
}

impl RestVolume3D {
    /// Memory it takes, about.
    pub fn bytes(&self) -> usize {
        self.occupied.len()
            + self.dexels.iter().map(|c| std::mem::size_of_val(c) + c.capacity() * 16).sum::<usize>()
            + self.dexel_top.len() * 8
    }
}

/// M44: top of the material of one ray (−∞ when empty).
fn col_top(c: &[[f64; 2]]) -> f64 {
    c.last().map(|iv| iv[1]).unwrap_or(f64::NEG_INFINITY)
}

/// M44: display rays per cell and axis (odd: the middle ray is the centre ray).
/// Fine display (default): 9 → 0,22 mm at 2-mm cells (island_facing: rebuild
/// 224 → 353 ms); coarse: 3 → 0,65 mm. Display only — `occupied[]` is the same.
pub const DEXEL_RAYS_PER_CELL: usize = 9;
/// Coarse display (Setup, „Restmaterial fein“ off).
pub const DEXEL_RAYS_PER_CELL_COARSE: usize = 3;

static DISPLAY_RAYS_PER_CELL: std::sync::atomic::AtomicUsize =
    std::sync::atomic::AtomicUsize::new(DEXEL_RAYS_PER_CELL);

/// Display rays per cell for volumes built from now on (fine / coarse).
pub fn set_fine_display(fine: bool) {
    DISPLAY_RAYS_PER_CELL.store(
        if fine { DEXEL_RAYS_PER_CELL } else { DEXEL_RAYS_PER_CELL_COARSE },
        std::sync::atomic::Ordering::Relaxed,
    );
}
/// The display rays per cell volumes are built with from now on.
pub fn display_rays_setting() -> usize {
    DISPLAY_RAYS_PER_CELL.load(std::sync::atomic::Ordering::Relaxed)
}
/// M44: cap on display rays (memory / mesh size); `k` shrinks (odd) to fit.
pub const DEXEL_MAX_RAYS: usize = 1_500_000;

impl RestVolume3D {
    fn index(nx: usize, ny: usize, ix: usize, iy: usize, iz: usize) -> usize {
        ix + iy * nx + iz * nx * ny
    }

    fn idx(&self, ix: usize, iy: usize, iz: usize) -> usize {
        Self::index(self.nx, self.ny, ix, iy, iz)
    }

    pub fn cell_size(&self) -> DVec3 {
        let s = self.bounds.size();
        dvec3(
            s.x / self.nx.max(1) as f64,
            s.y / self.ny.max(1) as f64,
            s.z / self.nz.max(1) as f64,
        )
    }

    pub fn cell_diag(&self) -> f64 {
        let c = self.cell_size();
        (c.x * c.x + c.y * c.y + c.z * c.z).sqrt()
    }

    pub fn cell_volume_mm3(&self) -> f64 {
        let c = self.cell_size();
        c.x * c.y * c.z
    }

    /// Effective hit radius for the active classification.
    pub fn effective_radius(&self, tool_radius: f64) -> f64 {
        match self.carve_class {
            VoxelCarveClass::CenterInside => tool_radius,
            VoxelCarveClass::ConservativeIntersect => tool_radius + 0.5 * self.cell_diag(),
        }
    }

    pub fn occupied_count(&self) -> usize {
        self.occupied.iter().filter(|&&o| o).count()
    }

    pub fn virgin_occupied_count(&self) -> usize {
        self.virgin_occupied
    }

    /// Approximate remaining volume [mm³] (occupied cells × cell volume).
    pub fn remaining_volume_mm3(&self) -> f64 {
        self.occupied_count() as f64 * self.cell_volume_mm3()
    }

    pub fn virgin_volume_mm3(&self) -> f64 {
        self.virgin_occupied as f64 * self.cell_volume_mm3()
    }

    pub fn removed_volume_mm3(&self) -> f64 {
        (self.virgin_volume_mm3() - self.remaining_volume_mm3()).max(0.0)
    }

    #[cfg(test)]
    /// `V_virgin = V_remaining + V_removed` (same cell volume definition).
    pub fn volume_balance_residual_mm3(&self) -> f64 {
        self.virgin_volume_mm3() - self.remaining_volume_mm3() - self.removed_volume_mm3()
    }

    #[cfg(test)]
    /// Unique cleared cells must match virgin − remaining.
    pub fn cell_count_balance_ok(&self) -> bool {
        self.virgin_occupied.saturating_sub(self.occupied_count()) == self.carved_cells
    }

    pub fn is_occupied(&self, ix: usize, iy: usize, iz: usize) -> bool {
        self.occupied
            .get(self.idx(ix, iy, iz))
            .copied()
            .unwrap_or(false)
    }

    /// Direct occupancy write (no carve predicate): validation fixtures, and
    /// the fine pocket balance on a stock an earlier setup left (what the
    /// plan took before cleared, `CamSession::fine_pocket_volume`).
    ///
    /// Does not adjust `carved_cells`. Not part of the carve pipeline.
    /// Bumps [`Self::occupancy_revision`] when the bit changes.
    pub fn set_occupied(&mut self, ix: usize, iy: usize, iz: usize, occupied: bool) {
        let i = self.idx(ix, iy, iz);
        let slot = match Arc::make_mut(&mut self.occupied).get_mut(i) {
            Some(s) => s,
            None => return,
        };
        if *slot != occupied {
            *slot = occupied;
            self.bump_occupancy_revision();
            // M42: the dexel follows a direct write with the whole cell span.
            let c = self.cell_size();
            let z0 = self.bounds.min.z + iz as f64 * c.z;
            let k = self.dexel_k;
            let fnx = self.nx * k;
            let dex = Arc::make_mut(&mut self.dexels);
            let tops = Arc::make_mut(&mut self.dexel_top);
            for fy in iy * k..(iy + 1) * k {
                for fx in ix * k..(ix + 1) * k {
                    if let Some(col) = dex.get_mut(fx + fy * fnx) {
                        if occupied {
                            crate::cam::rest_dexel::add(col, z0, z0 + c.z);
                        } else {
                            crate::cam::rest_dexel::subtract(col, z0, z0 + c.z);
                        }
                        tops[fx + fy * fnx] = col_top(col);
                    }
                }
            }
        }
    }

    #[cfg(test)]
    /// Byte-stable occupancy snapshot for regression (authoritative grid only).
    pub fn occupancy_snapshot(&self) -> Vec<bool> {
        self.occupied.as_ref().clone()
    }

    /// Bytes of the occupancy bit vector (1 byte per cell in `Vec<bool>`).
    pub fn occupied_storage_bytes(&self) -> usize {
        self.occupied.len()
    }

    /// True if `other` shares the same occupancy allocation (Phase 12.6 Arc).
    pub fn shares_occupied_storage_with(&self, other: &Self) -> bool {
        Arc::ptr_eq(&self.occupied, &other.occupied)
    }

    /// Monotonic occupancy-mutation counter (does not include public field edits).
    pub fn occupancy_revision(&self) -> u64 {
        self.occupancy_revision
    }

    /// Source identity for octree / leaf-index binding (revision + bounds + dims).
    pub fn occupancy_source_id(&self) -> OccupancySourceId {
        OccupancySourceId {
            revision: self.occupancy_revision,
            nx: self.nx,
            ny: self.ny,
            nz: self.nz,
            bounds_min: quantize_dvec3(self.bounds.min),
            bounds_max: quantize_dvec3(self.bounds.max),
        }
    }

    /// Content fingerprint of `occupied[]` + grid geometry (Phase 12.4).
    ///
    /// Independent of [`Self::occupancy_revision`]: two freshly rebuilt volumes with
    /// identical material bits share the same fingerprint so a derived octree can
    /// be reused across Full-Rebuild seeks at the same progress.
    pub fn occupancy_content_fingerprint(&self) -> u64 {
        use std::collections::hash_map::DefaultHasher;
        use std::hash::{Hash, Hasher};
        let mut h = DefaultHasher::new();
        self.nx.hash(&mut h);
        self.ny.hash(&mut h);
        self.nz.hash(&mut h);
        quantize_dvec3(self.bounds.min).hash(&mut h);
        quantize_dvec3(self.bounds.max).hash(&mut h);
        for chunk in self.occupied.chunks(64) {
            let mut bits = 0u64;
            for (i, &b) in chunk.iter().enumerate() {
                if b {
                    bits |= 1u64 << i;
                }
            }
            bits.hash(&mut h);
        }
        h.finish()
    }

    fn bump_occupancy_revision(&mut self) {
        self.occupancy_revision = self.occupancy_revision.wrapping_add(1);
    }

    fn note_cells_cleared(&mut self, n: usize) {
        if n > 0 {
            self.carved_cells += n;
            self.bump_occupancy_revision();
        }
    }

    /// Linear cell index `ix + iy*nx + iz*nx*ny`.
    pub fn cell_linear_index(&self, ix: usize, iy: usize, iz: usize) -> usize {
        self.idx(ix, iy, iz)
    }

    pub fn cell_center(&self, ix: usize, iy: usize, iz: usize) -> DVec3 {
        let c = self.cell_size();
        dvec3(
            self.bounds.min.x + (ix as f64 + 0.5) * c.x,
            self.bounds.min.y + (iy as f64 + 0.5) * c.y,
            self.bounds.min.z + (iz as f64 + 0.5) * c.z,
        )
    }

    pub fn world_to_cell(&self, p: DVec3) -> Option<(usize, usize, usize)> {
        let s = self.bounds.size();
        if s.x < 1e-12 || s.y < 1e-12 || s.z < 1e-12 {
            return None;
        }
        if p.x < self.bounds.min.x
            || p.y < self.bounds.min.y
            || p.z < self.bounds.min.z
            || p.x > self.bounds.max.x
            || p.y > self.bounds.max.y
            || p.z > self.bounds.max.z
        {
            return None;
        }
        let fx = ((p.x - self.bounds.min.x) / s.x * self.nx as f64).floor() as isize;
        let fy = ((p.y - self.bounds.min.y) / s.y * self.ny as f64).floor() as isize;
        let fz = ((p.z - self.bounds.min.z) / s.z * self.nz as f64).floor() as isize;
        Some((
            fx.clamp(0, self.nx as isize - 1) as usize,
            fy.clamp(0, self.ny as isize - 1) as usize,
            fz.clamp(0, self.nz as isize - 1) as usize,
        ))
    }

    /// Inclusive index range covering a world AABB (clamped).
    fn cell_range_for_aabb(
        &self,
        min: DVec3,
        max: DVec3,
    ) -> Option<(usize, usize, usize, usize, usize, usize)> {
        let lo = min.max(self.bounds.min);
        let hi = max.min(self.bounds.max);
        if lo.x > hi.x || lo.y > hi.y || lo.z > hi.z {
            return None;
        }
        let (ix0, iy0, iz0) = self.world_to_cell(lo)?;
        let (ix1, iy1, iz1) = self.world_to_cell(hi)?;
        Some((
            ix0.min(ix1),
            iy0.min(iy1),
            iz0.min(iz1),
            ix0.max(ix1),
            iy0.max(iy1),
            iz0.max(iz1),
        ))
    }

    /// World AABB of a single occupancy cell (closed on max faces of the grid).
    pub fn cell_aabb(&self, ix: usize, iy: usize, iz: usize) -> Aabb {
        let c = self.cell_size();
        let min = dvec3(
            self.bounds.min.x + ix as f64 * c.x,
            self.bounds.min.y + iy as f64 * c.y,
            self.bounds.min.z + iz as f64 * c.z,
        );
        Aabb { min, max: min + c }
    }

    /// Visit every occupancy cell whose volume intersects `query` (Phase 11.1).
    ///
    /// Used by the derived AdaptiveOctree so Full/Empty is proven from `occupied[]`,
    /// not from sparse SDF samples. Does not mutate material state.
    pub fn for_each_overlapping_cell(
        &self,
        query: &Aabb,
        mut f: impl FnMut(usize, usize, usize, bool),
    ) {
        let pad = self.cell_size() * 1e-9;
        let Some((ix0, iy0, iz0, ix1, iy1, iz1)) =
            self.cell_range_for_aabb(query.min - pad, query.max + pad)
        else {
            return;
        };
        for iz in iz0..=iz1 {
            for iy in iy0..=iy1 {
                for ix in ix0..=ix1 {
                    let ca = self.cell_aabb(ix, iy, iz);
                    if !aabb_volumes_intersect(&ca, query) {
                        continue;
                    }
                    f(ix, iy, iz, self.is_occupied(ix, iy, iz));
                }
            }
        }
    }

    pub fn contains_world(&self, p: DVec3) -> bool {
        let Some((ix, iy, iz)) = self.world_to_cell(p) else {
            return false;
        };
        self.is_occupied(ix, iy, iz)
    }

    /// Initialize from virgin [`StockBox`] at given max cell edge [mm].
    ///
    /// Productive path: max 128 cells/axis (Phase 10–12).
    pub fn from_stock(stock: &StockBox, max_cell_mm: f64) -> Self {
        Self::from_stock_ex(stock, max_cell_mm, 128)
    }

    /// Like [`Self::from_stock`] with explicit axis cell limit (Phase 12.7 diagnostics).
    ///
    /// Productive code must keep `max_cells_per_axis = 128`. Higher values are for
    /// isolated accuracy / memory studies only.
    pub fn from_stock_ex(stock: &StockBox, max_cell_mm: f64, max_cells_per_axis: usize) -> Self {
        let bounds = stock.aabb;
        // Phase 10.1: allow finer cells down to 0.25 mm (was hard-floored at 0.5).
        let (nx, ny, nz, _cell, _capped) =
            StockBox::plan_occupancy_dims(&bounds, max_cell_mm.max(0.25), max_cells_per_axis);
        let size = bounds.size();
        let mut occupied = vec![false; nx * ny * nz];
        let mut virgin = 0usize;
        for iz in 0..nz {
            for iy in 0..ny {
                for ix in 0..nx {
                    let p = dvec3(
                        bounds.min.x + (ix as f64 + 0.5) * size.x / nx as f64,
                        bounds.min.y + (iy as f64 + 0.5) * size.y / ny as f64,
                        bounds.min.z + (iz as f64 + 0.5) * size.z / nz as f64,
                    );
                    let o = stock.contains_world(p);
                    occupied[Self::index(nx, ny, ix, iy, iz)] = o;
                    if o {
                        virgin += 1;
                    }
                }
            }
        }
        let dexel_k = Self::plan_dexel_k(nx, ny);
        let dexels = Self::initial_dexels(stock, &bounds, nx, ny, nz, dexel_k, &occupied);
        Self {
            bounds,
            nx,
            ny,
            nz,
            occupied: Arc::new(occupied),
            virgin_occupied: virgin,
            carved_cells: 0,
            carve_class: VoxelCarveClass::CenterInside,
            occupancy_revision: fresh_occupancy_revision(),
            dexel_top: Arc::new(dexels.iter().map(|c| col_top(c)).collect()),
            dexels: Arc::new(dexels),
            dexel_k,
            dexel_defer: false,
            dexel_max_repair_mm: 0.0,
        }
    }

    /// For a volume whose cells alone are read (a material balance), never
    /// shown: flat sweeps ([`Self::carve_flat_cylinder_sweep`]) leave the
    /// display rays as they are. The cells are cut the same.
    pub(crate) fn cells_only(mut self) -> Self {
        self.dexel_defer = true;
        self
    }

    /// M44: largest odd `k ≤` the display rays per cell with `nx·ny·k² ≤ DEXEL_MAX_RAYS`.
    fn plan_dexel_k(nx: usize, ny: usize) -> usize {
        Self::plan_dexel_k_for(
            nx,
            ny,
            DISPLAY_RAYS_PER_CELL.load(std::sync::atomic::Ordering::Relaxed),
        )
    }

    pub(crate) fn plan_dexel_k_for(nx: usize, ny: usize, wanted: usize) -> usize {
        let mut k = wanted.max(1) | 1;
        while k > 1 && nx * ny * k * k > DEXEL_MAX_RAYS {
            k -= 2;
        }
        k
    }

    /// M42: virgin dexels — the stock along each column ray (clipped to the
    /// grid), plus the span of any virgin cell whose centre it would miss.
    fn initial_dexels(
        stock: &StockBox,
        bounds: &Aabb,
        nx: usize,
        ny: usize,
        nz: usize,
        k: usize,
        occupied: &[bool],
    ) -> Vec<crate::cam::rest_dexel::Column> {
        use crate::cam::rest_dexel::{add, contains};
        let size = bounds.size();
        let (cx_s, cy_s, cz_s) = (
            size.x / nx.max(1) as f64,
            size.y / ny.max(1) as f64,
            size.z / nz.max(1) as f64,
        );
        let (fnx, fny) = (nx * k, ny * k);
        let mid = k / 2;
        let mut out = Vec::with_capacity(fnx * fny);
        for fy in 0..fny {
            for fx in 0..fnx {
                let x = bounds.min.x + (fx as f64 + 0.5) * cx_s / k as f64;
                let y = bounds.min.y + (fy as f64 + 0.5) * cy_s / k as f64;
                let mut col = Vec::new();
                for (t0, t1) in stock.ray_material(dvec3(x, y, 0.0), DVec3::Z) {
                    let (z0, z1) = (t0.max(bounds.min.z), t1.min(bounds.max.z));
                    if z0 <= z1 {
                        add(&mut col, z0, z1);
                    }
                }
                // Centre ray: keep every virgin authority cell centre inside.
                if fx % k == mid && fy % k == mid {
                    let (ix, iy) = (fx / k, fy / k);
                    for iz in 0..nz {
                        if occupied[Self::index(nx, ny, ix, iy, iz)] {
                            let zc = bounds.min.z + (iz as f64 + 0.5) * cz_s;
                            if !contains(&col, zc) {
                                let z0 = bounds.min.z + iz as f64 * cz_s;
                                add(&mut col, z0, z0 + cz_s);
                            }
                        }
                    }
                }
                out.push(col);
            }
        }
        out
    }

    /// The same material as a volume of its own: whoever noted the revision
    /// of an earlier one sees another (as after a rebuild from the stock).
    pub fn with_new_revision(&self) -> Self {
        Self { occupancy_revision: fresh_occupancy_revision(), ..self.clone() }
    }

    /// Memory of the volume, roughly (cells and display rays).
    pub fn memory_estimate_bytes(&self) -> usize {
        // A ray: its list, one or two intervals on the heap, its top.
        self.occupied.len() + self.dexels.len() * 72
    }

    /// Display rays per cell and axis.
    pub fn display_rays_per_cell(&self) -> usize {
        self.dexel_k
    }

    /// A copy with `k` (< the current count) display rays per cell and
    /// axis: each new ray is the current one nearest to its centre (the same
    /// centre when `k` divides the current count by an odd factor), so the
    /// display is coarser and its mesh a fraction of the size — live removal
    /// while playing. Otherwise an unchanged copy.
    pub fn with_display_rays(&self, k: usize) -> Self {
        let k0 = self.dexel_k;
        if k == 0 || k >= k0 {
            return self.clone();
        }
        let fnx0 = self.nx * k0;
        let (fnx, fny) = (self.nx * k, self.ny * k);
        // Sub-ray of the current grid whose centre is nearest to sub-ray j.
        let sub = |j: usize| (((j as f64 + 0.5) * k0 as f64 / k as f64).floor() as usize).min(k0 - 1);
        let map = |f: usize| (f / k) * k0 + sub(f % k);
        let mut dexels = Vec::with_capacity(fnx * fny);
        let mut tops = Vec::with_capacity(fnx * fny);
        for fy in 0..fny {
            for fx in 0..fnx {
                let i0 = map(fx) + map(fy) * fnx0;
                dexels.push(self.dexels[i0].clone());
                tops.push(self.dexel_top[i0]);
            }
        }
        let mut v = self.clone();
        v.dexels = Arc::new(dexels);
        v.dexel_top = Arc::new(tops);
        v.dexel_k = k;
        v
    }

    /// M44: display ray grid size (`nx·k`, `ny·k`).
    pub fn dexel_dims(&self) -> (usize, usize) {
        (self.nx * self.dexel_k, self.ny * self.dexel_k)
    }

    /// M44: XY footprint of one display ray.
    pub fn dexel_cell_size(&self) -> (f64, f64) {
        let c = self.cell_size();
        (c.x / self.dexel_k as f64, c.y / self.dexel_k as f64)
    }

    /// M44: material intervals of display ray (fx, fy).
    pub fn dexel_ray(&self, fx: usize, fy: usize) -> &[[f64; 2]] {
        let (fnx, fny) = self.dexel_dims();
        if fx >= fnx || fy >= fny {
            return &[];
        }
        self.dexels[fx + fy * fnx].as_slice()
    }

    /// Material intervals of the display ray under world (x, y) (`None`
    /// outside the grid).
    pub fn dexel_ray_at(&self, x: f64, y: f64) -> Option<&[[f64; 2]]> {
        let (dx, dy) = self.dexel_cell_size();
        let (fnx, fny) = self.dexel_dims();
        let fx = ((x - self.bounds.min.x) / dx).floor();
        let fy = ((y - self.bounds.min.y) / dy).floor();
        if fx < 0.0 || fy < 0.0 || fx >= fnx as f64 || fy >= fny as f64 {
            return None;
        }
        Some(self.dexel_ray(fx as usize, fy as usize))
    }

    /// M48: top of the remaining material on the display ray nearest to world
    /// (x, y); `None` outside the grid; the grid bottom when the ray is empty.
    pub fn dexel_top_at(&self, x: f64, y: f64) -> Option<f64> {
        let (dx, dy) = self.dexel_cell_size();
        let (fnx, fny) = self.dexel_dims();
        let fx = ((x - self.bounds.min.x) / dx).floor();
        let fy = ((y - self.bounds.min.y) / dy).floor();
        if fx < 0.0 || fy < 0.0 || fx >= fnx as f64 || fy >= fny as f64 {
            return None;
        }
        Some(
            self.dexel_ray(fx as usize, fy as usize)
                .last()
                .map(|iv| iv[1])
                .unwrap_or(self.bounds.min.z),
        )
    }

    #[cfg(test)]
    /// M44: volume held by the display rays [mm³].
    pub fn dexel_volume_mm3(&self) -> f64 {
        let (dx, dy) = self.dexel_cell_size();
        self.dexels
            .iter()
            .flat_map(|c| c.iter())
            .map(|iv| (iv[1] - iv[0]).max(0.0))
            .sum::<f64>()
            * dx
            * dy
    }

    #[cfg(test)]
    fn centre_ray_index(&self, ix: usize, iy: usize) -> usize {
        let k = self.dexel_k;
        (ix * k + k / 2) + (iy * k + k / 2) * self.nx * k
    }

    /// M42: any column still holds dexel material.
    pub fn has_dexel_material(&self) -> bool {
        self.dexels.iter().any(|c| c.iter().any(|iv| iv[1] - iv[0] > 1e-9))
    }

    #[cfg(test)]
    /// M42: material intervals `[z_lo, z_hi]` of column (ix, iy).
    pub fn dexel_column(&self, ix: usize, iy: usize) -> &[[f64; 2]] {
        if ix >= self.nx || iy >= self.ny {
            return &[];
        }
        self.dexels[self.centre_ray_index(ix, iy)].as_slice()
    }

    #[cfg(test)]
    /// M42: cells the authority marks as material whose centre the dexel misses
    /// (must be 0 — the display never shows less than `occupied[]`).
    pub fn dexel_invariant_violations(&self) -> usize {
        let c = self.cell_size();
        let mut bad = 0;
        for iy in 0..self.ny {
            for ix in 0..self.nx {
                let col = &self.dexels[self.centre_ray_index(ix, iy)];
                for iz in 0..self.nz {
                    if self.is_occupied(ix, iy, iz) {
                        let zc = self.bounds.min.z + (iz as f64 + 0.5) * c.z;
                        if !crate::cam::rest_dexel::contains(col, zc) {
                            bad += 1;
                        }
                    }
                }
            }
        }
        bad
    }

    /// M42: subtract a convex carve body from the dexels of the columns whose
    /// centres lie in the XY box `[min, max]`. `body(x, y)` gives the body's
    /// interval(s) along that column's ray. Centres still occupied per the
    /// authority are kept (fail-safe).
    fn dexel_carve(
        &mut self,
        min: DVec3,
        max: DVec3,
        body: impl Fn(f64, f64) -> [Option<(f64, f64)>; 2],
    ) {
        if self.dexel_defer {
            return;
        }
        self.dexel_carve_rays(min, max, body);
    }

    /// M44: subtract `body` from every display ray whose XY lies in `[min, max]`.
    /// Centre rays keep the centres the authority still marks as material.
    fn dexel_carve_rays(
        &mut self,
        min: DVec3,
        max: DVec3,
        body: impl Fn(f64, f64) -> [Option<(f64, f64)>; 2],
    ) {
        self.dexel_carve_rows(min, max, min.z, |_| Some((min.x, max.x)), body);
    }

    /// M44: as [`Self::dexel_carve_rays`], visiting per row `y` only the rays
    /// with x in `row_x(y)` (the body's footprint on that row).
    /// `z_floor`: the body lies at or above it (rays whose material ends below
    /// are skipped without touching their interval list).
    fn dexel_carve_rows(
        &mut self,
        min: DVec3,
        max: DVec3,
        z_floor: f64,
        row_x: impl Fn(f64) -> Option<(f64, f64)>,
        body: impl Fn(f64, f64) -> [Option<(f64, f64)>; 2],
    ) {
        self.dexel_carve_rows_floor(min, max, |_, _| z_floor, row_x, body)
    }

    /// As [`Self::dexel_carve_rows`] with the floor per ray: `ray_floor(x, y)`
    /// is at or below the body's lowest point on that ray (a ray whose
    /// material ends there is skipped before `body` is evaluated).
    fn dexel_carve_rows_floor(
        &mut self,
        min: DVec3,
        max: DVec3,
        ray_floor: impl Fn(f64, f64) -> f64,
        row_x: impl Fn(f64) -> Option<(f64, f64)>,
        body: impl Fn(f64, f64) -> [Option<(f64, f64)>; 2],
    ) {
        let c = self.cell_size();
        let k = self.dexel_k;
        let (nx, ny, nz) = (self.nx, self.ny, self.nz);
        let (fnx, fny) = (nx * k, ny * k);
        let (dx, dy) = (c.x / k as f64, c.y / k as f64);
        let bmin = self.bounds.min;
        let fy0 = ((min.y - bmin.y) / dy - 0.5).ceil().max(0.0) as usize;
        let fy1f = ((max.y - bmin.y) / dy - 0.5).floor();
        if fy1f < 0.0 || fnx == 0 || fny == 0 {
            return;
        }
        let fy1 = (fy1f as usize).min(fny - 1);
        let (zmin, zmax) = (bmin.z, self.bounds.max.z);
        let mid = k / 2;
        let mut repair = self.dexel_max_repair_mm;
        let mut kept: Vec<f64> = Vec::new();
        let occ = &self.occupied;
        let dexels = &mut self.dexels;
        let tops = &mut self.dexel_top;
        for fy in fy0..=fy1 {
            let y = bmin.y + (fy as f64 + 0.5) * dy;
            let Some((xa, xb)) = row_x(y) else {
                continue;
            };
            let (xa, xb) = (xa.max(min.x), xb.min(max.x));
            let fx0 = ((xa - bmin.x) / dx - 0.5).ceil().max(0.0) as usize;
            let fx1f = ((xb - bmin.x) / dx - 0.5).floor();
            if fx1f < 0.0 {
                continue;
            }
            let fx1 = (fx1f as usize).min(fnx - 1);
            for fx in fx0..=fx1 {
                let x = bmin.x + (fx as f64 + 0.5) * dx;
                if tops[fx + fy * fnx] <= ray_floor(x, y) {
                    continue;
                }
                let centre = fx % k == mid && fy % k == mid;
                for iv in body(x, y).into_iter().flatten() {
                    let (z0, z1) = (iv.0.max(zmin - c.z), iv.1.min(zmax + c.z));
                    if z0 > z1 {
                        continue;
                    }
                    let ci = fx + fy * fnx;
                    // Nothing to remove here (already cut / air): no work, no write.
                    if !crate::cam::rest_dexel::overlaps(&dexels[ci], z0, z1) {
                        continue;
                    }
                    let col = &mut Arc::make_mut(dexels)[ci];
                    if centre {
                        let (ix, iy) = (fx / k, fy / k);
                        kept.clear();
                        let iz0 = (((z0 - zmin) / c.z).floor().max(0.0) as usize).min(nz - 1);
                        let iz1 = (((z1 - zmin) / c.z).ceil().max(0.0) as usize).min(nz - 1);
                        for iz in iz0..=iz1 {
                            let zc = zmin + (iz as f64 + 0.5) * c.z;
                            if zc >= z0 && zc <= z1 && occ[Self::index(nx, ny, ix, iy, iz)] {
                                kept.push(zc);
                            }
                        }
                        let s = crate::cam::rest_dexel::subtract_keeping(col, z0, z1, &kept);
                        repair = repair.max(s);
                    } else {
                        crate::cam::rest_dexel::subtract(col, z0, z1);
                    }
                    Arc::make_mut(tops)[ci] = col_top(col);
                }
            }
        }
        self.dexel_max_repair_mm = repair;
    }

    /// Feed-path sample spacing [mm]: `min(½·cell_min, max(0.2·R, 0.15))`.
    ///
    /// Always ≤ half the smallest cell edge so midpoint classification cannot
    /// leave unsampled gaps larger than the voxel grid between tip stamps.
    pub fn sweep_step_mm(&self, tool_radius: f64) -> f64 {
        let cell_min = self
            .cell_size()
            .x
            .min(self.cell_size().y)
            .min(self.cell_size().z);
        let by_radius = (tool_radius * 0.2).max(0.15);
        // `min(½·cell, max(0.2·R, 0.15))` — never larger than half a cell.
        (cell_min * 0.5).min(by_radius)
    }

    /// Clear material inside a flat-end cutting body.
    ///
    /// - `tip`: tool tip = centre of the flat end face (toolpath point).
    /// - `axis`: tool axis = approach direction, pointing **out of the material**
    ///   toward the shank (same convention as [`Self::carve_ball_nose`] and the
    ///   Phase 14.28 assembly, holder at `tip + axis·flute`).
    /// - Cutting body: finite cylinder of radius `r` from the end face at `tip`
    ///   along **+axis** up to `tip + axis·flute_len`. Material below the tip
    ///   (−axis) is never removed (U4: was `tip − axis·flute_len`, which cut
    ///   below the toolpath).
    ///
    /// Exact finite-cylinder test (no spherical end-caps).
    pub fn carve_flat_cylinder(
        &mut self,
        tip: DVec3,
        axis: DVec3,
        radius: f64,
        flute_len: f64,
    ) -> usize {
        crate::cam::cancel::check();
        let axis = axis.normalize_or_zero();
        if axis.length_squared() < 1e-12 || radius <= 0.0 || flute_len <= 0.0 {
            return 0;
        }
        let a = tip;
        let b = tip + axis * flute_len;
        self.carve_finite_cylinder_segment(a, b, radius)
    }

    /// Clear the volume a flat-end cutting body sweeps while its tip moves
    /// straight from `ta` to `tb` (axis fixed): every cell whose centre the
    /// cylinder (radius, `flute_len` along `axis` from the tip) covers at
    /// some point of the motion. Exact per cell, instead of stamping the
    /// cylinder every half cell (a tilted cylinder's box re-tested dozens of
    /// times). The motion is taken in pieces of about one tool radius, so
    /// each piece's box stays close to the swept body.
    pub fn carve_flat_cylinder_sweep(
        &mut self,
        ta: DVec3,
        tb: DVec3,
        axis: DVec3,
        radius: f64,
        flute_len: f64,
    ) -> usize {
        crate::cam::cancel::check();
        let axis = axis.normalize_or_zero();
        if axis.length_squared() < 1e-12 || radius <= 0.0 || flute_len <= 0.0 {
            return 0;
        }
        let len = (tb - ta).length();
        let pieces = ((len / radius.max(0.5)).ceil() as usize).max(1);
        let er = self.effective_radius(radius);
        let er2 = er * er;
        let c = self.cell_size();
        let bmin = self.bounds.min;
        let (nx, ny) = (self.nx, self.ny);
        // Box of the cylinder around its axis segment: per world axis the
        // disc's extent r·√(1 − a_i²), plus a float margin.
        let ext = DVec3::new(
            er * (1.0 - axis.x * axis.x).max(0.0).sqrt(),
            er * (1.0 - axis.y * axis.y).max(0.0).sqrt(),
            er * (1.0 - axis.z * axis.z).max(0.0).sqrt(),
        ) + DVec3::splat(1e-9);
        let mut hits: Vec<usize> = Vec::new();
        let mut n = 0usize;
        for k in 0..pieces {
            let pa = ta + (tb - ta) * (k as f64 / pieces as f64);
            let pb = ta + (tb - ta) * ((k + 1) as f64 / pieces as f64);
            let top_a = pa + axis * flute_len;
            let top_b = pb + axis * flute_len;
            let min = pa.min(pb).min(top_a).min(top_b) - ext;
            let max = pa.max(pb).max(top_a).max(top_b) + ext;
            let Some((ix0, iy0, iz0, ix1, iy1, iz1)) = self.cell_range_for_aabb(min, max) else {
                continue;
            };
            let s = pb - pa;
            let sa = s.dot(axis);
            let v = s - axis * sa;
            let vv = v.length_squared();
            hits.clear();
            for iz in iz0..=iz1 {
                for iy in iy0..=iy1 {
                    for ix in ix0..=ix1 {
                        let i = Self::index(nx, ny, ix, iy, iz);
                        if !self.occupied[i] {
                            continue;
                        }
                        let q = cell_center_at(bmin, c, ix, iy, iz) - pa;
                        if point_in_cylinder_sweep(q, axis, sa, v, vv, er2, flute_len) {
                            hits.push(i);
                        }
                    }
                }
            }
            if !hits.is_empty() {
                let occ = Arc::make_mut(&mut self.occupied);
                for &i in &hits {
                    if occ[i] {
                        occ[i] = false;
                        n += 1;
                    }
                }
            }
        }
        // M42: the display rays, each cut once by the exact interval of the
        // body swept over the whole motion (the pieces only keep the boxes of
        // the cells small).
        if !self.dexel_defer {
            let (top_a, top_b) = (ta + axis * flute_len, tb + axis * flute_len);
            let min = ta.min(tb).min(top_a).min(top_b) - ext;
            let max = ta.max(tb).max(top_a).max(top_b) + ext;
            let sweep = crate::cam::rest_dexel::SweptCylinder::new(ta, tb - ta, axis, flute_len, er2);
            self.dexel_carve_rows_floor(
                min,
                max,
                |x, y| end_face_floor(x, y, ta, tb, axis, min.z),
                |y| footprint_row_x(y, &[ta, tb, top_a, top_b], er),
                |x, y| [sweep.interval(x, y), None],
            );
        }
        self.note_cells_cleared(n);
        n
    }

    #[cfg(test)]
    /// Full sphere primitive (tests / helpers). Prefer [`Self::carve_ball_nose`] for tools.
    pub fn carve_ball(&mut self, tip: DVec3, axis: DVec3, radius: f64) -> usize {
        crate::cam::cancel::check();
        let axis = axis.normalize_or_zero();
        if axis.length_squared() < 1e-12 || radius <= 0.0 {
            return 0;
        }
        let centre = tip + axis * radius;
        self.carve_sphere(centre, radius)
    }

    /// Whether BallNose flute/radius define a complete hemisphere + optional flute.
    ///
    /// `flute_length < R` is **not** supported (no invented spherical cap).
    pub fn ball_nose_profile_supported(radius: f64, flute_len: f64) -> bool {
        radius > 0.0 && flute_len + 1e-12 >= radius
    }

    /// Ball-nose cutting body: southern hemisphere + cylindrical flute.
    ///
    /// - Tip = south pole; centre = `tip + R·axis` (axis = approach / out of stock).
    /// - Hemisphere: `|p−c| ≤ R` and `(p−c)·axis ≤ 0`.
    /// - Flute cylinder: from equator `c` along `+axis` for `H = max(0, flute_len−R)`,
    ///   radius `R`, flat far end (no extra sphere).
    /// - Equator disk belongs to both parts; cells are cleared once.
    /// - Returns 0 without carving when `flute_len < R` (unsupported profile).
    pub fn carve_ball_nose(
        &mut self,
        tip: DVec3,
        axis: DVec3,
        radius: f64,
        flute_len: f64,
    ) -> usize {
        crate::cam::cancel::check();
        let axis = axis.normalize_or_zero();
        if axis.length_squared() < 1e-12 || radius <= 0.0 {
            return 0;
        }
        if !Self::ball_nose_profile_supported(radius, flute_len) {
            return 0;
        }
        let centre = tip + axis * radius;
        let er = self.effective_radius(radius);
        let er2 = er * er;
        let h = (flute_len - radius).max(0.0);
        let far = centre + axis * h;
        // AABB: hemisphere toward tip (−axis) plus flute toward shank (+axis).
        let cs = self.cell_size();
        let pad = er + cs.x.max(cs.y).max(cs.z);
        let min = tip.min(far) - DVec3::splat(pad);
        let max = tip.max(far).max(centre) + DVec3::splat(pad);
        let Some((ix0, iy0, iz0, ix1, iy1, iz1)) = self.cell_range_for_aabb(min, max) else {
            return 0;
        };
        let bmin = self.bounds.min;
        let csz = self.cell_size();
        let nx = self.nx;
        let ny = self.ny;
        let mut n = 0usize;
        if stamp_make_mut_once() && Arc::strong_count(&self.occupied) == 1 {
            let occ = Arc::get_mut(&mut self.occupied).expect("unique occupied");
            for iz in iz0..=iz1 {
                for iy in iy0..=iy1 {
                    for ix in ix0..=ix1 {
                        let i = Self::index(nx, ny, ix, iy, iz);
                        if !occ[i] {
                            continue;
                        }
                        let p = cell_center_at(bmin, csz, ix, iy, iz);
                        if point_in_ball_nose(p, tip, axis, radius, er2, flute_len) {
                            occ[i] = false;
                            n += 1;
                        }
                    }
                }
            }
        } else {
            for iz in iz0..=iz1 {
                for iy in iy0..=iy1 {
                    for ix in ix0..=ix1 {
                        let i = Self::index(nx, ny, ix, iy, iz);
                        if !self.occupied[i] {
                            continue;
                        }
                        let p = cell_center_at(bmin, csz, ix, iy, iz);
                        if point_in_ball_nose(p, tip, axis, radius, er2, flute_len) {
                            Arc::make_mut(&mut self.occupied)[i] = false;
                            n += 1;
                        }
                    }
                }
            }
        }
        // M42: hemisphere + flute on the dexels (same pieces as point_in_ball_nose).
        self.dexel_carve(min, max, |x, y| {
            crate::cam::rest_dexel::ball_nose_intervals(x, y, tip, axis, radius, er2, flute_len)
        });
        self.note_cells_cleared(n);
        n
    }

    #[cfg(test)]
    /// Analytic BallNose solid volume [mm³]: `⅔πR³ + πR²·max(0, flute−R)`.
    pub fn analytic_ball_nose_volume_mm3(radius: f64, flute_len: f64) -> f64 {
        let r = radius.max(0.0);
        let hemi = 2.0 / 3.0 * std::f64::consts::PI * r * r * r;
        let h = (flute_len - r).max(0.0);
        hemi + std::f64::consts::PI * r * r * h
    }

    #[cfg(test)]
    /// Analytic southern hemisphere only: `⅔πR³`.
    pub fn analytic_hemisphere_volume_mm3(radius: f64) -> f64 {
        let r = radius.max(0.0);
        2.0 / 3.0 * std::f64::consts::PI * r * r * r
    }

    /// Exact **finite cylinder** between endpoints `a`…`b` (flat ends — not a capsule).
    ///
    /// A point is inside iff its axial parameter lies in `[0, L]` and its radial
    /// distance to the axis is ≤ `radius`. Hemispherical end-caps are excluded.
    ///
    /// Phase 13.18 — for [`VoxelCarveClass::CenterInside`], the search box uses pad
    /// `R+ε` (every hittable cell **centre** lies in the segment⊕ball AABB). Legacy
    /// pad `R+cell` remains when tight candidates are off. Z-aligned segments also
    /// use XY circle scanlines that only omit centres with radial distance > R.
    pub fn carve_finite_cylinder_segment(&mut self, a: DVec3, b: DVec3, radius: f64) -> usize {
        crate::cam::cancel::check();
        let er = self.effective_radius(radius);
        let er2 = er * er;
        let c = self.cell_size();
        let bmin = self.bounds.min;
        let cell_pad = c.x.max(c.y).max(c.z);
        let tight =
            stamp_tight_candidates() && matches!(self.carve_class, VoxelCarveClass::CenterInside);
        // CenterInside: centre ∈ cylinder ⇒ centre ∈ AABB(segment ⊕ ball(R)).
        // ε absorbs float rounding without restoring a full cell pad.
        let pad = if tight { er + 1e-9 } else { er + cell_pad };
        let min = a.min(b) - DVec3::splat(pad);
        let max = a.max(b) + DVec3::splat(pad);
        let Some((ix0, iy0, iz0, ix1, iy1, iz1)) = self.cell_range_for_aabb(min, max) else {
            sim_add(&SIM_TIP_STAMPS, 1);
            return 0;
        };
        let legacy_pad = er + cell_pad;
        let legacy_min = a.min(b) - DVec3::splat(legacy_pad);
        let legacy_max = a.max(b) + DVec3::splat(legacy_pad);
        let legacy_n = self
            .cell_range_for_aabb(legacy_min, legacy_max)
            .map(|(a0, b0, c0, a1, b1, c1)| ((a1 - a0 + 1) * (b1 - b0 + 1) * (c1 - c0 + 1)) as u64)
            .unwrap_or(0);

        let ab = b - a;
        let z_aligned = tight && ab.x.abs() <= 1e-12 && ab.y.abs() <= 1e-12;
        let axis_xy = dvec3(a.x, a.y, 0.0); // tip XY (a and b share XY when Z-aligned)

        let opt = stamp_make_mut_once();
        let mut n = 0usize;
        let mut visited = 0u64;
        let mut skip_empty = 0u64;
        let mut tested = 0u64;
        let mut make_mut_calls = 0u64;

        let nx = self.nx;
        let ny = self.ny;

        let run_box = |occ: &mut [bool],
                       visited: &mut u64,
                       skip_empty: &mut u64,
                       tested: &mut u64,
                       n: &mut usize| {
            if z_aligned {
                // XY circle scanline: only centres with (x-ax)²+(y-ay)² ≤ R² (+ulp).
                let cx = c.x.max(1e-15);
                let cy = c.y.max(1e-15);
                let r_eps2 = er2 * (1.0 + 2e-12) + 1e-24; // closed disk, float margin
                for iz in iz0..=iz1 {
                    for iy in iy0..=iy1 {
                        let y = bmin.y + (iy as f64 + 0.5) * cy;
                        let dy = y - axis_xy.y;
                        let rem = r_eps2 - dy * dy;
                        if rem < 0.0 {
                            continue;
                        }
                        let dx = rem.sqrt();
                        // ix with centre x ∈ [ax-dx, ax+dx]
                        let x_lo = axis_xy.x - dx;
                        let x_hi = axis_xy.x + dx;
                        let mut i_lo = ((x_lo - bmin.x) / cx - 0.5).ceil() as isize;
                        let mut i_hi = ((x_hi - bmin.x) / cx - 0.5).floor() as isize;
                        i_lo = i_lo.max(ix0 as isize);
                        i_hi = i_hi.min(ix1 as isize);
                        if i_lo > i_hi {
                            continue;
                        }
                        for ix in i_lo as usize..=i_hi as usize {
                            let i = Self::index(nx, ny, ix, iy, iz);
                            *visited += 1;
                            if !occ[i] {
                                *skip_empty += 1;
                                continue;
                            }
                            *tested += 1;
                            let p = cell_center_at(bmin, c, ix, iy, iz);
                            if point_in_finite_cylinder(p, a, b, er2) {
                                occ[i] = false;
                                *n += 1;
                            }
                        }
                    }
                }
            } else {
                for iz in iz0..=iz1 {
                    for iy in iy0..=iy1 {
                        for ix in ix0..=ix1 {
                            let i = Self::index(nx, ny, ix, iy, iz);
                            *visited += 1;
                            if !occ[i] {
                                *skip_empty += 1;
                                continue;
                            }
                            *tested += 1;
                            let p = cell_center_at(bmin, c, ix, iy, iz);
                            if point_in_finite_cylinder(p, a, b, er2) {
                                occ[i] = false;
                                *n += 1;
                            }
                        }
                    }
                }
            }
        };

        if opt {
            if Arc::strong_count(&self.occupied) == 1 {
                let occ = Arc::get_mut(&mut self.occupied).expect("unique occupied");
                make_mut_calls = 1;
                run_box(occ, &mut visited, &mut skip_empty, &mut tested, &mut n);
            } else {
                // Shared: collect then one make_mut (same clears).
                let mut hits: Vec<usize> = Vec::new();
                if z_aligned {
                    let cx = c.x.max(1e-15);
                    let cy = c.y.max(1e-15);
                    let r_eps2 = er2 * (1.0 + 2e-12) + 1e-24;
                    for iz in iz0..=iz1 {
                        for iy in iy0..=iy1 {
                            let y = bmin.y + (iy as f64 + 0.5) * cy;
                            let dy = y - axis_xy.y;
                            let rem = r_eps2 - dy * dy;
                            if rem < 0.0 {
                                continue;
                            }
                            let dx = rem.sqrt();
                            let x_lo = axis_xy.x - dx;
                            let x_hi = axis_xy.x + dx;
                            let mut i_lo = ((x_lo - bmin.x) / cx - 0.5).ceil() as isize;
                            let mut i_hi = ((x_hi - bmin.x) / cx - 0.5).floor() as isize;
                            i_lo = i_lo.max(ix0 as isize);
                            i_hi = i_hi.min(ix1 as isize);
                            if i_lo > i_hi {
                                continue;
                            }
                            for ix in i_lo as usize..=i_hi as usize {
                                let i = Self::index(nx, ny, ix, iy, iz);
                                visited += 1;
                                if !self.occupied[i] {
                                    skip_empty += 1;
                                    continue;
                                }
                                tested += 1;
                                let p = cell_center_at(bmin, c, ix, iy, iz);
                                if point_in_finite_cylinder(p, a, b, er2) {
                                    hits.push(i);
                                }
                            }
                        }
                    }
                } else {
                    for iz in iz0..=iz1 {
                        for iy in iy0..=iy1 {
                            for ix in ix0..=ix1 {
                                let i = Self::index(nx, ny, ix, iy, iz);
                                visited += 1;
                                if !self.occupied[i] {
                                    skip_empty += 1;
                                    continue;
                                }
                                tested += 1;
                                let p = cell_center_at(bmin, c, ix, iy, iz);
                                if point_in_finite_cylinder(p, a, b, er2) {
                                    hits.push(i);
                                }
                            }
                        }
                    }
                }
                if !hits.is_empty() {
                    let occ = Arc::make_mut(&mut self.occupied);
                    make_mut_calls = 1;
                    for i in hits {
                        if occ[i] {
                            occ[i] = false;
                            n += 1;
                        }
                    }
                }
            }
        } else {
            // Legacy organisation: per-clear make_mut; still uses current pad/scan.
            if z_aligned {
                let cx = c.x.max(1e-15);
                let cy = c.y.max(1e-15);
                let r_eps2 = er2 * (1.0 + 2e-12) + 1e-24;
                for iz in iz0..=iz1 {
                    for iy in iy0..=iy1 {
                        let y = bmin.y + (iy as f64 + 0.5) * cy;
                        let dy = y - axis_xy.y;
                        let rem = r_eps2 - dy * dy;
                        if rem < 0.0 {
                            continue;
                        }
                        let dx = rem.sqrt();
                        let x_lo = axis_xy.x - dx;
                        let x_hi = axis_xy.x + dx;
                        let mut i_lo = ((x_lo - bmin.x) / cx - 0.5).ceil() as isize;
                        let mut i_hi = ((x_hi - bmin.x) / cx - 0.5).floor() as isize;
                        i_lo = i_lo.max(ix0 as isize);
                        i_hi = i_hi.min(ix1 as isize);
                        if i_lo > i_hi {
                            continue;
                        }
                        for ix in i_lo as usize..=i_hi as usize {
                            let i = Self::index(nx, ny, ix, iy, iz);
                            visited += 1;
                            if !self.occupied[i] {
                                skip_empty += 1;
                                continue;
                            }
                            tested += 1;
                            let p = cell_center_at(bmin, c, ix, iy, iz);
                            if point_in_finite_cylinder(p, a, b, er2) {
                                Arc::make_mut(&mut self.occupied)[i] = false;
                                make_mut_calls += 1;
                                n += 1;
                            }
                        }
                    }
                }
            } else {
                for iz in iz0..=iz1 {
                    for iy in iy0..=iy1 {
                        for ix in ix0..=ix1 {
                            let i = Self::index(nx, ny, ix, iy, iz);
                            visited += 1;
                            if !self.occupied[i] {
                                skip_empty += 1;
                                continue;
                            }
                            tested += 1;
                            let p = cell_center_at(bmin, c, ix, iy, iz);
                            if point_in_finite_cylinder(p, a, b, er2) {
                                Arc::make_mut(&mut self.occupied)[i] = false;
                                make_mut_calls += 1;
                                n += 1;
                            }
                        }
                    }
                }
            }
        }
        self.note_cells_cleared(n);
        let cand_n = visited; // actual candidates processed
        let omitted = legacy_n.saturating_sub(cand_n);
        sim_add(&SIM_TIP_STAMPS, 1);
        // M42: same finite cylinder (same classification radius) on the dexels.
        {
            let pad = DVec3::splat(er);
            self.dexel_carve(a.min(b) - pad, a.max(b) + pad, |x, y| {
                [crate::cam::rest_dexel::cylinder_interval(x, y, a, b, er2), None]
            });
        }
        sim_add(&SIM_AABB_CELLS, cand_n);
        sim_add(&SIM_VISITED, visited);
        sim_add(&SIM_SKIP_EMPTY, skip_empty);
        sim_add(&SIM_GEOM_TESTS, tested);
        sim_add(&SIM_CLEARED, n as u64);
        sim_add(&SIM_MAKE_MUT, make_mut_calls);
        sim_add(&SIM_OMITTED, omitted);
        if sim_prof_on() {
            let mut cur = SIM_MAX_AABB.load(Ordering::Relaxed);
            while cand_n > cur {
                match SIM_MAX_AABB.compare_exchange_weak(
                    cur,
                    cand_n,
                    Ordering::Relaxed,
                    Ordering::Relaxed,
                ) {
                    Ok(_) => break,
                    Err(v) => cur = v,
                }
            }
        }
        n
    }

    #[cfg(test)]
    pub fn carve_sphere(&mut self, centre: DVec3, radius: f64) -> usize {
        crate::cam::cancel::check();
        let er = self.effective_radius(radius);
        let er2 = er * er;
        let c = self.cell_size();
        let bmin = self.bounds.min;
        let pad = er + c.x.max(c.y).max(c.z);
        let min = centre - DVec3::splat(pad);
        let max = centre + DVec3::splat(pad);
        let Some((ix0, iy0, iz0, ix1, iy1, iz1)) = self.cell_range_for_aabb(min, max) else {
            return 0;
        };
        let nx = self.nx;
        let ny = self.ny;
        let mut n = 0usize;
        if stamp_make_mut_once() {
            let occ = Arc::make_mut(&mut self.occupied);
            for iz in iz0..=iz1 {
                for iy in iy0..=iy1 {
                    for ix in ix0..=ix1 {
                        let i = Self::index(nx, ny, ix, iy, iz);
                        if !occ[i] {
                            continue;
                        }
                        let p = cell_center_at(bmin, c, ix, iy, iz);
                        if (p - centre).length_squared() <= er2 {
                            occ[i] = false;
                            n += 1;
                        }
                    }
                }
            }
        } else {
            for iz in iz0..=iz1 {
                for iy in iy0..=iy1 {
                    for ix in ix0..=ix1 {
                        let i = Self::index(nx, ny, ix, iy, iz);
                        if !self.occupied[i] {
                            continue;
                        }
                        let p = cell_center_at(bmin, c, ix, iy, iz);
                        if (p - centre).length_squared() <= er2 {
                            Arc::make_mut(&mut self.occupied)[i] = false;
                            n += 1;
                        }
                    }
                }
            }
        }
        // M42: same sphere on the dexels.
        let pad = DVec3::splat(er);
        self.dexel_carve(centre - pad, centre + pad, |x, y| {
            [crate::cam::rest_dexel::sphere_interval(x, y, centre, er2), None]
        });
        self.note_cells_cleared(n);
        n
    }

    /// Sampled sweep of [`Self::carve_ball_nose`] along tip segment (fixed axis).
    pub fn carve_ball_nose_segment(
        &mut self,
        tip_a: DVec3,
        tip_b: DVec3,
        axis: DVec3,
        radius: f64,
        flute_len: f64,
    ) -> usize {
        crate::cam::cancel::check();
        let axis = axis.normalize_or_zero();
        if axis.length_squared() < 1e-12 || radius <= 0.0 {
            return 0;
        }
        let ab = tip_b - tip_a;
        let len = ab.length();
        let step = self.sweep_step_mm(radius);
        let samples = if len < 1e-12 {
            1
        } else {
            ((len / step).ceil() as usize).clamp(1, 8192)
        };
        let mut n = 0usize;
        for s in 0..=samples {
            let t = s as f64 / samples.max(1) as f64;
            n += self.carve_ball_nose(tip_a + ab * t, axis, radius, flute_len);
        }
        n
    }

    /// Apply toolpath up to `progress` ∈ [0,1]. Feed only. World tip positions.
    ///
    /// `tool_axis` is the approach (+out of material).
    /// FlatEnd: finite flute cylinder. BallNose: hemisphere + flute (see [`Self::carve_ball_nose`]).
    pub fn apply_toolpath_append(
        &mut self,
        path: &Toolpath,
        progress: f64,
        tool_radius: f64,
        tool_axis: DVec3,
        profile: RemovalProfile,
        flute_len: f64,
    ) -> usize {
        self.apply_toolpath_range(path, 0.0, progress, tool_radius, tool_axis, profile, flute_len)
    }

    /// M43c: apply only the part of the path between `from` and `to` (progress
    /// ∈ [0,1], by path length). `from = 0` is exactly
    /// [`Self::apply_toolpath_append`]. Used for the live playback display on a
    /// copy of the volume; the stamp positions of a range start differ from a
    /// full run, so the exact state is always rebuilt from 0.
    #[allow(clippy::too_many_arguments)]
    pub fn apply_toolpath_range(
        &mut self,
        path: &Toolpath,
        from: f64,
        to: f64,
        tool_radius: f64,
        tool_axis: DVec3,
        profile: RemovalProfile,
        flute_len: f64,
    ) -> usize {
        self.apply_toolpath_range_from(path, from, to, tool_radius, tool_axis, profile, flute_len, None)
    }

    /// [`Self::apply_toolpath_range`], begun at `start`: a segment at or
    /// before `from`, the length before it and the whole length, known to the
    /// live display ([`crate::cam::path_walk`]); `None`: walked from the start.
    #[allow(clippy::too_many_arguments)]
    pub fn apply_toolpath_range_from(
        &mut self,
        path: &Toolpath,
        from: f64,
        to: f64,
        tool_radius: f64,
        tool_axis: DVec3,
        profile: RemovalProfile,
        flute_len: f64,
        start: Option<(usize, f64, f64)>,
    ) -> usize {
        if path.segment_count() == 0 || tool_radius <= 0.0 {
            return 0;
        }
        let axis = tool_axis.normalize_or_zero();
        if axis.length_squared() < 1e-12 {
            return 0;
        }
        let (first, before, total) = start.unwrap_or_else(|| (0, 0.0, path.total_length()));
        let total = total.max(1e-12);
        let cut_len = to.clamp(0.0, 1.0) * total;
        let start_len = from.clamp(0.0, 1.0) * total;
        if start_len > cut_len {
            return 0;
        }
        let step = self.sweep_step_mm(tool_radius);
        let mut walked = before;
        let mut carved = 0usize;
        let t_carve = Instant::now();

        // V-bit / bull nose at a slant to the display rays.
        let pad = self.effective_radius(tool_radius) - tool_radius;
        let turned = match (profile.cone_shape(), profile.torus_shape()) {
            (Some(c), _) => crate::cam::rest_dexel::TurnedBody::cones(tool_radius, pad, c, flute_len),
            (_, Some(t)) => vec![crate::cam::rest_dexel::TurnedBody::torus(tool_radius, pad, t, flute_len)],
            _ => Vec::new(),
        };

        let fixed_axis = axis;
        for (k, w) in path.points.windows(2).enumerate().skip(first) {
            let a = w[0].position;
            let b = w[1].position;
            let seg = (b - a).length();
            if seg < 1e-12 {
                walked += seg;
                continue;
            }
            // 4-axis simultaneous: each segment with its own tool axis.
            let axis = match (path.tool_axis_at(k), path.tool_axis_at(k + 1)) {
                (Some(p), Some(q)) => (p + q).try_normalize().unwrap_or(fixed_axis),
                _ => fixed_axis,
            };
            let end = (walked + seg).min(cut_len);
            if walked >= cut_len {
                break;
            }
            if walked + seg < start_len {
                walked += seg;
                continue;
            }
            if w[1].motion == MotionType::Feed {
                sim_add(&SIM_FEED_SEG, 1);
                let t0 = ((start_len - walked) / seg).clamp(0.0, 1.0);
                let t1 = ((end - walked) / seg).clamp(0.0, 1.0);
                let tip_a = a + (b - a) * t0;
                let tip_b = a + (b - a) * t1;
                // M44: vertical axis → display rays cut once per segment by the
                // exact sweep (after the authority stamps, which it protects).
                let vertical = (axis - DVec3::Z).length_squared() < 1e-18;
                let sweep = vertical
                    && match profile {
                        RemovalProfile::FlatEnd => flute_len > 0.0,
                        RemovalProfile::BallNose => flute_len + 1e-12 >= 2.0 * tool_radius,
                        // Cone / torus: stamped (their rays below), no exact sweep.
                        RemovalProfile::Cone { .. } | RemovalProfile::Centre { .. } | RemovalProfile::Torus { .. } | RemovalProfile::Unsupported => false,
                    };
                self.dexel_defer = sweep;
                match profile {
                    RemovalProfile::Unsupported => {
                        // No cutting volume — undefined solids.
                    }
                    RemovalProfile::BallNose => {
                        if flute_len + 1e-12 < tool_radius {
                            // Invalid BallNose profile: refuse inventing a partial sphere.
                        } else {
                            carved += self.carve_ball_nose_segment(
                                tip_a,
                                tip_b,
                                axis,
                                tool_radius,
                                flute_len,
                            );
                        }
                    }
                    RemovalProfile::FlatEnd if !vertical => {
                        // Tilted axis: the exact sweep of the segment (stamps
                        // re-tested the tilted cylinder's box every half cell).
                        if flute_len > 0.0 {
                            carved += self.carve_flat_cylinder_sweep(tip_a, tip_b, axis, tool_radius, flute_len);
                        }
                    }
                    RemovalProfile::FlatEnd => {
                        if flute_len > 0.0 {
                            let mut t = t0;
                            while t <= t1 + 1e-9 {
                                let tip = a + (b - a) * t.min(t1);
                                carved +=
                                    self.carve_flat_cylinder(tip, axis, tool_radius, flute_len);
                                if t >= t1 {
                                    break;
                                }
                                t = (t + step / seg).min(t1);
                            }
                        }
                    }
                    RemovalProfile::Torus { .. } => {
                        if let (Some(torus), true) = (profile.torus_shape(), flute_len > 0.0) {
                            let mut t = t0;
                            while t <= t1 + 1e-9 {
                                let tip = a + (b - a) * t.min(t1);
                                carved += self.carve_torus(tip, axis, tool_radius, torus, flute_len);
                                if t >= t1 {
                                    break;
                                }
                                t = (t + step / seg).min(t1);
                            }
                        }
                    }
                    RemovalProfile::Cone { .. } | RemovalProfile::Centre { .. } => {
                        if let (Some(cone), true) = (profile.cone_shape(), flute_len > 0.0) {
                            let mut t = t0;
                            while t <= t1 + 1e-9 {
                                let tip = a + (b - a) * t.min(t1);
                                carved += self.carve_cone(tip, axis, tool_radius, cone, flute_len);
                                if t >= t1 {
                                    break;
                                }
                                t = (t + step / seg).min(t1);
                            }
                        }
                    }
                }
                self.dexel_defer = false;
                if sweep {
                    self.dexel_sweep_segment(tip_a, tip_b, tool_radius, profile, flute_len);
                }
                if !vertical && flute_len > 0.0 {
                    for body in &turned {
                        self.dexel_sweep_turned(tip_a, tip_b, axis, tool_radius, body, flute_len);
                    }
                }
            } else {
                sim_add(&SIM_RAPID_SKIP, 1);
            }
            walked += seg;
            if walked >= cut_len {
                break;
            }
        }
        if sim_prof_on() {
            let ms = t_carve.elapsed().as_secs_f64() * 1000.0;
            SIM_CARVE_GEOM_MS_BITS.store(ms.to_bits(), Ordering::Relaxed);
        }
        carved
    }

    /// M44: display rays minus the volume a vertical-axis tool sweeps from tip
    /// `a` to tip `b` (exact; same classification radius as the stamps).
    fn dexel_sweep_segment(
        &mut self,
        a: DVec3,
        b: DVec3,
        radius: f64,
        profile: RemovalProfile,
        flute_len: f64,
    ) {
        let er = self.effective_radius(radius);
        let er2 = er * er;
        let pad = DVec3::splat(er);
        let (min, max) = (a.min(b) - pad, a.max(b) + pad);
        let rows = |y: f64| crate::cam::rest_dexel::stadium_row_x(y, a, b, er);
        // Both bodies start at the lower tip.
        let z_floor = a.z.min(b.z);
        match profile {
            RemovalProfile::FlatEnd => self.dexel_carve_rows(min, max, z_floor, rows, |x, y| {
                [crate::cam::rest_dexel::flat_sweep_interval(x, y, a, b, er2, flute_len), None]
            }),
            RemovalProfile::BallNose => self.dexel_carve_rows(min, max, z_floor, rows, |x, y| {
                [
                    crate::cam::rest_dexel::ball_sweep_interval(
                        x, y, a, b, radius, er2, flute_len,
                    ),
                    None,
                ]
            }),
            RemovalProfile::Cone { .. } | RemovalProfile::Centre { .. } | RemovalProfile::Torus { .. } | RemovalProfile::Unsupported => {}
        }
    }

    /// Display rays minus the volume a V-bit or bull nose (`body`) sweeps
    /// from tip `ta` to `tb` at a slant to them (turned setup, 4-axis
    /// simultaneous). Display only: the cells are cut by
    /// [`Self::carve_cone`] / [`Self::carve_torus`]. The body is taken every
    /// half ray width, finer than their steps: a fine V-groove would else show
    /// as a row of pits.
    fn dexel_sweep_turned(
        &mut self,
        ta: DVec3,
        tb: DVec3,
        axis: DVec3,
        radius: f64,
        body: &crate::cam::rest_dexel::TurnedBody,
        flute_len: f64,
    ) {
        const PLACES: usize = 6;
        let er = self.effective_radius(radius);
        let (dx, dy) = self.dexel_cell_size();
        let step = 0.5 * dx.min(dy);
        let len = (tb - ta).length();
        let pieces = ((len / (step * PLACES as f64)).ceil() as usize).max(1);
        let places = ((len / pieces as f64 / step).ceil() as usize).max(1);
        // The disc's extent per world axis, as for the swept cylinder.
        let across = (DVec3::ONE - axis * axis).max(DVec3::ZERO);
        let ext = dvec3(across.x.sqrt(), across.y.sqrt(), across.z.sqrt()) * er + DVec3::splat(1e-9);
        for k in 0..pieces {
            let pa = ta + (tb - ta) * (k as f64 / pieces as f64);
            let pb = ta + (tb - ta) * ((k + 1) as f64 / pieces as f64);
            let (top_a, top_b) = (pa + axis * flute_len, pb + axis * flute_len);
            let min = pa.min(pb).min(top_a).min(top_b) - ext;
            let max = pa.max(pb).max(top_a).max(top_b) + ext;
            let floor = |x: f64, y: f64| end_face_floor(x, y, pa, pb, axis, min.z);
            let s = pb - pa;
            self.dexel_carve_rows_floor(min, max, floor, |y| footprint_row_x(y, &[pa, pb, top_a, top_b], er), |x, y| {
                [body.swept_interval(x, y, pa, s, axis, places), None]
            });
        }
    }

    /// Bull nose body: flat to `R − r`, the corner (radius `torus.radius_at(h)`),
    /// then cylinder, `0 ≤ h ≤ flute_len` along `axis`. Cells by centre;
    /// display rays exactly for a vertical axis (as [`Self::carve_cone`]).
    pub fn carve_torus(
        &mut self,
        tip: DVec3,
        axis: DVec3,
        radius: f64,
        torus: crate::cam::heightfield::TorusShape,
        flute_len: f64,
    ) -> usize {
        crate::cam::cancel::check();
        let axis = axis.normalize_or_zero();
        if axis.length_squared() < 1e-12 || radius <= 0.0 || flute_len <= 0.0 {
            return 0;
        }
        let pad_r = self.effective_radius(radius) - radius;
        let far = tip + axis * flute_len;
        let cs = self.cell_size();
        let pad = radius + pad_r + cs.x.max(cs.y).max(cs.z);
        let min = tip.min(far) - DVec3::splat(pad);
        let max = tip.max(far) + DVec3::splat(pad);
        let Some((ix0, iy0, iz0, ix1, iy1, iz1)) = self.cell_range_for_aabb(min, max) else {
            return 0;
        };
        let bmin = self.bounds.min;
        let nx = self.nx;
        let ny = self.ny;
        let mut n = 0usize;
        for iz in iz0..=iz1 {
            for iy in iy0..=iy1 {
                for ix in ix0..=ix1 {
                    let i = Self::index(nx, ny, ix, iy, iz);
                    if !self.occupied[i] {
                        continue;
                    }
                    let p = cell_center_at(bmin, cs, ix, iy, iz);
                    if point_in_torus(p, tip, axis, radius, pad_r, torus, flute_len) {
                        Arc::make_mut(&mut self.occupied)[i] = false;
                        n += 1;
                    }
                }
            }
        }
        if (axis - DVec3::Z).length_squared() < 1e-18 {
            let (r_out, z_top) = (radius + pad_r, tip.z + flute_len);
            self.dexel_carve(min, max, |x, y| {
                let d = (x - tip.x).hypot(y - tip.y);
                if d > r_out {
                    return [None, None];
                }
                [Some((tip.z + torus.height_at((d - pad_r).max(0.0), radius), z_top)), None]
            });
        }
        self.note_cells_cleared(n);
        n
    }

    /// Chamfer mill body: cone from the tip (radius `cone.radius_at(h)`) up to
    /// `radius`, then cylinder, `0 ≤ h ≤ flute_len` along `axis`. Cells by
    /// centre; display rays exactly for a vertical axis (at a slant
    /// [`Self::dexel_sweep_turned`] cuts them, once per segment).
    pub fn carve_cone(
        &mut self,
        tip: DVec3,
        axis: DVec3,
        radius: f64,
        cone: crate::cam::heightfield::ConeShape,
        flute_len: f64,
    ) -> usize {
        crate::cam::cancel::check();
        let axis = axis.normalize_or_zero();
        if axis.length_squared() < 1e-12 || radius <= 0.0 || flute_len <= 0.0 {
            return 0;
        }
        let pad_r = self.effective_radius(radius) - radius;
        let far = tip + axis * flute_len;
        let cs = self.cell_size();
        let pad = radius + pad_r + cs.x.max(cs.y).max(cs.z);
        let min = tip.min(far) - DVec3::splat(pad);
        let max = tip.max(far) + DVec3::splat(pad);
        let Some((ix0, iy0, iz0, ix1, iy1, iz1)) = self.cell_range_for_aabb(min, max) else {
            return 0;
        };
        let bmin = self.bounds.min;
        let nx = self.nx;
        let ny = self.ny;
        let mut n = 0usize;
        for iz in iz0..=iz1 {
            for iy in iy0..=iy1 {
                for ix in ix0..=ix1 {
                    let i = Self::index(nx, ny, ix, iy, iz);
                    if !self.occupied[i] {
                        continue;
                    }
                    let p = cell_center_at(bmin, cs, ix, iy, iz);
                    if point_in_cone(p, tip, axis, radius, pad_r, cone, flute_len) {
                        Arc::make_mut(&mut self.occupied)[i] = false;
                        n += 1;
                    }
                }
            }
        }
        if (axis - DVec3::Z).length_squared() < 1e-18 {
            let (r_out, z_top) = (radius + pad_r, tip.z + flute_len);
            self.dexel_carve(min, max, |x, y| {
                let d = (x - tip.x).hypot(y - tip.y);
                if d > r_out {
                    return [None, None];
                }
                [Some((tip.z + cone.height_at((d - pad_r).max(0.0)), z_top)), None]
            });
        }
        self.note_cells_cleared(n);
        n
    }

    /// Approximate SDF: negative inside remaining material.
    pub fn signed_distance(&self, p: DVec3) -> f64 {
        let c = self.cell_size();
        let diag = (c.x * c.x + c.y * c.y + c.z * c.z).sqrt() * 0.5;
        if self.contains_world(p) {
            return -diag;
        }
        let Some((cx, cy, cz)) = self.world_to_cell(p).or_else(|| {
            let q = dvec3(
                p.x.clamp(self.bounds.min.x, self.bounds.max.x),
                p.y.clamp(self.bounds.min.y, self.bounds.max.y),
                p.z.clamp(self.bounds.min.z, self.bounds.max.z),
            );
            self.world_to_cell(q)
        }) else {
            return (p - self.bounds.center()).length();
        };
        let mut best = f64::INFINITY;
        let r = 3isize;
        for dz in -r..=r {
            for dy in -r..=r {
                for dx in -r..=r {
                    let ix = cx as isize + dx;
                    let iy = cy as isize + dy;
                    let iz = cz as isize + dz;
                    if ix < 0
                        || iy < 0
                        || iz < 0
                        || ix >= self.nx as isize
                        || iy >= self.ny as isize
                        || iz >= self.nz as isize
                    {
                        continue;
                    }
                    if !self.is_occupied(ix as usize, iy as usize, iz as usize) {
                        continue;
                    }
                    let d = (self.cell_center(ix as usize, iy as usize, iz as usize) - p).length();
                    best = best.min(d);
                }
            }
        }
        if best.is_finite() { best } else { diag * 4.0 }
    }

    #[cfg(test)]
    /// Max distance of a misclassified cell center to an analytic solid
    /// (`inside_fn(p) == true` ⇒ should be empty after carve).
    pub fn max_surface_deviation_mm(&self, inside_tool: impl Fn(DVec3) -> bool) -> f64 {
        let mut worst = 0.0_f64;
        for iz in 0..self.nz {
            for iy in 0..self.ny {
                for ix in 0..self.nx {
                    let p = self.cell_center(ix, iy, iz);
                    let should_empty = inside_tool(p);
                    let is_empty = !self.is_occupied(ix, iy, iz);
                    if should_empty != is_empty {
                        // Approximate surface error by distance to tool surface via
                        // half-cell for discrete mismatch (conservative report).
                        worst = worst.max(0.5 * self.cell_diag());
                    }
                }
            }
        }
        worst
    }

    /// Greedy face extraction: quads on occupied/empty boundaries (true side walls).
    /// Display mesh of the remaining material (M42: from the Z-dexels).
    ///
    /// Per column: a top quad at each interval's exact upper height, a bottom
    /// quad at its lower height, and side quads for the Z ranges where the
    /// neighbouring column has no material. XY stays on the cell grid; Z is
    /// continuous. Superset of the authority cells (fail-safe invariant).
    pub fn to_render_mesh(&self, mesh_id: MeshId) -> RenderMeshData {
        crate::cam::rest_dexel_mesh::build(self, mesh_id)
    }

    /// Voxel boundary mesh of `occupied[]` (cell faces only) — the pre-M42
    /// display, kept for occupancy diagnostics.
    #[cfg(test)]
    pub fn to_voxel_render_mesh(&self, mesh_id: MeshId) -> RenderMeshData {
        let mut vertices: Vec<DVec3> = Vec::new();
        let mut normals: Vec<DVec3> = Vec::new();
        let mut indices: Vec<u32> = Vec::new();
        let c = self.cell_size();

        let push_quad = |verts: &mut Vec<DVec3>,
                         norms: &mut Vec<DVec3>,
                         inds: &mut Vec<u32>,
                         corners: [DVec3; 4],
                         n: DVec3| {
            let base = verts.len() as u32;
            for p in corners {
                verts.push(p);
                norms.push(n);
            }
            inds.extend_from_slice(&[base, base + 1, base + 2, base, base + 2, base + 3]);
        };

        let faces: [(isize, isize, isize, DVec3); 6] = [
            (1, 0, 0, dvec3(1.0, 0.0, 0.0)),
            (-1, 0, 0, dvec3(-1.0, 0.0, 0.0)),
            (0, 1, 0, dvec3(0.0, 1.0, 0.0)),
            (0, -1, 0, dvec3(0.0, -1.0, 0.0)),
            (0, 0, 1, dvec3(0.0, 0.0, 1.0)),
            (0, 0, -1, dvec3(0.0, 0.0, -1.0)),
        ];

        for iz in 0..self.nz {
            for iy in 0..self.ny {
                for ix in 0..self.nx {
                    if !self.is_occupied(ix, iy, iz) {
                        continue;
                    }
                    let min = dvec3(
                        self.bounds.min.x + ix as f64 * c.x,
                        self.bounds.min.y + iy as f64 * c.y,
                        self.bounds.min.z + iz as f64 * c.z,
                    );
                    let max = min + c;
                    for &(dx, dy, dz, n) in &faces {
                        let jx = ix as isize + dx;
                        let jy = iy as isize + dy;
                        let jz = iz as isize + dz;
                        let neighbor_empty = jx < 0
                            || jy < 0
                            || jz < 0
                            || jx >= self.nx as isize
                            || jy >= self.ny as isize
                            || jz >= self.nz as isize
                            || !self.is_occupied(jx as usize, jy as usize, jz as usize);
                        if !neighbor_empty {
                            continue;
                        }
                        let corners = match (dx, dy, dz) {
                            (1, 0, 0) => [
                                dvec3(max.x, min.y, min.z),
                                dvec3(max.x, max.y, min.z),
                                dvec3(max.x, max.y, max.z),
                                dvec3(max.x, min.y, max.z),
                            ],
                            (-1, 0, 0) => [
                                dvec3(min.x, min.y, max.z),
                                dvec3(min.x, max.y, max.z),
                                dvec3(min.x, max.y, min.z),
                                dvec3(min.x, min.y, min.z),
                            ],
                            (0, 1, 0) => [
                                dvec3(min.x, max.y, min.z),
                                dvec3(max.x, max.y, min.z),
                                dvec3(max.x, max.y, max.z),
                                dvec3(min.x, max.y, max.z),
                            ],
                            (0, -1, 0) => [
                                dvec3(max.x, min.y, min.z),
                                dvec3(min.x, min.y, min.z),
                                dvec3(min.x, min.y, max.z),
                                dvec3(max.x, min.y, max.z),
                            ],
                            (0, 0, 1) => [
                                dvec3(min.x, min.y, max.z),
                                dvec3(max.x, min.y, max.z),
                                dvec3(max.x, max.y, max.z),
                                dvec3(min.x, max.y, max.z),
                            ],
                            _ => [
                                dvec3(min.x, max.y, min.z),
                                dvec3(max.x, max.y, min.z),
                                dvec3(max.x, min.y, min.z),
                                dvec3(min.x, min.y, min.z),
                            ],
                        };
                        push_quad(&mut vertices, &mut normals, &mut indices, corners, n);
                    }
                }
            }
        }

        RenderMeshData {
            id: mesh_id,
            cad_body_id: BodyId(0),
            cad_face_id: None,
            vertices,
            normals,
            indices,
        }
    }

    /// Topology / quality stats for the greedy boundary mesh (Phase 10.2).
    #[cfg(test)]
    pub fn mesh_topology_stats(&self, mesh: &RenderMeshData) -> MeshTopologyStats {
        let n_verts = mesh.vertices.len();
        let n_tris = mesh.indices.len() / 3;
        let mut degenerate = 0usize;
        let mut edge_use: std::collections::HashMap<(u32, u32), u32> =
            std::collections::HashMap::new();
        let canon = |a: u32, b: u32| if a < b { (a, b) } else { (b, a) };
        for tri in mesh.indices.chunks_exact(3) {
            let (i0, i1, i2) = (tri[0], tri[1], tri[2]);
            let ok = (i0 as usize) < n_verts && (i1 as usize) < n_verts && (i2 as usize) < n_verts;
            if !ok {
                degenerate += 1;
                continue;
            }
            let a = mesh.vertices[i0 as usize];
            let b = mesh.vertices[i1 as usize];
            let c = mesh.vertices[i2 as usize];
            let area2 = (b - a).cross(c - a).length_squared();
            if area2 < 1e-18 {
                degenerate += 1;
            }
            for (u, v) in [(i0, i1), (i1, i2), (i2, i0)] {
                *edge_use.entry(canon(u, v)).or_insert(0) += 1;
            }
        }
        let mut boundary = 0usize;
        let mut non_manifold = 0usize;
        for &cnt in edge_use.values() {
            if cnt == 1 {
                boundary += 1;
            } else if cnt > 2 {
                non_manifold += 1;
            }
        }
        // Boundary faces of the occupancy solid: each empty/occupied interface → 1 quad = 2 tris.
        let mut boundary_faces = 0usize;
        for iz in 0..self.nz {
            for iy in 0..self.ny {
                for ix in 0..self.nx {
                    if !self.is_occupied(ix, iy, iz) {
                        continue;
                    }
                    for (dx, dy, dz) in [
                        (1isize, 0, 0),
                        (-1, 0, 0),
                        (0, 1, 0),
                        (0, -1, 0),
                        (0, 0, 1),
                        (0, 0, -1),
                    ] {
                        let jx = ix as isize + dx;
                        let jy = iy as isize + dy;
                        let jz = iz as isize + dz;
                        let empty = jx < 0
                            || jy < 0
                            || jz < 0
                            || jx >= self.nx as isize
                            || jy >= self.ny as isize
                            || jz >= self.nz as isize
                            || !self.is_occupied(jx as usize, jy as usize, jz as usize);
                        if empty {
                            boundary_faces += 1;
                        }
                    }
                }
            }
        }
        MeshTopologyStats {
            vertices: n_verts,
            triangles: n_tris,
            boundary_quads: boundary_faces,
            degenerate_tris: degenerate,
            boundary_edges: boundary,
            non_manifold_edges: non_manifold,
            indices_valid: mesh.indices.iter().all(|&i| (i as usize) < n_verts)
                && mesh.indices.len() % 3 == 0,
        }
    }

    #[cfg(test)]
    /// Mean / max distance from empty cell centers that should be inside the analytic
    /// solid (and vice versa) — measured surface mismatch for CenterInside.
    pub fn surface_deviation_vs_predicate(
        &self,
        inside_tool: impl Fn(DVec3) -> bool,
    ) -> (f64, f64, usize) {
        let mut sum = 0.0_f64;
        let mut max_d = 0.0_f64;
        let mut n = 0usize;
        let half = 0.5 * self.cell_diag();
        for iz in 0..self.nz {
            for iy in 0..self.ny {
                for ix in 0..self.nx {
                    let p = self.cell_center(ix, iy, iz);
                    let should_empty = inside_tool(p);
                    let is_empty = !self.is_occupied(ix, iy, iz);
                    if should_empty != is_empty {
                        // Discrete mismatch: attribute half-diag as surface error bound.
                        sum += half;
                        max_d = max_d.max(half);
                        n += 1;
                    }
                }
            }
        }
        let mean = if n == 0 { 0.0 } else { sum / n as f64 };
        (max_d, mean, n)
    }
}

/// Greedy occupancy boundary mesh statistics (Phase 10.2).
#[derive(Debug, Clone, Copy)]
#[cfg(test)]
pub struct MeshTopologyStats {
    pub vertices: usize,
    pub triangles: usize,
    pub boundary_quads: usize,
    pub degenerate_tris: usize,
    pub boundary_edges: usize,
    pub non_manifold_edges: usize,
    pub indices_valid: bool,
}

/// Up to here nothing is left to cut on the ray at (`x`, `y`) by a body that
/// moves from tip `a` to tip `b`. Every point of the body lies above the plane
/// of its end face (⊥ `axis` through the tip); over the motion the lower of
/// the two planes bounds it from below. A floor milled square to the axis ends
/// on that plane, give or take the rounding: the 1e-9 mm take it in, else every
/// further pass over a finished floor cuts all its rays again. `min_z` (the
/// box) for an axis that lies too flat.
#[inline]
fn end_face_floor(x: f64, y: f64, a: DVec3, b: DVec3, axis: DVec3, min_z: f64) -> f64 {
    if axis.z < 0.05 {
        return min_z;
    }
    let plane = |t: DVec3| t.z - ((x - t.x) * axis.x + (y - t.y) * axis.y) / axis.z;
    plane(a).min(plane(b)).max(min_z) + 1e-9
}

/// Flat-ended finite cylinder: axial slab `[0,L]` × disk radius (no hemispherical caps).
/// x-range on the row `y` of the xy hull of `pts` grown by `r` (a
/// conservative footprint of a body around them): the hull's points within
/// `r` of the row, widened by `r`. `None` when the row misses it.
fn footprint_row_x(y: f64, pts: &[DVec3], r: f64) -> Option<(f64, f64)> {
    let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
    // Every hull edge (all pairs of the few points) clipped to the band.
    for i in 0..pts.len() {
        for j in i..pts.len() {
            let (a, b) = (pts[i], pts[j]);
            let (ya, yb) = (a.y, b.y);
            let (t0, t1) = if (yb - ya).abs() < 1e-12 {
                if (ya - y).abs() > r {
                    continue;
                }
                (0.0, 1.0)
            } else {
                let (u0, u1) = ((y - r - ya) / (yb - ya), (y + r - ya) / (yb - ya));
                let (u0, u1) = (u0.min(u1).max(0.0), u0.max(u1).min(1.0));
                if u0 > u1 {
                    continue;
                }
                (u0, u1)
            };
            for t in [t0, t1] {
                let x = a.x + (b.x - a.x) * t;
                lo = lo.min(x);
                hi = hi.max(x);
            }
        }
    }
    (lo <= hi).then_some((lo - r, hi + r))
}

/// `q` (relative to the tip's start) lies in the cylinder (radius² `r2`,
/// height 0…`len` along the unit `axis` from the tip) for some t ∈ [0, 1] of
/// the tip's motion `s` (`sa` = s·axis, `v` = s's part across the axis,
/// `vv` = |v|²): the t where the radial distance fits (a quadratic) meets
/// the t where the height fits (linear).
#[inline]
fn point_in_cylinder_sweep(q: DVec3, axis: DVec3, sa: f64, v: DVec3, vv: f64, r2: f64, len: f64) -> bool {
    let qa = q.dot(axis);
    let u = q - axis * qa;
    let (mut lo, mut hi) = (0.0_f64, 1.0_f64);
    // Height: 0 ≤ qa − t·sa ≤ len.
    if sa.abs() < 1e-12 {
        if qa < 0.0 || qa > len {
            return false;
        }
    } else {
        let (t1, t2) = ((qa - len) / sa, qa / sa);
        lo = lo.max(t1.min(t2));
        hi = hi.min(t1.max(t2));
        if lo > hi {
            return false;
        }
    }
    // Radial: |u − t·v|² ≤ r2.
    let uu = u.length_squared();
    if vv < 1e-18 {
        return uu <= r2;
    }
    let uv = u.dot(v);
    let disc = uv * uv - vv * (uu - r2);
    if disc < 0.0 {
        return false;
    }
    let sq = disc.sqrt();
    let (t1, t2) = ((uv - sq) / vv, (uv + sq) / vv);
    lo.max(t1) <= hi.min(t2)
}

fn point_in_finite_cylinder(p: DVec3, a: DVec3, b: DVec3, radius_sq: f64) -> bool {
    let ab = b - a;
    let len2 = ab.length_squared();
    if len2 < 1e-24 {
        return (p - a).length_squared() <= radius_sq;
    }
    let t = (p - a).dot(ab) / len2;
    if t < 0.0 || t > 1.0 {
        return false;
    }
    let proj = a + ab * t;
    (p - proj).length_squared() <= radius_sq
}

/// BallNose solid: southern hemisphere ∪ flute cylinder along +axis from equator.
///
/// `radius` = geometric R (centre = tip+R·axis). `radius_hit_sq` = classification radius².
/// Inside the chamfer mill body (cone up to `radius`, cylinder above; height
/// 0 … `flute_len` above the tip along `axis`); `pad` widens the radius
/// (conservative cell classification).
pub fn point_in_cone(
    p: DVec3,
    tip: DVec3,
    axis: DVec3,
    radius: f64,
    pad: f64,
    cone: crate::cam::heightfield::ConeShape,
    flute_len: f64,
) -> bool {
    let d = p - tip;
    let h = d.dot(axis);
    if h < -1e-12 || h > flute_len + 1e-12 {
        return false;
    }
    let r = cone.radius_at(h, radius) + pad;
    (d - axis * h).length_squared() <= r * r
}

/// `p` inside the bull nose body (radius `torus.radius_at(h)` + `pad`).
pub fn point_in_torus(
    p: DVec3,
    tip: DVec3,
    axis: DVec3,
    radius: f64,
    pad: f64,
    torus: crate::cam::heightfield::TorusShape,
    flute_len: f64,
) -> bool {
    let d = p - tip;
    let h = d.dot(axis);
    if h < -1e-12 || h > flute_len + 1e-12 {
        return false;
    }
    let r = torus.radius_at(h, radius) + pad;
    (d - axis * h).length_squared() <= r * r
}

pub fn point_in_ball_nose(
    p: DVec3,
    tip: DVec3,
    axis: DVec3,
    radius: f64,
    radius_hit_sq: f64,
    flute_len: f64,
) -> bool {
    let axis = axis.normalize_or_zero();
    if axis.length_squared() < 1e-12 || radius <= 0.0 {
        return false;
    }
    let centre = tip + axis * radius;
    let d = p - centre;
    // Southern hemisphere (includes equator): toward tip = −axis from centre.
    if d.length_squared() <= radius_hit_sq && d.dot(axis) <= 1e-12 {
        return true;
    }
    let h = (flute_len - radius).max(0.0);
    if h <= 0.0 {
        return false;
    }
    let far = centre + axis * h;
    point_in_finite_cylinder(p, centre, far, radius_hit_sq)
}

#[cfg(test)]
impl SpatialVolume for RestVolume3D {
    fn contains(&self, point: DVec3) -> bool {
        self.contains_world(point)
    }
}

impl SignedDistanceField for RestVolume3D {
    fn sample(&self, point: DVec3) -> f64 {
        self.signed_distance(point)
    }
}

impl RestVolume3D {
    /// Approximate heap bytes for the occupancy bit-vector (+ struct overhead ignored).
    pub fn approx_memory_bytes(&self) -> usize {
        self.occupied.len() + std::mem::size_of::<Self>()
    }

    #[cfg(test)]
    /// Symmetric occupancy difference vs `other` (same grid required).
    /// Returns `(only_self_empty, only_other_empty, xor_cells)`.
    pub fn occupancy_symmetric_diff(&self, other: &Self) -> Option<(usize, usize, usize)> {
        if self.nx != other.nx || self.ny != other.ny || self.nz != other.nz {
            return None;
        }
        if self.occupied.len() != other.occupied.len() {
            return None;
        }
        let mut only_a = 0usize; // empty here, occupied other
        let mut only_b = 0usize; // occupied here, empty other
        for (a, b) in self.occupied.iter().zip(other.occupied.iter()) {
            if !*a && *b {
                only_a += 1;
            } else if *a && !*b {
                only_b += 1;
            }
        }
        Some((only_a, only_b, only_a + only_b))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cam::heightfield::RemovalProfile;
    use crate::cam::toolpath::{MotionType, Toolpath, ToolpathPoint};
    use crate::scene::object_id::ToolpathId;

    fn box_stock() -> StockBox {
        StockBox::from_aabb(
            Aabb {
                min: dvec3(0.0, 0.0, 0.0),
                max: dvec3(40.0, 40.0, 20.0),
            },
            0.0,
        )
    }

    /// 2026-12-11: the coarse copy for live playback keeps the fine rays at
    /// the same centres (every third of 9 per cell), so its tops agree.
    #[test]
    fn coarse_display_rays_are_the_fine_ones_at_their_centres() {
        let mut v = RestVolume3D::from_stock_ex(&box_stock(), 2.0, 48);
        assert_eq!(v.dexel_k, DEXEL_RAYS_PER_CELL);
        v.carve_flat_cylinder(dvec3(13.3, 21.7, 12.0), DVec3::Z, 6.2, 20.0);
        let c = v.with_display_rays(DEXEL_RAYS_PER_CELL_COARSE);
        assert_eq!(c.dexel_dims(), (v.nx * 3, v.ny * 3));
        let (dx, dy) = c.dexel_cell_size();
        let (fnx, fny) = c.dexel_dims();
        for fy in 0..fny {
            for fx in 0..fnx {
                let (x, y) = (v.bounds.min.x + (fx as f64 + 0.5) * dx, v.bounds.min.y + (fy as f64 + 0.5) * dy);
                assert_eq!(c.dexel_top_at(x, y), v.dexel_top_at(x, y), "ray ({fx}, {fy})");
            }
        }
        // Any coarser count (nearest rays); not coarser: unchanged.
        assert_eq!(v.with_display_rays(5).dexel_dims(), (v.nx * 5, v.ny * 5));
        assert_eq!(v.with_display_rays(9).dexel_dims(), v.dexel_dims());
    }

    /// The swept tilted cylinder clears the cells the same cylinder stamped
    /// every 0.01 mm clears (the stamps a hair short of the true sweep), on
    /// motions across, along and against a 20° tilted axis.
    #[test]
    fn tilted_cylinder_sweep_matches_dense_stamps() {
        let stock = box_stock();
        let axis = dvec3(20f64.to_radians().sin(), 0.0, 20f64.to_radians().cos());
        let moves = [
            (dvec3(8.0, 10.0, 12.0), dvec3(32.0, 14.0, 12.0)),
            (dvec3(20.0, 6.0, 15.0), dvec3(20.0, 34.0, 9.0)),
            (dvec3(10.0, 20.0, 8.0), dvec3(10.0 + 6.0 * axis.x, 20.0, 8.0 + 6.0 * axis.z)),
            (dvec3(30.0, 30.0, 10.0), dvec3(12.0, 18.0, 16.0)),
        ];
        for (a, b) in moves {
            let mut swept = RestVolume3D::from_stock(&stock, 0.5);
            let mut dense = swept.clone();
            let n_s = swept.carve_flat_cylinder_sweep(a, b, axis, 4.0, 15.0);
            let steps = ((b - a).length() / 0.01).ceil() as usize;
            for k in 0..=steps {
                dense.carve_flat_cylinder(a + (b - a) * (k as f64 / steps as f64), axis, 4.0, 15.0);
            }
            let (mut only_dense, mut only_swept) = (0, 0);
            for (s, d) in swept.occupied.iter().zip(dense.occupied.iter()) {
                match (*s, *d) {
                    (true, false) => only_dense += 1,
                    (false, true) => only_swept += 1,
                    _ => {}
                }
            }
            assert!(n_s > 1000, "{a:?}→{b:?}: {n_s} cells");
            assert_eq!(only_dense, 0, "{a:?}→{b:?}: sweep left cells the stamps cleared");
            assert!(only_swept <= n_s / 1000 + 2, "{a:?}→{b:?}: {only_swept} extra cells of {n_s}");
        }
    }

    /// Rays skipped on a finished floor, and rays cut once per motion, are the
    /// rays of the plain way: every ray, every 3 mm of the motion, no floor.
    /// Two passes over a tilted floor, a climb and a plunge along the axis.
    #[test]
    fn tilted_sweep_skips_only_rays_with_nothing_to_cut() {
        let stock = box_stock();
        for deg in [5.0f64, 20.0, 60.0, 88.0] {
            let axis = dvec3(0.3 * deg.to_radians().sin(), deg.to_radians().sin(), deg.to_radians().cos()).normalize();
            let u = axis.cross(DVec3::X).normalize();
            let w = axis.cross(u);
            let o = dvec3(20.0, 20.0, 12.0);
            let at = |i: f64, j: f64, h: f64| o + u * i + w * j + axis * h;
            let mut tips = vec![at(-12.0, -12.0, 20.0)];
            for h in [2.0, 0.0, 0.0] {
                for k in 0..7 {
                    let (i, j) = (if k % 2 == 0 { -12.0 } else { 12.0 }, -12.0 + 4.0 * k as f64);
                    tips.extend([at(i, j, h), at(-i, j, h)]);
                }
            }
            tips.extend([at(0.0, 0.0, 6.0), at(9.0, 3.0, -4.0)]);
            let (r, flute) = (4.0, 15.0);
            let mut fast = RestVolume3D::from_stock(&stock, 1.0);
            let mut plain = fast.clone();
            for t in tips.windows(2) {
                fast.carve_flat_cylinder_sweep(t[0], t[1], axis, r, flute);
                // The cells alone, then every ray.
                plain.dexel_defer = true;
                plain.carve_flat_cylinder_sweep(t[0], t[1], axis, r, flute);
                plain.dexel_defer = false;
                let n = ((t[1] - t[0]).length() / 3.0).ceil().max(1.0) as usize;
                let er = plain.effective_radius(r);
                for k in 0..n {
                    let p = |k: usize| t[0] + (t[1] - t[0]) * (k as f64 / n as f64);
                    let body = crate::cam::rest_dexel::SweptCylinder::new(p(k), p(k + 1) - p(k), axis, flute, er * er);
                    let all = (plain.bounds.min, plain.bounds.max);
                    plain.dexel_carve_rows_floor(all.0, all.1, |_, _| f64::NEG_INFINITY, |_| Some((all.0.x, all.1.x)), |x, y| {
                        [body.interval(x, y), None]
                    });
                }
            }
            assert!(fast.occupied == plain.occupied, "{deg}°: cells");
            let mut cut = 0usize;
            for (i, (a, b)) in fast.dexels.iter().zip(plain.dexels.iter()).enumerate() {
                let long = |c: &crate::cam::rest_dexel::Column| c.iter().filter(|iv| iv[1] - iv[0] > 1e-6).copied().collect::<Vec<_>>();
                let (a, b) = (long(a), long(b));
                assert_eq!(a.len(), b.len(), "{deg}° ray {i}: {a:?} / {b:?}");
                for (p, q) in a.iter().zip(&b) {
                    assert!((p[0] - q[0]).abs() < 1e-6 && (p[1] - q[1]).abs() < 1e-6, "{deg}° ray {i}: {p:?} / {q:?}");
                }
                cut += usize::from(a.iter().map(|iv| iv[1] - iv[0]).sum::<f64>() < 19.0);
            }
            assert!(cut > 500, "{deg}°: only {cut} rays cut");
        }
    }

    /// No body of a tilted cutter reaches below the floor its rays are
    /// skipped at, whichever way it moves.
    #[test]
    fn no_tilted_body_reaches_below_its_end_face() {
        use crate::cam::rest_dexel::{SweptCylinder, TurnedBody};
        let (r, flute) = (5.0, 20.0);
        let cone = crate::cam::heightfield::ConeShape { pilot: None, tip_r: 0.5, tan_half: 30f64.to_radians().tan() };
        let torus = crate::cam::heightfield::TorusShape { corner_r: 1.5 };
        let bodies = [TurnedBody::cone(r, 0.0, cone, flute), TurnedBody::torus(r, 0.3, torus, flute)];
        let mut seen = 0usize;
        for deg in [3.0f64, 20.0, 45.0, 86.0] {
            let axis = dvec3(0.4 * deg.to_radians().sin(), -deg.to_radians().sin(), deg.to_radians().cos()).normalize();
            for s in [dvec3(9.0, 2.0, 0.0), dvec3(0.0, 7.0, 3.0), axis * -6.0, axis.cross(DVec3::X) * 8.0] {
                let a = dvec3(1.0, 2.0, 10.0);
                let swept = SweptCylinder::new(a, s, axis, flute, r * r);
                for i in 0..3600 {
                    let (x, y) = ((i % 60) as f64 - 30.0, (i / 60) as f64 - 30.0);
                    let floor = end_face_floor(x, y, a, a + s, axis, -1e3);
                    let of = bodies.iter().map(|b| b.swept_interval(x, y, a, s, axis, 6)).chain([swept.interval(x, y)]);
                    for iv in of.flatten() {
                        assert!(iv.0 >= floor - 2e-9, "{deg}° {s:?} at {x}, {y}: {} below {floor}", iv.0);
                        seen += 1;
                    }
                }
            }
        }
        assert!(seen > 5000, "{seen}");
    }

    #[test]
    fn volume_matches_aabb_stock() {
        let stock = box_stock();
        let v = RestVolume3D::from_stock(&stock, 2.0);
        let expect = 40.0 * 40.0 * 20.0;
        let got = v.virgin_volume_mm3();
        assert!(
            (got - expect).abs() / expect < 0.08,
            "virgin volume {got} vs {expect}"
        );
        assert!(v.volume_balance_residual_mm3().abs() < 1e-9);
        assert!(v.cell_count_balance_ok());
    }

    #[test]
    fn flat_carve_removes_volume_and_side_wall() {
        let stock = box_stock();
        let mut v = RestVolume3D::from_stock(&stock, 1.5);
        let before = v.remaining_volume_mm3();
        let tp = Toolpath::new(
            ToolpathId(1),
            "pocket",
            vec![
                ToolpathPoint::xyz(dvec3(20.0, 20.0, 25.0), MotionType::Rapid),
                ToolpathPoint::xyz(dvec3(20.0, 20.0, 10.0), MotionType::Feed),
                ToolpathPoint::xyz(dvec3(28.0, 20.0, 10.0), MotionType::Feed),
            ],
        );
        let carved =
            v.apply_toolpath_append(&tp, 1.0, 4.0, DVec3::Z, RemovalProfile::FlatEnd, 12.0);
        assert!(carved > 0);
        assert!(v.remaining_volume_mm3() < before - 50.0);
        assert!(
            v.contains_world(dvec3(5.0, 5.0, 15.0)),
            "far corner must remain"
        );
        assert!(
            !v.contains_world(dvec3(20.0, 20.0, 10.0)),
            "tip path must clear material"
        );
        assert!(v.cell_count_balance_ok());
        let mesh = v.to_render_mesh(MeshId(1));
        assert!(!mesh.indices.is_empty(), "3D mesh must have faces");
    }

    #[test]
    fn rapid_does_not_carve() {
        let stock = box_stock();
        let mut v = RestVolume3D::from_stock(&stock, 2.0);
        let before = v.occupied_count();
        let tp = Toolpath::new(
            ToolpathId(2),
            "air",
            vec![
                ToolpathPoint::xyz(dvec3(20.0, 20.0, 30.0), MotionType::Rapid),
                ToolpathPoint::xyz(dvec3(20.0, 20.0, 5.0), MotionType::Rapid),
            ],
        );
        let n = v.apply_toolpath_append(&tp, 1.0, 5.0, DVec3::Z, RemovalProfile::FlatEnd, 10.0);
        assert_eq!(n, 0);
        assert_eq!(v.occupied_count(), before);
    }

    #[test]
    fn tilted_axis_carve_is_world_stable() {
        let stock = box_stock();
        let mut v = RestVolume3D::from_stock(&stock, 2.0);
        let axis = dvec3(0.0, 0.342, 0.940).normalize();
        let tip = dvec3(20.0, 20.0, 12.0);
        let n = v.carve_flat_cylinder(tip, axis, 3.0, 8.0);
        assert!(n > 0);
        let n2 = v.carve_flat_cylinder(tip, axis, 3.0, 8.0);
        assert_eq!(n2, 0);
        assert!(v.cell_count_balance_ok());
    }

    #[test]
    fn sweep_step_never_exceeds_half_cell() {
        let stock = box_stock();
        let v = RestVolume3D::from_stock(&stock, 1.25);
        let cell_min = v.cell_size().x.min(v.cell_size().y).min(v.cell_size().z);
        for r in [0.5_f64, 2.0, 5.0, 12.0] {
            let s = v.sweep_step_mm(r);
            assert!(
                s <= cell_min * 0.5 + 1e-12,
                "step {s} > half cell {} for R={r}",
                cell_min * 0.5
            );
        }
    }
}

#[cfg(test)]
mod cone_tests {
    use super::*;

    /// The chamfer mill body: cone from the tip up to the tool radius, then
    /// the cylinder, up to the flute length.
    #[test]
    fn point_in_torus_body() {
        // Ø10, r = 2: flat to 3, corner to 5 at h = 2.
        let t = crate::cam::heightfield::TorusShape { corner_r: 2.0 };
        let tip = DVec3::ZERO;
        let inside = |x: f64, z: f64| point_in_torus(DVec3::new(x, 0.0, z), tip, DVec3::Z, 5.0, 0.0, t, 20.0);
        assert!(inside(3.0, 0.0) && !inside(3.1, 0.0), "flat bottom to R − r");
        // On the corner at 45°: d = 3 + 2·sin45, h = 2 − 2·cos45.
        let (d, h) = (3.0 + 2.0 * 0.5_f64.sqrt(), 2.0 - 2.0 * 0.5_f64.sqrt());
        assert!(inside(d - 0.01, h) && !inside(d + 0.01, h));
        assert!(inside(5.0, 2.0) && inside(5.0, 10.0) && !inside(5.1, 10.0), "cylinder above the corner");
        assert!(!inside(0.0, 20.1) && !inside(0.0, -0.1));
        // Limits: r → 0 is the flat end, r = R the ball.
        assert_eq!(t.height_at(1.0, 5.0), 0.0);
        let ball = crate::cam::heightfield::TorusShape { corner_r: 5.0 };
        assert!((ball.height_at(3.0, 5.0) - (5.0 - 4.0)).abs() < 1e-12);
    }

    #[test]
    fn point_in_cone_body() {
        let cone = crate::cam::heightfield::ConeShape { pilot: None, tan_half: 1.0, tip_r: 0.1 };
        let tip = DVec3::new(0.0, 0.0, 0.0);
        let inside = |x: f64, z: f64| point_in_cone(DVec3::new(x, 0.0, z), tip, DVec3::Z, 3.0, 0.0, cone, 6.0);
        assert!(inside(0.1, 0.0));
        assert!(!inside(0.2, 0.0));
        assert!(inside(1.0, 1.0) && !inside(1.2, 1.0));
        assert!(inside(3.0, 5.0) && !inside(3.1, 5.0), "cylinder above the cone");
        assert!(!inside(0.0, 6.1) && !inside(0.0, -0.1));
    }
}

#[cfg(test)]
mod slanted_display_tests {
    use super::*;
    use crate::cam::toolpath::{MotionType, Toolpath, ToolpathPoint};

    /// 2026-12-21: a V-bit or bull nose at a slant to the display rays
    /// (V-carving round a bar, a turned setup) showed no removal at all.
    #[test]
    fn a_slanted_v_bit_and_bull_nose_show_their_removal() {
        // A bar about X: the same groove, seen from the rays at any angle.
        let stock = StockBox::from_aabb(Aabb { min: dvec3(0.0, -20.0, -20.0), max: dvec3(60.0, 20.0, 20.0) }, 0.0);
        let removed = |profile: RemovalProfile, deg: f64| {
            let mut v = RestVolume3D::from_stock_ex(&stock, 2.0, 128);
            let (before, a) = (v.dexel_volume_mm3(), deg.to_radians());
            let axis = dvec3(0.0, a.sin(), a.cos());
            let tip = axis * (20.0 / a.sin().abs().max(a.cos().abs()) - 1.5);
            let p = |x: f64| ToolpathPoint::xyz(tip + DVec3::X * x, MotionType::Feed);
            let path = Toolpath::new(crate::scene::object_id::ToolpathId(1), "groove", vec![p(10.0), p(50.0)]);
            v.apply_toolpath_append(&path, 1.0, 3.0, axis, profile, 12.0);
            assert_eq!(v.dexel_invariant_violations(), 0);
            before - v.dexel_volume_mm3()
        };
        let v_bit = RemovalProfile::Cone { half_angle_mdeg: 45_000, tip_radius_um: 50 };
        let bull = RemovalProfile::Torus { corner_radius_um: 500 };
        // The groove's section over 40 mm plus the tool's body at its ends,
        // 1.5 deep: V 0.1 wide at its floor, bull nose 6 wide with r 0.5.
        let pi = std::f64::consts::PI;
        let v_exact = 40.0 * 1.5 * 1.6 + pi * 0.5 * (1.55 * 1.55 + 1.55 * 0.05 + 0.05 * 0.05);
        let bull_exact = 40.0 * (6.0 * 1.5 - 2.0 * 0.25 * (1.0 - pi / 4.0)) + pi * 9.0 * 1.5 - 6.0 * pi * 0.25 * (1.0 - pi / 4.0);
        for (name, profile, exact) in [("V-bit", v_bit, v_exact), ("bull nose", bull, bull_exact)] {
            for deg in [0.36, 5.0, 90.0, 180.0, 270.0] {
                let r = removed(profile, deg);
                eprintln!("{name} {deg}°: {r:.1} of {exact:.1} mm³");
                // The rays stand 0.2 mm apart: a wall lies up to half that off.
                assert!((r / exact - 1.0).abs() < 0.04, "{name} at {deg}°: {r:.1} against {exact:.1} mm³");
            }
        }
    }
}

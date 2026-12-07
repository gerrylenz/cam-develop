//! Phase 12.1 — Restmaterial display classification from Occupancy only.
//!
//! Wireframe / mesh presentation must never invent material. Classification uses
//! [`RestVolume3D`] cell counts and volumes exclusively.

use crate::cam::rest_volume3d::RestVolume3D;

/// Fraction of virgin volume at/below which remaining stock is "near empty".
pub const NEAR_EMPTY_FRACTION: f64 = 0.05;

/// Display / status kind derived from Occupancy (not mesh volume).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum RestMaterialDisplayKind {
    /// Occupied cells remain and fraction > [`NEAR_EMPTY_FRACTION`].
    #[default]
    StockPresent,
    /// Occupied cells remain but fraction ≤ [`NEAR_EMPTY_FRACTION`].
    NearEmpty,
    /// No occupied cells (`occupied_count == 0`).
    Empty,
    /// RestVolume3D unavailable / cannot classify.
    Unsupported,
}

impl RestMaterialDisplayKind {
    pub fn label_de(self) -> &'static str {
        match self {
            Self::StockPresent => t!("rest.display.present"),
            Self::NearEmpty => t!("rest.display.near_empty"),
            Self::Empty => t!("rest.display.empty"),
            Self::Unsupported => t!("rest.display.unsupported"),
        }
    }
}

/// Classify from authoritative Occupancy.
pub fn classify_rest_volume(r3: Option<&RestVolume3D>) -> RestMaterialDisplayKind {
    let Some(v) = r3 else {
        return RestMaterialDisplayKind::Unsupported;
    };
    if v.occupied_count() == 0 {
        return RestMaterialDisplayKind::Empty;
    }
    let virgin = v.virgin_occupied_count().max(1) as f64;
    let frac = v.occupied_count() as f64 / virgin;
    if frac <= NEAR_EMPTY_FRACTION {
        RestMaterialDisplayKind::NearEmpty
    } else {
        RestMaterialDisplayKind::StockPresent
    }
}

/// Remaining volume fraction of virgin Occupancy volume (0…1).
pub fn remaining_fraction(r3: &RestVolume3D) -> f64 {
    let virgin = r3.virgin_volume_mm3();
    if virgin <= 1e-12 {
        return 0.0;
    }
    (r3.remaining_volume_mm3() / virgin).clamp(0.0, 1.0)
}

/// Timing breakdown for a full Seek / rest rebuild.
///
/// Phase 12.2: fields are filled from **one** rebuild pass (`direct_same_pass=true`).
/// Legacy aliases: `virgin_ms` ≡ `rest3d_virgin_ms`, `carve_ms` ≡ `rest3d_carve_ms`,
/// `heightfield_ms` ≡ `hf_reset_ms + hf_carve_ms`.
#[derive(Debug, Clone, Default)]
pub struct SeekRebuildProfile {
    /// RestVolume3D::from_stock (same-pass).
    pub rest3d_virgin_ms: f64,
    /// RestVolume3D toolpath carve (same-pass).
    pub rest3d_carve_ms: f64,
    /// HeightField grid create / reset (same-pass).
    pub hf_reset_ms: f64,
    /// HeightField toolpath carve (same-pass).
    pub hf_carve_ms: f64,
    /// OccupancyGrid rebuild from RestVolume3D (same-pass).
    pub occupancy_ms: f64,
    /// AdaptiveOctree **build** wall time (0 when skipped / cache hit).
    pub octree_ms: f64,
    /// Alias of [`Self::octree_ms`] (Phase 12.4 naming).
    pub octree_build_ms: f64,
    /// Time spent deciding cache hit/miss before any build.
    pub octree_cache_lookup_ms: f64,
    /// True when an existing octree matched the new occupancy content fingerprint.
    pub octree_cache_hit: bool,
    /// True when no matching octree existed (build may or may not follow).
    pub octree_cache_miss: bool,
    /// True when `AdaptiveOctree::from_*` ran in this pass.
    pub octree_built: bool,
    /// True when octree work was intentionally skipped (not demanded).
    pub octree_skipped: bool,
    pub octree_nodes: usize,
    pub octree_leaves: usize,
    /// Toolpath chain / dispatch bookkeeping outside timed carve bodies.
    pub dispatch_ms: f64,
    pub mesh_ms: f64,
    /// GPU upload wall time when measured in-process; else not measured (`None` → 0 + flag).
    pub gpu_upload_ms: f64,
    pub gpu_upload_measured: bool,
    pub scene_sync_ms: f64,
    pub scene_sync_measured: bool,
    pub ui_update_ms: f64,
    pub ui_update_measured: bool,
    /// Sum of exclusive instrumented sections (must ≈ total within slack).
    pub accounted_ms: f64,
    /// total − accounted (must be explained or near zero).
    pub unaccounted_ms: f64,
    pub total_ms: f64,
    /// True when timings come from a single instrumented rebuild.
    pub direct_same_pass: bool,
    /// Compat aliases (= rest3d_virgin / rest3d_carve / hf_reset+hf_carve).
    pub virgin_ms: f64,
    pub carve_ms: f64,
    pub heightfield_ms: f64,
    pub occupied: usize,
    pub virgin_occupied: usize,
    pub remaining_mm3: f64,
    pub removed_mm3: f64,
    pub mesh_verts: usize,
    pub mesh_indices: usize,
    pub display: RestMaterialDisplayKind,
    pub cell_capped: bool,
    pub actual_cell_mm: [f64; 3],
    pub grid: [usize; 3],
    pub wanted_cell_mm: f64,
}

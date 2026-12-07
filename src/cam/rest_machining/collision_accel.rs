//! Phase 13.11 / 13.12 — hierarchical collision acceleration, caches, profiling.
//!
//! Does **not** replace Occupancy authority or Preflight gating. Optimizations
//! only reorder/reuse geometrically equivalent work; Unknown never becomes Clear.
//! Phase 13.12: conservative swept-cylinder AABB broad-phase (never smaller than
//! the productive Mid-only solid); AABB hit ≠ collision.

use crate::cad::occt_cyl::{
    BrepDistStatus, BrepPointClass, BrepShapeCacheStats, brep_cache_clear, brep_cache_set_enabled,
    brep_cache_stats, classify_brep_point, dist_cylinder_brep,
};
use crate::cam::rest_machining::brep_collision::{BrepCollisionResult, BrepDistanceResult};
use crate::cam::rest_machining::obstacles::ObstacleKind;
use crate::geometry::bounding_box::Aabb;
use glam::DVec3;
use std::collections::HashMap;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Mutex, OnceLock};
use std::time::Instant;

/// When true: Phase-13.10 tip0/mid/tip1 + classify-first + no query cache + no
/// cutting-contact skip (shape cache still controlled separately).
static LEGACY_NARROW: AtomicBool = AtomicBool::new(false);
/// When true: do not skip ExactKnown cutting+allow_cutting_contact DistShapeShape
/// (used for A/B cost breakdown; production default is false = skip).
static FORCE_CUTTING_NARROW: AtomicBool = AtomicBool::new(false);
/// Phase 13.12 — when true (default), use AABB of the productive Mid-only
/// cylinder (R+H pad) for broad-phase exclusion. When false, keep the looser
/// Phase-13.11.2 endpoint±r AABB (reference / A-B comparison).
static TIGHT_SWEPT_BROAD: AtomicBool = AtomicBool::new(true);
/// Phase 13.15 — when true (default): check full Mid-only span first; subdivide
/// only to refine a hit (FP reduction). When false: legacy subdivide-then-check.
static SWEPT_LAZY_SUBDIVIDE: AtomicBool = AtomicBool::new(true);
/// Phase 13.19 — MachineStructure envelope: test tip0/tip1 axial endpoints only.
/// Exact for linear tip motion vs AABB (convex); dense lerp samples are redundant.
static ENVELOPE_ENDPOINT_CHECK: AtomicBool = AtomicBool::new(true);
/// Phase 13.19 — when true (default): prismatic AABB CAD uses analytic cylinder↔AABB
/// instead of DistShapeShape (geometrically identical for a box solid).
static PRISMATIC_ANALYTIC_NARROW: AtomicBool = AtomicBool::new(true);

#[cfg(test)]
pub fn set_legacy_narrow_phase(on: bool) {
    LEGACY_NARROW.store(on, Ordering::SeqCst);
}

pub fn legacy_narrow_phase() -> bool {
    LEGACY_NARROW.load(Ordering::SeqCst)
}

#[cfg(test)]
pub fn set_force_cutting_narrow(on: bool) {
    FORCE_CUTTING_NARROW.store(on, Ordering::SeqCst);
}

pub fn force_cutting_narrow() -> bool {
    FORCE_CUTTING_NARROW.load(Ordering::SeqCst)
}

#[cfg(test)]
pub fn set_tight_swept_broad_phase(on: bool) {
    TIGHT_SWEPT_BROAD.store(on, Ordering::SeqCst);
}

pub fn tight_swept_broad_phase() -> bool {
    TIGHT_SWEPT_BROAD.load(Ordering::SeqCst)
}

#[cfg(test)]
pub fn set_swept_lazy_subdivide(on: bool) {
    SWEPT_LAZY_SUBDIVIDE.store(on, Ordering::SeqCst);
}

pub fn swept_lazy_subdivide() -> bool {
    SWEPT_LAZY_SUBDIVIDE.load(Ordering::SeqCst)
}

#[cfg(test)]
pub fn set_envelope_endpoint_check(on: bool) {
    ENVELOPE_ENDPOINT_CHECK.store(on, Ordering::SeqCst);
}

pub fn envelope_endpoint_check() -> bool {
    ENVELOPE_ENDPOINT_CHECK.load(Ordering::SeqCst)
}

#[cfg(test)]
pub fn set_prismatic_analytic_narrow(on: bool) {
    PRISMATIC_ANALYTIC_NARROW.store(on, Ordering::SeqCst);
}

pub fn prismatic_analytic_narrow() -> bool {
    PRISMATIC_ANALYTIC_NARROW.load(Ordering::SeqCst)
}

/// Enable/disable the native BREP shape cache (and clear when disabling).
pub fn set_shape_cache_enabled(on: bool) {
    brep_cache_set_enabled(on);
    if !on {
        brep_cache_clear();
    }
}

pub fn reset_shape_cache() {
    brep_cache_clear();
}

/// Aggregate preflight collision timing / counters (Phase 13.11 / 13.12).
#[derive(Debug, Clone, Default)]
pub struct CollisionProfile {
    pub total_preflight_ms: f64,
    pub planner_gate_ms: f64,
    pub assembly_check_ms: f64,
    pub swept_occupancy_ms: f64,
    pub obstacle_broad_phase_ms: f64,
    pub obstacle_narrow_phase_ms: f64,
    pub brep_distance_ms: f64,
    pub brep_classify_ms: f64,
    pub cache_lookup_ms: f64,
    pub cache_hits: u64,
    pub cache_misses: u64,
    pub query_cache_hits: u64,
    pub query_cache_misses: u64,
    pub broad_phase_candidates: u64,
    /// Phase 13.12 — pairs proven disjoint by conservative AABB filter.
    pub broad_phase_excluded: u64,
    /// Phase 13.12 — component×obstacle pairs considered.
    pub component_obstacle_pairs: u64,
    pub tool_segments: u64,
    pub tool_components: u64,
    pub obstacles: u64,
    pub bounding_cache_hits: u64,
    pub bounding_cache_misses: u64,
    pub brep_queries: u64,
    pub brep_rejected_pairs: u64,
    pub brep_clear_pairs: u64,
    pub unknown_results: u64,
    pub brep_dist_calls: u64,
    pub brep_classify_calls: u64,
    pub brep_dist_max_ms: f64,
    pub brep_dist_sum_ms: f64,
    pub identical_query_repeats: u64,
    pub shape_cache: BrepShapeCacheStats,
    pub queries_per_obstacle: HashMap<String, u64>,
    pub cache_hits_by_kind: HashMap<&'static str, u64>,
    /// Phase 13.11.1 — narrow-phase skips by "component|obstacle_kind".
    pub skip_counts: HashMap<String, u64>,
    pub narrow_executed: u64,
    /// Phase 13.15 — refine_segment leaf / early-clear counters.
    pub swept_span_checks: u64,
    pub swept_early_clear: u64,
    pub swept_subdivide_events: u64,
    pub swept_fp_cleared_by_children: u64,
    pub swept_leaf_hits: u64,
    pub max_step_mm: f64,
    /// Phase 13.20 — analytic cylinder↔AABB (prismatic table only).
    pub analytic_narrow_ms: f64,
    pub analytic_narrow_calls: u64,
    pub analytic_hit: u64,
    pub analytic_clear: u64,
    pub analytic_unknown: u64,
    /// Geometry class × chosen narrow path. Unknown never counted as Clear.
    pub dispatch_counts: HashMap<String, u64>,
}

impl CollisionProfile {
    #[cfg(test)]
    pub fn avg_brep_dist_ms(&self) -> f64 {
        if self.brep_dist_calls == 0 {
            0.0
        } else {
            self.brep_dist_sum_ms / self.brep_dist_calls as f64
        }
    }

    #[cfg(test)]
    pub fn format_report(&self) -> String {
        format!(
            "total_preflight_ms={:.3}\n\
             planner_gate_ms={:.3}\n\
             assembly_check_ms={:.3}\n\
             swept_occupancy_ms={:.3}\n\
             obstacle_broad_phase_ms={:.3}\n\
             obstacle_narrow_phase_ms={:.3}\n\
             brep_distance_ms={:.3}\n\
             brep_classify_ms={:.3}\n\
             cache_lookup_ms={:.3}\n\
             cache_hits={}\n\
             cache_misses={}\n\
             query_cache_hits={}\n\
             query_cache_misses={}\n\
             tool_segments={}\n\
             tool_components={}\n\
             obstacles={}\n\
             component_obstacle_pairs={}\n\
             broad_phase_excluded={}\n\
             broad_phase_candidates={}\n\
             bounding_cache_hits={}\n\
             bounding_cache_misses={}\n\
             brep_queries={}\n\
             brep_rejected_pairs={}\n\
             brep_clear_pairs={}\n\
             unknown_results={}\n\
             brep_dist_calls={}\n\
             brep_classify_calls={}\n\
             avg_brep_dist_ms={:.4}\n\
             max_brep_dist_ms={:.4}\n\
             identical_query_repeats={}\n\
             shape_cache_hits={}\n\
             shape_cache_misses={}\n\
             shape_cache_loads={}\n\
             shape_cache_entries={}\n\
             shape_cache_enabled={}\n\
             narrow_executed={}\n\
             skip_counts={:?}\n\
             analytic_narrow_ms={:.3}\n\
             analytic_narrow_calls={}\n\
             analytic_hit={}\n\
             analytic_clear={}\n\
             analytic_unknown={}\n\
             dispatch_counts={:?}\n",
            self.total_preflight_ms,
            self.planner_gate_ms,
            self.assembly_check_ms,
            self.swept_occupancy_ms,
            self.obstacle_broad_phase_ms,
            self.obstacle_narrow_phase_ms,
            self.brep_distance_ms,
            self.brep_classify_ms,
            self.cache_lookup_ms,
            self.cache_hits,
            self.cache_misses,
            self.query_cache_hits,
            self.query_cache_misses,
            self.tool_segments,
            self.tool_components,
            self.obstacles,
            self.component_obstacle_pairs,
            self.broad_phase_excluded,
            self.broad_phase_candidates,
            self.bounding_cache_hits,
            self.bounding_cache_misses,
            self.brep_queries,
            self.brep_rejected_pairs,
            self.brep_clear_pairs,
            self.unknown_results,
            self.brep_dist_calls,
            self.brep_classify_calls,
            self.avg_brep_dist_ms(),
            self.brep_dist_max_ms,
            self.identical_query_repeats,
            self.shape_cache.hits,
            self.shape_cache.misses,
            self.shape_cache.loads,
            self.shape_cache.entries,
            self.shape_cache.enabled,
            self.narrow_executed,
            self.skip_counts,
            self.analytic_narrow_ms,
            self.analytic_narrow_calls,
            self.analytic_hit,
            self.analytic_clear,
            self.analytic_unknown,
            self.dispatch_counts,
        )
    }
}

static PROFILE: Mutex<Option<CollisionProfile>> = Mutex::new(None);
static SESSION_EPOCH: AtomicU64 = AtomicU64::new(1);

pub fn collision_profile_active() -> bool {
    PROFILE.lock().map(|g| g.is_some()).unwrap_or(false)
}

/// Copy the active profile after writing swept timing fields. Does not end it.
pub fn stamp_swept_profile(assembly_ms: f64, analyze_ms: f64) -> CollisionProfile {
    let mut out = CollisionProfile::default();
    with_profile(|p| {
        p.assembly_check_ms = assembly_ms;
        p.swept_occupancy_ms = (analyze_ms - assembly_ms).max(0.0);
        p.total_preflight_ms = analyze_ms;
        out = p.clone();
    });
    out
}

pub fn begin_collision_profile() {
    if let Ok(mut g) = PROFILE.lock() {
        *g = Some(CollisionProfile::default());
    }
    // Fresh query cache per profiled preflight.
    if let Ok(mut q) = query_cache().lock() {
        q.clear();
    }
}

#[cfg(test)]
/// Clear CAD bounding-box cache (geometry-version keyed).
pub fn reset_bounding_cache() {
    if let Ok(mut c) = bounding_cache().lock() {
        c.clear();
    }
}

pub fn end_collision_profile() -> CollisionProfile {
    let mut out = PROFILE
        .lock()
        .ok()
        .and_then(|mut g| g.take())
        .unwrap_or_default();
    out.shape_cache = brep_cache_stats();
    out.cache_hits = out.shape_cache.hits + out.query_cache_hits;
    out.cache_misses = out.shape_cache.misses + out.query_cache_misses;
    out
}

pub fn with_profile<F: FnOnce(&mut CollisionProfile)>(f: F) {
    if let Ok(mut g) = PROFILE.lock() {
        if let Some(p) = g.as_mut() {
            f(p);
        }
    }
}

#[cfg(test)]
/// Bump session epoch — invalidates query-cache entries tied to a prior session.
pub fn bump_collision_session_epoch() -> u64 {
    reset_bounding_cache();
    if let Ok(mut q) = query_cache().lock() {
        q.clear();
    }
    SESSION_EPOCH.fetch_add(1, Ordering::SeqCst) + 1
}

pub fn collision_session_epoch() -> u64 {
    SESSION_EPOCH.load(Ordering::SeqCst)
}

#[derive(Debug, Clone, PartialEq, Eq, Hash)]
struct QueryKey {
    path: PathBuf,
    geom_version: u64,
    transform_version: u64,
    session_epoch: u64,
    component: u8,
    ox_bits: u64,
    oy_bits: u64,
    oz_bits: u64,
    ax_bits: u64,
    ay_bits: u64,
    az_bits: u64,
    radius_bits: u64,
    height_bits: u64,
    tol_bits: u64,
    mode: u8,
}

fn f64_bits(v: f64) -> u64 {
    v.to_bits()
}

fn make_key(
    path: &Path,
    origin: DVec3,
    axis: DVec3,
    radius: f64,
    height: f64,
    tol: f64,
    geom_version: u64,
    transform_version: u64,
    component: u8,
    mode: u8,
) -> QueryKey {
    QueryKey {
        path: path.to_path_buf(),
        geom_version,
        transform_version,
        session_epoch: collision_session_epoch(),
        component,
        ox_bits: f64_bits(origin.x),
        oy_bits: f64_bits(origin.y),
        oz_bits: f64_bits(origin.z),
        ax_bits: f64_bits(axis.x),
        ay_bits: f64_bits(axis.y),
        az_bits: f64_bits(axis.z),
        radius_bits: f64_bits(radius),
        height_bits: f64_bits(height),
        tol_bits: f64_bits(tol),
        mode,
    }
}

fn query_cache() -> &'static Mutex<HashMap<QueryKey, BrepDistanceResult>> {
    static QUERY_CACHE: OnceLock<Mutex<HashMap<QueryKey, BrepDistanceResult>>> = OnceLock::new();
    QUERY_CACHE.get_or_init(|| Mutex::new(HashMap::new()))
}

#[cfg(test)]
/// Radial-only pad (legacy helper). **Not sufficient alone** for axial motion —
/// use [`conservative_swept_cylinder_params`].
pub fn conservative_swept_radius_mm(radius_mm: f64, tip_path_len_mm: f64) -> f64 {
    radius_mm + 0.5 * tip_path_len_mm.max(0.0)
}

/// Exact AABB of a finite right circular cylinder (OCCT base-at-origin).
///
/// Equivalent to the center formula
/// `e_i = (H/2)·|a_i| + R·√(1 − a_i²)` with `C = origin + a·(H/2)`:
/// axial span via `min/max(origin, origin+a·H)`, radial pad only ⊥ axis.
/// Unlike a naïve endpoint±R box, this does **not** pad radius along `a`.
pub fn cylinder_world_aabb(origin: DVec3, axis: DVec3, radius: f64, height: f64) -> Option<Aabb> {
    let ax = axis.normalize_or_zero();
    if ax.length_squared() < 1e-12 || !radius.is_finite() || !height.is_finite() {
        return None;
    }
    let r = radius.max(0.0);
    let h = height.max(0.0);
    let p0 = origin;
    let p1 = origin + ax * h;
    let ext = DVec3::new(
        r * (1.0 - ax.x * ax.x).max(0.0).sqrt(),
        r * (1.0 - ax.y * ax.y).max(0.0).sqrt(),
        r * (1.0 - ax.z * ax.z).max(0.0).sqrt(),
    );
    Some(Aabb {
        min: p0.min(p1) - ext,
        max: p0.max(p1) + ext,
    })
}

/// Broad-phase AABB of the productive Mid-only swept cylinder (Phase 13.11.2).
/// Contains `C ⊕ Segment(tip0,tip1)` for fixed axis; never smaller than that solid.
pub fn conservative_swept_broad_aabb(
    tip0: DVec3,
    tip1: DVec3,
    axis: DVec3,
    z0_mm: f64,
    z1_mm: f64,
    radius_mm: f64,
) -> Option<Aabb> {
    let cyl = conservative_swept_cylinder_params(tip0, tip1, axis, z0_mm, z1_mm, radius_mm)?;
    cylinder_world_aabb(cyl.origin, cyl.axis, cyl.radius_mm, cyl.height_mm)
}

#[derive(Debug, Clone, PartialEq, Eq, Hash)]
struct BoundsKey {
    path: PathBuf,
    geom_version: u64,
    transform_version: u64,
    ox_bits: u64,
    oy_bits: u64,
    oz_bits: u64,
}

fn bounding_cache() -> &'static Mutex<HashMap<BoundsKey, Aabb>> {
    static BOUNDS: OnceLock<Mutex<HashMap<BoundsKey, Aabb>>> = OnceLock::new();
    BOUNDS.get_or_init(|| Mutex::new(HashMap::new()))
}

/// Resolve world AABB for a CAD part. Uses documented `bounds_world` only —
/// never invents dimensions. Invalid / non-finite → `None` (caller must not exclude).
pub fn resolve_cad_bounds_world(
    path: &Path,
    bounds_world: Aabb,
    local_origin_world: DVec3,
    geometry_version: u64,
    transform_version: u64,
) -> Option<Aabb> {
    if !bounds_world.min.is_finite()
        || !bounds_world.max.is_finite()
        || bounds_world.min.x > bounds_world.max.x
        || bounds_world.min.y > bounds_world.max.y
        || bounds_world.min.z > bounds_world.max.z
    {
        return None;
    }
    let key = BoundsKey {
        path: path.to_path_buf(),
        geom_version: geometry_version,
        transform_version,
        ox_bits: f64_bits(local_origin_world.x),
        oy_bits: f64_bits(local_origin_world.y),
        oz_bits: f64_bits(local_origin_world.z),
    };
    if let Ok(cache) = bounding_cache().lock() {
        if let Some(hit) = cache.get(&key) {
            with_profile(|p| p.bounding_cache_hits += 1);
            return Some(*hit);
        }
    }
    with_profile(|p| p.bounding_cache_misses += 1);
    if let Ok(mut cache) = bounding_cache().lock() {
        cache.insert(key, bounds_world);
    }
    Some(bounds_world)
}

/// Productive OCCT cylinder that must contain `C ⊕ Segment(tip0,tip1)`.
/// Matches `BRepPrimAPI_MakeCylinder(origin, axis, radius, height)`.
#[derive(Debug, Clone, Copy)]
pub struct ConservativeSweptCylinder {
    pub tip_mid: DVec3,
    pub origin: DVec3,
    pub axis: DVec3,
    pub radius_mm: f64,
    pub height_mm: f64,
    pub axial_pad_mm: f64,
    pub path_len_mm: f64,
}

/// Phase 13.11.2 — expand **radius and height**.
///
/// Radial: `R_eff = R + ½·|Δtip|` covers stadium cross-sections ⊥ Â.
/// Axial: `H_eff = H + |Δtip·Â|`, base at `M + Â·(z0 − ½|Δ_ax|)` covers
/// `[min tip·Â+z0, max tip·Â+z1]`. Radius-only mid cylinders miss axial ends.
pub fn conservative_swept_cylinder_params(
    tip0: DVec3,
    tip1: DVec3,
    axis: DVec3,
    z0_mm: f64,
    z1_mm: f64,
    radius_mm: f64,
) -> Option<ConservativeSweptCylinder> {
    let ax = axis.normalize_or_zero();
    if ax.length_squared() < 1e-12 {
        return None;
    }
    let h = (z1_mm - z0_mm).max(0.0);
    let delta = tip1 - tip0;
    let path_len = delta.length();
    let d_ax = delta.dot(ax);
    let axial_pad = 0.5 * d_ax.abs();
    let tip_mid = tip0.lerp(tip1, 0.5);
    let origin = tip_mid + ax * (z0_mm - axial_pad);
    Some(ConservativeSweptCylinder {
        tip_mid,
        origin,
        axis: ax,
        radius_mm: radius_mm + 0.5 * path_len,
        height_mm: (h + d_ax.abs()).max(1e-6),
        axial_pad_mm: axial_pad,
        path_len_mm: path_len,
    })
}

pub fn fixed_axis_precondition(axis: DVec3) -> bool {
    axis.normalize_or_zero().length_squared() > 1e-12
}

/// Orientation guard: axes must match within `max_angle_rad` (parallel).
pub fn axes_orientation_compatible(axis0: DVec3, axis1: DVec3, max_angle_rad: f64) -> bool {
    let a0 = axis0.normalize_or_zero();
    let a1 = axis1.normalize_or_zero();
    if a0.length_squared() < 1e-12 || a1.length_squared() < 1e-12 {
        return false;
    }
    let c = a0.dot(a1).clamp(-1.0, 1.0).abs();
    c.acos() <= max_angle_rad.max(0.0)
}

#[cfg(test)]
/// Independent analytic separation of point P from swept cylinder solid
/// `C ⊕ Segment(tip0,tip1)` — does **not** reuse `R_eff`.
pub fn analytic_point_to_swept_cylinder_separation(
    p: DVec3,
    tip0: DVec3,
    tip1: DVec3,
    axis: DVec3,
    z0_mm: f64,
    z1_mm: f64,
    radius_mm: f64,
) -> f64 {
    let ax = axis.normalize_or_zero();
    if ax.length_squared() < 1e-12 {
        return f64::NAN;
    }
    let u = tip1 - tip0;
    let v = ax * (z1_mm - z0_mm).max(0.0);
    let w0 = p - (tip0 + ax * z0_mm);
    let a = u.dot(u);
    let b = u.dot(v);
    let c = v.dot(v);
    let d = u.dot(w0);
    let e = v.dot(w0);
    let (mut s, mut t);
    let det = a * c - b * b;
    if det.abs() < 1e-18 {
        if a > 1e-18 {
            s = (d / a).clamp(0.0, 1.0);
            t = if c > 1e-18 {
                ((e - b * s) / c).clamp(0.0, 1.0)
            } else {
                0.0
            };
        } else if c > 1e-18 {
            s = 0.0;
            t = (e / c).clamp(0.0, 1.0);
        } else {
            s = 0.0;
            t = 0.0;
        }
    } else {
        s = (c * d - b * e) / det;
        t = (a * e - b * d) / det;
        s = s.clamp(0.0, 1.0);
        t = t.clamp(0.0, 1.0);
        // Re-project if clamped (simple edge correction).
        if s == 0.0 || s == 1.0 {
            t = if c > 1e-18 {
                ((e - b * s) / c).clamp(0.0, 1.0)
            } else {
                0.0
            };
        }
        if t == 0.0 || t == 1.0 {
            s = if a > 1e-18 {
                ((d - b * t) / a).clamp(0.0, 1.0)
            } else {
                0.0
            };
        }
    }
    let closest = tip0 + u * s + ax * z0_mm + v * t;
    (p - closest).length() - radius_mm
}

#[cfg(test)]
/// Sample-verify productive cylinder contains surface points of C along the path.
pub fn mid_cylinder_contains_swept_sample(
    tip0: DVec3,
    tip1: DVec3,
    axis: DVec3,
    z0: f64,
    z1: f64,
    radius: f64,
    samples: usize,
) -> bool {
    let Some(cyl) = conservative_swept_cylinder_params(tip0, tip1, axis, z0, z1, radius) else {
        return false;
    };
    let n = samples.max(2);
    for i in 0..=n {
        let tip = tip0.lerp(tip1, i as f64 / n as f64);
        let o = tip + cyl.axis * z0;
        let h = (z1 - z0).max(0.0);
        let bit = DVec3::new(1.0, 0.0, 0.0);
        let mut rdir = bit.cross(cyl.axis).normalize_or_zero();
        if rdir.length_squared() < 1e-12 {
            rdir = DVec3::Y.cross(cyl.axis).normalize_or_zero();
        }
        for (frac, sign) in [(0.0, 0.0), (0.5, 0.0), (1.0, 0.0), (0.5, 1.0), (0.5, -1.0)] {
            let p = o + cyl.axis * (h * frac) + rdir * (radius * sign);
            let a0 = cyl.origin;
            let a1 = cyl.origin + cyl.axis * cyl.height_mm;
            let ab = a1 - a0;
            let t = if ab.length_squared() < 1e-24 {
                0.0
            } else {
                ((p - a0).dot(ab) / ab.length_squared()).clamp(0.0, 1.0)
            };
            if (p - (a0 + ab * t)).length() > cyl.radius_mm + 1e-6 {
                return false;
            }
        }
    }
    true
}

/// Legacy Phase-13.10 sample set (kept for baseline profiling).
pub fn legacy_swept_sample_tips(tip0: DVec3, tip1: DVec3) -> [DVec3; 3] {
    [tip0, tip0.lerp(tip1, 0.5), tip1]
}

fn classify_probes(
    obst_path: &Path,
    origin: DVec3,
    ax: DVec3,
    radius: f64,
    height: f64,
    contact_tol_mm: f64,
) -> Option<BrepDistanceResult> {
    let mid = origin + ax * (height * 0.5);
    let ring = mid + DVec3::new(1.0, 0.0, 0.0).cross(ax).normalize_or_zero() * radius;
    let probes = [origin, mid, origin + ax * height, ring];
    let t_clf = Instant::now();
    let mut unknown = false;
    for p in probes {
        match classify_brep_point(obst_path, p, contact_tol_mm.max(1e-7)) {
            BrepPointClass::Inside | BrepPointClass::OnBoundary => {
                with_profile(|prof| {
                    prof.brep_classify_calls += probes.len() as u64;
                    prof.brep_classify_ms += t_clf.elapsed().as_secs_f64() * 1000.0;
                });
                return Some(BrepDistanceResult {
                    result: BrepCollisionResult::Collision,
                    distance_mm: Some(0.0),
                    point_on_tool: Some(p),
                    point_on_obstacle: Some(p),
                    reason: t!("rest.accel.point_in_on").into(),
                });
            }
            BrepPointClass::Unknown => unknown = true,
            BrepPointClass::Outside => {}
        }
    }
    with_profile(|prof| {
        prof.brep_classify_calls += probes.len() as u64;
        prof.brep_classify_ms += t_clf.elapsed().as_secs_f64() * 1000.0;
    });
    if unknown {
        // Defer — DistShapeShape may still decide.
        None
    } else {
        None
    }
}

/// Optimized cylinder↔BREP: DistShapeShape first; classify only on Unknown /
/// zero-distance ambiguity. Optional exact-float query cache.
pub fn classify_cylinder_vs_brep_accel(
    obst_path: &Path,
    origin: DVec3,
    axis: DVec3,
    radius: f64,
    height: f64,
    contact_tol_mm: f64,
    geom_version: u64,
    transform_version: u64,
    component: u8,
    obst_name: &str,
) -> BrepDistanceResult {
    let ax = axis.normalize_or_zero();
    if ax.length_squared() < 1e-12 || radius < 1e-9 || height < 1e-9 {
        with_profile(|p| p.unknown_results += 1);
        return BrepDistanceResult {
            result: BrepCollisionResult::InvalidGeometry,
            distance_mm: None,
            point_on_tool: None,
            point_on_obstacle: None,
            reason: t!("rest.accel.bad_cylinder").into(),
        };
    }

    with_profile(|p| {
        p.brep_queries += 1;
        *p.queries_per_obstacle
            .entry(obst_name.to_string())
            .or_default() += 1;
    });

    let mode = if legacy_narrow_phase() { 0 } else { 1 };
    let key = make_key(
        obst_path,
        origin,
        ax,
        radius,
        height,
        contact_tol_mm,
        geom_version,
        transform_version,
        component,
        mode,
    );

    if !legacy_narrow_phase() {
        let t_lk = Instant::now();
        if let Ok(cache) = query_cache().lock() {
            if let Some(hit) = cache.get(&key) {
                with_profile(|p| {
                    p.cache_lookup_ms += t_lk.elapsed().as_secs_f64() * 1000.0;
                    p.query_cache_hits += 1;
                    p.identical_query_repeats += 1;
                    *p.cache_hits_by_kind.entry("query").or_default() += 1;
                });
                return hit.clone();
            }
        }
        with_profile(|p| {
            p.cache_lookup_ms += t_lk.elapsed().as_secs_f64() * 1000.0;
            p.query_cache_misses += 1;
        });
    }

    let result = if legacy_narrow_phase() {
        // Phase 13.10 order: classify probes then DistShapeShape.
        if let Some(hit) = classify_probes(obst_path, origin, ax, radius, height, contact_tol_mm) {
            hit
        } else {
            dist_only(obst_path, origin, ax, radius, height, contact_tol_mm)
        }
    } else {
        // Optimized: DistShapeShape first. Classify only if distance unknown.
        let dist = dist_only(obst_path, origin, ax, radius, height, contact_tol_mm);
        match dist.result {
            BrepCollisionResult::Clear | BrepCollisionResult::Collision => dist,
            BrepCollisionResult::Unknown | BrepCollisionResult::InvalidGeometry => {
                if let Some(hit) =
                    classify_probes(obst_path, origin, ax, radius, height, contact_tol_mm)
                {
                    hit
                } else {
                    dist
                }
            }
        }
    };

    with_profile(|p| match result.result {
        BrepCollisionResult::Clear => p.brep_clear_pairs += 1,
        BrepCollisionResult::Collision => p.brep_rejected_pairs += 1,
        BrepCollisionResult::Unknown | BrepCollisionResult::InvalidGeometry => {
            p.unknown_results += 1
        }
    });

    if !legacy_narrow_phase() {
        if let Ok(mut cache) = query_cache().lock() {
            cache.insert(key, result.clone());
        }
    }
    result
}

fn dist_only(
    obst_path: &Path,
    origin: DVec3,
    ax: DVec3,
    radius: f64,
    height: f64,
    contact_tol_mm: f64,
) -> BrepDistanceResult {
    let t0 = Instant::now();
    let d = dist_cylinder_brep(obst_path, origin, ax, radius, height, 0.0);
    let ms = t0.elapsed().as_secs_f64() * 1000.0;
    with_profile(|p| {
        p.brep_dist_calls += 1;
        p.brep_distance_ms += ms;
        p.brep_dist_sum_ms += ms;
        p.brep_dist_max_ms = p.brep_dist_max_ms.max(ms);
    });
    match d.status {
        BrepDistStatus::Ok => {
            let hit = d.distance_mm <= contact_tol_mm.max(0.0);
            BrepDistanceResult {
                result: if hit {
                    BrepCollisionResult::Collision
                } else {
                    BrepCollisionResult::Clear
                },
                distance_mm: Some(d.distance_mm),
                point_on_tool: Some(d.point_on_a),
                point_on_obstacle: Some(d.point_on_b),
                reason: if hit {
                    t!(
                        "rest.accel.dist_hit",
                        d = format!("{:.4}", d.distance_mm),
                        tol = format!("{:.4}", contact_tol_mm)
                    )
                } else {
                    t!("rest.accel.dist", d = format!("{:.4}", d.distance_mm))
                },
            }
        }
        BrepDistStatus::NullShape => BrepDistanceResult {
            result: BrepCollisionResult::InvalidGeometry,
            distance_mm: None,
            point_on_tool: None,
            point_on_obstacle: None,
            reason: t!("rest.accel.obstacle_null").into(),
        },
        BrepDistStatus::NoSolution | BrepDistStatus::KernelError => BrepDistanceResult {
            result: BrepCollisionResult::Unknown,
            distance_mm: None,
            point_on_tool: None,
            point_on_obstacle: None,
            reason: t!("rest.accel.dist_unknown").into(),
        },
    }
}

/// Phase 13.11.1 — whether B-Rep narrow-phase may be skipped.
///
/// `ExactKnown` is **never** a freigabe by itself. Skip is allowed only for the
/// explicit machining-contact constellation:
///   Cutting × (StockEnvelope | Workpiece) × `allow_cutting_contact == true`
///
/// MachineTable, Fixture, KeepOut, MachineStructure: **always** run narrow-phase
/// when AABB-overlapped (Collision may still map to CuttingContact afterward for
/// table/stock tops — that is a post-check rule, not a skip).
pub fn may_skip_brep_narrow(
    component_is_cutting: bool,
    kind: ObstacleKind,
    allow_cutting_contact: bool,
) -> bool {
    if legacy_narrow_phase() || force_cutting_narrow() {
        return false;
    }
    if !component_is_cutting || !allow_cutting_contact {
        return false;
    }
    matches!(kind, ObstacleKind::StockEnvelope | ObstacleKind::Workpiece)
}

/// Record a narrow-phase skip for profiling.
pub fn record_narrow_skip(component: &str, kind: ObstacleKind) {
    let key = format!("{component}|{}", kind.label_de());
    with_profile(|p| {
        *p.skip_counts.entry(key).or_default() += 1;
    });
}

pub fn record_narrow_executed() {
    with_profile(|p| p.narrow_executed += 1);
}

/// Phase 13.20 — one narrow-phase dispatch decision (geometry class → path).
pub fn record_dispatch(path: &str) {
    with_profile(|p| {
        *p.dispatch_counts.entry(path.to_string()).or_default() += 1;
    });
}

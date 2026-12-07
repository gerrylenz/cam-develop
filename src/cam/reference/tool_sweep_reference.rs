//! Independent tool-solid / sweep predicates and high-resolution volume sampling.
//!
//! Predicates mirror the productive FlatEnd / BallNose solids mathematically but are
//! a separate code path (no calls into `RestVolume3D::carve_*` / `apply_toolpath_append`).

#[cfg(test)]
use crate::cam::heightfield::RemovalProfile;
#[cfg(test)]
use crate::cam::stock::StockBox;
#[cfg(test)]
use crate::cam::toolpath::{MotionType, Toolpath, ToolpathPoint};
#[cfg(test)]
use crate::scene::object_id::ToolpathId;
use glam::DVec3;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ToolSolidKind {
    FlatEnd,
    BallNose,
}

impl ToolSolidKind {
    #[cfg(test)]
    pub fn from_profile(p: RemovalProfile) -> Option<Self> {
        match p {
            RemovalProfile::FlatEnd => Some(Self::FlatEnd),
            RemovalProfile::BallNose => Some(Self::BallNose),
            RemovalProfile::Cone { .. } | RemovalProfile::Torus { .. } | RemovalProfile::Unsupported => None,
        }
    }
}

#[cfg(test)]
fn point_in_finite_cylinder(p: DVec3, a: DVec3, b: DVec3, radius_sq: f64) -> bool {
    let ab = b - a;
    let len2 = ab.length_squared();
    if len2 < 1e-24 {
        return (p - a).length_squared() <= radius_sq;
    }
    // Finite open slab [0,1] — do **not** clamp (that would include shank beyond tip).
    let t = (p - a).dot(ab) / len2;
    if t < 0.0 || t > 1.0 {
        return false;
    }
    let proj = a + ab * t;
    (p - proj).length_squared() <= radius_sq
}

#[cfg(test)]
/// FlatEnd cutting solid: finite cylinder of radius `r` from the end face at
/// `tip` along **+axis** (approach, out of the material, toward the shank) up to
/// `tip + axis·flute`. Points below the tip are never inside (U4).
pub fn point_in_flat_end(p: DVec3, tip: DVec3, axis: DVec3, radius: f64, flute: f64) -> bool {
    let axis = axis.normalize_or_zero();
    if axis.length_squared() < 1e-12 || radius <= 0.0 || flute <= 0.0 {
        return false;
    }
    let far = tip + axis * flute;
    point_in_finite_cylinder(p, tip, far, radius * radius)
}

#[cfg(test)]
/// BallNose cutting solid (same geometry as productive `point_in_ball_nose`, reimplemented).
pub fn point_in_ball_nose_solid(
    p: DVec3,
    tip: DVec3,
    axis: DVec3,
    radius: f64,
    flute: f64,
) -> bool {
    let axis = axis.normalize_or_zero();
    if axis.length_squared() < 1e-12 || radius <= 0.0 {
        return false;
    }
    if flute + 1e-12 < radius {
        // Unsupported profile — no invented partial sphere.
        return false;
    }
    let r2 = radius * radius;
    let centre = tip + axis * radius;
    let d = p - centre;
    if d.length_squared() <= r2 && d.dot(axis) <= 1e-12 {
        return true;
    }
    let h = (flute - radius).max(0.0);
    if h <= 0.0 {
        return false;
    }
    let far = centre + axis * h;
    point_in_finite_cylinder(p, centre, far, r2)
}

#[cfg(test)]
fn tip_on_segment(a: DVec3, b: DVec3, t: f64) -> DVec3 {
    a + (b - a) * t
}

#[cfg(test)]
/// Exact broadphase for the reference sweeps: every tip sampled on AB lies on
/// the segment, and both cutting solids lie within `hypot(radius, flute)` of
/// their tip, so `p` outside the segment AABB padded by `radius + flute` can
/// never be hit. Skipping those segments changes no result bit (Phase W1 perf).
#[inline]
fn segment_may_reach(p: DVec3, a: DVec3, b: DVec3, radius: f64, flute: f64) -> bool {
    let pad = radius.abs() + flute.abs() + 1e-9;
    let lo = a.min(b) - DVec3::splat(pad);
    let hi = a.max(b) + DVec3::splat(pad);
    p.x >= lo.x && p.x <= hi.x && p.y >= lo.y && p.y <= hi.y && p.z >= lo.z && p.z <= hi.z
}

#[cfg(test)]
/// True if `p` lies in the FlatEnd solid for some tip on segment AB (fixed axis).
fn flat_end_on_segment(
    p: DVec3,
    a: DVec3,
    b: DVec3,
    axis: DVec3,
    radius: f64,
    flute: f64,
    step: f64,
) -> bool {
    let seg = (b - a).length();
    if seg < 1e-12 {
        return point_in_flat_end(p, a, axis, radius, flute);
    }
    let mut t: f64 = 0.0;
    let dt = (step / seg).clamp(1e-6, 1.0);
    while t <= 1.0 + 1e-9 {
        let tip = tip_on_segment(a, b, t.min(1.0));
        if point_in_flat_end(p, tip, axis, radius, flute) {
            return true;
        }
        if t >= 1.0 {
            break;
        }
        t = (t + dt).min(1.0);
    }
    false
}

#[cfg(test)]
fn ball_nose_on_segment(
    p: DVec3,
    a: DVec3,
    b: DVec3,
    axis: DVec3,
    radius: f64,
    flute: f64,
    step: f64,
) -> bool {
    let seg = (b - a).length();
    if seg < 1e-12 {
        return point_in_ball_nose_solid(p, a, axis, radius, flute);
    }
    let mut t: f64 = 0.0;
    let dt = (step / seg).clamp(1e-6, 1.0);
    while t <= 1.0 + 1e-9 {
        let tip = tip_on_segment(a, b, t.min(1.0));
        if point_in_ball_nose_solid(p, tip, axis, radius, flute) {
            return true;
        }
        if t >= 1.0 {
            break;
        }
        t = (t + dt).min(1.0);
    }
    false
}

#[cfg(test)]
/// Independent high-res volume of material removed from `stock` by feed-only toolpath solids.
///
/// Path step defaults to `max(radius*0.5, sample_cell*0.5)`.
pub fn sweep_removed_volume_highres(
    stock: &StockBox,
    paths: &[(Toolpath, f64, f64, DVec3, RemovalProfile, f64)],
    sample_cell: f64,
) -> HighResResult {
    sweep_removed_volume_highres_ex(stock, paths, sample_cell, None)
}

#[cfg(test)]
/// Same as [`sweep_removed_volume_highres`] with explicit path sampling step [mm].
///
/// `path_step_mm = None` → default `max(0.5·R, 0.5·sample_cell)`.
/// Spatial grid and path step are independent (Phase 12.3).
pub fn sweep_removed_volume_highres_ex(
    stock: &StockBox,
    paths: &[(
        Toolpath,
        f64,   /*progress*/
        f64,   /*radius*/
        DVec3, /*axis*/
        RemovalProfile,
        f64, /*flute*/
    )],
    sample_cell: f64,
    path_step_mm: Option<f64>,
) -> HighResResult {
    let bounds = stock.aabb;
    let size = bounds.size();
    let cell = sample_cell.max(1e-4);
    let nx = ((size.x / cell).ceil() as usize).clamp(4, 512);
    let ny = ((size.y / cell).ceil() as usize).clamp(4, 512);
    let nz = ((size.z / cell).ceil() as usize).clamp(4, 512);
    let hx = size.x / nx as f64;
    let hy = size.y / ny as f64;
    let hz = size.z / nz as f64;
    let cell_v = hx * hy * hz;
    let mut virgin = 0usize;
    let mut remain = 0usize;
    let mut carved = 0usize;
    let mut used_path_step = path_step_mm.unwrap_or(0.0);

    for iz in 0..nz {
        for iy in 0..ny {
            for ix in 0..nx {
                let p = DVec3::new(
                    bounds.min.x + (ix as f64 + 0.5) * hx,
                    bounds.min.y + (iy as f64 + 0.5) * hy,
                    bounds.min.z + (iz as f64 + 0.5) * hz,
                );
                if !stock.contains_world(p) {
                    continue;
                }
                virgin += 1;
                let mut hit = false;
                for (path, progress, radius, axis, profile, flute) in paths {
                    let kind = match ToolSolidKind::from_profile(*profile) {
                        Some(k) => k,
                        None => continue,
                    };
                    if *radius <= 0.0 {
                        continue;
                    }
                    let step = path_step_mm
                        .unwrap_or_else(|| (*radius * 0.5).max(cell * 0.5))
                        .max(1e-4);
                    used_path_step = step;
                    let total = path.total_length().max(1e-12);
                    let cut_len = progress.clamp(0.0, 1.0) * total;
                    let mut walked = 0.0;
                    for w in path.points.windows(2) {
                        let a = w[0].position;
                        let b = w[1].position;
                        let seg = (b - a).length();
                        if seg < 1e-12 {
                            walked += seg;
                            continue;
                        }
                        let end = (walked + seg).min(cut_len);
                        if walked >= cut_len {
                            break;
                        }
                        if w[1].motion == MotionType::Feed {
                            let t1 = ((end - walked) / seg).clamp(0.0, 1.0);
                            let tip_b = a + (b - a) * t1;
                            hit = segment_may_reach(p, a, tip_b, *radius, *flute)
                                && match kind {
                                    ToolSolidKind::FlatEnd => flat_end_on_segment(
                                        p, a, tip_b, *axis, *radius, *flute, step,
                                    ),
                                    ToolSolidKind::BallNose => ball_nose_on_segment(
                                        p, a, tip_b, *axis, *radius, *flute, step,
                                    ),
                                };
                            if hit {
                                break;
                            }
                        }
                        walked += seg;
                        if walked >= cut_len {
                            break;
                        }
                    }
                    if hit {
                        break;
                    }
                }
                if hit {
                    carved += 1;
                } else {
                    remain += 1;
                }
            }
        }
    }

    HighResResult {
        sample_cell_mm: [hx, hy, hz],
        path_step_mm: used_path_step,
        grid: [nx, ny, nz],
        virgin_cells: virgin,
        remain_cells: remain,
        carved_cells: carved,
        virgin_mm3: virgin as f64 * cell_v,
        remain_mm3: remain as f64 * cell_v,
        removed_mm3: carved as f64 * cell_v,
        cell_volume_mm3: cell_v,
        e_max_mm: 0.5 * (hx * hx + hy * hy + hz * hz).sqrt(),
    }
}

#[cfg(test)]
/// Continuous FlatEnd segment test (no path discretization): exists tip on AB inside solid.
///
/// Solves closest tip in the plane ⟂ axis, then checks axial flute window.
pub fn flat_end_on_segment_continuous(
    p: DVec3,
    a: DVec3,
    b: DVec3,
    axis: DVec3,
    radius: f64,
    flute: f64,
) -> bool {
    let axis = axis.normalize_or_zero();
    if axis.length_squared() < 1e-12 || radius <= 0.0 || flute <= 0.0 {
        return false;
    }
    let ab = b - a;
    let len2 = ab.length_squared();
    if len2 < 1e-24 {
        return point_in_flat_end(p, a, axis, radius, flute);
    }
    // Project movement onto plane ⟂ axis for radial closest tip.
    let ab_xy = ab - axis * ab.dot(axis);
    let ap = p - a;
    let ap_xy = ap - axis * ap.dot(axis);
    let ab_xy_len2 = ab_xy.length_squared();
    let t = if ab_xy_len2 < 1e-24 {
        // Motion parallel to axis: any t with axial window works — sample ends + clamp.
        let _h = ap.dot(axis); // height of p above tip=a along +axis → want h in [0,flute]
        // For tip(t), axial coord of p relative to tip: (p-tip)·axis = (p-a)·axis - t*(b-a)·axis
        // Keep simple: check discrete candidates densely via continuous radial only at ends.
        0.0
    } else {
        (ap_xy.dot(ab_xy) / ab_xy_len2).clamp(0.0, 1.0)
    };
    // Check t and endpoints (axis-parallel motion needs range).
    for &tt in &[0.0, t, 1.0] {
        let tip = a + ab * tt.clamp(0.0, 1.0);
        if point_in_flat_end(p, tip, axis, radius, flute) {
            return true;
        }
    }
    // If motion has axial component, solve for t where p is in flute window and radial OK.
    // (p - tip(t))_radial ≤ R and axial in [0, flute].
    let ab_ax = ab.dot(axis);
    let ap_ax = ap.dot(axis);
    // axial height above tip: h(t) = (p-tip)·axis = ap_ax - t*ab_ax  (tip = a+ab*t)
    // Need 0 ≤ h ≤ flute ⇒ 0 ≤ ap_ax - t*ab_ax ≤ flute
    if ab_ax.abs() > 1e-12 {
        let t0 = ap_ax / ab_ax; // h=0
        let t1 = (ap_ax - flute) / ab_ax; // h=flute
        let (lo, hi) = if t0 < t1 { (t0, t1) } else { (t1, t0) };
        let lo_c = lo.max(0.0);
        let hi_c = hi.min(1.0);
        if lo_c <= hi_c {
            // Minimize radial distance over [lo_c, hi_c]
            let t_star = if ab_xy_len2 < 1e-24 {
                lo_c
            } else {
                (ap_xy.dot(ab_xy) / ab_xy_len2).clamp(lo_c, hi_c)
            };
            let tip = a + ab * t_star;
            if point_in_flat_end(p, tip, axis, radius, flute) {
                return true;
            }
        }
    }
    false
}

#[cfg(test)]
/// Per-feed-segment union volumes on an independent sampler (Phase 12.3).
pub fn per_segment_flat_end_volumes(
    stock: &StockBox,
    path: &Toolpath,
    radius: f64,
    axis: DVec3,
    flute: f64,
    sample_cell: f64,
    path_step: f64,
) -> Vec<SegmentVolumeRow> {
    let mut rows = Vec::new();
    let mut walked = 0.0;
    let mut prev_union = 0.0_f64;
    let mut cum_paths: Vec<(Toolpath, f64, f64, DVec3, RemovalProfile, f64)> = Vec::new();
    for (si, w) in path.points.windows(2).enumerate() {
        let a = w[0].position;
        let b = w[1].position;
        let seg = (b - a).length();
        let is_feed = w[1].motion == MotionType::Feed;
        if !is_feed || seg < 1e-12 {
            walked += seg;
            continue;
        }
        let seg_tp = Toolpath::new(
            ToolpathId(si as u64 + 1),
            format!("seg{si}"),
            vec![
                ToolpathPoint::xyz(a, MotionType::Feed),
                ToolpathPoint::xyz(b, MotionType::Feed),
            ],
        );
        let alone = sweep_removed_volume_highres_ex(
            stock,
            &[(
                seg_tp.clone(),
                1.0,
                radius,
                axis,
                RemovalProfile::FlatEnd,
                flute,
            )],
            sample_cell,
            Some(path_step),
        );
        cum_paths.push((seg_tp, 1.0, radius, axis, RemovalProfile::FlatEnd, flute));
        let union =
            sweep_removed_volume_highres_ex(stock, &cum_paths, sample_cell, Some(path_step));
        let added = (union.removed_mm3 - prev_union).max(0.0);
        let overlap = (alone.removed_mm3 - added).max(0.0);
        rows.push(SegmentVolumeRow {
            segment_id: si,
            start: a,
            end: b,
            length: seg,
            alone_mm3: alone.removed_mm3,
            added_mm3: added,
            overlap_mm3: overlap,
            union_mm3: union.removed_mm3,
        });
        prev_union = union.removed_mm3;
        walked += seg;
    }
    let _ = walked;
    rows
}

#[derive(Debug, Clone)]
pub struct SegmentVolumeRow {
    pub segment_id: usize,
    pub start: DVec3,
    pub end: DVec3,
    pub length: f64,
    pub alone_mm3: f64,
    pub added_mm3: f64,
    pub overlap_mm3: f64,
    pub union_mm3: f64,
}

#[derive(Debug, Clone)]
pub struct HighResResult {
    pub sample_cell_mm: [f64; 3],
    pub path_step_mm: f64,
    pub grid: [usize; 3],
    pub virgin_cells: usize,
    pub remain_cells: usize,
    pub carved_cells: usize,
    pub virgin_mm3: f64,
    pub remain_mm3: f64,
    pub removed_mm3: f64,
    pub cell_volume_mm3: f64,
    pub e_max_mm: f64,
}

/// Spatial disagreement between a productive Occupancy query and an independent solid predicate.
///
/// - `sim_only` / `false_empty_mm3`: sim removed material the reference still counts as solid
///   (over-removal / false empty remaining).
/// - `ref_only` / `false_occupied_mm3`: reference carved but sim still occupied
///   (under-removal / false occupied remaining).
#[derive(Debug, Clone, Default)]
pub struct SpatialDisagreement {
    pub sample_count: usize,
    pub both_carved: usize,
    pub both_remain: usize,
    pub sim_only: usize,
    pub ref_only: usize,
    pub false_empty_mm3: f64,
    pub false_occupied_mm3: f64,
    pub cell_volume_mm3: f64,
}

impl SpatialDisagreement {
    #[cfg(test)]
    pub fn agree(&self) -> bool {
        self.sim_only == 0 && self.ref_only == 0
    }
}

#[cfg(test)]
/// Compare `sim_carved(p)` vs continuous FlatEnd on feed segments at **sim cell centres**.
///
/// Used to separate predicate bugs (disagree at same centres) from coarse CenterInside
/// volume bias (agree at centres, disagree vs finer reference volume).
pub fn spatial_disagreement_flat_end_at_points(
    points: &[(DVec3, bool /*sim_carved*/)],
    segments: &[(DVec3, DVec3)],
    axis: DVec3,
    radius: f64,
    flute: f64,
    cell_volume_mm3: f64,
) -> SpatialDisagreement {
    let mut out = SpatialDisagreement {
        cell_volume_mm3,
        ..Default::default()
    };
    for &(p, sim_carved) in points {
        let mut ref_carved = false;
        for &(a, b) in segments {
            if flat_end_on_segment_continuous(p, a, b, axis, radius, flute) {
                ref_carved = true;
                break;
            }
        }
        out.sample_count += 1;
        match (sim_carved, ref_carved) {
            (true, true) => out.both_carved += 1,
            (false, false) => out.both_remain += 1,
            (true, false) => {
                out.sim_only += 1;
                out.false_empty_mm3 += cell_volume_mm3;
            }
            (false, true) => {
                out.ref_only += 1;
                out.false_occupied_mm3 += cell_volume_mm3;
            }
        }
    }
    out
}

#[cfg(test)]
/// Sample an independent high-res grid: for each virgin stock centre, compare
/// `sim_remaining` (Occupancy) against high-res FlatEnd/BallNose sweep predicate.
pub fn spatial_disagreement_vs_highres(
    stock: &StockBox,
    paths: &[(Toolpath, f64, f64, DVec3, RemovalProfile, f64)],
    sample_cell: f64,
    path_step_mm: Option<f64>,
    sim_remaining: &dyn Fn(DVec3) -> bool,
) -> SpatialDisagreement {
    let bounds = stock.aabb;
    let size = bounds.size();
    let cell = sample_cell.max(1e-4);
    let nx = ((size.x / cell).ceil() as usize).clamp(4, 512);
    let ny = ((size.y / cell).ceil() as usize).clamp(4, 512);
    let nz = ((size.z / cell).ceil() as usize).clamp(4, 512);
    let hx = size.x / nx as f64;
    let hy = size.y / ny as f64;
    let hz = size.z / nz as f64;
    let cell_v = hx * hy * hz;
    let mut out = SpatialDisagreement {
        cell_volume_mm3: cell_v,
        ..Default::default()
    };

    for iz in 0..nz {
        for iy in 0..ny {
            for ix in 0..nx {
                let p = DVec3::new(
                    bounds.min.x + (ix as f64 + 0.5) * hx,
                    bounds.min.y + (iy as f64 + 0.5) * hy,
                    bounds.min.z + (iz as f64 + 0.5) * hz,
                );
                if !stock.contains_world(p) {
                    continue;
                }
                let mut ref_carved = false;
                for (path, progress, radius, axis, profile, flute) in paths {
                    let kind = match ToolSolidKind::from_profile(*profile) {
                        Some(k) => k,
                        None => continue,
                    };
                    if *radius <= 0.0 {
                        continue;
                    }
                    let step = path_step_mm
                        .unwrap_or_else(|| (*radius * 0.5).max(cell * 0.5))
                        .max(1e-4);
                    let total = path.total_length().max(1e-12);
                    let cut_len = progress.clamp(0.0, 1.0) * total;
                    let mut walked = 0.0;
                    for w in path.points.windows(2) {
                        let a = w[0].position;
                        let b = w[1].position;
                        let seg = (b - a).length();
                        if seg < 1e-12 {
                            walked += seg;
                            continue;
                        }
                        let end = (walked + seg).min(cut_len);
                        if walked >= cut_len {
                            break;
                        }
                        if w[1].motion == MotionType::Feed {
                            let t1 = ((end - walked) / seg).clamp(0.0, 1.0);
                            let tip_b = a + (b - a) * t1;
                            ref_carved = segment_may_reach(p, a, tip_b, *radius, *flute)
                                && match kind {
                                    ToolSolidKind::FlatEnd => flat_end_on_segment(
                                        p, a, tip_b, *axis, *radius, *flute, step,
                                    ),
                                    ToolSolidKind::BallNose => ball_nose_on_segment(
                                        p, a, tip_b, *axis, *radius, *flute, step,
                                    ),
                                };
                            if ref_carved {
                                break;
                            }
                        }
                        walked += seg;
                        if walked >= cut_len {
                            break;
                        }
                    }
                    if ref_carved {
                        break;
                    }
                }
                let sim_remain = sim_remaining(p);
                let sim_carved = !sim_remain;
                out.sample_count += 1;
                match (sim_carved, ref_carved) {
                    (true, true) => out.both_carved += 1,
                    (false, false) => out.both_remain += 1,
                    (true, false) => {
                        out.sim_only += 1;
                        out.false_empty_mm3 += cell_v;
                    }
                    (false, true) => {
                        out.ref_only += 1;
                        out.false_occupied_mm3 += cell_v;
                    }
                }
            }
        }
    }
    out
}

#[cfg(test)]
mod broadphase_tests {
    use super::*;

    /// The broadphase may only skip segments that cannot hit: whenever it
    /// rejects, both segment predicates must be false (randomised, incl.
    /// points just outside the padded box and arbitrary axes).
    #[test]
    fn segment_broadphase_never_rejects_a_hit() {
        let mut s: u64 = 0x9E37_79B9_7F4A_7C15;
        fn rnd(s: &mut u64) -> f64 {
            *s ^= *s << 13;
            *s ^= *s >> 7;
            *s ^= *s << 17;
            (*s >> 11) as f64 / (1u64 << 53) as f64
        }
        fn v(s: &mut u64) -> DVec3 {
            DVec3::new(
                rnd(s) * 40.0 - 20.0,
                rnd(s) * 40.0 - 20.0,
                rnd(s) * 40.0 - 20.0,
            )
        }
        let (mut rejected, mut hits) = (0usize, 0usize);
        for _ in 0..200_000 {
            let a = v(&mut s);
            let b = if rnd(&mut s) < 0.1 {
                a
            } else {
                a + v(&mut s) * 0.5
            };
            let axis = v(&mut s).normalize_or_zero();
            let radius = 0.5 + rnd(&mut s) * 8.0;
            let flute = rnd(&mut s) * 25.0;
            let p = v(&mut s);
            let step = 0.25 + rnd(&mut s) * 2.0;
            let flat = flat_end_on_segment(p, a, b, axis, radius, flute, step);
            let ball = ball_nose_on_segment(p, a, b, axis, radius, flute, step);
            if flat || ball {
                hits += 1;
            }
            if !segment_may_reach(p, a, b, radius, flute) {
                rejected += 1;
                assert!(
                    !flat && !ball,
                    "broadphase rejected a hit: p={p:?} a={a:?} b={b:?} axis={axis:?} r={radius} f={flute}"
                );
            }
        }
        // Coverage guard only (the invariant is the assert inside the loop).
        // U4: with the FlatEnd body above the tip fewer random points hit
        // (≈4k of 200k), so the guard is 2k hits.
        assert!(
            rejected > 10_000 && hits > 2_000,
            "rejected={rejected} hits={hits}"
        );
    }
}

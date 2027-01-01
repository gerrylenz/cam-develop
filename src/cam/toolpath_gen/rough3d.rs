//! 3D-Schruppen (3D roughing of freeform parts, vertical tool axis).
//!
//! The stock is cleared from its top down to the lowest point of the marked
//! surface in levels of one stepdown, with the adaptive core of the stock
//! clearing. Each level keeps an island off the part: the silhouette of
//! everything of the part above that level less the allowance (terraces),
//! grown by the allowance. The terraces enter the job as polygonal
//! obstacles with a height (one band per level in `adaptive_clear_region`),
//! so the generator, its keep-out check and the later checks (engagement,
//! part gouge) see the same islands.
//!
//! The silhouette is the union of horizontal B-Rep sections from the top
//! down (sampled at the levels and at most [`SAMPLE_STEP_MM`] apart). A
//! pocket open from above stays a hole in it down to its floor (a cavity
//! under a roof is filled by the roof's section): the clearing reaches it
//! as an enclosed region (helix entry inside). The keep-outs are simple
//! polygons, so a terrace with holes is cut into pieces along a line through
//! each hole ([`split_holes`]) — their union is the terrace, the holes stay
//! free.
//!
//! Steps (accepted 2026-12-08): on a slope a level leaves a step of up to
//! one stepdown up to the level above. After the levels, intermediate levels
//! at most [`STEP_LEVEL_SHARE`] of the stepdown apart clear them: rings
//! around the terrace of the intermediate level (at the tool radius and
//! whole stepovers beyond it), outermost first, each only where it touches
//! what the level below left (its terrace less this one). A ring piece
//! starts beside the material (its column is open down to the level below)
//! or, a closed ring in the material, from the ring outside it already cut.
//! The keep-out check sees the terraces of every level, the intermediate
//! ones included; each terrace holds from its level up to the level above
//! (below it the larger terrace of the next level stands in).

use crate::geometry::portable::PlaneLength;
use crate::geometry::polygon;
use super::ToolpathGenError;
use super::adaptive as ad;
use crate::cam::toolpath_job::{FacingObstaclePoly, ToolpathJobSpec};
use glam::DVec3;

/// Allowance on the part the roughing leaves for the 3D finishing [mm].
pub(crate) const DEFAULT_ALLOWANCE_MM: f64 = 0.5;

/// Largest distance between two sections of the silhouette [mm].
const SAMPLE_STEP_MM: f64 = 0.5;

/// Chord tolerance of the B-Rep sections [mm].
const CHORD_TOL_MM: f64 = 0.02;

/// Crumbs of a section up to this length may stay unjoined [mm].
const SECTION_LOST_MM: f64 = 0.02;

/// Simplification of the terrace rings [mm] (inside the allowance).
const SIMPLIFY_MM: f64 = 0.01;

/// Intermediate levels clear the steps between two levels at most this
/// share of the stepdown apart.
pub(crate) const STEP_LEVEL_SHARE: f64 = 1.0 / 3.0;

/// Smallest distance between two intermediate levels [mm].
pub(crate) const MIN_STEP_LEVEL_MM: f64 = 0.1;

/// Step material below this area is left [mm²].
const MIN_STEP_AREA_MM2: f64 = 0.05;

/// Rings keep this much more than the tool radius off a terrace (its
/// keep-out is the terrace grown by the radius) [mm].
const STEP_RING_PAD_MM: f64 = 0.05;
/// Cell of the field the steps are looked for in [mm]; a strip narrower than
/// its diagonal at the cutter's rim is not seen.
const STEP_FIELD_CELL_MM: f64 = 0.2;
/// Cells per axis of that field at most.
const STEP_FIELD_MAX_CELLS: usize = 2048;

/// Run of an entry ramp per mm of descent (flatter than the guard's 1:4).
const ENTRY_RAMP_RUN: f64 = 4.2;

/// Terraces are closed by the tool radius plus this [mm]: a concave arc
/// of exactly the radius grown by the radius would end in a point.
const TERRACE_CLOSE_PAD_MM: f64 = 0.1;

type Ring = Vec<(f64, f64)>;

/// Allowance the roughing keeps off the part [mm]: the operation's allowance,
/// never below the island minimum of the adaptive core. Stufenfräsen: the
/// operation's allowance as set (0: the stairs reach the face).
pub(crate) fn allowance(job: &ToolpathJobSpec) -> f64 {
    if job.steps {
        return job.floor_allowance.max(0.0);
    }
    job.floor_allowance.max(crate::cam::operations::FinishPasses::ISLAND_MIN_MM)
}

/// What a 3D roughing leaves on the part at most [mm]: its steps and the
/// allowance. `cleared`: the intermediate levels cleared every step (no
/// ring piece left out) — steps of one intermediate level; else up to one
/// stepdown.
pub(crate) fn left_on_part_mm(job: &ToolpathJobSpec, cleared: bool) -> f64 {
    let sd = super::stepdown(job).max(0.2);
    let step = if cleared { (sd * STEP_LEVEL_SHARE).max(MIN_STEP_LEVEL_MM).min(sd) } else { sd };
    step + allowance(job)
}

/// Extent of the body in `brep` (world) [mm].
pub(crate) fn part_bounds(brep: &std::path::Path) -> Option<crate::geometry::bounding_box::Aabb> {
    let tris = crate::cam::threed_finishing::top_map::brep_triangles(brep)?;
    tris.iter().flatten().flatten().fold(None, |b: Option<crate::geometry::bounding_box::Aabb>, p| {
        Some(b.map_or(crate::geometry::bounding_box::Aabb { min: *p, max: *p }, |b| crate::geometry::bounding_box::Aabb {
            min: b.min.min(*p),
            max: b.max.max(*p),
        }))
    })
}

/// Area and depth the operation asks for, in the job: `part` is the extent
/// of the whole part, `limit` the depth below the stock top the cutter goes
/// to at most [mm] (0: no limit).
pub(crate) fn set_region(
    job: &mut ToolpathJobSpec,
    region: crate::cam::operations::RoughRegion,
    part: Option<crate::geometry::bounding_box::Aabb>,
    limit: f64,
) {
    job.feature_bound_region = region.is_feature_only(job.feature.kind);
    if let Some(part) = part.filter(|_| region == crate::cam::operations::RoughRegion::Part) {
        job.feature.bounds = Some(part);
    }
    let a = allowance(job);
    if let (Some(b), Some(stock)) = (job.feature.bounds.as_mut(), job.stock_aabb) {
        if limit > 0.0 {
            // The last level lies the allowance above the floor.
            b.min.z = b.min.z.max(stock.max.z - limit - a);
            b.max.z = b.max.z.max(b.min.z);
        }
    }
}

/// Did the 3D roughing path clear every step (no note about pieces left)?
pub(crate) fn steps_cleared(tp: &crate::cam::toolpath::Toolpath) -> bool {
    !tp.notes.iter().any(|n| crate::i18n::starts_with_key(n, "rough3d.steps_left") || crate::i18n::starts_with_key(n, "rough3d.narrow_left"))
}

/// Roughing cutter for a 3D roughing `depth` deep (stock top to the lowest
/// point): flat end mills and bull noses, the largest that reaches the depth
/// (one for the work material first);
/// without one the one that reaches deepest. Ball noses only when nothing
/// else is there; face mills (short, wide) are never picked.
pub(crate) fn pick_tool(tools: &[crate::cam::tool::CuttingToolSpec], depth: f64) -> Option<&crate::cam::tool::CuttingToolSpec> {
    use crate::cam::tool::ToolKind as K;
    let rank = |t: &crate::cam::tool::CuttingToolSpec| match t.kind.normalize(t.corner_radius) {
        K::EndMill | K::BullNose => Some(0),
        K::BallMill => Some(1),
        _ => None,
    };
    for r in [0, 1] {
        let pool: Vec<&crate::cam::tool::CuttingToolSpec> =
            tools.iter().filter(|t| t.diameter > 0.0 && rank(t) == Some(r)).collect();
        let reaching = pool
            .iter()
            .copied()
            .filter(|t| t.reach_depth() + 1e-6 >= depth)
            .max_by(|a, b| crate::cam::tool::by_work(a, b).then(a.diameter.total_cmp(&b.diameter)).then(b.id.0.cmp(&a.id.0)));
        // Equal tools: the lowest id, whatever order the list has.
        if let Some(t) = reaching.or_else(|| {
            pool.iter().copied().max_by(|a, b| a.reach_depth().total_cmp(&b.reach_depth()).then(b.id.0.cmp(&a.id.0)))
        }) {
            return Some(t);
        }
    }
    None
}

/// Levels from the stock top `z_top` down to `z_final` (local, above the
/// floor), one stepdown `sd` apart; the last one is `z_final`. `extra`:
/// heights of flat faces plus the allowance — a level each, so no stock
/// thicker than the allowance stays on a flat (the levels below them follow
/// one stepdown apart again).
pub(crate) fn levels(z_top: f64, z_final: f64, sd: f64, extra: &[f64]) -> Vec<f64> {
    let mut stops: Vec<f64> =
        extra.iter().copied().filter(|e| *e > z_final + 1e-3 && *e < z_top - 1e-3).collect();
    stops.push(z_final);
    stops.sort_by(|a, b| b.total_cmp(a));
    stops.dedup_by(|a, b| (*a - *b).abs() < 0.05);
    let mut out = vec![z_top];
    let mut z = z_top;
    for stop in stops {
        while z - sd > stop + 1e-6 {
            z -= sd;
            out.push(z);
        }
        if z > stop + 1e-6 {
            z = stop;
            out.push(z);
        }
    }
    out
}

/// World heights of the horizontal flat faces of the body (top faces and
/// undersides alike).
fn flat_heights(brep: &std::path::Path) -> Vec<f64> {
    let Ok(samples) = crate::cad::occt_cyl::brep_face_normal_samples(brep, 0.25) else {
        return Vec::new();
    };
    let mut faces: std::collections::BTreeMap<i32, (bool, f64, f64)> = std::collections::BTreeMap::new();
    for s in &samples {
        let e = faces.entry(s.face_index).or_insert((true, f64::INFINITY, f64::NEG_INFINITY));
        e.0 &= s.normal.normalize_or_zero().z.abs() > 0.999;
        e.1 = e.1.min(s.point.z);
        e.2 = e.2.max(s.point.z);
    }
    faces.values().filter(|(flat, lo, hi)| *flat && hi - lo < 1e-3).map(|(_, lo, _)| *lo).collect()
}

/// Region of one horizontal section of the body at world height `z`
/// (even-odd over the closed loops; outer rings CCW, holes CW), and whether
/// it is whole.
///
/// The edges of a part from an inexact CAD system lie apart by more than the
/// pieces of a section are joined over (up to 1 mm on a real part). The loop
/// that did not close was left out: without an outline the cutter went into
/// the part, without a hole its inside stayed full. The section then comes
/// from the calculation mesh.
#[cfg(test)]
fn section_region(brep: &std::path::Path, z: f64) -> (Vec<Ring>, bool) {
    sections_of(brep)(z)
}

/// [`section_region`] of one body at many heights. Every 3D operation asks
/// for the same ones: they are kept by the body's content.
fn sections_of(brep: &std::path::Path) -> impl Fn(f64) -> (Vec<Ring>, bool) + '_ {
    const KEPT: usize = 4096;
    type Kept = std::collections::HashMap<(blake3::Hash, u64), (Vec<Ring>, bool)>;
    static MADE: std::sync::Mutex<Option<Kept>> = std::sync::Mutex::new(None);
    let content = std::fs::read(brep).ok().map(|b| blake3::hash(&b));
    move |z| {
        let Some(key) = content.map(|c| (c, z.to_bits())) else {
            return cut_region(brep, z);
        };
        if let Some(r) = MADE.lock().ok().and_then(|m| m.as_ref()?.get(&key).cloned()) {
            return r;
        }
        let r = cut_region(brep, z);
        // A failed section is tried again the next time.
        if r.1
            && let Ok(mut m) = MADE.lock()
        {
            let m = m.get_or_insert_default();
            if m.len() >= KEPT {
                m.clear();
            }
            m.insert(key, r.clone());
        }
        r
    }
}

fn cut_region(brep: &std::path::Path, z: f64) -> (Vec<Ring>, bool) {
    let pieces = crate::cad::occt_cyl::brep_plane_section(brep, DVec3::new(0.0, 0.0, z), DVec3::Z, CHORD_TOL_MM);
    region_of(pieces.ok().map(|p| p.into_iter().map(|p| p.points).collect()), || crate::cad::calc_mesh::of_file(brep).ok()?.section(z))
}

/// [`section_region`] from the section's pieces (`None`: the kernel gave
/// none) and, where they do not close, the loops of the mesh.
fn region_of(pieces: Option<Vec<Vec<DVec3>>>, mesh: impl FnOnce() -> Option<Vec<Vec<DVec3>>>) -> (Vec<Ring>, bool) {
    let (mut loops, whole) = match pieces {
        Some(p) => {
            let (loops, dropped) = crate::cam::feature_recognition::contours::join_loops_told(p);
            (loops, dropped <= SECTION_LOST_MM)
        }
        None => (Vec::new(), false),
    };
    let from_mesh = if whole { None } else { mesh() };
    let whole = whole || from_mesh.is_some();
    if let Some(m) = from_mesh {
        loops = m;
    }
    let rings: Vec<Ring> = loops.iter().map(|l| l.iter().map(|p| (p.x, p.y)).collect::<Vec<_>>()).filter(|r| r.len() >= 3).collect();
    if rings.is_empty() {
        return (Vec::new(), whole);
    }
    (ad::from_paths64(&clipper2_rust::union_subjects_64(&ad::to_paths64(&rings), clipper2_rust::FillRule::EvenOdd)), whole)
}

/// Union of two regions (rings of any orientation read non-zero after
/// Clipper's output convention: outer CCW, holes CW).
fn union(a: &[Vec<(f64, f64)>], b: &[Vec<(f64, f64)>]) -> Vec<Vec<(f64, f64)>> {
    if a.is_empty() {
        return b.to_vec();
    }
    if b.is_empty() {
        return a.to_vec();
    }
    ad::from_paths64(&clipper2_rust::union_64(&ad::to_paths64(a), &ad::to_paths64(b), clipper2_rust::FillRule::NonZero))
}

/// Outer rings only (holes filled).
fn outers(rings: &[Vec<(f64, f64)>]) -> Vec<Vec<(f64, f64)>> {
    rings.iter().filter(|r| polygon::signed_area(r) > 0.0).cloned().collect()
}

/// A region (outer rings CCW, holes CW) as simple polygons without holes
/// whose union is the region: cut into horizontal slabs along a line through
/// the middle of each hole (it crosses the hole's inside, so no hole lies
/// whole in a slab). Without holes the outer rings as they are.
pub(crate) fn split_holes(region: &[Vec<(f64, f64)>]) -> Vec<Vec<(f64, f64)>> {
    let holes: Vec<&Vec<(f64, f64)>> = region.iter().filter(|r| polygon::signed_area(r) < 0.0).collect();
    if holes.is_empty() {
        return outers(region);
    }
    let (mut x0, mut y0, mut x1, mut y1) = (f64::MAX, f64::MAX, f64::MIN, f64::MIN);
    for &(x, y) in region.iter().flatten() {
        (x0, y0, x1, y1) = (x0.min(x), y0.min(y), x1.max(x), y1.max(y));
    }
    let mut cuts: Vec<f64> = holes
        .iter()
        .map(|h| {
            let (lo, hi) = h.iter().fold((f64::MAX, f64::MIN), |(lo, hi), p| (lo.min(p.1), hi.max(p.1)));
            0.5 * (lo + hi)
        })
        .collect();
    cuts.sort_by(f64::total_cmp);
    cuts.dedup_by(|a, b| (*a - *b).abs() < 1e-6);
    let mut edges = vec![y0 - 1.0];
    edges.extend(cuts);
    edges.push(y1 + 1.0);
    let mut out = Vec::new();
    for w in edges.windows(2) {
        let slab = vec![(x0 - 1.0, w[0]), (x1 + 1.0, w[0]), (x1 + 1.0, w[1]), (x0 - 1.0, w[1])];
        // A hole left whole in a piece (cannot happen, see above) is filled:
        // the safe side.
        out.extend(outers(&ad::intersect(region, &[slab])));
    }
    out
}

/// Silhouettes of the part above each of the world heights `at` (sampled
/// 0.01 above them, so a flat face exactly there — a pocket floor at a
/// level less the allowance — does not close the pocket): cumulative union
/// of sections from the top down. The
/// result is parallel to `at`; heights above the body give empty regions.
fn silhouettes(
    at: &[f64],
    z_lo: f64,
    section: &dyn Fn(f64) -> Vec<Vec<(f64, f64)>>,
    z_body_top: f64,
) -> Vec<Vec<Vec<(f64, f64)>>> {
    // Sample heights: the requested ones plus a grid between them.
    let mut samples: Vec<(f64, Option<usize>)> = Vec::new();
    for (i, &s) in at.iter().enumerate() {
        samples.push(((s + 0.01).max(z_lo + 0.01), Some(i)));
    }
    let mut z = z_body_top - 0.01;
    while z > z_lo + 0.01 {
        samples.push((z, None));
        z -= SAMPLE_STEP_MM;
    }
    samples.sort_by(|a, b| b.0.partial_cmp(&a.0).unwrap_or(std::cmp::Ordering::Equal));
    let mut out = vec![Vec::new(); at.len()];
    let mut acc: Vec<Vec<(f64, f64)>> = Vec::new();
    let mut last_z = f64::INFINITY;
    for (z, idx) in samples {
        if z < z_body_top && (last_z - z).abs() > 1e-4 {
            acc = union(&acc, &section(z));
            last_z = z;
        }
        if let Some(i) = idx {
            out[i] = acc.clone();
        }
    }
    out
}

/// The terrace regions of the levels `at` (local above `floor_z`): the
/// silhouette above each level less the allowance `a`, grown by `a`
/// (simplified; empty above the body).
fn terrace_regions(
    at: &[f64],
    floor_z: f64,
    a: f64,
    section: &dyn Fn(f64) -> Vec<Vec<(f64, f64)>>,
    z_body_top: f64,
) -> Vec<Vec<Ring>> {
    let world: Vec<f64> = at.iter().map(|l| floor_z + l - a).collect();
    silhouettes(&world, floor_z, section, z_body_top)
        .iter()
        .map(|s| {
            if s.is_empty() {
                return Vec::new();
            }
            let grown = ad::offset(s, a, true);
            ad::from_paths64(&clipper2_rust::simplify_paths(&ad::to_paths64(&grown), SIMPLIFY_MM * 10_000.0, true))
        })
        .collect()
}

/// A terrace region as obstacles (simple polygons) from `bottom` up to
/// `height` (local; `None`: from the floor).
fn terrace_obstacles(region: &[Ring], height: f64, bottom: Option<f64>, floor_z: f64) -> Vec<FacingObstaclePoly> {
    split_holes(region)
        .into_iter()
        .map(|ring| FacingObstaclePoly {
            name: t!("rough3d.terrace").into(),
            height,
            points_world: ring.iter().map(|&(x, y)| DVec3::new(x, y, floor_z)).collect(),
            bottom,
        })
        .collect()
}

/// Bottom of the band of the terrace of level `j` of `lv` (local, from the
/// top down): the level itself; the lowest one holds down to the floor.
fn band_bottom(lv: &[f64], j: usize) -> Option<f64> {
    (j + 1 < lv.len()).then(|| lv[j])
}

/// Terrace obstacles for the levels `lv` (local, from the stock top down;
/// `floor_z`: world height of local 0): obstacle k keeps the silhouette above
/// `lv[k+1] − a`, grown by `a`, off every level below `lv[k]`.
#[cfg(test)]
fn terraces(
    lv: &[f64],
    floor_z: f64,
    a: f64,
    section: &dyn Fn(f64) -> Vec<Vec<(f64, f64)>>,
    z_body_top: f64,
) -> Vec<FacingObstaclePoly> {
    if lv.len() < 2 {
        return Vec::new();
    }
    let regions = terrace_regions(&lv[1..], floor_z, a, section, z_body_top);
    regions.iter().enumerate().flat_map(|(k, s)| terrace_obstacles(s, lv[k], band_bottom(lv, k + 1), floor_z)).collect()
}

/// The levels `lv` (from the stock top down) with intermediate levels
/// between each two, at most `fine` apart; `true`: a level of `lv`.
pub(crate) fn with_intermediate(lv: &[f64], fine: f64) -> Vec<(f64, bool)> {
    let Some(&first) = lv.first() else {
        return Vec::new();
    };
    let mut out = vec![(first, true)];
    for w in lv.windows(2) {
        let gap = w[0] - w[1];
        let n = ((gap / fine) - 1e-6).ceil().max(1.0) as usize;
        for i in 1..n {
            out.push((w[0] - gap * i as f64 / n as f64, false));
        }
        out.push((w[1], true));
    }
    out
}

/// One intermediate level: world height, its terrace and the terrace of
/// the level below it (what that level left standing is the difference).
#[derive(Debug, Clone)]
pub(crate) struct StepLevel {
    pub z: f64,
    pub terrace: Vec<Ring>,
    pub below: Vec<Ring>,
}

/// A 3D roughing ready to generate.
pub(crate) struct Prepared {
    /// The clearing job; its obstacles are the terraces of every level,
    /// the intermediate ones included (the keep-out check of the whole path).
    pub job: ToolpathJobSpec,
    /// The terraces of the levels only (the adaptive clearing).
    pub coarse: Vec<FacingObstaclePoly>,
    /// Intermediate levels from the top down.
    pub steps: Vec<StepLevel>,
    /// World height of the stock top.
    pub stock_top: f64,
    /// Tool-centre region (world XY) of a free-form feature's roughing.
    pub centre_region: Option<Ring>,
}

/// The job the adaptive stock clearing runs for a 3D roughing: the stock
/// outline at the floor (lowest point of the marked surface) as boundary,
/// the terraces as obstacles, no other islands.
pub(crate) fn prepare(job: &ToolpathJobSpec) -> Result<Prepared, ToolpathGenError> {
    if job.approach.normalize_or_zero().dot(DVec3::Z) < 0.999 {
        return Err(ToolpathGenError::InvalidContour(t!("rough3d.vertical_only").into()));
    }
    let brep = match &job.brep_path {
        Some(p) if p.is_file() => p.clone(),
        _ => return Err(ToolpathGenError::InvalidContour(t!("rough3d.no_brep").into())),
    };
    let stock = job.stock_aabb.ok_or_else(|| ToolpathGenError::InvalidContour(t!("rough3d.no_stock").into()))?;
    let fb = job.feature.bounds.ok_or(ToolpathGenError::InvalidGeometry)?;
    let floor_z = fb.min.z.max(stock.min.z);
    if stock.max.z <= floor_z + 1e-3 {
        return Err(ToolpathGenError::EmptyPath);
    }
    let a = allowance(job);
    let extra: Vec<f64> = flat_heights(&brep).iter().map(|z| z - floor_z + a).collect();
    let sd = super::stepdown(job).max(0.2);
    let lv = levels(stock.max.z - floor_z, a, sd, &extra);
    let open_at = std::cell::Cell::new(None);
    let sections = sections_of(&brep);
    let section = |z: f64| {
        let (region, whole) = sections(z);
        if !whole {
            open_at.set(Some(z));
        }
        region
    };
    let lf = with_intermediate(&lv, (sd * STEP_LEVEL_SHARE).max(MIN_STEP_LEVEL_MM));
    let locals: Vec<f64> = lf.iter().skip(1).map(|l| l.0).collect();
    // regions[j − 1]: the terrace of level lf[j].
    // Stufenfräsen: above the top edge of the face the terrace there holds on,
    // so the stock on top of the part beside the face stays (2026-12-24).
    let face_top = if job.steps && job.feature_bound_region { fb.max.z - floor_z + a - 0.02 } else { f64::INFINITY };
    let locals: Vec<f64> = locals.into_iter().map(|l| l.min(face_top)).collect();
    let regions = terrace_regions(&locals, floor_z, a, &section, stock.max.z);
    // Unknown is not free.
    if let Some(z) = open_at.get() {
        return Err(ToolpathGenError::InvalidContour(t!("rough3d.outline_open", z = format!("{z:.2}")).into()));
    }
    // Closed by a bit more than the tool radius: a notch the tool cannot
    // enter is filled. The keep-out (terrace grown by the radius, mitred)
    // stays as it was, without the self-crossing loop the notch left in it
    // (a seam of the B-Rep sections: the clearing could not get around it).
    let close = super::tool_radius(job) + TERRACE_CLOSE_PAD_MM;
    let regions: Vec<Vec<Ring>> = regions
        .into_iter()
        .map(|t| if t.is_empty() { t } else { ad::offset(&ad::offset(&t, close, true), -close, true) })
        .collect();
    // Each terrace holds from its level up to the level above (a band):
    // below its level the larger terrace of the level below stands in. As
    // obstacles down to the floor the terraces of a steep wall stood almost
    // on top of each other, each grown on its own: their keep-outs crossed
    // by hundredths, the level cut pushed out of one stood in the next and
    // was refused (2026-12-09).
    let heights: Vec<f64> = lf.iter().map(|l| l.0).collect();
    let mut polys = Vec::new();
    for j in 1..lf.len() {
        polys.extend(terrace_obstacles(&regions[j - 1], lf[j - 1].0, band_bottom(&heights, j), floor_z));
    }
    let main: Vec<usize> = (0..lf.len()).filter(|&j| lf[j].1).collect();
    let main_heights: Vec<f64> = main.iter().map(|&j| heights[j]).collect();
    let mut coarse = Vec::new();
    for (i, w) in main.windows(2).enumerate() {
        coarse.extend(terrace_obstacles(&regions[w[1] - 1], lf[w[0]].0, band_bottom(&main_heights, i + 1), floor_z));
    }
    let mut steps = Vec::new();
    for j in 1..lf.len() {
        if lf[j].1 {
            continue;
        }
        let Some(low) = (j + 1..lf.len()).find(|&k| lf[k].1) else {
            continue;
        };
        if regions[low - 1].is_empty() {
            continue;
        }
        steps.push(StepLevel { z: floor_z + lf[j].0, terrace: regions[j - 1].clone(), below: regions[low - 1].clone() });
    }

    let mut j = job.clone();
    let mut centre_region = None;
    let (mut x0, mut y0, mut x1, mut y1) = (stock.min.x, stock.min.y, stock.max.x, stock.max.y);
    // Only the feature ([`set_region`]): above it, one tool radius beyond its
    // extent (a free-form surface always, accepted 2026-12-08); the rest of
    // the stock is other features' (facing, contour).
    if job.feature_bound_region {
        let r = job.tool.diameter * 0.5;
        x0 = x0.max(fb.min.x - r);
        y0 = y0.max(fb.min.y - r);
        x1 = x1.min(fb.max.x + r);
        y1 = y1.min(fb.max.y + r);
        if x1 - x0 < 1e-3 || y1 - y0 < 1e-3 {
            return Err(ToolpathGenError::EmptyPath);
        }
        centre_region = Some(vec![(x0, y0), (x1, y0), (x1, y1), (x0, y1)]);
        // The levels lead one radius beyond the boundary themselves.
        (x0, y0) = (x0.max(fb.min.x), y0.max(fb.min.y));
        (x1, y1) = (x1.min(fb.max.x), y1.min(fb.max.y));
        if x1 - x0 < 1e-3 || y1 - y0 < 1e-3 {
            return Err(ToolpathGenError::EmptyPath);
        }
        // Their region is the boundary below, not the extent with its depth.
        j.feature.bounds = Some(crate::geometry::bounding_box::Aabb {
            min: DVec3::new(x0, y0, floor_z),
            max: DVec3::new(x1, y1, floor_z),
        });
    }
    let mut outline = vec![(x0, y0), (x1, y0), (x1, y1), (x0, y1)];
    // Stufenfräsen: the outline of the face itself, not the box around it
    // (a face turned about the spindle, a triangle).
    if job.steps && job.feature_bound_region {
        if let Some(own) = face_in_box(&job.feature.boundary_polyline, &outline) {
            let r = job.tool.diameter * 0.5;
            let grown = ad::offset(std::slice::from_ref(&own), 1.5 * r, true);
            centre_region = centre_region.map(|c| largest(ad::intersect(&[c.clone()], &grown)).unwrap_or(c));
            outline = own;
        }
    }
    outline.push(outline[0]);
    j.feature.boundary_polyline = outline.into_iter().map(|(x, y)| DVec3::new(x, y, floor_z)).collect();
    j.feature.inner_boundary_polylines.clear();
    j.inner_void_mask.clear();
    j.islands.clear();
    j.feature.depth = 0.0;
    j.depth = 0.0;
    j.floor_allowance = a;
    j.finish = Default::default();
    // Without it the levels cleared the whole stock around a feature too
    // (found 2026-12-17: only the steps between them kept to it).
    j.feature_bound_region = job.feature_bound_region;
    j.approach = DVec3::Z;
    j.facing_obstacle_polys = polys;
    Ok(Prepared { job: j, coarse, steps, stock_top: stock.max.z, centre_region })
}

fn largest(rings: Vec<Ring>) -> Option<Ring> {
    rings
        .into_iter()
        .max_by(|a, b| polygon::signed_area(a).total_cmp(&polygon::signed_area(b)))
        .filter(|r| r.len() >= 3 && polygon::signed_area(r) > 0.0)
}

/// Outline of a face from above (counter-clockwise), cut to `limits`; `None`
/// for a face without an outline there.
fn face_in_box(boundary: &[DVec3], limits: &Ring) -> Option<Ring> {
    let mut ring: Ring = boundary.iter().map(|p| (p.x, p.y)).collect();
    ring.dedup_by(|a, b| (a.0 - b.0).plane_len(a.1 - b.1) < 1e-6);
    if ring.len() > 1 && (ring[0].0 - ring[ring.len() - 1].0).plane_len(ring[0].1 - ring[ring.len() - 1].1) < 1e-6 {
        ring.pop();
    }
    if ring.len() < 3 {
        return None;
    }
    if polygon::signed_area(&ring) < 0.0 {
        ring.reverse();
    }
    largest(ad::intersect(&[ring], std::slice::from_ref(limits))).filter(|r| polygon::signed_area(r) > 1.0)
}

/// Total area of a region (outer rings CCW, holes CW) [mm²].
fn area(region: &[Ring]) -> f64 {
    region.iter().map(|r| polygon::signed_area(r)).sum()
}

/// Tool-centre rings of one intermediate level, outermost first; the first
/// set touches nothing (the start beside the material). Around the terrace
/// at the radius (+ pad) and whole stepovers beyond it, out to where the
/// terrace below is covered; without a terrace of its own, inward from the
/// terrace below.
fn step_rings(terrace: &[Ring], below: &[Ring], r: f64, so: f64) -> Vec<Vec<Ring>> {
    const MAX_RINGS: usize = 400;
    let mut sets = Vec::new();
    if terrace.is_empty() {
        for k in 0..MAX_RINGS {
            let set = ad::offset(below, r + STEP_RING_PAD_MM - k as f64 * so, true);
            if set.is_empty() {
                break;
            }
            sets.push(set);
        }
        return sets;
    }
    let Some(k_out) = (1..MAX_RINGS).find(|&k| area(&ad::difference(below, &ad::offset(terrace, k as f64 * so, true))) < MIN_STEP_AREA_MM2)
    else {
        return sets;
    };
    for k in (0..=k_out).rev() {
        sets.push(ad::offset(terrace, r + STEP_RING_PAD_MM + k as f64 * so, true));
    }
    sets
}

/// Highest material of `hf` under a flat tool of radius `r` at world XY
/// `q` (centre and two rings of 16, as the engagement guard samples), or
/// `None` beside the field.
fn material_top(hf: &crate::cam::heightfield::HeightField, q: (f64, f64), r: f64) -> Option<f64> {
    let f = hf.world_tip_to_field(DVec3::new(q.0, q.1, 0.0));
    let mut top = hf.sample_z(f.x, f.y);
    for rr in [0.5 * r, r] {
        for k in 0..16 {
            let a = k as f64 * std::f64::consts::TAU / 16.0;
            if let Some(z) = hf.sample_z(f.x + rr * a.cos(), f.y + rr * a.sin()) {
                top = Some(top.map_or(z, |t: f64| t.max(z)));
            }
        }
    }
    top
}

/// Clears the steps of the levels (see the module notes): after the
/// adaptive clearing of the levels, on the same path. What stands is
/// followed in a height field of the stock (the path so far removed): a
/// ring point is cut where material stands above its level under the tool
/// (at most one stepdown — more, the levels left it, it stays); a piece is
/// entered by a straight descent where nothing stands under the tool (or
/// beside the stock with the entry clearance), from there horizontally.
/// The steps are looked for in a fine field (2026-12-15: 128 cells over a
/// 120 mm block hid every step narrower than 1.4 mm, silently — up to a
/// stepdown stood where the finishing counted on one intermediate level);
/// the entries must be free in the coarse one too, as the guard sees them.
/// Returns the number of ring pieces left out (no such entry close by).
pub(crate) fn clear_steps(p: &Prepared, b: &mut super::PathBuilder) -> usize {
    use crate::cam::heightfield::{HeightField, RemovalProfile};
    let job = &p.job;
    let Some(stock) = job.stock_aabb else {
        return 0;
    };
    if p.steps.is_empty() {
        return 0;
    }
    let r = super::tool_radius(job);
    let so = super::stepover(job).max(0.05).min(r);
    let sd = super::stepdown(job).max(0.2);
    let clearance = job.entry.outside_clearance_mm(job.tool.diameter);
    let retract = p.stock_top + super::clearance(job);
    let allowed = |q: (f64, f64)| p.centre_region.as_ref().is_none_or(|c| super::region::point_in_poly(q.0, q.1, c));
    let profile = RemovalProfile::from_tool(&job.tool);
    let mut hf = HeightField::from_stock(&crate::cam::stock::StockBox::from_aabb(stock, 0.0), 128);
    let (cx, cy) = hf.cell_size_xy();
    let cell = cx.max(cy);
    let size = stock.max - stock.min;
    let cells = ((size.x.max(size.y) / STEP_FIELD_CELL_MM).ceil() as usize).clamp(128, STEP_FIELD_MAX_CELLS);
    let mut fine = HeightField::from_stock_in_frame_cells(
        &crate::cam::stock::StockBox::from_aabb(stock, 0.0),
        cells,
        &crate::cam::cut_frame::CutFrame::from_approach(DVec3::ZERO, DVec3::Z),
    );
    let removal = |hf: &mut HeightField, pts: &[crate::cam::toolpath::ToolpathPoint]| {
        if pts.len() >= 2 {
            let (cx, cy) = hf.cell_size_xy();
            let tp = crate::cam::toolpath::Toolpath::new(crate::scene::object_id::ToolpathId(0), "", pts.to_vec());
            hf.apply_toolpath_append_with_profile_ex(&tp, 1.0, r, (0.5 * cx.max(cy)).max(0.1), profile, Some(DVec3::Z));
        }
    };
    removal(&mut hf, &b.points);
    removal(&mut fine, &b.points);
    // Footprint for "material to cut" and "free": the guard's (one cell
    // diagonal in from the rim) and the full disk.
    let (fx, fy) = fine.cell_size_xy();
    let shrink = fx.plane_len(fy);
    let mut left_out = 0;
    for st in &p.steps {
        let material = if st.terrace.is_empty() { st.below.clone() } else { ad::difference(&st.below, &st.terrace) };
        if area(&material) < MIN_STEP_AREA_MM2 {
            continue;
        }
        let z = st.z;
        // The part at this level: no tool centre within a radius of its
        // terrace (an entry run to a piece went straight through it).
        let part = if st.terrace.is_empty() { Vec::new() } else { ad::offset(&st.terrace, r + 0.02, true) };
        let off_part = |q: (f64, f64)| part.iter().filter(|ring| super::region::point_in_poly(q.0, q.1, ring)).count() % 2 == 0;
        let sets = step_rings(&st.terrace, &st.below, r, so);
        for set in sets.iter().skip(1) {
            for ring in set {
                if ring.len() < 3 {
                    continue;
                }
                // Climb milling: clockwise about the material inside.
                let mut ring: Ring = ring.iter().rev().copied().collect();
                ring.push(ring[0]);
                // Per point: 0 free, 1 to cut, 2 blocked (too much, or
                // outside the region).
                let state = |hf: &HeightField, q: (f64, f64)| -> u8 {
                    if !allowed(q) {
                        return 2;
                    }
                    match material_top(hf, q, (r - shrink).max(0.0)) {
                        Some(t) if t > z + sd + 1e-3 => 2,
                        Some(t) if t > z + 0.02 => 1,
                        _ => 0,
                    }
                };
                let st_pts: Vec<u8> = ring.iter().map(|q| state(&fine, *q)).collect();
                if !st_pts.contains(&1) {
                    continue;
                }
                // Pieces: maximal runs without a blocked point that cut
                // something; free points at their ends are kept (the entry
                // and exit beside the material).
                let mut pieces: Vec<Ring> = Vec::new();
                let mut cur: Ring = Vec::new();
                let mut cuts = false;
                for (q, s) in ring.iter().zip(&st_pts) {
                    if *s == 2 {
                        if cuts {
                            pieces.push(std::mem::take(&mut cur));
                        }
                        cur.clear();
                        cuts = false;
                        continue;
                    }
                    if *s == 0 && !cuts {
                        // Leading free points: only the last one stays.
                        cur.clear();
                    }
                    cur.push(*q);
                    if *s == 1 {
                        cuts = true;
                    } else if cuts {
                        pieces.push(std::mem::take(&mut cur));
                        cur.push(*q);
                        cuts = false;
                    }
                }
                if cuts {
                    pieces.push(cur);
                }
                for piece in pieces {
                    let q0 = piece[0];
                    // Entry: a straight descent where nothing stands (on
                    // the stock) or nothing within the entry clearance
                    // (beside it), then horizontally to the piece over
                    // cleared ground (at most one stepdown of material).
                    // A disk not wholly on the field may count as beside
                    // the stock for the guard (its coarser field): then the
                    // entry clearance holds too.
                    let on_field = |hf: &HeightField, e: (f64, f64)| {
                        let f = hf.world_tip_to_field(DVec3::new(e.0, e.1, 0.0));
                        (0..32).all(|k| {
                            let a = k as f64 * std::f64::consts::TAU / 32.0;
                            hf.sample_z(f.x + r * a.cos(), f.y + r * a.sin()).is_some()
                        })
                    };
                    let descent_ok = |hf: &HeightField, e: (f64, f64)| {
                        allowed(e)
                            && off_part(e)
                            // A cell wider than the disk: the guard's field
                            // resolves the edge of a cut differently.
                            && material_top(hf, e, r + cell).is_none_or(|t| t <= z + 1e-3)
                            && crate::cam::engagement_guard::straight_descent_free(hf, DVec3::new(e.0, e.1, z), r, clearance)
                            && (on_field(hf, e) || material_top(hf, e, r + clearance).is_none_or(|t| t <= z + 1e-3))
                    };
                    let path_ok = |hf: &HeightField, e: (f64, f64)| {
                        let l = (q0.0 - e.0).plane_len(q0.1 - e.1);
                        let n = (l / (0.5 * cell).max(0.1)).ceil().max(1.0) as usize;
                        (0..=n).all(|i| {
                            let t = i as f64 / n as f64;
                            let q = (e.0 + (q0.0 - e.0) * t, e.1 + (q0.1 - e.1) * t);
                            allowed(q)
                                && off_part(q)
                                && material_top(hf, q, (r - shrink).max(0.0)).is_none_or(|top| top <= z + sd)
                        })
                    };
                    let free_at = |e: (f64, f64)| descent_ok(&hf, e) && descent_ok(&fine, e);
                    let entry = if free_at(q0) {
                        Some(q0)
                    } else {
                        let reach = r + clearance + 2.0 * r;
                        let mut found = None;
                        let mut d = so;
                        'search: while d <= reach + 1e-9 {
                            for k in 0..24 {
                                let a = k as f64 * std::f64::consts::TAU / 24.0;
                                let e = (q0.0 + d * a.cos(), q0.1 + d * a.sin());
                                if free_at(e) && path_ok(&fine, e) {
                                    found = Some(e);
                                    break 'search;
                                }
                            }
                            d += so;
                        }
                        found
                    };
                    let Some(e) = entry else {
                        left_out += 1;
                        continue;
                    };
                    let frame = b.frame.clone();
                    let at = |q: (f64, f64), h: f64| frame.local(DVec3::new(q.0, q.1, h));
                    let start = b.points.len();
                    b.rapid_local(at(e, retract));
                    b.rapid_local(at(e, (z + 1.0).min(retract)));
                    // Beside the piece: down along the checked way to it
                    // (at most 1:4 where it is long enough) — the guard's
                    // field may still see a little material at the entry.
                    let (dx, dy) = (q0.0 - e.0, q0.1 - e.1);
                    let run = dx.plane_len(dy);
                    if run > 1e-6 {
                        let h = (z + 1.0).min(retract) - z;
                        let l = (ENTRY_RAMP_RUN * h).min(run);
                        b.feed_local(at((e.0 + dx * l / run, e.1 + dy * l / run), z));
                    } else {
                        b.feed_local(at(e, z));
                    }
                    for q in &piece {
                        b.feed_local(at(*q, z));
                    }
                    let last = *piece.last().unwrap_or(&e);
                    b.rapid_local(at(last, retract));
                    let emitted: Vec<_> = b.points[start..].to_vec();
                    removal(&mut hf, &emitted);
                    removal(&mut fine, &emitted);
                }
            }
        }
    }
    left_out
}

/// Smallest free-form obstacle kept [mm²]: below it a remnant of the
/// subtraction (tessellation, rounding) rather than part material.
const FREE_FORM_MIN_AREA_MM2: f64 = 1.0;

/// Part material above a planar face that none of the job's obstacles
/// covers (a free-form dome, a pin on its top: no recognized feature), as
/// polygonal obstacles over the face's plane. Facing, stock clearing and
/// adaptive clearing of the face keep off it like off a boss; without it
/// they cleared every level straight through it (refused by the part
/// check). The footprint is the silhouette of everything above the plane
/// (sections from the stock top down), less the islands and obstacle
/// polygons the job already has; slivers narrower than 1 mm and pieces
/// under [`FREE_FORM_MIN_AREA_MM2`] are dropped. Height: up to the stock
/// top (the tool never passes over it). A tilted approach takes the
/// triangles of the B-Rep instead of the sections (2026-12-25).
pub(crate) fn free_form_obstacles(job: &ToolpathJobSpec) -> Vec<FacingObstaclePoly> {
    if job.approach.normalize_or_zero().dot(DVec3::Z) < 0.999 {
        return tilted_free_form_obstacles(job, false);
    }
    let (Some(brep), Some(stock), Some(fb)) = (job.brep_path.as_ref(), job.stock_aabb, job.feature.bounds) else {
        return Vec::new();
    };
    if !brep.is_file() {
        return Vec::new();
    }
    let floor_z = fb.max.z;
    if stock.max.z <= floor_z + 0.05 {
        return Vec::new();
    }
    obstacles_over(job, &silhouette_above(brep, floor_z, stock), (floor_z, stock.max.z), t!("rough3d.free_form"))
}

/// What of the B-Rep stands above `floor_z` up to the top of `stock`, seen
/// from above. Unknown is not free: where a section cannot be made, the whole
/// stock counts as standing.
fn silhouette_above(brep: &std::path::Path, floor_z: f64, stock: crate::geometry::bounding_box::Aabb) -> Vec<Vec<(f64, f64)>> {
    let sections = sections_of(brep);
    let unknown = std::cell::Cell::new(false);
    let section = |z: f64| {
        let (region, whole) = sections(z);
        unknown.set(unknown.get() || !whole);
        region
    };
    let found = silhouettes(&[floor_z], floor_z, &section, stock.max.z).pop().unwrap_or_default();
    if unknown.get() {
        let (a, b) = (stock.min, stock.max);
        return vec![vec![(a.x, a.y), (b.x, a.y), (b.x, b.y), (a.x, b.y)]];
    }
    found
}

fn obstacles_over(job: &ToolpathJobSpec, sil: &[Vec<(f64, f64)>], (floor_z, top_z): (f64, f64), name: &str) -> Vec<FacingObstaclePoly> {
    if sil.is_empty() {
        return Vec::new();
    }
    uncovered(job, sil, (DVec3::X, DVec3::Y))
        .iter()
        .map(|ring| FacingObstaclePoly {
            name: name.into(),
            height: top_z - floor_z,
            points_world: ring.iter().map(|&(x, y)| DVec3::new(x, y, floor_z)).collect(),
            bottom: None,
        })
        .collect()
}

/// Silhouettes already made of a run's bodies: body, floor and stock top.
pub(crate) type Silhouettes = std::collections::HashMap<(crate::scene::object_id::BodyId, u64, u64), Vec<Vec<(f64, f64)>>>;

/// The other parts standing above a planar face that is cleared, as obstacles
/// like free-form material of its own body ([`free_form_obstacles`]): the
/// clearing of a low part reaches over the stock round it, where a higher part
/// may stand beside it. Without them that path was refused by the part check.
pub(crate) fn neighbour_obstacles(job: &ToolpathJobSpec, others: &[(crate::scene::object_id::BodyId, std::path::PathBuf)], made: &mut Silhouettes) -> Vec<FacingObstaclePoly> {
    let mut job = job.clone();
    let mut out = Vec::new();
    for (id, brep) in others.iter().filter(|o| o.0 != job.feature.body_id) {
        let found = if job.approach.normalize_or_zero().dot(DVec3::Z) < 0.999 {
            job.brep_path = Some(brep.clone());
            tilted_free_form_obstacles(&job, true)
        } else {
            let (Some(stock), Some(fb)) = (job.stock_aabb, job.feature.bounds) else { continue };
            let (floor, top) = (fb.max.z, stock.max.z);
            if top <= floor + 0.05 {
                continue;
            }
            let sil = made.entry((*id, floor.to_bits(), top.to_bits())).or_insert_with(|| silhouette_above(brep, floor, stock));
            obstacles_over(&job, &without_openings(&job, sil, (DVec3::X, DVec3::Y)), (floor, top), "")
        };
        // Known to the next ones, so none is listed twice.
        let named = found.into_iter().map(|p| FacingObstaclePoly { name: t!("rough3d.neighbour").into(), ..p });
        let from = out.len();
        out.extend(named);
        job.facing_obstacle_polys.extend(out[from..].iter().cloned());
    }
    out
}

/// [`free_form_obstacles`] along a tilted axis: the silhouette of the B-Rep's
/// triangles above the face's plane. Without triangles none, as before: the
/// part check judges the path.
fn tilted_free_form_obstacles(job: &ToolpathJobSpec, neighbour: bool) -> Vec<FacingObstaclePoly> {
    use crate::cam::material_side::{FACE_HEIGHT_EPS_MM, facing_geometry as fg};
    let a = job.approach.normalize_or_zero();
    let ring = &job.feature.boundary_polyline;
    let (Some(brep), Some(stock)) = (job.brep_path.as_ref(), job.stock_aabb) else {
        return Vec::new();
    };
    if a.length_squared() < 0.5 || ring.len() < 3 {
        return Vec::new();
    }
    let floor = ring.iter().map(|p| p.dot(a)).fold(f64::NEG_INFINITY, f64::max);
    let half = stock.size() * 0.5;
    let top = stock.center().dot(a) + half.dot(a.abs());
    if !floor.is_finite() || top <= floor + 0.05 {
        return Vec::new();
    }
    let Ok(mesh) = crate::cad::calc_mesh::of_file(brep) else {
        return Vec::new();
    };
    let u = a.any_orthonormal_vector();
    let v = a.cross(u);
    let above: Vec<Vec<(f64, f64)>> = mesh
        .triangles(glam::DMat4::IDENTITY)
        .filter(|t| t.iter().any(|p| p.dot(a) > floor + FACE_HEIGHT_EPS_MM))
        .filter_map(|t| {
            let part = fg::cut_polygon(&t, |p| p.dot(a) - floor - FACE_HEIGHT_EPS_MM);
            let mut r: Vec<(f64, f64)> = part.iter().map(|p| (p.dot(u), p.dot(v))).collect();
            let area = polygon::signed_area(&r);
            if area < 0.0 {
                r.reverse();
            }
            (r.len() >= 3 && area.abs() > 1e-6).then_some(r)
        })
        .collect();
    if above.is_empty() {
        return Vec::new();
    }
    let sil = ad::from_paths64(&clipper2_rust::union_subjects_64(&ad::to_paths64(&above), clipper2_rust::FillRule::NonZero));
    let sil = if neighbour { without_openings(job, &sil, (u, v)) } else { sil };
    uncovered(job, &sil, (u, v))
        .iter()
        .map(|ring| FacingObstaclePoly {
            name: t!("rough3d.free_form").into(),
            height: top - floor,
            points_world: ring.iter().map(|&(x, y)| u * x + v * y + a * floor).collect(),
            bottom: None,
        })
        .collect()
}

/// A neighbour's silhouette without its openings: its pockets and holes are its
/// own operations' to clear. The one the face itself stands in stays open.
fn without_openings(job: &ToolpathJobSpec, sil: &[Vec<(f64, f64)>], (u, v): (DVec3, DVec3)) -> Vec<Vec<(f64, f64)>> {
    let holds_face = |ring: &Vec<(f64, f64)>| job.feature.boundary_polyline.iter().any(|p| polygon::contains(ring, (p.dot(u), p.dot(v))));
    sil.iter().filter(|r| polygon::signed_area(r) > 0.0 || holds_face(r)).cloned().collect()
}

/// The parts of a silhouette (coordinates along `u` and `v`) none of the job's
/// obstacles covers, without holes.
fn uncovered(job: &ToolpathJobSpec, sil: &[Vec<(f64, f64)>], (u, v): (DVec3, DVec3)) -> Vec<Vec<(f64, f64)>> {
    let mut known: Vec<Vec<(f64, f64)>> = job
        .islands
        .iter()
        .filter(|i| i.radius > 0.0)
        .map(|i| {
            (0..72)
                .map(|k| {
                    let t = k as f64 * std::f64::consts::TAU / 72.0;
                    // Circumscribed: the polygon covers the whole circle.
                    let r = i.radius / (std::f64::consts::PI / 72.0).cos();
                    (i.center_world.dot(u) + r * t.cos(), i.center_world.dot(v) + r * t.sin())
                })
                .collect()
        })
        .collect();
    known.extend(
        job.facing_obstacle_polys
            .iter()
            .filter(|p| p.points_world.len() >= 3)
            .map(|p| p.points_world.iter().map(|q| (q.dot(u), q.dot(v))).collect::<Vec<_>>()),
    );
    let known = ad::offset(&known, 0.05, true);
    let rest = if known.is_empty() { sil.to_vec() } else { ad::difference(sil, &known) };
    // Opening: slivers along an obstacle's edge are no material of their own.
    let rest = ad::offset(&ad::offset(&rest, -0.5, true), 0.5, true);
    split_holes(&rest).into_iter().filter(|r| polygon::signed_area(r).abs() >= FREE_FORM_MIN_AREA_MM2).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn square(c: (f64, f64), h: f64) -> Vec<(f64, f64)> {
        vec![(c.0 - h, c.1 - h), (c.0 + h, c.1 - h), (c.0 + h, c.1 + h), (c.0 - h, c.1 + h)]
    }

    /// A body whose sections cannot be made: the whole stock stands.
    #[test]
    fn a_failed_section_leaves_nothing_free() {
        let dir = tempfile::tempdir().unwrap();
        let brep = dir.path().join("broken.brep");
        std::fs::write(&brep, "not a shape").unwrap();
        let stock = crate::geometry::bounding_box::Aabb { min: DVec3::new(0.0, 0.0, 0.0), max: DVec3::new(40.0, 30.0, 10.0) };
        for _ in 0..2 {
            assert!(!section_region(&brep, 5.0).1);
            let found = silhouette_above(&brep, 2.0, stock);
            assert_eq!(found, vec![vec![(0.0, 0.0), (40.0, 0.0), (40.0, 30.0), (0.0, 30.0)]]);
        }
    }

    #[test]
    fn levels_end_on_the_floor() {
        assert_eq!(levels(10.0, 0.5, 2.0, &[]), vec![10.0, 8.0, 6.0, 4.0, 2.0, 0.5]);
        assert_eq!(levels(4.5, 0.5, 2.0, &[]), vec![4.5, 2.5, 0.5]);
        // A flat at 6.7 (+ allowance): a level on it, then a stepdown apart.
        let lv = levels(10.0, 0.5, 2.0, &[7.2, 20.0, 0.2]);
        let want = [10.0, 8.0, 7.2, 5.2, 3.2, 1.2, 0.5];
        assert!(lv.len() == want.len() && lv.iter().zip(want).all(|(a, b)| (a - b).abs() < 1e-9), "{lv:?}");
    }

    /// A pyramid: the section shrinks upwards. Each terrace keeps the
    /// silhouette one level lower (less the allowance) plus the allowance.
    #[test]
    fn pyramid_terraces_grow_downwards() {
        // Body from z 0 to 10, half width 10 − z.
        let section = |z: f64| if (0.0..10.0).contains(&z) { vec![square((0.0, 0.0), 10.0 - z)] } else { Vec::new() };
        let lv = levels(12.0, 0.5, 2.0, &[]);
        let t = terraces(&lv, 0.0, 0.5, &section, 10.0);
        // Levels 12, 10, 8, 6, 4, 2, 0.5: terrace k from the silhouette at lv[k+1] − 0.5.
        assert_eq!(t.len(), lv.len() - 1);
        for (k, p) in t.iter().enumerate() {
            assert!((p.height - lv[k]).abs() < 1e-9);
            let s = (lv[k + 1] - 0.5 + 0.01).max(0.01);
            let want = 10.0 - s + 0.5;
            let half = p.points_world.iter().map(|q| q.x.abs().max(q.y.abs())).fold(0.0, f64::max);
            assert!((half - want).abs() < 0.05, "terrace {k}: half width {half}, want {want}");
        }
    }

    /// An overhang (wider at the top) stays in every lower silhouette.
    #[test]
    fn overhang_is_kept_below() {
        let section = |z: f64| match z {
            z if (5.0..10.0).contains(&z) => vec![square((0.0, 0.0), 8.0)],
            z if (0.0..5.0).contains(&z) => vec![square((0.0, 0.0), 2.0)],
            _ => Vec::new(),
        };
        let sil = silhouettes(&[7.0, 3.0, 1.0], 0.0, &section, 10.0);
        for s in &sil {
            let a: f64 = s.iter().map(|r| polygon::signed_area(r)).sum();
            assert!((a - 256.0).abs() < 1.0, "area {a}");
        }
    }

    /// A ring section (pocket open from above) stays a hole; a roof over it
    /// fills it.
    #[test]
    fn open_pockets_stay_holes() {
        let section = |z: f64| {
            if (0.0..5.0).contains(&z) {
                let mut inner = square((0.0, 0.0), 3.0);
                inner.reverse();
                vec![square((0.0, 0.0), 6.0), inner]
            } else {
                Vec::new()
            }
        };
        let sil = silhouettes(&[2.0], 0.0, &section, 5.0);
        let a: f64 = sil[0].iter().map(|r| polygon::signed_area(r)).sum();
        assert!((a - (144.0 - 36.0)).abs() < 1.0, "area {a}");
        // The same with a solid roof from 5 to 6: filled.
        let roofed = |z: f64| if (5.0..6.0).contains(&z) { vec![square((0.0, 0.0), 6.0)] } else { section(z) };
        let sil = silhouettes(&[2.0], 0.0, &roofed, 6.0);
        let a: f64 = sil[0].iter().map(|r| polygon::signed_area(r)).sum();
        assert!((a - 144.0).abs() < 1.0, "area {a}");
    }

    /// A square with two holes: simple pieces (no holes) whose union has the
    /// area of the region, none of them reaching into a hole.
    #[test]
    fn terrace_with_holes_splits_into_simple_pieces() {
        let mut h1 = square((-5.0, 3.0), 2.0);
        h1.reverse();
        let mut h2 = square((4.0, -4.0), 1.5);
        h2.reverse();
        let region = vec![square((0.0, 0.0), 10.0), h1, h2];
        let pieces = split_holes(&region);
        assert!(pieces.len() >= 3, "{}", pieces.len());
        let area: f64 = pieces.iter().map(|r| polygon::signed_area(r)).sum();
        assert!((area - (400.0 - 16.0 - 9.0)).abs() < 1e-6, "area {area}");
        assert!(pieces.iter().all(|r| polygon::signed_area(r) > 0.0));
        let inside = |p: (f64, f64)| pieces.iter().any(|r| super::super::region::point_in_poly(p.0, p.1, r));
        assert!(!inside((-5.0, 3.0)) && !inside((4.0, -4.0)) && inside((0.0, 0.0)) && inside((8.0, 8.0)));
    }

    /// Pieces of a square with a square hole, the outline open by `gap`.
    fn open_square(gap: f64) -> Vec<Vec<DVec3>> {
        let p = |x: f64, y: f64| DVec3::new(x, y, 5.0);
        vec![
            vec![p(0.0, 0.0), p(20.0, 0.0), p(20.0, 20.0)],
            vec![p(20.0 - gap, 20.0), p(0.0, 20.0), p(0.0, 0.0)],
            vec![p(5.0, 5.0), p(5.0, 15.0), p(15.0, 15.0), p(15.0, 5.0), p(5.0, 5.0)],
        ]
    }

    fn area_of(r: &[Ring]) -> f64 {
        r.iter().map(|r| polygon::signed_area(r)).sum()
    }

    /// An outline that does not close is never left out (a real part with
    /// edges 0.1 to 1 mm apart: the cutter was sent into the part): the mesh
    /// gives the section, and without it the section counts as not whole.
    #[test]
    fn an_open_outline_comes_from_the_mesh() {
        // Within the joining distance: as before, the mesh is not asked.
        let (r, whole) = region_of(Some(open_square(0.005)), || panic!("not needed"));
        assert!(whole && (area_of(&r) - 300.0).abs() < 0.1, "{}", area_of(&r));
        let mesh = || Some(open_square(0.0)[2..].iter().cloned().chain([vec![DVec3::ZERO, DVec3::X * 20.0, DVec3::new(20.0, 20.0, 0.0), DVec3::Y * 20.0]]).collect());
        for pieces in [Some(open_square(0.1)), Some(open_square(1.0)), None] {
            let (r, whole) = region_of(pieces.clone(), mesh);
            assert!(whole && (area_of(&r) - 300.0).abs() < 0.1, "{}", area_of(&r));
            assert!(!region_of(pieces, || None).1);
        }
        // Nothing there (above the part).
        assert_eq!(region_of(None, || Some(Vec::new())), (Vec::new(), true));
    }

    /// The section of the mesh is that of the B-Rep, at every height of a
    /// part with bores, pockets and slopes.
    #[test]
    fn the_mesh_section_is_that_of_the_part() {
        use crate::cad::{kernel::OcctKernel, step_importer::StepImporter};
        let step = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/feature_gallery.step");
        let (doc, _) = StepImporter::new(OcctKernel::new()).import(&step, 0.2).unwrap();
        let body = &doc.bodies[0];
        let dir = tempfile::tempdir().unwrap();
        let brep = dir.path().join("part.brep");
        std::fs::write(&brep, body.occt_shape.brep_bytes()).unwrap();
        let bb = body.bounding_box.unwrap();
        let mesh = crate::cad::calc_mesh::of_file(&brep).unwrap();
        let mut z = bb.min.z + 0.137;
        let mut n = 0;
        while z < bb.max.z {
            let (exact, whole) = section_region(&brep, z);
            let (of_mesh, _) = region_of(None, || mesh.section(z));
            assert!(whole, "{z}");
            let off = area_of(&ad::difference(&exact, &of_mesh)) + area_of(&ad::difference(&of_mesh, &exact));
            assert!(area_of(&exact) > 100.0 && off < 0.002 * area_of(&exact), "z {z:.3}: {off:.3} of {:.1} mm²", area_of(&exact));
            z += 0.61;
            n += 1;
        }
        assert!(n > 20, "{n}");
    }

    /// A 3D roughing job with an Ø10 end mill on the body in `brep`
    /// (`bounds`) out of `stock`.
    fn job_for(brep: &std::path::Path, bounds: crate::geometry::bounding_box::Aabb, stock: crate::geometry::bounding_box::Aabb) -> ToolpathJobSpec {
        use crate::cam::feature::{DimensionOrigin, FeatureKind};
        use crate::cam::operations::{LeadStrategy, OperationKind, RoughFinish};
        use crate::cam::tool::{CuttingToolSpec, ToolKind};
        use crate::cam::toolpath_job::FeatureJobSnapshot;
        use crate::scene::object_id::{BodyId, FeatureId, OperationId, ToolId};
        let mut tool = CuttingToolSpec::end_mill(ToolId(1), "EM10", 10.0);
        tool.kind = ToolKind::EndMill;
        tool.flute_length = 30.0;
        tool.overall_length = 80.0;
        ToolpathJobSpec {
            adaptive_profile: false,
            helix_bore: false,
            cutter_comp: false,
            rest_finish: false,
            pencil: false,
            corners: None,
            rows: Default::default(),
            tool_anyway: None,
            start_depth: None,
            dogbone: false,
            tabs: None,
            entry: Default::default(),
            operation_id: OperationId(1),
            operation_kind: OperationKind::ThreeDRoughing,
            rough_finish: RoughFinish::Rough,
            feature: FeatureJobSnapshot {
                follow_lines: false,
                laid_on: false,
                cut_region: None,
                inner_contour: false,
                feature_id: FeatureId(1),
                kind: FeatureKind::Other,
                body_id: BodyId(1),
                face_ids: vec![],
                edge_ids: vec![],
                bounds: Some(bounds),
                position: DVec3::new(0.0, 0.0, 20.0),
                orientation: DVec3::Z,
                primary: 40.0,
                secondary: 40.0,
                depth: 20.0,
                hole_kind: Default::default(),
                hole_steps: vec![],
                boundary_polyline: vec![],
                inner_boundary_polylines: vec![],
                dimension_origin: DimensionOrigin::ExplicitUser,
                imported_dimension_origin: DimensionOrigin::Unknown,
                outer_part_contour: false,
                chamfer: None,
                open_side_entries: Vec::new(),
                material_top_axis: None,
                cleared_top_axis: None,
            },
            tool_id: ToolId(1),
            tool,
            setup_id: None,
            wcs: Default::default(),
            stock_round: None,
            floor_allowance: DEFAULT_ALLOWANCE_MM,
            finish: Default::default(),
            stock_aabb: Some(stock),
            depth: 0.0,
            clearance: 5.0,
            stepdown: 3.0,
            stepover: 2.0,
            feed_rate: 1000.0,
            spindle_rpm: 5000.0,
            approach: DVec3::Z,
            lead_in: LeadStrategy::None,
            lead_out: LeadStrategy::None,
            islands: vec![],
            inner_void_mask: vec![],
            feature_bound_region: false,
            steps: false,
            facing_obstacle_polys: vec![],
            brep_path: Some(brep.to_path_buf()),
            plasma: None,
            threed_finish: None,
            face_floor_at_plane: false,
            geometry_snapshot: None,
            face_pattern: Default::default(),
            relief: None,
            face_rough_job: None,
            chamfer: Default::default(),
            thread: Default::default(),
            stock_solid: None,
            wrap: None,
        }
    }

    /// A sphere R20 about the origin, its upper half marked: roughed from the
    /// stock top down to the equator plus the allowance, never closer to the
    /// sphere than the allowance, and close to it on the last level.
    #[test]
    fn sphere_roughed_in_terraces() {
        use crate::cam::toolpath::MotionType;
        use crate::geometry::bounding_box::Aabb;
        use crate::scene::object_id::ToolpathId;
        let dir = tempfile::tempdir().unwrap();
        let brep = dir.path().join("sphere.brep");
        assert!(crate::cad::occt_cyl::write_sphere_solid_brep(&brep, DVec3::ZERO, 20.0));
        let job = job_for(
            &brep,
            Aabb { min: DVec3::new(-20.0, -20.0, 0.0), max: DVec3::new(20.0, 20.0, 20.0) },
            Aabb { min: DVec3::new(-30.0, -30.0, -20.0), max: DVec3::new(30.0, 30.0, 22.0) },
        );
        let tp = super::super::generate(&job, ToolpathId(1)).expect("3D roughing path");
        let feeds: Vec<DVec3> = tp.points.iter().filter(|p| p.motion == MotionType::Feed).map(|p| p.position).collect();
        assert!(feeds.len() > 50, "{} feed points", feeds.len());
        let (r, a) = (5.0, DEFAULT_ALLOWANCE_MM);
        // Sphere radius at height z (largest of the part at or above z).
        let rs = |z: f64| if z >= 20.0 { 0.0 } else { (400.0 - z.max(0.0).powi(2)).sqrt() };
        let z_min = feeds.iter().map(|p| p.z).fold(f64::INFINITY, f64::min);
        assert!((z_min - a).abs() < 0.02, "deepest level {z_min}");
        let mut closest = f64::INFINITY;
        for p in &feeds {
            let gap = p.truncate().length() - r - rs(p.z);
            // Above the sphere top (the steps there): the flat end mill's
            // distance in space, horizontal beside the sphere.
            let gap = if p.z >= 20.0 { (p.truncate().length() - r).max(0.0).plane_len(p.z) - 20.0 } else { gap };
            assert!(gap >= a - 0.15, "tool at {p:?} {gap:.3} mm off the sphere");
            if p.z < a + 0.01 {
                closest = closest.min(gap);
            }
        }
        assert!(closest < a + 1.0, "last level stays {closest:.2} mm off the part");
        // Levels: from the stock top one stepdown apart.
        let mut zs: Vec<i64> = feeds.iter().map(|p| (p.z * 100.0).round() as i64).collect();
        zs.sort();
        zs.dedup();
        for want in [19.0, 16.0, 13.0, 10.0, 7.0, 4.0, 1.0] {
            assert!(zs.contains(&((want * 100.0) as i64)), "level {want} missing: {zs:?}");
        }
    }

    /// Steps (accepted 2026-12-08): on the sphere (stepdown 3) the levels
    /// alone leave steps of up to 3 mm; the intermediate levels (1 mm apart)
    /// clear them. Simulated on a height field: where the sphere is at most
    /// 45° steep, at most one intermediate step plus the allowance stands
    /// above it.
    #[test]
    fn sphere_steps_cleared_between_the_levels() {
        use crate::cam::heightfield::{HeightField, RemovalProfile};
        use crate::geometry::bounding_box::Aabb;
        use crate::scene::object_id::ToolpathId;
        let dir = tempfile::tempdir().unwrap();
        let brep = dir.path().join("sphere.brep");
        assert!(crate::cad::occt_cyl::write_sphere_solid_brep(&brep, DVec3::ZERO, 20.0));
        let stock = Aabb { min: DVec3::new(-30.0, -30.0, -20.0), max: DVec3::new(30.0, 30.0, 22.0) };
        let job = job_for(&brep, Aabb { min: DVec3::new(-20.0, -20.0, 0.0), max: DVec3::new(20.0, 20.0, 20.0) }, stock);
        assert!((super::super::stepdown(&job) - 3.0).abs() < 1e-9);
        let tp = super::super::generate(&job, ToolpathId(1)).expect("3D roughing path");
        let mut hf = HeightField::from_stock(&crate::cam::stock::StockBox::from_aabb(stock, 0.0), 128);
        hf.apply_toolpath_append_with_profile_ex(&tp, 1.0, 5.0, 0.2, RemovalProfile::FlatEnd, Some(DVec3::Z));
        let mut worst: f64 = 0.0;
        for i in -14..=14 {
            for j in -14..=14 {
                let (x, y) = (i as f64, j as f64);
                let rho = x.plane_len(y);
                if rho > 14.0 {
                    continue;
                }
                let f = hf.world_tip_to_field(DVec3::new(x, y, 0.0));
                let top = hf.sample_z(f.x, f.y).unwrap();
                worst = worst.max(top - (400.0 - rho * rho).sqrt());
            }
        }
        // 1 mm step + 0.5 allowance (at 45° the allowance stands 0.7 high)
        // + one cell of the field.
        assert!(worst < 2.2, "{worst:.2} mm above the sphere");
    }

    /// A large block with rounded edges (2026-12-15): the narrow steps at the
    /// rim of the top are cleared too (a field of 128 cells over the stock
    /// hid them — up to a whole stepdown stayed, without a note).
    #[test]
    fn narrow_steps_of_a_large_part_are_cleared() {
        use crate::cam::heightfield::{HeightField, RemovalProfile};
        use crate::geometry::bounding_box::Aabb;
        use crate::scene::object_id::ToolpathId;
        let dir = tempfile::tempdir().unwrap();
        let brep = dir.path().join("block.brep");
        opencascade::primitives::Shape::box_with_dimensions(160.0, 60.0, 30.0).fillet(10.0).write_brep_text(&brep).unwrap();
        let stock = Aabb { min: DVec3::new(-2.0, -2.0, 0.0), max: DVec3::new(162.0, 62.0, 32.0) };
        let job = job_for(&brep, Aabb { min: DVec3::new(0.0, 0.0, 0.0), max: DVec3::new(160.0, 60.0, 30.0) }, stock);
        let (sd, r) = (super::super::stepdown(&job), super::super::tool_radius(&job));
        let tp = super::super::generate(&job, ToolpathId(1)).expect("3D roughing path");
        assert!(steps_cleared(&tp), "{:?}", tp.notes);
        let frame = crate::cam::cut_frame::CutFrame::from_approach(DVec3::ZERO, DVec3::Z);
        let mut hf = HeightField::from_stock_in_frame_cells(&crate::cam::stock::StockBox::from_aabb(stock, 0.0), 820, &frame);
        hf.apply_toolpath_append_with_profile_ex(&tp, 1.0, r, 0.1, RemovalProfile::FlatEnd, Some(DVec3::Z));
        // Across the rounding of the long edges, at most 45° steep.
        let mut worst: f64 = 0.0;
        for x in [40.0, 80.0, 120.0] {
            for i in 0..=40 {
                let d = 3.0 + i as f64 * 0.2;
                let z = 20.0 + (100.0 - (10.0_f64 - d).max(0.0).powi(2)).sqrt();
                for y in [d, 60.0 - d] {
                    let f = hf.world_tip_to_field(DVec3::new(x, y, 0.0));
                    worst = worst.max(hf.sample_z(f.x, f.y).unwrap() - z);
                }
            }
        }
        // One intermediate step, the allowance (0.7 high at 45°) and a cell.
        let most = sd * STEP_LEVEL_SHARE + 0.71 + 0.3;
        assert!(worst < most, "{worst:.2} mm above the rounding, at most {most:.2}");
    }

    /// A block 60 × 60 × 20 with a pocket open from above (30 × 30, 12 deep):
    /// the pocket is roughed (from inside — no way in from outside) down to
    /// its floor plus the allowance, never closer to its walls or floor than
    /// the allowance; outside the block is roughed as before.
    #[test]
    fn open_pocket_is_roughed_from_inside() {
        use crate::cam::toolpath::MotionType;
        use crate::geometry::bounding_box::Aabb;
        use crate::scene::object_id::ToolpathId;
        use opencascade::primitives::Shape;
        let dir = tempfile::tempdir().unwrap();
        let brep = dir.path().join("pocket.brep");
        let block = Shape::box_from_corners(DVec3::new(-30.0, -30.0, 0.0), DVec3::new(30.0, 30.0, 20.0));
        let pocket = Shape::box_from_corners(DVec3::new(-15.0, -15.0, 8.0), DVec3::new(15.0, 15.0, 21.0));
        let part: Shape = block.subtract(&pocket).into();
        part.write_brep_text(&brep).unwrap();
        let job = job_for(
            &brep,
            Aabb { min: DVec3::new(-30.0, -30.0, 0.0), max: DVec3::new(30.0, 30.0, 20.0) },
            Aabb { min: DVec3::new(-40.0, -40.0, 0.0), max: DVec3::new(40.0, 40.0, 22.0) },
        );
        let tp = super::super::generate(&job, ToolpathId(1)).expect("3D roughing path");
        let (r, a) = (5.0, DEFAULT_ALLOWANCE_MM);
        let feeds: Vec<DVec3> = tp.points.iter().filter(|p| p.motion == MotionType::Feed).map(|p| p.position).collect();
        let in_pocket: Vec<DVec3> = feeds.iter().copied().filter(|p| p.x.abs() < 15.0 && p.y.abs() < 15.0).collect();
        assert!(in_pocket.len() > 20, "pocket not roughed: {} feed points inside", in_pocket.len());
        let z_min = in_pocket.iter().map(|p| p.z).fold(f64::INFINITY, f64::min);
        assert!((z_min - (8.0 + a)).abs() < 0.05, "pocket floor level {z_min}");
        for p in &feeds {
            // Inside the pocket's outline (as seen from above) the tool keeps
            // the allowance off the walls; elsewhere it stays above or
            // outside the block.
            let wall_gap = 15.0 - p.x.abs().max(p.y.abs()) - r;
            let outside_gap = DVec3::new((p.x.abs() - 30.0).max(0.0), (p.y.abs() - 30.0).max(0.0), 0.0).length() - r;
            let above = p.z >= 20.0 + a - 0.02;
            if p.x.abs().max(p.y.abs()) < 15.0 && p.z < 20.0 + a {
                assert!(wall_gap >= a - 0.15 && p.z >= 8.0 + a - 0.02, "in the pocket at {p:?}: wall gap {wall_gap:.3}");
            } else {
                assert!(above || outside_gap >= a - 0.15, "tool at {p:?} cuts the block");
            }
        }
    }
}


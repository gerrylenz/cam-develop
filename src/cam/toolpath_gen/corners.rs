//! Ecken nacharbeiten: the corners of a pocket or a contour a larger cutter
//! did not get into, with a smaller one. Where that is follows from the
//! outline and the cutters before: a place counts as cut when the small
//! cutter there lies within what one of them swept. Only the rest is run
//! along, from the inside out in steps of the wall finishing, and the tool
//! goes down where the larger one has been. Nothing here decides whether the
//! path may run: the entry guard, the part check and the material balance
//! judge it like every other.

use super::adaptive as ad;
use super::cam_region::{Ring, oriented};
use super::keepout::KeepOut;
use super::strategies as st;
use super::{PathBuilder, ToolpathGenError, cut_depth, stepdown, tool_radius};
use crate::cam::heightfield::HeightField;
use crate::cam::operations::OperationKind;
use crate::cam::toolpath::{MotionType, MoveRole};
use crate::cam::toolpath_job::{EarlierCut, ToolpathJobSpec};
use crate::geometry::polygon;
use crate::geometry::portable::PlaneLength;
use glam::DVec3;

type P = (f64, f64);

/// What the cutter before left counts from this much on [mm] (chords of
/// round walls, rounding of the offsets).
const TOL_MM: f64 = 0.03;
/// A run that takes nowhere more than this is left out [mm].
const WORTH_MM: f64 = 0.05;
/// A run starts and ends this far before and behind its corner [mm].
const LEAD_MM: f64 = 0.8;
/// Spacing of the places looked at along a ring [mm].
const SAMPLE_MM: f64 = 0.25;
/// The tool goes down this far inside what the larger one reached [mm].
const ENTRY_INSET_MM: f64 = 2.0;
/// Rings at most (acute corners).
const MAX_RINGS: usize = 400;

/// The outline an operation cuts along, in cut XY.
pub(crate) struct Outline {
    ring: Ring,
    /// The tool runs outside it (an outer contour), else inside.
    outside: bool,
    /// Kept farther away by this much (chords of a curved outer contour).
    sagitta: f64,
}

impl Outline {
    pub(crate) fn new(ring: Ring, outside: bool) -> Option<Self> {
        let ring = oriented(ring, true);
        let sagitta = if outside { st::polyline_max_sagitta(&ring) } else { 0.0 };
        (ring.len() >= 3).then_some(Self { ring, outside, sagitta })
    }

    /// Where the centre of a cutter may be that stays `d` off the outline
    /// (outer rings counter-clockwise, holes clockwise: the free side is
    /// always on the left, climb milling), without `taken`.
    fn centres(&self, d: f64, taken: &[Ring]) -> Vec<Ring> {
        let own = [self.ring.clone()];
        let rings = if self.outside {
            let grown = ad::offset(&own, d + self.sagitta, true);
            ad::difference(&[self.around()], &grown)
        } else {
            ad::offset(&own, -d, true)
        };
        if rings.is_empty() {
            return rings;
        }
        ad::difference(&rings, taken)
    }

    /// A frame round an outer contour, far beyond every cutter: its own edge
    /// counts as reached by all of them.
    fn around(&self) -> Ring {
        const FAR_MM: f64 = 500.0;
        let (x0, x1, y0, y1) = self.ring.iter().fold((f64::MAX, f64::MIN, f64::MAX, f64::MIN), |b, p| (b.0.min(p.0), b.1.max(p.0), b.2.min(p.1), b.3.max(p.1)));
        vec![(x0 - FAR_MM, y0 - FAR_MM), (x1 + FAR_MM, y0 - FAR_MM), (x1 + FAR_MM, y1 + FAR_MM), (x0 - FAR_MM, y1 + FAR_MM)]
    }

    /// Area a cutter of radius `small` takes that one of radius `large` left
    /// [mm²], obstacles not counted.
    pub(crate) fn left_for(&self, large: f64, small: f64) -> f64 {
        let swept = |r: f64| ad::offset(&self.centres(r, &[]), r, true);
        let left = ad::difference(&swept(small), &swept(large));
        super::cam_region::area(&left).max(0.0)
    }
}

/// Places a cutter of an earlier operation reached.
struct Reached {
    /// Its centres.
    centres: Vec<Ring>,
    /// The same, a little farther in: where the small one goes down.
    entry: Vec<Ring>,
    /// The small cutter lies within its sweep up to this far beside them.
    beside: f64,
}

fn inside(p: P, rings: &[Ring]) -> bool {
    rings.iter().filter(|r| super::region::point_in_poly(p.0, p.1, r)).count() % 2 == 1
}

/// The point of the region nearest to `p` (itself inside it).
fn nearest(p: P, rings: &[Ring]) -> Option<P> {
    if inside(p, rings) {
        return Some(p);
    }
    let mut best: Option<(f64, P)> = None;
    for r in rings {
        for i in 0..r.len() {
            let q = polygon::closest_on_segment(r[i], r[(i + 1) % r.len()], p);
            let d = (q.0 - p.0).plane_len(q.1 - p.1);
            if best.is_none_or(|b| d < b.0) {
                best = Some((d, q));
            }
        }
    }
    best.map(|b| b.1)
}

fn gap(a: P, b: P) -> f64 {
    (a.0 - b.0).plane_len(a.1 - b.1)
}

/// How far the small cutter at `p` reaches beyond all that was cut [mm].
fn beyond(p: P, reached: &[Reached]) -> f64 {
    reached.iter().map(|e| nearest(p, &e.centres).map_or(f64::INFINITY, |q| gap(p, q) - e.beside)).fold(f64::INFINITY, f64::min)
}

/// The way from `a` to `b` lies within what was cut.
fn way_is_free(a: P, b: P, reached: &[Reached]) -> bool {
    let n = (gap(a, b) / SAMPLE_MM).ceil().max(1.0) as usize;
    (0..=n).all(|i| {
        let t = i as f64 / n as f64;
        beyond((a.0 + (b.0 - a.0) * t, a.1 + (b.1 - a.1) * t), reached) <= TOL_MM
    })
}

/// One stretch along a ring that cuts.
struct Run {
    /// Number of the ring, 0 on the wall.
    level: usize,
    pts: Vec<P>,
    /// Where it takes the most.
    peak: P,
    /// How much that is, across [mm].
    most: f64,
    closed: bool,
}

/// The stretches of the closed `ring` where something was left.
fn runs_of(ring: &Ring, level: usize, reached: &[Reached], out: &mut Vec<Run>) {
    // Places along the ring: point, is it a corner of the ring, left there.
    let mut at: Vec<(P, bool, f64)> = Vec::new();
    for i in 0..ring.len() {
        let (a, b) = (ring[i], ring[(i + 1) % ring.len()]);
        let n = (gap(a, b) / SAMPLE_MM).ceil().max(1.0) as usize;
        for k in 0..n {
            let t = k as f64 / n as f64;
            let p = (a.0 + (b.0 - a.0) * t, a.1 + (b.1 - a.1) * t);
            at.push((p, k == 0, beyond(p, reached)));
        }
    }
    let n = at.len();
    let cuts = |i: usize| at[i % n].2 > TOL_MM;
    let peak = |i: &mut dyn Iterator<Item = usize>| i.map(|k| at[k % n]).max_by(|a, b| a.2.total_cmp(&b.2));
    let Some(start) = (0..n).find(|&i| !cuts(i)) else {
        // All round: nothing of it was cut before.
        if let Some(p) = peak(&mut (0..n)) {
            let mut pts: Vec<P> = at.iter().filter(|a| a.1).map(|a| a.0).collect();
            // From the place nearest to what is free already.
            let first = (0..pts.len()).min_by(|&a, &b| beyond(pts[a], reached).total_cmp(&beyond(pts[b], reached))).unwrap_or(0);
            pts.rotate_left(first);
            pts.push(pts[0]);
            out.push(Run { level, pts, peak: p.0, most: p.2, closed: true });
        }
        return;
    };
    let step = |i: usize| gap(at[i % n].0, at[(i + 1) % n].0);
    // Stretches as place numbers from `start` on, joined when their leads meet.
    let mut found: Vec<(usize, usize)> = Vec::new();
    let mut i = start;
    while i < start + n {
        if !cuts(i) {
            i += 1;
            continue;
        }
        let from = i;
        while i < start + n && cuts(i) {
            i += 1;
        }
        let between = found.last().map(|l| (l.1..from).map(step).sum::<f64>());
        match found.last_mut() {
            Some(l) if between.is_some_and(|b| b <= 2.0 * LEAD_MM) => l.1 = i - 1,
            _ => found.push((from, i - 1)),
        }
    }
    for (from, to) in found {
        let Some(top) = peak(&mut (from..=to)).filter(|p| p.2 > WORTH_MM) else { continue };
        let (mut a, mut b) = (from + n, to + n);
        let mut way = 0.0;
        while way < LEAD_MM && a > to + 1 && !cuts(a - 1) {
            a -= 1;
            way += step(a);
        }
        way = 0.0;
        while way < LEAD_MM && b + 1 < from + 2 * n && !cuts(b + 1) {
            way += step(b);
            b += 1;
        }
        let pts = (a..=b).filter(|&k| k == a || k == b || at[k % n].1).map(|k| at[k % n].0).collect();
        out.push(Run { level, pts, peak: top.0, most: top.2, closed: false });
    }
}

/// The runs of one corner together, each group from the inside out.
fn by_corner(runs: Vec<Run>, step: f64) -> Vec<Vec<Run>> {
    let near = 4.0 * step + 0.5;
    let touches = |p: P, r: &Run| r.pts.windows(2).any(|w| gap(polygon::closest_on_segment(w[0], w[1], p), p) <= near);
    let mut group: Vec<usize> = (0..runs.len()).collect();
    fn root(g: &[usize], mut i: usize) -> usize {
        while g[i] != i {
            i = g[i];
        }
        i
    }
    for i in 0..runs.len() {
        for j in 0..runs.len() {
            if runs[i].level == runs[j].level + 1 && touches(runs[i].peak, &runs[j]) {
                let (a, b) = (root(&group, i), root(&group, j));
                group[a.max(b)] = a.min(b);
            }
        }
    }
    let mut out: Vec<(usize, Vec<Run>)> = Vec::new();
    for (i, run) in runs.into_iter().enumerate() {
        let g = root(&group, i);
        match out.iter_mut().find(|o| o.0 == g) {
            Some(o) => o.1.push(run),
            None => out.push((g, vec![run])),
        }
    }
    out.into_iter()
        .map(|(_, mut r)| {
            r.sort_by(|a, b| b.level.cmp(&a.level));
            r
        })
        .collect()
}

/// An obstacle as a ring, its round ones from outside.
fn ring_of(k: &KeepOut) -> Ring {
    match k {
        KeepOut::Circle { cx, cy, r } => {
            let n = super::circle_steps(*r, std::f64::consts::TAU, 48);
            let r = r / (std::f64::consts::PI / n as f64).cos();
            (0..n).map(|i| (i as f64 * std::f64::consts::TAU / n as f64).sin_cos()).map(|(s, c)| (cx + r * c, cy + r * s)).collect()
        }
        KeepOut::Polygon { pts } => oriented(pts.clone(), true),
    }
}

/// The obstacles for a cutter of radius `r` that count at `z`.
fn obstacles(job: &ToolpathJobSpec, b: &PathBuilder, r: f64, z: f64) -> Vec<Ring> {
    let mut j = job.clone();
    j.tool.diameter = 2.0 * r;
    let all = super::keepout::keepouts_xy_heights(&j, b);
    let here = if job.operation_kind == OperationKind::PocketMilling {
        st::pocket_layer_keepouts(job, &all, z)
    } else {
        all.into_iter().map(|(k, _)| k).collect()
    };
    here.iter().map(ring_of).collect()
}

/// Outline of the job's feature in cut XY.
fn outline_of(job: &ToolpathJobSpec, b: &PathBuilder) -> Option<Outline> {
    let ring = job.feature.boundary_polyline.iter().map(|p| b.frame.local_xy(*p)).collect();
    Outline::new(ring, job.operation_kind == OperationKind::ContourMilling && !job.feature.inner_contour)
}

pub(crate) fn corner_pass(job: &ToolpathJobSpec, b: &mut PathBuilder, rest: Option<&HeightField>) -> Result<(), ToolpathGenError> {
    let refuse = |why: String| Err(ToolpathGenError::InvalidContour(why));
    let Some(corners) = job.corners.as_ref() else { return Err(ToolpathGenError::InvalidGeometry) };
    let r = tool_radius(job);
    let Some(smallest) = corners.earlier.iter().map(|e| e.radius).reduce(f64::min) else {
        return refuse(t!("toolpath_gen.corners_nothing_before").into());
    };
    if r > smallest - 1e-3 {
        return refuse(t!("toolpath_gen.corners_tool_not_smaller", d = format!("{:.1}", 2.0 * r), before = format!("{:.1}", 2.0 * smallest)));
    }
    let Some(outline) = outline_of(job, b) else {
        return refuse(t!("toolpath_gen.contour_line_missing").into());
    };
    // (An allowance for „Wand schlichten“ stays on the walls and islands.)
    let leave = corners.leave.max(0.0);
    let step = if job.finish.wall_step > 1e-3 { job.finish.wall_step } else { 0.1 * r };
    let (z_top, z_final, retract) = if st::uses_floor_origin_axial(job) {
        let (top, floor) = st::floor_origin_axial_range(job, b);
        (top, floor, st::floor_origin_retract(job, b))
    } else {
        let top = super::stock_overhang_local(job, &b.frame).max(0.0);
        (top, -cut_depth(job), st::retract_z_with_stock(job, top))
    };
    let tabs = match corners.tabs {
        Some(t) => st::tab_places(job, b, &t, smallest, z_final)?,
        None => Vec::new(),
    };

    // The corners for the obstacles that count at `z`.
    let plan = |b: &PathBuilder, z: f64| -> (Vec<Reached>, Vec<Vec<Run>>) {
        let mut reached: Vec<Reached> = corners
            .earlier
            .iter()
            .map(|e: &EarlierCut| {
                let taken = obstacles(job, b, e.radius + e.wall_left, z);
                let centres = outline.centres(e.radius + e.wall_left, &taken);
                let entry = if centres.is_empty() { Vec::new() } else { ad::offset(&centres, -ENTRY_INSET_MM, true) };
                Reached { centres, entry, beside: e.radius - r }
            })
            .collect();
        reached.sort_by(|a, c| c.beside.total_cmp(&a.beside));
        let taken = obstacles(job, b, r + leave, z);
        let mut runs = Vec::new();
        for level in 0..MAX_RINGS {
            let more = level as f64 * step;
            let taken = if taken.is_empty() { Vec::new() } else { ad::offset(&taken, more + st::ISLAND_CONTOUR_EPS_MM, true) };
            let before = runs.len();
            for ring in outline.centres(r + leave + more, &taken) {
                runs_of(&ring, level, &reached, &mut runs);
            }
            if runs.len() == before {
                break;
            }
        }
        (reached, by_corner(runs, step))
    };

    let lift = |b: &mut PathBuilder| {
        if let Some(p) = b.last_local().filter(|p| p.z < retract - 1e-9) {
            let exit = super::links::stock_exit_local_z(job, b, p.x, p.y, retract);
            if p.z < exit - 1e-9 {
                b.push_local_role(DVec3::new(p.x, p.y, exit), MotionType::Feed, MoveRole::Retract);
            }
            b.push_local_role(DVec3::new(p.x, p.y, retract), MotionType::Rapid, MoveRole::RapidTraverse);
        }
    };
    // Below the top of the highest place the runs touch.
    let (_, all) = plan(b, z_final);
    if all.is_empty() {
        return refuse(t!("toolpath_gen.corners_nothing_left", d = format!("{:.1}", 2.0 * smallest)));
    }
    let z_top = if st::uses_floor_origin_axial(job) {
        z_top
    } else {
        let pts: Vec<P> = all.iter().flatten().flat_map(|r| r.pts.iter().copied()).collect();
        // (A corner is narrower than the field's cells: what stands beside it
        // counts, rather a layer in air.)
        rest.and_then(|hf| {
            let (cx, cy) = hf.cell_size_xy();
            st::rest_top_under_ex(b, hf, &pts, r + 1.5 * cx.max(cy), outline.outside)
        }).map_or(z_top, |t| t.min(z_top).max(z_final))
    };
    let mut layers = vec![st::next_layer(z_top, stepdown(job), z_final)];
    while let Some(z) = layers.last().copied().filter(|z| (z - z_final).abs() > 1e-9) {
        layers.push(st::next_layer(z, stepdown(job), z_final));
    }
    // Layers with the same obstacles belong together.
    let key = |b: &PathBuilder, z: f64| obstacles(job, b, r, z).len();
    let mut from = 0;
    let (mut done, mut left, mut at_tab) = (0usize, 0usize, 0usize);
    while from < layers.len() {
        let same = key(b, layers[from]);
        let to = (from..layers.len()).take_while(|&i| key(b, layers[i]) == same).count() + from;
        let (reached, mut groups) = plan(b, layers[from]);
        // The next corner is the nearest one.
        let w = b.frame.local(job.wcs.origin);
        let mut here = b.last_local().map_or((w.x, w.y), |p| (p.x, p.y));
        while !groups.is_empty() {
            let i = (0..groups.len()).min_by(|&i, &j| gap(groups[i][0].peak, here).total_cmp(&gap(groups[j][0].peak, here))).unwrap_or(0);
            let group = groups.swap_remove(i);
            lift(b);
            let mut cut = false;
            for &z in &layers[from..to] {
                // Nothing stands there any more (an open side, a face milled
                // before): no cut in the air.
                if corners.material.as_deref().is_some_and(|hf| !meets_material(b, hf, &group, r, z)) {
                    continue;
                }
                let tab = |p: P| tabs.iter().any(|t| z < t.top - 1e-6 && gap(t.at, p) < t.reach + r);
                let mut last_level = usize::MAX;
                for run in &group {
                    if run.pts.windows(2).any(|w| {
                        let n = gap(w[0], w[1]).ceil().max(1.0) as usize;
                        (0..=n).any(|k| {
                            let t = k as f64 / n as f64;
                            tab((w[0].0 + (w[1].0 - w[0].0) * t, w[0].1 + (w[1].1 - w[0].1) * t))
                        })
                    }) {
                        at_tab += 1;
                        continue;
                    }
                    let start = run.pts[0];
                    let down = b.last_local().filter(|p| p.z < retract - 1e-9);
                    // Straight on: over free ground, or one step out from the
                    // ring just cut.
                    let on = down.filter(|p| (p.z - z).abs() < 1e-9).is_some_and(|p| {
                        let q = (p.x, p.y);
                        way_is_free(q, start, &reached) || (run.closed && last_level == run.level + 1 && gap(q, start) <= 2.0 * step)
                    });
                    if !on {
                        let Some(e) = entry_for(start, run.closed, &reached) else {
                            left += 1;
                            continue;
                        };
                        match down.filter(|p| p.z >= z - 1e-9 && way_is_free((p.x, p.y), e, &reached)) {
                            Some(p) => b.feed_local(DVec3::new(e.0, e.1, p.z)),
                            None => {
                                lift(b);
                                b.push_local_role(DVec3::new(e.0, e.1, retract), MotionType::Rapid, MoveRole::RapidTraverse);
                                let exit = super::links::stock_exit_local_z(job, b, e.0, e.1, retract);
                                if exit > z + 1e-9 && exit < retract - 1e-9 {
                                    b.push_local_role(DVec3::new(e.0, e.1, exit), MotionType::Rapid, MoveRole::Approach);
                                }
                            }
                        }
                        b.push_local_role(DVec3::new(e.0, e.1, z), MotionType::Feed, MoveRole::Plunge);
                    }
                    for q in &run.pts {
                        b.push_local_role(DVec3::new(q.0, q.1, z), MotionType::Feed, MoveRole::Cut);
                    }
                    last_level = run.level;
                    cut = true;
                }
            }
            if let Some(p) = b.last_local() {
                here = (p.x, p.y);
            }
            done += usize::from(cut);
        }
        from = to;
    }
    lift(b);
    if done == 0 && left == 0 && at_tab == 0 {
        return refuse(t!("toolpath_gen.corners_nothing_left", d = format!("{:.1}", 2.0 * smallest)));
    }
    if done == 0 {
        return refuse(t!("toolpath_gen.corners_no_way_in").into());
    }
    b.notes.push(t!("toolpath_gen.corners_done", n = done, before = format!("{:.1}", 2.0 * smallest), d = format!("{:.1}", 2.0 * r)));
    if left > 0 {
        b.notes.push(t!("toolpath_gen.corners_left", n = left));
    }
    if at_tab > 0 {
        b.notes.push(t!("toolpath_gen.corners_at_tab").into());
    }
    Ok(())
}

/// Something stands above `z` where these runs cut. Looked at under the
/// cutter, but not within a cell of its edge: there stands the wall. Where the
/// runs take less than the field shows, they count as cutting.
fn meets_material(b: &PathBuilder, hf: &HeightField, group: &[Run], r: f64, z: f64) -> bool {
    const ABOVE_MM: f64 = 0.02;
    let (cx, cy) = hf.cell_size_xy();
    let margin = cx.plane_len(cy);
    if group.iter().map(|g| g.most).fold(0.0, f64::max) < 2.0 * margin || r <= margin {
        return true;
    }
    group.iter().any(|g| {
        // (The peak of each ring and both legs beside it.)
        let n = g.pts.len();
        std::iter::once(g.peak).chain(g.pts[1..n.max(2) - 1].iter().copied()).any(|p| {
            [0.0, 0.5, 1.0].iter().any(|k| {
                (0..24).any(|i| {
                    let (s, c) = (i as f64 * std::f64::consts::TAU / 24.0).sin_cos();
                    let rr = k * (r - margin);
                    let f = hf.world_tip_to_field(b.frame.world(DVec3::new(p.0 + rr * c, p.1 + rr * s, 0.0)));
                    // (Beside the field: outside the stock.)
                    hf.sample_z(f.x, f.y).is_some_and(|h| b.frame.local(hf.field_point_to_world(DVec3::new(f.x, f.y, h))).z > z + ABOVE_MM)
                })
            })
        })
    })
}

/// Where the tool goes down for a run that starts at `start`: on ground the
/// larger cutter cleared, with a free way to the start. A ring nothing of
/// which was cut is come to across the rings inside it.
fn entry_for(start: P, closed: bool, reached: &[Reached]) -> Option<P> {
    reached.iter().flat_map(|e| [&e.entry, &e.centres]).filter_map(|rings| nearest(start, rings)).find(|e| closed || way_is_free(*e, start, reached))
}

#[cfg(test)]
mod tests {
    use super::super::tests::sample_job;
    use super::*;
    use crate::cam::feature::FeatureKind;
    use crate::cam::toolpath::Toolpath;
    use crate::cam::toolpath_job::CornerJob;
    use crate::scene::object_id::ToolpathId;
    use glam::dvec3;

    fn job(kind: OperationKind, ring: &[P], before: f64, d: f64) -> ToolpathJobSpec {
        let mut j = sample_job(kind, if kind == OperationKind::ContourMilling { FeatureKind::Contour } else { FeatureKind::Pocket });
        j.feature.boundary_polyline = ring.iter().map(|p| dvec3(p.0, p.1, if kind == OperationKind::ContourMilling { 10.0 } else { 2.0 })).collect();
        j.feature.position = j.feature.boundary_polyline[0];
        (j.tool.diameter, j.finish.wall_step) = (d, 0.05 * d);
        j.corners = Some(CornerJob { earlier: vec![EarlierCut { radius: 0.5 * before, wall_left: 0.0 }], ..Default::default() });
        j
    }

    fn cuts(tp: &Toolpath) -> Vec<(DVec3, DVec3)> {
        tp.points.windows(2).filter(|w| w[1].motion == MotionType::Feed).map(|w| (w[0].position, w[1].position)).collect()
    }

    /// Area the cuts of radius `r` on the floor level sweep.
    fn swept(tp: &Toolpath, r: f64, z: f64) -> Vec<Ring> {
        let mut out: Vec<Ring> = Vec::new();
        for (a, b) in cuts(tp).into_iter().filter(|(a, b)| (a.z - z).abs() < 1e-6 && (b.z - z).abs() < 1e-6) {
            let dot = |p: DVec3| ring_of(&KeepOut::Circle { cx: p.x, cy: p.y, r });
            let hull = super::super::region::convex_hull_xy(&[dot(a), dot(b)].concat());
            out.push(oriented(hull, true));
        }
        ad::difference(&out, &[])
    }

    const SQUARE: [P; 4] = [(0.0, 0.0), (40.0, 0.0), (40.0, 30.0), (0.0, 30.0)];

    /// A square pocket: four corners, all the larger cutter left is cut, no
    /// move through the walls, none along them.
    #[test]
    fn four_corners_of_a_pocket() {
        let j = job(OperationKind::PocketMilling, &SQUARE, 12.0, 5.0);
        let tp = super::super::generate(&j, ToolpathId(1)).unwrap();
        assert!(tp.notes.iter().any(|n| n.contains('4')), "{:?}", tp.notes);
        let low = tp.points.iter().map(|p| p.position.z).fold(f64::INFINITY, f64::min);
        let o = Outline::new(SQUARE.to_vec(), false).unwrap();
        let area = super::super::cam_region::area;
        let sweep = |r: f64| ad::offset(&o.centres(r, &[]), r, true);
        let left = ad::difference(&sweep(2.5), &sweep(6.0));
        assert!((area(&left) - 4.0 * (36.0 - 6.25) * (1.0 - std::f64::consts::FRAC_PI_4)).abs() < 0.3, "{}", area(&left));
        let cut = swept(&tp, 2.5, low);
        assert!(area(&ad::difference(&left, &cut)) < 0.05, "left {}", area(&ad::difference(&left, &cut)));
        // (The discs of `swept` are drawn from outside.)
        let out = ad::difference(&cut, &[ad::offset(&[SQUARE.to_vec()], 0.02, false)].concat());
        assert!(area(&out) < 0.01, "through a wall: {}", area(&out));
        // Only the corners: the middle of every wall stays untouched.
        for m in [(20.0, 0.0), (40.0, 15.0), (20.0, 30.0), (0.0, 15.0)] {
            assert!(tp.points.iter().all(|p| gap((p.position.x, p.position.y), m) > 4.0), "at {m:?}");
        }
        // Every layer at most the stepdown.
        let mut z: Vec<f64> = tp.points.windows(2).filter(|w| w[1].role == MoveRole::Plunge).map(|w| w[1].position.z).collect();
        z.sort_by(f64::total_cmp);
        assert!(z.windows(2).all(|w| w[1] - w[0] <= j.stepdown + 1e-9), "{z:?}");
    }

    /// An L as outer contour: only its inner corner.
    #[test]
    fn the_inner_corner_of_an_outer_contour() {
        let l = [(0.0, 0.0), (60.0, 0.0), (60.0, 20.0), (20.0, 20.0), (20.0, 50.0), (0.0, 50.0)];
        let j = job(OperationKind::ContourMilling, &l, 12.0, 6.0);
        let tp = super::super::generate(&j, ToolpathId(1)).unwrap();
        for (a, b) in cuts(&tp) {
            for p in [a, b] {
                assert!(gap((p.x, p.y), (20.0, 20.0)) < 14.0, "{p:?} is not at the corner");
            }
        }
        let cut = swept(&tp, 3.0, tp.points.iter().map(|p| p.position.z).fold(f64::INFINITY, f64::min));
        let area = super::super::cam_region::area;
        assert!(area(&ad::intersect(&cut, &[l.to_vec()])) < 0.05, "into the part");
        // The tool stands in the corner.
        assert!(tp.points.iter().any(|p| gap((p.position.x, p.position.y), (23.0, 23.0)) < 0.05));
    }

    /// A corner rounder than the larger cutter, a cutter that is not smaller,
    /// nothing before: each refused with its reason.
    #[test]
    fn nothing_to_rework_is_said() {
        let round: Vec<P> = [(34.0, 24.0, 0.0), (6.0, 24.0, 90.0), (6.0, 6.0, 180.0), (34.0, 6.0, 270.0)]
            .iter()
            .flat_map(|(x, y, a)| (0..=24).map(move |i| (f64::to_radians(a + 90.0 * i as f64 / 24.0)).sin_cos()).map(move |(s, c)| (x + 6.0 * c, y + 6.0 * s)))
            .collect();
        let why = |j: &ToolpathJobSpec| super::super::generate(j, ToolpathId(1)).unwrap_err().to_string();
        assert!(why(&job(OperationKind::PocketMilling, &round, 12.0, 6.0)).contains("12.0"));
        assert!(super::super::generate(&job(OperationKind::PocketMilling, &round, 16.0, 6.0), ToolpathId(1)).is_ok());
        assert!(why(&job(OperationKind::PocketMilling, &SQUARE, 6.0, 6.0)).contains("6.0"));
        let mut j = job(OperationKind::PocketMilling, &SQUARE, 12.0, 6.0);
        j.corners = Some(CornerJob::default());
        super::super::generate(&j, ToolpathId(1)).unwrap_err();
    }

    /// Only roughed before: the allowance along the whole wall is taken, too.
    #[test]
    fn a_wall_allowance_before_is_taken_along() {
        let mut j = job(OperationKind::PocketMilling, &SQUARE, 12.0, 6.0);
        j.corners.as_mut().unwrap().earlier[0].wall_left = 0.5;
        let tp = super::super::generate(&j, ToolpathId(1)).unwrap();
        let low = tp.points.iter().map(|p| p.position.z).fold(f64::INFINITY, f64::min);
        let cut = swept(&tp, 3.0, low);
        for m in [(20.0, 0.1), (39.9, 15.0), (20.0, 29.9), (0.1, 15.0)] {
            assert!(inside(m, &cut), "allowance left at {m:?}");
        }
    }

    /// Before „Wand schlichten“: the corners are cut, the allowance stays all
    /// along the wall and no run goes along it.
    #[test]
    fn the_allowance_stays_for_the_wall_finishing() {
        let mut j = job(OperationKind::PocketMilling, &SQUARE, 12.0, 5.0);
        j.corners.as_mut().unwrap().earlier[0].wall_left = 0.25;
        j.corners.as_mut().unwrap().leave = 0.25;
        let tp = super::super::generate(&j, ToolpathId(1)).unwrap();
        let low = tp.points.iter().map(|p| p.position.z).fold(f64::INFINITY, f64::min);
        let cut = swept(&tp, 2.5, low);
        let area = super::super::cam_region::area;
        let room = ad::offset(&[SQUARE.to_vec()], -0.23, false);
        assert!(area(&ad::difference(&cut, &room)) < 0.01, "into the allowance");
        for m in [(20.0, 0.0), (40.0, 15.0), (20.0, 30.0), (0.0, 15.0)] {
            assert!(tp.points.iter().all(|p| gap((p.position.x, p.position.y), m) > 4.0), "at {m:?}");
        }
        assert!(tp.points.iter().any(|p| gap((p.position.x, p.position.y), (2.75, 2.75)) < 0.02), "not in the corner");
    }
}

//! Gravieren (accepted 2026-12-06, plan 2): along the centre line of every
//! stroke, layers ≤ ap, each layer entered by a pendulum ramp along the
//! line (never a vertical plunge).
//!
//! Centre line: chordal axis transform (Prasad 1997) of each character's
//! floor — constrained Delaunay triangulation of the (densified) outline
//! with `spade` (MIT OR Apache-2.0); a triangle with two inner edges links
//! their midpoints, one with three links each midpoint to its centroid,
//! end triangles (one inner edge) are left out. Parts of the line closer
//! to the outline than the tool radius are cut off (the tool would leave
//! the stroke). A tool smaller than the stroke also runs rings at the
//! tool radius inside the outline (Clipper2) until the width is cleared.

use crate::geometry::portable::PlaneLength;
use crate::geometry::polygon;
use std::collections::HashMap;

use glam::DVec3;
use spade::{ConstrainedDelaunayTriangulation, Point2, Triangulation};

use super::strategies::{next_layer, floor_origin_axial_range};
use super::{PathBuilder, ToolpathGenError, stepdown};
use crate::cam::toolpath_job::ToolpathJobSpec;

type P = (f64, f64);

pub(crate) fn inside(rings: &[Vec<P>], p: P) -> bool {
    rings.iter().filter(|r| polygon::contains(r, p)).count() % 2 == 1
}

/// Distance from `p` to the nearest outline segment.
pub(crate) fn edge_dist(rings: &[Vec<P>], p: P) -> f64 {
    rings.iter().map(|r| polygon::edge_distance(r, p)).fold(f64::INFINITY, f64::min)
}

/// Characters of the job: each outer ring (CCW in the frame) with the holes
/// inside it. A hole within another of its holes belongs to what stands in
/// that one (a frame, its opening, a letter in it, the eye of the letter):
/// counted here too, the eye would be cut.
pub(crate) fn characters(rings: &[Vec<P>]) -> Vec<Vec<Vec<P>>> {
    let (outers, holes): (Vec<&Vec<P>>, Vec<&Vec<P>>) = rings.iter().filter(|r| r.len() >= 3).partition(|r| polygon::signed_area(r) > 0.0);
    // The largest first: one that holds another comes before it.
    let mut holes: Vec<(usize, f64, &Vec<P>)> = holes.into_iter().enumerate().map(|(i, h)| (i, polygon::signed_area(h).abs(), h)).collect();
    holes.sort_by(|a, b| b.1.total_cmp(&a.1));
    outers
        .iter()
        .map(|o| {
            let mut own: Vec<(usize, f64, &Vec<P>)> = Vec::new();
            for &(i, area, h) in holes.iter().filter(|h| polygon::contains(o, h.2[0])) {
                if !own.iter().any(|(_, larger, g)| *larger > area && polygon::contains(g, h[0])) {
                    own.push((i, area, h));
                }
            }
            // In the order they came.
            own.sort_by_key(|h| h.0);
            std::iter::once((*o).clone()).chain(own.into_iter().map(|h| h.2.clone())).collect()
        })
        .collect()
}

/// The work zero in the cut frame: the paths start near it (the frame's own
/// origin is the middle of the lettering).
pub(crate) fn work_zero(job: &ToolpathJobSpec, b: &PathBuilder) -> P {
    let w = b.frame.local(job.wcs.origin);
    (w.x, w.y)
}

/// The characters in the order of a short way between their middles, from
/// `from` on. `turn`: length of one turn in the second coordinate (lettering
/// round an axis that turns endlessly: the way across the seam counts).
pub(crate) fn on_a_short_way(chars: Vec<Vec<Vec<P>>>, from: P, turn: Option<f64>) -> Vec<Vec<Vec<P>>> {
    if chars.len() < 2 {
        return chars;
    }
    let mids: Vec<P> = chars
        .iter()
        .map(|c| {
            let b = c[0].iter().fold([f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY], |b, p| {
                [b[0].min(p.0), b[1].max(p.0), b[2].min(p.1), b[3].max(p.1)]
            });
            (0.5 * (b[0] + b[1]), 0.5 * (b[2] + b[3]))
        })
        .collect();
    let dist = |a: P, b: P| {
        let dv = b.1 - a.1;
        (b.0 - a.0).plane_len(turn.map_or(dv, |t| dv - (dv / t).round() * t))
    };
    let order = crate::cam::planning::short_tour(
        &vec![Vec::new(); chars.len()],
        0,
        &|b| dist(from, mids[b]),
        &|a, b| dist(mids[a], mids[b]),
    );
    let mut chars: Vec<Option<Vec<Vec<P>>>> = chars.into_iter().map(Some).collect();
    order.into_iter().filter_map(|i| chars[i].take()).collect()
}

fn densify(r: &[P], step: f64) -> Vec<P> {
    let n = r.len();
    let mut out = Vec::new();
    for i in 0..n {
        let (a, b) = (r[i], r[(i + 1) % n]);
        let l = (b.0 - a.0).plane_len(b.1 - a.1);
        let k = (l / step).ceil().max(1.0) as usize;
        for j in 0..k {
            let t = j as f64 / k as f64;
            out.push((a.0 + t * (b.0 - a.0), a.1 + t * (b.1 - a.1)));
        }
    }
    out
}

/// Centre-line chains of one character (outer ring + holes) for a tool of
/// radius `r`: the chordal axis, cut where the outline is nearer than `r`.
pub(crate) fn centre_lines(rings: &[Vec<P>], r: f64, width: f64) -> Vec<Vec<P>> {
    let step = (width / 3.0).clamp(0.05, 1.0);
    let mut cdt: ConstrainedDelaunayTriangulation<Point2<f64>> = ConstrainedDelaunayTriangulation::new();
    for ring in rings {
        let pts = densify(ring, step);
        let mut hs = Vec::with_capacity(pts.len());
        for p in &pts {
            match cdt.insert(Point2::new(p.0, p.1)) {
                Ok(h) => hs.push(h),
                Err(_) => return Vec::new(),
            }
        }
        for i in 0..hs.len() {
            let (a, b) = (hs[i], hs[(i + 1) % hs.len()]);
            if a != b && cdt.can_add_constraint(a, b) {
                cdt.add_constraint(a, b);
            }
        }
    }
    let mid = |a: Point2<f64>, b: Point2<f64>| (0.5 * (a.x + b.x), 0.5 * (a.y + b.y));
    let mut segs: Vec<(P, P)> = Vec::new();
    for f in cdt.inner_faces() {
        let v = f.positions();
        let c = ((v[0].x + v[1].x + v[2].x) / 3.0, (v[0].y + v[1].y + v[2].y) / 3.0);
        if !inside(rings, c) {
            continue;
        }
        let inner: Vec<P> = f
            .adjacent_edges()
            .iter()
            .filter(|e| !cdt.is_constraint_edge(e.fix().as_undirected()))
            .map(|e| {
                let [a, b] = e.positions();
                mid(a, b)
            })
            .collect();
        match inner.len() {
            2 => segs.push((inner[0], inner[1])),
            3 => {
                for m in inner {
                    segs.push((m, c));
                }
            }
            _ => {}
        }
    }
    // Keep only where the tool stays in the stroke (rounding slack only: the
    // centre of a tool as wide as the stroke lies exactly at r).
    let ok = |p: P| r <= 1e-6 || edge_dist(rings, p) >= r - 1e-6;
    let mut kept: Vec<(P, P)> = Vec::new();
    for (a, b) in segs {
        match (ok(a), ok(b)) {
            (true, true) if (a.0 - b.0).plane_len(a.1 - b.1) > 1e-9 => kept.push((a, b)),
            (true, true) => {}
            (false, false) => {}
            (ka, _) => {
                let (good, bad) = if ka { (a, b) } else { (b, a) };
                let (mut lo, mut hi) = (0.0, 1.0);
                for _ in 0..30 {
                    let t = 0.5 * (lo + hi);
                    let p = (good.0 + t * (bad.0 - good.0), good.1 + t * (bad.1 - good.1));
                    if ok(p) {
                        lo = t;
                    } else {
                        hi = t;
                    }
                }
                let cut = (good.0 + lo * (bad.0 - good.0), good.1 + lo * (bad.1 - good.1));
                if (cut.0 - good.0).plane_len(cut.1 - good.1) > 1e-3 {
                    kept.push((good, cut));
                }
            }
        }
    }
    prune_spurs(&kept, &|_, _, len| len < r)
}

/// The centre lines without their branches towards corners and small steps of
/// the outline (one read from a mesh is full of them): a line from a free end
/// that ends within 1.8 × the junction's distance from the outline says
/// nothing about the stroke. Finely triangulated (a sixth of `width`), so the
/// line does not waver between the points of its two sides.
pub(crate) fn plain_centre_lines(rings: &[Vec<P>], r: f64, width: f64) -> Vec<Vec<P>> {
    let segs: Vec<(P, P)> = centre_lines(rings, r, 0.5 * width).iter().flat_map(|l| l.windows(2).map(|w| (w[0], w[1])).collect::<Vec<_>>()).collect();
    let key = |p: P| ((p.0 * 1e5).round() as i64, (p.1 * 1e5).round() as i64);
    let mut deg: HashMap<(i64, i64), usize> = HashMap::new();
    for (a, b) in &segs {
        *deg.entry(key(*a)).or_default() += 1;
        *deg.entry(key(*b)).or_default() += 1;
    }
    let mut lines = prune_spurs(&segs, &|j, end, len| len < r || (end.0 - j.0).plane_len(end.1 - j.1) < 1.8 * edge_dist(rings, j));
    // Where a branch went, its junction stands off the line (drawn towards
    // the branch): the line runs straight past it.
    for l in &mut lines {
        let last = l.len() - 1;
        let mut i = 0;
        l.retain(|p| {
            i += 1;
            i == 1 || i == last + 1 || deg.get(&key(*p)).is_none_or(|d| *d < 3)
        });
    }
    lines
}

/// Mean width of the strokes of an outline (outer rings and holes).
pub(crate) fn mean_width(rings: &[Vec<P>]) -> f64 {
    let area: f64 = rings.iter().map(|r| polygon::signed_area(r)).sum();
    let edge: f64 = rings
        .iter()
        .flat_map(|r| (0..r.len()).map(move |i| (r[i], r[(i + 1) % r.len()])))
        .map(|(a, b)| (b.0 - a.0).plane_len(b.1 - a.1))
        .sum();
    2.0 * area.abs() / edge.max(1e-9)
}

/// Chains without short spurs: a line from a junction to a free end that is
/// `short` (junction, end, length: one towards an outer corner) is dropped and the rest re-chained.
fn prune_spurs(segs: &[(P, P)], short: &dyn Fn(P, P, f64) -> bool) -> Vec<Vec<P>> {
    let key = |p: P| ((p.0 * 1e5).round() as i64, (p.1 * 1e5).round() as i64);
    let mut segs: Vec<(P, P)> = segs.to_vec();
    for _ in 0..8 {
        let mut deg: HashMap<(i64, i64), usize> = HashMap::new();
        for (a, b) in &segs {
            *deg.entry(key(*a)).or_default() += 1;
            *deg.entry(key(*b)).or_default() += 1;
        }
        let lines = chain(&segs);
        let len = |l: &Vec<P>| l.windows(2).map(|w| (w[1].0 - w[0].0).plane_len(w[1].1 - w[0].1)).sum::<f64>();
        let spur = |l: &Vec<P>| {
            let (first, last) = (l[0], *l.last().unwrap());
            let (a, b) = (deg[&key(first)], deg[&key(last)]);
            (a == 1 && b >= 3 && short(last, first, len(l))) || (a >= 3 && b == 1 && short(first, last, len(l)))
        };
        if !lines.iter().any(spur) {
            return lines;
        }
        segs = lines
            .iter()
            .filter(|l| !spur(l))
            .flat_map(|l| l.windows(2).map(|w| (w[0], w[1])).collect::<Vec<_>>())
            .collect();
    }
    chain(&segs)
}

/// Segments → polylines (split at junctions), merging equal endpoints.
fn chain(segs: &[(P, P)]) -> Vec<Vec<P>> {
    let key = |p: P| ((p.0 * 1e5).round() as i64, (p.1 * 1e5).round() as i64);
    let mut adj: HashMap<(i64, i64), Vec<usize>> = HashMap::new();
    for (i, (a, b)) in segs.iter().enumerate() {
        adj.entry(key(*a)).or_default().push(i);
        adj.entry(key(*b)).or_default().push(i);
    }
    let mut used = vec![false; segs.len()];
    let mut out: Vec<Vec<P>> = Vec::new();
    // Start at ends and junctions first, then whatever is left (loops).
    let mut starts: Vec<P> = adj
        .iter()
        .filter(|(_, v)| v.len() != 2)
        .map(|(_, v)| {
            let (a, b) = segs[v[0]];
            let k = adj.iter().find(|(_, w)| std::ptr::eq(*w, v)).map(|(k, _)| *k).unwrap();
            if key(a) == k { a } else { b }
        })
        .collect();
    starts.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    let all_pts: Vec<P> = segs.iter().map(|s| s.0).collect();
    for s in starts.into_iter().chain(all_pts) {
        loop {
            let Some(&i) = adj.get(&key(s)).and_then(|v| v.iter().find(|&&i| !used[i])) else { break };
            let mut line = vec![s];
            let mut cur = s;
            let mut next = Some(i);
            while let Some(i) = next {
                used[i] = true;
                let (a, b) = segs[i];
                let to = if key(a) == key(cur) { b } else { a };
                line.push(to);
                cur = to;
                let v = &adj[&key(cur)];
                next = if v.len() == 2 { v.iter().copied().find(|&j| !used[j]) } else { None };
            }
            out.push(line);
        }
    }
    out
}

/// Pendulum ramp along the polyline from its start, z_from → z, slope ≤
/// `slope`; returns to the start at z.
fn ramp_along(b: &mut PathBuilder, line: &[P], z_from: f64, z: f64, slope: f64) {
    let len: f64 = line.windows(2).map(|w| (w[1].0 - w[0].0).plane_len(w[1].1 - w[0].1)).sum();
    if z_from <= z + 1e-9 || len < 1e-6 {
        b.feed_local(DVec3::new(line[0].0, line[0].1, z));
        return;
    }
    let at = |s: f64| -> P {
        let mut acc = 0.0;
        for w in line.windows(2) {
            let l = (w[1].0 - w[0].0).plane_len(w[1].1 - w[0].1);
            if acc + l >= s - 1e-12 {
                let t = if l < 1e-12 { 0.0 } else { ((s - acc) / l).clamp(0.0, 1.0) };
                return (w[0].0 + t * (w[1].0 - w[0].0), w[0].1 + t * (w[1].1 - w[0].1));
            }
            acc += l;
        }
        *line.last().unwrap()
    };
    // Vertices inside (s0, s1) in walking order, for exact corners.
    let marks: Vec<f64> = {
        let mut m = vec![0.0];
        let mut acc = 0.0;
        for w in line.windows(2) {
            acc += (w[1].0 - w[0].0).plane_len(w[1].1 - w[0].1);
            m.push(acc);
        }
        m
    };
    let pass = len.min(20.0);
    b.begin_entry();
    let (mut s, mut dir, mut h, mut n) = (0.0_f64, 1.0_f64, z_from, 0);
    while h > z + 1e-9 && n < 10_000 {
        n += 1;
        let avail = if dir > 0.0 { pass - s } else { s };
        let dd = avail.min((h - z) / slope);
        let s1 = s + dir * dd;
        let h1 = (h - dd * slope).max(z);
        let (lo, hi) = if dir > 0.0 { (s, s1) } else { (s1, s) };
        let mut inner: Vec<f64> = marks.iter().copied().filter(|&m| m > lo + 1e-9 && m < hi - 1e-9).collect();
        if dir < 0.0 {
            inner.reverse();
        }
        for m in inner {
            let p = at(m);
            b.feed_local(DVec3::new(p.0, p.1, h - (m - s).abs() * slope));
        }
        let p = at(s1);
        b.feed_local(DVec3::new(p.0, p.1, h1));
        s = s1;
        h = h1;
        if dd >= avail - 1e-12 {
            dir = -dir;
        }
    }
    // Back to the start at depth.
    let mut back: Vec<f64> = marks.iter().copied().filter(|&m| m > 1e-9 && m < s - 1e-9).collect();
    back.reverse();
    for m in back {
        let p = at(m);
        b.feed_local(DVec3::new(p.0, p.1, z));
    }
    b.feed_local(DVec3::new(line[0].0, line[0].1, z));
    b.end_entry();
}

/// Distances from the centre-line points (chordal axis, untrimmed) of a
/// character (outer ring CCW + holes) to its outline.
pub(crate) fn axis_distances(rings: &[Vec<P>]) -> Vec<f64> {
    centre_lines(rings, 0.0, 1.0)
        .iter()
        .flat_map(|l| l.iter().map(|p| edge_dist(rings, *p)))
        .collect()
}

/// Gravieren: every chain in layers from the material top to the floor.
pub(crate) fn engraving(job: &ToolpathJobSpec, b: &mut PathBuilder) -> Result<(), ToolpathGenError> {
    let width = job.feature.secondary;
    if width <= 0.0 {
        return Err(ToolpathGenError::InvalidGeometry);
    }
    // End mill / taper mill / engraving point (2026-12-06): radius at the
    // top of the cut, depth (a point stops where the groove is as wide as
    // the stroke), rings when the tool is narrower than the stroke.
    let plan = crate::cam::engraving_tool::plan_for(&job.tool, job.feature.follow_lines, width, job.feature.depth)
        .map_err(ToolpathGenError::InvalidContour)?;
    let r = plan.r_top;
    let rings = local_rings(&job.feature.inner_boundary_polylines, &b.frame);
    let mut chains: Vec<Vec<P>> = Vec::new();
    if job.feature.follow_lines {
        // Just the lines drawn, once round each.
        // (Single lines once along.)
        chains.extend(rings.iter().filter(|r| r.len() >= 2).map(|r| crate::cam::line_font::along(r)));
        return cut_chains(job, b, on_the_part(job, b, chains)?, plan.depth);
    }
    for ch in characters(&rings) {
        chains.extend(centre_lines(&ch, r, width));
        // Tool narrower than the stroke: rings at r, r + stepover, … inside.
        if plan.rings {
            let so = super::stepover(job).min(r);
            let mut d = r;
            for _ in 0..50 {
                let off = super::adaptive::offset(&ch, -d, true);
                let off: Vec<Vec<P>> = off.into_iter().filter(|x| x.len() >= 3 && polygon::signed_area(x).abs() > 1e-6).collect();
                if off.is_empty() {
                    break;
                }
                for mut ring in off {
                    ring.push(ring[0]);
                    chains.push(ring);
                }
                d += so;
            }
        }
    }
    cut_chains(job, b, on_the_part(job, b, chains)?, plan.depth)
}

/// What of the lines lies on the part ([`crate::cam::part_edge`]).
fn on_the_part(job: &ToolpathJobSpec, b: &PathBuilder, chains: Vec<Vec<P>>) -> Result<Vec<Vec<P>>, ToolpathGenError> {
    let Some(region) = &job.feature.cut_region else {
        return Ok(chains);
    };
    match crate::cam::part_edge::cut_lines(&chains, &local_rings(region, &b.frame)) {
        None => Ok(chains),
        Some(left) if left.is_empty() && !chains.is_empty() => Err(ToolpathGenError::InvalidContour(t!("drawing.misses").into())),
        Some(left) => Ok(left),
    }
}

/// World rings in the cut frame, without the repeated last point.
fn local_rings(rings: &[Vec<DVec3>], frame: &super::CutFrame) -> Vec<Vec<P>> {
    rings
        .iter()
        .map(|ring| {
            let mut v: Vec<P> = ring
                .iter()
                .map(|p| {
                    let l = frame.local(*p);
                    (l.x, l.y)
                })
                .collect();
            if v.len() > 1 && (v[0].0 - v[v.len() - 1].0).plane_len(v[0].1 - v[v.len() - 1].1) < 1e-9 {
                v.pop();
            }
            v
        })
        .collect()
}

/// Outlines a tool that does not fit follows (`cam::tool_anyway`): the
/// characters of an engraving, the outline of a pocket.
pub(crate) fn anyway_rings(job: &ToolpathJobSpec) -> &[Vec<DVec3>] {
    if job.operation_kind == crate::cam::operations::OperationKind::PocketMilling {
        std::slice::from_ref(&job.feature.boundary_polyline)
    } else {
        &job.feature.inner_boundary_polylines
    }
}

fn anyway_characters(job: &ToolpathJobSpec, frame: &super::CutFrame) -> Vec<Vec<Vec<P>>> {
    let mut rings = local_rings(anyway_rings(job), frame);
    if job.operation_kind == crate::cam::operations::OperationKind::PocketMilling {
        rings.iter_mut().filter(|r| polygon::signed_area(r) < 0.0).for_each(|r| r.reverse());
    }
    characters(&rings)
}

/// How near the centre of a tool that does not fit comes to the outline
/// [mm]: 9/10 of half the width (widths vary a little by the tessellation).
/// Half the width: of the stroke (Gravieren), of most of the outline
/// (Taschen, legs of other widths), of its narrow parts (V-Carving, letters
/// of thick and thin strokes) — narrower parts are left out.
pub(crate) fn anyway_line_radius(job: &ToolpathJobSpec, frame: &super::CutFrame) -> f64 {
    use crate::cam::operations::OperationKind as K;
    const SHARE: f64 = 0.9;
    let nominal = 0.5 * job.tool_anyway.map_or(job.feature.secondary, |c| c.width);
    let quantile = match job.operation_kind {
        K::PocketMilling => 0.5,
        K::VCarving => 0.1,
        _ => return SHARE * nominal,
    };
    let mut d: Vec<f64> = anyway_characters(job, frame).iter().flat_map(|ch| axis_distances(ch)).collect();
    d.sort_by(f64::total_cmp);
    let at = ((d.len() as f64 * quantile) as usize).min(d.len().saturating_sub(1));
    SHARE * d.get(at).copied().unwrap_or(nominal).min(nominal)
}

/// A tool that does not fit (`cam::tool_anyway`): along the centre line at
/// the full depth, and rings at its own radius where the outline is wider.
pub(crate) fn anyway_groove(job: &ToolpathJobSpec, b: &mut PathBuilder) -> Result<(), ToolpathGenError> {
    let Some(cut) = job.tool_anyway else {
        return Err(ToolpathGenError::InvalidGeometry);
    };
    let half = 0.5 * cut.groove;
    let line = anyway_line_radius(job, &b.frame).min(half);
    let so = super::stepover(job).min(half).max(0.02);
    let mut chains = Vec::new();
    for ch in anyway_characters(job, &b.frame) {
        chains.extend(centre_lines(&ch, line, cut.width));
        let mut d = half;
        for _ in 0..1000 {
            let rings: Vec<Vec<P>> =
                super::adaptive::offset(&ch, -d, true).into_iter().filter(|x| x.len() >= 3 && polygon::signed_area(x).abs() > 1e-6).collect();
            if rings.is_empty() {
                break;
            }
            for mut ring in rings {
                ring.push(ring[0]);
                chains.push(ring);
            }
            d += so;
        }
    }
    let depth = if job.operation_kind == crate::cam::operations::OperationKind::PocketMilling { job.feature.depth } else { cut.depth };
    cut_chains(job, b, chains, depth).map_err(|_| ToolpathGenError::InvalidContour(t!("tool_anyway.no_line", tool = &job.tool.name)))
}

/// Every chain in layers from the material top down to `depth` below the
/// feature's top, each layer entered by a ramp along the chain.
fn cut_chains(job: &ToolpathJobSpec, b: &mut PathBuilder, mut chains: Vec<Vec<P>>, depth: f64) -> Result<(), ToolpathGenError> {
    chains.retain(|c| c.len() >= 2);
    if chains.is_empty() {
        return Err(ToolpathGenError::InvalidGeometry);
    }
    // Nearest next chain, from the work zero on: a line by either end, a
    // closed one by any of its corners.
    let closed = |c: &[P]| c.len() > 3 && c.first() == c.last();
    let mut order: Vec<Vec<P>> = Vec::new();
    let mut cur = work_zero(job, b);
    while !chains.is_empty() {
        let away = |p: &P| (p.0 - cur.0).plane_len(p.1 - cur.1);
        let (i, k) = chains
            .iter()
            .enumerate()
            .flat_map(|(i, c)| {
                let last = c.len() - 1;
                let every = if closed(c) { 1 } else { last };
                (0..=last).step_by(every).map(move |k| (i, k))
            })
            .min_by(|a, b| away(&chains[a.0][a.1]).total_cmp(&away(&chains[b.0][b.1])))
            .unwrap();
        let mut c = chains.swap_remove(i);
        if closed(&c) {
            c.pop();
            let n = c.len();
            c.rotate_left(k % n);
            c.push(c[0]);
        } else if k > 0 {
            c.reverse();
        }
        cur = *c.last().unwrap();
        order.push(c);
    }
    // Start at the stock top, not at the material left: over a curved
    // surface the coarse material field lies up to a cell below the real
    // top, the first layer would enter it vertically (the layers above the
    // material run in air). A mantle cut before is known exactly.
    let (_, z_floor) = floor_origin_axial_range(job, b);
    // A point engraves less deep than the model (V floor).
    let z_final = z_floor + (job.feature.depth - depth).max(0.0);
    let z_top = {
        let mut j = job.clone();
        j.feature.material_top_axis = job.feature.cleared_top_axis;
        floor_origin_axial_range(&j, b).0
    };
    let retract = super::strategies::floor_origin_retract(job, b);
    let sd = stepdown(job);
    let slope = b.slope_or(super::links::RAMP_SLOPE);
    for c in &order {
        let p0 = c[0];
        b.rapid_local(DVec3::new(p0.0, p0.1, retract));
        b.rapid_local(DVec3::new(p0.0, p0.1, z_top + 0.2));
        b.feed_local(DVec3::new(p0.0, p0.1, z_top));
        // A layer may go down at most ¼ of the ramp's lateral extent (entry
        // guard: a descent within a short run counts as a plunge) — short
        // chains get thinner layers.
        // The guard measures the run by its largest distance from the start
        // (a ring or a bent chain reaches less far than its length).
        let mut reach: f64 = 0.0;
        let mut walked = 0.0;
        for w in c.windows(2) {
            // As far as the ramp goes, also within a long straight piece.
            let l = (w[1].0 - w[0].0).plane_len(w[1].1 - w[0].1);
            let t = if walked + l > 20.0 { (20.0 - walked) / l } else { 1.0 };
            let q = (w[0].0 + t * (w[1].0 - w[0].0), w[0].1 + t * (w[1].1 - w[0].1));
            reach = reach.max((q.0 - p0.0).plane_len(q.1 - p0.1));
            walked += l;
            if walked >= 20.0 {
                break;
            }
        }
        if reach < 1e-3 {
            continue;
        }
        let sd_chain = sd.min(0.25 * reach * 0.95);
        let mut z = z_top;
        let mut end = p0;
        loop {
            let z_from = z;
            z = next_layer(z, sd_chain, z_final);
            ramp_along(b, c, z_from, z, slope);
            for p in c.iter().skip(1) {
                b.feed_local(DVec3::new(p.0, p.1, z));
            }
            // An open line of a drawing is done at its end, without the way
            // back over it.
            if job.feature.follow_lines && c.first() != c.last() && (z - z_final).abs() < 1e-9 {
                end = *c.last().unwrap();
                break;
            }
            // Round a line of the drawing the tool is back where it began.
            for p in c.iter().rev().skip(1).filter(|_| !(job.feature.follow_lines && c.first() == c.last())) {
                b.feed_local(DVec3::new(p.0, p.1, z));
            }
            if (z - z_final).abs() < 1e-9 {
                break;
            }
        }
        b.rapid_local(DVec3::new(end.0, end.1, retract));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A straight stroke 4 × 1: its centre line for Ø1 runs 3 mm along the
    /// middle (accepted 2026-12-06, plan 2).
    /// The plain lines of a long field, of a stroke with a stepped outline
    /// (as read from a mesh) and of a T: no branches to corners and steps.
    #[test]
    fn plain_lines_have_no_side_branches() {
        let len = |ls: &[Vec<P>]| ls.iter().flat_map(|l| l.windows(2)).map(|w| (w[1].0 - w[0].0).plane_len(w[1].1 - w[0].1)).sum::<f64>();
        let rect = |l: f64, h: f64| vec![(0.0, 0.0), (l, 0.0), (l, h), (0.0, h)];
        let mut steps: Vec<P> = Vec::new();
        for i in 0..100 {
            let (x, y) = (i as f64 * 0.2, if i % 2 == 0 { 0.0 } else { 0.1 });
            steps.extend([(x, y), (x + 0.2, y)]);
        }
        steps.extend([(20.0, 2.0), (0.0, 2.0)]);
        let tee = vec![(0.0, 0.0), (2.0, 0.0), (2.0, 10.0), (6.0, 10.0), (6.0, 12.0), (-4.0, 12.0), (-4.0, 10.0), (0.0, 10.0)];
        for (name, ring, lo, hi) in [("field", rect(40.0, 10.0), 28.0, 41.0), ("stroke", rect(40.0, 2.0), 37.0, 41.0), ("steps", steps, 17.0, 21.0), ("T", tee, 15.0, 21.5)] {
            let ch = vec![ring];
            let ls = plain_centre_lines(&ch, 0.0, mean_width(&ch));
            eprintln!("{name}: width {:.2}, {:.2} mm {:?}", mean_width(&ch), len(&ls), ls.iter().map(|l| (l[0], *l.last().unwrap(), l.len())).collect::<Vec<_>>());
            assert!((lo..hi).contains(&len(&ls)), "{name}: {} mm", len(&ls));
        }
    }

    /// 2026-12-29: a frame, its opening, a letter in it and the letter's eye.
    /// The eye belongs to the letter alone; the frame took it for an area and
    /// it was cut (refused by the part check).
    #[test]
    fn an_eye_within_an_opening_is_no_area() {
        let square = |h: f64, hole: bool| {
            let mut r = vec![(-h, -h), (h, -h), (h, h), (-h, h)];
            if hole {
                r.reverse();
            }
            r
        };
        let rings = [square(1.0, true), square(10.0, false), square(8.0, true), square(3.0, false)];
        let chars = characters(&rings);
        assert_eq!(chars, vec![vec![rings[1].clone(), rings[2].clone()], vec![rings[3].clone(), rings[0].clone()]]);
        for p in [(0.0, 0.0), (5.0, 0.0), (2.0, 0.0), (9.0, 0.0)] {
            assert_eq!(chars.iter().any(|c| inside(c, p)), inside(&rings, p), "{p:?}");
        }
    }

    #[test]
    fn straight_stroke_centre_line() {
        let ring = vec![(0.0, 0.0), (4.0, 0.0), (4.0, 1.0), (0.0, 1.0)];
        let lines = centre_lines(&[ring], 0.5, 1.0);
        assert_eq!(lines.len(), 1, "{lines:?}");
        let l = &lines[0];
        let xs: Vec<f64> = l.iter().map(|p| p.0).collect();
        let (x0, x1) = (xs.iter().cloned().fold(f64::INFINITY, f64::min), xs.iter().cloned().fold(f64::NEG_INFINITY, f64::max));
        assert!((x0 - 0.5).abs() < 0.05 && (x1 - 3.5).abs() < 0.05, "{x0} … {x1}");
        assert!(l.iter().all(|p| (p.1 - 0.5).abs() < 0.01), "{l:?}");
    }

    /// An „L“ (two strokes): one connected line through the corner.
    #[test]
    fn corner_stays_connected() {
        let ring = vec![(0.0, 0.0), (4.0, 0.0), (4.0, 1.0), (1.0, 1.0), (1.0, 6.0), (0.0, 6.0)];
        let lines = centre_lines(&[ring], 0.5, 1.0);
        assert_eq!(lines.len(), 1, "{lines:?}");
    }
}

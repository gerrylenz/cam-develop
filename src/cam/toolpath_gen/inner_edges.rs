//! Inner edges for the pencil passes (Kehlen nachfahren, 2026-12-27): the
//! lines along which a cutter dropped onto the part touches it in two places
//! at once — the foot of a wall, a valley narrower than the cutter, a fillet
//! smaller than it. A smooth surface, however bent, has none.
//!
//! On a grid the contact of the dropped cutter is looked up; where it jumps
//! between two neighbours the place is bisected and kept when the tip's
//! surface has a crease upwards there (a jump over a convex rim has none).
//! At a wall the lower side counts: the tip stays on the floor. A cutter that
//! hangs on two rims (over a slot narrower than it) cuts nothing there.

use crate::cam::threed_finishing::top_map::{Cutter, TopMap};
use glam::{DVec2, DVec3};
use std::collections::HashMap;

/// Grid spacing as a share of the cutter's radius.
const GRID_SHARE: f64 = 0.2;
/// At most this many grid nodes (coarser beyond).
const MAX_NODES: f64 = 4.0e5;
/// Two contacts further apart than this share of the radius are two places
/// (a ball between flanks some 20° apart).
const APART_SHARE: f64 = 0.35;
/// The tip's surface bends up by at least this much across an edge [rad].
const MIN_CREASE_RAD: f64 = 0.35;
/// An edge is found to within this [mm]; so far the tip stays off a wall.
const FIND_MM: f64 = 0.01;
const OFF_WALL_MM: f64 = 0.02;
/// The tip may stand this much above the line between two found places [mm].
const ABOVE_MM: f64 = 0.03;
/// Shorter edges are left out [mm] (and those shorter than half a radius).
const MIN_LENGTH_MM: f64 = 1.0;

/// A rim: the part falls away by this much more on one side [rad].
const RIM_RAD: f64 = 0.5;

/// A crossing on the grid edge from node (i, j) along X (0) or Y (1).
type Key = (usize, usize, u8);

pub(super) struct Finder<'a> {
    pub map: &'a TopMap,
    pub cutter: &'a Cutter,
    /// Tip height at a local point, as the path takes it.
    pub tip: &'a (dyn Fn(f64, f64) -> Option<f64> + Sync),
    /// Distance of the points along an edge [mm].
    pub dx: f64,
}

impl Finder<'_> {
    /// The inner edges in the local rectangle `lo`–`hi`, each as tip points
    /// about `dx` apart; closed ones end on their first point.
    pub(super) fn edges(&self, lo: DVec2, hi: DVec2) -> Vec<Vec<DVec3>> {
        let cell = self.map.extent().4;
        let size = hi - lo;
        if !(size.x > 0.0 && size.y > 0.0) {
            return Vec::new();
        }
        let g = (GRID_SHARE * self.cutter.radius()).max(2.0 * cell).max((size.x * size.y / MAX_NODES).sqrt());
        // Off the map's cells and off round measures: an edge along a row of
        // nodes would be missed.
        let (g, lo) = (1.037 * g, lo - DVec2::new(0.29, 0.41) * g);
        let size = hi - lo;
        let (nx, ny) = ((size.x / g).ceil() as usize + 1, (size.y / g).ceil() as usize + 1);
        let at = |i: usize, j: usize| lo + DVec2::new(i as f64, j as f64) * g;
        let nodes = by_rows(ny, |j| (0..nx).map(|i| self.contact(at(i, j))).collect::<Vec<_>>());
        let found = by_rows(ny, |j| {
            let mut row: Vec<(Key, DVec2)> = Vec::new();
            for i in 0..nx {
                for (a, b, k) in [(i + 1, j, 0), (i, j + 1, 1)] {
                    if a < nx && b < ny {
                        if let (Some(p), Some(q)) = (nodes[j][i], nodes[b][a]) {
                            row.extend(self.crossing((at(i, j), p), (at(a, b), q)).map(|x| ((i, j, k), x)));
                        }
                    }
                }
            }
            row
        });
        crate::cam::cancel::check();
        let places: HashMap<Key, DVec2> = found.into_iter().flatten().collect();
        // Which crossings follow each other, cell by cell.
        let mut next: std::collections::BTreeMap<Key, Vec<Key>> = Default::default();
        for j in 0..ny.saturating_sub(1) {
            for i in 0..nx.saturating_sub(1) {
                let on: Vec<Key> = [(i, j, 0), (i + 1, j, 1), (i, j + 1, 0), (i, j, 1)].into_iter().filter(|k| places.contains_key(k)).collect();
                // Where three or more edges meet, those of one height go on
                // together; the others end here.
                let z: Vec<f64> = on.iter().map(|k| (self.tip)(places[k].x, places[k].y).unwrap_or(f64::INFINITY)).collect();
                let mut pairs: Vec<(usize, usize)> = (0..on.len()).flat_map(|a| (a + 1..on.len()).map(move |b| (a, b))).collect();
                pairs.sort_by(|p, q| (z[p.0] - z[p.1]).abs().total_cmp(&(z[q.0] - z[q.1]).abs()));
                let mut free = vec![true; on.len()];
                for (a, b) in pairs {
                    if free[a] && free[b] {
                        (free[a], free[b]) = (false, false);
                        next.entry(on[a]).or_default().push(on[b]);
                        next.entry(on[b]).or_default().push(on[a]);
                    }
                }
            }
        }
        let chains = join(chains(&next).into_iter().map(|c| c.iter().map(|k| places[k]).collect()).collect(), 3.0 * g);
        let least = MIN_LENGTH_MM.max(0.5 * self.cutter.radius());
        chains
            .iter()
            .flat_map(|c| self.along(&self.sharpened(c, g), g))
            .filter(|l| l.windows(2).map(|w| w[0].distance(w[1])).sum::<f64>() >= least)
            .collect()
    }

    /// Tip height over the part and where the dropped cutter touches it; with
    /// a flat bottom the middle of what that stands on.
    fn contact(&self, p: DVec2) -> Option<(f64, DVec2)> {
        let (z, at, d) = self.map.drop_contact(p.x, p.y, self.cutter)?;
        let flat = self.cutter.height(d) <= 1e-9;
        Some((z, flat.then(|| self.map.stands_on(p.x, p.y, z, self.cutter, FIND_MM)).flatten().unwrap_or(at)))
    }

    /// The inner edge between two neighbouring nodes with their contacts.
    fn crossing(&self, a: (DVec2, (f64, DVec2)), b: (DVec2, (f64, DVec2))) -> Option<DVec2> {
        let (mut a, mut b) = (a, b);
        let cell = self.map.extent().4;
        let apart = (APART_SHARE * self.cutter.radius()).max(3.0 * cell);
        let wide = self.wide();
        // From its own axis: the way between the two nodes is no jump.
        let gap = |a: &(DVec2, (f64, DVec2)), b: &(DVec2, (f64, DVec2))| ((a.1.1 - a.0) - (b.1.1 - b.0)).length();
        while gap(&a, &b) > apart {
            if a.0.distance(b.0) <= FIND_MM {
                let across = ((b.1.1 - b.0) - (a.1.1 - a.0)).normalize_or_zero();
                let (low, wall) = if a.1.0 <= b.1.0 { (a, b) } else { (b, a) };
                if !self.creased(low.0, low.1.0, across, wide, MIN_CREASE_RAD) || (self.on_rim(a.0, a.1.1) && self.on_rim(b.0, b.1.1)) {
                    return None;
                }
                let off = if wall.1.0 - low.1.0 > ABOVE_MM { (low.0 - wall.0).normalize_or_zero() * OFF_WALL_MM } else { DVec2::ZERO };
                return Some(low.0 + off);
            }
            let m = 0.5 * (a.0 + b.0);
            let m = (m, self.contact(m)?);
            if gap(&a, &m) >= gap(&m, &b) { b = m } else { a = m }
        }
        // A pointed tool goes into the edge down to its tip and touches the
        // part there on both sides at once: only the crease shows it.
        matches!(self.cutter, Cutter::Cone { .. }).then(|| self.lowest_crease(a.0, b.0)).flatten()
    }

    /// Where the tip's surface lies deepest below the straight line from `a`
    /// to `b`, when it is creased there.
    fn lowest_crease(&self, a: DVec2, b: DVec2) -> Option<DVec2> {
        const PARTS: usize = 8;
        let z = |q: DVec2| self.map.drop_shape(q.x, q.y, self.cutter);
        let (za, zb) = (z(a)?, z(b)?);
        let below = |t: f64| Some(za + (zb - za) * t - z(a.lerp(b, t))?);
        if (1..PARTS).all(|k| below(k as f64 / PARTS as f64).is_none_or(|d| d < FIND_MM)) {
            return None;
        }
        let (mut from, mut to) = (0.0, 1.0);
        for _ in 0..2 {
            let at = |k: usize| from + (to - from) * k as f64 / PARTS as f64;
            let best = (0..=PARTS).filter_map(|k| Some((below(at(k))?, k))).max_by(|p, q| p.0.total_cmp(&q.0))?.1;
            (from, to) = (at(best.saturating_sub(1)), at((best + 1).min(PARTS)));
        }
        let p = a.lerp(b, 0.5 * (from + to));
        let h = z(p)?;
        let ways = [DVec2::X, DVec2::Y, DVec2::ONE.normalize(), DVec2::new(1.0, -1.0).normalize()];
        // Close by too: beside the crease only the wide look sees it.
        let near = 2.5 * self.map.extent().4;
        ways.into_iter().any(|d| self.creased(p, h, d, self.wide(), MIN_CREASE_RAD) && self.creased(p, h, d, near, 0.7 * MIN_CREASE_RAD)).then_some(p)
    }

    /// The cutter at `p` touches a rim of the part at `at`: the part falls
    /// away there, seen along the cutter's radius.
    fn on_rim(&self, p: DVec2, at: DVec2) -> bool {
        let cell = self.map.extent().4;
        let u = at - p;
        if u.length() < 2.0 * cell {
            return false;
        }
        let d = 3.0 * cell;
        let u = u.normalize() * d;
        let z = |q: DVec2| self.map.height(q.x, q.y).unwrap_or(f64::NEG_INFINITY);
        let c = z(at);
        ((c - z(at - u)) / d).atan() - ((z(at + u) - c) / d).atan() > RIM_RAD
    }

    /// So far on both sides of a place a crease is looked for [mm].
    fn wide(&self) -> f64 {
        (0.3 * self.cutter.radius()).max(4.0 * self.map.extent().4)
    }

    /// The tip's surface bends up at `p` (height `z`) in the direction `dir`,
    /// seen `l` to both sides.
    fn creased(&self, p: DVec2, z: f64, dir: DVec2, l: f64, least: f64) -> bool {
        let rise = |s: f64| {
            let q = p + dir * (s * l);
            self.map.drop_shape(q.x, q.y, self.cutter).map(|h| ((h - z) / l).atan())
        };
        matches!((rise(-1.0), rise(1.0)), (Some(a), Some(b)) if a + b >= least)
    }

    /// The corners a chain of crossings cuts off, put back.
    fn sharpened(&self, c: &[DVec2], g: f64) -> Vec<DVec2> {
        let mut out: Vec<DVec2> = Vec::with_capacity(c.len());
        let closed = c.len() > 4 && c[0] == c[c.len() - 1];
        let n = c.len();
        let get = |i: isize| -> Option<DVec2> {
            let m = n as isize - 1;
            if closed { Some(c[i.rem_euclid(m) as usize]) } else { (0..=m).contains(&i).then(|| c[i as usize]) }
        };
        for i in 0..n {
            out.push(c[i]);
            if i + 1 == n {
                break;
            }
            let i = i as isize;
            let (Some(a), Some(b), Some(p), Some(q)) = (get(i - 1), get(i), get(i + 1), get(i + 2)) else { continue };
            let (u, v) = ((b - a).normalize_or_zero(), (p - q).normalize_or_zero());
            let den = u.perp_dot(v);
            // Straight on (or straight back): no corner.
            if den.abs() < 0.5 {
                continue;
            }
            let s = (p - b).perp_dot(v) / den;
            let t = (p - b).perp_dot(u) / den;
            if !(s > 0.0 && t > 0.0 && s <= 1.5 * g && t <= 1.5 * g) {
                continue;
            }
            let x = b + u * s;
            if let (Some(zx), Some(zb), Some(zp)) = ((self.tip)(x.x, x.y), (self.tip)(b.x, b.y), (self.tip)(p.x, p.y)) {
                if zx <= zb.max(zp) + ABOVE_MM {
                    out.push(x);
                }
            }
        }
        out
    }

    /// Tip points along a chain, about `dx` apart, its corners kept. Between
    /// two crossings the edge may bend: the point moves sideways down to it;
    /// where that finds no way the chain breaks.
    fn along(&self, c: &[DVec2], g: f64) -> Vec<Vec<DVec3>> {
        let mut out: Vec<Vec<DVec3>> = vec![Vec::new()];
        let put = |out: &mut Vec<Vec<DVec3>>, p: Option<DVec3>| match p {
            Some(p) => {
                let l = out.last_mut().expect("never empty");
                if l.last().is_none_or(|q| q.truncate().distance(p.truncate()) > 1e-6) {
                    l.push(p);
                }
            }
            None => out.push(Vec::new()),
        };
        let z = |p: DVec2| (self.tip)(p.x, p.y);
        // Crossings closer together than half a sample say nothing new.
        let mut thin: Vec<DVec2> = Vec::new();
        for (i, p) in c.iter().enumerate() {
            if i + 1 == c.len() || thin.last().is_none_or(|q| q.distance(*p) >= 0.5 * self.dx) {
                thin.push(*p);
            }
        }
        if let Some(p) = thin.first() {
            put(&mut out, z(*p).map(|h| p.extend(h)));
        }
        for w in thin.windows(2) {
            let (Some(za), Some(zb)) = (z(w[0]), z(w[1])) else {
                put(&mut out, None);
                continue;
            };
            let n = (w[0].distance(w[1]) / self.dx).ceil().max(1.0) as usize;
            let side = (w[1] - w[0]).normalize_or_zero().perp();
            for k in 1..=n {
                let t = k as f64 / n as f64;
                let (p, most) = (w[0].lerp(w[1], t), za + (zb - za) * t + ABOVE_MM);
                let steps = (0.5 * g / OFF_WALL_MM).ceil() as i32;
                let place = (0..=steps).flat_map(|s| [s, -s]).map(|s| p + side * (s as f64 * OFF_WALL_MM)).find_map(|q| z(q).filter(|h| *h <= most).map(|h| q.extend(h)));
                put(&mut out, place);
            }
        }
        // No two points closer than this; the last one stays.
        let near = 0.4 * self.dx;
        for l in &mut out {
            let mut kept: Vec<DVec3> = Vec::with_capacity(l.len());
            for (i, p) in l.iter().enumerate() {
                let far = |q: &DVec3| q.truncate().distance(p.truncate()) >= near;
                if i + 1 == l.len() && kept.len() > 1 && !kept.last().is_none_or(far) {
                    kept.pop();
                }
                if i + 1 == l.len() || kept.last().is_none_or(far) {
                    kept.push(*p);
                }
            }
            *l = kept;
        }
        out.retain(|l| l.len() > 1);
        out
    }
}

/// Length [mm] of the inner edges a ball Ø `d` finds on the part `map`;
/// with `own` only where it touches those faces.
pub(crate) fn length_on(map: &TopMap, own: Option<&TopMap>, d: f64) -> f64 {
    let cutter = Cutter::Round { r: 0.5 * d, rc: 0.5 * d };
    let tip = |x: f64, y: f64| map.drop_shape(x, y, &cutter);
    let (x0, y0, x1, y1, cell) = map.extent();
    let on = |p: &DVec3| {
        map.height(p.x, p.y).is_some() && own.is_none_or(|m| m.drop_shape(p.x, p.y, &cutter).is_some_and(|z| z >= p.z - super::relief::TOUCH_MM))
    };
    let edges = Finder { map, cutter: &cutter, tip: &tip, dx: 0.4_f64.max(cell) }.edges(DVec2::new(x0, y0), DVec2::new(x1, y1));
    edges.iter().flat_map(|l| l.windows(2)).filter(|w| on(&w[0]) && on(&w[1])).map(|w| w[0].distance(w[1])).sum()
}

/// `row(0..n)` on all cores, in order.
pub(super) fn by_rows<T: Send>(n: usize, row: impl Fn(usize) -> T + Sync) -> Vec<T> {
    let threads = std::thread::available_parallelism().map_or(4, |n| n.get()).max(1);
    let per = n.div_ceil(threads).max(1);
    let stop = crate::cam::cancel::token();
    let stopped = || stop.as_ref().is_some_and(|t| t.load(std::sync::atomic::Ordering::Relaxed));
    let parts: Vec<Vec<T>> = std::thread::scope(|s| {
        let run: Vec<_> = (0..n)
            .step_by(per)
            .map(|a| {
                let (row, stopped) = (&row, &stopped);
                s.spawn(move || (a..(a + per).min(n)).take_while(|_| !stopped()).map(row).collect::<Vec<T>>())
            })
            .collect();
        run.into_iter().map(|h| h.join().unwrap_or_else(|e| std::panic::resume_unwind(e))).collect()
    });
    // „Abbrechen“: leaves here, before anyone counts the rows.
    crate::cam::cancel::check();
    parts.into_iter().flatten().collect()
}

/// The graph's lines from end to end (or junction), closed ones last.
fn chains(next: &std::collections::BTreeMap<Key, Vec<Key>>) -> Vec<Vec<Key>> {
    let mut used: std::collections::HashSet<(Key, Key)> = Default::default();
    let mut out = Vec::new();
    let ends = next.iter().filter(|(_, n)| n.len() != 2);
    for (&start, to) in ends.chain(next.iter().filter(|(_, n)| n.len() == 2)) {
        for &first in to {
            if used.contains(&(start, first)) {
                continue;
            }
            let mut line = vec![start];
            let (mut from, mut at) = (start, first);
            loop {
                used.insert((from, at));
                used.insert((at, from));
                line.push(at);
                let n = &next[&at];
                if n.len() != 2 || at == start {
                    break;
                }
                let on = if n[0] == from { n[1] } else { n[0] };
                if used.contains(&(at, on)) {
                    break;
                }
                (from, at) = (at, on);
            }
            out.push(line);
        }
    }
    out
}

/// Joins lines whose ends lie at most `reach` apart, the straightest way on
/// first; a line whose own ends meet is closed.
fn join(mut lines: Vec<Vec<DVec2>>, reach: f64) -> Vec<Vec<DVec2>> {
    let closed = |l: &[DVec2]| l.len() > 3 && l[0] == l[l.len() - 1];
    // Direction out of the line at its end (true) or start.
    let out = |l: &[DVec2], end: bool| {
        let k = (l.len() - 1).min(3);
        if end { (l[l.len() - 1] - l[l.len() - 1 - k]).normalize_or_zero() } else { (l[0] - l[k]).normalize_or_zero() }
    };
    let tip = |l: &[DVec2], end: bool| if end { l[l.len() - 1] } else { l[0] };
    loop {
        let mut best: Option<(f64, usize, bool, usize, bool)> = None;
        for a in (0..lines.len()).filter(|&a| !closed(&lines[a])) {
            for b in (a + 1..lines.len()).filter(|&b| !closed(&lines[b])) {
                for (ea, eb) in [(true, false), (true, true), (false, false), (false, true)] {
                    let gap = tip(&lines[b], eb) - tip(&lines[a], ea);
                    if gap.length() > reach {
                        continue;
                    }
                    let u = out(&lines[a], ea);
                    // −1 straight on, and the bridge not backwards.
                    let turn = u.dot(out(&lines[b], eb));
                    if turn > 0.3 || gap.normalize_or_zero().dot(u) < -0.5 {
                        continue;
                    }
                    let cost = turn + gap.length() / reach;
                    if best.is_none_or(|k| cost < k.0) {
                        best = Some((cost, a, ea, b, eb));
                    }
                }
            }
        }
        let Some((_, a, ea, b, eb)) = best else { break };
        let mut tail = lines.swap_remove(b);
        if eb {
            tail.reverse();
        }
        let head = &mut lines[a];
        if !ea {
            head.reverse();
        }
        head.extend(tail);
        head.dedup();
    }
    for l in lines.iter_mut().filter(|l| l.len() > 4) {
        let (a, b) = (l[0], l[l.len() - 1]);
        let length: f64 = l.windows(2).map(|w| w[0].distance(w[1])).sum();
        if a != b && a.distance(b) <= reach && length > 4.0 * reach {
            l.push(a);
        }
    }
    lines
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The edges of a surface z(x, y) over a 20 × 20 square.
    fn edges(z: impl Fn(f64, f64) -> f64, cutter: Cutter) -> Vec<Vec<DVec3>> {
        let n = 200;
        let p = |i: usize, j: usize| {
            let (x, y) = (0.1 * i as f64 - 10.0, 0.1 * j as f64 - 10.0);
            DVec3::new(x, y, z(x, y))
        };
        let tris: Vec<[DVec3; 3]> = (0..n)
            .flat_map(|j| (0..n).map(move |i| (i, j)))
            .flat_map(|(i, j)| [[p(i, j), p(i + 1, j), p(i + 1, j + 1)], [p(i, j), p(i + 1, j + 1), p(i, j + 1)]])
            .collect();
        let map = TopMap::from_triangles(&tris).unwrap();
        let tip = |x: f64, y: f64| map.drop_shape(x, y, &cutter);
        Finder { map: &map, cutter: &cutter, tip: &tip, dx: 0.4 }.edges(DVec2::splat(-10.0), DVec2::splat(10.0))
    }
    const BALL: Cutter = Cutter::Round { r: 2.0, rc: 2.0 };
    const FLAT: Cutter = Cutter::Round { r: 2.0, rc: 0.0 };
    const BULL: Cutter = Cutter::Round { r: 2.0, rc: 0.5 };

    /// A valley at 45° through the square: one line along its bottom.
    #[test]
    fn a_valley_gives_one_line() {
        for cutter in [BALL, FLAT, BULL] {
            let l = edges(|x, y| (x - 0.5 * y).abs(), cutter);
            assert_eq!(l.len(), 1, "{cutter:?}: {:?}", l.iter().map(|l| (l[0], l[l.len() - 1])).collect::<Vec<_>>());
            let off = l[0].iter().map(|p| (p.x - 0.5 * p.y).abs()).fold(0.0, f64::max);
            let long = l[0][0].distance(l[0][l[0].len() - 1]);
            assert!(off < 0.2 && long > 19.0, "{cutter:?}: {off} beside, {long} long");
        }
    }

    /// An engraving point narrower than the valley goes along its bottom too.
    #[test]
    fn a_pointed_tool_follows_a_valley_wider_than_it() {
        let tool = crate::cam::tool::CuttingToolSpec {
            kind: crate::cam::tool::ToolKind::ChamferMill,
            tip_angle_deg: Some(30.0),
            tip_diameter: 0.2,
            ..crate::cam::tool::CuttingToolSpec::end_mill(crate::scene::object_id::ToolId(1), "30°", 4.0)
        };
        let cone = crate::cam::heightfield::RemovalProfile::from_tool(&tool).cone_shape().unwrap();
        let cutter = Cutter::Cone { r: 2.0, cone };
        let l = edges(|x, y| (x - 0.5 * y).abs(), cutter);
        assert_eq!(l.len(), 1, "{:?}", l.iter().map(|l| (l[0], l[l.len() - 1])).collect::<Vec<_>>());
        let off = l[0].iter().map(|p| (p.x - 0.5 * p.y).abs()).fold(0.0, f64::max);
        assert!(off < 0.2 && l[0][0].distance(l[0][l[0].len() - 1]) > 19.0, "{off} beside");
        assert!(edges(|x, _| -x.abs(), cutter).is_empty(), "a ridge");
        assert!(edges(|x, y| 0.05 * (x * x + y * y), cutter).is_empty(), "a hollow");
    }

    /// A square block on a floor: one closed line round it, on the floor.
    #[test]
    fn a_wall_is_followed_at_its_foot() {
        for cutter in [BALL, FLAT, BULL] {
            let l = edges(|x, y| if x.abs().max(y.abs()) < 4.0 { 5.0 } else { 0.0 }, cutter);
            assert_eq!(l.len(), 1, "{cutter:?}");
            assert_eq!(l[0][0].truncate(), l[0][l[0].len() - 1].truncate(), "{cutter:?}: open");
            for p in &l[0] {
                // Distance to the block: the radius (cells count nearer).
                let d = DVec2::new((p.x.abs() - 4.0).max(0.0), (p.y.abs() - 4.0).max(0.0)).length();
                assert!((1.9..2.35).contains(&d) && p.z < 0.1, "{cutter:?}: {p} {d}");
            }
        }
    }

    /// A pocket with sharp corners: the line reaches into all four.
    #[test]
    fn the_corners_of_a_pocket_are_reached() {
        let l = edges(|x, y| if x.abs().max(y.abs()) < 6.0 { 0.0 } else { 5.0 }, BALL);
        assert_eq!(l.len(), 1, "{:?}", l.iter().map(|l| (l.len(), l[0], l[l.len() - 1])).collect::<Vec<_>>());
        for (sx, sy) in [(1.0, 1.0), (1.0, -1.0), (-1.0, 1.0), (-1.0, -1.0)] {
            let near = l[0].iter().map(|p| p.truncate().distance(DVec2::new(4.0 * sx, 4.0 * sy))).fold(f64::MAX, f64::min);
            assert!(near < 0.3, "{near} mm from the corner");
        }
        assert!(l[0].iter().all(|p| p.z < 0.1));
    }

    /// Hills, a hollow wider than the cutter, a ridge, a plateau's rim down
    /// to a gentle slope: nothing to follow.
    #[test]
    fn smooth_and_convex_places_have_none() {
        let shapes: [(&str, fn(f64, f64) -> f64); 5] = [
            ("hollow", |x, y| 0.05 * (x * x + y * y)),
            ("waves", |x, y| (0.4 * x).sin() + (0.3 * y).cos()),
            ("ridge", |x, _| -x.abs()),
            ("rim", |x, _| -x.max(0.0)),
            ("narrow slot", |x, _| if x.abs() < 1.0 { -5.0 } else { 0.0 }),
        ];
        for (name, z) in shapes {
            for cutter in [BALL, FLAT, BULL] {
                let l = edges(z, cutter);
                // (A flat bottom stands on two sides of any hollow.)
                if matches!(name, "hollow" | "waves") && cutter != BALL {
                    continue;
                }
                assert!(l.is_empty(), "{name} {cutter:?}: {} lines", l.len());
            }
        }
    }
}

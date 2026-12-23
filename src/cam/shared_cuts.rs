//! Plasma: plates laid a kerf apart share the cut between them.
//!
//! Straight edges of two plates that face each other one kerf apart are cut
//! by one line. Plates joined by such lines are a group: first the lines,
//! while everything still hangs in the sheet, last the frame round the group.
//! (The copies of a rectangle in a grid do the same, [`super::plasma`].)

use crate::cam::plasma::{PlasmaCut, PlasmaMaterial, PlasmaSettings, PlateContour, bounds, contains, cut_ring, dist_to, perimeter};
use crate::cam::toolpath_gen::adaptive::offset;
use glam::DVec2;

/// Edges this much off a kerf apart are still one cut [mm].
const KERF_TOL: f64 = 0.05;
/// Shorter common edges are not worth a pierce [mm].
pub const MIN_SHARED_MM: f64 = 10.0;

/// Plates cut together.
#[derive(Debug, Clone)]
pub struct CutGroup {
    pub cuts: Vec<PlasmaCut>,
    pub notes: Vec<String>,
}

/// The straight edges of a ring, counter-clockwise, short pieces of one line
/// joined.
pub fn straight_edges(ring: &[DVec2]) -> Vec<(DVec2, DVec2)> {
    let mut p: Vec<DVec2> = ring.to_vec();
    p.dedup_by(|a, b| a.distance(*b) < 1e-6);
    if p.len() > 1 && p[0].distance(p[p.len() - 1]) < 1e-6 {
        p.pop();
    }
    if p.len() < 3 {
        return Vec::new();
    }
    let n = p.len();
    if (0..n).map(|i| p[i].perp_dot(p[(i + 1) % n])).sum::<f64>() < 0.0 {
        p.reverse();
    }
    let dir = |i: usize| (p[(i + 1) % n] - p[i % n]).normalize_or_zero();
    let bends = |i: usize| dir(i + n - 1).perp_dot(dir(i % n)).abs() > 1e-5 || dir(i + n - 1).dot(dir(i % n)) < 0.0;
    let corners: Vec<usize> = (0..n).filter(|i| bends(*i)).collect();
    (0..corners.len()).map(|c| (p[corners[c]], p[corners[(c + 1) % corners.len()]])).collect()
}

/// The middle line of the kerf between two outline edges (each with its part
/// on the left), where they face each other one `kerf` apart.
pub fn shared_edge(f: (DVec2, DVec2), e: (DVec2, DVec2), kerf: f64) -> Option<(DVec2, DVec2)> {
    let d = f.1 - f.0;
    let len = d.length();
    if len < MIN_SHARED_MM {
        return None;
    }
    let (d, out) = (d / len, DVec2::new(d.y, -d.x) / len);
    let off = |p: DVec2| (p - f.0).dot(out) - kerf;
    if off(e.0).abs() > KERF_TOL || off(e.1).abs() > KERF_TOL || (e.1 - e.0).dot(d) >= 0.0 {
        return None;
    }
    let (a, b) = ((e.1 - f.0).dot(d).max(0.0), (e.0 - f.0).dot(d).min(len));
    (b - a >= MIN_SHARED_MM - 1e-6).then(|| (f.0 + d * a + out * (0.5 * kerf), f.0 + d * b + out * (0.5 * kerf)))
}

/// Per plate the straight edges of its outlines.
fn outline_edges(plate: &[PlateContour]) -> Vec<(DVec2, DVec2)> {
    plate.iter().filter(|c| !c.is_hole()).flat_map(|c| straight_edges(&c.points)).filter(|e| e.0.distance(e.1) >= MIN_SHARED_MM).collect()
}

/// The plates in groups that share cuts (a plate alone: a group of one), the
/// lines between them, and per plate the number of its group.
pub struct Groups {
    pub of: Vec<usize>,
    /// A plate of the two, and the middle of the kerf between them.
    pub lines: Vec<(usize, DVec2, DVec2)>,
}

pub fn groups(plates: &[Vec<PlateContour>], kerf: f64) -> Groups {
    let edges: Vec<_> = plates.iter().map(|p| outline_edges(p)).collect();
    let boxes: Vec<_> = plates.iter().map(|p| bounds(&p.iter().flat_map(|c| c.points.iter().copied()).collect::<Vec<_>>())).collect();
    let mut of: Vec<usize> = (0..plates.len()).collect();
    let mut lines = Vec::new();
    for i in 0..plates.len() {
        for j in i + 1..plates.len() {
            let room = DVec2::splat(kerf + 1.0);
            if (boxes[i].0 - room).cmpgt(boxes[j].1).any() || (boxes[j].0 - room).cmpgt(boxes[i].1).any() {
                continue;
            }
            for f in &edges[i] {
                for e in &edges[j] {
                    if let Some((a, b)) = shared_edge(*f, *e, kerf) {
                        lines.push((i, a, b));
                        let (gi, gj) = (of[i], of[j]);
                        of.iter_mut().filter(|g| **g == gj).for_each(|g| *g = gi);
                    }
                }
            }
        }
    }
    Groups { of, lines }
}

/// `p` is at least `d` from every plate and in none.
fn clear(plates: &[Vec<PlateContour>], p: DVec2, d: f64) -> bool {
    plates.iter().all(|c| c.iter().filter(|c| contains(&c.points, p)).count() % 2 == 0 && c.iter().all(|c| dist_to(&c.points, p) >= d))
}

/// Pieces of one straight line joined, over crossings with another kerf.
fn joined(mut lines: Vec<(DVec2, DVec2)>, kerf: f64) -> Vec<(DVec2, DVec2)> {
    let mut i = 0;
    while i < lines.len() {
        let (a, b) = lines[i];
        let d = (b - a).normalize_or_zero();
        let next = (0..lines.len()).find(|&j| {
            let (p, q) = lines[j];
            let on = |x: DVec2| (x - a).perp_dot(d).abs() < 0.05;
            let (lo, hi) = ((p - a).dot(d).min((q - a).dot(d)), (p - a).dot(d).max((q - a).dot(d)));
            j != i && on(p) && on(q) && lo < a.distance(b) + 1.5 * kerf && hi > -1.5 * kerf
        });
        match next {
            Some(j) => {
                let (p, q) = lines[j];
                let all = [0.0, (b - a).dot(d), (p - a).dot(d), (q - a).dot(d)];
                let (lo, hi) = (all.iter().copied().fold(f64::INFINITY, f64::min), all.iter().copied().fold(f64::NEG_INFINITY, f64::max));
                lines[i] = (a + d * lo, a + d * hi);
                lines.remove(j);
                i = 0;
            }
            None => i += 1,
        }
    }
    lines
}

/// One straight line between plates: from the end with room for a lead in
/// the scrap. `false`: none has, it starts in another line's kerf.
fn line_cut(a: DVec2, b: DVec2, plates: &[Vec<PlateContour>], s: &PlasmaSettings, m: &PlasmaMaterial) -> (PlasmaCut, bool) {
    let k = m.kerf;
    let d = (b - a).normalize_or_zero();
    // Half a kerf over: into the frame's cut or the crossing one.
    let (a, b) = (a - d * (0.5 * k), b + d * (0.5 * k));
    let room = |p: DVec2, at: DVec2| {
        clear(plates, p, 0.9 * k) && (0..=8).all(|i| clear(plates, p.lerp(at, i as f64 / 8.0), 0.5 * k - KERF_TOL))
    };
    let lead = s.lead_in.max(k);
    let found = [1.0, 0.7, 0.45].into_iter().find_map(|f| {
        [(a, b, -d), (b, a, d)].into_iter().find_map(|(from, to, back)| {
            [0.0f64, 35.0, -35.0, 60.0, -60.0]
                .into_iter()
                .map(|w| from + DVec2::from_angle(w.to_radians()).rotate(back) * (lead * f).max(k))
                .find(|p| room(*p, from))
                .map(|p| vec![p, from, to])
        })
    });
    let free = found.is_some();
    let path = found.unwrap_or_else(|| vec![a, b]);
    let close = perimeter(&path);
    let (cut, speed) = m.rules.apply(path, close, k);
    (PlasmaCut { pierce: cut[0], cut, speed, overcut: Vec::new(), feed: m.feed, hole: false, small_hole: false }, free)
}

/// The cuts of the group plate `i` is in (its openings apart): the lines
/// between the plates, then the frame. `None`: it shares no cut.
pub fn group_of(plates: &[Vec<PlateContour>], i: usize, s: &PlasmaSettings, m: &PlasmaMaterial) -> Result<Option<CutGroup>, String> {
    let k = m.kerf;
    let g = groups(plates, k);
    let members: Vec<usize> = (0..plates.len()).filter(|j| g.of[*j] == g.of[i]).collect();
    // Laid out for another kerf: one part's cut would run into the other.
    for &a in &members {
        let (lo, hi) = bounds(&plates[a].iter().flat_map(|c| c.points.iter().copied()).collect::<Vec<_>>());
        for (b, other) in plates.iter().enumerate().filter(|(b, _)| *b != a) {
            let near = |p: &DVec2| (*p - lo).min_element() > -k && (hi - *p).min_element() > -k;
            let close = |p: &[PlateContour], q: &[PlateContour], only_near: bool| {
                p.iter().flat_map(|c| &c.points).filter(|x| !only_near || near(x)).any(|x| q.iter().any(|c| dist_to(&c.points, *x) < k - 2.0 * KERF_TOL))
            };
            if close(other, &plates[a], true) || (bounds_meet(&plates[b], lo, hi, k) && close(&plates[a], other, false)) {
                return Err(t!("plasma.too_close", kerf = format!("{k:.2}")).into());
            }
        }
    }
    if members.len() < 2 {
        return Ok(None);
    }
    let mut notes = Vec::new();
    let lines: Vec<(DVec2, DVec2)> = g.lines.iter().filter(|l| g.of[l.0] == g.of[i]).map(|l| (l.1, l.2)).collect();
    let mut first: Vec<PlasmaCut> = Vec::new();
    let mut then = Vec::new();
    for (a, b) in joined(lines, k) {
        let (cut, free) = line_cut(a, b, plates, s, m);
        if free { first.push(cut) } else { then.push(cut) }
    }
    // Nearest next from the last pierce.
    let mut cuts: Vec<PlasmaCut> = Vec::new();
    while !first.is_empty() {
        let here = cuts.last().map_or(DVec2::ZERO, |c| c.cut[c.cut.len() - 1]);
        let n = (0..first.len()).min_by(|a, b| first[*a].pierce.distance(here).total_cmp(&first[*b].pierce.distance(here))).unwrap();
        cuts.push(first.swap_remove(n));
    }
    cuts.extend(then);
    // Round the group: the outlines grown by half the kerf, run together
    // where they touch. Scrap shut in between the plates first.
    const JOIN: f64 = 0.06;
    let outlines: Vec<Vec<(f64, f64)>> = members
        .iter()
        .flat_map(|j| plates[*j].iter().filter(|c| !c.is_hole()))
        .map(|c| {
            let mut r: Vec<(f64, f64)> = c.points[..c.points.len() - 1].iter().map(|p| (p.x, p.y)).collect();
            if area(&r) < 0.0 {
                r.reverse();
            }
            r
        })
        .collect();
    let grown = offset(&offset(&outlines, 0.5 * k + JOIN, false), -JOIN, false);
    let mut rings: Vec<Vec<(f64, f64)>> = grown.into_iter().filter(|r| r.len() >= 3).collect();
    rings.sort_by(|a, b| area(a).total_cmp(&area(b)));
    let free = |p: DVec2, d: f64| clear(plates, p, d);
    for r in rings {
        let hole = area(&r) < 0.0;
        let path: Vec<DVec2> = r.into_iter().map(|(x, y)| DVec2::new(x, y)).collect();
        let (lo, hi) = bounds(&path);
        match cut_ring(path, hole, None, (hi - lo).max_element(), s, m, Some(&free)) {
            Ok(c) => cuts.push(c),
            Err(e) => notes.push(e),
        }
    }
    Ok(Some(CutGroup { cuts, notes }))
}

fn bounds_meet(plate: &[PlateContour], lo: DVec2, hi: DVec2, d: f64) -> bool {
    let (a, b) = bounds(&plate.iter().flat_map(|c| c.points.iter().copied()).collect::<Vec<_>>());
    (a - DVec2::splat(d)).cmple(hi).all() && (lo - DVec2::splat(d)).cmple(b).all()
}

fn area(r: &[(f64, f64)]) -> f64 {
    let n = r.len();
    (0..n).map(|i| r[i].0 * r[(i + 1) % n].1 - r[(i + 1) % n].0 * r[i].1).sum::<f64>() * 0.5
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    fn poly(p: &[(f64, f64)]) -> Vec<PlateContour> {
        let mut points: Vec<DVec2> = p.iter().map(|q| DVec2::from(*q)).collect();
        points.push(points[0]);
        vec![PlateContour { points, depth: 0 }]
    }
    fn rect(x: f64, y: f64, w: f64, h: f64) -> Vec<PlateContour> {
        poly(&[(x, y), (x + w, y), (x + w, y + h), (x, y + h)])
    }

    /// Every outline has a cut half a kerf beside it, and no cut reaches into
    /// a plate. Returns the length cut on the plates' edges (no leads).
    pub fn check(plates: &[Vec<PlateContour>], cuts: &[PlasmaCut], kerf: f64) -> f64 {
        for c in cuts {
            for w in c.cut.windows(2) {
                let n = (w[0].distance(w[1]) / 0.5).ceil().max(1.0) as usize;
                for i in 0..=n {
                    let p = w[0].lerp(w[1], i as f64 / n as f64);
                    assert!(clear(plates, p, 0.5 * kerf - 0.06), "cut into a plate at {p}");
                }
            }
            assert!(clear(plates, c.pierce, 0.5 * kerf - 0.06), "pierced at {}", c.pierce);
        }
        for p in plates {
            for c in p.iter().filter(|c| !c.is_hole()) {
                for w in c.points.windows(2) {
                    let n = (w[0].distance(w[1]) / 1.0).ceil().max(1.0) as usize;
                    for i in 0..=n {
                        let q = w[0].lerp(w[1], i as f64 / n as f64);
                        let d = cuts.iter().map(|c| dist_to(&c.cut, q)).fold(f64::INFINITY, f64::min);
                        assert!(d < 0.75 * kerf, "not cut at {q}: {d}");
                    }
                }
            }
        }
        cuts.iter().map(|c| perimeter(&c.cut)).sum()
    }

    fn settings() -> (PlasmaSettings, PlasmaMaterial) {
        (PlasmaSettings { lead_out: 2.0, ..Default::default() }, PlasmaMaterial::example())
    }

    #[test]
    fn two_rectangles_of_different_height_share_one_cut() {
        let (s, m) = settings();
        let plates = [rect(0.0, 0.0, 100.0, 80.0), rect(101.0, 0.0, 60.0, 50.0), rect(200.0, 0.0, 30.0, 30.0)];
        let g = group_of(&plates, 1, &s, &m).unwrap().expect("a group");
        assert!(g.notes.is_empty());
        assert_eq!(g.cuts.len(), 2, "a line and the frame");
        let len = check(&plates[..2], &g.cuts, m.kerf);
        assert!(len < 360.0 + 220.0 - 50.0 + 25.0, "{len}: the common 50 mm cut once");
        assert!(group_of(&plates, 2, &s, &m).unwrap().is_none(), "the third alone");
    }

    #[test]
    fn a_block_of_four_and_triangles_and_a_shut_in_gap() {
        let (s, m) = settings();
        let k = m.kerf;
        // 2 × 2: one line each way over the crossing.
        let four: Vec<_> = (0..4).map(|i| rect((i % 2) as f64 * (50.0 + k), (i / 2) as f64 * (40.0 + k), 50.0, 40.0)).collect();
        let g = group_of(&four, 0, &s, &m).unwrap().unwrap();
        assert_eq!(g.cuts.len(), 3);
        check(&four, &g.cuts, k);
        // Two triangles over their long edge.
        let n = DVec2::new(1.0, 1.0).normalize() * k;
        let tri = [poly(&[(0.0, 0.0), (100.0, 0.0), (0.0, 100.0)]), poly(&[(100.0 + n.x, n.y), (100.0 + n.x, 100.0 + n.y), (n.x, 100.0 + n.y)])];
        let g = group_of(&tri, 0, &s, &m).unwrap().unwrap();
        assert_eq!(g.cuts.len(), 2);
        check(&tri, &g.cuts, k);
        // A pinwheel: four bars round a shut in square, lines without room
        // for a lead from outside among them.
        let wheel = [rect(0.0, 0.0, 80.0, 30.0), rect(80.0 + k, 0.0, 30.0, 80.0), rect(31.0, 80.0 + k, 80.0 + k - 1.0, 30.0), rect(0.0, 30.0 + k, 30.0, 80.0)];
        let g = group_of(&wheel, 2, &s, &m).unwrap().unwrap();
        check(&wheel, &g.cuts, k);
        assert!(g.cuts.iter().any(|c| c.hole), "the scrap in the middle");
        assert!(!g.cuts.last().unwrap().hole, "the frame last");
    }

    #[test]
    fn plates_closer_than_the_kerf_are_refused() {
        let (s, mut m) = settings();
        let plates = [rect(0.0, 0.0, 100.0, 80.0), rect(101.0, 0.0, 60.0, 50.0)];
        m.kerf = 1.5;
        assert!(group_of(&plates, 0, &s, &m).is_err());
        assert!(group_of(&plates, 1, &s, &m).is_err());
    }
}

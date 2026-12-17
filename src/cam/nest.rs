//! Plasma: different plates laid out on sheets by their true outlines.
//!
//! The sheet is a fine grid. A part covers every cell its region touches; a
//! placed part blocks every cell its region grown by the gap touches. Both are
//! rounded outwards, so two parts never come closer than the gap. A part's
//! openings stay free: small parts go into large openings.
//!
//! Greedy: the parts one after the other (several orders tried), each in the
//! turn and at the place that leaves the sheet used the shortest from the
//! left. Good, not proven to be the tightest.

use crate::cam::toolpath_gen::adaptive::offset;
use glam::DVec2;
use serde::{Deserialize, Serialize};

/// The sheets to lay out on.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct SheetSettings {
    pub width: f64,
    pub height: f64,
    /// Free edge of the sheet [mm].
    pub margin: f64,
    /// Parts are turned in steps of this [deg]; 0: not at all.
    pub step_deg: f64,
}

impl Default for SheetSettings {
    fn default() -> Self {
        Self { width: 2000.0, height: 1000.0, margin: 10.0, step_deg: 90.0 }
    }
}

/// A plate to lay out, `count` times.
#[derive(Debug, Clone)]
pub struct NestPart {
    /// Closed rings (first point repeated or not): outlines and openings.
    pub rings: Vec<Vec<DVec2>>,
    pub count: usize,
}

/// A part on a sheet: turned about its own zero, then moved by `at` (from
/// the sheet's lower left corner).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Placed {
    pub part: usize,
    pub angle_deg: f64,
    pub at: DVec2,
}

impl Placed {
    pub fn apply(&self, p: DVec2) -> DVec2 {
        DVec2::from_angle(self.angle_deg.to_radians()).rotate(p) + self.at
    }
}

#[derive(Debug, Clone, Default)]
pub struct Nesting {
    pub sheets: Vec<Vec<Placed>>,
    /// Pieces per part that fit no empty sheet.
    pub left: Vec<usize>,
}

/// Area of the part [mm²]: outlines less openings.
pub fn area(rings: &[Vec<DVec2>]) -> f64 {
    oriented(rings).iter().map(|r| signed(r)).sum()
}

fn signed(r: &[(f64, f64)]) -> f64 {
    let n = r.len();
    (0..n).map(|i| r[i].0 * r[(i + 1) % n].1 - r[(i + 1) % n].0 * r[i].1).sum::<f64>() * 0.5
}

fn inside(poly: &[(f64, f64)], p: (f64, f64)) -> bool {
    let n = poly.len();
    (0..n).filter(|&i| {
        let (a, b) = (poly[i], poly[(i + 1) % n]);
        (a.1 > p.1) != (b.1 > p.1) && p.0 < a.0 + (p.1 - a.1) / (b.1 - a.1) * (b.0 - a.0)
    }).count() % 2 == 1
}

/// Outlines counter-clockwise, openings clockwise (by how many rings a ring
/// lies in).
fn oriented(rings: &[Vec<DVec2>]) -> Vec<Vec<(f64, f64)>> {
    let mut out: Vec<Vec<(f64, f64)>> = rings
        .iter()
        .map(|r| {
            let mut r: Vec<(f64, f64)> = r.iter().map(|p| (p.x, p.y)).collect();
            r.dedup();
            if r.len() > 1 && r.first() == r.last() {
                r.pop();
            }
            r
        })
        .filter(|r| r.len() >= 3)
        .collect();
    let hole: Vec<bool> = (0..out.len()).map(|i| (0..out.len()).filter(|&j| j != i && inside(&out[j], out[i][0])).count() % 2 == 1).collect();
    for (r, hole) in out.iter_mut().zip(hole) {
        if (signed(r) < 0.0) != hole {
            r.reverse();
        }
    }
    out
}

/// Cells per column: runs `(column, first row, last row)`.
type Runs = Vec<(usize, usize, usize)>;

/// The cells whose middle lies in `rings`; `lo` is the corner of cell (0, 0).
fn raster(rings: &[Vec<(f64, f64)>], lo: DVec2, cell: f64) -> Runs {
    let mut cross: Vec<Vec<f64>> = Vec::new();
    for r in rings {
        for i in 0..r.len() {
            let (mut a, mut b) = (r[i], r[(i + 1) % r.len()]);
            if a.0 > b.0 {
                std::mem::swap(&mut a, &mut b);
            }
            // Columns whose middle lies in [a.x, b.x).
            let first = ((a.0 - lo.x) / cell - 0.5).ceil().max(0.0) as usize;
            let end = ((b.0 - lo.x) / cell - 0.5).ceil().max(0.0) as usize;
            for c in first..end {
                let x = lo.x + (c as f64 + 0.5) * cell;
                if cross.len() <= c {
                    cross.resize(c + 1, Vec::new());
                }
                cross[c].push(a.1 + (x - a.0) / (b.0 - a.0) * (b.1 - a.1));
            }
        }
    }
    let mut runs = Vec::new();
    for (c, ys) in cross.iter_mut().enumerate() {
        ys.sort_by(f64::total_cmp);
        for y in ys.chunks_exact(2) {
            let a = ((y[0] - lo.y) / cell - 0.5).ceil().max(0.0) as usize;
            let b = ((y[1] - lo.y) / cell - 0.5).floor();
            if b >= a as f64 {
                runs.push((c, a, b as usize));
            }
        }
    }
    runs
}

/// A part in one turn.
struct Turned {
    angle: f64,
    /// Corner of its box, turned about its own zero.
    lo: DVec2,
    size: DVec2,
    /// What it needs free, and what it blocks; cell (0, 0) lies [`Grid::pad`]
    /// cells below its box.
    needs: Runs,
    blocks: Runs,
}

struct Grid {
    cell: f64,
    /// Cells round the usable area, for what the rounding puts outside it.
    pad: usize,
    usable: DVec2,
    words: usize,
    cols: usize,
}

impl Grid {
    fn turned(&self, part: &NestPart, angle: f64, gap: f64) -> Turned {
        let turn = DVec2::from_angle(angle.to_radians());
        let rings: Vec<Vec<DVec2>> = part.rings.iter().map(|r| r.iter().map(|p| turn.rotate(*p)).collect()).collect();
        let all = || rings.iter().flatten();
        let lo = all().fold(DVec2::INFINITY, |a, p| a.min(*p));
        let hi = all().fold(DVec2::NEG_INFINITY, |a, p| a.max(*p));
        let rings = oriented(&rings);
        // A cell the region touches has its middle within half its diagonal.
        let half = 0.7072 * self.cell;
        let corner = lo - DVec2::splat(self.pad as f64 * self.cell);
        let cells = |d: f64| raster(&offset(&rings, d + 0.01, true), corner, self.cell);
        let mut needs = cells(half);
        // Long runs first, from all over the part: a conflict shows early.
        needs.sort_by_key(|r| std::cmp::Reverse(r.2 - r.1));
        Turned { angle, lo, size: hi - lo, needs, blocks: cells(half + gap) }
    }

    /// Positions (cells) the part's box can take, in x and y.
    fn room(&self, t: &Turned) -> Option<(usize, usize)> {
        let free = self.usable - t.size + DVec2::splat(1e-6);
        (free.x >= 0.0 && free.y >= 0.0).then(|| ((free.x / self.cell) as usize, (free.y / self.cell) as usize))
    }
}

/// A sheet's blocked cells, a bit per row.
struct Sheet {
    bits: Vec<u64>,
    placed: Vec<Placed>,
    /// Used length from the left [mm].
    used: f64,
    /// Per part and turn the first position still worth a look: the sheet only
    /// fills. `None`: none left.
    from: std::collections::HashMap<(usize, usize), Option<(usize, usize)>>,
}

impl Sheet {
    /// The highest blocked row of `a..=b` in column `c`.
    fn blocked(&self, g: &Grid, c: usize, a: usize, b: usize) -> Option<usize> {
        let col = &self.bits[c * g.words..(c + 1) * g.words];
        for w in (a / 64..=b / 64).rev() {
            let mut v = col[w];
            if w == b / 64 {
                v &= u64::MAX >> (63 - b % 64);
            }
            if w == a / 64 {
                v &= u64::MAX << (a % 64);
            }
            if v != 0 {
                return Some(w * 64 + 63 - v.leading_zeros() as usize);
            }
        }
        None
    }

    /// The first free position of the part, left to right, then bottom up.
    fn first_fit(&mut self, g: &Grid, key: (usize, usize), t: &Turned) -> Option<(usize, usize)> {
        let (nx, ny) = g.room(t)?;
        let mut at = self.from.get(&key).copied().unwrap_or(Some((0, 0)))?;
        let found = 'found: loop {
            let (x, mut y) = at;
            'row: while y <= ny {
                for &(c, a, b) in &t.needs {
                    if let Some(p) = self.blocked(g, c + x, a + y, b + y) {
                        // This run is clear of it only from here on.
                        y = p + 1 - a;
                        continue 'row;
                    }
                }
                break 'found Some((x, y));
            }
            if x == nx {
                break None;
            }
            at = (x + 1, 0);
        };
        self.from.insert(key, found);
        found
    }

    fn place(&mut self, g: &Grid, part: usize, t: &Turned, at: (usize, usize), margin: f64) {
        for &(c, a, b) in &t.blocks {
            for r in a + at.1..=b + at.1 {
                self.bits[(c + at.0) * g.words + r / 64] |= 1 << (r % 64);
            }
        }
        let corner = DVec2::new(at.0 as f64, at.1 as f64) * g.cell;
        self.used = self.used.max(corner.x + t.size.x);
        self.placed.push(Placed { part, angle_deg: t.angle, at: corner + DVec2::splat(margin) - t.lo });
    }
}

/// Lays out `parts`, `gap` apart.
pub fn nest(parts: &[NestPart], sheet: &SheetSettings, gap: f64) -> Nesting {
    let usable = DVec2::new(sheet.width, sheet.height) - DVec2::splat(2.0 * sheet.margin);
    let total: Vec<usize> = parts.iter().map(|p| if p.rings.iter().any(|r| r.len() >= 3) { p.count } else { 0 }).collect();
    if usable.min_element() <= 0.0 {
        return Nesting { sheets: Vec::new(), left: total };
    }
    let cell = (usable.max_element() / 6000.0).max(0.1);
    let pad = ((gap + 0.02) / cell).ceil() as usize + 2;
    let rows = (usable.y / cell).ceil() as usize + 2 * pad + 2;
    let g = Grid { cell, pad, usable, words: rows / 64 + 1, cols: (usable.x / cell).ceil() as usize + 2 * pad + 2 };
    let turns = if sheet.step_deg > 0.0 { (360.0 / sheet.step_deg.max(1.0) - 1e-9).ceil() as usize } else { 1 };
    let turned: Vec<Vec<Turned>> = std::thread::scope(|s| {
        let jobs: Vec<_> = parts
            .iter()
            .map(|p| {
                let g = &g;
                s.spawn(move || (0..turns).map(|k| g.turned(p, k as f64 * sheet.step_deg, gap)).collect::<Vec<_>>())
            })
            .collect();
        jobs.into_iter().map(|j| j.join().expect("part outline")).collect()
    });
    // Orders to try: large parts first, by area, by box, by the longer side.
    let boxed = |i: usize| turned[i][0].size;
    let keys: [Box<dyn Fn(usize) -> f64>; 3] =
        [Box::new(|i| area(&parts[i].rings)), Box::new(|i| boxed(i).x * boxed(i).y), Box::new(|i| boxed(i).max_element())];
    let mut orders: Vec<Vec<usize>> = Vec::new();
    for key in &keys {
        let mut o: Vec<usize> = (0..parts.len()).filter(|i| total[*i] > 0).collect();
        o.sort_by(|a, b| key(*b).total_cmp(&key(*a)));
        if !orders.contains(&o) {
            orders.push(o);
        }
    }
    let run = |order: &[usize]| {
        let mut sheets: Vec<Sheet> = Vec::new();
        let mut left = vec![0; parts.len()];
        for &i in order {
            for n in 0..total[i] {
                let mut best: Option<(usize, usize, (usize, usize), [f64; 3])> = None;
                for k in 0..=sheets.len() {
                    if k == sheets.len() {
                        sheets.push(Sheet { bits: vec![0; g.words * g.cols], placed: Vec::new(), used: 0.0, from: Default::default() });
                    }
                    for (j, t) in turned[i].iter().enumerate() {
                        if let Some(at) = sheets[k].first_fit(&g, (i, j), t) {
                            let right = at.0 as f64 * g.cell + t.size.x;
                            let score = [sheets[k].used.max(right), right, at.1 as f64 * g.cell + t.size.y];
                            if best.as_ref().is_none_or(|b| score.partial_cmp(&b.3) == Some(std::cmp::Ordering::Less)) {
                                best = Some((k, j, at, score));
                            }
                        }
                    }
                    if best.is_some() {
                        break;
                    }
                }
                match best {
                    Some((k, j, at, _)) => sheets[k].place(&g, i, &turned[i][j], at, sheet.margin),
                    None => {
                        // On no empty sheet either: none of its kind.
                        left[i] = total[i] - n;
                        break;
                    }
                }
            }
        }
        sheets.retain(|s| !s.placed.is_empty());
        (sheets, left)
    };
    let run = &run;
    let results: Vec<(Vec<Sheet>, Vec<usize>)> = orders.iter().map(|o| run(o)).collect();
    let best = results.into_iter().min_by(|a, b| {
        let last = |s: &[Sheet]| s.last().map_or(0.0, |s| s.used);
        a.0.len().cmp(&b.0.len()).then(last(&a.0).total_cmp(&last(&b.0)))
    });
    let (sheets, left) = best.unwrap_or_default();
    Nesting { sheets: sheets.into_iter().map(|s| s.placed).collect(), left }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rect(w: f64, h: f64) -> Vec<DVec2> {
        vec![DVec2::ZERO, DVec2::new(w, 0.0), DVec2::new(w, h), DVec2::new(0.0, h), DVec2::ZERO]
    }
    fn circle(c: DVec2, r: f64) -> Vec<DVec2> {
        (0..=96).map(|i| c + r * DVec2::from_angle(std::f64::consts::TAU * i as f64 / 96.0)).collect()
    }
    fn part(rings: Vec<Vec<DVec2>>, count: usize) -> NestPart {
        NestPart { rings, count }
    }
    fn sheet(width: f64, height: f64, step_deg: f64) -> SheetSettings {
        SheetSettings { width, height, margin: 10.0, step_deg }
    }

    /// Every part on the sheet inside the margin, every two at least `gap`
    /// apart and none in the material of another.
    fn check(parts: &[NestPart], s: &SheetSettings, gap: f64, n: &Nesting) {
        for sheet in &n.sheets {
            let rings: Vec<Vec<Vec<(f64, f64)>>> = sheet
                .iter()
                .map(|p| oriented(&parts[p.part].rings.iter().map(|r| r.iter().map(|q| p.apply(*q)).collect()).collect::<Vec<_>>()))
                .collect();
            for r in rings.iter().flatten().flatten() {
                let e = s.margin - 1e-3;
                assert!(r.0 >= e && r.1 >= e && r.0 <= s.width - e && r.1 <= s.height - e, "{r:?} off the sheet");
            }
            let solid = |rs: &[Vec<(f64, f64)>], p| rs.iter().filter(|r| inside(r, p)).count() % 2 == 1;
            let seg = |a: (f64, f64), b: (f64, f64), p: (f64, f64)| {
                let (a, b, p) = (DVec2::from(a), DVec2::from(b), DVec2::from(p));
                let t = ((p - a).dot(b - a) / (b - a).length_squared().max(1e-18)).clamp(0.0, 1.0);
                p.distance(a.lerp(b, t))
            };
            for i in 0..rings.len() {
                for j in 0..rings.len() {
                    if i == j {
                        continue;
                    }
                    for p in rings[i].iter().flatten() {
                        assert!(!solid(&rings[j], *p), "part {i} in part {j}");
                        let d = rings[j].iter().flat_map(|r| (0..r.len()).map(move |k| seg(r[k], r[(k + 1) % r.len()], *p))).fold(f64::INFINITY, f64::min);
                        assert!(d >= gap - 1e-3, "{d} between {i} and {j}");
                    }
                }
            }
        }
        for (i, p) in parts.iter().enumerate() {
            let n = n.sheets.iter().flatten().filter(|q| q.part == i).count() + n.left[i];
            assert_eq!(n, p.count, "part {i}");
        }
    }

    #[test]
    fn rectangles_fill_a_sheet_and_go_on_to_the_next() {
        // 5 × 4 of 100 × 50 with 5 mm between them take 520 × 215; a little
        // room for the grid's rounding.
        let parts = [part(vec![rect(100.0, 50.0)], 25)];
        let s = sheet(542.0, 237.0, 0.0);
        let n = nest(&parts, &s, 5.0);
        check(&parts, &s, 5.0, &n);
        assert_eq!(n.sheets.iter().map(Vec::len).collect::<Vec<_>>(), [20, 5]);
    }

    #[test]
    fn a_small_part_goes_into_a_large_opening() {
        let ring = part(vec![circle(DVec2::ZERO, 100.0), circle(DVec2::ZERO, 80.0)], 1);
        let parts = [part(vec![rect(60.0, 60.0)], 1), ring];
        let s = sheet(225.0, 225.0, 90.0);
        let n = nest(&parts, &s, 6.0);
        check(&parts, &s, 6.0, &n);
        assert_eq!(n.sheets.len(), 1);
        assert_eq!(n.left, [0, 0]);
    }

    #[test]
    fn turned_triangles_lie_closer() {
        let parts = [part(vec![vec![DVec2::ZERO, DVec2::new(100.0, 0.0), DVec2::new(0.0, 100.0)]], 8)];
        let used = |step: f64| {
            let s = sheet(1000.0, 130.0, step);
            let n = nest(&parts, &s, 4.0);
            check(&parts, &s, 4.0, &n);
            assert_eq!(n.sheets.len(), 1);
            n.sheets[0].iter().flat_map(|p| parts[0].rings[0].iter().map(move |q| p.apply(*q).x)).fold(0.0, f64::max)
        };
        let (fixed, turned) = (used(0.0), used(180.0));
        assert!(turned < 0.65 * fixed, "{turned} / {fixed}");
    }

    #[test]
    fn what_fits_no_sheet_is_reported() {
        let parts = [part(vec![rect(300.0, 20.0)], 2), part(vec![rect(50.0, 50.0)], 1)];
        let s = sheet(200.0, 200.0, 90.0);
        let n = nest(&parts, &s, 5.0);
        check(&parts, &s, 5.0, &n);
        assert_eq!(n.left, [2, 0]);
        assert_eq!(n.sheets.len(), 1);
        assert_eq!(nest(&parts, &sheet(15.0, 200.0, 90.0), 5.0).left, [2, 1]);
    }

    #[test]
    fn many_different_parts_on_a_large_sheet() {
        let l = |a: f64, b: f64, t: f64| {
            vec![DVec2::ZERO, DVec2::new(a, 0.0), DVec2::new(a, t), DVec2::new(t, t), DVec2::new(t, b), DVec2::new(0.0, b)]
        };
        let mut parts = vec![part(vec![circle(DVec2::ZERO, 150.0), circle(DVec2::ZERO, 110.0)], 4)];
        for i in 0..8 {
            let f = i as f64;
            parts.push(part(vec![l(120.0 + 20.0 * f, 90.0 + 15.0 * f, 30.0)], 6));
            parts.push(part(vec![circle(DVec2::ZERO, 15.0 + 4.0 * f)], 8));
        }
        let s = sheet(3000.0, 1500.0, 45.0);
        let t = std::time::Instant::now();
        let n = nest(&parts, &s, 6.0);
        let took = t.elapsed();
        check(&parts, &s, 6.0, &n);
        let used = n.sheets[0].iter().flat_map(|p| parts[p.part].rings[0].iter().map(move |q| p.apply(*q).x)).fold(0.0, f64::max);
        let fill = parts.iter().map(|p| area(&p.rings) * p.count as f64).sum::<f64>() / (used * 1480.0);
        eprintln!("{} sheets, {used:.0} mm, {:.0} %, {took:?}", n.sheets.len(), fill * 100.0);
        assert_eq!(n.sheets.len(), 1);
        assert!(fill > 0.5, "{fill}");
        assert!(took.as_secs() < 60, "{took:?}");
    }
}

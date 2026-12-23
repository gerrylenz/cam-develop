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
//!
//! [`optimise`] searches on from there for a set time: many orders on every
//! core, and parts put edge to edge a kerf apart, so that they share the cut
//! ([`super::shared_cuts`]).

use crate::cam::shared_cuts::{MIN_SHARED_MM, shared_edge, straight_edges};
use crate::cam::toolpath_gen::adaptive::offset;
use glam::DVec2;
use serde::{Deserialize, Serialize};
use std::collections::HashMap;
use std::rc::Rc;
use std::sync::Mutex;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering::Relaxed};

/// The sheets to lay out on.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct SheetSettings {
    pub width: f64,
    pub height: f64,
    /// Free edge of the sheet [mm].
    pub margin: f64,
    /// Parts are turned in steps of this [deg]; 0: not at all,
    /// [`ANY_TURN`]: freely.
    pub step_deg: f64,
    /// Parts may lie a kerf apart and share their straight cuts.
    pub share: bool,
}

/// [`SheetSettings::step_deg`]: turned by any angle.
pub const ANY_TURN: f64 = -1.0;

impl Default for SheetSettings {
    fn default() -> Self {
        Self { width: 2000.0, height: 1000.0, margin: 10.0, step_deg: ANY_TURN, share: true }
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
    /// Length of the cuts two parts share [mm].
    pub shared: f64,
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
        return Nesting { sheets: Vec::new(), left: total, shared: 0.0 };
    }
    let cell = (usable.max_element() / 6000.0).max(0.1);
    let pad = ((gap + 0.02) / cell).ceil() as usize + 2;
    let rows = (usable.y / cell).ceil() as usize + 2 * pad + 2;
    let g = Grid { cell, pad, usable, words: rows / 64 + 1, cols: (usable.x / cell).ceil() as usize + 2 * pad + 2 };
    let step = if sheet.step_deg < 0.0 { 15.0 } else { sheet.step_deg };
    let turns = if step > 0.0 { (360.0 / step.max(1.0) - 1e-9).ceil() as usize } else { 1 };
    let turned: Vec<Vec<Turned>> = std::thread::scope(|s| {
        let jobs: Vec<_> = parts
            .iter()
            .map(|p| {
                let g = &g;
                s.spawn(move || (0..turns).map(|k| g.turned(p, k as f64 * step, gap)).collect::<Vec<_>>())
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
    Nesting { sheets: sheets.into_iter().map(|s| s.placed).collect(), left, shared: 0.0 }
}

/// What the search works with.
#[derive(Debug, Clone, Copy)]
pub struct Search {
    /// Between parts that share no cut [mm].
    pub gap: f64,
    /// Between parts that do [mm].
    pub kerf: f64,
    pub seconds: f64,
}

/// The search as it runs: the window reads it and may end it.
#[derive(Default)]
pub struct Progress {
    pub stop: AtomicBool,
    pub tried: AtomicUsize,
    best: Mutex<Option<(Cost, Nesting, Vec<usize>)>>,
}

impl Progress {
    pub fn best(&self) -> Option<Nesting> {
        self.best.lock().unwrap().as_ref().map(|b| b.1.clone())
    }
}

/// Pieces left over, sheets, then material and cutting together.
type Cost = (usize, usize, f64);

/// A part in one turn, for the exact test.
struct Shape {
    angle: f64,
    lo: DVec2,
    hi: DVec2,
    /// Turned about the part's zero, outlines counter-clockwise.
    rings: Vec<Vec<DVec2>>,
    edges: Vec<(DVec2, DVec2)>,
    /// Grown by the gap, for the grid.
    grown: Vec<Vec<(f64, f64)>>,
}

struct Piece {
    part: usize,
    at: DVec2,
    shape: Rc<Shape>,
}

impl Piece {
    fn bounds(&self) -> (DVec2, DVec2) {
        (self.shape.lo + self.at, self.shape.hi + self.at)
    }
}

/// Direction [deg].
fn heading(d: DVec2) -> f64 {
    d.y.atan2(d.x).to_degrees()
}

/// Distance of two segments; 0 when they cross.
fn seg_distance(a: (DVec2, DVec2), b: (DVec2, DVec2)) -> f64 {
    let side = |s: (DVec2, DVec2), p: DVec2| (s.1 - s.0).perp_dot(p - s.0);
    if side(a, b.0) * side(a, b.1) < 0.0 && side(b, a.0) * side(b, a.1) < 0.0 {
        return 0.0;
    }
    let to = |s: (DVec2, DVec2), p: DVec2| {
        let d = s.1 - s.0;
        p.distance(s.0 + d * ((p - s.0).dot(d) / d.length_squared().max(1e-18)).clamp(0.0, 1.0))
    };
    to(a, b.0).min(to(a, b.1)).min(to(b, a.0)).min(to(b, a.1))
}

fn solid(rings: &[Vec<DVec2>], at: DVec2, p: DVec2) -> bool {
    let p = p - at;
    let n: usize = rings
        .iter()
        .map(|r| {
            (0..r.len())
                .filter(|&i| {
                    let (a, b) = (r[i], r[(i + 1) % r.len()]);
                    (a.y > p.y) != (b.y > p.y) && p.x < a.x + (p.y - a.y) / (b.y - a.y) * (b.x - a.x)
                })
                .count()
        })
        .sum();
    n % 2 == 1
}

/// Distance between two placed parts, counted up to `far`; 0 when one is in
/// the other's material.
fn distance(a: (&Shape, DVec2), b: (&Shape, DVec2), far: f64) -> f64 {
    let mut best = far;
    let segs = |s: (&Shape, DVec2), lo: DVec2, hi: DVec2| -> Vec<(DVec2, DVec2)> {
        s.0.rings
            .iter()
            .flat_map(|r| (0..r.len()).map(move |i| (r[i] + s.1, r[(i + 1) % r.len()] + s.1)))
            .filter(|(p, q)| p.min(*q).cmple(hi).all() && p.max(*q).cmpge(lo).all())
            .collect()
    };
    let room = DVec2::splat(far);
    let (sa, sb) = (segs(a, b.0.lo + b.1 - room, b.0.hi + b.1 + room), segs(b, a.0.lo + a.1 - room, a.0.hi + a.1 + room));
    for s in &sa {
        for t in &sb {
            if s.0.max(s.1).x + best < t.0.min(t.1).x || t.0.max(t.1).x + best < s.0.min(s.1).x {
                continue;
            }
            best = best.min(seg_distance(*s, *t));
        }
        if best == 0.0 {
            return 0.0;
        }
    }
    let within = |a: (&Shape, DVec2), b: (&Shape, DVec2)| a.0.rings.iter().any(|r| solid(&b.0.rings, b.1, r[0] + a.1));
    if within(a, b) || within(b, a) { 0.0 } else { best }
}

/// One search thread's tools.
struct Layouter<'a> {
    parts: &'a [NestPart],
    turned: &'a [Vec<Turned>],
    local: &'a [Vec<(DVec2, DVec2)>],
    g: &'a Grid,
    sheet: &'a SheetSettings,
    s: &'a Search,
    shapes: HashMap<(usize, i64), Rc<Shape>>,
}

impl Layouter<'_> {
    fn shape(&mut self, part: usize, angle: f64) -> Rc<Shape> {
        let key = (part, (angle * 1e6).round() as i64);
        if let Some(s) = self.shapes.get(&key) {
            return s.clone();
        }
        let turn = DVec2::from_angle(angle.to_radians());
        let rings: Vec<Vec<DVec2>> = self.parts[part].rings.iter().map(|r| r.iter().map(|p| turn.rotate(*p)).collect()).collect();
        let xy = oriented(&rings);
        let grown = offset(&xy, self.s.gap + 0.7072 * self.g.cell + 0.01, true);
        let rings: Vec<Vec<DVec2>> = xy.into_iter().map(|r| r.into_iter().map(DVec2::from).collect()).collect();
        let all = || rings.iter().flatten().copied();
        let s = Rc::new(Shape {
            angle,
            lo: all().fold(DVec2::INFINITY, DVec2::min),
            hi: all().fold(DVec2::NEG_INFINITY, DVec2::max),
            edges: self.local[part].iter().map(|e| (turn.rotate(e.0), turn.rotate(e.1))).collect(),
            rings,
            grown,
        });
        self.shapes.insert(key, s.clone());
        s
    }

    fn allowed(&self, angle: f64) -> bool {
        let step = self.sheet.step_deg;
        let off = |m: f64| (angle / m - (angle / m).round()).abs() * m;
        step < 0.0 || off(if step > 0.0 { step } else { 360.0 }) < 1e-6
    }

    /// Cuts a part there would share with those on the sheet [mm]; `None`:
    /// it lies too close to one.
    fn fits(&self, on: &[Piece], shape: &Shape, at: DVec2) -> Option<f64> {
        let (k, gap) = (self.s.kerf, self.s.gap);
        let (lo, hi) = (shape.lo + at, shape.hi + at);
        let mut shared = 0.0;
        let mut corner = false;
        for p in on {
            let (a, b) = p.bounds();
            let room = DVec2::splat(gap);
            if (lo - room).cmpgt(b).any() || (a - room).cmpgt(hi).any() {
                continue;
            }
            let d = distance((shape, at), (&p.shape, p.at), gap);
            if d >= gap - 1e-6 {
                continue;
            }
            if d < k - 0.02 {
                return None;
            }
            let mut common = 0.0;
            for f in &p.shape.edges {
                for e in &shape.edges {
                    if let Some((a, b)) = shared_edge((f.0 + p.at, f.1 + p.at), (e.0 + at, e.1 + at), k) {
                        common += a.distance(b);
                    }
                }
            }
            // Over the corner of a block of four: no common edge, but as close.
            if common == 0.0 {
                if d > 1.6 * k {
                    return None;
                }
                corner = true;
            }
            shared += common;
        }
        (!corner || shared > 0.0).then_some(shared)
    }

    /// Lays the pieces out in this order. `bias`: what a shared millimetre is
    /// worth in used length. `None`: stopped.
    fn run(&mut self, order: &[usize], bias: f64, stop: &AtomicBool) -> Option<Nesting> {
        let (g, usable) = (self.g, self.g.usable);
        let mut sheets: Vec<(Sheet, Vec<Piece>)> = Vec::new();
        let mut left = vec![0; self.parts.len()];
        let mut total = 0.0;
        for &i in order {
            if stop.load(Relaxed) {
                return None;
            }
            if left[i] > 0 {
                left[i] += 1;
                continue;
            }
            let mut best: Option<(f64, usize, Rc<Shape>, DVec2, f64)> = None;
            for k in 0..=sheets.len() {
                if k == sheets.len() {
                    let empty = Sheet { bits: vec![0; g.words * g.cols], placed: Vec::new(), used: 0.0, from: Default::default() };
                    sheets.push((empty, Vec::new()));
                }
                let used = sheets[k].0.used;
                let cost = |lo: DVec2, hi: DVec2, shared: f64| used.max(hi.x) + 0.1 * hi.x + 0.05 * hi.y + 0.01 * lo.x - bias * shared;
                for (j, t) in self.turned[i].iter().enumerate() {
                    if let Some(at) = sheets[k].0.first_fit(g, (i, j), t) {
                        let lo = DVec2::new(at.0 as f64, at.1 as f64) * g.cell;
                        let c = cost(lo, lo + t.size, 0.0);
                        if best.as_ref().is_none_or(|b| c < b.0) {
                            best = Some((c, k, self.shape(i, t.angle), lo - t.lo, 0.0));
                        }
                    }
                }
                if self.sheet.share && !self.local[i].is_empty() {
                    let mut at: Vec<(f64, f64, DVec2)> = Vec::new();
                    for p in &sheets[k].1 {
                        for f in &p.shape.edges {
                            let (f0, f1) = (f.0 + p.at, f.1 + p.at);
                            let d = (f1 - f0).normalize();
                            let out = DVec2::new(d.y, -d.x) * self.s.kerf;
                            for e in &self.local[i] {
                                let turn = (heading(f1 - f0) - heading(e.1 - e.0)) + 180.0;
                                let turn = turn.rem_euclid(360.0);
                                let angle = if (turn - turn.round()).abs() < 1e-7 { turn.round() % 360.0 } else { turn };
                                if !self.allowed(angle) {
                                    continue;
                                }
                                let r = DVec2::from_angle(angle.to_radians());
                                let common = f0.distance(f1).min(e.0.distance(e.1));
                                for pos in [f1 + out - r.rotate(e.0), f0 + out - r.rotate(e.1)] {
                                    at.push((common, angle, pos));
                                }
                            }
                        }
                    }
                    let mut list: Vec<(f64, Rc<Shape>, DVec2)> = Vec::new();
                    let mut seen = std::collections::HashSet::new();
                    for (common, angle, pos) in at {
                        let q = (pos * 50.0).round();
                        if !seen.insert((q.x as i64, q.y as i64, (angle * 100.0).round() as i64)) {
                            continue;
                        }
                        let sh = self.shape(i, angle);
                        let (lo, hi) = (sh.lo + pos, sh.hi + pos);
                        if lo.min_element() < -1e-6 || (hi - usable).max_element() > 1e-6 {
                            continue;
                        }
                        list.push((cost(lo, hi, common), sh, pos));
                    }
                    list.sort_by(|a, b| a.0.total_cmp(&b.0));
                    let mut good = 0;
                    for (_, sh, pos) in list.into_iter().take(150) {
                        let Some(shared) = self.fits(&sheets[k].1, &sh, pos) else { continue };
                        let c = cost(sh.lo + pos, sh.hi + pos, shared);
                        if best.as_ref().is_none_or(|b| c < b.0) {
                            best = Some((c, k, sh, pos, shared));
                        }
                        good += 1;
                        if good == 10 {
                            break;
                        }
                    }
                }
                if best.is_some() {
                    break;
                }
            }
            let Some((_, k, shape, at, shared)) = best else {
                left[i] = 1;
                continue;
            };
            total += shared;
            let (sh, pieces) = &mut sheets[k];
            let corner = DVec2::splat(-(g.pad as f64) * g.cell) - at;
            for (c, a, b) in raster(&shape.grown, corner, g.cell) {
                if c < g.cols {
                    for r in a..=b.min(g.words * 64 - 1) {
                        sh.bits[c * g.words + r / 64] |= 1 << (r % 64);
                    }
                }
            }
            sh.used = sh.used.max(shape.hi.x + at.x);
            sh.placed.push(Placed { part: i, angle_deg: shape.angle, at: at + DVec2::splat(self.sheet.margin) });
            pieces.push(Piece { part: i, at, shape });
        }
        debug_assert!(sheets.iter().all(|s| s.1.iter().zip(&s.0.placed).all(|(a, b)| a.part == b.part)));
        Some(Nesting { sheets: sheets.into_iter().map(|s| s.0.placed).filter(|p| !p.is_empty()).collect(), left, shared: total })
    }
}

/// Small steps for the search's orders; no need for real chance.
struct Dice(u64);

impl Dice {
    fn below(&mut self, n: usize) -> usize {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 % n.max(1) as u64) as usize
    }
}

/// Searches for the best layout until the time is up, nothing better has come
/// for long, or `progress.stop`: fewest sheets, then the least material and
/// cutting. The best so far is in `progress` all the time.
pub fn optimise(parts: &[NestPart], sheet: &SheetSettings, s: &Search, progress: &Progress) -> Nesting {
    let usable = DVec2::new(sheet.width, sheet.height) - DVec2::splat(2.0 * sheet.margin);
    let pieces: Vec<usize> = (0..parts.len())
        .filter(|i| parts[*i].rings.iter().any(|r| r.len() >= 3))
        .flat_map(|i| std::iter::repeat_n(i, parts[i].count))
        .collect();
    // Something to show at once.
    let simple = nest(parts, &SheetSettings { step_deg: if sheet.step_deg < 0.0 { 90.0 } else { sheet.step_deg }, ..*sheet }, s.gap);
    if pieces.is_empty() || usable.min_element() <= 0.0 || simple.sheets.is_empty() {
        return simple;
    }
    let areas: Vec<f64> = parts.iter().map(|p| area(&p.rings)).collect();
    let rim: Vec<f64> = parts
        .iter()
        .map(|p| oriented(&p.rings).iter().map(|r| (0..r.len()).map(|i| DVec2::from(r[i]).distance(DVec2::from(r[(i + 1) % r.len()]))).sum::<f64>()).sum())
        .collect();
    let all = |v: &[f64]| pieces.iter().map(|i| v[*i]).sum::<f64>().max(1e-6);
    let (area_all, rim_all) = (all(&areas), all(&rim));
    let cost = |n: &Nesting| -> Cost {
        let last = n.sheets.last().map_or(0.0, |l| {
            l.iter().flat_map(|p| parts[p.part].rings.iter().flatten().map(move |q| p.apply(*q).x)).fold(0.0, f64::max) - sheet.margin
        });
        let used = (n.sheets.len().saturating_sub(1) as f64 * usable.x + last) * usable.y;
        (n.left.iter().sum(), n.sheets.len(), used / area_all + 0.7 * (1.0 - n.shared / rim_all))
    };
    let better = |a: &Cost, b: &Cost| a.0.cmp(&b.0).then(a.1.cmp(&b.1)).then(a.2.total_cmp(&b.2)) == std::cmp::Ordering::Less;
    // Straight edges, the longest first.
    let local: Vec<Vec<(DVec2, DVec2)>> = parts
        .iter()
        .map(|p| {
            let mut e: Vec<(DVec2, DVec2)> = oriented(&p.rings)
                .iter()
                .filter(|r| signed(r) > 0.0)
                .flat_map(|r| straight_edges(&r.iter().map(|q| DVec2::from(*q)).collect::<Vec<_>>()))
                .filter(|e| e.0.distance(e.1) >= MIN_SHARED_MM)
                .collect();
            e.sort_by(|a, b| b.0.distance(b.1).total_cmp(&a.0.distance(a.1)));
            e.truncate(12);
            e
        })
        .collect();
    let cell = (usable.max_element() / 2000.0).max(0.2);
    let pad = ((s.gap + 0.02) / cell).ceil() as usize + 2;
    let rows = (usable.y / cell).ceil() as usize + 2 * pad + 2;
    let g = Grid { cell, pad, usable, words: rows / 64 + 1, cols: (usable.x / cell).ceil() as usize + 2 * pad + 2 };
    // Turns to try away from other parts: the steps, and free ones with a
    // long edge along the sheet.
    let turns = |i: usize| -> Vec<f64> {
        let step = if sheet.step_deg < 0.0 { 45.0 } else { sheet.step_deg };
        let n = if step > 0.0 { (360.0 / step.max(1.0) - 1e-9).ceil() as usize } else { 1 };
        let mut t: Vec<f64> = (0..n).map(|k| k as f64 * step).collect();
        if sheet.step_deg < 0.0 {
            for e in local[i].iter().take(3) {
                let a = heading(e.1 - e.0);
                t.extend((0..4).map(|q| (90.0 * q as f64 - a).rem_euclid(360.0)));
            }
        }
        t.sort_by(f64::total_cmp);
        t.dedup_by(|a, b| (*a - *b).abs() < 1e-6);
        t
    };
    let turned: Vec<Vec<Turned>> = std::thread::scope(|scope| {
        let jobs: Vec<_> = (0..parts.len())
            .map(|i| {
                let (g, turns) = (&g, &turns);
                scope.spawn(move || if parts[i].count == 0 { Vec::new() } else { turns(i).into_iter().map(|a| g.turned(&parts[i], a, s.gap)).collect() })
            })
            .collect();
        jobs.into_iter().map(|j| j.join().expect("part outline")).collect()
    });
    let size = |i: usize| turned[i][0].size;
    let sorted = |key: &dyn Fn(usize) -> f64| {
        let mut o = pieces.clone();
        o.sort_by(|a, b| key(*b).total_cmp(&key(*a)).then(a.cmp(b)));
        o
    };
    let orders = [sorted(&|i| areas[i]), sorted(&|i| size(i).x * size(i).y), sorted(&|i| size(i).max_element()), sorted(&|i| size(i).min_element())];
    *progress.best.lock().unwrap() = Some((cost(&simple), simple, orders[0].clone()));
    let start = std::time::Instant::now();
    // When the last better one came [ms].
    let news = AtomicUsize::new(0);
    let over = || {
        let t = start.elapsed().as_secs_f64();
        progress.stop.load(Relaxed) || t > s.seconds || t - news.load(Relaxed) as f64 / 1000.0 > (0.4 * s.seconds).max(1.0)
    };
    let end = AtomicBool::new(false);
    let threads = std::thread::available_parallelism().map_or(4, |n| n.get()).saturating_sub(2).clamp(1, 14);
    std::thread::scope(|scope| {
        for w in 0..threads {
            let (turned, local, g, orders, cost, better, over, news, end) = (&turned, &local, &g, &orders, &cost, &better, &over, &news, &end);
            scope.spawn(move || {
                let mut l = Layouter { parts, turned, local, g, sheet, s, shapes: Default::default() };
                let mut dice = Dice(0x9e37_79b9_7f4a_7c15 ^ (w as u64 + 1).wrapping_mul(0x2545_f491_4f6c_dd1d));
                let biases = [0.1, 0.3, 0.6, 0.03, 1.0, 0.0];
                let mut mine: Option<(Cost, Vec<usize>, f64)> = None;
                for round in 0.. {
                    if end.load(Relaxed) || over() {
                        end.store(true, Relaxed);
                        break;
                    }
                    // First every plain order, then changes to a good one.
                    let k = w + round * threads;
                    let (order, bias) = if k < orders.len() * biases.len() {
                        (orders[k % orders.len()].clone(), biases[k / orders.len()])
                    } else {
                        let common = progress.best.lock().unwrap().as_ref().map(|b| b.2.clone());
                        let (mut o, mut b) = match (&mine, common) {
                            (Some(m), _) if dice.below(3) > 0 => (m.1.clone(), m.2),
                            (_, Some(c)) => (c, biases[dice.below(biases.len())]),
                            _ => (orders[0].clone(), 0.3),
                        };
                        for _ in 0..1 + dice.below(3) {
                            let (a, c) = (dice.below(o.len()), dice.below(o.len()));
                            if dice.below(2) == 0 {
                                o.swap(a, c);
                            } else {
                                let x = o.remove(a);
                                o.insert(c, x);
                            }
                        }
                        if dice.below(4) == 0 {
                            b = biases[dice.below(biases.len())];
                        }
                        (o, b)
                    };
                    let Some(n) = l.run(&order, bias, end) else { break };
                    progress.tried.fetch_add(1, Relaxed);
                    let c = cost(&n);
                    let mut best = progress.best.lock().unwrap();
                    if best.as_ref().is_none_or(|b| better(&c, &b.0)) {
                        *best = Some((c, n, order.clone()));
                        news.store(start.elapsed().as_millis() as usize, Relaxed);
                    }
                    drop(best);
                    if mine.as_ref().is_none_or(|m| !better(&m.0, &c)) {
                        mine = Some((c, order, bias));
                    }
                    if l.shapes.len() > 4000 {
                        l.shapes.clear();
                    }
                }
            });
        }
        // A long layout is broken off when the time is up.
        scope.spawn(|| {
            while !end.load(Relaxed) {
                if over() {
                    end.store(true, Relaxed);
                }
                std::thread::sleep(std::time::Duration::from_millis(50));
            }
        });
    });
    progress.best().unwrap_or_default()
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
        SheetSettings { width, height, margin: 10.0, step_deg, share: true }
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

    /// Searched for `seconds`, every part at least a kerf from the next, and
    /// the sheets planned: every outline cut, none cut into.
    fn search(parts: &[NestPart], s: &SheetSettings, seconds: f64) -> Nesting {
        use crate::cam::plasma::{PlasmaMaterial, PlasmaSettings, PlateContour};
        let (set, m) = (PlasmaSettings::default(), PlasmaMaterial::example());
        let p = Progress::default();
        let t = std::time::Instant::now();
        let n = optimise(parts, s, &Search { gap: set.nest_gap(), kerf: m.kerf, seconds }, &p);
        let used = n.sheets.last().unwrap().iter().flat_map(|p| parts[p.part].rings.iter().flatten().map(move |q| p.apply(*q).x)).fold(0.0, f64::max);
        eprintln!("{} tried in {:?}: {} sheets, {used:.0} mm, shared {:.0} mm", p.tried.load(Relaxed), t.elapsed(), n.sheets.len(), n.shared);
        check(parts, s, m.kerf - 0.02, &n);
        for sheet in &n.sheets {
            let plates: Vec<Vec<PlateContour>> = sheet
                .iter()
                .map(|p| crate::cam::plasma::plate_contours(&parts[p.part].rings.iter().map(|r| r.iter().map(|q| p.apply(*q)).collect()).collect::<Vec<_>>()))
                .collect();
            let groups = crate::cam::shared_cuts::groups(&plates, m.kerf);
            for i in (0..plates.len()).filter(|i| groups.of[*i] == *i || !groups.of[..*i].contains(&groups.of[*i])) {
                let members: Vec<_> = (0..plates.len()).filter(|j| groups.of[*j] == groups.of[i]).map(|j| plates[j].clone()).collect();
                if let Some(g) = crate::cam::shared_cuts::group_of(&plates, i, &set, &m).unwrap() {
                    assert!(g.notes.is_empty(), "{:?}", g.notes);
                    crate::cam::shared_cuts::tests::check(&members, &g.cuts, m.kerf);
                }
            }
        }
        n
    }

    #[test]
    fn the_search_lets_rectangles_share_their_cuts() {
        // 20 rectangles: at least every second edge shared.
        let parts = [part(vec![rect(100.0, 50.0)], 20)];
        let n = search(&parts, &sheet(1000.0, 500.0, 90.0), 3.0);
        assert_eq!((n.sheets.len(), n.left[0]), (1, 0));
        assert!(n.shared > 0.3 * 20.0 * 300.0, "{}", n.shared);
        // Not asked for: none, and the gap kept.
        let s = SheetSettings { share: false, ..sheet(1000.0, 500.0, 90.0) };
        let p = Progress::default();
        let n = optimise(&parts, &s, &Search { gap: 5.5, kerf: 1.0, seconds: 1.0 }, &p);
        assert_eq!(n.shared, 0.0);
        check(&parts, &s, 5.5, &n);
    }

    #[test]
    fn the_search_shares_cuts_of_different_parts_at_any_angle() {
        let l = |a: f64, b: f64, t: f64| {
            vec![DVec2::ZERO, DVec2::new(a, 0.0), DVec2::new(a, t), DVec2::new(t, t), DVec2::new(t, b), DVec2::new(0.0, b)]
        };
        let parts = [
            part(vec![l(200.0, 150.0, 40.0)], 4),
            part(vec![vec![DVec2::ZERO, DVec2::new(130.0, 0.0), DVec2::new(40.0, 90.0)]], 6),
            part(vec![rect(120.0, 35.0), circle(DVec2::new(20.0, 17.0), 8.0)], 8),
            part(vec![circle(DVec2::ZERO, 150.0), circle(DVec2::ZERO, 120.0)], 1),
            part(vec![circle(DVec2::ZERO, 25.0)], 5),
        ];
        let s = sheet(1500.0, 600.0, ANY_TURN);
        let simple = nest(&parts, &s, 5.5);
        let n = search(&parts, &s, 6.0);
        let used = |n: &Nesting| n.sheets[0].iter().flat_map(|p| parts[p.part].rings.iter().flatten().map(move |q| p.apply(*q).x)).fold(0.0, f64::max);
        eprintln!("simple {:.0} mm", used(&simple));
        assert_eq!(n.sheets.len(), 1);
        assert!(n.shared > 1000.0, "{}", n.shared);
        assert!(used(&n) <= used(&simple) + 1.0);
    }

    #[test]
    fn the_search_ends_when_asked() {
        let parts = [part(vec![rect(30.0, 20.0)], 200)];
        let p = std::sync::Arc::new(Progress::default());
        let q = p.clone();
        let t = std::time::Instant::now();
        let run = std::thread::spawn(move || optimise(&parts, &sheet(2000.0, 1000.0, 90.0), &Search { gap: 5.5, kerf: 1.0, seconds: 60.0 }, &q));
        while p.best().is_none() {
            std::thread::sleep(std::time::Duration::from_millis(20));
        }
        p.stop.store(true, Relaxed);
        let n = run.join().unwrap();
        assert_eq!(n.sheets.iter().flatten().count(), 200);
        assert!(t.elapsed().as_secs() < 20, "{:?}", t.elapsed());
    }
}

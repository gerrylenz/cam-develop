//! Outline drawings (DXF, or SVG with its text already turned into paths) laid
//! onto the part. Cut into the part or out of it they become real geometry
//! ([`crate::cad::drawing`]). As Gravurvorlage (accepted 2026-12-19) one lies
//! on the top as an engraving feature, for Gravieren or V-Carving. The drawing is not in the
//! model: the feature has no faces, its outline (down to its depth) is the
//! material the engraving may take out of the part (see
//! [`crate::cam::part_gouge::PartGougeChecker::without_engraving`]).
//!
//! The closed outlines are read as filled regions, nested even–odd: an
//! outline inside one other is a hole (the inside of an "O"), inside two
//! again a region (a dot in the "O"). Open lines are skipped.

use crate::cad::dxf::{Contour, Region, Seg};
use crate::geometry::polygon;
use std::borrow::Cow;
use std::path::Path;

use glam::{DMat2, DVec2, DVec3};

use crate::cam::feature::{CamFeature, FeatureDimensions, FeatureKind, WrapGeom};
use crate::cam::operations::{CamOperation, OperationKind};
use crate::geometry::bounding_box::Aabb;
use crate::scene::object_id::{BodyId, FaceId, FeatureId};

/// Chord error of arcs and curves in the outlines [mm].
const CHORD_MM: f64 = 0.01;
/// A drawing not wider than this has no width [mm].
pub const NO_WIDTH: f64 = 1e-3;
/// Prefix of the stable key of a template feature (kept by recognition).
pub const KEY_PREFIX: &str = "template.";
/// SVG user unit (CSS px, 96 per inch) in mm.
const SVG_PX_MM: f64 = 25.4 / 96.0;

/// A drawing's closed outlines in mm (outer rings counter-clockwise, holes
/// clockwise; y up) and what was left out.
#[derive(Debug, Clone, Default)]
pub struct Template {
    pub rings: Vec<Vec<DVec2>>,
    /// The same outlines with their arcs and curves, holes at their outlines.
    pub regions: Vec<Region>,
    pub notes: Vec<String>,
    /// Single lines, no areas: a ring that runs there and back is an open
    /// line ([`crate::cam::line_font::along`]). Only to be engraved.
    pub strokes: bool,
}

/// Where a drawing lies: mirrored first (left to right), then turned about
/// the middle of its extent, that at `center`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Placement {
    /// Width of the drawing before it is turned [mm]; height in proportion.
    pub width: f64,
    pub center: DVec2,
    pub angle_deg: f64,
    pub mirror: bool,
    /// Turned as it is, made that much higher (Y) than wide (X): 1 as drawn.
    pub stretch: f64,
}

/// How a drawing laid on was made, kept with its feature.
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub struct Drawn {
    pub name: String,
    /// It is this text (else a drawing read from a file).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub text: Option<crate::cam::lettering::TextSetup>,
    /// Width of the drawing itself [mm], and as it lies.
    pub natural: f64,
    pub width: f64,
    pub angle_deg: f64,
    pub mirror: bool,
    pub stretch: f64,
}

impl Drawn {
    pub fn new(name: &str, text: Option<crate::cam::lettering::TextSetup>, t: &Template, at: &Placement) -> Self {
        Self { name: name.into(), text, natural: t.size().x, width: at.width, angle_deg: at.angle_deg, mirror: at.mirror, stretch: at.stretch }
    }

    fn place(&self, center: DVec2) -> Placement {
        Placement { width: self.width, center, angle_deg: self.angle_deg, mirror: self.mirror, stretch: self.stretch }
    }
}

/// The template `f` taken up again: the drawing as it was before it was laid
/// on, and how it lies now. A wound one lies on `mantle`, unrolled. One laid
/// on before this was kept counts as drawn the way it lies.
pub fn taken_up(f: &CamFeature, mantle: Option<&Mantle>) -> Option<(Template, Placement, Drawn)> {
    let rings: Vec<Vec<DVec2>> = match (f.wrap.as_ref(), mantle) {
        (Some(g), Some(m)) => {
            let (from, dir, side) = (m.start.truncate(), m.dir.truncate(), m.dir.cross(DVec3::Z).truncate() * m.radius);
            g.rings.iter().map(|r| r.iter().rev().map(|p| from + dir * p.0 + side * p.1).collect()).collect()
        }
        (Some(_), None) => return None,
        // (The last point of a closed line is its first.)
        (None, _) => f.inner_boundary_polylines.iter().map(|r| r[..r.len().saturating_sub(1)].iter().map(|p| p.truncate()).collect()).collect(),
    };
    let laid = Template { rings, ..Default::default() };
    let (lo, hi) = laid.extent()?;
    let drawn = f.drawn.clone().unwrap_or_else(|| {
        let name = f.name.rfind(" (").map_or(f.name.as_str(), |i| &f.name[..i]);
        let label = t!("template.feature_name", name = "\u{1}", w = "", depth = "");
        let name = name.strip_prefix(label.split('\u{1}').next().unwrap_or("")).unwrap_or(name);
        Drawn { name: name.into(), text: None, natural: hi.x - lo.x, width: hi.x - lo.x, angle_deg: 0.0, mirror: false, stretch: 1.0 }
    });
    let grown = if drawn.natural > NO_WIDTH && drawn.width > NO_WIDTH { drawn.width / drawn.natural } else { 1.0 };
    let m = turned(drawn.angle_deg, drawn.mirror, drawn.stretch) * grown;
    let back = m.inverse();
    let rings: Vec<Vec<DVec2>> = laid
        .rings
        .iter()
        .map(|r| {
            let mut r: Vec<DVec2> = r.iter().map(|p| back * *p).collect();
            if drawn.mirror {
                r.reverse();
            }
            r
        })
        .collect();
    let line = |r: &Vec<DVec2>| crate::cam::line_font::is_line(&r.iter().map(|p| (p.x, p.y)).collect::<Vec<_>>());
    let template = Template { strokes: rings.iter().all(line), rings, ..Default::default() };
    let place = drawn.place(DVec2::ZERO);
    let place = Placement { center: middle_at(&template, &place, 0.5 * (lo + hi)), ..place };
    Some((template, place, drawn))
}

/// Where the middle of `t` comes to lie as `at` says, when the middle of what
/// is seen of it (it may be turned) is to be `seen`.
pub fn middle_at(t: &Template, at: &Placement, seen: DVec2) -> DVec2 {
    let at = Placement { center: DVec2::ZERO, ..*at };
    t.placed_extent(&at).map_or(seen, |(lo, hi)| seen - 0.5 * (lo + hi))
}

fn turned(angle_deg: f64, mirror: bool, stretch: f64) -> DMat2 {
    DMat2::from_diagonal(DVec2::new(1.0, stretch)) * DMat2::from_angle(angle_deg.to_radians()) * DMat2::from_diagonal(DVec2::new(if mirror { -1.0 } else { 1.0 }, 1.0))
}

impl Template {
    /// Lower left and upper right corner of the outlines.
    pub fn extent(&self) -> Option<(DVec2, DVec2)> {
        let mut it = self.rings.iter().flatten();
        let first = *it.next()?;
        Some(it.fold((first, first), |(lo, hi), p| (lo.min(*p), hi.max(*p))))
    }

    /// Width and height [mm].
    pub fn size(&self) -> DVec2 {
        self.extent().map_or(DVec2::ZERO, |(lo, hi)| hi - lo)
    }

    /// The outlines scaled to `width` (height in proportion) with the middle
    /// of their extent at `center`.
    #[cfg(test)]
    pub fn placed(&self, width: f64, center: DVec2) -> Vec<Vec<DVec2>> {
        self.placed_at(&Placement { width, center, angle_deg: 0.0, mirror: false, stretch: 1.0 })
    }

    /// The map `p ↦ m·p + t` that lays the drawing as `at` says.
    fn map(&self, at: &Placement) -> Option<(DMat2, DVec2)> {
        let (lo, hi) = self.extent()?;
        // (A single upright line has no width to go by.)
        let s = if hi.x - lo.x > NO_WIDTH { at.width / (hi.x - lo.x) } else { 1.0 };
        let m = turned(at.angle_deg, at.mirror, at.stretch) * s;
        Some((m, at.center - m * ((lo + hi) * 0.5)))
    }

    /// The outlines laid as `at` says; regions stay counter-clockwise.
    pub fn placed_at(&self, at: &Placement) -> Vec<Vec<DVec2>> {
        let Some((m, t)) = self.map(at) else { return Vec::new() };
        let laid = |r: &Vec<DVec2>| {
            let mut r: Vec<DVec2> = r.iter().map(|p| m * *p + t).collect();
            if at.mirror {
                r.reverse();
            }
            r
        };
        self.rings.iter().map(laid).collect()
    }

    /// Lower left and upper right corner of the drawing laid as `at` says.
    pub fn placed_extent(&self, at: &Placement) -> Option<(DVec2, DVec2)> {
        let (m, t) = self.map(at)?;
        self.rings.iter().flatten().map(|p| m * *p + t).fold(None, |e, p| Some(e.map_or((p, p), |(lo, hi): (DVec2, DVec2)| (lo.min(p), hi.max(p)))))
    }

    /// [`Self::regions`] laid as `at` says.
    pub fn regions_at(&self, at: &Placement) -> Vec<Region> {
        let Some((m, t)) = self.map(at) else { return Vec::new() };
        let laid = |c: &Contour| Contour::new(c.segs.iter().map(|s| s.transformed(m, t)).collect());
        self.regions.iter().map(|r| Region { outer: laid(&r.outer), holes: r.holes.iter().map(laid).collect() }).collect()
    }
}

/// Read a template from a DXF or SVG file (by its extension).
pub fn read(path: &Path) -> Result<Template, String> {
    let ext = path.extension().and_then(|e| e.to_str()).unwrap_or("").to_ascii_lowercase();
    match ext.as_str() {
        "dxf" => from_dxf(&crate::cad::dxf::read_dxf(path)?),
        "svg" => {
            let text = std::fs::read_to_string(path).map_err(|e| t!("template.read_failed", e = e))?;
            parse_svg(&text)
        }
        _ => Err(t!("template.unknown_format").into()),
    }
}

/// The closed regions of a DXF drawing.
pub fn from_dxf(d: &crate::cad::dxf::DxfDrawing) -> Result<Template, String> {
    let mut rings = Vec::new();
    for r in &d.regions {
        rings.push(contour_points(&r.outer));
        for h in &r.holes {
            rings.push(contour_points(h));
        }
    }
    let mut t = Template { rings: orient(rings), regions: d.regions.clone(), notes: Vec::new(), strokes: false };
    if d.open_chains > 0 {
        t.notes.push(t!("template.open_lines", n = d.open_chains));
    }
    if t.rings.is_empty() {
        return Err(t!("template.no_outline").into());
    }
    Ok(t)
}

fn contour_points(c: &Contour) -> Vec<DVec2> {
    let mut out = Vec::new();
    for s in &c.segs {
        match s {
            Seg::Line(a, _) => out.push(*a),
            Seg::Arc { c, r, a0, sweep } => {
                let n = arc_steps(*r, *sweep);
                for i in 0..n {
                    out.push(*c + *r * DVec2::from_angle(a0 + sweep * i as f64 / n as f64));
                }
            }
            Seg::Curve(p) => out.extend_from_slice(&p[..p.len() - 1]),
        }
    }
    out
}

fn arc_steps(r: f64, sweep: f64) -> usize {
    let step = if r <= 0.5 * CHORD_MM { std::f64::consts::PI } else { 2.0 * (1.0 - CHORD_MM / r).acos() };
    ((sweep.abs() / step).ceil() as usize).clamp(4, 100_000)
}

/// The filled paths of an SVG document (text must be paths already).
pub fn parse_svg(text: &str) -> Result<Template, String> {
    use resvg::usvg;
    let tree = usvg::Tree::from_str(text, &usvg::Options::default()).map_err(|e| t!("template.svg_failed", e = e))?;
    let mut pen = Pen::default();
    let mut strokes = 0usize;
    collect_svg(tree.root(), &mut pen, &mut strokes);
    let Pen { rings, mut contours, .. } = pen;
    contours.retain(|c| c.area() > 1e-9);
    let mut t = Template { rings: orient(rings), regions: crate::cad::dxf::nest(contours), notes: Vec::new(), strokes: false };
    if text.contains("<text") {
        t.notes.push(t!("template.svg_text").into());
    }
    if strokes > 0 {
        t.notes.push(t!("template.svg_strokes", n = strokes));
    }
    if t.rings.is_empty() {
        return Err(if text.contains("<text") { t!("template.svg_text") } else { t!("template.no_outline") }.into());
    }
    Ok(t)
}

/// Most a curve may be off the arc or line it is read as [mm].
const ARC_TOL_MM: f64 = 0.005;

/// A piece of a curve through `p`: a line or an arc where it is one, so that
/// round holes come out round (SVG draws circles as curves).
fn piece(p: &[DVec2]) -> Seg {
    let (a, m, b) = (p[0], p[p.len() / 2], p[p.len() - 1]);
    let chord = b - a;
    let off_line = |q: &DVec2| (chord.perp_dot(*q - a) / chord.length().max(1e-12)).abs();
    if chord.length() > 1e-9 && p.iter().all(|q| off_line(q) <= 0.2 * ARC_TOL_MM) {
        return Seg::Line(a, b);
    }
    match arc_through(a, m, b) {
        Some(arc @ Seg::Arc { c, r, .. }) if p.iter().all(|q| (q.distance(c) - r).abs() <= ARC_TOL_MM.max(3e-4 * r)) => arc,
        _ => Seg::Curve(p.to_vec()),
    }
}

fn arc_through(a: DVec2, m: DVec2, b: DVec2) -> Option<Seg> {
    let (u, v) = (m - a, b - a);
    let d = 2.0 * u.perp_dot(v);
    if d.abs() < 1e-9 * u.length().max(v.length()).max(1e-9) {
        return None;
    }
    let c = a + DVec2::new(v.y * u.length_squared() - u.y * v.length_squared(), u.x * v.length_squared() - v.x * u.length_squared()) / d;
    let angle = |p: DVec2| (p.y - c.y).atan2(p.x - c.x);
    // The way round on which `m` lies between the ends.
    let turn = |x: f64| x.rem_euclid(std::f64::consts::TAU);
    let (to_m, to_b) = (turn(angle(m) - angle(a)), turn(angle(b) - angle(a)));
    let sweep = if to_m < to_b { to_b } else { to_b - std::f64::consts::TAU };
    Some(Seg::Arc { c, r: a.distance(c), a0: angle(a), sweep })
}

/// A closed outline of `segs`; arcs of one circle in a row become one.
fn contour_of(segs: Vec<Seg>) -> Contour {
    let mut out: Vec<Seg> = Vec::new();
    for s in segs {
        if let (Some(Seg::Arc { c, r, a0, sweep }), Seg::Arc { c: c2, r: r2, sweep: w2, .. }) = (out.last(), &s) {
            let tol = (2.0 * ARC_TOL_MM).max(6e-4 * r);
            let all = sweep + w2;
            if c.distance(*c2) <= tol && (r - r2).abs() <= tol && sweep.signum() == w2.signum() {
                let (start, end) = (*c + *r * DVec2::from_angle(*a0), s.end());
                let whole = all.abs() >= std::f64::consts::TAU - 1e-2 && start.distance(end) <= 1e-6 + tol;
                let joined = if whole {
                    Some(Seg::Arc { c: *c, r: *r, a0: *a0, sweep: std::f64::consts::TAU.copysign(all) })
                } else {
                    // Through its real ends, so that the next piece meets it.
                    arc_through(start, *c + *r * DVec2::from_angle(a0 + 0.5 * all), end)
                };
                if let Some(j) = joined {
                    *out.last_mut().unwrap() = j;
                    continue;
                }
            }
        }
        out.push(s);
    }
    Contour::new(out)
}

/// Draws closed outlines in mm: as polygons, and with their arcs and curves.
#[derive(Default)]
pub(super) struct Pen {
    pub rings: Vec<Vec<DVec2>>,
    pub contours: Vec<Contour>,
    /// Lines ended by [`Self::stroke`].
    pub lines: Vec<Vec<DVec2>>,
    cur: Vec<DVec2>,
    segs: Vec<Seg>,
    last: DVec2,
}

impl Pen {
    pub fn move_to(&mut self, p: DVec2) {
        self.close();
        self.cur.push(p);
        self.last = p;
    }

    pub fn line_to(&mut self, p: DVec2) {
        if self.last.distance(p) > 1e-6 {
            self.segs.push(Seg::Line(self.last, p));
        }
        self.cur.push(p);
        self.last = p;
    }

    pub fn quad_to(&mut self, c: DVec2, b: DVec2) {
        let a = self.last;
        self.curve(a.distance(c) + c.distance(b), b, |t| a * (1.0 - t) * (1.0 - t) + c * 2.0 * t * (1.0 - t) + b * t * t);
    }

    pub fn cubic_to(&mut self, c1: DVec2, c2: DVec2, b: DVec2) {
        let a = self.last;
        self.curve(a.distance(c1) + c1.distance(c2) + c2.distance(b), b, |t| {
            let u = 1.0 - t;
            a * u * u * u + c1 * 3.0 * u * u * t + c2 * 3.0 * u * t * t + b * t * t * t
        });
    }

    /// The curve `at` (0 to 1) ending in `end`, its control polygon `len` long.
    fn curve(&mut self, len: f64, end: DVec2, at: impl Fn(f64) -> DVec2) {
        let n = curve_steps(len);
        self.cur.extend((1..=n).map(|i| at(i as f64 / n as f64)));
        if len > 1e-6 {
            let n = piece_steps(len);
            let p: Vec<DVec2> = (0..=n).map(|i| at(i as f64 / n as f64)).collect();
            self.segs.push(piece(&p));
        }
        self.last = end;
    }

    /// Ends the line drawn, open as it is.
    pub fn stroke(&mut self) {
        self.segs.clear();
        let mut l = std::mem::take(&mut self.cur);
        l.dedup_by(|a, b| a.distance(*b) < 1e-9);
        match l.len() {
            0 => {}
            1 => self.lines.push(vec![l[0], l[0]]),
            _ => self.lines.push(l),
        }
    }

    /// A line to where the one drawn began.
    pub fn back_to_start(&mut self) {
        if let Some(p) = self.cur.first().copied() {
            self.line_to(p);
        }
    }

    /// Ends the outline; one left open is closed by a line.
    pub fn close(&mut self) {
        let mut segs = std::mem::take(&mut self.segs);
        let mut cur = std::mem::take(&mut self.cur);
        if let (Some(a), Some(b)) = (segs.first().map(Seg::start), segs.last().map(Seg::end)) {
            if a.distance(b) > 1e-6 {
                segs.push(Seg::Line(b, a));
            }
        }
        if cur.len() >= 2 && cur[0].distance(*cur.last().unwrap()) < 1e-6 {
            cur.pop();
        }
        if cur.len() >= 3 {
            self.contours.push(contour_of(segs));
            self.rings.push(cur);
        }
    }
}

fn collect_svg(g: &resvg::usvg::Group, pen: &mut Pen, strokes: &mut usize) {
    use resvg::tiny_skia::{PathSegment, Point};
    use resvg::usvg::Node;
    for node in g.children() {
        match node {
            Node::Group(g) => collect_svg(g, pen, strokes),
            Node::Path(p) if p.is_visible() => {
                // Lines only (no fill, or none closing an area): skipped.
                let before = pen.rings.len();
                if p.fill().is_none() {
                    *strokes += 1;
                    continue;
                }
                let tf = p.abs_transform();
                let map = |q: Point| {
                    let mut q = q;
                    tf.map_point(&mut q);
                    // Px → mm, y up.
                    DVec2::new(q.x as f64 * SVG_PX_MM, -(q.y as f64) * SVG_PX_MM)
                };
                for seg in p.data().segments() {
                    match seg {
                        PathSegment::MoveTo(q) => pen.move_to(map(q)),
                        PathSegment::LineTo(q) => pen.line_to(map(q)),
                        PathSegment::QuadTo(c, q) => pen.quad_to(map(c), map(q)),
                        PathSegment::CubicTo(c1, c2, q) => pen.cubic_to(map(c1), map(c2), map(q)),
                        PathSegment::Close => pen.close(),
                    }
                }
                // An unclosed subpath of a filled path is filled closed.
                pen.close();
                if pen.rings.len() == before && p.stroke().is_some() {
                    *strokes += 1;
                }
            }
            _ => {}
        }
    }
}

/// Points a curve `len` long is interpolated through as geometry.
fn piece_steps(len: f64) -> usize {
    2 * ((len / 2.0).ceil() as usize).clamp(4, 16)
}

/// Points of a curve whose control polygon is `len` long (chords of at most
/// ~0.1 mm, at least 8).
fn curve_steps(len: f64) -> usize {
    ((len / 0.1).ceil() as usize).clamp(8, 2000)
}

/// Even–odd nesting: a ring inside an even number of others is a region
/// (counter-clockwise), inside an odd number a hole (clockwise).
pub(super) fn orient(rings: Vec<Vec<DVec2>>) -> Vec<Vec<DVec2>> {
    let rings: Vec<Vec<DVec2>> = rings.into_iter().filter(|r| r.len() >= 3 && polygon::signed_area(r).abs() > 1e-9).collect();
    let depth: Vec<usize> = rings
        .iter()
        .enumerate()
        .map(|(i, r)| {
            // A point inside the ring near its first vertex: robust against
            // rings touching at a vertex.
            let p = r[0];
            rings
                .iter()
                .enumerate()
                .filter(|(j, o)| *j != i && polygon::signed_area(o).abs() > polygon::signed_area(r).abs() && polygon::contains(o, p))
                .count()
        })
        .collect();
    rings
        .into_iter()
        .zip(depth)
        .map(|(mut r, d)| {
            let ccw = polygon::signed_area(&r) > 0.0;
            if ccw != (d % 2 == 0) {
                r.reverse();
            }
            r
        })
        .collect()
}

/// Stands for the width of single lines, where one is asked for [mm].
const LINE_WIDTH: f64 = 0.1;

/// Twice the largest distance of a centre-line point to its character's
/// outline (`size`: of all).
fn widest_stroke(rings: &[Vec<DVec2>], size: DVec2) -> f64 {
    let local: Vec<Vec<(f64, f64)>> = rings.iter().map(|r| r.iter().map(|p| (p.x, p.y)).collect()).collect();
    // Lines there and back have no area (and no stroke width).
    let local: Vec<_> = local.into_iter().filter(|r| !crate::cam::line_font::is_line(r)).collect();
    if local.is_empty() {
        return LINE_WIDTH;
    }
    let width = crate::cam::toolpath_gen::engraving::characters(&local)
        .iter()
        .flat_map(|ch| crate::cam::toolpath_gen::engraving::axis_distances(ch))
        .fold(0.0_f64, f64::max)
        * 2.0;
    if width > 1e-6 { width } else { size.min_element() }
}

/// The engraving feature of a template laid out as `rings` (world XY) on
/// the plane `top_z`, `depth` deep, on `body`; `key` its stable key (with
/// [`KEY_PREFIX`]).
pub fn feature(id: FeatureId, body: BodyId, name: &str, key: &str, rings: &[Vec<DVec2>], top_z: f64, depth: f64) -> Result<CamFeature, String> {
    if rings.is_empty() {
        return Err(t!("template.no_outline").into());
    }
    let z = top_z - depth;
    let (mut lo, mut hi) = (DVec2::splat(f64::INFINITY), DVec2::splat(f64::NEG_INFINITY));
    for p in rings.iter().flatten() {
        lo = lo.min(*p);
        hi = hi.max(*p);
    }
    let width = widest_stroke(rings, hi - lo);
    let ring3 = |r: &Vec<DVec2>| {
        let mut v: Vec<DVec3> = r.iter().map(|p| DVec3::new(p.x, p.y, z)).collect();
        v.push(v[0]);
        v
    };
    let size = hi - lo;
    let mut f = CamFeature::pocket(
        id,
        name,
        body,
        FaceId(0),
        DVec3::new(0.5 * (lo.x + hi.x), 0.5 * (lo.y + hi.y), top_z),
        DVec3::Z,
        size.max_element(),
        width,
        depth,
        Some(Aabb { min: DVec3::new(lo.x, lo.y, z), max: DVec3::new(hi.x, hi.y, top_z) }),
        1.0,
    );
    f.kind = FeatureKind::Engraving;
    f.face_ids.clear();
    f.dimensions = FeatureDimensions { primary: size.max_element(), secondary: width, depth };
    f.stable_key = key.to_string();
    let outer = rings.iter().max_by(|a, b| polygon::signed_area(a).partial_cmp(&polygon::signed_area(b)).unwrap_or(std::cmp::Ordering::Equal)).unwrap();
    f.boundary_polyline = ring3(outer);
    f.inner_boundary_polylines = rings.iter().map(ring3).collect();
    Ok(f)
}

/// The mantle of a round part lying along X or Y, which a drawing is wound
/// round: seen from above, the middle of the drawing's height is the top.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Mantle {
    /// The axis where the mantle begins.
    pub start: DVec3,
    /// +X or +Y.
    pub dir: DVec3,
    pub length: f64,
    pub radius: f64,
}

impl Mantle {
    /// The outer cylinders of `faces` (world: `at`) lying along X or Y; faces
    /// of one cylinder count as one.
    pub fn of<'a>(faces: impl Iterator<Item = &'a crate::cad::geometry::CadFace>, at: glam::DMat4) -> Vec<Mantle> {
        let mut out: Vec<Mantle> = Vec::new();
        for f in faces.filter(|f| f.cylinder_convex == Some(true)) {
            let (Some(radius), Some(axis), Some(b)) = (f.cylinder_radius, f.cylinder_axis, f.bounding_box) else { continue };
            let axis = at.transform_vector3(axis).normalize_or_zero();
            let Some(dir) = [DVec3::X, DVec3::Y].into_iter().find(|d| d.cross(axis).length() < 1e-6 && axis != DVec3::ZERO) else { continue };
            let ends = [b.min, b.max].map(|p| at.transform_point3(p).dot(dir));
            let (mut from, mut to) = (ends[0].min(ends[1]), ends[0].max(ends[1]));
            let c = at.transform_point3(f.center);
            let foot = c - dir * c.dot(dir);
            let same = |m: &Mantle| m.dir == dir && (m.radius - radius).abs() < 1e-6 && (m.start - dir * m.start.dot(dir) - foot).length() < 1e-4;
            // The halves of one cylinder, or stretches of it that meet.
            while let Some(i) = out.iter().position(|m| same(m) && m.start.dot(dir) <= to + 1e-6 && m.start.dot(dir) + m.length >= from - 1e-6) {
                let m = out.swap_remove(i);
                (from, to) = (from.min(m.start.dot(dir)), to.max(m.start.dot(dir) + m.length));
            }
            out.push(Mantle { start: foot + dir * from, dir, length: to - from, radius });
        }
        out.retain(|m| m.length > 1e-6 && m.radius > 1e-6);
        out.sort_by(|a, b| b.radius.total_cmp(&a.radius));
        out
    }

    /// Unrolled as seen from above (world XY): its corners.
    pub fn area(&self) -> (DVec2, DVec2) {
        let side = (self.dir.cross(DVec3::Z) * std::f64::consts::PI * self.radius).truncate().abs();
        (self.start.truncate() - side, (self.start + self.dir * self.length).truncate() + side)
    }

    /// (u from the start, φ from the top) of a point of [`Self::area`].
    fn unroll(&self, p: DVec2) -> (f64, f64) {
        let d = p - self.start.truncate();
        (d.dot(self.dir.truncate()), d.dot(self.dir.cross(DVec3::Z).truncate()) / self.radius)
    }

    fn holds(&self, rings: &[Vec<(f64, f64)>]) -> bool {
        const E: f64 = 1e-6;
        rings.iter().flatten().all(|p| p.0 >= -E && p.0 <= self.length + E && p.1.abs() <= std::f64::consts::PI + E)
    }
}

/// A template laid out as `rings` (world XY, on the mantle unrolled) wound
/// round `m`, `depth` deep: a wrapped feature like lettering of the model.
pub fn wound(id: FeatureId, body: BodyId, name: &str, key: &str, rings: &[Vec<DVec2>], m: &Mantle, depth: f64) -> Result<CamFeature, String> {
    // Seen from outside u × φ is the other way round than X × Y.
    let rings: Vec<Vec<(f64, f64)>> = rings.iter().map(|r| r.iter().rev().map(|p| m.unroll(*p)).collect()).collect();
    wound_rings(id, body, name, key, rings, m, depth)
}

fn wound_rings(id: FeatureId, body: BodyId, name: &str, key: &str, rings: Vec<Vec<(f64, f64)>>, m: &Mantle, depth: f64) -> Result<CamFeature, String> {
    if rings.iter().all(|r| r.is_empty()) {
        return Err(t!("template.no_outline").into());
    }
    if !m.holds(&rings) {
        return Err(t!("drawing.off_mantle").into());
    }
    if depth >= m.radius - 1e-3 {
        return Err(t!("drawing.past_middle", r = format!("{:.2} mm", m.radius)));
    }
    let (lo, hi) = rings.iter().flatten().fold((DVec2::INFINITY, DVec2::NEG_INFINITY), |a, p| (a.0.min(DVec2::from(*p)), a.1.max(DVec2::from(*p))));
    let (size, mid) = (hi - lo, 0.5 * (lo + hi));
    let e2 = m.dir.cross(DVec3::Z);
    let radial = |phi: f64| DVec3::Z * phi.cos() + e2 * phi.sin();
    let mut f = CamFeature::pocket(
        id,
        name,
        body,
        FaceId(0),
        m.start + m.dir * mid.x + radial(mid.y) * m.radius,
        radial(mid.y),
        size.x,
        size.y * m.radius,
        depth,
        None,
        1.0,
    );
    f.kind = FeatureKind::Wrapped;
    f.face_ids.clear();
    // (A single line along or round the bar has only one of them.)
    f.dimensions = FeatureDimensions { primary: size.x.max(NO_WIDTH), secondary: (size.y * m.radius).max(NO_WIDTH), depth };
    f.stable_key = key.to_string();
    f.wrap = Some(WrapGeom {
        axis_point: m.start,
        axis_dir: m.dir,
        e1: DVec3::Z,
        floor_radius: m.radius - depth,
        outer_radius: m.radius,
        full_round: false,
        rings,
        mantle: None,
        profile: None,
        flanks: false,
        flank_deg: None,
        tube_end: Vec::new(),
    });
    draw_outlines(&mut f);
    Ok(f)
}

/// The outlines of a wound template in space, on the mantle, and the box
/// round them.
fn draw_outlines(f: &mut CamFeature) {
    let Some(g) = f.wrap.as_ref() else { return };
    let (r, e2) = (g.outer_radius, g.axis_dir.cross(g.e1));
    let at = |u: f64, phi: f64| g.axis_point + g.axis_dir * u + (g.e1 * phi.cos() + e2 * phi.sin()) * r;
    let lines: Vec<Vec<DVec3>> = g
        .rings
        .iter()
        .filter(|ring| !ring.is_empty())
        .map(|ring| {
            let mut line = vec![at(ring[0].0, ring[0].1)];
            for i in 0..ring.len() {
                let (a, b) = (ring[i], ring[(i + 1) % ring.len()]);
                line.extend(crate::cam::wrap::densify_unrolled((a.0, a.1 * r), (b.0, b.1 * r), r, r, 0.005).into_iter().map(|p| at(p.0, p.1 / r)));
            }
            line
        })
        .collect();
    let (lo, hi) = lines.iter().flatten().fold((DVec3::INFINITY, DVec3::NEG_INFINITY), |a, p| (a.0.min(*p), a.1.max(*p)));
    f.bounds = Some(Aabb { min: lo, max: hi });
    f.boundary_polyline = lines.first().cloned().unwrap_or_default();
    f.inner_boundary_polylines = lines;
}

/// The wound template `f` moved with its part (a pose without scale).
pub fn wound_moved(f: &CamFeature, by: glam::DMat4) -> CamFeature {
    let mut f = f.clone();
    f.position = by.transform_point3(f.position);
    f.orientation = by.transform_vector3(f.orientation).normalize_or_zero();
    if let Some(g) = f.wrap.as_mut() {
        g.axis_point = by.transform_point3(g.axis_point);
        g.axis_dir = by.transform_vector3(g.axis_dir).normalize_or_zero();
        g.e1 = by.transform_vector3(g.e1).normalize_or_zero();
    }
    draw_outlines(&mut f);
    f
}

/// The wound template `old` on the changed part, its size kept: on the
/// mantle of `mantles` nearest in size on the same axis direction. `None`:
/// it has none, or the drawing does not fit on it.
pub fn wound_again(old: &CamFeature, body: BodyId, mantles: &[Mantle]) -> Option<CamFeature> {
    let g = old.wrap.as_ref()?;
    let m = mantles
        .iter()
        .filter(|m| m.dir.cross(g.axis_dir).length() < 1e-6)
        .min_by(|a, b| (a.radius - g.outer_radius).abs().total_cmp(&(b.radius - g.outer_radius).abs()))?;
    // From the mantle's start and the top, whichever way the axis ran.
    let e2 = m.dir.cross(DVec3::Z);
    let turn = g.e1.dot(e2).atan2(g.e1.z);
    let s = g.axis_dir.dot(m.dir).signum();
    let u0 = (g.axis_point - m.start).dot(m.dir);
    let k = g.outer_radius / m.radius;
    let rings: Vec<Vec<(f64, f64)>> = g.rings.iter().map(|r| r.iter().map(|p| (u0 + s * p.0, turn + s * p.1 * k)).collect()).collect();
    let mid = rings.iter().flatten().fold((f64::INFINITY, f64::NEG_INFINITY), |a, p| (a.0.min(p.1), a.1.max(p.1)));
    let by = (0.5 * (mid.0 + mid.1) / std::f64::consts::TAU).round() * std::f64::consts::TAU;
    let rings = rings.into_iter().map(|r| r.into_iter().map(|p| (p.0, p.1 - by)).collect()).collect::<Vec<Vec<(f64, f64)>>>();
    // (Turned past the bottom it still goes round no more than once.)
    let (lo, hi) = (mid.0 - by, mid.1 - by);
    let fits = hi - lo <= std::f64::consts::TAU + 1e-6 && rings.iter().flatten().all(|p| p.0 >= -1e-6 && p.0 <= m.length + 1e-6);
    let depth = old.dimensions.depth;
    if !fits || depth >= m.radius - 1e-3 {
        return None;
    }
    let mut f = old.clone();
    f.body_id = body;
    let mid = 0.5 * (lo + hi);
    let u = rings.iter().flatten().fold((f64::INFINITY, f64::NEG_INFINITY), |a, p| (a.0.min(p.0), a.1.max(p.0)));
    f.orientation = DVec3::Z * mid.cos() + e2 * mid.sin();
    f.position = m.start + m.dir * (0.5 * (u.0 + u.1)) + f.orientation * m.radius;
    f.wrap = Some(WrapGeom { axis_point: m.start, axis_dir: m.dir, e1: DVec3::Z, floor_radius: m.radius - depth, outer_radius: m.radius, rings, ..g.clone() });
    draw_outlines(&mut f);
    Some(f)
}

/// The surface a template lies on, laid flat: points on it in mm.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Sheet {
    /// World XY at this height, seen from above.
    Flat { z: f64 },
    /// Along the axis and round it (from `e1` towards `dir × e1`).
    Round { point: DVec3, dir: DVec3, e1: DVec3, radius: f64 },
}

/// Larger or smaller about `anchor`, then moved (points of a [`Sheet`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Change {
    pub anchor: DVec2,
    /// Along each side of the sheet.
    pub scale: DVec2,
    pub by: DVec2,
}

impl Default for Change {
    fn default() -> Self {
        Self { anchor: DVec2::ZERO, scale: DVec2::ONE, by: DVec2::ZERO }
    }
}

impl Change {
    pub fn at(&self, p: DVec2) -> DVec2 {
        self.anchor + (p - self.anchor) * self.scale + self.by
    }
}

impl Sheet {
    /// `None`: no template, or one that does not lie as it was laid.
    pub fn of(f: &CamFeature) -> Option<Sheet> {
        if !is_template(f) {
            return None;
        }
        match f.wrap.as_ref() {
            Some(g) => (g.outer_radius > 1e-6).then_some(Sheet::Round { point: g.axis_point, dir: g.axis_dir, e1: g.e1, radius: g.outer_radius }),
            None => (f.orientation.z > 1.0 - 1e-9).then_some(Sheet::Flat { z: f.position.z }),
        }
    }

    /// Corners of the drawing `f` on it.
    pub fn frame(&self, f: &CamFeature) -> Option<(DVec2, DVec2)> {
        let grow = |e: Option<(DVec2, DVec2)>, p: DVec2| Some(e.map_or((p, p), |(lo, hi)| (lo.min(p), hi.max(p))));
        let e = match (self, f.wrap.as_ref()) {
            (Sheet::Round { radius, .. }, Some(g)) => g.rings.iter().flatten().map(|p| DVec2::new(p.0, p.1 * radius)).fold(None, grow),
            _ => f.inner_boundary_polylines.iter().flatten().map(|p| p.truncate()).fold(None, grow),
        };
        e.filter(|(lo, hi)| (*hi - *lo).max_element() > 1e-6)
    }

    /// Size of a frame [mm], along X or the axis first.
    pub fn size(&self, frame: (DVec2, DVec2)) -> DVec2 {
        frame.1 - frame.0
    }

    pub fn world(&self, p: DVec2) -> DVec3 {
        match *self {
            Sheet::Flat { z } => p.extend(z),
            Sheet::Round { point, dir, radius, .. } => point + dir * p.x + self.normal(p) * radius,
        }
    }

    fn normal(&self, p: DVec2) -> DVec3 {
        match *self {
            Sheet::Flat { .. } => DVec3::Z,
            Sheet::Round { dir, e1, radius, .. } => {
                let a = p.y / radius;
                e1 * a.cos() + dir.cross(e1) * a.sin()
            }
        }
    }

    /// Seen from outside at `p` when looked along `look`.
    pub fn faces(&self, p: DVec2, look: DVec3) -> bool {
        self.normal(p).dot(look) < -1e-6
    }

    /// Where a point of the world lies on it, round it on the turn nearest
    /// to `near`.
    fn point_of(&self, q: DVec3, near: DVec2) -> DVec2 {
        match *self {
            Sheet::Flat { .. } => q.truncate(),
            Sheet::Round { point, dir, e1, radius } => {
                let d = q - point;
                let turn = std::f64::consts::TAU * radius;
                let y = d.dot(dir.cross(e1)).atan2(d.dot(e1)) * radius;
                DVec2::new(d.dot(dir), y + ((near.y - y) / turn).round() * turn)
            }
        }
    }

    /// Where a line of sight meets it from outside, and how far along.
    pub fn hit(&self, origin: DVec3, look: DVec3, near: DVec2) -> Option<(DVec2, f64)> {
        let t = match *self {
            Sheet::Flat { z } => (look.z < -1e-6).then(|| (z - origin.z) / look.z)?,
            Sheet::Round { point, dir, radius, .. } => {
                let across = |v: DVec3| v - dir * v.dot(dir);
                let (o, l) = (across(origin - point), across(look));
                let (a, b, c) = (l.length_squared(), o.dot(l), o.length_squared() - radius * radius);
                let root = b * b - a * c;
                (a > 1e-12 && root >= 0.0).then(|| (-b - root.sqrt()) / a)?
            }
        };
        Some((self.point_of(origin + look * t, near), t))
    }

    /// A point of an outline drawn on it, after `c` (`middle` of the
    /// drawing). Only to look at.
    pub fn moved(&self, q: DVec3, middle: DVec2, c: &Change) -> DVec3 {
        self.world(c.at(self.point_of(q, middle)))
    }
}

/// The template `f` lying on `sheet` after `c`; as deep as before.
pub fn changed(f: &CamFeature, sheet: &Sheet, c: &Change) -> CamFeature {
    let mut f = f.clone();
    let even = (c.scale.x - c.scale.y).abs() < 1e-12;
    if let Some((lo, hi)) = sheet.frame(&f) {
        f.name = width_in_name(&f.name, even.then_some(c.scale.x), (hi - lo) * c.scale);
    }
    if let Some(d) = f.drawn.as_mut() {
        // On a mantle along Y the sheet's sides are Y and X of the drawing.
        let upright = matches!(sheet, Sheet::Round { dir, .. } if dir.y.abs() > dir.x.abs());
        let (x, y) = if upright { (c.scale.y, c.scale.x) } else { (c.scale.x, c.scale.y) };
        d.width *= x;
        if !even {
            d.stretch *= y / x;
        }
    }
    if let (Sheet::Round { radius, .. }, true) = (sheet, f.wrap.is_some()) {
        let middle = c.at(sheet.point_of(f.position, sheet.frame(&f).map_or(DVec2::ZERO, |(lo, hi)| 0.5 * (lo + hi))));
        (f.position, f.orientation) = (sheet.world(middle), sheet.normal(middle));
        for p in f.wrap.iter_mut().flat_map(|g| g.rings.iter_mut()).flatten() {
            let q = c.at(DVec2::new(p.0, p.1 * radius));
            *p = (q.x, q.y / radius);
        }
        f.dimensions.primary *= c.scale.x;
        f.dimensions.secondary *= c.scale.y;
        draw_outlines(&mut f);
        return f;
    }
    let lay = |p: &mut DVec3| *p = c.at(p.truncate()).extend(p.z);
    lay(&mut f.position);
    f.boundary_polyline.iter_mut().chain(f.inner_boundary_polylines.iter_mut().flatten()).for_each(lay);
    if let Some(b) = f.bounds.as_mut() {
        lay(&mut b.min);
        lay(&mut b.max);
    }
    if even {
        f.dimensions.primary *= c.scale.x;
        f.dimensions.secondary *= c.scale.x;
    } else if let Some((lo, hi)) = sheet.frame(&f) {
        // (The last point of a closed line is its first.)
        let rings: Vec<Vec<DVec2>> = f.inner_boundary_polylines.iter().map(|r| r[..r.len().saturating_sub(1)].iter().map(|p| p.truncate()).collect()).collect();
        f.dimensions.primary = (hi - lo).max_element();
        f.dimensions.secondary = widest_stroke(&rings, hi - lo);
    }
    f
}

/// „… (50.0 mm, 0.3 mm tief)“: the width after a change of size; stretched
/// one way (`even`: `None`) its `size`, „(50.0 × 20.0 mm, …“. A name
/// without it stays.
fn width_in_name(name: &str, even: Option<f64>, size: DVec2) -> String {
    if even == Some(1.0) {
        return name.to_string();
    }
    let at = name.rfind('(').map(|i| i + 1);
    let Some((a, b)) = at.and_then(|a| Some((a, a + name[a..].find(" mm")?))) else { return name.to_string() };
    let was: Vec<f64> = name[a..b].split(" × ").filter_map(|n| n.parse().ok()).collect();
    let now = match (was.as_slice(), even) {
        ([w], Some(k)) => format!("{:.1}", w * k),
        ([_] | [_, _], _) => format!("{:.1} × {:.1}", size.x, size.y),
        _ => return name.to_string(),
    };
    format!("{}{now}{}", &name[..a], &name[b..])
}

/// A depth with one decimal, a shallow one with two (0.04, not 0.0).
pub fn depth_text(depth: f64) -> String {
    if (depth * 10.0 - (depth * 10.0).round()).abs() < 1e-6 { format!("{depth:.1}") } else { format!("{depth:.2}") }
}

/// The engraving `f` as deep as `op` cuts it („Höhen → Tiefe“, 0: as it is),
/// also deeper than drawn or modelled: only the stock's thickness limits it
/// ([`through_stock`]). Anything else stays as it is.
pub fn for_op<'a>(op: &CamOperation, f: &'a CamFeature) -> Cow<'a, CamFeature> {
    let model = f.dimensions.depth;
    if !engraves(op, f) || op.depth <= 1e-6 || model <= 1e-6 {
        return Cow::Borrowed(f);
    }
    let depth = op.depth;
    if (depth - model).abs() < 1e-9 {
        return Cow::Borrowed(f);
    }
    let axis = f.orientation.try_normalize().unwrap_or(DVec3::Z);
    // The outlines lie on the floor, the top stays.
    let by = axis * (model - depth);
    let mut f = f.clone();
    f.dimensions.depth = depth;
    let lines = std::iter::once(&mut f.boundary_polyline).chain(f.inner_boundary_polylines.iter_mut());
    let (mut lo, mut hi) = (DVec3::INFINITY, DVec3::NEG_INFINITY);
    for p in lines.flatten() {
        *p += by;
        lo = lo.min(*p).min(*p + axis * depth);
        hi = hi.max(*p).max(*p + axis * depth);
    }
    if f.bounds.is_some() && lo.is_finite() {
        f.bounds = Some(Aabb { min: lo, max: hi });
    }
    Cow::Owned(f)
}

/// Why `op` cannot engrave `f` as deep as wanted: the stock is thinner.
pub fn through_stock(op: &CamOperation, f: &CamFeature, stock: &Aabb) -> Option<String> {
    if !engraves(op, f) {
        return None;
    }
    let f = for_op(op, f);
    let up = f.orientation.try_normalize().unwrap_or(DVec3::Z);
    let along = |b: &Aabb, d: DVec3| crate::cam::validation::aabb_max_along(b, d);
    let thick = along(f.bounds.as_ref()?, up) + along(stock, -up);
    let depth = f.dimensions.depth;
    (depth > thick + 1e-3).then(|| t!("validation.engraving_through", depth = format!("{depth:.2}"), thick = format!("{thick:.2}")))
}

pub fn engraves(op: &CamOperation, f: &CamFeature) -> bool {
    f.kind == FeatureKind::Engraving && matches!(op.kind, OperationKind::Engraving | OperationKind::VCarving)
}

/// Is `f` an engraving laid on from a template (not in the model)?
pub fn is_template(f: &CamFeature) -> bool {
    matches!(f.kind, FeatureKind::Engraving | FeatureKind::Wrapped) && f.stable_key.starts_with(KEY_PREFIX)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// An "O" 20 × 10 mm (outer and inner rectangle) and a dot inside it:
    /// read from SVG in mm (viewBox in mm), y turned up, nesting even–odd.
    #[test]
    fn svg_ring_with_hole_and_dot_in_mm() {
        let svg = r#"<svg xmlns="http://www.w3.org/2000/svg" width="40mm" height="20mm" viewBox="0 0 40 20">
            <path d="M5 5 H25 V15 H5 Z M8 8 V12 H22 V8 Z" fill="black"/>
            <circle cx="15" cy="10" r="1" fill="black"/>
            <line x1="0" y1="0" x2="10" y2="0" stroke="black"/>
        </svg>"#;
        let t = parse_svg(svg).unwrap();
        assert_eq!(t.rings.len(), 3, "{:?}", t.rings.len());
        let s = t.size();
        assert!((s.x - 20.0).abs() < 1e-3 && (s.y - 10.0).abs() < 1e-3, "{s:?}");
        let mut areas: Vec<f64> = t.rings.iter().map(|r| polygon::signed_area(r)).collect();
        areas.sort_by(|a, b| a.partial_cmp(b).unwrap());
        // Hole (clockwise) 14 × 4, outer 20 × 10, dot π·1².
        assert!((areas[0] + 56.0).abs() < 0.01, "{areas:?}");
        assert!((areas[1] - std::f64::consts::PI).abs() < 0.02, "{areas:?}");
        assert!((areas[2] - 200.0).abs() < 0.01, "{areas:?}");
        assert!(t.notes.iter().any(|n| n.contains('1')), "{:?}", t.notes);
        // y up: the SVG's top edge (y = 5) is the highest.
        let (lo, hi) = t.extent().unwrap();
        assert!((hi.y - -5.0 * 1.0).abs() < 1e-3 && (lo.y - -15.0).abs() < 1e-3, "{lo:?} {hi:?}");
        // Text not turned into paths: refused with the hint.
        assert!(parse_svg(r#"<svg xmlns="http://www.w3.org/2000/svg" width="10" height="10"><text x="1" y="5">A</text></svg>"#).is_err());
    }

    /// Placed 40 mm wide about (100, 50): scale 2, the feature's floor 0.8
    /// below the top, its stroke as wide as the "O"'s bar (2 × 3 = 6 mm; a
    /// little more where the bars meet in the corners).
    #[test]
    fn placed_feature_on_the_stock_top() {
        let svg = r#"<svg xmlns="http://www.w3.org/2000/svg" width="40mm" height="20mm" viewBox="0 0 40 20">
            <path d="M5 5 H25 V15 H5 Z M8 8 V12 H22 V8 Z" fill="black"/></svg>"#;
        let t = parse_svg(svg).unwrap();
        let rings = t.placed(40.0, DVec2::new(100.0, 50.0));
        let f = feature(FeatureId(7), BodyId(1), "Vorlage", "template.1", &rings, 20.0, 0.8).unwrap();
        let bb = f.bounds.unwrap();
        assert!((bb.min.x - 80.0).abs() < 1e-6 && (bb.max.x - 120.0).abs() < 1e-6, "{bb:?}");
        assert!((bb.min.y - 40.0).abs() < 1e-6 && (bb.max.y - 60.0).abs() < 1e-6, "{bb:?}");
        assert!((bb.min.z - 19.2).abs() < 1e-9 && (bb.max.z - 20.0).abs() < 1e-9);
        assert!(f.inner_boundary_polylines.iter().flatten().all(|p| (p.z - 19.2).abs() < 1e-9));
        assert!(f.dimensions.secondary > 5.9 && f.dimensions.secondary < 6.6, "{}", f.dimensions.secondary);
        assert!(is_template(&f) && f.face_ids.is_empty() && f.kind == FeatureKind::Engraving);
    }

    /// The sample templates in testdata/vorlagen read with their outlines and
    /// holes, without notes; unconverted text is refused with the hint.
    #[test]
    fn sample_templates_load() {
        let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/vorlagen");
        // (file, outlines, holes, width × height)
        for (name, n, holes, w, h) in [
            ("schild.svg", 3, 1, 74.0, 36.0),
            ("text.svg", 4, 1, 36.0, 14.0),
            ("rahmen.dxf", 3, 1, 60.0, 30.0),
            ("example.svg", 11, 4, 112.453, 23.227),
        ] {
            let t = read(&dir.join(name)).unwrap_or_else(|e| panic!("{name}: {e}"));
            assert_eq!(t.rings.len(), n, "{name}");
            assert_eq!(t.rings.iter().filter(|r| polygon::signed_area(r) < 0.0).count(), holes, "{name}");
            assert!(t.notes.is_empty(), "{name}: {:?}", t.notes);
            let s = t.size();
            assert!((s.x - w).abs() < 1e-3 && (s.y - h).abs() < 1e-3, "{name}: {s:?}");
        }
        let e = read(&dir.join("text_nicht_umgewandelt.svg")).unwrap_err();
        assert_eq!(e, t!("template.svg_text").to_string());
    }

    /// A DXF square with a round hole: one region, one hole, the circle in
    /// chords of ≤ 0.01 mm.
    #[test]
    fn dxf_square_with_round_hole() {
        let dxf = "0\nSECTION\n2\nENTITIES\n\
            0\nLWPOLYLINE\n8\n0\n90\n4\n70\n1\n10\n0\n20\n0\n10\n30\n20\n0\n10\n30\n20\n30\n10\n0\n20\n30\n\
            0\nCIRCLE\n8\n0\n10\n15\n20\n15\n40\n5\n\
            0\nENDSEC\n0\nEOF\n";
        let d = crate::cad::dxf::parse_dxf(dxf).unwrap();
        let t = from_dxf(&d).unwrap();
        assert_eq!(t.rings.len(), 2);
        let outer = t.rings.iter().find(|r| polygon::signed_area(r) > 0.0).unwrap();
        let hole = t.rings.iter().find(|r| polygon::signed_area(r) < 0.0).unwrap();
        assert!((polygon::signed_area(outer) - 900.0).abs() < 1e-6);
        // Chords of ≤ 0.01 mm lose about ⅔ · circumference · 0.01 mm².
        assert!((polygon::signed_area(hole) + std::f64::consts::PI * 25.0).abs() < 0.25, "{}", polygon::signed_area(hole));
    }

    /// SVG draws circles and round corners as curves: read as arcs again, a
    /// circle as one; letters keep their curves. Mirrored and turned, areas
    /// and holes stay.
    #[test]
    fn svg_circles_are_arcs_and_placing_keeps_the_regions() {
        let svg = r#"<svg xmlns="http://www.w3.org/2000/svg" width="60mm" height="40mm" viewBox="0 0 60 40">
            <rect x="0" y="0" width="60" height="40" rx="5" fill="black"/>
            <path d="M0 50 C10 40 20 70 30 50 L30 60 L0 60 Z" fill="black"/>
            <circle cx="20" cy="20" r="7.5" fill="black"/></svg>"#;
        let t = parse_svg(svg).unwrap();
        assert_eq!(t.regions.len(), 2);
        let plate = t.regions.iter().find(|r| r.holes.len() == 1).expect("the plate with its hole");
        assert!(matches!(plate.holes[0].segs[..], [Seg::Arc { r, sweep, .. }] if (r - 7.5).abs() < 0.01 && sweep.abs() > 6.283), "{:?}", plate.holes[0].segs);
        let arcs = plate.outer.segs.iter().filter(|s| matches!(s, Seg::Arc { r, .. } if (r - 5.0).abs() < 0.01)).count();
        assert_eq!((arcs, plate.outer.segs.len()), (4, 8), "{:?}", plate.outer.segs);
        assert!(t.regions.iter().any(|r| r.outer.segs.iter().any(|s| matches!(s, Seg::Curve(_)))));
        let at = Placement { width: 2.0 * t.size().x, center: DVec2::new(7.0, 9.0), angle_deg: 30.0, mirror: true, stretch: 1.0 };
        for (a, b) in t.regions.iter().zip(t.regions_at(&at)) {
            assert!((b.outer.area() / a.outer.area() - 4.0).abs() < 1e-6 && a.holes.len() == b.holes.len());
            // Every piece still meets the next.
            for (i, s) in b.outer.segs.iter().enumerate() {
                assert!(s.end().distance(b.outer.segs[(i + 1) % b.outer.segs.len()].start()) < 1e-6, "{:?}", b.outer.segs);
            }
        }
        for (a, b) in t.rings.iter().zip(t.placed_at(&at)) {
            assert!((polygon::signed_area(&b) / polygon::signed_area(a) - 4.0).abs() < 1e-6);
        }
        let turned = t.placed_extent(&Placement { width: t.size().x, center: DVec2::ZERO, angle_deg: 90.0, mirror: false, stretch: 1.0 }).unwrap();
        assert!((turned.1.y - turned.0.y - t.size().x).abs() < 1e-6 && (turned.0 + turned.1).length() < 1e-6);
    }

    /// The operation's depth counts, 0 is the engraving's own; the top stays.
    #[test]
    fn the_depth_of_the_operation() {
        let ring = vec![DVec2::new(0.0, 0.0), DVec2::new(20.0, 0.0), DVec2::new(20.0, 2.0), DVec2::new(0.0, 2.0)];
        let f = feature(FeatureId(1), BodyId(1), "t", "template.1", &[ring], 10.0, 0.5).unwrap();
        let mut op = CamOperation::base(crate::scene::object_id::OperationId(1), OperationKind::Engraving, "G", FeatureId(1));
        for (wanted, deep) in [(0.0, 0.5), (0.2, 0.2), (0.5, 0.5), (5.0, 5.0)] {
            op.depth = wanted;
            let g = for_op(&op, &f);
            assert!((g.dimensions.depth - deep).abs() < 1e-12);
            assert!(g.inner_boundary_polylines.iter().flatten().all(|p| (p.z - 10.0 + deep).abs() < 1e-12));
            let b = g.bounds.unwrap();
            assert!((b.min.z - 10.0 + deep).abs() < 1e-12 && (b.max.z - 10.0).abs() < 1e-12, "{b:?}");
            // Taken once more it stays.
            assert!(matches!(for_op(&op, &g), Cow::Borrowed(_)));
        }
    }
}

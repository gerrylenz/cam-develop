//! DXF import: a 2D drawing becomes a plate.
//!
//! The drawing is read here in pure Rust (ASCII DXF, R12 to current):
//! lines, arcs, circles, polylines with bulges, ellipses and splines, also
//! inside blocks (INSERT). The elements are chained into closed contours;
//! their nesting decides what is material: a contour at even depth is an
//! outline, its direct children are holes, a contour inside a hole is a
//! separate piece again. [`plate_shapes`] extrudes that with OCCT — it runs
//! in the import child process (`--dxf-worker`), like every OCCT step.

use glam::{DMat2, DVec2, DVec3};
use std::collections::{BTreeMap, HashMap};
use std::f64::consts::TAU;
use std::path::{Path, PathBuf};

/// Endpoints closer than this (mm) are one corner.
const JOIN_TOL: f64 = 0.01;
/// Nested block references deeper than this are ignored (a cycle).
const MAX_INSERT_DEPTH: usize = 8;

/// One drawing element in the XY plane (mm).
#[derive(Debug, Clone, PartialEq)]
pub enum Seg {
    Line(DVec2, DVec2),
    /// Circular arc from angle `a0` by `sweep` (signed, CCW positive);
    /// `|sweep| = 2π` is a full circle.
    Arc { c: DVec2, r: f64, a0: f64, sweep: f64 },
    /// Free curve (spline, ellipse) as points along it; OCCT interpolates.
    Curve(Vec<DVec2>),
}

impl Seg {
    pub fn start(&self) -> DVec2 {
        match self {
            Seg::Line(a, _) => *a,
            Seg::Arc { c, r, a0, .. } => *c + *r * DVec2::from_angle(*a0),
            Seg::Curve(p) => p[0],
        }
    }
    pub fn end(&self) -> DVec2 {
        match self {
            Seg::Line(_, b) => *b,
            Seg::Arc { c, r, a0, sweep } => *c + *r * DVec2::from_angle(a0 + sweep),
            Seg::Curve(p) => *p.last().unwrap(),
        }
    }
    fn mid(&self) -> DVec2 {
        match self {
            Seg::Line(a, b) => (*a + *b) * 0.5,
            Seg::Arc { c, r, a0, sweep } => *c + *r * DVec2::from_angle(a0 + sweep * 0.5),
            Seg::Curve(p) => p[p.len() / 2],
        }
    }
    fn reversed(&self) -> Seg {
        match self {
            Seg::Line(a, b) => Seg::Line(*b, *a),
            Seg::Arc { c, r, a0, sweep } => Seg::Arc { c: *c, r: *r, a0: a0 + sweep, sweep: -sweep },
            Seg::Curve(p) => Seg::Curve(p.iter().rev().copied().collect()),
        }
    }
    /// Closed on its own (a circle, a closed spline or ellipse).
    pub fn is_closed(&self) -> bool {
        match self {
            Seg::Arc { sweep, .. } => sweep.abs() >= TAU - 1e-9,
            Seg::Curve(p) => p.len() > 3 && p[0].distance(*p.last().unwrap()) <= JOIN_TOL,
            Seg::Line(..) => false,
        }
    }
    fn length_hint(&self) -> f64 {
        match self {
            Seg::Line(a, b) => a.distance(*b),
            Seg::Arc { r, sweep, .. } => r * sweep.abs(),
            Seg::Curve(p) => p.windows(2).map(|w| w[0].distance(w[1])).sum(),
        }
    }
    /// Points along the element, start included, end excluded.
    fn sample(&self, out: &mut Vec<DVec2>) {
        match self {
            Seg::Line(a, _) => out.push(*a),
            Seg::Arc { c, r, a0, sweep } => {
                let n = ((sweep.abs() / 5f64.to_radians()).ceil() as usize).max(2);
                for i in 0..n {
                    out.push(*c + *r * DVec2::from_angle(a0 + sweep * i as f64 / n as f64));
                }
            }
            Seg::Curve(p) => out.extend_from_slice(&p[..p.len() - 1]),
        }
    }
    /// The element under `x ↦ m·x + t`. An arc under a non-similar map
    /// (unequal block scales) becomes a curve.
    fn transformed(&self, m: DMat2, t: DVec2) -> Seg {
        let f = |p: DVec2| m * p + t;
        match self {
            Seg::Line(a, b) => Seg::Line(f(*a), f(*b)),
            Seg::Arc { c, r, a0, sweep } => {
                let (cx, cy) = (m.x_axis, m.y_axis);
                let similar = (cx.length() - cy.length()).abs() < 1e-9 * cx.length().max(1.0)
                    && cx.dot(cy).abs() < 1e-9 * cx.length_squared().max(1.0);
                if similar {
                    let s = cx.length();
                    let dir = m * DVec2::from_angle(*a0);
                    let flip = m.determinant() < 0.0;
                    Seg::Arc { c: f(*c), r: r * s, a0: dir.y.atan2(dir.x), sweep: if flip { -sweep } else { *sweep } }
                } else {
                    let n = ((sweep.abs() / 3f64.to_radians()).ceil() as usize).max(4);
                    Seg::Curve(
                        (0..=n).map(|i| f(*c + *r * DVec2::from_angle(a0 + sweep * i as f64 / n as f64))).collect(),
                    )
                }
            }
            Seg::Curve(p) => Seg::Curve(p.iter().map(|q| f(*q)).collect()),
        }
    }
}

/// A closed contour: elements end to end, the end of the last at the start
/// of the first.
#[derive(Debug, Clone)]
pub struct Contour {
    pub segs: Vec<Seg>,
    /// Polygon along it (for area and nesting).
    poly: Vec<DVec2>,
    /// Signed area (CCW positive).
    area: f64,
}

impl Contour {
    fn new(segs: Vec<Seg>) -> Self {
        let mut poly = Vec::new();
        for s in &segs {
            s.sample(&mut poly);
        }
        let n = poly.len();
        let area = (0..n).map(|i| poly[i].perp_dot(poly[(i + 1) % n])).sum::<f64>() * 0.5;
        Self { segs, poly, area }
    }
    pub fn area(&self) -> f64 {
        self.area.abs()
    }
    fn contains(&self, p: DVec2) -> bool {
        let mut inside = false;
        let n = self.poly.len();
        for i in 0..n {
            let (a, b) = (self.poly[i], self.poly[(i + 1) % n]);
            if (a.y > p.y) != (b.y > p.y) && p.x < a.x + (p.y - a.y) / (b.y - a.y) * (b.x - a.x) {
                inside = !inside;
            }
        }
        inside
    }
}

/// An outline with its holes: one plate piece.
#[derive(Debug, Clone)]
pub struct Region {
    pub outer: Contour,
    pub holes: Vec<Contour>,
}

/// What a DXF file holds, ready for the plate.
#[derive(Debug, Clone)]
pub struct DxfDrawing {
    pub regions: Vec<Region>,
    /// Chains that do not close (ignored).
    pub open_chains: usize,
    /// Entity types not used (texts, dimensions, hatches …) with their count.
    pub skipped: BTreeMap<String, usize>,
    /// Drawing unit as stored in the file (`$INSUNITS`), `None` = not given (mm assumed).
    pub unit: Option<&'static str>,
    /// Extent of the regions (mm), `None` when there is none.
    pub extent: Option<(DVec2, DVec2)>,
}

impl DxfDrawing {
    pub fn hole_count(&self) -> usize {
        self.regions.iter().map(|r| r.holes.len()).sum()
    }
}

/// Reads and interprets a DXF file.
pub fn read_dxf(path: &Path) -> Result<DxfDrawing, String> {
    let bytes = std::fs::read(path).map_err(|e| t!("dxf.unreadable", e = e))?;
    if bytes.starts_with(b"AutoCAD Binary DXF") {
        return Err(t!("dxf.binary").to_string());
    }
    parse_dxf(&String::from_utf8_lossy(&bytes))
}

/// [`read_dxf`] on the file content.
pub fn parse_dxf(text: &str) -> Result<DxfDrawing, String> {
    let pairs = group_pairs(text)?;
    let mut doc = RawDoc::default();
    doc.read(&pairs);
    let scale = doc.unit_scale();
    let mut segs = Vec::new();
    let mut skipped = BTreeMap::new();
    let m = DMat2::from_diagonal(DVec2::splat(scale));
    for e in &doc.entities {
        doc.emit(e, m, DVec2::ZERO, 0, &mut segs, &mut skipped);
    }
    let (contours, open_chains) = chain(segs);
    if contours.is_empty() {
        return Err(if open_chains > 0 { t!("dxf.only_open", n = open_chains) } else { t!("dxf.no_contour").to_string() });
    }
    let regions = nest(contours);
    let mut extent: Option<(DVec2, DVec2)> = None;
    for r in &regions {
        for p in &r.outer.poly {
            extent = Some(match extent {
                Some((lo, hi)) => (lo.min(*p), hi.max(*p)),
                None => (*p, *p),
            });
        }
    }
    Ok(DxfDrawing { regions, open_chains, skipped, unit: doc.unit_name(), extent })
}

/// `(group code, value)` pairs of the file.
fn group_pairs(text: &str) -> Result<Vec<(i32, String)>, String> {
    let mut lines = text.lines();
    let mut out = Vec::new();
    while let Some(code) = lines.next() {
        let code = code.trim();
        if code.is_empty() {
            continue;
        }
        let Ok(code) = code.parse::<i32>() else {
            return Err(t!("dxf.not_dxf").to_string());
        };
        let value = lines.next().unwrap_or("").trim().to_string();
        out.push((code, value));
    }
    if !out.iter().any(|(c, v)| *c == 0 && v == "SECTION") {
        return Err(t!("dxf.not_dxf").to_string());
    }
    Ok(out)
}

/// One entity: its type and its group pairs.
#[derive(Debug, Clone)]
struct Entity {
    kind: String,
    codes: Vec<(i32, String)>,
    /// POLYLINE: its VERTEX entities.
    vertices: Vec<Entity>,
}

impl Entity {
    fn f(&self, code: i32) -> Option<f64> {
        self.codes.iter().find(|(c, _)| *c == code).and_then(|(_, v)| v.parse().ok())
    }
    fn fd(&self, code: i32, d: f64) -> f64 {
        self.f(code).unwrap_or(d)
    }
    fn s(&self, code: i32) -> Option<&str> {
        self.codes.iter().find(|(c, _)| *c == code).map(|(_, v)| v.as_str())
    }
    fn all(&self, code: i32) -> Vec<f64> {
        self.codes.iter().filter(|(c, _)| *c == code).filter_map(|(_, v)| v.parse().ok()).collect()
    }
    /// Mirrored object coordinate system (extrusion direction −Z): x ↦ −x.
    fn ocs_flipped(&self) -> bool {
        self.fd(230, 1.0) < 0.0
    }
}

#[derive(Debug, Default)]
struct Block {
    base: DVec2,
    entities: Vec<Entity>,
}

#[derive(Debug, Default)]
struct RawDoc {
    insunits: Option<i32>,
    hidden_layers: Vec<String>,
    blocks: HashMap<String, Block>,
    entities: Vec<Entity>,
}

impl RawDoc {
    fn read(&mut self, pairs: &[(i32, String)]) {
        let mut i = 0;
        let mut section = String::new();
        let mut block: Option<(String, Block)> = None;
        while i < pairs.len() {
            let (code, value) = (&pairs[i].0, &pairs[i].1);
            if *code != 0 {
                i += 1;
                continue;
            }
            // An entity: this 0-pair up to the next one.
            let start = i + 1;
            let mut end = start;
            while end < pairs.len() && pairs[end].0 != 0 {
                end += 1;
            }
            let codes = pairs[start..end].to_vec();
            match value.as_str() {
                "SECTION" => {
                    section = codes.iter().find(|(c, _)| *c == 2).map(|(_, v)| v.clone()).unwrap_or_default();
                    // The header variables have no 0-pairs: they follow here.
                    if let Some(k) = codes.iter().position(|(c, v)| *c == 9 && v == "$INSUNITS") {
                        self.insunits = codes.get(k + 1).and_then(|(_, v)| v.parse().ok());
                    }
                }
                "ENDSEC" => section.clear(),
                "LAYER" if section == "TABLES" => {
                    let e = Entity { kind: value.clone(), codes, vertices: vec![] };
                    let frozen = e.f(70).is_some_and(|f| (f as i32) & 1 != 0);
                    let off = e.f(62).is_some_and(|c| c < 0.0);
                    if frozen || off {
                        if let Some(n) = e.s(2) {
                            self.hidden_layers.push(n.to_string());
                        }
                    }
                }
                "BLOCK" if section == "BLOCKS" => {
                    let e = Entity { kind: value.clone(), codes, vertices: vec![] };
                    let name = e.s(2).unwrap_or("").to_string();
                    block = Some((name, Block { base: DVec2::new(e.fd(10, 0.0), e.fd(20, 0.0)), entities: vec![] }));
                }
                "ENDBLK" => {
                    if let Some((name, b)) = block.take() {
                        self.blocks.insert(name, b);
                    }
                }
                _ if section == "ENTITIES" || (section == "BLOCKS" && block.is_some()) => {
                    let e = Entity { kind: value.clone(), codes, vertices: vec![] };
                    let target = match block.as_mut() {
                        Some((_, b)) if section == "BLOCKS" => &mut b.entities,
                        _ => &mut self.entities,
                    };
                    match e.kind.as_str() {
                        "VERTEX" => {
                            if let Some(p) = target.last_mut().filter(|p| p.kind == "POLYLINE") {
                                p.vertices.push(e);
                            }
                        }
                        "SEQEND" => {}
                        _ => target.push(e),
                    }
                }
                _ => {}
            }
            i = end;
        }
    }

    fn unit_scale(&self) -> f64 {
        match self.insunits {
            Some(1) => 25.4,
            Some(2) => 304.8,
            Some(5) => 10.0,
            Some(6) => 1000.0,
            Some(8) => 25.4e-6,
            Some(9) => 25.4e-3,
            Some(13) => 1e-3,
            Some(14) => 100.0,
            _ => 1.0,
        }
    }

    fn unit_name(&self) -> Option<&'static str> {
        Some(match self.insunits? {
            1 => "inch",
            2 => "ft",
            4 => "mm",
            5 => "cm",
            6 => "m",
            8 => "µin",
            9 => "mil",
            13 => "µm",
            14 => "dm",
            _ => return None,
        })
    }

    /// Adds the elements of `e` under `x ↦ m·x + t` to `out`.
    fn emit(
        &self,
        e: &Entity,
        m: DMat2,
        t: DVec2,
        depth: usize,
        out: &mut Vec<Seg>,
        skipped: &mut BTreeMap<String, usize>,
    ) {
        if e.s(8).is_some_and(|l| self.hidden_layers.iter().any(|h| h == l)) {
            return;
        }
        let mut local = Vec::new();
        let ocs = e.ocs_flipped();
        match e.kind.as_str() {
            "LINE" => {
                let a = DVec2::new(e.fd(10, 0.0), e.fd(20, 0.0));
                let b = DVec2::new(e.fd(11, 0.0), e.fd(21, 0.0));
                // A LINE is in world coordinates (no object system).
                out.extend(nonzero(Seg::Line(a, b)).map(|s| s.transformed(m, t)));
                return;
            }
            "CIRCLE" => {
                let c = DVec2::new(e.fd(10, 0.0), e.fd(20, 0.0));
                let r = e.fd(40, 0.0);
                if r > 0.0 {
                    local.push(Seg::Arc { c, r, a0: 0.0, sweep: TAU });
                }
            }
            "ARC" => {
                let c = DVec2::new(e.fd(10, 0.0), e.fd(20, 0.0));
                let r = e.fd(40, 0.0);
                let a0 = e.fd(50, 0.0).to_radians();
                let mut sweep = (e.fd(51, 360.0).to_radians() - a0).rem_euclid(TAU);
                if sweep < 1e-12 {
                    sweep = TAU;
                }
                if r > 0.0 {
                    local.push(Seg::Arc { c, r, a0, sweep });
                }
            }
            "LWPOLYLINE" => {
                let closed = e.f(70).is_some_and(|f| (f as i32) & 1 != 0);
                // Vertices in order; a bulge (42) belongs to the vertex before it.
                let mut pts: Vec<(DVec2, f64)> = Vec::new();
                let mut x = None;
                for (c, v) in &e.codes {
                    let Ok(v) = v.parse::<f64>() else { continue };
                    match c {
                        10 => x = Some(v),
                        20 => {
                            if let Some(x) = x.take() {
                                pts.push((DVec2::new(x, v), 0.0));
                            }
                        }
                        42 => {
                            if let Some(p) = pts.last_mut() {
                                p.1 = v;
                            }
                        }
                        _ => {}
                    }
                }
                polyline_segs(&pts, closed, &mut local);
            }
            "POLYLINE" => {
                let flags = e.f(70).map(|f| f as i32).unwrap_or(0);
                // 3D polylines, meshes and polyface meshes are not 2D outlines.
                if flags & (8 | 16 | 64) != 0 {
                    *skipped.entry(e.kind.clone()).or_default() += 1;
                    return;
                }
                let pts: Vec<(DVec2, f64)> = e
                    .vertices
                    .iter()
                    .map(|v| (DVec2::new(v.fd(10, 0.0), v.fd(20, 0.0)), v.fd(42, 0.0)))
                    .collect();
                polyline_segs(&pts, flags & 1 != 0, &mut local);
            }
            "ELLIPSE" => {
                // Ellipses are in world coordinates.
                let c = DVec2::new(e.fd(10, 0.0), e.fd(20, 0.0));
                let major = DVec2::new(e.fd(11, 0.0), e.fd(21, 0.0));
                let minor = major.perp() * e.fd(40, 1.0) * if ocs { -1.0 } else { 1.0 };
                let p0 = e.fd(41, 0.0);
                let mut span = (e.fd(42, TAU) - p0).rem_euclid(TAU);
                if span < 1e-12 {
                    span = TAU;
                }
                if major.length() > 0.0 {
                    let n = ((span / TAU * 96.0).ceil() as usize).max(8);
                    let pts = (0..=n)
                        .map(|i| {
                            let a = p0 + span * i as f64 / n as f64;
                            c + major * a.cos() + minor * a.sin()
                        })
                        .collect();
                    out.push(Seg::Curve(pts).transformed(m, t));
                }
                return;
            }
            "SPLINE" => {
                // Splines are in world coordinates.
                if let Some(pts) = spline_points(e) {
                    out.push(Seg::Curve(pts).transformed(m, t));
                }
                return;
            }
            "INSERT" => {
                let Some(block) = e.s(2).and_then(|n| self.blocks.get(n)) else { return };
                if depth >= MAX_INSERT_DEPTH {
                    return;
                }
                let p = DVec2::new(e.fd(10, 0.0), e.fd(20, 0.0));
                let s = DVec2::new(e.fd(41, 1.0), e.fd(42, 1.0));
                let rot = e.fd(50, 0.0).to_radians();
                let mut lm = DMat2::from_angle(rot) * DMat2::from_diagonal(s);
                let mut lt = p - lm * block.base;
                if ocs {
                    // Object system with −Z: the whole insert mirrored in x.
                    let flip = DMat2::from_diagonal(DVec2::new(-1.0, 1.0));
                    lm = flip * lm;
                    lt = flip * lt;
                }
                let (cm, ct) = (m * lm, m * lt + t);
                for be in &block.entities {
                    self.emit(be, cm, ct, depth + 1, out, skipped);
                }
                return;
            }
            "POINT" | "VIEWPORT" | "ATTDEF" | "ATTRIB" => return,
            other => {
                *skipped.entry(other.to_string()).or_default() += 1;
                return;
            }
        }
        // Object coordinate system with −Z: mirror x.
        let (om, ot) = if ocs { (m * DMat2::from_diagonal(DVec2::new(-1.0, 1.0)), t) } else { (m, t) };
        out.extend(local.into_iter().filter_map(nonzero).map(|s| s.transformed(om, ot)));
    }
}

fn nonzero(s: Seg) -> Option<Seg> {
    (s.is_closed() || s.length_hint() > 1e-9).then_some(s)
}

/// Polyline vertices with bulges to elements.
fn polyline_segs(pts: &[(DVec2, f64)], closed: bool, out: &mut Vec<Seg>) {
    let n = pts.len();
    if n < 2 {
        return;
    }
    let count = if closed { n } else { n - 1 };
    for i in 0..count {
        let (a, bulge) = pts[i];
        let b = pts[(i + 1) % n].0;
        if a.distance(b) < 1e-12 {
            continue;
        }
        out.push(bulge_seg(a, b, bulge));
    }
}

/// The element from `a` to `b` with bulge `bulge` (tan of a quarter of the
/// included angle, positive = CCW).
fn bulge_seg(a: DVec2, b: DVec2, bulge: f64) -> Seg {
    if bulge.abs() < 1e-12 {
        return Seg::Line(a, b);
    }
    let sweep = 4.0 * bulge.atan();
    let d = a.distance(b);
    let left = (b - a).perp() / d;
    let c = (a + b) * 0.5 + left * (d * 0.5 / (sweep * 0.5).tan());
    let r = c.distance(a);
    let a0 = (a - c).y.atan2((a - c).x);
    Seg::Arc { c, r, a0, sweep }
}

/// Points along a SPLINE (control points evaluated, else the fit points).
fn spline_points(e: &Entity) -> Option<Vec<DVec2>> {
    let degree = e.f(71).unwrap_or(3.0) as usize;
    let knots = e.all(40);
    let cx = e.all(10);
    let cy = e.all(20);
    let ctrl: Vec<DVec2> = cx.iter().zip(&cy).map(|(x, y)| DVec2::new(*x, *y)).collect();
    let weights = e.all(41);
    if ctrl.len() > degree && knots.len() == ctrl.len() + degree + 1 {
        let (u0, u1) = (knots[degree], knots[ctrl.len()]);
        if u1 <= u0 {
            return None;
        }
        let n = (ctrl.len() * 8).clamp(16, 400);
        let w = |i: usize| if weights.len() == ctrl.len() { weights[i] } else { 1.0 };
        return Some((0..=n).map(|i| de_boor(degree, &knots, &ctrl, &w, u0 + (u1 - u0) * i as f64 / n as f64)).collect());
    }
    let fx = e.all(11);
    let fy = e.all(21);
    let fit: Vec<DVec2> = fx.iter().zip(&fy).map(|(x, y)| DVec2::new(*x, *y)).collect();
    (fit.len() >= 2).then_some(fit)
}

/// Point of a (rational) B-spline at `u`.
fn de_boor(p: usize, knots: &[f64], ctrl: &[DVec2], w: &dyn Fn(usize) -> f64, u: f64) -> DVec2 {
    let n = ctrl.len();
    // Knot span: knots[k] <= u < knots[k+1], the last span closed.
    let mut k = p;
    while k + 1 < n && knots[k + 1] <= u {
        k += 1;
    }
    let mut d: Vec<DVec3> = (0..=p)
        .map(|j| {
            let i = k + j - p;
            let wi = w(i);
            DVec3::new(ctrl[i].x * wi, ctrl[i].y * wi, wi)
        })
        .collect();
    for r in 1..=p {
        for j in (r..=p).rev() {
            let i = k + j - p;
            let den = knots[i + p + 1 - r] - knots[i];
            let alpha = if den.abs() < 1e-15 { 0.0 } else { (u - knots[i]) / den };
            d[j] = d[j - 1] * (1.0 - alpha) + d[j] * alpha;
        }
    }
    let q = d[p];
    DVec2::new(q.x / q.z, q.y / q.z)
}

/// Chains the elements into closed contours; returns them and the number of
/// chains that stay open.
fn chain(segs: Vec<Seg>) -> (Vec<Contour>, usize) {
    let mut contours = Vec::new();
    let mut rest: Vec<Seg> = Vec::new();
    for s in segs {
        if s.is_closed() {
            contours.push(Contour::new(vec![s]));
        } else {
            rest.push(s);
        }
    }
    // Duplicates (drawn twice) would branch the chains.
    let mut uniq: Vec<Seg> = Vec::new();
    for s in rest {
        let dup = uniq.iter().any(|u| {
            let same = u.start().distance(s.start()) < JOIN_TOL && u.end().distance(s.end()) < JOIN_TOL;
            let rev = u.start().distance(s.end()) < JOIN_TOL && u.end().distance(s.start()) < JOIN_TOL;
            (same || rev) && u.mid().distance(s.mid()) < JOIN_TOL
        });
        if !dup {
            uniq.push(s);
        }
    }
    // Corner nodes: endpoints within JOIN_TOL are one.
    let mut nodes: Vec<DVec2> = Vec::new();
    let mut grid: HashMap<(i64, i64), Vec<usize>> = HashMap::new();
    let cell = |p: DVec2| ((p.x / JOIN_TOL).floor() as i64, (p.y / JOIN_TOL).floor() as i64);
    let mut node_of = |p: DVec2, nodes: &mut Vec<DVec2>| -> usize {
        let (cx, cy) = cell(p);
        for dx in -1..=1 {
            for dy in -1..=1 {
                if let Some(ids) = grid.get(&(cx + dx, cy + dy)) {
                    if let Some(&id) = ids.iter().find(|&&id| nodes[id].distance(p) <= JOIN_TOL) {
                        return id;
                    }
                }
            }
        }
        nodes.push(p);
        grid.entry((cx, cy)).or_default().push(nodes.len() - 1);
        nodes.len() - 1
    };
    let ends: Vec<(usize, usize)> = uniq.iter().map(|s| (node_of(s.start(), &mut nodes), node_of(s.end(), &mut nodes))).collect();
    let mut at: HashMap<usize, Vec<usize>> = HashMap::new();
    for (i, (a, b)) in ends.iter().enumerate() {
        at.entry(*a).or_default().push(i);
        at.entry(*b).or_default().push(i);
    }
    let mut used = vec![false; uniq.len()];
    let mut open = 0;
    for first in 0..uniq.len() {
        if used[first] {
            continue;
        }
        used[first] = true;
        let start = ends[first].0;
        let mut node = ends[first].1;
        let mut chain = vec![(first, false)];
        while node != start {
            let Some(&next) = at[&node].iter().find(|&&i| !used[i]) else { break };
            used[next] = true;
            let rev = ends[next].0 != node;
            node = if rev { ends[next].0 } else { ends[next].1 };
            chain.push((next, rev));
        }
        if node != start {
            open += 1;
            continue;
        }
        // Ends on the common corner points, so OCCT sees them meet.
        let segs = chain
            .into_iter()
            .map(|(i, rev)| {
                let s = if rev { uniq[i].reversed() } else { uniq[i].clone() };
                let (a, b) = if rev { (ends[i].1, ends[i].0) } else { (ends[i].0, ends[i].1) };
                snap(s, nodes[a], nodes[b])
            })
            .collect();
        contours.push(Contour::new(segs));
    }
    (contours, open)
}

/// `s` with its ends moved onto `a` and `b`.
fn snap(s: Seg, a: DVec2, b: DVec2) -> Seg {
    match s {
        Seg::Line(..) => Seg::Line(a, b),
        Seg::Curve(mut p) => {
            p[0] = a;
            *p.last_mut().unwrap() = b;
            Seg::Curve(p)
        }
        arc => arc,
    }
}

/// Outlines with their holes from the nesting depth of the contours.
fn nest(contours: Vec<Contour>) -> Vec<Region> {
    let n = contours.len();
    // Parent: the smallest contour around a point of this one.
    let parent: Vec<Option<usize>> = (0..n)
        .map(|i| {
            let p = contours[i].poly[0];
            (0..n)
                .filter(|&j| j != i && contours[j].area() > contours[i].area() && contours[j].contains(p))
                .min_by(|&a, &b| contours[a].area().total_cmp(&contours[b].area()))
        })
        .collect();
    let depth = |mut i: usize| {
        let mut d = 0;
        while let Some(p) = parent[i] {
            d += 1;
            i = p;
        }
        d
    };
    let mut regions: Vec<Region> = Vec::new();
    let mut index = vec![usize::MAX; n];
    for i in 0..n {
        if depth(i) % 2 == 0 {
            index[i] = regions.len();
            regions.push(Region { outer: contours[i].clone(), holes: vec![] });
        }
    }
    for i in 0..n {
        if depth(i) % 2 == 1 {
            let p = parent[i].unwrap();
            regions[index[p]].holes.push(contours[i].clone());
        }
    }
    regions
}

/// Path of the STEP made from `dxf` at `thickness`: next to the DXF, else in
/// the cache.
pub fn plate_step_path(dxf: &Path, thickness: f64) -> PathBuf {
    plate_dir(dxf).join(plate_file_name(dxf, thickness))
}

/// Folder for the plate STEP: the DXF's own when writable, else the cache.
pub fn plate_dir(dxf: &Path) -> PathBuf {
    dxf.parent().filter(|d| writable(d)).map(Path::to_path_buf).unwrap_or_else(|| {
        let d = crate::cam::cache_dir().join("dxf");
        let _ = std::fs::create_dir_all(&d);
        d
    })
}

/// `platte_dxf_12mm.step` for `platte.dxf` at 12 mm.
pub fn plate_file_name(dxf: &Path, thickness: f64) -> String {
    let stem = dxf.file_stem().map(|s| s.to_string_lossy().into_owned()).unwrap_or_else(|| "dxf".into());
    format!("{stem}_dxf_{}mm.step", fmt_mm(thickness))
}

fn writable(dir: &Path) -> bool {
    let probe = dir.join(format!(".cam-develop-write-test-{}", std::process::id()));
    let ok = std::fs::write(&probe, b"").is_ok();
    let _ = std::fs::remove_file(&probe);
    ok
}

/// `10`, `2.5` — thickness for a file name.
fn fmt_mm(v: f64) -> String {
    let s = format!("{v:.3}");
    s.trim_end_matches('0').trim_end_matches('.').replace('.', "_")
}

/// The plate pieces as OCCT solids: each outline extruded by `thickness` in
/// +Z, its holes cut through. Runs only in the import child process.
pub fn plate_shapes(drawing: &DxfDrawing, thickness: f64) -> Result<Vec<opencascade::primitives::Shape>, String> {
    use opencascade::primitives::{Face, Shape};
    let mut out = Vec::new();
    for r in &drawing.regions {
        let outer = contour_wire(&r.outer, 0.0);
        let mut solid: Shape = Face::from_wire(&outer).extrude(DVec3::Z * thickness).into();
        for h in &r.holes {
            let w = contour_wire(h, -1.0);
            let cutter: Shape = Face::from_wire(&w).extrude(DVec3::Z * (thickness + 2.0)).into();
            solid = solid.subtract(&cutter).into();
        }
        out.push(solid);
    }
    if out.is_empty() {
        return Err(t!("dxf.no_contour").to_string());
    }
    Ok(out)
}

fn contour_wire(c: &Contour, z: f64) -> opencascade::primitives::Wire {
    use opencascade::primitives::{Edge, Wire};
    let p3 = |p: DVec2| DVec3::new(p.x, p.y, z);
    let mut edges = Vec::new();
    for s in &c.segs {
        match s {
            Seg::Line(a, b) => edges.push(Edge::segment(p3(*a), p3(*b))),
            Seg::Arc { c, r, sweep, .. } if sweep.abs() >= TAU - 1e-9 => {
                edges.push(Edge::circle(p3(*c), DVec3::Z, *r));
            }
            Seg::Arc { .. } => edges.push(Edge::arc(p3(s.start()), p3(s.mid()), p3(s.end()))),
            Seg::Curve(p) if s.is_closed() => {
                // Interpolation cannot close on itself: two halves.
                let h = p.len() / 2;
                edges.push(Edge::spline_from_points(p[..=h].iter().map(|q| p3(*q)), None));
                let mut back: Vec<DVec3> = p[h..].iter().map(|q| p3(*q)).collect();
                *back.last_mut().unwrap() = p3(p[0]);
                edges.push(Edge::spline_from_points(back, None));
            }
            Seg::Curve(p) => edges.push(Edge::spline_from_points(p.iter().map(|q| p3(*q)), None)),
        }
    }
    Wire::from_edges(&edges)
}

/// Child-process entry: DXF → plate → STEP file, `_exit` (skip OCCT atexit).
/// Exit 0 = written; else the message is in `<out>.err`.
pub fn run_worker(dxf: PathBuf, out: PathBuf, thickness: f64) -> ! {
    let result = read_dxf(&dxf).and_then(|d| plate_shapes(&d, thickness)).and_then(|shapes| {
        opencascade::primitives::Shape::write_all_step(&shapes, &out).map_err(|e| format!("{e:?}"))
    });
    let code = match result {
        Ok(()) => 0,
        Err(e) => {
            let _ = std::fs::write(out.with_extension("err"), e);
            2
        }
    };
    unsafe { libc::_exit(code) }
}

/// GUI side: makes the plate STEP in a child process; returns its path.
pub fn plate_via_subprocess(dxf: &Path, thickness: f64) -> Result<PathBuf, String> {
    let out = plate_step_path(dxf, thickness);
    let err_file = out.with_extension("err");
    let _ = std::fs::remove_file(&err_file);
    let exe = std::env::current_exe().map_err(|e| e.to_string())?;
    let status = std::process::Command::new(exe)
        .arg("--dxf-worker")
        .arg(dxf)
        .arg(&out)
        .arg(thickness.to_string())
        .stdin(std::process::Stdio::null())
        .stdout(std::process::Stdio::null())
        .stderr(std::process::Stdio::null())
        .status()
        .map_err(|e| t!("cad.worker_start_failed", e = e))?;
    if status.success() && out.is_file() {
        return Ok(out);
    }
    let msg = std::fs::read_to_string(&err_file).unwrap_or_else(|_| format!("exit {:?}", status.code()));
    let _ = std::fs::remove_file(&err_file);
    Err(t!("dxf.plate_failed", e = msg))
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::PI;

    fn dxf(entities: &str) -> String {
        format!("0\nSECTION\n2\nHEADER\n9\n$INSUNITS\n70\n4\n0\nENDSEC\n0\nSECTION\n2\nENTITIES\n{entities}0\nENDSEC\n0\nEOF\n")
    }
    fn line(a: (f64, f64), b: (f64, f64)) -> String {
        format!("0\nLINE\n8\n0\n10\n{}\n20\n{}\n11\n{}\n21\n{}\n", a.0, a.1, b.0, b.1)
    }

    #[test]
    fn rectangle_of_lines_with_a_circle_is_a_plate_with_a_hole() {
        let mut e = String::new();
        // Lines in mixed order and direction.
        e += &line((0.0, 0.0), (100.0, 0.0));
        e += &line((100.0, 60.0), (0.0, 60.0));
        e += &line((100.0, 60.0), (100.0, 0.0));
        e += &line((0.0, 0.0), (0.0, 60.0));
        e += "0\nCIRCLE\n8\n0\n10\n50\n20\n30\n40\n10\n";
        let d = parse_dxf(&dxf(&e)).unwrap();
        assert_eq!(d.regions.len(), 1);
        assert_eq!(d.regions[0].holes.len(), 1);
        assert!((d.regions[0].outer.area() - 6000.0).abs() < 1e-6);
        assert_eq!(d.unit, Some("mm"));
        assert_eq!(d.open_chains, 0);
        let (lo, hi) = d.extent.unwrap();
        assert!(lo.abs_diff_eq(DVec2::ZERO, 1e-9) && hi.abs_diff_eq(DVec2::new(100.0, 60.0), 1e-9));
    }

    #[test]
    fn closed_lwpolyline_with_bulges_has_round_ends() {
        // A slot 40 × 10: two lines and two half circles (bulge 1).
        let e = "0\nLWPOLYLINE\n8\n0\n90\n4\n70\n1\n10\n0\n20\n0\n10\n40\n20\n0\n42\n1\n10\n40\n20\n10\n10\n0\n20\n10\n42\n1\n";
        let d = parse_dxf(&dxf(e)).unwrap();
        assert_eq!(d.regions.len(), 1);
        let area = 40.0 * 10.0 + PI * 25.0;
        assert!((d.regions[0].outer.area() - area).abs() < 0.2, "{}", d.regions[0].outer.area());
        let (lo, hi) = d.extent.unwrap();
        assert!((lo.x + 5.0).abs() < 0.05 && (hi.x - 45.0).abs() < 0.05, "{lo} {hi}");
    }

    #[test]
    fn island_in_a_hole_is_a_piece_of_its_own_and_open_chains_are_counted() {
        let mut e = String::new();
        for (r, c) in [(50.0, 0.0), (30.0, 0.0), (10.0, 0.0)] {
            e += &format!("0\nCIRCLE\n8\n0\n10\n{c}\n20\n0\n40\n{r}\n");
        }
        e += &line((200.0, 0.0), (210.0, 0.0));
        e += "0\nTEXT\n8\n0\n10\n0\n20\n0\n1\nHallo\n";
        let d = parse_dxf(&dxf(&e)).unwrap();
        assert_eq!(d.regions.len(), 2);
        assert_eq!(d.hole_count(), 1);
        assert_eq!(d.open_chains, 1);
        assert_eq!(d.skipped.get("TEXT"), Some(&1));
    }

    #[test]
    fn inch_drawing_is_scaled_and_blocks_are_placed() {
        let blocks = "0\nSECTION\n2\nBLOCKS\n0\nBLOCK\n2\nSQ\n10\n0\n20\n0\n0\nLWPOLYLINE\n8\n0\n70\n1\n10\n0\n20\n0\n10\n1\n20\n0\n10\n1\n20\n1\n10\n0\n20\n1\n0\nENDBLK\n0\nENDSEC\n";
        let ents = "0\nSECTION\n2\nENTITIES\n0\nINSERT\n2\nSQ\n10\n2\n20\n0\n41\n2\n42\n2\n50\n90\n0\nENDSEC\n";
        let text = format!("0\nSECTION\n2\nHEADER\n9\n$INSUNITS\n70\n1\n0\nENDSEC\n{blocks}{ents}0\nEOF\n");
        let d = parse_dxf(&text).unwrap();
        assert_eq!(d.unit, Some("inch"));
        assert_eq!(d.regions.len(), 1);
        // 2 × 2 inch square, rotated 90° about the insert point (2, 0).
        assert!((d.regions[0].outer.area() - 4.0 * 25.4 * 25.4).abs() < 1e-6);
        let (lo, hi) = d.extent.unwrap();
        assert!(lo.abs_diff_eq(DVec2::new(0.0, 0.0), 1e-6) && hi.abs_diff_eq(DVec2::new(50.8, 50.8), 1e-6), "{lo} {hi}");
    }

    #[test]
    fn mirrored_arc_keeps_its_place() {
        // A full circle drawn as two arcs, the second with extrusion −Z
        // (OCS: x mirrored, angles 90..270 there are 270..90 in the world).
        let e = "0\nARC\n8\n0\n10\n0\n20\n0\n40\n5\n50\n270\n51\n90\n0\nARC\n8\n0\n10\n0\n20\n0\n40\n5\n50\n270\n51\n90\n230\n-1\n";
        let d = parse_dxf(&dxf(e)).unwrap();
        assert_eq!(d.regions.len(), 1, "{d:?}");
        assert!((d.regions[0].outer.area() - PI * 25.0).abs() < 0.2);
    }

    #[test]
    fn spline_through_control_points_closes_with_lines() {
        // Quadratic clamped spline from (0,0) over (5,10) to (10,0), closed by a line.
        let e = "0\nSPLINE\n8\n0\n70\n8\n71\n2\n72\n6\n73\n3\n40\n0\n40\n0\n40\n0\n40\n1\n40\n1\n40\n1\n10\n0\n20\n0\n10\n5\n20\n10\n10\n10\n20\n0\n".to_string()
            + &line((10.0, 0.0), (0.0, 0.0));
        let d = parse_dxf(&dxf(&e)).unwrap();
        assert_eq!(d.regions.len(), 1);
        // Area under the parabola: 2/3 · 10 · 5.
        assert!((d.regions[0].outer.area() - 100.0 / 3.0).abs() < 0.1, "{}", d.regions[0].outer.area());
    }

    #[test]
    fn not_a_dxf_is_refused() {
        assert!(parse_dxf("hello\nworld\n").is_err());
        assert!(parse_dxf(&dxf(&line((0.0, 0.0), (1.0, 0.0)))).is_err());
    }

    #[test]
    fn plate_step_imports_with_the_hole() {
        let mut e = String::new();
        e += &line((0.0, 0.0), (100.0, 0.0));
        e += &line((100.0, 0.0), (100.0, 60.0));
        e += &line((100.0, 60.0), (0.0, 60.0));
        e += &line((0.0, 60.0), (0.0, 0.0));
        e += "0\nCIRCLE\n8\n0\n10\n50\n20\n30\n40\n10\n";
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("platte.dxf");
        std::fs::write(&path, dxf(&e)).unwrap();
        let shapes = plate_shapes(&read_dxf(&path).unwrap(), 12.0).unwrap();
        let step = plate_step_path(&path, 12.0);
        assert_eq!(step.file_name().unwrap(), "platte_dxf_12mm.step");
        opencascade::primitives::Shape::write_all_step(&shapes, &step).unwrap();
        let (doc, _scene) = crate::cad::step_importer::StepImporter::new(crate::cad::kernel::OcctKernel::new())
            .import(&step, 0.2)
            .unwrap();
        assert_eq!(doc.bodies.len(), 1);
        // 4 sides + top + bottom + the hole wall (one or two faces).
        let faces = doc.face_count();
        assert!((7..=8).contains(&faces), "faces {faces}");
        let bb = doc.bodies[0].bounding_box.unwrap();
        assert!((bb.max.z - bb.min.z - 12.0).abs() < 1e-3, "{bb:?}");
    }
}

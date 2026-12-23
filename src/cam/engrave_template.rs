//! Gravurvorlage (accepted 2026-12-19): an outline drawing (DXF, or SVG with
//! its text already turned into paths) laid onto the top of the part as an
//! engraving feature, for Gravieren or V-Carving. The drawing is not in the
//! model: the feature has no faces, its outline (down to its depth) is the
//! material the engraving may take out of the part (see
//! [`crate::cam::part_gouge::PartGougeChecker::without_engraving`]).
//!
//! The closed outlines are read as filled regions, nested even–odd: an
//! outline inside one other is a hole (the inside of an "O"), inside two
//! again a region (a dot in the "O"). Open lines are skipped.

use std::path::Path;

use glam::{DVec2, DVec3};

use crate::cam::feature::{CamFeature, FeatureDimensions, FeatureKind};
use crate::geometry::bounding_box::Aabb;
use crate::scene::object_id::{BodyId, FaceId, FeatureId};

/// Chord error of arcs and curves in the outlines [mm].
const CHORD_MM: f64 = 0.01;
/// Prefix of the stable key of a template feature (kept by recognition).
pub const KEY_PREFIX: &str = "template.";
/// SVG user unit (CSS px, 96 per inch) in mm.
const SVG_PX_MM: f64 = 25.4 / 96.0;

/// A drawing's closed outlines in mm (outer rings counter-clockwise, holes
/// clockwise; y up) and what was left out.
#[derive(Debug, Clone, Default)]
pub struct Template {
    pub rings: Vec<Vec<DVec2>>,
    pub notes: Vec<String>,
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
    pub fn placed(&self, width: f64, center: DVec2) -> Vec<Vec<DVec2>> {
        let Some((lo, hi)) = self.extent() else {
            return Vec::new();
        };
        let w = (hi.x - lo.x).max(1e-9);
        let s = width / w;
        let mid = (lo + hi) * 0.5;
        self.rings.iter().map(|r| r.iter().map(|p| center + (*p - mid) * s).collect()).collect()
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
    let mut t = Template { rings: orient(rings), notes: Vec::new() };
    if d.open_chains > 0 {
        t.notes.push(t!("template.open_lines", n = d.open_chains));
    }
    if t.rings.is_empty() {
        return Err(t!("template.no_outline").into());
    }
    Ok(t)
}

fn contour_points(c: &crate::cad::dxf::Contour) -> Vec<DVec2> {
    use crate::cad::dxf::Seg;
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
    let mut rings: Vec<Vec<DVec2>> = Vec::new();
    let mut strokes = 0usize;
    collect_svg(tree.root(), &mut rings, &mut strokes);
    let mut t = Template { rings: orient(rings), notes: Vec::new() };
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

fn collect_svg(g: &resvg::usvg::Group, rings: &mut Vec<Vec<DVec2>>, strokes: &mut usize) {
    use resvg::tiny_skia::{PathSegment, Point};
    use resvg::usvg::Node;
    for node in g.children() {
        match node {
            Node::Group(g) => collect_svg(g, rings, strokes),
            Node::Path(p) if p.is_visible() => {
                // Lines only (no fill, or none closing an area): skipped.
                let before = rings.len();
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
                let mut cur: Vec<DVec2> = Vec::new();
                let mut last = Point::zero();
                let close = |cur: &mut Vec<DVec2>, rings: &mut Vec<Vec<DVec2>>| {
                    if cur.len() >= 2 && cur[0].distance(*cur.last().unwrap()) < 1e-6 {
                        cur.pop();
                    }
                    if cur.len() >= 3 {
                        rings.push(std::mem::take(cur));
                    }
                    cur.clear();
                };
                for seg in p.data().segments() {
                    match seg {
                        PathSegment::MoveTo(q) => {
                            close(&mut cur, rings);
                            cur.push(map(q));
                            last = q;
                        }
                        PathSegment::LineTo(q) => {
                            cur.push(map(q));
                            last = q;
                        }
                        PathSegment::QuadTo(c, q) => {
                            let (a, c, b) = (map(last), map(c), map(q));
                            let n = curve_steps(a.distance(c) + c.distance(b));
                            for i in 1..=n {
                                let t = i as f64 / n as f64;
                                cur.push(a * (1.0 - t) * (1.0 - t) + c * 2.0 * t * (1.0 - t) + b * t * t);
                            }
                            last = q;
                        }
                        PathSegment::CubicTo(c1, c2, q) => {
                            let (a, c1, c2, b) = (map(last), map(c1), map(c2), map(q));
                            let n = curve_steps(a.distance(c1) + c1.distance(c2) + c2.distance(b));
                            for i in 1..=n {
                                let t = i as f64 / n as f64;
                                let u = 1.0 - t;
                                cur.push(a * u * u * u + c1 * 3.0 * u * u * t + c2 * 3.0 * u * t * t + b * t * t * t);
                            }
                            last = q;
                        }
                        PathSegment::Close => close(&mut cur, rings),
                    }
                }
                // An unclosed subpath of a filled path is filled closed.
                close(&mut cur, rings);
                if rings.len() == before && p.stroke().is_some() {
                    *strokes += 1;
                }
            }
            _ => {}
        }
    }
}

/// Points of a curve whose control polygon is `len` long (chords of at most
/// ~0.1 mm, at least 8).
fn curve_steps(len: f64) -> usize {
    ((len / 0.1).ceil() as usize).clamp(8, 2000)
}

fn signed_area(r: &[DVec2]) -> f64 {
    let n = r.len();
    (0..n).map(|i| r[i].perp_dot(r[(i + 1) % n])).sum::<f64>() * 0.5
}

fn contains(r: &[DVec2], p: DVec2) -> bool {
    let mut c = false;
    let n = r.len();
    for i in 0..n {
        let (a, b) = (r[i], r[(i + 1) % n]);
        if (a.y > p.y) != (b.y > p.y) && p.x < a.x + (p.y - a.y) * (b.x - a.x) / (b.y - a.y) {
            c = !c;
        }
    }
    c
}

/// Even–odd nesting: a ring inside an even number of others is a region
/// (counter-clockwise), inside an odd number a hole (clockwise).
fn orient(rings: Vec<Vec<DVec2>>) -> Vec<Vec<DVec2>> {
    let rings: Vec<Vec<DVec2>> = rings.into_iter().filter(|r| r.len() >= 3 && signed_area(r).abs() > 1e-9).collect();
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
                .filter(|(j, o)| *j != i && signed_area(o).abs() > signed_area(r).abs() && contains(o, p))
                .count()
        })
        .collect();
    rings
        .into_iter()
        .zip(depth)
        .map(|(mut r, d)| {
            let ccw = signed_area(&r) > 0.0;
            if ccw != (d % 2 == 0) {
                r.reverse();
            }
            r
        })
        .collect()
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
    // Widest stroke: twice the largest distance of a centre-line point to
    // its character's outline.
    let local: Vec<Vec<(f64, f64)>> = rings.iter().map(|r| r.iter().map(|p| (p.x, p.y)).collect()).collect();
    let width = crate::cam::toolpath_gen::engraving::characters(&local)
        .iter()
        .flat_map(|ch| crate::cam::toolpath_gen::engraving::axis_distances(ch))
        .fold(0.0_f64, f64::max)
        * 2.0;
    let width = if width > 1e-6 { width } else { (hi - lo).min_element() };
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
    let outer = rings.iter().max_by(|a, b| signed_area(a).partial_cmp(&signed_area(b)).unwrap_or(std::cmp::Ordering::Equal)).unwrap();
    f.boundary_polyline = ring3(outer);
    f.inner_boundary_polylines = rings.iter().map(ring3).collect();
    Ok(f)
}

/// Is `f` an engraving laid on from a template (not in the model)?
pub fn is_template(f: &CamFeature) -> bool {
    f.kind == FeatureKind::Engraving && f.stable_key.starts_with(KEY_PREFIX)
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
        let mut areas: Vec<f64> = t.rings.iter().map(|r| signed_area(r)).collect();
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
            assert_eq!(t.rings.iter().filter(|r| signed_area(r) < 0.0).count(), holes, "{name}");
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
        let outer = t.rings.iter().find(|r| signed_area(r) > 0.0).unwrap();
        let hole = t.rings.iter().find(|r| signed_area(r) < 0.0).unwrap();
        assert!((signed_area(outer) - 900.0).abs() < 1e-6);
        // Chords of ≤ 0.01 mm lose about ⅔ · circumference · 0.01 mm².
        assert!((signed_area(hole) + std::f64::consts::PI * 25.0).abs() < 0.25, "{}", signed_area(hole));
    }
}

//! A text as the closed outlines of its letters, in mm: laid on a part like
//! any other drawing ([`Template`]). Letters that overlap (joined scripts,
//! fonts put together of parts) become one outline, as they are seen. Fonts
//! of single lines ([`LineFont`]) keep their strokes.

use crate::cad::dxf::{Contour, Seg};
use crate::cam::engrave_template::{orient, Pen, Template};
use crate::cam::line_font::LineFont;
use crate::cam::toolpath_gen::adaptive::{from_paths64, to_paths64};
use clipper2_rust::FillRule;
use glam::DVec2;
use ttf_parser::gpos::{PairAdjustment, PositioningSubtable};
use ttf_parser::{Face, GlyphId};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
pub enum Align {
    #[default]
    Left,
    Centre,
    Right,
}

/// What is written and how it is set.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Lettering {
    pub text: String,
    /// Height of the capital letters [mm].
    pub height: f64,
    pub align: Align,
    /// Added between two letters [% of the height].
    pub spacing: f64,
    /// Distance of the lines [% of the font's own].
    pub line: f64,
}

/// A text and its font, kept with the drawing made of it and for the next
/// one.
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub struct TextSetup {
    pub letters: Lettering,
    pub family: String,
    pub style: crate::app::fonts::Style,
}

impl Default for Lettering {
    fn default() -> Self {
        Self { text: "Text".into(), height: 10.0, align: Align::Left, spacing: 0.0, line: 100.0 }
    }
}

struct Outline<'a> {
    pen: &'a mut Pen,
    at: DVec2,
    scale: f64,
}

impl Outline<'_> {
    fn p(&self, x: f32, y: f32) -> DVec2 {
        self.at + DVec2::new(x as f64, y as f64) * self.scale
    }
}

impl ttf_parser::OutlineBuilder for Outline<'_> {
    fn move_to(&mut self, x: f32, y: f32) {
        self.pen.move_to(self.p(x, y));
    }
    fn line_to(&mut self, x: f32, y: f32) {
        self.pen.line_to(self.p(x, y));
    }
    fn quad_to(&mut self, x1: f32, y1: f32, x: f32, y: f32) {
        self.pen.quad_to(self.p(x1, y1), self.p(x, y));
    }
    fn curve_to(&mut self, x1: f32, y1: f32, x2: f32, y2: f32, x: f32, y: f32) {
        self.pen.cubic_to(self.p(x1, y1), self.p(x2, y2), self.p(x, y));
    }
    fn close(&mut self) {
        self.pen.close();
    }
}

/// The font's own distances between certain letters („AV“).
struct Kerning<'a> {
    pairs: Vec<PairAdjustment<'a>>,
    old: Option<ttf_parser::kern::Table<'a>>,
}

impl<'a> Kerning<'a> {
    fn of(face: &Face<'a>) -> Self {
        let mut pairs = Vec::new();
        if let Some(gpos) = face.tables().gpos {
            let kern = ttf_parser::Tag::from_bytes(b"kern");
            let mut lookups: Vec<u16> = gpos.features.into_iter().filter(|f| f.tag == kern).flat_map(|f| f.lookup_indices).collect();
            lookups.sort_unstable();
            lookups.dedup();
            for l in lookups.into_iter().filter_map(|i| gpos.lookups.get(i)) {
                pairs.extend(l.subtables.into_iter::<PositioningSubtable>().filter_map(|s| match s {
                    PositioningSubtable::Pair(p) => Some(p),
                    _ => None,
                }));
            }
        }
        Self { pairs, old: face.tables().kern }
    }

    fn between(&self, a: GlyphId, b: GlyphId) -> f64 {
        for p in &self.pairs {
            let found = match p {
                PairAdjustment::Format1 { coverage, sets } => coverage.get(a).and_then(|i| sets.get(i)).and_then(|s| s.get(b)),
                PairAdjustment::Format2 { coverage, classes, matrix } => {
                    coverage.get(a).and_then(|_| matrix.get((classes.0.get(a), classes.1.get(b))))
                }
            };
            if let Some((first, _)) = found {
                return first.x_advance as f64;
            }
        }
        if !self.pairs.is_empty() {
            return 0.0;
        }
        let flat = self.old.iter().flat_map(|t| t.subtables).filter(|s| s.horizontal && !s.variable && !s.has_cross_stream);
        flat.filter_map(|s| s.glyphs_kerning(a, b)).map(f64::from).next().unwrap_or(0.0)
    }
}

/// Height of the capital letters in the font's units.
fn capitals(face: &Face) -> f64 {
    let own = face.capital_height().map(f64::from).filter(|h| *h > 0.0);
    let measured = || face.glyph_index('H').and_then(|g| face.glyph_bounding_box(g)).map(|b| b.y_max as f64).filter(|h| *h > 0.0);
    own.or_else(measured).unwrap_or(0.7 * face.units_per_em() as f64)
}

/// A font of either kind, measured in its own units.
enum Letters<'a> {
    Outlines(Box<Face<'a>>, Kerning<'a>),
    Lines(LineFont),
}

impl<'a> Letters<'a> {
    fn read(data: &'a [u8], index: u32) -> Result<Self, String> {
        if LineFont::is(data) {
            return LineFont::parse(data).map(Self::Lines).ok_or_else(|| t!("lettering.font_failed", e = "SVG"));
        }
        let face = Face::parse(data, index).map_err(|e| t!("lettering.font_failed", e = e))?;
        let kerning = Kerning::of(&face);
        Ok(Self::Outlines(Box::new(face), kerning))
    }

    fn capitals(&self) -> f64 {
        match self {
            Self::Outlines(f, _) => capitals(f),
            Self::Lines(f) => f.capitals,
        }
    }

    fn line(&self) -> f64 {
        match self {
            Self::Outlines(f, _) => f.ascender() as f64 - f.descender() as f64 + f.line_gap() as f64,
            Self::Lines(f) => f.line,
        }
    }

    fn glyph(&self, c: char) -> Option<u16> {
        match self {
            Self::Outlines(f, _) => f.glyph_index(c).map(|g| g.0),
            Self::Lines(f) => f.glyph(c),
        }
    }

    fn advance(&self, g: u16) -> f64 {
        match self {
            Self::Outlines(f, _) => f.glyph_hor_advance(GlyphId(g)).unwrap_or(0) as f64,
            Self::Lines(f) => f.advance(g),
        }
    }

    fn kerning(&self, a: u16, b: u16) -> f64 {
        match self {
            Self::Outlines(_, k) => k.between(GlyphId(a), GlyphId(b)),
            Self::Lines(f) => f.kerning(a, b),
        }
    }

    fn draw(&self, g: u16, at: DVec2, scale: f64) -> Pen {
        let mut pen = Pen::default();
        match self {
            Self::Outlines(f, _) => {
                let _ = f.outline_glyph(GlyphId(g), &mut Outline { pen: &mut pen, at, scale });
                pen.close();
            }
            Self::Lines(f) => f.draw(g, &mut pen, at, scale),
        }
        pen
    }

    /// Digits, and no letter of any script.
    fn only_digits(&self) -> bool {
        ('0'..='9').all(|c| self.glyph(c).is_some()) && !('A'..='Z').chain('a'..='z').any(|c| self.glyph(c).is_some())
    }
}

/// The outlines of `l` in the font `data` (its face `index`). Characters the
/// font does not have are left out and named in the notes.
pub fn outlines(l: &Lettering, data: &[u8], index: u32) -> Result<Template, String> {
    let font = Letters::read(data, index)?;
    let scale = l.height / font.capitals();
    let line = font.line() * scale * l.line / 100.0;
    let mut missing: Vec<char> = Vec::new();
    let mut glyphs: Vec<Pen> = Vec::new();
    // Every line starts at 0; set to its place when all widths are known.
    let mut rows: Vec<(std::ops::Range<usize>, f64)> = Vec::new();
    let mut set = Vec::new();
    for row in l.text.replace('\t', "    ").lines() {
        let from = set.len();
        let (mut x, mut end, mut before) = (0.0, 0.0, None);
        for c in row.chars().filter(|c| !c.is_control()) {
            let Some(g) = font.glyph(c) else {
                if !missing.contains(&c) {
                    missing.push(c);
                }
                continue;
            };
            if let Some(b) = before {
                x += font.kerning(b, g) * scale + l.spacing / 100.0 * l.height;
            }
            set.push((c, g, x));
            x += font.advance(g) * scale;
            end = x;
            before = Some(g);
        }
        rows.push((from..set.len(), end));
    }
    let wide = rows.iter().map(|r| r.1).fold(0.0, f64::max);
    for (k, (range, width)) in rows.into_iter().enumerate() {
        let left = match l.align {
            Align::Left => 0.0,
            Align::Centre => 0.5 * (wide - width),
            Align::Right => wide - width,
        };
        for &(c, g, x) in &set[range] {
            let pen = font.draw(g, DVec2::new(left + x, -(k as f64) * line), scale);
            if !pen.rings.is_empty() {
                glyphs.push(pen);
            } else if !c.is_whitespace() && !missing.contains(&c) {
                // Pictures only (coloured symbols): nothing to engrave.
                missing.push(c);
            }
        }
    }
    let mut t = Template { strokes: matches!(font, Letters::Lines(_)), ..Default::default() };
    if t.strokes {
        t.rings = glyphs.into_iter().flat_map(|g| g.rings).collect();
    } else {
        for g in touching(glyphs) {
            let (rings, contours) = as_seen(g);
            t.rings.extend(orient(rings));
            t.regions.extend(crate::cad::dxf::nest(contours));
        }
    }
    if !missing.is_empty() {
        let c = missing.iter().map(|c| c.to_string()).collect::<Vec<_>>().join(" ");
        t.notes.push(if font.only_digits() { t!("lettering.only_digits_missing", c = c) } else { t!("lettering.missing", c = c) });
    }
    Ok(t)
}

/// The letters in groups whose extents meet; the others cannot overlap.
fn touching(glyphs: Vec<Pen>) -> Vec<Pen> {
    let mut groups: Vec<(DVec2, DVec2, Pen)> = Vec::new();
    for mut g in glyphs {
        let mut it = g.rings.iter().flatten();
        let Some(first) = it.next().copied() else { continue };
        let (mut lo, mut hi) = it.fold((first, first), |(lo, hi), p| (lo.min(*p), hi.max(*p)));
        // Grown by a group it may meet another one.
        while let Some(i) = groups.iter().position(|(a, b, _)| a.cmple(hi).all() && lo.cmple(*b).all()) {
            let (a, b, mut o) = groups.remove(i);
            (lo, hi) = (lo.min(a), hi.max(b));
            o.rings.append(&mut g.rings);
            o.contours.append(&mut g.contours);
            g = o;
        }
        groups.push((lo, hi, g));
    }
    groups.into_iter().map(|g| g.2).collect()
}

/// A group as it is seen: where outlines overlap, the outline of all of
/// them (then of lines); else unchanged, with its arcs and curves.
fn as_seen(g: Pen) -> (Vec<Vec<DVec2>>, Vec<Contour>) {
    let area = |p: &clipper2_rust::Paths64| p.iter().map(|r| clipper2_rust::area(r)).sum::<f64>();
    let rings: Vec<Vec<(f64, f64)>> = g.rings.iter().map(|r| r.iter().map(|p| (p.x, p.y)).collect()).collect();
    let paths = to_paths64(&rings);
    let seen = clipper2_rust::union_subjects_64(&paths, FillRule::NonZero);
    let every_other = clipper2_rust::union_subjects_64(&paths, FillRule::EvenOdd);
    if (area(&seen) - area(&every_other)).abs() <= 1e-6 * area(&seen).abs() {
        let mut c = g.contours;
        c.retain(|c| c.area() > 1e-9);
        return (g.rings, c);
    }
    let rings: Vec<Vec<DVec2>> = from_paths64(&seen)
        .into_iter()
        .filter(|r| crate::geometry::polygon::signed_area(r).abs() > 1e-4)
        .map(|r| r.into_iter().map(|(x, y)| DVec2::new(x, y)).collect())
        .collect();
    let contours = rings.iter().map(|r| Contour::new((0..r.len()).map(|i| Seg::Line(r[i], r[(i + 1) % r.len()])).collect())).collect();
    (rings, contours)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geometry::polygon::signed_area;

    fn written(l: Lettering) -> Template {
        outlines(&l, &crate::app::fonts::built_in().data, 0).unwrap()
    }

    fn text(text: &str) -> Lettering {
        Lettering { text: text.into(), ..Default::default() }
    }

    fn holes(t: &Template) -> usize {
        t.regions.iter().map(|r| r.holes.len()).sum()
    }

    #[test]
    fn letters_have_their_height_and_their_holes() {
        let t = written(text("H"));
        assert!((t.size().y - 10.0).abs() < 0.05, "{}", t.size());
        assert!((written(Lettering { height: 25.0, ..text("H") }).size().y - 25.0).abs() < 0.1);
        // Outlines counter-clockwise, insides clockwise.
        let t = written(text("O8ä"));
        assert_eq!((t.regions.len(), holes(&t), t.rings.len()), (5, 4, 9));
        assert_eq!(t.rings.iter().filter(|r| signed_area(r) < 0.0).count(), 4);
        // The curves are kept.
        assert!(t.regions[0].outer.segs.iter().any(|s| !matches!(s, Seg::Line(..))));
    }

    #[test]
    fn overlapping_letters_are_one_outline() {
        let apart = written(text("HH"));
        assert_eq!(apart.regions.len(), 2);
        let area = |t: &Template| t.rings.iter().map(|r| signed_area(r)).sum::<f64>();
        // The second H so far to the left that its stem crosses the first's bar.
        let joined = written(Lettering { spacing: -50.0, ..text("HH") });
        assert_eq!(joined.regions.len(), 1, "{:?}", joined.size());
        assert!(area(&joined) < area(&apart) - 0.1, "{} {}", area(&joined), area(&apart));
        for (i, a) in joined.rings.iter().enumerate() {
            assert!(a.len() >= 3 && signed_area(a).abs() > 1e-4, "{i}");
        }
    }

    #[test]
    fn lines_and_spacing() {
        let one = written(text("HHH\nH"));
        let (lo, hi) = one.extent().unwrap();
        assert!(hi.y > 9.9 && lo.y < -5.0, "{lo} {hi}");
        // The short line: at the left, in the middle, at the right.
        let left = |align| {
            let t = written(Lettering { align, ..text("HHH\nH") });
            let second = t.rings.iter().flatten().filter(|p| p.y < -1.0).map(|p| p.x).fold(f64::INFINITY, f64::min);
            second - t.extent().unwrap().0.x
        };
        let (l, c, r) = (left(Align::Left), left(Align::Centre), left(Align::Right));
        assert!(l.abs() < 1e-6 && (r - 2.0 * c).abs() < 1e-6 && r > 10.0, "{l} {c} {r}");
        let (narrow, wide) = (written(text("HHH")).size().x, written(Lettering { spacing: 20.0, ..text("HHH") }).size().x);
        assert!((wide - narrow - 4.0).abs() < 1e-6, "{narrow} {wide}");
        // The font's own distance: A and V nearer than their widths.
        let (av, a, v) = (written(text("AV")).size().x, written(text("A")).size().x, written(text("V")).size().x);
        assert!(av < a + v, "{av} {a} {v}");
    }

    /// Every font of single lines built in writes what German and technical
    /// lettering needs, in its height.
    #[test]
    fn fonts_of_single_lines() {
        for f in crate::app::fonts::find(&[]).iter().filter(|f| f.lines) {
            for s in &f.styles {
                let font = crate::app::fonts::load(&f.name, &s.style).unwrap();
                assert_eq!(font.family, f.name);
                let t = outlines(&text("ÄÖÜäöüß Ø 12,5 ° € % & Hhgi."), &font.data, 0).unwrap();
                assert!(t.strokes && t.notes.is_empty() && t.regions.is_empty(), "{}: {:?}", f.name, t.notes);
                assert!(t.rings.iter().all(|r| r.len() >= 3), "{}", f.name);
                let h = outlines(&text("H"), &font.data, 0).unwrap();
                let (lo, hi) = h.extent().unwrap();
                assert!((hi.y - 10.0).abs() < 0.3 && lo.y > -3.0, "{}: {lo} {hi}", f.name);
            }
        }
    }

    #[test]
    fn what_the_font_does_not_have_is_said() {
        let t = written(text("a\u{4e2d}b\u{4e2d}"));
        assert_eq!((t.regions.len(), t.notes.len()), (2, 1));
        assert!(t.notes[0].contains('\u{4e2d}'));
        let t = written(text(" \n\t"));
        assert!(t.rings.is_empty() && t.notes.is_empty());
        assert!(outlines(&text("a"), b"no font", 0).is_err());
    }

    /// Every font of this computer: `cargo test every_font_here -- --ignored`.
    #[test]
    #[ignore = "looks at the fonts installed"]
    fn every_font_here() {
        let start = std::time::Instant::now();
        let all = loop {
            if let Some(a) = crate::app::fonts::all() {
                break a;
            }
            std::thread::sleep(std::time::Duration::from_millis(5));
        };
        println!("{} families in {:?}", all.len(), start.elapsed());
        let (mut offered, mut wrong) = (0, Vec::new());
        let (mut n, mut slow, mut bare) = (0, (std::time::Duration::ZERO, String::new()), 0);
        for f in all.iter() {
            for found in &f.styles {
                let s = &found.style;
                let font = crate::app::fonts::load(&f.name, s).unwrap_or_else(|e| panic!("{} {s:?}: {e}", f.name));
                let start = std::time::Instant::now();
                let what = "Größe 8 & Äpfel, 100 % AV";
                let t = outlines(&text(what), &font.data, s.index).unwrap();
                // Offered are those that can write it, all of it.
                offered += usize::from(found.writes(what));
                if found.writes(what) != t.notes.is_empty() {
                    wrong.push(format!("{} {}: {:?}", f.name, s.name, t.notes));
                }
                n += 1;
                bare += usize::from(t.rings.is_empty());
                if start.elapsed() > slow.0 {
                    slow = (start.elapsed(), f.name.clone());
                }
                assert!(t.rings.iter().flatten().all(|p| p.is_finite()), "{}", f.name);
                assert_eq!(t.rings.len(), t.regions.iter().map(|r| 1 + r.holes.len()).sum::<usize>(), "{} {}", f.name, s.name);
            }
        }
        println!("{n} faces, {bare} without these letters, slowest {slow:?}; {offered} offered");
        assert!(wrong.is_empty(), "{} {wrong:#?}", wrong.len());
    }
}

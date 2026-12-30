//! Fonts whose letters are single lines, for engraving: the tool runs once
//! along each stroke. Read from SVG fonts (`<glyph unicode d>`).

use crate::cam::engrave_template::Pen;
use glam::DVec2;
use resvg::usvg::{self, roxmltree};
use std::collections::HashMap;

struct Glyph {
    c: char,
    advance: f64,
    d: String,
}

pub struct LineFont {
    glyphs: Vec<Glyph>,
    by_char: HashMap<char, u16>,
    kern: HashMap<(u16, u16), f64>,
    pub family: Option<String>,
    pub style: String,
    /// Height of the capital letters.
    pub capitals: f64,
    /// Distance of two lines.
    pub line: f64,
}

/// A stroke shorter than this share of the capitals is a dot …
const DOT: f64 = 0.01;
/// … drawn this long.
const DOT_LONG: f64 = 0.04;

impl LineFont {
    pub fn is(data: &[u8]) -> bool {
        data.first() == Some(&b'<')
    }

    pub fn parse(data: &[u8]) -> Option<LineFont> {
        let text = std::str::from_utf8(data).ok()?;
        let doc = roxmltree::Document::parse_with_options(text, roxmltree::ParsingOptions { allow_dtd: true, ..Default::default() }).ok()?;
        let number = |n: &roxmltree::Node, a: &str| n.attribute(a).and_then(|v| v.trim().parse::<f64>().ok());
        let font = doc.descendants().find(|n| n.has_tag_name("font") || n.tag_name().name() == "font")?;
        let face = font.children().find(|n| n.tag_name().name() == "font-face")?;
        let wide = number(&font, "horiz-adv-x").unwrap_or(0.0);
        let family = face.attribute("font-family").map(|s| s.trim().to_string()).filter(|s| !s.is_empty());
        let style = if face.attribute("font-style").is_some_and(|s| s == "italic" || s == "oblique") { "Italic" } else { "Regular" };
        let mut f = LineFont { glyphs: Vec::new(), by_char: HashMap::new(), kern: HashMap::new(), family, style: style.into(), capitals: 0.0, line: 0.0 };
        let mut names: HashMap<&str, u16> = HashMap::new();
        for g in font.children().filter(|n| n.tag_name().name() == "glyph") {
            let mut u = g.attribute("unicode").unwrap_or("").chars();
            // Not for ligatures.
            let (Some(c), None) = (u.next(), u.next()) else { continue };
            let i = f.glyphs.len() as u16;
            if f.by_char.contains_key(&c) {
                continue;
            }
            f.by_char.insert(c, i);
            if let Some(n) = g.attribute("glyph-name") {
                names.insert(n, i);
            }
            f.glyphs.push(Glyph { c, advance: number(&g, "horiz-adv-x").unwrap_or(wide), d: g.attribute("d").unwrap_or("").to_string() });
        }
        for k in font.children().filter(|n| n.tag_name().name() == "hkern") {
            let side = |a: &str| -> Vec<u16> { k.attribute(a).unwrap_or("").split(',').filter_map(|n| names.get(n.trim()).copied()).collect() };
            let (first, second) = (side("g1"), side("g2"));
            for a in &first {
                for b in &second {
                    f.kern.entry((*a, *b)).or_insert(number(&k, "k").unwrap_or(0.0));
                }
            }
        }
        // Measured: some fonts state another height than they have.
        let em = number(&face, "units-per-em").unwrap_or(1000.0);
        let high = f.glyph('H').and_then(|h| f.strokes(h).into_iter().flatten().map(|p| p.y).reduce(f64::max)).filter(|h| *h > 0.0);
        f.capitals = high.unwrap_or(0.7 * em);
        f.line = 1.2 * em;
        (!f.glyphs.is_empty()).then_some(f)
    }

    /// Every character it has a stroke for.
    pub fn characters(&self) -> impl Iterator<Item = char> + '_ {
        self.glyphs.iter().filter(|g| !g.d.trim().is_empty()).map(|g| g.c)
    }

    pub fn glyph(&self, c: char) -> Option<u16> {
        self.by_char.get(&c).copied()
    }

    pub fn advance(&self, g: u16) -> f64 {
        self.glyphs[g as usize].advance
    }

    pub fn kerning(&self, a: u16, b: u16) -> f64 {
        // The font gives how much nearer.
        -self.kern.get(&(a, b)).copied().unwrap_or(0.0)
    }

    fn path(&self, g: u16) -> Option<usvg::Tree> {
        let d = &self.glyphs[g as usize].d;
        if d.trim().is_empty() {
            return None;
        }
        let svg = format!(r#"<svg xmlns="http://www.w3.org/2000/svg" width="1000" height="1000"><path d="{d}" fill="none" stroke="black"/></svg>"#);
        usvg::Tree::from_str(&svg, &usvg::Options::default()).ok()
    }

    /// The strokes in the font's units, curves by their ends.
    fn strokes(&self, g: u16) -> Vec<Vec<DVec2>> {
        let mut pen = Pen::default();
        self.draw(g, &mut pen, DVec2::ZERO, 1.0);
        pen.rings
    }

    /// Draws `g` at `at`: its strokes as closed lines that run there and back
    /// ([`Pen::stroke`]).
    pub(super) fn draw(&self, g: u16, pen: &mut Pen, at: DVec2, scale: f64) {
        use resvg::tiny_skia::PathSegment as S;
        let Some(tree) = self.path(g) else { return };
        let p = |q: resvg::tiny_skia::Point| at + DVec2::new(q.x as f64, q.y as f64) * scale;
        let from = pen.lines.len();
        for n in tree.root().children() {
            let usvg::Node::Path(path) = n else { continue };
            for s in path.data().segments() {
                match s {
                    S::MoveTo(q) => {
                        pen.stroke();
                        pen.move_to(p(q));
                    }
                    S::LineTo(q) => pen.line_to(p(q)),
                    S::QuadTo(c, q) => pen.quad_to(p(c), p(q)),
                    S::CubicTo(a, b, q) => pen.cubic_to(p(a), p(b), p(q)),
                    S::Close => pen.back_to_start(),
                }
            }
            pen.stroke();
        }
        let capitals = if self.capitals > 0.0 { self.capitals } else { 700.0 } * scale;
        let mine = pen.lines.split_off(from);
        let long = |l: &Vec<DVec2>| l.iter().any(|q| q.distance(l[0]) > DOT * capitals);
        let (strokes, dots): (Vec<_>, Vec<_>) = mine.into_iter().partition(long);
        for d in dots {
            // The end of a stroke set twice is no dot.
            let on = strokes.iter().flat_map(|l| l.windows(2)).any(|w| {
                let e = w[1] - w[0];
                let t = ((d[0] - w[0]).dot(e) / e.length_squared().max(1e-18)).clamp(0.0, 1.0);
                (w[0] + e * t).distance(d[0]) < 2.0 * DOT * capitals
            });
            if !on {
                let half = DVec2::X * 0.5 * DOT_LONG * capitals;
                pen.lines.push(vec![d[0] - half, d[0] + half]);
            }
        }
        pen.lines.extend(strokes);
        for l in pen.lines.drain(from..) {
            pen.rings.push(there_and_back(l));
        }
    }
}

/// A line as a closed one: there and the same way back; one that ends where
/// it began as it is. So it is laid on, moved and wound like any outline;
/// [`along`] finds the line again.
fn there_and_back(mut l: Vec<DVec2>) -> Vec<DVec2> {
    if l.len() > 3 && l[0].distance(l[l.len() - 1]) < 1e-6 {
        l.pop();
        return l;
    }
    if l.len() == 2 {
        l.insert(1, 0.5 * (l[0] + l[1]));
    }
    let back: Vec<DVec2> = l[1..l.len() - 1].iter().rev().copied().collect();
    l.extend(back);
    l
}

/// The way along the closed line `ring` (its first point not repeated): once
/// round, or once along where it runs there and back.
pub fn along(ring: &[(f64, f64)]) -> Vec<(f64, f64)> {
    let n = ring.len();
    let same = |a: (f64, f64), b: (f64, f64)| (a.0 - b.0).abs() < 1e-7 && (a.1 - b.1).abs() < 1e-7;
    if n >= 4 && n % 2 == 0 {
        // The point it turns at: both sides of it alike.
        if let Some(s) = (0..n / 2).find(|s| (1..n / 2).all(|i| same(ring[(s + i) % n], ring[(s + n - i) % n]))) {
            return (0..=n / 2).map(|i| ring[(s + i) % n]).collect();
        }
    }
    ring.iter().chain(ring.first()).copied().collect()
}

/// Is `ring` a line there and back?
pub fn is_line(ring: &[(f64, f64)]) -> bool {
    along(ring).len() <= ring.len()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_line_is_found_again_wherever_it_begins() {
        for n in 2..6 {
            let line: Vec<DVec2> = (0..n).map(|i| DVec2::new(i as f64, (i * i) as f64)).collect();
            let mut ring: Vec<(f64, f64)> = there_and_back(line.clone()).iter().map(|p| (p.x, p.y)).collect();
            assert!(ring.len() >= 4);
            for _ in 0..ring.len() {
                ring.rotate_left(1);
                let mut l = along(&ring);
                if l[0].0 > 0.0 {
                    l.reverse();
                }
                assert!(is_line(&ring) && l[0] == (0.0, 0.0) && l[l.len() - 1] == (line[n - 1].x, line[n - 1].y), "{n}: {l:?}");
            }
            ring.reverse();
            assert!(is_line(&ring));
        }
        let square = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)];
        assert!(!is_line(&square) && along(&square).len() == 5);
        let l: Vec<DVec2> = square.iter().chain([&square[0]]).map(|p| DVec2::new(p.0, p.1)).collect();
        assert_eq!(there_and_back(l).len(), 4);
    }
}

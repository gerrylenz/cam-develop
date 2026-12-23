//! Glyph outlines for the text generator scripts (shared by `#[path]`).

use glam::DVec2;

pub const DEFAULT_FONT: &str = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf";

/// Glyph outline flattened to closed polylines, in font units.
pub struct Flatten {
    pub rings: Vec<Vec<DVec2>>,
    cur: Vec<DVec2>,
    step: f64,
}

impl Flatten {
    /// `step`: chord length of the flattened curves, in font units.
    pub fn new(step: f64) -> Self {
        Self { rings: Vec::new(), cur: Vec::new(), step }
    }
    fn last(&self) -> DVec2 {
        *self.cur.last().unwrap_or(&DVec2::ZERO)
    }
    pub fn close_ring(&mut self) {
        let mut ring = std::mem::take(&mut self.cur);
        ring.dedup_by(|a, b| a.distance(*b) < 1e-6);
        if ring.len() > 1 && ring[0].distance(*ring.last().unwrap()) < 1e-6 {
            ring.pop();
        }
        if ring.len() >= 3 {
            self.rings.push(ring);
        }
    }
}

impl ttf_parser::OutlineBuilder for Flatten {
    fn move_to(&mut self, x: f32, y: f32) {
        self.close_ring();
        self.cur.push(DVec2::new(x as f64, y as f64));
    }
    fn line_to(&mut self, x: f32, y: f32) {
        self.cur.push(DVec2::new(x as f64, y as f64));
    }
    fn quad_to(&mut self, x1: f32, y1: f32, x: f32, y: f32) {
        let (p0, p1, p2) = (self.last(), DVec2::new(x1 as f64, y1 as f64), DVec2::new(x as f64, y as f64));
        let n = ((p0.distance(p1) + p1.distance(p2)) / self.step).ceil().max(1.0) as usize;
        for i in 1..=n {
            let t = i as f64 / n as f64;
            self.cur.push(p0 * (1.0 - t) * (1.0 - t) + p1 * 2.0 * t * (1.0 - t) + p2 * t * t);
        }
    }
    fn curve_to(&mut self, x1: f32, y1: f32, x2: f32, y2: f32, x: f32, y: f32) {
        let p0 = self.last();
        let (p1, p2, p3) = (
            DVec2::new(x1 as f64, y1 as f64),
            DVec2::new(x2 as f64, y2 as f64),
            DVec2::new(x as f64, y as f64),
        );
        let n = ((p0.distance(p1) + p1.distance(p2) + p2.distance(p3)) / self.step).ceil().max(1.0) as usize;
        for i in 1..=n {
            let t = i as f64 / n as f64;
            let u = 1.0 - t;
            self.cur.push(p0 * u * u * u + p1 * 3.0 * u * u * t + p2 * 3.0 * u * t * t + p3 * t * t * t);
        }
    }
    fn close(&mut self) {
        self.close_ring();
    }
}

/// SVG path data of a glyph, its curves kept: font units scaled by `scale`,
/// moved by `dx` and turned to y down below `base` (the baseline's SVG y).
pub struct SvgPath {
    pub d: String,
    pub scale: f64,
    pub dx: f64,
    pub base: f64,
}

impl SvgPath {
    fn p(&self, x: f32, y: f32) -> String {
        format!("{:.3} {:.3}", self.dx + x as f64 * self.scale, self.base - y as f64 * self.scale)
    }
}

impl ttf_parser::OutlineBuilder for SvgPath {
    fn move_to(&mut self, x: f32, y: f32) {
        let s = format!("M{} ", self.p(x, y));
        self.d.push_str(&s);
    }
    fn line_to(&mut self, x: f32, y: f32) {
        let s = format!("L{} ", self.p(x, y));
        self.d.push_str(&s);
    }
    fn quad_to(&mut self, x1: f32, y1: f32, x: f32, y: f32) {
        let s = format!("Q{} {} ", self.p(x1, y1), self.p(x, y));
        self.d.push_str(&s);
    }
    fn curve_to(&mut self, x1: f32, y1: f32, x2: f32, y2: f32, x: f32, y: f32) {
        let s = format!("C{} {} {} ", self.p(x1, y1), self.p(x2, y2), self.p(x, y));
        self.d.push_str(&s);
    }
    fn close(&mut self) {
        self.d.push_str("Z ");
    }
}

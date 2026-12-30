//! Rohteil-Dialog: form (rectangular / round), sizing (from the workpiece
//! with allowances, or exact dimensions) → [`StockBox`].
//!
//! Exact dimensions are placed centred on the workpiece in XY; the stock top
//! lies `top` above the workpiece top. A stock that does not hold the
//! workpiece is refused (for round stock: every workpiece vertex inside the
//! circle; the rectangular check is the session's containment check).

use crate::cam::stock::StockBox;
use crate::geometry::bounding_box::Aabb;
use glam::{DVec3, dvec3};
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum StockForm {
    Rect,
    Round,
}

/// Axis of a round stock (2026-12-06). `Auto`: the rotary axis when the
/// part is clamped on it, else the axis of a round cross-section (two about
/// equal extents: the third), else Z.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum RoundAxis {
    #[default]
    Auto,
    X,
    Y,
    Z,
}

impl RoundAxis {
    pub fn label(self) -> &'static str {
        match self {
            Self::Auto => t!("stock_spec.auto"),
            Self::X => "X",
            Self::Y => "Y",
            Self::Z => "Z",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum StockSizing {
    /// Workpiece envelope plus allowances.
    FromPart,
    /// Workpiece envelope without allowance (round: the circle through the
    /// outermost workpiece point).
    PartOnly,
    /// Given dimensions.
    Exact,
}

/// Values of the dialog [mm]; kept between sessions.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct StockSpec {
    pub form: StockForm,
    pub sizing: StockSizing,
    /// Rectangular allowances per side of the workpiece envelope.
    pub x_neg: f64,
    pub x_pos: f64,
    pub y_neg: f64,
    pub y_pos: f64,
    /// Below the workpiece underside (0: flush) — rectangular and round.
    pub z_neg: f64,
    /// Above the workpiece top (from the workpiece + allowance). Exact
    /// dimensions do not use it: the stock lies flush underneath, its top
    /// allowance follows from the height.
    pub z_pos: f64,
    /// Round: allowance on the radius.
    pub radial: f64,
    /// Exact rectangular length X, width Y.
    pub len_x: f64,
    pub len_y: f64,
    /// Exact round diameter.
    pub diameter: f64,
    /// Exact height (round: length along its axis).
    pub height: f64,
    /// Round: wall of a tube; 0: solid.
    pub wall: f64,
    /// Round: axis of the cylinder.
    pub round_axis: RoundAxis,
    /// Several parts: a raw block for each, else one for all of them.
    pub per_part: bool,
    /// With them: a zero of its own for each block (G54, G55 …).
    pub own_zero: bool,
}

impl Default for StockSpec {
    fn default() -> Self {
        Self {
            form: StockForm::Rect,
            sizing: StockSizing::FromPart,
            x_neg: 2.0,
            x_pos: 2.0,
            y_neg: 2.0,
            y_pos: 2.0,
            // Underside flush with the workpiece by default (it lies on the
            // table); stock below is entered when there is some.
            z_neg: 0.0,
            z_pos: 2.0,
            radial: 2.0,
            len_x: 0.0,
            len_y: 0.0,
            diameter: 0.0,
            height: 0.0,
            wall: 0.0,
            round_axis: RoundAxis::Auto,
            per_part: false,
            own_zero: true,
        }
    }
}

/// Smallest radius around `c` (XY) holding every point.
fn radius_around(c: DVec3, pts: &[DVec3]) -> f64 {
    pts.iter()
        .map(|p| (p.x - c.x).hypot(p.y - c.y))
        .fold(0.0, f64::max)
}

/// Workpiece points for the round radius: mesh vertices, else the corners
/// of the envelope (conservative).
fn part_points(part: &Aabb, vertices: &[DVec3]) -> Vec<DVec3> {
    if vertices.is_empty() {
        vec![
            dvec3(part.min.x, part.min.y, 0.0),
            dvec3(part.max.x, part.min.y, 0.0),
            dvec3(part.min.x, part.max.y, 0.0),
            dvec3(part.max.x, part.max.y, 0.0),
        ]
    } else {
        vertices.to_vec()
    }
}

impl StockSpec {
    /// Seen from above, the room the raw block of a part with the outline
    /// `points` takes (a bar lying on its side: as a box round it).
    pub fn block_box(&self, points: &[glam::DVec2]) -> (glam::DVec2, glam::DVec2) {
        use glam::DVec2;
        let (lo, hi) = points.iter().fold((DVec2::INFINITY, DVec2::NEG_INFINITY), |(a, b), p| (a.min(*p), b.max(*p)));
        let c = (lo + hi) * 0.5;
        let about = |half: DVec2| (lo.min(c - half), hi.max(c + half));
        let upright = matches!(self.round_axis, RoundAxis::Auto | RoundAxis::Z);
        match (self.form, self.sizing) {
            (StockForm::Rect, StockSizing::FromPart) => (lo - DVec2::new(self.x_neg, self.y_neg), hi + DVec2::new(self.x_pos, self.y_pos)),
            (StockForm::Rect, StockSizing::PartOnly) => (lo, hi),
            (StockForm::Rect, StockSizing::Exact) => about(DVec2::new(self.len_x, self.len_y) * 0.5),
            (StockForm::Round, StockSizing::Exact) if upright => about(DVec2::splat(self.diameter * 0.5)),
            (StockForm::Round, sizing) if upright => {
                let r = points.iter().map(|p| p.distance(c)).fold(0.0, f64::max);
                about(DVec2::splat(r + if sizing == StockSizing::FromPart { self.radial } else { 0.0 }))
            }
            (StockForm::Round, _) => {
                let more = self.radial.max(self.z_neg).max(self.z_pos);
                (lo - DVec2::splat(more), hi + DVec2::splat(more))
            }
        }
    }

    /// Prefill the exact dimensions from the workpiece (envelope + the
    /// allowances, rounded up to whole mm), so switching to „exakt“ starts
    /// from a stock that fits.
    pub fn prefill_exact(&mut self, part: &Aabb, vertices: &[DVec3]) {
        let s = part.size();
        let c = (part.min + part.max) * 0.5;
        let up = |v: f64| (v - 1e-6).ceil().max(1.0);
        self.len_x = up(s.x + self.x_neg + self.x_pos);
        self.len_y = up(s.y + self.y_neg + self.y_pos);
        self.diameter = up(2.0 * (radius_around(c, &part_points(part, vertices)) + self.radial));
        self.height = up(s.z + self.z_pos + self.z_neg);
    }

    /// The values that give `stock` round `part` (world envelope, its mesh
    /// `vertices`), for a stock that is a box or a bar; `None`: no values of
    /// the dialog give such a shape.
    pub fn of_stock(stock: &StockBox, part: &Aabb, vertices: &[DVec3], clamped: Option<DVec3>) -> Option<Self> {
        use crate::cam::stock::StockShape;
        // (Free of the noise of subtracting: 2, not 2.0000000000000004.)
        let over = |v: f64| ((v * 1e6).round() / 1e6).max(0.0);
        let mut s = Self::default();
        match &stock.shape {
            StockShape::Aabb => {
                let (lo, hi, size) = (part.min - stock.aabb.min, stock.aabb.max - part.max, stock.aabb.size());
                (s.x_neg, s.y_neg, s.z_neg) = (over(lo.x), over(lo.y), over(lo.z));
                (s.x_pos, s.y_pos, s.z_pos) = (over(hi.x), over(hi.y), over(hi.z));
                (s.len_x, s.len_y, s.height) = (over(size.x), over(size.y), over(size.z));
                s.diameter = over(size.x.hypot(size.y).ceil());
            }
            StockShape::Cylinder { center, radius, half_len, axis, bore } => {
                let k = (0..3).find(|k| axis[*k].abs() > 1.0 - 1e-9)?;
                s.form = StockForm::Round;
                if s.resolved_axis(part, clamped) != k {
                    s.round_axis = [RoundAxis::X, RoundAxis::Y, RoundAxis::Z][k];
                }
                let corners = [part.min, part.max];
                let corners: Vec<DVec3> = (0..8).map(|i| dvec3(corners[i & 1].x, corners[i >> 1 & 1].y, corners[i >> 2].z)).collect();
                let pts = if vertices.is_empty() { &corners } else { vertices };
                let need = pts.iter().map(|p| { let mut d = *p - *center; d[k] = 0.0; d.length() }).fold(0.0, f64::max);
                s.radial = over(radius - need);
                s.z_neg = over(part.min[k] - (center[k] - half_len));
                s.z_pos = over(center[k] + half_len - part.max[k]);
                (s.diameter, s.height) = (over(2.0 * radius), over(2.0 * half_len));
                (s.len_x, s.len_y) = (s.diameter, s.diameter);
                s.wall = if *bore > 0.0 { over(radius - bore) } else { 0.0 };
            }
            _ => return None,
        }
        Some(s)
    }

    /// The stock for workpiece `part` (world envelope) with its mesh
    /// `vertices` (world; empty → envelope corners).
    #[cfg(test)]
    pub fn build(&self, part: &Aabb, vertices: &[DVec3]) -> Result<StockBox, String> {
        self.build_ex(part, vertices, None)
    }

    /// The round `stock` made of these values as a tube with their wall.
    /// `inner`: radius about its axis within which the part has no material;
    /// a wall that would not hold the part is refused.
    pub fn hollow(&self, stock: StockBox, inner: f64) -> Result<StockBox, String> {
        let crate::cam::stock::StockShape::Cylinder { radius, .. } = stock.shape else { return Ok(stock) };
        if self.wall == 0.0 {
            return Ok(stock);
        }
        if !(self.wall.is_finite() && self.wall > 0.0) {
            return Err(t!("stock_spec.must_be_non_negative", what = t!("stock_spec.dim.wall")));
        }
        let bore = radius - self.wall;
        if bore < 0.05 {
            return Err(t!("stock_spec.wall_too_thick", r = format!("{radius:.2}")));
        }
        if bore > inner + 0.01 {
            return Err(if inner < 0.05 {
                t!("stock_spec.wall_part_solid").to_string()
            } else {
                t!("stock_spec.wall_too_thin", need = format!("{:.2}", radius - inner))
            });
        }
        Ok(stock.with_bore(bore))
    }

    /// The round axis in effect: chosen, else `clamped` (the rotary axis the
    /// part is clamped on), else the longest side of `part` (Z on a tie).
    pub fn resolved_axis(&self, part: &Aabb, clamped: Option<DVec3>) -> usize {
        match self.round_axis {
            RoundAxis::X => 0,
            RoundAxis::Y => 1,
            RoundAxis::Z => 2,
            RoundAxis::Auto => match clamped {
                Some(a) => (0..3).max_by(|&i, &j| a[i].abs().total_cmp(&a[j].abs())).unwrap_or(2),
                // Two about equal extents = a round cross-section: the axis is
                // the third (bar along X → X, disc → Z); otherwise Z as before.
                None => {
                    let s = part.size();
                    let same = |a: f64, b: f64| (a - b).abs() <= 0.05 * a.max(b);
                    if same(s.y, s.z) && !same(s.x, s.y) {
                        0
                    } else if same(s.x, s.z) && !same(s.y, s.x) {
                        1
                    } else {
                        2
                    }
                }
            },
        }
    }

    /// [`Self::build`] with the rotary axis the part is clamped on (round
    /// stock along it on „automatisch“).
    pub fn build_ex(&self, part: &Aabb, vertices: &[DVec3], clamped: Option<DVec3>) -> Result<StockBox, String> {
        if self.form == StockForm::Round && self.resolved_axis(part, clamped) != 2 && self.sizing != StockSizing::PartOnly {
            return self.build_round_across(part, vertices, self.resolved_axis(part, clamped));
        }
        if self.sizing == StockSizing::PartOnly {
            let bare = StockSpec {
                sizing: StockSizing::FromPart,
                x_neg: 0.0,
                x_pos: 0.0,
                y_neg: 0.0,
                y_pos: 0.0,
                z_neg: 0.0,
                z_pos: 0.0,
                radial: 0.0,
                ..self.clone()
            };
            return bare.build_ex(part, vertices, clamped);
        }
        let pos = |v: f64, what: &str| {
            if v.is_finite() && v >= 0.0 {
                Ok(v)
            } else {
                Err(t!("stock_spec.must_be_non_negative", what = crate::i18n::tr(what)))
            }
        };
        let xn = pos(self.x_neg, "stock_spec.allowance.x_neg")?;
        let xp = pos(self.x_pos, "stock_spec.allowance.x_pos")?;
        let yn = pos(self.y_neg, "stock_spec.allowance.y_neg")?;
        let yp = pos(self.y_pos, "stock_spec.allowance.y_pos")?;
        let bottom = pos(self.z_neg, "stock_spec.allowance.z_neg")?;
        let top = pos(self.z_pos, "stock_spec.allowance.z_pos")?;
        let radial = pos(self.radial, "stock_spec.allowance.radial")?;
        let c = (part.min + part.max) * 0.5;
        let z_top = part.max.z + top;
        let (stock, z_bottom) = match (self.form, self.sizing) {
            (StockForm::Rect, StockSizing::FromPart | StockSizing::PartOnly) => {
                let aabb = Aabb {
                    min: part.min - dvec3(xn, yn, bottom),
                    max: part.max + dvec3(xp, yp, top),
                };
                let mut s = StockBox::from_aabb(aabb, 0.0);
                s.margin = xn.min(xp).min(yn).min(yp);
                (s, aabb.min.z)
            }
            (StockForm::Rect, StockSizing::Exact) => {
                // The stock the user has: its sizes; centred on the workpiece
                // in X/Y, underside flush with it (lying on the table) — the
                // allowance on top follows from the height.
                let (lx, ly, h) = (self.len_x, self.len_y, self.height);
                if !(lx > 0.0 && ly > 0.0 && h > 0.0) {
                    return Err(t!("stock_spec.box_sizes_positive").into());
                }
                let ps = part.size();
                for (what, have, need) in [(t!("stock_spec.dim.length_x"), lx, ps.x), (t!("stock_spec.dim.width_y"), ly, ps.y), (t!("stock_spec.dim.height"), h, ps.z)] {
                    if have + 1e-6 < need {
                        return Err(t!("stock_spec.smaller_than_part", what = what, have = format!("{have:.2}"), need = format!("{need:.2}")));
                    }
                }
                let aabb = Aabb {
                    min: dvec3(c.x - 0.5 * lx, c.y - 0.5 * ly, part.min.z),
                    max: dvec3(c.x + 0.5 * lx, c.y + 0.5 * ly, part.min.z + h),
                };
                (StockBox::from_aabb(aabb, 0.0), aabb.min.z)
            }
            (StockForm::Round, sizing) => {
                let pts = part_points(part, vertices);
                let need = radius_around(c, &pts);
                let (d, z_bottom) = match sizing {
                    StockSizing::FromPart | StockSizing::PartOnly => (2.0 * (need + radial), part.min.z - bottom),
                    StockSizing::Exact => {
                        if !(self.diameter > 0.0 && self.height > 0.0) {
                            return Err(t!("stock_spec.round_sizes_positive").into());
                        }
                        let ph = part.size().z;
                        if self.height + 1e-6 < ph {
                            return Err(t!(
                                "stock_spec.smaller_than_part",
                                what = t!("stock_spec.dim.height"),
                                have = format!("{:.2}", self.height),
                                need = format!("{ph:.2}")
                            ));
                        }
                        // Underside flush with the workpiece (see the rectangle).
                        (self.diameter, part.min.z)
                    }
                };
                if 0.5 * d + 1e-6 < need {
                    return Err(t!("stock_spec.part_sticks_out", d = format!("{:.2}", 2.0 * need)));
                }
                let z_top = if sizing == StockSizing::Exact { z_bottom + self.height } else { z_top };
                let mut s = StockBox::cylinder(dvec3(c.x, c.y, z_bottom), d, z_top - z_bottom);
                s.margin = radial;
                (s, z_bottom)
            }
        };
        if z_bottom > part.min.z + 1e-6 {
            return Err(t!("stock_spec.too_low", dz = format!("{:.2}", z_bottom - part.min.z)));
        }
        let mut stock = stock;
        stock.bottom_flush = (z_bottom - part.min.z).abs() < 1e-6;
        Ok(stock)
    }

    /// Round stock along X (`k` = 0) or Y (1): radius about the part's
    /// centre line along that axis (+ radial allowance), length along it
    /// with the −/+ allowances (`z_neg` / `z_pos`, labelled along the axis);
    /// exact: Ø and length, starting at the part's − end.
    fn build_round_across(&self, part: &Aabb, vertices: &[DVec3], k: usize) -> Result<StockBox, String> {
        let pos = |v: f64, what: &str| if v.is_finite() && v >= 0.0 { Ok(v) } else { Err(t!("stock_spec.must_be_non_negative", what = crate::i18n::tr(what))) };
        let neg = pos(self.z_neg, "stock_spec.allowance.neg")?;
        let plus = pos(self.z_pos, "stock_spec.allowance.pos")?;
        let radial = pos(self.radial, "stock_spec.allowance.radial")?;
        let mut axis = DVec3::ZERO;
        axis[k] = 1.0;
        let c = (part.min + part.max) * 0.5;
        let pts = if vertices.is_empty() {
            (0..8)
                .map(|i| dvec3(
                    if i & 1 == 0 { part.min.x } else { part.max.x },
                    if i & 2 == 0 { part.min.y } else { part.max.y },
                    if i & 4 == 0 { part.min.z } else { part.max.z },
                ))
                .collect()
        } else {
            vertices.to_vec()
        };
        let need = pts.iter().map(|p| { let d = *p - c; (d.length_squared() - d[k] * d[k]).max(0.0).sqrt() }).fold(0.0, f64::max);
        let (d, lo, hi) = match self.sizing {
            StockSizing::Exact => {
                if !(self.diameter > 0.0 && self.height > 0.0) {
                    return Err(t!("stock_spec.bar_sizes_positive").into());
                }
                let pl = part.max[k] - part.min[k];
                if self.height + 1e-6 < pl {
                    return Err(t!(
                        "stock_spec.smaller_than_part",
                        what = t!("stock_spec.dim.length"),
                        have = format!("{:.2}", self.height),
                        need = format!("{pl:.2}")
                    ));
                }
                (self.diameter, part.min[k], part.min[k] + self.height)
            }
            _ => (2.0 * (need + radial), part.min[k] - neg, part.max[k] + plus),
        };
        if 0.5 * d + 1e-6 < need {
            return Err(t!("stock_spec.part_sticks_out", d = format!("{:.2}", 2.0 * need)));
        }
        let mut centre = c;
        centre[k] = 0.5 * (lo + hi);
        let mut s = StockBox::cylinder_along(centre, axis, d, hi - lo);
        s.margin = radial;
        Ok(s)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cam::stock::StockShape;

    fn part() -> Aabb {
        Aabb {
            min: dvec3(0.0, 0.0, 0.0),
            max: dvec3(100.0, 80.0, 27.0),
        }
    }

    #[test]
    fn rect_from_part_uses_the_allowances() {
        let spec = StockSpec {
            x_neg: 3.0,
            x_pos: 5.0,
            y_neg: 1.0,
            y_pos: 4.0,
            z_neg: 0.0,
            z_pos: 1.5,
            ..StockSpec::default()
        };
        let s = spec.build(&part(), &[]).unwrap();
        assert_eq!(s.aabb.min, dvec3(-3.0, -1.0, 0.0));
        assert_eq!(s.aabb.max, dvec3(105.0, 84.0, 28.5));
        assert!(s.bottom_flush);
        assert!(matches!(s.shape, StockShape::Aabb));
    }

    #[test]
    fn part_only_is_the_envelope() {
        // Allowances set but ignored.
        let spec = StockSpec { sizing: StockSizing::PartOnly, x_pos: 10.0, ..StockSpec::default() };
        let s = spec.build(&part(), &[]).unwrap();
        assert_eq!(s.aabb.min, part().min);
        assert_eq!(s.aabb.max, part().max);
        assert!(s.bottom_flush);
        let round = StockSpec { form: StockForm::Round, ..spec };
        let verts = [dvec3(0.0, 40.0, 0.0), dvec3(100.0, 40.0, 0.0), dvec3(50.0, 0.0, 27.0)];
        let s = round.build(&part(), &verts).unwrap();
        let StockShape::Cylinder { radius, half_len, .. } = s.shape else { panic!() };
        assert!((radius - 50.0).abs() < 1e-9 && (half_len - 13.5).abs() < 1e-9);
    }

    #[test]
    fn rect_exact_is_centred_and_lies_flush() {
        let spec = StockSpec {
            sizing: StockSizing::Exact,
            len_x: 110.0,
            len_y: 90.0,
            height: 30.0,
            z_pos: 1.0,
            ..StockSpec::default()
        };
        let s = spec.build(&part(), &[]).unwrap();
        // Centred in X/Y, underside flush (the allowance on top follows:
        // 30 − 27 = 3; the entered 1 plays no part).
        assert_eq!(s.aabb.min, dvec3(-5.0, -5.0, 0.0));
        assert_eq!(s.aabb.max, dvec3(105.0, 85.0, 30.0));
        assert!(s.bottom_flush);
        // Smaller than the workpiece: refused, naming the size.
        let low = StockSpec { height: 20.0, ..spec.clone() };
        let e = low.build(&part(), &[]).unwrap_err();
        assert!(e.contains("Höhe 20.00 mm < 27.00 mm"), "{e}");
        let short = StockSpec { len_x: 90.0, ..spec };
        assert!(short.build(&part(), &[]).unwrap_err().contains("Länge X 90.00 mm < 100.00 mm"));
    }

    #[test]
    fn round_from_part_holds_every_vertex() {
        // A Ø60 disc: vertices on its circle, the envelope corners outside.
        let verts: Vec<DVec3> = (0..36)
            .map(|k| {
                let a = k as f64 * 10f64.to_radians();
                dvec3(50.0 + 30.0 * a.cos(), 40.0 + 30.0 * a.sin(), 0.0)
            })
            .collect();
        let disc = Aabb { min: dvec3(20.0, 10.0, 0.0), max: dvec3(80.0, 70.0, 15.0) };
        let spec = StockSpec { form: StockForm::Round, radial: 2.0, z_pos: 1.0, z_neg: 1.0, ..StockSpec::default() };
        let s = spec.build(&disc, &verts).unwrap();
        let StockShape::Cylinder { center, radius, half_len, .. } = s.shape else { panic!() };
        assert!((radius - 32.0).abs() < 1e-9);
        assert!((center.z - 7.5).abs() < 1e-9 && (half_len - 8.5).abs() < 1e-9);
        assert!(s.contains_world(dvec3(50.0 + 31.9, 40.0, 5.0)));
        assert!(!s.contains_world(dvec3(50.0 + 31.0, 40.0 + 31.0, 5.0)), "corner is air");
        // Exact Ø too small → refused with the needed Ø.
        let small = StockSpec { sizing: StockSizing::Exact, diameter: 55.0, height: 20.0, ..spec };
        assert!(small.build(&disc, &verts).unwrap_err().contains("Ø ≥ 60.00"));
        // Without vertices the envelope corners count (conservative).
        let s = spec.build(&disc, &[]).unwrap();
        let StockShape::Cylinder { radius, .. } = s.shape else { panic!() };
        assert!((radius - (30.0 * 2f64.sqrt() + 2.0)).abs() < 1e-9);
    }

    #[test]
    fn cylinder_ray_interval_is_exact() {
        let s = StockBox::cylinder(dvec3(0.0, 0.0, 0.0), 20.0, 10.0);
        // Down through the axis: z 10 … 0.
        let (a, b) = s.ray_solid_interval(dvec3(0.0, 0.0, 20.0), -DVec3::Z).unwrap();
        assert!((a - 10.0).abs() < 1e-9 && (b - 20.0).abs() < 1e-9);
        // Outside the circle, inside the envelope corner: no material.
        assert!(s.ray_solid_interval(dvec3(9.0, 9.0, 20.0), -DVec3::Z).is_none());
        // Sideways along X at mid height: x −10 … 10.
        let (a, b) = s.ray_solid_interval(dvec3(-30.0, 0.0, 5.0), DVec3::X).unwrap();
        assert!((a - 20.0).abs() < 1e-9 && (b - 40.0).abs() < 1e-9);
    }

    /// 2026-12-06: round stock along X / Y — automatic takes the clamped
    /// rotary axis, else the longest side; radius about the part's centre
    /// line along the axis, length with the −/+ allowances; inside the
    /// cylinder is material, the box corners are air; older files (no axis)
    /// read as Z.
    #[test]
    fn round_stock_along_x_and_y() {
        // A bar 100 long in X, Ø40 (its box; vertices on the circle).
        let verts: Vec<DVec3> = (0..64)
            .flat_map(|k| {
                let a = std::f64::consts::TAU * k as f64 / 64.0;
                [dvec3(0.0, 20.0 * a.cos(), 20.0 + 20.0 * a.sin()), dvec3(100.0, 20.0 * a.cos(), 20.0 + 20.0 * a.sin())]
            })
            .collect();
        let bar = Aabb { min: dvec3(0.0, -20.0, 0.0), max: dvec3(100.0, 20.0, 40.0) };
        let spec = StockSpec { form: StockForm::Round, radial: 2.0, z_neg: 3.0, z_pos: 5.0, ..StockSpec::default() };
        assert_eq!(spec.resolved_axis(&bar, None), 0, "round cross-section in Y/Z");
        let disc = Aabb { min: DVec3::ZERO, max: dvec3(60.0, 60.0, 15.0) };
        assert_eq!(spec.resolved_axis(&disc, None), 2, "a disc stands on Z");
        assert_eq!(spec.resolved_axis(&bar, Some(DVec3::Y)), 1, "clamped axis wins");
        let s = spec.build_ex(&bar, &verts, None).unwrap();
        let StockShape::Cylinder { center, radius, half_len, axis, .. } = s.shape else { panic!("{:?}", s.shape) };
        assert_eq!(axis, DVec3::X);
        assert!((radius - 22.0).abs() < 1e-6 && (half_len - 54.0).abs() < 1e-9);
        assert!((center - dvec3(51.0, 0.0, 20.0)).length() < 1e-9);
        assert!(s.contains_world(dvec3(10.0, 0.0, 41.9)) && !s.contains_world(dvec3(10.0, 21.0, 41.0)), "corner is air");
        assert!((s.aabb.min - dvec3(-3.0, -22.0, -2.0)).length() < 1e-6 && (s.aabb.max - dvec3(105.0, 22.0, 42.0)).length() < 1e-6);
        // Along Y chosen.
        let sy = StockSpec { round_axis: RoundAxis::Y, ..spec.clone() }.build_ex(&bar, &verts, None).unwrap();
        let StockShape::Cylinder { axis, .. } = sy.shape else { panic!() };
        assert_eq!(axis, DVec3::Y);
        // Old file: no axis → Z.
        let mut v = serde_json::to_value(&StockShape::Cylinder { center: DVec3::ZERO, radius: 1.0, half_len: 1.0, axis: DVec3::Z, bore: 0.0 }).unwrap();
        v.as_object_mut().unwrap().values_mut().for_each(|x| {
            x.as_object_mut().map(|o| o.remove("axis"));
        });
        let old: StockShape = serde_json::from_value(v).unwrap();
        assert!(matches!(old, StockShape::Cylinder { axis, .. } if axis == DVec3::Z));
    }

    /// A tube as stock: no material in its bore, its outside for all that
    /// asks how far it reaches; its values come back from its shape, and a
    /// file without a bore is a solid bar.
    #[test]
    fn a_wall_makes_a_tube() {
        let bar = Aabb { min: dvec3(0.0, -25.0, -25.0), max: dvec3(100.0, 25.0, 25.0) };
        let verts = [dvec3(0.0, 25.0, 0.0), dvec3(100.0, 0.0, 25.0), dvec3(50.0, 0.0, -25.0)];
        let spec = StockSpec { form: StockForm::Round, radial: 1.0, z_neg: 2.0, z_pos: 3.0, wall: 4.0, ..StockSpec::default() };
        let solid = spec.build_ex(&bar, &verts, None).unwrap();
        let tube = spec.hollow(solid.clone(), 23.0).unwrap();
        assert_eq!((tube.aabb.min, tube.aabb.max, tube.bore()), (solid.aabb.min, solid.aabb.max, 22.0));
        for (r, inside) in [(0.0, false), (21.9, false), (22.1, true), (25.9, true), (26.1, false)] {
            let p = dvec3(50.0, r, 0.0);
            assert_eq!(tube.contains_world(p), inside, "{r}");
            assert_eq!(tube.encloses(p), r < 26.0, "{r}");
        }
        assert!((tube.volume() - std::f64::consts::PI * (26.0 * 26.0 - 22.0 * 22.0) * 105.0).abs() < 1e-6);
        // Down through it: two walls; beside the bore one; along it none.
        let down = |y: f64| tube.ray_material(dvec3(50.0, y, 40.0), -DVec3::Z);
        let two = down(0.0);
        assert!(two.len() == 2 && (two[0].0 - 14.0).abs() < 1e-9 && (two[0].1 - 18.0).abs() < 1e-9 && (two[1].0 - 62.0).abs() < 1e-9 && (two[1].1 - 66.0).abs() < 1e-9, "{two:?}");
        assert_eq!(down(24.0).len(), 1);
        assert!(tube.ray_material(dvec3(-50.0, 0.0, 0.0), DVec3::X).is_empty());
        assert_eq!(tube.ray_solid_interval(dvec3(50.0, 0.0, 40.0), -DVec3::Z), solid.ray_solid_interval(dvec3(50.0, 0.0, 40.0), -DVec3::Z));
        // The rest material is hollow, too: cells and rays.
        let rest = crate::cam::rest_volume3d::RestVolume3D::from_stock(&tube, 1.0);
        assert!(!rest.contains_world(dvec3(50.0, 0.0, 0.0)) && rest.contains_world(dvec3(50.0, 24.0, 0.0)));
        let v = rest.dexel_volume_mm3();
        assert!((v / tube.volume() - 1.0).abs() < 0.03, "{v} · {}", tube.volume());

        let back = StockSpec::of_stock(&tube, &bar, &verts, None).unwrap();
        assert!((back.wall - 4.0).abs() < 1e-6 && (back.radial - 1.0).abs() < 1e-6, "{back:?}");
        assert_eq!(StockSpec::of_stock(&solid, &bar, &verts, None).unwrap().wall, 0.0);

        // Refused: thinner than the part, for a solid part, thicker than the radius.
        for (wall, inner) in [(2.5, 23.0), (4.0, 0.0), (26.0, 23.0), (-1.0, 23.0), (f64::NAN, 23.0)] {
            assert!(StockSpec { wall, ..spec.clone() }.hollow(solid.clone(), inner).is_err(), "{wall} {inner}");
        }
        let mut old = serde_json::to_value(&tube.shape).unwrap();
        old["cylinder"].as_object_mut().unwrap().remove("bore");
        assert!(matches!(serde_json::from_value(old).unwrap(), StockShape::Cylinder { bore, .. } if bore == 0.0));
    }

    /// How near a part comes to the axis: a facet of a bore counts at its
    /// corners, a web or an end face across the bore does not get past.
    #[test]
    fn what_stands_in_the_bore_is_seen() {
        let at = |deg: f64, r: f64, x: f64| dvec3(x, r * deg.to_radians().cos(), r * deg.to_radians().sin());
        let near = |t| crate::cam::stock::inner_reach(DVec3::ZERO, DVec3::X, t);
        assert!((near([at(0.0, 20.0, 0.0), at(10.0, 20.0, 0.0), at(0.0, 20.0, 30.0)]) - 20.0).abs() < 1e-9);
        // A flat web 12 mm beside the middle.
        let a = 12f64.hypot(16.0);
        let deg = (16.0f64 / 12.0).atan().to_degrees();
        assert!((near([at(-deg, a, 0.0), at(deg, a, 0.0), at(deg, a, 5.0)]) - 12.0).abs() < 1e-9);
        // An end face over the middle.
        assert_eq!(near([at(0.0, 20.0, 0.0), at(120.0, 20.0, 0.0), at(240.0, 20.0, 0.0)]), 0.0);
        assert_eq!(near([DVec3::NAN; 3]), 0.0);
    }
}

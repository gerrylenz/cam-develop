//! Simple parts without a CAD file: plates of a plain outline (rectangle,
//! frame, triangle, polygon), and from a circle a disc, a shaft or a tube.
//! The body is written as STEP and comes in by the usual import, so that
//! planning, saving and arranging treat it as any other part. OCCT runs in a
//! child process (`--shape-write`), see [`crate::cad::nest_io`].

use glam::{DVec2, DVec3};
use serde::{Deserialize, Serialize};
use std::path::{Path, PathBuf};

/// Smallest and largest size that can be entered [mm].
pub const MIN_MM: f64 = 0.1;
pub const MAX_MM: f64 = 5000.0;
/// Corners of a polygon.
pub const CORNERS: std::ops::RangeInclusive<u32> = 5..=24;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum ShapeKind {
    Rect,
    Frame,
    Triangle,
    Polygon,
    Disc,
    Shaft,
    Tube,
}

impl ShapeKind {
    pub const ALL: [ShapeKind; 7] = [Self::Rect, Self::Frame, Self::Triangle, Self::Polygon, Self::Disc, Self::Shaft, Self::Tube];

    /// Its command; the texts of the command name it too.
    pub fn command(self) -> &'static str {
        match self {
            Self::Rect => "shape.rect",
            Self::Frame => "shape.frame",
            Self::Triangle => "shape.triangle",
            Self::Polygon => "shape.polygon",
            Self::Disc => "shape.disc",
            Self::Shaft => "shape.shaft",
            Self::Tube => "shape.tube",
        }
    }

    pub fn label(self) -> &'static str {
        crate::i18n::tr(&format!("cmd.{}.short", self.command()))
    }

    fn round(self) -> bool {
        matches!(self, Self::Disc | Self::Shaft | Self::Tube)
    }

    /// A bar: it has a length along an axis that can be chosen.
    pub fn bar(self) -> bool {
        matches!(self, Self::Shaft | Self::Tube)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum TriangleKind {
    /// All sides as long as the base.
    Equal,
    /// The tip over the middle of the base.
    Isosceles,
    /// The right angle at the left end of the base.
    Right,
}

/// The way a bar lies.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum BarAxis {
    X,
    Y,
    Z,
}

/// Sizes of the window [mm].
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ShapeSpec {
    pub kind: ShapeKind,
    /// Rectangle, frame: length X and width Y; triangle: base and height.
    pub len_x: f64,
    pub len_y: f64,
    /// Thickness of a plate (Z).
    pub height: f64,
    pub frame_wall: f64,
    pub triangle: TriangleKind,
    pub corners: u32,
    /// Polygon: circle inside it (across flats).
    pub flats: f64,
    /// Disc, shaft, tube: the same circle.
    pub diameter: f64,
    pub tube_wall: f64,
    /// Shaft, tube.
    pub length: f64,
    pub axis: BarAxis,
}

impl Default for ShapeSpec {
    fn default() -> Self {
        Self {
            kind: ShapeKind::Rect,
            len_x: 100.0,
            len_y: 60.0,
            height: 20.0,
            frame_wall: 10.0,
            triangle: TriangleKind::Equal,
            corners: 6,
            flats: 50.0,
            diameter: 50.0,
            tube_wall: 5.0,
            length: 150.0,
            axis: BarAxis::X,
        }
    }
}

/// Points of a circle drawn as a polygon.
const ROUND_POINTS: usize = 64;

impl ShapeSpec {
    /// Its raw block, without allowance: round for a circle, a shaft and a
    /// tube, along their axis, else rectangular.
    pub fn stock(&self) -> crate::cam::stock_spec::StockSpec {
        use crate::cam::stock_spec::{RoundAxis, StockForm, StockSizing, StockSpec};
        // „Automatisch“ finds the axis of a bar, and turns it with the bar when
        // that is clamped on the rotary axis; not of one as long as it is thick.
        let cube = (self.length - self.diameter).abs() <= 0.06 * self.length.max(self.diameter);
        let round_axis = match self.axis {
            _ if !self.kind.bar() => RoundAxis::Z,
            BarAxis::X if cube => RoundAxis::X,
            BarAxis::Y if cube => RoundAxis::Y,
            _ => RoundAxis::Auto,
        };
        StockSpec {
            form: if self.kind.round() { StockForm::Round } else { StockForm::Rect },
            sizing: StockSizing::PartOnly,
            round_axis,
            // A tube is made of a tube.
            wall: if self.kind == ShapeKind::Tube { self.tube_wall } else { 0.0 },
            ..StockSpec::default()
        }
    }

    /// Why no body can be made of these sizes.
    pub fn check(&self) -> Result<(), String> {
        use ShapeKind as K;
        let k = self.kind;
        let mut sizes = Vec::new();
        match k {
            K::Rect | K::Frame => sizes.extend([(t!("shapes.length_x"), self.len_x), (t!("shapes.width_y"), self.len_y)]),
            K::Triangle => {
                sizes.push((t!("shapes.base"), self.len_x));
                if self.triangle != TriangleKind::Equal {
                    sizes.push((t!("shapes.triangle_height"), self.len_y));
                }
            }
            K::Polygon => sizes.push((t!("shapes.flats"), self.flats)),
            K::Disc | K::Shaft | K::Tube => sizes.push((t!("shapes.diameter"), self.diameter)),
        }
        match k {
            K::Frame => sizes.push((t!("shapes.wall"), self.frame_wall)),
            K::Tube => sizes.push((t!("shapes.wall"), self.tube_wall)),
            _ => {}
        }
        sizes.push(if k.bar() { (t!("shapes.length"), self.length) } else { (t!("shapes.height"), self.height) });
        for (what, v) in sizes {
            if !(MIN_MM..=MAX_MM).contains(&v) {
                return Err(t!("shapes.out_of_range", what = what, min = format!("{MIN_MM} mm"), max = format!("{MAX_MM} mm")).into());
            }
        }
        if k == K::Polygon && !CORNERS.contains(&self.corners) {
            return Err(t!("shapes.corners_range", min = CORNERS.start(), max = CORNERS.end()).into());
        }
        let (wall, across) = match k {
            K::Frame => (self.frame_wall, self.len_x.min(self.len_y)),
            K::Tube => (self.tube_wall, self.diameter),
            _ => return Ok(()),
        };
        // An opening of a hair's breadth is a slip of the keyboard.
        if across - 2.0 * wall < MIN_MM {
            return Err(t!("shapes.wall_too_thick", wall = format!("{wall:.2} mm"), max = format!("{:.2} mm", (across - MIN_MM) * 0.5)).into());
        }
        Ok(())
    }

    /// Length along the axis the outline is drawn out.
    pub fn depth(&self) -> f64 {
        if self.kind.bar() { self.length } else { self.height }
    }

    /// Outline (convex, counter-clockwise, middle of its box at zero; a
    /// circle as polygon) and the opening in it, with as many points.
    pub fn outline(&self) -> (Vec<DVec2>, Option<Vec<DVec2>>) {
        use ShapeKind as K;
        let rect = |x: f64, y: f64| [(-0.5, -0.5), (0.5, -0.5), (0.5, 0.5), (-0.5, 0.5)].map(|(a, b)| DVec2::new(a * x, b * y)).to_vec();
        let ring = |n: usize, r: f64, from: f64| (0..n).map(|i| DVec2::from_angle(from + std::f64::consts::TAU * i as f64 / n as f64) * r).collect::<Vec<_>>();
        match self.kind {
            K::Rect => (rect(self.len_x, self.len_y), None),
            K::Frame => (rect(self.len_x, self.len_y), Some(rect(self.len_x - 2.0 * self.frame_wall, self.len_y - 2.0 * self.frame_wall))),
            K::Triangle => {
                let (b, h) = (self.len_x, self.triangle_height());
                let tip = if self.triangle == TriangleKind::Right { -0.5 * b } else { 0.0 };
                (vec![DVec2::new(-0.5 * b, -0.5 * h), DVec2::new(0.5 * b, -0.5 * h), DVec2::new(tip, 0.5 * h)], None)
            }
            K::Polygon => {
                let step = std::f64::consts::PI / self.corners as f64;
                // A flat side at the bottom.
                let p = ring(self.corners as usize, 0.5 * self.flats / step.cos(), step - std::f64::consts::FRAC_PI_2);
                let (lo, hi) = p.iter().fold((DVec2::INFINITY, DVec2::NEG_INFINITY), |(a, b), q| (a.min(*q), b.max(*q)));
                (p.into_iter().map(|q| q - (lo + hi) * 0.5).collect(), None)
            }
            K::Disc | K::Shaft => (ring(ROUND_POINTS, 0.5 * self.diameter, 0.0), None),
            K::Tube => (ring(ROUND_POINTS, 0.5 * self.diameter, 0.0), Some(ring(ROUND_POINTS, 0.5 * self.diameter - self.tube_wall, 0.0))),
        }
    }

    pub fn triangle_height(&self) -> f64 {
        if self.triangle == TriangleKind::Equal { self.len_x * 0.75_f64.sqrt() } else { self.len_y }
    }

    /// Where a point of the outline, `w` along the axis, lies: the body
    /// stands or lies on Z 0, its middle over X 0, Y 0.
    pub fn place(&self, p: DVec2, w: f64) -> DVec3 {
        let (mid, up) = (w - 0.5 * self.depth(), 0.5 * self.diameter);
        match self.axis {
            BarAxis::X if self.kind.bar() => DVec3::new(mid, p.x, p.y + up),
            BarAxis::Y if self.kind.bar() => DVec3::new(p.y, mid, p.x + up),
            _ => DVec3::new(p.x, p.y, w),
        }
    }

    /// `rohr_d50x5x150`: every size that makes the body.
    pub fn file_stem(&self) -> String {
        use ShapeKind as K;
        let n = |v: f64| {
            let s = format!("{v:.3}");
            s.trim_end_matches('0').trim_end_matches('.').replace('.', "_")
        };
        let sizes = match self.kind {
            K::Rect => format!("{}x{}x{}", n(self.len_x), n(self.len_y), n(self.height)),
            K::Frame => format!("{}x{}x{}_w{}", n(self.len_x), n(self.len_y), n(self.height), n(self.frame_wall)),
            K::Triangle => format!("{}x{}x{}", n(self.len_x), n(self.triangle_height()), n(self.height)),
            K::Polygon => format!("{}_sw{}x{}", self.corners, n(self.flats), n(self.height)),
            K::Disc | K::Shaft => format!("d{}x{}", n(self.diameter), n(self.depth())),
            K::Tube => format!("d{}x{}x{}", n(self.diameter), n(self.tube_wall), n(self.length)),
        };
        let name: String = self.kind.label().to_lowercase().chars().map(|c| if c.is_ascii_alphanumeric() { c } else { '_' }).collect();
        format!("{name}_{sizes}")
    }

    /// The body. Runs only in the child process (and in tests).
    fn body(&self) -> opencascade::primitives::Shape {
        use opencascade::primitives::{Face, Shape, Wire};
        let along = self.place(DVec2::ZERO, 1.0) - self.place(DVec2::ZERO, 0.0);
        let depth = self.depth();
        let (outer, inner) = self.outline();
        let solid = |points: &[DVec2], radius: f64, from: f64, len: f64| -> Shape {
            if self.kind.round() {
                return Shape::cylinder(self.place(DVec2::ZERO, from), radius, along, len);
            }
            let edges: Vec<_> = (0..points.len())
                .map(|i| opencascade::primitives::Edge::segment(self.place(points[i], from), self.place(points[(i + 1) % points.len()], from)))
                .collect();
            Face::from_wire(&Wire::from_edges(&edges)).extrude(along * len).into()
        };
        let full = solid(&outer, 0.5 * self.diameter, 0.0, depth);
        match inner {
            // The cutter reaches past both ends.
            Some(i) => full.subtract(&solid(&i, 0.5 * self.diameter - self.tube_wall, -1.0, depth + 2.0)).into(),
            None => full,
        }
    }
}

fn write_step(spec: &ShapeSpec, out: &Path) -> Result<(), String> {
    spec.check()?;
    crate::cad::step_io::write_step(&spec.body(), out)?;
    // OCCT names the product after itself, with a number that counts on.
    let bytes = std::fs::read(out).map_err(|e| e.to_string())?;
    let text: String = bytes.iter().map(|b| *b as char).collect();
    let mut named = String::with_capacity(text.len());
    let mut rest = text.as_str();
    while let Some(i) = rest.find("'Open CASCADE STEP translator") {
        let end = rest[i + 1..].find('\'').map_or(rest.len(), |e| i + 1 + e);
        named.push_str(&rest[..=i]);
        named.push_str(&spec.file_stem());
        rest = &rest[end..];
    }
    named.push_str(rest);
    std::fs::write(out, named.chars().map(|c| c as u8).collect::<Vec<_>>()).map_err(|e| e.to_string())
}

/// Child-process side of [`make`].
pub(super) fn worker(job: &Path, out: &Path) -> Result<(), String> {
    let job = std::fs::read(job).map_err(|e| e.to_string())?;
    write_step(&serde_json::from_slice(&job).map_err(|e| e.to_string())?, out)
}

/// Folder of the parts made here. Not the cache: a saved project needs its
/// STEP file again.
pub fn folder() -> Result<PathBuf, String> {
    crate::cam::tool_library::data_dir().map(|d| d.join("shapes")).ok_or_else(|| t!("shapes.no_folder").into())
}

/// What a STEP file holds, without its head (that names the time).
fn data_of(file: &Path) -> Option<Vec<u8>> {
    let all = std::fs::read(file).ok()?;
    let at = all.windows(5).position(|w| w == b"DATA;")?;
    Some(all[at..].to_vec())
}

/// GUI side: the part as STEP file in `dir`. The same part again is the same
/// file; another file of that name is never written over.
pub fn make(spec: &ShapeSpec, dir: &Path) -> Result<PathBuf, String> {
    spec.check()?;
    std::fs::create_dir_all(dir).map_err(|e| format!("{}: {e}", dir.display()))?;
    let tmp = tempfile::tempdir_in(dir).map_err(|e| format!("{}: {e}", dir.display()))?;
    let made = tmp.path().join("shape.step");
    // No second program to call in the tests.
    if cfg!(test) {
        write_step(spec, &made)?;
    } else {
        let job = tmp.path().join("job.json");
        std::fs::write(&job, serde_json::to_vec(spec).map_err(|e| e.to_string())?).map_err(|e| e.to_string())?;
        super::nest_io::run_child(&["--shape-write".as_ref(), job.as_os_str(), made.as_os_str()], &made)?;
    }
    let data = data_of(&made).ok_or_else(|| t!("shapes.not_written").to_string())?;
    let stem = spec.file_stem();
    for k in 1.. {
        let out = dir.join(if k == 1 { format!("{stem}.step") } else { format!("{stem}_{k}.step") });
        if !out.exists() {
            std::fs::rename(&made, &out).map_err(|e| format!("{}: {e}", out.display()))?;
            return Ok(out);
        }
        if data_of(&out).as_ref() == Some(&data) {
            return Ok(out);
        }
    }
    unreachable!()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn import(spec: &ShapeSpec, dir: &Path) -> crate::cad::geometry::CadDocument {
        let step = make(spec, dir).unwrap();
        crate::cad::step_importer::StepImporter::new(crate::cad::kernel::OcctKernel::new()).import(&step, 0.1).unwrap().0
    }

    #[test]
    fn every_shape_comes_in_as_one_body_of_its_size_on_the_table() {
        let dir = tempfile::tempdir().unwrap();
        let s = |kind| ShapeSpec { kind, ..Default::default() };
        let hex = 50.0 / (std::f64::consts::PI / 6.0).cos();
        // Kind, size, number of faces.
        for (spec, size, faces) in [
            (s(ShapeKind::Rect), [100.0, 60.0, 20.0], 6),
            (s(ShapeKind::Frame), [100.0, 60.0, 20.0], 10),
            (s(ShapeKind::Triangle), [100.0, 86.603, 20.0], 5),
            (ShapeSpec { triangle: TriangleKind::Right, ..s(ShapeKind::Triangle) }, [100.0, 60.0, 20.0], 5),
            (s(ShapeKind::Polygon), [hex, 50.0, 20.0], 8),
            (s(ShapeKind::Disc), [50.0, 50.0, 20.0], 3),
            (s(ShapeKind::Shaft), [150.0, 50.0, 50.0], 3),
            (ShapeSpec { axis: BarAxis::Y, ..s(ShapeKind::Shaft) }, [50.0, 150.0, 50.0], 3),
            (s(ShapeKind::Tube), [150.0, 50.0, 50.0], 4),
            (ShapeSpec { axis: BarAxis::Z, ..s(ShapeKind::Tube) }, [50.0, 50.0, 150.0], 4),
        ] {
            let doc = import(&spec, dir.path());
            assert_eq!((doc.bodies.len(), doc.face_count()), (1, faces), "{spec:?}");
            let bb = doc.bodies[0].bounding_box.unwrap();
            assert!((bb.size() - DVec3::from(size)).abs().max_element() < 0.05, "{spec:?}: {bb:?}");
            let foot = DVec3::new(bb.center().x, bb.center().y, bb.min.z);
            assert!(foot.abs().max_element() < 0.05, "{spec:?}: {bb:?}");
        }
    }

    #[test]
    fn sizes_that_make_no_body_are_refused() {
        let s = |kind| ShapeSpec { kind, ..Default::default() };
        for bad in [
            ShapeSpec { len_x: 0.0, ..s(ShapeKind::Rect) },
            ShapeSpec { height: f64::NAN, ..s(ShapeKind::Disc) },
            ShapeSpec { frame_wall: 30.0, ..s(ShapeKind::Frame) },
            ShapeSpec { tube_wall: 25.0, ..s(ShapeKind::Tube) },
            ShapeSpec { corners: 2, ..s(ShapeKind::Polygon) },
        ] {
            assert!(bad.check().is_err(), "{bad:?}");
        }
        // Sizes of another shape do not count.
        assert!(ShapeSpec { len_x: 0.0, height: 0.0, ..s(ShapeKind::Tube) }.check().is_ok());
    }

    #[test]
    fn the_same_part_is_the_same_file_and_others_are_never_written_over() {
        let dir = tempfile::tempdir().unwrap();
        let spec = ShapeSpec::default();
        let a = make(&spec, dir.path()).unwrap();
        assert_eq!(make(&spec, dir.path()).unwrap(), a);
        let text = std::fs::read_to_string(&a).unwrap();
        assert!(text.contains(&format!("PRODUCT('{}'", spec.file_stem())), "{text}");
        std::fs::write(&a, "changed by the user").unwrap();
        let b = make(&spec, dir.path()).unwrap();
        assert_ne!(a, b);
        assert_eq!(std::fs::read_to_string(&a).unwrap(), "changed by the user");
        // Nothing half-made is left behind.
        assert_eq!(std::fs::read_dir(dir.path()).unwrap().count(), 2);
    }
}

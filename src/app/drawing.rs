//! A drawing (DXF, SVG) laid on the part: engraved, milled as pockets, cut
//! through, or cut out of the plate. The window is
//! [`crate::ui::template_window`], the geometry [`crate::cad::drawing`].

use crate::app::state::{AppState, StockOrigin};
use crate::cad::drawing::{CutJob, Outline, Work};
use crate::cam::engrave_template::{Mantle, Placement, Template};
use crate::geometry::bounding_box::Aabb;
use glam::{DMat4, DVec2};
use std::path::{Path, PathBuf};

/// What becomes of the drawing.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DrawingUse {
    /// An engraving feature on the part's top; the model stays as it is.
    Engrave,
    /// Pockets of a depth in the part.
    Pocket,
    /// Openings through the part.
    Through,
    /// The outlines are the parts, the loaded part is their plate.
    CutOut,
}

impl DrawingUse {
    pub const ALL: [DrawingUse; 4] = [Self::Engrave, Self::Pocket, Self::Through, Self::CutOut];

    pub fn label(self) -> &'static str {
        match self {
            Self::Engrave => t!("drawing.use.engrave"),
            Self::Pocket => t!("drawing.use.pocket"),
            Self::Through => t!("drawing.use.through"),
            Self::CutOut => t!("drawing.use.cut_out"),
        }
    }

    pub fn note(self) -> &'static str {
        match self {
            Self::Engrave => t!("drawing.note.engrave"),
            Self::Pocket => t!("drawing.note.pocket"),
            Self::Through => t!("drawing.note.through"),
            Self::CutOut => t!("drawing.note.cut_out"),
        }
    }

    /// Cuts to a depth that is asked for.
    pub fn has_depth(self) -> bool {
        matches!(self, Self::Engrave | Self::Pocket)
    }
}

/// The window: the drawing, what becomes of it and where it lies.
#[derive(Debug, Clone)]
pub struct DrawingDialog {
    /// File name (for names of features and parts).
    pub name: String,
    pub template: Template,
    pub what: DrawingUse,
    /// Engrave: along the lines drawn (else the areas between them).
    pub follow_lines: bool,
    pub place: Placement,
    /// Depth [mm] (V-Carving: the deepest it goes).
    pub depth: f64,
    /// The part, and its edges seen from above.
    pub part: Aabb,
    pub lines: Vec<Vec<DVec2>>,
    /// The mantles of a round part, the thickest first.
    pub mantles: Vec<Mantle>,
    /// Engrave: wound round the mantle (else flat, from above).
    pub wind: bool,
    pub error: Option<String>,
}

impl DrawingDialog {
    /// The mantle the drawing is wound round: the one its middle lies on.
    pub fn mantle(&self) -> Option<&Mantle> {
        if self.what != DrawingUse::Engrave || !self.wind {
            return None;
        }
        let on = |m: &&Mantle| {
            let (lo, hi) = m.area();
            let at = (self.place.center - lo).dot(m.dir.truncate());
            at >= 0.0 && at <= (hi - lo).dot(m.dir.truncate())
        };
        self.mantles.iter().find(on).or(self.mantles.first())
    }

    /// What the drawing is laid on, seen from above: the part, or its
    /// mantle unrolled.
    pub fn area(&self) -> (DVec2, DVec2) {
        self.mantle().map_or_else(|| (self.part.min.truncate(), self.part.max.truncate()), |m| m.area())
    }
}

impl AppState {
    /// The window for the drawing at `path`: at its own size in the middle
    /// of the part, smaller where it would not fit.
    pub fn open_drawing(&mut self, path: &Path, what: DrawingUse) -> Result<(), String> {
        let template = crate::cam::engrave_template::read(path)?;
        let part = crate::app::commands::stock_aabb_from_model(self).ok_or(t!("drawing.no_part"))?;
        let mantles = self.drawing_mantles();
        let (size, mut room) = (template.size(), part.size().truncate());
        if let Some(m) = mantles.first().filter(|_| what == DrawingUse::Engrave) {
            let (lo, hi) = m.area();
            room = hi - lo;
        }
        let fits = 0.8 * room.x.min(room.y * size.x / size.y.max(1e-9));
        // A drawing of the plate's own size to cut out stays as it is.
        let keep = size.x <= fits || (what == DrawingUse::CutOut && size.x <= room.x + 1e-6 && size.y <= room.y + 1e-6);
        let width = if keep { size.x } else { (fits * 10.0).floor().max(1.0) / 10.0 };
        let c = match mantles.first().filter(|_| what == DrawingUse::Engrave) {
            Some(m) => {
                let (lo, hi) = m.area();
                0.5 * (lo + hi)
            }
            None => part.center().truncate(),
        };
        let mut lines = Vec::new();
        if let Some(doc) = self.document.as_ref() {
            for id in self.scene.part_body_ids() {
                let (Some(o), Some(world)) = (self.scene.get(id), self.scene.world_matrix(id)) else { continue };
                let Some(body) = doc.bodies.iter().find(|b| Some(b.id) == o.cad_body_id) else { continue };
                // Only to look at.
                for l in crate::cad::topology_query::body_edge_lines(&body.occt_shape, 0.1).unwrap_or_default() {
                    lines.push(l.points.iter().map(|p| world.transform_point3(*p).truncate()).collect());
                }
            }
        }
        self.template_dialog = Some(DrawingDialog {
            name: path.file_stem().and_then(|n| n.to_str()).unwrap_or("").to_string(),
            template,
            what,
            follow_lines: true,
            place: Placement { width, center: c, angle_deg: 0.0, mirror: false },
            depth: 1.0,
            part,
            lines,
            wind: !mantles.is_empty(),
            mantles,
            error: None,
        });
        Ok(())
    }

    /// The mantles a drawing can be wound round: the outer cylinders of the
    /// part, lying along X or Y.
    pub fn drawing_mantles(&self) -> Vec<Mantle> {
        let other = self.scene.unmachined_bodies();
        let Some(body) = self.document.as_ref().and_then(|d| d.bodies.iter().find(|b| !other.contains(&b.id))) else { return Vec::new() };
        if body.relief.is_some() {
            return Vec::new();
        }
        let id = self.scene.part_body_ids().into_iter().find(|id| self.scene.get(*id).is_some_and(|o| o.cad_body_id == Some(body.id)));
        let Some(at) = id.and_then(|id| self.scene.world_matrix(id)) else { return Vec::new() };
        // Thinner ones beside it are its steps; a cylinder standing in or on
        // a plate is none to wind a drawing round.
        let all = Mantle::of(body.faces.iter(), at);
        let Some(part) = crate::app::commands::stock_aabb_from_model(self) else { return Vec::new() };
        let Some(big) = all.first().copied() else { return Vec::new() };
        let round = (part.max.z - big.start.z - big.radius).abs() < 1e-3;
        let line = |m: &Mantle| m.dir == big.dir && (m.start - big.start).cross(big.dir).length() < 1e-4;
        if round { all.into_iter().filter(line).collect() } else { Vec::new() }
    }

    /// Why `what` cannot be done here at all.
    pub fn drawing_refused(&self, what: DrawingUse) -> Option<&'static str> {
        if what == DrawingUse::Engrave {
            return if self.cam.is_plasma() {
                Some(t!("drawing.why_plasma"))
            } else if self.cam.stock.is_none() {
                Some(t!("template.no_stock"))
            } else {
                None
            };
        }
        if what == DrawingUse::Pocket && self.cam.is_plasma() {
            Some(t!("drawing.why_plasma"))
        } else if self.cam.rotary_mount.is_some() {
            Some(t!("drawing.why_on_axis"))
        } else if !self.clampings.is_empty() {
            Some(t!("drawing.why_clampings"))
        } else if self.document.as_ref().is_some_and(|d| d.bodies.iter().any(|b| b.relief.is_some())) {
            Some(t!("drawing.why_relief"))
        } else {
            None
        }
    }

    /// Why the drawing cannot lie as it does now.
    pub fn drawing_check(&self, d: &DrawingDialog) -> Result<(), String> {
        if let Some(why) = self.drawing_refused(d.what) {
            return Err(why.into());
        }
        if d.place.width <= 1e-6 || (d.what.has_depth() && d.depth <= 1e-6) {
            return Err(t!("template.bad_size").into());
        }
        if d.what == DrawingUse::Pocket && d.depth >= d.part.size().z - 1e-6 {
            return Err(t!("drawing.too_deep", h = format!("{:.2} mm", d.part.size().z)).into());
        }
        let (lo, hi) = d.template.placed_extent(&d.place).ok_or(t!("template.no_outline"))?;
        if let Some(m) = d.mantle() {
            let (min, max) = m.area();
            if lo.cmplt(min - 1e-6).any() || hi.cmpgt(max + 1e-6).any() {
                return Err(t!("drawing.off_mantle").into());
            }
            if d.depth >= m.radius - 1e-3 {
                return Err(t!("drawing.past_middle", r = format!("{:.2} mm", m.radius)));
            }
            return Ok(());
        }
        let (min, max) = (d.part.min.truncate(), d.part.max.truncate());
        if d.what == DrawingUse::CutOut && (lo.cmplt(min - 1e-6).any() || hi.cmpgt(max + 1e-6).any()) {
            return Err(t!("drawing.off_plate").into());
        }
        if lo.cmpge(max).any() || hi.cmple(min).any() {
            return Err(t!("drawing.misses").into());
        }
        Ok(())
    }

    /// The work for [`crate::cad::drawing::make`], and the model it is
    /// written beside.
    pub fn drawing_job(&self, d: &DrawingDialog) -> Result<(CutJob, PathBuf), String> {
        self.drawing_check(d)?;
        let model = self.model_path().ok_or(t!("drawing.no_part"))?;
        let doc = self.document.as_ref().ok_or(t!("drawing.no_part"))?;
        let mut outlines: Vec<Outline> = d.template.regions_at(&d.place).iter().map(Outline::from).collect();
        let top = d.part.max.z;
        if d.what == DrawingUse::CutOut {
            let job = CutJob { work: Work::Out, names: vec![d.name.clone()], to_file: DMat4::IDENTITY, outlines, z: (d.part.min.z, top) };
            return Ok((job, model));
        }
        let z = if d.what == DrawingUse::Through {
            // What stands in an opening falls out with it.
            outlines.iter_mut().for_each(|o| o.holes.clear());
            (d.part.min.z - 1.0, top + 1.0)
        } else {
            (top - d.depth, top + 1.0)
        };
        let parts: Vec<_> = self.scene.part_body_ids().iter().filter_map(|id| self.scene.get(*id)?.cad_body_id).collect();
        let bodies = doc.bodies.iter().enumerate().filter(|(_, b)| parts.contains(&b.id)).map(|(k, _)| k).collect();
        let to_file = crate::app::part_pose::model_world_pose(self).ok_or(t!("drawing.no_part"))?.inverse();
        let names = doc.bodies.iter().map(|b| b.name.clone()).collect();
        Ok((CutJob { work: Work::Into { model: model.clone(), bodies }, names, to_file, outlines, z }, model))
    }

    /// The STEP file of `d` is written. Cut into the part: it is taken in
    /// where the part lies, with a stock made as before. Cut out: returned,
    /// to be imported as a new model with the plate as its stock.
    pub fn take_drawing(&mut self, d: &DrawingDialog, path: PathBuf) -> Option<PathBuf> {
        if d.what == DrawingUse::CutOut {
            let (lo, _) = d.template.placed_extent(&d.place)?;
            self.pending_sheet = Some((path.clone(), d.part.size().truncate(), lo - d.part.min.truncate()));
            return Some(path);
        }
        let roles = self.body_role_records().iter().map(|r| Some(r.role)).collect();
        self.arrange.roles = Some((path.clone(), roles));
        self.pending_restock = self.cam.stock.as_ref().map(|_| self.stock_origin.clone().unwrap_or_else(|| StockOrigin::Dialog(self.stock_spec.clone())));
        self.pending_plate = self.cam.plate();
        self.pending_reimport = Some((path, self.model_pose, t!("drawing.done", name = &d.name).into()));
        None
    }
}

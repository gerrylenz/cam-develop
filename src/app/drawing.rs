//! A drawing (DXF, SVG, or a text written here) laid on the part: engraved, milled as pockets, cut
//! through, or cut out of the plate. The window is
//! [`crate::ui::template_window`], the geometry [`crate::cad::drawing`].

use crate::app::state::{AppState, StockOrigin};
use crate::cad::drawing::{CutJob, Outline, Work};
use crate::app::fonts::{self, Font};
use crate::cam::engrave_template::{Mantle, Placement, Template};
use crate::cam::lettering::{self, Lettering};
use crate::cam::operations::OperationKind;
use crate::geometry::bounding_box::Aabb;
use crate::scene::object_id::FeatureId;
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

/// The text of a drawing that is written, not read from a file.
#[derive(Debug, Clone)]
pub struct Written {
    pub letters: Lettering,
    pub font: Font,
    /// What the font list is narrowed down to.
    pub search: String,
    /// … and to those of single lines.
    pub only_lines: bool,
    /// What the drawing shows now.
    shown: Option<(Lettering, String, fonts::Style)>,
}

pub use crate::cam::lettering::TextSetup;

/// The feature a drawing laid on already is, and the depth it was shown with.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Edited {
    pub id: FeatureId,
    pub depth: f64,
}

/// The window: the drawing, what becomes of it and where it lies.
#[derive(Debug, Clone)]
pub struct DrawingDialog {
    /// File name (for names of features and parts).
    pub name: String,
    pub template: Template,
    /// The drawing is this text (else read from a file).
    pub text: Option<Written>,
    /// It lies on the part already and is changed.
    pub edit: Option<Edited>,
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
    /// A text: its drawing made anew where the text, its font or its size
    /// was changed. A width set by hand counts as another height of letters.
    pub fn write_text(&mut self) -> Result<(), String> {
        let Some(w) = self.text.as_mut() else { return Ok(()) };
        let size = self.template.size().x;
        if size > MIN_WIDTH && (self.place.width - size).abs() > 1e-6 && w.shown.as_ref().is_some_and(|s| s.0 == w.letters) {
            w.letters.height = (w.letters.height * self.place.width / size).clamp(TEXT_HEIGHT.0, TEXT_HEIGHT.1);
        }
        let now = (w.letters.clone(), w.font.family.clone(), w.font.style.clone());
        if w.shown.as_ref() != Some(&now) {
            self.template = lettering::outlines(&w.letters, &w.font.data, w.font.style.index)?;
            self.name = short(&w.letters.text);
            w.shown = Some(now);
            // Single lines are followed; areas are the strokes of letters.
            self.follow_lines = self.template.strokes;
        }
        if !self.template.rings.is_empty() {
            // (An upright line alone has none.)
            self.place.width = self.template.size().x.max(MIN_WIDTH);
        }
        Ok(())
    }

    /// The text as it is kept.
    pub fn text_setup(&self) -> Option<TextSetup> {
        self.text.as_ref().map(|w| TextSetup { letters: w.letters.clone(), family: w.font.family.clone(), style: w.font.style.clone() })
    }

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

fn engraves(k: OperationKind) -> bool {
    use OperationKind as K;
    matches!(k, K::Engraving | K::VCarving | K::WrappedEngraving | K::WrappedVCarving)
}

/// How far `b` is turned against `a`, the same outlines else [deg].
fn turn_between(a: &[Vec<DVec2>], b: &[Vec<DVec2>]) -> Option<f64> {
    if a.len() != b.len() || a.iter().zip(b).any(|(a, b)| a.len() != b.len()) {
        return None;
    }
    let n = a.iter().map(Vec::len).sum::<usize>().max(1) as f64;
    let middle = |r: &[Vec<DVec2>]| r.iter().flatten().copied().sum::<DVec2>() / n;
    let (ma, mb) = (middle(a), middle(b));
    let (dot, cross) = a.iter().flatten().zip(b.iter().flatten()).fold((0.0, 0.0), |s, (p, q)| (s.0 + (*p - ma).dot(*q - mb), s.1 + (*p - ma).perp_dot(*q - mb)));
    let turn = cross.atan2(dot);
    let fits = a.iter().flatten().zip(b.iter().flatten()).all(|(p, q)| (DVec2::from_angle(turn).rotate(*p - ma) - (*q - mb)).length() < 1e-3);
    (fits && turn.abs() > 1e-7).then(|| turn.to_degrees())
}

/// Smallest width in the window [mm].
pub const MIN_WIDTH: f64 = 0.01;

/// Smallest and largest height of the letters of a text [mm].
pub const TEXT_HEIGHT: (f64, f64) = (0.2, 2000.0);

/// A text as a name: one line, not too long.
fn short(text: &str) -> String {
    let line = text.split_whitespace().collect::<Vec<_>>().join(" ");
    if line.chars().count() <= 24 { line } else { line.chars().take(23).chain(['…']).collect() }
}

impl AppState {
    /// The window for a text, as the last one was written.
    pub fn open_text(&mut self, what: DrawingUse) -> Result<(), String> {
        let (letters, font) = match &self.text_setup {
            // A font no longer there: the one built in.
            Some(t) => (t.letters.clone(), fonts::load(&t.family, &t.style).unwrap_or_else(|_| fonts::built_in())),
            None => (Lettering::default(), fonts::built_in()),
        };
        let mut template = lettering::outlines(&letters, &font.data, font.style.index)?;
        let mut letters = letters;
        if template.rings.is_empty() {
            letters.text = Lettering::default().text;
            template = lettering::outlines(&letters, &font.data, font.style.index)?;
        }
        self.lay_on(short(&letters.text), template, what)?;
        if let Some(d) = self.template_dialog.as_mut() {
            d.follow_lines = d.template.strokes;
            let shown = Some((letters.clone(), font.family.clone(), font.style.clone()));
            d.text = Some(Written { letters, font, search: String::new(), only_lines: false, shown });
            // Made smaller to fit: with letters of that size.
            d.write_text()?;
        }
        Ok(())
    }

    /// The window for the drawing or text laid on as feature `id`, as it
    /// lies now.
    pub fn edit_drawing(&mut self, id: FeatureId) -> Result<(), String> {
        use crate::cam::engrave_template as et;
        let f = self.cam_engine.feature(id).filter(|f| et::is_template(f)).cloned().ok_or(t!("template.gone"))?;
        let mantles = self.drawing_mantles();
        let f = if f.wrap.is_some() { et::wound_again(&f, f.body_id, &mantles).ok_or(t!("drawing.off_mantle"))? } else { f };
        let mantle = f.wrap.as_ref().and_then(|g| mantles.iter().find(|m| m.start == g.axis_point && m.radius == g.outer_radius));
        let (mut template, mut place, drawn) = et::taken_up(&f, mantle).ok_or(t!("template.gone"))?;
        let mut text = None;
        let mut error = None;
        if let Some(t) = drawn.text {
            let font = fonts::load(&t.family, &t.style).unwrap_or_else(|e| {
                error = Some(format!("{}: {e}", t.family));
                fonts::built_in()
            });
            let seen = template.placed_extent(&place).map_or(place.center, |(lo, hi)| 0.5 * (lo + hi));
            let written = lettering::outlines(&t.letters, &font.data, font.style.index)?;
            if !written.rings.is_empty() {
                place.width = written.size().x * if drawn.natural > et::NO_WIDTH { drawn.width / drawn.natural } else { 1.0 };
                // The part may have been turned with it.
                place.angle_deg += turn_between(&written.placed_at(&place), &template.placed_at(&place)).filter(|_| (place.stretch - 1.0).abs() < 1e-9).unwrap_or(0.0);
                place.center = et::middle_at(&written, &place, seen);
                template = written;
            }
            let shown = Some((t.letters.clone(), font.family.clone(), font.style.clone()));
            text = Some(Written { letters: t.letters, font, search: String::new(), only_lines: false, shown });
        }
        // The depth it is cut with now: that of its operation counts.
        let depth = self.cam_engine.operations.iter().find(|o| o.feature_id == id && engraves(o.kind) && o.depth > 1e-6).map_or(f.dimensions.depth, |o| o.depth);
        self.lay_on(drawn.name, template, DrawingUse::Engrave)?;
        if let Some(d) = self.template_dialog.as_mut() {
            d.text = text;
            d.edit = Some(Edited { id, depth });
            (d.place, d.depth, d.wind, d.follow_lines, d.error) = (place, depth, f.wrap.is_some(), f.follow_lines, error);
            d.write_text()?;
            d.follow_lines = f.follow_lines;
        }
        Ok(())
    }

    /// The drawing of the window engraved: laid on anew, or in the place of
    /// the one it was; its operations stay.
    pub fn lay_drawing(&mut self, d: &DrawingDialog) -> Result<FeatureId, String> {
        let Some(edit) = d.edit else {
            let text = d.text_setup();
            return self.undoable(t!("undo.what.template"), |s| s.add_engrave_template_now(&d.name, &d.template, &d.place, d.depth, d.follow_lines, d.mantle(), text));
        };
        self.drawing_check(d)?;
        let old = self.cam_engine.feature(edit.id).cloned().ok_or(t!("template.gone"))?;
        let ops: Vec<_> = self.cam_engine.operations.iter().filter(|o| o.feature_id == edit.id).map(|o| o.kind).collect();
        if d.follow_lines && ops.iter().any(|k| matches!(k, OperationKind::VCarving | OperationKind::WrappedVCarving)) {
            return Err(t!("template.v_needs_areas").into());
        }
        if d.mantle().is_some() != old.wrap.is_some() && !ops.is_empty() {
            return Err(t!("template.wind_with_ops").into());
        }
        let mut new = self.template_feature(edit.id, &old.stable_key, &d.name, &d.template, &d.place, d.depth, d.follow_lines, d.mantle(), d.text_setup())?;
        new.enabled = old.enabled;
        self.undoable(&t!("undo.what.edit", name = old.name), |s| {
            for o in s.cam_engine.operations.iter_mut().filter(|o| o.feature_id == edit.id) {
                o.name = o.name.replace(&old.name, &new.name);
                if engraves(o.kind) && (o.depth - edit.depth).abs() < 1e-9 {
                    o.depth = d.depth;
                }
            }
            s.status = t!("template.changed", name = new.name);
            if let Some(f) = s.cam_engine.feature_mut(edit.id) {
                *f = new;
            }
            s.cam_engine.select_feature_only(edit.id);
            s.meshes_dirty = true;
        });
        Ok(edit.id)
    }

    /// The window for the drawing at `path`.
    pub fn open_drawing(&mut self, path: &Path, what: DrawingUse) -> Result<(), String> {
        let template = crate::cam::engrave_template::read(path)?;
        self.lay_on(path.file_stem().and_then(|n| n.to_str()).unwrap_or("").to_string(), template, what)
    }

    /// The window for `template`: at its own size in the middle of the part,
    /// smaller where it would not fit.
    fn lay_on(&mut self, name: String, template: Template, what: DrawingUse) -> Result<(), String> {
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
            name,
            template,
            text: None,
            edit: None,
            what,
            follow_lines: true,
            place: Placement { width, center: c, angle_deg: 0.0, mirror: false, stretch: 1.0 },
            depth: if self.cam.is_laser() { crate::cam::plasma::ENGRAVE_DEPTH_MM } else { 1.0 },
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
            return if self.cam.is_laser() && self.cam.rotary_mount.is_some() && self.drawing_mantles().is_empty() {
                Some(t!("drawing.laser_flat_only"))
            } else if self.cam.is_plasma() && !self.cam.is_laser() {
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
        if d.text.is_some() && d.template.rings.is_empty() {
            return Err(t!("lettering.empty").into());
        }
        if d.template.strokes && d.what != DrawingUse::Engrave {
            return Err(t!("lettering.lines_only").into());
        }
        if d.place.width <= 1e-6 || (d.what.has_depth() && d.depth <= 1e-6) {
            return Err(t!("template.bad_size").into());
        }
        if d.what == DrawingUse::Pocket && d.depth >= d.part.size().z - 1e-6 {
            return Err(t!("drawing.too_deep", h = format!("{:.2} mm", d.part.size().z)).into());
        }
        let (lo, hi) = d.template.placed_extent(&d.place).ok_or(t!("template.no_outline"))?;
        if d.what == DrawingUse::Engrave && d.mantle().is_none() && self.cam.is_laser() && self.cam.rotary_mount.is_some() {
            return Err(t!("drawing.laser_wind").into());
        }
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
        // Beside the sheet the beam would hit the machine.
        let on_part = d.what == DrawingUse::CutOut || (d.what == DrawingUse::Engrave && self.cam.is_laser());
        if on_part && (lo.cmplt(min - 1e-6).any() || hi.cmpgt(max + 1e-6).any()) {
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

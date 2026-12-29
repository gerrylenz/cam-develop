//! A drawing laid on the part (an engraving feature from a template) moved
//! and made larger or smaller with the mouse in the view: marked it has a
//! frame with handles: a corner keeps the proportions, the middle of a side
//! stretches it one way. While it is dragged it is only drawn
//! at the new place; let go, the feature is changed in one step
//! ([`AppState::change_template`]) and its paths are outdated.

use crate::app::state::AppState;
use crate::cam::CamEngine;
use crate::cam::engrave_template::{Change, Sheet, is_template};
use crate::renderer::picking::{Ray, pick_scene};
use crate::scene::object::ObjectKind;
use crate::scene::object_id::FeatureId;
use crate::scene::scene::Scene;
use crate::viewport::overlays::project;
use crate::viewport::viewport::Viewport;
use eframe::egui;
use glam::{DMat4, DVec2};

/// How near the pointer takes a handle [points].
const HANDLE_PX: f32 = 11.0;
/// Something nearer to the eye by more than this hides the drawing [mm].
const HIDDEN_MM: f64 = 0.5;
/// No drawing gets smaller than this [mm].
const LEAST_MM: f64 = 1.0;

/// Round a mantle the beginning and the end of a drawing snap together when
/// they come this near, as a share of the whole way round.
const MEETS: f64 = 0.01;

/// The drawing being dragged.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TemplateDrag {
    pub id: FeatureId,
    pub sheet: Sheet,
    /// Its extent on the sheet when the drag began.
    pub frame: (DVec2, DVec2),
    /// Grabbed at this handle ([`handles`], resize), else inside (move).
    pub handle: Option<usize>,
    pub from: DVec2,
    pub now: DVec2,
    /// Called off with Esc: nothing happens until the button is let go.
    pub off: bool,
    /// It can lie there (set by the application each frame).
    pub fits: bool,
}

/// Corners of a frame, each across from the one two further on.
fn corners((lo, hi): (DVec2, DVec2)) -> [DVec2; 4] {
    [lo, DVec2::new(hi.x, lo.y), hi, DVec2::new(lo.x, hi.y)]
}

/// The handles: the corners (0–3), then the middles of the sides (4–7, from
/// corner k − 4 to the next).
fn handles(frame: (DVec2, DVec2)) -> [DVec2; 8] {
    let c = corners(frame);
    std::array::from_fn(|k| if k < 4 { c[k] } else { 0.5 * (c[k - 4] + c[(k - 3) % 4]) })
}

impl TemplateDrag {
    pub fn change(&self) -> Change {
        if self.off {
            return Change::default();
        }
        let by = self.now - self.from;
        let Some(k) = self.handle else { return Change { by, ..Default::default() } };
        let size = (self.frame.1 - self.frame.0).max(DVec2::splat(1e-9));
        let h = handles(self.frame);
        let least = |mm: f64| (LEAST_MM / mm).min(1.0);
        if k >= 4 {
            // One way only, the side across from it stays.
            let anchor = h[4 + (k - 2) % 4];
            let d = h[k] - anchor;
            let scale = if k % 2 == 0 {
                DVec2::new(1.0, ((d.y + by.y) / if d.y.abs() > 1e-9 { d.y } else { return Change::default() }).max(least(size.y)))
            } else {
                DVec2::new(((d.x + by.x) / if d.x.abs() > 1e-9 { d.x } else { return Change::default() }).max(least(size.x)), 1.0)
            };
            let scale = DVec2::new(scale.x, if k % 2 == 0 { self.once_round(scale.y, size.y) } else { scale.y });
            return Change { anchor, scale, by: DVec2::ZERO };
        }
        // In proportion, the corner across from it stays.
        let anchor = h[(k + 2) % 4];
        let d = h[k] - anchor;
        let scale = ((d + by).dot(d) / d.length_squared().max(1e-12)).max(least(size.max_element()));
        Change { anchor, scale: DVec2::splat(self.once_round(scale, size.y)), by: DVec2::ZERO }
    }

    /// `scale` of a drawing `height` high: wound round a mantle it goes round
    /// once at most, and exactly once when its ends nearly meet (no hand
    /// hits that, and a hair more was refused, 2026-12-29).
    fn once_round(&self, scale: f64, height: f64) -> f64 {
        match self.sheet {
            Sheet::Round { radius, .. } if scale * height > (1.0 - MEETS) * std::f64::consts::TAU * radius => std::f64::consts::TAU * radius / height,
            _ => scale,
        }
    }

    /// Do its beginning and its end meet round the mantle?
    fn closed(&self) -> bool {
        let (lo, hi) = self.frame_now();
        matches!(self.sheet, Sheet::Round { radius, .. } if hi.y - lo.y > std::f64::consts::TAU * radius - 1e-6)
    }

    pub fn frame_now(&self) -> (DVec2, DVec2) {
        let c = self.change();
        (c.at(self.frame.0), c.at(self.frame.1))
    }
}

/// The drawings in the view that can be moved.
fn movable<'a>(scene: &'a Scene, engine: &'a CamEngine) -> impl Iterator<Item = (FeatureId, Sheet, (DVec2, DVec2))> + 'a {
    let shown = |b| scene.objects.iter().any(|o| o.visible && o.cad_body_id == Some(b));
    engine.features.iter().filter(move |f| f.enabled && is_template(f) && shown(f.body_id)).filter_map(|f| {
        let sheet = Sheet::of(f)?;
        Some((f.id, sheet, sheet.frame(f)?))
    })
}

/// The drawing under the pointer (inside its frame, the smallest one) and
/// where on its sheet; not one that something stands in front of.
fn under(scene: &Scene, engine: &CamEngine, ray: Ray) -> Option<(FeatureId, Sheet, (DVec2, DVec2), DVec2)> {
    let (hit, t) = movable(scene, engine)
        .filter_map(|(id, sheet, frame)| {
            let (p, t) = sheet.hit(ray.origin, ray.direction, 0.5 * (frame.0 + frame.1))?;
            (p.cmpge(frame.0).all() && p.cmple(frame.1).all()).then_some(((id, sheet, frame, p), t))
        })
        .min_by(|a, b| {
            let size = |f: (DVec2, DVec2)| (f.1.x - f.0.x) * (f.1.y - f.0.y);
            size(a.0.2).total_cmp(&size(b.0.2))
        })?;
    let world_of = |id| scene.world_matrix(id).unwrap_or(DMat4::IDENTITY);
    // The raw stock is seen through.
    let hidden = pick_scene(scene, ray, &world_of)
        .is_some_and(|h| h.distance < t - HIDDEN_MM && scene.get(h.object_id).is_some_and(|o| o.kind != ObjectKind::Stock));
    (!hidden).then_some(hit)
}

/// The handles that show, on the screen: those of a side only where it is
/// long enough there.
fn handles_seen(sheet: &Sheet, frame: (DVec2, DVec2), vp: DMat4, rect: egui::Rect, make_ray: &dyn Fn(egui::Pos2) -> Ray) -> Vec<(usize, egui::Pos2)> {
    let at = |p: DVec2| project(vp, sheet.world(p), rect);
    let h = handles(frame);
    let long = |k: usize| k < 4 || at(h[k - 4]).zip(at(h[k])).is_some_and(|(a, b)| a.distance(b) > 2.0 * HANDLE_PX);
    (0..8)
        .filter(|k| long(*k))
        .filter_map(|k| at(h[k]).filter(|q| sheet.faces(h[k], make_ray(*q).direction)).map(|q| (k, q)))
        .collect()
}

/// The handle of a marked drawing under the pointer, and where it is.
fn handle_at(scene: &Scene, engine: &CamEngine, vp: DMat4, rect: egui::Rect, pos: egui::Pos2, make_ray: &dyn Fn(egui::Pos2) -> Ray) -> Option<(FeatureId, Sheet, (DVec2, DVec2), usize, egui::Pos2)> {
    let marked = engine.marked_features();
    movable(scene, engine)
        .filter(|m| marked.contains(&m.0))
        .flat_map(|(id, sheet, frame)| handles_seen(&sheet, frame, vp, rect, make_ray).into_iter().map(move |(k, p)| (id, sheet, frame, k, p)))
        .filter(|h| h.4.distance(pos) <= HANDLE_PX)
        .min_by(|a, b| a.4.distance(pos).total_cmp(&b.4.distance(pos)))
}

/// The arrows for a handle drawn at `p`, its drawing's middle at `middle`.
fn arrows(middle: egui::Pos2, p: egui::Pos2) -> egui::CursorIcon {
    let turn = (p - middle).angle().to_degrees().rem_euclid(180.0);
    match ((turn + 22.5) / 45.0) as usize {
        1 => egui::CursorIcon::ResizeNwSe,
        2 => egui::CursorIcon::ResizeVertical,
        3 => egui::CursorIcon::ResizeNeSw,
        _ => egui::CursorIcon::ResizeHorizontal,
    }
}

/// The left button on a drawing: begins, follows and ends a drag. `true`:
/// the button is the drawing's in this frame.
pub fn gesture(
    viewport: &mut Viewport,
    scene: &Scene,
    engine: &CamEngine,
    ui: &egui::Ui,
    response: &egui::Response,
    vp: DMat4,
    rect: egui::Rect,
    make_ray: &dyn Fn(egui::Pos2) -> Ray,
) -> bool {
    let button = ui.input(|i| i.pointer.any_down());
    if viewport.template_drag.is_none() {
        // With Shift the whole workpiece moves.
        let begins = response.drag_started_by(egui::PointerButton::Primary) && !ui.input(|i| i.modifiers.shift);
        let origin = ui.input(|i| i.pointer.press_origin()).or(response.interact_pointer_pos());
        if let Some(pos) = origin.filter(|_| begins) {
            let ray = make_ray(pos);
            let grabbed = handle_at(scene, engine, vp, rect, pos, make_ray)
                .and_then(|(id, sheet, frame, k, _)| Some((id, sheet, frame, Some(k), sheet.hit(ray.origin, ray.direction, handles(frame)[k])?.0)))
                .or_else(|| under(scene, engine, ray).map(|(id, sheet, frame, p)| (id, sheet, frame, None, p)));
            if let Some((id, sheet, frame, handle, from)) = grabbed {
                if !engine.marked_features().contains(&id) {
                    viewport.template_pick = Some((id, false));
                }
                viewport.template_drag = Some(TemplateDrag { id, sheet, frame, handle, from, now: from, off: false, fits: true });
            }
        } else if let Some(pos) = response.hover_pos().filter(|_| !button) {
            if let Some((_, sheet, frame, _, p)) = handle_at(scene, engine, vp, rect, pos, make_ray) {
                let middle = project(vp, sheet.world(0.5 * (frame.0 + frame.1)), rect).unwrap_or(p);
                ui.ctx().set_cursor_icon(arrows(middle, p));
            } else if under(scene, engine, make_ray(pos)).is_some() {
                ui.ctx().set_cursor_icon(egui::CursorIcon::Grab);
            }
        }
    }
    let Some(d) = viewport.template_drag.as_mut() else { return false };
    if let Some(pos) = response.interact_pointer_pos().or(response.hover_pos()) {
        let ray = make_ray(pos);
        // Beside a round part it stays where it was last on it.
        if let Some((p, _)) = d.sheet.hit(ray.origin, ray.direction, d.now) {
            d.now = p;
        }
    }
    d.off |= ui.input(|i| i.key_pressed(egui::Key::Escape));
    ui.ctx().set_cursor_icon(egui::CursorIcon::Grabbing);
    if response.drag_stopped() || !ui.input(|i| i.pointer.primary_down()) {
        viewport.template_drop = viewport.template_drag.take().filter(|d| !d.off && d.now != d.from);
    }
    true
}

/// A click on a drawing not yet marked. Marked already, or on an edge: the
/// click is for what lies below.
pub fn clicked(viewport: &Viewport, scene: &Scene, engine: &CamEngine, ray: Ray) -> Option<FeatureId> {
    if viewport.hover_chain.is_some() {
        return None;
    }
    let (id, ..) = under(scene, engine, ray)?;
    (!engine.marked_features().contains(&id)).then_some(id)
}

/// The frames of the marked drawings with their handles, and what the drag
/// does in numbers.
pub fn paint(painter: &egui::Painter, viewport: &Viewport, scene: &Scene, engine: &CamEngine, vp: DMat4, rect: egui::Rect, make_ray: &dyn Fn(egui::Pos2) -> Ray) {
    let marked = engine.marked_features();
    for (id, sheet, frame) in movable(scene, engine).filter(|m| marked.contains(&m.0)) {
        let drag = viewport.template_drag.filter(|d| d.id == id);
        let frame = drag.map_or(frame, |d| d.frame_now());
        let color = if drag.is_some_and(|d| !d.fits) { egui::Color32::from_rgb(230, 60, 50) } else { egui::Color32::from_rgb(255, 140, 20) };
        let seen = |p: DVec2| project(vp, sheet.world(p), rect).filter(|q| sheet.faces(p, make_ray(*q).direction));
        let c = corners(frame);
        let steps = if matches!(sheet, Sheet::Round { .. }) { 32 } else { 1 };
        for k in 0..4 {
            let (a, b) = (c[k], c[(k + 1) % 4]);
            for i in 0..steps {
                let at = |i: usize| a.lerp(b, i as f64 / steps as f64);
                if let (Some(p), Some(q)) = (seen(at(i)), seen(at(i + 1))) {
                    painter.line_segment([p, q], egui::Stroke::new(1.5_f32, color));
                }
            }
        }
        for (_, p) in handles_seen(&sheet, frame, vp, rect, make_ray) {
            let r = egui::Rect::from_center_size(p, egui::vec2(9.0, 9.0));
            painter.rect_filled(r, 1.0, egui::Color32::WHITE);
            painter.rect_stroke(r, 1.0, egui::Stroke::new(1.5_f32, color), egui::StrokeKind::Middle);
        }
        let Some((d, at)) = drag.and_then(|d| Some((d, seen(0.5 * (frame.0 + frame.1))?))) else { continue };
        let text = if d.handle.is_some() {
            let s = sheet.size(frame);
            let size = t!("template.view_size", w = format!("{:.1}", s.x), h = format!("{:.1}", s.y));
            if d.closed() { format!("{size} · {}", t!("template.view_closed")) } else { size }
        } else {
            let by = d.change().by;
            t!("template.view_moved", x = format!("{:+.1}", by.x), y = format!("{:+.1}", by.y))
        };
        let galley = painter.layout_no_wrap(text, egui::FontId::proportional(15.0), egui::Color32::WHITE);
        let r = egui::Rect::from_center_size(at, galley.size() + egui::vec2(10.0, 4.0));
        painter.rect_filled(r, 4.0, egui::Color32::from_black_alpha(170));
        painter.galley(r.min + egui::vec2(5.0, 2.0), galley, egui::Color32::WHITE);
    }
}

impl AppState {
    /// After the view was drawn: what the mouse did with a drawing.
    pub(crate) fn after_template_gesture(&mut self) {
        if let Some((id, additive)) = self.viewport.template_pick.take() {
            crate::ui::model_tree::apply_feature_selection(self, id, additive);
        }
        if let Some(mut d) = self.viewport.template_drag {
            d.fits = self.template_lies(&d).is_ok();
            self.viewport.template_drag = Some(d);
        }
        if let Some(d) = self.viewport.template_drop.take() {
            self.change_template(&d);
        }
    }

    /// Why the drawing cannot lie where `d` has it.
    pub(crate) fn template_lies(&self, d: &TemplateDrag) -> Result<(), String> {
        let frame = d.frame_now();
        match d.sheet {
            Sheet::Flat { .. } => {
                let part = crate::app::commands::stock_aabb_from_model(self).ok_or(t!("drawing.no_part"))?;
                if frame.0.cmpge(part.max.truncate()).any() || frame.1.cmple(part.min.truncate()).any() {
                    return Err(t!("drawing.misses").into());
                }
            }
            Sheet::Round { point, dir, radius, .. } => {
                let off = || t!("drawing.off_mantle").to_string();
                let on = |m: &&crate::cam::engrave_template::Mantle| {
                    m.dir.cross(dir).length() < 1e-6 && (m.radius - radius).abs() < 1e-4 && (m.start - point).cross(dir).length() < 1e-3
                };
                let at = [frame.0, frame.1].map(|p| point + dir * p.x);
                let along = |m: &&crate::cam::engrave_template::Mantle| {
                    at.iter().map(|p| (*p - m.start).dot(m.dir)).all(|u| u >= -1e-6 && u <= m.length + 1e-6)
                };
                let mantles = self.drawing_mantles();
                if !mantles.iter().any(|m| on(&m) && along(&m)) || frame.1.y - frame.0.y > std::f64::consts::TAU * radius + 1e-6 {
                    return Err(off());
                }
            }
        }
        Ok(())
    }

    /// The drawing is let go: it lies there, as large as it is drawn; one
    /// step. Where it cannot lie it stays as it was.
    pub fn change_template(&mut self, d: &TemplateDrag) -> bool {
        let Some(old) = self.cam_engine.feature(d.id).cloned() else { return false };
        let new = self.template_lies(d).and_then(|()| {
            let f = crate::cam::engrave_template::changed(&old, &d.sheet, &d.change());
            if f.wrap.is_none() {
                return Ok(f);
            }
            // Laid on the mantle anew, with every check of that.
            crate::cam::engrave_template::wound_again(&f, f.body_id, &self.drawing_mantles()).ok_or(t!("drawing.off_mantle").to_string())
        });
        let new = match new {
            Ok(f) => f,
            Err(why) => {
                self.status = t!("template.stays", why = why);
                return false;
            }
        };
        let size = d.sheet.size(d.frame_now());
        self.undoable(&t!("undo.what.edit", name = old.name), |s| {
            for o in s.cam_engine.operations.iter_mut().filter(|o| o.feature_id == d.id) {
                o.name = o.name.replace(&old.name, &new.name);
            }
            s.status = if d.handle.is_some() {
                t!("template.resized", name = new.name, w = format!("{:.1}", size.x), h = format!("{:.1}", size.y))
            } else {
                t!("template.moved", name = new.name)
            };
            if let Some(f) = s.cam_engine.feature_mut(d.id) {
                *f = new;
            }
            s.meshes_dirty = true;
        });
        true
    }
}

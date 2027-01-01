//! Plasma: different parts laid out on sheets by their outlines — the list of
//! parts with their numbers, the sheet, the result with a picture per sheet.
//! Loading a sheet writes it as one STEP and imports that: planning,
//! simulation and export then work as for any part.

use crate::i18n::units::UnitField;
use crate::app::state::AppState;
use crate::cad::nest_io::{self, PlateAt, PlateShape};
use crate::cam::nest::{self, NestPart, Nesting, Progress, Search, SheetSettings};
use crate::ui::tips::Tip as _;
use eframe::egui;
use glam::DVec2;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::sync::atomic::Ordering::Relaxed;
use std::sync::mpsc::{Receiver, channel};

/// How long the best layout is searched for at most [s].
const SEARCH_SECONDS: f64 = 30.0;

/// A plate in the list.
struct Row {
    file: PathBuf,
    /// Which plate of the file, of how many.
    shape: usize,
    of: usize,
    plate: PlateShape,
    count: usize,
}

impl Row {
    fn name(&self) -> String {
        let n = self.file.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default();
        if self.of > 1 { format!("{n} ({}/{})", self.shape + 1, self.of) } else { n }
    }
    fn size(&self) -> DVec2 {
        let p = || self.plate.rings.iter().flatten().map(|p| DVec2::from(*p));
        p().fold(DVec2::NEG_INFINITY, DVec2::max) - p().fold(DVec2::INFINITY, DVec2::min)
    }
}

enum Job {
    /// Per file its plates, and the DXF thickness they were read with.
    Read(Receiver<(PathBuf, Result<Vec<PlateShape>, String>)>),
    /// With the search as it runs (none: the quick layout).
    Nest(Receiver<Nesting>, Option<Arc<Progress>>),
    Write(Receiver<Result<PathBuf, String>>, DVec2, DVec2),
}

/// Colour of the cuts two parts share.
const SHARED: egui::Color32 = egui::Color32::from_rgb(240, 150, 40);

#[derive(Default)]
pub struct NestWindow {
    pub open: bool,
    rows: Vec<Row>,
    result: Option<(Nesting, SheetSettings)>,
    /// Per sheet the cuts parts share.
    shared: Vec<Vec<(DVec2, DVec2)>>,
    shown: usize,
    job: Option<Job>,
    message: Option<String>,
    /// Kerf the result was laid out for [mm].
    kerf: f64,
    /// Thickness the DXF plates of the list were made with.
    dxf_thickness: Option<f64>,
}

fn is_dxf(p: &Path) -> bool {
    p.extension().is_some_and(|e| e.eq_ignore_ascii_case("dxf"))
}

impl NestWindow {
    fn read(&mut self, files: Vec<PathBuf>, thickness: f64, ctx: &egui::Context) {
        if files.is_empty() || self.job.is_some() {
            return;
        }
        if files.iter().any(|f| is_dxf(f)) {
            self.dxf_thickness = Some(thickness);
        }
        self.message = None;
        let (tx, rx) = channel();
        self.job = Some(Job::Read(rx));
        let ctx = ctx.clone();
        std::thread::spawn(move || {
            for f in files {
                let plates = nest_io::read_plates(&f, thickness);
                if tx.send((f, plates)).is_err() {
                    break;
                }
                ctx.request_repaint();
            }
            drop(tx);
            ctx.request_repaint();
        });
    }

    /// Takes what the worker sent; a written sheet is returned.
    fn poll(&mut self) -> Option<(PathBuf, DVec2, DVec2)> {
        use std::sync::mpsc::TryRecvError::{Disconnected, Empty};
        match self.job.as_ref()? {
            Job::Read(rx) => loop {
                match rx.try_recv() {
                    Ok((file, Ok(plates))) => {
                        self.result = None;
                        // Read again (another thickness): the numbers stay.
                        let before: Vec<usize> = self.rows.iter().filter(|r| r.file == file).map(|r| r.count).collect();
                        let at = self.rows.iter().position(|r| r.file == file).unwrap_or(self.rows.len());
                        self.rows.retain(|r| r.file != file);
                        let of = plates.len();
                        for (shape, plate) in plates.into_iter().enumerate() {
                            let count = before.get(shape).copied().unwrap_or(1);
                            self.rows.insert(at + shape, Row { file: file.clone(), shape, of, plate, count });
                        }
                    }
                    Ok((file, Err(e))) => {
                        let name = file.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default();
                        self.message = Some(format!("{name}: {e}"));
                    }
                    Err(Empty) => return None,
                    Err(Disconnected) => break,
                }
            },
            Job::Nest(..) => {
                let Some(Job::Nest(rx, search)) = &self.job else { return None };
                match rx.try_recv() {
                    Ok(n) => {
                        if let Some(r) = self.result.as_mut() {
                            r.0 = n;
                        }
                        self.shown = self.shown.min(self.result.as_ref().map_or(0, |r| r.0.sheets.len().saturating_sub(1)));
                        self.shared = self.shared_lines();
                    }
                    Err(Empty) => {
                        // The best so far, to look at.
                        if let (Some(n), Some(r)) = (search.as_ref().and_then(|p| p.best()), self.result.as_mut()) {
                            r.0 = n;
                        }
                        return None;
                    }
                    Err(Disconnected) => {
                        self.result = None;
                        self.message = Some(t!("plasma.nest.failed").into());
                    }
                }
            }
            Job::Write(rx, size, corner) => {
                let (size, corner) = (*size, *corner);
                match rx.try_recv() {
                    Ok(Ok(path)) => {
                        self.job = None;
                        return Some((path, size, corner));
                    }
                    Ok(Err(e)) => self.message = Some(e),
                    Err(Empty) => return None,
                    Err(Disconnected) => self.message = Some(t!("plasma.nest.failed").into()),
                }
            }
        }
        self.job = None;
        None
    }

    /// The thicknesses in the list, when they differ.
    fn mixed(&self) -> Option<(f64, f64)> {
        let t = || self.rows.iter().filter(|r| r.count > 0).map(|r| r.plate.thickness);
        let (lo, hi) = (t().fold(f64::INFINITY, f64::min), t().fold(0.0, f64::max));
        (hi - lo > 0.05).then_some((lo, hi))
    }

    fn parts(&self) -> Vec<NestPart> {
        self.rows.iter().map(|r| NestPart { rings: r.plate.rings(), count: r.count }).collect()
    }

    /// Lays out: the best in `s.seconds` (with shared cuts, when the sheet
    /// says so), or quickly with 0.
    fn start_nesting(&mut self, sheet: SheetSettings, s: Search, ctx: &egui::Context) {
        let parts = self.parts();
        self.message = None;
        self.kerf = s.kerf;
        self.shown = 0;
        self.shared.clear();
        self.result = Some((Nesting::default(), sheet));
        let (tx, rx) = channel();
        let search = (s.seconds > 0.0).then(|| Arc::new(Progress::default()));
        self.job = Some(Job::Nest(rx, search.clone()));
        let ctx = ctx.clone();
        std::thread::spawn(move || {
            let n = match search {
                Some(p) => nest::optimise(&parts, &sheet, &s, &p),
                None => nest::nest(&parts, &sheet, s.gap),
            };
            let _ = tx.send(n);
            ctx.request_repaint();
        });
    }

    /// Per sheet of the result the lines two parts are cut apart by.
    fn shared_lines(&self) -> Vec<Vec<(DVec2, DVec2)>> {
        let Some((n, _)) = self.result.as_ref().filter(|r| r.0.shared > 0.0) else { return Vec::new() };
        n.sheets
            .iter()
            .map(|sheet| {
                let plates: Vec<_> = sheet
                    .iter()
                    .map(|p| {
                        let rings: Vec<Vec<DVec2>> = self.rows[p.part].plate.rings().iter().map(|r| r.iter().map(|q| p.apply(*q)).collect()).collect();
                        crate::cam::plasma::plate_contours(&rings)
                    })
                    .collect();
                crate::cam::shared_cuts::groups(&plates, self.kerf).lines.into_iter().map(|l| (l.1, l.2)).collect()
            })
            .collect()
    }

    /// The plates of sheet `k`, and the corner of their box on it.
    fn sheet_plates(&self, k: usize) -> Option<(Vec<PlateAt>, DVec2)> {
        let (n, _) = self.result.as_ref()?;
        let sheet = n.sheets.get(k)?;
        let mut corner = DVec2::INFINITY;
        let plates = sheet
            .iter()
            .map(|p| {
                let r = &self.rows[p.part];
                for q in r.plate.rings.iter().flatten() {
                    corner = corner.min(p.apply(DVec2::from(*q)));
                }
                PlateAt { file: r.file.clone(), shape: r.shape, angle_deg: p.angle_deg, at: p.at.to_array() }
            })
            .collect();
        Some((plates, corner))
    }

    fn start_writing(&mut self, ctx: &egui::Context) {
        let Some((plates, corner)) = self.sheet_plates(self.shown) else { return };
        let Some((_, s)) = &self.result else { return };
        let size = DVec2::new(s.width, s.height);
        let (thickness, number) = (self.dxf_thickness.unwrap_or(1.0), self.shown + 1);
        self.message = None;
        let (tx, rx) = channel();
        self.job = Some(Job::Write(rx, size, corner));
        let ctx = ctx.clone();
        std::thread::spawn(move || {
            let _ = tx.send(nest_io::write_plates(plates, thickness, number));
            ctx.request_repaint();
        });
    }

    /// Sheet `k` drawn into the width there is.
    fn draw(&self, ui: &mut egui::Ui, k: usize) {
        let Some((n, s)) = &self.result else { return };
        let Some(sheet) = n.sheets.get(k) else { return };
        let w = ui.available_width().clamp(200.0, 560.0);
        let scale = (w / s.width as f32).min(320.0 / s.height as f32);
        let (rect, _) = ui.allocate_exact_size(egui::vec2(s.width as f32, s.height as f32) * scale, egui::Sense::hover());
        let painter = ui.painter_at(rect.expand(1.0));
        let v = ui.visuals();
        painter.rect_filled(rect, 0.0, v.extreme_bg_color);
        painter.rect_stroke(rect, 0.0, v.widgets.noninteractive.fg_stroke, egui::StrokeKind::Inside);
        let line = egui::Stroke::new(1.0_f32, crate::ui::theme::tokens().select);
        for p in sheet {
            for r in &self.rows[p.part].plate.rings {
                let pts = r
                    .iter()
                    .map(|q| {
                        let q = p.apply(DVec2::from(*q));
                        egui::pos2(rect.left() + q.x as f32 * scale, rect.bottom() - q.y as f32 * scale)
                    })
                    .collect();
                painter.add(egui::Shape::closed_line(pts, line));
            }
        }
        // Shared cuts over them.
        let at = |q: DVec2| egui::pos2(rect.left() + q.x as f32 * scale, rect.bottom() - q.y as f32 * scale);
        for (a, b) in self.shared.get(k).into_iter().flatten() {
            painter.line_segment([at(*a), at(*b)], egui::Stroke::new(2.5_f32, SHARED));
        }
    }
}

/// The window. Returns the STEP of a sheet to import.
pub fn show(ctx: &egui::Context, state: &mut AppState, importing: bool) -> Option<PathBuf> {
    if let Some((path, size, corner)) = state.plasma_nest.poll() {
        state.pending_sheet = Some((path.clone(), size, corner));
        let w = &state.plasma_nest;
        state.sheet_kerf = w.result.as_ref().filter(|r| r.0.shared > 0.0).map(|_| (path.clone(), w.kerf));
        // One sheet, each part once as it lies there.
        state.plasma_nest.open = false;
        return Some(path);
    }
    if !state.plasma_nest.open {
        return None;
    }
    let mut w = std::mem::take(&mut state.plasma_nest);
    let mut open = true;
    let busy = w.job.is_some() || importing;
    let gap = state.cam.tool_library.machine.cutter().nest_gap();
    let kerf = state.cam.tool_library.machine.cutter().material().map_or(1.0, |m| m.kerf);
    let before = state.cam.tool_library.machine.cutter().sheet;
    let mut sheet = before;
    let mut settled = false;
    egui::Window::new(t!("plasma.nest.title")).id(egui::Id::new("plasma_nest_window")).open(&mut open).collapsible(false).default_width(580.0).show(ctx, |ui| {
        let mut remove = None;
        egui::ScrollArea::vertical().id_salt("plasma_nest_parts").max_height(180.0).show(ui, |ui| {
            egui::Grid::new("plasma_nest_list").num_columns(5).spacing([14.0, 4.0]).striped(true).show(ui, |ui| {
                for (i, r) in w.rows.iter_mut().enumerate() {
                    let size = r.size();
                    ui.add_enabled_ui(!busy, |ui| {
                        if ui.add(egui::DragValue::new(&mut r.count).range(0..=999).speed(0.2)).tip(t!("plasma.nest.count_tip")).changed() {
                            w.result = None;
                        }
                    });
                    ui.label(r.name()).on_hover_text(r.file.display().to_string());
                    ui.label(format!("{:.1} × {:.1}", size.x, size.y));
                    ui.label(crate::i18n::units::shown(format!("{:.2} mm", r.plate.thickness)));
                    if ui.add_enabled(!busy, egui::Button::new("✕").small()).on_hover_text(t!("plasma.nest.remove")).clicked() {
                        remove = Some(i);
                    }
                    ui.end_row();
                }
            });
        });
        if w.rows.is_empty() {
            ui.label(egui::RichText::new(t!("plasma.nest.empty")).weak());
        }
        if let Some(i) = remove {
            w.rows.remove(i);
            w.result = None;
        }
        ui.horizontal(|ui| {
            if ui.add_enabled(!busy, egui::Button::new(t!("plasma.nest.add"))).tip(t!("plasma.nest.add_tip")).clicked() {
                let files = crate::ui::dialogs::pick_plate_files();
                w.read(files, state.dxf_thickness, ctx);
            }
            ui.label(t!("plasma.nest.dxf_thickness")).tip(t!("plasma.nest.dxf_thickness_tip"));
            let r = ui.add_enabled(!busy, egui::DragValue::new(&mut state.dxf_thickness).range(0.1..=100.0).unit(" mm").speed(0.1)).tip(t!("plasma.nest.dxf_thickness_tip"));
            if !r.dragged() && !r.has_focus() && w.dxf_thickness.is_some_and(|t| (t - state.dxf_thickness).abs() > 1e-9) && !busy {
                let mut files: Vec<PathBuf> = w.rows.iter().map(|r| r.file.clone()).filter(|f| is_dxf(f)).collect();
                files.dedup();
                if files.is_empty() {
                    w.dxf_thickness = None;
                }
                w.read(files, state.dxf_thickness, ctx);
            }
        });
        ui.separator();
        egui::Grid::new("plasma_nest_sheet").num_columns(2).spacing([16.0, 6.0]).show(ui, |ui| {
            let mut num = |ui: &mut egui::Ui, tip: &str, v: &mut f64, lo: f64, hi: f64| {
                let r = ui.add_enabled(!busy, egui::DragValue::new(v).range(lo..=hi).unit(" mm").speed(1.0)).tip(tip);
                settled |= r.drag_stopped() || r.lost_focus();
            };
            ui.label(t!("plasma.nest.sheet")).tip(t!("plasma.nest.sheet_tip"));
            ui.horizontal(|ui| {
                num(ui, t!("plasma.nest.sheet_tip"), &mut sheet.width, 20.0, 12_000.0);
                ui.label("×");
                num(ui, t!("plasma.nest.sheet_tip"), &mut sheet.height, 20.0, 6_000.0);
            });
            ui.end_row();
            ui.label(t!("plasma.nest.margin")).tip(t!("plasma.nest.margin_tip"));
            num(ui, t!("plasma.nest.margin_tip"), &mut sheet.margin, 0.0, 200.0);
            ui.end_row();
            ui.label(t!("plasma.nest.turn")).tip(t!("plasma.nest.turn_tip"));
            ui.horizontal(|ui| {
                for step in [nest::ANY_TURN, 90.0, 180.0, 0.0] {
                    let label = match step {
                        0.0 => t!("plasma.nest.no_turn").to_string(),
                        s if s < 0.0 => t!("plasma.nest.any_turn").to_string(),
                        s => format!("{s:.0}°"),
                    };
                    settled |= ui.add_enabled_ui(!busy, |ui| ui.radio_value(&mut sheet.step_deg, step, label).tip(t!("plasma.nest.turn_tip")).changed()).inner;
                }
            });
            ui.end_row();
            ui.label(t!("plasma.nest.share")).tip(t!("plasma.nest.share_tip"));
            settled |= ui.add_enabled(!busy, egui::Checkbox::new(&mut sheet.share, t!("plasma.nest.share_on", kerf = format!("{kerf:.2}")))).tip(t!("plasma.nest.share_tip")).changed();
            ui.end_row();
        });
        ui.label(egui::RichText::new(t!("plasma.nest.gap", gap = format!("{gap:.1}"))).small().weak());
        if sheet != before {
            w.result = None;
        }
        ui.add_space(4.0);
        let mixed = w.mixed();
        if let Some((lo, hi)) = mixed {
            ui.colored_label(egui::Color32::from_rgb(220, 160, 40), t!("plasma.nest.mixed", lo = format!("{lo:.2}"), hi = format!("{hi:.2}")));
        }
        // The layout depends on the kerf: a cut chart line for this sheet first.
        let thick = w.rows.first().filter(|_| mixed.is_none()).map(|r| r.plate.thickness);
        if let Some(m) = thick.and_then(|t| state.cam.tool_library.machine.cutter().thickness_warning(t)) {
            ui.colored_label(egui::Color32::from_rgb(220, 160, 40), format!("⚠ {m} {}", t!("plasma.chart_line_before_nest")));
        }
        // Laid out for another kerf: no longer right.
        if !busy && (w.kerf - kerf).abs() > 1e-9 {
            w.result = None;
        }
        let any = w.rows.iter().any(|r| r.count > 0);
        ui.horizontal(|ui| {
            // The margin, too, leaves the leads room.
            let used = SheetSettings { margin: sheet.margin.max(gap), ..sheet };
            let ready = !busy && any && mixed.is_none();
            let best = egui::Button::new(egui::RichText::new(t!("plasma.nest.optimise")).strong());
            if ui.add_enabled(ready, best).tip(&t!("plasma.nest.optimise_note", s = format!("{SEARCH_SECONDS:.0}"))).clicked() {
                w.start_nesting(used, Search { gap, kerf, seconds: SEARCH_SECONDS }, ctx);
            }
            if ui.add_enabled(ready, egui::Button::new(t!("plasma.nest.run"))).tip(t!("plasma.nest.run_note")).clicked() {
                w.start_nesting(used, Search { gap, kerf, seconds: 0.0 }, ctx);
            }
            if let Some(job) = &w.job {
                ui.spinner();
                if let Job::Nest(_, Some(p)) = job {
                    ui.label(t!("plasma.nest.tried", n = p.tried.load(Relaxed)));
                    if ui.button(t!("plasma.nest.enough")).tip(t!("plasma.nest.enough_tip")).clicked() {
                        p.stop.store(true, Relaxed);
                    }
                    ctx.request_repaint_after(std::time::Duration::from_millis(250));
                }
            }
        });
        if let Some(m) = &w.message {
            ui.colored_label(egui::Color32::from_rgb(230, 90, 80), m);
        }
        let Some((n, used)) = &w.result else { return };
        let left: Vec<String> = n.left.iter().zip(&w.rows).filter(|(k, _)| **k > 0).map(|(k, r)| format!("{k} × {}", r.name())).collect();
        if !left.is_empty() {
            ui.colored_label(egui::Color32::from_rgb(230, 90, 80), t!("plasma.nest.left", list = left.join(", ")));
        }
        if n.sheets.is_empty() {
            return;
        }
        let total = n.sheets.len();
        let (used, placed, shared) = (*used, n.sheets[w.shown.min(total - 1)].clone(), n.shared);
        ui.separator();
        ui.horizontal(|ui| {
            for k in 0..total {
                ui.selectable_value(&mut w.shown, k, t!("plasma.nest.sheet_n", n = k + 1));
            }
        });
        let cut: f64 = placed.iter().map(|p| nest::area(&w.rows[p.part].plate.rings())).sum();
        let fill = format!("{:.0}", cut / (used.width * used.height) * 100.0);
        ui.label(t!("plasma.nest.fill", n = placed.len(), fill = fill));
        if shared > 0.0 {
            ui.colored_label(SHARED, t!("plasma.nest.saved", m = format!("{:.2}", shared / 1000.0)));
        }
        w.draw(ui, w.shown);
        ui.add_space(4.0);
        if ui.add_enabled(!busy, egui::Button::new(t!("plasma.nest.load", n = w.shown + 1))).clicked() {
            w.start_writing(ctx);
        }
        ui.label(egui::RichText::new(t!("plasma.nest.load_note")).small().weak());
    });
    w.open = open;
    state.plasma_nest = w;
    state.cam.tool_library.machine.cutter_mut().sheet = sheet;
    if settled {
        let _ = state.cam.tool_library.save_user_file();
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::DVec3;
    use opencascade::primitives::Shape;

    /// Waits for the window's worker; the sheet, when one was written.
    pub fn wait(w: &mut NestWindow) -> Option<(PathBuf, DVec2, DVec2)> {
        // Long: other tests may hold the CAD kernel.
        for _ in 0..12_000 {
            if let Some(s) = w.poll() {
                return Some(s);
            }
            if w.job.is_none() {
                return None;
            }
            std::thread::sleep(std::time::Duration::from_millis(50));
        }
        panic!("the worker hangs");
    }

    /// Files → list → laid out → one STEP, imported, planned and exported: a
    /// frame and a plate standing on edge that goes into its opening, cut
    /// before it; the sheet is the stock.
    #[test]
    fn a_nested_sheet_is_planned_like_a_part() {
        let dir = tempfile::tempdir().unwrap();
        let frame = dir.path().join("rahmen.step");
        let outer = Shape::box_from_corners(DVec3::ZERO, DVec3::new(300.0, 300.0, 5.0));
        let ring: Shape = outer.subtract(&Shape::box_from_corners(DVec3::new(30.0, 30.0, -1.0), DVec3::new(270.0, 270.0, 6.0))).into();
        Shape::write_all_step(&[ring], &frame).unwrap();
        let plate = dir.path().join("platte.step");
        Shape::write_all_step(&[Shape::box_from_corners(DVec3::new(7.0, 0.0, 0.0), DVec3::new(12.0, 100.0, 80.0))], &plate).unwrap();
        let ctx = egui::Context::default();
        let mut w = NestWindow::default();
        w.read(vec![frame, plate, dir.path().join("fehlt.step")], 5.0, &ctx);
        assert!(wait(&mut w).is_none());
        assert!(w.message.as_ref().is_some_and(|m| m.contains("fehlt.step")), "{:?}", w.message);
        assert_eq!(w.rows.len(), 2);
        assert!(w.rows.iter().all(|r| (r.plate.thickness - 5.0).abs() < 1e-3) && w.mixed().is_none(), "{:?}", w.rows.iter().map(|r| r.plate.thickness).collect::<Vec<_>>());
        assert_eq!((w.rows[0].plate.rings.len(), w.rows[1].plate.rings.len()), (2, 1));
        w.rows[1].count = 3;
        let mut s = AppState::default();
        s.cam.tool_library.machine.process = crate::cam::plasma::MachineProcess::Plasma;
        let gap = s.cam.tool_library.machine.plasma.nest_gap();
        assert!((gap - 5.5).abs() < 1e-9, "room for the 4 mm lead-in: {gap}");
        w.start_nesting(SheetSettings { width: 330.0, height: 330.0, margin: 10.0, step_deg: 90.0, share: false }, Search { gap, kerf: 1.0, seconds: 0.0 }, &ctx);
        wait(&mut w);
        let n = &w.result.as_ref().unwrap().0;
        assert_eq!((n.sheets.len(), n.sheets[0].len(), n.left.clone()), (1, 4, vec![0, 0]));
        w.start_writing(&ctx);
        let (path, size, corner) = wait(&mut w).unwrap_or_else(|| panic!("{:?}", w.message));
        assert!(path.ends_with("rahmen_tafel1.step") && path.is_file());
        s.pending_sheet = Some((path.clone(), size, corner));
        let importer = crate::cad::step_importer::StepImporter::new(crate::cad::kernel::OcctKernel::new());
        let (doc, scene) = importer.import_posed(&path, 0.2, None).unwrap();
        assert_eq!(doc.bodies.len(), 4);
        s.apply_import(doc, scene, None);
        s.stock_from_sheet(&path);
        let (stock, part) = (s.cam.stock_aabb().unwrap(), crate::app::commands::stock_aabb_from_model(&s).unwrap());
        assert!((stock.size() - DVec3::new(330.0, 330.0, 5.0)).length() < 1e-6, "{stock:?}");
        assert!((part.min.truncate() - stock.min.truncate() - corner).length() < 0.02, "{part:?} in {stock:?}");
        for cmd in ["plan.auto", "plan.toolpaths"] {
            crate::app::commands::run(cmd, &mut s, &mut crate::app::commands::CommandCtx::new(&mut crate::app::commands::NativeDialogs, false));
        }
        // Three plates, then the frame: opening, outline.
        let contours: Vec<(bool, f64)> = s
            .cam_engine
            .operation_order
            .iter()
            .filter_map(|o| s.cam_engine.operation(*o))
            .map(|o| {
                let tp = &s.cam.toolpaths[&o.toolpath_id.unwrap_or_else(|| panic!("{}: {:?}", o.name, o.strategy_notes))];
                let x = || tp.points.iter().map(|p| p.position.x);
                (o.plasma_contour.unwrap().hole, x().fold(f64::NEG_INFINITY, f64::max) - x().fold(f64::INFINITY, f64::min))
            })
            .collect();
        assert_eq!(contours.len(), 5, "{}", s.status);
        assert!(contours[..3].iter().all(|c| !c.0 && c.1 < 110.0), "{contours:?}");
        assert!(contours[3].0 && !contours[4].0 && contours[4].1 > 295.0, "{contours:?}");
        // No cut (leads too) into another part's material.
        let g = crate::app::commands::build_program(&mut s, false).unwrap();
        assert_eq!(g.matches("M3 $0 S1").count(), 5);
        // The unit of the milling program does not touch it: always mm.
        s.cam.tool_library.machine.nc_unit = crate::cam::nc_post::NcUnit::Inch;
        // Its first line has the time: the minute may change in between.
        let body = |p: &str| p.split_once('\n').map(|(head, rest)| (head.starts_with("(Teil: "), rest.to_string()));
        let again = crate::app::commands::build_program(&mut s, false).unwrap();
        assert!(body(&g).is_some_and(|b| b.0));
        assert_eq!(body(&again), body(&g));
        // The window with list and result draws, and asks for nothing by
        // itself; changing the sheet drops the result.
        w.open = true;
        s.plasma_nest = w;
        for _ in 0..3 {
            let _ = ctx.run(egui::RawInput::default(), |ctx| assert!(show(ctx, &mut s, false).is_none()));
        }
        assert!(s.plasma_nest.open && s.plasma_nest.result.is_some() && s.plasma_nest.job.is_none());
        let mut w = std::mem::take(&mut s.plasma_nest);
        // The same sheet again: a file of its own.
        w.start_writing(&ctx);
        assert!(wait(&mut w).unwrap().0.ends_with("rahmen_tafel1_2.step"));
    }

    /// Searched for: plates lie a kerf apart, one cutting goes between and
    /// round them after all their holes, and the program cuts less than each
    /// plate round alone. Another kerf afterwards: refused, not cut wrongly.
    #[test]
    fn nested_plates_share_their_cuts_in_the_program() {
        use crate::cam::toolpath::MoveRole;
        let dir = tempfile::tempdir().unwrap();
        let plate = dir.path().join("platte.step");
        let body = Shape::box_from_corners(DVec3::ZERO, DVec3::new(120.0, 60.0, 5.0));
        let body: Shape = body.subtract(&Shape::cylinder(DVec3::new(30.0, 30.0, -1.0), 8.0, DVec3::Z, 8.0)).into();
        Shape::write_all_step(&[body], &plate).unwrap();
        let ctx = egui::Context::default();
        let mut w = NestWindow::default();
        w.read(vec![plate], 5.0, &ctx);
        wait(&mut w);
        w.rows[0].count = 6;
        let mut s = AppState::default();
        s.cam.tool_library.machine.process = crate::cam::plasma::MachineProcess::Plasma;
        let plasma = &s.cam.tool_library.machine.plasma;
        let (gap, kerf) = (plasma.nest_gap(), plasma.material().unwrap().kerf);
        let sheet = SheetSettings { width: 600.0, height: 400.0, ..Default::default() };
        w.start_nesting(sheet, Search { gap, kerf, seconds: 1.0 }, &ctx);
        wait(&mut w);
        let shared = w.result.as_ref().unwrap().0.shared;
        assert!(shared >= 6.0 * 120.0 / 2.0 && !w.shared[0].is_empty(), "{shared}");
        w.start_writing(&ctx);
        let (path, size, corner) = wait(&mut w).unwrap();
        s.pending_sheet = Some((path.clone(), size, corner));
        let importer = crate::cad::step_importer::StepImporter::new(crate::cad::kernel::OcctKernel::new());
        let (doc, scene) = importer.import_posed(&path, 0.2, None).unwrap();
        s.apply_import(doc, scene, None);
        s.stock_from_sheet(&path);
        let run = |s: &mut AppState, cmd: &str| {
            crate::app::commands::run(cmd, s, &mut crate::app::commands::CommandCtx::new(&mut crate::app::commands::NativeDialogs, false));
        };
        run(&mut s, "plan.auto");
        run(&mut s, "plan.toolpaths");
        let ops: Vec<_> = s.cam_engine.operation_order.iter().filter_map(|o| s.cam_engine.operation(*o)).cloned().collect();
        let holes = ops.iter().take_while(|o| o.plasma_contour.unwrap().hole).count();
        assert_eq!(holes, 6, "the holes first");
        // Cut lengths without the holes: the outlines less what is shared,
        // and leads.
        let cut: f64 = ops[holes..]
            .iter()
            .map(|o| {
                let tp = &s.cam.toolpaths[&o.toolpath_id.unwrap_or_else(|| panic!("{}: {:?}", o.name, o.strategy_notes))];
                tp.points.windows(2).filter(|w| w[1].role == MoveRole::Cut).map(|w| w[0].position.distance(w[1].position)).sum::<f64>()
            })
            .sum();
        assert!(cut < 6.0 * 360.0 - shared + 150.0, "{cut}, shared {shared}");
        for o in &ops {
            s.cam.active_toolpath = o.toolpath_id;
            let report = s.cam.scan_active_path_collisions(Some(&s.cam_engine), &s.scene, false).unwrap().clone();
            assert!(report.hits.is_empty(), "{}: {}: {:?}", o.name, report.summary(), report.hits);
        }
        crate::app::commands::build_program(&mut s, false).unwrap();
        // Nothing to warn of: 5 mm plates, the chart line for 5 mm, its kerf.
        assert!(s.error.is_none(), "{:?}", s.error);
        // Another kerf, smaller or larger than laid out for: said when
        // planning, also when the layout's kerf is no longer known (larger).
        for (kerf, known) in [(0.8, true), (1.6, true), (1.6, false)] {
            s.cam.tool_library.machine.plasma.materials[0].kerf = kerf;
            crate::ui::setup_window::library_changed(&mut s);
            s.last_path = Some(path.clone());
            s.sheet_kerf = known.then(|| (path.clone(), 1.0));
            s.error = None;
            run(&mut s, "plan.auto");
            let said = s.error.clone().unwrap_or_default();
            assert!(said.contains(&format!("{kerf:.2} mm")) && s.status.contains('⚠'), "{kerf} {known}: {said}");
        }
        run(&mut s, "plan.auto");
        run(&mut s, "plan.toolpaths");
        // No path at all, the holes' neither: the sheet is laid out again.
        assert!(s.cam_engine.operations.iter().all(|o| o.toolpath_id.is_none()), "{}", s.status);
        assert!(crate::app::commands::build_program(&mut s, false).is_err());
    }
}

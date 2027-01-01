//! Floating tool-library window (own tool table, carried over from the author's solidcraft-cam work).

use crate::i18n::units::UnitField;
use crate::app::state::AppState;
use crate::cam::tool::ToolKind;
use crate::cam::tool_library::{LibraryTool, Material, ToolWork, STANDARD_FROM, shown_number};
use crate::ui::tips::Tip as _;
use eframe::egui;

#[derive(Debug, Clone)]
pub struct ToolTableState {
    pub open: bool,
    /// Opened from an operation dialog: „Auswählen“ hands the picked tool
    /// to that dialog's draft.
    pub pick_for_op: bool,
    /// Tool chosen with „Auswählen“, taken by the operation dialog.
    pub chosen: Option<crate::scene::object_id::ToolId>,
    pub pick: usize,
    /// Kind index when creating a new tool (pick == tools.len()).
    pub new_kind: usize,
    pub material: Material,
    pub edit_number: String,
    pub edit_name: String,
    pub edit_kind: usize,
    pub edit_diameter: f64,
    pub edit_corner: f64,
    pub edit_flutes: u32,
    pub edit_flute_len: f64,
    pub edit_overall: f64,
    /// M45 — l3 (tip → end of the relieved neck), 0 = none.
    pub edit_shoulder_len: f64,
    /// M45 — neck diameter, 0 = none.
    pub edit_shoulder_dia: f64,
    /// M57 — cuts over centre (axial entry in drilling allowed).
    pub edit_center_cutting: bool,
    /// M81 — entry limits (data sheet).
    pub edit_entry_limits: crate::cam::tool::ToolEntryLimits,
    /// Holder name („“ = none), stickout and shank Ø (0 = not set).
    pub edit_holder: String,
    pub edit_stickout: f64,
    pub edit_shank: f64,
    /// Centre drill: pilot length (0 = usual), or none at all.
    pub edit_pilot: f64,
    pub edit_no_pilot: bool,
    /// Fixed spindle speed of the tool, 0 = machine value / from vc.
    pub edit_rpm: f64,
    /// The tool being edited as stored: keeps the fields without an editor
    /// (vendor, product, manufacturer cutting data). `None` = new tool.
    pub edit_base: Option<LibraryTool>,
    pub edit_helix: f64,
    pub edit_tip: f64,
    /// Chamfer mill: tip diameter [mm].
    pub edit_tip_dia: f64,
    /// Thread mill: fixed pitch (0 = single profile) and tooth rows.
    pub edit_thread_pitch: f64,
    pub edit_thread_rows: u32,
    /// Own tool (new ones are), whether it is there, its work material.
    pub edit_own: bool,
    pub edit_available: bool,
    pub edit_work: ToolWork,
    /// Open the tree down to the picked tool in the next frame.
    pub reveal: bool,
    /// Numbers of the tools picked together (Ctrl / Shift); counts only with
    /// the picked one in it ([`selection`]).
    pub selected: std::collections::BTreeSet<u32>,
    /// Words the tree is narrowed to.
    pub search: String,
    /// The typed values could not be taken over: the next click drops them.
    pub drop_edits: bool,
    pub confirm_delete: bool,
    /// Open import selection.
    pub import: Option<ImportState>,
}

impl Default for ToolTableState {
    fn default() -> Self {
        Self {
            open: false,
            pick_for_op: false,
            chosen: None,
            pick: 0,
            new_kind: 1,
            material: Material::Aluminum,
            edit_number: "1".into(),
            edit_name: String::new(),
            edit_kind: 1,
            edit_diameter: 6.0,
            edit_corner: 0.0,
            edit_flutes: 2,
            edit_flute_len: 18.0,
            edit_overall: 46.0,
            edit_shoulder_len: 0.0,
            edit_shoulder_dia: 0.0,
            edit_center_cutting: false,
            edit_entry_limits: Default::default(),
            edit_holder: String::new(),
            edit_stickout: 0.0,
            edit_shank: 0.0,
            edit_pilot: 0.0,
            edit_no_pilot: false,
            edit_rpm: 0.0,
            edit_base: None,
            edit_helix: 30.0,
            edit_tip: 118.0,
            edit_tip_dia: 0.0,
            edit_thread_pitch: 0.0,
            edit_thread_rows: 1,
            edit_own: true,
            edit_available: true,
            edit_work: ToolWork::Any,
            reveal: false,
            selected: Default::default(),
            search: String::new(),
            drop_edits: false,
            confirm_delete: false,
            import: None,
        }
    }
}

/// Selection before an import (nothing is taken over without it).
#[derive(Debug, Clone)]
pub struct ImportState {
    pub path: std::path::PathBuf,
    pub file: crate::cam::tool_library::FusionFile,
    pub selected: std::collections::BTreeSet<usize>,
    pub search: String,
    pub kind: Option<ToolKind>,
    pub dia_min: f64,
    pub dia_max: f64,
    pub with_holders: bool,
    /// After the import: what was not taken over.
    pub report: Option<(String, Vec<(String, String)>)>,
}

impl ImportState {
    pub fn new(path: std::path::PathBuf, file: crate::cam::tool_library::FusionFile) -> Self {
        let dia_max = file.tools.iter().map(|t| t.diameter).fold(1.0, f64::max);
        Self {
            path,
            with_holders: file.holders > 0,
            file,
            selected: Default::default(),
            search: String::new(),
            kind: None,
            dia_min: 0.0,
            dia_max: (dia_max * 100.0).ceil() / 100.0,
            report: None,
        }
    }

    /// Indices matching every word of the search, the kind and the diameter.
    pub fn visible(&self) -> Vec<usize> {
        let words: Vec<String> = self
            .search
            .split_whitespace()
            .map(str::to_lowercase)
            .collect();
        (0..self.file.tools.len())
            .filter(|i| {
                let t = &self.file.tools[*i];
                let text = format!("{} {} {}", t.name, t.vendor, t.product_id).to_lowercase();
                self.kind
                    .is_none_or(|k| t.kind.normalize(t.corner_radius) == k)
                    && t.diameter >= self.dia_min - 1e-9
                    && t.diameter <= self.dia_max + 1e-9
                    && words.iter().all(|w| text.contains(w))
            })
            .collect()
    }
}

/// Runs the import of the selection and leaves the report open.
fn run_import(state: &mut AppState) {
    let Some(mut imp) = state.tool_table.import.take() else {
        return;
    };
    let tools: Vec<_> = imp.selected.iter().map(|i| imp.file.tools[*i].clone()).collect();
    let lib = &mut state.cam.tool_library;
    let mut report = lib.import_tools(&tools);
    let mut text = t!("tool_table.imported", n = report.added, total = tools.len());
    if imp.with_holders {
        match lib.import_fusion_holders_json(&imp.path) {
            Ok((n, bad)) => {
                text.push_str(&t!("tool_table.imported_holders", n = n));
                if bad > 0 {
                    report
                        .refused
                        .push((t!("tool_table.n_holders", n = bad), t!("tool_table.contour_incomplete").into()));
                }
            }
            Err(e) => report.refused.push((t!("tool_table.holder").into(), e)),
        }
    }
    if let Err(e) = state.cam.save_tool_library() {
        report.refused.push((t!("tool_table.library").into(), t!("tool_table.not_saved", error = e)));
    }
    sync_tools(state);
    state.meshes_dirty = true;
    state.tool_table.pick = 0;
    reload_editor(state);
    if !report.refused.is_empty() {
        text.push_str(&t!("tool_table.not_taken", n = report.refused.len()));
    }
    state.status = text.clone();
    imp.selected.clear();
    imp.report = Some((text, report.refused));
    state.tool_table.import = Some(imp);
}

pub(crate) fn show_import(ctx: &egui::Context, state: &mut AppState) {
    let Some(mut imp) = state.tool_table.import.take() else {
        return;
    };
    let mut open = true;
    let (mut go, mut close) = (false, false);
    let id = egui::Id::new("Werkzeuge importieren");
    unfold(ctx, id);
    egui::Window::new(t!("tool_table.import_title"))
        .id(id)
        .collapsible(false)
        .default_size([640.0, 460.0])
        .open(&mut open)
        .show(ctx, |ui| {
            if let Some((text, refused)) = &imp.report {
                ui.strong(text);
                egui::ScrollArea::vertical().max_height(340.0).show_rows(
                    ui,
                    18.0,
                    refused.len(),
                    |ui, rows| {
                        for (name, why) in &refused[rows] {
                            ui.label(format!("{why}: {name}"));
                        }
                    },
                );
                close = crate::ui::chrome::icon_button(ui, "close", t!("common.close")).clicked();
                return;
            }
            let lib = &state.cam.tool_library;
            ui.horizontal(|ui| {
                ui.label(t!("tool_table.search")).tip(t!("tool_table.search_hint"));
                ui.add(egui::TextEdit::singleline(&mut imp.search).desired_width(160.0)).tip(t!("tool_table.search_hint"));
                egui::ComboBox::from_id_salt("tt_import_kind")
                    .selected_text(imp.kind.map_or(t!("tool_table.all_kinds"), |k| k.short_label()))
                    .show_ui(ui, |ui| {
                        ui.selectable_value(&mut imp.kind, None, t!("tool_table.all_kinds"));
                        for k in ToolKind::ALL {
                            ui.selectable_value(&mut imp.kind, Some(k), k.short_label());
                        }
                    })
                    .response
                    .tip(t!("tool_table.import_kind_tip"));
                ui.label("Ø").on_hover_text(t!("tool_table.cutting_dia_hint"));
                ui.add(egui::DragValue::new(&mut imp.dia_min).range(0.0..=200.0).speed(0.1)).tip(t!("tool_table.cutting_dia_hint"));
                ui.label(t!("tool_table.to"));
                ui.add(
                    egui::DragValue::new(&mut imp.dia_max)
                        .range(0.0..=1000.0)
                        .speed(0.1)
                        .unit(" mm"),
                ).on_hover_text(t!("tool_table.cutting_dia_hint"));
            });
            let visible = imp.visible();
            let free = lib.free_slots();
            ui.horizontal(|ui| {
                ui.label(t!(
                    "tool_table.import_counts",
                    shown = visible.len(),
                    total = imp.file.tools.len(),
                    selected = imp.selected.len(),
                    free = free
                ));
                if crate::ui::chrome::icon_button(ui, "select_all", t!("tool_table.select_shown")).tip(t!("tool_table.select_shown_tip")).clicked() {
                    imp.selected.extend(visible.iter().copied());
                }
                if crate::ui::chrome::icon_button(ui, "select_none", t!("tool_table.select_none")).tip(t!("tool_table.select_none_tip")).clicked() {
                    imp.selected.clear();
                }
            });
            for (why, n) in &imp.file.unreadable {
                ui.label(egui::RichText::new(t!("tool_table.unreadable", n = n, why = why)).small().weak());
            }
            if imp.file.holders > 0 {
                ui.checkbox(
                    &mut imp.with_holders,
                    t!("tool_table.import_holders", n = imp.file.holders),
                )
                .tip(t!("tool_table.import_holders_tip"));
            }
            egui::ScrollArea::vertical()
                .max_height(280.0)
                .auto_shrink([false, false])
                .show_rows(ui, 20.0, visible.len(), |ui, rows| {
                    for &i in &visible[rows] {
                        let t = &imp.file.tools[i];
                        let conflict = lib.import_conflict(t);
                        let mut on = imp.selected.contains(&i);
                        let label = format!(
                            "{} Ø{:.3} · {}",
                            t.kind.normalize(t.corner_radius).short_label(),
                            t.diameter,
                            t.name
                        );
                        let label = match &conflict {
                            Some(why) => format!("{label} ({why})"),
                            None => label,
                        };
                        if ui
                            .add_enabled(conflict.is_none() || on, egui::Checkbox::new(&mut on, label))
                            .tip(t!("tool_table.import_one_tip"))
                            .changed()
                        {
                            if on {
                                imp.selected.insert(i);
                            } else {
                                imp.selected.remove(&i);
                            }
                        }
                    }
                });
            if imp.selected.len() > free {
                ui.colored_label(
                    egui::Color32::from_rgb(220, 120, 40),
                    t!("tool_table.too_many", n = imp.selected.len(), free = free),
                );
            }
            let holders = imp.with_holders && imp.file.holders > 0;
            ui.horizontal(|ui| {
                let ok = imp.selected.len() <= free && (!imp.selected.is_empty() || holders);
                go = crate::ui::chrome::icon_button_enabled(ui, ok, "import", t!("tool_table.import")).tip(t!("tool_table.import_go_tip")).clicked();
                close = crate::ui::chrome::icon_button(ui, "close", t!("common.cancel")).clicked();
            });
        });
    if open && !close {
        state.tool_table.import = Some(imp);
        if go {
            run_import(state);
        }
    }
}

/// A section of the table: the tools of a kind; the engraving points, chamfer
/// mills by their shape, have one of their own.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Section {
    kind: ToolKind,
    engraving: bool,
}

impl Section {
    /// [`ToolKind::ALL`], the engraving points behind the chamfer mills.
    fn all() -> impl Iterator<Item = Section> {
        ToolKind::ALL.into_iter().flat_map(|kind| {
            let own = Section { kind, engraving: false };
            std::iter::once(own).chain((kind == ToolKind::ChamferMill).then_some(Section { engraving: true, ..own }))
        })
    }

    fn at(i: usize) -> Option<Section> {
        Self::all().nth(i)
    }

    fn of(t: &LibraryTool) -> Section {
        Section { kind: t.kind.normalize(t.corner_radius), engraving: t.is_engraving_point() }
    }

    fn label(self) -> &'static str {
        if self.engraving { t!("tool_table.engraving_points") } else { self.kind.short_label() }
    }
}

#[cfg(test)]
pub(crate) fn kind_count() -> usize {
    Section::all().count()
}

/// The kind chosen in the editor.
fn kind_at(i: usize) -> Option<ToolKind> {
    Section::at(i).map(|s| s.kind)
}

/// Open the table from an operation dialog: the operation's tool is shown
/// and „Auswählen“ hands the picked one back.
pub fn open_for_op(state: &mut AppState, current: Option<crate::scene::object_id::ToolId>) {
    state.tool_table.open = true;
    state.tool_table.pick_for_op = true;
    state.tool_table.reveal = true;
    state.tool_table.chosen = None;
    if let Some(i) = current.and_then(|id| {
        state.cam.tool_library.tools.iter().position(|t| t.number as u64 == id.0)
    }) {
        state.tool_table.pick = i;
    }
    reload_editor(state);
}

impl ToolTableState {
    pub fn load_from_library(
        &mut self,
        lib: &crate::cam::tool_library::ToolLibrary,
        material: Material,
    ) {
        self.material = material;
        if self.pick < lib.tools.len() {
            let t = &lib.tools[self.pick];
            self.edit_number = shown_number(t.number).to_string();
            self.edit_name = t.name.clone();
            self.edit_kind = Section::all().position(|s| s == Section::of(t)).unwrap_or(1);
            self.edit_diameter = t.diameter;
            self.edit_corner = t.corner_radius;
            self.edit_flutes = t.flutes.max(1);
            self.edit_flute_len = if t.flute_length > 0.05 {
                t.flute_length
            } else {
                t.diameter * 3.0
            };
            self.edit_overall = if t.overall_length > self.edit_flute_len {
                t.overall_length
            } else {
                self.edit_flute_len + 28.0
            };
            self.edit_shoulder_len = t.shoulder_length.max(0.0);
            self.edit_shoulder_dia = t.shoulder_diameter.max(0.0);
            self.edit_center_cutting = t.center_cutting;
            self.edit_entry_limits = t.entry_limits;
            self.edit_holder = t.holder.clone();
            self.edit_stickout = t.stickout;
            self.edit_shank = t.shank_diameter;
            (self.edit_pilot, self.edit_no_pilot) = (t.pilot_length, t.no_pilot);
            self.edit_rpm = t.spindle_rpm.max(0.0);
            self.edit_base = Some(t.clone());
            self.edit_helix = if t.helix_angle_deg > 0.0 {
                t.helix_angle_deg
            } else {
                30.0
            };
            self.edit_tip = if t.tip_angle_deg > 1.0 {
                t.tip_angle_deg
            } else {
                118.0
            };
            self.edit_tip_dia = t.tip_diameter;
            self.edit_thread_pitch = t.thread_pitch;
            self.edit_thread_rows = t.thread_rows.max(1);
            (self.edit_own, self.edit_available, self.edit_work) = (t.own, t.available, t.work_material());
            self.confirm_delete = false;
            self.drop_edits = false;
        } else {
            let section = Section::at(self.new_kind).unwrap_or(Section { kind: ToolKind::EndMill, engraving: false });
            let kind = section.kind;
            let n = lib.free_own(kind, section.engraving, self.edit_work, &[]).unwrap_or(crate::cam::tool_library::MAX_TOOL_NUMBER);
            self.edit_number = n.to_string();
            self.edit_name = format!("{} Ø6", kind.short_label());
            self.edit_kind = self.new_kind;
            self.edit_diameter = 6.0;
            self.edit_corner = 0.0;
            self.edit_flutes = 2;
            self.edit_flute_len = 18.0;
            self.edit_overall = 46.0;
            self.edit_shoulder_len = 0.0;
            self.edit_shoulder_dia = 0.0;
            self.edit_center_cutting = false;
            self.edit_entry_limits = Default::default();
            self.edit_holder = String::new();
            self.edit_stickout = 0.0;
            self.edit_shank = 0.0;
            (self.edit_pilot, self.edit_no_pilot) = (0.0, false);
            self.edit_rpm = 0.0;
            self.edit_base = None;
            self.edit_helix = 30.0;
            self.edit_tip = if kind.is_drill() { 118.0 } else { 0.0 };
            self.edit_tip_dia = 0.0;
            self.edit_thread_pitch = 0.0;
            self.edit_thread_rows = 1;
            // The work material stays the one looked at last.
            (self.edit_own, self.edit_available) = (true, true);
            if section.engraving {
                self.edit_name = format!("{} Ø3.175", section.label());
                (self.edit_diameter, self.edit_tip, self.edit_tip_dia) = (3.175, 30.0, 0.2);
                (self.edit_flutes, self.edit_flute_len, self.edit_overall) = (1, 5.5, 38.0);
            }
            self.confirm_delete = false;
            self.drop_edits = false;
        }
    }
}

fn reload_editor(state: &mut AppState) {
    let mat = state.cam.library_material;
    let lib = state.cam.tool_library.clone();
    state.tool_table.load_from_library(&lib, mat);
    // A new tool: not the number of a tool the plan cuts with.
    let tt = &mut state.tool_table;
    if tt.pick >= lib.tools.len() && let Some(s) = Section::at(tt.edit_kind) {
        let kept = planned_numbers_of(&state.cam_engine, &state.clampings);
        if let Some(n) = lib.free_own(s.kind, s.engraving, tt.edit_work, &kept) {
            state.tool_table.edit_number = n.to_string();
        }
    }
}

/// Tool numbers of the plan, in every clamping.
fn planned_numbers(state: &AppState) -> Vec<u32> {
    planned_numbers_of(&state.cam_engine, &state.clampings)
}

fn planned_numbers_of(engine: &crate::cam::engine::CamEngine, clampings: &[crate::cam::project::Clamping]) -> Vec<u32> {
    let parked = clampings.iter().filter_map(|c| c.project.as_ref()?.cam_plan.as_ref()).flat_map(|p| &p.operations);
    engine.operations.iter().chain(parked).filter_map(|o| u32::try_from(o.tool_id?.0).ok()).collect()
}

/// „Auswählen“ on a standard tool: the plan takes only own tools, so it is
/// the own one like it, or a new copy.
fn own_for_plan(state: &mut AppState, number: u32) -> Option<u32> {
    let lib = &mut state.cam.tool_library;
    let t = lib.find(number)?.clone();
    if !t.of_catalog() || !lib.has_own() {
        return Some(number);
    }
    if let Some(o) = lib.own_twin(&t) {
        return Some(o.number);
    }
    match lib.copy_to_own(number) {
        Ok(n) => {
            state.status = match state.cam.save_tool_library() {
                Ok(()) => t!("tool_table.copied", from = shown_number(number), to = n),
                Err(e) => t!("tool_table.not_saved", error = e),
            };
            sync_tools(state);
            Some(n)
        }
        Err(e) => {
            state.status = e;
            None
        }
    }
}

/// Up to 2026-12-31 the windows could be folded to their title bar, and that
/// was kept: without the button for it such a one would never open again.
fn unfold(ctx: &egui::Context, window: egui::Id) {
    if let Some(mut c) = egui::collapsing_header::CollapsingState::load(ctx, window.with("collapsing"))
        && !c.is_open()
    {
        c.set_open(true);
        c.store(ctx);
    }
}

pub fn show(ctx: &egui::Context, state: &mut AppState) {
    if !state.tool_table.open {
        return;
    }
    let mut open = state.tool_table.open;
    // Between the title bar and the status bar; the height is free (the
    // tree and the editor scroll).
    let screen = ctx.screen_rect();
    let bounds = egui::Rect::from_min_max(
        egui::pos2(screen.left(), screen.top() + crate::ui::theme::metrics::APP_BAR),
        egui::pos2(screen.right(), screen.bottom() - crate::ui::theme::metrics::STATUS),
    );
    // First opening centred in the app window (egui keeps the position the
    // user moves it to afterwards).
    let size = egui::vec2(1150.0, 560.0_f32.min(bounds.height() - 40.0));
    #[cfg(test)]
    let size = egui::vec2(size.x, crate::ui::tips::audit::height(size.y));
    let id = egui::Id::new("Werkzeugtabelle");
    unfold(ctx, id);
    egui::Window::new(t!("tool_table.title"))
        .id(id)
        .collapsible(false)
        .default_size(size)
        .default_pos(bounds.center() - size * 0.5)
        .min_width(960.0)
        .min_height(360.0)
        .max_height(bounds.height() - 40.0)
        .resizable(true)
        .constrain_to(bounds)
        .open(&mut open)
        .show(ctx, |ui| {
            paint_panel(ui, state);
        });
    show_import(ctx, state);
    // Closed by its X or from inside („Auswählen“).
    state.tool_table.open &= open;
    if !state.tool_table.open || state.op_dialog.is_none() {
        state.tool_table.pick_for_op = false;
    }
}

/// Where the width of the tree is kept (also over a restart).
const TREE_WIDTH: &str = "tt_tree_width";
const TREE_MIN_W: f32 = 160.0;
/// The editor scrolls sideways below its full width.
const EDITOR_MIN_W: f32 = 320.0;

/// The line between tree and editor: dragged, it shares out the width; a
/// double click puts it back.
fn split_line(ui: &mut egui::Ui, id: egui::Id, height: f32, tree_w: f32) {
    let (rect, r) = ui.allocate_exact_size(egui::vec2(8.0, height), egui::Sense::click_and_drag());
    let r = r.on_hover_text(t!("tool_table.split_hint"));
    let hot = r.hovered() || r.dragged();
    if hot {
        ui.ctx().set_cursor_icon(egui::CursorIcon::ResizeHorizontal);
    }
    let stroke = if hot { ui.visuals().widgets.hovered.fg_stroke } else { ui.visuals().widgets.noninteractive.bg_stroke };
    ui.painter().vline(rect.center().x, rect.y_range(), stroke);
    if r.double_clicked() {
        ui.data_mut(|d| d.remove::<f32>(id));
    } else if r.dragged() {
        // (Asked for before: inside `data_mut` it would wait for itself.)
        let dx = r.drag_delta().x;
        if dx != 0.0 {
            ui.data_mut(|d| d.insert_persisted(id, tree_w + dx));
        }
    }
}

fn paint_panel(ui: &mut egui::Ui, state: &mut AppState) {
    // Machine header
    ui.horizontal(|ui| {
        ui.label(t!("tool_table.machine")).on_hover_text(t!("tool_table.machine_hint"));
        ui.add(
            egui::TextEdit::singleline(&mut state.cam.tool_library.machine.name)
                .desired_width(120.0),
        ).on_hover_text(t!("tool_table.machine_hint"));
        ui.label("min").on_hover_text(t!("tool_table.rpm_min_hint"));
        ui.add(
            egui::DragValue::new(&mut state.cam.tool_library.machine.spindle_rpm_min)
                .range(100.0..=60_000.0)
                .suffix(t!("tool_table.rpm_suffix")),
        ).on_hover_text(t!("tool_table.rpm_min_hint"));
        ui.label("max").on_hover_text(t!("tool_table.rpm_max_hint"));
        ui.add(
            egui::DragValue::new(&mut state.cam.tool_library.machine.spindle_rpm_max)
                .range(100.0..=60_000.0)
                .suffix(t!("tool_table.rpm_suffix")),
        ).on_hover_text(t!("tool_table.rpm_max_hint"));
        ui.label(t!("tool_table.spin_up"))
            .on_hover_text(t!("tool_table.spin_up_hint"));
        ui.add(
            egui::DragValue::new(&mut state.cam.tool_library.machine.spindle_start_s)
                .range(0.0..=60.0)
                .speed(0.1)
                .suffix(" s"),
        ).on_hover_text(t!("tool_table.spin_up_hint"));
        let power_tip = t!("tool_table.power_hint");
        ui.label(t!("tool_table.power")).on_hover_text(power_tip);
        ui.add(
            egui::DragValue::new(&mut state.cam.tool_library.machine.spindle_power_kw)
                .range(0.0..=100.0)
                .speed(0.05)
                .suffix(" kW"),
        ).on_hover_text(power_tip);
        let pct_tip = t!("tool_table.stiffness_hint");
        ui.label(t!("tool_table.stiffness")).on_hover_text(pct_tip);
        ui.add(
            egui::DragValue::new(&mut state.cam.tool_library.machine.stiffness_pct)
                .range(1.0..=100.0)
                .suffix(" %"),
        ).on_hover_text(pct_tip);
        // Standard holder (same setting as in the setup window).
        let holder_tip = t!("tool_table.default_holder_hint");
        ui.label(t!("tool_table.holder")).on_hover_text(holder_tip);
        let lib = &mut state.cam.tool_library;
        let before = lib.default_holder.clone();
        egui::ComboBox::from_id_salt("tt_default_holder")
            .width(220.0)
            .selected_text(if lib.default_holder.is_empty() {
                t!("tool_table.no_holder")
            } else {
                lib.default_holder.as_str()
            })
            .show_ui(ui, |ui| {
                ui.selectable_value(&mut lib.default_holder, String::new(), t!("tool_table.no_holder"));
                for name in lib.holder_names() {
                    ui.selectable_value(&mut lib.default_holder, name.clone(), &name);
                }
            })
            .response
            .on_hover_text(holder_tip);
        if state.cam.tool_library.default_holder != before {
            crate::ui::setup_window::library_changed(state);
            state.status = t!("tool_table.default_holder_changed").into();
        }
    });
    ui.separator();

    // Width of the tree: as the user drew the line beside it, else by the
    // window's width.
    let split = egui::Id::new(TREE_WIDTH);
    let all_w = ui.available_width();
    let tree_w = ui
        .data_mut(|d| d.get_persisted::<f32>(split))
        .unwrap_or_else(|| (all_w * 0.26).clamp(TREE_MIN_W, 340.0))
        .clamp(TREE_MIN_W, (all_w - EDITOR_MIN_W).max(TREE_MIN_W));
    let mut do_delete = false;
    let mut do_import = false;
    let mut click = None::<TreeClick>;
    let mut do_apply = false;
    // „Speichern“ = übernehmen und in die Datei schreiben; „Übernehmen“ nur
    // in den Speicher (Sitzung).
    let mut do_save = false;
    let tools_snapshot = state.cam.tool_library.tools.clone();
    let picked = selection(state);

    // All table actions in one row below the machine header.
    ui.horizontal(|ui| {
        if crate::ui::chrome::icon_button(ui, "op_add", t!("tool_table.add")).tip(t!("tool_table.add_tip")).clicked() {
            click = Some(TreeClick::New(state.tool_table.edit_work, state.tool_table.new_kind.max(1)));
        }
        let label = if state.tool_table.confirm_delete { t!("tool_table.delete_really", n = picked.len()) } else { t!("common.delete").into() };
        if crate::ui::chrome::icon_button_enabled(ui, !picked.is_empty(), "op_remove", &label).tip(t!("tool_table.delete_tip")).clicked() {
            do_delete = true;
        }
        let label = if picked.len() > 1 { t!("tool_table.copy_n_to_own", n = picked.len()) } else { t!("tool_table.copy_to_own").into() };
        if crate::ui::chrome::icon_button_enabled(ui, !picked.is_empty(), "duplicate", &label)
            .on_hover_text(t!("tool_table.copy_hint"))
            .clicked()
        {
            click = Some(TreeClick::Copy(picked.clone()));
        }
        if crate::ui::chrome::icon_button(ui, "import", t!("tool_table.import_dots")).tip(t!("tool_table.import_tip")).clicked() {
            do_import = true;
        }
        ui.add_space(16.0);
        if crate::ui::chrome::icon_button(ui, "check", t!("common.apply"))
            .on_hover_text(t!("tool_table.apply_hint"))
            .clicked()
        {
            do_apply = true;
        }
        if crate::ui::chrome::icon_button(ui, "save", t!("common.save"))
            .on_hover_text(t!("tool_table.save_hint"))
            .clicked()
        {
            do_apply = true;
            do_save = true;
        }
        // „Auswählen“ (only when opened from an operation dialog): far right.
        ui.allocate_ui_with_layout(
            egui::vec2(ui.available_width(), crate::ui::chrome::ICON_BUTTON_H),
            egui::Layout::right_to_left(egui::Align::Center),
            |ui| {
            if state.tool_table.pick_for_op && state.op_dialog.is_some() {
                let picked = state
                    .cam
                    .tool_library
                    .tools
                    .get(state.tool_table.pick)
                    .filter(|t| t.of_catalog() || state.cam.tools.contains_key(&crate::scene::object_id::ToolId(t.number as u64)))
                    .map(|t| t.number);
                if crate::ui::chrome::icon_button_enabled(ui, picked.is_some(), "tool", t!("tool_table.choose"))
                    .on_hover_text(t!("tool_table.choose_hint"))
                    .clicked()
                {
                    if let Some(n) = picked.and_then(|n| own_for_plan(state, n)) {
                        state.tool_table.chosen = Some(crate::scene::object_id::ToolId(n as u64));
                        state.tool_table.open = false;
                    }
                }
            }
            },
        );
    });
    ui.separator();

    // Full window height: inside `horizontal` the available height is
    // only one row. Exactly the available height: while the window is
    // resized it takes its content's height, so anything less shrank it a
    // few pixels per frame when only the width was dragged (2026-12-18).
    let full_h = ui.available_height().max(200.0);
    ui.horizontal(|ui| {
        ui.allocate_ui_with_layout(
            egui::vec2(tree_w, full_h),
            egui::Layout::top_down(egui::Align::Min),
            |ui| {
                ui.add(
                    egui::TextEdit::singleline(&mut state.tool_table.search)
                        .hint_text(t!("tool_table.search"))
                        .desired_width(tree_w - 12.0),
                )
                .on_hover_text(t!("tool_table.search_hint"));
                let note = if picked.len() > 1 { t!("tool_table.n_picked", n = picked.len()) } else { t!("tool_table.pick_hint").into() };
                ui.add(egui::Label::new(egui::RichText::new(note).small().weak()).truncate()).on_hover_text(t!("tool_table.pick_hint_long"));
                egui::ScrollArea::both()
                    .id_salt("tt_tree")
                    .auto_shrink([false, false])
                    .max_height(ui.available_height())
                    .show(ui, |ui| {
                        let mut tree = Tree {
                            picked: &picked,
                            shown: tools_snapshot.get(state.tool_table.pick),
                            reveal: std::mem::take(&mut state.tool_table.reveal),
                            searching: !state.tool_table.search.trim().is_empty(),
                            order: Vec::new(),
                            click: None,
                        };
                        let words: Vec<String> = state.tool_table.search.split_whitespace().map(str::to_lowercase).collect();
                        let tools: Vec<&LibraryTool> = tools_snapshot.iter().filter(|t| is_found(t, &words)).collect();
                        tree.paint(ui, &tools);
                        if let Some(TreeClick::Range(to)) = tree.click {
                            tree.click = Some(range_click(&tree.order, tree.shown.map(|t| t.number), to));
                        }
                        click = tree.click.or(click.take());
                    });
            },
        );

        split_line(ui, split, full_h, tree_w);

        ui.allocate_ui_with_layout(
            egui::vec2(
                (ui.available_width()).max(200.0),
                full_h,
            ),
            egui::Layout::top_down(egui::Align::Min),
            |ui| {
                egui::ScrollArea::both()
                    .id_salt("tt_editor")
                    .auto_shrink([false, false])
                    .max_height(full_h)
                    .show(ui, |ui| {
                ui.horizontal(|ui| {
                    state.tool_table.material = state.cam.library_material;
                    ui.label(t!("tool_table.material")).on_hover_text(t!("tool_table.material_hint"));
                    ui.label(egui::RichText::new(state.tool_table.material.label()).strong());
                    ui.label(egui::RichText::new(t!("tool_table.material_where")).small().weak());
                });
                ui.separator();
                ui.heading(t!("tool_table.geometry"));
                ui.horizontal_top(|ui| {
                    ui.vertical(|ui| {
                        ui.horizontal(|ui| {
                            ui.label("T").on_hover_text(t!("tool_table.number_hint"));
                            ui.add(
                                egui::TextEdit::singleline(&mut state.tool_table.edit_number)
                                    .desired_width(48.0),
                            ).on_hover_text(t!("tool_table.number_hint"));
                            ui.label(t!("tool_table.name")).on_hover_text(t!("tool_table.name_hint"));
                            ui.add(
                                egui::TextEdit::singleline(&mut state.tool_table.edit_name)
                                    .desired_width(180.0),
                            ).on_hover_text(t!("tool_table.name_hint"));
                        });
                        ui.horizontal(|ui| {
                            ui.label(t!("tool_table.kind")).on_hover_text(t!("tool_table.kind_hint"));
                            egui::ComboBox::from_id_salt("tt_kind")
                                .selected_text(
                                    Section::at(state.tool_table.edit_kind)
                                        .map(|k| k.label())
                                        .unwrap_or("?"),
                                )
                                .show_ui(ui, |ui| {
                                    for (i, k) in Section::all().enumerate() {
                                        ui.selectable_value(
                                            &mut state.tool_table.edit_kind,
                                            i,
                                            k.label(),
                                        );
                                    }
                                })
                                .response
                                .on_hover_text(t!("tool_table.kind_hint"));
                            if state.tool_table.edit_own {
                                ui.checkbox(&mut state.tool_table.edit_available, t!("tool_table.available"))
                                    .on_hover_text(t!("tool_table.available_hint"));
                            } else {
                                ui.label(egui::RichText::new(t!("tool_table.standard")).small().weak());
                            }
                        });
                        ui.horizontal(|ui| {
                            ui.label(t!("tool_table.work")).on_hover_text(t!("tool_table.work_hint"));
                            egui::ComboBox::from_id_salt("tt_work")
                                .selected_text(state.tool_table.edit_work.label())
                                .show_ui(ui, |ui| {
                                    for w in ToolWork::list() {
                                        ui.selectable_value(&mut state.tool_table.edit_work, w, w.label());
                                    }
                                })
                                .response
                                .on_hover_text(t!("tool_table.work_hint"));
                            if ui.button(t!("own_material.open")).on_hover_text(t!("own_material.open_hint")).clicked() {
                                let now = match state.tool_table.edit_work {
                                    ToolWork::Own(id) => Material::Own(id),
                                    _ => state.cam.library_material.base(),
                                };
                                crate::ui::own_materials::open(state, crate::ui::own_materials::For::Tool, now);
                            }
                        });
                        ui.horizontal(|ui| {
                            ui.label("Ø").tip(t!("tool_table.cutting_dia_hint"));
                            ui.add(
                                egui::DragValue::new(&mut state.tool_table.edit_diameter)
                                    .range(0.1..=200.0)
                                    .speed(0.1)
                                    .unit(" mm"),
                            ).tip(t!("tool_table.cutting_dia_hint"));
                            ui.label("RE").on_hover_text(t!("tool_table.corner_hint"));
                            ui.add(
                                egui::DragValue::new(&mut state.tool_table.edit_corner)
                                    .range(0.0..=100.0)
                                    .speed(0.05)
                                    .unit(" mm"),
                            ).on_hover_text(t!("tool_table.corner_hint"));
                            ui.label(t!("tool_table.flutes")).on_hover_text(t!("tool_table.flutes_hint"));
                            ui.add(
                                egui::DragValue::new(&mut state.tool_table.edit_flutes).range(1..=20),
                            ).on_hover_text(t!("tool_table.flutes_hint"));
                        });
                        ui.horizontal(|ui| {
                            ui.label("l2 (LCF)").on_hover_text(t!("tool_table.flute_len_hint"));
                            ui.add(
                                egui::DragValue::new(&mut state.tool_table.edit_flute_len)
                                    .range(0.5..=500.0)
                                    .unit(" mm"),
                            ).on_hover_text(t!("tool_table.flute_len_hint"));
                            ui.label("l1 (OAL)").on_hover_text(t!("tool_table.overall_hint"));
                            ui.add(
                                egui::DragValue::new(&mut state.tool_table.edit_overall)
                                    .range(1.0..=800.0)
                                    .unit(" mm"),
                            ).on_hover_text(t!("tool_table.overall_hint"));
                        });
                        ui.horizontal(|ui| {
                            ui.label("l3").on_hover_text(t!("tool_table.shoulder_hint"));
                            ui.add(
                                egui::DragValue::new(&mut state.tool_table.edit_shoulder_len)
                                    .range(0.0..=800.0)
                                    .unit(" mm"),
                            ).on_hover_text(t!("tool_table.shoulder_hint"));
                            ui.label(t!("tool_table.neck_dia")).on_hover_text(t!("tool_table.neck_dia_hint"));
                            ui.add(
                                egui::DragValue::new(&mut state.tool_table.edit_shoulder_dia)
                                    .range(0.0..=200.0)
                                    .unit(" mm"),
                            ).on_hover_text(t!("tool_table.neck_dia_hint"));
                            if state.tool_table.edit_shoulder_dia <= 0.0 {
                                ui.label(egui::RichText::new(t!("tool_table.eq_shank_dia")).small().weak());
                            }
                        });
                        let is_drill = kind_at(state.tool_table.edit_kind)
                            .is_some_and(|k| k.is_axial());
                        if !is_drill {
                            // M81: entry limits from the manufacturer's data sheet.
                            let opt_field = |ui: &mut egui::Ui, label: &str, v: &mut Option<f64>, def: f64, suffix: &str, range: std::ops::RangeInclusive<f64>, tip: &str| {
                                ui.horizontal(|ui| {
                                    let mut set = v.is_some();
                                    if ui.checkbox(&mut set, label).on_hover_text(tip).changed() {
                                        *v = set.then_some(def);
                                    }
                                    match v.as_mut() {
                                        Some(x) => {
                                            ui.add(egui::DragValue::new(x).range(range).speed(0.1).unit(suffix)).on_hover_text(tip);
                                        }
                                        None => {
                                            ui.label(egui::RichText::new(t!("tool_table.empty_assumed", def = def, suffix = suffix)).small().weak());
                                        }
                                    }
                                }).response.tip(t!("tool_table.kind_hint"));
                            };
                            let el = &mut state.tool_table.edit_entry_limits;
                            opt_field(
                                ui,
                                t!("tool_table.max_ramp"),
                                &mut el.max_ramp_deg,
                                crate::cam::tool::ToolEntryLimits::ASSUMED_MAX_RAMP_DEG,
                                "°",
                                0.1..=45.0,
                                t!("tool_table.max_ramp_hint"),
                            );
                            opt_field(
                                ui,
                                t!("tool_table.helix_min"),
                                &mut el.helix_min_pct,
                                crate::cam::tool::ToolEntryLimits::ASSUMED_HELIX_MIN_PCT,
                                " % Dc",
                                101.0..=400.0,
                                t!("tool_table.helix_min_hint"),
                            );
                            opt_field(
                                ui,
                                t!("tool_table.helix_max"),
                                &mut el.helix_max_pct,
                                200.0,
                                " % Dc",
                                101.0..=1000.0,
                                t!("tool_table.helix_max_hint"),
                            );
                            ui.checkbox(&mut state.tool_table.edit_center_cutting, t!("tool_table.center_cutting"))
                                .on_hover_text(t!("tool_table.center_cutting_hint"));
                        }
                        ui.horizontal(|ui| {
                            ui.label(t!("tool_table.helix")).on_hover_text(t!("tool_table.helix_hint"));
                            ui.add(
                                egui::DragValue::new(&mut state.tool_table.edit_helix)
                                    .range(0.0..=60.0)
                                    .suffix(" °"),
                            ).on_hover_text(t!("tool_table.helix_hint"));
                            let centre = kind_at(state.tool_table.edit_kind) == Some(ToolKind::CenterDrill);
                            if !centre || state.tool_table.edit_no_pilot {
                                ui.label(t!("tool_table.tip")).on_hover_text(t!("tool_table.tip_hint"));
                                ui.add(
                                    egui::DragValue::new(&mut state.tool_table.edit_tip)
                                        .range(0.0..=150.0)
                                        .suffix(" °"),
                                ).on_hover_text(t!("tool_table.tip_hint"));
                            }
                            if centre {
                                if !state.tool_table.edit_no_pilot {
                                    ui.label(t!("tool_table.pilot")).on_hover_text(t!("tool_table.pilot_hint"));
                                    let usual = crate::cam::tool::CentreForm::usual(state.tool_table.edit_diameter).0;
                                    ui.add(
                                        egui::DragValue::new(&mut state.tool_table.edit_pilot)
                                            .speed(0.05)
                                            .range(0.0..=50.0)
                                            .unit(" mm"),
                                    ).on_hover_text(t!("tool_table.pilot_hint"));
                                    if state.tool_table.edit_pilot <= 0.0 {
                                        let usual = crate::i18n::units::shown(format!("({usual:.1} mm)"));
                                        ui.label(egui::RichText::new(usual).weak()).on_hover_text(t!("tool_table.pilot_hint"));
                                    }
                                }
                                ui.checkbox(&mut state.tool_table.edit_no_pilot, t!("tool_table.no_pilot")).on_hover_text(t!("tool_table.no_pilot_hint"));
                            }
                            if kind_at(state.tool_table.edit_kind) == Some(ToolKind::ChamferMill) {
                                let tip = t!("tool_table.tip_dia_hint");
                                ui.label(t!("tool_table.tip_dia")).on_hover_text(tip);
                                ui.add(
                                    egui::DragValue::new(&mut state.tool_table.edit_tip_dia)
                                        .speed(0.05)
                                        .range(0.0..=50.0)
                                        .unit(" mm"),
                                ).on_hover_text(tip);
                            }
                            if kind_at(state.tool_table.edit_kind) == Some(ToolKind::Tap) {
                                let tip = t!("tool_table.tap_pitch_hint");
                                ui.label(t!("tool_table.pitch")).on_hover_text(tip);
                                ui.add(
                                    egui::DragValue::new(&mut state.tool_table.edit_thread_pitch)
                                        .speed(0.01)
                                        .range(0.0..=6.0)
                                        .unit(" mm"),
                                ).on_hover_text(tip);
                            }
                            if kind_at(state.tool_table.edit_kind) == Some(ToolKind::ThreadMill) {
                                let tip = t!("tool_table.thread_hint");
                                ui.label(t!("tool_table.pitch")).on_hover_text(tip);
                                ui.add(
                                    egui::DragValue::new(&mut state.tool_table.edit_thread_pitch)
                                        .speed(0.01)
                                        .range(0.0..=6.0)
                                        .unit(" mm"),
                                ).on_hover_text(tip);
                                ui.label(t!("tool_table.rows")).on_hover_text(tip);
                                ui.add(egui::DragValue::new(&mut state.tool_table.edit_thread_rows).range(1..=40)).on_hover_text(tip);
                            }
                        });
                        ui.horizontal(|ui| {
                            let tip = t!("tool_table.rpm_hint");
                            ui.label(t!("tool_table.rpm")).on_hover_text(tip);
                            ui.add(
                                egui::DragValue::new(&mut state.tool_table.edit_rpm)
                                    .range(0.0..=60_000.0)
                                    .speed(10.0)
                                    .suffix(t!("tool_table.rpm_suffix")),
                            )
                            .on_hover_text(tip);
                            // The speed actually used (clamped, or derived).
                            if let Ok(tool) = build_preview_tool(&state.tool_table) {
                                let n = state
                                    .cam
                                    .tool_library
                                    .derive_cuts(&tool, state.tool_table.material)
                                    .spindle_rpm;
                                ui.label(egui::RichText::new(t!("tool_table.rpm_used", n = format!("{n:.0}"))).small().weak())
                                    .on_hover_text(t!("tool_table.rpm_used_hint"));
                            }
                        });

                        ui.horizontal(|ui| {
                            let tt = &mut state.tool_table;
                            // A holder without these values is not used: mark them.
                            let missing = |text: &str, v: f64, holder: &str| {
                                let t = egui::RichText::new(text);
                                if v <= 0.0 && !holder.is_empty() {
                                    t.color(egui::Color32::from_rgb(230, 60, 50)).strong()
                                } else {
                                    t
                                }
                            };
                            // With a default holder empty values are assumed.
                            let holder = if state.cam.tool_library.default_holder.is_empty() {
                                tt.edit_holder.clone()
                            } else {
                                String::new()
                            };
                            ui.label(missing(t!("tool_table.stickout"), tt.edit_stickout, &holder)).on_hover_text(t!("tool_table.stickout_hint"));
                            ui.add(
                                egui::DragValue::new(&mut tt.edit_stickout)
                                    .range(0.0..=800.0)
                                    .speed(0.1)
                                    .unit(" mm"),
                            ).on_hover_text(t!("tool_table.stickout_hint"));
                            ui.label(missing(t!("tool_table.shank_dia"), tt.edit_shank, &holder)).on_hover_text(t!("tool_table.shank_dia_hint"));
                            ui.add(
                                egui::DragValue::new(&mut tt.edit_shank)
                                    .range(0.0..=200.0)
                                    .speed(0.1)
                                    .unit(" mm"),
                            ).on_hover_text(t!("tool_table.shank_dia_hint"));
                        });
                    });
                    ui.add_space(12.0);
                    let sketch = tool_sketch_of(state);
                    crate::ui::tool_sketch::show(ui, &sketch);
                });
                ui.separator();
                ui.heading(t!("tool_table.holder"));
                if !state.cam.tool_library.default_holder.is_empty() {
                    ui.label(t!(
                        "tool_table.default_holder_all",
                        holder = state.cam.tool_library.default_holder
                    ));
                } else {
                ui.horizontal(|ui| {
                    let tt = &mut state.tool_table;
                    let none = t!("tool_table.no_holder_estimated");
                    egui::ComboBox::from_id_salt("tt_holder")
                        .selected_text(if tt.edit_holder.is_empty() {
                            none
                        } else {
                            tt.edit_holder.as_str()
                        })
                        .show_ui(ui, |ui| {
                            ui.selectable_value(
                                &mut tt.edit_holder,
                                String::new(),
                                none,
                            );
                            for name in state.cam.tool_library.holder_names() {
                                ui.selectable_value(&mut tt.edit_holder, name.clone(), &name);
                            }
                        })
                        .response
                        .tip(t!("tool_table.holder_hint"));
                });
                }

                // Live cuts preview
                let preview = build_preview_tool(&state.tool_table);
                if let Ok(tool) = preview {
                    if let Some(c) = state.cam.tool_library.clamp_length(&tool) {
                        let stick = tool.overall_length - c;
                        ui.label(t!(
                            "tool_table.clamp_length",
                            c = format!("{c:.1}"),
                            l1 = format!("{:.1}", tool.overall_length),
                            stick = format!("{stick:.1}")
                        ))
                        .on_hover_text(t!("tool_table.clamp_length_hint"));
                    }
                    if let Some(note) = state.cam.tool_library.mount_note(&tool) {
                        ui.colored_label(egui::Color32::from_rgb(220, 120, 40), note);
                    }
                    match state.cam.tool_library.mount_of(&tool) {
                        Ok(Some(m)) => {
                            ui.label(t!(
                                "tool_table.collision_holder",
                                d = format!("{:.1}", m.holder_radius() * 2.0),
                                len = format!("{:.1}", m.holder_length()),
                                z0 = format!("{:.1}", m.holder_z0())
                            ));
                            // Catalog holder of a mount whose flange has no source:
                            // a note names the assumption (2026-12-04).
                            if let Some(note) = crate::cam::holder_catalog::find(&m.holder)
                                .and_then(|c| state.cam.tool_library.machine.assumed_flange_note(c.mount))
                            {
                                ui.colored_label(egui::Color32::from_rgb(220, 120, 40), note);
                            }
                        }
                        Ok(None) => {}
                        Err(e) => {
                            ui.colored_label(
                                egui::Color32::from_rgb(220, 120, 40),
                                t!("tool_table.holder_estimated", error = e),
                            );
                        }
                    }
                    let cuts = state
                        .cam
                        .tool_library
                        .derive_cuts(&tool, state.tool_table.material);
                    ui.separator();
                    ui.heading(t!("tool_table.cuts_derived"));
                    ui.label(t!(
                        "tool_table.cuts_line",
                        n = format!("{:.0}", cuts.spindle_rpm),
                        vf = format!("{:.0}", cuts.feed),
                        ap = format!("{:.2}", cuts.stepdown),
                        ae = format!("{:.2}", cuts.stepover),
                        plunge = format!("{:.0}", cuts.plunge)
                    ));
                    if let Some(vc) = &tool.vendor_cuts {
                        if vc.n > 0.0 || vc.vf > 0.0 {
                            ui.label(format!(
                                "Vendor (RO): n={:.0} vf={:.0}  {}",
                                vc.n, vc.vf, vc.material_hint
                            ));
                        }
                    }
                }

                                });
},
        );
    });

    if let Some(c) = click {
        take_click(state, c);
    }

    if do_import {
        // Opens in the app's tools folder (Fusion libraries, 2026-12-18).
        let mut dialog = crate::ui::dialogs::file_dialog()
            .add_filter("Fusion tools", &["json"])
            .set_title(t!("tool_table.import_dialog_title"));
        if let Some(dir) = crate::app::appdata::tools_dir().filter(|d| d.is_dir()) {
            dialog = dialog.set_directory(dir);
        }
        if let Some(path) = dialog.pick_file()
        {
            match crate::cam::tool_library::FusionFile::read(&path) {
                Ok(file) => state.tool_table.import = Some(ImportState::new(path, file)),
                Err(e) => state.status = t!("tool_table.import_failed", error = e),
            }
        }
    }

    if do_delete {
        if state.tool_table.confirm_delete {
            delete_tools(state, &picked);
        } else {
            state.tool_table.confirm_delete = true;
        }
    }

    if do_apply && !do_delete {
        match apply_edits(state) {
            Ok(msg) => {
                state.cam.library_material = state.tool_table.material;
                let saved = if do_save {
                    Some(state.cam.save_tool_library())
                } else {
                    state.cam.tool_library_unsaved = true;
                    None
                };
                sync_tools(state);
                state.meshes_dirty = true;
                reload_editor(state);
                state.status = match saved {
                    None => t!("tool_table.applied_unsaved", msg = msg),
                    Some(Ok(())) => t!("tool_table.table_saved", msg = msg),
                    Some(Err(e)) => t!("tool_table.table_not_saved", msg = msg, error = e),
                };
            }
            Err(e) => state.status = t!("tool_table.tool_error", error = e),
        }
    }
}

/// The downloaded standard table goes into a tool table still as built in
/// (a new installation); one the user changed stays.
pub(crate) fn take_standard(state: &mut AppState) {
    let Some(path) = crate::app::appdata::standard_table() else { return };
    match state.cam.tool_library.take_standard(&path) {
        Ok(None) => {}
        Ok(Some((tools, holders))) => {
            state.status = t!("tool_table.standard_taken", tools = tools, holders = holders);
            crate::ui::setup_window::library_changed(state);
            state.tool_table.pick = 0;
            reload_editor(state);
        }
        Err(e) => state.status = t!("tool_table.tool_error", error = e),
    }
}

/// Sketch data of the tool being edited (stickout of the effective holder).
fn tool_sketch_of(state: &AppState) -> crate::ui::tool_sketch::ToolSketch {
    let tt = &state.tool_table;
    let mount = build_preview_tool(tt)
        .ok()
        .and_then(|t| state.cam.tool_library.mount_of(&t).ok().flatten());
    let stickout = mount.as_ref().map(|m| m.stickout);
    // The picture of a centre drill shows a pilot only where it has one.
    let centre = build_preview_tool(tt).ok().and_then(|t| t.centre_form());
    let shank = if tt.edit_shank > 0.0 { tt.edit_shank } else { mount.map_or(0.0, |m| m.shank_diameter) };
    crate::ui::tool_sketch::ToolSketch {
        kind: kind_at(tt.edit_kind).unwrap_or_default(),
        diameter: tt.edit_diameter,
        corner: tt.edit_corner,
        flute_len: tt.edit_flute_len,
        overall: tt.edit_overall,
        shoulder_len: tt.edit_shoulder_len,
        neck_dia: if tt.edit_shoulder_dia > 0.0 { tt.edit_shoulder_dia } else { shank },
        shank_dia: shank,
        tip_deg: tt.edit_tip,
        helix_deg: tt.edit_helix,
        stickout,
        engraving: Section::at(tt.edit_kind).is_some_and(|s| s.engraving),
        tip_dia: tt.edit_tip_dia,
        pilot_len: centre.map_or(0.0, |c| c.0.length),
    }
}

fn build_preview_tool(tt: &ToolTableState) -> Result<LibraryTool, String> {
    let number: u32 = tt
        .edit_number
        .trim()
        .parse()
        .map_err(|_| t!("tool_table.bad_number").to_string())?;
    // Typed as shown; a standard tool beside own ones stands higher up.
    let high = !tt.edit_own && tt.edit_base.as_ref().is_some_and(|b| b.number > STANDARD_FROM);
    let number = if high { number.saturating_add(STANDARD_FROM) } else { number };
    let kind = kind_at(tt.edit_kind).unwrap_or(ToolKind::EndMill);
    let base = tt.edit_base.as_ref();
    let text = |f: fn(&LibraryTool) -> &String| base.map(|b| f(b).clone()).unwrap_or_default();
    // Manufacturer cutting data belong to one cutter geometry.
    let same_cutter = base.is_some_and(|b| {
        b.kind.normalize(b.corner_radius) == kind.normalize(tt.edit_corner)
            && b.diameter == tt.edit_diameter
            && b.corner_radius == tt.edit_corner
            && b.flutes.max(1) == tt.edit_flutes.max(1)
    });
    Ok(LibraryTool {
        number,
        name: tt.edit_name.clone(),
        kind,
        diameter: tt.edit_diameter,
        corner_radius: tt.edit_corner,
        flutes: tt.edit_flutes.max(1),
        flute_length: tt.edit_flute_len,
        overall_length: tt.edit_overall,
        helix_angle_deg: tt.edit_helix,
        tip_angle_deg: tt.edit_tip,
        tip_diameter: if kind_at(tt.edit_kind) == Some(ToolKind::ChamferMill) { tt.edit_tip_dia.max(0.0) } else { 0.0 },
        thread_pitch: if matches!(kind_at(tt.edit_kind), Some(ToolKind::ThreadMill | ToolKind::Tap)) { tt.edit_thread_pitch.max(0.0) } else { 0.0 },
        thread_rows: if kind_at(tt.edit_kind) == Some(ToolKind::ThreadMill) { tt.edit_thread_rows.max(1) } else { 1 },
        tool_material: text(|b| &b.tool_material),
        vendor: text(|b| &b.vendor),
        description: text(|b| &b.description),
        product_id: text(|b| &b.product_id),
        product_link: text(|b| &b.product_link),
        vendor_cuts: base.filter(|_| same_cutter).and_then(|b| b.vendor_cuts.clone()),
        cuts: None,
        shoulder_length: tt.edit_shoulder_len.max(0.0),
        shoulder_diameter: tt.edit_shoulder_dia.max(0.0),
        center_cutting: tt.edit_center_cutting,
        entry_limits: tt.edit_entry_limits,
        holder: tt.edit_holder.clone(),
        stickout: tt.edit_stickout.max(0.0),
        shank_diameter: tt.edit_shank.max(0.0),
        spindle_rpm: tt.edit_rpm.max(0.0),
        pilot_length: if kind == ToolKind::CenterDrill { tt.edit_pilot.max(0.0) } else { 0.0 },
        no_pilot: kind == ToolKind::CenterDrill && tt.edit_no_pilot,
        engraving: Section::at(tt.edit_kind).filter(|s| s.kind == ToolKind::ChamferMill).map(|s| s.engraving),
        own: tt.edit_own,
        available: tt.edit_available,
        // Only what the name does not say, or what was chosen.
        work: match base {
            Some(b) if b.work_material() == tt.edit_work && b.name == tt.edit_name => b.work,
            _ => Some(tt.edit_work),
        },
    })
}

/// Library → session; the tool of the active path (else the one shown before)
/// stays the one on screen.
pub(crate) fn sync_tools(state: &mut AppState) {
    let _ = state.cam.sync_tools_from_library(&mut state.scene);
    let tool = state.cam.active_toolpath.and_then(|tid| {
        state
            .cam_engine
            .operations
            .iter()
            .find(|o| o.toolpath_id == Some(tid))
            .and_then(|o| o.tool_id)
    });
    // Only a tool of the machine's process (no torch on the mill, no mill
    // under the plasma).
    let plasma = state.cam.is_plasma();
    let fits = |id| {
        state.cam.tools.get(&id).is_some_and(|t| (t.kind == crate::cam::tool::ToolKind::PlasmaTorch) == plasma)
    };
    if let Some(id) = tool.filter(|id| fits(*id)) {
        let _ = state.cam.ensure_tool_scene(&mut state.scene, id);
    }
}

fn apply_edits(state: &mut AppState) -> Result<String, String> {
    let mut tool = build_preview_tool(&state.tool_table)?;
    tool.kind = tool.kind.normalize(tool.corner_radius);
    tool.validate()?;
    let n = tool.number;
    // A new tool or a new number never replaces another tool.
    let was = state.tool_table.edit_base.as_ref().map(|b| b.number).filter(|w| state.cam.tool_library.find(*w).is_some());
    // Operations know their tool by its number.
    if was != Some(n) {
        let planned = |n: u32| state.cam_engine.operations.iter().any(|o| o.tool_id.is_some_and(|t| t.0 == u64::from(n)));
        if let Some(p) = was.into_iter().chain([n]).find(|p| planned(*p)) {
            let p = shown_number(p);
            return Err(t!("tool_table.number_in_plan", n = p));
        }
    }
    let adopted = if tool.own { planned_numbers(state) } else { Vec::new() };
    let mut lib = state.cam.tool_library.clone();
    lib.adopt(&adopted);
    lib.put(tool, was)?;
    state.cam.tool_library = lib;
    state.tool_table.reveal = true;
    // Select the upserted tool
    if let Some(i) = state
        .cam
        .tool_library
        .tools
        .iter()
        .position(|t| t.number == n)
    {
        state.tool_table.pick = i;
    }
    let lib = &state.cam.tool_library;
    let shown = shown_number(n);
    Ok(match lib.find(n).map(|t| lib.mount_of(t)) {
        Some(Err(why)) => t!("tool_table.saved_holder_inactive", n = shown, why = why),
        Some(Ok(Some(m))) => {
            let note = lib
                .find(n)
                .and_then(|t| lib.mount_note(t))
                .map_or(String::new(), |n| format!(" · {n}"));
            t!("tool_table.applied_holder_active", n = shown, holder = m.holder, note = note)
        }
        _ => t!("tool_table.applied", n = shown),
    })
}

/// The tools picked in the tree, by number: several with Ctrl / Shift, else
/// the one shown in the editor.
fn selection(state: &AppState) -> Vec<u32> {
    let tools = &state.cam.tool_library.tools;
    let Some(shown) = tools.get(state.tool_table.pick) else { return Vec::new() };
    let several = &state.tool_table.selected;
    if !several.contains(&shown.number) {
        return vec![shown.number];
    }
    tools.iter().map(|t| t.number).filter(|n| several.contains(n)).collect()
}

/// Shows tool `number` in the editor.
fn show_tool(state: &mut AppState, number: u32) {
    if let Some(i) = state.cam.tool_library.tools.iter().position(|t| t.number == number) {
        state.tool_table.pick = i;
        reload_editor(state);
    }
}

/// The editor holds values the table does not have yet.
fn has_edits(state: &AppState) -> bool {
    let (tt, lib) = (&state.tool_table, &state.cam.tool_library);
    let mut fresh = tt.clone();
    fresh.pick = match &tt.edit_base {
        Some(b) => match lib.tools.iter().position(|t| t.number == b.number) {
            Some(i) => i,
            None => return false,
        },
        None if tt.pick >= lib.tools.len() => lib.tools.len(),
        // Nothing was shown yet.
        None => return false,
    };
    fresh.load_from_library(lib, tt.material);
    build_preview_tool(tt).ok() != build_preview_tool(&fresh).ok()
}

/// Before another tool is shown: what was typed goes into the table. `false`:
/// it does not fit — said, the tool stays; the next click drops it.
fn keep_edits(state: &mut AppState) -> bool {
    if !has_edits(state) || state.tool_table.drop_edits {
        return true;
    }
    match apply_edits(state) {
        Ok(msg) => {
            state.cam.tool_library_unsaved = true;
            sync_tools(state);
            state.meshes_dirty = true;
            reload_editor(state);
            state.status = t!("tool_table.applied_unsaved", msg = msg);
            true
        }
        Err(e) => {
            state.tool_table.drop_edits = true;
            state.status = t!("tool_table.edits_kept_back", error = e);
            false
        }
    }
}

fn take_click(state: &mut AppState, click: TreeClick) {
    let shown = state.cam.tool_library.tools.get(state.tool_table.pick).map(|t| t.number);
    match click {
        TreeClick::Pick(n) => {
            if (shown == Some(n) && state.tool_table.selected.len() < 2) || !keep_edits(state) {
                return;
            }
            state.tool_table.selected = [n].into();
            show_tool(state, n);
        }
        TreeClick::Toggle(n) => {
            let mut set: std::collections::BTreeSet<u32> = selection(state).into_iter().collect();
            if !set.remove(&n) {
                set.insert(n);
            } else if set.is_empty() {
                return;
            }
            let next = if set.contains(&n) { n } else { shown.filter(|s| set.contains(s)).or(set.first().copied()).unwrap_or(n) };
            if shown != Some(next) {
                if !keep_edits(state) {
                    return;
                }
                show_tool(state, next);
            }
            state.tool_table.confirm_delete = false;
            state.tool_table.selected = set;
        }
        TreeClick::Select(set) => {
            let Some(first) = set.first().copied() else { return };
            if !shown.is_some_and(|s| set.contains(&s)) {
                if !keep_edits(state) {
                    return;
                }
                show_tool(state, first);
            }
            state.tool_table.confirm_delete = false;
            state.tool_table.selected = set.into_iter().collect();
        }
        // Turned into `Select` where the order of the tree is known.
        TreeClick::Range(_) => {}
        TreeClick::New(work, kind) => {
            if !keep_edits(state) {
                return;
            }
            state.tool_table.selected.clear();
            state.tool_table.pick = state.cam.tool_library.tools.len();
            state.tool_table.new_kind = kind;
            state.tool_table.edit_work = work;
            reload_editor(state);
        }
        TreeClick::Copy(numbers) => {
            if keep_edits(state) {
                copy_to_own(state, &numbers);
            }
        }
        TreeClick::Available(numbers, on) => set_available(state, &numbers, on),
        TreeClick::Material(id) => {
            let m = id.map_or_else(|| state.cam.library_material.base(), Material::Own);
            crate::ui::own_materials::open(state, crate::ui::own_materials::For::Table, m);
        }
        TreeClick::Delete(numbers) => {
            take_click(state, TreeClick::Select(numbers.clone()));
            // Asked for once more on the button.
            if selection(state) == numbers {
                state.tool_table.confirm_delete = true;
                state.status = t!("tool_table.confirm_delete").into();
            }
        }
    }
}

/// „Nach Eigene kopieren“: the copies are picked, the table saved. Of
/// several, those that are own ones already are left out.
fn copy_to_own(state: &mut AppState, numbers: &[u32]) {
    let planned = planned_numbers(state);
    let lib = &mut state.cam.tool_library;
    // (The first own ones: numbers of the standard tools change.)
    let parted = lib.has_own();
    let adopted = lib.adopt(&planned) > 0;
    let (mut made, mut there, mut why) = (Vec::new(), 0, None);
    for &n in numbers {
        let n = if !parted && lib.has_own() { n + STANDARD_FROM } else { n };
        let Some(t) = lib.find(n) else { continue };
        // (One the plan brought along is there already.)
        if let Some(o) = lib.own_twin(t).filter(|_| adopted).map(|o| o.number) {
            made.push((n, o));
            continue;
        }
        if numbers.len() > 1 {
            if t.kind == ToolKind::PlasmaTorch {
                continue;
            }
            let same = |o: &LibraryTool| o.own && o.name == t.name && o.product_id == t.product_id && o.kind == t.kind && o.diameter == t.diameter;
            if lib.tools.iter().any(same) {
                there += 1;
                continue;
            }
        }
        match lib.copy_to_own(n) {
            Ok(to) => made.push((n, to)),
            Err(e) => {
                why = Some(e);
                break;
            }
        }
    }
    let mut msg = match made[..] {
        [(from, to)] => t!("tool_table.copied", from = shown_number(from), to = to),
        _ => t!("tool_table.copied_n", n = made.len()),
    };
    if there > 0 {
        msg = format!("{msg} · {}", t!("tool_table.already_own", n = there));
    }
    if let Some(e) = why {
        msg = format!("{msg} · {e}");
    }
    if let Some((_, first)) = made.first().copied() {
        if let Err(e) = state.cam.save_tool_library() {
            msg = t!("tool_table.not_saved", error = e);
        }
        sync_tools(state);
        state.meshes_dirty = true;
        state.tool_table.selected = made.iter().map(|m| m.1).collect();
        state.tool_table.reveal = true;
        show_tool(state, first);
    }
    state.status = msg;
}

/// The tick of own tools: whether they are there. Saved at once; what is being
/// typed in the editor stays.
fn set_available(state: &mut AppState, numbers: &[u32], on: bool) {
    let mut set = Vec::new();
    for t in state.cam.tool_library.tools.iter_mut().filter(|t| t.own && numbers.contains(&t.number)) {
        t.available = on;
        set.push(t.number);
    }
    let Some(first) = set.first().copied() else { return };
    if let Some(b) = state.tool_table.edit_base.as_mut().filter(|b| set.contains(&b.number)) {
        b.available = on;
        state.tool_table.edit_available = on;
    }
    state.status = match state.cam.save_tool_library() {
        Err(e) => t!("tool_table.not_saved", error = e),
        Ok(()) if set.len() > 1 && on => t!("tool_table.now_available_n", n = set.len()),
        Ok(()) if set.len() > 1 => t!("tool_table.now_missing_n", n = set.len()),
        Ok(()) if on => t!("tool_table.now_available", n = first),
        Ok(()) => t!("tool_table.now_missing", n = first),
    };
}

/// Removes tools; those an operation of the plan cuts with stay.
fn delete_tools(state: &mut AppState, numbers: &[u32]) {
    let planned = |n: u32| state.cam_engine.operations.iter().any(|o| o.tool_id.is_some_and(|t| t.0 == u64::from(n)));
    let (stay, go): (Vec<u32>, Vec<u32>) = numbers.iter().copied().partition(|n| planned(*n));
    for n in &go {
        let _ = state.cam.tool_library.remove(*n);
    }
    let mut msg = match go[..] {
        [] => String::new(),
        [n] => t!("tool_table.removed", n = shown_number(n)),
        _ => t!("tool_table.removed_n", n = go.len()),
    };
    if !go.is_empty() {
        if let Err(e) = state.cam.save_tool_library() {
            msg = t!("tool_table.not_saved", error = e);
        }
        sync_tools(state);
        state.meshes_dirty = true;
        state.tool_table.selected.clear();
        state.tool_table.pick = 0;
        reload_editor(state);
    }
    if !stay.is_empty() {
        let list = stay.iter().map(|n| format!("T{n}")).collect::<Vec<_>>().join(", ");
        let kept = t!("tool_table.stays_in_plan", list = list);
        msg = if msg.is_empty() { kept } else { format!("{msg} · {kept}") };
    }
    state.tool_table.confirm_delete = false;
    state.status = msg;
}

/// What was clicked in the tree; tools by their numbers.
#[derive(Debug, Clone, PartialEq)]
enum TreeClick {
    Pick(u32),
    /// Ctrl: into the selection or out of it.
    Toggle(u32),
    /// Shift: from the shown one to this.
    Range(u32),
    Select(Vec<u32>),
    New(ToolWork, usize),
    Copy(Vec<u32>),
    Available(Vec<u32>, bool),
    /// The window of the own work materials: at this one, or at a new one.
    Material(Option<u64>),
    Delete(Vec<u32>),
}

/// Shift click: all between, as the tree shows them.
fn range_click(order: &[u32], from: Option<u32>, to: u32) -> TreeClick {
    let at = |n: u32| order.iter().position(|o| *o == n);
    match (from.and_then(at), at(to)) {
        (Some(a), Some(b)) => TreeClick::Select(order[a.min(b)..=a.max(b)].to_vec()),
        _ => TreeClick::Pick(to),
    }
}

/// Every word stands in what the tree says of the tool.
fn is_found(t: &LibraryTool, words: &[String]) -> bool {
    if words.is_empty() {
        return true;
    }
    let d = crate::cam::tool_library::trim_float(t.diameter);
    let text = format!("t{} ø{d} d{d} {} {} {} {} {}", shown_number(t.number), t.name, t.vendor, t.product_id, Section::of(t).label(), t.work_material().label()).to_lowercase();
    words.iter().all(|w| text.contains(w.as_str()))
}

/// Two trees, „Eigene“ and „Standard“: work material, then kind of tool.
/// Only folders with something in them.
struct Tree<'a> {
    picked: &'a [u32],
    /// The tool in the editor.
    shown: Option<&'a LibraryTool>,
    /// Open the folders down to it.
    reveal: bool,
    /// All folders open (apart from how they are without a search).
    searching: bool,
    /// The tools seen, from top to bottom.
    order: Vec<u32>,
    click: Option<TreeClick>,
}

impl Tree<'_> {
    fn folder(
        &mut self,
        ui: &mut egui::Ui,
        title: egui::RichText,
        id: impl std::hash::Hash,
        (own, work): (bool, Option<ToolWork>),
        tools: &[&LibraryTool],
        paint: impl FnOnce(&mut Self, &mut egui::Ui),
    ) {
        let holds = self.shown.is_some_and(|s| tools.iter().any(|t| t.number == s.number));
        let r = egui::CollapsingHeader::new(title)
            // (Closed until opened by hand; "folded": apart from the states kept
            // while folders started open.)
            .id_salt((id, "folded", self.searching))
            .default_open(self.searching)
            .open((self.reveal && holds).then_some(true))
            .show(ui, |ui| paint(self, ui));
        let header = r.header_response.tip(t!("tool_table.folder_tip"));
        if own || !tools.is_empty() {
            header.context_menu(|ui| self.menu(ui, own, work, tools.iter().map(|t| t.number).collect(), true));
        }
    }

    /// Right mouse button: on a folder all in it, on a tool the selection it
    /// belongs to.
    fn menu(&mut self, ui: &mut egui::Ui, own: bool, work: Option<ToolWork>, numbers: Vec<u32>, folder: bool) {
        let n = numbers.len();
        let mut entry = |ui: &mut egui::Ui, text: &str, click: TreeClick| {
            if ui.button(text).clicked() {
                self.click = Some(click);
                ui.close_menu();
            }
        };
        if own {
            if folder {
                entry(ui, t!("tool_table.new_tool"), TreeClick::New(work.unwrap_or(ToolWork::Any), 1));
            }
            entry(ui, t!("tool_table.new_material"), TreeClick::Material(None));
            if let Some(ToolWork::Own(id)) = work {
                entry(ui, t!("tool_table.edit_material"), TreeClick::Material(Some(id)));
            }
            if n == 0 {
                return;
            }
            ui.separator();
        }
        if folder {
            entry(ui, &t!("tool_table.select_n", n = n), TreeClick::Select(numbers.clone()));
        }
        if !own || !folder {
            let text = if n > 1 { t!("tool_table.copy_n_to_own", n = n) } else { t!("tool_table.copy_to_own").into() };
            entry(ui, &text, TreeClick::Copy(numbers.clone()));
        }
        if own {
            entry(ui, t!("tool_table.available"), TreeClick::Available(numbers.clone(), true));
            entry(ui, t!("tool_table.not_available"), TreeClick::Available(numbers.clone(), false));
        }
        entry(ui, &t!("tool_table.delete_n", n = n), TreeClick::Delete(numbers));
    }

    fn paint(&mut self, ui: &mut egui::Ui, tools: &[&LibraryTool]) {
        if self.searching && tools.is_empty() {
            ui.label(egui::RichText::new(t!("tool_table.nothing_found")).weak());
            return;
        }
        for own in [true, false] {
            let of_tree: Vec<&LibraryTool> = tools.iter().copied().filter(|t| t.own == own).collect();
            let title = if own { t!("tool_table.own") } else { t!("tool_table.standard") };
            let title = egui::RichText::new(format!("{title} ({})", of_tree.len())).strong();
            self.folder(ui, title, ("tt_tree", own), (own, None), &of_tree, |tree, ui| {
                if own && of_tree.is_empty() && !tree.searching {
                    ui.label(egui::RichText::new(t!("tool_table.own_empty")).small().weak());
                }
                for work in ToolWork::list() {
                    let of_work: Vec<&LibraryTool> = of_tree.iter().copied().filter(|t| t.work_material() == work).collect();
                    // An own work material shows also while no tool is for it.
                    let made = own && !tree.searching && matches!(work, ToolWork::Own(_));
                    if of_work.is_empty() && !made {
                        continue;
                    }
                    let title = format!("{} ({})", work.label(), of_work.len());
                    tree.folder(ui, title.into(), ("tt_work", own, work), (own, Some(work)), &of_work, |tree, ui| {
                        if of_work.is_empty() && ui.selectable_label(false, t!("tool_table.new")).clicked() {
                            tree.click = Some(TreeClick::New(work, 1));
                        }
                        for (ki, section) in Section::all().enumerate() {
                            let of_kind: Vec<&LibraryTool> = of_work.iter().copied().filter(|t| Section::of(t) == section).collect();
                            if of_kind.is_empty() {
                                continue;
                            }
                            let title = format!("{} ({})", section.label(), of_kind.len());
                            tree.folder(ui, title.into(), ("tt_kind", own, work, ki), (own, Some(work)), &of_kind, |tree, ui| {
                                for tool in &of_kind {
                                    tree.leaf(ui, tool);
                                }
                                if own && ui.selectable_label(false, t!("tool_table.new")).clicked() {
                                    tree.click = Some(TreeClick::New(work, ki));
                                }
                            });
                        }
                    });
                }
            });
        }
    }

    fn leaf(&mut self, ui: &mut egui::Ui, tool: &LibraryTool) {
        let n = tool.number;
        self.order.push(n);
        let selected = self.picked.contains(&n);
        // What is done to one of the selection is done to all of it.
        let with = if selected { self.picked.to_vec() } else { vec![n] };
        ui.horizontal(|ui| {
            if tool.own {
                let mut on = tool.available;
                if ui.checkbox(&mut on, "").on_hover_text(t!("tool_table.available_hint")).changed() {
                    self.click = Some(TreeClick::Available(with.clone(), on));
                }
            }
            let mut text = egui::RichText::new(format!("T{} · Ø{} · {}", shown_number(n), crate::cam::tool_library::trim_float(tool.diameter), tool.name));
            if tool.own && !tool.available {
                text = text.weak();
            }
            let r = ui.selectable_label(selected, text).on_hover_text(&tool.name);
            if self.reveal && self.shown.is_some_and(|s| s.number == n) {
                r.scroll_to_me(Some(egui::Align::Center));
            }
            if r.clicked() {
                let m = ui.input(|i| i.modifiers);
                self.click = Some(if m.shift {
                    TreeClick::Range(n)
                } else if m.command {
                    TreeClick::Toggle(n)
                } else {
                    TreeClick::Pick(n)
                });
            }
            if tool.kind != ToolKind::PlasmaTorch {
                r.context_menu(|ui| self.menu(ui, tool.own, Some(tool.work_material()), with, false));
            }
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cam::tool_library::VendorCuts;

    /// Editing keeps what the editor does not show; manufacturer cutting data go
    /// only with a changed cutter geometry; a new tool inherits nothing.
    #[test]
    fn apply_keeps_vendor_data() {
        let mut s = AppState::new();
        s.cam.tool_library = Default::default();
        s.cam.tool_library.holders.clear();
        let n = s.cam.tool_library.tools[0].number;
        let t = s.cam.tool_library.find_mut(n).unwrap();
        t.tool_material = "carbide".into();
        t.vendor = "V".into();
        t.description = "D".into();
        t.product_id = "P".into();
        t.product_link = "L".into();
        t.vendor_cuts = Some(VendorCuts {
            material_hint: "Al".into(),
            vc: 300.0,
            fz: 0.05,
            n: 10_000.0,
            vf: 1000.0,
            vf_plunge: 300.0,
            vf_ramp: 300.0,
            ramp_angle_deg: 2.0,
        });
        let before = t.clone();
        s.tool_table.pick = 0;
        reload_editor(&mut s);
        apply_edits(&mut s).unwrap();
        let after = s.cam.tool_library.find(n).unwrap().clone();
        assert_eq!(after.vendor_cuts, before.vendor_cuts);

        reload_editor(&mut s);
        s.tool_table.edit_name = "neu".into();
        s.tool_table.edit_stickout = 40.0;
        apply_edits(&mut s).unwrap();
        let t = s.cam.tool_library.find(n).unwrap();
        assert_eq!((t.name.as_str(), t.stickout), ("neu", 40.0));
        assert_eq!(
            [&t.tool_material, &t.vendor, &t.description, &t.product_id, &t.product_link],
            ["carbide", "V", "D", "P", "L"]
        );
        assert_eq!(t.vendor_cuts, before.vendor_cuts);

        reload_editor(&mut s);
        s.tool_table.edit_diameter += 1.0;
        apply_edits(&mut s).unwrap();
        let t = s.cam.tool_library.find(n).unwrap();
        assert!(t.vendor_cuts.is_none());
        assert_eq!(t.vendor, "V");

        s.tool_table.pick = s.cam.tool_library.tools.len();
        reload_editor(&mut s);
        let new = build_preview_tool(&s.tool_table).unwrap();
        assert!(new.vendor.is_empty() && new.product_id.is_empty() && new.vendor_cuts.is_none());
    }

    /// Engraving points stand in a section of their own, also those of tables
    /// from before; what is chosen in the editor stays after saving.
    #[test]
    fn engraving_points_have_their_section() {
        let mut s = AppState::new();
        let in_section = |s: &AppState, i: usize| s.cam.tool_library.tools.iter().filter(|t| Some(Section::of(t)) == Section::at(i)).map(|t| t.number).collect::<Vec<_>>();
        let engraving = Section::all().position(|s| s.engraving).unwrap();
        assert_eq!(kind_at(engraving - 1), Some(ToolKind::ChamferMill));
        assert_eq!(Section::all().count(), ToolKind::ALL.len() + 1);
        let old = |n: u32, flutes: u32| -> LibraryTool {
            serde_json::from_value(serde_json::json!({ "number": n, "own": true, "name": format!("T{n}"), "kind": "chamfer_mill", "diameter": 3.175, "tip_angle_deg": 60.0, "tip_diameter": 0.2, "flutes": flutes })).unwrap()
        };
        s.cam.tool_library.tools = vec![old(82, 1), old(83, 3)];
        assert_eq!((in_section(&s, engraving), in_section(&s, engraving - 1)), (vec![82], vec![83]));
        // A new one from the section.
        s.tool_table.pick = 2;
        s.tool_table.new_kind = engraving;
        reload_editor(&mut s);
        apply_edits(&mut s).unwrap();
        let new = in_section(&s, engraving);
        assert_eq!(new.len(), 2);
        let new = new.into_iter().find(|n| *n != 82).unwrap();
        let t = s.cam.tool_library.find(new).unwrap();
        assert_eq!((t.kind, t.flutes, t.tip_angle_deg, t.tip_diameter), (ToolKind::ChamferMill, 1, 30.0, 0.2));
        // Two flutes: still one. Chosen as a chamfer mill: no more; also saved and read.
        s.tool_table.pick = s.cam.tool_library.tools.iter().position(|t| t.number == 82).unwrap();
        reload_editor(&mut s);
        s.tool_table.edit_flutes = 2;
        apply_edits(&mut s).unwrap();
        assert!(in_section(&s, engraving).contains(&82));
        s.tool_table.edit_flutes = 1;
        s.tool_table.edit_kind = engraving - 1;
        apply_edits(&mut s).unwrap();
        let dir = tempfile::tempdir().unwrap();
        s.cam.tool_library.save_to_path(&dir.path().join("t.json")).unwrap();
        s.cam.tool_library = crate::cam::tool_library::ToolLibrary::load_from_path(&dir.path().join("t.json")).unwrap();
        assert_eq!((in_section(&s, engraving), in_section(&s, engraving - 1)), (vec![new], vec![82, 83]));
    }

    /// The import takes over the selection only, replaces nothing and names
    /// everything left out.
    #[test]
    fn import_selection_and_report() {
        use crate::cam::tool_library::{FusionFile, MAX_TOOLS, ToolLibrary};
        let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("appdata/tools");
        let big = FusionFile::read(&dir.join("tools.json")).unwrap();
        assert_eq!(big.tools.len() + big.unreadable.values().sum::<usize>(), 6746);
        assert_eq!(big.unreadable.get("Art „slot mill“ nicht unterstützt"), Some(&1484));
        // Bull nose mills are read, those with a full radius as ball mills.
        assert_eq!(big.unreadable.len(), 1, "{:?}", big.unreadable);
        assert!(big.tools.iter().all(|t| t.validate().is_ok()));
        assert_eq!(big.holders, 0);

        let mut lib = ToolLibrary::default();
        let before = lib.tools.clone();
        let free = lib.free_slots();
        let r = lib.import_tools(&big.tools[..free + 5]);
        assert_eq!((r.added, r.refused.len()), (free, 5), "{:?}", r.refused);
        assert!(r.refused.iter().all(|(_, w)| w.contains("voll")), "{:?}", r.refused);
        assert_eq!(lib.tools.len(), MAX_TOOLS);
        // A full library survives saving and loading.
        let file = tempfile::tempdir().unwrap();
        let path = file.path().join("t.json");
        lib.save_to_path(&path).unwrap();
        // (JSON may change the last bit of a converted inch value.)
        let back = ToolLibrary::load_from_path(&path).unwrap().tools;
        assert_eq!(back.len(), lib.tools.len());
        for (a, b) in back.iter().zip(&lib.tools) {
            assert_eq!((a.number, &a.name, a.kind), (b.number, &b.name, b.kind));
            assert!((a.diameter - b.diameter).abs() < 1e-9);
            assert!((a.flute_length - b.flute_length).abs() < 1e-9);
        }
        for t in &before {
            assert_eq!(lib.find(t.number), Some(t), "T{} replaced", t.number);
        }
        let r = lib.import_tools(&big.tools[..2]);
        assert_eq!(r.added, 0);
        assert!(r.refused.iter().all(|(_, w)| w.contains("schon vorhanden")));

        let small = FusionFile::read(&dir.join("tools1.json")).unwrap();
        assert_eq!(small.holders, 6);
        let drills: Vec<_> = small.tools.iter().filter(|t| t.kind == ToolKind::Drill).collect();
        assert_eq!(drills.len(), 7);
        assert!(drills.iter().all(|t| t.tip_angle_deg == 118.0));
        let mut imp = ImportState::new(dir.join("tools1.json"), small);
        assert_eq!(imp.visible().len(), imp.file.tools.len());
        imp.search = "kernloch m1".into();
        assert_eq!(imp.visible().len(), 2);
        imp.dia_max = 9.0;
        assert_eq!(imp.visible().len(), 1);
        imp.kind = Some(ToolKind::EndMill);
        assert!(imp.visible().is_empty());
    }

    fn texts(shapes: &[egui::epaint::ClippedShape]) -> Vec<(String, egui::Rect)> {
        fn go(s: &egui::Shape, out: &mut Vec<(String, egui::Rect)>) {
            match s {
                egui::Shape::Text(t) => out.push((t.galley.text().to_string(), t.visual_bounding_rect())),
                egui::Shape::Vec(v) => v.iter().for_each(|x| go(x, out)),
                _ => {}
            }
        }
        let mut out = Vec::new();
        shapes.iter().for_each(|c| go(&c.shape, &mut out));
        out
    }

    /// 2026-12-31: two trees, „Eigene“ and „Standard“, sorted by the work
    /// material and then by kind; a copy goes to the own ones and is seen.
    #[test]
    fn own_and_standard_tools_by_work_material() {
        let mut s = AppState::new();
        s.cam.tool_library =
            crate::cam::tool_library::ToolLibrary::load_from_path(&std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("appdata/standard/cam_tools.json")).unwrap_or_default();
        let lib = &mut s.cam.tool_library;
        let named = |n: u32, name: &str| -> LibraryTool {
            serde_json::from_value(serde_json::json!({ "number": n, "name": name, "kind": "end_mill", "diameter": 6.0 })).unwrap()
        };
        lib.tools = vec![named(1, "Einschneider für Aluminium D6"), named(2, "Fräser für Holz D6"), named(3, "Schaftfräser D6")];
        assert_eq!(lib.tools.iter().map(|t| t.work_material()).collect::<Vec<_>>(), [ToolWork::Aluminum, ToolWork::Wood, ToolWork::Any]);
        assert!(lib.tools.iter().all(|t| !t.own && t.available), "an older table: all standard");
        // Nothing of it in the file until it is set.
        assert!(!serde_json::to_string(&lib.tools[0]).unwrap().contains("available"));

        sync_tools(&mut s);
        copy_to_own(&mut s, &[1]);
        let own: Vec<_> = s.cam.tool_library.tools.iter().filter(|t| t.own).cloned().collect();
        assert_eq!((own.len(), own[0].available), (1, true), "{}", s.status);
        // Each tree counts from T1, the standard ones are not planned with.
        assert_eq!(own[0].number, 1);
        assert_eq!(s.cam.tools.keys().map(|t| t.0).collect::<Vec<_>>(), [1]);
        assert_eq!(s.cam.tool_library.tools.len(), 4, "the standard one stays");
        s.tool_table.open = true;
        let ctx = egui::Context::default();
        ctx.style_mut(|st| st.animation_time = 0.0);
        let screen = egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(1800.0, 1000.0));
        let mut seen = Vec::new();
        for _ in 0..6 {
            s.tool_table.reveal = true;
            let input = egui::RawInput { screen_rect: Some(screen), ..Default::default() };
            seen = texts(&ctx.run(input, |ctx| show(ctx, &mut s)).shapes);
        }
        let y = |t: &str| seen.iter().find(|x| x.0 == t).unwrap_or_else(|| panic!("{t}: {seen:?}")).1.top();
        let kind = format!("{} (1)", ToolKind::EndMill.short_label());
        assert!(y("Eigene (1)") < y("Aluminium (1)") && y("Aluminium (1)") < y(&kind), "{seen:?}");
        let leaf = format!("T{} · Ø6 · Einschneider für Aluminium D6", own[0].number);
        assert!(y(&kind) < y(&leaf) && y(&leaf) < y("Standard (3)"));

        // Chosen for an operation, a standard tool becomes an own one; the
        // one that is an own one already is taken.
        assert_eq!(own_for_plan(&mut s, STANDARD_FROM + 1), Some(1));
        let wood = own_for_plan(&mut s, STANDARD_FROM + 2).unwrap();
        assert!(s.cam.tools.contains_key(&crate::scene::object_id::ToolId(wood as u64)) && wood < 199);
        s.cam.tool_library.remove(wood).unwrap();
        show_tool(&mut s, 1);

        // Its own T number, also one the standard tree has.
        s.tool_table.edit_number = "2".into();
        let msg = apply_edits(&mut s).unwrap();
        let lib = &s.cam.tool_library;
        assert!(lib.find(2).unwrap().own && lib.tools.len() == 4, "{msg}");
        assert_eq!(lib.find(STANDARD_FROM + 2).unwrap().name, "Fräser für Holz D6");
        // Not while an operation cuts with it.
        let mut op = crate::cam::operations::defaults_for_kind(crate::scene::object_id::OperationId(7), crate::scene::object_id::FeatureId(1), crate::cam::OperationKind::PocketMilling);
        op.tool_id = Some(crate::scene::object_id::ToolId(3));
        s.cam_engine.operations.push(op);
        s.tool_table.edit_number = "3".into();
        assert!(apply_edits(&mut s).is_err());
        // Ticked off and saved: read back the same.
        set_available(&mut s, &[2], false);
        assert_eq!(s.cam.tool_library.numbers_at_hand(), Some(Default::default()));
        let dir = tempfile::tempdir().unwrap();
        s.cam.tool_library.save_to_path(&dir.path().join("t.json")).unwrap();
        let back = crate::cam::tool_library::ToolLibrary::load_from_path(&dir.path().join("t.json")).unwrap();
        assert_eq!(back.tools, s.cam.tool_library.tools);
        // The standard one cannot be ticked.
        set_available(&mut s, &[STANDARD_FROM + 1], false);
        assert!(s.cam.tool_library.find(STANDARD_FROM + 1).unwrap().available);
    }

    /// 2026-12-31: several tools at once (Ctrl, Shift, whole folders), what is
    /// typed is not lost, tools of the plan are not deleted.
    #[test]
    fn several_tools_at_once() {
        let mut s = AppState::new();
        let named = |n: u32, name: &str| -> LibraryTool {
            serde_json::from_value(serde_json::json!({ "number": n, "name": name, "kind": "end_mill", "diameter": 6.0 })).unwrap()
        };
        s.cam.tool_library = Default::default();
        s.cam.tool_library.tools = (1..=6).map(|n| named(n, &format!("Fräser {n} für Holz"))).collect();
        sync_tools(&mut s);
        show_tool(&mut s, 1);
        take_click(&mut s, TreeClick::Pick(2));
        assert_eq!(selection(&s), [2]);
        take_click(&mut s, TreeClick::Toggle(4));
        assert_eq!(selection(&s), [2, 4]);
        take_click(&mut s, TreeClick::Toggle(4));
        assert_eq!(selection(&s), [2]);
        take_click(&mut s, range_click(&[1, 2, 3, 4, 5, 6], Some(2), 5));
        assert_eq!(selection(&s), [2, 3, 4, 5]);
        // Copied together, picked, and not a second time.
        let own = |s: &AppState| s.cam.tool_library.tools.iter().filter(|t| t.own).map(|t| t.number).collect::<Vec<_>>();
        let sel = selection(&s);
        take_click(&mut s, TreeClick::Copy(sel));
        assert_eq!((own(&s).len(), selection(&s)), (4, own(&s)), "{}", s.status);
        take_click(&mut s, TreeClick::Copy((1..=6).map(|n| STANDARD_FROM + n).collect()));
        assert_eq!(own(&s).len(), 6, "{}", s.status);
        // One tick for all of them.
        let all = own(&s);
        take_click(&mut s, TreeClick::Available(all.clone(), false));
        assert_eq!(s.cam.tool_library.numbers_at_hand(), Some(Default::default()));

        assert_eq!(all, [1, 2, 3, 4, 5, 6]);

        // Typed, then another tool clicked: taken over.
        take_click(&mut s, TreeClick::Pick(1));
        s.tool_table.edit_stickout = 33.0;
        take_click(&mut s, TreeClick::Pick(2));
        assert_eq!(s.cam.tool_library.find(1).unwrap().stickout, 33.0);
        assert!(s.cam.tool_library_unsaved && selection(&s) == [2]);
        // Impossible: said and kept, a second click drops it.
        s.tool_table.edit_name.clear();
        take_click(&mut s, TreeClick::Pick(3));
        assert_eq!(selection(&s), [2], "{}", s.status);
        take_click(&mut s, TreeClick::Pick(3));
        assert_eq!(selection(&s), [3]);
        assert!(!s.cam.tool_library.find(2).unwrap().name.is_empty());

        // Deleted together, the one of the plan stays.
        let mut op = crate::cam::operations::defaults_for_kind(crate::scene::object_id::OperationId(7), crate::scene::object_id::FeatureId(1), crate::cam::OperationKind::PocketMilling);
        op.tool_id = Some(crate::scene::object_id::ToolId(2));
        s.cam_engine.operations.push(op);
        take_click(&mut s, TreeClick::Delete(vec![1, 2, 3]));
        assert!(s.tool_table.confirm_delete && s.cam.tool_library.find(1).is_some());
        let sel = selection(&s);
        delete_tools(&mut s, &sel);
        assert!(s.cam.tool_library.find(1).is_none() && s.cam.tool_library.find(3).is_none());
        assert!(s.cam.tool_library.find(2).is_some(), "{}", s.status);

        // In the window: search, then Ctrl on two of them.
        s.tool_table.open = true;
        s.tool_table.search = "holz t4".into();
        let ctx = egui::Context::default();
        ctx.style_mut(|st| st.animation_time = 0.0);
        let screen = egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(1800.0, 1000.0));
        let frame = |s: &mut AppState, events: Vec<egui::Event>, modifiers: egui::Modifiers| {
            texts(&ctx.run(egui::RawInput { screen_rect: Some(screen), events, modifiers, ..Default::default() }, |ctx| show(ctx, s)).shapes)
        };
        let mut seen = Vec::new();
        for _ in 0..8 {
            seen = frame(&mut s, vec![], Default::default());
        }
        let leaf = |seen: &[(String, egui::Rect)], n: u32| seen.iter().find(|x| x.0.starts_with(&format!("T{n} · "))).map(|x| x.1.left_center() + egui::vec2(4.0, 0.0));
        assert!(leaf(&seen, 4).is_some() && leaf(&seen, 5).is_none(), "{seen:?}");
        s.tool_table.search = "holz".into();
        s.cam.tool_library.tools.retain(|t| t.own);
        for _ in 0..8 {
            seen = frame(&mut s, vec![], Default::default());
        }
        for (n, modifiers) in [(4, egui::Modifiers::NONE), (6, egui::Modifiers::COMMAND)] {
            let pos = leaf(&seen, n).unwrap_or_else(|| panic!("T{n}: {seen:?}"));
            for pressed in [true, false] {
                let ev = egui::Event::PointerButton { pos, button: egui::PointerButton::Primary, pressed, modifiers };
                frame(&mut s, vec![egui::Event::PointerMoved(pos), ev], modifiers);
            }
        }
        assert_eq!(selection(&s), [4, 6]);
    }

    /// 2027-01-01: the first own tool, with a plan of standard tools there:
    /// the plan keeps its tools, they become own ones under their numbers.
    #[test]
    fn a_plan_keeps_its_tools_when_the_first_own_one_comes() {
        let made = || {
        let mut s = AppState::new();
        s.cam.tool_library = Default::default();
        sync_tools(&mut s);
        let before = s.cam.tool_library.find(3).unwrap().clone();
        let mut op = crate::cam::operations::defaults_for_kind(crate::scene::object_id::OperationId(7), crate::scene::object_id::FeatureId(1), crate::cam::OperationKind::PocketMilling);
        op.tool_id = Some(crate::scene::object_id::ToolId(3));
        s.cam_engine.operations.push(op);
        (s, before)
        };
        for n in [3, 1] {
            let (mut s, before) = made();
            copy_to_own(&mut s, &[n]);
            let lib = &s.cam.tool_library;
            assert_eq!(*lib.find(3).unwrap(), LibraryTool { own: true, ..before.clone() }, "{}", s.status);
            assert_eq!(lib.tools.iter().filter(|t| t.own).count(), if n == 3 { 1 } else { 2 });
            assert!(s.cam.tools.contains_key(&crate::scene::object_id::ToolId(3)));
        }
        // A new one made by hand does not take the plan's number.
        let (mut s, _) = made();
        s.tool_table.pick = s.cam.tool_library.tools.len();
        reload_editor(&mut s);
        assert_eq!(s.tool_table.edit_number, "1");
        apply_edits(&mut s).unwrap();
        assert!(s.cam.tool_library.find(3).unwrap().own && s.cam.tool_library.find(1).unwrap().own);
    }

    #[test]
    fn work_material_from_the_name() {
        for (text, w) in [
            ("VHM-Fräser für Hartholz", Some(ToolWork::Wood)),
            ("303 Stainless Steel", Some(ToolWork::Stainless)),
            ("6061 Aluminum", Some(ToolWork::Aluminum)),
            ("Werkzeugstahl", Some(ToolWork::Steel)),
            ("Alu und Messing", Some(ToolWork::Any)),
            ("Titanium nitride coated, best value", None),
            ("Drill 6", None),
        ] {
            assert_eq!(ToolWork::named_in(text), w, "{text}");
        }
    }

    /// 2027-01-01 (the user): alu in the name is alu whatever else the name
    /// says, the same for the others; what the table says by hand counts first.
    #[test]
    fn a_tool_suits_the_stock_by_its_name() {
        use crate::cam::tool::WorkFit::{General, Meant, Other};
        let base = crate::cam::tool_library::ToolLibrary::default().tools[0].clone();
        let fit = |name: &str, work: Option<ToolWork>, m: Material| {
            LibraryTool { name: name.into(), description: String::new(), work, ..base.clone() }.work_fit(m)
        };
        for (name, work, m, want) in [
            ("VHM-Einschneider für Aluminium (DLC) D6", None, Material::Al7075, Meant),
            ("Alu Schrupper XY-200", None, Material::AluminumCast, Meant),
            ("UniAlu D6", None, Material::Aluminum, Meant),
            ("Fräser für Alu und Messing", None, Material::Aluminum, Meant),
            ("Fräser für Alu und Messing", None, Material::Copper, Meant),
            ("Fräser für Alu und Messing", None, Material::Wood, General),
            ("Fräser für Alu und Messing", Some(ToolWork::Any), Material::Aluminum, Meant),
            ("VHM-Fräser für Holz D6", None, Material::Mdf, Meant),
            ("VHM-Fräser für Holz D6", None, Material::Copper, Other),
            ("End mill 6", None, Material::Copper, General),
            ("End mill 6", Some(ToolWork::Copper), Material::Copper, Meant),
            ("Alu D6", Some(ToolWork::Wood), Material::Aluminum, Other),
            ("Bohrer Schnellarbeitsstahl D6", None, Material::Aluminum, General),
            ("Best value D6", None, Material::Aluminum, General),
        ] {
            assert_eq!(fit(name, work, m), want, "{name} {work:?} in {m:?}");
        }
    }

    #[test]
    fn new_tool_never_replaces_another() {
        let mut s = AppState::new();
        s.cam.tool_library = Default::default();
        let (a, b) = (
            s.cam.tool_library.tools[0].clone(),
            s.cam.tool_library.tools[1].clone(),
        );
        s.tool_table.pick = s.cam.tool_library.tools.len();
        reload_editor(&mut s);
        s.tool_table.edit_number = a.number.to_string();
        // The standard tool of that number stays as it is: each tree has
        // numbers of its own (2027-01-01).
        let n = s.cam.tool_library.tools.len();
        apply_edits(&mut s).unwrap();
        let lib = &s.cam.tool_library;
        assert_eq!(lib.tools.len(), n + 1);
        assert!(lib.find(a.number).unwrap().own);
        assert_eq!(LibraryTool { number: a.number, ..lib.find(STANDARD_FROM + a.number).unwrap().clone() }, a);
        // No other tool does: neither standard nor own.
        s.cam.tool_library.copy_to_own(STANDARD_FROM + b.number).unwrap();
        for own in [false, true] {
            let mut of_tree = s.cam.tool_library.tools.iter().filter(|t| t.own == own).map(|t| t.number);
            let (from, other) = (of_tree.next().unwrap(), of_tree.next().unwrap());
            drop(of_tree);
            let before = s.cam.tool_library.tools.clone();
            s.tool_table.pick = before.iter().position(|t| t.number == from).unwrap();
            reload_editor(&mut s);
            s.tool_table.edit_number = shown_number(other).to_string();
            assert!(apply_edits(&mut s).is_err(), "T{from} → T{other}");
            assert_eq!(s.cam.tool_library.tools, before);
        }
    }

    /// A holder change says whether it counts, keeps the path's tool on screen
    /// with its own holder, and outdates the paths.
    #[test]
    fn holder_change_is_reported_and_shown() {
        use crate::cad::kernel::OcctKernel;
        use crate::cad::step_importer::StepImporter;
        let (doc, scene) = StepImporter::new(OcctKernel::new())
            .import(
                std::path::Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/testdata/island_facing.step")),
                0.2,
            )
            .unwrap();
        let mut s = AppState::new();
        s.cam.tool_library = Default::default();
        s.scene = scene;
        s.document = Some(doc);
        let d = s.document.as_mut().unwrap();
        s.cam_engine.run_recognition(d).unwrap();
        let bb = d.bounding_box;
        s.cam.sync_tools_from_library(&mut s.scene).unwrap();
        s.cam
            .run_gui_plan_pipeline(&mut s.cam_engine, &mut s.scene, bb, true)
            .unwrap();
        let op = s
            .cam_engine
            .operations
            .iter()
            .find(|o| o.toolpath_id.is_some())
            .unwrap()
            .clone();
        s.cam.active_toolpath = op.toolpath_id;
        let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("appdata/tools");
        s.cam
            .tool_library
            .import_fusion_holders_json(&dir.join("holder.json"))
            .unwrap();
        let n = op.tool_id.unwrap().0 as u32;
        let holder = s.cam.tool_library.holders[0].name.clone();
        let apply = |s: &mut AppState, stick: f64, shank: f64| {
            s.tool_table.pick = s
                .cam
                .tool_library
                .tools
                .iter()
                .position(|t| t.number == n)
                .unwrap();
            reload_editor(s);
            s.tool_table.edit_holder = holder.clone();
            s.tool_table.edit_stickout = stick;
            s.tool_table.edit_shank = shank;
            let msg = apply_edits(s).unwrap();
            sync_tools(s);
            assert_eq!(s.cam.active_tool, op.tool_id, "{msg}");
            let drawn: Vec<_> = s
                .scene
                .objects
                .iter()
                .filter(|o| o.kind == crate::scene::ObjectKind::ToolHolder)
                .filter_map(|o| o.bounding_box)
                .collect();
            assert_eq!(drawn.len(), 1);
            (msg, drawn[0].max.x)
        };
        let (msg, r0) = apply(&mut s, 0.0, 0.0);
        assert!(msg.contains("NICHT aktiv: Schaft-Ø fehlt"), "{msg}");
        let (msg, _) = apply(&mut s, 0.0, 12.0);
        assert!(msg.contains("NICHT aktiv: Auskraglänge fehlt"), "{msg}");
        assert_eq!(s.check_path_inputs(), 0);
        let (msg, r1) = apply(&mut s, 50.0, 12.0);
        assert!(msg.contains("aktiv") && !msg.contains("NICHT"), "{msg}");
        assert!(r1 > r0 + 5.0, "holder not redrawn: {r0} → {r1}");
        assert!(s.check_path_inputs() > 0);
        // Without a path the tool shown last stays.
        s.cam.sync_tools_from_library(&mut s.scene).unwrap();
        assert_eq!(s.cam.active_tool, op.tool_id);
    }

    /// 2026-12-18: dragging the window's right edge changes only its width;
    /// the bottom edge still changes the height; at rest the size stays.
    #[test]
    fn resizing_the_width_keeps_the_height() {
        let mut s = AppState::new();
        s.tool_table.open = true;
        let ctx = egui::Context::default();
        ctx.style_mut(|st| st.animation_time = 0.0);
        let screen = egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(1800.0, 1000.0));
        let rect = |ctx: &egui::Context| ctx.memory(|m| m.area_rect(egui::Id::new("Werkzeugtabelle"))).unwrap();
        let frame = |s: &mut AppState, ev: Vec<egui::Event>| {
            let input = egui::RawInput { screen_rect: Some(screen), events: ev, ..Default::default() };
            let _ = ctx.run(input, |ctx| show(ctx, s));
        };
        let button = |p: egui::Pos2, pressed: bool| egui::Event::PointerButton {
            pos: p,
            button: egui::PointerButton::Primary,
            pressed,
            modifiers: Default::default(),
        };
        let drag = |s: &mut AppState, from: egui::Pos2, step: egui::Vec2| {
            frame(s, vec![egui::Event::PointerMoved(from)]);
            frame(s, vec![button(from, true)]);
            for k in 1..=10 {
                frame(s, vec![egui::Event::PointerMoved(from + step * k as f32)]);
            }
            frame(s, vec![button(from + step * 10.0, false)]);
            for _ in 0..5 {
                frame(s, vec![]);
            }
        };
        for _ in 0..8 {
            frame(&mut s, vec![]);
        }
        let r0 = rect(&ctx);
        for _ in 0..8 {
            frame(&mut s, vec![]);
        }
        assert_eq!(rect(&ctx), r0, "at rest");
        // Narrower and wider by the right edge.
        for dx in [-12.0, 12.0] {
            let r = rect(&ctx);
            drag(&mut s, egui::pos2(r.right() - 1.0, r.center().y), egui::vec2(dx, 0.0));
            let r1 = rect(&ctx);
            assert!((r1.width() - r.width()).abs() > 50.0, "width {r:?} → {r1:?}");
            assert!((r1.height() - r.height()).abs() < 0.5, "height {r:?} → {r1:?}");
        }
        // Lower by the bottom edge.
        let r = rect(&ctx);
        drag(&mut s, egui::pos2(r.center().x, r.bottom() - 1.0), egui::vec2(0.0, -10.0));
        let r1 = rect(&ctx);
        assert!(r.height() - r1.height() > 50.0, "height {r:?} → {r1:?}");
        assert!((r1.width() - r.width()).abs() < 0.5, "width {r:?} → {r1:?}");
    }

    /// 2027-01-01: the trees start folded, only „Eigene“ and „Standard“ are
    /// seen; a search opens what it finds, without it they are folded again.
    #[test]
    fn the_trees_start_folded() {
        let mut s = AppState::new();
        s.tool_table.open = true;
        let ctx = egui::Context::default();
        ctx.style_mut(|st| st.animation_time = 0.0);
        let screen = egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(1800.0, 1000.0));
        let seen = |s: &mut AppState| {
            let mut seen = Vec::new();
            for _ in 0..6 {
                seen = texts(&ctx.run(egui::RawInput { screen_rect: Some(screen), ..Default::default() }, |ctx| show(ctx, s)).shapes);
            }
            let folders = seen.iter().filter(|t| t.0.ends_with(')') && ToolWork::ALL.iter().any(|w| t.0.starts_with(&format!("{} (", w.label())))).count();
            let roots = seen.iter().filter(|t| [t!("tool_table.own"), t!("tool_table.standard")].iter().any(|r| t.0.starts_with(&format!("{r} (")))).count();
            (roots, folders, seen.iter().filter(|t| t.0.starts_with('T') && t.0.contains(" · Ø")).count())
        };
        assert_eq!(seen(&mut s), (2, 0, 0));
        s.tool_table.search = "ø6".into();
        let (_, folders, tools) = seen(&mut s);
        assert!(folders > 0 && tools > 0);
        s.tool_table.search.clear();
        assert_eq!(seen(&mut s), (2, 0, 0));
        // Opened for an operation: down to its tool only.
        s.tool_table.reveal = true;
        let (_, folders, tools) = seen(&mut s);
        assert!(folders > 0 && tools > 0);
    }

    /// 2027-01-01: right click under „Eigene“ makes a work material; its folder
    /// stands there before any tool is for it, and nothing else changes.
    #[test]
    fn a_work_material_from_the_tree() {
        use crate::ui::own_materials::For;
        let mut s = AppState::new();
        s.tool_table.open = true;
        s.cam.tool_library.copy_to_own(1).unwrap();
        reload_editor(&mut s);
        let edited = s.tool_table.edit_work;
        take_click(&mut s, TreeClick::Material(None));
        let mut w = s.own_materials.take().unwrap();
        assert!(w.fresh && w.target == For::Table);
        w.draft.name = "Hartgewebe Baum".into();
        let id = s.cam.tool_library.put_own_material(w.draft).unwrap().own_id().unwrap();
        assert_eq!(s.tool_table.edit_work, edited);
        let ctx = egui::Context::default();
        ctx.style_mut(|st| st.animation_time = 0.0);
        let screen = egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(1800.0, 1000.0));
        let root = format!("{} (1)", t!("tool_table.own"));
        let mut events = Vec::new();
        let mut seen = Vec::new();
        for k in 0..8 {
            if k == 3 {
                let at = seen.iter().find(|t: &&(String, egui::Rect)| t.0 == root).unwrap().1.center();
                let button = |pressed| egui::Event::PointerButton { pos: at, button: egui::PointerButton::Primary, pressed, modifiers: Default::default() };
                events = vec![egui::Event::PointerMoved(at), button(true), button(false)];
            }
            let input = egui::RawInput { screen_rect: Some(screen), events: std::mem::take(&mut events), ..Default::default() };
            seen = texts(&ctx.run(input, |ctx| show(ctx, &mut s)).shapes);
        }
        assert!(seen.iter().any(|t| t.0 == "Hartgewebe Baum (0)"), "{:?}", seen.iter().map(|t| &t.0).collect::<Vec<_>>());
        take_click(&mut s, TreeClick::Material(Some(id)));
        assert!(!s.own_materials.take().unwrap().fresh);
        take_click(&mut s, TreeClick::New(ToolWork::Own(id), 1));
        assert_eq!(s.tool_table.edit_work, ToolWork::Own(id));
        s.cam.tool_library.remove_own_material(id);
    }

    /// 2026-12-31: no folding to the title bar; one folded before opens again.
    #[test]
    fn the_window_does_not_fold_to_its_title_bar() {
        let mut s = AppState::new();
        s.tool_table.open = true;
        let ctx = egui::Context::default();
        ctx.style_mut(|st| st.animation_time = 0.0);
        let screen = egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(1800.0, 1000.0));
        let mut now = 0.0;
        let mut frame = |s: &mut AppState, events: Vec<egui::Event>| {
            now += 0.05;
            let input = egui::RawInput { screen_rect: Some(screen), events, time: Some(now), ..Default::default() };
            texts(&ctx.run(input, |ctx| show(ctx, s)).shapes)
        };
        let id = egui::Id::new("Werkzeugtabelle");
        let mut c = egui::collapsing_header::CollapsingState::load_with_default_open(&ctx, id.with("collapsing"), true);
        c.set_open(false);
        c.store(&ctx);
        let mut seen = Vec::new();
        for _ in 0..8 {
            seen = frame(&mut s, vec![]);
        }
        let open = |seen: &[(String, egui::Rect)]| seen.iter().any(|t| t.0 == t!("tool_table.geometry"));
        assert!(open(&seen));
        // A double click on the title: it stays.
        let at = seen.iter().find(|t| t.0 == t!("tool_table.title")).unwrap().1.center();
        for pressed in [true, false, true, false] {
            let click = egui::Event::PointerButton { pos: at, button: egui::PointerButton::Primary, pressed, modifiers: Default::default() };
            frame(&mut s, vec![egui::Event::PointerMoved(at), click]);
        }
        for _ in 0..4 {
            seen = frame(&mut s, vec![]);
        }
        assert!(open(&seen));
    }

    /// 2026-12-31: the line between tree and editor is dragged: one gets
    /// wider, the other narrower, the window stays as it is.
    #[test]
    fn the_line_between_tree_and_editor_is_dragged() {
        let mut s = AppState::new();
        s.tool_table.open = true;
        let ctx = egui::Context::default();
        ctx.style_mut(|st| st.animation_time = 0.0);
        let screen = egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(1800.0, 1000.0));
        let window = |ctx: &egui::Context| ctx.memory(|m| m.area_rect(egui::Id::new("Werkzeugtabelle"))).unwrap();
        let mut now = 0.0;
        let mut frame = |s: &mut AppState, events: Vec<egui::Event>| {
            now += 0.5;
            let input = egui::RawInput { screen_rect: Some(screen), events, time: Some(now), ..Default::default() };
            texts(&ctx.run(input, |ctx| show(ctx, s)).shapes)
        };
        // Left edge of the editor.
        let edge = |seen: &[(String, egui::Rect)]| seen.iter().find(|t| t.0 == t!("tool_table.geometry")).expect("the editor").1.left();
        let mut seen = Vec::new();
        for _ in 0..8 {
            seen = frame(&mut s, vec![]);
        }
        let (size, first) = (window(&ctx), edge(&seen));
        let mut at = first;
        for (by, moved) in [(150.0, 150.0), (-220.0, -220.0), (2000.0, f32::NAN)] {
            // The line lies just left of the editor.
            let from = egui::pos2(at - 12.0, size.center().y);
            let button = |pos, pressed| egui::Event::PointerButton { pos, button: egui::PointerButton::Primary, pressed, modifiers: Default::default() };
            frame(&mut s, vec![egui::Event::PointerMoved(from)]);
            frame(&mut s, vec![button(from, true)]);
            for k in 1..=10 {
                frame(&mut s, vec![egui::Event::PointerMoved(from + egui::vec2(by * k as f32 / 10.0, 0.0))]);
            }
            frame(&mut s, vec![button(from + egui::vec2(by, 0.0), false)]);
            for _ in 0..4 {
                seen = frame(&mut s, vec![]);
            }
            let to = edge(&seen);
            if moved.is_nan() {
                // Never over the whole window: the editor stays in sight.
                assert!(to > at + 200.0 && to < size.right() - EDITOR_MIN_W + 60.0, "{at} → {to}, {size:?}");
            } else {
                assert!((to - at - moved).abs() < 12.0, "by {by}: {at} → {to}");
            }
            assert!((window(&ctx).width() - size.width()).abs() < 1.0, "window {size:?} → {:?}", window(&ctx));
            at = to;
        }
    }

    /// 2026-12-28: „Auswählen“ for an operation hands the tool over and
    /// closes the window (it stayed open).
    #[test]
    fn choosing_a_tool_closes_the_window() {
        let mut s = AppState::new();
        s.cam.sync_tools_from_library(&mut s.scene).unwrap();
        let id = crate::scene::object_id::OperationId(7);
        let op = crate::cam::operations::defaults_for_kind(id, crate::scene::object_id::FeatureId(1), crate::cam::OperationKind::PocketMilling);
        s.cam_engine.operations.push(op);
        assert!(s.open_op_dialog(id));
        let tool = crate::scene::object_id::ToolId(s.cam.tool_library.tools[0].number as u64);
        open_for_op(&mut s, Some(tool));
        let ctx = egui::Context::default();
        let screen = egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(1800.0, 1000.0));
        let frame = |s: &mut AppState, events: Vec<egui::Event>| {
            let input = egui::RawInput { screen_rect: Some(screen), events, ..Default::default() };
            ctx.run(input, |ctx| show(ctx, s))
        };
        for _ in 0..7 {
            frame(&mut s, vec![]);
        }
        fn find(shape: &egui::Shape, text: &str) -> Option<egui::Pos2> {
            match shape {
                egui::Shape::Text(t) if t.galley.text() == text => Some(t.visual_bounding_rect().center()),
                egui::Shape::Vec(v) => v.iter().find_map(|x| find(x, text)),
                _ => None,
            }
        }
        let out = frame(&mut s, vec![]);
        let at = out.shapes.iter().find_map(|c| find(&c.shape, t!("tool_table.choose"))).expect("the button");
        let button = |pressed| egui::Event::PointerButton { pos: at, button: egui::PointerButton::Primary, pressed, modifiers: Default::default() };
        frame(&mut s, vec![egui::Event::PointerMoved(at)]);
        frame(&mut s, vec![button(true)]);
        assert!(s.tool_table.open);
        frame(&mut s, vec![button(false)]);
        assert_eq!(s.tool_table.chosen, Some(tool));
        assert!(!s.tool_table.open && !s.tool_table.pick_for_op);
    }
}

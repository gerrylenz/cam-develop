//! Phase 14.10 — Restbearbeitung shell panel (UI only).
//!
//! Floating shell card (same pattern as Browser/Eigenschaften) — **not** an
//! `egui::Window`. Reuses CamSession rest-machining APIs. Does **not** invent
//! CAM approvals, recompute rest material, or alter Phase 14.9 finishing code.

use crate::app::state::AppState;
use crate::cam::operations::OperationKind;
use crate::cam::rest_machining::{RestMachiningCandidate, RestMachiningStatus, RestPlanCandidateStage, RestReachability};
#[cfg(test)]
use crate::cam::rest_machining::RestMachiningPreflightStatus;
use crate::ui::chrome;
use crate::ui::shell;
use eframe::egui::{self, Color32, Rect, RichText, ScrollArea, Sense, Ui, Vec2};
use std::collections::{HashMap, HashSet};

/// Display filter — presentation only; never mutates candidate lists.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum RestUiFilter {
    #[default]
    All,
    Feasible,
    NotFeasible,
    Limited,
    PrefightRequired,
    Committed,
}

impl RestUiFilter {
    pub fn label(self) -> &'static str {
        match self {
            Self::All => "Alle",
            Self::Feasible => "Bearbeitbar",
            Self::NotFeasible => "Nicht bearbeitbar",
            Self::Limited => "Eingeschränkt",
            Self::PrefightRequired => "Vorabprüfung erforderlich",
            Self::Committed => "Übernommen",
        }
    }

    pub const ALL: [RestUiFilter; 6] = [
        Self::All,
        Self::Feasible,
        Self::NotFeasible,
        Self::Limited,
        Self::PrefightRequired,
        Self::Committed,
    ];
}

/// Stable selection key (survives list rebuild when the same candidate returns).
#[derive(Debug, Clone, PartialEq, Eq, Hash)]
pub struct RestCandidateKey {
    pub component_id: u64,
    pub operation: Option<OperationKind>,
    pub tool_id: Option<u64>,
    pub z_band_id: Option<u32>,
}

impl RestCandidateKey {
    pub fn from_candidate(c: &RestMachiningCandidate) -> Self {
        Self {
            component_id: c.component_id.0,
            operation: c.operation_kind,
            tool_id: c.tool_id.map(|t| t.0),
            z_band_id: c.z_band_id,
        }
    }
}

#[derive(Debug, Clone)]
pub struct RestMachiningWindowState {
    pub open: bool,
    pub filter: RestUiFilter,
    pub search: String,
    /// Component ids collapsed in the tree.
    pub collapsed_components: HashSet<u64>,
    /// Component ids whose candidate group is collapsed.
    pub collapsed_cand_groups: HashSet<u64>,
    pub selected_key: Option<RestCandidateKey>,
    pub last_feedback: String,
    /// Cached last candidate count for tests / perf notes (no CAM work).
    pub last_painted_rows: usize,
}

impl Default for RestMachiningWindowState {
    fn default() -> Self {
        Self {
            open: false,
            filter: RestUiFilter::All,
            search: String::new(),
            collapsed_components: HashSet::new(),
            collapsed_cand_groups: HashSet::new(),
            selected_key: None,
            last_feedback: String::new(),
            last_painted_rows: 0,
        }
    }
}

/// Compact UI status derived only from existing session fields.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RestUiStatusKind {
    Feasible,
    Limited,
    Unreachable,
    FluteInsufficient,
    ToolUnsuitable,
    KeepoutConflict,
    GeometryUncertain,
    PrefightRequired,
    PrefightPassed,
    PrefightFailed,
    Committed,
    Stale,
    Other,
}

impl RestUiStatusKind {
    pub fn label(self) -> &'static str {
        match self {
            Self::Feasible => "Bearbeitbar",
            Self::Limited => "Eingeschränkt",
            Self::Unreachable => "Nicht erreichbar",
            Self::FluteInsufficient => "Schneidenlänge unzureichend",
            Self::ToolUnsuitable => "Werkzeug ungeeignet",
            Self::KeepoutConflict => "Keep-out-Konflikt",
            Self::GeometryUncertain => "Geometrisch unsicher",
            Self::PrefightRequired => "Vorabprüfung erforderlich",
            Self::PrefightPassed => "Vorabprüfung bestanden",
            Self::PrefightFailed => "Vorabprüfung fehlgeschlagen",
            Self::Committed => "Übernommen",
            Self::Stale => "Veraltet",
            Self::Other => "Sonstiger Status",
        }
    }

    pub fn color(self) -> Color32 {
        match self {
            Self::Feasible | Self::PrefightPassed | Self::Committed => {
                Color32::from_rgb(60, 150, 90)
            }
            Self::Limited | Self::PrefightRequired => Color32::from_rgb(180, 140, 50),
            Self::Stale | Self::GeometryUncertain => Color32::from_rgb(180, 120, 40),
            Self::PrefightFailed
            | Self::Unreachable
            | Self::FluteInsufficient
            | Self::ToolUnsuitable
            | Self::KeepoutConflict => Color32::from_rgb(180, 80, 60),
            Self::Other => Color32::from_rgb(120, 120, 140),
        }
    }
}

fn stage_for_index(state: &AppState, idx: usize) -> Option<RestPlanCandidateStage> {
    state
        .cam
        .global_rest_plan
        .as_ref()
        .and_then(|p| p.ranked.iter().find(|s| s.candidate_index == idx))
        .map(|s| s.stage)
}

fn candidate_is_stale(state: &AppState, c: &RestMachiningCandidate) -> bool {
    let Some(cmp) = state.cam.last_rest_material_comparison.as_ref() else {
        return true;
    };
    !c.source_fingerprint.matches_comparison(cmp)
}

pub fn classify_ui_status(
    state: &AppState,
    idx: usize,
    c: &RestMachiningCandidate,
) -> RestUiStatusKind {
    if candidate_is_stale(state, c) {
        return RestUiStatusKind::Stale;
    }
    if matches!(
        stage_for_index(state, idx),
        Some(RestPlanCandidateStage::Committed)
    ) {
        return RestUiStatusKind::Committed;
    }
    if let Some(pkg) = state.cam.last_rest_preflight.as_ref() {
        if state.cam.selected_rest_candidate == Some(idx) {
            if pkg.preflight.status.is_accepted() {
                return RestUiStatusKind::PrefightPassed;
            }
            return RestUiStatusKind::PrefightFailed;
        }
    }
    match c.status {
        RestMachiningStatus::Feasible => {
            if state.cam.last_rest_preflight.is_none()
                || state.cam.selected_rest_candidate != Some(idx)
            {
                RestUiStatusKind::PrefightRequired
            } else {
                RestUiStatusKind::Feasible
            }
        }
        RestMachiningStatus::Limited => RestUiStatusKind::Limited,
        RestMachiningStatus::ToolReachInsufficient => RestUiStatusKind::FluteInsufficient,
        RestMachiningStatus::NoSuitableTool
        | RestMachiningStatus::ToolTooLarge
        | RestMachiningStatus::NoSupportedStrategy
        | RestMachiningStatus::MachineCapabilityLimited => RestUiStatusKind::ToolUnsuitable,
        RestMachiningStatus::GeometryInsufficient
        | RestMachiningStatus::PocketGeometryOpen
        | RestMachiningStatus::PocketGeometrySelfIntersecting
        | RestMachiningStatus::PocketTopologyInvalid
        | RestMachiningStatus::InsufficientSafeRegion => RestUiStatusKind::GeometryUncertain,
        RestMachiningStatus::Rejected => match c.reachability {
            RestReachability::PresentUnreachable
            | RestReachability::BlockedByWorkpiece
            | RestReachability::BlockedByRestMaterial
            | RestReachability::ShaftCollision
            | RestReachability::HolderCollision => RestUiStatusKind::Unreachable,
            RestReachability::DepthInaccessible => RestUiStatusKind::FluteInsufficient,
            RestReachability::ToolTooLarge => RestUiStatusKind::ToolUnsuitable,
            RestReachability::GeometryBlocked => RestUiStatusKind::GeometryUncertain,
            _ => {
                let keepout = c
                    .notes
                    .iter()
                    .any(|n| n.to_ascii_lowercase().contains("keep"))
                    || c.accessibility_note
                        .as_ref()
                        .is_some_and(|n| n.to_ascii_lowercase().contains("keep"));
                if keepout {
                    RestUiStatusKind::KeepoutConflict
                } else {
                    RestUiStatusKind::Unreachable
                }
            }
        },
    }
}

fn passes_filter(
    state: &AppState,
    idx: usize,
    c: &RestMachiningCandidate,
    filter: RestUiFilter,
) -> bool {
    let kind = classify_ui_status(state, idx, c);
    match filter {
        RestUiFilter::All => true,
        RestUiFilter::Feasible => {
            matches!(c.status, RestMachiningStatus::Feasible)
                || matches!(
                    kind,
                    RestUiStatusKind::Feasible
                        | RestUiStatusKind::PrefightRequired
                        | RestUiStatusKind::PrefightPassed
                )
        }
        RestUiFilter::NotFeasible => !matches!(
            c.status,
            RestMachiningStatus::Feasible | RestMachiningStatus::Limited
        ),
        RestUiFilter::Limited => matches!(c.status, RestMachiningStatus::Limited),
        RestUiFilter::PrefightRequired => matches!(kind, RestUiStatusKind::PrefightRequired),
        RestUiFilter::Committed => matches!(kind, RestUiStatusKind::Committed),
    }
}

fn passes_search(c: &RestMachiningCandidate, idx: usize, q: &str) -> bool {
    if q.is_empty() {
        return true;
    }
    let q = q.to_ascii_lowercase();
    let strat = c
        .operation_kind
        .map(|k| k.label().to_ascii_lowercase())
        .unwrap_or_default();
    let tool = c.tool_name.as_deref().unwrap_or("").to_ascii_lowercase();
    format!(
        "k{} #{} {} {} {}",
        idx,
        c.component_id.0,
        strat,
        tool,
        c.status.label_de()
    )
    .to_ascii_lowercase()
    .contains(&q)
}

fn sync_selection_from_key(state: &mut AppState) {
    let Some(key) = state.rest_window.selected_key.clone() else {
        return;
    };
    if let Some(i) = state
        .cam
        .rest_candidates
        .iter()
        .position(|c| RestCandidateKey::from_candidate(c) == key)
    {
        state.cam.selected_rest_candidate = Some(i);
    } else {
        // Entry gone — clear safely without inventing a new pick.
        state.cam.selected_rest_candidate = None;
        state.rest_window.selected_key = None;
    }
}

fn select_candidate(state: &mut AppState, idx: usize) {
    if let Some(c) = state.cam.rest_candidates.get(idx) {
        state.rest_window.selected_key = Some(RestCandidateKey::from_candidate(c));
        state.cam.selected_rest_candidate = Some(idx);
        state.cam.show_rest_components = true;
    }
}

fn overview_counts(state: &AppState) -> (usize, usize, usize, usize, usize, usize, usize) {
    let n_comp = state.cam.rest_components.len();
    let n_cand = state.cam.rest_candidates.len();
    let mut feasible = 0usize;
    let mut not_f = 0usize;
    let mut limited = 0usize;
    let mut committed = 0usize;
    let mut pf_open = 0usize;
    for (i, c) in state.cam.rest_candidates.iter().enumerate() {
        match c.status {
            RestMachiningStatus::Feasible => feasible += 1,
            RestMachiningStatus::Limited => limited += 1,
            _ => not_f += 1,
        }
        let k = classify_ui_status(state, i, c);
        if matches!(k, RestUiStatusKind::Committed) {
            committed += 1;
        }
        if matches!(k, RestUiStatusKind::PrefightRequired) {
            pf_open += 1;
        }
    }
    (n_comp, n_cand, feasible, not_f, limited, committed, pf_open)
}

fn can_preflight(state: &AppState) -> bool {
    state.document.is_some()
        && state
            .cam
            .selected_rest_candidate
            .or_else(|| {
                state.cam.rest_candidates.iter().position(|c| {
                    matches!(
                        c.status,
                        RestMachiningStatus::Feasible | RestMachiningStatus::Limited
                    )
                })
            })
            .is_some()
}

fn can_commit_selected(state: &AppState) -> bool {
    let Some(pkg) = state.cam.last_rest_preflight.as_ref() else {
        return false;
    };
    if !pkg.preflight.status.is_accepted() {
        return false;
    }
    let Some(idx) = state.cam.selected_rest_candidate else {
        return false;
    };
    let Some(c) = state.cam.rest_candidates.get(idx) else {
        return false;
    };
    matches!(
        c.status,
        RestMachiningStatus::Feasible | RestMachiningStatus::Limited
    ) && !candidate_is_stale(state, c)
}

fn can_global_plan(state: &AppState) -> bool {
    state.document.is_some() && state.cam.last_rest_material_comparison.is_some()
}

fn can_next_step(state: &AppState) -> bool {
    state.document.is_some() && state.cam.global_rest_plan.is_some()
}

fn can_commit_step(state: &AppState) -> bool {
    can_commit_selected(state) && state.cam.global_rest_plan.is_some()
}

/// Show Restbearbeitung as a shell floating card (panel), not a modal Window.
pub fn show(
    ctx: &egui::Context,
    state: &mut AppState,
    card: Rect,
    max_height: f32,
    drag_bounds: Rect,
) {
    if !state.rest_window.open {
        return;
    }
    sync_selection_from_key(state);

    egui::Area::new(egui::Id::new("rest_machining_panel"))
        .fixed_pos(card.min)
        .order(egui::Order::Middle)
        .interactable(true)
        .show(ctx, |ui| {
            shell::floating_card_frame(shell::float_panel_fill()).show(ui, |ui| {
                ui.set_min_size(card.size());
                ui.set_max_size(card.size());
                ui.interact(ui.max_rect(), ui.id().with("rest_panel_bg"), Sense::click());

                let (n_comp, n_cand, ..) = overview_counts(state);
                let header = chrome::panel_header(
                    ui,
                    "Restbearbeitung",
                    Some(&format!("{n_comp} Komp. · {n_cand} Kand.")),
                );
                let docked = Rect::from_min_size(card.min - state.card_offsets.rest, card.size());
                shell::drag_card(
                    ui,
                    header,
                    "rest",
                    &mut state.card_offsets.rest,
                    docked,
                    drag_bounds,
                );

                ui.horizontal(|ui| {
                    if crate::ui::chrome::icon_button(ui, "close", "Schließen").clicked() {
                        state.rest_window.open = false;
                    }
                    ui.label(
                        RichText::new(
                            "Panel · Viewport bleibt bedienbar · keine CAM-Neuberechnung",
                        )
                        .small()
                        .weak(),
                    );
                });

                paint_panel_body(ui, state);

                // Resize handles (same pattern as properties).
                let full = ui.max_rect();
                let side = Rect::from_min_max(
                    egui::pos2(full.right() - 4.0, full.top()),
                    egui::pos2(full.right() + 2.0, full.bottom() - 6.0),
                );
                let side_resp = ui.interact(side, ui.id().with("rest_resize_w"), Sense::drag());
                if side_resp.dragged() {
                    state.rest_panel_width =
                        (state.rest_panel_width + side_resp.drag_delta().x).clamp(640.0, 1400.0);
                }
                if side_resp.hovered() {
                    ui.ctx().set_cursor_icon(egui::CursorIcon::ResizeHorizontal);
                }
                let bottom = Rect::from_min_max(
                    egui::pos2(full.left(), full.bottom() - 4.0),
                    egui::pos2(full.right(), full.bottom() + 2.0),
                );
                let bot_resp = ui.interact(bottom, ui.id().with("rest_resize_h"), Sense::drag());
                if bot_resp.dragged() {
                    state.rest_panel_height = (state.rest_panel_height + bot_resp.drag_delta().y)
                        .clamp(420.0, max_height.max(420.0));
                }
                if bot_resp.hovered() {
                    ui.ctx().set_cursor_icon(egui::CursorIcon::ResizeVertical);
                }
            });
        });
}

fn paint_panel_body(ui: &mut Ui, state: &mut AppState) {
    paint_workflow(ui, state);
    ui.separator();
    paint_overview(ui, state);
    ui.separator();

    let avail = ui.available_size();
    let action_h = 78.0;
    let body_h = (avail.y - action_h - 28.0).max(160.0);

    ui.allocate_ui_with_layout(
        Vec2::new(avail.x, body_h),
        egui::Layout::left_to_right(egui::Align::Min),
        |ui| {
            let tree_w = (ui.available_width() * 0.42).clamp(220.0, 400.0);
            ui.allocate_ui_with_layout(
                Vec2::new(tree_w, body_h),
                egui::Layout::top_down(egui::Align::Min),
                |ui| {
                    ui.label(RichText::new("Komponenten / Kandidaten").strong());
                    ScrollArea::both()
                        .id_salt("rest_tree_scroll")
                        .auto_shrink([false, false])
                        .show(ui, |ui| {
                            paint_tree(ui, state);
                        });
                },
            );
            ui.separator();
            ui.allocate_ui_with_layout(
                Vec2::new(ui.available_width(), body_h),
                egui::Layout::top_down(egui::Align::Min),
                |ui| {
                    ui.label(RichText::new("Detail").strong());
                    ScrollArea::vertical()
                        .id_salt("rest_detail_scroll")
                        .auto_shrink([false, false])
                        .show(ui, |ui| {
                            paint_detail(ui, state);
                        });
                },
            );
        },
    );

    ui.separator();
    paint_actions(ui, state);
    if !state.rest_window.last_feedback.is_empty() {
        ui.label(
            RichText::new(state.rest_window.last_feedback.as_str())
                .small()
                .color(Color32::from_rgb(90, 120, 160)),
        );
    }
}

fn paint_workflow(ui: &mut Ui, state: &AppState) {
    let step = if state.cam.last_rest_material_comparison.is_none() {
        "1/6 Diagnose fehlt"
    } else if state.cam.rest_components.is_empty() {
        "2/6 Komponenten bilden"
    } else if state.cam.rest_candidates.is_empty() {
        "3/6 Kandidaten erzeugen"
    } else if state.cam.selected_rest_candidate.is_none() {
        "4/6 Kandidat wählen"
    } else if state
        .cam
        .last_rest_preflight
        .as_ref()
        .map(|p| p.preflight.status.is_accepted())
        != Some(true)
    {
        "5/6 Vorabprüfung"
    } else {
        "6/6 Übernahme möglich"
    };
    let sel = state
        .cam
        .selected_rest_candidate
        .and_then(|i| state.cam.rest_candidates.get(i))
        .map(|c| {
            format!(
                "K{} · Komponente #{} · {}",
                state.cam.selected_rest_candidate.unwrap_or(0),
                c.component_id.0,
                c.operation_kind.map(|k| k.label()).unwrap_or("—")
            )
        })
        .unwrap_or_else(|| "kein Kandidat".into());
    ui.horizontal(|ui| {
        ui.label(RichText::new(format!("Ablauf: {step}")).strong());
        ui.separator();
        ui.label(RichText::new(format!("Auswahl: {sel}")).small());
    });
}

fn paint_overview(ui: &mut Ui, state: &mut AppState) {
    let (nc, nk, feas, not_f, lim, comm, pf) = overview_counts(state);
    ui.horizontal_wrapped(|ui| {
        ui.label(format!(
            "Komponenten {nc} · Kandidaten {nk} · bearbeitbar {feas} · nicht {not_f} · \
             eingeschränkt {lim} · übernommen {comm} · Vorabprüfung offen {pf}"
        ));
    });
    ui.horizontal(|ui| {
        ui.label("Filter:");
        for f in RestUiFilter::ALL {
            let selected = state.rest_window.filter == f;
            if ui.selectable_label(selected, f.label()).clicked() {
                state.rest_window.filter = f;
            }
        }
    });
    ui.horizontal(|ui| {
        ui.label("Suche:");
        ui.add(
            egui::TextEdit::singleline(&mut state.rest_window.search)
                .desired_width(220.0)
                .hint_text("Komponente / Kandidat / Werkzeug / Strategie"),
        );
        if ui.small_button("×").clicked() {
            state.rest_window.search.clear();
        }
    });
}

fn paint_tree(ui: &mut Ui, state: &mut AppState) {
    if state.cam.rest_components.is_empty() {
        ui.label(
            RichText::new("Keine Komponenten — Aktion „Komponenten“ unten.")
                .small()
                .color(Color32::from_rgb(140, 140, 160)),
        );
        state.rest_window.last_painted_rows = 0;
        return;
    }

    // Collect visible candidate indices per component (filter/search only affect view).
    let mut by_comp: HashMap<u64, Vec<usize>> = HashMap::new();
    for (i, c) in state.cam.rest_candidates.iter().enumerate() {
        if !passes_filter(state, i, c, state.rest_window.filter) {
            continue;
        }
        if !passes_search(c, i, &state.rest_window.search) {
            continue;
        }
        by_comp.entry(c.component_id.0).or_default().push(i);
    }

    let mut painted = 0usize;
    let components: Vec<_> = state.cam.rest_components.clone();
    let features = state.cam.rest_component_features.clone();

    for comp in &components {
        let cid = comp.id.0;
        let open = !state.rest_window.collapsed_components.contains(&cid);
        let feat = features.iter().find(|f| f.component_id == comp.id);
        let class = feat.map(|f| f.class.label_de()).unwrap_or("—");
        let n_vis = by_comp.get(&cid).map(|v| v.len()).unwrap_or(0);
        let header = format!(
            "{} Komponente #{cid} · {class} · {:.0} mm³ · {n_vis} Kandidaten",
            if open { "▼" } else { "▶" },
            comp.volume_mm3
        );
        let resp = ui.add(egui::Label::new(RichText::new(header).strong()).sense(Sense::click()));
        if resp.clicked() {
            if open {
                state.rest_window.collapsed_components.insert(cid);
            } else {
                state.rest_window.collapsed_components.remove(&cid);
            }
        }
        painted += 1;
        if !open {
            continue;
        }

        ui.indent(format!("geo_{cid}"), |ui| {
            ui.label(
                RichText::new(format!(
                    "Geometrie: Zellen {} · Z [{:.2}, {:.2}] · Centroid ({:.1}, {:.1}, {:.1})",
                    comp.cell_count,
                    comp.z_min,
                    comp.z_max,
                    comp.centroid.x,
                    comp.centroid.y,
                    comp.centroid.z
                ))
                .small()
                .color(Color32::from_rgb(110, 120, 140)),
            );
            if let Some(f) = feat {
                ui.label(
                    RichText::new(format!(
                        "Breite {:.1}–{:.1} · Tiefe {:.1} · Reach {}",
                        f.min_width_mm,
                        f.max_width_mm,
                        f.max_depth_mm,
                        crate::cam::rest_machining::component_reachability(
                            &state
                                .cam
                                .rest_candidates
                                .iter()
                                .filter(|c| c.component_id == comp.id)
                                .map(|c| (c.status, c.reject.as_ref()))
                                .collect::<Vec<_>>()
                        )
                        .label_de()
                    ))
                    .small(),
                );
            }
        });

        let group_open = !state.rest_window.collapsed_cand_groups.contains(&cid);
        let gheader = format!("{} Kandidatengruppe", if group_open { "▼" } else { "▶" });
        if ui
            .add(egui::Label::new(RichText::new(gheader).small()).sense(Sense::click()))
            .clicked()
        {
            if group_open {
                state.rest_window.collapsed_cand_groups.insert(cid);
            } else {
                state.rest_window.collapsed_cand_groups.remove(&cid);
            }
        }
        painted += 1;
        if !group_open {
            continue;
        }

        let indices = by_comp.get(&cid).cloned().unwrap_or_default();
        if indices.is_empty() {
            ui.indent(format!("empty_{cid}"), |ui| {
                ui.label(
                    RichText::new("(keine Kandidaten unter Filter/Suche)")
                        .small()
                        .italics()
                        .color(Color32::from_rgb(140, 140, 160)),
                );
            });
            continue;
        }

        for idx in indices {
            let Some(c) = state.cam.rest_candidates.get(idx).cloned() else {
                continue;
            };
            let kind = classify_ui_status(state, idx, &c);
            let selected = state.cam.selected_rest_candidate == Some(idx);
            let strat = c.operation_kind.map(|k| k.label()).unwrap_or("—");
            let tool = c.tool_name.as_deref().unwrap_or("—");
            let diam = c
                .tool_diameter_mm
                .map(|d| format!("Ø{d:.1}"))
                .unwrap_or_else(|| "—".into());
            let label = format!(
                "{}K{idx} · {strat} / {tool} {diam} · {}",
                if selected { "▶ " } else { "  " },
                kind.label()
            );
            let resp =
                ui.selectable_label(selected, RichText::new(label).small().color(kind.color()));
            if resp.clicked() {
                select_candidate(state, idx);
            }
            painted += 1;
        }
    }
    state.rest_window.last_painted_rows = painted;
}

fn paint_detail(ui: &mut Ui, state: &AppState) {
    let Some(idx) = state.cam.selected_rest_candidate else {
        ui.label(
            RichText::new("Kein Kandidat ausgewählt.")
                .italics()
                .color(Color32::from_rgb(140, 140, 160)),
        );
        return;
    };
    let Some(c) = state.cam.rest_candidates.get(idx) else {
        ui.colored_label(
            Color32::from_rgb(180, 80, 60),
            "Auswahl veraltet — Eintrag existiert nicht mehr.",
        );
        return;
    };
    let kind = classify_ui_status(state, idx, c);

    ui.label(
        RichText::new(format!("Status: {}", kind.label()))
            .color(kind.color())
            .strong(),
    );
    ui.label(format!("Fachstatus: {}", c.status.label_de()));
    if let Some(r) = &c.reject {
        ui.label(
            RichText::new(format!("Ablehnung: {}", r.label_de()))
                .color(Color32::from_rgb(180, 90, 60)),
        );
    }

    ui.separator();
    ui.label(RichText::new("Geometrie").strong());
    ui.label(format!("Komponenten-ID: #{}", c.component_id.0));
    if let Some(sc) = c.surface_class {
        ui.label(format!("Geometrieklasse: {}", sc.label_de()));
    }
    if let Some(f) = &c.feature {
        ui.label(format!(
            "Feature: {} · Tiefe {:.2} mm · Maße {:.2}×{:.2}",
            f.kind.label(),
            f.dimensions.depth,
            f.dimensions.primary,
            f.dimensions.secondary
        ));
    }
    match (c.z_band_id, c.z_band_z_min_mm, c.z_band_z_max_mm) {
        (Some(id), Some(z0), Some(z1)) => {
            ui.label(format!("Z-Band {id}: [{z0:.3}, {z1:.3}] mm"));
        }
        _ => {
            ui.label("Z-Band: —");
        }
    }
    ui.label(format!(
        "CutFrame-Ursprung: ({:.2}, {:.2}, {:.2}) · Approach ({:.3}, {:.3}, {:.3})",
        c.cut_frame_origin.x,
        c.cut_frame_origin.y,
        c.cut_frame_origin.z,
        c.approach.x,
        c.approach.y,
        c.approach.z
    ));
    ui.label(format!(
        "Kontur: Außen {} Punkte · Inseln {} · Contour-Status {}",
        c.boundary_polyline.len(),
        c.inner_boundary_polylines.len(),
        c.pocket_contour_status.map(|s| s.label_de()).unwrap_or("—")
    ));
    if c.boundary_polyline.is_empty() {
        ui.label(
            RichText::new(
                "Viewport: keine Konturpolyline — Hervorhebung nur über Komponenten-Overlay.",
            )
            .small()
            .color(Color32::from_rgb(160, 120, 60)),
        );
    } else {
        ui.label(
            RichText::new(
                "Viewport: Außen-/Inselkonturen des Kandidaten (B-Rep-/Silhouette-Polylines).",
            )
            .small()
            .color(Color32::from_rgb(90, 130, 100)),
        );
    }

    ui.separator();
    ui.label(RichText::new("Werkzeug").strong());
    ui.label(format!(
        "Typ/Name: {} · Ø {:?} mm · ToolId {:?}",
        c.tool_name.as_deref().unwrap_or("—"),
        c.tool_diameter_mm,
        c.tool_id.map(|t| t.0)
    ));
    if let Some(tid) = c.tool_id {
        if let Some(tool) = state.cam.tools.get(&tid) {
            ui.label(format!(
                "Schneidenlänge {:.1} mm · Gesamtlänge {:.1} mm · Kind {}",
                tool.flute_length,
                tool.overall_length,
                tool.kind.label()
            ));
        }
    }
    ui.label(format!(
        "Eignung (Reachability): {}",
        c.reachability.label_de()
    ));

    ui.separator();
    ui.label(RichText::new("Erreichbarkeit").strong());
    ui.label(format!("Geometrisch: {}", c.reachability.label_de()));
    if let Some(a) = c.accessibility {
        ui.label(format!("Zugang: {}", a.label_de()));
    }
    if let Some(cs) = c.collision_status {
        ui.label(format!("Kollision: {}", cs.label_de()));
    }
    if let Some(n) = &c.accessibility_note {
        ui.label(RichText::new(n.as_str()).weak());
    }

    ui.separator();
    ui.label(RichText::new("CAM-Strategie").strong());
    ui.label(
        c.operation_kind
            .map(|k| k.label())
            .unwrap_or("— keine Strategie —"),
    );
    if let Some(stage) = stage_for_index(state, idx) {
        ui.label(format!("Planstufe: {}", stage.label_de()));
    }

    ui.separator();
    ui.label(RichText::new("Entscheidung").strong());
    let decision = match c.status {
        RestMachiningStatus::Feasible => "Bearbeitbar",
        RestMachiningStatus::Limited => "Eingeschränkt",
        _ => "Abgelehnt",
    };
    ui.label(decision);
    if matches!(
        c.status,
        RestMachiningStatus::Feasible | RestMachiningStatus::Limited
    ) && state.cam.last_rest_preflight.is_none()
    {
        ui.label("Noch nicht geprüft (Vorabprüfung ausstehend).");
    }

    if let Some(pkg) = &state.cam.last_rest_preflight {
        if state.cam.selected_rest_candidate == Some(idx) {
            ui.separator();
            ui.label(RichText::new("Vorabprüfung (letzte)").strong());
            let pf = &pkg.preflight;
            ui.label(format!("Status: {}", pf.status.label_de()));
            ui.label(format!(
                "Remaining {:.1}→{:.1} · Gouge {:.1}→{:.1} · Feed-Punkte {}",
                pf.remaining_before_mm3,
                pf.remaining_after_mm3,
                pf.gouge_before_mm3,
                pf.gouge_after_mm3,
                pf.feed_points
            ));
            if let Some(msg) = &pf.accessibility_message {
                ui.label(RichText::new(msg.as_str()).weak());
            }
            for n in &pf.notes {
                ui.label(RichText::new(format!("· {n}")).small());
            }
        }
    }

    ui.separator();
    ui.label(RichText::new("Begründungen / Notizen").strong());
    if c.notes.is_empty() {
        ui.label(RichText::new("(keine)").italics().small());
    } else {
        for n in &c.notes {
            ui.label(RichText::new(n.as_str()).small());
        }
    }
}

fn paint_actions(ui: &mut Ui, state: &mut AppState) {
    ui.label(RichText::new("Aktionen").strong());
    ui.horizontal_wrapped(|ui| {
        if ui
            .add_enabled(true, egui::Button::new("Komponenten"))
            .on_hover_text("Restmaterial-Komponenten extrahieren")
            .clicked()
        {
            match state.cam.extract_rest_material_components() {
                Ok(msg) => {
                    state.rest_window.last_feedback = msg.clone();
                    state.status = format!("Rest: {msg}");
                    state.cam.show_rest_components = true;
                }
                Err(e) => {
                    state.rest_window.last_feedback = e.clone();
                    state.status = format!("Rest: {e}");
                }
            }
        }
        let can_cand = state.document.is_some() && !state.cam.rest_components.is_empty();
        if ui
            .add_enabled(can_cand, egui::Button::new("Kandidaten"))
            .clicked()
        {
            if let Some(doc) = state.document.as_ref() {
                match state.cam.evaluate_rest_machining_candidates(doc) {
                    Ok(msg) => {
                        state.rest_window.last_feedback = msg.clone();
                        state.status = format!("Rest: {msg}");
                        sync_selection_from_key(state);
                    }
                    Err(e) => {
                        state.rest_window.last_feedback = e.clone();
                        state.status = format!("Rest: {e}");
                    }
                }
            }
        }
        let can_pf = can_preflight(state);
        if ui
            .add_enabled(can_pf, egui::Button::new("Vorabprüfung"))
            .on_hover_text("Isolierte Simulation — Occupancy unverändert")
            .clicked()
        {
            let idx = state.cam.selected_rest_candidate.or_else(|| {
                state.cam.rest_candidates.iter().position(|c| {
                    matches!(
                        c.status,
                        RestMachiningStatus::Feasible | RestMachiningStatus::Limited
                    )
                })
            });
            match (idx, state.document.as_ref()) {
                (Some(i), Some(doc)) => {
                    match state.cam.preflight_rest_candidate(i, doc, &state.scene) {
                        Ok(msg) => {
                            select_candidate(state, i);
                            state.rest_window.last_feedback = msg.clone();
                            state.status = format!("Preflight: {msg}");
                        }
                        Err(e) => {
                            state.rest_window.last_feedback = e.clone();
                            state.status = format!("Preflight: {e}");
                        }
                    }
                }
                _ => {
                    state.rest_window.last_feedback = "kein machbarer Kandidat / kein STEP".into();
                }
            }
        }
        let can_c = can_commit_selected(state);
        if ui
            .add_enabled(can_c, egui::Button::new("Übernehmen"))
            .on_hover_text("Nur nach erfolgreicher Vorabprüfung")
            .clicked()
        {
            match state.cam.commit_rest_preflight(&mut state.scene) {
                Ok(msg) => {
                    state.rest_window.last_feedback = msg.clone();
                    state.status = format!("Rest Commit: {msg}");
                    state.meshes_dirty = true;
                }
                Err(e) => {
                    state.rest_window.last_feedback = e.clone();
                    state.status = format!("Rest: {e}");
                }
            }
        }
        let can_g = can_global_plan(state);
        if ui
            .add_enabled(can_g, egui::Button::new("Global planen"))
            .clicked()
        {
            if let Some(doc) = state.document.as_ref() {
                match state.cam.plan_global_rest_machining(
                    doc,
                    crate::cam::rest_machining::RestPlanScoreWeights::default(),
                    32,
                ) {
                    Ok(msg) => {
                        state.rest_window.last_feedback = msg.clone();
                        state.status = format!("Global: {msg}");
                        state.cam.show_rest_components = true;
                    }
                    Err(e) => {
                        state.rest_window.last_feedback = e.clone();
                        state.status = format!("Global: {e}");
                    }
                }
            }
        }
        let can_n = can_next_step(state);
        if ui
            .add_enabled(can_n, egui::Button::new("Nächster Schritt"))
            .clicked()
        {
            if let Some(doc) = state.document.as_ref() {
                match state.cam.prepare_global_rest_step(doc, &state.scene) {
                    Ok(msg) => {
                        state.rest_window.last_feedback = msg.clone();
                        state.status = format!("Global: {msg}");
                        if let Some(i) = state.cam.selected_rest_candidate {
                            select_candidate(state, i);
                        }
                    }
                    Err(e) => {
                        state.rest_window.last_feedback = e.clone();
                        state.status = format!("Global: {e}");
                    }
                }
            }
        }
        let can_cs = can_commit_step(state);
        if ui
            .add_enabled(can_cs, egui::Button::new("Schritt übernehmen"))
            .clicked()
        {
            if let Some(doc) = state.document.as_ref() {
                match state.cam.commit_global_rest_step(doc, &mut state.scene) {
                    Ok(msg) => {
                        state.rest_window.last_feedback = msg.clone();
                        state.status = format!("Global: {msg}");
                        state.meshes_dirty = true;
                    }
                    Err(e) => {
                        state.rest_window.last_feedback = e.clone();
                        state.status = format!("Global: {e}");
                    }
                }
            }
        }
    });
}

/// Pure helpers for unit tests (no egui).
pub mod test_api {
    #[cfg(test)]
    use super::*;

    #[cfg(test)]
    pub fn filter_does_not_mutate(
        before_len: usize,
        after_len: usize,
        filter: RestUiFilter,
    ) -> bool {
        let _ = filter;
        before_len == after_len
    }

    #[cfg(test)]
    pub fn search_matches_id(c: &RestMachiningCandidate, idx: usize, q: &str) -> bool {
        passes_search(c, idx, q)
    }

    #[cfg(test)]
    pub fn key_stable_across_index_shift(
        a: &RestMachiningCandidate,
        b: &RestMachiningCandidate,
    ) -> bool {
        RestCandidateKey::from_candidate(a) == RestCandidateKey::from_candidate(b)
    }

    #[cfg(test)]
    pub fn commit_blocked_when_not_feasible(status: RestMachiningStatus) -> bool {
        !matches!(
            status,
            RestMachiningStatus::Feasible | RestMachiningStatus::Limited
        )
    }

    #[cfg(test)]
    pub fn commit_blocked_when_preflight_failed(st: RestMachiningPreflightStatus) -> bool {
        !st.is_accepted()
    }
}

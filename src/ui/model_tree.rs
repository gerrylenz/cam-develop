use crate::app::state::AppState;
use crate::scene::object::{BodyRole, ObjectKind};
use crate::scene::object_id::{CadObjectId, FeatureId};
use crate::ui::chrome;
use crate::ui::shell;
use crate::ui::svg_icons::menu_entry;
use crate::ui::tips::Tip as _;
use eframe::egui::{self, Rect, Sense, collapsing_header::CollapsingState};

/// Floating left browser: Struktur-Baum (ein-/ausklappbar) + Setups/Ops.
/// Height is user-resizable (bottom edge); capped by `max_height` (status bar − 10px).
pub fn show(
    ctx: &egui::Context,
    state: &mut AppState,
    card: Rect,
    max_height: f32,
    drag_bounds: Rect,
) {
    egui::Area::new(egui::Id::new("browser_card"))
        .fixed_pos(card.min)
        .order(egui::Order::Middle)
        .interactable(true)
        .show(ctx, |ui| {
            shell::floating_card_frame(shell::float_panel_fill()).show(ui, |ui| {
                let inner = shell::card_inner_size(card.size());
                ui.set_min_size(inner);
                ui.set_max_size(inner);
                ui.interact(ui.max_rect(), ui.id().with("browser_bg"), Sense::click());

                let sub = state
                    .document
                    .as_ref()
                    .map(|d| t!("tree.bodies", n = d.bodies.len()));
                let header = chrome::panel_header(ui, t!("tree.title"), sub.as_deref());
                let docked =
                    Rect::from_min_size(card.min - state.card_offsets.browser, card.size());
                shell::drag_card(
                    ui,
                    header,
                    "browser",
                    &mut state.card_offsets.browser,
                    docked,
                    drag_bounds,
                );

                // M64: no path / assembly line on top; only the hint without a document.
                if state.document.is_none() {
                    ui.label(t!("tree.no_document"));
                    ui.label(
                        egui::RichText::new(t!("tree.open_step_hint"))
                            .weak()
                            .italics(),
                    );
                    ui.separator();
                }

                let mut select: Option<(CadObjectId, bool)> = None;
                let mut toggle_vis: Option<(CadObjectId, bool)> = None;
                let mut fit_id: Option<CadObjectId> = None;
                let mut feat_select: Option<FeatureId> = None;
                let mut feat_toggle: Option<(FeatureId, bool)> = None;
                let mut feat_edit: Option<(FeatureId, crate::ui::feature_branch::FeatureEdit)> = None;
                let mut feat_delete: Vec<FeatureId> = Vec::new();
                let mut feat_open: Option<FeatureId> = None;
                let mut picks_taken: Vec<FeatureId> = Vec::new();

                // M63: tabs — Modell first, then Setup.
                browser_tabs(ui, state);
                let tab = state.browser_tab;

                // Leave room for the "Auswahl aufheben" row below the list:
                // its height as measured last frame (plus the spacing before it).
                let footer_key = egui::Id::new("browser_footer_h");
                let footer_h: f32 = ui
                    .ctx()
                    .memory(|m| m.data.get_temp(footer_key))
                    .unwrap_or(ui.spacing().interact_size.y + 8.0);
                let body_max = (ui.available_height() - footer_h - ui.spacing().item_spacing.y).max(40.0);
                // Both axes: content wider than the card scrolls instead of
                // stretching the card past its width (header stays aligned).
                egui::ScrollArea::both()
                    .id_salt(("browser_structure", tab.label()))
                    .max_height(body_max)
                    .auto_shrink([false, false])
                    .show(ui, |ui| {
                        if tab == crate::app::state::BrowserTab::Setup {
                            ui.strong(t!("tree.cam_plan"));
                            // M56: setups as nodes, operations in machining order below.
                            show_cam_tree(ui, state);
                            egui::CollapsingHeader::new(t!("tree.stock"))
                                .id_salt("browser_stock")
                                .default_open(false)
                                .show(ui, |ui| {
                                    show_stock_info(ui, state);
                                })
                                .header_response
                                .on_hover_text(t!("tree.stock_tip"));
                        } else {
                            // M75: document summary and multi-selection (were
                            // the properties panel) live in the browser.
                            if state.document.is_some() {
                                egui::CollapsingHeader::new(t!("tree.document"))
                                    .id_salt("browser_doc_summary")
                                    .default_open(false)
                                    .show(ui, |ui| {
                                        crate::ui::properties::show_document_summary(ui, state);
                                    })
                                    .header_response
                                    .on_hover_text(t!("tree.document_tip"));
                            }
                            if state.scene.selection.len() > 1 {
                                egui::CollapsingHeader::new(t!(
                                    "tree.objects_selected",
                                    n = state.scene.selection.len()
                                ))
                                .id_salt("browser_multi_sel")
                                .default_open(true)
                                .show(ui, |ui| {
                                    crate::ui::properties::show_multi_selection(ui, state);
                                })
                                .header_response
                                .on_hover_text(t!("tree.objects_selected_tip"));
                            }
                            show_picks(ui, state, &mut feat_select, &mut picks_taken, &mut feat_delete);
                            let n_features = state.cam_engine.features.iter().filter(|f| !f.picked).count();
                            if n_features == 0 {
                                if state.document.is_some() {
                                    ui.label(
                                        egui::RichText::new(t!("tree.no_features"))
                                            .small()
                                            .weak()
                                            .italics(),
                                    );
                                }
                            } else {
                                ui.label(
                                    egui::RichText::new(t!(
                                        "tree.features_hint",
                                        n = n_features
                                    ))
                                    .small()
                                    .weak(),
                                );
                            }
                            if state.scene.objects.is_empty() {
                                ui.label(t!("tree.empty"));
                            } else {
                                let roots = state.scene.root_ids.clone();
                                for root in roots {
                                    show_node(
                                        ui,
                                        state,
                                        root,
                                        0,
                                        &mut select,
                                        &mut toggle_vis,
                                        &mut fit_id,
                                        &mut feat_select,
                                        &mut feat_toggle,
                                        &mut feat_edit,
                                        &mut feat_delete,
                                        &mut feat_open,
                                    );
                                }
                            }
                            // M62: features whose body is not in the scene stay reachable.
                            show_orphan_features(
                                ui,
                                state,
                                &mut feat_select,
                                &mut feat_toggle,
                                &mut feat_edit,
                                &mut feat_delete,
                                &mut feat_open,
                            );
                        }

                    });

                if let Some((id, multi)) = select {
                    if multi {
                        state.scene.toggle_selection_multi(id);
                    } else {
                        state.scene.set_selection(Some(id));
                    }
                    state.cam_engine.selected_feature = None;
                    state.cam_engine.selected_operation = None;
                    let n = state.scene.selection.len();
                    state.status = if n > 1 {
                        t!("tree.objects_selected", n = n)
                    } else {
                        state
                            .scene
                            .get(id)
                            .map(|o| t!("tree.selected_one", name = &o.name))
                            .unwrap_or_default()
                    };
                }
                if let Some((id, vis)) = toggle_vis {
                    if state.cam.set_object_visible(&mut state.scene, id, vis) {
                        state.meshes_dirty = true;
                    }
                }
                if let Some(id) = fit_id {
                    if let Some(bb) = state.scene.get(id).and_then(|o| o.bounding_box) {
                        state.viewport.fit_bounds(&bb);
                        state.viewport.camera.set_pivot(bb.center());
                        state.status = t!("tree.zoom_to_selection").into();
                    }
                }
                if let Some((id, en)) = feat_toggle {
                    let name = state.cam_engine.feature(id).map(|f| f.name.clone()).unwrap_or_default();
                    state.undoable(&t!("undo.what.edit", name = name), |s| s.cam_engine.set_feature_enabled(id, en));
                }
                if let Some((id, edit)) = feat_edit {
                    crate::ui::feature_branch::apply(state, id, edit);
                }
                if !picks_taken.is_empty() {
                    take_over_picks(state, &picks_taken);
                }
                if let Some(e) = feat_open.and_then(|id| state.edit_drawing(id).err()) {
                    state.status = e;
                }
                if !feat_delete.is_empty() {
                    state.delete_features(&feat_delete);
                }
                if let Some(id) = feat_select {
                    // M55: Strg/Shift-click adds / removes a feature.
                    let multi = ui.input(|i| i.modifiers.command || i.modifiers.shift);
                    apply_feature_selection(state, id, multi);
                }

                let footer = ui.horizontal(|ui| {
                    if ui
                        .add_enabled(
                            !state.scene.selection.is_empty()
                                || state.cam_engine.selected_feature.is_some()
                                || !state.cam_engine.selected_face_ids.is_empty()
                                || state.cam_engine.selected_operation.is_some(),
                            egui::Button::new(t!("tree.clear_selection")),
                        )
                        .tip(t!("tree.clear_selection_tip"))
                        .clicked()
                    {
                        state.scene.set_selection(None);
                        state.cam_engine.clear_picks();
                        state.status = t!("tree.selection_cleared").into();
                    }
                });
                let measured = footer.response.rect.height();
                if (measured - footer_h).abs() > 0.5 {
                    ui.ctx().memory_mut(|m| m.data.insert_temp(footer_key, measured));
                    ui.ctx().request_repaint();
                }

                let full = ui.max_rect();
                let side = Rect::from_min_max(
                    egui::pos2(full.right() - 4.0, full.top()),
                    egui::pos2(full.right() + 2.0, full.bottom() - 6.0),
                );
                let side_resp = ui.interact(side, ui.id().with("browser_resize_w"), Sense::drag());
                if side_resp.dragged() {
                    state.browser_width =
                        (state.browser_width + side_resp.drag_delta().x).clamp(170.0, 620.0);
                }
                if side_resp.hovered() {
                    ui.ctx().set_cursor_icon(egui::CursorIcon::ResizeHorizontal);
                }

                let bottom = Rect::from_min_max(
                    egui::pos2(full.left(), full.bottom() - 4.0),
                    egui::pos2(full.right() - 6.0, full.bottom() + 2.0),
                );
                let bottom_resp =
                    ui.interact(bottom, ui.id().with("browser_resize_h"), Sense::drag());
                if bottom_resp.dragged() {
                    let base =
                        if state.browser_card_height < crate::ui::theme::metrics::CARD_MIN_HEIGHT {
                            card.height()
                        } else {
                            state.browser_card_height
                        };
                    state.browser_card_height = (base + bottom_resp.drag_delta().y)
                        .clamp(crate::ui::theme::metrics::CARD_MIN_HEIGHT, max_height);
                }
                if bottom_resp.hovered() {
                    ui.ctx().set_cursor_icon(egui::CursorIcon::ResizeVertical);
                }

                let corner = Rect::from_min_max(
                    egui::pos2(full.right() - 8.0, full.bottom() - 8.0),
                    egui::pos2(full.right() + 2.0, full.bottom() + 2.0),
                );
                let corner_resp =
                    ui.interact(corner, ui.id().with("browser_resize_wh"), Sense::drag());
                if corner_resp.dragged() {
                    state.browser_width =
                        (state.browser_width + corner_resp.drag_delta().x).clamp(170.0, 620.0);
                    let base =
                        if state.browser_card_height < crate::ui::theme::metrics::CARD_MIN_HEIGHT {
                            card.height()
                        } else {
                            state.browser_card_height
                        };
                    state.browser_card_height = (base + corner_resp.drag_delta().y)
                        .clamp(crate::ui::theme::metrics::CARD_MIN_HEIGHT, max_height);
                }
                if corner_resp.hovered() {
                    ui.ctx().set_cursor_icon(egui::CursorIcon::ResizeNwSe);
                }
            });
        });
}

pub(crate) fn apply_feature_selection(state: &mut AppState, id: FeatureId, multi: bool) {
    if multi {
        state.cam_engine.toggle_feature_mark(id);
    } else {
        state.cam_engine.select_feature_only(id);
    }
    state.cam_engine.selected_operation = None;
    state.scene.set_selection(None);
    let marked = state.cam_engine.marked_features();
    if multi {
        state.status = t!("tree.features_marked", n = marked.len());
        return;
    }
    let Some(f) = state.cam_engine.feature(id) else {
        return;
    };
    state.status = match f.kind {
        crate::cam::feature::FeatureKind::Hole => t!(
            "tree.feature_status_hole",
            name = &f.name,
            kind = f.kind.label(),
            hole = f.hole_kind.label(),
            d = format!("{:.2}", f.dimensions.primary),
            depth = format!("{:.2}", f.dimensions.depth),
            conf = format!("{:.0}", f.confidence * 100.0)
        ),
        crate::cam::feature::FeatureKind::Pocket | crate::cam::feature::FeatureKind::Slot => {
            t!(
                "tree.feature_status_pocket",
                name = &f.name,
                kind = f.kind.label(),
                l = format!("{:.1}", f.dimensions.primary),
                w = format!("{:.1}", f.dimensions.secondary),
                depth = format!("{:.1}", f.dimensions.depth),
                conf = format!("{:.0}", f.confidence * 100.0)
            )
        }
        crate::cam::feature::FeatureKind::Boss => t!(
            "tree.feature_status_boss",
            name = &f.name,
            kind = f.kind.label(),
            d = format!("{:.1}", f.dimensions.primary),
            height = format!("{:.1}", f.dimensions.depth),
            conf = format!("{:.0}", f.confidence * 100.0)
        ),
        _ => t!(
            "tree.feature_status",
            name = &f.name,
            kind = f.kind.label(),
            conf = format!("{:.0}", f.confidence * 100.0)
        ),
    };
}

fn show_stock_info(ui: &mut egui::Ui, state: &AppState) {
    match &state.cam.stock {
        Some(stock) => {
            let s = stock.size();
            let c = stock.aabb.center();
            ui.label(crate::i18n::units::shown(format!("{:.1} × {:.1} × {:.1} mm", s.x, s.y, s.z)));
            // Allowance per side against the part (one "Rand" value hid an
            // unequal or missing allowance, e.g. none at the bottom).
            let allow = crate::cam::CamSession::workpiece_world_aabb(&state.scene).map(|p| {
                let (lo, hi) = (p.min - stock.aabb.min, stock.aabb.max - p.max);
                t!(
                    "tree.stock_allowance",
                    x = format!("−{:.1}/+{:.1}", lo.x, hi.x),
                    y = format!("−{:.1}/+{:.1}", lo.y, hi.y),
                    z = format!("−{:.1}/+{:.1}", lo.z, hi.z)
                )
            });
            ui.label(
                egui::RichText::new(t!("tree.stock_center", xyz = format!("{:.1}, {:.1}, {:.1}", c.x, c.y, c.z)))
                    .small()
                    .weak(),
            );
            // The allowance round all of them says nothing about one block.
            if let Some(a) = allow.filter(|_| stock.blocks().is_none()) {
                ui.label(egui::RichText::new(a).small().weak());
            }
            for (i, b) in stock.blocks().unwrap_or_default().iter().enumerate() {
                let (s, name) = (b.stock.size(), crate::app::commands::block_name(state, b));
                ui.label(egui::RichText::new(t!("tree.stock_block", n = i + 1, name = name, x = format!("{:.1}", s.x), y = format!("{:.1}", s.y), z = format!("{:.1}", s.z))).small().weak());
            }
            match crate::app::commands::block_zero_lines(state) {
                Ok(lines) => lines.into_iter().for_each(|l| {
                    ui.label(egui::RichText::new(l).small().weak());
                }),
                Err(why) => {
                    ui.colored_label(ui.visuals().warn_fg_color, egui::RichText::new(why).small());
                }
            }
            // The part as a setup before left it: the box reaches as far as
            // its farthest material (a rim, say), not all round (2026-12-23).
            if matches!(stock.shape, crate::cam::stock::StockShape::Columns { .. } | crate::cam::stock::StockShape::Occupancy { .. }) {
                ui.label(egui::RichText::new(t!("tree.stock_shaped_note")).small().weak().italics());
            }
        }
        None => {
            ui.label(
                egui::RichText::new(t!("tree.no_stock"))
                    .small()
                    .weak()
                    .italics(),
            );
        }
    }
}

fn select_setup(state: &mut AppState, id: crate::scene::object_id::SetupId) {
    state.no_step(|s| select_setup_now(s, id));
}

fn select_setup_now(state: &mut AppState, id: crate::scene::object_id::SetupId) {
    state.cam_engine.activate_setup_wcs(id);
    state.cam_engine.selected_operation = None;
    state.scene.set_selection(None);
    if let Some(s) = state.cam_engine.setup(id) {
        state.cam.wcs_origin = s.origin();
        state.status = t!("tree.setup_active", name = &s.name, wcs = s.wcs_slot.label());
    }
}

/// Show / hide the paths of the given operations; returns how many changed.
fn set_paths_visible(
    state: &mut AppState,
    order: &[crate::scene::object_id::OperationId],
    vis: bool,
) -> usize {
    let mut n = 0usize;
    for oid in order {
        let Some(tid) = state.cam_engine.operation(*oid).and_then(|o| o.toolpath_id) else {
            continue;
        };
        if let Some(&sid) = state.cam.toolpath_objects.get(&tid) {
            let _ = state.scene.set_visible(sid, vis);
            n += 1;
        }
    }
    n
}

/// M56 — operation filter of the CAM tree (status groups of M40).
#[derive(Clone, Copy, PartialEq, Eq)]
enum OpFilter {
    All,
    Machinable,
    Limited,
    Other,
}

/// M56 — CAM tree: filter chips, setups as nodes with their operations in
/// machining order (numbers = position in the full order), then operations
/// without setup.
fn show_cam_tree(ui: &mut egui::Ui, state: &mut AppState) {
    if state.cam_engine.operations.is_empty() && state.cam_engine.setups.is_empty() {
        ui.label(
            egui::RichText::new(t!("tree.no_operations"))
                .small()
                .weak()
                .italics(),
        );
        return;
    }
    let order = crate::ui::process_bar::ordered_ops(state);
    let groups = crate::app::op_status::group_operations(&state.cam, &state.cam_engine, &order);
    let fid = egui::Id::new("browser_op_filter");
    let mut filter = ui
        .ctx()
        .memory(|m| m.data.get_temp::<u8>(fid))
        .map(|v| match v {
            1 => OpFilter::Machinable,
            2 => OpFilter::Limited,
            3 => OpFilter::Other,
            _ => OpFilter::All,
        })
        .unwrap_or(OpFilter::All);
    ui.horizontal_wrapped(|ui| {
        ui.spacing_mut().item_spacing.x = 4.0;
        for (f, label, n, tip) in [
            (OpFilter::All, t!("tree.filter.all"), order.len(), t!("tree.filter.all_tip")),
            (OpFilter::Machinable, t!("tree.filter.ok"), groups[0].len(), t!("tree.filter.ok_tip")),
            (OpFilter::Limited, t!("tree.filter.limited"), groups[1].len(), t!("tree.filter.limited_tip")),
            (
                OpFilter::Other,
                t!("tree.filter.other"),
                groups[2].len(),
                t!("tree.filter.other_tip"),
            ),
        ] {
            if ui
                .selectable_label(filter == f, egui::RichText::new(format!("{label} {n}")).small())
                .on_hover_text(tip)
                .clicked()
            {
                filter = f;
            }
        }
    });
    ui.ctx().memory_mut(|m| {
        m.data.insert_temp(
            fid,
            match filter {
                OpFilter::All => 0u8,
                OpFilter::Machinable => 1,
                OpFilter::Limited => 2,
                OpFilter::Other => 3,
            },
        )
    });
    ui.horizontal(|ui| {
        if ui.small_button(t!("tree.all_on")).on_hover_text(t!("tree.all_on_tip")).clicked() {
            let n = set_paths_visible(state, &order, true);
            state.status = t!("tree.paths_shown", n = n);
        }
        if ui.small_button(t!("tree.all_off")).on_hover_text(t!("tree.all_off_tip")).clicked() {
            let n = set_paths_visible(state, &order, false);
            state.status = t!("tree.paths_hidden", n = n);
        }
        if state.cam_engine.manual_order
            && ui
                .small_button(t!("tree.auto_order"))
                .on_hover_text(t!("tree.auto_order_tip"))
                .clicked()
        {
            state.automatic_operation_order();
        }
    });
    if state.cam_engine.parts_in_plan() > 1 {
        ui.horizontal_wrapped(|ui| {
            ui.label(egui::RichText::new(t!("tree.order")).small().weak());
            let now = state.cam_engine.part_by_part;
            for (on, label, tip) in [(false, t!("tree.by_tool"), t!("tree.by_tool_tip")), (true, t!("tree.by_part"), t!("tree.by_part_tip"))] {
                if ui.selectable_label(now == on, egui::RichText::new(label).small()).on_hover_text(tip).clicked() && now != on {
                    state.order_part_by_part(on);
                }
            }
        });
    }
    let shown: Vec<(usize, crate::scene::object_id::OperationId)> = match filter {
        OpFilter::All => order.iter().copied().enumerate().collect(),
        OpFilter::Machinable => groups[0].clone(),
        OpFilter::Limited => groups[1].clone(),
        OpFilter::Other => groups[2].clone(),
    };
    // A zero per raw block: a node for each, with the operations written in it.
    let zeros = crate::cam::part_zero::block_zeros(&state.cam_engine, state.cam.stock.as_ref()).unwrap_or_default();
    let slots = row_slots(state, &shown, &zeros);
    let slot_of = |oid: &crate::scene::object_id::OperationId| shown.iter().position(|(_, o)| o == oid).and_then(|n| slots.get(n).copied().flatten());
    let setups: Vec<_> = state
        .cam_engine
        .setups
        .iter()
        .flat_map(|s| {
            // By its work offset: „Setup n“ names the tabs (2026-12-23).
            let own: Vec<_> = zeros.iter().filter(|z| z.setup == Some(s.id)).map(|z| z.slot).collect();
            if own.is_empty() {
                let mut title = t!("tree.wcs_node", wcs = s.wcs_slot.label()).to_string();
                if let Some(p) = s.rotary_position {
                    title.push_str(&format!(" · 3+1 {}={:.3}°", p.axis.label(), p.angle_deg));
                }
                return vec![(s.id, None, title)];
            }
            let mut nodes: Vec<_> = own.into_iter().map(|z| (s.id, Some(z), t!("tree.wcs_node", wcs = z.label()).to_string())).collect();
            // An operation no block holds: seen, not left out.
            if shown.iter().any(|(_, o)| state.cam_engine.operation(*o).and_then(|o| o.setup_id) == Some(s.id) && slot_of(o).is_none()) {
                nodes.push((s.id, None, t!("tree.whole_stock").to_string()));
            }
            nodes
        })
        .collect();
    let mut setup_click = None;
    let mut before = None;
    for (sid, slot, title) in &setups {
        // The properties of the setup stand in its first node only.
        let first = before.replace(*sid) != Some(*sid);
        let rows: Vec<_> = shown
            .iter()
            .copied()
            .filter(|(_, oid)| {
                state.cam_engine.operation(*oid).and_then(|o| o.setup_id) == Some(*sid) && slot_of(oid) == *slot
            })
            .collect();
        // Of several nodes the one with the selected operation.
        let here = match state.cam_engine.selected_operation.filter(|id| shown.iter().any(|(_, o)| o == id)) {
            Some(id) if !zeros.is_empty() => rows.iter().any(|(_, o)| *o == id),
            _ => first,
        };
        let selected = state.cam_engine.selected_setup == Some(*sid) && here;
        // Run time of the setup: its enabled operations with a path.
        let times: Vec<f64> = rows
            .iter()
            .filter(|(_, oid)| state.cam_engine.operation(*oid).is_some_and(|o| o.enabled))
            .filter_map(|(_, oid)| op_run_seconds(ui.ctx(), state, *oid))
            .collect();
        let count = match times.is_empty() {
            true => format!("{title} ({})", rows.len()),
            false => format!("{title} ({}) · {}", rows.len(), run_time_text(times.iter().sum())),
        };
        let cid = ui.make_persistent_id(("cam_setup_node", sid.0, slot.map(|s| s.index())));
        CollapsingState::load_with_default_open(ui.ctx(), cid, true)
            .show_header(ui, |ui| {
                crate::ui::svg_icons::row_icon(ui, "origin", 16.0, 1.0);
                if ui
                    .selectable_label(
                        selected,
                        egui::RichText::new(count).strong(),
                    )
                    .on_hover_text(t!("tree.activate_setup_tip"))
                    .clicked()
                {
                    setup_click = Some(*sid);
                }
            })
            .body(|ui| {
                // M75: setup properties as a branch (was the properties panel).
                if first {
                    egui::CollapsingHeader::new(egui::RichText::new(t!("tree.properties")).small())
                        .id_salt(("setup_props", sid.0))
                        .default_open(false)
                        .show(ui, |ui| {
                            crate::ui::properties::show_setup_props_for(ui, state, *sid);
                        })
                        .header_response
                        .on_hover_text(t!("tree.properties_tip"));
                }
                if rows.is_empty() {
                    ui.label(egui::RichText::new(t!("tree.no_operation")).small().weak().italics());
                }
                show_operation_rows(ui, state, &rows);
            });
    }
    let orphan: Vec<_> = shown
        .iter()
        .copied()
        .filter(|(_, oid)| {
            state
                .cam_engine
                .operation(*oid)
                .and_then(|o| o.setup_id)
                .is_none_or(|sid| !setups.iter().any(|(s, ..)| *s == sid))
        })
        .collect();
    if !orphan.is_empty() {
        egui::CollapsingHeader::new(t!("tree.without_setup", n = orphan.len()))
            .id_salt("cam_setup_none")
            .default_open(true)
            .show(ui, |ui| show_operation_rows(ui, state, &orphan))
            .header_response
            .on_hover_text(t!("tree.without_setup_tip"));
    }
    if let Some(id) = setup_click {
        select_setup(state, id);
    }
}

/// M56 — row action collected while drawing, applied after the loop.
enum RowAction {
    Select(crate::scene::object_id::OperationId),
    Edit(crate::scene::object_id::OperationId),
    PathVisible(CadObjectId, bool),
    Enable(crate::scene::object_id::OperationId, bool),
    Delete(crate::scene::object_id::OperationId),
    /// A second operation like this one, right after it.
    Duplicate(crate::scene::object_id::OperationId),
    /// „Bahnen erzeugen“: the path of this operation only.
    MakePath(crate::scene::object_id::OperationId),
    /// Ctrl+click: toggle the row in the multi-selection.
    Toggle(crate::scene::object_id::OperationId),
    /// Shift+click: mark the rows from the anchor to this one.
    Range(crate::scene::object_id::OperationId),
    /// Right-click menu on a multi-selection.
    EnableMany(Vec<crate::scene::object_id::OperationId>, bool),
    DeleteMany(Vec<crate::scene::object_id::OperationId>),
    /// Drag & drop: move before the second (`None`: to the end of the setup).
    Move(crate::scene::object_id::OperationId, Option<crate::scene::object_id::OperationId>),
}

/// Operations marked in the browser besides the selected one (Ctrl / Shift
/// click); the right-click menu acts on all of them.
fn marked_ops_key() -> egui::Id {
    egui::Id::new("browser_marked_ops")
}

/// Last row clicked without Shift: start of a Shift range.
fn mark_anchor_key() -> egui::Id {
    egui::Id::new("browser_mark_anchor")
}

/// Operation being dragged in the browser (reordering).
fn dragged_op_key() -> egui::Id {
    egui::Id::new("browser_dragged_op")
}

/// Marks the state of a path without reading all of it: length and a few
/// dozen of its points (place, feed, kind of move).
fn path_fingerprint(tp: &crate::cam::Toolpath) -> u64 {
    use std::hash::{Hash, Hasher};
    let mut h = std::collections::hash_map::DefaultHasher::new();
    let n = tp.points.len();
    (n, tp.points.as_ptr() as usize).hash(&mut h);
    for p in tp.points.iter().step_by((n / 64).max(1)) {
        for v in [p.position.x, p.position.y, p.position.z] {
            v.to_bits().hash(&mut h);
        }
        format!("{:?}", (p.feed_rate, p.motion)).hash(&mut h);
    }
    h.finish()
}

/// Run time [s] of an operation's path, as the player shows it; `None`
/// without a path. Kept until the path changes (a relief's has over 100 000
/// points, and the browser is drawn every frame).
fn op_run_seconds(ctx: &egui::Context, state: &AppState, op: crate::scene::object_id::OperationId) -> Option<f64> {
    type Known = std::collections::HashMap<crate::scene::object_id::ToolpathId, (u64, f64)>;
    let tp = state.cam.toolpaths.get(&state.cam_engine.operation(op)?.toolpath_id?)?;
    let mark = path_fingerprint(tp);
    let key = egui::Id::new("op_run_seconds");
    let known = ctx.memory_mut(|m| m.data.get_temp_mut_or_default::<Known>(key).get(&tp.id).copied());
    if let Some((_, s)) = known.filter(|(k, _)| *k == mark) {
        return Some(s);
    }
    let s = tp.estimate_cycle_time(crate::cam::DEFAULT_RAPID_RATE).seconds;
    ctx.memory_mut(|m| m.data.get_temp_mut_or_default::<Known>(key).insert(tp.id, (mark, s)));
    Some(s)
}

/// "4:05 min", "1:12:30 h".
fn run_time_text(seconds: f64) -> String {
    let unit = if seconds.round() >= 3600.0 { "h" } else { "min" };
    format!("{} {unit}", crate::cam::format_cycle_time(seconds))
}

/// Two-line label of an operation row: name, then the details small and weak.
fn op_row_text(ui: &egui::Ui, title: &str, details: &str, enabled: bool) -> egui::text::LayoutJob {
    let style = ui.style();
    let strong = if enabled {
        style.visuals.text_color()
    } else {
        style.visuals.weak_text_color()
    };
    let weak = style.visuals.weak_text_color();
    let strike = if enabled {
        egui::Stroke::NONE
    } else {
        egui::Stroke::new(1.0_f32, weak)
    };
    let mut job = egui::text::LayoutJob::default();
    job.append(
        title,
        0.0,
        egui::TextFormat {
            font_id: egui::TextStyle::Body.resolve(style),
            color: strong,
            strikethrough: strike,
            ..Default::default()
        },
    );
    job.append(
        &format!("\n{details}"),
        0.0,
        egui::TextFormat {
            font_id: egui::TextStyle::Small.resolve(style),
            color: weak,
            strikethrough: strike,
            ..Default::default()
        },
    );
    job
}

/// Per row the part it works on (`None`: over the stock of all) and its
/// name; empty where the plan is for one part.
fn part_names(state: &AppState, rows: &[(usize, crate::scene::object_id::OperationId)]) -> Vec<(Option<crate::scene::object_id::BodyId>, String)> {
    let Some(doc) = state.document.as_ref().filter(|_| state.cam_engine.parts_in_plan() > 1) else { return Vec::new() };
    rows.iter()
        .map(|(_, id)| {
            let body = state.cam_engine.operation(*id).and_then(|o| state.cam_engine.part_of_op(o));
            (body, body.and_then(|b| doc.find_body(b)).map_or(t!("tree.whole_stock").to_string(), |b| b.name.clone()))
        })
        .collect()
}

/// Per row the work offset its path is written in, with a zero per raw
/// block; empty with one zero for all.
fn row_slots(
    state: &AppState,
    rows: &[(usize, crate::scene::object_id::OperationId)],
    zeros: &[crate::cam::part_zero::BlockZero],
) -> Vec<Option<crate::cam::wcs::WcsSlot>> {
    let engine = &state.cam_engine;
    let Some(blocks) = crate::cam::part_zero::own_zeros(engine, state.cam.stock.as_ref()).filter(|_| !zeros.is_empty()) else { return Vec::new() };
    rows.iter()
        .map(|(_, id)| engine.operation(*id).and_then(|o| crate::cam::part_zero::zero_among(engine, blocks, zeros, o)).map(|z| z.slot))
        .collect()
}

/// Menu entry „Auto-Plan for this part only“, greyed with the reason.
fn part_plan_button(ui: &mut egui::Ui, state: &AppState) -> bool {
    let can = crate::app::commands::can_plan_parts(state);
    let r = ui.add_enabled(can.is_ok(), menu_entry(ui.ctx(), Some("plan_auto"), t!("tree.plan_part"))).on_hover_text(t!("tree.plan_part_tip"));
    let r = if let Err(why) = can { r.on_disabled_hover_text(why) } else { r };
    if r.clicked() {
        ui.close_menu();
    }
    r.clicked()
}

/// Operation rows: status dot, path visibility, strategy icon, number + name,
/// tool tag. Click selects, double click opens the dialog, right click menu.
fn show_operation_rows(
    ui: &mut egui::Ui,
    state: &mut AppState,
    rows: &[(usize, crate::scene::object_id::OperationId)],
) {
    let mut action: Option<RowAction> = None;
    let tokens = crate::ui::theme::tokens();
    // A single click activates its operation (path, rest material: up to
    // ~1 s) only after the double-click window: done at once, the next frame
    // came too late for egui to see the second click (only the first
    // operations — no prior paths — could be double-clicked).
    let pending_key = egui::Id::new("op_row_pending_select");
    let now = ui.input(|i| i.time);
    let window = ui.ctx().options(|o| o.input_options.max_double_click_delay) + 0.05;
    let pending: Option<(crate::scene::object_id::OperationId, f64)> =
        ui.ctx().memory(|m| m.data.get_temp(pending_key)).flatten();
    if let Some((id, at)) = pending {
        if now - at >= window {
            ui.ctx().memory_mut(|m| m.data.remove::<Option<(crate::scene::object_id::OperationId, f64)>>(pending_key));
            if state.cam_engine.selected_operation == Some(id) {
                let _ = state.select_operation_gui(id);
            }
        } else {
            ui.ctx().request_repaint_after(std::time::Duration::from_secs_f64(window - (now - at)));
        }
    }
    // M61: a newly selected operation (browser, viewport, flow, CLI) is
    // scrolled into view; its property branch opens only via its arrow.
    let last_key = egui::Id::new("op_branch_last_selected");
    let last: Option<crate::scene::object_id::OperationId> =
        ui.ctx().memory(|m| m.data.get_temp(last_key)).flatten();
    let sel = state.cam_engine.selected_operation;
    let mut scroll_to = None;
    if sel != last {
        if let Some(id) = sel.filter(|id| rows.iter().any(|(_, r)| r == id)) {
            scroll_to = Some(id);
            ui.ctx().memory_mut(|m| m.data.insert_temp(last_key, sel));
        } else if sel.is_none() {
            ui.ctx().memory_mut(|m| m.data.insert_temp(last_key, sel));
        }
    }
    let mut row_rects: Vec<(crate::scene::object_id::OperationId, egui::Rect)> = Vec::new();
    // Multi-selection (Ctrl / Shift click): only operations that still exist.
    let marked: Vec<crate::scene::object_id::OperationId> = ui
        .ctx()
        .memory(|m| m.data.get_temp::<Vec<crate::scene::object_id::OperationId>>(marked_ops_key()))
        .unwrap_or_default()
        .into_iter()
        .filter(|id| state.cam_engine.operation(*id).is_some())
        .collect();
    let modifiers = ui.input(|i| i.modifiers);
    // Several parts: a heading where the next one starts; by tool the part
    // stands in each row instead.
    let parts = part_names(state, rows);
    let by_part = state.cam_engine.part_by_part;
    let mut heading: Option<&str> = None;
    let mut plan_part = None;
    for (n, (i, oid)) in rows.iter().map(|(i, id)| (*i, id)).enumerate() {
        let Some(op) = state.cam_engine.operation(*oid) else {
            continue;
        };
        let part = parts.get(n).map(|p| p.1.as_str());
        if by_part && part.is_some() && part != heading {
            heading = part;
            let body = parts[n].0;
            let of: Vec<_> = rows.iter().zip(&parts).filter(|(_, p)| p.0 == body).map(|(r, _)| r.1).collect();
            let times: Vec<f64> = of.iter().filter(|o| state.cam_engine.operation(**o).is_some_and(|o| o.enabled)).filter_map(|o| op_run_seconds(ui.ctx(), state, *o)).collect();
            let mut text = format!("{} ({})", parts[n].1, of.len());
            if !times.is_empty() {
                text.push_str(&format!(" · {}", run_time_text(times.iter().sum())));
            }
            let label = ui.label(egui::RichText::new(text).strong());
            if let Some(b) = body {
                label.interact(Sense::click()).context_menu(|ui| {
                    if part_plan_button(ui, state) {
                        plan_part = Some(b);
                    }
                });
            }
        }
        let selected = if marked.is_empty() {
            state.cam_engine.selected_operation == Some(op.id)
        } else {
            marked.contains(&op.id)
        };
        let scene_oid = op
            .toolpath_id
            .and_then(|tid| state.cam.toolpath_objects.get(&tid).copied());
        let local_vis = scene_oid
            .and_then(|sid| state.scene.get(sid).map(|o| o.visible))
            .unwrap_or(true);
        let status = crate::app::op_status::op_status(&state.cam, op);
        let tool = op.tool_id.and_then(|t| state.cam.tools.get(&t));
        let tool_tag = tool
            .map(|t| match t.pocket {
                Some(p) => format!("T{p} Ø{:.0}", t.nominal_diameter()),
                None => format!("Ø{:.1}", t.nominal_diameter()),
            })
            .unwrap_or_else(|| "—".into());
        let suffix = match &status {
            crate::app::op_status::OpStatus::Disabled => Some(t!("tree.op.disabled")),
            crate::app::op_status::OpStatus::NothingToCut(_) => Some(t!("tree.op.nothing_to_cut")),
            crate::app::op_status::OpStatus::NoPath => Some(t!("tree.op.no_path")),
            crate::app::op_status::OpStatus::Outdated => Some(t!("tree.op.outdated")),
            _ if scene_oid.is_some() && !local_vis => Some(t!("tree.op.hidden")),
            _ => None,
        };
        // Name on the first line; feature, status and tool on a second,
        // smaller line ("Planfräsen — Planfläche F5" → "Planfräsen" / "Planfläche F5 · …").
        let (head, feature) = match op.name.split_once(" — ") {
            Some((h, f)) => (h, Some(f)),
            None => (op.name.as_str(), None),
        };
        let details: Vec<&str> = feature
            .into_iter()
            .chain(part.filter(|_| !by_part))
            .chain(suffix)
            .chain(std::iter::once(tool_tag.as_str()))
            .collect();
        let text = op_row_text(
            ui,
            &format!("{}. {head}", i + 1),
            &details.join(" · "),
            op.enabled,
        );
        let tip = format!(
            "{} · {} · {}{}\n{}",
            op.kind.label(),
            op.feasibility.label(),
            status.label(),
            status.reason().map(|r| format!(": {r}")).unwrap_or_default(),
            tool.map(|t| t.name.as_str()).unwrap_or(t!("tree.op.no_tool"))
        );
        let (op_id, enabled) = (op.id, op.enabled);
        let kind = op.kind;
        let mut branch = op_branch_rows(state, op);
        // Its run time as an item of its own, below the strategy.
        let run_time = op_run_seconds(ui.ctx(), state, op.id).map_or(t!("tree.op.no_path").into(), run_time_text);
        branch.insert(1, (t!("tree.row.run_time"), run_time));
        // M61: the properties of the operation are its branch in the browser
        // (no separate properties panel for operations).
        let header = egui::collapsing_header::CollapsingState::load_with_default_open(
            ui.ctx(),
            op_branch_id(op_id),
            false,
        );
        header.show_header(ui, |ui| {
            let (dot, resp) = ui.allocate_exact_size(egui::vec2(12.0, 12.0), Sense::hover());
            ui.painter().circle_filled(dot.center(), 4.5, status.color(&tokens));
            resp.on_hover_text(status.label());
            let mut vis = local_vis;
            let cb = ui
                .add_enabled(scene_oid.is_some(), egui::Checkbox::new(&mut vis, ""))
                .tip(if scene_oid.is_some() {
                    t!("tree.op.toggle_path_tip")
                } else {
                    t!("tree.op.no_path")
                });
            if cb.changed() {
                if let Some(sid) = scene_oid {
                    action = Some(RowAction::PathVisible(sid, vis));
                }
            }
            crate::ui::svg_icons::row_icon(
                ui,
                crate::ui::svg_icons::for_operation(kind),
                16.0,
                if enabled { 1.0 } else { 0.45 },
            );
            // Click selects, holding the button and dragging reorders.
            let resp = ui
                .selectable_label(selected, text)
                .interact(Sense::drag())
                .on_hover_text(tip);
            if resp.drag_started() {
                ui.ctx().memory_mut(|m| m.data.insert_temp(dragged_op_key(), Some(op_id)));
            }
            if resp.dragged() {
                ui.ctx().set_cursor_icon(egui::CursorIcon::Grabbing);
            }
            row_rects.push((op_id, ui.min_rect()));
            if scroll_to == Some(op_id) {
                // Vertical only: the list also scrolls sideways, and a wide row
                // must not shift it to the right.
                // Only as far as needed (no alignment): a row clicked in view
                // stays put, so the second click of a double click hits it.
                let r = egui::Rect::from_x_y_ranges(ui.clip_rect().x_range(), resp.rect.y_range());
                ui.scroll_to_rect(r, None);
            }
            if resp.double_clicked() && !(modifiers.command || modifiers.shift) {
                action = Some(RowAction::Edit(op_id));
            } else if resp.clicked() {
                action = Some(if modifiers.shift {
                    RowAction::Range(op_id)
                } else if modifiers.command {
                    RowAction::Toggle(op_id)
                } else {
                    RowAction::Select(op_id)
                });
            }
            // Right click on a row of the multi-selection: for all of them.
            let many = (marked.len() > 1 && marked.contains(&op_id)).then(|| marked.clone());
            if let Some(many) = many {
                resp.context_menu(|ui| {
                    let n = many.len();
                    if ui.add(menu_entry(ui.ctx(), Some("suppress"), t!("tree.op.enable_n", n = n))).clicked() {
                        action = Some(RowAction::EnableMany(many.clone(), true));
                        ui.close_menu();
                    }
                    if ui.add(menu_entry(ui.ctx(), Some("suppress"), t!("tree.op.disable_n", n = n))).clicked() {
                        action = Some(RowAction::EnableMany(many.clone(), false));
                        ui.close_menu();
                    }
                    ui.separator();
                    if ui.add(menu_entry(ui.ctx(), Some("delete"), t!("tree.op.delete_n", n = n))).clicked() {
                        action = Some(RowAction::DeleteMany(many.clone()));
                        ui.close_menu();
                    }
                });
                return;
            }
            resp.context_menu(|ui| {
                if ui.add(menu_entry(ui.ctx(), Some("settings"), t!("tree.op.edit"))).clicked() {
                    action = Some(RowAction::Edit(op_id));
                    ui.close_menu();
                }
                if ui
                    .add(menu_entry(ui.ctx(), Some("duplicate"), t!("tree.op.duplicate")))
                    .on_hover_text(t!("tree.op.duplicate_tip"))
                    .clicked()
                {
                    action = Some(RowAction::Duplicate(op_id));
                    ui.close_menu();
                }
                if ui
                    .add_enabled(enabled, menu_entry(ui.ctx(), Some("paths"), t!("tree.op.make_path")))
                    .on_hover_text(t!("tree.op.make_path_tip"))
                    .clicked()
                {
                    action = Some(RowAction::MakePath(op_id));
                    ui.close_menu();
                }
                if let Some(sid) = scene_oid {
                    let l = if local_vis { t!("tree.op.hide_path") } else { t!("tree.op.show_path") };
                    if ui.add(menu_entry(ui.ctx(), Some("eye"), l)).clicked() {
                        action = Some(RowAction::PathVisible(sid, !local_vis));
                        ui.close_menu();
                    }
                }
                let l = if enabled { t!("tree.op.disable") } else { t!("tree.op.enable") };
                if ui.add(menu_entry(ui.ctx(), Some("suppress"), l)).clicked() {
                    action = Some(RowAction::Enable(op_id, !enabled));
                    ui.close_menu();
                }
                ui.separator();
                if ui.add(menu_entry(ui.ctx(), Some("delete"), t!("common.delete"))).clicked() {
                    action = Some(RowAction::Delete(op_id));
                    ui.close_menu();
                }
            });
        })
        .body(|ui| {
            egui::Grid::new(("op_branch_grid", op_id))
                .num_columns(2)
                .spacing(egui::vec2(10.0, 2.0))
                .show(ui, |ui| {
                    for (k, v) in &branch {
                        let key = ui.label(egui::RichText::new(*k).small().weak());
                        let value = ui.label(egui::RichText::new(v).small());
                        if *k == t!("tree.row.run_time") {
                            key.union(value).on_hover_text(t!("tree.row.run_time_tip"));
                        }
                        ui.end_row();
                    }
                });
            ui.push_id(("op_branch_safety", op_id), |ui| {
                crate::ui::properties::show_operation_safety(ui, state, op_id);
            });
            if ui
                .small_button(t!("tree.op.edit"))
                .on_hover_text(t!("tree.op.edit_tip"))
                .clicked()
            {
                action = Some(RowAction::Edit(op_id));
            }
        });
    }
    if let Some(b) = plan_part {
        crate::app::commands::run_part_plan(state, &[b]);
        return;
    }
    // Drag & drop within these rows (one setup): a line where the operation
    // lands; released → move.
    let dragged: Option<crate::scene::object_id::OperationId> =
        ui.ctx().memory(|m| m.data.get_temp(dragged_op_key())).flatten();
    if let Some(d) = dragged.filter(|d| row_rects.iter().any(|(id, _)| id == d)) {
        if let Some(p) = ui.ctx().pointer_latest_pos() {
            let target = row_rects.iter().find(|(_, r)| p.y < r.center().y).map(|(id, _)| *id);
            let y = match target {
                Some(t) => row_rects.iter().find(|(id, _)| *id == t).map(|(_, r)| r.top()),
                None => row_rects.last().map(|(_, r)| r.bottom()),
            };
            let x = row_rects.first().map(|(_, r)| (r.left(), r.right()));
            if let (Some(y), Some((x0, x1))) = (y, x) {
                ui.painter().hline(x0..=x1, y, egui::Stroke::new(2.0_f32, tokens.accent));
            }
            if ui.input(|i| i.pointer.any_released()) {
                ui.ctx().memory_mut(|m| m.data.remove::<Option<crate::scene::object_id::OperationId>>(dragged_op_key()));
                if target != Some(d) {
                    action = Some(RowAction::Move(d, target));
                }
            }
        }
    }
    if ui.input(|i| i.pointer.any_released()) && action.is_none() {
        // Released elsewhere (another setup, outside): nothing moves.
        if dragged.is_some_and(|d| row_rects.iter().any(|(id, _)| *id == d)) {
            ui.ctx().memory_mut(|m| m.data.remove::<Option<crate::scene::object_id::OperationId>>(dragged_op_key()));
        }
    }
    match action {
        Some(RowAction::Move(id, before)) => {
            state.move_operation_in_order(id, before);
        }
        Some(RowAction::Toggle(id)) => {
            let mut m = marked.clone();
            if m.is_empty() {
                m.extend(state.cam_engine.selected_operation.filter(|s| *s != id));
            }
            match m.iter().position(|x| *x == id) {
                Some(p) => {
                    m.remove(p);
                }
                None => m.push(id),
            }
            ui.ctx().memory_mut(|mem| {
                mem.data.insert_temp(marked_ops_key(), m.clone());
                mem.data.insert_temp(mark_anchor_key(), Some(id));
            });
            state.status = t!("tree.op.marked", n = m.len());
        }
        Some(RowAction::Range(id)) => {
            let anchor: Option<crate::scene::object_id::OperationId> = ui
                .ctx()
                .memory(|mem| mem.data.get_temp(mark_anchor_key()))
                .flatten()
                .or(state.cam_engine.selected_operation);
            let pos = |x: crate::scene::object_id::OperationId| rows.iter().position(|(_, r)| *r == x);
            let m: Vec<_> = match (anchor.and_then(pos), pos(id)) {
                (Some(a), Some(b)) => rows[a.min(b)..=a.max(b)].iter().map(|(_, r)| *r).collect(),
                _ => vec![id],
            };
            ui.ctx().memory_mut(|mem| mem.data.insert_temp(marked_ops_key(), m.clone()));
            state.status = t!("tree.op.marked", n = m.len());
        }
        Some(RowAction::EnableMany(ids, en)) => {
            state.enable_operations(&ids, en);
            state.status = if en {
                t!("tree.op.n_enabled", n = ids.len())
            } else {
                t!("tree.op.n_disabled", n = ids.len())
            };
        }
        Some(RowAction::DeleteMany(ids)) => {
            ui.ctx().memory_mut(|mem| mem.data.remove::<Vec<crate::scene::object_id::OperationId>>(marked_ops_key()));
            state.delete_operations(&ids);
        }
        Some(RowAction::Select(id)) => {
            ui.ctx().memory_mut(|mem| {
                mem.data.remove::<Vec<crate::scene::object_id::OperationId>>(marked_ops_key());
                mem.data.insert_temp(mark_anchor_key(), Some(id));
            });
            // M56: an open dialog follows the selection unless it has changes.
            let dialog_other = state.op_dialog.as_ref().is_some_and(|d| d.op_id != id);
            if dialog_other && state.op_dialog_dirty() {
                state.status = t!("tree.op.dialog_busy").into();
            } else {
                // Selected at once; activated (Phase 10.5 path
                // `select_operation_gui`) after the double-click window.
                state.cam_engine.selected_operation = Some(id);
                ui.ctx().memory_mut(|m| m.data.insert_temp(pending_key, Some((id, now))));
                ui.ctx().request_repaint_after(std::time::Duration::from_secs_f64(window));
                if dialog_other {
                    state.open_op_dialog(id);
                }
            }
        }
        Some(RowAction::Edit(id)) => {
            if state.op_dialog.as_ref().is_some_and(|d| d.op_id != id) && state.op_dialog_dirty() {
                state.status = t!("tree.op.dialog_busy").into();
            } else {
                ui.ctx().memory_mut(|m| m.data.remove::<Option<(crate::scene::object_id::OperationId, f64)>>(pending_key));
                let _ = state.select_operation_gui(id);
                state.open_op_dialog(id);
            }
        }
        Some(RowAction::PathVisible(sid, vis)) => {
            let _ = state.scene.set_visible(sid, vis);
            state.status = if vis {
                t!("tree.op.path_shown").into()
            } else {
                t!("tree.op.path_hidden").into()
            };
        }
        Some(RowAction::Enable(id, en)) => {
            state.enable_operations(&[id], en);
            state.status = if en { t!("tree.op.enabled").into() } else { t!("tree.op.disabled_status").into() };
        }
        Some(RowAction::Delete(id)) => {
            // M76: with its toolpath; later paths become outdated.
            state.delete_operation(id);
        }
        Some(RowAction::Duplicate(id)) => {
            if state.op_dialog_dirty() {
                state.status = t!("tree.op.dialog_busy").into();
            } else if let Some(new) = state.duplicate_operation(id) {
                ui.ctx().memory_mut(|m| m.data.remove::<Option<(crate::scene::object_id::OperationId, f64)>>(pending_key));
                let _ = state.select_operation_gui(new);
            }
        }
        Some(RowAction::MakePath(id)) => {
            let _ = state.select_operation_gui(id);
            crate::app::commands::request_toolpaths(state, Some(id));
        }
        None => {}
    }
}

/// M61 — id of the browser branch of an operation (stable across filters).
pub fn op_branch_id(id: crate::scene::object_id::OperationId) -> egui::Id {
    egui::Id::new(("op_branch", id))
}

/// M61 — property rows of an operation's browser branch (read-out only;
/// editing happens in the operation window).
pub fn op_branch_rows(
    state: &AppState,
    op: &crate::cam::operations::CamOperation,
) -> Vec<(&'static str, String)> {
    let tool = op
        .tool_id
        .and_then(|t| state.cam.tools.get(&t))
        .map(|t| format!("{} · Ø{:.1}", t.name, t.nominal_diameter()))
        .unwrap_or_else(|| t!("tree.row.no_tool").into());
    let feat = state
        .cam_engine
        .feature(op.feature_id)
        .map(|f| f.name.clone())
        .unwrap_or_else(|| "—".into());
    let setup = op
        .setup_id
        .and_then(|sid| state.cam_engine.setup(sid))
        .map(|s| {
            // With a zero per raw block that of its block.
            let own = crate::cam::part_zero::zero_of_op(&state.cam_engine, state.cam.stock.as_ref(), op).ok().flatten();
            let slot = own.map_or(s.wcs_slot, |z| z.slot).label();
            if s.name.contains(slot) {
                s.name.clone()
            } else {
                format!("{} ({slot})", s.name)
            }
        })
        .unwrap_or_else(|| "—".into());
    vec![
        (t!("tree.row.strategy"), op.kind.label().to_string()),
        (t!("tree.row.tool"), tool),
        (t!("tree.row.feature"), feat),
        (t!("tree.row.setup"), setup),
        (t!("tree.row.depth"), crate::i18n::units::shown(format!("{:.2} mm", op.depth))),
        (t!("tree.row.stepdown"), crate::i18n::units::shown(format!("{:.2} mm", op.stepdown))),
        (t!("tree.row.stepover"), crate::i18n::units::shown(format!("{:.2} mm", op.stepover))),
        (t!("tree.row.feed_speed"), crate::i18n::units::shown(format!("{:.0} mm/min · {:.0} 1/min", op.feed_rate, op.spindle_rpm))),
        (t!("tree.row.active"), if op.enabled { t!("common.yes").into() } else { t!("common.no").into() }),
    ]
}

fn feature_label(f: &crate::cam::feature::CamFeature) -> String {
    match f.kind {
        crate::cam::feature::FeatureKind::Hole => format!(
            "{} · {:.0}% · Ø{:.2}×{:.2}",
            f.name,
            f.confidence * 100.0,
            f.dimensions.primary,
            f.dimensions.depth
        ),
        crate::cam::feature::FeatureKind::Pocket | crate::cam::feature::FeatureKind::Slot => {
            format!(
                "{} · {:.0}% · {:.1}×{:.1}×{:.1}",
                f.name,
                f.confidence * 100.0,
                f.dimensions.primary,
                f.dimensions.secondary,
                f.dimensions.depth
            )
        }
        crate::cam::feature::FeatureKind::Boss => format!(
            "{} · {:.0}% · Ø{:.1}×{:.1}",
            f.name,
            f.confidence * 100.0,
            f.dimensions.primary,
            f.dimensions.depth
        ),
        crate::cam::feature::FeatureKind::Contour => format!(
            "{} · {:.0}% · L≈{:.0}",
            f.name,
            f.confidence * 100.0,
            f.dimensions.primary
        ),
        _ => format!(
            "{} · {:.0}% · {}",
            f.name,
            f.confidence * 100.0,
            f.kind.label()
        ),
    }
}

/// Measures of the tab row, drawn as the tabs of a web browser (2026-12-24).
const TAB_H: f32 = 27.0;
const TAB_PAD: f32 = 5.0;
const TAB_ICON: f32 = 14.0;
const TAB_ICON_GAP: f32 = 5.0;
const TAB_GAP: f32 = 1.0;
/// The „×“ of the last setup tab, with the space before it.
const TAB_CLOSE: f32 = 16.0;
const TAB_PLUS_W: f32 = 23.0;
/// Width over which a label that does not fit fades out.
const TAB_FADE: f32 = 16.0;

fn tab_label(ui: &egui::Ui, label: &str) -> std::sync::Arc<egui::Galley> {
    let font = egui::FontId::proportional(crate::ui::theme::metrics::FONT_BODY);
    ui.painter().layout_no_wrap(label.to_string(), font, egui::Color32::PLACEHOLDER)
}

/// One tab of the browser row: icon and label, on a rounded field when
/// active or under the pointer. With `close` a „×“ at its right end; returns
/// the response of the tab and that of the „×“.
fn tab_button(
    ui: &mut egui::Ui,
    icon: &'static str,
    label: &str,
    active: bool,
    width: f32,
    close: bool,
) -> (egui::Response, Option<egui::Response>) {
    let t = crate::ui::theme::tokens();
    let (rect, resp) = ui.allocate_exact_size(egui::vec2(width, TAB_H), egui::Sense::click());
    resp.widget_info(|| egui::WidgetInfo::selected(egui::WidgetType::SelectableLabel, true, active, label));
    // After the tab, so a click on it is not one on the tab.
    let x_resp = close.then(|| {
        let at = egui::pos2(rect.right() - TAB_PAD - 0.5 * (TAB_CLOSE - 2.0), rect.center().y);
        let r = ui.interact(egui::Rect::from_center_size(at, egui::Vec2::splat(TAB_CLOSE)), resp.id.with("close"), egui::Sense::click());
        r.widget_info(|| egui::WidgetInfo::labeled(egui::WidgetType::Button, true, "×"));
        r
    });
    if !ui.is_rect_visible(rect) {
        return (resp, x_resp);
    }
    let over_x = x_resp.as_ref().is_some_and(|x| x.hovered());
    let fill = match (active, resp.hovered() || over_x) {
        (true, _) => t.border,
        (false, true) => t.hover,
        (false, false) => t.panel,
    };
    let painter = ui.painter();
    painter.rect_filled(rect, egui::CornerRadius::same(7), fill);
    let icon_rect = egui::Rect::from_center_size(
        egui::pos2(rect.left() + TAB_PAD + TAB_ICON * 0.5, rect.center().y),
        egui::Vec2::splat(TAB_ICON),
    );
    crate::ui::svg_icons::paint(painter, icon_rect, icon, if active { 1.0 } else { 0.7 });
    let galley = tab_label(ui, label);
    let left = icon_rect.right() + TAB_ICON_GAP;
    let right = rect.right() - TAB_PAD - if close { TAB_CLOSE } else { 0.0 };
    let color = if active { t.text } else { t.text_dim };
    let cut = galley.size().x > right - left + 0.5;
    let clip = egui::Rect::from_min_max(egui::pos2(left, rect.top()), egui::pos2(if cut { right } else { rect.right() }, rect.bottom()));
    let clipped = painter.with_clip_rect(clip.intersect(ui.clip_rect()));
    clipped.galley(egui::pos2(left, rect.center().y - galley.size().y * 0.5), galley, color);
    if cut {
        // The label runs out into the field.
        let (l, r) = ((right - TAB_FADE).max(left), right);
        let mut mesh = egui::Mesh::default();
        for (x, c) in [(l, egui::Color32::TRANSPARENT), (r, fill)] {
            mesh.colored_vertex(egui::pos2(x, rect.top() + 2.0), c);
            mesh.colored_vertex(egui::pos2(x, rect.bottom() - 2.0), c);
        }
        mesh.add_triangle(0, 1, 2);
        mesh.add_triangle(2, 1, 3);
        clipped.add(egui::Shape::mesh(mesh));
    }
    if let Some(x) = &x_resp {
        if over_x {
            painter.rect_filled(x.rect, egui::CornerRadius::same(5), t.text_dim.gamma_multiply(0.35));
        }
        let stroke = egui::Stroke::new(1.3_f32, if active || over_x { t.text } else { t.text_dim });
        let (c, d) = (x.rect.center(), 3.5);
        painter.line_segment([c + egui::vec2(-d, -d), c + egui::vec2(d, d)], stroke);
        painter.line_segment([c + egui::vec2(-d, d), c + egui::vec2(d, -d)], stroke);
    }
    (resp, x_resp)
}

/// Short upright line between two tabs.
fn tab_divider(ui: &mut egui::Ui, shown: bool) {
    let (rect, _) = ui.allocate_exact_size(egui::vec2(1.0, TAB_H), egui::Sense::hover());
    if shown {
        let y = rect.center().y;
        let stroke = egui::Stroke::new(1.0_f32, crate::ui::theme::tokens().border);
        ui.painter().vline(rect.center().x, (y - 8.0)..=(y + 8.0), stroke);
    }
}

/// The command of the „+“ after the last tab.
pub const NEW_SETUP_TAB: &str = "clamping.add";

/// What a click in the tab row asks for.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) enum TabPick {
    Model,
    /// The tab of a clamping (its index).
    Setup(usize),
    /// „+“: a new clamping.
    NewSetup,
    /// „×“ of the last clamping (its index): ask, then delete it.
    DeleteSetup(usize),
}

/// Names of the setup tabs (one per clamping: „Setup 1“ while there is
/// only one) and the one worked on.
pub(crate) fn setup_tabs(state: &AppState) -> (Vec<String>, usize) {
    state.clamping_names().unwrap_or_else(|| (vec![t!("clamping.name", n = 1).to_string()], 0))
}

/// M63 — tab row of the browser panel (active tab on a rounded field): Modell, then
/// one tab per clamping, „Setup 1“, „Setup 2“ … (2026-12-23), and a „+“
/// after the last that clamps the milled part anew.
fn browser_tabs(ui: &mut egui::Ui, state: &mut AppState) {
    if let Some(pick) = browser_tab_row(ui, state) {
        apply_tab_pick(state, pick);
    }
    ui.separator();
}

fn browser_tab_row(ui: &mut egui::Ui, state: &AppState) -> Option<TabPick> {
    let (names, active) = setup_tabs(state);
    let on = (state.browser_tab == crate::app::state::BrowserTab::Setup).then_some(active);
    draw_tab_row(ui, &names, on, crate::app::commands::availability(NEW_SETUP_TAB, state, false).err())
}

/// The row itself: `on` the active setup tab (`None`: Modell), `why_not`
/// the reason the „+“ cannot be used yet.
fn draw_tab_row(ui: &mut egui::Ui, names: &[String], on: Option<usize>, why_not: Option<&str>) -> Option<TabPick> {
    let mut pick = None;
    // Icon, label, active, what a click asks for.
    let mut tabs = vec![("obj_part", crate::app::state::BrowserTab::Modell.label().to_string(), on.is_none(), TabPick::Model)];
    tabs.extend(names.iter().enumerate().map(|(i, name)| {
        ("obj_fixture", name.clone(), on == Some(i), TabPick::Setup(i))
    }));
    // As wide as the label, so its number stays readable: many tabs wrap.
    let room = ui.available_width();
    ui.horizontal_wrapped(|ui| {
        ui.spacing_mut().item_spacing.x = TAB_GAP;
        for (i, (icon, label, on, what)) in tabs.iter().enumerate() {
            let wide = (2.0 * TAB_PAD + TAB_ICON + TAB_ICON_GAP + tab_label(ui, label).size().x).ceil() + 1.0;
            // Only the last setup can go: the later ones stand on its stock.
            let close = names.len() > 1 && *what == TabPick::Setup(names.len() - 1);
            let wide = wide + if close { TAB_CLOSE } else { 0.0 };
            let (mut resp, x) = tab_button(ui, icon, label, *on, wide.min(room), close);
            if x.is_some_and(|x| x.on_hover_text(t!("clamping.delete_tip", name = label.clone())).clicked()) {
                pick = Some(TabPick::DeleteSetup(names.len() - 1));
            }
            if wide > room {
                resp = resp.on_hover_text(label);
            }
            resp = resp.on_hover_text(if *what == TabPick::Model { t!("tree.model_tab_tip") } else { t!("clamping.tree_tip") });
            if resp.clicked() {
                pick = Some(*what);
            }
            // No line beside the active tab: its field sets it off.
            tab_divider(ui, !on && !tabs.get(i + 1).is_some_and(|n| n.2));
        }
        let t = crate::ui::theme::tokens();
        let sense = if why_not.is_none() { egui::Sense::click() } else { egui::Sense::hover() };
        let (rect, resp) = ui.allocate_exact_size(egui::vec2(TAB_PLUS_W, TAB_H), sense);
        resp.widget_info(|| egui::WidgetInfo::labeled(egui::WidgetType::Button, why_not.is_none(), "+"));
        if resp.hovered() && why_not.is_none() {
            ui.painter().rect_filled(rect, egui::CornerRadius::same(7), t.hover);
        }
        let stroke = egui::Stroke::new(1.5_f32, if why_not.is_none() { t.text } else { t.border });
        let c = rect.center();
        ui.painter().hline((c.x - 5.5)..=(c.x + 5.5), c.y, stroke);
        ui.painter().vline(c.x, (c.y - 5.5)..=(c.y + 5.5), stroke);
        let resp = match why_not {
            None => resp.on_hover_text(t!("tree.setup_new_tip", n = names.len() + 1)),
            Some(why) => resp.on_hover_text(why),
        };
        if resp.clicked() {
            pick = Some(TabPick::NewSetup);
        }
    });
    pick
}

pub(crate) fn apply_tab_pick(state: &mut AppState, pick: TabPick) {
    use crate::app::state::BrowserTab;
    match pick {
        TabPick::Model => state.browser_tab = BrowserTab::Modell,
        TabPick::DeleteSetup(k) => match state.delete_clamping_blocked(k) {
            None => state.confirm_delete_clamping = Some(k),
            Some(why) => state.status = why.into(),
        },
        TabPick::Setup(k) => {
            state.browser_tab = BrowserTab::Setup;
            let (names, active) = setup_tabs(state);
            if k != active && k < names.len() {
                state.status = match state.switch_clamping(k) {
                    Ok(crate::app::project_io::ProjectLoad::Queued) => t!("clamping.switching", name = names[k].clone()).into(),
                    Ok(_) => std::mem::take(&mut state.status),
                    Err(e) => e,
                };
            }
        }
        TabPick::NewSetup => {
            let mut dialogs = crate::app::commands::NativeDialogs;
            let mut cctx = crate::app::commands::CommandCtx::new(&mut dialogs, false);
            if crate::app::commands::run(NEW_SETUP_TAB, state, &mut cctx) == crate::app::commands::Dispatch::Ran {
                state.browser_tab = BrowserTab::Setup;
            }
        }
    }
}

/// M62 — id of the „Features“ folder of a body (stable, for auto-open).
fn feat_folder_id(body_id: crate::scene::object_id::BodyId) -> egui::Id {
    egui::Id::new(("tree_feat_folder", body_id.0))
}

/// M62 — id of the property branch of a feature.
pub fn feat_branch_id(id: FeatureId) -> egui::Id {
    egui::Id::new(("feat_branch", id))
}

fn set_open(ctx: &egui::Context, id: egui::Id, open: bool) {
    let mut cs = CollapsingState::load_with_default_open(ctx, id, false);
    cs.set_open(open);
    cs.store(ctx);
}

/// M62 — a newly selected feature (browser, viewport pick, strategy tiles)
/// opens its body folder once and is scrolled into view. Its property branch
/// stays as it is — it opens only via its arrow.
/// Not while an operation is selected (that selects the op's feature too).
fn feature_to_reveal(ui: &egui::Ui, state: &AppState) -> Option<FeatureId> {
    let key = egui::Id::new("feat_branch_last_selected");
    let sel = if state.cam_engine.selected_operation.is_some() {
        None
    } else {
        state.cam_engine.selected_feature
    };
    let last: Option<FeatureId> = ui.ctx().memory(|m| m.data.get_temp(key)).flatten();
    if sel == last {
        return None;
    }
    ui.ctx().memory_mut(|m| m.data.insert_temp(key, sel));
    let id = sel?;
    let f = state.cam_engine.feature(id)?;
    set_open(ui.ctx(), if f.picked { picks_folder_id() } else { feat_folder_id(f.body_id) }, true);
    Some(id)
}

/// M62 — one feature row (active checkbox + label) with its property branch.
fn feature_row(
    ui: &mut egui::Ui,
    state: &AppState,
    f: &crate::cam::feature::CamFeature,
    reveal: Option<FeatureId>,
    feat_select: &mut Option<FeatureId>,
    feat_toggle: &mut Option<(FeatureId, bool)>,
    feat_edit: &mut Option<(FeatureId, crate::ui::feature_branch::FeatureEdit)>,
    feat_delete: &mut Vec<FeatureId>,
    feat_open: &mut Option<FeatureId>,
) {
    let selected = state.cam_engine.marked_features().contains(&f.id);
    CollapsingState::load_with_default_open(ui.ctx(), feat_branch_id(f.id), false)
        .show_header(ui, |ui| {
            let mut en = f.enabled;
            if ui
                .checkbox(&mut en, "")
                .on_hover_text(t!("tree.feature_enabled_tip"))
                .changed()
            {
                *feat_toggle = Some((f.id, en));
            }
            crate::ui::svg_icons::row_icon(
                ui,
                crate::ui::svg_icons::for_feature(f.kind),
                16.0,
                if f.enabled { 1.0 } else { 0.45 },
            );
            let resp = ui
                .selectable_label(selected, feature_label(f))
                .on_hover_text(t!("tree.feature_tip", kind = f.kind.label(), body = f.body_id.0));
            if reveal == Some(f.id) {
                // Vertical only: the list also scrolls sideways, and a wide row
                // must not shift it to the right.
                let r = egui::Rect::from_x_y_ranges(ui.clip_rect().x_range(), resp.rect.y_range());
                ui.scroll_to_rect(r, Some(egui::Align::TOP));
            }
            if resp.clicked() {
                *feat_select = Some(f.id);
            }
            resp.context_menu(|ui| {
                // On a marked row: for all marked ones, else for this one.
                let marked = state.cam_engine.marked_features();
                let ids = if marked.contains(&f.id) { marked } else { vec![f.id] };
                let ops = state.cam_engine.operations.iter().filter(|o| ids.contains(&o.feature_id)).count();
                // A drawing or text laid on: its window again.
                if ids.len() == 1 && crate::cam::engrave_template::is_template(f) {
                    let free = state.drawing_job.is_none();
                    let r = ui.add_enabled(free, menu_entry(ui.ctx(), Some("settings"), t!("tree.feature.edit")));
                    if r.on_hover_text(t!("tree.feature.edit_tip")).clicked() {
                        *feat_open = Some(f.id);
                        ui.close_menu();
                    }
                }
                let what = if ids.len() > 1 { t!("tree.feature.delete_n", n = ids.len()) } else { t!("tree.feature.delete").to_string() };
                let tip = if ops > 0 { t!("tree.feature.delete_tip_ops", n = ops) } else { t!("tree.feature.delete_tip").to_string() };
                if ui.add(menu_entry(ui.ctx(), Some("delete"), what)).on_hover_text(tip).clicked() {
                    *feat_delete = ids;
                    ui.close_menu();
                }
            });
            // Hole Ø = core drill of a table thread, no thread yet: a hint,
            // never an operation of its own (it can be a clearance hole).
            let has_thread_op = state
                .cam_engine
                .operations
                .iter()
                .any(|o| o.feature_id == f.id && matches!(o.kind, crate::cam::OperationKind::ThreadMilling | crate::cam::OperationKind::Tapping));
            // The STEP file names the thread: that first.
            if let Some(t) = f.step_thread.as_ref().filter(|_| !has_thread_op) {
                let des = t.designation();
                let mut hover = if t.text.is_empty() {
                    t!("tree.thread.cylinder", d = format!("{:.3}", t.nominal_d))
                } else {
                    t!("tree.thread.callout", text = &t.text)
                };
                if t.pitch_assumed {
                    hover.push_str(&t!("tree.thread.pitch_assumed", pitch = t.pitch));
                }
                if t.length > 0.0 {
                    hover.push_str(&t!("tree.thread.length", len = format!("{:.2}", t.length)));
                }
                if let Some(m) = t.modeled_d {
                    hover.push_str(&t!(
                        "tree.thread.modeled_nominal",
                        m = format!("{m:.2}"),
                        core = format!("{:.2}", f.dimensions.primary)
                    ));
                }
                hover.push_str(t!("tree.thread.click_creates"));
                let label = if t.pitch_assumed { t!("tree.thread.button_assumed", des = &des) } else { t!("tree.thread.button", des = &des) };
                if ui.small_button(label).on_hover_text(hover).clicked() {
                    *feat_edit = Some((f.id, crate::ui::feature_branch::FeatureEdit::ThreadInCoreHole(t.series, t.nominal_d, t.pitch)));
                }
            } else if let Some((se, d, p)) = crate::cam::thread::core_hole_hint(f).filter(|_| !has_thread_op) {
                let des = crate::cam::thread::designation(se, d, p);
                if ui
                    .small_button(t!("tree.thread.core_hole", des = &des))
                    .on_hover_text(t!(
                        "tree.thread.core_hole_tip",
                        d = format!("{:.2}", f.dimensions.primary),
                        des = &des,
                        core = format!("{:.3}", d - p)
                    ))
                    .clicked()
                {
                    *feat_edit = Some((f.id, crate::ui::feature_branch::FeatureEdit::ThreadInCoreHole(se, d, p)));
                }
            }
        })
        .body(|ui| {
            if let Some(e) = crate::ui::feature_branch::show(ui, state, f) {
                *feat_edit = Some((f.id, e));
            }
        });
}

fn picks_folder_id() -> egui::Id {
    egui::Id::new("tree_picks_folder")
}

/// Clicked chains become features: they move to the folder of their body,
/// which opens for them.
pub(crate) fn take_over_picks(state: &mut AppState, ids: &[FeatureId]) {
    let names: Vec<_> = ids.iter().filter_map(|id| state.cam_engine.feature(*id)).map(|f| f.name.clone()).collect();
    let what = match names.as_slice() {
        [] => return,
        [one] => one.clone(),
        _ => t!("op_dialog.features_n", n = names.len()),
    };
    state.undoable(&t!("undo.what.edit", name = what), |s| s.cam_engine.take_over_picks(ids));
    state.status = t!("tree.picks.taken", name = what);
}

/// What was clicked in the view and is no feature yet: taken over or dropped
/// here, or taken over by itself with its first operation.
fn show_picks(ui: &mut egui::Ui, state: &AppState, feat_select: &mut Option<FeatureId>, taken: &mut Vec<FeatureId>, dropped: &mut Vec<FeatureId>) {
    let picks: Vec<_> = state.cam_engine.loose_picks().collect();
    if picks.is_empty() {
        return;
    }
    let marked = state.cam_engine.marked_features();
    // (Asked only for a pick: the features' folders ask for the others.)
    let reveal = picks.iter().any(|f| state.cam_engine.selected_feature == Some(f.id)).then(|| feature_to_reveal(ui, state)).flatten();
    let all = || picks.iter().map(|f| f.id).collect::<Vec<_>>();
    CollapsingState::load_with_default_open(ui.ctx(), picks_folder_id(), true)
        .show_header(ui, |ui| {
            ui.label(egui::RichText::new(t!("tree.picks.folder", n = picks.len())).strong()).on_hover_text(t!("tree.picks.folder_tip"));
            if picks.len() > 1 {
                if ui.small_button(t!("tree.picks.take_all")).on_hover_text(t!("tree.picks.take_tip")).clicked() {
                    *taken = all();
                }
                if ui.small_button(t!("tree.picks.drop_all")).on_hover_text(t!("tree.picks.drop_tip")).clicked() {
                    *dropped = all();
                }
            }
        })
        .body(|ui| {
            for f in &picks {
                let row = ui.horizontal(|ui| {
                    // The buttons first: a long name must not push them out.
                    if ui.small_button(t!("tree.picks.take")).on_hover_text(t!("tree.picks.take_tip")).clicked() {
                        *taken = vec![f.id];
                    }
                    if ui.small_button("✕").on_hover_text(t!("tree.picks.drop_tip")).clicked() {
                        *dropped = vec![f.id];
                    }
                    crate::ui::svg_icons::row_icon(ui, crate::ui::svg_icons::for_feature(f.kind), 16.0, 1.0);
                    let name = ui.selectable_label(marked.contains(&f.id), feature_label(f));
                    if name.clicked() {
                        *feat_select = Some(f.id);
                    }
                    name.context_menu(|ui| {
                        // On a marked row: for all marked picks.
                        let ids = if marked.contains(&f.id) { picks.iter().map(|p| p.id).filter(|id| marked.contains(id)).collect() } else { vec![f.id] };
                        if ui.add(menu_entry(ui.ctx(), None, t!("tree.picks.take_menu"))).on_hover_text(t!("tree.picks.take_tip")).clicked() {
                            *taken = ids;
                            ui.close_menu();
                        } else if ui.add(menu_entry(ui.ctx(), Some("delete"), t!("tree.picks.drop_menu"))).on_hover_text(t!("tree.picks.drop_tip")).clicked() {
                            *dropped = ids;
                            ui.close_menu();
                        }
                    });
                });
                if reveal == Some(f.id) {
                    let r = egui::Rect::from_x_y_ranges(ui.clip_rect().x_range(), row.response.rect.y_range());
                    ui.scroll_to_rect(r, None);
                }
            }
        });
    ui.separator();
}

fn show_feature_children(
    ui: &mut egui::Ui,
    state: &AppState,
    body_id: crate::scene::object_id::BodyId,
    feat_select: &mut Option<FeatureId>,
    feat_toggle: &mut Option<(FeatureId, bool)>,
    feat_edit: &mut Option<(FeatureId, crate::ui::feature_branch::FeatureEdit)>,
    feat_delete: &mut Vec<FeatureId>,
    feat_open: &mut Option<FeatureId>,
) {
    let features: Vec<_> = state
        .cam_engine
        .features
        .iter()
        .filter(|f| f.body_id == body_id && !f.picked)
        .cloned()
        .collect();
    if features.is_empty() {
        return;
    }
    let reveal = feature_to_reveal(ui, state);
    CollapsingState::load_with_default_open(ui.ctx(), feat_folder_id(body_id), false)
        .show_header(ui, |ui| {
            ui.label(egui::RichText::new(t!("tree.features_folder", n = features.len())).strong());
        })
        .body(|ui| {
            for f in &features {
                feature_row(ui, state, f, reveal, feat_select, feat_toggle, feat_edit, feat_delete, feat_open);
            }
        });
}

/// M62 — features whose body is not part of the scene tree.
fn show_orphan_features(
    ui: &mut egui::Ui,
    state: &AppState,
    feat_select: &mut Option<FeatureId>,
    feat_toggle: &mut Option<(FeatureId, bool)>,
    feat_edit: &mut Option<(FeatureId, crate::ui::feature_branch::FeatureEdit)>,
    feat_delete: &mut Vec<FeatureId>,
    feat_open: &mut Option<FeatureId>,
) {
    let bodies: std::collections::HashSet<_> =
        state.scene.objects.iter().filter_map(|o| o.cad_body_id).collect();
    let orphans: Vec<_> = state
        .cam_engine
        .features
        .iter()
        .filter(|f| !bodies.contains(&f.body_id) && !f.picked)
        .cloned()
        .collect();
    if orphans.is_empty() {
        return;
    }
    let reveal = feature_to_reveal(ui, state);
    egui::CollapsingHeader::new(t!("tree.features_orphan", n = orphans.len()))
        .id_salt("tree_feat_orphans")
        .default_open(true)
        .show(ui, |ui| {
            for f in &orphans {
                feature_row(ui, state, f, reveal, feat_select, feat_toggle, feat_edit, feat_delete, feat_open);
            }
        })
        .header_response
        .on_hover_text(t!("tree.features_orphan_tip"));
}

fn show_node(
    ui: &mut egui::Ui,
    state: &mut AppState,
    id: CadObjectId,
    depth: u32,
    select: &mut Option<(CadObjectId, bool)>,
    toggle_vis: &mut Option<(CadObjectId, bool)>,
    fit_id: &mut Option<CadObjectId>,
    feat_select: &mut Option<FeatureId>,
    feat_toggle: &mut Option<(FeatureId, bool)>,
    feat_edit: &mut Option<(FeatureId, crate::ui::feature_branch::FeatureEdit)>,
    feat_delete: &mut Vec<FeatureId>,
    feat_open: &mut Option<FeatureId>,
) {
    let Some(obj) = state.scene.get(id) else {
        return;
    };
    // Library / preview cutters belong in the tool table, not the model structure.
    if matches!(obj.kind, ObjectKind::CuttingTool | ObjectKind::ToolHolder) {
        return;
    }
    // The plasma cutter has no table: no row for it either.
    if obj.kind == ObjectKind::MachineTable && state.cam.is_plasma() {
        return;
    }
    let children = obj.children.clone();
    let name = obj.name.clone();
    let kind = obj.kind;
    let kind_name = kind.display_name();
    let local_vis = obj.visible;
    let effective = state.scene.is_effectively_visible(id);
    let selected = obj.selected;
    let body_id = obj.cad_body_id;

    let icon = crate::ui::svg_icons::for_object(kind);

    let text = if effective {
        name.clone()
    } else {
        t!("tree.hidden_name", name = &name)
    };

    let feat_count = body_id
        .map(|bid| {
            state
                .cam_engine
                .features
                .iter()
                .filter(|f| f.body_id == bid && !f.picked)
                .count()
        })
        .unwrap_or(0);
    let has_body_details = body_id.is_some()
        && state
            .document
            .as_ref()
            .and_then(|d| body_id.and_then(|b| d.find_body(b)))
            .is_some();
    let has_branch = !children.is_empty() || feat_count > 0 || has_body_details;

    // M75: every object has a branch — at least its properties (the former
    // properties panel). Leaves start closed.
    if false {
        // Leaf row — no collapse arrow.
        ui.horizontal(|ui| {
            ui.add_space(18.0); // align with rows that have a ▶
            let mut vis = local_vis;
            if ui
                .checkbox(&mut vis, "")
                .on_hover_text(t!("tree.visibility"))
                .changed()
            {
                *toggle_vis = Some((id, vis));
            }
            crate::ui::svg_icons::row_icon(ui, icon, 16.0, if effective { 1.0 } else { 0.45 });
            let label = ui.selectable_label(selected, text).on_hover_text(kind_name);
            if label.clicked() {
                let multi = ui.input(|i| i.modifiers.command);
                *select = Some((id, multi));
            }
            if label.double_clicked() {
                *select = Some((id, false));
                *fit_id = Some(id);
            }
        });
        return;
    }

    // Roles of a body, or of all bodies below an assembly.
    let role = state.scene.get(id).filter(|o| o.cad_body_id.is_some()).and_then(|o| o.body_role());
    let several = state.document.as_ref().is_some_and(|d| d.bodies.len() > 1);
    let mut pick = None;
    let collapse_id = ui.make_persistent_id(("tree_node", id.0));
    let default_open = depth < 2 && has_branch;
    CollapsingState::load_with_default_open(ui.ctx(), collapse_id, default_open)
        .show_header(ui, |ui| {
            let mut vis = local_vis;
            if ui
                .checkbox(&mut vis, "")
                .on_hover_text(t!("tree.visibility"))
                .changed()
            {
                *toggle_vis = Some((id, vis));
            }
            crate::ui::svg_icons::row_icon(ui, icon, 16.0, if effective { 1.0 } else { 0.45 });
            let label = ui.selectable_label(selected, text).on_hover_text(kind_name);
            if label.clicked() {
                let multi = ui.input(|i| i.modifiers.command);
                *select = Some((id, multi));
            }
            if label.double_clicked() {
                *select = Some((id, false));
                if state.cam.stock_object == Some(id) {
                    pick = Some(PartPick::EditStock);
                } else {
                    *fit_id = Some(id);
                }
            }
            if has_part_menu(state, id) {
                label.context_menu(|ui| pick = part_menu(ui, state, id).or(pick));
            }
            match role {
                Some(r @ BodyRole::Unclassified) => {
                    ui.colored_label(ui.visuals().warn_fg_color, format!("⚠ {}", r.label())).on_hover_text(r.tip());
                }
                Some(r) if several || r != BodyRole::FinishedPart => {
                    ui.weak(format!("[{}]", r.label())).on_hover_text(r.tip());
                }
                _ => {}
            }
            if feat_count > 0 {
                ui.weak(format!("({feat_count})"));
            }
        })
        .body(|ui| {
            egui::CollapsingHeader::new(egui::RichText::new(t!("tree.properties")).small())
                .id_salt(("obj_props", id.0))
                .default_open(false)
                .show(ui, |ui| {
                    crate::ui::properties::show_object_props(ui, state, id);
                })
                .header_response
                .on_hover_text(t!("tree.properties_tip"));
            for child in &children {
                show_node(
                    ui,
                    state,
                    *child,
                    depth + 1,
                    select,
                    toggle_vis,
                    fit_id,
                    feat_select,
                    feat_toggle,
                    feat_edit,
                    feat_delete,
                    feat_open,
                );
            }
            if let Some(body_id) = body_id {
                if let Some(doc) = &state.document {
                    if let Some(body) = doc.find_body(body_id) {
                        ui.weak(t!(
                            "tree.body_topology",
                            faces = body.faces.len(),
                            edges = body.edges.len(),
                            vertices = body.vertices.len()
                        ));
                    }
                }
                show_feature_children(ui, state, body_id, feat_select, feat_toggle, feat_edit, feat_delete, feat_open);
            }
        });
    if let Some(p) = pick {
        apply_part_pick(state, id, p);
    }
}

/// What was chosen in the menu of a part ([`part_menu`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) enum PartPick {
    /// This part only.
    Plan,
    PlanAll,
    /// The stock dialog: nothing is planned without a stock.
    Stock,
    /// The stock dialog with the values of the stock there is.
    EditStock,
    Role(BodyRole),
    RemovePart,
    RemoveModel,
    Copies(u32),
}

/// A body, an assembly, the stock or a copy on the plasma sheet: right click opens
/// [`part_menu`], in the browser and in the view.
pub(crate) fn has_part_menu(state: &AppState, id: CadObjectId) -> bool {
    state.cam.is_part_copy(id)
        || state.cam.stock_object == Some(id)
        || state.scene.get(id).is_some_and(|o| {
            (o.cad_body_id.is_some() && o.body_role().is_some())
                || (state.document.is_some() && (o.kind == ObjectKind::Assembly || state.scene.model_object_ids().contains(&id)))
        })
}

/// The menu of a part, the same in the browser and in the view.
pub(crate) fn part_menu(ui: &mut egui::Ui, state: &AppState, id: CadObjectId) -> Option<PartPick> {
    let mut pick = None;
    // A copy on the plasma sheet: one copy fewer, or none.
    if state.cam.is_part_copy(id) {
        let copies = state.cam.tool_library.machine.cutter().copies.max(1);
        if ui.add(menu_entry(ui.ctx(), Some("part_remove"), t!("tree.copy.remove"))).on_hover_text(t!("tree.copy.remove_tip")).clicked() {
            pick = Some(PartPick::Copies(copies - 1));
        }
        if ui.add(menu_entry(ui.ctx(), Some("delete"), t!("tree.copy.remove_all"))).on_hover_text(t!("tree.copy.remove_all_tip")).clicked() {
            pick = Some(PartPick::Copies(1));
        }
    } else if state.cam.stock_object == Some(id) {
        let can = crate::app::commands::can_edit_stock(state);
        let r = ui.add_enabled(can.is_ok(), menu_entry(ui.ctx(), Some("settings"), t!("tree.edit_stock"))).on_hover_text(t!("tree.edit_stock_tip"));
        if r.clicked() {
            pick = Some(PartPick::EditStock);
        }
        // Greyed: why.
        if let Err(why) = can {
            ui.label(egui::RichText::new(why).small().weak());
        }
    } else {
        let several = state.document.as_ref().is_some_and(|d| d.bodies.len() > 1);
        let role = state.scene.get(id).filter(|o| o.cad_body_id.is_some()).and_then(|o| o.body_role());
        if state.document.is_some() && state.scene.model_object_ids().contains(&id) {
            if several && role == Some(BodyRole::FinishedPart) && part_plan_button(ui, state) {
                pick = Some(PartPick::Plan);
            }
            let can = crate::app::commands::can_plan_features(state, false);
            let all = if several { t!("tree.plan_all") } else { t!("tree.plan_auto") };
            if ui.add_enabled(can.is_ok(), menu_entry(ui.ctx(), Some("plan_auto"), all)).clicked() {
                pick = Some(PartPick::PlanAll);
            }
            // Greyed: why, and the way on.
            if let Err(why) = can {
                ui.label(egui::RichText::new(why).small().weak());
                if !state.cam.is_plasma() && state.cam.stock.is_none() && ui.add(menu_entry(ui.ctx(), Some("stock_model"), t!("tree.make_stock"))).clicked() {
                    pick = Some(PartPick::Stock);
                }
            }
            ui.separator();
        }
        if let Some(r) = role_buttons(ui, role) {
            pick = Some(PartPick::Role(r));
        }
        if state.document.is_some() && state.scene.model_object_ids().contains(&id) {
            ui.separator();
            // Arranged parts: one of them can go, the others stay.
            let arranged = several && role.is_some() && state.document.as_ref().is_some_and(|d| crate::cad::arrange::record_of(&d.source_path).is_some());
            if arranged {
                let can = crate::app::commands::can_add_parts(state, false);
                let r = ui.add_enabled(can.is_ok(), menu_entry(ui.ctx(), Some("part_remove"), t!("tree.model.remove_part"))).on_hover_text(t!("tree.model.remove_part_tip"));
                let r = if let Err(why) = can { r.on_disabled_hover_text(why) } else { r };
                if r.clicked() {
                    pick = Some(PartPick::RemovePart);
                }
            }
            let all = if arranged { t!("tree.model.remove_all") } else { t!("tree.model.remove") };
            if ui.add(menu_entry(ui.ctx(), Some("delete"), all)).on_hover_text(t!("tree.model.remove_tip")).clicked() {
                pick = Some(PartPick::RemoveModel);
            }
        }
    }
    if pick.is_some() {
        ui.close_menu();
    }
    pick
}

/// Does what was chosen for the part `id`.
pub(crate) fn apply_part_pick(state: &mut AppState, id: CadObjectId, pick: PartPick) {
    // On one of several selected bodies: all of them.
    let ids = if state.scene.selection.contains(&id) { state.scene.selection.clone() } else { vec![id] };
    match pick {
        PartPick::Plan => {
            if let Some(b) = state.scene.get(id).and_then(|o| o.cad_body_id) {
                crate::app::commands::run_part_plan(state, &[b]);
            }
        }
        PartPick::PlanAll => crate::app::commands::run_auto_plan(state),
        PartPick::Stock => crate::app::commands::open_stock_dialog(state),
        PartPick::EditStock => crate::app::commands::open_stock_edit(state),
        PartPick::Role(r) => state.set_body_role(&ids, r),
        PartPick::RemovePart => {
            let bodies: Vec<_> = ids.iter().filter_map(|i| state.scene.get(*i)?.cad_body_id).collect();
            state.ask_drop_parts(&bodies);
        }
        PartPick::RemoveModel => state.confirm_remove_model = true,
        PartPick::Copies(n) => set_copies(state, n),
    }
}

/// Right click on a workpiece in the view: the menu of its browser row, with
/// the name of the part above it.
pub(crate) fn view_part_menu(state: &mut AppState) {
    let Some(resp) = state.viewport.response.take() else { return };
    let Some(id) = state.viewport.menu_object else { return };
    let Some(name) = state.scene.get(id).map(|o| o.name.clone()).filter(|_| has_part_menu(state, id)) else {
        state.viewport.menu_object = None;
        return;
    };
    let mut pick = None;
    resp.context_menu(|ui| {
        ui.strong(name);
        ui.separator();
        pick = part_menu(ui, state, id);
    });
    if let Some(p) = pick {
        state.viewport.menu_object = None;
        apply_part_pick(state, id, p);
    }
}

/// One entry per role, the current one marked; the one clicked.
pub(crate) fn role_buttons(ui: &mut egui::Ui, now: Option<BodyRole>) -> Option<BodyRole> {
    ui.weak(t!("roles.title"));
    let icon = |r: BodyRole| match r {
        BodyRole::FinishedPart => "obj_part",
        BodyRole::Stock => "obj_stock",
        BodyRole::Fixture => "obj_fixture",
        BodyRole::Reference => "style_hidden",
        BodyRole::Unclassified => "obj_other",
    };
    BodyRole::ALL
        .into_iter()
        .filter(|r| ui.add(menu_entry(ui.ctx(), Some(icon(*r)), r.label()).selected(now == Some(*r))).on_hover_text(r.tip()).clicked())
        .last()
}

/// The number of copies on the plasma sheet changed in the browser: kept,
/// and the sheet planned again (as „Übernehmen“ in the copies window).
pub(crate) fn set_copies(state: &mut AppState, n: u32) {
    let n = n.max(1);
    state.cam.tool_library.machine.cutter_mut().copies = n;
    crate::ui::setup_window::library_changed(state);
    state.plasma_replan = true;
    state.status = if n == 1 { t!("tree.copy.none_left").into() } else { t!("tree.copy.left", n = n - 1) };
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cam::toolpath::{Toolpath, ToolpathPoint};
    use glam::DVec3;

    /// Without a part: one tab „Setup 1“, the „+“ has nothing to clamp;
    /// the row draws and asks for nothing by itself.
    #[test]
    fn one_setup_tab_without_a_part() {
        let mut s = AppState::new();
        assert_eq!(setup_tabs(&s), (vec!["Setup 1".to_string()], 0));
        assert!(crate::app::commands::availability("clamping.add", &s, false).is_err());
        apply_tab_pick(&mut s, TabPick::NewSetup);
        assert!(s.clampings.is_empty());
        apply_tab_pick(&mut s, TabPick::Setup(0));
        assert_eq!(s.browser_tab, crate::app::state::BrowserTab::Setup);
        let ctx = egui::Context::default();
        let _ = ctx.run(egui::RawInput::default(), |ctx| {
            egui::CentralPanel::default().show(ctx, |ui| assert_eq!(browser_tab_row(ui, &s), None));
        });
    }

    /// 2026-12-30: the stock's row opens its dialog, by a double click and
    /// from the menu of the right click.
    #[test]
    fn the_stock_row_opens_the_stock_dialog() {
        let mut s = AppState::new();
        let part = crate::geometry::bounding_box::Aabb { min: DVec3::ZERO, max: DVec3::new(50.0, 40.0, 10.0) };
        s.cam.set_stock_from_aabb(&mut s.scene, part, 2.0).unwrap();
        let id = s.cam.stock_object.unwrap();
        assert!(has_part_menu(&s, id));
        for menu in [false, true] {
            s.status.clear();
            let ctx = egui::Context::default();
            let frame = |s: &mut AppState, time: f64, events: Vec<egui::Event>| {
                let screen_rect = Some(egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(600.0, 500.0)));
                let mut fit = None;
                let out = ctx.run(egui::RawInput { events, screen_rect, time: Some(time), ..Default::default() }, |ctx| {
                    egui::CentralPanel::default().show(ctx, |ui| {
                        show_node(ui, s, id, 0, &mut None, &mut None, &mut fit, &mut None, &mut None, &mut None, &mut Vec::new(), &mut None);
                    });
                });
                assert_eq!(fit, None);
                fn texts(shape: &egui::Shape, out: &mut Vec<(String, egui::Pos2)>) {
                    match shape {
                        egui::Shape::Text(t) => out.push((t.galley.text().to_string(), t.visual_bounding_rect().center())),
                        egui::Shape::Vec(v) => v.iter().for_each(|s| texts(s, out)),
                        _ => {}
                    }
                }
                let mut found = Vec::new();
                out.shapes.iter().for_each(|c| texts(&c.shape, &mut found));
                found
            };
            let name = s.scene.get(id).unwrap().name.clone();
            let find = |f: &[(String, egui::Pos2)], what: &str| f.iter().find(|t| t.0.contains(what)).unwrap_or_else(|| panic!("{what}: {f:?}")).1;
            frame(&mut s, 0.0, vec![]);
            let at = find(&frame(&mut s, 0.1, vec![]), &name);
            let press = |button, pressed| egui::Event::PointerButton { pos: at, button, pressed, modifiers: Default::default() };
            frame(&mut s, 0.2, vec![egui::Event::PointerMoved(at)]);
            if menu {
                frame(&mut s, 0.3, vec![press(egui::PointerButton::Secondary, true)]);
                frame(&mut s, 0.35, vec![press(egui::PointerButton::Secondary, false)]);
                frame(&mut s, 0.4, vec![]);
                let f = frame(&mut s, 0.5, vec![]);
                find(&f, t!("tree.edit_stock"));
                // Without a model it is greyed, with the reason below it.
                let why = crate::app::commands::can_edit_stock(&s).unwrap_err();
                find(&f, &why);
            } else {
                for t in [0.3, 0.4] {
                    frame(&mut s, t, vec![press(egui::PointerButton::Primary, true)]);
                    frame(&mut s, t + 0.05, vec![press(egui::PointerButton::Primary, false)]);
                }
                // (Refused here, with the reason: there is no model.)
                assert_eq!(s.status, crate::app::commands::can_edit_stock(&s).unwrap_err());
            }
        }
    }

    #[test]
    fn run_time_reads_as_minutes_or_hours() {
        assert_eq!(run_time_text(245.0), "4:05 min");
        assert_eq!(run_time_text(3599.7), "1:00:00 h");
        assert_eq!(run_time_text(4350.0), "1:12:30 h");
    }

    /// A path changed in place (same points, another feed) is not shown with
    /// its old time.
    #[test]
    fn a_changed_feed_is_a_changed_path() {
        let pts = (0..1000).map(|i| ToolpathPoint::xyz(DVec3::new(i as f64, 0.0, 0.0), crate::cam::toolpath::MotionType::Feed)).collect();
        let mut tp = Toolpath::new(crate::scene::object_id::ToolpathId(1), "", pts);
        let before = path_fingerprint(&tp);
        assert_eq!(before, path_fingerprint(&tp));
        tp.points.iter_mut().for_each(|p| p.feed_rate = Some(500.0));
        assert_ne!(before, path_fingerprint(&tp));
    }
}

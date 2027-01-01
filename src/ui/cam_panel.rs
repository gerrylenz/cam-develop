//! CAM playback controls — multi-row layout so nothing clips on the right.
//! Panel height is stable: collision warnings never insert an extra row.

use crate::i18n::units::UnitField;
use crate::app::state::AppState;
use crate::cam::toolpath::MotionType;
use eframe::egui;

fn collision_message(state: &AppState) -> Option<String> {
    let col = state.cam.collision?;
    let mut msg = col.label().to_string();
    if state.cam.holder_colliding
        && !matches!(
            col,
            crate::cam::CollisionKind::HolderInMachineTable
                | crate::cam::CollisionKind::HolderInFixture
        )
    {
        msg.push_str(t!("cam_panel.plus_holder"));
    }
    Some(msg)
}

/// Desired floating playback card height, or `None` when hidden.
pub fn desired_height(state: &AppState) -> Option<f32> {
    if state.cam.toolpaths.is_empty() && state.cam.stock.is_none() {
        return None;
    }
    // Two rows: controls + position; pose, jumps and options.
    Some(64.0)
}

/// Rebuild the rest material after a jump (as every navigation does).
fn after_jump(state: &mut AppState, msg: Option<String>) {
    if let Some(msg) = msg {
        state.status = msg;
        if state.cam.show_remaining_mesh {
            let _ = state.cam.push_remaining_mesh(&mut state.scene);
            state.meshes_dirty = true;
        }
    }
}

pub fn show(ctx: &egui::Context, state: &mut AppState, card: egui::Rect, drag_bounds: egui::Rect) {
    use crate::ui::chrome::icon_only_button;
    if state.cam.toolpaths.is_empty() && state.cam.stock.is_none() {
        return;
    }
    let has_paths = !state.cam.toolpaths.is_empty();
    let tokens = crate::ui::theme::tokens();

    // The card's outer bottom edge sits on `card.bottom()` (gap above the
    // status bar): anchored at its bottom centre, the inner size is the card
    // minus the frame's margin and stroke, so it never grows over the gap.
    let frame = crate::ui::shell::floating_card_frame(crate::ui::shell::chrome_fill());
    let chrome = frame.total_margin().sum();
    let inner = (card.size() - chrome).max(egui::Vec2::ZERO);
    egui::Area::new(egui::Id::new("playback_card"))
        .pivot(egui::Align2::CENTER_BOTTOM)
        .fixed_pos(egui::pos2(card.center().x, card.bottom()))
        .order(egui::Order::Middle)
        .interactable(true)
        .show(ctx, |ui| {
            frame.show(ui, |ui| {
                ui.set_min_size(inner);
                ui.set_max_width(inner.x);
                ui.interact(ui.max_rect(), ui.id().with("playback_bg"), egui::Sense::click());
                ui.spacing_mut().item_spacing = egui::vec2(6.0, 4.0);

                // ── Row 1: controls, path, position, time ──
                ui.horizontal(|ui| {
                    // Fixed place (centred above the status bar): not draggable.
                    let _ = drag_bounds;
                    ui.colored_label(tokens.accent, egui::RichText::new("Playback").strong());
                    if !has_paths {
                        return;
                    }
                    let playing = state.cam.playback.playing;
                    if icon_only_button(ui, true, if playing { "pause" } else { "play" }, if playing { t!("cam_panel.pause") } else { t!("cam_panel.play") })
                        .clicked()
                    {
                        if playing {
                            state.cam.playback.playing = false;
                            // Refresh the removal when pausing (skipped during play).
                            let p = state.cam.playback.progress;
                            state.cam.request_seek_progress(&mut state.scene, p);
                            state.status = t!("cam_panel.pause_rebuild").into();
                            state.meshes_dirty = true;
                        } else {
                            state.cam.playback.play();
                        }
                    }
                    if icon_only_button(ui, true, "sim_start", t!("cam_panel.to_start")).clicked() {
                        if let Some(msg) = state.cam.jump_to_start() {
                            state.status = msg;
                        }
                        if state.cam.show_remaining_mesh {
                            let _ = state.cam.push_remaining_mesh(&mut state.scene);
                            state.meshes_dirty = true;
                        }
                    }
                    if icon_only_button(ui, true, "step_back", t!("cam_panel.step_back")).clicked() {
                        let m = state.cam.step_segment_back();
                        after_jump(state, m);
                    }
                    if icon_only_button(ui, true, "step_fwd", t!("cam_panel.step_fwd")).clicked() {
                        let m = state.cam.step_segment_forward();
                        after_jump(state, m);
                    }
                    ui.separator();

                    let paths = state.cam.toolpaths_for_playback(&state.cam_engine);
                    let active = state
                        .cam
                        .active_toolpath
                        .filter(|id| paths.iter().any(|(i, _)| i == id))
                        .or_else(|| paths.first().map(|(id, _)| *id));
                    // Silent repair must still rebuild Restmesh/GPU (Phase 10.5).
                    if state.cam.active_toolpath != active {
                        if let Some(tid) = active {
                            let _ = state.select_toolpath_gui(tid);
                        } else {
                            state.cam.active_toolpath = None;
                        }
                    }
                    let active = state.cam.active_toolpath;
                    let name = active
                        .and_then(|id| paths.iter().find(|(i, _)| *i == id))
                        .map(|(_, n)| n.as_str())
                        .unwrap_or("—");
                    ui.label(t!("cam_panel.path"));
                    egui::ComboBox::from_id_salt("cam-path").width(220.0).selected_text(name).show_ui(ui, |ui| {
                        for (id, name) in &paths {
                            if ui.selectable_label(active == Some(*id), name).clicked() {
                                let _ = state.select_toolpath_gui(*id);
                            }
                        }
                    }).response.on_hover_text(t!("cam_panel.path_tip"));

                    // Time on the right, the position fills the rest.
                    let time = state.cam.active_toolpath.and_then(|id| state.cam.toolpaths.get(&id)).map(|tp| {
                        let (elapsed, total) = crate::cam::path_walk::times(tp, state.cam.playback.progress);
                        format!(
                            "{} / {}",
                            crate::cam::format_cycle_time(elapsed),
                            crate::cam::format_cycle_time(total)
                        )
                    });
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if let Some(t) = time {
                            ui.monospace(t);
                        }
                        let w = (ui.available_width() - 8.0).max(80.0);
                        if state.cam.playback.playing && !state.cam.rest_is_behind() {
                            // No interactive slider while playing (egui could write the
                            // pre-tick value back and freeze progress).
                            let p = state.cam.playback.progress as f32;
                            ui.add(egui::ProgressBar::new(p).text(format!("{:.0} %", p * 100.0)).desired_width(w));
                        } else if state.cam.rest_material_stale || state.cam.pending_seek_progress.is_some() {
                            let p = state.cam.pending_seek_progress.unwrap_or(state.cam.playback.progress) as f32;
                            ui.add(egui::ProgressBar::new(p).text(t!("cam_panel.computing_rest")).desired_width(w));
                        } else {
                            let mut progress = state.cam.playback.progress;
                            ui.spacing_mut().slider_width = (w - 60.0).max(60.0);
                            if ui
                                .add(egui::Slider::new(&mut progress, 0.0..=1.0).show_value(true).custom_formatter(|v, _| format!("{:.0} %", v * 100.0)))
                                .on_hover_text(t!("cam_panel.progress_tip"))
                                .changed()
                            {
                                // Defer the rebuild: one frame busy, then the full rebuild.
                                state.cam.request_seek_progress(&mut state.scene, progress);
                                state.status = t!("cam_panel.rebuild").into();
                                state.meshes_dirty = true;
                            }
                        }
                    });
                });

                // ── Row 2: pose, jumps, options, collision ──
                ui.horizontal(|ui| {
                    if let Some(pose) = state.cam.current_pose() {
                        let mode = match pose.motion {
                            MotionType::Feed => "Feed",
                            MotionType::Rapid => "Rapid",
                        };
                        let p = shown_tool_position(state, pose.position);
                        let mut line = format!("{mode:<5} X {:>8.2}  Y {:>8.2}  Z {:>7.2}", p.x, p.y, p.z);
                        if let Some(f) = pose.feed_rate {
                            line.push_str(&format!("  F {f:.0}"));
                        }
                        if let Some(sp) = pose.spindle_rpm {
                            line.push_str(&format!("  S {sp:.0}"));
                        }
                        if let Some(a) = crate::app::sim_machine_pose::label(state) {
                            line.push_str(&format!("  {a}"));
                        }
                        if let Some(t) = pose.tool_number {
                            line.push_str(&format!("  T{t}"));
                        }
                        line.push_str(&format!("  {}", pose.spindle.label()));
                        if pose.coolant.is_on() {
                            line.push_str(&format!(" {}", pose.coolant.label()));
                        }
                        if let Some(stop) = pose.program_stop.label() {
                            line.push_str(&format!("  {stop}"));
                        }
                        ui.monospace(line);
                    }
                    if has_paths {
                        let has_stops = state.cam.active_path().is_some_and(crate::cam::path_walk::has_program_stops);
                        if has_stops {
                            ui.separator();
                            if icon_only_button(ui, true, "stop_prev", t!("cam_panel.prev_stop")).clicked() {
                                let m = state.cam.focus_prev_program_stop();
                                after_jump(state, m);
                            }
                            if icon_only_button(ui, true, "stop_next", t!("cam_panel.next_stop")).clicked() {
                                let m = state.cam.focus_next_program_stop();
                                after_jump(state, m);
                            }
                        }
                        let has_t = state.cam.active_path().is_some_and(crate::cam::path_walk::names_tools);
                        if has_t {
                            ui.separator();
                            if icon_only_button(ui, true, "tool_prev", t!("cam_panel.prev_tool")).clicked() {
                                let m = state.cam.focus_prev_tool_change();
                                after_jump(state, m);
                            }
                            if icon_only_button(ui, true, "tool_next", t!("cam_panel.next_tool")).clicked() {
                                let m = state.cam.focus_next_tool_change();
                                after_jump(state, m);
                            }
                        }
                    }
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if has_paths {
                            let pb = &mut state.cam.playback;
                            let resp = icon_only_button(ui, true, "settings", t!("cam_panel.options"));
                            let popup = ui.make_persistent_id("playback_options");
                            if resp.clicked() {
                                ui.memory_mut(|m| m.toggle_popup(popup));
                            }
                            egui::popup_below_widget(ui, popup, &resp, egui::PopupCloseBehavior::CloseOnClickOutside, |ui| {
                                ui.set_min_width(260.0);
                                ui.checkbox(&mut pb.loop_playback, t!("cam_panel.loop"));
                                ui.checkbox(&mut pb.use_feed_time, t!("cam_panel.feed_time"));
                                ui.checkbox(&mut pb.pause_on_m0, t!("cam_panel.pause_m0"));
                                ui.checkbox(&mut pb.pause_on_m1, t!("cam_panel.pause_m1"));
                                ui.separator();
                                ui.label(t!("cam_panel.live_raster")).on_hover_text(t!("cam_panel.live_raster_tip"));
                                let rays = &mut state.cam.live_rest_rays;
                                for (k, name) in [
                                    (crate::cam::rest_volume3d::DEXEL_RAYS_PER_CELL_COARSE, t!("cam_panel.live_raster_coarse")),
                                    (5, t!("cam_panel.live_raster_medium")),
                                    (crate::cam::rest_volume3d::DEXEL_RAYS_PER_CELL, t!("cam_panel.live_raster_fine")),
                                ] {
                                    ui.radio_value(rays, k, name);
                                }
                            });
                            // Speed, always visible.
                            ui.spacing_mut().slider_width = 110.0;
                            if pb.use_feed_time {
                                ui.add(egui::Slider::new(&mut pb.time_scale, 0.1..=100.0).logarithmic(true).suffix(" ×"))
                                    .on_hover_text(t!("cam_panel.time_scale_tip"));
                                ui.label(t!("cam_panel.speed"));
                            } else {
                                ui.add(egui::Slider::new(&mut pb.speed, 1.0..=5_000.0).logarithmic(true).unit(" mm/s"))
                                    .on_hover_text(t!("cam_panel.speed_tip"));
                                ui.label(t!("cam_panel.speed"));
                            }
                        }
                        // The warning itself is shown on the viewport
                        // (`collision_overlay`).
                        if let Some(msg) = collision_message(state) {
                            state.status = msg;
                        }
                    });
                });
            });
        });
}

/// Where the tool stands on the machine, as the program counts it. Paths lie
/// on the part as modelled: the point is turned about the rotary axis with the
/// part (as the drawn tool), else Z swings through the part on every turn.
pub(crate) fn shown_tool_position(state: &AppState, at: glam::DVec3) -> glam::DVec3 {
    shown_position(state, crate::app::sim_machine_pose::tool_pose(state).transform_point3(at))
}

/// A place as the program counts it: from the zero of its raw block.
pub(crate) fn shown_position(state: &AppState, at: glam::DVec3) -> glam::DVec3 {
    let p = state.cam.shown_tool_position(at);
    let own = state.cam.active_toolpath.filter(|_| state.cam.show_wcs).and_then(|id| crate::app::commands::block_zero_of_path(state, id).ok().flatten());
    own.map_or(p, |z| p + state.cam.wcs_origin - z.frame.origin)
}

/// The collision warning on top of the viewport, below the ribbon: white
/// bold text on red, readable over any model (red text in the playback
/// card was hard to read and ran into its buttons).
pub fn collision_overlay(ctx: &egui::Context, state: &AppState) {
    let Some(msg) = collision_message(state) else { return };
    egui::Area::new(egui::Id::new("collision_overlay"))
        .anchor(egui::Align2::CENTER_TOP, egui::vec2(0.0, 150.0))
        .order(egui::Order::Foreground)
        .interactable(false)
        .show(ctx, |ui| {
            egui::Frame::new()
                .fill(egui::Color32::from_rgb(200, 40, 30))
                .corner_radius(6.0)
                .inner_margin(egui::Margin::symmetric(14, 6))
                .shadow(egui::epaint::Shadow { offset: [0, 2], blur: 8, spread: 0, color: egui::Color32::from_black_alpha(120) })
                .show(ui, |ui| {
                    ui.label(egui::RichText::new(format!("⚠ {msg}")).size(16.0).strong().color(egui::Color32::WHITE));
                });
        });
}

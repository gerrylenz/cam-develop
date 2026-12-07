use crate::app::state::AppState;
use crate::cam::toolpath::MotionType;
use crate::scene::object::ObjectKind;
use crate::scene::object_id::{BodyId, MaterialId, MeshId, ToolpathId};
use crate::scene::transform::Transform3;
use crate::ui::chrome;
use crate::ui::shell;
use eframe::egui::{self, Rect, Sense};
use glam::{DQuat, DVec3, dvec3};

/// M61/M62/M75 — the properties panel is gone: operations, features, objects,
/// setups, the document and multi-selections show their properties as
/// branches in the browser.
pub fn panel_visible(_state: &AppState) -> bool {
    false
}

pub fn show(
    ctx: &egui::Context,
    state: &mut AppState,
    card: Rect,
    max_height: f32,
    drag_bounds: Rect,
) {
    egui::Area::new(egui::Id::new("properties_card"))
        .fixed_pos(card.min)
        .order(egui::Order::Middle)
        .interactable(true)
        .show(ctx, |ui| {
            shell::floating_card_frame(shell::float_panel_fill()).show(ui, |ui| {
                let inner = shell::card_inner_size(card.size());
                ui.set_min_size(inner);
                ui.set_max_size(inner);
                ui.interact(ui.max_rect(), ui.id().with("props_bg"), Sense::click());

                let subtitle = if state.scene.selection.len() > 1 {
                    Some(format!("{} Objekte", state.scene.selection.len()))
                } else if state.cam_engine.selected_operation.is_some() {
                    Some("Operation".into())
                } else if state.cam_engine.selected_feature.is_some() {
                    Some("Feature".into())
                } else if state.cam_engine.selected_setup.is_some() {
                    Some("Setup".into())
                } else {
                    None
                };
                let header = chrome::panel_header(ui, "Eigenschaften", subtitle.as_deref());
                let docked =
                    Rect::from_min_size(card.min - state.card_offsets.properties, card.size());
                shell::drag_card(
                    ui,
                    header,
                    "properties",
                    &mut state.card_offsets.properties,
                    docked,
                    drag_bounds,
                );

                let body_max = ui.available_height().max(40.0);
                egui::ScrollArea::vertical()
                    .id_salt("properties_scroll")
                    .max_height(body_max)
                    .auto_shrink([false, false])
                    .show(ui, |ui| {
                        show_properties_body(ui, state);
                    });

                let full = ui.max_rect();
                let side = Rect::from_min_max(
                    egui::pos2(full.left() - 2.0, full.top()),
                    egui::pos2(full.left() + 4.0, full.bottom() - 6.0),
                );
                let side_resp = ui.interact(side, ui.id().with("props_resize_w"), Sense::drag());
                if side_resp.dragged() {
                    state.props_width =
                        (state.props_width - side_resp.drag_delta().x).clamp(160.0, 480.0);
                }
                if side_resp.hovered() {
                    ui.ctx().set_cursor_icon(egui::CursorIcon::ResizeHorizontal);
                }

                let bottom = Rect::from_min_max(
                    egui::pos2(full.left() + 6.0, full.bottom() - 4.0),
                    egui::pos2(full.right(), full.bottom() + 2.0),
                );
                let bottom_resp =
                    ui.interact(bottom, ui.id().with("props_resize_h"), Sense::drag());
                if bottom_resp.dragged() {
                    let base =
                        if state.props_card_height < crate::ui::theme::metrics::CARD_MIN_HEIGHT {
                            card.height()
                        } else {
                            state.props_card_height
                        };
                    state.props_card_height = (base + bottom_resp.drag_delta().y)
                        .clamp(crate::ui::theme::metrics::CARD_MIN_HEIGHT, max_height);
                }
                if bottom_resp.hovered() {
                    ui.ctx().set_cursor_icon(egui::CursorIcon::ResizeVertical);
                }

                let corner = Rect::from_min_max(
                    egui::pos2(full.left() - 2.0, full.bottom() - 8.0),
                    egui::pos2(full.left() + 8.0, full.bottom() + 2.0),
                );
                let corner_resp =
                    ui.interact(corner, ui.id().with("props_resize_wh"), Sense::drag());
                if corner_resp.dragged() {
                    state.props_width =
                        (state.props_width - corner_resp.drag_delta().x).clamp(160.0, 480.0);
                    let base =
                        if state.props_card_height < crate::ui::theme::metrics::CARD_MIN_HEIGHT {
                            card.height()
                        } else {
                            state.props_card_height
                        };
                    state.props_card_height = (base + corner_resp.drag_delta().y)
                        .clamp(crate::ui::theme::metrics::CARD_MIN_HEIGHT, max_height);
                }
                if corner_resp.hovered() {
                    ui.ctx().set_cursor_icon(egui::CursorIcon::ResizeNeSw);
                }
            });
        });
}

fn show_properties_body(ui: &mut egui::Ui, state: &mut AppState) {
    if state.scene.selection.len() > 1 {
        show_multi_selection(ui, state);
        return;
    }

    let selected_id = state.scene.selection.first().copied();
    let Some(id) = selected_id else {
        if state.cam_engine.selected_operation.is_some() {
            // M61: operation properties are its branch in the browser.
            ui.label(
                egui::RichText::new("Eigenschaften der Operation: im Browser unter der Operation")
                    .small()
                    .weak(),
            );
            return;
        }
        if state.cam_engine.selected_feature.is_some() {
            // M62: feature properties are its branch in the browser.
            ui.label(
                egui::RichText::new("Eigenschaften des Features: im Browser unter dem Feature")
                    .small()
                    .weak(),
            );
            return;
        }
        if state.cam_engine.selected_setup.is_some() {
            show_setup_props(ui, state);
            return;
        }
        show_document_summary(ui, state);
        return;
    };

    show_object_props(ui, state, id);
}

/// M75 — properties of one scene object (formerly the panel body for a
/// single selection); shown as the object's „Eigenschaften“ branch in the
/// browser.
pub(crate) fn show_object_props(ui: &mut egui::Ui, state: &mut AppState, id: crate::scene::object_id::CadObjectId) {
    let snapshot = {
        let Some(obj) = state.scene.get(id) else {
            return;
        };
        Snapshot {
            name: obj.name.clone(),
            kind: obj.kind.display_name().to_string(),
            object_kind: obj.kind,
            visible: obj.visible,
            effective_vis: state.scene.is_effectively_visible(id),
            material_id: obj.material_id,
            local_t: obj.transform,
            world_t: state.scene.world_transform(id),
            bounding_box: obj.bounding_box,
            cad_body_id: obj.cad_body_id,
            mesh_id: obj.mesh_id,
            toolpath_id: obj.toolpath_id,
        }
    };

    ui.horizontal(|ui| {
        ui.label("Name:");
        let mut name = snapshot.name.clone();
        if ui.text_edit_singleline(&mut name).changed() {
            if let Some(obj) = state.scene.get_mut(id) {
                obj.name = name;
            }
        }
    });
    ui.label(format!("Typ: {}", snapshot.kind));
    ui.label(format!("ID: {}", id.0));

    let mut vis = snapshot.visible;
    if ui.checkbox(&mut vis, "Sichtbar").changed() {
        if state.cam.set_object_visible(&mut state.scene, id, vis) {
            state.meshes_dirty = true;
        }
    }
    ui.label(format!(
        "Effektiv: {}",
        if snapshot.effective_vis {
            "sichtbar"
        } else {
            "verborgen"
        }
    ));

    ui.separator();
    ui.strong("Position / Rotation");
    let t = snapshot.local_t.translation();
    let euler_deg = quat_to_euler_deg(snapshot.local_t.rotation());
    ui.label(format!(
        "Position:  X={:.3}  Y={:.3}  Z={:.3}",
        t.x, t.y, t.z
    ));
    ui.label(format!(
        "Rotation:  X={:.1}°  Y={:.1}°  Z={:.1}°",
        euler_deg.x, euler_deg.y, euler_deg.z
    ));
    if let Some(wt) = snapshot.world_t {
        let w = wt.translation();
        ui.label(format!(
            "Welt:      X={:.3}  Y={:.3}  Z={:.3}",
            w.x, w.y, w.z
        ));
    }
    ui.horizontal(|ui| {
        let mut delta = DVec3::ZERO;
        if ui.small_button("X+").clicked() {
            delta.x = 1.0;
        }
        if ui.small_button("X−").clicked() {
            delta.x = -1.0;
        }
        if ui.small_button("Y+").clicked() {
            delta.y = 1.0;
        }
        if ui.small_button("Y−").clicked() {
            delta.y = -1.0;
        }
        if ui.small_button("Z+").clicked() {
            delta.z = 1.0;
        }
        if ui.small_button("Z−").clicked() {
            delta.z = -1.0;
        }
        if ui.small_button("Reset").clicked() {
            let _ = state.scene.set_transform(id, Transform3::identity());
        }
        if delta != DVec3::ZERO {
            let _ = state
                .scene
                .set_transform(id, Transform3::from_translation(t + delta));
        }
    });

    if let Some(bb) = snapshot.bounding_box {
        let size = bb.size();
        ui.separator();
        ui.strong("Bounding Box");
        ui.label(format!(
            "Abmessungen:  X={:.3}  Y={:.3}  Z={:.3}",
            size.x, size.y, size.z
        ));
        ui.label(format!(
            "Min: ({:.3}, {:.3}, {:.3})",
            bb.min.x, bb.min.y, bb.min.z
        ));
        ui.label(format!(
            "Max: ({:.3}, {:.3}, {:.3})",
            bb.max.x, bb.max.y, bb.max.z
        ));
        let aabb_vol = size.x * size.y * size.z;
        ui.label(format!("AABB-Volumen: {:.4}", aabb_vol));
    }

    if let Some(body_id) = snapshot.cad_body_id {
        if let Some(doc) = &state.document {
            if let Some(body) = doc.find_body(body_id) {
                ui.separator();
                ui.strong("Geometrie (CAD)");
                ui.label(format!("Flächen: {}", body.faces.len()));
                ui.label(format!("Kanten: {}", body.edges.len()));
                ui.label(format!("Vertices: {}", body.vertices.len()));
                ui.label(format!("Oberflächenfläche: {:.4}", body.surface_area));
                match body.volume {
                    Some(v) => ui.label(format!("Volumen: {:.4}", v)),
                    None => ui.label("Volumen: —"),
                };
                ui.label(format!("Dreiecke: {}", body.triangle_count));
                ui.label(format!("Shape: {:?}", body.shape_kind));
            }
        }
    }

    ui.separator();
    ui.strong("Material");
    if let Some(mid) = snapshot.material_id {
        if let Some(mat) = state.scene.materials.get(&mid).cloned() {
            ui.label(format!("Preset: {}", mat.name));
            let mut albedo = mat.albedo;
            if ui
                .color_edit_button_rgba_unmultiplied(&mut albedo)
                .changed()
            {
                if let Some(m) = state.scene.materials.get_mut(&mid) {
                    m.albedo = albedo;
                }
            }
        }
        ui.horizontal_wrapped(|ui| {
            for (label, mid) in [
                ("Metall", MaterialId(1)),
                ("Baugruppe", MaterialId(2)),
                ("Rohteil", MaterialId(3)),
                ("Aluminium", MaterialId(9)),
                ("Werkzeug", MaterialId(4)),
                ("Tisch", MaterialId(7)),
                ("Spann", MaterialId(8)),
            ] {
                if ui.small_button(label).clicked() {
                    let _ = state.scene.set_material(id, mid);
                }
            }
        });
    }

    if let Some(mesh_id) = snapshot.mesh_id {
        if let Some(mesh) = state.scene.render_meshes.get(&mesh_id) {
            ui.separator();
            ui.strong("Render-Mesh");
            ui.label(format!("Mesh-ID: {}", mesh.id.0));
            ui.label(format!("Vertices: {}", mesh.vertices.len()));
            ui.label(format!("Indices: {}", mesh.indices.len()));
            ui.label(format!("CAD-Body: {}", mesh.cad_body_id.0));
        }
    }

    if let Some(tp_id) = snapshot.toolpath_id {
        if let Some(tp) = state.cam.toolpaths.get(&tp_id) {
            ui.separator();
            ui.strong("Werkzeugbahn");
            ui.label(format!("Punkte: {}", tp.point_count()));
            ui.label(format!("Segmente: {}", tp.segment_count()));
            ui.label(format!("Länge Feed: {:.3}", tp.length_of(MotionType::Feed)));
            ui.label(format!(
                "Länge Rapid: {:.3}",
                tp.length_of(MotionType::Rapid)
            ));
            let rapid = crate::cam::DEFAULT_RAPID_RATE;
            let est = tp.estimate_cycle_time(rapid);
            let time_lbl = crate::cam::format_cycle_time(est.seconds);
            ui.label(if est.used_defaults {
                format!("Zykluszeit ~{time_lbl} (Defaults)")
            } else {
                format!("Zykluszeit ~{time_lbl}")
            });
            let elapsed = tp.programmed_time_to_progress(state.cam.playback.progress, rapid);
            let remain = (est.seconds - elapsed).max(0.0);
            ui.label(format!(
                "Bisher {} · Rest {}",
                crate::cam::format_cycle_time(elapsed),
                crate::cam::format_cycle_time(remain)
            ));
            if let Some(f) = tp.points.iter().rev().find_map(|p| p.feed_rate) {
                ui.label(format!("Letztes F: {f:.0}"));
            }
            if let Some(s) = tp.points.iter().rev().find_map(|p| p.spindle_rpm) {
                ui.label(format!("Letztes S: {s:.0}"));
            }
            if let Some(t) = tp.points.iter().rev().find_map(|p| p.tool_number) {
                ui.label(format!("Letztes T: {t}"));
            }
            if let Some(src) = &tp.source_path {
                ui.label(format!("Quelle: {}", src.display()));
            }
        }
    }

    if matches!(
        snapshot.object_kind,
        ObjectKind::CuttingTool | ObjectKind::ToolHolder
    ) {
        if let Some(tool_id) = state.cam.tool_id_for_scene_object(id) {
            if let Some(spec) = state.cam.tools.get(&tool_id).cloned() {
                ui.separator();
                ui.strong("Werkzeug (Phase 27/35)");
                let mut diameter = spec.diameter as f32;
                let mut flute = spec.flute_length as f32;
                let mut overall = spec.overall_length as f32;
                let mut pocket = spec.pocket.unwrap_or(0) as i32;
                let mut changed = false;
                changed |= ui
                    .add(
                        egui::Slider::new(&mut diameter, 0.5..=80.0)
                            .text("Durchmesser")
                            .suffix(" mm"),
                    )
                    .changed();
                changed |= ui
                    .add(
                        egui::Slider::new(&mut flute, 1.0..=200.0)
                            .text("Schneidlänge")
                            .suffix(" mm"),
                    )
                    .changed();
                changed |= ui
                    .add(
                        egui::Slider::new(&mut overall, 5.0..=400.0)
                            .text("Gesamtlänge")
                            .suffix(" mm"),
                    )
                    .changed();
                if ui
                    .add(egui::DragValue::new(&mut pocket).range(0..=99).prefix("T "))
                    .changed()
                {
                    let p = if pocket <= 0 {
                        None
                    } else {
                        Some(pocket as u32)
                    };
                    if let Err(err) = state.cam.set_tool_pocket(tool_id, p) {
                        state.status = format!("T-Nr.: {err}");
                    } else {
                        state.status = match p {
                            Some(n) => format!("Werkzeug T{n}"),
                            None => "Werkzeug ohne T-Nr.".into(),
                        };
                    }
                }
                match state.cam.tools.get(&tool_id).and_then(|t| t.mount.as_ref()) {
                    Some(m) => ui.label(format!(
                        "Halter {} · Auskraglänge {:.1} mm",
                        m.holder, m.stickout
                    )),
                    None => ui.label(format!(
                        "Halter ≈ Ø{:.1} × {:.1} (geschätzt)",
                        (diameter as f64 * 0.5 * 1.8).max(diameter as f64 * 0.5 + 1.0) * 2.0,
                        (overall as f64 - flute as f64).max(diameter as f64 * 1.5)
                    )),
                };
                if changed {
                    match state.cam.update_tool_geometry(
                        &mut state.scene,
                        tool_id,
                        diameter as f64,
                        flute as f64,
                        overall as f64,
                    ) {
                        Ok(()) => {
                            state.meshes_dirty = true;
                            state.status = format!(
                                "Werkzeug Ø{:.1} · Schneide {:.1} · gesamt {:.1}",
                                diameter, flute, overall
                            );
                        }
                        Err(err) => state.status = format!("Werkzeug: {err}"),
                    }
                }
            }
        }
    }

    ui.separator();
    if ui.button("Zoom auf Objekt").clicked() {
        if let Some(bb) = snapshot.bounding_box {
            state.viewport.camera.fit_aabb(&bb, 1.0);
            state.viewport.camera.set_pivot(bb.center());
        }
    }
}

struct Snapshot {
    name: String,
    kind: String,
    object_kind: ObjectKind,
    visible: bool,
    effective_vis: bool,
    material_id: Option<MaterialId>,
    local_t: Transform3,
    world_t: Option<Transform3>,
    bounding_box: Option<crate::geometry::bounding_box::Aabb>,
    cad_body_id: Option<BodyId>,
    mesh_id: Option<MeshId>,
    toolpath_id: Option<ToolpathId>,
}

pub(crate) fn show_multi_selection(ui: &mut egui::Ui, state: &mut AppState) {
    let n = state.scene.selection.len();
    ui.strong(format!("{n} Objekte ausgewählt"));
    ui.label(
        egui::RichText::new("Ctrl/Cmd+Klick: Auswahl umschalten")
            .small()
            .weak(),
    );
    ui.separator();
    egui::ScrollArea::vertical()
        .max_height(160.0)
        .show(ui, |ui| {
            for &id in &state.scene.selection.clone() {
                if let Some(obj) = state.scene.get(id) {
                    ui.label(format!("• {} ({})", obj.name, obj.kind.display_name()));
                }
            }
        });
    if let Some(bb) = crate::cam::CamSession::selection_world_aabb(&state.scene) {
        let s = bb.size();
        ui.separator();
        ui.strong("Gemeinsame Bounding Box");
        ui.label(format!("Abmessungen: {:.3} × {:.3} × {:.3}", s.x, s.y, s.z));
        ui.label(format!(
            "Zentrum: ({:.3}, {:.3}, {:.3})",
            bb.center().x,
            bb.center().y,
            bb.center().z
        ));
        if ui.button("Zoom auf Auswahl").clicked() {
            state.viewport.camera.fit_aabb(&bb, 1.0);
            state.viewport.camera.set_pivot(bb.center());
        }
    }
    ui.separator();
    ui.horizontal(|ui| {
        if ui.button("Alle sichtbar").clicked() {
            for &id in &state.scene.selection.clone() {
                if state.cam.set_object_visible(&mut state.scene, id, true) {
                    state.meshes_dirty = true;
                }
            }
        }
        if ui.button("Alle aus").clicked() {
            for &id in &state.scene.selection.clone() {
                if state.cam.set_object_visible(&mut state.scene, id, false) {
                    state.meshes_dirty = true;
                }
            }
        }
    });
    if ui.button("Auswahl aufheben").clicked() {
        state.scene.set_selection(None);
        state.status = "Auswahl aufgehoben".into();
    }
}

pub(crate) fn show_document_summary(ui: &mut egui::Ui, state: &AppState) {
    if let Some(doc) = &state.document {
        ui.label("Kein Objekt ausgewählt");
        ui.separator();
        ui.strong("Dokument");
        ui.label(format!("Datei: {}", doc.source_path.display()));
        ui.label(format!("Root-Typ: {:?}", doc.root_shape_type));
        ui.label(format!("Baugruppen: {}", doc.assemblies.len()));
        ui.label(format!("Körper: {}", doc.bodies.len()));
        ui.label(format!("Flächen: {}", doc.face_count()));
        ui.label(format!("Kanten: {}", doc.edge_count()));
        ui.label(format!("B-Rep-Vertices: {}", doc.brep_vertex_count()));
        ui.label(format!("Dreiecke: {}", doc.triangle_count()));
        let planar_faces = doc
            .bodies
            .iter()
            .flat_map(|b| b.faces.iter())
            .filter(|f| f.surface_kind.is_planar())
            .count();
        if planar_faces > 0 {
            ui.label(format!("Planare B-Rep-Flächen: {planar_faces}"));
        }
        if let Some(bb) = doc.bounding_box {
            let s = bb.size();
            ui.label(format!("Gesamtgröße: {:.3} × {:.3} × {:.3}", s.x, s.y, s.z));
        }
        ui.separator();
        ui.label(format!("Scene-Objekte: {}", state.scene.object_count()));
        ui.label(format!("Werkzeugbahnen: {}", state.cam.toolpaths.len()));
        ui.label(format!("Werkzeuge: {}", state.cam.tools.len()));
        ui.label(format!(
            "CAM-Features: {} · Setups: {} · Ops: {}",
            state.cam_engine.features.len(),
            state.cam_engine.setups.len(),
            state.cam_engine.operations.len()
        ));
        ui.label(format!(
            "WCS aktiv: {}",
            state.cam_engine.wcs.active.label()
        ));
    } else {
        ui.label("—");
        ui.label(
            egui::RichText::new("STEP-Datei öffnen, um Eigenschaften zu sehen.")
                .weak()
                .italics(),
        );
        if !state.cam.toolpaths.is_empty() {
            ui.separator();
            ui.label(format!("Werkzeugbahnen: {}", state.cam.toolpaths.len()));
        }
    }
}

/// Former inline diagnostics (3D finishing, pocket engine); the planner's
/// notes are on the page „Notizen“.
pub(crate) fn show_operation_advanced(
    ui: &mut egui::Ui,
    state: &mut AppState,
    op: &crate::cam::operations::CamOperation,
    id: crate::scene::object_id::OperationId,
) {
    if matches!(op.kind, crate::cam::OperationKind::ThreeDFinishing) {
        ui.collapsing("3D-Schlichten (Anzeige)", |ui| {
            ui.label("Z-Level: steile Bereiche (α ≥ steep_min)");
            ui.label("Parallel: flache Bereiche (α ≤ shallow_max)");
            ui.label("Übergang: kontrollierte Überlappung beider Strategien");
            ui.label(format!(
                "Z-Zustellung ≈ stepdown {:.3} · Bahnabstand ≈ stepover {:.3}",
                op.stepdown, op.stepover
            ));
            ui.label("Freigabe nur über zentrale Preflight/Export-Pipeline — GUI berechnet nicht.");
            if let (Some(nf), Some(nr), Some(nreach)) = (
                state.cam.last_surface_domain_faces,
                state.cam.last_surface_domain_regions,
                state.cam.last_surface_domain_reachable,
            ) {
                ui.separator();
                ui.strong("Flächenpartition 14.4 (zentral)");
                ui.label(format!(
                    "B-Rep-Faces {nf} · Regionen {nr} · erreichbar {nreach}"
                ));
                ui.label("Trim/Löcher/Erreichbarkeit in der zentralen Domain-Planung.");
            }
            if let Some(tid) = op.toolpath_id {
                if let Some(tp) = state.cam.toolpaths.get(&tid) {
                    let zlev = tp
                        .segment_origins
                        .iter()
                        .filter(|s| {
                            matches!(
                                s.origin,
                                crate::cam::toolpath::FinishStrategyOrigin::ZLevel
                            )
                        })
                        .count();
                    let par = tp
                        .segment_origins
                        .iter()
                        .filter(|s| {
                            matches!(
                                s.origin,
                                crate::cam::toolpath::FinishStrategyOrigin::Parallel
                            )
                        })
                        .count();
                    ui.label(format!(
                        "Bahn-Herkunft: {zlev} Z-Level-Läufe · {par} Parallel-Läufe"
                    ));
                }
            }
            if let Some(q) = state.cam.last_finishing_quality.as_ref() {
                ui.separator();
                ui.strong("Qualitätsprüfung 14.1/14.2 (zentral)");
                ui.label(format!(
                    "Ergebnis: {}",
                    if q.ok { "bestanden" } else { "nicht bestanden" }
                ));
                ui.label(format!(
                    "Restwelligkeit Soll {:.4} · Ist max {:.4} · Tol {:.4} mm",
                    q.theory_scallop_mm.unwrap_or(f64::NAN),
                    q.scallop.max_measured_mm,
                    q.tolerance_scallop_mm
                ));
                ui.label(format!(
                    "Flächenabdeckung (erreichbar): {:.1}% · unbearbeitet {:.1}%",
                    q.coverage.machinable_coverage_pct, q.coverage.pct_uncovered
                ));
                ui.label(format!(
                    "nicht erreichbar {:.1}% · unsicher {:.1}%",
                    q.coverage.pct_unreachable_tool, q.coverage.pct_uncertain
                ));
                ui.label(format!(
                    "Anteile: Z-Level {:.0}% · Parallel {:.0}%",
                    q.zlevel_share_pct, q.parallel_share_pct
                ));
                ui.label(format!(
                    "Übergang ok={} · Rapid-Wechsel={}",
                    q.transition.ok, q.transition.rapid_between_strategies
                ));
                if let Some(c) = q.continuous.as_ref() {
                    ui.separator();
                    ui.strong("Kontinuierliche Prüfung 14.2");
                    ui.label(format!(
                        "Spuren {} · verifizierte Nachbarn {} · mehrdeutig {}",
                        c.n_tracks, c.n_verified_pairs, c.n_ambiguous_adjacency
                    ));
                    ui.label(format!(
                        "adaptive Samples {} · Auflösung {:.3} mm",
                        c.n_adaptive_samples, c.resolution_mm
                    ));
                    ui.label(format!(
                        "max Restwelligkeit {:.4} · größte Lücke {:.3} · unsicher {}",
                        c.max_scallop_mm, c.max_gap_width_mm, c.n_uncertain_regions
                    ));
                    ui.label(format!(
                        "Coverage Z {:.0}% · Parallel {:.0}% · max Gap-Proxy {:.3}",
                        q.coverage.zlevel_machinable_pct,
                        q.coverage.parallel_machinable_pct,
                        q.coverage.max_gap_area_proxy
                    ));
                    if !q.coverage.face_rows.is_empty() {
                        ui.label(format!(
                            "B-Rep-Faces mit Coverage-Zeilen: {}",
                            q.coverage.face_rows.len()
                        ));
                    }
                }
                if let Some(r) = &q.rest {
                    ui.label(format!(
                        "RestVolume3D: entfernt {:.1} mm³ · Rapid-Abtrag {:.3} (muss 0)",
                        r.removed_mm3, r.rapid_removed_mm3
                    ));
                }
                if let Some(sn) = q.surface_norm.as_ref() {
                    ui.separator();
                    ui.strong("Flächennormierte Qualität 14.5–14.7 (zentral)");
                    ui.label(format!(
                        "Status {} · Integration {} · Δrel {:.3}",
                        sn.status.label(),
                        sn.integration.label(),
                        sn.convergence_delta_rel
                    ));
                    if !sn.integration.allows_improvement_claim() {
                        ui.colored_label(
                            egui::Color32::from_rgb(180, 90, 40),
                            format!(
                                "Integration {} — Werte nicht als bestätigte Qualität freigeben.",
                                sn.integration.label()
                            ),
                        );
                    }
                    ui.label(
                        egui::RichText::new(format!(
                            "Roh: Exceeded-Samples {} · Within {} · Uncertain {} · Ref {}",
                            sn.raw.scallop_exceeded_sample_count,
                            sn.raw.scallop_within_sample_count,
                            sn.raw.scallop_uncertain_sample_count,
                            sn.raw.reference_sample_count
                        ))
                        .small()
                        .weak(),
                    );
                    ui.label(format!(
                        "Jacobian: h_max {:.4} · Ā {:.4} · RMS {:.4} mm",
                        sn.max_scallop_mm, sn.area_weighted_mean_mm, sn.area_weighted_rms_mm
                    ));
                    ui.label(format!(
                        "Fehlerfläche {:.1} mm² · größte Region {:.1} · unsicher {:.1}",
                        sn.scallop_exceeded_area_estimate,
                        sn.largest_error_region_area_mm2,
                        sn.uncertain_area_estimate_mm2
                    ));
                    ui.label(
                        egui::RichText::new(format!(
                            "Proxy-Diag: Ā {:.4} · ErrA {:.1} · ΣA {:.1} | OCCT {:.1} / ΣdA {:.1}",
                            sn.proxy.area_weighted_mean_mm,
                            sn.proxy.scallop_exceeded_area_estimate,
                            sn.proxy.machinable_ref_area_mm2,
                            sn.occt_ref_area_mm2,
                            sn.jacobian_quad_area_mm2
                        ))
                        .small()
                        .weak(),
                    );
                    ui.label(
                        egui::RichText::new(format!(
                            "Konvergenz grob/mittel/fein Ā {:.4}/{:.4}/{:.4} · Flächen {:.1}/{:.1}/{:.1} · ErrA {:.1}/{:.1}/{:.1} · Δrel {:.3} · FaceΔ {:.3}",
                            sn.convergence.mean_coarse,
                            sn.convergence.mean_medium,
                            sn.convergence.mean_fine,
                            sn.convergence.total_area_coarse,
                            sn.convergence.total_area_medium,
                            sn.convergence.total_area_fine,
                            sn.convergence.err_area_coarse,
                            sn.convergence.err_area_medium,
                            sn.convergence.err_area_fine,
                            sn.convergence.delta_medium_fine_rel,
                            sn.convergence.occt_area_max_rel_err
                        ))
                        .small()
                        .weak(),
                    );
                    ui.label("Rohzahlen ≠ Flächenmaß — Freigabe nur zentral.");
                }
                if let Some(rr) = state.cam.last_finishing_refinement.as_ref() {
                    ui.separator();
                    ui.strong("Bahnverfeinerung 14.3/14.8 (zentral)");
                    ui.label(format!(
                        "Ergebnis: {} — {}",
                        rr.outcome.label(),
                        rr.abort_reason
                    ));
                    ui.label(format!(
                        "Iterationen {} · +{} Spuren · +{:.1} mm Feed",
                        rr.iterations.len(),
                        rr.total_added_tracks,
                        rr.total_added_feed_mm
                    ));
                    ui.label(format!(
                        "Ziele {} · Scallop {:.4}→{:.4} · Cov {:.1}%→{:.1}%",
                        rr.targets.len(),
                        rr.initial_quality.scallop.max_measured_mm,
                        rr.final_quality.scallop.max_measured_mm,
                        rr.initial_quality.coverage.machinable_coverage_pct,
                        rr.final_quality.coverage.machinable_coverage_pct
                    ));
                    if let Some(qm) = rr.quality_map.as_ref() {
                        ui.label(format!(
                            "Qualitätskarte: {} Einträge · {} Regionen · Integration {}",
                            qm.entries.len(),
                            qm.regions.len(),
                            qm.integration
                        ));
                        ui.label(
                            egui::RichText::new(format!(
                                "Klassenfläche Scallop {:.1} · Gap {:.1} · Unreach {:.1} · Keepout {:.1} · Unc {:.1} mm²",
                                qm.class_areas.machinable_scallop_mm2,
                                qm.class_areas.machinable_coverage_gap_mm2,
                                qm.class_areas.unreachable_mm2,
                                qm.class_areas.keepout_mm2,
                                qm.uncertain_area_mm2
                            ))
                            .small()
                            .weak(),
                        );
                        let n_elig = qm.regions.iter().filter(|r| r.refine_eligible).count();
                        ui.label(format!(
                            "Refine-geeignete Regionen {} · Unsicherheit {:.1}→{:.1} mm²",
                            n_elig,
                            rr.uncertain_area_before_mm2,
                            rr.uncertain_area_after_mm2
                        ));
                    }
                    if let Some(plan) = rr.candidate_plan.as_ref() {
                        ui.label(format!(
                            "Plan 14.14: H/M/L {}/{}/{} · Ziele {} · vorgefiltert {} · unc/keep/unreach {}/{}/{}",
                            plan.n_high,
                            plan.n_medium,
                            plan.n_low,
                            plan.n_targets_emitted,
                            plan.n_prefiltered,
                            plan.n_uncertain,
                            plan.n_keepout,
                            plan.n_unreachable
                        ));
                        ui.label(
                            egui::RichText::new(format!(
                                "Krümmung cx/cc/fl/unc {}/{}/{}/{} · Stepover [{:.3},{:.3}] mm",
                                plan.n_convex,
                                plan.n_concave,
                                plan.n_flat,
                                plan.n_curvature_uncertain,
                                plan.stepover_min_mm,
                                plan.stepover_max_mm
                            ))
                            .small()
                            .weak(),
                        );
                    }
                    if let Some(rb) = rr.regional_balance.as_ref() {
                        ui.label(format!(
                            "Regional 14.11: vergleichbar {} · ↑{} · ={} · ↓{} · neu{} · amb{} · unc{}",
                            rb.n_comparable,
                            rb.n_improved,
                            rb.n_unchanged,
                            rb.n_regressed,
                            rb.n_new_error,
                            rb.n_ambiguous,
                            rb.n_uncertain
                        ));
                        ui.label(format!(
                            "eliminiert {} · unbewiesen-verschwunden {} · split/merge {} · same-face-orphan {}",
                            rb.n_eliminated,
                            rb.n_disappeared_unproven,
                            rb.n_split_merge,
                            rb.n_same_face_orphan_new
                        ));
                        ui.label(format!(
                            "größte Regression {:.1} mm² · bilanz_ok={} — {}",
                            rb.largest_regression_err_area_mm2, rb.accept_ok, rb.reject_reason
                        ));
                    }
                    let n_acc = rr.iterations.iter().filter(|i| i.accepted).count();
                    let n_rej = rr.iterations.iter().filter(|i| !i.accepted).count();
                    ui.label(format!(
                        "Kandidaten akzeptiert {n_acc} · verworfen {n_rej}"
                    ));
                    if let (Some(a), Some(b)) = (
                        rr.initial_quality.surface_norm.as_ref(),
                        rr.final_quality.surface_norm.as_ref(),
                    ) {
                        ui.label(format!(
                            "Fläche Ā {:.4}→{:.4} · ErrA {:.1}→{:.1} mm² · maxReg {:.1}→{:.1}",
                            a.area_weighted_mean_mm,
                            b.area_weighted_mean_mm,
                            a.scallop_exceeded_area_estimate,
                            b.scallop_exceeded_area_estimate,
                            a.largest_error_region_area_mm2,
                            b.largest_error_region_area_mm2
                        ));
                    }
                    let blocked = rr
                        .targets
                        .iter()
                        .filter(|t| !t.class.refinable())
                        .count();
                    ui.label(format!(
                        "nicht erreichbar/unsicher ausgewiesen: {blocked} Ziele"
                    ));
                    ui.label("Original vs. Verfeinerung: Session speichert zentrale Reports getrennt.");
                    ui.label("GUI erzeugt keine Qualitäts-/Exportfreigabe.");
                }
                ui.label("GUI erzeugt keine Qualitäts-/Exportfreigabe.");
            }
        });
    }
    // Phase 14.32.5 — pocket engine diagnosis from the productive GUI path.
    if matches!(op.kind, crate::cam::OperationKind::PocketMilling) {
        if let Some(diag) = state.cam.pocket_diagnosis_for_op(id) {
            ui.collapsing("Pocket-Engine (14.32.5)", |ui| {
                for line in diag.lines_de() {
                    ui.label(egui::RichText::new(line).small());
                }
            });
        } else {
            ui.label(
                egui::RichText::new("Pocket-Engine: noch keine Diagnose (Bahnen erzeugen)")
                    .small()
                    .weak(),
            );
        }
    }
    // The planner's notes are on the page „Notizen“, not repeated here.
    if !matches!(
        op.kind,
        crate::cam::OperationKind::ThreeDFinishing | crate::cam::OperationKind::PocketMilling
    ) {
        ui.label(
            egui::RichText::new(
                "Für diese Strategie gibt es keine erweiterte Diagnose — die Begründungen stehen unter Notizen.",
            )
            .weak(),
        );
    }
}

/// G4: read-only safety block — shows central check results, decides nothing.
pub(crate) fn show_operation_safety(
    ui: &mut egui::Ui,
    state: &AppState,
    id: crate::scene::object_id::OperationId,
) {
    let Some(op) = state.cam_engine.operation(id) else {
        return;
    };
    let t = crate::ui::theme::tokens();
    let status = crate::app::op_status::op_status(&state.cam, op);
    ui.horizontal(|ui| {
        ui.strong("Sicherheit");
        ui.label(egui::RichText::new("(nur Anzeige)").small().weak());
    });
    ui.horizontal(|ui| {
        let (dot, _) = ui.allocate_exact_size(egui::vec2(12.0, 12.0), egui::Sense::hover());
        ui.painter()
            .circle_filled(dot.center(), 4.5, status.color(&t));
        ui.label(status.label());
    });
    if let Some(r) = status.reason() {
        ui.label(egui::RichText::new(r).small());
    }
    ui.label(format!("Machbarkeit: {}", op.feasibility.label()));
    match op.toolpath_id {
        None => {
            ui.label("Kollision (14.28): keine Bahn");
        }
        Some(tid) => {
            match state.cam.pocket_export_gate(tid) {
                Some(true) => {
                    ui.label("Taschenfreigabe (RestVolume3D): erteilt");
                }
                Some(false) => {
                    ui.colored_label(t.error, "Taschenfreigabe (RestVolume3D): verweigert");
                }
                // Not a pocket: the release does not apply — no line.
                None => {}
            }
            match (&state.cam.last_path_scan, state.cam.last_path_scan_path) {
                (Some(rep), Some(p)) if p == tid => {
                    let color = if rep.hits.is_empty() { t.ok } else { t.error };
                    ui.colored_label(color, rep.summary());
                    if let Some(n) = rep.overrun_note() {
                        ui.label(egui::RichText::new(n).small().weak());
                    }
                }
                _ => {
                    ui.colored_label(
                        t.unknown,
                        "Kollision (14.28): nicht geprüft — PRÜFEN → Kollision",
                    );
                }
            }
            ui.label(
                egui::RichText::new("NC-Exportfreigabe wird beim Export geprüft.")
                    .small()
                    .weak(),
            );
        }
    }
    let findings = crate::app::op_status::op_findings(&state.cam_engine, op);
    if !findings.is_empty() {
        egui::CollapsingHeader::new(format!("Befunde ({})", findings.len()))
            .id_salt("op_safety_findings")
            .default_open(true)
            .show(ui, |ui| {
                for f in findings {
                    let c = if f.blocked { t.error } else { t.warning };
                    ui.colored_label(c, &f.reason);
                    for a in &f.alternatives {
                        ui.label(egui::RichText::new(format!("→ {a}")).small());
                    }
                }
            });
    }
}

fn show_setup_props(ui: &mut egui::Ui, state: &mut AppState) {
    let Some(id) = state.cam_engine.selected_setup else {
        return;
    };
    show_setup_props_for(ui, state, id);
}

/// M75 — properties of one setup (browser branch of the setup node).
pub(crate) fn show_setup_props_for(
    ui: &mut egui::Ui,
    state: &mut AppState,
    id: crate::scene::object_id::SetupId,
) {
    let Some(s) = state.cam_engine.setup(id).cloned() else {
        return;
    };
    ui.strong("Aufspannung (max. 3+1, Rotationsachse nur positionierend)");
    ui.label(&s.name);
    match s.rotary_position {
        Some(p) => ui.label(format!(
            "Rotationsposition: {}={:.3}° (positioniert + geklemmt; Fräsen nur X/Y/Z)",
            p.axis.label(),
            p.angle_deg
        )),
        None => ui.label("Rotationsposition: keine (reine 3-Achs-Aufspannung)"),
    };
    ui.label(state.cam_engine.machine_kinematics.summary_de());
    ui.label(format!("WCS: {}", s.wcs_slot.label()));
    ui.label(format!(
        "Nullpunkt: ({:.2}, {:.2}, {:.2})",
        s.origin().x,
        s.origin().y,
        s.origin().z
    ));
    let ax = s.tool_axis();
    ui.label(format!(
        "Werkzeugachse: ({:.3}, {:.3}, {:.3})",
        ax.x, ax.y, ax.z
    ));
    ui.label(format!(
        "Features: {} · Ops: {}",
        s.feature_ids.len(),
        s.operation_ids.len()
    ));
    if ui.button("WCS aktivieren").clicked() {
        state.cam_engine.activate_setup_wcs(id);
        state.cam.wcs_origin = s.origin();
    }
}

fn quat_to_euler_deg(q: DQuat) -> DVec3 {
    let (yaw, pitch, roll) = q.to_euler(glam::EulerRot::YXZ);
    dvec3(pitch.to_degrees(), yaw.to_degrees(), roll.to_degrees())
}

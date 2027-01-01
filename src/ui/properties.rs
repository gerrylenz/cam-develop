use crate::i18n::units::UnitField;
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
                    Some(t!("properties.n_objects", n = state.scene.selection.len()))
                } else if state.cam_engine.selected_operation.is_some() {
                    Some(t!("properties.sub_operation").into())
                } else if state.cam_engine.selected_feature.is_some() {
                    Some(t!("properties.sub_feature").into())
                } else if state.cam_engine.selected_setup.is_some() {
                    Some(t!("properties.sub_setup").into())
                } else {
                    None
                };
                let header = chrome::panel_header(ui, t!("properties.title"), subtitle.as_deref());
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
                egui::RichText::new(t!("properties.op_in_browser"))
                    .small()
                    .weak(),
            );
            return;
        }
        if state.cam_engine.selected_feature.is_some() {
            // M62: feature properties are its branch in the browser.
            ui.label(
                egui::RichText::new(t!("properties.feature_in_browser"))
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
        ui.label(t!("properties.obj.name"));
        let mut name = snapshot.name.clone();
        if ui.text_edit_singleline(&mut name).changed() {
            if let Some(obj) = state.scene.get_mut(id) {
                obj.name = name;
            }
        }
    });
    ui.label(t!("properties.obj.type", kind = &snapshot.kind));
    ui.label(t!("properties.obj.id", id = id.0));
    if let Some(now) = state.scene.get(id).filter(|o| o.cad_body_id.is_some()).and_then(|o| o.body_role()) {
        let mut role = now;
        ui.horizontal(|ui| {
            ui.label(t!("roles.title"));
            egui::ComboBox::from_id_salt(("body_role", id.0)).selected_text(role.label()).show_ui(ui, |ui| {
                for r in crate::scene::object::BodyRole::ALL {
                    ui.selectable_value(&mut role, r, r.label()).on_hover_text(r.tip());
                }
            });
        });
        if role != now {
            state.set_body_role(&[id], role);
        }
    }

    let mut vis = snapshot.visible;
    if ui.checkbox(&mut vis, t!("properties.obj.visible")).changed() {
        if state.cam.set_object_visible(&mut state.scene, id, vis) {
            state.meshes_dirty = true;
        }
    }
    ui.label(if snapshot.effective_vis {
        t!("properties.obj.effective_visible")
    } else {
        t!("properties.obj.effective_hidden")
    });

    ui.separator();
    ui.strong(t!("properties.obj.position_rotation"));
    let t = snapshot.local_t.translation();
    let euler_deg = quat_to_euler_deg(snapshot.local_t.rotation());
    ui.label(t!(
        "properties.obj.position",
        x = format!("{:.3}", t.x),
        y = format!("{:.3}", t.y),
        z = format!("{:.3}", t.z)
    ));
    ui.label(t!(
        "properties.obj.rotation",
        x = format!("{:.1}", euler_deg.x),
        y = format!("{:.1}", euler_deg.y),
        z = format!("{:.1}", euler_deg.z)
    ));
    if let Some(wt) = snapshot.world_t {
        let w = wt.translation();
        ui.label(t!(
            "properties.obj.world",
            x = format!("{:.3}", w.x),
            y = format!("{:.3}", w.y),
            z = format!("{:.3}", w.z)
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
        if ui.small_button(t!("properties.obj.reset")).clicked() {
            state.undoable(t!("undo.what.place"), |st| {
                let _ = st.scene.set_transform(id, Transform3::identity());
            });
        }
        if delta != DVec3::ZERO {
            state.undoable(t!("undo.what.place"), |st| {
                let _ = st.scene.set_transform(id, Transform3::from_translation(t + delta));
            });
        }
    });

    if let Some(bb) = snapshot.bounding_box {
        let size = bb.size();
        ui.separator();
        ui.strong(t!("properties.obj.bounding_box"));
        ui.label(t!(
            "properties.obj.dimensions",
            x = format!("{:.3}", size.x),
            y = format!("{:.3}", size.y),
            z = format!("{:.3}", size.z)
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
        ui.label(t!("properties.obj.aabb_volume", v = format!("{aabb_vol:.4}")));
    }

    if let Some(body_id) = snapshot.cad_body_id {
        if let Some(doc) = &state.document {
            if let Some(body) = doc.find_body(body_id) {
                ui.separator();
                ui.strong(t!("properties.obj.geometry"));
                ui.label(t!("properties.obj.faces", n = body.faces.len()));
                ui.label(t!("properties.obj.edges", n = body.edges.len()));
                ui.label(t!("properties.obj.vertices", n = body.vertices.len()));
                ui.label(t!("properties.obj.surface_area", v = format!("{:.4}", body.surface_area)));
                match body.volume {
                    Some(v) => ui.label(t!("properties.obj.volume", v = format!("{v:.4}"))),
                    None => ui.label(t!("properties.obj.volume", v = "—")),
                };
                ui.label(t!("properties.obj.triangles", n = body.triangle_count));
                ui.label(format!("Shape: {:?}", body.shape_kind));
            }
        }
    }

    ui.separator();
    ui.strong(t!("properties.obj.material"));
    if let Some(mid) = snapshot.material_id {
        if let Some(mat) = state.scene.materials.get(&mid).cloned() {
            ui.label(t!("properties.obj.preset", name = &mat.name));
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
                ("properties.material.metal", MaterialId(1)),
                ("properties.material.assembly", MaterialId(2)),
                ("properties.material.stock", MaterialId(3)),
                ("properties.material.aluminium", MaterialId(9)),
                ("properties.material.tool", MaterialId(4)),
                ("properties.material.table", MaterialId(7)),
                ("properties.material.clamp", MaterialId(8)),
            ] {
                if ui.small_button(crate::i18n::tr(label)).clicked() {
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
            ui.strong(t!("properties.path.title"));
            ui.label(t!("properties.path.points", n = tp.point_count()));
            ui.label(t!("properties.path.segments", n = tp.segment_count()));
            ui.label(t!("properties.path.length_feed", len = format!("{:.3}", tp.length_of(MotionType::Feed))));
            ui.label(t!(
                "properties.path.length_rapid",
                len = format!("{:.3}", tp.length_of(MotionType::Rapid))
            ));
            let rapid = crate::cam::DEFAULT_RAPID_RATE;
            let est = tp.estimate_cycle_time(rapid);
            let time_lbl = crate::cam::format_cycle_time(est.seconds);
            ui.label(if est.used_defaults {
                t!("properties.path.cycle_time_defaults", time = &time_lbl)
            } else {
                t!("properties.path.cycle_time", time = &time_lbl)
            });
            let elapsed = crate::cam::path_walk::times(tp, state.cam.playback.progress).0;
            let remain = (est.seconds - elapsed).max(0.0);
            ui.label(t!(
                "properties.path.elapsed_remaining",
                elapsed = crate::cam::format_cycle_time(elapsed),
                remaining = crate::cam::format_cycle_time(remain)
            ));
            if let Some(f) = tp.points.iter().rev().find_map(|p| p.feed_rate) {
                ui.label(t!("properties.path.last_f", f = format!("{f:.0}")));
            }
            if let Some(s) = tp.points.iter().rev().find_map(|p| p.spindle_rpm) {
                ui.label(t!("properties.path.last_s", s = format!("{s:.0}")));
            }
            if let Some(t) = tp.points.iter().rev().find_map(|p| p.tool_number) {
                ui.label(t!("properties.path.last_t", t = t));
            }
            if let Some(src) = &tp.source_path {
                ui.label(t!("properties.path.source", path = src.display()));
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
                ui.strong(t!("properties.tool.title"));
                let mut diameter = spec.diameter as f32;
                let mut flute = spec.flute_length as f32;
                let mut overall = spec.overall_length as f32;
                let mut pocket = spec.pocket.unwrap_or(0) as i32;
                let mut changed = false;
                changed |= ui
                    .add(
                        egui::Slider::new(&mut diameter, 0.5..=80.0)
                            .text(t!("properties.tool.diameter"))
                            .unit(" mm"),
                    )
                    .changed();
                changed |= ui
                    .add(
                        egui::Slider::new(&mut flute, 1.0..=200.0)
                            .text(t!("properties.tool.flute_length"))
                            .unit(" mm"),
                    )
                    .changed();
                changed |= ui
                    .add(
                        egui::Slider::new(&mut overall, 5.0..=400.0)
                            .text(t!("properties.tool.overall_length"))
                            .unit(" mm"),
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
                        state.status = t!("properties.tool.pocket_error", err = err);
                    } else {
                        state.status = match p {
                            Some(n) => t!("properties.tool.pocket_set", n = n),
                            None => t!("properties.tool.pocket_none").into(),
                        };
                    }
                }
                match state.cam.tools.get(&tool_id).and_then(|t| t.mount.as_ref()) {
                    Some(m) => ui.label(t!(
                        "properties.tool.holder",
                        holder = &m.holder,
                        stickout = format!("{:.1}", m.stickout)
                    )),
                    None => ui.label(t!(
                        "properties.tool.holder_estimated",
                        d = format!("{:.1}", (diameter as f64 * 0.5 * 1.8).max(diameter as f64 * 0.5 + 1.0) * 2.0),
                        len = format!("{:.1}", (overall as f64 - flute as f64).max(diameter as f64 * 1.5))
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
                            state.status = t!(
                                "properties.tool.geometry_set",
                                d = format!("{diameter:.1}"),
                                flute = format!("{flute:.1}"),
                                overall = format!("{overall:.1}")
                            );
                        }
                        Err(err) => state.status = t!("properties.tool.error", err = err),
                    }
                }
            }
        }
    }

    ui.separator();
    if ui.button(t!("properties.obj.zoom_to_object")).clicked() {
        if let Some(bb) = snapshot.bounding_box {
            state.viewport.fit_bounds(&bb);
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
    ui.strong(t!("properties.multi.selected", n = n));
    ui.label(
        egui::RichText::new(t!("properties.multi.toggle_hint"))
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
        ui.strong(t!("properties.multi.common_bbox"));
        ui.label(t!("properties.multi.dimensions", size = format!("{:.3} × {:.3} × {:.3}", s.x, s.y, s.z)));
        ui.label(t!(
            "properties.multi.center",
            xyz = format!("{:.3}, {:.3}, {:.3}", bb.center().x, bb.center().y, bb.center().z)
        ));
        if ui.button(t!("properties.multi.zoom_to_selection")).clicked() {
            state.viewport.fit_bounds(&bb);
            state.viewport.camera.set_pivot(bb.center());
        }
    }
    ui.separator();
    ui.horizontal(|ui| {
        if ui.button(t!("properties.multi.all_visible")).clicked() {
            for &id in &state.scene.selection.clone() {
                if state.cam.set_object_visible(&mut state.scene, id, true) {
                    state.meshes_dirty = true;
                }
            }
        }
        if ui.button(t!("properties.multi.all_off")).clicked() {
            for &id in &state.scene.selection.clone() {
                if state.cam.set_object_visible(&mut state.scene, id, false) {
                    state.meshes_dirty = true;
                }
            }
        }
    });
    if ui.button(t!("properties.multi.clear_selection")).clicked() {
        state.scene.set_selection(None);
        state.status = t!("properties.multi.selection_cleared").into();
    }
}

pub(crate) fn show_document_summary(ui: &mut egui::Ui, state: &AppState) {
    if let Some(doc) = &state.document {
        ui.label(t!("properties.doc.no_object"));
        ui.separator();
        ui.strong(t!("properties.doc.title"));
        ui.label(t!("properties.doc.file", path = doc.source_path.display()));
        ui.label(t!("properties.doc.root_type", kind = format!("{:?}", doc.root_shape_type)));
        ui.label(t!("properties.doc.assemblies", n = doc.assemblies.len()));
        ui.label(t!("properties.doc.bodies", n = doc.bodies.len()));
        ui.label(t!("properties.obj.faces", n = doc.face_count()));
        ui.label(t!("properties.obj.edges", n = doc.edge_count()));
        ui.label(t!("properties.doc.brep_vertices", n = doc.brep_vertex_count()));
        ui.label(t!("properties.obj.triangles", n = doc.triangle_count()));
        let planar_faces = doc
            .bodies
            .iter()
            .flat_map(|b| b.faces.iter())
            .filter(|f| f.surface_kind.is_planar())
            .count();
        if planar_faces > 0 {
            ui.label(t!("properties.doc.planar_faces", n = planar_faces));
        }
        if let Some(bb) = doc.bounding_box {
            let s = bb.size();
            ui.label(t!("properties.doc.overall_size", size = format!("{:.3} × {:.3} × {:.3}", s.x, s.y, s.z)));
        }
        ui.separator();
        ui.label(t!("properties.doc.scene_objects", n = state.scene.object_count()));
        ui.label(t!("properties.doc.toolpaths", n = state.cam.toolpaths.len()));
        ui.label(t!("properties.doc.tools", n = state.cam.tools.len()));
        ui.label(t!(
            "properties.doc.cam_counts",
            features = state.cam_engine.features.len(),
            setups = state.cam_engine.setups.len(),
            ops = state.cam_engine.operations.len()
        ));
        ui.label(t!("properties.doc.wcs_active", wcs = state.cam_engine.wcs.active.label()));
    } else {
        ui.label("—");
        ui.label(
            egui::RichText::new(t!("properties.doc.open_step_hint"))
                .weak()
                .italics(),
        );
        if !state.cam.toolpaths.is_empty() {
            ui.separator();
            ui.label(t!("properties.doc.toolpaths", n = state.cam.toolpaths.len()));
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
        ui.collapsing(t!("properties.finish3d.title"), |ui| {
            ui.label(t!("properties.finish3d.zlevel"));
            ui.label(t!("properties.finish3d.parallel"));
            ui.label(t!("properties.finish3d.transition"));
            ui.label(t!(
                "properties.finish3d.steps",
                stepdown = format!("{:.3}", op.stepdown),
                stepover = format!("{:.3}", op.stepover)
            ));
            ui.label(t!("properties.finish3d.release_central"));
            if let (Some(nf), Some(nr), Some(nreach)) = (
                state.cam.last_surface_domain_faces,
                state.cam.last_surface_domain_regions,
                state.cam.last_surface_domain_reachable,
            ) {
                ui.separator();
                ui.strong(t!("properties.finish3d.partition_title"));
                ui.label(t!("properties.finish3d.partition", faces = nf, regions = nr, reachable = nreach));
                ui.label(t!("properties.finish3d.partition_note"));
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
                    ui.label(t!("properties.finish3d.path_origin", zlev = zlev, par = par));
                }
            }
            if let Some(q) = state.cam.last_finishing_quality.as_ref() {
                ui.separator();
                ui.strong(t!("properties.quality.title"));
                ui.label(if q.ok { t!("properties.quality.passed") } else { t!("properties.quality.failed") });
                ui.label(t!(
                    "properties.quality.scallop",
                    target = format!("{:.4}", q.theory_scallop_mm.unwrap_or(f64::NAN)),
                    max = format!("{:.4}", q.scallop.max_measured_mm),
                    tol = format!("{:.4}", q.tolerance_scallop_mm)
                ));
                ui.label(t!(
                    "properties.quality.coverage",
                    covered = format!("{:.1}", q.coverage.machinable_coverage_pct),
                    uncovered = format!("{:.1}", q.coverage.pct_uncovered)
                ));
                ui.label(t!(
                    "properties.quality.unreachable",
                    unreachable = format!("{:.1}", q.coverage.pct_unreachable_tool),
                    uncertain = format!("{:.1}", q.coverage.pct_uncertain)
                ));
                ui.label(t!(
                    "properties.quality.shares",
                    zlevel = format!("{:.0}", q.zlevel_share_pct),
                    parallel = format!("{:.0}", q.parallel_share_pct)
                ));
                ui.label(t!(
                    "properties.quality.transition",
                    ok = q.transition.ok,
                    rapid = q.transition.rapid_between_strategies
                ));
                if let Some(c) = q.continuous.as_ref() {
                    ui.separator();
                    ui.strong(t!("properties.quality.continuous_title"));
                    ui.label(t!(
                        "properties.quality.tracks",
                        tracks = c.n_tracks,
                        verified = c.n_verified_pairs,
                        ambiguous = c.n_ambiguous_adjacency
                    ));
                    ui.label(t!(
                        "properties.quality.samples",
                        n = c.n_adaptive_samples,
                        res = format!("{:.3}", c.resolution_mm)
                    ));
                    ui.label(t!(
                        "properties.quality.max_scallop",
                        scallop = format!("{:.4}", c.max_scallop_mm),
                        gap = format!("{:.3}", c.max_gap_width_mm),
                        uncertain = c.n_uncertain_regions
                    ));
                    ui.label(t!(
                        "properties.quality.coverage_split",
                        z = format!("{:.0}", q.coverage.zlevel_machinable_pct),
                        parallel = format!("{:.0}", q.coverage.parallel_machinable_pct),
                        gap = format!("{:.3}", q.coverage.max_gap_area_proxy)
                    ));
                    if !q.coverage.face_rows.is_empty() {
                        ui.label(t!("properties.quality.face_rows", n = q.coverage.face_rows.len()));
                    }
                }
                if let Some(r) = &q.rest {
                    ui.label(t!(
                        "properties.quality.rest_volume",
                        removed = format!("{:.1}", r.removed_mm3),
                        rapid = format!("{:.3}", r.rapid_removed_mm3)
                    ));
                }
                if let Some(sn) = q.surface_norm.as_ref() {
                    ui.separator();
                    ui.strong(t!("properties.surface.title"));
                    ui.label(t!(
                        "properties.surface.status",
                        status = sn.status.label(),
                        integration = sn.integration.label(),
                        delta = format!("{:.3}", sn.convergence_delta_rel)
                    ));
                    if !sn.integration.allows_improvement_claim() {
                        ui.colored_label(
                            egui::Color32::from_rgb(180, 90, 40),
                            t!("properties.surface.not_confirmed", integration = sn.integration.label()),
                        );
                    }
                    ui.label(
                        egui::RichText::new(t!(
                            "properties.surface.raw",
                            exceeded = sn.raw.scallop_exceeded_sample_count,
                            within = sn.raw.scallop_within_sample_count,
                            uncertain = sn.raw.scallop_uncertain_sample_count,
                            reference = sn.raw.reference_sample_count
                        ))
                        .small()
                        .weak(),
                    );
                    ui.label(crate::i18n::units::shown(format!(
                        "Jacobian: h_max {:.4} · Ā {:.4} · RMS {:.4} mm",
                        sn.max_scallop_mm, sn.area_weighted_mean_mm, sn.area_weighted_rms_mm
                    )));
                    ui.label(t!(
                        "properties.surface.error_area",
                        area = format!("{:.1}", sn.scallop_exceeded_area_estimate),
                        largest = format!("{:.1}", sn.largest_error_region_area_mm2),
                        uncertain = format!("{:.1}", sn.uncertain_area_estimate_mm2)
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
                        egui::RichText::new(t!(
                            "properties.surface.convergence",
                            mean = format!(
                                "{:.4}/{:.4}/{:.4}",
                                sn.convergence.mean_coarse, sn.convergence.mean_medium, sn.convergence.mean_fine
                            ),
                            area = format!(
                                "{:.1}/{:.1}/{:.1}",
                                sn.convergence.total_area_coarse,
                                sn.convergence.total_area_medium,
                                sn.convergence.total_area_fine
                            ),
                            err = format!(
                                "{:.1}/{:.1}/{:.1}",
                                sn.convergence.err_area_coarse, sn.convergence.err_area_medium, sn.convergence.err_area_fine
                            ),
                            delta = format!("{:.3}", sn.convergence.delta_medium_fine_rel),
                            face_delta = format!("{:.3}", sn.convergence.occt_area_max_rel_err)
                        ))
                        .small()
                        .weak(),
                    );
                    ui.label(t!("properties.surface.raw_note"));
                }
                if let Some(rr) = state.cam.last_finishing_refinement.as_ref() {
                    ui.separator();
                    ui.strong(t!("properties.refine.title"));
                    ui.label(t!(
                        "properties.refine.result",
                        outcome = rr.outcome.label(),
                        reason = &rr.abort_reason
                    ));
                    ui.label(t!(
                        "properties.refine.iterations",
                        n = rr.iterations.len(),
                        tracks = rr.total_added_tracks,
                        feed = format!("{:.1}", rr.total_added_feed_mm)
                    ));
                    ui.label(format!(
                        "{} {} · Scallop {:.4}→{:.4} · Cov {:.1}%→{:.1}%",
                        t!("properties.refine.targets"),
                        rr.targets.len(),
                        rr.initial_quality.scallop.max_measured_mm,
                        rr.final_quality.scallop.max_measured_mm,
                        rr.initial_quality.coverage.machinable_coverage_pct,
                        rr.final_quality.coverage.machinable_coverage_pct
                    ));
                    if let Some(qm) = rr.quality_map.as_ref() {
                        ui.label(t!(
                            "properties.refine.quality_map",
                            entries = qm.entries.len(),
                            regions = qm.regions.len(),
                            integration = &qm.integration
                        ));
                        ui.label(
                            egui::RichText::new(crate::i18n::units::shown(format!(
                                "{} Scallop {:.1} · Gap {:.1} · Unreach {:.1} · Keepout {:.1} · Unc {:.1} mm²",
                                t!("properties.refine.class_area"),
                                qm.class_areas.machinable_scallop_mm2,
                                qm.class_areas.machinable_coverage_gap_mm2,
                                qm.class_areas.unreachable_mm2,
                                qm.class_areas.keepout_mm2,
                                qm.uncertain_area_mm2
                            )))
                            .small()
                            .weak(),
                        );
                        let n_elig = qm.regions.iter().filter(|r| r.refine_eligible).count();
                        ui.label(t!(
                            "properties.refine.eligible",
                            n = n_elig,
                            before = format!("{:.1}", rr.uncertain_area_before_mm2),
                            after = format!("{:.1}", rr.uncertain_area_after_mm2)
                        ));
                    }
                    if let Some(plan) = rr.candidate_plan.as_ref() {
                        ui.label(t!(
                            "properties.refine.plan",
                            hml = format!("{}/{}/{}", plan.n_high, plan.n_medium, plan.n_low),
                            targets = plan.n_targets_emitted,
                            prefiltered = plan.n_prefiltered,
                            blocked = format!("{}/{}/{}", plan.n_uncertain, plan.n_keepout, plan.n_unreachable)
                        ));
                        ui.label(
                            egui::RichText::new(t!(
                                "properties.refine.curvature",
                                counts = format!(
                                    "{}/{}/{}/{}",
                                    plan.n_convex, plan.n_concave, plan.n_flat, plan.n_curvature_uncertain
                                ),
                                min = format!("{:.3}", plan.stepover_min_mm),
                                max = format!("{:.3}", plan.stepover_max_mm)
                            ))
                            .small()
                            .weak(),
                        );
                    }
                    if let Some(rb) = rr.regional_balance.as_ref() {
                        ui.label(t!(
                            "properties.refine.regional",
                            comparable = rb.n_comparable,
                            improved = rb.n_improved,
                            unchanged = rb.n_unchanged,
                            regressed = rb.n_regressed,
                            new = rb.n_new_error,
                            ambiguous = rb.n_ambiguous,
                            uncertain = rb.n_uncertain
                        ));
                        ui.label(t!(
                            "properties.refine.eliminated",
                            eliminated = rb.n_eliminated,
                            unproven = rb.n_disappeared_unproven,
                            split = rb.n_split_merge,
                            orphan = rb.n_same_face_orphan_new
                        ));
                        ui.label(t!(
                            "properties.refine.largest_regression",
                            area = format!("{:.1}", rb.largest_regression_err_area_mm2),
                            ok = rb.accept_ok,
                            reason = &rb.reject_reason
                        ));
                    }
                    let n_acc = rr.iterations.iter().filter(|i| i.accepted).count();
                    let n_rej = rr.iterations.iter().filter(|i| !i.accepted).count();
                    ui.label(t!("properties.refine.candidates", accepted = n_acc, rejected = n_rej));
                    if let (Some(a), Some(b)) = (
                        rr.initial_quality.surface_norm.as_ref(),
                        rr.final_quality.surface_norm.as_ref(),
                    ) {
                        ui.label(crate::i18n::units::shown(format!(
                            "{} Ā {:.4}→{:.4} · ErrA {:.1}→{:.1} mm² · maxReg {:.1}→{:.1}",
                            t!("properties.refine.surface"),
                            a.area_weighted_mean_mm,
                            b.area_weighted_mean_mm,
                            a.scallop_exceeded_area_estimate,
                            b.scallop_exceeded_area_estimate,
                            a.largest_error_region_area_mm2,
                            b.largest_error_region_area_mm2
                        )));
                    }
                    let blocked = rr
                        .targets
                        .iter()
                        .filter(|t| !t.class.refinable())
                        .count();
                    ui.label(t!("properties.refine.blocked_targets", n = blocked));
                    ui.label(t!("properties.refine.reports_separate"));
                    ui.label(t!("properties.quality.no_release"));
                }
                ui.label(t!("properties.quality.no_release"));
            }
        })
        .header_response
        .on_hover_text(t!("properties.finish3d.title_tip"));
    }
    // Phase 14.32.5 — pocket engine diagnosis from the productive GUI path.
    if matches!(op.kind, crate::cam::OperationKind::PocketMilling) {
        if let Some(diag) = state.cam.pocket_diagnosis_for_op(id) {
            ui.collapsing(t!("properties.pocket_title"), |ui| {
                for line in diag.lines_de() {
                    ui.label(egui::RichText::new(line).small());
                }
            });
        } else {
            ui.label(
                egui::RichText::new(t!("properties.pocket_no_diagnosis"))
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
            egui::RichText::new(t!("properties.no_diagnosis"))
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
        ui.strong(t!("properties.safety.title"));
        ui.label(egui::RichText::new(t!("properties.safety.display_only")).small().weak());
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
    ui.label(t!("properties.safety.feasibility", value = op.feasibility.label()));
    match op.toolpath_id {
        None => {
            ui.label(t!("properties.safety.collision_no_path"));
        }
        Some(tid) => {
            match state.cam.pocket_export_gate(tid) {
                Some(true) => {
                    ui.label(t!("properties.safety.pocket_release_granted"));
                }
                Some(false) => {
                    ui.colored_label(t.error, t!("properties.safety.pocket_release_refused"));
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
                        t!("properties.safety.collision_unchecked"),
                    );
                }
            }
            ui.label(
                egui::RichText::new(t!("properties.safety.export_checked"))
                    .small()
                    .weak(),
            );
        }
    }
    let findings = crate::app::op_status::op_findings(&state.cam_engine, op);
    if !findings.is_empty() {
        egui::CollapsingHeader::new(t!("properties.safety.findings", n = findings.len()))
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
    ui.strong(t!("properties.setup.title"));
    ui.label(&s.name);
    match s.rotary_position {
        Some(p) => ui.label(t!(
            "properties.setup.rotary",
            axis = p.axis.label(),
            angle = format!("{:.3}", p.angle_deg)
        )),
        None => ui.label(t!("properties.setup.rotary_none")),
    };
    ui.label(state.cam_engine.machine_kinematics.summary_de());
    ui.label(format!("WCS: {}", s.wcs_slot.label()));
    ui.label(t!(
        "properties.setup.origin",
        xyz = format!("{:.2}, {:.2}, {:.2}", s.origin().x, s.origin().y, s.origin().z)
    ));
    let ax = s.tool_axis();
    ui.label(t!("properties.setup.tool_axis", xyz = format!("{:.3}, {:.3}, {:.3}", ax.x, ax.y, ax.z)));
    ui.label(t!("properties.setup.counts", features = s.feature_ids.len(), ops = s.operation_ids.len()));
    if ui.button(t!("properties.setup.activate_wcs")).clicked() {
        state.no_step(|st| {
            st.cam_engine.activate_setup_wcs(id);
            st.cam.wcs_origin = s.origin();
        });
    }
}

fn quat_to_euler_deg(q: DQuat) -> DVec3 {
    let (yaw, pitch, roll) = q.to_euler(glam::EulerRot::YXZ);
    dvec3(pitch.to_degrees(), yaw.to_degrees(), roll.to_degrees())
}

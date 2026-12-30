//! Screen-space overlays: ground grid, XYZ axes, bounding boxes, toolpaths, tool.

use crate::cam::CollisionKind;
use crate::cam::collision_diagnostic::{CamCollisionDiagnostic, CollisionSeverity};
use crate::cam::heightfield::HeightField;
use crate::cam::occupancy::OccupancyGrid;
use crate::cam::octree::AdaptiveOctree;
use crate::cam::path_check::PathCollisionEvent;
use crate::cam::playback::ToolPose;
use crate::cam::rest_machining::RestMaterialComponent;
use crate::cam::rest_material_compare::StockDeviationClass;
use crate::cam::safety_overlay::{
    CamSafetyOverlay, SafetyGeometry, SafetyOverlayItem, SafetyVisibilityKind,
};
use crate::cam::tool::CuttingToolSpec;
use crate::cam::toolpath::{
    DEFAULT_FEED_RATE, MotionType, ProgramStop, Toolpath, feed_rate_norm, feed_rate_rgb,
};
use crate::geometry::bounding_box::Aabb;
use crate::renderer::camera::Camera;
use crate::scene::object::ObjectKind;
use crate::scene::scene::Scene;
use eframe::egui;
use glam::{DMat4, DVec3, DVec4, dvec3};

pub struct ToolPreview<'a> {
    pub pose: ToolPose,
    pub tool: &'a CuttingToolSpec,
}

pub struct CamOverlayOpts<'a> {
    pub show_grid: bool,
    pub show_axes: bool,
    pub show_bboxes: bool,
    pub show_toolpaths: bool,
    /// M41: the toolpath lines are drawn depth-tested in the GPU pass; the
    /// overlay then only adds collision marks, stops, tool changes, legend.
    pub toolpaths_in_gpu: bool,
    pub show_stock: bool,
    pub show_machining_progress: bool,
    pub show_heightfield_wire: bool,
    pub show_occupancy: bool,
    pub show_octree: bool,
    pub show_path_scan_markers: bool,
    pub path_scan_hits: Option<&'a [PathCollisionEvent]>,
    pub path_scan_focus: usize,
    pub show_program_stops: bool,
    /// Draw T-change markers (Phase 45).
    pub show_tool_changes: bool,
    /// Color feed segments by programmed F (Phase 44).
    pub show_feed_colors: bool,
    pub show_clearance_plane: bool,
    pub clearance_z: Option<f64>,
    /// The stock under the Safe-Z plane (its footprint, and its top in a
    /// turned view).
    pub clearance_stock: Option<&'a crate::cam::stock::StockBox>,
    pub show_work_envelope: bool,
    pub work_envelope: Option<Aabb>,
    pub show_wcs: bool,
    pub wcs_origin: Option<DVec3>,
    /// The zeros of the raw blocks, instead of the one for all.
    pub block_zeros: Vec<DVec3>,
    pub show_collision_zone: bool,
    pub collision_zone: Option<Aabb>,
    pub collision_tip: Option<DVec3>,
    /// Arc-length progress \[0,1\] of the active toolpath.
    pub path_progress: f64,
    pub active_toolpath_id: Option<crate::scene::object_id::ToolpathId>,
    pub stock_aabb: Option<Aabb>,
    /// Raw blocks, drawn one by one instead of the box round them.
    pub stock_blocks: &'a [crate::cam::stock::StockBlock],
    /// Round stock (centre of the underside, radius, height): drawn as a
    /// cylinder instead of its envelope box.
    /// Round stock: base point, radius, length, axis.
    pub stock_cylinder: Option<RoundOutline>,
    /// Vorbereiten: Rohteil nodes that set the WCS on click.
    pub wcs_nodes: &'a [DVec3],
    /// Copies of the part on the plasma sheet: right click finds them.
    pub part_copies: &'a [crate::scene::object_id::CadObjectId],
    pub heightfield: Option<&'a HeightField>,
    pub occupancy: Option<&'a OccupancyGrid>,
    pub octree: Option<&'a AdaptiveOctree>,
    /// Phase 13.0 deviation overlay (toggle; never the Restmesh).
    pub show_deviation_overlay: bool,
    pub deviation_points: Option<&'a [(DVec3, StockDeviationClass)]>,
    /// Phase 13.1 rest-component overlay.
    pub show_rest_components: bool,
    pub rest_components: Option<&'a [RestMaterialComponent]>,
    /// Phase 13.3 selected Pocket candidate: outer + island inner wires.
    pub rest_pocket_outer: Option<&'a [DVec3]>,
    pub rest_pocket_inners: Option<&'a [Vec<DVec3>]>,
    /// Selected CAM feature highlight (Prompt 8).
    pub feature_bounds: Option<Aabb>,
    pub feature_position: Option<DVec3>,
    pub feature_normal: Option<DVec3>,
    pub feature_approach: Option<DVec3>,
    /// All enabled feature AABBs (dim wireframes).
    pub feature_bounds_all: &'a [Aabb],
    /// Optional dimension label at selected feature position.
    pub feature_dim_label: Option<&'a str>,
    pub show_features: bool,
    /// Outlines of the engravings laid on from a drawing (they are not in the
    /// model), without and with the mark.
    pub template_lines: [Vec<(DVec3, DVec3)>; 2],
    /// M53 — draw the feature outline boxes (all + marked feature).
    pub show_feature_outlines: bool,
    /// Phase 14.24 — authoritative keep-out / island / uncertain overlay.
    pub safety_overlay: Option<&'a CamSafetyOverlay>,
    pub show_keepouts: bool,
    pub show_material_islands: bool,
    pub show_uncertain: bool,
    /// Phase 14.25 — collision diagnostic overlay (no re-check in the renderer).
    pub collision_diagnostic: Option<&'a CamCollisionDiagnostic>,
    pub collision_diag_focus: usize,
    pub show_collisions: bool,
    pub show_clearance_warnings: bool,
    pub show_uncertain_collisions: bool,
    pub show_collision_segments: bool,
}

pub fn draw(
    ui: &egui::Ui,
    rect: egui::Rect,
    camera: &Camera,
    aspect: f64,
    scene: &Scene,
    toolpaths: &[&Toolpath],
    tool_preview: Option<ToolPreview<'_>>,
    opts: CamOverlayOpts<'_>,
) {
    let painter = ui.painter_at(rect);
    let vp = camera.view_proj(aspect);

    if opts.show_grid {
        draw_grid(&painter, rect, vp * camera.machine_pose.inverse(), camera);
    }
    // Machine-fixed (as table and grid): counter-turned in a turned view.
    let fixed_vp = vp * camera.machine_pose.inverse();
    if opts.show_axes {
        draw_axes(&painter, rect, fixed_vp);
    }
    if opts.show_bboxes {
        for obj in &scene.objects {
            if matches!(obj.kind, ObjectKind::Stock) {
                continue; // drawn separately as stock preview
            }
            if let Some(bb) = obj.bounding_box {
                let world = scene.world_matrix(obj.id).unwrap_or(DMat4::IDENTITY);
                let ovp = if matches!(obj.kind, ObjectKind::MachineTable) { fixed_vp } else { vp };
                draw_aabb(&painter, rect, ovp, &bb, world, obj.selected);
            }
        }
    }
    // With the GPU pass the outline is drawn there, depth-tested.
    if opts.show_stock && !opts.toolpaths_in_gpu {
        for b in opts.stock_blocks {
            match round_of(&b.stock) {
                Some(round) => draw_stock_cylinder(&painter, rect, vp, round),
                None => draw_stock_aabb(&painter, rect, vp, &b.stock.aabb),
            }
        }
        if !opts.stock_blocks.is_empty() {
            // Drawn above.
        } else if let Some(round) = opts.stock_cylinder {
            draw_stock_cylinder(&painter, rect, vp, round);
        } else if let Some(bb) = opts.stock_aabb {
            draw_stock_aabb(&painter, rect, vp, &bb);
        }
    }
    if !opts.wcs_nodes.is_empty() {
        draw_wcs_nodes(ui, &painter, rect, vp, opts.wcs_nodes, !opts.block_zeros.is_empty());
    }
    if opts.show_heightfield_wire {
        if let Some(hf) = opts.heightfield {
            draw_heightfield(&painter, rect, vp, hf);
        }
    }
    if opts.show_occupancy {
        if let Some(grid) = opts.occupancy {
            draw_occupancy(&painter, rect, vp, grid);
        }
    }
    if opts.show_deviation_overlay {
        if let Some(pts) = opts.deviation_points {
            draw_deviation_overlay(&painter, rect, vp, pts);
        }
    }
    if opts.show_rest_components {
        if let Some(comps) = opts.rest_components {
            draw_rest_components(&painter, rect, vp, comps);
        }
        if let Some(outer) = opts.rest_pocket_outer {
            draw_rest_contour(
                &painter,
                rect,
                vp,
                outer,
                egui::Color32::from_rgb(40, 200, 120),
                2.0,
            );
        }
        if let Some(inners) = opts.rest_pocket_inners {
            for inner in inners {
                draw_rest_contour(
                    &painter,
                    rect,
                    vp,
                    inner,
                    egui::Color32::from_rgb(220, 80, 200),
                    2.0,
                );
            }
        }
    }
    if opts.show_octree {
        if let Some(tree) = opts.octree {
            draw_octree(&painter, rect, vp, tree);
        }
    }
    // Prefer Phase-14.25 diagnostic markers when present; else legacy path-scan crosses.
    let drew_diag = if let Some(diag) = opts.collision_diagnostic {
        draw_collision_diagnostic(
            &painter,
            rect,
            vp,
            diag,
            opts.collision_diag_focus,
            opts.show_collisions,
            opts.show_clearance_warnings,
            opts.show_uncertain_collisions,
        );
        !diag.items.is_empty()
    } else {
        false
    };
    if !drew_diag && opts.show_path_scan_markers {
        if let Some(hits) = opts.path_scan_hits {
            draw_path_scan_markers(&painter, rect, vp, hits, opts.path_scan_focus);
        }
    }
    if opts.show_clearance_plane {
        if let (Some(z), Some(stock)) = (opts.clearance_z, opts.clearance_stock) {
            // Safe-Z is a machine height (normal to the spindle): machine-fixed
            // as the table, over the turned stock at its top + the entered
            // distance — as the checks take it (`SafeZ`).
            let (_, turn, shift) = camera.machine_pose.to_scale_rotation_translation();
            let pl = crate::cam::collision::heuristics::SafeZ { z, turn }.plane(stock);
            let xy = Aabb { min: pl.min + shift, max: pl.max + shift };
            draw_clearance_plane(&painter, rect, fixed_vp, xy, xy.max.z);
        }
    }
    // With the GPU pass the envelope is drawn there, depth-tested: the part,
    // the table and the stock hide its far edges.
    if opts.show_work_envelope && !opts.toolpaths_in_gpu {
        if let Some(bb) = opts.work_envelope {
            // Machine-fixed: counter-turned in a 3+1 simulation view.
            draw_work_envelope(&painter, rect, vp * camera.machine_pose.inverse(), &bb);
        }
    }
    if opts.show_wcs {
        for origin in &opts.block_zeros {
            draw_wcs_axes(&painter, rect, vp, *origin);
        }
        if let Some(origin) = opts.wcs_origin.filter(|_| opts.block_zeros.is_empty()) {
            draw_wcs_axes(&painter, rect, vp, origin);
        }
    }
    if opts.show_features {
        if opts.show_feature_outlines {
            for bb in opts.feature_bounds_all {
                draw_feature_aabb_dim(&painter, rect, vp, bb);
            }
            if let Some(bb) = opts.feature_bounds {
                draw_feature_aabb(&painter, rect, vp, &bb);
            }
        }
        if let (Some(p), Some(n)) = (opts.feature_position, opts.feature_normal) {
            draw_feature_arrow(
                &painter,
                rect,
                vp,
                p,
                n,
                egui::Color32::from_rgb(80, 180, 255),
            );
        }
        if let (Some(p), Some(a)) = (opts.feature_position, opts.feature_approach) {
            let distinct = opts
                .feature_normal
                .map(|n| n.dot(a).abs() < 0.98)
                .unwrap_or(true);
            if distinct {
                draw_feature_arrow(
                    &painter,
                    rect,
                    vp,
                    p,
                    a,
                    egui::Color32::from_rgb(255, 160, 40),
                );
            }
        }
        if let (Some(p), Some(label)) = (opts.feature_position, opts.feature_dim_label) {
            draw_feature_label(&painter, rect, vp, p, label);
        }
    }
    if opts.show_collision_zone {
        if let Some(bb) = opts.collision_zone {
            draw_collision_zone(&painter, rect, vp, &bb);
        }
        if let Some(tip) = opts.collision_tip {
            draw_collision_tip(&painter, rect, vp, tip);
        }
    }
    // Phase 14.24 — safety overlays under toolpaths so Feed/Rapid stay readable.
    if let Some(safety) = opts.safety_overlay {
        draw_safety_overlay(
            &painter,
            rect,
            vp,
            safety,
            opts.show_keepouts,
            opts.show_material_islands,
            opts.show_uncertain,
            opts.show_collisions,
            opts.show_uncertain_collisions,
        );
    }
    if opts.show_toolpaths {
        for (tp, spec) in toolpath_draw_specs(scene, toolpaths, &opts) {
            if !opts.toolpaths_in_gpu {
                draw_toolpath(
                    &painter,
                    rect,
                    vp,
                    tp,
                    spec.selected,
                    spec.progress,
                    spec.feed_colors,
                );
            }
            if opts.show_collision_segments {
                if let Some(diag) = opts.collision_diagnostic {
                    if opts.active_toolpath_id == Some(tp.id) {
                        draw_collision_segments(
                            &painter,
                            rect,
                            vp,
                            tp,
                            diag,
                            opts.show_collisions,
                            opts.show_clearance_warnings,
                            opts.show_uncertain_collisions,
                        );
                    }
                }
            }
            if opts.show_program_stops {
                draw_program_stops(&painter, rect, vp, tp);
            }
            if opts.show_tool_changes {
                draw_tool_changes(&painter, rect, vp, tp);
            }
            if opts.show_feed_colors {
                if let Some((lo, hi)) = tp.feed_rate_range() {
                    draw_feed_legend(&painter, rect, lo, hi);
                }
            }
        }
    }
    if let Some(preview) = tool_preview {
        draw_tool_cylinder(&painter, rect, vp, preview.pose, preview.tool);
    }
}

pub(crate) fn project(vp: DMat4, p: DVec3, rect: egui::Rect) -> Option<egui::Pos2> {
    let clip = vp * DVec4::new(p.x, p.y, p.z, 1.0);
    if clip.w.abs() < 1e-9 {
        return None;
    }
    let ndc = clip.truncate() / clip.w;
    if ndc.z < -1.0 || ndc.z > 1.0 {
        return None;
    }
    let x = rect.min.x + (ndc.x as f32 * 0.5 + 0.5) * rect.width();
    let y = rect.min.y + (1.0 - (ndc.y as f32 * 0.5 + 0.5)) * rect.height();
    Some(egui::pos2(x, y))
}

fn line(
    painter: &egui::Painter,
    rect: egui::Rect,
    vp: DMat4,
    a: DVec3,
    b: DVec3,
    color: egui::Color32,
    width: f32,
) {
    if let (Some(pa), Some(pb)) = (project(vp, a, rect), project(vp, b, rect)) {
        painter.line_segment([pa, pb], egui::Stroke::new(width, color));
    }
}

fn draw_grid(painter: &egui::Painter, rect: egui::Rect, vp: DMat4, camera: &Camera) {
    let origin = dvec3(camera.target.x, camera.target.y, 0.0);
    let view_px = [rect.width() as f64, rect.height() as f64];
    let (step, n) = crate::renderer::camera::screen_grid(vp, origin, view_px).unwrap_or_else(|| {
        // Centre not on screen: the zoom-dependent grid.
        let span = (camera.view_scale() * 2.0).clamp(10.0, 500.0);
        let step = nice_step(span / 5.0);
        (step, (span / step).ceil() as i32)
    });
    let span = step * n as f64;
    let color = egui::Color32::from_rgba_unmultiplied(120, 120, 130, 80);
    let major = egui::Color32::from_rgba_unmultiplied(160, 160, 170, 120);
    for i in -n..=n {
        let t = i as f64 * step;
        let col = if i == 0 { major } else { color };
        line(
            painter,
            rect,
            vp,
            dvec3(origin.x + t, origin.y - span, 0.0),
            dvec3(origin.x + t, origin.y + span, 0.0),
            col,
            if i == 0 { 1.5 } else { 1.0 },
        );
        line(
            painter,
            rect,
            vp,
            dvec3(origin.x - span, origin.y + t, 0.0),
            dvec3(origin.x + span, origin.y + t, 0.0),
            col,
            if i == 0 { 1.5 } else { 1.0 },
        );
    }
}

pub(crate) fn nice_step(raw: f64) -> f64 {
    let exp = raw.log10().floor();
    let base = 10f64.powf(exp);
    let frac = raw / base;
    let nice = if frac < 1.5 {
        1.0
    } else if frac < 3.5 {
        2.0
    } else if frac < 7.5 {
        5.0
    } else {
        10.0
    };
    nice * base
}

fn draw_axes(painter: &egui::Painter, rect: egui::Rect, vp: DMat4) {
    let o = DVec3::ZERO;
    // Fixed world axes at origin; length is decorative.
    let len = 25.0;
    line(
        painter,
        rect,
        vp,
        o,
        dvec3(len, 0.0, 0.0),
        egui::Color32::from_rgb(220, 60, 60),
        2.0,
    );
    line(
        painter,
        rect,
        vp,
        o,
        dvec3(0.0, len, 0.0),
        egui::Color32::from_rgb(60, 200, 80),
        2.0,
    );
    line(
        painter,
        rect,
        vp,
        o,
        dvec3(0.0, 0.0, len),
        egui::Color32::from_rgb(60, 120, 240),
        2.0,
    );
}

fn draw_tool_cylinder(
    painter: &egui::Painter,
    rect: egui::Rect,
    vp: DMat4,
    pose: ToolPose,
    tool: &CuttingToolSpec,
) {
    let tip = pose.position;
    let axis = pose.axis.try_normalize().unwrap_or(dvec3(0.0, 0.0, 1.0));
    let len = tool.flute_length.max(tool.diameter);
    let shank_end = tip + axis * len;
    let r = (tool.diameter * 0.5).max(0.1);
    let color = match pose.motion {
        MotionType::Feed => egui::Color32::from_rgb(40, 100, 220),
        MotionType::Rapid => egui::Color32::from_rgb(80, 180, 220),
    };
    let side = if axis.x.abs() < 0.9 {
        axis.cross(dvec3(1.0, 0.0, 0.0)).normalize()
    } else {
        axis.cross(dvec3(0.0, 1.0, 0.0)).normalize()
    };
    let up = axis.cross(side).normalize();

    // Dense ring (48) so the silhouette reads as a circle, not a dodecagon.
    const N: usize = 48;
    const RINGS: usize = 5; // tip … shank along the flute

    let mut rings: Vec<Vec<DVec3>> = Vec::with_capacity(RINGS);
    for ri in 0..RINGS {
        let t = ri as f64 / (RINGS - 1) as f64;
        let center = tip + axis * (len * t);
        let mut ring = Vec::with_capacity(N);
        for i in 0..N {
            let a = (i as f64) * std::f64::consts::TAU / N as f64;
            let offset = side * (a.cos() * r) + up * (a.sin() * r);
            ring.push(center + offset);
        }
        rings.push(ring);
    }

    // Circumference polylines
    for ring in &rings {
        for i in 0..N {
            let j = (i + 1) % N;
            line(painter, rect, vp, ring[i], ring[j], color, 1.15);
        }
    }
    // Generators (every 4th spoke — enough for round feel, not a cage)
    for i in (0..N).step_by(4) {
        line(
            painter,
            rect,
            vp,
            rings[0][i],
            rings[RINGS - 1][i],
            color,
            0.9,
        );
    }
    // Center axis
    line(painter, rect, vp, tip, shank_end, color, 1.5);
}

fn draw_program_stops(painter: &egui::Painter, rect: egui::Rect, vp: DMat4, tp: &Toolpath) {
    for (i, pt) in tp.points.iter().enumerate() {
        let (color, label) = match pt.program_stop {
            ProgramStop::None => continue,
            ProgramStop::Mandatory => (egui::Color32::from_rgb(255, 60, 60), "M0"),
            ProgramStop::Optional => (egui::Color32::from_rgb(255, 200, 40), "M1"),
        };
        let Some(screen) = project(vp, pt.position, rect) else {
            continue;
        };
        let r = 5.0;
        painter.circle_stroke(screen, r, egui::Stroke::new(2.0_f32, color));
        painter.line_segment(
            [screen - egui::vec2(r, 0.0), screen + egui::vec2(r, 0.0)],
            egui::Stroke::new(1.5_f32, color),
        );
        painter.line_segment(
            [screen - egui::vec2(0.0, r), screen + egui::vec2(0.0, r)],
            egui::Stroke::new(1.5_f32, color),
        );
        painter.text(
            screen + egui::vec2(7.0, -4.0),
            egui::Align2::LEFT_BOTTOM,
            format!("{label}#{i}"),
            egui::FontId::proportional(11.0),
            color,
        );
    }
}

fn draw_tool_changes(painter: &egui::Painter, rect: egui::Rect, vp: DMat4, tp: &Toolpath) {
    let color = egui::Color32::from_rgb(180, 100, 255);
    for &i in &tp.tool_change_indices() {
        let Some(pt) = tp.points.get(i) else {
            continue;
        };
        let Some(t) = pt.tool_number else {
            continue;
        };
        let Some(screen) = project(vp, pt.position, rect) else {
            continue;
        };
        let r = 6.0_f32;
        // Diamond marker
        let pts = [
            screen + egui::vec2(0.0, -r),
            screen + egui::vec2(r, 0.0),
            screen + egui::vec2(0.0, r),
            screen + egui::vec2(-r, 0.0),
            screen + egui::vec2(0.0, -r),
        ];
        for w in pts.windows(2) {
            painter.line_segment([w[0], w[1]], egui::Stroke::new(2.0_f32, color));
        }
        painter.text(
            screen + egui::vec2(8.0, -4.0),
            egui::Align2::LEFT_BOTTOM,
            format!("T{t}"),
            egui::FontId::proportional(11.0),
            color,
        );
    }
}

fn feed_segment_color(
    end: &crate::cam::toolpath::ToolpathPoint,
    lo: f64,
    hi: f64,
) -> egui::Color32 {
    let f = end
        .feed_rate
        .filter(|v| *v > 1e-9)
        .unwrap_or(DEFAULT_FEED_RATE);
    let (r, g, b) = feed_rate_rgb(feed_rate_norm(f, lo, hi));
    egui::Color32::from_rgb(r, g, b)
}

fn dim_color(c: egui::Color32, factor: f32) -> egui::Color32 {
    egui::Color32::from_rgb(
        ((c.r() as f32) * factor) as u8,
        ((c.g() as f32) * factor) as u8,
        ((c.b() as f32) * factor) as u8,
    )
}

fn draw_feed_legend(painter: &egui::Painter, rect: egui::Rect, lo: f64, hi: f64) {
    let w = 110.0;
    let h = 10.0;
    let pad = 10.0;
    let origin = egui::pos2(rect.right() - w - pad, rect.top() + pad);
    let n = 24;
    for i in 0..n {
        let t0 = i as f64 / n as f64;
        let t1 = (i + 1) as f64 / n as f64;
        let (r, g, b) = feed_rate_rgb((t0 + t1) * 0.5);
        let x0 = origin.x + (t0 as f32) * w;
        let x1 = origin.x + (t1 as f32) * w;
        painter.rect_filled(
            egui::Rect::from_min_max(egui::pos2(x0, origin.y), egui::pos2(x1, origin.y + h)),
            0.0,
            egui::Color32::from_rgb(r, g, b),
        );
    }
    let label = if (hi - lo).abs() < 1e-6 {
        format!("F {lo:.0}")
    } else {
        format!("F {lo:.0}…{hi:.0}")
    };
    painter.text(
        egui::pos2(origin.x, origin.y + h + 2.0),
        egui::Align2::LEFT_TOP,
        label,
        egui::FontId::proportional(11.0),
        egui::Color32::from_rgb(220, 220, 220),
    );
}

/// M41 — how one visible toolpath is drawn this frame.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ToolpathDrawSpec {
    pub selected: bool,
    /// Playback progress 0..1 of the active path (travelled part is hidden).
    pub progress: Option<f64>,
    pub feed_colors: bool,
}

/// Visible toolpaths and their look (same filter as the overlay always used:
/// only the active path when one is active, scene visibility, selection).
pub fn toolpath_draw_specs<'t>(
    scene: &Scene,
    toolpaths: &[&'t Toolpath],
    opts: &CamOverlayOpts<'_>,
) -> Vec<(&'t Toolpath, ToolpathDrawSpec)> {
    let mut out = Vec::new();
    if !opts.show_toolpaths {
        return out;
    }
    for tp in toolpaths {
        // Korrektur 2: when an operation is active, show only its toolpath so
        // Feed/Rapid diagnostics match the selected Bahn (not every Stock-Räumen).
        if let Some(active) = opts.active_toolpath_id {
            if tp.id != active {
                continue;
            }
        }
        let node = scene
            .objects
            .iter()
            .find(|o| o.kind == ObjectKind::Toolpath && o.toolpath_id == Some(tp.id));
        let visible = match node {
            Some(o) => scene.is_effectively_visible(o.id),
            None => true,
        };
        if !visible {
            continue;
        }
        let progress = if opts.show_machining_progress && opts.active_toolpath_id == Some(tp.id) {
            Some(opts.path_progress.clamp(0.0, 1.0))
        } else {
            None
        };
        out.push((
            *tp,
            ToolpathDrawSpec {
                selected: node.map(|o| o.selected).unwrap_or(false),
                progress,
                feed_colors: opts.show_feed_colors,
            },
        ));
    }
    out
}

/// M41 — cache key of a toolpath's GPU segments: content plus look. The cut
/// position is not part of it (it moves every frame and is a uniform).
pub fn toolpath_gpu_key(tp: &Toolpath, spec: &ToolpathDrawSpec) -> u64 {
    use std::hash::{Hash, Hasher};
    let mut h = std::collections::hash_map::DefaultHasher::new();
    tp.id.0.hash(&mut h);
    tp.points.len().hash(&mut h);
    for q in [tp.points.first(), tp.points.get(tp.points.len() / 2), tp.points.last()]
        .into_iter()
        .flatten()
    {
        q.position.x.to_bits().hash(&mut h);
        q.position.y.to_bits().hash(&mut h);
        q.position.z.to_bits().hash(&mut h);
    }
    crate::cam::path_walk::total_length(tp).to_bits().hash(&mut h);
    spec.selected.hash(&mut h);
    spec.feed_colors.hash(&mut h);
    spec.progress.is_some().hash(&mut h);
    h.finish()
}

/// M41 — GPU segments of a toolpath with the overlay's colours and widths.
/// During playback (`progress`) the segments carry the "ahead" colour; the
/// shader hides everything the tool has already travelled.
pub fn toolpath_path_instances(
    tp: &Toolpath,
    spec: &ToolpathDrawSpec,
) -> Vec<crate::renderer::mesh::PathInstance> {
    let feed = if spec.selected {
        egui::Color32::from_rgb(255, 180, 40)
    } else {
        egui::Color32::from_rgb(255, 140, 40)
    };
    let rapid = if spec.selected {
        egui::Color32::from_rgb(80, 220, 255)
    } else {
        egui::Color32::from_rgb(40, 180, 220)
    };
    let feed_range = if spec.feed_colors {
        tp.feed_rate_range()
            .or(Some((DEFAULT_FEED_RATE, DEFAULT_FEED_RATE)))
    } else {
        None
    };
    let lin = |c: egui::Color32| egui::Rgba::from(c).to_array();
    let mut out = Vec::with_capacity(tp.points.len());
    let mut walked = 0.0_f64;
    for w in tp.points.windows(2) {
        let a = w[0].position;
        let b = w[1].position;
        let seg = (b - a).length();
        let color = match (w[1].motion, feed_range) {
            (MotionType::Feed, Some((lo, hi))) => feed_segment_color(&w[1], lo, hi),
            (MotionType::Feed, None) => feed,
            (MotionType::Rapid, _) => rapid,
        };
        let width = match w[1].motion {
            MotionType::Feed => 2.0,
            MotionType::Rapid => 1.2,
        };
        if seg > 1e-9 {
            out.push(crate::renderer::mesh::PathInstance {
                a: [a.x as f32, a.y as f32, a.z as f32],
                b: [b.x as f32, b.y as f32, b.z as f32],
                color: lin(color),
                style: [width, walked as f32, seg as f32, 0.0],
            });
        }
        walked += seg;
    }
    out
}

fn draw_toolpath(
    painter: &egui::Painter,
    rect: egui::Rect,
    vp: DMat4,
    tp: &Toolpath,
    selected: bool,
    progress: Option<f64>,
    feed_colors: bool,
) {
    let feed = if selected {
        egui::Color32::from_rgb(255, 180, 40)
    } else {
        egui::Color32::from_rgb(255, 140, 40)
    };
    let rapid = if selected {
        egui::Color32::from_rgb(80, 220, 255)
    } else {
        egui::Color32::from_rgb(40, 180, 220)
    };
    let done_feed = egui::Color32::from_rgb(60, 190, 90);
    let done_rapid = egui::Color32::from_rgb(100, 160, 120);
    let feed_range = if feed_colors {
        tp.feed_rate_range()
            .or(Some((DEFAULT_FEED_RATE, DEFAULT_FEED_RATE)))
    } else {
        None
    };

    let total = tp.total_length().max(1e-12);
    let cut_at = progress.map(|p| p.clamp(0.0, 1.0) * total);
    let mut walked = 0.0;

    for w in tp.points.windows(2) {
        let a = w[0].position;
        let b = w[1].position;
        let seg = (b - a).length();
        let (remaining_color, done_color) = match (w[1].motion, feed_range) {
            (MotionType::Feed, Some((lo, hi))) => {
                let c = feed_segment_color(&w[1], lo, hi);
                // Done segments slightly brighter / thicker via width; remaining dimmed.
                (dim_color(c, 0.55), c)
            }
            (MotionType::Feed, None) => (feed, done_feed),
            (MotionType::Rapid, _) => (rapid, done_rapid),
        };
        let width = match w[1].motion {
            MotionType::Feed => 2.0,
            MotionType::Rapid => 1.2,
        };

        if let Some(cut) = cut_at {
            if walked + seg <= cut {
                line(painter, rect, vp, a, b, done_color, width + 0.4);
            } else if walked >= cut {
                line(painter, rect, vp, a, b, remaining_color, width);
            } else {
                let t = ((cut - walked) / seg).clamp(0.0, 1.0);
                let mid = a + (b - a) * t;
                line(painter, rect, vp, a, mid, done_color, width + 0.4);
                line(painter, rect, vp, mid, b, remaining_color, width);
            }
        } else {
            // Without progress: show full F colors (bright) for feed.
            let c = if feed_range.is_some() && w[1].motion == MotionType::Feed {
                done_color
            } else {
                remaining_color
            };
            line(painter, rect, vp, a, b, c, width);
        }
        walked += seg;
    }
}

fn draw_heightfield(painter: &egui::Painter, rect: egui::Rect, vp: DMat4, hf: &HeightField) {
    let color = egui::Color32::from_rgba_unmultiplied(180, 140, 70, 180);
    // Subsample dense grids for overlay performance.
    let stride = ((hf.nx.max(hf.ny) / 32).max(1)) as usize;
    for iy in (0..hf.ny).step_by(stride) {
        for ix in (0..hf.nx).step_by(stride) {
            let p = hf.point_at(ix, iy);
            if ix + stride < hf.nx {
                line(
                    painter,
                    rect,
                    vp,
                    p,
                    hf.point_at(ix + stride, iy),
                    color,
                    1.0,
                );
            }
            if iy + stride < hf.ny {
                line(
                    painter,
                    rect,
                    vp,
                    p,
                    hf.point_at(ix, iy + stride),
                    color,
                    1.0,
                );
            }
        }
    }
}

fn draw_occupancy(painter: &egui::Painter, rect: egui::Rect, vp: DMat4, grid: &OccupancyGrid) {
    let color = egui::Color32::from_rgba_unmultiplied(120, 200, 160, 140);
    for (a, b) in grid.surface_wire_segments(800) {
        line(painter, rect, vp, a, b, color, 1.0);
    }
}

fn deviation_color(class: StockDeviationClass) -> egui::Color32 {
    match class {
        StockDeviationClass::RemainingMaterial => {
            egui::Color32::from_rgba_unmultiplied(230, 160, 40, 200)
        }
        StockDeviationClass::Gouge => egui::Color32::from_rgba_unmultiplied(220, 40, 50, 220),
        StockDeviationClass::CorrectMaterial => {
            egui::Color32::from_rgba_unmultiplied(60, 180, 90, 120)
        }
        StockDeviationClass::CorrectlyRemoved => {
            egui::Color32::from_rgba_unmultiplied(80, 80, 90, 40)
        }
        StockDeviationClass::InsufficientStock => {
            egui::Color32::from_rgba_unmultiplied(160, 80, 220, 200)
        }
        StockDeviationClass::BoundaryUncertain => {
            egui::Color32::from_rgba_unmultiplied(200, 200, 80, 180)
        }
        StockDeviationClass::OutsideOriginalStock => {
            egui::Color32::from_rgba_unmultiplied(90, 90, 100, 40)
        }
    }
}

/// Phase 13.0 — coloured cell-centre markers (not Restmesh geometry).
fn draw_deviation_overlay(
    painter: &egui::Painter,
    rect: egui::Rect,
    vp: DMat4,
    pts: &[(DVec3, StockDeviationClass)],
) {
    const MAX: usize = 4000;
    let step = (pts.len() / MAX).max(1);
    for (p, class) in pts.iter().step_by(step) {
        if let Some(sp) = project(vp, *p, rect) {
            painter.circle_filled(sp, 2.0, deviation_color(*class));
        }
    }
}

fn draw_rest_components(
    painter: &egui::Painter,
    rect: egui::Rect,
    vp: DMat4,
    comps: &[RestMaterialComponent],
) {
    let color = egui::Color32::from_rgba_unmultiplied(255, 140, 40, 220);
    for c in comps {
        draw_aabb_wire(painter, rect, vp, &c.bounds, color);
        if let Some(sp) = project(vp, c.centroid, rect) {
            painter.circle_filled(sp, 4.0, color);
        }
    }
}

fn draw_rest_contour(
    painter: &egui::Painter,
    rect: egui::Rect,
    vp: DMat4,
    poly: &[DVec3],
    color: egui::Color32,
    width: f32,
) {
    if poly.len() < 2 {
        return;
    }
    for w in poly.windows(2) {
        line(painter, rect, vp, w[0], w[1], color, width);
    }
}

fn draw_aabb_wire(
    painter: &egui::Painter,
    rect: egui::Rect,
    vp: DMat4,
    bb: &Aabb,
    color: egui::Color32,
) {
    let corners = [
        dvec3(bb.min.x, bb.min.y, bb.min.z),
        dvec3(bb.max.x, bb.min.y, bb.min.z),
        dvec3(bb.max.x, bb.max.y, bb.min.z),
        dvec3(bb.min.x, bb.max.y, bb.min.z),
        dvec3(bb.min.x, bb.min.y, bb.max.z),
        dvec3(bb.max.x, bb.min.y, bb.max.z),
        dvec3(bb.max.x, bb.max.y, bb.max.z),
        dvec3(bb.min.x, bb.max.y, bb.max.z),
    ];
    let edges = [
        (0, 1),
        (1, 2),
        (2, 3),
        (3, 0),
        (4, 5),
        (5, 6),
        (6, 7),
        (7, 4),
        (0, 4),
        (1, 5),
        (2, 6),
        (3, 7),
    ];
    for (a, b) in edges {
        line(painter, rect, vp, corners[a], corners[b], color, 1.5);
    }
}

fn draw_octree(painter: &egui::Painter, rect: egui::Rect, vp: DMat4, tree: &AdaptiveOctree) {
    let color = egui::Color32::from_rgba_unmultiplied(90, 160, 230, 150);
    for (a, b) in tree.occupied_wire_segments(600) {
        line(painter, rect, vp, a, b, color, 1.0);
    }
}

fn draw_collision_zone(painter: &egui::Painter, rect: egui::Rect, vp: DMat4, bb: &Aabb) {
    let color = egui::Color32::from_rgba_unmultiplied(230, 50, 40, 220);
    let corners = [
        dvec3(bb.min.x, bb.min.y, bb.min.z),
        dvec3(bb.max.x, bb.min.y, bb.min.z),
        dvec3(bb.max.x, bb.max.y, bb.min.z),
        dvec3(bb.min.x, bb.max.y, bb.min.z),
        dvec3(bb.min.x, bb.min.y, bb.max.z),
        dvec3(bb.max.x, bb.min.y, bb.max.z),
        dvec3(bb.max.x, bb.max.y, bb.max.z),
        dvec3(bb.min.x, bb.max.y, bb.max.z),
    ];
    let edges = [
        (0, 1),
        (1, 2),
        (2, 3),
        (3, 0),
        (4, 5),
        (5, 6),
        (6, 7),
        (7, 4),
        (0, 4),
        (1, 5),
        (2, 6),
        (3, 7),
    ];
    for (i, j) in edges {
        line(painter, rect, vp, corners[i], corners[j], color, 2.5);
    }
}

fn draw_collision_tip(painter: &egui::Painter, rect: egui::Rect, vp: DMat4, tip: DVec3) {
    draw_cross_3d(
        painter,
        rect,
        vp,
        tip,
        egui::Color32::from_rgb(255, 80, 60),
        3.0,
        2.0,
    );
}

fn scan_marker_color(kind: CollisionKind) -> egui::Color32 {
    match kind {
        CollisionKind::HolderInMachineTable | CollisionKind::HolderInFixture => {
            egui::Color32::from_rgb(255, 170, 40)
        }
        CollisionKind::TipInMachineTable | CollisionKind::TipInFixture => {
            egui::Color32::from_rgb(255, 60, 50)
        }
        CollisionKind::RapidInsideStock
        | CollisionKind::RapidGougeSurface
        | CollisionKind::RapidBelowClearance => egui::Color32::from_rgb(240, 200, 40),
        CollisionKind::TipOutsideWorkEnvelope => egui::Color32::from_rgb(160, 120, 255),
        _ => egui::Color32::from_rgb(220, 90, 200),
    }
}

fn draw_path_scan_markers(
    painter: &egui::Painter,
    rect: egui::Rect,
    vp: DMat4,
    hits: &[PathCollisionEvent],
    focus: usize,
) {
    for (i, hit) in hits.iter().enumerate() {
        let focused = i == focus;
        let color = scan_marker_color(hit.kind);
        let size = if focused { 5.0 } else { 3.0 };
        let width = if focused { 2.8 } else { 1.8 };
        draw_cross_3d(painter, rect, vp, hit.position, color, size, width);
        if let Some(screen) = project(vp, hit.position, rect) {
            painter.text(
                screen + egui::vec2(6.0, -8.0),
                egui::Align2::LEFT_BOTTOM,
                format!("{}", i + 1),
                egui::FontId::proportional(if focused { 14.0 } else { 11.0 }),
                color,
            );
        }
    }
}

fn severity_visible(
    sev: CollisionSeverity,
    show_collisions: bool,
    show_clearance: bool,
    show_uncertain: bool,
) -> bool {
    match sev {
        CollisionSeverity::ConfirmedCollision => show_collisions,
        CollisionSeverity::NearMissClearance => show_clearance,
        CollisionSeverity::Uncertain => show_uncertain,
    }
}

fn diagnostic_marker_color(sev: CollisionSeverity) -> egui::Color32 {
    match sev {
        // Strong red — confirmed collision only.
        CollisionSeverity::ConfirmedCollision => egui::Color32::from_rgb(230, 40, 35),
        // Yellow/orange — clearance warning, never as confirmed collision.
        CollisionSeverity::NearMissClearance => egui::Color32::from_rgb(240, 170, 40),
        // Yellow warn — uncertain, neither collision nor void.
        CollisionSeverity::Uncertain => egui::Color32::from_rgb(240, 210, 50),
    }
}

/// Draw diagnostic markers at authoritative world positions (no midpoint invent).
fn draw_collision_diagnostic(
    painter: &egui::Painter,
    rect: egui::Rect,
    vp: DMat4,
    diag: &CamCollisionDiagnostic,
    focus: usize,
    show_collisions: bool,
    show_clearance: bool,
    show_uncertain: bool,
) {
    for (i, item) in diag.items.iter().enumerate() {
        if !severity_visible(
            item.severity,
            show_collisions,
            show_clearance,
            show_uncertain,
        ) {
            continue;
        }
        let Some(pos) = item.position.map(|p| p.world_mm) else {
            continue;
        };
        let focused = i == focus;
        let color = diagnostic_marker_color(item.severity);
        let size = if focused { 5.5 } else { 3.2 };
        let width = if focused { 3.0 } else { 1.9 };
        draw_cross_3d(painter, rect, vp, pos, color, size, width);
        // Uncertain: extra warn diamond outline (visual only — no reclassify).
        if matches!(item.severity, CollisionSeverity::Uncertain) {
            draw_warn_diamond(painter, rect, vp, pos, color);
        }
        if let Some(screen) = project(vp, pos, rect) {
            let tag = match item.severity {
                CollisionSeverity::ConfirmedCollision => t!("overlays.tag_collision"),
                CollisionSeverity::NearMissClearance => t!("overlays.tag_clearance"),
                CollisionSeverity::Uncertain => t!("overlays.tag_uncertain"),
            };
            painter.text(
                screen + egui::vec2(6.0, -8.0),
                egui::Align2::LEFT_BOTTOM,
                format!("{}{}", i + 1, tag),
                egui::FontId::proportional(if focused { 14.0 } else { 11.0 }),
                color,
            );
        }
    }
}

fn draw_warn_diamond(
    painter: &egui::Painter,
    rect: egui::Rect,
    vp: DMat4,
    center: DVec3,
    color: egui::Color32,
) {
    let s = 2.2;
    let pts = [
        center + dvec3(0.0, 0.0, s),
        center + dvec3(s, 0.0, 0.0),
        center + dvec3(0.0, 0.0, -s),
        center + dvec3(-s, 0.0, 0.0),
    ];
    for (a, b) in [(0, 1), (1, 2), (2, 3), (3, 0)] {
        line(painter, rect, vp, pts[a], pts[b], color, 1.4);
    }
}

fn draw_collision_segments(
    painter: &egui::Painter,
    rect: egui::Rect,
    vp: DMat4,
    tp: &Toolpath,
    diag: &CamCollisionDiagnostic,
    show_collisions: bool,
    show_clearance: bool,
    show_uncertain: bool,
) {
    for item in &diag.items {
        if !severity_visible(
            item.severity,
            show_collisions,
            show_clearance,
            show_uncertain,
        ) {
            continue;
        }
        let Some(si) = item.segment.segment_index else {
            continue;
        };
        // segment_index is the pose segment (point index into path); edge is si..si+1.
        if si + 1 >= tp.points.len() {
            continue;
        }
        let a = tp.points[si].position;
        let b = tp.points[si + 1].position;
        let color = diagnostic_marker_color(item.severity);
        line(painter, rect, vp, a, b, color, 4.0);
    }
}

fn draw_clearance_plane(painter: &egui::Painter, rect: egui::Rect, vp: DMat4, xy: Aabb, z: f64) {
    let color = egui::Color32::from_rgba_unmultiplied(80, 180, 255, 160);
    let c = [
        dvec3(xy.min.x, xy.min.y, z),
        dvec3(xy.max.x, xy.min.y, z),
        dvec3(xy.max.x, xy.max.y, z),
        dvec3(xy.min.x, xy.max.y, z),
    ];
    for (i, j) in [(0, 1), (1, 2), (2, 3), (3, 0), (0, 2), (1, 3)] {
        line(painter, rect, vp, c[i], c[j], color, 1.5);
    }
}

fn draw_feature_aabb(painter: &egui::Painter, rect: egui::Rect, vp: DMat4, bb: &Aabb) {
    draw_feature_aabb_colored(
        painter,
        rect,
        vp,
        bb,
        egui::Color32::from_rgb(60, 200, 120),
        2.0,
    );
}

fn draw_feature_aabb_dim(painter: &egui::Painter, rect: egui::Rect, vp: DMat4, bb: &Aabb) {
    draw_feature_aabb_colored(
        painter,
        rect,
        vp,
        bb,
        egui::Color32::from_rgba_unmultiplied(60, 200, 120, 90),
        1.0,
    );
}

fn draw_feature_aabb_colored(
    painter: &egui::Painter,
    rect: egui::Rect,
    vp: DMat4,
    bb: &Aabb,
    color: egui::Color32,
    width: f32,
) {
    let corners = [
        dvec3(bb.min.x, bb.min.y, bb.min.z),
        dvec3(bb.max.x, bb.min.y, bb.min.z),
        dvec3(bb.max.x, bb.max.y, bb.min.z),
        dvec3(bb.min.x, bb.max.y, bb.min.z),
        dvec3(bb.min.x, bb.min.y, bb.max.z),
        dvec3(bb.max.x, bb.min.y, bb.max.z),
        dvec3(bb.max.x, bb.max.y, bb.max.z),
        dvec3(bb.min.x, bb.max.y, bb.max.z),
    ];
    let edges = [
        (0, 1),
        (1, 2),
        (2, 3),
        (3, 0),
        (4, 5),
        (5, 6),
        (6, 7),
        (7, 4),
        (0, 4),
        (1, 5),
        (2, 6),
        (3, 7),
    ];
    for (a, b) in edges {
        line(painter, rect, vp, corners[a], corners[b], color, width);
    }
}

fn draw_feature_label(
    painter: &egui::Painter,
    rect: egui::Rect,
    vp: DMat4,
    origin: DVec3,
    label: &str,
) {
    let Some(sp) = project(vp, origin, rect) else {
        return;
    };
    painter.text(
        sp + egui::vec2(8.0, -10.0),
        egui::Align2::LEFT_BOTTOM,
        label,
        egui::FontId::proportional(12.0),
        egui::Color32::from_rgb(220, 240, 220),
    );
}

fn draw_feature_arrow(
    painter: &egui::Painter,
    rect: egui::Rect,
    vp: DMat4,
    origin: DVec3,
    dir: DVec3,
    color: egui::Color32,
) {
    let d = dir.normalize_or_zero();
    if d.length_squared() < 1e-12 {
        return;
    }
    let tip = origin + d * 12.0;
    line(painter, rect, vp, origin, tip, color, 2.5);
    if let Some(b) = project(vp, tip, rect) {
        painter.circle_filled(b, 3.5, color);
    }
}

fn draw_wcs_axes(painter: &egui::Painter, rect: egui::Rect, vp: DMat4, origin: DVec3) {
    let len = 30.0;
    let axes = [
        (
            dvec3(len, 0.0, 0.0),
            egui::Color32::from_rgb(255, 70, 70),
            "X",
        ),
        (
            dvec3(0.0, len, 0.0),
            egui::Color32::from_rgb(70, 220, 90),
            "Y",
        ),
        (
            dvec3(0.0, 0.0, len),
            egui::Color32::from_rgb(70, 140, 255),
            "Z",
        ),
    ];
    for (dir, color, label) in axes {
        let tip = origin + dir;
        line(painter, rect, vp, origin, tip, color, 2.5);
        if let Some(screen) = project(vp, tip, rect) {
            painter.text(
                screen + egui::vec2(4.0, -2.0),
                egui::Align2::LEFT_BOTTOM,
                label,
                egui::FontId::proportional(13.0),
                color,
            );
        }
    }
    if let Some(screen) = project(vp, origin, rect) {
        painter.text(
            screen + egui::vec2(6.0, 10.0),
            egui::Align2::LEFT_TOP,
            "WCS",
            egui::FontId::proportional(12.0),
            egui::Color32::from_rgb(230, 230, 240),
        );
    }
}

const ENVELOPE_COLOR: egui::Color32 = egui::Color32::from_rgba_premultiplied(106, 78, 180, 180);
const ENVELOPE_WIDTH: f32 = 1.6;
/// The envelope's slot among the GPU line draws (toolpath ids count up).
pub const ENVELOPE_GPU_ID: crate::scene::object_id::ToolpathId = crate::scene::object_id::ToolpathId(u64::MAX);
/// The same for the stock outline.
pub const STOCK_GPU_ID: crate::scene::object_id::ToolpathId = crate::scene::object_id::ToolpathId(u64::MAX - 1);
/// The engravings from a drawing, unmarked and marked.
pub const TEMPLATE_GPU_IDS: [crate::scene::object_id::ToolpathId; 2] =
    [crate::scene::object_id::ToolpathId(u64::MAX - 2), crate::scene::object_id::ToolpathId(u64::MAX - 3)];

/// The twelve edges of the work envelope as corner pairs.
fn envelope_edges(bb: &Aabb) -> [(DVec3, DVec3); 12] {
    let c = [
        dvec3(bb.min.x, bb.min.y, bb.min.z),
        dvec3(bb.max.x, bb.min.y, bb.min.z),
        dvec3(bb.max.x, bb.max.y, bb.min.z),
        dvec3(bb.min.x, bb.max.y, bb.min.z),
        dvec3(bb.min.x, bb.min.y, bb.max.z),
        dvec3(bb.max.x, bb.min.y, bb.max.z),
        dvec3(bb.max.x, bb.max.y, bb.max.z),
        dvec3(bb.min.x, bb.max.y, bb.max.z),
    ];
    [(0, 1), (1, 2), (2, 3), (3, 0), (4, 5), (5, 6), (6, 7), (7, 4), (0, 4), (1, 5), (2, 6), (3, 7)].map(|(i, j)| (c[i], c[j]))
}

fn draw_work_envelope(painter: &egui::Painter, rect: egui::Rect, vp: DMat4, bb: &Aabb) {
    for (a, b) in envelope_edges(bb) {
        line(painter, rect, vp, a, b, ENVELOPE_COLOR, ENVELOPE_WIDTH);
    }
}

/// Corner pairs as segments for the depth-tested GPU line pass, moved by
/// `to_scene`, and the key they are cached under.
fn lines_gpu(segs: &[(DVec3, DVec3)], color: egui::Color32, width: f32, to_scene: DMat4) -> (u64, Vec<crate::renderer::mesh::PathInstance>) {
    use std::hash::{Hash, Hasher};
    let mut h = std::collections::hash_map::DefaultHasher::new();
    for (a, b) in segs {
        a.to_array().map(f64::to_bits).hash(&mut h);
        b.to_array().map(f64::to_bits).hash(&mut h);
    }
    to_scene.to_cols_array().map(f64::to_bits).hash(&mut h);
    color.to_array().hash(&mut h);
    width.to_bits().hash(&mut h);
    let rgba = egui::Rgba::from(color).to_array();
    let inst = segs
        .iter()
        .map(|&(a, b)| {
            let (a, b) = (to_scene.transform_point3(a), to_scene.transform_point3(b));
            crate::renderer::mesh::PathInstance {
                a: a.as_vec3().to_array(),
                b: b.as_vec3().to_array(),
                color: rgba,
                style: [width, 0.0, (b - a).length() as f32, 0.0],
            }
        })
        .collect();
    (h.finish(), inst)
}

/// The work envelope for the GPU line pass, machine-fixed (`to_scene`: the
/// inverse of the camera's machine pose).
pub fn work_envelope_gpu(bb: &Aabb, to_scene: DMat4) -> (u64, Vec<crate::renderer::mesh::PathInstance>) {
    lines_gpu(&envelope_edges(bb), ENVELOPE_COLOR, ENVELOPE_WIDTH, to_scene)
}

/// The stock outline for the GPU line pass: the box edges, or for a bar its
/// two rings and every eighth side line. Depth-tested, so the part and the
/// table hide what lies behind them.
pub fn stock_outline_gpu(opts: &CamOverlayOpts<'_>) -> Option<(u64, Vec<crate::renderer::mesh::PathInstance>)> {
    if !opts.show_stock {
        return None;
    }
    let segs = if opts.stock_blocks.is_empty() {
        outline_segments(opts.stock_cylinder, opts.stock_aabb)?
    } else {
        opts.stock_blocks.iter().filter_map(|b| outline_segments(round_of(&b.stock), Some(b.stock.aabb))).flatten().collect()
    };
    Some(lines_gpu(&segs, STOCK_FRONT, 2.0, DMat4::IDENTITY))
}

/// The outlines of the shown engravings from a drawing, on the face they are
/// cut into: `[unmarked, marked]`. `shown` says whether a body is; the one
/// of `drag` is drawn where it is dragged to, whole; the others end at the
/// part's edge (`on_part`).
pub fn template_lines(engine: &crate::cam::CamEngine, on_part: &crate::cam::session::LaidOnLines, drag: Option<&crate::app::template_move::TemplateDrag>, shown: impl Fn(crate::scene::object_id::BodyId) -> bool) -> [Vec<(DVec3, DVec3)>; 2] {
    let marked = engine.marked_features();
    let mut out = [Vec::new(), Vec::new()];
    for f in engine.features.iter().filter(|f| f.enabled && crate::cam::engrave_template::is_template(f) && shown(f.body_id)) {
        // The rings lie on the floor; seen is what is on the face.
        let up = if f.wrap.is_some() { DVec3::ZERO } else { f.orientation.normalize_or_zero() * f.dimensions.depth };
        let drag = drag.filter(|d| d.id == f.id).map(|d| (d.sheet, 0.5 * (d.frame.0 + d.frame.1), d.change()));
        let at = |p: DVec3| drag.map_or(p + up, |(sheet, middle, c)| sheet.moved(p, middle, &c));
        let rings = on_part.cut_off(f.id).filter(|_| drag.is_none()).unwrap_or(&f.inner_boundary_polylines);
        let segs = rings.iter().flat_map(|r| r.windows(2).map(|w| (at(w[0]), at(w[1]))));
        out[usize::from(marked.contains(&f.id))].extend(segs);
    }
    out
}

/// They for the GPU line pass: the marked ones orange as marked faces are.
pub fn template_lines_gpu(lines: &[Vec<(DVec3, DVec3)>; 2]) -> [(u64, Vec<crate::renderer::mesh::PathInstance>); 2] {
    [
        lines_gpu(&lines[0], egui::Color32::from_rgb(20, 70, 170), 2.0, DMat4::IDENTITY),
        lines_gpu(&lines[1], egui::Color32::from_rgb(255, 140, 20), 2.5, DMat4::IDENTITY),
    ]
}

/// Base point, radius, length, axis and bore (radius) of a round stock.
pub type RoundOutline = (DVec3, f64, f64, DVec3, f64);

pub fn round_of(s: &crate::cam::stock::StockBox) -> Option<RoundOutline> {
    match s.shape {
        crate::cam::stock::StockShape::Cylinder { center, radius, half_len, axis, bore } => Some((center - axis * half_len, radius, 2.0 * half_len, axis, bore)),
        _ => None,
    }
}

fn outline_segments(round: Option<RoundOutline>, bb: Option<Aabb>) -> Option<Vec<(DVec3, DVec3)>> {
    Some(if let Some((base, r, h, axis, bore)) = round {
        let n = 64;
        let (e1, e2) = crate::cam::stock::cylinder_basis(axis);
        let ring = |r: f64, k: usize, z: f64| {
            let a = 2.0 * std::f64::consts::PI * k as f64 / n as f64;
            base + e1 * (r * a.cos()) + e2 * (r * a.sin()) + axis * z
        };
        let at = |k: usize, z: f64| ring(r, k, z);
        // A tube: its bore as a ring at each end.
        let inner = (0..n).filter(|_| bore > 0.0).flat_map(|k| [0.0, h].map(|z| (ring(bore, k, z), ring(bore, k + 1, z))));
        (0..n)
            .flat_map(|k| {
                let side = (k % 8 == 0).then(|| (at(k, 0.0), at(k, h)));
                [Some((at(k, 0.0), at(k + 1, 0.0))), Some((at(k, h), at(k + 1, h))), side].into_iter().flatten()
            })
            .chain(inner)
            .collect()
    } else {
        envelope_edges(&bb?).to_vec()
    })
}

fn draw_cross_3d(
    painter: &egui::Painter,
    rect: egui::Rect,
    vp: DMat4,
    tip: DVec3,
    color: egui::Color32,
    s: f64,
    width: f32,
) {
    line(
        painter,
        rect,
        vp,
        tip + dvec3(-s, 0.0, 0.0),
        tip + dvec3(s, 0.0, 0.0),
        color,
        width,
    );
    line(
        painter,
        rect,
        vp,
        tip + dvec3(0.0, -s, 0.0),
        tip + dvec3(0.0, s, 0.0),
        color,
        width,
    );
    line(
        painter,
        rect,
        vp,
        tip + dvec3(0.0, 0.0, -s),
        tip + dvec3(0.0, 0.0, s),
        color,
        width,
    );
}

/// Screen radius within which a click hits a WCS node [pt].
pub const WCS_NODE_PICK_PX: f32 = 10.0;

/// Node of `nodes` under screen point `pos` (nearest within the pick radius).
pub fn wcs_node_at(vp: DMat4, rect: egui::Rect, nodes: &[DVec3], pos: egui::Pos2) -> Option<DVec3> {
    nodes
        .iter()
        .filter_map(|p| project(vp, *p, rect).map(|s| (*p, s.distance(pos))))
        .filter(|(_, d)| *d <= WCS_NODE_PICK_PX)
        .min_by(|a, b| a.1.total_cmp(&b.1))
        .map(|(p, _)| p)
}

fn draw_wcs_nodes(ui: &egui::Ui, painter: &egui::Painter, rect: egui::Rect, vp: DMat4, nodes: &[DVec3], per_block: bool) {
    let t = crate::ui::theme::tokens();
    let hover = ui
        .input(|i| i.pointer.hover_pos())
        .and_then(|pos| wcs_node_at(vp, rect, nodes, pos));
    for p in nodes {
        let Some(s) = project(vp, *p, rect) else {
            continue;
        };
        let hot = hover == Some(*p);
        let r = if hot { 7.0 } else { 4.5 };
        painter.circle(
            s,
            r,
            if hot { t.accent } else { egui::Color32::from_rgb(210, 225, 240) },
            egui::Stroke::new(1.5_f32, egui::Color32::from_rgb(35, 110, 173)),
        );
    }
    if let Some(p) = hover {
        if let Some(s) = project(vp, p, rect) {
            let mut text = t!("overlays.wcs_here", x = format!("{:.1}", p.x), y = format!("{:.1}", p.y), z = format!("{:.1}", p.z));
            if per_block {
                text.push_str(&format!("\n{}", t!("overlays.wcs_here_block")));
            }
            painter.text(
                s + egui::vec2(10.0, -10.0),
                egui::Align2::LEFT_BOTTOM,
                text,
                egui::FontId::proportional(12.0),
                t.text,
            );
        }
    }
}

/// Stock outline colours: edges in front of the part and hidden ones (on the
/// far side of the stock, behind the part it encloses).
const STOCK_FRONT: egui::Color32 = egui::Color32::from_rgba_premultiplied(168, 144, 48, 200);
const STOCK_HIDDEN: egui::Color32 = egui::Color32::from_rgba_premultiplied(44, 38, 13, 55);

/// A planar polygon of the stock (corners counter-clockwise seen from
/// outside) faces the camera. The stock is convex and encloses the part, so
/// an edge between two faces turned away lies behind the part.
fn faces_camera(vp: DMat4, pts: &[DVec3]) -> bool {
    let rect = egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(1000.0, 1000.0));
    let q: Vec<egui::Pos2> = pts.iter().filter_map(|p| project(vp, *p, rect)).collect();
    if q.len() < 3 {
        return true;
    }
    // Screen y points down: counter-clockwise in the world shows clockwise.
    let area: f32 = (0..q.len()).map(|i| {
        let (a, b) = (q[i], q[(i + 1) % q.len()]);
        a.x * b.y - b.x * a.y
    }).sum();
    area < 0.0
}

/// A stock edge: solid when one of its faces turns to the camera, else faint
/// and dashed (it runs behind the part).
fn stock_edge(painter: &egui::Painter, rect: egui::Rect, vp: DMat4, a: DVec3, b: DVec3, seen: bool) {
    let (Some(pa), Some(pb)) = (project(vp, a, rect), project(vp, b, rect)) else { return };
    if seen {
        painter.line_segment([pa, pb], egui::Stroke::new(2.0_f32, STOCK_FRONT));
    } else {
        painter.add(egui::Shape::dashed_line(&[pa, pb], egui::Stroke::new(1.0_f32, STOCK_HIDDEN), 5.0, 4.0));
    }
}

fn draw_stock_cylinder(painter: &egui::Painter, rect: egui::Rect, vp: DMat4, (base, r, h, axis, bore): RoundOutline) {
    let n = 64;
    let (e1, e2) = crate::cam::stock::cylinder_basis(axis);
    let at = |k: usize, z: f64| {
        let a = 2.0 * std::f64::consts::PI * k as f64 / n as f64;
        base + e1 * (r * a.cos()) + e2 * (r * a.sin()) + axis * z
    };
    // Side strip k..k+1 (counter-clockwise about the axis seen from outside).
    let side: Vec<bool> = (0..n).map(|k| faces_camera(vp, &[at(k, 0.0), at(k + 1, 0.0), at(k + 1, h), at(k, h)])).collect();
    let top_ring: Vec<DVec3> = (0..n).map(|k| at(k, h)).collect();
    let bottom_ring: Vec<DVec3> = (0..n).rev().map(|k| at(k, 0.0)).collect();
    let (top, bottom) = (faces_camera(vp, &top_ring), faces_camera(vp, &bottom_ring));
    for k in 0..n {
        stock_edge(painter, rect, vp, at(k, 0.0), at(k + 1, 0.0), side[k] || bottom);
        stock_edge(painter, rect, vp, at(k, h), at(k + 1, h), side[k] || top);
        if k % 8 == 0 {
            stock_edge(painter, rect, vp, at(k, 0.0), at(k, h), side[k] && side[(k + n - 1) % n]);
        }
        if bore > 0.0 {
            let q = bore / r;
            for (z, seen) in [(0.0, bottom), (h, top)] {
                let c = base + axis * z;
                stock_edge(painter, rect, vp, c.lerp(at(k, z), q), c.lerp(at(k + 1, z), q), seen);
            }
        }
    }
}

/// Box faces over the corners of [`draw_stock_aabb`], counter-clockwise seen
/// from outside: −Z, +Z, −Y, +X, +Y, −X.
const FACES: [[usize; 4]; 6] = [[0, 3, 2, 1], [4, 5, 6, 7], [0, 1, 5, 4], [1, 2, 6, 5], [2, 3, 7, 6], [3, 0, 4, 7]];

fn draw_stock_aabb(painter: &egui::Painter, rect: egui::Rect, vp: DMat4, bb: &Aabb) {
    let corners = [
        dvec3(bb.min.x, bb.min.y, bb.min.z),
        dvec3(bb.max.x, bb.min.y, bb.min.z),
        dvec3(bb.max.x, bb.max.y, bb.min.z),
        dvec3(bb.min.x, bb.max.y, bb.min.z),
        dvec3(bb.min.x, bb.min.y, bb.max.z),
        dvec3(bb.max.x, bb.min.y, bb.max.z),
        dvec3(bb.max.x, bb.max.y, bb.max.z),
        dvec3(bb.min.x, bb.max.y, bb.max.z),
    ];
    let front: Vec<bool> = FACES.iter().map(|f| faces_camera(vp, &f.map(|i| corners[i]))).collect();
    let edges = [(0, 1), (1, 2), (2, 3), (3, 0), (4, 5), (5, 6), (6, 7), (7, 4), (0, 4), (1, 5), (2, 6), (3, 7)];
    for (i, j) in edges {
        // The edge is seen when one of the two faces that share it is.
        let seen = FACES
            .iter()
            .zip(&front)
            .filter(|(f, _)| f.contains(&i) && f.contains(&j))
            .any(|(_, &fr)| fr);
        stock_edge(painter, rect, vp, corners[i], corners[j], seen);
    }
}

fn draw_aabb(
    painter: &egui::Painter,
    rect: egui::Rect,
    vp: DMat4,
    bb: &Aabb,
    world: DMat4,
    selected: bool,
) {
    let corners = [
        dvec3(bb.min.x, bb.min.y, bb.min.z),
        dvec3(bb.max.x, bb.min.y, bb.min.z),
        dvec3(bb.max.x, bb.max.y, bb.min.z),
        dvec3(bb.min.x, bb.max.y, bb.min.z),
        dvec3(bb.min.x, bb.min.y, bb.max.z),
        dvec3(bb.max.x, bb.min.y, bb.max.z),
        dvec3(bb.max.x, bb.max.y, bb.max.z),
        dvec3(bb.min.x, bb.max.y, bb.max.z),
    ];
    let w: Vec<DVec3> = corners.iter().map(|p| world.transform_point3(*p)).collect();
    let color = if selected {
        egui::Color32::from_rgb(255, 200, 40)
    } else {
        egui::Color32::from_rgba_unmultiplied(180, 180, 200, 160)
    };
    let edges = [
        (0, 1),
        (1, 2),
        (2, 3),
        (3, 0),
        (4, 5),
        (5, 6),
        (6, 7),
        (7, 4),
        (0, 4),
        (1, 5),
        (2, 6),
        (3, 7),
    ];
    for (a, b) in edges {
        line(painter, rect, vp, w[a], w[b], color, 1.2);
    }
}

fn draw_safety_overlay(
    painter: &egui::Painter,
    rect: egui::Rect,
    vp: DMat4,
    safety: &CamSafetyOverlay,
    show_keepouts: bool,
    show_material_islands: bool,
    show_uncertain: bool,
    show_collisions: bool,
    show_uncertain_collisions: bool,
) {
    for item in &safety.items {
        let visible = match item.kind {
            SafetyVisibilityKind::Keepout => show_keepouts,
            SafetyVisibilityKind::MaterialIsland => show_material_islands,
            SafetyVisibilityKind::Uncertain => show_uncertain,
            SafetyVisibilityKind::Collision => show_collisions,
            SafetyVisibilityKind::CollisionUncertain => show_uncertain_collisions,
            // Repair overlays follow collision / uncertain toggles (read-only).
            SafetyVisibilityKind::RepairOriginal => show_collisions,
            SafetyVisibilityKind::RepairProposed => show_uncertain_collisions,
            SafetyVisibilityKind::RepairValidated => show_collisions,
            SafetyVisibilityKind::ReplanRegion => show_collisions,
            SafetyVisibilityKind::ReplanValidated => show_collisions,
            SafetyVisibilityKind::ReplanResidual => show_uncertain_collisions,
            SafetyVisibilityKind::PocketRegion => show_collisions,
            SafetyVisibilityKind::PocketResidual => show_uncertain_collisions,
        };
        if !visible {
            continue;
        }
        draw_safety_item(painter, rect, vp, item);
    }
}

fn draw_safety_item(
    painter: &egui::Painter,
    rect: egui::Rect,
    vp: DMat4,
    item: &SafetyOverlayItem,
) {
    // Distinct from Feed (255,140,40) / Rapid (40,180,220).
    let (stroke, width, fill) = match item.kind {
        SafetyVisibilityKind::Keepout => (
            egui::Color32::from_rgb(220, 40, 40),
            2.2_f32,
            Some(egui::Color32::from_rgba_unmultiplied(220, 40, 40, 45)),
        ),
        SafetyVisibilityKind::MaterialIsland => {
            (egui::Color32::from_rgb(200, 80, 20), 2.4_f32, None)
        }
        SafetyVisibilityKind::Uncertain => (egui::Color32::from_rgb(240, 200, 40), 2.0_f32, None),
        SafetyVisibilityKind::Collision => (
            egui::Color32::from_rgb(255, 30, 30),
            2.8_f32,
            Some(egui::Color32::from_rgba_unmultiplied(255, 30, 30, 55)),
        ),
        SafetyVisibilityKind::CollisionUncertain => {
            (egui::Color32::from_rgb(255, 160, 40), 2.4_f32, None)
        }
        SafetyVisibilityKind::RepairOriginal => {
            (egui::Color32::from_rgb(180, 40, 40), 2.6_f32, None)
        }
        SafetyVisibilityKind::RepairProposed => {
            (egui::Color32::from_rgb(160, 120, 40), 2.0_f32, None)
        }
        SafetyVisibilityKind::RepairValidated => {
            (egui::Color32::from_rgb(40, 180, 80), 2.6_f32, None)
        }
        SafetyVisibilityKind::ReplanRegion => {
            (egui::Color32::from_rgb(200, 60, 120), 2.5_f32, None)
        }
        SafetyVisibilityKind::ReplanValidated => {
            (egui::Color32::from_rgb(40, 160, 100), 2.6_f32, None)
        }
        SafetyVisibilityKind::ReplanResidual => {
            (egui::Color32::from_rgb(220, 140, 40), 2.3_f32, None)
        }
        SafetyVisibilityKind::PocketRegion => {
            (egui::Color32::from_rgb(60, 120, 200), 2.4_f32, None)
        }
        SafetyVisibilityKind::PocketResidual => {
            (egui::Color32::from_rgb(200, 100, 40), 2.3_f32, None)
        }
    };
    match &item.geometry {
        SafetyGeometry::Circle {
            center,
            radius,
            height,
            normal,
        } => {
            draw_world_circle(painter, rect, vp, *center, *radius, *normal, stroke, width);
            if *height > 1e-3 {
                let top = *center + normal.normalize_or_zero() * *height;
                draw_world_circle(
                    painter,
                    rect,
                    vp,
                    top,
                    *radius,
                    *normal,
                    stroke,
                    width * 0.85,
                );
                // Generators (4) so boss height reads without a solid cage.
                let n = normal.normalize_or_zero();
                let side = if n.x.abs() < 0.9 {
                    n.cross(dvec3(1.0, 0.0, 0.0)).normalize_or_zero()
                } else {
                    n.cross(dvec3(0.0, 1.0, 0.0)).normalize_or_zero()
                };
                let up = n.cross(side).normalize_or_zero();
                for i in 0..4 {
                    let a = (i as f64) * std::f64::consts::FRAC_PI_2;
                    let o = side * (a.cos() * *radius) + up * (a.sin() * *radius);
                    line(painter, rect, vp, *center + o, top + o, stroke, 1.2);
                }
            }
            if let Some(fill_c) = fill {
                fill_world_disk(painter, rect, vp, *center, *radius, *normal, fill_c);
            }
            if matches!(
                item.kind,
                SafetyVisibilityKind::Uncertain | SafetyVisibilityKind::CollisionUncertain
            ) {
                draw_uncertain_hatch(painter, rect, vp, *center, *radius, *normal, stroke);
            }
        }
        SafetyGeometry::Polygon { points } => {
            if points.len() < 2 {
                return;
            }
            for w in points.windows(2) {
                line(painter, rect, vp, w[0], w[1], stroke, width);
            }
            if matches!(
                item.kind,
                SafetyVisibilityKind::Uncertain | SafetyVisibilityKind::CollisionUncertain
            ) {
                // Diagonal chords as warn hatch (no invented area).
                let n = points.len().saturating_sub(1).max(1);
                for i in (0..n).step_by(3) {
                    let j = (i + n / 2) % n;
                    line(painter, rect, vp, points[i], points[j], stroke, 1.0);
                }
            }
            if let Some(fill_c) = fill {
                if let Some(c) = poly_centroid(points) {
                    // Soft fill via fan from centroid (screen triangles).
                    for w in points.windows(2) {
                        fill_screen_tri(painter, rect, vp, c, w[0], w[1], fill_c);
                    }
                }
            }
        }
    }
}

fn poly_centroid(pts: &[DVec3]) -> Option<DVec3> {
    let n = if pts.len() > 1 && (pts[0] - pts[pts.len() - 1]).length() < 1e-6 {
        pts.len() - 1
    } else {
        pts.len()
    };
    if n < 3 {
        return None;
    }
    Some(pts.iter().take(n).fold(DVec3::ZERO, |a, p| a + *p) / n as f64)
}

fn draw_world_circle(
    painter: &egui::Painter,
    rect: egui::Rect,
    vp: DMat4,
    center: DVec3,
    radius: f64,
    normal: DVec3,
    color: egui::Color32,
    width: f32,
) {
    let n = normal.normalize_or_zero();
    if n.length_squared() < 1e-12 || radius < 1e-9 {
        return;
    }
    let side = if n.x.abs() < 0.9 {
        n.cross(dvec3(1.0, 0.0, 0.0)).normalize_or_zero()
    } else {
        n.cross(dvec3(0.0, 1.0, 0.0)).normalize_or_zero()
    };
    let up = n.cross(side).normalize_or_zero();
    const SEG: usize = 48;
    let mut prev = center + side * radius;
    for i in 1..=SEG {
        let a = (i as f64) * std::f64::consts::TAU / SEG as f64;
        let p = center + side * (a.cos() * radius) + up * (a.sin() * radius);
        line(painter, rect, vp, prev, p, color, width);
        prev = p;
    }
}

fn fill_world_disk(
    painter: &egui::Painter,
    rect: egui::Rect,
    vp: DMat4,
    center: DVec3,
    radius: f64,
    normal: DVec3,
    color: egui::Color32,
) {
    let n = normal.normalize_or_zero();
    let side = if n.x.abs() < 0.9 {
        n.cross(dvec3(1.0, 0.0, 0.0)).normalize_or_zero()
    } else {
        n.cross(dvec3(0.0, 1.0, 0.0)).normalize_or_zero()
    };
    let up = n.cross(side).normalize_or_zero();
    const SEG: usize = 32;
    let mut prev = center + side * radius;
    for i in 1..=SEG {
        let a = (i as f64) * std::f64::consts::TAU / SEG as f64;
        let p = center + side * (a.cos() * radius) + up * (a.sin() * radius);
        fill_screen_tri(painter, rect, vp, center, prev, p, color);
        prev = p;
    }
}

fn draw_uncertain_hatch(
    painter: &egui::Painter,
    rect: egui::Rect,
    vp: DMat4,
    center: DVec3,
    radius: f64,
    normal: DVec3,
    color: egui::Color32,
) {
    let n = normal.normalize_or_zero();
    let side = if n.x.abs() < 0.9 {
        n.cross(dvec3(1.0, 0.0, 0.0)).normalize_or_zero()
    } else {
        n.cross(dvec3(0.0, 1.0, 0.0)).normalize_or_zero()
    };
    let up = n.cross(side).normalize_or_zero();
    for i in -2..=2 {
        let t = (i as f64) * radius * 0.35;
        let a = center + side * (-radius * 0.85) + up * t;
        let b = center + side * (radius * 0.85) + up * t;
        line(painter, rect, vp, a, b, color, 1.0);
    }
}

fn fill_screen_tri(
    painter: &egui::Painter,
    rect: egui::Rect,
    vp: DMat4,
    a: DVec3,
    b: DVec3,
    c: DVec3,
    color: egui::Color32,
) {
    let (Some(pa), Some(pb), Some(pc)) = (
        project(vp, a, rect),
        project(vp, b, rect),
        project(vp, c, rect),
    ) else {
        return;
    };
    painter.add(egui::Shape::convex_polygon(
        vec![pa, pb, pc],
        color,
        egui::Stroke::NONE,
    ));
}

#[cfg(test)]
mod stock_edge_tests {
    use super::*;

    /// Seen from +X+Y+Z the faces +X, +Y, +Z face the camera and −X, −Y, −Z
    /// do not — with a perspective and an orthographic camera.
    #[test]
    fn box_faces_turned_to_the_camera() {
        let lo = DVec3::new(-10.0, -20.0, 0.0);
        let hi = DVec3::new(30.0, 15.0, 25.0);
        let c = [
            dvec3(lo.x, lo.y, lo.z), dvec3(hi.x, lo.y, lo.z), dvec3(hi.x, hi.y, lo.z), dvec3(lo.x, hi.y, lo.z),
            dvec3(lo.x, lo.y, hi.z), dvec3(hi.x, lo.y, hi.z), dvec3(hi.x, hi.y, hi.z), dvec3(lo.x, hi.y, hi.z),
        ];
        let eye = DVec3::new(200.0, 150.0, 120.0);
        let view = DMat4::look_at_rh(eye, (lo + hi) * 0.5, DVec3::Z);
        for proj in [DMat4::perspective_rh_gl(0.8, 1.5, 1.0, 2000.0), DMat4::orthographic_rh_gl(-100.0, 100.0, -70.0, 70.0, 1.0, 2000.0)] {
            let vp = proj * view;
            let front: Vec<bool> = FACES.iter().map(|f| faces_camera(vp, &f.map(|i| c[i]))).collect();
            // −Z, +Z, −Y, +X, +Y, −X
            assert_eq!(front, vec![false, true, false, true, true, false]);
        }
    }
}

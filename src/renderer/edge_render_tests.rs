//! M39 — B-Rep edges drawn as wide lines (headless render + read-back).

use crate::cad::geometry::OcctShapeHandle;
use crate::cad::tessellation::mesh_shape;
use crate::cad::topology_query::body_edge_lines;
use crate::renderer::camera::Camera;
use crate::renderer::gpu::CadGpuRenderer;
use crate::scene::object::{ObjectKind, SceneObject};
use crate::scene::object_id::{BodyId, CadObjectId, MeshId};
use crate::scene::scene::Scene;
use crate::viewport::navigation::DisplayMode;
use glam::DVec3;
use opencascade::primitives::Shape;

fn block_on<F: std::future::Future>(f: F) -> F::Output {
    use std::sync::Arc;
    use std::task::{Context, Poll, Wake, Waker};
    struct Nop;
    impl Wake for Nop {
        fn wake(self: Arc<Self>) {}
    }
    let waker = Waker::from(Arc::new(Nop));
    let mut fut = Box::pin(f);
    let mut cx = Context::from_waker(&waker);
    for _ in 0..30_000 {
        if let Poll::Ready(v) = fut.as_mut().poll(&mut cx) {
            return v;
        }
        std::thread::sleep(std::time::Duration::from_millis(1));
    }
    panic!("future did not complete");
}

fn try_gpu() -> Option<CadGpuRenderer> {
    let instance = wgpu::Instance::new(&wgpu::InstanceDescriptor {
        backends: wgpu::Backends::PRIMARY,
        ..Default::default()
    });
    let adapter = block_on(instance.request_adapter(&wgpu::RequestAdapterOptions {
        power_preference: wgpu::PowerPreference::LowPower,
        compatible_surface: None,
        force_fallback_adapter: true,
    }))?;
    let (device, queue) = block_on(adapter.request_device(
        &wgpu::DeviceDescriptor {
            label: Some("m39"),
            required_features: wgpu::Features::empty(),
            required_limits: wgpu::Limits::downlevel_defaults(),
            memory_hints: Default::default(),
        },
        None,
    ))
    .ok()?;
    Some(CadGpuRenderer::new(
        device,
        queue,
        wgpu::TextureFormat::Rgba8UnormSrgb,
    ))
}

/// Box 20×10×5 as one scene body with its B-Rep edges.
fn box_scene() -> Scene {
    let shape = Shape::box_with_dimensions(20.0, 10.0, 5.0);
    let mut scene = Scene::new();
    scene.ensure_default_materials();
    let mid = MeshId(10);
    scene
        .render_meshes
        .insert(mid, mesh_shape(&shape, 0.1, mid, BodyId(2), None).unwrap());
    let h = OcctShapeHandle::from_shape(&shape).unwrap();
    scene
        .edge_lines
        .insert(mid, body_edge_lines(&h, 0.1).unwrap());
    scene
        .add(
            SceneObject::new(CadObjectId(1), "box", ObjectKind::Workpiece)
                .with_cad_body(BodyId(2))
                .with_mesh(mid),
        )
        .unwrap();
    scene
}

fn camera() -> Camera {
    let mut c = Camera::default();
    c.look_along_feature(DVec3::new(10.0, 5.0, 2.5), DVec3::new(0.6, -0.5, 0.6), 30.0);
    c
}

fn diff_pixels(a: &[u8], b: &[u8]) -> usize {
    a.chunks_exact(4)
        .zip(b.chunks_exact(4))
        .filter(|(p, q)| (0..3).any(|i| (p[i] as i32 - q[i] as i32).abs() > 40))
        .count()
}

/// Buffers filled outside the UI thread draw the same picture; those of a
/// mesh that is not the one in the scene are not used.
#[test]
fn buffers_from_the_background_draw_the_same() {
    let Some(mut gpu) = try_gpu() else {
        eprintln!("SKIPPED: no wgpu adapter");
        return;
    };
    let mut scene = box_scene();
    let mid = MeshId(10);
    let picture = |gpu: &mut CadGpuRenderer, scene: &Scene| {
        gpu.forget_mesh(mid);
        gpu.sync_meshes(scene);
        gpu.render_offscreen_rgba(scene, &camera(), DisplayMode::ShadedWithEdges, [320, 240])
    };
    let plain = picture(&mut gpu, &scene);
    let up = gpu.uploader();
    let mut other = scene.render_meshes[&mid].clone();
    other.vertices.iter_mut().for_each(|v| *v *= 0.5);
    let wrong = up.prepare(&other, None).unwrap();
    up.hand_over(mid, wrong);
    assert!(picture(&mut gpu, &scene) == plain, "the other mesh's buffers were drawn");
    let small = {
        let u = up.clone();
        let (mesh, ready) = std::thread::spawn(move || {
            let ready = u.prepare(&other, None).unwrap();
            (other, ready)
        })
        .join()
        .unwrap();
        scene.render_meshes.insert(mid, mesh);
        up.hand_over(mid, ready);
        picture(&mut gpu, &scene)
    };
    assert!(small != plain);
    assert!(picture(&mut gpu, &scene) == small);
}

#[test]
fn m39_edges_render_as_wide_lines() {
    let Some(mut gpu) = try_gpu() else {
        eprintln!("M39 SKIPPED: no wgpu adapter");
        return;
    };
    gpu.background = [1.0, 1.0, 1.0, 1.0];
    let scene = box_scene();
    gpu.sync_meshes(&scene);
    assert_eq!(gpu.gpu_edge_segment_count(), 12, "12 straight box edges");
    let cam = camera();
    let size = [320, 240];
    let shaded = gpu.render_offscreen_rgba(&scene, &cam, DisplayMode::Shaded, size);
    let edged = gpu.render_offscreen_rgba(&scene, &cam, DisplayMode::ShadedWithEdges, size);
    assert_eq!(shaded.len(), 320 * 240 * 4);
    let d1 = diff_pixels(&shaded, &edged);
    // Wider lines → more changed pixels than the 1 px line set.
    gpu.line_scale = 2.0;
    let edged2 = gpu.render_offscreen_rgba(&scene, &cam, DisplayMode::ShadedWithEdges, size);
    let d2 = diff_pixels(&shaded, &edged2);
    eprintln!("M39 edge pixels scale1={d1} scale2={d2}");
    assert!(d1 > 300, "edges visible: {d1}");
    assert!(d2 > d1 * 3 / 2, "width follows line_scale: {d1} → {d2}");
    // Wireframe: no shading, edges only (in the body colour).
    let wire = gpu.render_offscreen_rgba(&scene, &cam, DisplayMode::Wireframe, size);
    let non_bg = wire
        .chunks_exact(4)
        .filter(|p| p[0] < 250 || p[1] < 250 || p[2] < 250)
        .count();
    // (d2 counts line pixels that stand out from the shading: a few less with
    // the metal light of 2026-12-30; a filled face would be several times d2.)
    assert!(non_bg > 300 && non_bg < d2 * 9 / 4, "wireframe lines only: {non_bg}");
    // M39c: MSAA (4×) leaves partially covered pixels between line and background;
    // without it every wireframe pixel is either background or the line colour.
    let line_px = wire
        .chunks_exact(4)
        .map(|p| (p[0], p[1], p[2]))
        .filter(|p| *p != (255, 255, 255))
        .fold(std::collections::HashMap::new(), |mut m, p| {
            *m.entry(p).or_insert(0usize) += 1;
            m
        });
    let full = line_px.values().copied().max().unwrap_or(0);
    let partial = non_bg - full;
    eprintln!("M39 wire pixels full={full} partial={partial}");
    assert!(partial * 4 > non_bg, "anti-aliased line rims: {partial}/{non_bg}");
}

#[test]
fn m39_msaa_sample_count_env() {
    use crate::renderer::gpu::msaa_sample_count;
    assert_eq!(msaa_sample_count(None), 4);
    assert_eq!(msaa_sample_count(Some("4")), 4);
    assert_eq!(msaa_sample_count(Some("1")), 1);
    assert_eq!(msaa_sample_count(Some("off")), 1);
}

#[test]
fn m39_mesh_without_edge_lines_no_triangle_lines_in_edge_mode() {
    let Some(mut gpu) = try_gpu() else {
        return;
    };
    let mut scene = box_scene();
    scene.edge_lines.clear();
    gpu.sync_meshes(&scene);
    assert_eq!(gpu.gpu_edge_segment_count(), 0);
    let draw = |gpu: &mut CadGpuRenderer, mode| {
        gpu.render_offscreen(&scene, &camera(), mode, [64, 64], 1.0, false)
    };
    // Edge mode: shaded only (triangles are no model edges).
    assert_eq!(draw(&mut gpu, DisplayMode::ShadedWithEdges), 1);
    // Wireframe mode: the triangle wireframe stays.
    assert_eq!(draw(&mut gpu, DisplayMode::Wireframe), 1);
    // Debug switch: triangle wireframe in edge mode as before.
    gpu.mesh_wireframe = true;
    assert_eq!(draw(&mut gpu, DisplayMode::ShadedWithEdges), 2);
}

/// M39 snapshot of the feature gallery (PPM files for review; not an assertion
/// of looks). Runs only with `M39_SNAPSHOT_DIR` set.
#[test]
fn m39_gallery_snapshot() {
    let Ok(dir) = std::env::var("M39_SNAPSHOT_DIR") else {
        return;
    };
    let Some(mut gpu) = try_gpu() else {
        return;
    };
    let p = std::path::Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/testdata/feature_gallery.step"));
    let (doc, scene) = crate::cad::step_importer::StepImporter::new(
        crate::cad::kernel::OcctKernel::new(),
    )
    .import(p, 0.2)
    .unwrap();
    gpu.sync_meshes(&scene);
    let mut cam = Camera::default();
    cam.set_standard_view(crate::viewport::navigation::StandardView::Isometric, 200.0);
    if let Some(bb) = doc.bounding_box {
        cam.fit_aabb(&bb, 1.5);
    }
    gpu.line_scale = 1.0;
    for (name, mode) in [
        ("shaded", DisplayMode::Shaded),
        ("edges", DisplayMode::ShadedWithEdges),
        ("wire", DisplayMode::Wireframe),
    ] {
        let size = [1200, 800];
        let px = gpu.render_offscreen_rgba(&scene, &cam, mode, size);
        let mut out = format!("P6\n{} {}\n255\n", size[0], size[1]).into_bytes();
        for c in px.chunks_exact(4) {
            out.extend_from_slice(&c[..3]);
        }
        std::fs::write(format!("{dir}/gallery_{name}.ppm"), out).unwrap();
    }
    eprintln!("M39 snapshot segments={}", gpu.gpu_edge_segment_count());
}

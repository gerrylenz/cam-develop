//! M41 — toolpaths drawn depth-tested in the 3D pass; travelled part hidden.

use crate::cam::toolpath::{MotionType, Toolpath, ToolpathPoint};
use crate::cad::tessellation::mesh_shape;
use crate::renderer::camera::Camera;
use crate::renderer::gpu::CadGpuRenderer;
use crate::scene::object::{ObjectKind, SceneObject};
use crate::scene::object_id::{BodyId, CadObjectId, MeshId, ToolpathId};
use crate::scene::scene::Scene;
use crate::viewport::navigation::DisplayMode;
use crate::viewport::overlays::{ToolpathDrawSpec, toolpath_gpu_key, toolpath_path_instances};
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
            label: Some("m41"),
            required_features: wgpu::Features::empty(),
            required_limits: wgpu::Limits::downlevel_defaults(),
            memory_hints: Default::default(),
        },
        None,
    ))
    .ok()?;
    let mut gpu = CadGpuRenderer::new(device, queue, wgpu::TextureFormat::Rgba8UnormSrgb);
    gpu.background = [1.0, 1.0, 1.0, 1.0];
    Some(gpu)
}

/// Rapid 10 mm down to height `z`, then a feed line along X from x0 to x1
/// (y = 5). A segment's motion is that of its end point.
fn line_path(z: f64, x0: f64, x1: f64) -> Toolpath {
    let p = |x: f64, z: f64, m| ToolpathPoint::xyz(DVec3::new(x, 5.0, z), m);
    Toolpath::new(
        ToolpathId(7),
        "t",
        vec![
            p(x0, z + 10.0, MotionType::Rapid),
            p(x0, z, MotionType::Rapid),
            p(x1, z, MotionType::Feed),
        ],
    )
}

fn spec(progress: Option<f64>) -> ToolpathDrawSpec {
    ToolpathDrawSpec {
        selected: false,
        progress,
        feed_colors: false,
    }
}

/// Box 20×10×5 (0..20, 0..10, 0..5) as a scene body.
fn box_scene() -> Scene {
    let shape = Shape::box_with_dimensions(20.0, 10.0, 5.0);
    let mut scene = Scene::new();
    scene.ensure_default_materials();
    let mid = MeshId(10);
    scene
        .render_meshes
        .insert(mid, mesh_shape(&shape, 0.1, mid, BodyId(2), None).unwrap());
    scene
        .add(
            SceneObject::new(CadObjectId(1), "box", ObjectKind::Workpiece)
                .with_cad_body(BodyId(2))
                .with_mesh(mid),
        )
        .unwrap();
    scene
}

/// Looking straight down (top view) on the box.
fn top_camera() -> Camera {
    let mut c = Camera::default();
    c.look_along_feature(DVec3::new(10.0, 5.0, 2.5), DVec3::Z, 30.0);
    c
}

fn render(gpu: &mut CadGpuRenderer, scene: &Scene, tp: &Toolpath, s: ToolpathDrawSpec) -> Vec<u8> {
    gpu.sync_meshes(scene);
    gpu.begin_toolpaths();
    let cut = s.progress.map(|p| p * tp.total_length());
    gpu.push_toolpath(tp.id, toolpath_gpu_key(tp, &s), cut, || {
        toolpath_path_instances(tp, &s)
    });
    gpu.end_toolpaths();
    gpu.render_offscreen_rgba(scene, &top_camera(), DisplayMode::Shaded, [320, 240])
}

/// Pixels close to the feed colour (orange).
fn orange_pixels(px: &[u8]) -> usize {
    px.chunks_exact(4)
        .filter(|p| p[0] > 200 && (90..200).contains(&p[1]) && p[2] < 90)
        .count()
}

#[test]
fn m41_instances_carry_path_length_and_motion_colours() {
    let tp = line_path(6.0, 0.0, 20.0);
    let inst = toolpath_path_instances(&tp, &spec(None));
    assert_eq!(inst.len(), 2);
    // rapid 10 mm down, then 20 mm feed
    assert_eq!(inst[0].style[1], 0.0);
    assert!((inst[0].style[2] - 10.0).abs() < 1e-5);
    assert!((inst[1].style[1] - 10.0).abs() < 1e-5);
    assert!((inst[1].style[2] - 20.0).abs() < 1e-5);
    assert!(inst[0].style[0] < inst[1].style[0], "rapid thinner than feed");
    assert_ne!(inst[0].color, inst[1].color, "rapid and feed colours differ");
    // Key changes with the look, not with the progress value.
    assert_eq!(
        toolpath_gpu_key(&tp, &spec(Some(0.1))),
        toolpath_gpu_key(&tp, &spec(Some(0.9)))
    );
    assert_ne!(
        toolpath_gpu_key(&tp, &spec(None)),
        toolpath_gpu_key(&tp, &spec(Some(0.1)))
    );
}

#[test]
fn m41_path_hidden_by_material_and_travelled_part_hidden() {
    let Some(mut gpu) = try_gpu() else {
        eprintln!("M41 SKIPPED: no wgpu adapter");
        return;
    };
    let scene = box_scene();
    // Above the box (z = 6): visible from the top.
    let above = line_path(6.0, 0.0, 20.0);
    let n_above = orange_pixels(&render(&mut gpu, &scene, &above, spec(None)));
    // Inside the box (z = 2, under its top at 5): hidden by the material.
    let inside = line_path(2.0, 0.0, 20.0);
    let n_inside = orange_pixels(&render(&mut gpu, &scene, &inside, spec(None)));
    // Playback at 70 %: the travelled part is not drawn.
    let n_half = orange_pixels(&render(&mut gpu, &scene, &above, spec(Some(0.7))));
    let n_end = orange_pixels(&render(&mut gpu, &scene, &above, spec(Some(1.0))));
    eprintln!("M41 above={n_above} inside={n_inside} p70={n_half} p100={n_end}");
    assert!(n_above > 200, "path above the part is visible: {n_above}");
    assert!(n_inside * 20 < n_above, "path inside material hidden: {n_inside}");
    // 30 mm path, cut at 21 mm → 9 mm of the 20 mm feed line remain (45 %).
    assert!(
        n_half * 100 > n_above * 30 && n_half * 100 < n_above * 60,
        "only the part ahead of the tool: {n_half} of {n_above}"
    );
    assert_eq!(n_end, 0, "finished path fully hidden");
    assert_eq!(gpu.gpu_path_segment_count(), 2);
    // A frame without paths releases the buffers.
    gpu.begin_toolpaths();
    gpu.end_toolpaths();
    assert_eq!(gpu.gpu_path_segment_count(), 0);
}

/// 2026-12-21: with comparison colours on the rest material the marked
/// feature's orange faces are left out (they covered the colours in stripes);
/// without the colours, or with the rest hidden, the marking shows.
#[test]
fn the_marking_does_not_cover_the_comparison_colours() {
    let Some(mut gpu) = try_gpu() else {
        eprintln!("no GPU adapter, skipped");
        return;
    };
    let mut scene = box_scene();
    // The marking and the rest material: the box itself.
    let (part, mark, rest) = (scene.render_meshes[&MeshId(10)].clone(), MeshId(11), MeshId(12));
    let face = crate::scene::object_id::FaceId(5);
    let mut m = part.clone();
    (m.id, m.cad_face_id) = (mark, Some(face));
    scene.render_meshes.insert(mark, m);
    let mut r = part.clone();
    r.id = rest;
    let n = r.vertices.len();
    scene.render_meshes.insert(rest, r);
    scene.highlight_faces = vec![face];
    let rest_obj = CadObjectId(2);
    scene.add(SceneObject::new(rest_obj, "rest", ObjectKind::RemainingStock).with_mesh(rest)).unwrap();
    let mut share = |scene: &Scene| {
        gpu.forget_mesh(rest);
        gpu.sync_meshes(scene);
        let px = gpu.render_offscreen_rgba(scene, &top_camera(), DisplayMode::Shaded, [320, 240]);
        let count = |f: &dyn Fn(&[u8]) -> bool| px.chunks_exact(4).filter(|p| f(p)).count();
        (count(&|p| p[0] > p[1] && p[1] > p[2].saturating_add(40)), count(&|p| p[1] > p[0].saturating_add(20) && p[1] > p[2].saturating_add(20)))
    };
    let (orange, green) = share(&scene);
    assert!(orange > 1000 && green == 0, "marking without colours: {orange} orange, {green} green");
    let done = crate::cam::rest_dexel_mesh::class_color(crate::cam::rest_dexel_mesh::class::DONE);
    scene.mesh_colors.insert(rest, vec![done; n]);
    let (orange, green) = share(&scene);
    assert!(orange == 0 && green > 1000, "with colours: {orange} orange, {green} green");
    scene.set_visible(rest_obj, false).unwrap();
    let (orange, _) = share(&scene);
    assert!(orange > 1000, "rest hidden: {orange} orange");
}

/// 2026-12-21: the work envelope is drawn in the depth-tested line pass:
/// edges inside the part are hidden by it, edges above it show.
#[test]
fn the_work_envelope_is_hidden_behind_the_part() {
    use crate::geometry::bounding_box::Aabb;
    use crate::viewport::overlays::{ENVELOPE_GPU_ID, work_envelope_gpu};
    let Some(mut gpu) = try_gpu() else {
        eprintln!("ENVELOPE SKIPPED: no wgpu adapter");
        return;
    };
    let scene = box_scene();
    let mut seen = |min: DVec3, max: DVec3| {
        gpu.sync_meshes(&scene);
        gpu.begin_toolpaths();
        let (key, inst) = work_envelope_gpu(&Aabb { min, max }, glam::DMat4::IDENTITY);
        assert_eq!(inst.len(), 12);
        gpu.push_toolpath(ENVELOPE_GPU_ID, key, None, || inst);
        gpu.end_toolpaths();
        let px = gpu.render_offscreen_rgba(&scene, &top_camera(), DisplayMode::Shaded, [320, 240]);
        px.chunks_exact(4).filter(|p| p[2] as i32 > p[0] as i32 + 40 && p[2] as i32 > p[1] as i32 + 60).count()
    };
    let above = seen(DVec3::new(2.0, 2.0, 6.0), DVec3::new(18.0, 8.0, 7.0));
    let inside = seen(DVec3::new(2.0, 2.0, 1.0), DVec3::new(18.0, 8.0, 3.0));
    eprintln!("ENVELOPE above={above} inside={inside}");
    assert!(above > 200, "envelope above the part is visible: {above}");
    assert!(inside * 20 < above, "envelope inside the part is hidden: {inside}");
}

/// 2026-12-29: an engraving laid on from a drawing is not in the model; its
/// outlines are drawn on the face, orange when marked, hidden from below.
#[test]
fn a_laid_on_engraving_is_seen_on_the_part() {
    use crate::cam::engrave_template as et;
    use crate::viewport::overlays::{TEMPLATE_GPU_IDS, template_lines, template_lines_gpu};
    let Some(mut gpu) = try_gpu() else {
        eprintln!("TEMPLATE SKIPPED: no wgpu adapter");
        return;
    };
    let scene = box_scene();
    let t = et::read(&std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/vorlagen/schild.svg")).unwrap();
    let rings = t.placed(16.0, glam::DVec2::new(10.0, 5.0));
    let mut engine = crate::cam::CamEngine::new();
    let key = format!("{}1", et::KEY_PREFIX);
    let id = engine.add_chain_feature(&key, |id| et::feature(id, BodyId(2), "schild", &key, &rings, 5.0, 0.04)).unwrap();
    let mut picture = |engine: &crate::cam::CamEngine, shown: bool, below: bool| {
        let lines = template_lines(engine, &Default::default(), None, |_| shown);
        assert!(lines.iter().flatten().all(|(a, b)| (a.z - 5.0).abs() < 1e-9 && (b.z - 5.0).abs() < 1e-9));
        gpu.sync_meshes(&scene);
        gpu.begin_toolpaths();
        for (id, (key, inst)) in TEMPLATE_GPU_IDS.into_iter().zip(template_lines_gpu(&lines)) {
            gpu.push_toolpath(id, key, None, || inst);
        }
        gpu.end_toolpaths();
        let mut c = Camera::default();
        c.look_along_feature(DVec3::new(10.0, 5.0, 2.5), if below { DVec3::NEG_Z } else { DVec3::Z }, 30.0);
        gpu.render_offscreen_rgba(&scene, &c, DisplayMode::Shaded, [640, 480])
    };
    let blue = |px: &[u8]| px.chunks_exact(4).filter(|p| p[2] > 120 && p[0] < 90 && p[1] < 130).count();
    engine.select_feature_only(id);
    let marked = picture(&engine, true, false);
    if let Ok(p) = std::env::var("TEMPLATE_PNG") {
        std::fs::write(p, &marked).unwrap();
    }
    assert!(orange_pixels(&marked) > 300, "{}", orange_pixels(&marked));
    assert_eq!(orange_pixels(&picture(&engine, true, true)), 0, "from below");
    assert_eq!(orange_pixels(&picture(&engine, false, false)), 0, "the body is hidden");
    engine.selected_feature = None;
    engine.selected_features.clear();
    let plain = picture(&engine, true, false);
    assert!(blue(&plain) > 300 && orange_pixels(&plain) == 0, "{} {}", blue(&plain), orange_pixels(&plain));
    engine.features[0].enabled = false;
    assert_eq!(blue(&picture(&engine, true, false)), 0, "switched off");
    assert_eq!((et::depth_text(0.04), et::depth_text(1.0)), ("0.04".to_string(), "1.0".to_string()));
}

/// 2026-12-30: metal mirrors soft light strips: light and dark run along a
/// round bar more than once from edge to edge, and it stays off pure white; a
/// marked body keeps its plain orange.
#[test]
fn metal_gleams_and_a_marked_body_stays_orange() {
    let Some(mut gpu) = try_gpu() else {
        eprintln!("no GPU adapter, skipped");
        return;
    };
    gpu.background = crate::renderer::gpu::VIEW_BACKGROUND;
    let shape = Shape::cylinder(DVec3::ZERO, 10.0, DVec3::X, 60.0).into();
    let mut scene = Scene::new();
    scene.ensure_default_materials();
    let mid = MeshId(10);
    scene.render_meshes.insert(mid, mesh_shape(&shape, 0.02, mid, BodyId(2), None).unwrap());
    let mut o = SceneObject::new(CadObjectId(1), "bar", ObjectKind::Workpiece).with_cad_body(BodyId(2)).with_mesh(mid);
    o.material_id = Some(crate::scene::object_id::MaterialId(9));
    scene.add(o).unwrap();
    let mut c = Camera::default();
    c.look_along_feature(DVec3::new(30.0, 0.0, 0.0), DVec3::new(0.0, -1.0, 0.6).normalize(), 40.0);
    // The middle column of the picture: across the bar.
    let column = |gpu: &mut CadGpuRenderer, scene: &Scene| -> Vec<[u8; 3]> {
        gpu.sync_meshes(scene);
        let px = gpu.render_offscreen_rgba(scene, &c, DisplayMode::Shaded, [320, 240]);
        let at = |y: usize| 4 * (y * 320 + 160);
        let bg = [px[0], px[1], px[2]];
        (0..240).map(|y| [px[at(y)], px[at(y) + 1], px[at(y) + 2]]).filter(|p| *p != bg).collect()
    };
    let bar = column(&mut gpu, &scene);
    assert!(bar.len() > 60, "{}", bar.len());
    let g: Vec<i32> = bar[3..bar.len() - 3].iter().map(|p| p[1] as i32).collect();
    let (lo, hi) = (*g.iter().min().unwrap(), *g.iter().max().unwrap());
    assert!(hi - lo > 50 && hi < 250, "{lo}…{hi}");
    // Turning points deeper than a few steps: more than one bright strip.
    let (mut turns, mut from, mut up) = (0, g[0], true);
    for v in &g {
        if (up && *v > from) || (!up && *v < from) {
            from = *v;
        } else if (v - from).abs() > 4 {
            (from, up, turns) = (*v, !up, turns + 1);
        }
    }
    assert!(turns >= 3, "{turns} turns: {g:?}");
    scene.objects[0].selected = true;
    let marked = column(&mut gpu, &scene);
    assert!(marked[5..marked.len() - 5].iter().all(|p| p[0] > p[2].saturating_add(30)), "{marked:?}");
}

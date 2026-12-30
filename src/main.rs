//! cam-develop — STEP CAD viewer with CAM foundation (OCCT + wgpu).

// Windows: a GUI program, no console window of its own (see attach_parent_console).
#![cfg_attr(windows, windows_subsystem = "windows")]

#[macro_use]
mod i18n;
mod app;
mod cad;
mod cam;
mod geometry;
mod renderer;
mod scene;
mod ui;
mod viewport;

use app::application::CamApplication;
use std::path::PathBuf;

/// Windows: started from a terminal, messages and --help still go there.
/// Output that is already redirected stays as it is (the import workers
/// answer through pipes; Git Bash hands over pipes too).
#[cfg(windows)]
fn attach_parent_console() {
    const ATTACH_PARENT_PROCESS: u32 = u32::MAX;
    const STD_OUTPUT_HANDLE: u32 = -11i32 as u32;
    const STD_ERROR_HANDLE: u32 = -12i32 as u32;
    unsafe extern "system" {
        fn AttachConsole(process_id: u32) -> i32;
        fn GetStdHandle(which: u32) -> *mut core::ffi::c_void;
    }
    // SAFETY: plain kernel32 calls without pointers handed in.
    unsafe {
        if GetStdHandle(STD_OUTPUT_HANDLE).is_null() && GetStdHandle(STD_ERROR_HANDLE).is_null() {
            AttachConsole(ATTACH_PARENT_PROCESS);
        }
    }
}

/// The Open CASCADE resource files from an `occt` folder next to the
/// program (the Windows ZIP) or in the `Resources` of the macOS app; the
/// AppImage sets them in its AppRun. Only where not set already, and before
/// any thread starts.
fn occt_resources_next_to_exe() {
    if std::env::var_os("CSF_OCCTResourcePath").is_some() {
        return;
    }
    let Some(dir) = std::env::current_exe().ok().and_then(|e| Some(e.parent()?.to_path_buf())) else {
        return;
    };
    let places = [dir.join("occt"), dir.join("../Resources/occt")];
    let Some(occt) = places.into_iter().find(|d| d.is_dir()) else {
        return;
    };
    let vars = [
        ("CSF_OCCTResourcePath", occt.clone()),
        ("CSF_StandardDefaults", occt.join("StdResource")),
        ("CSF_PluginDefaults", occt.join("StdResource")),
        ("CSF_XCAFDefaults", occt.join("XCAFResource")),
        ("CSF_STEPDefaults", occt.join("XSTEPResource")),
        ("CSF_SHMessage", occt.join("SHMessage")),
        ("CSF_UnitsDefinition", occt.join("UnitsAPI").join("Units.dat")),
        ("CSF_XmlOcafResource", occt.join("XmlOcafResource")),
        ("CSF_ShadersDirectory", occt.join("Shaders")),
    ];
    for (k, v) in vars {
        // SAFETY: first thing in main, no other thread runs yet.
        unsafe { std::env::set_var(k, v) };
    }
}

fn main() {
    #[cfg(windows)]
    attach_parent_console();
    occt_resources_next_to_exe();
    i18n::init();
    i18n::units::init();
    // Child process: OCCT import isolated from the GUI.
    cad::nest_io::run_worker_if_asked();
    if let Some((dxf, out, thickness)) = parse_dxf_worker_args() {
        cad::dxf::run_worker(dxf, out, thickness);
    }
    if let Some((step, out, tol, pose)) = parse_import_worker_args() {
        cad::import_worker::run_worker(step, out, tol, pose);
    }

    if let Some(step) = parse_self_test_import() {
        let code = match cad::import_worker::import_via_subprocess(&step, 0.5) {
            Ok((doc, scene, dur)) => {
                println!(
                    "SELFTEST OK: bodies={} objects={} meshes={} tris={} ({:.3}s)",
                    doc.bodies.len(),
                    scene.object_count(),
                    scene.render_meshes.len(),
                    doc.triangle_count(),
                    dur.as_secs_f64()
                );
                0
            }
            Err(err) => {
                eprintln!("SELFTEST FAIL: {err}");
                1
            }
        };
        unsafe { libc::_exit(code) }
    }

    if let Some(step) = parse_self_test_plan() {
        let code = run_self_test_plan(&step);
        unsafe { libc::_exit(code) }
    }

    let open_path = parse_open_arg();
    // Only the file was given (as a CAD does that sends its part) and a
    // window is open already: that one takes it and asks.
    if let Some(path) = &open_path
        && only_open_args()
        && app::running::hand_over(path)
    {
        return;
    }
    let auto_plan = std::env::args().any(|a| a == "--auto-plan");
    let seek_playback = parse_seek_playback_arg();
    let restmesh_demo = parse_demo_restmesh_arg();
    let rest_preflight_demo = std::env::args().any(|a| a == "--demo-rest-preflight");
    let rest_contour_demo = std::env::args().any(|a| a == "--demo-rest-contour");
    let rest_adaptive_demo = std::env::args().any(|a| a == "--demo-rest-adaptive");
    let rest_global_demo = std::env::args().any(|a| a == "--demo-rest-global");
    let rest_access_demo = std::env::args().any(|a| a == "--demo-rest-access");
    let select_ops = parse_select_ops_arg();
    let camera_view = parse_camera_view_arg();
    let auto_exit_ms = parse_auto_exit_ms_arg();
    let sync_log = parse_sync_log_arg();
    let safety_overlay = parse_safety_overlay_arg();
    let collision_overlay = parse_collision_overlay_arg();
    let auto_path_scan = std::env::args().any(|a| a == "--auto-path-scan");
    let hide_restmaterial = std::env::args().any(|a| a == "--hide-restmaterial");
    let record_demo = {
        let mut args = std::env::args().skip(1);
        let mut dir = None;
        while let Some(a) = args.next() {
            if a == "--record-demo" {
                dir = args.next().map(std::path::PathBuf::from);
            }
        }
        dir
    };
    let code = match run_gui(
        open_path,
        auto_plan,
        seek_playback,
        restmesh_demo,
        rest_preflight_demo,
        rest_contour_demo,
        rest_adaptive_demo,
        rest_global_demo,
        rest_access_demo,
        select_ops,
        camera_view,
        auto_exit_ms,
        sync_log,
        safety_overlay,
        collision_overlay,
        auto_path_scan,
        hide_restmaterial,
        record_demo,
    ) {
        Ok(()) => 0,
        Err(err) => {
            eprintln!("cam-develop: {err}");
            1
        }
    };
    // The settings are saved: now the new program after an update.
    app::updater::start_new_program();
    // Avoid OCCT atexit throwing Standard_OutOfRange during process teardown.
    unsafe { libc::_exit(code) }
}

fn run_self_test_plan(step: &std::path::Path) -> i32 {
    use cam::engine::CamEngine;
    use cam::session::CamSession;

    match cad::import_worker::import_via_subprocess(step, 0.2) {
        Ok((mut doc, mut scene, dur)) => {
            let mut engine = CamEngine::new();
            let recog = match engine.run_recognition(&mut doc) {
                Ok(msg) => msg,
                Err(err) => {
                    eprintln!("SELFTEST-PLAN FAIL: recognition: {err}");
                    return 1;
                }
            };
            let mut cam = CamSession::new();
            let body_bb = doc.bounding_box.or_else(|| {
                CamSession::union_cad_aabb(
                    &scene,
                    &scene
                        .objects
                        .iter()
                        .filter(|o| {
                            matches!(
                                o.kind,
                                scene::ObjectKind::Solid
                                    | scene::ObjectKind::Part
                                    | scene::ObjectKind::Workpiece
                                    | scene::ObjectKind::FinishedPart
                            )
                        })
                        .map(|o| o.id)
                        .collect::<Vec<_>>(),
                )
            });
            match cam.run_gui_plan_pipeline_ex(&mut engine, &mut scene, Some(&doc), body_bb, true) {
                Ok(report) => {
                    println!(
                        "SELFTEST-PLAN OK: file={} import={:.3}s recognition={} report={}",
                        step.display(),
                        dur.as_secs_f64(),
                        recog,
                        report.status_line()
                    );
                    println!(
                        "SELFTEST-PLAN COUNTS: features={} setups={} ops={} paths={} stock={}",
                        report.features,
                        report.setups,
                        report.operations,
                        report.toolpaths,
                        report.stock_present
                    );
                    0
                }
                Err(err) => {
                    eprintln!("SELFTEST-PLAN FAIL: {err}");
                    1
                }
            }
        }
        Err(err) => {
            eprintln!("SELFTEST-PLAN FAIL: import: {err}");
            1
        }
    }
}

fn parse_seek_playback_arg() -> Option<f64> {
    let mut args = std::env::args().skip(1);
    while let Some(a) = args.next() {
        if a == "--seek-playback" {
            return args.next().and_then(|v| v.parse().ok());
        }
        if let Some(v) = a.strip_prefix("--seek-playback=") {
            return v.parse().ok();
        }
    }
    None
}

fn parse_demo_restmesh_arg() -> Option<(String, f64)> {
    let mut args = std::env::args().skip(1);
    while let Some(a) = args.next() {
        if a == "--demo-restmesh" {
            let kind = args.next().unwrap_or_else(|| "flat".into());
            let cell = args.next().and_then(|s| s.parse().ok()).unwrap_or(1.25);
            return Some((kind, cell));
        }
        if let Some(rest) = a.strip_prefix("--demo-restmesh=") {
            let mut parts = rest.split(',');
            let kind = parts.next().unwrap_or("flat").to_string();
            let cell = parts.next().and_then(|s| s.parse().ok()).unwrap_or(1.25);
            return Some((kind, cell));
        }
    }
    None
}

fn parse_select_ops_arg() -> Vec<usize> {
    let mut args = std::env::args().skip(1);
    while let Some(a) = args.next() {
        if a == "--select-ops" {
            let Some(v) = args.next() else {
                return Vec::new();
            };
            return v.split(',').filter_map(|s| s.trim().parse().ok()).collect();
        }
        if let Some(v) = a.strip_prefix("--select-ops=") {
            return v.split(',').filter_map(|s| s.trim().parse().ok()).collect();
        }
    }
    Vec::new()
}

fn parse_camera_view_arg() -> Option<String> {
    let mut args = std::env::args().skip(1);
    while let Some(a) = args.next() {
        if a == "--camera-view" {
            return args.next();
        }
        if let Some(v) = a.strip_prefix("--camera-view=") {
            return Some(v.to_string());
        }
    }
    None
}

fn parse_auto_exit_ms_arg() -> Option<u64> {
    let mut args = std::env::args().skip(1);
    while let Some(a) = args.next() {
        if a == "--auto-exit-ms" {
            return args.next().and_then(|v| v.parse().ok());
        }
        if let Some(v) = a.strip_prefix("--auto-exit-ms=") {
            return v.parse().ok();
        }
    }
    None
}

fn parse_sync_log_arg() -> Option<PathBuf> {
    let mut args = std::env::args().skip(1);
    while let Some(a) = args.next() {
        if a == "--sync-log" {
            return args.next().map(PathBuf::from);
        }
        if let Some(v) = a.strip_prefix("--sync-log=") {
            return Some(PathBuf::from(v));
        }
    }
    None
}

fn run_gui(
    open_path: Option<PathBuf>,
    auto_plan: bool,
    seek_playback: Option<f64>,
    restmesh_demo: Option<(String, f64)>,
    rest_preflight_demo: bool,
    rest_contour_demo: bool,
    rest_adaptive_demo: bool,
    rest_global_demo: bool,
    rest_access_demo: bool,
    select_ops: Vec<usize>,
    camera_view: Option<String>,
    auto_exit_ms: Option<u64>,
    sync_log: Option<PathBuf>,
    safety_overlay: Option<String>,
    collision_overlay: Option<String>,
    auto_path_scan: bool,
    hide_restmaterial: bool,
    record_demo: Option<PathBuf>,
) -> eframe::Result<()> {
    // Primary monitor is discovered inside the binary (KScreen) — no start script.
    let primary = ui::window_prefs::primary_screen();
    let mut viewport = egui::ViewportBuilder::default()
        .with_app_id("cam-develop")
        .with_inner_size([1440.0, 900.0])
        .with_maximized(true)
        .with_title(app::build_info::APP_NAME)
        // The app bar is the title bar (client-side decoration, `ui::title_bar`).
        .with_decorations(!ui::title_bar::client_side_decorations());
    if let Some(icon) = ui::svg_icons::app_icon() {
        viewport = viewport.with_icon(icon);
    }
    if let Some(primary) = primary {
        viewport = viewport.with_position(primary.origin).with_inner_size([
            (primary.size.x - 1.0).max(800.0),
            (primary.size.y - 1.0).max(600.0),
        ]);
    }

    // KWin Wayland ignores client window positions and places new windows under the
    // pointer. Force the X11 backend (XWayland) so OuterPosition/maximize on the
    // primary output actually work. Override: CAM_DEVELOP_WAYLAND=1.
    #[cfg(target_os = "linux")]
    let force_x11 = std::env::var_os("CAM_DEVELOP_WAYLAND").is_none()
        && std::env::var_os("WAYLAND_DISPLAY").is_some();
    #[cfg(not(target_os = "linux"))]
    let force_x11 = false;

    if force_x11 {
        eprintln!(
            "cam-develop: using XWayland for primary-monitor placement (set CAM_DEVELOP_WAYLAND=1 to keep native Wayland)"
        );
    }

    // App data in the user's config folder (~/.config/cambene); files of the
    // earlier folders (cam-develop there and in ~/.local/share) are taken
    // over once.
    for f in crate::cam::tool_library::migrate_data_dir() {
        eprintln!("cam-develop: übernommen nach {}", f.display());
    }
    let options = eframe::NativeOptions {
        viewport,
        renderer: eframe::Renderer::Wgpu,
        persist_window: true,
        persistence_path: crate::cam::tool_library::settings_file(),
        centered: false,
        #[cfg(target_os = "linux")]
        event_loop_builder: force_x11.then(|| {
            Box::new(
                |builder: &mut eframe::EventLoopBuilder<eframe::UserEvent>| {
                    use winit::platform::x11::EventLoopBuilderExtX11;
                    builder.with_x11();
                },
            ) as _
        }),
        ..Default::default()
    };

    eframe::run_native(
        "cam-develop",
        options,
        Box::new(move |cc| {
            let mut app = CamApplication::new(cc);
            if auto_exit_ms.is_none() && record_demo.is_none() {
                app.enter_running(&cc.egui_ctx);
            }
            app.set_auto_plan_after_import(auto_plan);
            app.set_seek_playback_after_plan(seek_playback);
            if let Some(path) = open_path {
                app.queue_open(path);
            }
            if let Some((kind, cell)) = restmesh_demo {
                app.queue_restmesh_demo(kind, cell);
            }
            if rest_preflight_demo {
                app.queue_rest_preflight_demo();
            }
            if rest_contour_demo {
                app.queue_rest_contour_demo();
            }
            if rest_adaptive_demo {
                app.queue_rest_adaptive_demo();
            }
            if rest_global_demo {
                app.queue_rest_global_demo();
            }
            if rest_access_demo {
                app.queue_rest_access_demo();
            }
            if !select_ops.is_empty() {
                app.queue_select_ops(select_ops);
            }
            if let Some(view) = camera_view {
                app.queue_camera_view(view);
            }
            if let Some(ms) = auto_exit_ms {
                app.set_auto_exit_ms(ms);
            }
            if let Some(path) = sync_log {
                app.set_sync_log_path(path);
            }
            if let Some(spec) = safety_overlay {
                app.set_safety_overlay_visibility(&spec);
            }
            if let Some(spec) = collision_overlay {
                app.set_collision_overlay_visibility(&spec);
            }
            if auto_path_scan {
                app.queue_auto_path_scan();
            }
            if hide_restmaterial {
                app.set_hide_restmaterial(true);
            }
            if let Some(dir) = record_demo {
                app.set_record_demo(dir);
            }
            Ok(Box::new(app))
        }),
    )
}

fn parse_safety_overlay_arg() -> Option<String> {
    let mut args = std::env::args().skip(1);
    while let Some(a) = args.next() {
        if a == "--safety-overlay" {
            return args.next();
        }
        if let Some(v) = a.strip_prefix("--safety-overlay=") {
            return Some(v.to_string());
        }
    }
    None
}

fn parse_collision_overlay_arg() -> Option<String> {
    let mut args = std::env::args().skip(1);
    while let Some(a) = args.next() {
        if a == "--collision-overlay" {
            return args.next();
        }
        if let Some(v) = a.strip_prefix("--collision-overlay=") {
            return Some(v.to_string());
        }
    }
    None
}

fn parse_import_worker_args() -> Option<(PathBuf, PathBuf, f64, Option<glam::DMat4>)> {
    let mut args = std::env::args().skip(1);
    let Some(flag) = args.next() else {
        return None;
    };
    if flag != "--import-worker" {
        return None;
    }
    let step = PathBuf::from(args.next()?);
    let out = PathBuf::from(args.next()?);
    let tol: f64 = args.next().and_then(|s| s.parse().ok()).unwrap_or(0.1);
    let pose = args.next().and_then(|s| crate::cad::import_worker::parse_pose_arg(&s));
    Some((step, out, tol, pose))
}

/// `--dxf-worker <in.dxf> <out.step> <thickness>`: DXF plate child process.
fn parse_dxf_worker_args() -> Option<(PathBuf, PathBuf, f64)> {
    let mut args = std::env::args().skip(1);
    if args.next()? != "--dxf-worker" {
        return None;
    }
    let dxf = PathBuf::from(args.next()?);
    let out = PathBuf::from(args.next()?);
    let thickness = args.next()?.parse().ok()?;
    Some((dxf, out, thickness))
}

fn parse_self_test_import() -> Option<PathBuf> {
    let mut args = std::env::args().skip(1);
    while let Some(a) = args.next() {
        if a == "--self-test-import" {
            return args.next().map(PathBuf::from);
        }
    }
    None
}

fn parse_self_test_plan() -> Option<PathBuf> {
    let mut args = std::env::args().skip(1);
    while let Some(a) = args.next() {
        if a == "--self-test-plan" {
            return args.next().map(PathBuf::from);
        }
    }
    None
}

/// `--open <file>`, `--open=<file>` or the bare file, and nothing else.
fn only_open_args() -> bool {
    only_open_in(&std::env::args().skip(1).collect::<Vec<_>>())
}

fn only_open_in(args: &[String]) -> bool {
    match args {
        [open, _] => open == "--open",
        [one] => one.starts_with("--open=") || bare_file(one),
        _ => false,
    }
}

fn parse_open_arg() -> Option<PathBuf> {
    open_arg_in(&std::env::args().skip(1).collect::<Vec<_>>())
}

/// The file to open: after `--open`, or the first argument on its own (a
/// file manager and a CAD hand it over that way). Later bare arguments are
/// values of other options, never a file.
fn open_arg_in(args: &[String]) -> Option<PathBuf> {
    let mut rest = args.iter();
    while let Some(a) = rest.next() {
        if a == "--import-worker" || a == "--self-test-import" || a == "--self-test-plan" {
            return None;
        }
        if a == "--open" {
            return rest.next().map(PathBuf::from);
        }
        if let Some(path) = a.strip_prefix("--open=") {
            return Some(PathBuf::from(path));
        }
    }
    args.first().filter(|a| bare_file(a)).map(PathBuf::from)
}

fn bare_file(arg: &str) -> bool {
    !arg.is_empty() && !arg.starts_with('-')
}

#[cfg(test)]
mod open_args_tests {
    use super::*;

    fn args(list: &[&str]) -> Vec<String> {
        list.iter().map(|a| a.to_string()).collect()
    }

    #[test]
    fn a_bare_file_is_opened_like_open() {
        let file = Some(PathBuf::from("/a b/part.step"));
        for list in [&["--open", "/a b/part.step"][..], &["--open=/a b/part.step"], &["/a b/part.step"]] {
            assert_eq!(open_arg_in(&args(list)), file, "{list:?}");
            assert!(only_open_in(&args(list)), "{list:?}");
        }
        let more = args(&["/a b/part.step", "--auto-plan"]);
        assert_eq!(open_arg_in(&more), file);
        assert!(!only_open_in(&more));
    }

    #[test]
    fn values_of_other_options_are_no_file() {
        for list in [
            &[][..],
            &[""],
            &["--auto-plan"],
            &["--record-demo", "/frames"],
            &["--self-test-import", "part.step"],
            &["--import-worker", "in.step", "out"],
        ] {
            assert_eq!(open_arg_in(&args(list)), None, "{list:?}");
            assert!(!only_open_in(&args(list)), "{list:?}");
        }
        // As the open window starts it: not handed back.
        let own = args(&["--open", "part.step", app::running::NEW_WINDOW]);
        assert_eq!(open_arg_in(&own), Some(PathBuf::from("part.step")));
        assert!(!only_open_in(&own));
        let both = args(&["old.step", "--open", "new.step"]);
        assert_eq!(open_arg_in(&both), Some(PathBuf::from("new.step")));
    }
}

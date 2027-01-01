//! Export vs. collision authority (Phase 14.28) — the real export command is
//! run with a path that must not leave the program. A `control_*` test proves
//! the set-up itself can export, so a missing file means "refused".
//!
//! `#[ignore]`d tests state the required behaviour and fail today (known gaps);
//! run them with `--ignored`. Paths are placed directly, without the generator's
//! own guards.

use crate::app::commands::{self, CommandCtx, FileDialogs};
use crate::app::state::AppState;
use crate::cad::kernel::OcctKernel;
use crate::cad::step_importer::StepImporter;
use crate::cam::collision_diagnostic::CollisionCheckStatus;
use crate::cam::operations::OperationKind;
use crate::cam::stock::StockBox;
use crate::cam::tool::CuttingToolSpec;
use crate::cam::tool_assembly_cad::attach_verified_cad_cylinder_assembly;
use crate::cam::tool_library::ToolLibrary;
use crate::cam::toolpath::{MotionType, Toolpath, ToolpathPoint};
use crate::geometry::bounding_box::Aabb;
use crate::scene::object_id::{ToolId, ToolpathId};
use eframe::egui;
use glam::dvec3;
use std::path::{Path, PathBuf};

const GALLERY: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/testdata/feature_gallery.step");
const R: MotionType = MotionType::Rapid;
const F: MotionType = MotionType::Feed;

struct SaveTo(PathBuf);

impl FileDialogs for SaveTo {
    fn pick_step(&mut self) -> Option<PathBuf> {
        None
    }
    fn pick_toolpath(&mut self) -> Option<PathBuf> {
        None
    }
    fn save_toolpath(&mut self) -> Option<PathBuf> {
        Some(self.0.clone())
    }
    fn save_collision_report(&mut self) -> Option<PathBuf> {
        None
    }
    fn pick_project(&mut self) -> Option<PathBuf> {
        None
    }
    fn save_project(&mut self) -> Option<PathBuf> {
        None
    }
}

fn gallery_state() -> AppState {
    let (doc, scene) = StepImporter::new(OcctKernel::new())
        .import(Path::new(GALLERY), 0.2)
        .expect("import gallery");
    let mut s = AppState::new();
    s.cam.tool_library = ToolLibrary::default();
    s.scene = scene;
    s.document = Some(doc);
    s
}

/// End mills below Ø10 leave the table (no helix boring of the Ø10 bore).
fn no_small_mills(s: &mut AppState) {
    use crate::cam::tool::ToolKind;
    s.cam
        .tool_library
        .tools
        .retain(|t| !(matches!(t.kind, ToolKind::EndMill | ToolKind::BullNose) && t.diameter < 10.0));
}

/// The body of the document in the scene as a closed 1 mm block far below the
/// stock.
fn part_out_of_the_way(s: &mut AppState) {
    use crate::scene::object::{ObjectKind, SceneObject};
    use crate::scene::object_id::{CadObjectId, MeshId};
    let (a, b) = (dvec3(50.0, 50.0, -200.0), dvec3(51.0, 51.0, -199.0));
    let c = |i: usize| dvec3([a.x, b.x][i & 1], [a.y, b.y][i >> 1 & 1], [a.z, b.z][i >> 2]);
    let quads = [[0u32, 2, 3, 1], [4, 5, 7, 6], [0, 1, 5, 4], [2, 6, 7, 3], [0, 4, 6, 2], [1, 3, 7, 5]];
    for (i, body) in s.document.as_mut().unwrap().bodies.iter_mut().enumerate() {
        let mesh = crate::cad::geometry::RenderMeshData {
            id: MeshId(990_000 + i as u64),
            cad_body_id: body.id,
            cad_face_id: None,
            vertices: (0..8).map(c).collect(),
            normals: vec![glam::DVec3::Z; 8],
            indices: quads.iter().flat_map(|q| [q[0], q[1], q[2], q[0], q[2], q[3]]).collect(),
        };
        let calc = crate::cad::calc_mesh::CalcMesh { vertices: mesh.vertices.clone(), indices: mesh.indices.clone(), faces: Vec::new(), sheets: Vec::new() };
        body.occt_shape.set_calc_mesh(Ok(std::sync::Arc::new(calc)));
        let object = SceneObject::new(CadObjectId(990_000 + i as u64), "part", ObjectKind::Workpiece).with_cad_body(body.id).with_mesh(mesh.id);
        s.scene.render_meshes.insert(mesh.id, mesh);
        s.scene.add(object).unwrap();
    }
}

/// Stock (0,0,0)–(100,100,30), table under it, two jaws on ±X, end mill Ø6
/// (flute 40, exact assembly CAD) and one facing operation owning `pts`.
fn state_with_path(pts: &[(MotionType, f64, f64, f64)]) -> AppState {
    let mut s = gallery_state();
    let doc = s.document.as_mut().unwrap();
    s.cam_engine.run_recognition(doc).unwrap();
    // The part is not in the scene (the test stock does not enclose it).
    s.scene = AppState::new().scene;
    let stock = StockBox::from_aabb(
        Aabb {
            min: dvec3(0.0, 0.0, 0.0),
            max: dvec3(100.0, 100.0, 30.0),
        },
        0.0,
    );
    s.cam.set_stock_box(&mut s.scene, stock).unwrap();
    s.cam.add_machine_table(&mut s.scene).unwrap();
    s.cam.add_fixtures(&mut s.scene).unwrap();

    // Wide machine limits (machine data, on the table): only the collision
    // question may decide.
    s.cam.tool_library.machine.work_envelope = Some(crate::cam::tool_library::WorkEnvelope {
        x_min: -500.0,
        x_max: 500.0,
        y_min: -500.0,
        y_max: 500.0,
        z_min: 0.0,
        z_max: 1000.0,
    });
    s.cam.sync_work_envelope();

    let dir = std::env::temp_dir().join("cam_export_collision_tools");
    std::fs::create_dir_all(&dir).unwrap();
    let mut tool = CuttingToolSpec::end_mill(ToolId(9_101), "EM6 exakt", 6.0);
    tool.flute_length = 40.0;
    tool.overall_length = 80.0;
    attach_verified_cad_cylinder_assembly(&mut tool, &dir).unwrap();
    s.cam.tools.insert(tool.id, tool.clone());
    s.cam.active_tool = Some(tool.id);

    let feature = s.cam_engine.features[0].id;
    let op = s
        .cam_engine
        .add_operation(feature, OperationKind::FaceMilling, None, None);
    let tid = ToolpathId(9_100);
    let op = s.cam_engine.operation_mut(op).unwrap();
    op.tool_id = Some(tool.id);
    op.setup_id = None;
    op.approach = glam::DVec3::Z;
    op.toolpath_id = Some(tid);
    let points = pts
        .iter()
        .map(|&(m, x, y, z)| {
            let p = ToolpathPoint::xyz(dvec3(x, y, z), m);
            if m == F {
                p.with_rates(Some(200.0), Some(4000.0))
            } else {
                p
            }
        })
        .collect();
    s.cam
        .add_toolpath(Toolpath::new(tid, "Test", points), &mut s.scene)
        .unwrap();
    // As the generation notes it: made from the features as they are.
    s.cam.path_features = Some(crate::cam::session::parked::feature_keys(&s.cam_engine));
    // Nothing is released without a part to check against: a small block in
    // place of the part, below the stock, where no path of these tests goes.
    part_out_of_the_way(&mut s);
    s.cam.confirm_clamping(None, &s.scene).unwrap();
    s
}

/// Catalogue tool (no CAD) with a holder instead of the exact test assembly.
fn use_mounted_tool(s: &mut AppState) {
    use crate::cam::tool::{HolderSegment, ToolMount};
    let t = s.cam.tools.get_mut(&ToolId(9_101)).unwrap();
    t.assembly_cad = None;
    t.mount = Some(ToolMount {
        holder: "ER16".into(),
        stickout: 50.0,
        shank_diameter: 6.0,
        segments: vec![HolderSegment {
            height: 35.0,
            lower_diameter: 22.0,
            upper_diameter: 36.0,
        }],
    });
}

#[test]
fn holder_data_do_not_block_export() {
    // Holder data (checking them is the user's responsibility) or changed
    // holder data: no block.
    let mut s = state_with_path(HARMLESS);
    use_mounted_tool(&mut s);
    assert!(export(&mut s), "{}", s.status);
    type Tool = CuttingToolSpec;
    let changes: [(&str, fn(&mut Tool)); 3] = [
        ("stickout", |t| t.mount.as_mut().unwrap().stickout += 0.1),
        ("shank", |t| t.mount.as_mut().unwrap().shank_diameter += 0.1),
        ("holder", |t| t.mount.as_mut().unwrap().segments[0].upper_diameter += 0.1),
    ];
    for (what, change) in changes {
        use_mounted_tool(&mut s);
        let keep = s.cam.tools[&ToolId(9_101)].clone();
        change(s.cam.tools.get_mut(&ToolId(9_101)).unwrap());
        assert!(export(&mut s), "{what} changed: {}", s.status);
        s.cam.tools.insert(keep.id, keep);
    }
}

#[test]
fn clamping_confirmation_does_not_block_export() {
    // Fixtures unconfirmed, moved after the confirmation or none at all: the
    // user's responsibility — no block. What is there is still checked.
    let mut s = state_with_path(HARMLESS);
    s.cam.revoke_clamping(None);
    assert!(export(&mut s), "{}", s.status);
    let oid = s.cam.fixture_object_ids()[0];
    let obj = s.scene.get_mut(oid).unwrap();
    let mut bb = obj.bounding_box.unwrap();
    bb.min.x -= 1.0;
    obj.bounding_box = Some(bb);
    assert!(export(&mut s), "{}", s.status);
    let mut s = state_with_path(HARMLESS);
    s.cam.clear_machine(&mut s.scene);
    s.cam.add_machine_table(&mut s.scene).unwrap();
    assert!(export(&mut s), "{}", s.status);
    let mut s = state_with_path(FEED_THROUGH_JAW);
    s.cam.revoke_clamping(None);
    assert!(!export(&mut s), "cut through an unconfirmed jaw was exported");
}

/// Confirmed clamping does not hide a collision.
#[test]
fn confirmed_clamping_still_checks_collisions() {
    let mut s = state_with_path(FEED_THROUGH_JAW);
    use_mounted_tool(&mut s);
    assert!(!export(&mut s));
}

#[test]
fn confirmation_dates_are_written_and_survive_the_project() {
    let mut s = state_with_path(HARMLESS);
    use_mounted_tool(&mut s);
    let dir = tempfile::tempdir().unwrap();
    let out = dir.path().join("out.nc");
    let mut d = SaveTo(out.clone());
    commands::run("export.world", &mut s, &mut CommandCtx::new(&mut d, false));
    let text = std::fs::read_to_string(&out).expect("exported");
    let today = crate::cam::confirmation::today_utc();
    let lines: Vec<_> = text
        .lines()
        .filter(|l| l.starts_with('(') && l.contains(&today))
        .collect();
    eprintln!("{}", text.lines().take(8).collect::<Vec<_>>().join("\n"));
    assert_eq!(lines.len(), 2, "two jaws: {lines:?}");
    assert!(lines.iter().all(|l| l.is_ascii() && l.matches('(').count() == 1));

    let json = serde_json::to_string(&s.cam.to_project(None, &s.scene)).unwrap();
    let project = serde_json::from_str(&json).unwrap();
    s.cam.apply_project(&mut s.scene, &project).unwrap();
    assert!(s.cam.confirmed_clamping(None, &s.scene).is_some());
}

/// Runs "NC exportieren (Welt)"; `true` = a file was written.
fn export(s: &mut AppState) -> bool {
    let dir = tempfile::tempdir().unwrap();
    let out = dir.path().join("out.nc");
    let mut d = SaveTo(out.clone());
    let mut ctx = CommandCtx::new(&mut d, false);
    commands::run("export.world", s, &mut ctx);
    eprintln!("export: {}", s.status);
    out.exists()
}

/// LinuxCNC: a program saved with another ending than .ngc is written, and
/// a notice says the control may not open it (Probe Basic, 2026-12-24).
#[test]
fn another_ending_than_ngc_is_warned_about() {
    let mut s = state_with_path(HARMLESS);
    let dir = tempfile::tempdir().unwrap();
    for command in ["export.world", "export.program"] {
        for (name, warned) in [("teil.ngc", false), ("teil.nc", true)] {
            (s.error, s.error_title, s.show_error_modal) = (None, None, false);
            let out = dir.path().join(command).with_extension("").join(name);
            std::fs::create_dir_all(out.parent().unwrap()).unwrap();
            let mut d = SaveTo(out.clone());
            commands::run(command, &mut s, &mut CommandCtx::new(&mut d, false));
            assert!(out.exists(), "{command} {name}: {}", s.status);
            let told = s.error.as_deref().is_some_and(|e| e.contains("„teil.nc“"));
            assert_eq!((told, s.show_error_modal), (warned, warned), "{command} {name}: {:?}", s.error);
        }
    }
}

fn collision_check(s: &mut AppState) -> CollisionCheckStatus {
    s.cam.scan_active_path_collisions(Some(&s.cam_engine), &s.scene, false).unwrap();
    eprintln!("check: {}", s.cam.collision_diagnostic.source_summary);
    s.cam.collision_diagnostic.check_status
}

/// Rapid straight down into full stock.
const RAPID_INTO_STOCK: &[(MotionType, f64, f64, f64)] =
    &[(R, 50.0, 50.0, 60.0), (R, 50.0, 50.0, 10.0), (R, 50.0, 50.0, 60.0)];
/// Feed 5 mm into the machine table (table top = stock bottom = 0).
const FEED_INTO_TABLE: &[(MotionType, f64, f64, f64)] =
    &[(R, 50.0, 50.0, 60.0), (R, 50.0, 50.0, 31.0), (F, 50.0, 50.0, -5.0), (R, 50.0, 50.0, 60.0)];
/// Flat cut 1 mm below the stock top, entered from outside (−Y).
const HARMLESS: &[(MotionType, f64, f64, f64)] = &[
    (R, 50.0, -20.0, 60.0),
    (R, 50.0, -20.0, 29.0),
    (F, 50.0, 120.0, 29.0),
    (R, 50.0, 120.0, 60.0),
];
/// Feed through the left jaw.
const FEED_THROUGH_JAW: &[(MotionType, f64, f64, f64)] = &[
    (R, -4.0, 50.0, 60.0),
    (F, -4.0, 50.0, 5.0),
    (F, -4.0, 60.0, 5.0),
];

#[test]
fn control_harmless_path_is_exported() {
    let mut s = state_with_path(HARMLESS);
    assert!(export(&mut s), "{}", s.status);
}

/// Torusfräser (accepted 2026-12-07): with its corner modelled in the
/// material removal a bull nose path is exported (it was refused as
/// „profile unsupported“), and the checks still refuse it into the table.
#[test]
fn bull_nose_path_is_exported_and_checked() {
    let bull = |s: &mut AppState| {
        let t = s.cam.tools.get_mut(&ToolId(9_101)).unwrap();
        t.corner_radius = 1.0;
        assert_eq!(t.kind.normalize(t.corner_radius), crate::cam::tool::ToolKind::BullNose);
    };
    let mut s = state_with_path(HARMLESS);
    bull(&mut s);
    assert!(export(&mut s), "{}", s.status);
    let mut s = state_with_path(FEED_INTO_TABLE);
    bull(&mut s);
    assert_eq!(collision_check(&mut s), CollisionCheckStatus::CheckedWithFindings);
    assert!(!export(&mut s), "bull nose into the table was exported");
}

/// Befund 1 — a collision found by 14.28 blocks the export.
#[test]
fn found_collision_blocks_export() {
    let mut s = state_with_path(RAPID_INTO_STOCK);
    assert_eq!(
        collision_check(&mut s),
        CollisionCheckStatus::CheckedWithFindings
    );
    assert!(!export(&mut s), "exported despite a confirmed collision");
}

/// Befund 1/2 — a rapid through stock is refused without running the check first.
#[test]
fn rapid_through_stock_blocks_export() {
    let mut s = state_with_path(RAPID_INTO_STOCK);
    assert!(!export(&mut s), "rapid through full stock was exported");
}

/// Cutting edge into the machine table is refused.
#[test]
fn cutting_into_table_blocks_export() {
    let mut s = state_with_path(FEED_INTO_TABLE);
    assert_eq!(
        collision_check(&mut s),
        CollisionCheckStatus::CheckedWithFindings
    );
    assert!(!export(&mut s), "5 mm feed into the table was exported");
}

#[test]
fn control_jaw_collision_is_found_and_not_exported() {
    let mut s = state_with_path(FEED_THROUGH_JAW);
    assert_eq!(
        collision_check(&mut s),
        CollisionCheckStatus::CheckedWithFindings
    );
    assert!(!export(&mut s));
}

/// Cutting through to the stock bottom touches the table top: still allowed.
#[test]
fn control_cut_to_table_top_is_exported() {
    let mut s = state_with_path(&[
        (R, 50.0, -20.0, 60.0),
        (R, 50.0, -20.0, 0.0),
        (F, 50.0, 120.0, 0.0),
        (R, 50.0, 120.0, 60.0),
    ]);
    assert!(export(&mut s), "{}", s.status);
}

/// Befund 3 — hiding the fixtures must not change the collision check.
#[test]
fn hidden_fixtures_are_still_checked() {
    let jaw_found = |s: &AppState| {
        s.cam
            .collision_diagnostic
            .items
            .iter()
            .any(|i| i.message.contains("Spannmittel"))
    };
    let mut s = state_with_path(FEED_THROUGH_JAW);
    collision_check(&mut s);
    assert!(jaw_found(&s), "control: {:?}", s.cam.collision_diagnostic.items);
    s.cam.show_fixtures = false;
    collision_check(&mut s);
    assert!(jaw_found(&s), "jaw collision vanished with hidden fixtures");
}

/// Befund 3 — hiding the table must not change the collision check.
#[test]
fn hidden_table_is_still_checked() {
    let table_found = |s: &AppState| {
        s.cam
            .collision_diagnostic
            .items
            .iter()
            .any(|i| i.message.contains("Maschinentisch"))
    };
    let mut s = state_with_path(FEED_INTO_TABLE);
    collision_check(&mut s);
    assert!(table_found(&s), "control: {:?}", s.cam.collision_diagnostic.items);
    s.cam.show_machine_table = false;
    collision_check(&mut s);
    assert!(table_found(&s), "table collision vanished with hidden table");
}

/// Hiding the tool holder must not change the collision check.
#[test]
fn hidden_holder_is_still_checked() {
    let mut s = state_with_path(HARMLESS);
    let events = |s: &mut AppState| {
        collision_check(s);
        let r = s.cam.last_path_scan.as_ref().unwrap();
        r.hits.iter().filter(|h| h.holder_involved).count()
    };
    // A fixture high above the path, in reach of the holder only.
    // (Box only: the checks take a fixture's displayed mesh, so it goes.)
    let oid = s.cam.fixture_object_ids()[0];
    let o = s.scene.get_mut(oid).unwrap();
    o.bounding_box = Some(Aabb {
        min: dvec3(40.0, 40.0, 29.0 + 60.0),
        max: dvec3(60.0, 60.0, 29.0 + 75.0),
    });
    o.mesh_id = None;
    let shown = events(&mut s);
    assert!(shown > 0, "control: holder hit expected");
    s.cam.show_tool_holder = false;
    assert_eq!(events(&mut s), shown, "holder hit vanished when hidden");
}

/// Befund 3 — pocket generation refuses a fixture in the way, shown or hidden.
#[test]
fn hidden_fixture_over_pockets_still_blocks_pocket_paths() {
    let pocket_paths = |fixture: bool, shown: bool| -> usize {
        let mut s = gallery_state();
        let doc = s.document.as_mut().unwrap();
        s.cam_engine.run_recognition(doc).unwrap();
        let bounds = doc.bounding_box;
        s.cam
            .run_gui_plan_pipeline(&mut s.cam_engine, &mut s.scene, bounds, true)
            .unwrap();
        s.cam.add_fixtures(&mut s.scene).unwrap();
        if fixture {
            // One jaw covers the whole part.
            let bb = s.cam.stock.as_ref().unwrap().aabb;
            let oid = s.cam.fixture_object_ids()[0];
            let o = s.scene.get_mut(oid).unwrap();
            o.bounding_box = Some(bb);
            o.mesh_id = None;
        }
        s.cam.show_fixtures = shown;
        s.cam
            .generate_planned_toolpaths(&mut s.cam_engine, &mut s.scene)
            .unwrap();
        s.cam_engine
            .operations
            .iter()
            .filter(|o| o.kind == OperationKind::PocketMilling && o.toolpath_id.is_some())
            .count()
    };
    let free = pocket_paths(false, true);
    let shown = pocket_paths(true, true);
    let hidden = pocket_paths(true, false);
    eprintln!("pocket paths: free {free}, fixture shown {shown}, hidden {hidden}");
    assert!(free > 0 && shown == 0, "control: free {free}, shown {shown}");
    assert_eq!(hidden, 0, "pocket paths accepted through a hidden fixture");
}

/// Measurement for the planned export rule (no assertion): how many accepted
/// gallery paths have rapids whose cutting edge meets material, judged by
/// (a) the full stock box (14.28 as is) and (b) the rest material before the
/// path (`RestVolume3D`, cells shrunk by one half diagonal).
#[test]
#[ignore = "measurement"]
fn measure_rapid_rule_on_gallery() {
    use crate::cam::rest_volume3d::RestVolume3D;
    let mut s = gallery_state();
    let doc = s.document.as_mut().unwrap();
    s.cam_engine.run_recognition(doc).unwrap();
    let bounds = doc.bounding_box;
    s.cam
        .run_gui_plan_pipeline(&mut s.cam_engine, &mut s.scene, bounds, true)
        .unwrap();
    let stock = s.cam.stock.clone().unwrap();
    let mut vol = RestVolume3D::from_stock_ex(
        &stock,
        s.cam.rest3d_max_cell_mm,
        s.cam.rest3d_max_cells_per_axis,
    );
    eprintln!("cell {:?}", vol.cell_size());
    let (mut n, mut box_hit, mut rest_hit, mut rest_centre) = (0, 0, 0, 0);
    for oid in s.cam_engine.operation_order.clone() {
        let op = s.cam_engine.operation(oid).unwrap().clone();
        let Some(tid) = op.toolpath_id else { continue };
        let Some(tp) = s.cam.toolpaths.get(&tid) else { continue };
        let tool = s.cam.tools[&op.tool_id.unwrap()].clone();
        let axis = op.approach.normalize();
        let r = tool.diameter * 0.5;
        let half = 0.5 * vol.cell_diag();
        let (mut b, mut m, mut c) = (None, None, None);
        let profile = crate::cam::heightfield::RemovalProfile::from_tool(&tool);
        let total = tp.total_length().max(1e-12);
        let (mut walked, mut applied) = (0.0, 0.0);
        // Material state just before each rapid: own earlier cuts included.
        let mut live = vol.clone();
        for w in tp.points.windows(2) {
            let start = walked;
            walked += (w[1].position - w[0].position).length();
            if w[1].motion != R {
                continue;
            }
            if start > applied {
                live.apply_toolpath_range(
                    tp, applied / total, start / total, r, axis, profile, tool.flute_length,
                );
                applied = start;
            }
            let (p0, p1) = (w[0].position, w[1].position);
            let k = ((p1 - p0).length() / 0.5).ceil().max(1.0) as usize;
            for i in 0..=k {
                let tip = p0.lerp(p1, i as f64 / k as f64);
                let top = tip + axis * tool.flute_length;
                let q = Aabb {
                    min: tip.min(top) - r,
                    max: tip.max(top) + r,
                };
                if b.is_none()
                    && crate::cam::collision::cylinder_hits_aabb(
                        tip, axis, tool.flute_length, r, &stock.aabb,
                    )
                {
                    b = Some(tip);
                }
                if m.is_some() && c.is_some() {
                    continue;
                }
                live.for_each_overlapping_cell(&q, |ix, iy, iz, occ| {
                    if !occ {
                        return;
                    }
                    let d = live.cell_center(ix, iy, iz) - tip;
                    let t = d.dot(axis);
                    let rad = (d - axis * t).length();
                    if t > 0.0 && t < tool.flute_length && rad < r {
                        c.get_or_insert(tip);
                        if t > half && rad < r - half {
                            m.get_or_insert(tip);
                        }
                    }
                });
            }
        }
        n += 1;
        box_hit += b.is_some() as usize;
        rest_hit += m.is_some() as usize;
        rest_centre += c.is_some() as usize;
        eprintln!(
            "MEAS {:28} Ø{:5.1} axis {:?} box {} centre {} core {} {:?}",
            op.name, tool.diameter, axis, b.is_some(), c.is_some(), m.is_some(), m.or(c)
        );
        vol.apply_toolpath_append(tp, 1.0, r, axis, profile, tool.flute_length);
    }
    eprintln!("MEAS total {n}: box {box_hit}, rest centre {rest_centre}, rest core {rest_hit}");
}

/// Accepted 2026-12-06: the envelope is machine data (Setup → Arbeitsraum),
/// on the table: it limits the tip — a tool next to the border is not a
/// violation …
fn machine_envelope_y_from(s: &mut AppState, y_min: f64) {
    let c = s.cam.table_aabb().center();
    s.cam.tool_library.machine.work_envelope = Some(crate::cam::tool_library::WorkEnvelope {
        x_min: -500.0,
        x_max: 500.0,
        y_min: y_min - c.y,
        y_max: 500.0,
        z_min: 0.0,
        z_max: 1000.0,
    });
    s.cam.sync_work_envelope();
}

#[test]
fn machine_envelope_allows_tool_next_to_border() {
    let mut s = state_with_path(&[
        (R, 50.0, -20.0, 45.0),
        (R, 50.0, -20.0, 29.0),
        (F, 50.0, 120.0, 29.0),
        (R, 50.0, 120.0, 45.0),
    ]);
    machine_envelope_y_from(&mut s, -20.0);
    assert!(export(&mut s), "{}", s.status);
}

/// … but a tip beyond it is.
#[test]
fn machine_envelope_still_refuses_tip_outside() {
    let mut s = state_with_path(&[
        (R, 50.0, -21.0, 45.0),
        (R, 50.0, -21.0, 29.0),
        (F, 50.0, 120.0, 29.0),
        (R, 50.0, 120.0, 45.0),
    ]);
    machine_envelope_y_from(&mut s, -20.0);
    assert!(!export(&mut s), "{}", s.status);
    assert!(s.status.contains("Arbeitsraum"), "{}", s.status);
}

/// The envelope does not depend on the stock: another stock size leaves it,
/// only the table top (stock bottom) carries its floor. Not entered: no
/// envelope, the export says so.
#[test]
fn machine_envelope_independent_of_the_stock() {
    let mut s = state_with_path(HARMLESS);
    let before = s.cam.work_envelope.expect("entered");
    let mut stock = s.cam.stock.clone().unwrap();
    stock.aabb.max += dvec3(30.0, 30.0, 0.0);
    stock.aabb.min -= dvec3(30.0, 30.0, 0.0);
    s.cam.set_stock_box(&mut s.scene, stock).unwrap();
    assert_eq!(s.cam.work_envelope, Some(before));
    // Round trip of the machine data.
    let lib: ToolLibrary = serde_json::from_str(&serde_json::to_string(&s.cam.tool_library).unwrap()).unwrap();
    assert_eq!(lib.machine.work_envelope, s.cam.tool_library.machine.work_envelope);
    // Not entered.
    s.cam.tool_library.machine.work_envelope = None;
    s.cam.sync_work_envelope();
    assert!(s.cam.work_envelope.is_none());
    assert!(export(&mut s), "{}", s.status);
    assert!(s.status.contains("Arbeitsraum nicht eingetragen"), "{}", s.status);
}

/// Retract out of the path's own cut: free, although inside the stock box.
#[test]
fn rapid_in_own_cut_is_exported() {
    let mut s = state_with_path(&[
        (R, 50.0, -20.0, 60.0),
        (R, 50.0, -20.0, 20.0),
        (F, 50.0, 50.0, 20.0),
        (R, 50.0, 50.0, 60.0),
    ]);
    assert!(export(&mut s), "{}", s.status);
}

/// Rapid sideways out of the own slot into material.
#[test]
fn rapid_leaving_own_cut_sideways_blocks_export() {
    let mut s = state_with_path(&[
        (R, 50.0, -20.0, 60.0),
        (R, 50.0, -20.0, 20.0),
        (F, 50.0, 50.0, 20.0),
        (R, 70.0, 50.0, 20.0),
        (R, 70.0, 50.0, 60.0),
    ]);
    assert!(!export(&mut s), "{}", s.status);
}

/// An outdated path must not leave the program.
#[test]
fn outdated_path_blocks_export() {
    let mut s = state_with_path(HARMLESS);
    let id = s.cam_engine.operations.last().unwrap().id;
    s.cam.outdated_ops.insert(id);
    assert!(!export(&mut s), "{}", s.status);
}

/// A cutter thinner than a cell: rapid into material is found, the retract out
/// of its own hole is free.
#[test]
fn thin_tool_rapid_is_judged() {
    use crate::cam::rest_motion_check::RestMotionState;
    use crate::cam::rest_volume3d::RestVolume3D;
    let stock = StockBox::from_aabb(
        Aabb {
            min: dvec3(0.0, 0.0, 0.0),
            max: dvec3(100.0, 100.0, 30.0),
        },
        0.0,
    );
    let mut tool = CuttingToolSpec::end_mill(ToolId(1), "EM0.6", 0.6);
    tool.flute_length = 12.0;
    tool.overall_length = 40.0;
    for (x, y) in [(50.0, 50.0), (50.3, 49.1), (51.0, 51.0)] {
        for (mid, want) in [(R, true), (F, false)] {
            let path = Toolpath::new(
                ToolpathId(1),
                "t",
                [(R, 60.0), (R, 31.0), (mid, 22.0), (R, 60.0)]
                    .map(|(m, z)| ToolpathPoint::xyz(dvec3(x, y, z), m))
                    .to_vec(),
            );
            let mut st = RestMotionState::new(RestVolume3D::from_stock_ex(&stock, 2.0, 128));
            let r = st.check_path(&path, &tool, glam::DVec3::Z);
            assert_eq!(r.is_rejecting(), want, "({x},{y}) {mid:?}: {}", r.message);
        }
    }
}

/// The real holder counts in the motion check: short stickout in a deep slot
/// hits, a long one does not.
#[test]
fn mounted_holder_is_checked_against_rest_material() {
    use crate::cam::rest_motion_check::RestMotionState;
    use crate::cam::rest_volume3d::RestVolume3D;
    use crate::cam::tool::{HolderSegment, ToolMount};
    let stock = StockBox::from_aabb(
        Aabb {
            min: dvec3(0.0, 0.0, 0.0),
            max: dvec3(100.0, 100.0, 30.0),
        },
        0.0,
    );
    let path = Toolpath::new(
        ToolpathId(1),
        "t",
        // Two levels: the cut never exceeds the flute length.
        [
            (R, -20.0, 60.0),
            (R, -20.0, 20.0),
            (F, 50.0, 20.0),
            (R, 50.0, 60.0),
            (R, -20.0, 60.0),
            (R, -20.0, 10.0),
            (F, 50.0, 10.0),
            (R, 50.0, 60.0),
        ]
            .map(|(m, y, z)| ToolpathPoint::xyz(dvec3(50.0, y, z), m))
            .to_vec(),
    );
    for (stickout, want) in [(18.0, true), (30.0, false)] {
        let mut tool = CuttingToolSpec::end_mill(ToolId(1), "EM6", 6.0);
        tool.flute_length = 15.0;
        tool.overall_length = 80.0;
        tool.mount = Some(ToolMount {
            holder: "H".into(),
            stickout,
            shank_diameter: 6.0,
            segments: vec![HolderSegment {
                height: 35.0,
                lower_diameter: 22.0,
                upper_diameter: 36.0,
            }],
        });
        let mut st = RestMotionState::new(RestVolume3D::from_stock_ex(&stock, 2.0, 128));
        let r = st.check_path(&path, &tool, glam::DVec3::Z);
        assert_eq!(r.is_rejecting(), want, "stickout {stickout}: {}", r.message);
        if want {
            assert!(r.message.contains("Halter"), "{}", r.message);
        }
    }
}

/// Catalog holders count in the motion check like any other: the ER20 nut
/// of a direct spindle and an SK40 ER32 chuck hit the slot wall with a
/// short stickout, not with a long one.
#[test]
fn catalog_holder_is_checked_against_rest_material() {
    use crate::cam::holder_catalog::SpindleMount;
    use crate::cam::rest_motion_check::RestMotionState;
    use crate::cam::rest_volume3d::RestVolume3D;
    use crate::cam::tool::ToolMount;
    let stock = StockBox::from_aabb(
        Aabb {
            min: dvec3(0.0, 0.0, 0.0),
            max: dvec3(100.0, 100.0, 30.0),
        },
        0.0,
    );
    let path = Toolpath::new(
        ToolpathId(1),
        "t",
        [
            (R, -20.0, 60.0),
            (R, -20.0, 20.0),
            (F, 50.0, 20.0),
            (R, 50.0, 60.0),
            (R, -20.0, 60.0),
            (R, -20.0, 10.0),
            (F, 50.0, 10.0),
            (R, 50.0, 60.0),
        ]
        .map(|(m, y, z)| ToolpathPoint::xyz(dvec3(50.0, y, z), m))
        .to_vec(),
    );
    for (mount, holder) in [(SpindleMount::DirectEr20, "Spindel ER20 (Spannmutter)"), (SpindleMount::Sk40, "SK40 ER32 A70")] {
        let mut lib = crate::cam::tool_library::ToolLibrary::default();
        lib.machine.spindle_mount = mount;
        let segments = lib.holder(holder).expect(holder).segments;
        for (stickout, want) in [(18.0, true), (30.0, false)] {
            let mut tool = CuttingToolSpec::end_mill(ToolId(1), "EM6", 6.0);
            tool.flute_length = 15.0;
            tool.overall_length = 80.0;
            tool.mount = Some(ToolMount {
                holder: holder.into(),
                stickout,
                shank_diameter: 6.0,
                segments: segments.clone(),
            });
            let mut st = RestMotionState::new(RestVolume3D::from_stock_ex(&stock, 2.0, 128));
            let r = st.check_path(&path, &tool, glam::DVec3::Z);
            assert_eq!(r.is_rejecting(), want, "{holder} stickout {stickout}: {}", r.message);
        }
    }
}

/// Measurement: gallery planned with real holders (shortest possible and roomy
/// stickout); motion check per path. Tools are assumptions, not the user's.
#[test]
#[ignore = "measurement"]
fn measure_gallery_real_holders() {
    let holder = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("appdata/tools/holder.json");
    for (label, extra, name) in [("none", 0.0, ""), ("ER16 +2", 2.0, "ER16"), ("ER16 +15", 15.0, "ER16"), ("SK40 +2", 2.0, "SK40"), ("SK40 +15", 15.0, "SK40")] {
        let mut s = gallery_state();
        let lib = &mut s.cam.tool_library;
        lib.import_fusion_holders_json(&holder).unwrap();
        if !name.is_empty() {
            let h = lib.holders.iter().find(|h| h.name.contains(name)).unwrap().name.clone();
            for t in &mut lib.tools {
                t.holder = h.clone();
                t.shank_diameter = t.diameter;
                t.stickout = t.shoulder_length.max(t.flute_length).max(t.diameter) + extra;
                t.overall_length = t.overall_length.max(t.stickout + 30.0);
            }
        }
        let n = s.cam.tool_library.tools.len();
        s.cam.sync_tools_from_library(&mut s.scene).unwrap();
        let mounted = s.cam.tools.values().filter(|t| t.mount.is_some()).count();
        let doc = s.document.as_mut().unwrap();
        s.cam_engine.run_recognition(doc).unwrap();
        let bounds = doc.bounding_box;
        s.cam
            .run_gui_plan_pipeline(&mut s.cam_engine, &mut s.scene, bounds, true)
            .unwrap();
        s.cam.add_machine_table(&mut s.scene).unwrap();
        s.cam.add_fixtures(&mut s.scene).unwrap();
        let (mut paths, mut ok, mut files) = (0, 0, 0);
        for op in s.cam_engine.operations.clone() {
            if op.toolpath_id.is_some() {
                let setup = op.setup_id.and_then(|i| s.cam_engine.setup(i)).cloned();
                s.cam.confirm_clamping(setup.as_ref(), &s.scene).unwrap();
                s.cam.active_toolpath = op.toolpath_id;
                s.cam.active_tool = op.tool_id;
                files += export(&mut s) as usize;
            }
            let Some(tp) = op.toolpath_id.and_then(|t| s.cam.toolpaths.get(&t)) else {
                eprintln!("HOL {label} no path {} {:?}", op.name, op.strategy_notes.last());
                continue;
            };
            paths += 1;
            let tool = &s.cam.tools[&op.tool_id.unwrap()];
            match s.cam.assert_export_motion_safe(&s.cam_engine, tp, tool, op.approach.normalize(), &s.scene) {
                Ok(()) => ok += 1,
                Err(e) => eprintln!("HOL {label} {} D{} mount {:?}: {e}", op.name, tool.diameter, tool.mount.as_ref().map(|m| m.stickout)),
            }
        }
        eprintln!("HOL {label}: mounted {mounted}/{n}, paths {paths}, motion ok {ok}, exported {files}");
    }
}

/// Only the checked tool may appear in the file.
#[test]
fn foreign_tool_in_path_blocks_export() {
    for (from, t, want) in [(0, 100, false), (2, 100, false), (0, 7, true)] {
        let mut s = state_with_path(HARMLESS);
        s.cam.tools.get_mut(&ToolId(9_101)).unwrap().pocket = Some(7);
        let tp = s.cam.toolpaths.get_mut(&ToolpathId(9_100)).unwrap();
        for p in tp.points.iter_mut().skip(from) {
            p.tool_number = Some(t);
        }
        assert_eq!(export(&mut s), want, "T{t} from {from}: {}", s.status);
    }
}

/// A bore drilled too small does not leave the program, unless another
/// operation on the same hole finishes it.
#[test]
fn undersized_bore_blocks_export() {
    let mut s = gallery_state();
    // Without a holder an end mill has no length limit and would helix bore
    // the Ø10 to size: without small mills the bore stays drilled too small.
    no_small_mills(&mut s);
    let doc = s.document.as_mut().unwrap();
    s.cam_engine.run_recognition(doc).unwrap();
    let bounds = doc.bounding_box;
    s.cam
        .run_gui_plan_pipeline(&mut s.cam_engine, &mut s.scene, bounds, true)
        .unwrap();
    let drills: Vec<_> = s
        .cam_engine
        .operations
        .iter()
        .filter(|o| o.kind == OperationKind::Drilling && o.toolpath_id.is_some())
        .cloned()
        .collect();
    let name = |s: &AppState, o: &crate::cam::operations::CamOperation| {
        s.cam_engine.features.iter().find(|f| f.id == o.feature_id).unwrap().name.clone()
    };
    for o in &drills {
        let small = name(&s, o).contains("Ø10.000");
        let r = s.cam.assert_hole_export_allowed(o.toolpath_id.unwrap(), &s.cam_engine);
        assert_eq!(r.is_err(), small, "{}: {r:?}", name(&s, o));
        assert_eq!(
            o.strategy_notes.last().is_some_and(|n| n.starts_with("Untermaß:")),
            small,
            "{:?}",
            o.strategy_notes
        );
    }
    let o = drills.iter().find(|o| name(&s, o).contains("Ø10.000")).expect("Ø10 bore").clone();
    let tid = o.toolpath_id.unwrap();
    s.cam.active_toolpath = Some(tid);
    s.cam.active_tool = o.tool_id;
    assert!(!export(&mut s));
    assert!(s.status.contains("Untermaß"), "{}", s.status);
    // Finishing candidates on the same hole.
    for (kind, dia, helix, path, outdated, ok) in [
        (OperationKind::ContourMilling, 6.0, false, true, false, true),
        (OperationKind::Drilling, 6.0, true, true, false, true),
        (OperationKind::Drilling, 10.0, false, true, false, true),
        (OperationKind::Drilling, 9.0, false, true, false, false),
        (OperationKind::ContourMilling, 6.0, false, false, false, false),
        (OperationKind::ContourMilling, 6.0, false, true, true, false),
    ] {
        let mut t = CuttingToolSpec::end_mill(ToolId(9_500), "f", dia);
        t.pocket = Some(99);
        s.cam.tools.insert(t.id, t);
        let id = s.cam_engine.add_operation(o.feature_id, kind, None, None);
        let other = s.cam_engine.operation_mut(id).unwrap();
        other.tool_id = Some(ToolId(9_500));
        other.helix_bore = helix;
        other.toolpath_id = path.then_some(tid);
        if outdated {
            s.cam.outdated_ops.insert(id);
        }
        let first = s.cam_engine.operation(o.id).unwrap();
        assert_eq!(s.cam.undersized_hole(&s.cam_engine, first).is_none(), ok, "{kind:?} Ø{dia}");
        s.cam_engine.operations.retain(|x| x.id != id);
        s.cam.outdated_ops.remove(&id);
    }
}

/// NC program through the real command: the released moves of the single
/// export inside a program; with a rotary axis `G53 G0 Z` then `G0 A0`; M6
/// writes T/M6/G43; a setup with a rotary position is refused as a single
/// export and goes into the program with its angle.
#[test]
fn nc_program_export() {
    use crate::cam::machine_kinematics::{RotaryAxis, RotaryAxisName, RotaryConfig, RotaryPosition};
    let mut s = state_with_path(HARMLESS);
    s.cam.tools.get_mut(&ToolId(9_101)).unwrap().pocket = Some(7);
    let run = |s: &mut AppState, cmd: &str| -> Option<String> {
        let dir = tempfile::tempdir().unwrap();
        let out = dir.path().join("o.nc");
        let mut d = SaveTo(out.clone());
        commands::run(cmd, s, &mut CommandCtx::new(&mut d, false));
        std::fs::read_to_string(&out).ok()
    };
    let single = run(&mut s, "export.wcs").unwrap_or_else(|| panic!("{}", s.status));
    let prog = run(&mut s, "export.program").unwrap_or_else(|| panic!("{}", s.status));
    assert!(prog.contains(crate::cam::nc_program::SECTION_MARK), "{prog}");
    // The moves of the single export, unchanged, inside the program.
    for l in single.lines().filter(|l| l.starts_with("G0 X") || l.starts_with("G1 X")) {
        assert!(prog.contains(l), "{l} missing:\n{prog}");
    }
    assert!(!prog.contains(" A") && prog.ends_with("G53 G0 Z0.0000\nM2\n"), "{prog}");
    // Rotary axis A and M6.
    let axis = RotaryAxis {
        name: RotaryAxisName::A,
        axis_machine: glam::DVec3::X,
        limits_deg: Some((-120.0, 120.0)),
        center_wcs: None,
        reversed: false,
        chuck: None,
    };
    s.cam_engine.machine_kinematics.rotary = RotaryConfig::Configured(axis);
    s.cam_engine.machine_kinematics.postprocessor_rotary_output = true;
    s.cam.tool_library.machine.tool_change = crate::cam::tool_library::ToolChangeMode::M6ToolTable;
    let prog = run(&mut s, "export.program").unwrap_or_else(|| panic!("{}", s.status));
    assert!(prog.contains("G53 G0 Z0.0000\nG0 A0.000\n"), "{prog}");
    assert!(prog.contains("T7 M6\nG43 H7\n") && !prog.contains("M0\n"), "{prog}");
    // G43 left to the control's M6: the program still passes its check.
    s.cam.tool_library.machine.m6_g43 = false;
    let bare = run(&mut s, "export.program").unwrap_or_else(|| panic!("{}", s.status));
    assert!(bare.contains("T7 M6\n") && !bare.contains("G43"), "{bare}");
    s.cam.tool_library.machine.m6_g43 = true;
    // A setup with a rotary position: no single export.
    let oid = s.cam_engine.operations.iter().find(|o| o.toolpath_id == Some(ToolpathId(9_100))).unwrap().id;
    let sid = s.cam_engine.add_setup("A0", crate::cam::wcs::WcsFrame::default());
    s.cam_engine.setup_mut(sid).unwrap().rotary_position = Some(RotaryPosition { axis: RotaryAxisName::A, angle_deg: 0.0 });
    s.cam_engine.operation_mut(oid).unwrap().setup_id = Some(sid);
    let setup = s.cam_engine.setup(sid).cloned();
    s.cam.confirm_clamping(setup.as_ref(), &s.scene).unwrap();
    assert!(run(&mut s, "export.wcs").is_none());
    assert!(s.status.contains("NC-Programm"), "{}", s.status);
    let prog = run(&mut s, "export.program").unwrap_or_else(|| panic!("{}", s.status));
    assert!(prog.contains("G0 A0.000"), "{prog}");
    // A control without rotary axis: the message says what to change.
    s.cam.tool_library.machine.post = "grbl".into();
    s.cam.tool_library.machine.tool_change = crate::cam::tool_library::ToolChangeMode::ManualTouchOff;
    assert!(run(&mut s, "export.program").is_none());
    assert!(s.status.contains("Grbl 1.1 kann keine Drehachse") && s.status.contains("„3 (X/Y/Z)“"), "{}", s.status);
    assert!(s.status.contains("LinuxCNC") && s.status.contains("Mach4") && !s.status.contains("QtPlasmaC"), "{}", s.status);
    s.cam.tool_library.machine.post = "linuxcnc".into();
    s.cam.tool_library.machine.tool_change = crate::cam::tool_library::ToolChangeMode::M6ToolTable;
    // Outside the limits: refused.
    s.cam_engine.machine_kinematics.rotary = RotaryConfig::Configured(RotaryAxis { limits_deg: Some((10.0, 120.0)), ..axis });
    assert!(run(&mut s, "export.program").is_none());
    assert!(s.status.contains("Achsgrenzen"), "{}", s.status);
}

/// 2026-12-31: the tool length sensor, off unless switched on: after the
/// stop the program measures the tool; single export and program, mm and
/// inches; refused without a position, outside the travel and on a control
/// that does not know the lines; the program that only measures.
#[test]
fn a_tool_is_measured_on_the_length_sensor() {
    use crate::cam::tool_sensor::{Block, END, START};
    let mut s = state_with_path(HARMLESS);
    s.cam.tools.get_mut(&ToolId(9_101)).unwrap().pocket = Some(7);
    let run = |s: &mut AppState, cmd: &str| -> Option<String> {
        let dir = tempfile::tempdir().unwrap();
        let out = dir.path().join("o.nc");
        let mut d = SaveTo(out.clone());
        match cmd {
            "measure" => commands::save_measuring_program(s, &mut d),
            _ => {
                commands::run(cmd, s, &mut CommandCtx::new(&mut d, false));
            }
        }
        std::fs::read_to_string(&out).ok()
    };
    let off = run(&mut s, "export.program").unwrap_or_else(|| panic!("{}", s.status));
    assert!(!off.contains("G38.2") && !off.contains("G43") && off.contains("Z angetastet?"), "{off}");
    s.cam.tool_library.machine.tool_sensor.on = true;
    for cmd in ["export.program", "export.wcs", "measure"] {
        assert!(run(&mut s, cmd).is_none(), "{cmd}: no position");
        assert!(s.status.contains("Position fehlt"), "{}", s.status);
    }
    (s.cam.tool_library.machine.tool_sensor.x, s.cam.tool_library.machine.tool_sensor.y) = (410.0, 15.0);
    let mm = run(&mut s, "export.program").unwrap_or_else(|| panic!("{}", s.status));
    let block = s.cam.tool_library.machine.sensor_block(6.0, 0.0).unwrap().text();
    assert!(mm.contains(&format!("M0\n{block}")) && mm.is_ascii() && !mm.contains("Z angetastet?"), "{mm}");
    // Without the measuring it is the program from before.
    let msg = |p: &str| p.replace(&block, "").lines().filter(|l| !l.starts_with("(MSG") && !l.starts_with("(Teil:")).collect::<Vec<_>>().join("\n");
    assert_eq!(msg(&mm), msg(&off));
    // A feed after it is written with its own F, not the probing one.
    let after = &mm[mm.find(END).unwrap()..];
    assert!(after.lines().find(|l| l.starts_with("G1 ")).is_none_or(|l| l.contains('F')), "{after}");
    let single = run(&mut s, "export.wcs").unwrap_or_else(|| panic!("{}", s.status));
    assert!(single.contains(&block), "{single}");
    s.cam.tool_library.machine.nc_unit = crate::cam::nc_post::NcUnit::Inch;
    let inch = run(&mut s, "export.program").unwrap_or_else(|| panic!("{}", s.status));
    assert!(inch.contains(&format!("{block}G20 (inch)\n")), "{inch}");
    s.cam.tool_library.machine.nc_unit = crate::cam::nc_post::NcUnit::Mm;
    let only = run(&mut s, "measure").unwrap_or_else(|| panic!("{}", s.status));
    let lines: Vec<&str> = only.lines().skip_while(|l| *l != START).collect();
    assert!(Block::read(&lines).is_some() && only.ends_with("M2\n"), "{only}");
    // A wide cutter: beside the sensor, the message says how.
    s.cam.tool_library.machine.tool_sensor.wide_from = 0.5;
    let wide = run(&mut s, "export.program").unwrap_or_else(|| panic!("{}", s.status));
    assert!(wide.contains("Schneide nach X+ gedreht") && !wide.contains("G53 G0 X410.0000"), "{wide}");
    s.cam.tool_library.machine.tool_sensor.wide_from = 0.0;
    // Outside the travel; another control.
    s.cam.tool_library.machine.machine_zero = Some([0.0; 3]);
    s.cam.tool_library.machine.work_envelope = Some(crate::cam::tool_library::WorkEnvelope { x_min: 0.0, x_max: 400.0, y_min: 0.0, y_max: 400.0, z_min: -150.0, z_max: 0.0 });
    assert!(run(&mut s, "export.program").is_none());
    assert!(s.status.contains("außerhalb des Arbeitsraums"), "{}", s.status);
    s.cam.tool_library.machine.work_envelope = None;
    s.cam.tool_library.machine.machine_zero = None;
    s.cam.tool_library.machine.post = "mach4".into();
    for cmd in ["export.program", "measure"] {
        assert!(run(&mut s, cmd).is_none());
        assert!(s.status.contains("nur für LinuxCNC"), "{}", s.status);
    }
    // With M6 the control measures: nothing of it in the program.
    s.cam.tool_library.machine.tool_change = crate::cam::tool_library::ToolChangeMode::M6ToolTable;
    let m6 = run(&mut s, "export.program").unwrap_or_else(|| panic!("{}", s.status));
    assert!(!m6.contains("G38.2"), "{m6}");
}

/// 2026-12-19: other controls: post scripts in the data folder. The
/// program and the single export are written by the script, read back and
/// compared; what a control cannot do is refused by name.
#[test]
fn nc_export_for_other_controls() {
    use crate::cam::tool_library::ToolChangeMode;
    let mut s = state_with_path(HARMLESS);
    s.cam.tools.get_mut(&ToolId(9_101)).unwrap().pocket = Some(7);
    let run = |s: &mut AppState, cmd: &str| -> Option<String> {
        let dir = tempfile::tempdir().unwrap();
        let out = dir.path().join("o.nc");
        let mut d = SaveTo(out.clone());
        commands::run(cmd, s, &mut CommandCtx::new(&mut d, false));
        std::fs::read_to_string(&out).ok()
    };
    let linuxcnc = run(&mut s, "export.program").unwrap_or_else(|| panic!("{}", s.status));
    let moves = |t: &str| t.lines().filter(|l| l.starts_with("G0 X") || l.starts_with("G1 X") || l.starts_with("G2 ") || l.starts_with("G3 ")).map(String::from).collect::<Vec<_>>();
    for c in ["grbl", "grblhal", "fluidnc", "mach3", "mach4"] {
        s.cam.tool_library.machine.post = c.into();
        let prog = run(&mut s, "export.program").unwrap_or_else(|| panic!("{c}: {}", s.status));
        assert_eq!(moves(&prog), moves(&linuxcnc), "{c}");
        assert!(prog.ends_with("M30\n") && !prog.contains("#5422") && prog.contains("G91.1\n"), "{c}: {prog}");
        assert_eq!(prog.contains("G64"), c.starts_with("mach"), "{c}: {prog}");
        let single = run(&mut s, "export.wcs").unwrap_or_else(|| panic!("{c}: {}", s.status));
        assert!(single.ends_with("M30\n") && !single.contains("o100"), "{c}: {single}");
        // M6: Grbl and FluidNC refuse it, grblHAL asks for G43 off.
        s.cam.tool_library.machine.tool_change = ToolChangeMode::M6ToolTable;
        match c {
            "grbl" | "fluidnc" => {
                assert!(run(&mut s, "export.program").is_none());
                assert!(s.status.contains("M6"), "{c}: {}", s.status);
            }
            "grblhal" => {
                assert!(run(&mut s, "export.program").is_none());
                assert!(s.status.contains("G43"), "{}", s.status);
                s.cam.tool_library.machine.m6_g43 = false;
                let p = run(&mut s, "export.program").unwrap_or_else(|| panic!("{}", s.status));
                assert!(p.contains("T7 M6\n") && !p.contains("G43"), "{p}");
                s.cam.tool_library.machine.m6_g43 = true;
            }
            _ => {
                let p = run(&mut s, "export.program").unwrap_or_else(|| panic!("{c}: {}", s.status));
                assert!(p.contains("T7 M6\nG43 H7\n"), "{c}: {p}");
            }
        }
        s.cam.tool_library.machine.tool_change = ToolChangeMode::ManualTouchOff;
    }
    // In inches: program and single export, the same moves read back.
    use crate::cam::nc_post::{NcUnit, reader};
    let effects = |t: &str| reader::read(t, "", "", 'A').unwrap();
    s.cam.tool_library.machine.nc_unit = NcUnit::Inch;
    for c in ["linuxcnc", "grbl", "grblhal", "fluidnc", "mach3", "mach4"] {
        s.cam.tool_library.machine.post = c.into();
        let prog = run(&mut s, "export.program").unwrap_or_else(|| panic!("{c}: {}", s.status));
        assert!(prog.contains("G20 (inch)") && s.status.contains("Zoll (G20)"), "{c}: {} {prog}", s.status);
        assert_eq!(reader::compare(&effects(&linuxcnc), &effects(&prog)), None, "{c}: {prog}");
        let single = run(&mut s, "export.wcs").unwrap_or_else(|| panic!("{c}: {}", s.status));
        assert!(single.contains("G20 (inch)") && !single.contains("G21"), "{c}: {single}");
    }
    s.cam.tool_library.machine.nc_unit = NcUnit::Mm;
    // Fanuc: its own frame, the same moves; M6 with G43.
    s.cam.tool_library.machine.post = "fanuc".into();
    let fanuc = run(&mut s, "export.program").unwrap_or_else(|| panic!("fanuc: {}", s.status));
    assert!(fanuc.starts_with("%\nO1000") && fanuc.ends_with("M30\n%\n") && !fanuc.contains("o100"), "{fanuc}");
    assert_eq!(reader::compare(&effects(&linuxcnc), &effects(&fanuc)), None, "{fanuc}");
    let single = run(&mut s, "export.wcs").unwrap_or_else(|| panic!("fanuc: {}", s.status));
    assert!(single.starts_with("%\n") && single.ends_with("%\n"), "{single}");
    s.cam.tool_library.machine.tool_change = ToolChangeMode::M6ToolTable;
    let m6 = run(&mut s, "export.program").unwrap_or_else(|| panic!("fanuc: {}", s.status));
    assert!(m6.contains("T7 M6\nG43 H7\n"), "{m6}");
    s.cam.tool_library.machine.tool_change = ToolChangeMode::ManualTouchOff;
    // Haas: dwell in milliseconds, five-digit program number, the same moves.
    s.cam.tool_library.machine.post = "haas".into();
    let haas = run(&mut s, "export.program").unwrap_or_else(|| panic!("haas: {}", s.status));
    assert!(haas.starts_with("%\nO01000 (") && haas.ends_with("M30\n%\n") && haas.contains(" F200.000 S4000\n"), "{haas}");
        s.cam.tool_library.machine.tool_change = ToolChangeMode::M6ToolTable;
    let m6 = run(&mut s, "export.program").unwrap_or_else(|| panic!("haas: {}", s.status));
    assert!(m6.contains(" T7 M6\n") && m6.contains(" G43 H7\n"), "{m6}");
    s.cam.tool_library.machine.tool_change = ToolChangeMode::ManualTouchOff;
    // UCCNC: dwell in milliseconds, T apart from M6, the same moves.
    s.cam.tool_library.machine.post = "uccnc".into();
    let uccnc = run(&mut s, "export.program").unwrap_or_else(|| panic!("uccnc: {}", s.status));
    let ms = reader::read_with(&uccnc, "", "", 'A', reader::Dialect { dwell_ms: true, ..Default::default() }).unwrap();
    assert_eq!(reader::compare(&effects(&linuxcnc), &ms), None, "{uccnc}");
    assert!(uccnc.ends_with("M30\n") && !uccnc.contains("o100") && !uccnc.contains("G91.1") && !uccnc.contains("G64 P"), "{uccnc}");
    s.cam.tool_library.machine.tool_change = ToolChangeMode::M6ToolTable;
    let m6 = run(&mut s, "export.program").unwrap_or_else(|| panic!("uccnc: {}", s.status));
    assert!(m6.contains("T7\nM6\nG43 H7\n"), "{m6}");
    s.cam.tool_library.machine.tool_change = ToolChangeMode::ManualTouchOff;
    // Heidenhain: Klartext with the same moves; only with M6 and the lengths
    // of the tool table, only in mm.
    s.cam.tool_library.machine.post = "heidenhain".into();
    assert!(run(&mut s, "export.program").is_none());
    assert!(s.status.contains("M6"), "{}", s.status);
    s.cam.tool_library.machine.tool_change = ToolChangeMode::M6ToolTable;
    let klartext = run(&mut s, "export.program").unwrap_or_else(|| panic!("heidenhain: {}", s.status));
    assert!(klartext.starts_with("0 BEGIN PGM TOOLPATH MM\n1 BLK FORM 0.1 Z X") && klartext.contains(" TOOL CALL 7 Z") && klartext.contains("S4000\n"), "{klartext}");
    assert!(s.status.contains("Dateiendung"), "o.nc is no Klartext name: {}", s.status);
    let cuts = |t: &str, w: &str| t.lines().filter(|l| l.contains(w)).count();
    assert!(cuts(&klartext, " L X") >= moves(&linuxcnc).len(), "{klartext}");
    assert!(run(&mut s, "export.wcs").is_some_and(|t| t.ends_with(" END PGM TOOLPATH MM\n")), "{}", s.status);
    s.cam.tool_library.machine.nc_unit = NcUnit::Inch;
    assert!(run(&mut s, "export.program").is_none());
    s.cam.tool_library.machine.nc_unit = NcUnit::Mm;
    s.cam.tool_library.machine.tool_change = ToolChangeMode::ManualTouchOff;
    // A script that is not there: refused by name.
    s.cam.tool_library.machine.post = "gibt_es_nicht".into();
    assert!(run(&mut s, "export.program").is_none());
    assert!(s.status.contains("gibt_es_nicht"), "{}", s.status);
}

/// Header, comments and work offset of the written file.
#[test]
fn nc_header_comment_and_offset() {
    use crate::cam::wcs::{WcsFrame, WcsSlot};
    let mut s = state_with_path(HARMLESS);
    s.cam.toolpaths.get_mut(&ToolpathId(9_100)).unwrap().name =
        "Senkstufe Ø14×3 (Flachsenkung (innen) über Ø6); #1\nG0 Z-99".into();
    let run = |s: &mut AppState, cmd: &str| {
        let dir = tempfile::tempdir().unwrap();
        let out = dir.path().join("o.nc");
        let mut d = SaveTo(out.clone());
        commands::run(cmd, s, &mut CommandCtx::new(&mut d, false));
        std::fs::read_to_string(&out).unwrap_or_else(|_| panic!("{}", s.status))
    };
    let words = |text: &str| -> Vec<String> {
        text.lines()
            .filter(|l| !l.trim_start().starts_with('('))
            .flat_map(|l| l.split('(').next().unwrap().split_whitespace())
            .map(str::to_string)
            .collect()
    };
    let text = run(&mut s, "export.world");
    for l in text.lines().filter(|l| l.contains('(')) {
        assert_eq!((l.matches('(').count(), l.matches(')').count()), (1, 1), "{l}");
    }
    assert!(!text.contains("\nG0 Z-99"), "{text}");
    let w = words(&text);
    let first = w.iter().position(|x| x.starts_with('X')).unwrap();
    for g in ["G21", "G90", "G17", "G94", "G40", "G80"] {
        assert!(w[..first].iter().any(|x| x == g), "{g} missing: {w:?}");
    }
    assert!(!w.iter().any(|x| x.starts_with("G5") || x == "G49"), "{w:?}");

    // WCS: the operation's setup decides, not the selected one.
    let origin = dvec3(10.0, 20.0, 5.0);
    let add = |s: &mut AppState, o, slot| {
        let frame = WcsFrame { origin: o, orientation: glam::DQuat::IDENTITY };
        let id = s.cam_engine.add_setup("S", frame);
        s.cam_engine.setup_mut(id).unwrap().wcs_slot = slot;
        id
    };
    let own = add(&mut s, origin, WcsSlot::G56);
    let _selected = add(&mut s, dvec3(1.0, 1.0, 1.0), WcsSlot::G58);
    let oid = s
        .cam_engine
        .operations
        .iter()
        .find(|o| o.toolpath_id == Some(ToolpathId(9_100)))
        .unwrap()
        .id;
    s.cam_engine.operation_mut(oid).unwrap().setup_id = Some(own);
    let setup = s.cam_engine.setup(own).cloned();
    s.cam.confirm_clamping(setup.as_ref(), &s.scene).unwrap();
    let text = run(&mut s, "export.wcs");
    let w = words(&text);
    let offsets: Vec<_> = w.iter().filter(|x| x.starts_with("G5")).collect();
    assert_eq!(offsets, ["G56"], "{text}");
    let first = w.iter().position(|x| x.starts_with('X')).unwrap();
    assert!(w.iter().position(|x| x == "G56").unwrap() < first);
    let l = |x: f64, y: f64, z: f64| {
        let p = dvec3(x, y, z) - origin;
        format!("X{:.4} Y{:.4} Z{:.4}", p.x, p.y, p.z)
    };
    assert!(text.contains(&format!("G0 {}\n", l(50.0, -20.0, 60.0))), "{text}");
    // Same slot for another zero point: ambiguous, refused.
    add(&mut s, dvec3(1.0, 1.0, 1.0), WcsSlot::G56);
    let dir = tempfile::tempdir().unwrap();
    let out = dir.path().join("o.nc");
    let mut d = SaveTo(out.clone());
    commands::run("export.wcs", &mut s, &mut CommandCtx::new(&mut d, false));
    assert!(!out.exists() && s.status.contains("G56"), "{}", s.status);
}

/// Program frame: stop before the spindle, no tool change, blending limit, dwell,
/// first approach up – XY – down, moves of the path unchanged.
#[test]
fn linuxcnc_program_frame() {
    use crate::cam::toolpath::SpindleState;
    let mut s = state_with_path(HARMLESS);
    s.cam.tools.get_mut(&ToolId(9_101)).unwrap().pocket = Some(7);
    for p in &mut s.cam.toolpaths.get_mut(&ToolpathId(9_100)).unwrap().points {
        p.tool_number = Some(7);
        p.spindle = SpindleState::Cw;
        p.spindle_rpm = Some(4000.0);
    }
    let dir = tempfile::tempdir().unwrap();
    let out = dir.path().join("o.ngc");
    let mut d = SaveTo(out.clone());
    commands::run("export.world", &mut s, &mut CommandCtx::new(&mut d, false));
    let text = std::fs::read_to_string(&out).unwrap_or_else(|_| panic!("{}", s.status));
    let lines: Vec<_> = text
        .lines()
        .map(str::trim)
        .filter(|l| !l.starts_with('(') || l.starts_with("(MSG"))
        .collect();
    let at = |what: &str| {
        let hits: Vec<_> = (0..lines.len()).filter(|i| lines[*i].starts_with(what)).collect();
        assert_eq!(hits.len(), 1, "{what}: {lines:#?}");
        hits[0]
    };
    // Start point Z60 is the highest; 5 mm above it.
    let order = [
        at("G64 P0.0100 Q0"),
        at("(MSG, T7 "),
        at("M0"),
        at("S4000"),
        at("M3"),
        at("G4 P5.0"),
        at("o100 if [#5422 LT 65.0000]"),
        at("G0 Z65.0000"),
        at("o100 endif"),
    ];
    assert!(order.windows(2).all(|w| w[0] < w[1]), "{order:?} {lines:#?}");
    let i = order[8];
    assert_eq!(lines[i + 1], "G0 X50.0000 Y-20.0000");
    assert_eq!(lines[i + 2], "G0 X50.0000 Y-20.0000 Z60.0000");
    for l in lines.iter().filter(|l| !l.starts_with('(')) {
        assert!(
            !l.split_whitespace().any(|w| ["M6", "G43", "G49"].contains(&w) || w.starts_with('T')),
            "{l}"
        );
    }
    assert_eq!(*lines.last().unwrap(), "M2");
}

/// A fixture over the start point: the way down to it is refused.
#[test]
fn approach_through_a_fixture_is_refused() {
    let mut s = state_with_path(HARMLESS);
    let oid = s.cam.fixture_object_ids()[0];
    let o = s.scene.get_mut(oid).unwrap();
    o.bounding_box = Some(Aabb {
        min: dvec3(40.0, -30.0, 150.0),
        max: dvec3(60.0, -10.0, 160.0),
    });
    o.mesh_id = None;
    s.cam.confirm_clamping(None, &s.scene).unwrap();
    assert!(!export(&mut s));
    assert!(s.status.contains("Anfahrt"), "{}", s.status);
}

/// Program Z must be the tool axis.
#[test]
fn tilted_program_frame_is_refused() {
    let s = state_with_path(HARMLESS);
    let tp = s.cam.toolpaths[&ToolpathId(9_100)].clone();
    let frame = crate::cam::wcs::WcsFrame {
        origin: glam::DVec3::ZERO,
        orientation: glam::DQuat::from_rotation_x(std::f64::consts::PI),
    };
    let tool = s.cam.tools[&ToolId(9_101)].clone();
    let h = |f: &crate::cam::wcs::WcsFrame| {
        s.cam
            .checked_approach_height(&s.cam_engine, &tp, f, &tool, glam::DVec3::Z, &s.scene)
    };
    assert!(h(&frame).is_err());
    assert_eq!(h(&Default::default()), Ok(65.0));
}

/// Plate: table moves down, break-through allowed up to the limit, deeper,
/// sideways rapids and other tool parts refused; hidden without the plate.
#[test]
fn sacrificial_plate_limits() {
    let cut = |z: f64| -> Vec<(MotionType, f64, f64, f64)> {
        vec![
            (R, 50.0, -20.0, 60.0),
            (R, 50.0, -20.0, 10.0),
            (F, 50.0, 120.0, 10.0),
            (R, 50.0, 120.0, 60.0),
            (R, 50.0, -20.0, 60.0),
            (F, 50.0, -20.0, z),
            (F, 50.0, 120.0, z),
            (R, 50.0, 120.0, 60.0),
        ]
    };
    let with = |pts: &[(MotionType, f64, f64, f64)], plate: bool| {
        // On the plate the stock lies 10 mm higher (the table stays at Z 0):
        // the path is made for that place.
        let up = if plate { 10.0 } else { 0.0 };
        let pts: Vec<_> = pts.iter().map(|&(m, x, y, z)| (m, x, y, z + up)).collect();
        let mut s = state_with_path(&pts);
        if plate {
            s.cam
                .set_plate(
                    &mut s.scene,
                    Some(crate::cam::sacrificial_plate::SacrificialPlate {
                        margin: 0.0,
                        ..Default::default()
                    }),
                )
                .unwrap();
            // The table stays at Z 0, the plate lies on it, the stock on the
            // plate; the envelope is the machine's and stays (the shown
            // table takes its 20 mm, Z 0 its top).
            s.cam.translate_stock(&mut s.scene, dvec3(0.0, 0.0, up));
            assert_eq!(s.cam.table_aabb().max.z, 0.0);
            assert!((s.cam.stock.as_ref().unwrap().aabb.min.z - 10.0).abs() < 1e-9);
            assert_eq!(s.cam.work_envelope.unwrap().min.z, 0.0);
            assert_eq!(s.cam.work_envelope.unwrap().max.z, 1000.0 - 20.0);
            assert!(s.cam.confirmed_clamping(None, &s.scene).is_none(), "clamping changed, confirmation must be void");
            s.cam.confirm_clamping(None, &s.scene).unwrap();
        }
        let ok = export(&mut s);
        collision_check(&mut s);
        let found = s
            .cam
            .collision_diagnostic
            .items
            .iter()
            .any(|i| i.message.contains("Opferplatte"));
        (ok, s.status.clone(), found)
    };
    assert!(!with(&cut(-0.5), false).0, "no plate: table");
    assert!(with(&cut(-0.5), true).0, "{}", with(&cut(-0.5), true).1);
    let deep = with(&cut(-0.6), true);
    assert!(!deep.0 && deep.1.contains("Opferplatte") && deep.2, "{deep:?}");
    let mut sideways = cut(-0.4);
    sideways[6].0 = R;
    let r = with(&sideways, true);
    assert!(!r.0 && r.1.contains("Opferplatte"), "{r:?}");
}

/// Drill point length and the extension of a through hole; project round trip.
#[test]
fn sacrificial_plate_through_hole() {
    use crate::cam::sacrificial_plate as sp;
    let mut drill = CuttingToolSpec::end_mill(ToolId(1), "d", 8.0);
    assert_eq!(sp::allowed_depth(&drill), 0.5);
    drill.kind = crate::cam::tool::ToolKind::Drill;
    drill.tip_angle_deg = Some(90.0);
    assert!((sp::drill_point_length(&drill) - 4.0).abs() < 1e-9);

    // Gallery part on a stock without bottom margin.
    let mut s = gallery_state();
    let doc = s.document.as_mut().unwrap();
    s.cam_engine.run_recognition(doc).unwrap();
    let bounds = doc.bounding_box;
    s.cam
        .run_gui_plan_pipeline(&mut s.cam_engine, &mut s.scene, bounds, true)
        .unwrap();
    let mut bb = s.cam.stock.as_ref().unwrap().aabb;
    bb.min.z = lifted(&s, bounds.unwrap()).min.z;
    s.cam.set_stock_box(&mut s.scene, StockBox::from_aabb(bb, 0.0)).unwrap();
    s.seat_on_table();
    let bb = s.cam.stock.as_ref().unwrap().aabb;
    s.cam.generate_planned_toolpaths(&mut s.cam_engine, &mut s.scene).unwrap();
    let table = s.cam.table_aabb();
    assert!((table.max.z - bb.min.z).abs() < 1e-9);
    let ops = s.cam.ops_reaching_underside(&s.cam_engine);
    eprintln!("PLATE reach {ops:?}");
    assert!(!ops.is_empty());
    let low = |s: &AppState| -> Vec<(String, f64, f64)> {
        s.cam_engine
            .operations
            .iter()
            .filter(|o| o.kind == OperationKind::Drilling && o.toolpath_id.is_some())
            .map(|o| {
                let z = s.cam.toolpaths[&o.toolpath_id.unwrap()].aabb().unwrap().min.z;
                let t = &s.cam.tools[&o.tool_id.unwrap()];
                let f = s.cam_engine.features.iter().find(|f| f.id == o.feature_id).unwrap();
                (f.name.clone(), z - s.cam.stock.as_ref().unwrap().aabb.min.z, sp::allowed_depth(t))
            })
            .collect()
    };
    let before = low(&s);
    put_plate(&mut s, Some(Default::default()));
    // The table stays at Z 0; the stock lies on the plate.
    let on_plate = |s: &AppState| s.cam.table_aabb().max.z == 0.0 && (s.cam.stock.as_ref().unwrap().aabb.min.z - 10.0).abs() < 1e-9;
    assert!(on_plate(&s));
    s.cam.generate_planned_toolpaths(&mut s.cam_engine, &mut s.scene).unwrap();
    let after = low(&s);
    eprintln!("PLATE before {before:?}\nPLATE after {after:?}");
    for o in s.cam_engine.operations.iter().filter(|o| o.kind == OperationKind::Drilling) {
        eprintln!("PLATE {} path {} {:?}", o.name, o.toolpath_id.is_some(), o.strategy_notes.last());
    }
    let mut through = 0;
    for (name, z, allowed) in &after {
        let b = before.iter().find(|b| b.0 == *name).unwrap();
        if b.1.abs() < 0.05 {
            through += 1;
            assert!((z + allowed).abs() < 1e-6, "{name}: {z} vs −{allowed}");
        } else {
            assert!((z - b.1).abs() < 1e-9, "{name} changed: {} → {z}", b.1);
        }
    }
    assert!(through > 0);
    // Stays inside what the plate check allows.
    for o in s.cam_engine.operations.iter().filter(|o| o.toolpath_id.is_some()) {
        let a = o.approach.normalize();
        if a.z < 0.999 {
            continue;
        }
        let v = s.cam.plate().unwrap().violation(
            s.cam.stock.as_ref().unwrap(),
            &s.cam.toolpaths[&o.toolpath_id.unwrap()],
            &s.cam.tools[&o.tool_id.unwrap()],
            a,
        );
        assert!(v.is_none(), "{}: {v:?}", o.name);
    }
    let json = serde_json::to_string(&s.cam.to_project(None, &s.scene)).unwrap();
    let project = serde_json::from_str(&json).unwrap();
    s.cam.apply_project(&mut s.scene, &project).unwrap();
    assert_eq!(s.cam.plate(), Some(Default::default()));
    assert!(on_plate(&s));
    put_plate(&mut s, None);
    assert!(s.cam.table_aabb().max.z == 0.0 && s.cam.stock.as_ref().unwrap().aabb.min.z.abs() < 1e-9);
}

/// Block (box.step) with one contour operation that cuts it out; stock `margin`
/// The plate as the app sets it: the table stays, the workpiece is laid
/// onto the plate (or back onto the table without one).
fn put_plate(s: &mut AppState, plate: Option<crate::cam::sacrificial_plate::SacrificialPlate>) {
    s.cam.set_plate(&mut s.scene, plate).unwrap();
    s.seat_on_table();
}

/// `bb` (import coordinates) where the part stands now: laying the stock
/// onto the fixed table moves the whole workpiece in Z.
fn lifted(s: &AppState, bb: Aabb) -> Aabb {
    let d = dvec3(0.0, 0.0, s.cam_engine.workpiece_z);
    Aabb { min: bb.min + d, max: bb.max + d }
}

/// beside, flush above and below.
fn contour_state(
    margin: f64,
    adaptive: bool,
) -> (AppState, crate::scene::object_id::OperationId, CuttingToolSpec, Aabb) {
    let (doc, scene) = StepImporter::new(OcctKernel::new())
        .import(Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/testdata/box.step")), 0.2)
        .unwrap();
    let mut s = AppState::new();
    s.cam.tool_library = ToolLibrary::default();
    s.scene = scene;
    let bb = doc.bounding_box.unwrap();
    s.document = Some(doc);
    let d = s.document.as_mut().unwrap();
    s.cam_engine.run_recognition(d).unwrap();
    s.cam
        .run_gui_plan_pipeline(&mut s.cam_engine, &mut s.scene, Some(bb), true)
        .unwrap();
    // The plan laid its stock onto the table: the part moved with it.
    let bb = lifted(&s, bb);
    // None above and below.
    let stock = StockBox::from_aabb(
        Aabb {
            min: bb.min - dvec3(margin, margin, 0.0),
            max: bb.max + dvec3(margin, margin, 0.0),
        },
        0.0,
    );
    s.cam.set_stock_box(&mut s.scene, stock).unwrap();
    s.seat_on_table();
    let bb = lifted(&s, s.document.as_ref().unwrap().bounding_box.unwrap());
    let top = s
        .cam_engine
        .features
        .iter()
        .find(|f| {
            f.kind == crate::cam::feature::FeatureKind::PlanarFace
                && f.orientation.z > 0.99
                && (f.position.z - bb.max.z).abs() < 1e-6
        })
        .expect("top face")
        .id;
    let mut tool = CuttingToolSpec::end_mill(ToolId(9_600), "EM8", 8.0);
    tool.flute_length = bb.size().z + 10.0;
    tool.overall_length = tool.flute_length + 60.0;
    tool.pocket = Some(150);
    let stick = tool.flute_length + 5.0;
    tool.mount = Some(crate::cam::tool::ToolMount {
        holder: "H".into(),
        stickout: stick,
        shank_diameter: 8.0,
        segments: vec![crate::cam::tool::HolderSegment {
            height: 35.0,
            lower_diameter: 28.0,
            upper_diameter: 36.0,
        }],
    });
    s.cam.tools.insert(tool.id, tool.clone());
    // Only the contour.
    s.cam_engine.operations.clear();
    s.cam_engine.operation_order.clear();
    let id = s
        .cam_engine
        .add_operation(top, OperationKind::ContourMilling, None, None);
    let op = s.cam_engine.operation_mut(id).unwrap();
    op.tool_id = Some(tool.id);
    op.depth = bb.size().z;
    op.stepdown = 2.0;
    op.stepover = 2.0;
    op.feed_rate = 500.0;
    op.spindle_rpm = 8000.0;
    op.approach = glam::DVec3::Z;
    op.adaptive_profile = adaptive;
    s.cam_engine.operation_order = vec![id];
    (s, id, tool, bb)
}

/// Outer contour of a plain block, cut free: with the plate it ends 0.5 mm below
/// the underside, layers stay within the stepdown, and the real export takes it.
#[test]
fn sacrificial_plate_contour() {
    use crate::cam::sacrificial_plate as sp;
    for adaptive in [false, true] {
        let (mut s, id, tool, bb) = contour_state(3.0, adaptive);
        let run = |s: &mut AppState| -> f64 {
            // Where the part stands now (the plate lifts it).
            let bb = lifted(s, s.document.as_ref().unwrap().bounding_box.unwrap());
            let r = s.cam.generate_planned_toolpaths(&mut s.cam_engine, &mut s.scene);
            let op = s.cam_engine.operation(id).unwrap().clone();
            let tid = op
                .toolpath_id
                .unwrap_or_else(|| panic!("no path: {r:?} {:?}", op.strategy_notes));
            s.cam.active_toolpath = Some(tid);
            s.cam.active_tool = op.tool_id;
            let pts = &s.cam.toolpaths[&tid].points;
            let mut levels: Vec<f64> = pts
                .iter()
                .filter(|p| p.motion == F)
                .map(|p| p.position.z)
                .collect();
            levels.sort_by(f64::total_cmp);
            levels.dedup_by(|a, b| (*a - *b).abs() < 1e-6);
            // Axial steps between full layers (moves at constant Z) ≤ stepdown.
            let mut layers: Vec<f64> = pts
                .windows(2)
                .filter(|w| {
                    w[1].motion == F
                        && (w[0].position.z - w[1].position.z).abs() < 1e-9
                        && (w[0].position - w[1].position).length() > 1.0
                })
                .map(|w| w[1].position.z)
                .collect();
            layers.push(bb.max.z);
            layers.sort_by(f64::total_cmp);
            layers.dedup_by(|a, b| (*a - *b).abs() < 1e-6);
            eprintln!("LAYERS {:?}", layers.iter().map(|z| z - bb.min.z).collect::<Vec<_>>());
            // 10 mm in 2 mm steps: 5 layers (6 with the break-through), the last
            // one not twice.
            let floors: Vec<f64> = {
                let mut f: Vec<f64> = pts
                    .windows(2)
                    .filter(|w| {
                        w[1].motion == F
                            && w[0].position.z == w[1].position.z
                            && (w[0].position - w[1].position).length() > 1.0
                    })
                    .map(|w| w[1].position.z)
                    .collect();
                f.sort_by(f64::total_cmp);
                f.dedup();
                f
            };
            // (Adaptive paths carry 1e-7 noise within a layer.)
            assert!(adaptive || floors.len() == if s.cam.plate().is_some() { 6 } else { 5 }, "{floors:?}");
            for w in layers.windows(2) {
                assert!(w[1] - w[0] <= 2.0 + 2e-6, "{layers:?}");
            }
            eprintln!("CONTOUR adaptive {adaptive} points {} lowest {:.4}", pts.len(), levels[0] - bb.min.z);
            levels[0] - bb.min.z
        };
        assert!(run(&mut s).abs() < 1e-6);
        assert_eq!(s.cam.ops_reaching_underside(&s.cam_engine).len(), 1);
        put_plate(&mut s, Some(Default::default()));
        assert!((run(&mut s) + sp::BREAK_THROUGH_MM).abs() < 1e-6);
        // No jaws in the way: clamped from above the plate, confirmed.
        s.cam.confirm_clamping(None, &s.scene).unwrap();
        let done = export(&mut s);
        collision_check(&mut s);
        eprintln!(
            "CONTOUR adaptive {adaptive} export {done} {} {:?}",
            s.status,
            s.cam.collision_diagnostic.items.iter().map(|i| i.message.clone()).take(6).collect::<Vec<_>>()
        );
        assert!(done, "{}", s.status);
        // Clamped too short for the break-through (the holder stops it):
        // refused with the reason.
        let t = s.cam.tools.get_mut(&tool.id).unwrap();
        t.flute_length = bb.size().z + 0.2;
        t.mount = Some(crate::cam::tool::ToolMount {
            holder: "kurz".into(),
            stickout: bb.size().z + 0.2,
            shank_diameter: t.diameter,
            segments: vec![crate::cam::tool::HolderSegment {
                height: 40.0,
                lower_diameter: t.diameter + 10.0,
                upper_diameter: t.diameter + 10.0,
            }],
        });
        s.cam
            .generate_planned_toolpaths(&mut s.cam_engine, &mut s.scene)
            .ok();
        let op = s.cam_engine.operation(id).unwrap();
        assert!(op.toolpath_id.is_none());
        assert!(
            op.strategy_notes.iter().any(|n| n.contains("Opferplatte")),
            "{:?}",
            op.strategy_notes
        );
    }
}

/// Holding tabs: bridges of the asked width and height stay in the rest material,
/// everything else is cut through; refusals; note without tabs.
#[test]
fn holding_tabs() {
    use crate::cam::operations::HoldingTabs;
    use crate::cam::rest_volume3d::RestVolume3D;
    let gen_path = |s: &mut AppState, id, tabs: Option<HoldingTabs>| -> Result<(), String> {
        s.cam_engine.operation_mut(id).unwrap().tabs = tabs;
        let _ = s.cam.generate_planned_toolpaths(&mut s.cam_engine, &mut s.scene);
        let op = s.cam_engine.operation(id).unwrap();
        match op.toolpath_id {
            Some(_) => Ok(()),
            None => Err(format!("{:?}", op.strategy_notes)),
        }
    };
    let note = |s: &AppState, id| {
        s.cam_engine
            .operation(id)
            .unwrap()
            .strategy_notes
            .iter()
            .any(|n| n.contains("ohne Haltestege"))
    };
    for plate in [false, true] {
        let (mut s, id, tool, _) = contour_state(14.0, false);
        if plate {
            put_plate(&mut s, Some(Default::default()));
        }
        let bb = lifted(&s, s.document.as_ref().unwrap().bounding_box.unwrap());
        gen_path(&mut s, id, None).unwrap();
        assert!(note(&s, id));
        let tabs = HoldingTabs { count: 4, width: 5.0, height: 1.5 };
        gen_path(&mut s, id, Some(tabs)).unwrap();
        assert!(!note(&s, id));
        let tid = s.cam_engine.operation(id).unwrap().toolpath_id.unwrap();
        let tp = s.cam.toolpaths[&tid].clone();
        let low = if plate { -0.5 } else { 0.0 };
        assert!((tp.aabb().unwrap().min.z - bb.min.z - low).abs() < 1e-6, "plate {plate}: min z {} bottom {} low {low}", tp.aabb().unwrap().min.z, bb.min.z);
        // Fine rest material: along the kerf centre line count the bridges.
        let stock = s.cam.stock.clone().unwrap();
        let mut vol = RestVolume3D::from_stock_ex(&stock, 0.25, 512);
        vol.apply_toolpath_append(
            &tp,
            1.0,
            4.0,
            glam::DVec3::Z,
            crate::cam::heightfield::RemovalProfile::FlatEnd,
            tool.flute_length,
        );
        let occupied = |x: f64, y: f64, z: f64| {
            let p = dvec3(x, y, z);
            let e = glam::DVec3::splat(1e-6);
            let mut o = false;
            vol.for_each_overlapping_cell(&Aabb { min: p - e, max: p + e }, |_, _, _, occ| o |= occ);
            o
        };
        // Kerf centre line around the block, 4 mm outside.
        let (a, b) = (bb.min - 4.0, bb.max + 4.0);
        let ring: Vec<(f64, f64)> = [(a.x, a.y), (b.x, a.y), (b.x, b.y), (a.x, b.y), (a.x, a.y)]
            .windows(2)
            .flat_map(|w| {
                let l = (w[1].0 - w[0].0).hypot(w[1].1 - w[0].1);
                let n = (l / 0.1) as usize;
                (0..n)
                    .map(|i| {
                        let f = i as f64 / n as f64;
                        (w[0].0 + (w[1].0 - w[0].0) * f, w[0].1 + (w[1].1 - w[0].1) * f)
                    })
                    .collect::<Vec<_>>()
            })
            .collect();
        for (z, want) in [(0.3, true), (1.2, true), (1.8, false), (5.0, false)] {
            let occ: Vec<bool> = ring.iter().map(|p| occupied(p.0, p.1, bb.min.z + z)).collect();
            let n = occ.len();
            let starts = (0..n).filter(|i| occ[*i] && !occ[(*i + n - 1) % n]).count();
            let len = occ.iter().filter(|o| **o).count() as f64 * 0.1;
            eprintln!("TABS plate {plate} z {z}: {starts} bridges, {len:.1} mm");
            assert_eq!(starts, if want { 4 } else { 0 }, "z {z}");
            if want {
                assert!((len - 20.0).abs() < 4.0, "{len}");
            }
        }
        // Export as usual.
        s.cam.confirm_clamping(None, &s.scene).unwrap();
        s.cam.active_toolpath = Some(tid);
        s.cam.active_tool = s.cam_engine.operation(id).unwrap().tool_id;
        let done = export(&mut s);
        eprintln!("TABS plate {plate} export {done} {}", s.status);
        assert!(done, "{}", s.status);
        if let Some(dir) = std::env::var_os("CAM_NC_DUMP").map(PathBuf::from) {
            let mut d = SaveTo(dir.join(format!("tabs_{plate}.ngc")));
            commands::run("export.world", &mut s, &mut CommandCtx::new(&mut d, false));
        }
        // Refusals.
        for (bad, why) in [
            (HoldingTabs { count: 1, ..tabs }, "mindestens 2"),
            (HoldingTabs { count: 40, ..tabs }, "zu viele"),
            (HoldingTabs { width: 0.1, ..tabs }, "mindestens"),
        ] {
            let e = gen_path(&mut s, id, Some(bad)).unwrap_err();
            assert!(e.contains(why), "{bad:?}: {e}");
        }
    }
    // Stock too narrow to hold the tabs / cleared by adaptive profiling.
    let (mut s, id, _, _) = contour_state(9.0, false);
    let e = gen_path(&mut s, id, Some(Default::default())).unwrap_err();
    assert!(e.contains("fehlt Rohteil"), "{e}");
    let (mut s, id, _, _) = contour_state(14.0, true);
    let e = gen_path(&mut s, id, Some(Default::default())).unwrap_err();
    assert!(e.contains("adaptives"), "{e}");
}

/// Jaws stand on the table beside the plate; overlapping cannot be confirmed or
/// exported, whatever was confirmed before.
#[test]
fn plate_and_jaws_must_not_overlap() {
    use crate::cam::sacrificial_plate::SacrificialPlate;
    let mut s = state_with_path(HARMLESS);
    let feet = |s: &AppState| -> Vec<f64> {
        s.cam
            .fixture_object_ids()
            .iter()
            .map(|id| s.scene.get(*id).unwrap().bounding_box.unwrap().min.z)
            .collect()
    };
    assert_eq!(feet(&s), [0.0, 0.0]);
    // A moved jaw keeps its place.
    let oid = s.cam.fixture_object_ids()[1];
    let t = s.scene.get(oid).unwrap().transform;
    let moved = crate::scene::transform::Transform3::from_trs(
        dvec3(30.0, 0.0, 0.0),
        t.rotation(),
        t.scale(),
    );
    s.scene.set_transform(oid, moved).unwrap();
    s.cam.set_plate(&mut s.scene, Some(Default::default())).unwrap();
    assert_eq!(feet(&s), [-10.0, -10.0]);
    let oid = s.cam.fixture_object_ids()[1];
    assert_eq!(s.scene.get(oid).unwrap().transform.translation().x, 30.0);
    let why = s.cam.plate_fixture_conflict(&s.scene).expect("left jaw overlaps");
    assert!(why.contains("Spannmittel 1"), "{why}");
    assert!(s.cam.confirm_clamping(None, &s.scene).is_err());
    assert!(!export(&mut s));
    assert!(s.status.contains("überschneiden"), "{}", s.status);
    let flush = SacrificialPlate { margin: 0.0, ..Default::default() };
    s.cam.set_plate(&mut s.scene, Some(flush)).unwrap();
    assert_eq!(s.cam.plate_fixture_conflict(&s.scene), None);
    s.cam.confirm_clamping(None, &s.scene).unwrap();
    assert!(export(&mut s), "{}", s.status);
    s.cam.set_plate(&mut s.scene, None).unwrap();
    assert_eq!(feet(&s), [0.0, 0.0]);
}

/// Gewindefräsen in a drilled Ø8 hole of the gallery (M9×1, core Ø7.9):
/// the path passes the engagement guard, the part check and the collision
/// checks (the thread ring is the cut), stays inside the major Ø and
/// climbs; without the core hole drilled first the guard refuses it.
#[test]
fn thread_milling_in_a_drilled_hole() {
    let mut s = gallery_state();
    let doc = s.document.as_mut().unwrap();
    s.cam_engine.run_recognition(doc).unwrap();
    let bounds = doc.bounding_box;
    s.cam.run_gui_plan_pipeline(&mut s.cam_engine, &mut s.scene, bounds, true).unwrap();
    let drill = s
        .cam_engine
        .operations
        .iter()
        .find(|o| {
            o.kind == OperationKind::Drilling
                && o.toolpath_id.is_some()
                && s.cam_engine.features.iter().any(|f| f.id == o.feature_id && f.name.contains("Ø8.000"))
        })
        .cloned()
        .expect("drilled Ø8 hole");
    let f = s.cam_engine.feature(drill.feature_id).unwrap().clone();
    let mut t = CuttingToolSpec::end_mill(ToolId(9_800), "GF Ø6", 6.0);
    t.kind = crate::cam::tool::ToolKind::ThreadMill;
    t.flute_length = f.dimensions.depth + 4.0;
    t.overall_length = t.flute_length + 40.0;
    t.pocket = Some(161);
    s.cam.tools.insert(t.id, t.clone());
    let id = s.cam_engine.add_operation(f.id, OperationKind::ThreadMilling, None, drill.setup_id);
    {
        let op = s.cam_engine.operation_mut(id).unwrap();
        op.tool_id = Some(t.id);
        op.thread.nominal_d = 9.0;
        op.thread.pitch = 1.0;
        op.depth = f.dimensions.depth;
        op.approach = drill.approach;
        op.feed_rate = 300.0;
        op.spindle_rpm = 6000.0;
    }
    let _ = s.cam.generate_planned_toolpaths(&mut s.cam_engine, &mut s.scene);
    let op = s.cam_engine.operation(id).unwrap().clone();
    let tid = op.toolpath_id.unwrap_or_else(|| panic!("no thread path: {:?}", op.strategy_notes));
    assert!(op.strategy_notes.iter().any(|n| n.contains("Gewinde M9×1")), "{:?}", op.strategy_notes);
    let tp = &s.cam.toolpaths[&tid];
    // The axis through the hole (XY of the feature centroid).
    let c = f.position;
    let r_max = tp
        .points
        .iter()
        .filter(|p| p.motion == crate::cam::toolpath::MotionType::Feed)
        .map(|p| (p.position.x - c.x).hypot(p.position.y - c.y))
        .fold(0.0_f64, f64::max);
    // Tool centre at most D/2 − R: the edge reaches the major Ø, not beyond.
    assert!(r_max <= 4.5 - 3.0 + 1e-6, "r_max {r_max}");
    // The material model removes only inside the core hole (Ø8): the
    // crests between Ø8 and Ø9 stay material for later operations.
    let removal = s.cam.toolpath_radius(tid).unwrap();
    assert!((removal - 2.5).abs() < 1e-9, "{removal}");
    assert!(r_max + removal <= 4.0 + 1e-6, "{r_max} + {removal}");
    // NC program through the real command: only the core drilling and the
    // thread enabled, both sections with their tools, the helix at the
    // centre feed 300·(D − d)/D = 100 mm/min.
    let keep = [drill.id, id];
    let enabled: Vec<_> = s.cam_engine.operations.iter().map(|o| (o.id, o.enabled)).collect();
    for o in s.cam_engine.operations.iter_mut() {
        o.enabled = keep.contains(&o.id);
    }
    s.cam.tool_library.machine.tool_change = crate::cam::tool_library::ToolChangeMode::M6ToolTable;
    let dir = tempfile::tempdir().unwrap();
    let out = dir.path().join("gewinde.nc");
    let mut d = SaveTo(out.clone());
    commands::run("export.program", &mut s, &mut CommandCtx::new(&mut d, false));
    let prog = std::fs::read_to_string(&out).unwrap_or_else(|_| panic!("{}", s.status));
    assert_eq!(prog.matches(crate::cam::nc_program::SECTION_MARK).count(), 2, "{prog}");
    assert!(prog.contains("T161 M6\nG43 H161\n"), "{prog}");
    let thread_part = &prog[prog.find("T161 M6").unwrap()..];
    assert!(thread_part.lines().any(|l| l.contains("F100.") || l.ends_with("F100")), "{thread_part}");
    // The helix descends: feed moves at more than one Z in the thread section.
    let zs: std::collections::BTreeSet<i64> = thread_part
        .lines()
        .filter(|l| l.starts_with("G1") || l.starts_with("G2") || l.starts_with("G3"))
        .filter_map(|l| l.split_whitespace().find_map(|w| w.strip_prefix('Z')).and_then(|z| z.parse::<f64>().ok()))
        .map(|z| (z * 1000.0).round() as i64)
        .collect();
    assert!(zs.len() > 10, "{zs:?}");
    for (o, e) in enabled {
        s.cam_engine.operation_mut(o).unwrap().enabled = e;
    }
    // Without the core hole (drilling removed): refused by the guard.
    let others: Vec<_> = s.cam_engine.operations.iter().filter(|o| o.feature_id == f.id && o.id != id).map(|o| (o.id, o.kind)).collect();
    for (o, _) in others {
        s.delete_operation(o);
    }
    let _ = s.cam.generate_planned_toolpaths(&mut s.cam_engine, &mut s.scene);
    let op = s.cam_engine.operation(id).unwrap().clone();
    assert!(op.toolpath_id.is_none(), "thread without core hole released");
}

/// Reiben (accepted 2026-12-07): no Ø8 drill in the table, but a Ø8 reamer
/// and a Ø7.8 drill → the auto plan drills the gallery Ø8 hole with Ø7.8
/// („später reiben“) and reams it after; the reaming path passes the
/// guards, runs in and out at feed on the hole axis and is exported. With
/// the drilling removed, the check marks it not executable and the guard
/// refuses its path.
#[test]
fn reaming_after_undersized_drilling() {
    use crate::cam::feasibility::FeasibilityStatus;
    use crate::cam::operations::BoreFinish;
    use crate::cam::tool::ToolKind;
    let mut s = gallery_state();
    s.cam.tool_library.tools.retain(|t| !(t.kind == ToolKind::Drill && (t.diameter - 8.0).abs() < 0.3));
    for (number, name, kind, d) in [(122, "Bohrer Ø7.8", "drill", 7.8), (181, "Reibahle Ø8 H7", "reamer", 8.0)] {
        let t: crate::cam::tool_library::LibraryTool = serde_json::from_value(serde_json::json!({
            "number": number, "name": name, "kind": kind, "diameter": d,
            "flutes": if kind == "reamer" { 6 } else { 2 }, "flute_length": 60.0, "overall_length": 110.0,
            "tip_angle_deg": if kind == "drill" { 118.0 } else { 0.0 }, "tool_material": "carbide"
        }))
        .unwrap();
        s.cam.tool_library.tools.push(t);
    }
    let doc = s.document.as_mut().unwrap();
    s.cam_engine.run_recognition(doc).unwrap();
    let bounds = doc.bounding_box;
    s.cam.run_gui_plan_pipeline(&mut s.cam_engine, &mut s.scene, bounds, true).unwrap();
    let f = s.cam_engine.features.iter().find(|f| f.name.contains("Ø8.000")).cloned().expect("Ø8 hole");
    let tool_of = |s: &AppState, o: &crate::cam::operations::CamOperation| o.tool_id.and_then(|t| s.cam.tools.get(&t)).cloned().unwrap();
    let ops: Vec<_> = s.cam_engine.operations.iter().filter(|o| o.feature_id == f.id).cloned().collect();
    let drill = ops.iter().find(|o| o.kind == OperationKind::Drilling).unwrap_or_else(|| panic!("{ops:?}"));
    let ream = ops.iter().find(|o| o.kind == OperationKind::Reaming).unwrap_or_else(|| panic!("no reaming: {:?}", drill.strategy_notes));
    assert!((tool_of(&s, drill).diameter - 7.8).abs() < 1e-9 && drill.bore_finish == Some(BoreFinish::Reaming));
    assert!(!drill.helix_bore);
    assert_eq!(tool_of(&s, ream).kind, ToolKind::Reamer);
    assert!(drill.strategy_notes.iter().any(|n| n.contains("Reibzugabe 0.20")), "{:?}", drill.strategy_notes);
    // Drilling before reaming; the reaming is executable and has its path.
    let pos = |id| s.cam_engine.operation_order.iter().position(|o| *o == id);
    assert!(pos(drill.id) < pos(ream.id), "{:?}", s.cam_engine.operation_order);
    assert_ne!(ream.feasibility, FeasibilityStatus::Infeasible, "{:?}", ream.strategy_notes);
    let tid = ream.toolpath_id.unwrap_or_else(|| panic!("no reaming path: {:?}", ream.strategy_notes));
    // No note about a bore left too small.
    assert!(s.cam.undersized_hole(&s.cam_engine, drill).is_none());
    // In and out at feed on the axis, to the hole depth.
    let tp = &s.cam.toolpaths[&tid];
    let feeds: Vec<_> = tp.points.iter().filter(|p| p.motion == MotionType::Feed).map(|p| p.position).collect();
    assert_eq!(feeds.len(), 2, "{:?}", tp.points);
    for p in &feeds {
        assert!((p.x - f.position.x).hypot(p.y - f.position.y) < 1e-6, "off axis {p}");
    }
    let z_low = feeds.iter().map(|p| p.z).fold(f64::INFINITY, f64::min);
    let top = tp.points.iter().map(|p| p.position.z).fold(f64::NEG_INFINITY, f64::max);
    assert!(feeds[1].z > feeds[0].z, "out at feed");
    assert!(top - z_low >= f.dimensions.depth, "{top} {z_low}");
    // The blind hole's flat floor is milled before the reaming (2026-12-08):
    // the reamer goes down to it, not only to where the drill's bore ends.
    let floor = ops.iter().find(|o| o.bore_floor).unwrap_or_else(|| panic!("no floor milling: {ops:?}"));
    assert!(pos(floor.id) < pos(ream.id));
    let floor_tp = &s.cam.toolpaths[&floor.toolpath_id.expect("floor path")];
    let floor_z = floor_tp.points.iter().filter(|p| p.motion == MotionType::Feed).map(|p| p.position.z).fold(f64::INFINITY, f64::min);
    assert!((z_low - floor_z).abs() < 1e-3, "reaming to {z_low}, floor {floor_z}");
    // NC program: drilling and reaming, the reamer's section with G1 down
    // and G1 up.
    let keep = [drill.id, ream.id];
    for o in s.cam_engine.operations.iter_mut() {
        o.enabled = keep.contains(&o.id);
    }
    s.cam.tool_library.machine.tool_change = crate::cam::tool_library::ToolChangeMode::M6ToolTable;
    let dir = tempfile::tempdir().unwrap();
    let out = dir.path().join("reiben.nc");
    let mut d = SaveTo(out.clone());
    commands::run("export.program", &mut s, &mut CommandCtx::new(&mut d, false));
    let prog = std::fs::read_to_string(&out).unwrap_or_else(|_| panic!("{}", s.status));
    assert!(prog.contains("T181 M6\nG43 H181\n"), "{prog}");
    let ream_part = &prog[prog.find("T181 M6").unwrap()..];
    assert_eq!(ream_part.lines().filter(|l| l.starts_with("G1")).count(), 2, "{ream_part}");
    for o in s.cam_engine.operations.iter_mut() {
        o.enabled = true;
    }
    // Without the drilling: not executable, and no path.
    s.delete_operation(drill.id);
    let tools: Vec<_> = s.cam.tools.values().cloned().collect();
    s.cam_engine.validate_all(&tools, s.cam.stock.as_ref(), bounds.as_ref());
    let r = s.cam_engine.operation(ream.id).unwrap().clone();
    assert_eq!(r.feasibility, FeasibilityStatus::Infeasible);
    assert!(r.strategy_notes.iter().any(|n| n.contains("nicht vorgebohrt")), "{:?}", r.strategy_notes);
    let _ = s.cam.generate_planned_toolpaths(&mut s.cam_engine, &mut s.scene);
    let r = s.cam_engine.operation(ream.id).unwrap().clone();
    assert!(r.toolpath_id.is_none(), "reaming without pre-drilling released: {:?}", r.strategy_notes);
}

/// Kreisbögen (accepted 2026-12-08): with the machine set to arcs, the
/// gallery program writes its circles and helices as G2 / G3; the program
/// check reads them back against the released moves, and the program is
/// much shorter. Without the setting no arc.
#[test]
fn arcs_in_the_program() {
    let mut s = gallery_state();
    let doc = s.document.as_mut().unwrap();
    s.cam_engine.run_recognition(doc).unwrap();
    let bounds = doc.bounding_box;
    s.cam.run_gui_plan_pipeline(&mut s.cam_engine, &mut s.scene, bounds, true).unwrap();
    let _ = s.cam.generate_planned_toolpaths(&mut s.cam_engine, &mut s.scene);
    // Pockets, slots, contours and drillings from above (the tilted
    // face of the gallery needs 3+2 and is not exported).
    let with_path: Vec<_> = s
        .cam_engine
        .operations
        .iter()
        .filter(|o| o.toolpath_id.is_some() && o.approach.z > 0.999)
        .filter(|o| matches!(o.kind, OperationKind::PocketMilling | OperationKind::SlotMilling | OperationKind::ContourMilling | OperationKind::Drilling))
        .map(|o| o.id)
        .collect();
    assert!(with_path.len() >= 5, "{with_path:?}");
    for o in s.cam_engine.operations.iter_mut() {
        o.enabled = with_path.contains(&o.id);
    }
    s.cam.tool_library.machine.tool_change = crate::cam::tool_library::ToolChangeMode::M6ToolTable;
    let dir = tempfile::tempdir().unwrap();
    let export = |s: &mut AppState, on: bool, name: &str| -> String {
        s.cam.tool_library.machine.arcs = on;
        let out = dir.path().join(name);
        let mut d = SaveTo(out.clone());
        commands::run("export.program", s, &mut CommandCtx::new(&mut d, false));
        std::fs::read_to_string(&out).unwrap_or_else(|_| panic!("{}", s.status))
    };
    let plain = export(&mut s, false, "g1.nc");
    let arcs = export(&mut s, true, "bogen.nc");
    // In inches as many arcs (the export compares every one).
    s.cam.tool_library.machine.nc_unit = crate::cam::nc_post::NcUnit::Inch;
    let inch = export(&mut s, true, "bogen_zoll.nc");
    s.cam.tool_library.machine.nc_unit = Default::default();
    let count = |t: &str| t.lines().filter(|l| l.starts_with("G2 ") || l.starts_with("G3 ")).count();
    assert!(inch.contains("G20 (inch)") && count(&inch) == count(&arcs), "{} {}", count(&inch), count(&arcs));
    let n_arc = arcs.lines().filter(|l| l.starts_with("G2 ") || l.starts_with("G3 ")).count();
    assert!(!plain.lines().any(|l| l.starts_with("G2 ") || l.starts_with("G3 ")));
    assert!(n_arc > 10, "{n_arc}");
    assert!(arcs.lines().filter(|l| l.starts_with("G2 ") || l.starts_with("G3 ")).all(|l| l.contains(" I") && l.contains(" J")));
    let (a, b) = (arcs.lines().count(), plain.lines().count());
    eprintln!("arcs: {n_arc}, lines {a} instead of {b}");
    // Circles, helices and round outlines tessellated finely enough: most
    // of the program becomes arcs (measured: 5752 of 37588 lines).
    assert!(a * 4 < b, "{a} vs {b}");
}

/// Bohrungsgrund planen (accepted 2026-12-08): the gallery's Ø8 blind hole
/// has a flat floor. After the drilling the plan mills the drill point out
/// with a flat end mill (helix from the depth where the bore has its full Ø
/// down to the floor); the path is released.
#[test]
fn flat_floor_of_a_blind_hole_milled_after_drilling() {
    use crate::cam::feasibility::FeasibilityStatus;
    let mut s = gallery_state();
    let doc = s.document.as_mut().unwrap();
    s.cam_engine.run_recognition(doc).unwrap();
    let bounds = doc.bounding_box;
    let f = s.cam_engine.features.iter().find(|f| f.name.contains("Ø8.000")).cloned().expect("Ø8 hole");
    assert!(f.flat_floor && f.hole_kind == crate::cam::feature::HoleKind::Blind, "{}", f.name);
    s.cam.run_gui_plan_pipeline(&mut s.cam_engine, &mut s.scene, bounds, true).unwrap();
    let _ = s.cam.generate_planned_toolpaths(&mut s.cam_engine, &mut s.scene);
    let ops: Vec<_> = s.cam_engine.operations.iter().filter(|o| o.feature_id == f.id).cloned().collect();
    let drill = ops.iter().find(|o| o.kind == OperationKind::Drilling && !o.helix_bore).unwrap_or_else(|| panic!("{ops:?}"));
    let floor = ops.iter().find(|o| o.bore_floor).unwrap_or_else(|| panic!("no floor milling: {:?}", drill.strategy_notes));
    let tool_of = |o: &crate::cam::operations::CamOperation| o.tool_id.and_then(|t| s.cam.tools.get(&t)).cloned().unwrap();
    let (dt, mt) = (tool_of(drill), tool_of(floor));
    assert!(floor.helix_bore && mt.kind == crate::cam::tool::ToolKind::EndMill && mt.diameter <= dt.diameter - 0.1, "{mt:?}");
    let pos = |id| s.cam_engine.operation_order.iter().position(|o| *o == id);
    assert!(pos(drill.id) < pos(floor.id));
    assert_ne!(floor.feasibility, FeasibilityStatus::Infeasible, "{:?}", floor.strategy_notes);
    let tid = floor.toolpath_id.unwrap_or_else(|| panic!("no floor path: {:?}", floor.strategy_notes));
    let tp = &s.cam.toolpaths[&tid];
    let feeds: Vec<_> = tp.points.iter().filter(|p| p.motion == MotionType::Feed).map(|p| p.position).collect();
    // From just above the drill point down to the floor, inside the bore.
    let point = crate::cam::sacrificial_plate::drill_point_length(&dt);
    let top_z = feeds.iter().map(|p| p.z).fold(f64::NEG_INFINITY, f64::max);
    let low_z = feeds.iter().map(|p| p.z).fold(f64::INFINITY, f64::min);
    let axis = f.orientation.normalize();
    assert!(axis.z > 0.999, "{axis}");
    let hole_top = tp.points.iter().map(|p| p.position.z).fold(f64::NEG_INFINITY, f64::max);
    eprintln!("floor: drill Ø{} point {point:.3}, mill Ø{}, feeds z {top_z:.3}..{low_z:.3}, top {hole_top:.3}, depth {}", dt.diameter, mt.diameter, f.dimensions.depth);
    for p in &feeds {
        assert!((p.x - f.position.x).hypot(p.y - f.position.y) + 0.5 * mt.diameter <= 4.0 + 1e-6, "outside the bore {p}");
    }
    assert!(top_z - low_z < point + 0.5, "starts {top_z} … {low_z}, point {point}");
    assert!(top_z - low_z > point, "starts below the point top");
}

/// Bohrzyklen (accepted 2026-12-08): with the machine set to drilling
/// cycles, the gallery's drillings leave the NC program as `G98 G81` /
/// `G98 G83 … R Q` each closed by `G80`; the program check expands them as
/// LinuxCNC does and finds the released moves. Without the setting no cycle.
#[test]
fn drilling_cycles_in_the_program() {
    let mut s = gallery_state();
    let doc = s.document.as_mut().unwrap();
    s.cam_engine.run_recognition(doc).unwrap();
    let bounds = doc.bounding_box;
    s.cam.run_gui_plan_pipeline(&mut s.cam_engine, &mut s.scene, bounds, true).unwrap();
    let _ = s.cam.generate_planned_toolpaths(&mut s.cam_engine, &mut s.scene);
    let drills: Vec<_> = s
        .cam_engine
        .operations
        .iter()
        .filter(|o| o.kind == OperationKind::Drilling && !o.helix_bore && o.toolpath_id.is_some())
        .map(|o| o.id)
        .collect();
    assert!(drills.len() >= 2, "{drills:?}");
    for o in s.cam_engine.operations.iter_mut() {
        o.enabled = drills.contains(&o.id);
    }
    s.cam.tool_library.machine.tool_change = crate::cam::tool_library::ToolChangeMode::M6ToolTable;
    let dir = tempfile::tempdir().unwrap();
    let export = |s: &mut AppState, on: bool, name: &str| -> String {
        s.cam.tool_library.machine.drill_cycles = on;
        let out = dir.path().join(name);
        let mut d = SaveTo(out.clone());
        commands::run("export.program", s, &mut CommandCtx::new(&mut d, false));
        std::fs::read_to_string(&out).unwrap_or_else(|_| panic!("{}", s.status))
    };
    let prog = export(&mut s, true, "zyklen.nc");
    s.cam.tool_library.machine.nc_unit = crate::cam::nc_post::NcUnit::Inch;
    let inch = export(&mut s, true, "zyklen_zoll.nc");
    s.cam.tool_library.machine.nc_unit = Default::default();
    assert!(inch.contains("G20 (inch)"));
    assert_eq!(inch.matches("G98 G8").count(), prog.matches("G98 G8").count(), "{inch}");
    let cycles = prog.lines().filter(|l| l.starts_with("G98 G81 ") || l.starts_with("G98 G83 ")).count();
    assert!(cycles >= drills.len(), "{prog}");
    assert_eq!(prog.lines().filter(|l| *l == "G80").count(), cycles, "{prog}");
    assert!(prog.lines().filter(|l| l.starts_with("G98 G83 ")).all(|l| l.contains(" R") && l.contains(" Q")), "{prog}");
    let plain = export(&mut s, false, "einzeln.nc");
    assert!(!plain.contains("G81") && !plain.contains("G83"), "{plain}");
    assert!(plain.lines().count() > prog.lines().count());
}

/// Gewindebohren (accepted 2026-12-08): the gallery Ø8 hole carries an
/// M9×1 thread from the STEP file and a M9×1 tap is in the table → the
/// auto plan drills the core hole and taps it after. The path runs on the
/// axis: in at S × P, spindle reversed, out at the same feed. Export:
/// refused without the profile setting, `G33.1 … K1` with a spindle
/// encoder, G1 / M4 / G1 / M3 between M49 and M48 (no dwell at the
/// reversal) with a floating holder. Without the drilling: not executable.
#[test]
fn tapping_after_core_drilling() {
    use crate::cam::feasibility::FeasibilityStatus;
    use crate::cam::tapping::TappingMode;
    use crate::cam::tool::ToolKind;
    use crate::cam::toolpath::SpindleState;
    let mut s = gallery_state();
    s.cam.tool_library.machine.spindle_rpm_min = 100.0;
    s.cam.tool_library.machine.spindle_start_s = 2.0;
    let t: crate::cam::tool_library::LibraryTool = serde_json::from_value(serde_json::json!({
        "number": 162, "name": "GB M9x1", "kind": "tap", "diameter": 9.0, "thread_pitch": 1.0,
        "flutes": 3, "flute_length": 40.0, "overall_length": 90.0
    }))
    .unwrap();
    s.cam.tool_library.tools.push(t);
    let doc = s.document.as_mut().unwrap();
    s.cam_engine.run_recognition(doc).unwrap();
    let bounds = doc.bounding_box;
    let f = s.cam_engine.features.iter().find(|f| f.name.contains("Ø8.000")).cloned().expect("Ø8 hole");
    s.cam_engine.features.iter_mut().find(|x| x.id == f.id).unwrap().step_thread = Some(crate::cam::feature::FeatureThread {
        series: crate::cam::thread::ThreadSeries::Metric,
        nominal_d: 9.0,
        pitch: 1.0,
        pitch_assumed: false,
        internal: true,
        length: 0.0,
        text: "M9x1".into(),
        class: String::new(),
        modeled_d: None,
        right_hand: true,
    });
    s.cam.run_gui_plan_pipeline(&mut s.cam_engine, &mut s.scene, bounds, true).unwrap();
    let _ = s.cam.generate_planned_toolpaths(&mut s.cam_engine, &mut s.scene);
    let ops: Vec<_> = s.cam_engine.operations.iter().filter(|o| o.feature_id == f.id).cloned().collect();
    let drill = ops.iter().find(|o| o.kind == OperationKind::Drilling).unwrap_or_else(|| panic!("{ops:?}"));
    let tap = ops.iter().find(|o| o.kind == OperationKind::Tapping).unwrap_or_else(|| panic!("no tapping: {ops:?}"));
    let tap_tool = s.cam.tools.get(&tap.tool_id.unwrap()).cloned().unwrap();
    assert_eq!(tap_tool.kind, ToolKind::Tap);
    let pos = |id| s.cam_engine.operation_order.iter().position(|o| *o == id);
    assert!(pos(drill.id) < pos(tap.id), "{:?}", s.cam_engine.operation_order);
    assert_ne!(tap.feasibility, FeasibilityStatus::Infeasible, "{:?}", tap.strategy_notes);
    let tid = tap.toolpath_id.unwrap_or_else(|| panic!("no tapping path: {:?}", tap.strategy_notes));
    let tp = &s.cam.toolpaths[&tid];
    let feeds: Vec<_> = tp.points.iter().filter(|p| p.motion == MotionType::Feed).cloned().collect();
    assert_eq!(feeds.len(), 2, "{:?}", tp.points);
    for p in &feeds {
        assert!((p.position.x - f.position.x).hypot(p.position.y - f.position.y) < 1e-6, "off axis {:?}", p.position);
        assert!((p.feed_rate.unwrap() - tap.spindle_rpm * 1.0).abs() < 1e-9, "F = S × P: {p:?}");
    }
    assert_eq!((feeds[0].spindle, feeds[1].spindle), (SpindleState::Cw, SpindleState::Ccw));
    assert!(feeds[1].position.z > feeds[0].position.z);
    assert!(tp.points.last().unwrap().spindle == SpindleState::Cw);
    // The material model keeps the thread ring: removal inside the core.
    assert!((s.cam.toolpath_radius(tid).unwrap() - 4.0).abs() < 1e-9);
    // Export of drilling and tapping.
    let keep = [drill.id, tap.id];
    for o in s.cam_engine.operations.iter_mut() {
        o.enabled = keep.contains(&o.id);
    }
    s.cam.tool_library.machine.tool_change = crate::cam::tool_library::ToolChangeMode::M6ToolTable;
    let dir = tempfile::tempdir().unwrap();
    let export = |s: &mut AppState, mode: TappingMode, name: &str| -> Option<String> {
        s.cam.tool_library.machine.tapping = mode;
        let out = dir.path().join(name);
        let mut d = SaveTo(out.clone());
        commands::run("export.program", s, &mut CommandCtx::new(&mut d, false));
        std::fs::read_to_string(&out).ok()
    };
    assert!(export(&mut s, TappingMode::Unset, "unset.nc").is_none(), "exported without the setting");
    assert!(s.status.contains("Gewindebohren"), "{}", s.status);
    let rigid = export(&mut s, TappingMode::Rigid, "rigid.nc").unwrap_or_else(|| panic!("{}", s.status));
    let part = &rigid[rigid.find("T162 M6").unwrap_or_else(|| panic!("{rigid}"))..];
    assert_eq!(part.lines().filter(|l| l.starts_with("G33.1 ") && l.ends_with(" K1.0000")).count(), 1, "{part}");
    assert!(!part.lines().any(|l| l == "M4" || l.starts_with("G1")), "{part}");
    // Fanuc: M29 and G84 from the start height, the same as G33.1 read back.
    s.cam.tool_library.machine.post = "fanuc".into();
    let fanuc = export(&mut s, TappingMode::Rigid, "fanuc.nc").unwrap_or_else(|| panic!("{}", s.status));
    let part = &fanuc[fanuc.find("T162 M6").unwrap_or_else(|| panic!("{fanuc}"))..];
    assert_eq!(part.lines().filter(|l| l.starts_with("M29 S")).count(), 1, "{part}");
    assert_eq!(part.lines().filter(|l| l.starts_with("G98 G84 ") && l.contains(" R") && l.contains(" F")).count(), 1, "{part}");
    assert!(export(&mut s, TappingMode::Floating, "fanuc_floating.nc").is_none(), "floating holder on a Fanuc");
    assert!(s.status.contains("Fanuc"), "{}", s.status);
    // Haas: G84 alone.
    s.cam.tool_library.machine.post = "haas".into();
    let haas = export(&mut s, TappingMode::Rigid, "haas.nc").unwrap_or_else(|| panic!("{}", s.status));
    let part = &haas[haas.find("T162 M6").unwrap_or_else(|| panic!("{haas}"))..];
    assert_eq!(part.lines().filter(|l| l.contains(" G98 G84 ") && l.contains(" R") && l.contains(" F")).count(), 1, "{part}");
    assert!(!haas.contains("M29"), "{haas}");
    assert!(export(&mut s, TappingMode::Floating, "haas_floating.nc").is_none(), "floating holder on a Haas");
    assert!(s.status.contains("Haas"), "{}", s.status);
    // UCCNC: G33.1 as written, the floating holder with M49 .. M48.
    s.cam.tool_library.machine.post = "uccnc".into();
    let uccnc = export(&mut s, TappingMode::Rigid, "uccnc.nc").unwrap_or_else(|| panic!("{}", s.status));
    let part = &uccnc[uccnc.find("T162\nM6").unwrap_or_else(|| panic!("{uccnc}"))..];
    assert_eq!(part.lines().filter(|l| l.starts_with("G33.1 ") && l.ends_with(" K1.0000")).count(), 1, "{part}");
    let floating = export(&mut s, TappingMode::Floating, "uccnc_floating.nc").unwrap_or_else(|| panic!("{}", s.status));
    assert!(floating.contains("\nM49\n") && floating.contains("\nM4\n") && floating.contains("\nM48\n"), "{floating}");
    s.cam.tool_library.machine.post = "linuxcnc".into();
    let floating = export(&mut s, TappingMode::Floating, "floating.nc").unwrap_or_else(|| panic!("{}", s.status));
    let part = &floating[floating.find("T162 M6").unwrap()..];
    let lines: Vec<&str> = part.lines().collect();
    let m4 = lines.iter().position(|l| *l == "M4").unwrap_or_else(|| panic!("{part}"));
    assert_eq!(lines[m4 - 2], "M49", "{part}");
    assert!(lines[m4 - 1].starts_with("G1 ") && lines[m4 + 1].starts_with("G1 "), "{part}");
    assert_eq!(lines[m4 + 2], "M3", "{part}");
    assert_eq!(lines[m4 + 3], "M48", "{part}");
    assert!(!part.contains("G33.1"));
    for o in s.cam_engine.operations.iter_mut() {
        o.enabled = true;
    }
    // Without the core drilling: not executable.
    s.delete_operation(drill.id);
    let tools: Vec<_> = s.cam.tools.values().cloned().collect();
    s.cam_engine.validate_all(&tools, s.cam.stock.as_ref(), bounds.as_ref());
    let r = s.cam_engine.operation(tap.id).unwrap().clone();
    assert_eq!(r.feasibility, FeasibilityStatus::Infeasible);
    assert!(r.strategy_notes.iter().any(|n| n.contains("Kernloch")), "{:?}", r.strategy_notes);
}

/// The STEP file names a left-hand thread (`M9x1-LH`) and a right-hand
/// M9×1 tap is in the table: the auto plan drills the core hole only and
/// says why; the thread button mills the thread left-hand, it does not tap.
#[test]
fn left_hand_thread_from_step_is_milled_not_tapped() {
    let mut s = gallery_state();
    for t in [
        serde_json::json!({ "number": 162, "name": "GB M9x1", "kind": "tap", "diameter": 9.0, "thread_pitch": 1.0,
            "flutes": 3, "flute_length": 40.0, "overall_length": 90.0 }),
        serde_json::json!({ "number": 161, "name": "GF Ø6", "kind": "thread_mill", "diameter": 6.0,
            "flutes": 3, "flute_length": 30.0, "overall_length": 70.0 }),
    ] {
        s.cam.tool_library.tools.push(serde_json::from_value(t).unwrap());
    }
    let doc = s.document.as_mut().unwrap();
    s.cam_engine.run_recognition(doc).unwrap();
    let bounds = doc.bounding_box;
    let id = s.cam_engine.features.iter().find(|f| f.name.contains("Ø8.000")).expect("Ø8 hole").id;
    let series = crate::cam::thread::ThreadSeries::Metric;
    let thread = crate::cam::feature::FeatureThread {
        series,
        nominal_d: 9.0,
        pitch: 1.0,
        pitch_assumed: false,
        internal: true,
        length: 0.0,
        text: "M9x1-LH".into(),
        class: String::new(),
        modeled_d: None,
        right_hand: false,
    };
    // Projects saved before keep a right-hand thread; the side is stored.
    let mut json = serde_json::to_value(&thread).unwrap();
    assert_eq!(serde_json::from_value::<crate::cam::feature::FeatureThread>(json.clone()).unwrap(), thread);
    json.as_object_mut().unwrap().remove("right_hand");
    assert!(serde_json::from_value::<crate::cam::feature::FeatureThread>(json).unwrap().right_hand);
    s.cam_engine.features.iter_mut().find(|x| x.id == id).unwrap().step_thread = Some(thread);
    s.cam.run_gui_plan_pipeline(&mut s.cam_engine, &mut s.scene, bounds, true).unwrap();
    let ops: Vec<_> = s.cam_engine.operations.iter().filter(|o| o.feature_id == id).cloned().collect();
    assert!(!ops.iter().any(|o| o.kind == OperationKind::Tapping), "{ops:?}");
    let drill = ops.iter().find(|o| o.kind == OperationKind::Drilling).unwrap_or_else(|| panic!("{ops:?}"));
    assert!(drill.strategy_notes.iter().any(|n| n.contains("M9×1 LH") && n.contains("Linksgewinde")), "{:?}", drill.strategy_notes);
    assert!(s.cam_engine.machine_findings.iter().any(|m| m.feature_id == id && !m.blocked && m.reason.contains("Linksgewinde")));
    crate::ui::feature_branch::apply(&mut s, id, crate::ui::feature_branch::FeatureEdit::ThreadInCoreHole(series, 9.0, 1.0));
    let ops: Vec<_> = s.cam_engine.operations.iter().filter(|o| o.feature_id == id).cloned().collect();
    assert!(!ops.iter().any(|o| o.kind == OperationKind::Tapping), "{ops:?}");
    let mill = ops.iter().find(|o| o.kind == OperationKind::ThreadMilling).unwrap_or_else(|| panic!("{}", s.status));
    assert!(!mill.thread.right_hand);
    assert!(s.status.contains("M9×1 LH"), "{}", s.status);
    // The tapping operation added by hand gets no tap either.
    let f = s.cam_engine.feature(id).unwrap().clone();
    let tools: Vec<_> = s.cam.tools.values().cloned().collect();
    let spec = crate::cam::planning::automatic_planner::tap_thread_of(&f).unwrap();
    assert!(crate::cam::planning::automatic_planner::tap_for(&tools, &f, &spec).is_none());
    assert!(crate::cam::planning::automatic_planner::tap_for(&tools, &f, &crate::cam::thread::ThreadSpec { right_hand: true, ..spec }).is_some());
}

/// „Kernloch …?“ in the feature tree: the gallery Ø8 hole is no metric core
/// hole but the one of 3/8-16 UNC (9.525 − 1.5875 = 7.94); accepting the
/// hint makes a Gewindefräsen operation with that thread and the thread
/// mill of the library; afterwards no hint.
#[test]
fn core_hole_hint_makes_a_thread_operation() {
    use crate::cam::thread::{ThreadSeries, core_hole_hint};
    let mut s = gallery_state();
    let doc = s.document.as_mut().unwrap();
    s.cam_engine.run_recognition(doc).unwrap();
    let t: crate::cam::tool_library::LibraryTool = serde_json::from_value(serde_json::json!({
        "number": 161, "name": "GF Ø6", "kind": "thread_mill", "diameter": 6.0,
        "flutes": 3, "flute_length": 30.0, "overall_length": 70.0
    }))
    .unwrap();
    s.cam.tool_library.tools.push(t);
    s.cam.sync_tools_from_library(&mut s.scene).unwrap();
    let f = s.cam_engine.features.iter().find(|f| f.name.contains("Ø8.000")).cloned().expect("Ø8 hole");
    let (se, d, p) = core_hole_hint(&f).expect("hint");
    assert_eq!((se, crate::cam::thread::designation(se, d, p).as_str()), (ThreadSeries::Unc, "3/8-16 UNC"));
    // The core drilling of the hole stays (a thread replaces only a thread).
    let drill = s.cam_engine.add_operation(f.id, OperationKind::Drilling, None, None);
    crate::ui::feature_branch::apply(&mut s, f.id, crate::ui::feature_branch::FeatureEdit::ThreadInCoreHole(se, d, p));
    assert!(s.cam_engine.operation(drill).is_some(), "core drilling removed");
    assert!(!s.cam_engine.machine_findings.iter().any(|m| m.feature_id == f.id), "{:?}", s.cam_engine.machine_findings);
    let op = s
        .cam_engine
        .operations
        .iter()
        .find(|o| o.feature_id == f.id && o.kind == OperationKind::ThreadMilling)
        .unwrap_or_else(|| {
            let ops: Vec<_> = s.cam_engine.operations.iter().map(|o| (o.feature_id, o.kind, o.strategy_notes.clone())).collect();
            panic!("{} {:?} {ops:?}", s.status, f.id)
        });
    assert_eq!(op.thread.series, ThreadSeries::Unc);
    assert!((op.thread.nominal_d - 9.525).abs() < 1e-9 && (op.thread.pitch - 1.5875).abs() < 1e-9);
    let tool = op.tool_id.and_then(|t| s.cam.tools.get(&t)).expect("thread mill chosen");
    assert_eq!(tool.kind, crate::cam::tool::ToolKind::ThreadMill);
    assert!(s.status.contains("3/8-16 UNC angelegt"), "{}", s.status);
    // A metric core hole: Ø8.5 → M10.
    let mut m10 = f.clone();
    m10.dimensions.primary = 8.5;
    assert_eq!(core_hole_hint(&m10), Some((ThreadSeries::Metric, 10.0, 1.5)));
    // No table thread with a Ø7.5 core hole: no hint.
    m10.dimensions.primary = 7.5;
    assert_eq!(core_hole_hint(&m10), None);
}

/// Threads from STEP (NIST AP242 test models): CTC 04 „4X M12x1.75-6H“ on
/// the Ø10.2 core holes, 12 thread cylinders Ø8 without text (pitch
/// assumed); STC 10 „2X M3 x 0.5-6g“ on holes modelled at Ø3 — their Ø
/// becomes the core Ø2.5, the drilling notes it, the hint makes the thread.
#[test]
fn threads_from_nist_step_files() {
    use crate::cam::feature::FeatureKind;
    let dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/nist");
    let load = |name: &str| {
        let (doc, scene) = StepImporter::new(OcctKernel::new()).import(&dir.join(name), 0.5).expect("import");
        let mut s = AppState::new();
        s.cam.tool_library = ToolLibrary::default();
        s.scene = scene;
        s.document = Some(doc);
        let doc = s.document.as_mut().unwrap();
        let summary = s.cam_engine.run_recognition(doc).unwrap();
        (s, summary)
    };
    let (s, summary) = load("nist_ctc_04_asme1_ap242-e1.stp");
    eprintln!("CTC04: {summary}");
    let threaded: Vec<_> = s.cam_engine.features.iter().filter_map(|f| f.step_thread.as_ref().map(|t| (f, t))).collect();
    for (f, t) in &threaded {
        eprintln!("  {} Ø{:.3} {:?} M{}×{} assumed {} len {} modeled {:?}", f.name, f.dimensions.primary, f.kind, t.nominal_d, t.pitch, t.pitch_assumed, t.length, t.modeled_d);
    }
    let m12: Vec<_> = threaded.iter().filter(|(_, t)| t.text == "4X M12x1.75-6H").collect();
    assert_eq!(m12.len(), 4, "{summary}");
    for (f, t) in &m12 {
        assert_eq!(f.kind, FeatureKind::Hole);
        assert!((f.dimensions.primary - 10.2).abs() < 0.01 && t.modeled_d.is_none() && t.length == 25.0, "{}", f.name);
        assert_eq!(t.class, "6H");
    }
    assert!(summary.contains("Gewinde aus STEP"), "{summary}");

    let (mut s, summary) = load("nist_stc_10_asme1_ap242-e2.stp");
    eprintln!("STC10: {summary}");
    let m3: Vec<_> = s.cam_engine.features.iter().filter(|f| f.step_thread.is_some()).cloned().collect();
    for f in &m3 {
        eprintln!("  {} Ø{:.3} {:?}", f.name, f.dimensions.primary, f.step_thread);
    }
    assert!(!m3.is_empty(), "{summary}");
    for f in &m3 {
        let t = f.step_thread.as_ref().unwrap();
        assert_eq!((t.nominal_d, t.pitch, t.modeled_d), (3.0, 0.5, Some(3.0)), "{}", f.name);
        assert!((f.dimensions.primary - 2.5).abs() < 1e-9, "{}", f.name);
    }
    // The auto plan drills the core hole and says why.
    let bounds = s.document.as_ref().unwrap().bounding_box;
    s.cam.run_gui_plan_pipeline(&mut s.cam_engine, &mut s.scene, bounds, false).ok();
    let f = &m3[0];
    let drill = s.cam_engine.operations.iter().find(|o| o.feature_id == f.id && o.kind == OperationKind::Drilling);
    if let Some(d) = drill {
        assert!(d.strategy_notes.iter().any(|n| n.starts_with("Kernloch Ø2.50 für M3 (")), "{:?}", d.strategy_notes);
    }
    // The hint makes the thread with the file's values.
    let t = f.step_thread.clone().unwrap();
    crate::ui::feature_branch::apply(&mut s, f.id, crate::ui::feature_branch::FeatureEdit::ThreadInCoreHole(t.series, t.nominal_d, t.pitch));
    let op = s.cam_engine.operations.iter().find(|o| o.feature_id == f.id && o.kind == OperationKind::ThreadMilling).expect("thread op");
    assert_eq!((op.thread.nominal_d, op.thread.pitch, op.thread.internal), (3.0, 0.5, true));
    let site = crate::cam::thread::site_of(f.kind, f.dimensions.primary, f.dimensions.depth, f.hole_kind);
    assert_eq!(op.thread.resolve(&site).map(|r| r.designation()), Ok("M3".to_string()));
}

/// Import placement: the part's XY centre onto the table middle, its
/// underside onto the table top, after the recognition — features (with
/// their STEP threads) and the work offset move along; switched off nothing
/// moves.
#[test]
fn import_places_the_part_on_the_table_middle() {
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/nist/nist_ctc_04_asme1_ap242-e1.stp");
    for on in [true, false] {
        let (doc, scene) = StepImporter::new(OcctKernel::new()).import(&path, 0.5).expect("import");
        let mut s = AppState::new();
        s.cam.tool_library = ToolLibrary::default();
        s.scene = scene;
        s.document = Some(doc);
        s.place_on_table_on_import = on;
        let doc = s.document.as_mut().unwrap();
        s.cam_engine.run_recognition(doc).unwrap();
        let model: Vec<_> = s.scene.objects.iter().filter(|o| o.cad_body_id.is_some()).map(|o| o.id).collect();
        let bb0 = crate::cam::CamSession::union_cad_aabb(&s.scene, &model).unwrap();
        let hole0 = s.cam_engine.features.iter().find(|f| f.step_thread.as_ref().is_some_and(|t| t.text.contains("M12"))).unwrap().clone();
        let wcs0 = s.cam_engine.wcs.active_frame().origin;
        let msg = s.place_model_on_table();
        let bb = crate::cam::CamSession::union_cad_aabb(&s.scene, &model).unwrap();
        let hole = s.cam_engine.feature(hole0.id).unwrap().clone();
        let shift = (bb.min + bb.max) * 0.5 - (bb0.min + bb0.max) * 0.5;
        if on {
            eprintln!("{msg:?} shift {shift:?}");
            let c = (bb.min + bb.max) * 0.5;
            assert!(c.x.abs() < 1e-6 && c.y.abs() < 1e-6, "{c:?}");
            assert!(bb.min.z.abs() < 1e-9, "underside on the table top: {}", bb.min.z);
            assert!((s.cam_engine.workpiece_z - shift.z).abs() < 1e-9);
            assert!(msg.as_deref().is_some_and(|m| m.starts_with("Auf Tischmitte gesetzt")), "{msg:?}");
            assert!(shift.length() > 100.0, "the NIST part lies off the origin");
        } else {
            assert!(msg.is_none() && shift.length() < 1e-9);
        }
        // Features, STEP threads and the work offset move with the part.
        assert!((hole.position - hole0.position - shift).length() < 1e-9, "{:?} → {:?}", hole0.position, hole.position);
        assert_eq!(hole.step_thread, hole0.step_thread);
        assert!((s.cam_engine.wcs.active_frame().origin - wcs0 - shift).length() < 1e-9);
    }
}

/// Open counterbore / countersink of a drilled hole blocks the export until an
/// operation makes it or the user says it is made elsewhere.
#[test]
fn open_hole_steps_block_export() {
    use crate::cam::feature::HoleStep;
    use crate::cam::tool::ToolKind;
    let mut s = gallery_state();
    let doc = s.document.as_mut().unwrap();
    s.cam_engine.run_recognition(doc).unwrap();
    let bounds = doc.bounding_box;
    s.cam
        .run_gui_plan_pipeline(&mut s.cam_engine, &mut s.scene, bounds, true)
        .unwrap();
    let drills: Vec<_> = s
        .cam_engine
        .operations
        .iter()
        .filter(|o| o.kind == OperationKind::Drilling && o.toolpath_id.is_some())
        .cloned()
        .collect();
    for o in &drills {
        let f = s.cam_engine.features.iter().find(|f| f.id == o.feature_id).unwrap();
        eprintln!("STEPS {} {:?} {:?}", f.name, f.hole_steps, s.cam.open_hole_steps(&s.cam_engine, o));
        assert_eq!(s.cam.open_hole_steps(&s.cam_engine, o), None, "{}", f.name);
    }
    let o = drills
        .iter()
        .find(|o| s.cam_engine.features.iter().any(|f| f.id == o.feature_id && f.name.contains("Ø8.000")))
        .unwrap()
        .clone();
    let fi = s.cam_engine.features.iter().position(|f| f.id == o.feature_id).unwrap();
    s.cam_engine.features[fi].hole_steps.push(HoleStep { diameter: 14.0, depth: 3.0 });
    // Only the step is asked for here, not that the path was made without it.
    s.cam.path_features = Some(crate::cam::session::parked::feature_keys(&s.cam_engine));
    let why = s.cam.open_hole_steps(&s.cam_engine, &o).unwrap();
    assert!(why.contains("Ø14.00×3.00"), "{why}");
    s.cam.active_toolpath = o.toolpath_id;
    s.cam.active_tool = o.tool_id;
    assert!(!export(&mut s));
    assert!(s.status.contains("Offene Stufe"), "{}", s.status);
    for (kind, tool_kind, dia, cone, ok) in [
        (OperationKind::PocketMilling, ToolKind::EndMill, 6.0, false, true),
        (OperationKind::Drilling, ToolKind::Drill, 14.0, false, true),
        (OperationKind::Drilling, ToolKind::Drill, 12.0, false, false),
        (OperationKind::PocketMilling, ToolKind::EndMill, 6.0, true, false),
        (OperationKind::ContourMilling, ToolKind::ChamferMill, 16.0, true, true),
    ] {
        s.cam_engine.features[fi].taper_angle_deg = cone.then_some(45.0);
        let mut t = CuttingToolSpec::end_mill(ToolId(9_700), "x", dia);
        t.kind = tool_kind;
        s.cam.tools.insert(t.id, t);
        let id = s.cam_engine.add_operation(o.feature_id, kind, None, None);
        let other = s.cam_engine.operation_mut(id).unwrap();
        other.tool_id = Some(ToolId(9_700));
        other.toolpath_id = o.toolpath_id;
        assert_eq!(
            s.cam.open_hole_steps(&s.cam_engine, &o).is_none(),
            ok,
            "{kind:?} {tool_kind:?} Ø{dia} cone {cone}"
        );
        s.cam_engine.operations.retain(|x| x.id != id);
    }
    s.cam_engine.features[fi].taper_angle_deg = None;
    let mut said = o.clone();
    said.steps_elsewhere = true;
    assert_eq!(s.cam.open_hole_steps(&s.cam_engine, &said), None);
    // The bore itself stays protected.
    s.cam.tools.get_mut(&o.tool_id.unwrap()).unwrap().diameter = 7.0;
    assert!(s.cam.undersized_hole(&s.cam_engine, &said).is_some());
}

/// Reaming / thread: the undersize is meant, with a plausibility note; nothing
/// else is released and it survives the project.
#[test]
fn bore_finish_allows_undersize() {
    use crate::cam::operations::BoreFinish as B;
    assert!(B::Thread.warning(8.5, 10.0).is_none());
    assert!(B::Thread.warning(6.8, 8.0).is_none());
    assert!(B::Thread.warning(3.3, 4.0).is_none());
    assert!(B::Thread.warning(8.0, 10.0).unwrap().contains("8.50"));
    assert!(B::Thread.warning(8.0, 9.3).unwrap().contains("kein metrisches"));
    assert!(B::Reaming.warning(9.8, 10.0).is_none());
    assert!(B::Reaming.warning(8.0, 10.0).is_some());

    let mut s = gallery_state();
    no_small_mills(&mut s);
    let doc = s.document.as_mut().unwrap();
    s.cam_engine.run_recognition(doc).unwrap();
    let bounds = doc.bounding_box;
    s.cam
        .run_gui_plan_pipeline(&mut s.cam_engine, &mut s.scene, bounds, true)
        .unwrap();
    let id = s
        .cam_engine
        .operations
        .iter()
        .find(|o| o.strategy_notes.iter().any(|n| n.starts_with("Untermaß:")))
        .expect("Ø10 bore")
        .id;
    for how in [B::Thread, B::Reaming] {
        s.cam_engine.operation_mut(id).unwrap().bore_finish = Some(how);
        s.cam
            .generate_planned_toolpaths(&mut s.cam_engine, &mut s.scene)
            .unwrap();
        let op = s.cam_engine.operation(id).unwrap().clone();
        let notes: Vec<_> = op
            .strategy_notes
            .iter()
            .filter(|n| n.starts_with("Untermaß:") || n.starts_with("Bohrung separat"))
            .collect();
        assert_eq!(notes.len(), 1, "{notes:?}");
        assert!(notes[0].contains(how.label_de()) && notes[0].contains("Achtung"), "{notes:?}");
        let tid = op.toolpath_id.unwrap();
        assert_eq!(s.cam.assert_hole_export_allowed(tid, &s.cam_engine), Ok(()));
        let back: crate::cam::operations::CamOperation =
            serde_json::from_str(&serde_json::to_string(&op).unwrap()).unwrap();
        assert_eq!(back.bore_finish, Some(how));
        // Open steps stay blocked.
        let mut e = s.cam_engine.features.iter_mut().find(|f| f.id == op.feature_id).unwrap();
        let keep = e.hole_steps.clone();
        e.hole_steps.push(crate::cam::feature::HoleStep { diameter: 16.0, depth: 3.0 });
        assert!(s.cam.assert_hole_export_allowed(tid, &s.cam_engine).is_err());
        e = s.cam_engine.features.iter_mut().find(|f| f.id == op.feature_id).unwrap();
        e.hole_steps = keep;
    }
    s.cam_engine.operation_mut(id).unwrap().bore_finish = None;
    let tid = s.cam_engine.operation(id).unwrap().toolpath_id.unwrap();
    assert!(s.cam.assert_hole_export_allowed(tid, &s.cam_engine).is_err());
}

/// Allowance below the part: through features are named, the button makes the
/// stock flush (kept when the part moves), then the plate is suggested.
#[test]
fn stock_allowance_below_is_reported_and_removed() {
    let dir = tempfile::tempdir().unwrap();
    let (doc, scene) = StepImporter::new(OcctKernel::new())
        .import(&through_part(dir.path(), -1.0), 0.2)
        .unwrap();
    let mut s = AppState::new();
    s.cam.tool_library = ToolLibrary::default();
    s.scene = scene;
    s.document = Some(doc);
    let d = s.document.as_mut().unwrap();
    s.cam_engine.run_recognition(d).unwrap();
    let bb = d.bounding_box.unwrap();
    s.cam
        .run_gui_plan_pipeline(&mut s.cam_engine, &mut s.scene, Some(bb), true)
        .unwrap();
    s.cam.add_machine_table(&mut s.scene).unwrap();
    s.cam.add_fixtures(&mut s.scene).unwrap();
    let (ops, left) = s
        .cam
        .ops_stopped_by_bottom_stock(&s.cam_engine, &s.scene)
        .expect("2 mm below");
    eprintln!("BOTTOM {ops:?} {left}");
    assert!((left - 2.0).abs() < 1e-5);
    // The two through-openings (Taschenfräsen, one operation each) and the
    // outer contour (cut to the part bottom) stop at the stock below.
    assert!(
        ops.iter().filter(|o| o.contains("Durchbruch")).count() == 2
            && ops.iter().any(|o| o.contains("Konturfräsen"))
            && ops.len() == 3,
        "{ops:?}"
    );
    assert!(s.cam.ops_reaching_underside(&s.cam_engine).is_empty());
    let before = s.cam.stock.as_ref().unwrap().aabb;
    s.cam.tool_library.machine.work_envelope = Some(crate::cam::tool_library::WorkEnvelope {
        x_min: -300.0,
        x_max: 300.0,
        y_min: -400.0,
        y_max: 400.0,
        z_min: 0.0,
        z_max: 150.0,
    });
    s.cam.sync_work_envelope();
    let env = s.cam.work_envelope.unwrap();
    // Flush below, then (as the app does) laid back onto the table: the
    // part loses the lift the 2 mm below had given it.
    let lift = s.cam_engine.workpiece_z;
    s.cam.flush_stock_bottom(&mut s.scene).unwrap();
    s.seat_on_table();
    assert!(s.cam_engine.workpiece_z.abs() < 1e-6, "{lift} → {}", s.cam_engine.workpiece_z);
    let st = s.cam.stock.clone().unwrap();
    assert!((st.aabb.min.z - bb.min.z).abs() < 1e-6);
    assert!((st.aabb.max - (before.max - glam::DVec3::Z * lift)).length() < 1e-6 && st.aabb.min.x == before.min.x);
    assert!((s.cam.table_aabb().max.z - bb.min.z).abs() < 1e-6);
    // The envelope is the machine's: the stock moving its table does not
    // move it (the shown table takes its 20 mm, Z 0 its top).
    let e = s.cam.work_envelope.unwrap();
    assert_eq!(e, env);
    assert_eq!((e.min.z, e.max.z), (0.0, 130.0));
    let jaw = s.cam.fixture_object_ids()[0];
    let foot = s.scene.get(jaw).unwrap().bounding_box.unwrap().min.z;
    assert!((foot - bb.min.z).abs() < 1e-6, "jaw foot {foot}");
    // Laid onto the table again: the paths made for the old place are gone.
    assert!(s.cam.toolpaths.is_empty(), "paths of the old place must go");
    let _ = s.cam.generate_planned_toolpaths(&mut s.cam_engine, &mut s.scene);
    assert!(s.cam.ops_stopped_by_bottom_stock(&s.cam_engine, &s.scene).is_none());
    // Through-openings (one operation each) and the outer contour reach the underside.
    assert_eq!(s.cam.ops_reaching_underside(&s.cam_engine).len(), 3);
    // Survives the project and a realignment to the part.
    let json = serde_json::to_string(&s.cam.to_project(None, &s.scene)).unwrap();
    let project = serde_json::from_str(&json).unwrap();
    s.cam.apply_project(&mut s.scene, &project).unwrap();
    assert!(s.cam.stock.as_ref().unwrap().bottom_flush);
    let root = s
        .scene
        .objects
        .iter()
        .find(|o| o.cad_body_id.is_some())
        .unwrap()
        .id;
    s.cam.realign_stock_to_workpiece(&mut s.scene, root);
    let z = s.cam.stock.as_ref().unwrap().aabb.min.z;
    assert!((z - bb.min.z).abs() < 1e-5, "{z}");
}

/// A refusal names what is missing and where to fix it.
#[test]
fn export_refusal_names_what_is_missing() {
    let mut s = state_with_path(HARMLESS);
    // No holder, fixtures unconfirmed: the user's responsibility, exported.
    s.cam.revoke_clamping(None);
    s.cam.tools.get_mut(&ToolId(9_101)).unwrap().assembly_cad = None;
    assert!(export(&mut s), "{}", s.status);
    use_mounted_tool(&mut s);
    assert!(export(&mut s), "{}", s.status);
    // The table counts in its standard pose even when it is not loaded.
    s.cam.clear_machine(&mut s.scene);
    s.cam.confirm_clamping(None, &s.scene).unwrap();
    assert!(export(&mut s), "{}", s.status);
    let mut s = state_with_path(FEED_INTO_TABLE);
    s.cam.clear_machine(&mut s.scene);
    s.cam.confirm_clamping(None, &s.scene).unwrap();
    assert!(!export(&mut s), "cut into the unloaded table was exported");
    assert!(s.status.contains("Kollision"), "{}", s.status);
    // A collision is named as one.
    let mut s = state_with_path(FEED_THROUGH_JAW);
    assert!(!export(&mut s));
    assert!(
        s.status.contains("Kollision") && !s.status.contains("keine Kollision"),
        "{}",
        s.status
    );
}

/// Measurement: which planned gallery paths leave the real export command, with
/// the default envelope and with exact tool assemblies, and why not.
#[test]
#[ignore = "measurement"]
fn measure_gallery_export() {
    for exact in [false, true] {
        let mut s = gallery_state();
        let doc = s.document.as_mut().unwrap();
        s.cam_engine.run_recognition(doc).unwrap();
        let bounds = doc.bounding_box;
        s.cam
            .run_gui_plan_pipeline(&mut s.cam_engine, &mut s.scene, bounds, true)
            .unwrap();
        s.cam.add_machine_table(&mut s.scene).unwrap();
        s.cam.add_fixtures(&mut s.scene).unwrap();
        if exact {
            let dir = std::env::temp_dir().join("cam_export_collision_tools");
            std::fs::create_dir_all(&dir).unwrap();
            for t in s.cam.tools.values_mut() {
                if let Err(e) = attach_verified_cad_cylinder_assembly(t, &dir) {
                    eprintln!("CAD {}: {e:?}", t.name);
                }
            }
        }
        eprintln!("MEX env {:?} stock {:?}", s.cam.work_envelope, s.cam.stock.as_ref().map(|b| b.aabb));
        let mut ok = 0;
        let ops = s.cam_engine.operations.clone();
        for op in ops.iter().filter(|o| o.toolpath_id.is_some()) {
            s.cam.active_toolpath = op.toolpath_id;
            s.cam.active_tool = op.tool_id;
            let t0 = std::time::Instant::now();
            let done = export(&mut s);
            let ms = t0.elapsed().as_millis();
            collision_check(&mut s);
            eprintln!("MEX check {:?} {:?} {ms} ms", s.cam.collision_diagnostic.check_status, s.cam.collision_diagnostic.items.iter().map(|i| i.message.clone()).collect::<Vec<_>>());
            ok += done as usize;
            let minz = s.cam.toolpaths[&op.toolpath_id.unwrap()].aabb();
            if op.kind == OperationKind::ContourMilling {
                if let Some(d) = &s.cam.last_classical_export_diagnosis {
                    for l in &d.coverage_lines {
                        eprintln!("COV {exact} {l}");
                    }
                }
            }
            eprintln!("MEX exact {exact} {done} {} axis {:?} bb {:?} :: {}", op.name, op.approach, minz, s.status);
        }
        eprintln!("MEX exact {exact} total {ok}");
    }
}

/// Writes the NC files of the gallery plan to `$CAM_NC_DUMP` for inspection.
#[test]
#[ignore = "measurement"]
fn dump_gallery_nc() {
    let Some(dir) = std::env::var_os("CAM_NC_DUMP").map(PathBuf::from) else {
        return;
    };
    let mut s = gallery_state();
    let lib = &mut s.cam.tool_library;
    lib.import_fusion_holders_json(&Path::new(env!("CARGO_MANIFEST_DIR")).join("appdata/tools/holder.json"))
        .unwrap();
    let h = lib.holders.iter().find(|h| h.name.contains("ER16")).unwrap().name.clone();
    for t in &mut lib.tools {
        t.holder = h.clone();
        t.shank_diameter = t.diameter;
        t.stickout = t.shoulder_length.max(t.flute_length).max(t.diameter) + 15.0;
        t.overall_length = t.overall_length.max(t.stickout + 30.0);
    }
    s.cam.sync_tools_from_library(&mut s.scene).unwrap();
    let doc = s.document.as_mut().unwrap();
    s.cam_engine.run_recognition(doc).unwrap();
    let bounds = doc.bounding_box;
    s.cam
        .run_gui_plan_pipeline(&mut s.cam_engine, &mut s.scene, bounds, true)
        .unwrap();
    s.cam.add_machine_table(&mut s.scene).unwrap();
    s.cam.add_fixtures(&mut s.scene).unwrap();
    for (i, op) in s.cam_engine.operations.clone().iter().enumerate() {
        if op.toolpath_id.is_none() {
            continue;
        }
        if op.kind == OperationKind::Drilling {
            let f = s.cam_engine.features.iter().find(|f| f.id == op.feature_id).unwrap();
            eprintln!("DRILL {i} {} steps {:?} tool D{} {:?} {:?} warn {:?}", f.name, f.hole_steps, s.cam.tools[&op.tool_id.unwrap()].diameter, op.feasibility, op.strategy_notes, s.cam_engine.machine_findings.iter().filter(|m| format!("{m:?}").contains("ohr")).count());
        }
        let setup = op.setup_id.and_then(|i| s.cam_engine.setup(i)).cloned();
        s.cam.confirm_clamping(setup.as_ref(), &s.scene).unwrap();
        s.cam.active_toolpath = op.toolpath_id;
        s.cam.active_tool = op.tool_id;
        for cmd in ["export.world", "export.wcs"] {
            let mut d = SaveTo(dir.join(format!("{i:02}_{cmd}.ngc")));
            commands::run(cmd, &mut s, &mut CommandCtx::new(&mut d, false));
            eprintln!("DUMP {i} {cmd} {} {:?}: {}", op.name, setup.as_ref().map(|s| (s.frame.origin, s.wcs_slot)), s.status);
        }
    }
}

/// Plate 120×80×10 with a through pocket 40×30 (corners R6) and a through slot
/// 40×10 (round ends), written as STEP.
fn through_part(dir: &Path, floor: f64) -> PathBuf {
    use opencascade::primitives::Shape;
    let boxed = |x0: f64, y0: f64, x1: f64, y1: f64| {
        Shape::box_from_corners(dvec3(x0, y0, floor), dvec3(x1, y1, 11.0))
    };
    let post = |x: f64, y: f64, r: f64| Shape::cylinder(dvec3(x, y, floor), r, glam::DVec3::Z, 11.0 - floor);
    let mut s = Shape::box_from_corners(dvec3(0.0, 0.0, 0.0), dvec3(120.0, 80.0, 10.0));
    let mut cut = |tool: &Shape| s = s.subtract(tool).into();
    // Pocket 10..50 × 25..55.
    cut(&boxed(16.0, 25.0, 44.0, 55.0));
    cut(&boxed(10.0, 31.0, 50.0, 49.0));
    for (x, y) in [(16.0, 31.0), (44.0, 31.0), (16.0, 49.0), (44.0, 49.0)] {
        cut(&post(x, y, 6.0));
    }
    // Slot 65..105 × 35..45.
    cut(&boxed(70.0, 35.0, 100.0, 45.0));
    cut(&post(70.0, 40.0, 5.0));
    cut(&post(100.0, 40.0, 5.0));
    let s = s.clean();
    let path = dir.join("through.step");
    crate::cad::step_io::write_step(&s, &path).unwrap();
    path
}

/// Measurement: finishing of the same pocket with a floor and as an opening.
#[test]
#[ignore = "measurement"]
fn measure_finishing_residuals() {
    for floor in [2.0, -1.0] {
        for dia in [6.0, 8.0, 12.0] {
            let dir = tempfile::tempdir().unwrap();
            let (doc, scene) = StepImporter::new(OcctKernel::new())
                .import(&through_part(dir.path(), floor), 0.2)
                .unwrap();
            let mut s = AppState::new();
            s.cam.tool_library = ToolLibrary::default();
            s.scene = scene;
            s.document = Some(doc);
            let d = s.document.as_mut().unwrap();
            s.cam_engine.run_recognition(d).unwrap();
            let bb = d.bounding_box.unwrap();
            s.cam.run_gui_plan_pipeline(&mut s.cam_engine, &mut s.scene, Some(bb), true).unwrap();
            let mut sb = s.cam.stock.as_ref().unwrap().aabb;
            sb.min.z = lifted(&s, bb).min.z;
            s.cam.set_stock_box(&mut s.scene, StockBox::from_aabb(sb, 0.0)).unwrap();
            put_plate(&mut s, Some(Default::default()));
            let tool = s.cam.tools.values().find(|t| t.diameter == dia && t.kind == crate::cam::tool::ToolKind::EndMill).unwrap().id;
            for o in &mut s.cam_engine.operations {
                if o.kind == OperationKind::PocketMilling {
                    o.tool_id = Some(tool);
                }
            }
            let _ = s.cam.generate_planned_toolpaths(&mut s.cam_engine, &mut s.scene);
            for o in s.cam_engine.operations.iter().filter(|o| o.kind == OperationKind::PocketMilling) {
                eprintln!("FIN floor {floor} D{dia} {} path {} {:?}", o.name, o.toolpath_id.is_some(), o.strategy_notes.iter().rev().find(|n| n.starts_with("Regionen")));
            }
        }
    }
}

/// Through pocket and slot: two features with their own outline, refused without
/// the plate, cut 0.5 mm into it with it, exported; nothing left standing.
#[test]
fn through_openings_are_planned_and_cut() {
    use crate::cam::feature::FeatureKind;
    let dir = tempfile::tempdir().unwrap();
    let (doc, scene) = StepImporter::new(OcctKernel::new())
        .import(&through_part(dir.path(), -1.0), 0.2)
        .unwrap();
    let mut s = AppState::new();
    s.cam.tool_library = ToolLibrary::default();
    let lib = &mut s.cam.tool_library;
    lib.import_fusion_holders_json(&Path::new(env!("CARGO_MANIFEST_DIR")).join("appdata/tools/holder.json"))
        .unwrap();
    let h = lib.holders.iter().find(|h| h.name.contains("ER16")).unwrap().name.clone();
    for t in &mut lib.tools {
        t.holder = h.clone();
        t.shank_diameter = t.diameter;
        t.stickout = t.shoulder_length.max(t.flute_length).max(t.diameter) + 15.0;
        t.overall_length = t.overall_length.max(t.stickout + 30.0);
    }
    s.scene = scene;
    // Into the part's scene: tool objects of another scene, taken out later
    // by their number, took the part out of this one.
    s.cam.sync_tools_from_library(&mut s.scene).unwrap();
    s.document = Some(doc);
    let d = s.document.as_mut().unwrap();
    s.cam_engine.run_recognition(d).unwrap();
    let bb = d.bounding_box.unwrap();
    let pockets: Vec<_> = s
        .cam_engine
        .features
        .iter()
        .filter(|f| f.kind == FeatureKind::Pocket)
        .cloned()
        .collect();
    let mut dims: Vec<_> = pockets
        .iter()
        .map(|f| {
            assert!(f.name.starts_with("Durchbruch"), "{}", f.name);
            assert!(f.boundary_polyline.len() > 8);
            assert!(f.boundary_polyline.iter().all(|p| p.z.abs() < 1e-6));
            (f.dimensions.primary.round() as i32, f.dimensions.secondary.round() as i32)
        })
        .collect();
    dims.sort();
    assert_eq!(dims, [(40, 10), (40, 30)]);
    s.cam
        .run_gui_plan_pipeline(&mut s.cam_engine, &mut s.scene, Some(bb), true)
        .unwrap();
    let mut sb = s.cam.stock.as_ref().unwrap().aabb;
    sb.min.z = lifted(&s, bb).min.z;
    s.cam.set_stock_box(&mut s.scene, StockBox::from_aabb(sb, 0.0)).unwrap();
    s.seat_on_table();
    s.cam.add_machine_table(&mut s.scene).unwrap();
    // Smaller than the corner radius (R6) and the slot (10).
    let tool = s
        .cam
        .tools
        .values()
        .find(|t| t.diameter == 6.0 && t.kind == crate::cam::tool::ToolKind::EndMill)
        .unwrap()
        .id;
    let ops: Vec<_> = s
        .cam_engine
        .operations
        .iter()
        .filter(|o| o.kind == OperationKind::PocketMilling)
        .map(|o| o.id)
        .collect();
    // Taschenfräsen: one operation per pocket.
    assert_eq!(ops.len(), 2);
    for id in &ops {
        s.cam_engine.operation_mut(*id).unwrap().tool_id = Some(tool);
    }
    let _ = s.cam.generate_planned_toolpaths(&mut s.cam_engine, &mut s.scene);
    for id in &ops {
        let o = s.cam_engine.operation(*id).unwrap();
        assert!(o.toolpath_id.is_none());
        assert!(
            o.strategy_notes.last().unwrap().contains("Opferplatte einlegen"),
            "{:?}",
            o.strategy_notes.last()
        );
    }
    // The two through-pockets (one operation each) and the outer contour
    // reach the underside.
    assert_eq!(s.cam.ops_reaching_underside(&s.cam_engine).len(), 3);
    put_plate(&mut s, Some(Default::default()));
    let bb = lifted(&s, bb);
    let r = s.cam.generate_planned_toolpaths(&mut s.cam_engine, &mut s.scene);
    eprintln!("OPEN {r:?}");
    let stock = s.cam.stock.clone().unwrap();
    let mut vol = crate::cam::rest_volume3d::RestVolume3D::from_stock_ex(&stock, 0.5, 512);
    for id in &ops {
        let o = s.cam_engine.operation(*id).unwrap().clone();
        let tid = o.toolpath_id.unwrap_or_else(|| panic!("{} {:?}", o.name, o.strategy_notes));
        let tp = s.cam.toolpaths[&tid].clone();
        let low = tp.aabb().unwrap().min.z - bb.min.z;
        vol.apply_toolpath_append(
            &tp,
            1.0,
            3.0,
            glam::DVec3::Z,
            crate::cam::heightfield::RemovalProfile::FlatEnd,
            s.cam.tools[&tool].flute_length,
        );
        let setup = o.setup_id.and_then(|i| s.cam_engine.setup(i)).cloned();
        s.cam.confirm_clamping(setup.as_ref(), &s.scene).unwrap();
        s.cam.active_toolpath = Some(tid);
        s.cam.active_tool = o.tool_id;
        let done = export(&mut s);
        eprintln!("OPEN {} low {low:.4} export {done} {}", o.name, s.status);
        assert!((low + 0.5).abs() < 1e-5, "{low}");
        assert!(done, "{}: {}", o.name, s.status);
    }
    // Every cell well inside the outlines is gone, the web around stays.
    let gone = |x: f64, y: f64, z: f64| {
        let p = dvec3(x, y, z);
        let e = glam::DVec3::splat(1e-6);
        let mut occ = false;
        vol.for_each_overlapping_cell(&Aabb { min: p - e, max: p + e }, |_, _, _, o| occ |= o);
        !occ
    };
    for z in [0.5, 5.0, 9.5].map(|z| z + s.cam_engine.workpiece_z) {
        for (x0, x1, y0, y1) in [(11.0, 49.0, 32.0, 48.0), (17.0, 43.0, 26.0, 54.0), (70.0, 100.0, 36.0, 44.0)] {
            for i in 0..=20 {
                for k in 0..=20 {
                    let x = x0 + (x1 - x0) * i as f64 / 20.0;
                    let y = y0 + (y1 - y0) * k as f64 / 20.0;
                    assert!(gone(x, y, z), "left at ({x}, {y}, {z})");
                }
            }
        }
        for (x, y) in [(9.0, 40.0), (51.0, 40.0), (30.0, 24.0), (30.0, 56.0), (64.0, 40.0), (106.0, 40.0), (85.0, 34.0), (85.0, 46.0)] {
            assert!(!gone(x, y, z), "cut away at ({x}, {y}, {z})");
        }
    }
}

/// Measurement: features and planned operations of every STEP sample, one line
/// each — compared before / after a recognition change.
#[test]
#[ignore = "measurement"]
fn dump_recognition() {
    let root = Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/testdata"));
    let mut files: Vec<PathBuf> = ["", "phase7_1", "phase8", "phase9"]
        .iter()
        .flat_map(|d| std::fs::read_dir(root.join(d)).unwrap())
        .map(|e| e.unwrap().path())
        .filter(|p| p.extension().is_some_and(|e| e == "step"))
        .collect();
    files.sort();
    for path in files {
        let name = path.strip_prefix(root).unwrap().display().to_string();
        let Ok((doc, scene)) = StepImporter::new(OcctKernel::new()).import(&path, 0.2) else {
            eprintln!("REC {name} | import failed");
            continue;
        };
        let mut s = AppState::new();
        s.cam.tool_library = ToolLibrary::default();
        s.scene = scene;
        s.document = Some(doc);
        let d = s.document.as_mut().unwrap();
        if s.cam_engine.run_recognition(d).is_err() {
            eprintln!("REC {name} | recognition failed");
            continue;
        }
        let bb = d.bounding_box;
        let r = s.cam.run_gui_plan_pipeline(&mut s.cam_engine, &mut s.scene, bb, true);
        eprintln!("REC {name} | plan {}", r.is_ok());
        let mut lines: Vec<String> = s
            .cam_engine
            .features
            .iter()
            .map(|f| format!("F {:?} {} z{:.2} d{:.2} poly{}", f.kind, f.name, f.position.z, f.dimensions.depth, f.boundary_polyline.len()))
            .chain(s.cam_engine.operations.iter().map(|o| {
                let z = o.toolpath_id.and_then(|t| s.cam.toolpaths.get(&t)).and_then(|t| t.aabb()).map(|b| format!("{:.2}", b.min.z));
                format!("O {:?} {} D{:?} low {z:?}", o.kind, o.name, o.tool_id.and_then(|t| s.cam.tools.get(&t)).map(|t| t.diameter))
            }))
            .collect();
        lines.sort();
        for l in lines {
            eprintln!("REC {name} | {l}");
        }
    }
}

/// Overrun beside the stock is a note, not a collision; the playback card never
/// draws two texts over each other and keeps inside its frame.
#[test]
fn overrun_is_a_note_and_the_card_does_not_overlap() {
    let (doc, scene) = StepImporter::new(OcctKernel::new())
        .import(Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/testdata/island_facing.step")), 0.2)
        .unwrap();
    let mut s = AppState::new();
    s.cam.tool_library = ToolLibrary::default();
    s.scene = scene;
    s.document = Some(doc);
    let d = s.document.as_mut().unwrap();
    s.cam_engine.run_recognition(d).unwrap();
    let bb = d.bounding_box;
    s.cam.run_gui_plan_pipeline(&mut s.cam_engine, &mut s.scene, bb, true).unwrap();
    s.cam.add_machine_table(&mut s.scene).unwrap();
    eprintln!("ISL stock {:?}", s.cam.stock.as_ref().unwrap().aabb);
    // Adaptive clearing of the top face as the chosen tile (the auto plan
    // puts no clearing ahead of the Planfräsen any more).
    let f5 = s.cam_engine.features.iter().find(|f| f.name.contains("F5")).unwrap().id;
    let tools: Vec<_> = s.cam.tools.values().cloned().collect();
    let (origin, stock) = (s.cam.wcs_origin, s.cam.stock.clone());
    s.cam_engine.run_scoped_plan(&tools, origin, stock.as_ref(), &[f5], OperationKind::AdaptiveClearing);
    assert!(s.cam_engine.operations.iter().any(|o| o.kind == OperationKind::AdaptiveClearing && o.feature_id == f5));
    let _ = s.cam.generate_planned_toolpaths(&mut s.cam_engine, &mut s.scene);
    let mut beside = 0;
    for o in s.cam_engine.operations.clone() {
        let Some(tid) = o.toolpath_id else {
            continue;
        };
        s.cam.active_toolpath = Some(tid);
        s.cam.active_tool = o.tool_id;
        collision_check(&mut s);
        assert!(
            s.cam.collision_diagnostic.items.is_empty(),
            "{:?}",
            s.cam.collision_diagnostic.items
        );
        assert_eq!(
            s.cam.collision_diagnostic.check_status,
            CollisionCheckStatus::CheckedClear
        );
        beside += s.cam.last_path_scan.as_ref().unwrap().beside_stock;
    }
    assert!(beside > 10, "{beside}");
    // A real finding fills the diagnosis box (worst case for the layout).
    s.cam.add_fixtures(&mut s.scene).unwrap();
    let bb = s.cam.stock.as_ref().unwrap().aabb;
    let oid = s.cam.fixture_object_ids()[0];
    let o = s.scene.get_mut(oid).unwrap();
    o.bounding_box = Some(bb);
    o.mesh_id = None;
    collision_check(&mut s);
    assert!(!s.cam.collision_diagnostic.items.is_empty());
    let draw = |s: &mut AppState, width: f32, setup: bool| {
        // Playback card and the setup window with every section open.
        let card = egui::Rect::from_min_size(egui::pos2(40.0, 40.0), egui::vec2(width, 112.0));
        let ctx = egui::Context::default();
        ctx.style_mut(|s| s.animation_time = 0.0);
        for title in [
            "setup.page.safety",
            "setup.page.wcs",
            "setup.page.view",
            "setup.page.raster",
            "setup.page.diagnosis",
            "setup.page.rest",
        ] {
            crate::ui::setup_window::open_section(&ctx, title);
        }
        let mut out = None;
        for _ in 0..6 {
            let input = egui::RawInput {
                screen_rect: Some(egui::Rect::from_min_size(
                    egui::Pos2::ZERO,
                    // Tall enough for every setup page one below the other.
                    egui::vec2(width.max(400.0) + 100.0, 12_000.0),
                )),
                ..Default::default()
            };
            out = Some(ctx.run(input, |ctx| {
                if setup {
                    egui::CentralPanel::default()
                        .show(ctx, |ui| crate::ui::setup_window::contents(ui, s));
                } else {
                    crate::ui::cam_panel::show(ctx, s, card, ctx.screen_rect());
                }
            }));
        }
        let mut texts: Vec<(String, egui::Rect)> = Vec::new();
        for c in &out.unwrap().shapes {
            if let egui::Shape::Text(t) = &c.shape {
                // Row by row: wrapped text does not fill its bounding box.
                for row in &t.galley.rows {
                    let r = row.rect.translate(t.pos.to_vec2()).intersect(c.clip_rect);
                    if r.is_positive() && !t.galley.text().trim().is_empty() {
                        texts.push((t.galley.text().to_string(), r));
                    }
                }
            }
        }
        (card, texts)
    };
    let no_overlap = |texts: &[(String, egui::Rect)], what: &str| {
        for (i, (ta, a)) in texts.iter().enumerate() {
            for (tb, b) in &texts[i + 1..] {
                let o = a.intersect(*b);
                assert!(
                    !(o.width() > 2.0 && o.height() > 4.0),
                    "{what}: „{ta}“ {a:?} over „{tb}“ {b:?}"
                );
            }
        }
    };
    let has = |texts: &[(String, egui::Rect)], want: &str| texts.iter().any(|t| t.0.contains(want));
    s.cam
        .tool_library
        .import_fusion_holders_json(&Path::new(env!("CARGO_MANIFEST_DIR")).join("appdata/tools/holder.json"))
        .unwrap();
    s.cam.tool_library.default_holder = s.cam.tool_library.holders[0].name.clone();
    // The default holder only holds a tool with an entered stickout.
    for t in &mut s.cam.tool_library.tools {
        t.shank_diameter = t.diameter;
        t.stickout = t.flute_length.max(t.diameter) + 5.0;
        t.overall_length = t.overall_length.max(t.stickout + 20.0);
    }
    for width in [1000.0, 450.0] {
        let (_, texts) = draw(&mut s, width, true);
        // The dimension confirmations live in the tool table; Setup shows the holder.
        assert!(!has(&texts, "Werkzeuge bestätigen"), "{texts:?}");
        no_overlap(&texts, "Setup");
        for want in [
            "3 (X/Y/Z)", "Standard-Halter", "Soft-Limits", "Safe-Z", "Spannmittel",
            "Opferplatte", "WCS-Ursprung", "Tisch", "Raster", "Kollisionsdiagnose", "Hochlauf",
        ] {
            assert!(has(&texts, want), "{width} {want}: {texts:?}");
        }
        assert!(!has(&texts, "Achsmitte"), "no rotary block without a rotary axis");
        assert!(!has(&texts, "Spindelgehäuse"), "no ER directly in the spindle");
    }
    // 2026-12-18: the rotary axis in its own block; every optional value in
    // its own row under the setting it belongs to.
    let saved = s.cam.tool_library.machine.clone();
    {
        use crate::cam::machine_kinematics::{RotaryAxis, RotaryAxisName, RotaryChuck, RotaryConfig};
        let m = &mut s.cam.tool_library.machine;
        m.tool_change = crate::cam::tool_library::ToolChangeMode::M6ToolTable;
        m.spindle_mount = crate::cam::holder_catalog::SpindleMount::DirectEr20;
        m.kinematics.rotary = RotaryConfig::Configured(RotaryAxis {
            name: RotaryAxisName::A,
            axis_machine: glam::DVec3::X,
            limits_deg: Some((-90.0, 90.0)),
            center_wcs: Some(glam::DVec3::ZERO),
            reversed: false,
            chuck: Some(RotaryChuck::at_start(crate::cam::chuck_model::K11_100, glam::DVec3::X, crate::cam::machine::default_table_size().into())),
        });
    }
    for width in [1000.0, 450.0] {
        let (_, texts) = draw(&mut s, width, true);
        no_overlap(&texts, "Setup 3+1");
        for want in ["Drehachse", "Werkzeuglänge", "Mitte X", "Mitte Z", "von", "Achshöhe", "Klemmen", "Lösen", "Einspannlänge", "Spindelgehäuse", "Gehäuselänge", "Futter-Modell", "Futter-Lage", "Futter ausrichten"] {
            assert!(has(&texts, want), "{width} {want}: {texts:?}");
        }
    }
    s.cam.tool_library.machine = saved;
    for width in [1400.0, 900.0] {
        let (card, texts) = draw(&mut s, width, false);
        no_overlap(&texts, "Wiedergabe");
        for (t, r) in &texts {
            assert!(r.max.y <= card.max.y + 30.0, "{t} below the card: {r:?}");
        }
        // Only what playing needs (controls are icons, options in the ⚙ popup).
        for want in ["Playback", "Bahn", "%"] {
            assert!(has(&texts, want), "{want}: {texts:?}");
        }
        for gone in ["Soft-Limits", "Spannmittel", "Kollisionsdiagnose", "Tisch", "Raster"] {
            assert!(!has(&texts, gone), "{gone}: {texts:?}");
        }
    }
    // The command opens the window.
    let mut d = SaveTo(PathBuf::new());
    commands::run("app.setup", &mut s, &mut CommandCtx::new(&mut d, false));
    assert!(s.show_setup_window);
}

/// The default holder stays on screen and in the check through planning and path
/// generation; without an entered stickout it holds 15 mm of the shank.
#[test]
fn default_holder_stays_after_paths() {
    for complete in [false, true] {
        let (doc, scene) = StepImporter::new(OcctKernel::new())
            .import(Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/testdata/island_facing.step")), 0.2)
            .unwrap();
        let mut s = AppState::new();
        s.cam.tool_library = ToolLibrary::default();
        s.cam
            .tool_library
            .import_fusion_holders_json(&Path::new(env!("CARGO_MANIFEST_DIR")).join("appdata/tools/holder.json"))
            .unwrap();
        s.cam.tool_library.default_holder = s.cam.tool_library.holders[0].name.clone();
        if complete {
            for t in &mut s.cam.tool_library.tools {
                t.shank_diameter = t.diameter;
                t.stickout = t.flute_length.max(t.diameter) + 5.0;
                t.overall_length = t.overall_length.max(t.stickout + 20.0);
            }
        }
        s.scene = scene;
        s.document = Some(doc);
        let d = s.document.as_mut().unwrap();
        s.cam_engine.run_recognition(d).unwrap();
        let bb = d.bounding_box.unwrap();
        s.cam.set_stock_box(&mut s.scene, StockBox::from_aabb(bb, 2.0)).unwrap();
        s.cam.sync_tools_from_library(&mut s.scene).unwrap();
        let show = |s: &AppState, what: &str| {
            let h: Vec<_> = s
                .scene
                .objects
                .iter()
                .filter(|o| o.kind == crate::scene::ObjectKind::ToolHolder)
                .map(|o| (o.visible, o.bounding_box.map(|b| (b.max.x, b.min.z, b.max.z)), o.mesh_id.is_some_and(|m| s.scene.render_meshes.contains_key(&m))))
                .collect();
            let t = s.cam.active_tool_spec();
            let name = s.cam.tool_library.default_holder.clone();
            // Entered or not (then 15 mm clamped): the default holder holds the tool.
            assert_eq!(t.and_then(|t| t.mount.as_ref()).map(|m| m.holder.clone()), Some(name), "{what}");
            assert_eq!(h.len(), 1, "{what}");
            assert!(h[0].0 && h[0].2 && h[0].1.unwrap().0 > 15.0, "{what}: {h:?}");
            eprintln!(
                "DH complete {complete} {what}: default {:?} active {:?} mount {:?} holder {h:?}",
                s.cam.tool_library.default_holder,
                s.cam.active_tool,
                t.map(|t| t.mount.as_ref().map(|m| (m.holder.clone(), m.stickout)))
            );
        };
        show(&s, "start");
        let mut d = SaveTo(PathBuf::new());
        for cmd in ["plan.auto", "plan.toolpaths"] {
            commands::run(cmd, &mut s, &mut CommandCtx::new(&mut d, false));
            s.cam.sync_tool_from_pose_t(&mut s.scene);
            s.cam.sync_tool_pose(&mut s.scene);
            show(&s, cmd);
            eprintln!("DH   status {}", s.status);
            for _ in 0..3 {
                s.check_path_inputs();
                s.cam.sync_tool_from_pose_t(&mut s.scene);
                s.cam.sync_tool_pose(&mut s.scene);
            }
            show(&s, "frames");
        }
        let n = s.cam_engine.operations.iter().filter(|o| o.toolpath_id.is_some()).count();
        // Contour and Planfräsen (it roughs the overhang itself; no
        // Stock-Räumen ahead of it).
        let nothing = s
            .cam_engine
            .operations
            .iter()
            .filter(|o| crate::cam::session::nothing_to_cut_note(o).is_some())
            .count();
        let ops: Vec<_> = s
            .cam_engine
            .operations
            .iter()
            .map(|o| (o.kind, o.toolpath_id.is_some(), o.strategy_notes.iter().filter(|n| n.contains("verworfen") || n.contains("Nichts")).cloned().collect::<Vec<_>>()))
            .collect();
        assert_eq!((n, nothing), (2, 0), "{ops:?}");
        assert_eq!(s.cam.active_tool, Some(ToolId(11)));
    }
}

/// Measurement: facing on island_facing with the adaptive clearing switched off.
#[test]
#[ignore = "measurement"]
fn measure_face_without_clearing() {
    for (label, adaptive, off_before) in [
        ("both on", true, None),
        ("clear off, recomputed", true, Some(true)),
        ("stock clearing off, recomputed", false, Some(true)),
        ("only face op", false, Some(false)),
    ] {
        let (doc, scene) = StepImporter::new(OcctKernel::new())
            .import(Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/testdata/island_facing.step")), 0.2)
            .unwrap();
        let mut s = AppState::new();
        s.cam.tool_library = ToolLibrary::default();
        s.scene = scene;
        s.document = Some(doc);
        let d = s.document.as_mut().unwrap();
        s.cam_engine.run_recognition(d).unwrap();
        let bb = d.bounding_box;
        s.cam.run_gui_plan_pipeline(&mut s.cam_engine, &mut s.scene, bb, true).unwrap();
        s.cam_engine.operations.retain(|o| o.kind != OperationKind::ContourMilling);
        let ids: Vec<_> = s.cam_engine.operations.iter().map(|o| o.id).collect();
        s.cam_engine.operation_order.retain(|i| ids.contains(i));
        let clear = s.cam_engine.operations.iter().find(|o| o.kind == OperationKind::StockClearing).unwrap().id;
        if adaptive {
            let op = s.cam_engine.operation_mut(clear).unwrap();
            op.kind = OperationKind::AdaptiveClearing;
            op.feature_bound_region = false;
        }
        match off_before {
            None => {}
            Some(true) => s.cam_engine.operation_mut(clear).unwrap().enabled = false,
            Some(false) => {
                s.cam_engine.operations.retain(|o| o.id != clear);
                s.cam_engine.operation_order.retain(|i| *i != clear);
            }
        }
        let r = s.cam.generate_planned_toolpaths_ex(&mut s.cam_engine, &mut s.scene, s.document.as_ref());
        eprintln!("FW {label}: {r:?}");
        for o in &s.cam_engine.operations {
            let tp = o.toolpath_id.and_then(|t| s.cam.toolpaths.get(&t));
            eprintln!(
                "FW   {:?} enabled {} depth {} sd {} path {:?} {:?}",
                o.kind, o.enabled, o.depth, o.stepdown,
                tp.map(|t| (t.points.len(), t.points.iter().filter(|p| p.motion == F).count(), t.aabb().map(|b| (b.min, b.max)))),
                o.strategy_notes.iter().filter(|n| !n.starts_with("Kennzahl")).collect::<Vec<_>>()
            );
        }
    }
}

/// The facing behind a clearing takes only what the clearing leaves at the
/// island (the core's tolerance at the keep-out); with the clearing switched
/// off it is outdated and then gets its full path. The Adaptiv tile alone
/// plans the clearing.
#[test]
fn nothing_to_cut_is_reported() {
    use crate::app::op_status::{OpStatus, op_status};
    let (doc, scene) = StepImporter::new(OcctKernel::new())
        .import(Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/testdata/island_facing.step")), 0.2)
        .unwrap();
    let mut s = AppState::new();
    s.cam.tool_library = ToolLibrary::default();
    s.scene = scene;
    s.document = Some(doc);
    let d = s.document.as_mut().unwrap();
    s.cam_engine.run_recognition(d).unwrap();
    let bb = d.bounding_box;
    s.cam.run_gui_plan_pipeline(&mut s.cam_engine, &mut s.scene, bb, true).unwrap();
    // The user's dialog values (+X 10 mm, flush below).
    let spec = crate::cam::stock_spec::StockSpec { x_pos: 10.0, z_neg: 0.0, ..Default::default() };
    let part = crate::cam::CamSession::workpiece_world_aabb(&s.scene).unwrap();
    s.cam.set_stock_from_spec(&mut s.scene, part, &spec).unwrap();
    let f5 = s.cam_engine.features.iter().find(|f| f.name.contains("F5")).unwrap().id;
    s.cam_engine.operations.clear();
    let tools: Vec<_> = s.cam.tools.values().cloned().collect();
    let (origin, stock) = (s.cam.wcs_origin, s.cam.stock.clone());
    s.cam_engine.run_scoped_plan(
        &tools, origin, stock.as_ref(), &[f5], OperationKind::AdaptiveClearing,
    );
    assert_eq!(s.cam_engine.operations.len(), 1);
    let ad = s.cam_engine.operations[0].id;
    s.set_face_after(ad, true);
    let face = s.face_after_op(ad).unwrap();
    s.cam_engine.validate_all(&tools, stock.as_ref(), bb.as_ref());
    let generate = |s: &mut AppState| {
        s.cam
            .generate_planned_toolpaths_ex(&mut s.cam_engine, &mut s.scene, s.document.as_ref())
            .unwrap()
    };
    let msg = generate(&mut s);
    let ad_path = s.cam_engine.operation(ad).unwrap().toolpath_id.unwrap();
    let low = s.cam.toolpaths[&ad_path]
        .points
        .iter()
        .filter(|p| p.motion == F)
        .map(|p| p.position.z)
        .fold(f64::INFINITY, f64::min);
    assert!((low - 15.0 - s.cam_engine.workpiece_z).abs() < 0.02, "clearing ends on the face: {low}");
    // The first facing cleans the margin around the boss (Ø30 at 50/40) only.
    let fp = s
        .cam_engine
        .operation(face)
        .unwrap()
        .toolpath_id
        .unwrap_or_else(|| panic!("facing takes the margin: {msg} · {:?}", s.cam_engine.operation(face).unwrap().strategy_notes));
    let tp = &s.cam.toolpaths[&fp];
    assert!(tp.has_cutting_move());
    for w in tp.points.windows(2) {
        if w[1].motion == F && (w[1].position.z - 15.0).abs() < 0.05 {
            let r = (w[1].position.x - 50.0).hypot(w[1].position.y - 40.0);
            assert!(r < 15.0 + 2.0 * 6.0 + 10.0, "facing far from the boss: r {r:.1}");
        }
    }
    assert_eq!(s.check_path_inputs(), 0);
    s.cam_engine.operation_mut(ad).unwrap().enabled = false;
    assert!(s.check_path_inputs() > 0);
    assert_eq!(op_status(&s.cam, s.cam_engine.operation(face).unwrap()), OpStatus::Outdated);
    let _ = msg;
    generate(&mut s);
    let tid = s.cam_engine.operation(face).unwrap().toolpath_id.expect("facing path");
    assert!(s.cam.toolpaths[&tid].has_cutting_move());
}

/// Hiding in the browser is the Setup switch: it survives new paths, operation
/// changes and playback seeks, and the settings survive a restart.
#[test]
fn hidden_objects_stay_hidden() {
    use crate::cam::display_settings::DisplaySettings;
    let (doc, scene) = StepImporter::new(OcctKernel::new())
        .import(Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/testdata/island_facing.step")), 0.2)
        .unwrap();
    let mut s = AppState::new();
    s.cam.tool_library = ToolLibrary::default();
    s.scene = scene;
    s.document = Some(doc);
    let d = s.document.as_mut().unwrap();
    s.cam_engine.run_recognition(d).unwrap();
    let bb = d.bounding_box;
    s.cam.run_gui_plan_pipeline(&mut s.cam_engine, &mut s.scene, bb, true).unwrap();
    s.cam.add_machine_table(&mut s.scene).unwrap();
    s.cam.sync_tool_pose(&mut s.scene);
    let _ = s.cam.push_remaining_mesh(&mut s.scene);
    let rest = s.cam.remaining_object_id().unwrap();
    let table = s.cam.machine_table_object_id().unwrap();
    let tool = s.cam.tool_objects[&s.cam.active_tool.unwrap()];
    let stock = s.cam.stock_object.unwrap();
    for id in [rest, table, tool, stock] {
        s.cam.set_object_visible(&mut s.scene, id, false);
    }
    let hidden = |s: &AppState, what: &str| {
        let on: Vec<_> = s
            .scene
            .objects
            .iter()
            .filter(|o| [rest, table, tool, stock].contains(&o.id) && o.visible)
            .map(|o| o.name.clone())
            .collect();
        assert!(on.is_empty(), "{what}: {on:?}");
    };
    s.cam.show_stock_wire_reference = false;
    s.cam
        .generate_planned_toolpaths_ex(&mut s.cam_engine, &mut s.scene, s.document.as_ref())
        .unwrap();
    s.cam.sync_heightfield(&mut s.scene);
    s.cam.sync_tool_pose(&mut s.scene);
    hidden(&s, "paths");
    let op = s.cam_engine.operations.iter().find(|o| o.toolpath_id.is_some()).unwrap().id;
    s.select_operation_gui(op);
    hidden(&s, "operation");
    s.cam.request_seek_progress(&mut s.scene, 0.5);
    s.cam.flush_pending_seek(&mut s.scene);
    s.cam.playback.playing = true;
    s.cam.sync_heightfield(&mut s.scene);
    s.cam.playback.playing = false;
    s.cam.add_machine_table(&mut s.scene).unwrap();
    s.cam.sync_tool_pose(&mut s.scene);
    hidden(&s, "seek");
    // Kept over a restart; an empty / older entry keeps the defaults.
    let json = serde_json::to_string(&DisplaySettings::of(&s.cam)).unwrap();
    let mut fresh = crate::cam::session::CamSession::new();
    serde_json::from_str::<DisplaySettings>("{}").unwrap().apply(&mut fresh);
    assert!(fresh.show_remaining_mesh);
    serde_json::from_str::<DisplaySettings>(&json).unwrap().apply(&mut fresh);
    assert!(!fresh.show_remaining_mesh && !fresh.show_machine_table && !fresh.show_tool_mesh);
    // Shown again: rebuilt and visible.
    s.cam.jump_to_end();
    assert!(s.cam.set_object_visible(&mut s.scene, rest, true));
    let r = s.cam.remaining_object_id().unwrap();
    assert!(s.cam.show_remaining_mesh && s.scene.get(r).unwrap().visible);
    assert!(s.cam.rest3d.is_some());
}

/// Cutting data page: a typed value is taken with Enter, not while typing, and
/// the others follow; just showing the page changes nothing.
#[test]
fn cutting_data_page_recalculates_on_enter() {
    use eframe::egui;
    let (doc, scene) = StepImporter::new(OcctKernel::new())
        .import(Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/testdata/island_facing.step")), 0.2)
        .unwrap();
    let mut s = AppState::new();
    s.cam.tool_library = ToolLibrary::default();
    s.scene = scene;
    s.document = Some(doc);
    let d = s.document.as_mut().unwrap();
    s.cam_engine.run_recognition(d).unwrap();
    let bb = d.bounding_box;
    s.cam.run_gui_plan_pipeline(&mut s.cam_engine, &mut s.scene, bb, true).unwrap();
    let id = s.cam_engine.operations.iter().find(|o| o.tool_id.is_some()).unwrap().id;
    s.open_op_dialog(id);
    s.op_dialog.as_mut().unwrap().page = crate::app::op_dialog::OpPage::Schnittdaten;
    let ctx = egui::Context::default();
    let frame = |s: &mut AppState, events: Vec<egui::Event>| {
        let input = egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(
                egui::Pos2::ZERO,
                egui::vec2(1600.0, 1000.0),
            )),
            events,
            ..Default::default()
        };
        ctx.run(input, |c| crate::ui::op_window::show(c, s))
    };
    let key = |key, modifiers| egui::Event::Key {
        key,
        physical_key: None,
        pressed: true,
        repeat: false,
        modifiers,
    };
    for _ in 0..3 {
        frame(&mut s, vec![]);
    }
    assert!(!s.op_dialog_dirty(), "showing the page changes nothing");
    let draft = |s: &AppState| s.op_dialog.as_ref().unwrap().draft.clone();
    let (n0, f0) = (draft(&s).spindle_rpm, draft(&s).feed_rate);
    // Click into the spindle speed field: found by its text.
    let out = frame(&mut s, vec![]);
    let want = format!("{n0:.0} 1/min");
    let pos = out
        .shapes
        .iter()
        .find_map(|c| match &c.shape {
            egui::Shape::Text(t) if t.galley.text() == want => {
                Some(t.pos + t.galley.size() * 0.5)
            }
            _ => None,
        })
        .expect("speed field");
    let button = |pressed| egui::Event::PointerButton {
        pos,
        button: egui::PointerButton::Primary,
        pressed,
        modifiers: egui::Modifiers::NONE,
    };
    frame(&mut s, vec![egui::Event::PointerMoved(pos)]);
    frame(&mut s, vec![button(true)]);
    frame(&mut s, vec![button(false)]);
    frame(&mut s, vec![]);
    let half = (n0 / 2.0).round();
    frame(&mut s, vec![key(egui::Key::A, egui::Modifiers::COMMAND)]);
    frame(&mut s, vec![egui::Event::Text(format!("{half:.0}"))]);
    frame(&mut s, vec![]);
    assert_eq!(draft(&s).spindle_rpm, n0, "not while typing");
    frame(&mut s, vec![key(egui::Key::Enter, egui::Modifiers::NONE)]);
    frame(&mut s, vec![]);
    assert_eq!(draft(&s).spindle_rpm, half);
    assert!((draft(&s).feed_rate - f0 * half / n0).abs() < 0.06);
    assert_eq!(s.cam_engine.operation(id).unwrap().spindle_rpm, n0, "draft only");
    assert!(s.op_dialog.is_some());
}

/// Contour milling around a boss: the exact circle (never inside it), down to
/// the foot, from the tile and from „Op+“, with and without clearing before.
/// Without an outline there is no replacement rectangle.
#[test]
fn boss_is_contour_milled_on_its_circle() {
    use crate::cam::feature::FeatureKind;
    for (clear, tile) in [(true, true), (true, false), (false, true)] {
        let (doc, scene) = StepImporter::new(OcctKernel::new())
            .import(Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/testdata/island_facing.step")), 0.2)
            .unwrap();
        let mut s = AppState::new();
        s.cam.tool_library = ToolLibrary::default();
        s.scene = scene;
        s.document = Some(doc);
        let d = s.document.as_mut().unwrap();
        s.cam_engine.run_recognition(d).unwrap();
        let bb = d.bounding_box;
        s.cam.run_gui_plan_pipeline(&mut s.cam_engine, &mut s.scene, bb, true).unwrap();
        assert!(
            !s.cam_engine.operations.iter().any(|o| s
                .cam_engine
                .feature(o.feature_id)
                .is_some_and(|f| f.kind == FeatureKind::Boss)),
            "the auto plan leaves bosses out"
        );
        let boss = s.cam_engine.features.iter().find(|f| f.kind == FeatureKind::Boss).unwrap().id;
        let f5 = s.cam_engine.features.iter().find(|f| f.name.contains("F5")).unwrap().id;
        s.cam_engine.operations.clear();
        let tools: Vec<_> = s.cam.tools.values().cloned().collect();
        let (origin, stock) = (s.cam.wcs_origin, s.cam.stock.clone());
        if clear {
            s.cam_engine.run_scoped_plan(
                &tools, origin, stock.as_ref(), &[f5], OperationKind::AdaptiveClearing,
            );
        }
        if tile {
            let msg = s.cam_engine.run_scoped_plan(
                &tools, origin, stock.as_ref(), &[boss], OperationKind::ContourMilling,
            );
            assert!(!msg.contains("abgelehnt"), "{msg}");
        } else {
            let tool = tools.iter().find(|t| t.diameter == 12.0 && t.kind == crate::cam::tool::ToolKind::EndMill).unwrap().id;
            let setup = s.cam_engine.setups.first().map(|s| s.id);
            s.cam_engine.add_operation(boss, OperationKind::ContourMilling, Some(tool), setup);
            s.cam_engine.recompute_order();
        }
        s.cam_engine.validate_all(&tools, stock.as_ref(), bb.as_ref());
        let msg = s
            .cam
            .generate_planned_toolpaths_ex(&mut s.cam_engine, &mut s.scene, s.document.as_ref())
            .unwrap();
        let op = s
            .cam_engine
            .operations
            .iter()
            .find(|o| o.kind == OperationKind::ContourMilling)
            .unwrap();
        assert!(!op.strategy_notes.iter().any(|n| n.contains("fehlt") && n.contains("Kontur")));
        let tp = &s.cam.toolpaths[&op
            .toolpath_id
            .unwrap_or_else(|| panic!("{msg} {:?}", op.strategy_notes))];
        let tool_r = s.cam.tools[&op.tool_id.unwrap()].diameter * 0.5;
        // At the foot: whole moves, also between the points, outside the boss.
        let c = glam::dvec2(50.0, 40.0);
        // The foot as imported, lifted with the workpiece onto the table.
        let foot_z = 15.0 + s.cam_engine.workpiece_z;
        let mut foot = 0.0;
        let mut zmin = f64::INFINITY;
        for w in tp.points.windows(2).filter(|w| w[1].motion == F) {
            let (a, b) = (w[0].position, w[1].position);
            let (p, q) = (a.truncate() - c, b.truncate() - c);
            let t = if (q - p).length_squared() > 1e-12 {
                (-p.dot(q - p) / (q - p).length_squared()).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let near = (p + (q - p) * t).length() - tool_r;
            assert!(near >= 15.0 - 1e-6, "cuts into the boss: {near}");
            zmin = zmin.min(b.z);
            if (a.z - foot_z).abs() < 1e-6 && (b.z - foot_z).abs() < 1e-6 {
                assert!(near <= 15.02, "stays off the wall: {near}");
                foot += (q - p).length();
            }
        }
        assert!((zmin - foot_z).abs() < 1e-6, "ends at the foot: {zmin}");
        assert!(foot > std::f64::consts::TAU * (15.0 + tool_r) * 0.999, "full circle: {foot}");
        // No outline → refused, also with extents.
        let jobs = s.cam_engine.toolpath_jobs_ex(&tools, stock.as_ref(), None);
        let mut job = jobs
            .iter()
            .find(|j| j.operation_kind == OperationKind::ContourMilling)
            .unwrap()
            .clone();
        job.feature.boundary_polyline.clear();
        let e = crate::cam::toolpath_gen::generate(&job, ToolpathId(99_999)).unwrap_err();
        assert!(e.to_string().contains("Konturlinie fehlt"), "{e}");
    }
}

/// Radial engagement along the paths of island_facing: adaptive clearing of
/// F5 takes its stepover (was twice that before the core's factor was taken
/// as a share of Dc); the boss contour after it only takes the
/// allowance, without clearing it cuts a full slot ring — warned, not refused.
#[test]
fn engagement_is_measured_along_paths() {
    use crate::cam::feature::FeatureKind;
    for clear in [true, false] {
        let (doc, scene) = StepImporter::new(OcctKernel::new())
            .import(
                Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/testdata/island_facing.step")),
                0.2,
            )
            .unwrap();
        let mut s = AppState::new();
        s.cam.tool_library = ToolLibrary::default();
        s.scene = scene;
        s.document = Some(doc);
        let d = s.document.as_mut().unwrap();
        s.cam_engine.run_recognition(d).unwrap();
        let bb = d.bounding_box;
        s.cam
            .run_gui_plan_pipeline(&mut s.cam_engine, &mut s.scene, bb, true)
            .unwrap();
        let boss = s
            .cam_engine
            .features
            .iter()
            .find(|f| f.kind == FeatureKind::Boss)
            .unwrap()
            .id;
        let f5 = s
            .cam_engine
            .features
            .iter()
            .find(|f| f.name.contains("F5"))
            .unwrap()
            .id;
        s.cam_engine.operations.clear();
        let tools: Vec<_> = s.cam.tools.values().cloned().collect();
        let (origin, stock) = (s.cam.wcs_origin, s.cam.stock.clone());
        if clear {
            s.cam_engine.run_scoped_plan(
                &tools,
                origin,
                stock.as_ref(),
                &[f5],
                OperationKind::AdaptiveClearing,
            );
        }
        s.cam_engine.run_scoped_plan(
            &tools,
            origin,
            stock.as_ref(),
            &[boss],
            OperationKind::ContourMilling,
        );
        s.cam_engine
            .validate_all(&tools, stock.as_ref(), bb.as_ref());
        let t0 = std::time::Instant::now();
        let msg = s
            .cam
            .generate_planned_toolpaths_ex(&mut s.cam_engine, &mut s.scene, s.document.as_ref())
            .unwrap();
        eprintln!("clear={clear} gen {:?}: {msg}", t0.elapsed());
        for op in &s.cam_engine.operations {
            let r = s.cam.engagement_reports.get(&op.id);
            eprintln!(
                "  {:?} stepover {:.2}: {:?}\n    notes {:?}",
                op.kind,
                op.stepover,
                r,
                op.strategy_notes
                    .iter()
                    .filter(|n| n.starts_with("Eingriff"))
                    .collect::<Vec<_>>()
            );
            assert!(
                op.toolpath_id.is_some(),
                "never refused: {:?}",
                op.strategy_notes
            );
            let r = r.expect("measured");
            let d = r.tool_d;
            match (op.kind, clear) {
                (OperationKind::AdaptiveClearing, _) => {
                    // ae ≈ the planned stepover (the core's factor is a share of Dc).
                    assert!((r.median_ae - r.planned_ae).abs() < 0.2 * r.planned_ae, "{r:?}");
                    assert!(r.over_len < 0.05 * r.checked_len, "adaptive keeps its engagement: {r:?}");
                    assert!(r.median_ae < 0.5 * d);
                }
                (OperationKind::ContourMilling, true) => {
                    assert!(!r.overloaded(), "only the allowance: {r:?}");
                }
                (OperationKind::ContourMilling, false) => {
                    // Measured as a slot ring, but the contour's cutting
                    // values are laid out for a full slot („erster Gang
                    // neben dem Rohteil“): no warning (2026-12-05).
                    assert!(r.overloaded() && r.slot_len > 50.0, "slot ring: {r:?}");
                    assert!(!msg.contains("Eingriff größer als geplant"), "{msg}");
                    assert!(
                        !op.strategy_notes
                            .iter()
                            .any(|n| n.starts_with("Eingriff: Vollnut"))
                    );
                }
                _ => {}
            }
        }
    }
}

/// Plans island_facing with the tool library at `$CAM_TOOLS` and writes the
/// NC files to `$CAM_NC_DUMP` (first without confirmations, then with mounts
/// and clamping confirmed) for inspection.
#[test]
#[ignore = "measurement"]
fn dump_island_nc() {
    let (Some(dir), Some(tools)) = (
        std::env::var_os("CAM_NC_DUMP").map(PathBuf::from),
        std::env::var_os("CAM_TOOLS").map(PathBuf::from),
    ) else {
        return;
    };
    let (doc, scene) = StepImporter::new(OcctKernel::new())
        .import(Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/testdata/island_facing.step")), 0.2)
        .unwrap();
    let mut s = AppState::new();
    s.cam.tool_library = ToolLibrary::load_from_path(&tools).unwrap();
    s.scene = scene;
    s.document = Some(doc);
    s.cam.sync_tools_from_library(&mut s.scene).unwrap();
    let doc = s.document.as_mut().unwrap();
    s.cam_engine.run_recognition(doc).unwrap();
    let bounds = doc.bounding_box;
    let msg = s
        .cam
        .run_gui_plan_pipeline(&mut s.cam_engine, &mut s.scene, bounds, true)
        .unwrap();
    eprintln!("PLAN {msg:?}");
    eprintln!("STOCK {:?} WCS {:?}", s.cam.stock, s.cam.wcs_origin);
    for f in &s.cam_engine.features {
        eprintln!("FEAT {} {:?}", f.name, f.kind);
    }
    for (i, op) in s.cam_engine.operations.iter().enumerate() {
        let t = op.tool_id.and_then(|t| s.cam.tools.get(&t));
        eprintln!(
            "OP {i} {:?} {} path={} tool={:?} D={:?} pocket={:?} sd={} so={} f={} n={} feas={:?}",
            op.kind,
            op.name,
            op.toolpath_id.map_or(false, |t| s.cam.toolpaths.contains_key(&t)),
            t.map(|t| t.name.clone()),
            t.map(|t| t.diameter),
            t.and_then(|t| t.pocket),
            op.stepdown,
            op.stepover,
            op.feed_rate,
            op.spindle_rpm,
            op.feasibility
        );
        for n in &op.strategy_notes {
            eprintln!("   NOTE {n}");
        }
        if let Some(r) = s.cam.engagement_reports.get(&op.id) {
            eprintln!("   ENG {r:?}");
        }
        if let Some(tp) = op.toolpath_id.and_then(|t| s.cam.toolpaths.get(&t)) {
            let txt: String = tp
                .points
                .iter()
                .map(|p| format!("{:?} {:.4} {:.4} {:.4}\n", p.motion, p.position.x, p.position.y, p.position.z))
                .collect();
            std::fs::write(dir.join(format!("path_{i:02}.txt")), txt).unwrap();
        }
    }
    let export = |s: &mut AppState, tag: &str| {
        for (i, op) in s.cam_engine.operations.clone().iter().enumerate() {
            if op.toolpath_id.map_or(true, |t| !s.cam.toolpaths.contains_key(&t)) {
                continue;
            }
            s.cam.active_toolpath = op.toolpath_id;
            s.cam.active_tool = op.tool_id;
            let p = dir.join(format!("{tag}_{i:02}.ngc"));
            let _ = std::fs::remove_file(&p);
            commands::run("export.wcs", s, &mut CommandCtx::new(&mut SaveTo(p.clone()), false));
            eprintln!("EXPORT {tag} {i} {} written={}: {}", op.name, p.exists(), s.status);
        }
    };
    export(&mut s, "raw");
    s.cam.add_machine_table(&mut s.scene).unwrap();
    s.cam.add_fixtures(&mut s.scene).unwrap();
    for op in s.cam_engine.operations.clone() {
        let setup = op.setup_id.and_then(|i| s.cam_engine.setup(i)).cloned();
        s.cam.confirm_clamping(setup.as_ref(), &s.scene).unwrap();
    }
    export(&mut s, "conf");
}

/// Scoped „Adaptives Räumen“ on F5 of island_facing with the library at
/// `$CAM_TOOLS`; writes the path to `$CAM_NC_DUMP/adaptive_f5.txt`.
#[test]
#[ignore = "measurement"]
fn dump_island_adaptive_f5() {
    let (Some(dir), Some(tools)) = (
        std::env::var_os("CAM_NC_DUMP").map(PathBuf::from),
        std::env::var_os("CAM_TOOLS").map(PathBuf::from),
    ) else {
        return;
    };
    let (doc, scene) = StepImporter::new(OcctKernel::new())
        .import(Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/testdata/island_facing.step")), 0.2)
        .unwrap();
    let mut s = AppState::new();
    s.cam.tool_library = ToolLibrary::load_from_path(&tools).unwrap();
    s.scene = scene;
    s.document = Some(doc);
    s.cam.sync_tools_from_library(&mut s.scene).unwrap();
    let d = s.document.as_mut().unwrap();
    s.cam_engine.run_recognition(d).unwrap();
    let bb = d.bounding_box;
    s.cam.run_gui_plan_pipeline(&mut s.cam_engine, &mut s.scene, bb, true).unwrap();
    // The user's dialog values (+X 10 mm, flush below).
    let spec = crate::cam::stock_spec::StockSpec { x_pos: 10.0, z_neg: 0.0, ..Default::default() };
    let part = crate::cam::CamSession::workpiece_world_aabb(&s.scene).unwrap();
    s.cam.set_stock_from_spec(&mut s.scene, part, &spec).unwrap();
    eprintln!("STOCK {:?}", s.cam.stock.as_ref().map(|s| s.aabb));
    let f5 = s.cam_engine.features.iter().find(|f| f.name.contains("F5")).unwrap().id;
    let tools: Vec<_> = s.cam.tools.values().cloned().collect();
    let (origin, stock) = (s.cam.wcs_origin, s.cam.stock.clone());
    let msg = s.cam_engine.run_scoped_plan(&tools, origin, stock.as_ref(), &[f5], OperationKind::AdaptiveClearing);
    eprintln!("SCOPED {msg}");
    s.cam_engine.validate_all(&tools, stock.as_ref(), bb.as_ref());
    let msg = s.cam.generate_planned_toolpaths_ex(&mut s.cam_engine, &mut s.scene, s.document.as_ref()).unwrap();
    eprintln!("GEN {msg}");
    for op in &s.cam_engine.operations {
        eprintln!("OP {:?} {} f={:?} path={}", op.kind, op.name, op.feature_id == f5, op.toolpath_id.is_some());
        if op.feature_id == f5 {
            for n in &op.strategy_notes {
                eprintln!("   NOTE {n}");
            }
            if let Some(tp) = op.toolpath_id.and_then(|t| s.cam.toolpaths.get(&t)) {
                let txt: String = tp.points.iter().map(|p| format!("{:?} {:.4} {:.4} {:.4}\n", p.motion, p.position.x, p.position.y, p.position.z)).collect();
                std::fs::write(dir.join(format!("adaptive_f5_{:?}.txt", op.kind)), txt).unwrap();
            }
        }
    }
}

/// Moving the workpiece on the table: the regenerated path follows it.
#[test]
fn regenerated_path_follows_a_moved_workpiece() {
    for with_doc in [false, true] {
        let (doc, scene) = StepImporter::new(OcctKernel::new())
            .import(Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/testdata/island_facing.step")), 0.2)
            .unwrap();
        let mut s = AppState::new();
        s.cam.tool_library = ToolLibrary::default();
        s.scene = scene;
        s.document = Some(doc);
        let d = s.document.as_mut().unwrap();
        s.cam_engine.run_recognition(d).unwrap();
        let bb = d.bounding_box;
        s.cam.run_gui_plan_pipeline(&mut s.cam_engine, &mut s.scene, bb, true).unwrap();
        let f5 = s.cam_engine.features.iter().find(|f| f.name.contains("F5")).unwrap().id;
        let tools: Vec<_> = s.cam.tools.values().cloned().collect();
        let (origin, stock) = (s.cam.wcs_origin, s.cam.stock.clone());
        s.cam_engine.run_scoped_plan(&tools, origin, stock.as_ref(), &[f5], OperationKind::AdaptiveClearing);
        s.cam.generate_planned_toolpaths_ex(&mut s.cam_engine, &mut s.scene, s.document.as_ref()).unwrap();
        // Move the part by (-150, -60) like a drag on the table.
        let (dx, dy) = (-150.0, -60.0);
        let root = s.scene.objects.iter().find(|o| o.cad_body_id.is_some()).map(|o| o.id).unwrap();
        let root = s.scene.objects.iter().find(|o| o.children.contains(&root)).map(|o| o.id).unwrap_or(root);
        let subtree = s.scene.subtree_ids(root);
        let bodies: Vec<_> = subtree.iter().filter_map(|&o| s.scene.get(o).and_then(|x| x.cad_body_id)).collect();
        let mut t = s.scene.get(root).unwrap().transform;
        let p = t.translation();
        t = crate::scene::transform::Transform3::from_trs(glam::DVec3::new(p.x + dx, p.y + dy, p.z), t.rotation(), t.scale());
        s.scene.set_transform(root, t).unwrap();
        s.cam_engine.translate_features_xy(&bodies, dx, dy);
        s.cam_engine.translate_wcs_xy(dx, dy);
        s.cam.translate_wcs_origin_xy(dx, dy);
        s.cam.translate_stock_xy(&mut s.scene, dx, dy);
        let doc = if with_doc { s.document.as_ref() } else { None };
        s.cam.regenerate_after_workpiece_move(&mut s.cam_engine, &mut s.scene, doc, Some(root)).unwrap();
        let st = s.cam.stock.clone().unwrap().aabb;
        let tp = s.cam.toolpaths.values().next().unwrap();
        let (mut lo, mut hi) = (glam::DVec3::splat(f64::MAX), glam::DVec3::splat(f64::MIN));
        for q in tp.points.iter().filter(|q| q.motion == crate::cam::toolpath::MotionType::Feed) {
            lo = lo.min(q.position);
            hi = hi.max(q.position);
        }
        eprintln!("MOVE with_doc={with_doc} stock {:?}..{:?} path {:?}..{:?}", st.min, st.max, lo, hi);
        let c = (lo + hi) * 0.5;
        assert!(c.x > st.min.x && c.x < st.max.x && c.y > st.min.y && c.y < st.max.y, "with_doc={with_doc}: path centre {c:?} outside the moved stock");
        // The boss (Ø30 at the part centre, moved with it) stays uncut.
        let boss = s.cam_engine.features.iter().find(|f| f.kind == crate::cam::feature::FeatureKind::Boss).unwrap().position;
        let r = s.cam.tools.values().map(|t| t.diameter * 0.5).fold(0.0, f64::max);
        for q in tp.points.iter().filter(|q| q.motion == crate::cam::toolpath::MotionType::Feed && q.position.z < 27.0 - 1e-6) {
            let d = (q.position.x - boss.x).hypot(q.position.y - boss.y);
            assert!(d >= 15.0 + r - 0.3, "with_doc={with_doc}: feed {:?} cuts into the moved boss ({d:.2})", q.position);
        }
    }
}

/// NPT through the NC export (accepted 2026-12-04): 1/4-18 NPT in a Ø11
/// through hole of a plate 60×40×20 built here (tasche_1's Ø11 sits on the
/// floor of a pocket the standard plan does not clear). ASME B1.20.1:
/// P = 25.4/18, h = 0.8·P, E1 = 12.487, d = E1 + h at the face, length
/// L2 = 10.2; the straight hole lies between minor 10.72 and major 12.98 at
/// the deepest point. The tool centre rides a cone 1:16 (radius −1/32 per mm down),
/// drops P per turn, the edge never passes the major Ø of its height, the
/// G-code carries the taper; without the core hole the guard refuses.
#[test]
fn npt_thread_milling_exports_a_tapered_helix() {
    use crate::cam::thread::{NPT_DEPTH_PER_PITCH, ThreadSeries, npt_geometry};
    use opencascade::primitives::Shape;
    let dir = tempfile::tempdir().unwrap();
    let part = dir.path().join("npt_plate.step");
    let plate = Shape::box_with_dimensions(60.0, 40.0, 20.0)
        .subtract(&Shape::cylinder(glam::dvec3(30.0, 20.0, -1.0), 5.5, glam::DVec3::Z, 22.0))
        .shape;
    crate::cad::step_io::write_step(&plate, &part).unwrap();
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import(&part, 0.2).expect("import plate");
    let mut s = AppState::new();
    s.cam.tool_library = ToolLibrary::default();
    s.scene = scene;
    s.document = Some(doc);
    let doc = s.document.as_mut().unwrap();
    s.cam_engine.run_recognition(doc).unwrap();
    let bounds = doc.bounding_box;
    s.cam.run_gui_plan_pipeline(&mut s.cam_engine, &mut s.scene, bounds, true).unwrap();
    let drill = s
        .cam_engine
        .operations
        .iter()
        .find(|o| {
            o.kind == OperationKind::Drilling
                && o.toolpath_id.is_some()
                && s.cam_engine.features.iter().any(|f| f.id == o.feature_id && f.name.contains("Ø11.000"))
        })
        .cloned()
        .unwrap_or_else(|| panic!("drilled Ø11 hole: {:?}", s.cam_engine.operations.iter().map(|o| &o.strategy_notes).collect::<Vec<_>>()));
    let f = s.cam_engine.feature(drill.feature_id).unwrap().clone();
    let g = npt_geometry(0.540 * 25.4).unwrap();
    let pitch = 25.4 / 18.0;
    let h = NPT_DEPTH_PER_PITCH * pitch;
    let d_face = g.e1 + h;
    let mut t = CuttingToolSpec::end_mill(ToolId(9_801), "GF Ø8", 8.0);
    t.kind = crate::cam::tool::ToolKind::ThreadMill;
    t.flute_length = f.dimensions.depth + 4.0;
    t.overall_length = t.flute_length + 40.0;
    t.pocket = Some(162);
    s.cam.tools.insert(t.id, t.clone());
    let id = s.cam_engine.add_operation(f.id, OperationKind::ThreadMilling, None, drill.setup_id);
    {
        let op = s.cam_engine.operation_mut(id).unwrap();
        op.tool_id = Some(t.id);
        op.thread.series = ThreadSeries::Npt;
        op.thread.nominal_d = g.od;
        op.thread.pitch = pitch;
        op.depth = f.dimensions.depth;
        op.approach = drill.approach;
        op.feed_rate = 300.0;
        op.spindle_rpm = 6000.0;
    }
    let _ = s.cam.generate_planned_toolpaths(&mut s.cam_engine, &mut s.scene);
    let op = s.cam_engine.operation(id).unwrap().clone();
    let tid = op.toolpath_id.unwrap_or_else(|| panic!("no NPT path: {:?}", op.strategy_notes));
    assert!(op.strategy_notes.iter().any(|n| n.contains("1/4-18 NPT")), "{:?}", op.strategy_notes);
    // Ø11 < E1 − h: crests above the basic profile stay (note).
    assert!(op.strategy_notes.iter().any(|n| n.contains("Gewindespitzen über dem Grundprofil")), "{:?}", op.strategy_notes);
    let tp = &s.cam.toolpaths[&tid];
    let c = f.position;
    let z_top = f.bounds.unwrap().max.z;
    let r_tool = 4.0;
    let r_top = 0.5 * d_face - r_tool;
    let taper = 0.5 / 16.0;
    // The helix: feed points on the cone (lead arcs start at the axis).
    let ride: Vec<(f64, f64, f64)> = tp
        .points
        .iter()
        .filter(|p| p.motion == MotionType::Feed)
        .map(|p| ((p.position.x - c.x).hypot(p.position.y - c.y), p.position.z, (p.position.y - c.y).atan2(p.position.x - c.x)))
        // Within the thread length L2 (the lead arcs lie below and above).
        .filter(|&(r, z, _)| z >= z_top - g.l2 - 1e-6 && z <= z_top + 1e-6 && (r - (r_top + taper * (z - z_top))).abs() < 0.05)
        .collect();
    assert!(ride.len() > 100, "{} helix points", ride.len());
    for &(r, z, _) in &ride {
        let want = r_top + taper * (z - z_top);
        assert!((r - want).abs() < 0.01, "z {z:.3}: r {r:.4} vs cone {want:.4}");
        // Edge at most on the major Ø of its height.
        assert!(r + r_tool <= 0.5 * d_face + taper * (z - z_top) + 1e-6, "z {z:.3}: edge {:.4}", r + r_tool);
    }
    let z_lo = ride.iter().map(|p| p.1).fold(f64::INFINITY, f64::min);
    assert!(z_top - z_lo > g.l2 - 0.5, "helix spans {:.2} mm of L2 {:.2}", z_top - z_lo, g.l2);
    // Drop per turn = P: unwrap the angle along consecutive ride points.
    let (mut turn, mut dz) = (0.0_f64, 0.0_f64);
    for w in ride.windows(2) {
        let mut da = w[1].2 - w[0].2;
        if da > std::f64::consts::PI {
            da -= std::f64::consts::TAU;
        } else if da < -std::f64::consts::PI {
            da += std::f64::consts::TAU;
        }
        if da.abs() < 0.5 {
            turn += da;
            dz += w[1].1 - w[0].1;
        }
    }
    let per_turn = dz.abs() / (turn.abs() / std::f64::consts::TAU);
    assert!((per_turn - pitch).abs() < 0.01, "drop per turn {per_turn:.4} vs P {pitch:.4}");
    let z_path_lo = tp.points.iter().filter(|p| p.motion == MotionType::Feed).map(|p| p.position.z).fold(f64::INFINITY, f64::min);
    // NC program through the real command: core drilling + NPT.
    let keep = [drill.id, id];
    for o in s.cam_engine.operations.iter_mut() {
        o.enabled = keep.contains(&o.id);
    }
    s.cam.tool_library.machine.tool_change = crate::cam::tool_library::ToolChangeMode::M6ToolTable;
    let out = dir.path().join("npt.nc");
    let mut dlg = SaveTo(out.clone());
    commands::run("export.program", &mut s, &mut CommandCtx::new(&mut dlg, false));
    let prog = std::fs::read_to_string(&out).unwrap_or_else(|_| panic!("{}", s.status));
    assert_eq!(prog.matches(crate::cam::nc_program::SECTION_MARK).count(), 2, "{prog}");
    assert!(prog.contains("T162 M6\nG43 H162\n"), "{prog}");
    let part = &prog[prog.find("T162 M6").unwrap()..];
    let lz = s.cam_engine.workpiece_z;
    let word = |l: &str, k: char| l.split_whitespace().find_map(|w| w.strip_prefix(k)).and_then(|v| v.parse::<f64>().ok());
    // Centre feed 300·(D − d)/D with D the major Ø of the height: at most
    // the value at the face, at least the one at the lowest point of the
    // path (the 300 is the edge feed down the axis, in the hole's air).
    let f_at = |dd: f64| 300.0 * (dd - 8.0) / dd;
    let (f_lo, f_hi) = (f_at(d_face + 2.0 * taper * (z_path_lo - z_top)), f_at(d_face));
    let helix_f: Vec<f64> = part
        .lines()
        .filter(|l| l.starts_with("G1") || l.starts_with("G2") || l.starts_with("G3"))
        .filter_map(|l| word(l, 'F'))
        .filter(|f| (f - 300.0).abs() > 1e-6)
        .collect();
    assert!(!helix_f.is_empty(), "{part}");
    let f_max = helix_f.iter().copied().fold(0.0_f64, f64::max);
    assert!((f_max - f_hi).abs() < 0.05, "F at the face {f_max:.3} vs {f_hi:.3}");
    assert!(helix_f.iter().all(|&f| f >= f_lo - 0.05 && f <= f_hi + 0.05), "F {f_lo:.3}…{f_hi:.3}: {helix_f:?}");
    let pts: Vec<(f64, f64, f64)> = part
        .lines()
        .filter(|l| l.starts_with("G1"))
        .filter_map(|l| Some((word(l, 'X')?, word(l, 'Y')?, word(l, 'Z')? + lz)))
        .collect();
    let zs: std::collections::BTreeSet<i64> = pts.iter().map(|p| (p.2 * 1000.0).round() as i64).collect();
    assert!(zs.len() > 10, "{zs:?}");
    // The taper in the G-code: the first feed move runs down the axis (in
    // the hole's air); about it the XY radius follows the cone.
    let (cx, cy) = (pts[0].0, pts[0].1);
    // G-code and world share the origin in XY (the axis is X30 Y20 in
    // both); in Z the zero stands as high as the part was laid onto the table.
    assert!((cx - c.x).abs() < 0.01 && (cy - c.y).abs() < 0.01, "centre {cx} {cy}");
    let on_thread: Vec<(f64, f64)> = pts
        .iter()
        .map(|p| ((p.0 - cx).hypot(p.1 - cy), p.2))
        .filter(|&(r, z)| z >= z_top - g.l2 + 0.05 && z <= z_top - 0.05 && (r - (r_top + taper * (z - z_top))).abs() < 0.05)
        .collect();
    assert!(on_thread.len() > 100, "{} G-code points on the thread", on_thread.len());
    for &(r, z) in &on_thread {
        let want = r_top + taper * (z - z_top);
        assert!((r - want).abs() < 0.01, "G-code z {z:.4}: r {r:.4} vs cone {want:.4}");
    }
    let (r_hi, r_lo) = (
        on_thread.iter().max_by(|a, b| a.1.total_cmp(&b.1)).unwrap(),
        on_thread.iter().min_by(|a, b| a.1.total_cmp(&b.1)).unwrap(),
    );
    assert!(r_hi.0 - r_lo.0 > 0.25, "taper in the G-code: r {:.4} at z {:.3} → {:.4} at z {:.3}", r_hi.0, r_hi.1, r_lo.0, r_lo.1);
    // Without the core hole (drilling removed): refused by the guard.
    let others: Vec<_> = s.cam_engine.operations.iter().filter(|o| o.feature_id == f.id && o.id != id).map(|o| o.id).collect();
    for o in others {
        s.delete_operation(o);
    }
    let _ = s.cam.generate_planned_toolpaths(&mut s.cam_engine, &mut s.scene);
    let op = s.cam_engine.operation(id).unwrap().clone();
    assert!(op.toolpath_id.is_none(), "NPT without core hole released");
}

/// W1.4 (accepted 2026-12-05): a rest machining path exported on its stored
/// preflight passes the same machine checks as every export — a path outside
/// the work envelope is refused for that (before: the preflight permit alone).
#[test]
fn rest_preflight_export_checks_the_work_envelope() {
    use crate::cam::rest_machining::RestMachiningStatus;
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata/phase8/pocket_island.step");
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import(&p, 0.2).unwrap();
    let bb = doc.bounding_box.expect("bb");
    let mut s = AppState::new();
    s.cam.tool_library = ToolLibrary::default();
    s.document = Some(doc);
    s.scene = scene;
    s.cam.stock = Some(StockBox::from_aabb(bb, 0.2));
    s.cam.rest3d = Some(crate::cam::rest_volume3d::RestVolume3D::from_stock_ex(s.cam.stock.as_ref().unwrap(), 0.8, 96));
    let mut tool = CuttingToolSpec::end_mill(ToolId(1334), "EM2 W1.4", 2.0);
    tool.flute_length = 50.0;
    tool.overall_length = 70.0;
    s.cam.add_tool_spec(&mut s.scene, tool).unwrap();
    {
        let (cam, doc, scene) = (&mut s.cam, s.document.as_ref().unwrap(), &s.scene);
        cam.run_rest_material_comparison(doc, scene).expect("diagnose");
        cam.extract_rest_material_components().expect("components");
        cam.evaluate_rest_machining_candidates(doc).expect("candidates");
        let idx = cam
            .rest_candidates
            .iter()
            .position(|c| {
                matches!(c.status, RestMachiningStatus::Feasible | RestMachiningStatus::Limited)
                    && c.operation_kind == Some(OperationKind::PocketMilling)
            })
            .expect("feasible pocket candidate");
        cam.preflight_rest_candidate(idx, doc, scene).expect("preflight");
    }
    let pkg = s.cam.last_rest_preflight.as_ref().expect("package");
    assert!(pkg.preflight.status.is_accepted(), "{:?}", pkg.preflight.notes);
    let mut tp = pkg.toolpath.clone().expect("preflight path");
    let id = tp.id;
    // Without an operation no tool is bound to the single export: a path with
    // a T number stops earlier („geprüft ist kein Werkzeug“). Without it the
    // preflight branch of the export gate is reached.
    for q in tp.points.iter_mut() {
        q.tool_number = None;
    }
    s.cam.toolpaths.insert(id, tp.clone());
    s.cam.active_toolpath = Some(id);
    // Control: the stored preflight decides (here: restricted geometry
    // coverage without machine CAD) — the work envelope is not involved.
    assert!(!export(&mut s));
    assert!(!s.status.contains("Arbeitsraum") && s.status.contains("Geometrieabdeckung"), "control: {}", s.status);
    // A work envelope the path leaves: refused for that, before the preflight
    // permit (before W1.4 the envelope was never looked at on this branch).
    let p0 = tp.points.iter().find(|q| q.motion == F).expect("feed").position;
    s.cam.work_envelope = Some(Aabb { min: p0 - dvec3(1.0, 1.0, 1.0), max: p0 + dvec3(1.0, 1.0, 50.0) });
    s.cam.work_envelope_enabled = true;
    assert!(!export(&mut s), "outside the work envelope exported");
    assert!(s.status.contains("Arbeitsraum"), "{}", s.status);
}

/// W1.4: „Bahn exportieren“ and „NC-Programm“ refuse a ball mill whose
/// flutes do not reach R with the same words (one place for the pre-checks).
#[test]
fn single_and_program_export_share_the_prechecks() {
    let mut s = state_with_path(HARMLESS);
    {
        let t = s.cam.tools.get_mut(&ToolId(9_101)).unwrap();
        t.kind = crate::cam::tool::ToolKind::BallMill;
        t.corner_radius = t.diameter * 0.5;
        t.flute_length = t.diameter * 0.25;
    }
    assert!(!export(&mut s));
    let single = s.status.clone();
    let dir = tempfile::tempdir().unwrap();
    let out = dir.path().join("prog.nc");
    let mut d = SaveTo(out.clone());
    commands::run("export.program", &mut s, &mut CommandCtx::new(&mut d, false));
    assert!(!out.exists());
    let program = s.status.clone();
    assert!(single.contains("Kugelfräser: Schneidenlänge"), "{single}");
    let why = single.split("Kugelfräser").nth(1).unwrap().to_string();
    assert!(program.contains(&why), "single: {single}\nprogram: {program}");
}

/// W1.4 (accepted 2026-12-05): NC files are written only by the export
/// commands, through the export gate (`app/commands.rs`), and by the writer
/// itself (`cam/toolpath_export.rs`) — no other code (no demo) writes NC.
/// Test files are exempt.
#[test]
fn nc_is_written_only_through_the_export_gate() {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("src");
    let allowed = ["app/commands.rs", "cam/toolpath_export.rs"];
    let calls = ["save_prepared_export(", "save_prepared_export_in_slot(", "write_gcode_atomic("];
    let mut found = Vec::new();
    let mut stack = vec![root.clone()];
    while let Some(d) = stack.pop() {
        for e in std::fs::read_dir(&d).unwrap().flatten() {
            let p = e.path();
            if p.is_dir() {
                stack.push(p);
                continue;
            }
            let rel = p.strip_prefix(&root).unwrap().to_string_lossy().replace('\\', "/");
            if !rel.ends_with(".rs") || rel.ends_with("_tests.rs") || allowed.contains(&rel.as_str()) {
                continue;
            }
            let text = std::fs::read_to_string(&p).unwrap();
            // In-file test modules are exempt.
            let code = text.split("#[cfg(test)]").next().unwrap_or("");
            for (n, line) in code.lines().enumerate() {
                if line.trim_start().starts_with("//") {
                    continue;
                }
                if calls.iter().any(|c| line.contains(c)) {
                    found.push(format!("{rel}:{}: {}", n + 1, line.trim()));
                }
            }
        }
    }
    assert!(found.is_empty(), "NC written outside the export gate:\n{}", found.join("\n"));
}

/// No fixed home path in the sources, tests included (2026-12-05):
/// artefacts go to `cam::cache_dir()`.
#[test]
fn no_fixed_home_path_in_the_sources() {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("src");
    let needle = ["\"/", "ho", "me/"].concat();
    let mut found = Vec::new();
    let mut stack = vec![root.clone()];
    while let Some(d) = stack.pop() {
        for e in std::fs::read_dir(&d).unwrap().flatten() {
            let p = e.path();
            if p.is_dir() {
                stack.push(p);
            } else if p.extension().is_some_and(|x| x == "rs") {
                let text = std::fs::read_to_string(&p).unwrap();
                for (n, line) in text.lines().enumerate() {
                    if line.contains(&needle) {
                        found.push(format!("{}:{}", p.strip_prefix(&root).unwrap().display(), n + 1));
                    }
                }
            }
        }
    }
    assert!(found.is_empty(), "fixed home paths: {found:?}");
}

/// 3D-Schruppen through the app: a block with all edges rounded R8
/// (cylinder and sphere patches), the tile on its lowest feature, paths generated and
/// accepted by the guard and the part check, the roughing stays the
/// allowance off the vertical walls, and the program is exported.
#[test]
fn rough3d_on_rounded_block_is_checked_and_exported() {
    let dir = tempfile::tempdir().unwrap();
    let step = dir.path().join("rounded_block.step");
    let shape = opencascade::primitives::Shape::box_with_dimensions(60.0, 40.0, 25.0).fillet(8.0);
    crate::cad::step_io::write_step(&shape, &step).unwrap();
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import(&step, 0.2).expect("import");
    let mut s = AppState::new();
    s.cam.tool_library = ToolLibrary::default();
    s.scene = scene;
    s.document = Some(doc);
    let mut d = SaveTo(dir.path().join("rough3d.nc"));
    let mut run = |s: &mut AppState, cmd: &str| commands::run(cmd, s, &mut CommandCtx::new(&mut d, false));
    run(&mut s, "feature.recognize");
    run(&mut s, "stock.from_model");
    let body = s.document.as_ref().unwrap().bounding_box.unwrap();
    // The feature reaching lowest: the roughing goes down to its bottom.
    let f = s
        .cam_engine
        .features
        .iter()
        .filter(|f| f.bounds.is_some())
        .min_by(|a, b| a.bounds.unwrap().min.z.total_cmp(&b.bounds.unwrap().min.z))
        .cloned()
        .expect("a feature");
    s.cam_engine.operations.clear();
    s.cam_engine.select_feature_only(f.id);
    run(&mut s, "strat.rough3d_part");
    let op = s.cam_engine.operations.iter().find(|o| o.kind == OperationKind::ThreeDRoughing).cloned();
    let op = op.unwrap_or_else(|| panic!("no 3D roughing: {}", s.status));
    let tool = s.cam.tools[&op.tool_id.unwrap()].clone();
    assert!(matches!(tool.kind, crate::cam::tool::ToolKind::EndMill | crate::cam::tool::ToolKind::BullNose), "{tool:?}");
    run(&mut s, "plan.toolpaths");
    let op = s.cam_engine.operation(op.id).unwrap().clone();
    let tid = op.toolpath_id.unwrap_or_else(|| panic!("no path: {:?} / {}", op.strategy_notes, s.status));
    let feeds: Vec<_> =
        s.cam.toolpaths[&tid].points.iter().filter(|p| p.motion == MotionType::Feed).map(|p| p.position).collect();
    assert!(feeds.len() > 20, "{} feeds", feeds.len());
    let (r, a) = (tool.diameter * 0.5, op.floor_allowance.max(0.3));
    let floor = f.bounds.unwrap().min.z.max(s.cam.stock.as_ref().unwrap().aabb.min.z);
    let z_min = feeds.iter().map(|p| p.z).fold(f64::INFINITY, f64::min);
    assert!((z_min - (floor + a)).abs() < 0.05, "deepest level {z_min}, floor {floor}");
    // Beside the vertical walls (below the top rounding, above the bottom
    // one): never closer than the allowance.
    let mut close = 0;
    for p in feeds.iter().filter(|p| p.z > body.min.z + 8.0 && p.z < body.max.z - 8.0) {
        // Footprint: the block with its vertical edges rounded R8 too.
        let dx = (body.min.x + 8.0 - p.x).max(p.x - body.max.x + 8.0).max(0.0);
        let dy = (body.min.y + 8.0 - p.y).max(p.y - body.max.y + 8.0).max(0.0);
        let gap = dx.hypot(dy) - 8.0 - r;
        assert!(gap >= a - 0.15, "tool at {p:?} {gap:.3} mm off the wall");
        if gap < a + 1.0 {
            close += 1;
        }
    }
    assert!(close > 0, "the roughing never comes near the walls");
    for o in s.cam_engine.operations.iter_mut() {
        o.enabled = o.id == op.id;
    }
    run(&mut s, "export.program");
    let prog = std::fs::read_to_string(dir.path().join("rough3d.nc")).unwrap_or_else(|_| panic!("{}", s.status));
    assert!(prog.lines().filter(|l| l.starts_with("G1")).count() > 20, "{prog}");
}

/// 3D-Schruppen of a part with a pocket open from above, through the app
/// (accepted 2026-12-08): the pocket is roughed from inside down to its
/// floor plus the allowance, the path passes the guard, the part check and
/// the collision check and is exported.
#[test]
fn rough3d_clears_an_open_pocket_through_the_app() {
    use opencascade::primitives::Shape;
    let dir = tempfile::tempdir().unwrap();
    let step = dir.path().join("pocket_block.step");
    let block = Shape::box_from_corners(glam::DVec3::new(0.0, 0.0, 0.0), glam::DVec3::new(80.0, 60.0, 25.0));
    let pocket = Shape::box_from_corners(glam::DVec3::new(20.0, 15.0, 10.0), glam::DVec3::new(60.0, 45.0, 26.0)).fillet(4.0);
    let shape: Shape = block.subtract(&pocket).into();
    crate::cad::step_io::write_step(&shape, &step).unwrap();
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import(&step, 0.2).expect("import");
    let mut s = AppState::new();
    s.cam.tool_library = ToolLibrary::default();
    s.scene = scene;
    s.document = Some(doc);
    let mut d = SaveTo(dir.path().join("rough3d_pocket.nc"));
    let mut run = |s: &mut AppState, cmd: &str| commands::run(cmd, s, &mut CommandCtx::new(&mut d, false));
    run(&mut s, "feature.recognize");
    run(&mut s, "stock.from_model");
    let body = s.document.as_ref().unwrap().bounding_box.unwrap();
    // Where the part stands now (laid onto the table with its stock).
    let lz = glam::DVec3::Z * s.cam_engine.workpiece_z;
    let body = Aabb { min: body.min + lz, max: body.max + lz };
    let f = s
        .cam_engine
        .features
        .iter()
        .filter(|f| f.bounds.is_some())
        .min_by(|a, b| a.bounds.unwrap().min.z.total_cmp(&b.bounds.unwrap().min.z))
        .cloned()
        .expect("a feature");
    s.cam_engine.operations.clear();
    s.cam_engine.select_feature_only(f.id);
    run(&mut s, "strat.rough3d_part");
    let op = s.cam_engine.operations.iter().find(|o| o.kind == OperationKind::ThreeDRoughing).cloned();
    let op = op.unwrap_or_else(|| panic!("no 3D roughing: {}", s.status));
    let tool = s.cam.tools[&op.tool_id.unwrap()].clone();
    run(&mut s, "plan.toolpaths");
    let op = s.cam_engine.operation(op.id).unwrap().clone();
    let tid = op.toolpath_id.unwrap_or_else(|| panic!("no path: {:?} / {} / {:?}", op.strategy_notes, s.status, s.cam_engine.machine_findings.iter().map(|m| m.reason.clone()).collect::<Vec<_>>()));
    let feeds: Vec<_> =
        s.cam.toolpaths[&tid].points.iter().filter(|p| p.motion == MotionType::Feed).map(|p| p.position).collect();
    let (r, a) = (tool.diameter * 0.5, op.floor_allowance.max(0.3));
    // Pocket (body coordinates): 20…60 × 15…45 from z 10 up.
    let o = body.min;
    let in_pocket: Vec<_> = feeds
        .iter()
        .filter(|p| p.x > o.x + 20.0 && p.x < o.x + 60.0 && p.y > o.y + 15.0 && p.y < o.y + 45.0 && p.z < o.z + 25.0)
        .collect();
    assert!(!in_pocket.is_empty(), "pocket not roughed (tool Ø{})", tool.diameter);
    let z_min = in_pocket.iter().map(|p| p.z).fold(f64::INFINITY, f64::min);
    assert!(z_min < o.z + 10.0 + a + 0.05 && z_min > o.z + 10.0 + a - 0.05, "pocket floor level {z_min}");
    for p in &in_pocket {
        let gap = (p.x - o.x - 20.0).min(o.x + 60.0 - p.x).min(p.y - o.y - 15.0).min(o.y + 45.0 - p.y) - r;
        assert!(gap >= a - 0.15, "tool at {p:?} {gap:.3} mm off the pocket wall");
    }
    for o in s.cam_engine.operations.iter_mut() {
        o.enabled = o.id == op.id;
    }
    run(&mut s, "export.program");
    let prog = std::fs::read_to_string(dir.path().join("rough3d_pocket.nc")).unwrap_or_else(|_| panic!("{}", s.status));
    assert!(prog.lines().filter(|l| l.starts_with("G1")).count() > 20, "{prog}");
}

/// The two tiles of the 3D roughing: „3D Feature“ clears only over the marked
/// pocket, „3D Teil“ the whole stock without a marked feature; they stand side
/// by side, the part first, both are exported; the depth limit holds.
#[test]
fn rough3d_clears_the_feature_or_the_whole_part() {
    use crate::cam::operations::RoughRegion;
    use opencascade::primitives::Shape;
    let dir = tempfile::tempdir().unwrap();
    let step = dir.path().join("pocket_block.step");
    let block = Shape::box_from_corners(glam::DVec3::ZERO, glam::DVec3::new(80.0, 60.0, 25.0));
    let pocket = Shape::box_from_corners(glam::DVec3::new(20.0, 15.0, 10.0), glam::DVec3::new(60.0, 45.0, 26.0)).fillet(4.0);
    let shape: Shape = block.subtract(&pocket).into();
    crate::cad::step_io::write_step(&shape, &step).unwrap();
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import(&step, 0.2).expect("import");
    let mut s = AppState::new();
    s.cam.tool_library = ToolLibrary::default();
    s.scene = scene;
    s.document = Some(doc);
    let mut d = SaveTo(dir.path().join("two_tiles.nc"));
    let mut run = |s: &mut AppState, cmd: &str| commands::run(cmd, s, &mut CommandCtx::new(&mut d, false));
    run(&mut s, "feature.recognize");
    run(&mut s, "stock.from_model");
    let low = s.cam_engine.features.iter().filter_map(|f| f.bounds).map(|b| b.min.z).fold(f64::INFINITY, f64::min);
    let stock = s.cam.stock.as_ref().unwrap().aabb;
    // Inside the block: the pocket's extent.
    let pocket = s
        .cam_engine
        .features
        .iter()
        .filter(|f| f.bounds.is_some_and(|b| b.min.z > low + 5.0 && b.max.x - b.min.x < 45.0 && b.max.x - b.min.x > 30.0))
        .min_by(|a, b| a.bounds.unwrap().min.z.total_cmp(&b.bounds.unwrap().min.z))
        .cloned()
        .expect("the pocket");
    let pb = pocket.bounds.unwrap();
    s.cam_engine.operations.clear();
    s.cam_engine.select_feature_only(pocket.id);
    run(&mut s, "strat.rough3d");
    let feature_op = s.cam_engine.operations.iter().find(|o| o.kind == OperationKind::ThreeDRoughing).map(|o| o.id).unwrap_or_else(|| panic!("{}", s.status));
    assert_eq!(s.cam_engine.operation(feature_op).unwrap().rough_region, RoughRegion::Feature);
    // The whole part: nothing marked.
    s.cam_engine.clear_picks();
    s.cam_engine.selected_feature = None;
    s.cam_engine.selected_features.clear();
    for _ in 0..2 {
        run(&mut s, "strat.rough3d_part");
    }
    let parts: Vec<_> = s.cam_engine.operations.iter().filter(|o| o.roughs_whole_part()).map(|o| (o.id, o.feature_id)).collect();
    assert_eq!(parts.len(), 1, "planned twice, replaced: {}", s.status);
    let (part_op, holder) = parts[0];
    let pos = |s: &AppState, id| s.cam_engine.operation_order.iter().position(|o| *o == id).unwrap();
    assert!(pos(&s, part_op) < pos(&s, feature_op), "the part is roughed first");
    // Another strategy on the feature it hangs on leaves it.
    s.cam_engine.select_feature_only(holder);
    run(&mut s, "strat.contour");
    run(&mut s, "strat.rough3d");
    assert!(s.cam_engine.operation(part_op).is_some(), "{}", s.status);
    s.cam_engine.operations.retain(|o| o.id == part_op || o.id == feature_op);
    s.cam_engine.recompute_order();

    let path = |s: &AppState, id| {
        let op = s.cam_engine.operation(id).unwrap();
        let r = s.cam.tools[&op.tool_id.unwrap()].diameter * 0.5;
        let tid = op.toolpath_id.unwrap_or_else(|| panic!("no path: {:?} / {}", op.strategy_notes, s.status));
        let feeds: Vec<_> = s.cam.toolpaths[&tid].points.iter().filter(|p| p.motion == MotionType::Feed).map(|p| p.position).collect();
        assert!(feeds.len() > 20);
        let z = feeds.iter().map(|p| p.z).fold(f64::INFINITY, f64::min);
        (feeds, r, z, op.floor_allowance)
    };
    let only = |s: &mut AppState, id| {
        for o in s.cam_engine.operations.iter_mut() {
            o.enabled = o.id == id;
        }
    };
    // The feature alone, from the full stock.
    only(&mut s, feature_op);
    run(&mut s, "plan.toolpaths");
    let (feeds, r, z, a) = path(&s, feature_op);
    assert!(feeds.iter().all(|p| p.x > pb.min.x - 2.0 * r - 0.1 && p.x < pb.max.x + 2.0 * r + 0.1 && p.y > pb.min.y - 2.0 * r - 0.1 && p.y < pb.max.y + 2.0 * r + 0.1), "outside the pocket's area");
    assert!((z - (pb.min.z + a)).abs() < 0.05, "deepest {z}, pocket floor {}", pb.min.z);
    run(&mut s, "export.program");
    assert!(dir.path().join("two_tiles.nc").is_file(), "{}", s.status);
    std::fs::remove_file(dir.path().join("two_tiles.nc")).unwrap();
    // The whole part, down to its lowest point.
    only(&mut s, part_op);
    run(&mut s, "plan.toolpaths");
    let (feeds, r, z, a) = path(&s, part_op);
    assert!((z - (low.max(stock.min.z) + a)).abs() < 0.05, "deepest {z}, part from {low}");
    let reach = feeds.iter().map(|p| p.x).fold(f64::INFINITY, f64::min);
    assert!(reach < stock.min.x + r, "nothing cleared beside the part: {reach}");
    run(&mut s, "export.program");
    assert!(dir.path().join("two_tiles.nc").is_file(), "{}", s.status);
    // Not deeper than the limit.
    s.cam_engine.operation_mut(part_op).unwrap().rough_depth = 8.0;
    run(&mut s, "plan.toolpaths");
    let (_, _, z, _) = path(&s, part_op);
    assert!((z - (stock.max.z - 8.0)).abs() < 0.05, "deepest {z}, limit {}", stock.max.z - 8.0);

    // A project from before the choice keeps the whole stock.
    let mut old = serde_json::to_value(s.cam_engine.operation(feature_op).unwrap()).unwrap();
    old.as_object_mut().unwrap().retain(|k, _| !k.starts_with("rough_region") && !k.starts_with("rough_depth"));
    let old: crate::cam::operations::CamOperation = serde_json::from_value(old).unwrap();
    assert_eq!((old.rough_region, old.rough_depth), (RoughRegion::Auto, 0.0));
    assert!(!old.rough_region.is_feature_only(pocket.kind));
    assert!(old.rough_region.is_feature_only(crate::cam::feature::FeatureKind::Freeform));
}

/// 3D-Schlichten after 3D-Schruppen through the app: the rounded block
/// roughed (stepdown 1), then finished with a bull nose Ø10 r2, a ball nose
/// and an end mill Ø10 (tile, own tool); each path accepted by the guard
/// (entries over the material the roughing left) and the part check, and
/// exported.
#[test]
fn bull_nose_3d_finishing_through_the_app() {
    finish_after_rough3d("bull_nose", 2.0);
    finish_after_rough3d("ball_mill", 5.0);
    finish_after_rough3d("end_mill", 0.0);
}

fn finish_after_rough3d(kind: &str, corner: f64) {
    let dir = tempfile::tempdir().unwrap();
    let step = dir.path().join("rounded_block.step");
    let shape = opencascade::primitives::Shape::box_with_dimensions(60.0, 40.0, 25.0).fillet(8.0);
    crate::cad::step_io::write_step(&shape, &step).unwrap();
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import(&step, 0.2).expect("import");
    let mut s = AppState::new();
    s.cam.tool_library = ToolLibrary::default();
    let tool: crate::cam::tool_library::LibraryTool = serde_json::from_value(serde_json::json!({
        "number": 77, "name": "Finish Ø10", "kind": kind, "diameter": 10.0, "corner_radius": corner,
        "flutes": 3, "flute_length": 30.0, "overall_length": 80.0, "tool_material": "carbide"
    }))
    .unwrap();
    s.cam.tool_library.tools.push(tool);
    s.scene = scene;
    s.document = Some(doc);
    let mut d = SaveTo(dir.path().join("finish3d.nc"));
    let mut run = |s: &mut AppState, cmd: &str| commands::run(cmd, s, &mut CommandCtx::new(&mut d, false));
    run(&mut s, "feature.recognize");
    run(&mut s, "stock.from_model");
    let top = s
        .cam_engine
        .features
        .iter()
        .filter(|f| f.bounds.is_some())
        .max_by(|a, b| a.bounds.unwrap().max.z.total_cmp(&b.bounds.unwrap().max.z))
        .cloned()
        .expect("a feature");
    let low = s
        .cam_engine
        .features
        .iter()
        .filter(|f| f.bounds.is_some())
        .min_by(|a, b| a.bounds.unwrap().min.z.total_cmp(&b.bounds.unwrap().min.z))
        .cloned()
        .unwrap();
    s.cam_engine.operations.clear();
    // Roughed first (3D-Schruppen around the whole part), then finished.
    s.cam_engine.select_feature_only(low.id);
    run(&mut s, "strat.rough3d_part");
    for o in s.cam_engine.operations.iter_mut().filter(|o| o.kind == OperationKind::ThreeDRoughing) {
        o.stepdown = 1.0;
    }
    s.cam_engine.select_feature_only(top.id);
    run(&mut s, "strat.3d");
    let tid = s.cam.tools.values().find(|t| t.name == "Finish Ø10").map(|t| t.id).expect("tool in the table");
    let op_id = {
        let op = s.cam_engine.operations.iter_mut().find(|o| o.kind == OperationKind::ThreeDFinishing).expect("3D op");
        op.tool_id = Some(tid);
        op.stepdown = 1.0;
        op.stepover = 1.5;
        op.id
    };
    let tools: Vec<_> = s.cam.tools.values().cloned().collect();
    let body = s.document.as_ref().unwrap().bounding_box;
    s.cam_engine.validate_all(&tools, s.cam.stock.as_ref(), body.as_ref());
    let op = s.cam_engine.operation(op_id).unwrap().clone();
    assert_ne!(op.feasibility, crate::cam::feasibility::FeasibilityStatus::Infeasible, "{kind}: {:?}", op.strategy_notes);
    run(&mut s, "plan.toolpaths");
    let op = s.cam_engine.operation(op_id).unwrap().clone();
    let path = op.toolpath_id.unwrap_or_else(|| panic!("{kind}: no path: {:?} / {}", op.strategy_notes, s.status));
    let feeds = s.cam.toolpaths[&path].points.iter().filter(|p| p.motion == MotionType::Feed).count();
    assert!(feeds > 50, "{kind}: {feeds} feeds");
    run(&mut s, "export.program");
    let prog = std::fs::read_to_string(dir.path().join("finish3d.nc")).unwrap_or_else(|_| panic!("{kind}: {}", s.status));
    assert!(prog.contains("T77"), "{kind}: tool not in the program");
}

/// Adaptiv and Planfräsen of a top face carrying free-form material that
/// is no feature (a spherical dome, a pin lying on the face): the part
/// material above the face is an obstacle, so both clear the face down to
/// its plane around dome and pin; before, every level ran through the dome
/// and the part check refused the path.
#[test]
fn face_clearing_keeps_off_a_free_form_dome() {
    use opencascade::primitives::Shape;
    let dir = tempfile::tempdir().unwrap();
    let step = dir.path().join("dome_block.step");
    // Dome: spherical cap Ø40 × 12 on the top face z 18.
    let (base_r, cap_h) = (20.0_f64, 12.0_f64);
    let r = (base_r * base_r + cap_h * cap_h) / (2.0 * cap_h);
    let sphere = Shape::sphere(r).at(glam::DVec3::new(0.0, 0.0, 18.0 + cap_h - r)).build();
    let above = Shape::box_from_corners(glam::DVec3::new(-30.0, -30.0, 18.0), glam::DVec3::new(30.0, 30.0, 40.0));
    let dome: Shape = sphere.intersect(&above).into();
    let block = Shape::box_from_corners(glam::DVec3::new(-40.0, -30.0, 0.0), glam::DVec3::new(40.0, 30.0, 18.0));
    let pin = Shape::cylinder_from_points(glam::DVec3::new(0.0, 0.0, 18.0), glam::DVec3::new(30.0, 0.0, 18.0), 3.0);
    let shape: Shape = Shape::from(block.union(&dome)).union(&pin).into();
    crate::cad::step_io::write_step(&shape, &step).unwrap();
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import(&step, 0.2).expect("import");
    let mut s = AppState::new();
    s.cam.tool_library = ToolLibrary::default();
    s.scene = scene;
    s.document = Some(doc);
    let mut d = SaveTo(dir.path().join("dome.nc"));
    let mut run = |s: &mut AppState, cmd: &str| commands::run(cmd, s, &mut CommandCtx::new(&mut d, false));
    run(&mut s, "feature.recognize");
    run(&mut s, "stock.from_model");
    // Laid onto the table the block stands higher: measured as built.
    let lz = s.cam_engine.workpiece_z;
    let top = s
        .cam_engine
        .features
        .iter()
        .find(|f| f.kind == crate::cam::feature::FeatureKind::PlanarFace && f.bounds.is_some_and(|b| (b.max.z - lz - 18.0).abs() < 1e-3 && b.size().x > 70.0))
        .map(|f| f.id)
        .expect("top face");
    for (tile, kind) in [("strat.adaptive", OperationKind::AdaptiveClearing), ("strat.face", OperationKind::FaceMilling)] {
        s.cam_engine.operations.clear();
        s.cam_engine.select_feature_only(top);
        run(&mut s, tile);
        let op = s.cam_engine.operations.iter().find(|o| o.kind == kind).cloned().unwrap_or_else(|| panic!("{tile}: {}", s.status));
        let tool_r = s.cam.tools[&op.tool_id.unwrap()].diameter * 0.5;
        run(&mut s, "plan.toolpaths");
        let op = s.cam_engine.operation(op.id).unwrap().clone();
        let tid = op.toolpath_id.unwrap_or_else(|| panic!("{tile}: no path: {:?}", op.strategy_notes));
        let feeds: Vec<_> =
            s.cam.toolpaths[&tid].points.iter().filter(|p| p.motion == MotionType::Feed).map(|p| p.position - glam::DVec3::Z * lz).collect();
        let z_min = feeds.iter().map(|p| p.z).fold(f64::INFINITY, f64::min);
        assert!((z_min - 18.0).abs() < 0.05, "{tile}: floor {z_min}");
        assert!(feeds.iter().any(|p| p.z < 18.05 && p.y < -base_r && p.x.abs() < 5.0), "{tile}: face beside the dome not cleared");
        for p in feeds.iter().filter(|p| p.z < 30.0) {
            // Dome radius at the tool tip height (the cap narrows upward).
            let h = (p.z - (18.0 + cap_h - r)).max(0.0);
            let dome_r = if h < r { (r * r - h * h).sqrt().min(base_r) } else { 0.0 };
            assert!(p.x.hypot(p.y) >= dome_r + tool_r - 0.3, "{tile}: tool at {p:?} in the dome");
            if p.z < 21.0 {
                // Distance to the pin's outline (x 0..30, y ±3), its end and corners too.
                let to_pin = (p.x - p.x.clamp(0.0, 30.0)).hypot((p.y.abs() - 3.0).max(0.0));
                assert!(to_pin >= tool_r - 0.3, "{tile}: tool at {p:?} on the pin");
            }
        }
    }
}

/// 3D finishing after a 3D roughing that left steps out (its note says so,
/// 2026-12-15): the finishing counts on a whole stepdown there, not on one
/// intermediate level — its ramps start above it, the guard allows it.
#[test]
fn finishing_counts_on_the_steps_the_roughing_left_out() {
    use opencascade::primitives::Shape;
    let v = glam::DVec3::new;
    let dir = tempfile::tempdir().unwrap();
    let step = dir.path().join("bowl.step");
    // A shallow bowl: its narrow rings have no way in from beside.
    let block = Shape::box_from_corners(v(-30.0, -25.0, 0.0), v(30.0, 25.0, 20.0));
    let bowl = Shape::sphere(30.0).at(v(0.0, 0.0, 42.0)).build();
    let shape: Shape = block.subtract(&bowl).into();
    crate::cad::step_io::write_step(&shape, &step).unwrap();
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import(&step, 0.2).expect("import");
    let mut s = AppState::new();
    s.cam.tool_library = ToolLibrary::default();
    s.scene = scene;
    s.document = Some(doc);
    let mut d = SaveTo(dir.path().join("bowl.nc"));
    let mut run = |s: &mut AppState, cmd: &str| commands::run(cmd, s, &mut CommandCtx::new(&mut d, false));
    run(&mut s, "feature.recognize");
    run(&mut s, "stock.from_model");
    run(&mut s, "plan.auto");
    // The smaller roughing cutter alone, then the finishing.
    let fine = s
        .cam_engine
        .operations
        .iter()
        .filter(|o| o.kind == OperationKind::ThreeDRoughing)
        .min_by(|a, b| a.stepdown.total_cmp(&b.stepdown))
        .map(|o| o.id)
        .expect("3D roughing");
    s.cam_engine.operations.retain(|o| o.id == fine || o.kind == OperationKind::ThreeDFinishing);
    run(&mut s, "plan.toolpaths");
    let rough = s.cam_engine.operation(fine).unwrap();
    assert!(rough.toolpath_id.is_some(), "{:?}", rough.strategy_notes);
    assert!(
        rough.strategy_notes.iter().any(|n| crate::i18n::starts_with_key(n, "rough3d.steps_left")),
        "no step left out: {:?}",
        rough.strategy_notes
    );
    let (left, allowed) = s.cam.last_finish_rest.expect("finishing after the roughing");
    let want = rough.stepdown + crate::cam::toolpath_gen::rough3d::DEFAULT_ALLOWANCE_MM;
    assert!((left - want).abs() < 1e-6, "{left} mm left, want {want}");
    assert!(allowed >= want, "{allowed}");
}

/// A face at 45° is milled from above in steps and finished with a ball (it
/// was planned with a tilted spindle: the limit was 41°, and the machine
/// cannot tilt); the program is written.
#[test]
fn a_face_at_45_degrees_is_milled_from_above() {
    use opencascade::primitives::{Edge, Face, Shape, Wire};
    let dir = tempfile::tempdir().unwrap();
    let v = |x: f64, z: f64| glam::DVec3::new(x, -20.0, z);
    let p = [v(-30.0, 0.0), v(30.0, 0.0), v(30.0, 8.0), v(12.0, 26.0), v(-30.0, 26.0), v(-30.0, 0.0)];
    let outline = Wire::from_edges(&p.windows(2).map(|w| Edge::segment(w[0], w[1])).collect::<Vec<_>>());
    let shape: Shape = Face::from_wire(&outline).extrude(glam::DVec3::new(0.0, 40.0, 0.0)).into();
    let step = dir.path().join("slope.step");
    crate::cad::step_io::write_step(&shape, &step).unwrap();
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import(&step, 0.2).expect("import");
    let mut s = AppState::new();
    s.cam.tool_library = ToolLibrary::default();
    s.scene = scene;
    s.document = Some(doc);
    for cmd in ["feature.recognize", "stock.from_model", "plan.auto", "plan.toolpaths", "export.program"] {
        commands::run(cmd, &mut s, &mut CommandCtx::new(&mut SaveTo(dir.path().join("slope.nc")), false));
    }
    let slope = |o: &&crate::cam::operations::CamOperation| {
        s.cam_engine.feature(o.feature_id).and_then(|f| f.bounds).is_some_and(|b| (b.size().x - 18.0).abs() < 0.1 && (b.size().z - 18.0).abs() < 0.1)
    };
    let ops: Vec<_> = s.cam_engine.operations.iter().filter(slope).collect();
    assert_eq!(ops.iter().map(|o| o.kind).collect::<Vec<_>>(), [OperationKind::StepMilling, OperationKind::ThreeDFinishing], "{}", s.status);
    for o in ops {
        assert!(o.toolpath_id.is_some(), "{}: {:?}", o.name, o.strategy_notes);
    }
    assert!(dir.path().join("slope.nc").is_file(), "{}", s.status);
}

/// The slope of a notch 8 mm wide: the steps' cutter does not get in. Where
/// the ball after it takes the whole face, that is no fault; without the
/// ball's path it is one.
#[test]
fn a_slope_in_a_narrow_notch_is_left_to_the_ball() {
    use opencascade::primitives::{Edge, Face, Shape, Wire};
    let dir = tempfile::tempdir().unwrap();
    let v = |x: f64, z: f64| glam::DVec3::new(x, -4.0, z);
    let p = [v(0.0, 20.0), v(8.0, 12.0), v(8.0, 20.0), v(0.0, 20.0)];
    let outline = Wire::from_edges(&p.windows(2).map(|w| Edge::segment(w[0], w[1])).collect::<Vec<_>>());
    let notch: Shape = Face::from_wire(&outline).extrude(glam::DVec3::new(0.0, 8.0, 0.0)).into();
    let shape: Shape = Shape::box_from_corners(glam::DVec3::new(-30.0, -20.0, 0.0), glam::DVec3::new(30.0, 20.0, 20.0)).subtract(&notch).into();
    let step = dir.path().join("notch.step");
    crate::cad::step_io::write_step(&shape, &step).unwrap();
    for ball in [true, false] {
        let (doc, scene) = StepImporter::new(OcctKernel::new()).import(&step, 0.2).expect("import");
        let mut s = AppState::new();
        s.cam.tool_library = ToolLibrary::default();
        s.cam.tool_library.tools.retain(|t| !matches!(t.kind, crate::cam::tool::ToolKind::EndMill | crate::cam::tool::ToolKind::BullNose) || t.diameter >= 12.0);
        s.scene = scene;
        s.document = Some(doc);
        let run = |s: &mut AppState, cmd: &str| commands::run(cmd, s, &mut CommandCtx::new(&mut SaveTo(dir.path().join("notch.nc")), false));
        for cmd in ["feature.recognize", "stock.from_model", "plan.auto"] {
            run(&mut s, cmd);
        }
        let steps = s.cam_engine.operations.iter().find(|o| o.kind == OperationKind::StepMilling).unwrap_or_else(|| panic!("no steps: {}", s.status)).id;
        let feature = s.cam_engine.operation(steps).unwrap().feature_id;
        for o in s.cam_engine.operations.iter_mut().filter(|o| o.feature_id == feature && o.kind == OperationKind::ThreeDFinishing) {
            o.enabled = ball;
        }
        run(&mut s, "plan.toolpaths");
        let notes = &s.cam_engine.operation(steps).unwrap().strategy_notes;
        let fin: Vec<_> = s.cam_engine.operations.iter().filter(|o| o.feature_id == feature && o.kind == OperationKind::ThreeDFinishing).map(|o| (o.toolpath_id.is_some(), &o.strategy_notes)).collect();
        assert!(s.cam_engine.operation(steps).unwrap().toolpath_id.is_none(), "{notes:?}");
        assert_eq!(notes.iter().any(|n| crate::i18n::starts_with_key(n, "session.nothing_to_cut")), ball, "{notes:?} {fin:?}");
        assert_eq!(notes.iter().any(|n| crate::i18n::starts_with_key(n, "session.path_rejected")), !ball, "{notes:?} {fin:?}");
    }
}

/// Height of the top of [`wavy_block`] at `x`: gentle waves the large ball
/// follows, and a valley at 0 that is narrower than it.
fn wavy_height(x: f64) -> f64 {
    18.0 + (x / 25.0 * std::f64::consts::PI).cos() - 2.5 * (-(x / 1.8).powi(2)).exp()
}

/// A block 60 × 30 whose whole top is one spline surface ([`wavy_height`]
/// along X), with the ball mills Ø8, Ø4 and Ø2 in the table.
fn wavy_block(dir: &std::path::Path) -> AppState {
    use opencascade::primitives::{Edge, Face, Shape, Wire};
    let v = |x: f64, z: f64| glam::DVec3::new(x, -15.0, z);
    let step = dir.join("wavy.step");
    let top = Edge::spline_from_points((0..=120).map(|i| -30.0 + 0.5 * i as f64).map(|x| v(x, wavy_height(x))), None);
    let (a, b) = (v(-30.0, wavy_height(-30.0)), v(30.0, wavy_height(30.0)));
    let (c, d) = (v(30.0, 0.0), v(-30.0, 0.0));
    let outline = Wire::from_edges(&[top, Edge::segment(b, c), Edge::segment(c, d), Edge::segment(d, a)]);
    let shape: Shape = Face::from_wire(&outline).extrude(glam::DVec3::new(0.0, 30.0, 0.0)).into();
    crate::cad::step_io::write_step(&shape, &step).unwrap();
    let (doc, scene) = StepImporter::new(OcctKernel::new()).import(&step, 0.2).expect("import");
    let mut s = AppState::new();
    s.cam.tool_library = ToolLibrary::default();
    let balls = |t: &crate::cam::tool_library::LibraryTool| t.kind == crate::cam::tool::ToolKind::BallMill;
    let mut ball = s.cam.tool_library.tools.iter().find(|t| balls(t)).expect("a ball mill").clone();
    s.cam.tool_library.tools.retain(|t| !balls(t));
    for (n, d) in [(901, 8.0), (902, 4.0), (903, 2.0)] {
        (ball.number, ball.diameter, ball.corner_radius, ball.flute_length) = (n, d, 0.5 * d, 10.0);
        ball.name = format!("Kugel {d}");
        s.cam.tool_library.tools.push(ball.clone());
    }
    s.scene = scene;
    s.document = Some(doc);
    s
}

/// Plans [`wavy_block`] with the auto plan and generates the paths.
fn planned_wavy_block(dir: &std::path::Path) -> AppState {
    let mut s = wavy_block(dir);
    for cmd in ["feature.recognize", "stock.from_model", "plan.auto", "plan.toolpaths"] {
        commands::run(cmd, &mut s, &mut CommandCtx::new(&mut SaveTo(dir.join("wavy.nc")), false));
    }
    s
}

/// The rest finishing's path in [`wavy_block`]: cuts, how many of them
/// lie beside the valley, how deep `below(distance from the axis)` cuts
/// into the surface, and the lowest tip over the block's underside.
fn rest_in_the_valley(s: &AppState, below: impl Fn(f64) -> f64, r: f64) -> (usize, usize, f64, f64) {
    let op = s.cam_engine.operations.iter().find(|o| o.rest_finish).expect("a rest finishing");
    let tp = op.toolpath_id.and_then(|t| s.cam.toolpaths.get(&t)).unwrap_or_else(|| panic!("{:?}", op.strategy_notes));
    let b = s.cam_engine.feature(op.feature_id).unwrap().bounds.unwrap();
    // The surface where it lies now (highest point: a wave's crest).
    let top = (-300..=300).map(|i| wavy_height(0.1 * i as f64)).fold(f64::NEG_INFINITY, f64::max);
    let (x0, z0) = (0.5 * (b.min.x + b.max.x), b.max.z - top);
    let (mut n, mut beside, mut worst, mut lowest) = (0, 0, f64::NEG_INFINITY, f64::INFINITY);
    for w in tp.points.windows(2).filter(|w| w[1].motion != MotionType::Rapid) {
        for k in 0..=4 {
            let q = w[0].position.lerp(w[1].position, 0.25 * k as f64);
            for i in -20..=20 {
                let d = r * i as f64 / 20.0;
                let x = q.x + d - x0;
                if x.abs() <= 30.0 {
                    worst = worst.max(z0 + wavy_height(x) - (q.z + below(d.abs())));
                }
            }
        }
        if w[1].role == crate::cam::toolpath::MoveRole::Cut {
            n += 1;
            beside += usize::from((w[1].position.x - x0).abs() > 6.0);
            lowest = lowest.min(w[1].position.z - z0);
        }
    }
    eprintln!("{n} cuts, {beside} beside the valley, {worst:.3} into the surface, down to {lowest:.3}");
    (n, beside, worst, lowest)
}

/// 2026-12-27: the 3D rest finishing on a spline surface of a STEP part. The
/// large ball follows the waves and stands over a valley narrower than it;
/// the smaller one goes only there, down to its bottom, nowhere into the
/// part. The program is written.
#[test]
fn a_step_surface_gets_a_rest_finishing_in_its_valley() {
    let dir = tempfile::tempdir().unwrap();
    let mut s = planned_wavy_block(dir.path());
    let order = s.cam_engine.operation_order.clone();
    let fin: Vec<_> = order.iter().filter_map(|id| s.cam_engine.operation(*id)).filter(|o| o.kind == OperationKind::ThreeDFinishing).collect();
    let d: Vec<_> = fin.iter().map(|o| (s.cam.tools[&o.tool_id.unwrap()].diameter, o.rest_finish, o.pencil)).collect();
    // (Kehlen nachfahren: 30 mm along the valley's bottom.)
    assert_eq!(d, [(8.0, false, false), (2.0, true, false), (2.0, false, true)], "{}", s.status);
    for o in &s.cam_engine.operations {
        assert!(o.toolpath_id.is_some(), "{}: {:?}", o.name, o.strategy_notes);
    }
    let (n, beside, worst, lowest) = rest_in_the_valley(&s, |d| 1.0 - (1.0 - d * d).max(0.0).sqrt(), 1.0);
    assert!(n > 100 && beside == 0, "{n} cuts, {beside} beside the valley");
    assert!(worst < 0.05, "{worst} into the surface");
    // (The bottom is narrower than R 1: the ball rests on the valley's sides.)
    assert!(lowest < wavy_height(0.0) + 0.25, "only down to {lowest}, bottom {}", wavy_height(0.0));
    commands::run("export.program", &mut s, &mut CommandCtx::new(&mut SaveTo(dir.path().join("wavy.nc")), false));
    assert!(dir.path().join("wavy.nc").is_file(), "{}", s.status);
    // The large ball once more finds nothing: said, no path.
    let first = s.cam_engine.operations.iter().find(|o| o.kind == OperationKind::ThreeDFinishing && !o.rest_finish).unwrap().tool_id;
    let id = s.cam_engine.operations.iter().find(|o| o.rest_finish).unwrap().id;
    s.cam_engine.operation_mut(id).unwrap().tool_id = first;
    commands::run("plan.toolpaths", &mut s, &mut CommandCtx::new(&mut SaveTo(dir.path().join("wavy.nc")), false));
    let op = s.cam_engine.operation(id).unwrap();
    assert!(op.toolpath_id.is_none() && op.strategy_notes.iter().any(|n| n.contains("Nichts mehr zu schlichten")), "{:?}", op.strategy_notes);
}

/// A path along the surface that cuts into the part (on a real part: short
/// passes over small roundings) is not the end of the finishing: rows over
/// the triangles take its place, checked like every path, and say why.
#[test]
fn a_finishing_that_cuts_into_the_part_goes_over_the_triangles() {
    let dir = tempfile::tempdir().unwrap();
    for sink in [0.0, 0.6] {
        let mut s = wavy_block(dir.path());
        s.cam.sink_surface_finish_mm = sink;
        for cmd in ["feature.recognize", "stock.from_model", "plan.auto", "plan.toolpaths"] {
            commands::run(cmd, &mut s, &mut CommandCtx::new(&mut SaveTo(dir.path().join("wavy.nc")), false));
        }
        let op = s.cam_engine.operations.iter().find(|o| o.kind == OperationKind::ThreeDFinishing && !o.rest_finish && !o.pencil).expect("a 3D finishing");
        assert!(op.toolpath_id.is_some(), "{sink}: {:?}", op.strategy_notes);
        let said = op.strategy_notes.iter().any(|n| *n == t!("session.finish_over_triangles_part"));
        assert_eq!(said, sink > 0.0, "{sink}: {:?}", op.strategy_notes);
    }
}

/// 2026-12-27: an engraving point chosen by hand for that rest finishing gets
/// its path too, by its cone.
#[test]
fn an_engraving_point_takes_the_rest_on_a_step_surface() {
    use crate::cam::tool::{CuttingToolSpec, ToolKind};
    let dir = tempfile::tempdir().unwrap();
    let mut s = planned_wavy_block(dir.path());
    let tid = crate::scene::object_id::ToolId(9001);
    let tool = CuttingToolSpec {
        kind: ToolKind::ChamferMill,
        tip_angle_deg: Some(30.0),
        tip_diameter: 0.2,
        default_feed: 600.0,
        default_rpm: 18000.0,
        ..CuttingToolSpec::end_mill(tid, "Stichel", 4.0)
    };
    s.cam.tools.insert(tid, tool.clone());
    let id = s.cam_engine.operations.iter().find(|o| o.rest_finish).expect("a rest finishing").id;
    let (machine, material) = (s.cam.tool_library.machine.clone(), s.cam.library_material);
    crate::cam::cutting_data::change_tool(s.cam_engine.operation_mut(id).unwrap(), &tool, &machine, material);
    commands::run("plan.toolpaths", &mut s, &mut CommandCtx::new(&mut SaveTo(dir.path().join("wavy.nc")), false));
    let cone = crate::cam::heightfield::RemovalProfile::from_tool(&tool).cone_shape().unwrap();
    let (n, _, worst, lowest) = rest_in_the_valley(&s, |d| cone.height_at(d), 2.0);
    assert!(n > 100 && worst < 0.05, "{n} cuts, {worst} into the surface");
    assert!(lowest < wavy_height(0.0) + 0.15, "only down to {lowest}");
}

/// 2026-12-27: the 3D finishing tile adds the rest finishing on a STEP
/// surface as the auto plan does; without the valley's need none.
#[test]
fn the_3d_finishing_tile_adds_the_rest_on_a_step_surface() {
    let dir = tempfile::tempdir().unwrap();
    let mut s = wavy_block(dir.path());
    let run = |s: &mut AppState, cmd: &str| commands::run(cmd, s, &mut CommandCtx::new(&mut SaveTo(dir.path().join("wavy.nc")), false));
    run(&mut s, "feature.recognize");
    run(&mut s, "stock.from_model");
    let f = s.cam_engine.features.iter().find(|f| f.kind == crate::cam::feature::FeatureKind::Freeform).expect("the spline surface").id;
    let made = |s: &AppState| s.cam_engine.operations.iter().map(|o| (s.cam.tools[&o.tool_id.unwrap()].diameter, o.rest_finish)).collect::<Vec<_>>();
    s.cam_engine.select_feature_only(f);
    run(&mut s, "strat.3d");
    assert_eq!(made(&s), [(8.0, false), (2.0, true)], "{}", s.status);
    // Ø2 as the only ball: no smaller one, no rest finishing.
    s.cam.tool_library.tools.retain(|t| t.kind != crate::cam::tool::ToolKind::BallMill || t.diameter < 3.0);
    s.cam_engine.select_feature_only(f);
    run(&mut s, "strat.3d");
    assert_eq!(made(&s), [(2.0, false)], "{}", s.status);
}

/// 2026-12-27: Kehlen nachfahren on a STEP surface: the valley narrower than
/// the cutter is followed once along its bottom, after both finishings, which
/// stay; the path is checked and written. A second click replaces it.
#[test]
fn the_pencil_tile_follows_the_valley() {
    let dir = tempfile::tempdir().unwrap();
    let mut s = planned_wavy_block(dir.path());
    let run = |s: &mut AppState, cmd: &str| commands::run(cmd, s, &mut CommandCtx::new(&mut SaveTo(dir.path().join("wavy.nc")), false));
    let f = s.cam_engine.features.iter().find(|f| f.kind == crate::cam::feature::FeatureKind::Freeform).expect("the spline surface").id;
    for _ in 0..2 {
        s.cam_engine.select_feature_only(f);
        run(&mut s, "strat.pencil");
    }
    run(&mut s, "plan.toolpaths");
    let order = s.cam_engine.operation_order.clone();
    let fin: Vec<_> = order.iter().filter_map(|id| s.cam_engine.operation(*id)).filter(|o| o.kind == OperationKind::ThreeDFinishing).collect();
    let d: Vec<_> = fin.iter().map(|o| (s.cam.tools[&o.tool_id.unwrap()].diameter, o.rest_finish, o.pencil)).collect();
    assert_eq!(d, [(8.0, false, false), (2.0, true, false), (2.0, false, true)], "{}", s.status);
    let op = fin[2];
    let pencil = op.id;
    let tp = op.toolpath_id.and_then(|t| s.cam.toolpaths.get(&t)).unwrap_or_else(|| panic!("{:?}", op.strategy_notes));
    let b = s.cam_engine.feature(f).unwrap().bounds.unwrap();
    let (x0, top) = (0.5 * (b.min.x + b.max.x), (-300..=300).map(|i| wavy_height(0.1 * i as f64)).fold(f64::NEG_INFINITY, f64::max));
    let cuts: Vec<_> = tp.points.windows(2).filter(|w| w[1].role == crate::cam::toolpath::MoveRole::Cut).flat_map(|w| [w[0].position, w[1].position]).collect();
    let (lo, hi) = cuts.iter().fold((f64::MAX, f64::MIN), |(l, h), p| (l.min(p.y), h.max(p.y)));
    assert!(!cuts.is_empty() && hi - lo > 28.0, "{} cuts over {} mm", cuts.len(), hi - lo);
    for p in &cuts {
        assert!((p.x - x0).abs() < 0.15, "{p} beside the bottom at {x0}");
        // Resting on both sides: nowhere into the surface.
        let deep = (-20..=20).map(|i| 0.05 * i as f64).map(|e| b.max.z - top + wavy_height(p.x + e - x0) - (p.z + 1.0 - (1.0 - e * e).max(0.0).sqrt())).fold(f64::MIN, f64::max);
        assert!(deep < 0.05, "{p}: {deep} into the surface");
    }
    run(&mut s, "export.program");
    assert!(dir.path().join("wavy.nc").is_file(), "{}", s.status);
    // The 3D finishing planned anew leaves it, last as before.
    s.cam_engine.select_feature_only(f);
    run(&mut s, "strat.3d");
    let last = *s.cam_engine.operation_order.last().unwrap();
    assert_eq!(last, pencil, "{}", s.status);
    assert_eq!(s.cam_engine.operations.iter().filter(|o| o.pencil).count(), 1);
    assert_eq!(s.cam_engine.operations.iter().filter(|o| o.kind == OperationKind::ThreeDFinishing).count(), 3);
}

/// 2026-12-28: the inner edges with the ball and then once more with an
/// engraving point: the pencil pass duplicated, the copy with another tool.
/// Both get paths; the tile replaces only the pass with the proposed ball,
/// and the point still runs after it.
#[test]
fn a_second_pencil_pass_with_an_engraving_point() {
    let dir = tempfile::tempdir().unwrap();
    let mut s = planned_wavy_block(dir.path());
    let run = |s: &mut AppState, cmd: &str| commands::run(cmd, s, &mut CommandCtx::new(&mut SaveTo(dir.path().join("wavy.nc")), false));
    let f = s.cam_engine.features.iter().find(|f| f.kind == crate::cam::feature::FeatureKind::Freeform).expect("the spline surface").id;
    if !s.cam_engine.operations.iter().any(|o| o.pencil) {
        s.cam_engine.select_feature_only(f);
        run(&mut s, "strat.pencil");
    }
    let ball = s.cam_engine.operations.iter().find(|o| o.pencil).unwrap().id;
    let copy = s.duplicate_operation(ball).expect("a copy");
    assert_eq!(s.op_dialog.as_ref().map(|d| d.op_id), Some(copy));
    let mut point = crate::cam::tool::CuttingToolSpec::end_mill(crate::scene::object_id::ToolId(9002), "G60", 6.0);
    (point.kind, point.tip_angle_deg, point.tip_diameter) = (crate::cam::tool::ToolKind::ChamferMill, Some(60.0), 0.2);
    s.cam.tools.insert(point.id, point.clone());
    let (machine, material) = (s.cam.tool_library.machine.clone(), s.cam.library_material);
    crate::cam::cutting_data::change_tool(&mut s.op_dialog.as_mut().unwrap().draft, &point, &machine, material);
    s.close_op_dialog(true);
    assert_eq!(s.cam_engine.operation(copy).unwrap().tool_id, Some(point.id));
    let at = |s: &AppState, id| s.cam_engine.operation_order.iter().position(|o| *o == id).unwrap();
    assert_eq!(at(&s, copy), at(&s, ball) + 1);
    // Its path only, the others are not computed; and it is the same as that
    // of a whole run.
    let points = |s: &AppState, id| {
        let op = s.cam_engine.operation(id).unwrap();
        let t = op.toolpath_id.unwrap_or_else(|| panic!("{}: {:?}", op.name, op.strategy_notes));
        format!("{:?} {:?}", s.cam.toolpaths[&t].points, op.strategy_notes)
    };
    // (Added after the paths were made: a whole run knows all of them.)
    run(&mut s, "plan.toolpaths");
    let t0 = std::time::Instant::now();
    run(&mut s, "plan.toolpaths");
    let whole = t0.elapsed();
    let all: Vec<_> = s.cam_engine.operation_order.iter().map(|id| points(&s, *id)).collect();
    s.invalidate_path(copy);
    let t0 = std::time::Instant::now();
    commands::request_toolpaths(&mut s, Some(copy));
    eprintln!("whole run {whole:?}, the copy alone {:?}", t0.elapsed());
    assert_eq!(s.cam.computed, [copy]);
    for (id, before) in s.cam_engine.operation_order.iter().zip(&all) {
        assert!(points(&s, *id) == *before, "{id:?}");
    }
    run(&mut s, "plan.toolpaths");
    for id in [ball, copy] {
        let op = s.cam_engine.operation(id).unwrap();
        assert!(op.toolpath_id.is_some(), "{}: {:?}", op.name, op.strategy_notes);
    }
    run(&mut s, "export.program");
    assert!(dir.path().join("wavy.nc").is_file(), "{}", s.status);
    // The tile once more: a new pass with the ball, the point after it.
    s.cam_engine.select_feature_only(f);
    run(&mut s, "strat.pencil");
    let pencils: Vec<_> = s.cam_engine.operation_order.iter().copied().filter(|id| s.cam_engine.operation(*id).unwrap().pencil).collect();
    assert_eq!(pencils.len(), 2, "{}", s.status);
    assert!(pencils[0] != ball && pencils[1] == copy, "{pencils:?}");
    assert!(s.cam_engine.operation(copy).unwrap().toolpath_id.is_none(), "its path is outdated");
    // The first one changed to the point by hand: it stays, the ball before it.
    s.delete_operation(copy);
    let mine = pencils[0];
    s.cam_engine.operation_mut(mine).unwrap().tool_id = Some(point.id);
    s.cam_engine.select_feature_only(f);
    run(&mut s, "strat.pencil");
    let pencils: Vec<_> = s.cam_engine.operation_order.iter().copied().filter(|id| s.cam_engine.operation(*id).unwrap().pencil).collect();
    assert!(pencils.len() == 2 && pencils[1] == mine, "{pencils:?}");
}

/// Every 3D finishing of [`wavy_block`] against the surface's own formula,
/// not its triangles: neither at a point nor between two does the ball go
/// into it, and it comes down to hundredths.
fn balls_come_down_to_the_wavy_surface(s: &AppState) {
    let top = (-300..=300).map(|i| wavy_height(0.1 * i as f64)).fold(f64::NEG_INFINITY, f64::max);
    for op in s.cam_engine.operations.iter().filter(|o| o.kind == OperationKind::ThreeDFinishing) {
        let r = 0.5 * s.cam.tools[&op.tool_id.unwrap()].diameter;
        let b = s.cam_engine.feature(op.feature_id).unwrap().bounds.unwrap();
        let (x0, z0) = (0.5 * (b.min.x + b.max.x), b.max.z - top);
        // (Beside the block, over its front and back edge, the ball may roll
        // down: the formula knows no end there.)
        let above = |p: glam::DVec3| {
            if p.y < b.min.y || p.y > b.max.y {
                return None;
            }
            let on = (-200..=200)
                .map(|i| r * i as f64 / 200.0)
                .filter(|e| (p.x + e - x0).abs() <= 30.0)
                .map(|e| wavy_height(p.x + e - x0) + (r * r - e * e).max(0.0).sqrt() - r)
                .fold(f64::NEG_INFINITY, f64::max);
            Some(p.z - z0 - on)
        };
        let tp = &s.cam.toolpaths[&op.toolpath_id.unwrap()];
        let cut: Vec<_> = tp.points.windows(2).filter(|w| w[1].role == crate::cam::toolpath::MoveRole::Cut).map(|w| (w[0].position, w[1].position)).collect();
        let few = (cut.len() / 4000).max(1);
        let (mut low, mut at) = (f64::INFINITY, Vec::new());
        for (a, b) in cut.iter().step_by(few) {
            let n = (a.distance(*b) / 0.1).ceil().clamp(1.0, 40.0) as usize;
            low = (0..=n).filter_map(|k| above(a.lerp(*b, k as f64 / n as f64))).fold(low, f64::min);
            at.extend(above(*b));
        }
        at.sort_by(f64::total_cmp);
        let part = |q: f64| at[(q * (at.len() - 1) as f64) as usize];
        eprintln!("{} Ø{}: {} cuts, lowest {low:.4}, a quarter {:.4}, half {:.4}", op.name, 2.0 * r, cut.len(), part(0.25), part(0.5));
        assert!(low > -1e-3 && part(0.5) < 0.03, "{}: {low} · {}", op.name, part(0.5));
    }
}

/// The rows of a STEP surface at an angle, then across: over its triangles.
#[test]
fn rows_at_an_angle_on_a_step_surface() {
    let dir = tempfile::tempdir().unwrap();
    let mut s = planned_wavy_block(dir.path());
    let id = s.cam_engine.operations.iter().find(|o| o.kind == OperationKind::ThreeDFinishing && !o.rest_finish && !o.pencil).unwrap().id;
    s.cam_engine.operation_mut(id).unwrap().rows = crate::cam::operations::RowDirection { angle_deg: 45.0, cross: true, even: false };
    for cmd in ["plan.toolpaths", "export.program"] {
        commands::run(cmd, &mut s, &mut CommandCtx::new(&mut SaveTo(dir.path().join("wavy.nc")), false));
    }
    let op = s.cam_engine.operation(id).unwrap();
    assert!(op.toolpath_id.is_some() && op.strategy_notes.iter().any(|n| n.contains("45° zu X, danach noch einmal quer")), "{:?}", op.strategy_notes);
    balls_come_down_to_the_wavy_surface(&s);
    assert!(dir.path().join("wavy.nc").is_file(), "{}", s.status);
}

/// 2026-12-27: rows of an end mill at an angle over the wavy surface were
/// refused where they go down a flank; now each is cut going up.
#[test]
fn an_end_mill_goes_over_a_step_surface_at_an_angle() {
    let dir = tempfile::tempdir().unwrap();
    let mut s = planned_wavy_block(dir.path());
    let id = s.cam_engine.operations.iter().find(|o| o.kind == OperationKind::ThreeDFinishing && !o.rest_finish && !o.pencil).unwrap().id;
    let tool = crate::cam::tool::CuttingToolSpec::end_mill(crate::scene::object_id::ToolId(9001), "E8", 8.0);
    s.cam.tools.insert(tool.id, tool.clone());
    let (machine, material) = (s.cam.tool_library.machine.clone(), s.cam.library_material);
    let op = s.cam_engine.operation_mut(id).unwrap();
    crate::cam::cutting_data::change_tool(op, &tool, &machine, material);
    op.stepover = 2.0;
    op.rows.angle_deg = 45.0;
    commands::run("plan.toolpaths", &mut s, &mut CommandCtx::new(&mut SaveTo(dir.path().join("wavy.nc")), false));
    let op = s.cam_engine.operation(id).unwrap();
    let t = op.toolpath_id.unwrap_or_else(|| panic!("{:?}", op.strategy_notes));
    // Nowhere below the surface under its flat end.
    let b = s.cam_engine.feature(op.feature_id).unwrap().bounds.unwrap();
    let top = (-300..=300).map(|i| wavy_height(0.1 * i as f64)).fold(f64::NEG_INFINITY, f64::max);
    let (x0, z0) = (0.5 * (b.min.x + b.max.x), b.max.z - top);
    let mut worst = f64::NEG_INFINITY;
    for w in s.cam.toolpaths[&t].points.windows(2) {
        for k in 0..=4 {
            let q = w[0].position.lerp(w[1].position, 0.25 * k as f64);
            for i in -40..=40 {
                let x = q.x + 0.1 * i as f64 - x0;
                if x.abs() <= 30.0 && q.y >= b.min.y && q.y <= b.max.y {
                    worst = worst.max(z0 + wavy_height(x) - q.z);
                }
            }
        }
    }
    assert!(worst < 0.01, "{worst} into the surface");
}

/// Without any finishing before, the pencil pass goes down in layers; on a
/// surface without an inner edge it says so.
#[test]
fn a_pencil_pass_alone_and_one_without_an_edge() {
    let dir = tempfile::tempdir().unwrap();
    let mut s = wavy_block(dir.path());
    let run = |s: &mut AppState, cmd: &str| commands::run(cmd, s, &mut CommandCtx::new(&mut SaveTo(dir.path().join("wavy.nc")), false));
    run(&mut s, "feature.recognize");
    run(&mut s, "stock.from_model");
    let f = s.cam_engine.features.iter().find(|f| f.kind == crate::cam::feature::FeatureKind::Freeform).expect("the spline surface").id;
    s.cam_engine.select_feature_only(f);
    run(&mut s, "strat.pencil");
    run(&mut s, "plan.toolpaths");
    let op = &s.cam_engine.operations[0];
    assert!(op.pencil && op.toolpath_id.is_some(), "{:?}", op.strategy_notes);
    // The Ø0.5 ball fits into the valley's bottom: no two sides.
    let id = op.id;
    let tid = op.tool_id.unwrap();
    let t = s.cam.tool_library.tools.iter_mut().find(|t| t.number == 903).unwrap();
    (t.diameter, t.corner_radius) = (0.5, 0.25);
    let tool = s.cam.tools.get_mut(&tid).unwrap();
    (tool.diameter, tool.corner_radius) = (0.5, 0.25);
    run(&mut s, "plan.toolpaths");
    let op = s.cam_engine.operation(id).unwrap();
    assert!(op.toolpath_id.is_none() && op.strategy_notes.iter().any(|n| n.contains("Keine Innenkanten")), "{:?}", op.strategy_notes);
}

/// 2026-12-22: Zentrieren before drilling (Setup → Machine): the gallery
/// part's drilled holes are centre drilled first, all in a row with the
/// library's centre drill, before the first drilling; holes milled for want
/// of a drill get none. The paths are checked and written (G81).
#[test]
fn center_drilling_before_the_drilled_holes() {
    use crate::cam::tool::ToolKind;
    let mut s = gallery_state();
    s.cam.tool_library.machine.center_drill_first = true;
    s.cam.tool_library.machine.drill_cycles = true;
    s.cam.tool_library.machine.tool_change = crate::cam::tool_library::ToolChangeMode::M6ToolTable;
    let doc = s.document.as_mut().unwrap();
    s.cam_engine.run_recognition(doc).unwrap();
    let bounds = doc.bounding_box;
    s.cam.run_gui_plan_pipeline(&mut s.cam_engine, &mut s.scene, bounds, true).unwrap();
    let _ = s.cam.generate_planned_toolpaths(&mut s.cam_engine, &mut s.scene);
    let ops = s.cam_engine.operations.clone();
    let tools = s.cam.tools.clone();
    let tool = |o: &crate::cam::operations::CamOperation| o.tool_id.and_then(|t| tools.get(&t).cloned());
    let drilled: Vec<_> = ops.iter().filter(|o| o.kind == OperationKind::Drilling && !o.helix_bore && tool(o).is_some_and(|t| t.kind == ToolKind::Drill)).collect();
    let centers: Vec<_> = ops.iter().filter(|o| o.kind == OperationKind::CenterDrilling).collect();
    assert!(!drilled.is_empty(), "{:?}", ops.iter().map(|o| &o.name).collect::<Vec<_>>());
    let mut want: Vec<_> = drilled.iter().map(|o| o.feature_id).collect();
    let mut got: Vec<_> = centers.iter().map(|o| o.feature_id).collect();
    want.sort_by_key(|f| f.0);
    want.dedup();
    got.sort_by_key(|f| f.0);
    assert_eq!(got, want, "one centre drilling per drilled hole");
    for c in &centers {
        assert_eq!(tool(c).map(|t| t.kind), Some(ToolKind::CenterDrill), "{}", c.name);
        assert!(c.toolpath_id.is_some(), "{}: {:?}", c.name, c.strategy_notes);
        assert_ne!(c.feasibility, crate::cam::feasibility::FeasibilityStatus::Infeasible, "{}: {:?}", c.name, c.strategy_notes);
        // Only the spot: the pilot and the cone up to the bore's Ø (Ø3 on Ø8),
        // the tip not below the hole.
        let tp = &s.cam.toolpaths[&c.toolpath_id.unwrap()];
        let f = s.cam_engine.features.iter().find(|f| f.id == c.feature_id).unwrap();
        let t = tool(c).unwrap();
        assert_eq!((t.nominal_diameter(), t.diameter), (3.0, 8.0));
        let bore = crate::cam::center_drilling::bore_of(f.dimensions.primary, &f.hole_steps).min(8.0);
        let want = (3.9 / 3.15 * 3.0 + 0.5 * (bore - 3.0) * 3f64.sqrt()).min(f.hole_steps.iter().map(|h| h.depth.abs()).fold(f.dimensions.depth, f64::max));
        let k = tp.points.iter().position(|p| p.motion == MotionType::Feed).unwrap();
        let spot = tp.points[k - 1].position.z - tp.points[k].position.z;
        assert!((spot - want - 0.5).abs() < 1e-3, "{}: {spot} mm, {want}", c.name);
    }
    let order = &s.cam_engine.operation_order;
    let kind = |id| ops.iter().find(|o| o.id == id).map(|o| o.kind);
    let at: Vec<usize> = order.iter().enumerate().filter(|(_, id)| kind(**id) == Some(OperationKind::CenterDrilling)).map(|(i, _)| i).collect();
    assert_eq!(at.last().unwrap() - at[0] + 1, at.len(), "all centre drillings in a row: {order:?}");
    let first_drill = order.iter().position(|id| drilled.iter().any(|d| d.id == *id)).unwrap();
    assert!(*at.last().unwrap() < first_drill, "before the first drilling");
    // Written: the centre drill's change, then shallow G81 cycles.
    let dir = tempfile::tempdir().unwrap();
    let out = dir.path().join("p.nc");
    let mut d = SaveTo(out.clone());
    commands::run("export.program", &mut s, &mut CommandCtx::new(&mut d, false));
    let prog = std::fs::read_to_string(&out).unwrap_or_else(|_| panic!("{}", s.status));
    // The centre drillings' sections in a row, one G81 each (no pecks).
    let from = prog.find("section").map(|_| prog.find(": Zentrieren - ").unwrap_or_else(|| panic!("{prog}"))).unwrap();
    let last = prog.rfind(": Zentrieren - ").unwrap();
    let to = prog[last..].find("(CAMbene section").map(|i| last + i).unwrap_or(prog.len());
    let block = &prog[from..to];
    assert_eq!(block.matches("(CAMbene section").count() + 1, centers.len(), "{block}");
    assert_eq!(block.lines().filter(|l| l.starts_with("G98 G81 ")).count(), centers.len(), "{block}");
    assert!(!block.contains("G83 ") && !block.contains("G2 ") && !block.contains("G3 "), "{block}");
    // One tool change for all of them: the centre drill stays.
    assert_eq!(block.matches(" M6\n").count(), 1, "{block}");
    assert_eq!(block.matches(t!("nc.tool_stays")).count(), centers.len() - 1, "{block}");
}

/// G41/G42 for the wear: contours and helical bores of the gallery leave
/// the single export and the program with the same moves, arcs included,
/// and the compensation round the finishing ones; other controls, inches
/// and a too large value are refused; the value alone keeps the path.
#[test]
fn cutter_compensation_in_the_program() {
    let mut s = gallery_state();
    let doc = s.document.as_mut().unwrap();
    s.cam_engine.run_recognition(doc).unwrap();
    let bounds = doc.bounding_box;
    s.cam.run_gui_plan_pipeline(&mut s.cam_engine, &mut s.scene, bounds, true).unwrap();
    s.cam.tool_library.machine.tool_change = crate::cam::tool_library::ToolChangeMode::M6ToolTable;
    for o in s.cam_engine.operations.iter_mut().filter(|o| o.can_compensate()) {
        o.set_cutter_comp(true);
    }
    let _ = s.cam.generate_planned_toolpaths(&mut s.cam_engine, &mut s.scene);
    let ids: Vec<_> = s
        .cam_engine
        .operations
        .iter()
        .filter(|o| o.toolpath_id.is_some() && o.approach.z > 0.999 && o.cutter_comp.is_some())
        .map(|o| o.id)
        .collect();
    let dir = tempfile::tempdir().unwrap();
    let export = |s: &mut AppState, cmd: &str| -> Result<String, String> {
        let out = dir.path().join("comp.nc");
        let _ = std::fs::remove_file(&out);
        let mut d = SaveTo(out.clone());
        commands::run(cmd, s, &mut CommandCtx::new(&mut d, false));
        std::fs::read_to_string(&out).map_err(|_| s.status.clone())
    };
    let is_comp = |l: &str| l.starts_with("G41.1") || l.starts_with("G42.1") || l == "G40";
    let mut good = Vec::new();
    for id in ids {
        for o in s.cam_engine.operations.iter_mut() {
            o.enabled = o.id == id;
        }
        let op = s.cam_engine.operation(id).unwrap().clone();
        s.cam.active_toolpath = op.toolpath_id;
        s.cam.active_tool = op.tool_id;
        for arcs in [false, true] {
            s.cam.tool_library.machine.arcs = arcs;
            s.cam_engine.operation_mut(id).unwrap().cutter_comp = Some(-0.02);
            let with = export(&mut s, "export.program");
            let single = export(&mut s, "export.wcs");
            s.cam_engine.operation_mut(id).unwrap().cutter_comp = None;
            let bare = export(&mut s, "export.program");
            match &with {
                Ok(t) => {
                    let on = t.lines().filter(|l| l.starts_with("G41.1") || l.starts_with("G42.1")).count();
                    eprintln!("{} (arcs {arcs}): {on} runs", op.name);
                    assert!(on > 0 && on == t.lines().filter(|l| *l == "G40").count(), "{t}");
                    assert!(t.contains("#<korrektur>=-0.0200\n"));
                    let single = single.unwrap_or_else(|e| panic!("{e}"));
                    assert_eq!(on, single.lines().filter(|l| *l == "G40").count());
                    // On with a straight rapid across, off before one or the end.
                    let l: Vec<_> = t.lines().collect();
                    for (i, x) in l.iter().enumerate().filter(|(_, x)| is_comp(x)) {
                        if *x != "G40" {
                            assert!(l[i + 1].starts_with("G0 X"), "{:?}", &l[i - 2..i + 3]);
                        } else {
                            assert!(!l[i + 1].starts_with("G1 ") && !l[i + 1].starts_with("G2 ") && !l[i + 1].starts_with("G3 "), "{:?}", &l[i - 2..i + 3]);
                        }
                    }
                    let moves = |t: &str| t.lines().filter(|l| ["G0 ", "G1 ", "G2 ", "G3 "].iter().any(|g| l.starts_with(g))).map(str::to_string).collect::<Vec<_>>();
                    assert_eq!(moves(t), moves(&bare.unwrap()));
                    good.push((id, op.kind));
                }
                Err(e) => eprintln!("{} (arcs {arcs}): {e} | without: {:?}", op.name, bare.map(|t| t.len())),
            }
        }
    }
    for kind in [OperationKind::ContourMilling, OperationKind::Drilling] {
        assert!(good.iter().filter(|g| g.1 == kind).count() >= 2, "{kind:?}: {good:?}");
    }
    // Two operations in one program: every guard with its own number.
    let two = [good.iter().find(|g| g.1 == OperationKind::ContourMilling).unwrap().0, good.iter().find(|g| g.1 == OperationKind::Drilling).unwrap().0];
    for o in s.cam_engine.operations.iter_mut() {
        o.enabled = two.contains(&o.id);
        o.cutter_comp = o.enabled.then_some(0.01);
    }
    let t = export(&mut s, "export.program").unwrap_or_else(|e| panic!("{e}"));
    assert!(t.contains("\no900 if [") && t.contains("\no900 endif\n") && t.contains("\no901 if [") && t.contains("\no901 endif\n"), "{t}");
    assert_eq!(t.matches("#<korrektur>=0.0100\n").count(), 2);
    let t0 = t;
    // Fanuc and Haas: G41 / G42 with a D of the table round the same moves,
    // on with the rapid across, off above the part; no value in the program.
    let m = s.cam.tool_library.machine.clone();
    let lcnc = |t: &str| (t.matches("\nG41.1 ").count(), t.matches("\nG42.1 ").count());
    for post in ["fanuc", "haas"] {
        s.cam.tool_library.machine.post = post.into();
        let e = export(&mut s, "export.program").unwrap_err();
        assert!(e.contains("Korrekturtabelle"), "{e}");
        for id in two {
            s.cam_engine.operation_mut(id).unwrap().cutter_comp = Some(0.0);
        }
        for arcs in [false, true] {
            s.cam.tool_library.machine.arcs = arcs;
            for (set, off) in [(None, 50), (Some(7), 7)] {
                let mut opt = crate::cam::nc_post::Options::new();
                if let Some(n) = set {
                    opt.insert("compensationOffset".into(), n.into());
                }
                if post == "fanuc" {
                    opt.insert("contourControl".into(), "G05.1".into());
                }
                s.cam.tool_library.machine.post_options.insert(post.into(), opt);
                let t = export(&mut s, "export.program").unwrap_or_else(|e| panic!("{post}: {e}"));
                let code: Vec<String> = t.lines().map(|l| l.split_whitespace().skip_while(|w| w.starts_with('N')).collect::<Vec<_>>().join(" ")).collect();
                let on = |g: &str| code.iter().filter(|l| l.starts_with(g)).count();
                assert_eq!((on("G41 "), on("G42 ")), lcnc(&t0), "{post}: {t}");
                assert!(on("G41 ") + on("G42 ") > 1 && !t.contains('#') && !t.contains("O900 IF"), "{t}");
                assert!(t.contains("NIE DEN FRAESERRADIUS"), "{t}");
                let mut tool = 0;
                let mut comp = false;
                for (i, l) in code.iter().enumerate() {
                    if let Some(n) = l.strip_prefix('T').and_then(|r| r.strip_suffix(" M6")) {
                        tool = n.parse().unwrap();
                    }
                    if l.starts_with("G41 ") || l.starts_with("G42 ") {
                        // Below the safe height a rapid is a straight G1.
                        let way = l[4..].strip_prefix(&format!("D{} ", tool + off)).unwrap_or_else(|| panic!("T{tool}: {l}"));
                        assert!(way.starts_with("G0 X") || (way.starts_with("G1 X") && way.contains(" F5000.")), "{l}");
                        comp = true;
                    } else if l == "G40" {
                        assert!(comp && code[i - 1].starts_with("G0 "), "{:?}", &code[i - 3..i + 2]);
                        comp = false;
                    }
                    assert!(!(comp && l.starts_with("G05.1")), "{l}");
                }
                assert!(!comp);
                if !arcs && set.is_none() {
                    let i = code.iter().position(|l| l.starts_with("G41 ") || l.starts_with("G42 ")).unwrap();
                    let o = code.iter().position(|l| l == "G40").unwrap();
                    eprintln!("{}\n…\n{}", code[i - 6..i + 6].join("\n"), code[o - 4..o + 3].join("\n"));
                }
                eprintln!("{post} arcs {arcs}: {} left, {} right", on("G41 "), on("G42 "));
            }
        }
        for id in two {
            s.cam_engine.operation_mut(id).unwrap().cutter_comp = Some(0.01);
        }
    }
    s.cam.tool_library.machine = m.clone();
    // Refused by name.
    s.cam.tool_library.machine.nc_unit = crate::cam::nc_post::NcUnit::Inch;
    let e = export(&mut s, "export.program").unwrap_err();
    assert!(e.contains("Millimetern"), "{e}");
    s.cam.tool_library.machine = m.clone();
    s.cam.tool_library.machine.post = "mach4".into();
    let e = export(&mut s, "export.program").unwrap_err();
    assert!(e.contains("G41/G42") && e.contains("LinuxCNC"), "{e}");
    s.cam.tool_library.machine = m;
    s.cam_engine.operation_mut(two[0]).unwrap().cutter_comp = Some(0.5);
    let e = export(&mut s, "export.program").unwrap_err();
    assert!(e.contains("höchstens 0.2 mm"), "{e}");
}

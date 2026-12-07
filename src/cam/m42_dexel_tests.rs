//! M42 — Z-dexels in RestVolume3D: exact floors, authority unchanged.

use crate::cad::kernel::OcctKernel;
use crate::cad::step_importer::StepImporter;
use crate::cam::engine::CamEngine;
use crate::cam::rest_volume3d::RestVolume3D;
use crate::cam::session::CamSession;
use crate::cam::stock::StockBox;
use crate::geometry::bounding_box::Aabb;
use glam::{DVec3, dvec3};
use std::path::Path;

fn block() -> RestVolume3D {
    let stock = StockBox::from_aabb(
        Aabb {
            min: DVec3::ZERO,
            max: dvec3(40.0, 40.0, 20.0),
        },
        0.0,
    );
    RestVolume3D::from_stock(&stock, 2.0)
}

/// Top of the material in column (ix, iy).
fn top(rv: &RestVolume3D, ix: usize, iy: usize) -> Option<f64> {
    rv.dexel_column(ix, iy).last().map(|iv| iv[1])
}

#[test]
fn m42_virgin_dexel_is_the_stock() {
    let rv = block();
    assert_eq!(rv.dexel_column(3, 4), &[[0.0, 20.0]]);
    assert_eq!(rv.dexel_invariant_violations(), 0);
}

#[test]
fn m42_layers_of_0_6_mm_give_exact_floors() {
    let mut rv = block();
    let before = rv.occupancy_snapshot();
    let layer = |rv: &mut RestVolume3D, z: f64| {
        let mut x = 10.0;
        while x <= 30.0 {
            rv.carve_flat_cylinder(dvec3(x, 20.0, z), DVec3::Z, 5.0, 20.0);
            x += 0.5;
        }
    };
    // Column (10, 10) has its ray at (21, 21), 1 mm beside the path line.
    // Layer 1 (0.6 mm) stays above the top cell centre (19.0): authority unchanged,
    // the dexel already shows the new floor.
    layer(&mut rv, 19.4);
    assert_eq!(rv.occupancy_snapshot(), before, "occupied[] unchanged by 0.6 mm");
    assert!((top(&rv, 10, 10).unwrap() - 19.4).abs() < 1e-9);
    // Layer 2 crosses the centre: cell cleared, dexel exactly at 18.8 (off-grid).
    layer(&mut rv, 18.8);
    assert!(!rv.is_occupied(10, 10, 9));
    assert!(rv.is_occupied(10, 10, 8));
    assert!((top(&rv, 10, 10).unwrap() - 18.8).abs() < 1e-9);
    // Untouched column keeps the stock top.
    assert_eq!(top(&rv, 1, 1), Some(20.0));
    assert_eq!(rv.dexel_invariant_violations(), 0);
}

#[test]
fn m42_ball_nose_and_tilted_axis_keep_invariant() {
    let mut rv = block();
    let axis = dvec3(0.3, 0.0, 1.0).normalize();
    let mut x = 5.0;
    while x <= 35.0 {
        rv.carve_ball_nose(dvec3(x, 20.0, 17.3), DVec3::Z, 3.0, 15.0);
        rv.carve_flat_cylinder(dvec3(x, 8.0, 16.1), axis, 4.0, 20.0);
        x += 0.4;
    }
    // Ball-nose groove (tip 17.3, R 3) seen by the ray at (21, 21), 1 mm beside
    // the path line: floor = 17.3 + 3 - sqrt(9 - 1).
    let floor = top(&rv, 10, 10).unwrap();
    let want = 17.3 + 3.0 - 8.0_f64.sqrt();
    assert!((floor - want).abs() < 1e-9, "groove floor {floor} want {want}");
    assert_eq!(rv.dexel_invariant_violations(), 0);
    assert!(rv.dexel_max_repair_mm < 1e-6, "repair {}", rv.dexel_max_repair_mm);
}

/// The whole gallery plan: the authority and the dexels agree everywhere.
#[test]
fn m42_gallery_plan_dexels_consistent_with_authority() {
    let p = Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/testdata/feature_gallery.step"));
    let (mut doc, mut scene) = StepImporter::new(OcctKernel::new()).import(p, 0.2).unwrap();
    let mut engine = CamEngine::new();
    engine.run_recognition(&mut doc).unwrap();
    let mut cam = CamSession::new();
    let t0 = std::time::Instant::now();
    cam.run_gui_plan_pipeline(&mut engine, &mut scene, doc.bounding_box, true)
        .unwrap();
    eprintln!("M42 plan {:.0} ms", t0.elapsed().as_secs_f64() * 1000.0);
    // Material state at the end of the last path (all paths before it applied).
    let order: Vec<_> = if engine.operation_order.is_empty() {
        engine.operations.iter().map(|o| o.id).collect()
    } else {
        engine.operation_order.clone()
    };
    let last = order
        .iter()
        .rev()
        .find(|id| engine.operation(**id).is_some_and(|o| o.toolpath_id.is_some()))
        .copied()
        .expect("a path");
    assert!(cam.activate_operation_toolpath(&engine, last));
    cam.playback.progress = 1.0;
    let t1 = std::time::Instant::now();
    cam.rebuild_heightfield(true);
    eprintln!("M42 rebuild to end {:.0} ms", t1.elapsed().as_secs_f64() * 1000.0);
    let rv = cam.rest3d.as_ref().expect("rest volume");
    assert_eq!(rv.dexel_invariant_violations(), 0);
    // M44: the display rays are cut by the exact segment sweep, the authority
    // by sampled stamps; a centre the stamps miss (scallop between stamps) is
    // kept by the fail-safe repair — bounded by one cell height.
    eprintln!("M44 dexel repair {:.3} mm", rv.dexel_max_repair_mm);
    assert!(
        rv.dexel_max_repair_mm <= rv.cell_size().z + 1e-6,
        "repair {}",
        rv.dexel_max_repair_mm
    );
    // Some column is cut to a height that is not a cell boundary (finer than the grid).
    let cz = rv.cell_size().z;
    let mut off_grid = 0;
    for iy in 0..rv.ny {
        for ix in 0..rv.nx {
            for iv in rv.dexel_column(ix, iy) {
                let k = (iv[1] - rv.bounds.min.z) / cz;
                if (k - k.round()).abs() > 0.05 {
                    off_grid += 1;
                }
            }
        }
    }
    eprintln!("M42 columns with off-grid tops: {off_grid}");
    assert!(off_grid > 0);
}

/// Volume held by the dexels (all display rays).
fn dexel_volume(rv: &RestVolume3D) -> f64 {
    rv.dexel_volume_mm3()
}

/// M42b: the display mesh is a closed surface of exactly the dexel material,
/// tops on the exact cut height; never less material than the voxel authority.
#[test]
fn m42_display_mesh_is_the_dexel_solid() {
    use crate::cam::adaptive_rest_mesh::mesh_signed_volume_mm3;
    use crate::scene::object_id::MeshId;
    let mut rv = block();
    for z in [19.4, 18.8, 18.2] {
        let mut x = 10.0;
        while x <= 30.0 {
            rv.carve_flat_cylinder(dvec3(x, 20.0, z), DVec3::Z, 5.0, 20.0);
            x += 0.5;
        }
    }
    rv.carve_ball_nose(dvec3(8.0, 8.0, 15.0), DVec3::Z, 3.0, 15.0);
    let mesh = rv.to_render_mesh(MeshId(1));
    let vm = mesh_signed_volume_mm3(&mesh);
    let vd = dexel_volume(&rv);
    assert!((vm - vd).abs() < 1e-6 * vd, "mesh {vm} vs dexel {vd}");
    // Never less material than the authority: every occupied cell centre is in
    // the dexel (a partly cut cell may hold less volume than a whole cell).
    assert_eq!(rv.dexel_invariant_violations(), 0);
    // Every face points outwards: a ray from far above hits a +Z face first.
    let mut out_faces = 0;
    for (tri, _) in mesh.indices.chunks_exact(3).zip(0..) {
        let (a, b, c) = (
            mesh.vertices[tri[0] as usize],
            mesh.vertices[tri[1] as usize],
            mesh.vertices[tri[2] as usize],
        );
        let geo = (b - a).cross(c - a);
        let n = mesh.normals[tri[0] as usize];
        assert!(geo.dot(n) > 0.0, "winding disagrees with normal {n:?}");
        out_faces += 1;
    }
    assert!(out_faces > 0);
    // A top face lies exactly on the last layer height 18.2 (not a cell boundary).
    assert!(
        mesh.vertices
            .iter()
            .zip(&mesh.normals)
            .any(|(p, n)| n.z > 0.5 && (p.z - 18.2).abs() < 1e-9)
    );
    assert!(vm > 0.0);
}

/// M44b: a ball-nose groove is shaded smoothly (top normals tilt across the
/// groove), flat floors are merged, and the mesh stays the exact dexel solid.
#[test]
fn m44_mesh_smooth_groove_and_merged_floors() {
    use crate::cam::adaptive_rest_mesh::mesh_signed_volume_mm3;
    use crate::scene::object_id::MeshId;
    let mut rv = block();
    // Flat pocket floor at 15.0 and a ball-nose groove along X.
    let mut x = 6.0;
    while x <= 34.0 {
        rv.carve_flat_cylinder(dvec3(x, 10.0, 15.0), DVec3::Z, 4.0, 20.0);
        x += 0.5;
    }
    let path = crate::cam::toolpath::Toolpath::new(
        crate::scene::object_id::ToolpathId(7),
        "groove",
        vec![
            crate::cam::toolpath::ToolpathPoint::xyz(
                dvec3(5.0, 28.0, 16.0),
                crate::cam::toolpath::MotionType::Feed,
            ),
            crate::cam::toolpath::ToolpathPoint::xyz(
                dvec3(35.0, 28.0, 16.0),
                crate::cam::toolpath::MotionType::Feed,
            ),
        ],
    );
    rv.apply_toolpath_append(
        &path,
        1.0,
        4.0,
        DVec3::Z,
        crate::cam::heightfield::RemovalProfile::BallNose,
        12.0,
    );
    let mesh = rv.to_render_mesh(MeshId(1));
    let vm = mesh_signed_volume_mm3(&mesh);
    let vd = dexel_volume(&rv);
    assert!((vm - vd).abs() < 1e-6 * vd, "mesh {vm} vs dexel {vd}");
    assert_eq!(rv.dexel_invariant_violations(), 0);
    for tri in mesh.indices.chunks_exact(3) {
        let (a, b, c) = (
            mesh.vertices[tri[0] as usize],
            mesh.vertices[tri[1] as usize],
            mesh.vertices[tri[2] as usize],
        );
        let geo = (b - a).cross(c - a);
        for &i in tri {
            assert!(geo.dot(mesh.normals[i as usize]) > 0.0, "normal points inwards");
        }
    }
    // Groove flank (y ≈ 25.5, inside the groove): smooth normal tilted in Y.
    let tilted = mesh.vertices.iter().zip(&mesh.normals).any(|(p, n)| {
        (p.y - 25.5).abs() < 0.7 && p.z < 19.9 && p.z > 16.0 && n.z > 0.3 && n.y.abs() > 0.3
    });
    assert!(tilted, "groove flanks shade with tilted normals");
    // The flat stock top / floor are merged: far fewer quads than rays.
    let (fnx, fny) = rv.dexel_dims();
    let quads = mesh.indices.len() / 6;
    eprintln!("M44b quads {quads} rays {}", fnx * fny);
    assert!(quads < fnx * fny, "quads {quads} rays {}", fnx * fny);
}

/// Fine display: 9 rays per cell (capped by the ray limit), and the walls of a
/// round hole shade like the round surface (normals point to the hole axis,
/// not only ±X / ±Y), with the same mesh volume as the dexel solid.
#[test]
fn fine_display_and_smooth_round_walls() {
    use crate::cam::adaptive_rest_mesh::mesh_signed_volume_mm3;
    use crate::scene::object_id::MeshId;
    assert_eq!(RestVolume3D::plan_dexel_k_for(50, 50, 9), 9);
    let big = RestVolume3D::plan_dexel_k_for(500, 500, 9);
    assert!(big % 2 == 1 && 500 * 500 * big * big <= crate::cam::rest_volume3d::DEXEL_MAX_RAYS);
    let mut rv = block();
    let c = rv.bounds.center();
    let tip = dvec3(c.x, c.y, rv.bounds.min.z - 1.0);
    rv.carve_flat_cylinder(tip, DVec3::Z, 7.0, 100.0);
    let m = crate::cam::rest_dexel_mesh::build(&rv, MeshId(1));
    let vol = mesh_signed_volume_mm3(&m);
    assert!((vol - dexel_volume(&rv)).abs() < 1e-6 * dexel_volume(&rv).max(1.0));
    let (mut walls, mut slanted) = (0, 0);
    for (p, n) in m.vertices.iter().zip(&m.normals) {
        let r = (p.truncate() - c.truncate()).length();
        if n.z.abs() > 1e-9 || r > 8.0 {
            continue;
        }
        walls += 1;
        // Material is outside the hole: the wall faces the axis.
        let to_axis = (c.truncate() - p.truncate()).normalize();
        assert!(n.truncate().dot(to_axis) > 0.3, "wall normal {n} at {p}");
        if n.x.abs() > 1e-6 && n.y.abs() > 1e-6 {
            slanted += 1;
        }
    }
    assert!(walls > 0 && slanted * 2 > walls, "{slanted} of {walls} wall vertices shaded round");
}

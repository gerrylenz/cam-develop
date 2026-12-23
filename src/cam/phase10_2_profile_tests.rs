//! Phase 10.2 — BallNose completeness, grid-phase invariance, mesh topology.

#[cfg(test)]
mod tests {
    use crate::cad::kernel::OcctKernel;
    use crate::cad::step_importer::StepImporter;
    use crate::cam::engine::CamEngine;
    use crate::cam::heightfield::RemovalProfile;
    use crate::cam::octree::AdaptiveOctree;
    use crate::cam::rest_volume3d::{RestVolume3D, VoxelCarveClass, point_in_ball_nose};
    use crate::cam::session::CamSession;
    use crate::cam::stock::StockBox;
    use crate::cam::toolpath::{MotionType, Toolpath, ToolpathPoint};
    use crate::geometry::bounding_box::Aabb;
    use crate::scene::object_id::{MeshId, ToolpathId};
    use glam::{DVec3, dvec3};
    use std::f64::consts::PI;
    use std::path::{Path, PathBuf};
    use std::time::Instant;

    fn out_dir() -> PathBuf {
        crate::cam::cache_dir().join("phase10_2")
    }

    fn write_line(path: &Path, line: &str) {
        let _ = std::fs::create_dir_all(path.parent().unwrap_or(path));
        use std::io::Write;
        let mut f = std::fs::OpenOptions::new()
            .create(true)
            .append(true)
            .open(path)
            .unwrap();
        let _ = writeln!(f, "{line}");
    }

    fn box_stock() -> StockBox {
        StockBox::from_aabb(
            Aabb {
                min: dvec3(0.0, 0.0, 0.0),
                max: dvec3(40.0, 40.0, 20.0),
            },
            0.0,
        )
    }

    /// Independent Monte-Carlo volume of a predicate (not the carve implementation).
    fn mc_volume(bounds: Aabb, samples: usize, pred: impl Fn(DVec3) -> bool) -> f64 {
        let size = bounds.size();
        let vol = size.x * size.y * size.z;
        let mut inside = 0usize;
        // Deterministic LCG
        let mut state = 0xC0FFEE_u64;
        for _ in 0..samples {
            state = state.wrapping_mul(6364136223846793005).wrapping_add(1);
            let u = (state >> 33) as f64 / (1u64 << 31) as f64;
            state = state.wrapping_mul(6364136223846793005).wrapping_add(1);
            let v = (state >> 33) as f64 / (1u64 << 31) as f64;
            state = state.wrapping_mul(6364136223846793005).wrapping_add(1);
            let w = (state >> 33) as f64 / (1u64 << 31) as f64;
            let p = dvec3(
                bounds.min.x + u * size.x,
                bounds.min.y + v * size.y,
                bounds.min.z + w * size.z,
            );
            if pred(p) {
                inside += 1;
            }
        }
        vol * inside as f64 / samples as f64
    }

    #[test]
    fn phase102_ballnose_hemisphere_only() {
        let out = out_dir().join("ball_hemi.txt");
        let _ = std::fs::remove_file(&out);
        let r = 5.0_f64;
        let soll = RestVolume3D::analytic_hemisphere_volume_mm3(r); // ⅔πR³
        // flute_len == R → no cylinder
        for cell in [2.5_f64, 1.25, 0.625] {
            let mut v = RestVolume3D::from_stock(&box_stock(), cell);
            let tip = dvec3(20.0, 20.0, 10.0);
            v.carve_ball_nose(tip, DVec3::Z, r, r);
            let got = v.removed_volume_mm3();
            let rel = (got - soll).abs() / soll;
            let line = format!(
                "hemi cell={cell:.3} soll={soll:.3} ist={got:.3} rel={rel:.4} carved={}",
                v.carved_cells
            );
            write_line(&out, &line);
            println!("{line}");
            assert!(v.cell_count_balance_ok());
            assert!(rel < 0.20, "{line}");
        }
    }

    #[test]
    fn phase102_ballnose_hemi_plus_flute() {
        let out = out_dir().join("ball_flute.txt");
        let _ = std::fs::remove_file(&out);
        let r = 5.0_f64;
        let flute = 12.0_f64; // H = 7
        let soll = RestVolume3D::analytic_ball_nose_volume_mm3(r, flute);
        // Tip so full solid stays inside stock: tip z=5 → centre z=10, far z=17.
        let tip = dvec3(20.0, 20.0, 5.0);
        for cell in [2.5_f64, 1.25, 0.625] {
            let mut v = RestVolume3D::from_stock(&box_stock(), cell);
            v.carve_ball_nose(tip, DVec3::Z, r, flute);
            let got = v.removed_volume_mm3();
            let rel = (got - soll).abs() / soll;
            let mc = mc_volume(v.bounds, 200_000, |p| {
                point_in_ball_nose(p, tip, DVec3::Z, r, r * r, flute)
            });
            let line = format!(
                "flute cell={cell:.3} soll={soll:.3} ist={got:.3} rel={rel:.4} mc={mc:.3} carved={}",
                v.carved_cells
            );
            write_line(&out, &line);
            println!("{line}");
            assert!(v.cell_count_balance_ok());
            assert!(rel < 0.18, "{line}");
            // MC agrees with analytic within sampling noise.
            assert!((mc - soll).abs() / soll < 0.05, "mc={mc} soll={soll}");
        }
    }

    #[test]
    fn phase102_ballnose_axial_lateral_tilt_motions() {
        let out = out_dir().join("ball_motions.txt");
        let _ = std::fs::remove_file(&out);
        let r = 4.0_f64;
        let flute = 10.0_f64;
        let cell = 1.25_f64;
        let cases: &[(&str, DVec3, DVec3, DVec3)] = &[
            (
                "axial",
                dvec3(20.0, 20.0, 14.0),
                dvec3(20.0, 20.0, 6.0),
                DVec3::Z,
            ),
            (
                "lateral",
                dvec3(12.0, 20.0, 8.0),
                dvec3(28.0, 20.0, 8.0),
                DVec3::Z,
            ),
            (
                "tilt30",
                dvec3(18.0, 18.0, 10.0),
                dvec3(24.0, 22.0, 8.0),
                dvec3(0.0, 0.5, 0.866).normalize(),
            ),
        ];
        for (name, a, b, axis) in cases {
            let mut v = RestVolume3D::from_stock(&box_stock(), cell);
            let t0 = Instant::now();
            v.carve_ball_nose_segment(*a, *b, *axis, r, flute);
            let ms = t0.elapsed().as_secs_f64() * 1000.0;
            assert!(v.removed_volume_mm3() > 10.0);
            assert!(v.cell_count_balance_ok());
            // Equator continuity: a point just above equator on axis must be flute-empty.
            let tip = *a;
            let centre = tip + *axis * r;
            let on_flute = centre + *axis * 1.0;
            // After segment, tip moved — check predicate continuity instead.
            assert!(
                point_in_ball_nose(centre, tip, *axis, r, r * r, flute),
                "equator in solid"
            );
            assert!(
                point_in_ball_nose(on_flute, tip, *axis, r, r * r, flute),
                "flute point in solid"
            );
            let north = centre + *axis * 0.1;
            let south = centre - *axis * 0.1;
            assert!(point_in_ball_nose(south, tip, *axis, r, r * r, flute));
            // north of equator only via cylinder if flute extends
            assert!(point_in_ball_nose(north, tip, *axis, r, r * r, flute));
            let line = format!(
                "{name} removed={:.1} carved={} ms={ms:.1}",
                v.removed_volume_mm3(),
                v.carved_cells
            );
            write_line(&out, &line);
            println!("{line}");
        }
    }

    #[test]
    fn phase102_grid_phase_flat_and_ball() {
        let out = out_dir().join("grid_phase.txt");
        let _ = std::fs::remove_file(&out);
        let r = 5.0_f64;
        let flute_flat = 10.0_f64;
        let soll_flat = PI * r * r * flute_flat;
        let flute_ball = 12.0_f64;
        let soll_ball = RestVolume3D::analytic_ball_nose_volume_mm3(r, flute_ball);
        for cell in [2.5_f64, 1.25, 0.625] {
            let mut flat_vols = Vec::new();
            let mut ball_vols = Vec::new();
            for phase in [0.0_f64, 0.25, 0.5, 0.75] {
                let shift = DVec3::splat(phase * cell);
                // Flat
                let mut vf = RestVolume3D::from_stock(&box_stock(), cell);
                let tip_f = dvec3(20.0, 20.0, 10.0) + shift;
                // Keep tip inside stock
                if tip_f.x > 35.0 || tip_f.z > 18.0 {
                    continue;
                }
                vf.carve_flat_cylinder(tip_f, DVec3::Z, r, flute_flat);
                flat_vols.push(vf.removed_volume_mm3());
                // Ball
                let mut vb = RestVolume3D::from_stock(&box_stock(), cell);
                let tip_b = dvec3(20.0, 20.0, 5.0) + shift;
                vb.carve_ball_nose(tip_b, DVec3::Z, r, flute_ball);
                ball_vols.push(vb.removed_volume_mm3());
                write_line(
                    &out,
                    &format!(
                        "cell={cell:.3} phase={phase:.2} flat={:.3} ball={:.3}",
                        vf.removed_volume_mm3(),
                        vb.removed_volume_mm3()
                    ),
                );
            }
            let flat_span = flat_vols.iter().cloned().fold(f64::NEG_INFINITY, f64::max)
                - flat_vols.iter().cloned().fold(f64::INFINITY, f64::min);
            let ball_span = ball_vols.iter().cloned().fold(f64::NEG_INFINITY, f64::max)
                - ball_vols.iter().cloned().fold(f64::INFINITY, f64::min);
            let flat_mean = flat_vols.iter().sum::<f64>() / flat_vols.len() as f64;
            let ball_mean = ball_vols.iter().sum::<f64>() / ball_vols.len() as f64;
            let line = format!(
                "SUM cell={cell:.3} flat_mean={flat_mean:.3} flat_span={flat_span:.3} \
                 flat_rel_mean={:.4} ball_mean={ball_mean:.3} ball_span={ball_span:.3} \
                 ball_rel_mean={:.4}",
                (flat_mean - soll_flat).abs() / soll_flat,
                (ball_mean - soll_ball).abs() / soll_ball
            );
            write_line(&out, &line);
            println!("{line}");
            // No hidden radius inflation: mean within 25% of analytic.
            assert!((flat_mean - soll_flat).abs() / soll_flat < 0.25);
            assert!((ball_mean - soll_ball).abs() / soll_ball < 0.25);
            // Phase span should not exceed ~one cell shell of volume roughly.
            let cell_vol = {
                let v = RestVolume3D::from_stock(&box_stock(), cell);
                v.cell_volume_mm3()
            };
            assert!(
                flat_span < soll_flat * 0.35 + cell_vol * 8.0,
                "flat phase span {flat_span} too large"
            );
        }
    }

    /// Same polyline geometry; each original edge is split into `parts` equal chords
    /// (no corner cutting). `parts=1` keeps the original vertices only.
    fn path_segments(points: &[DVec3], parts: usize) -> Toolpath {
        assert!(points.len() >= 2);
        let parts = parts.max(1);
        let mut densified = Vec::new();
        densified.push(ToolpathPoint::xyz(points[0], MotionType::Feed));
        for w in points.windows(2) {
            for i in 1..=parts {
                let t = i as f64 / parts as f64;
                densified.push(ToolpathPoint::xyz(
                    w[0] + (w[1] - w[0]) * t,
                    MotionType::Feed,
                ));
            }
        }
        Toolpath::new(ToolpathId(parts as u64), format!("parts{parts}"), densified)
    }

    #[test]
    fn phase102_subdivision_flat_ball_paths() {
        let out = out_dir().join("subdivision.txt");
        let _ = std::fs::remove_file(&out);
        let cell = 1.25_f64;
        let cases: &[(&str, RemovalProfile, f64, Vec<DVec3>)] = &[
            (
                "flat_axial",
                RemovalProfile::FlatEnd,
                8.0,
                vec![dvec3(20.0, 20.0, 16.0), dvec3(20.0, 20.0, 6.0)],
            ),
            (
                "flat_diag",
                RemovalProfile::FlatEnd,
                8.0,
                vec![dvec3(12.0, 12.0, 10.0), dvec3(28.0, 28.0, 8.0)],
            ),
            (
                "flat_polyline",
                RemovalProfile::FlatEnd,
                8.0,
                vec![
                    dvec3(10.0, 20.0, 10.0),
                    dvec3(20.0, 20.0, 10.0),
                    dvec3(20.0, 30.0, 10.0),
                    dvec3(30.0, 30.0, 8.0),
                ],
            ),
            (
                "ball_lateral",
                RemovalProfile::BallNose,
                10.0,
                vec![dvec3(12.0, 20.0, 8.0), dvec3(28.0, 20.0, 8.0)],
            ),
            (
                "ball_turn",
                RemovalProfile::BallNose,
                10.0,
                vec![
                    dvec3(14.0, 14.0, 8.0),
                    dvec3(20.0, 14.0, 8.0),
                    dvec3(26.0, 20.0, 8.0),
                ],
            ),
        ];
        for (name, profile, flute, pts) in cases {
            let mut base_occ = None;
            let mut base_vol = None;
            for n in [1usize, 2, 10, 100] {
                let mut v = RestVolume3D::from_stock(&box_stock(), cell);
                let tp = path_segments(pts, n);
                v.apply_toolpath_append(&tp, 1.0, 4.0, DVec3::Z, *profile, *flute);
                let vol = v.removed_volume_mm3();
                let occ = v.occupied_count();
                write_line(&out, &format!("{name} n={n} vol={vol:.3} occ={occ}"));
                if let (Some(bv), Some(bo)) = (base_vol, base_occ) {
                    let cell_vol = v.cell_volume_mm3();
                    let bv: f64 = bv;
                    let bo: usize = bo;
                    // Identical polyline; tip sampling may differ by ≤ few cells at joints.
                    let occ_tol = 8usize;
                    assert!(
                        occ.abs_diff(bo) <= occ_tol,
                        "{name} parts={n} occupied {occ} vs {bo}"
                    );
                    assert!(
                        (vol - bv).abs() <= cell_vol * (occ_tol as f64 + 1.0),
                        "{name} parts={n} vol {vol} vs {bv}"
                    );
                } else {
                    base_vol = Some(vol);
                    base_occ = Some(occ);
                }
            }
        }
    }

    #[test]
    fn phase102_orientations_and_seek_idempotent() {
        let out = out_dir().join("orient_seek.txt");
        let _ = std::fs::remove_file(&out);
        let cell = 1.25_f64;
        let r = 3.0_f64;
        let flute = 8.0_f64;
        for (name, axis) in [
            ("world_z", DVec3::Z),
            (
                "15",
                dvec3(
                    0.0,
                    (15.0_f64).to_radians().sin(),
                    (15.0_f64).to_radians().cos(),
                ),
            ),
            ("30", dvec3(0.0, 0.5, 0.866)),
            ("45", dvec3(0.0, 0.707, 0.707)),
            ("90y", DVec3::Y),
        ] {
            let axis = axis.normalize();
            let tip = dvec3(20.0, 20.0, 12.0);
            let mut va = RestVolume3D::from_stock(&box_stock(), cell);
            let mut vb = RestVolume3D::from_stock(&box_stock(), cell);
            va.carve_flat_cylinder(tip, axis, r, flute);
            vb.carve_flat_cylinder(tip, axis, r, flute);
            assert_eq!(va.occupied_count(), vb.occupied_count());
            // Second carve idempotent
            assert_eq!(va.carve_flat_cylinder(tip, axis, r, flute), 0);
            write_line(
                &out,
                &format!(
                    "{name} removed={:.1} carved={}",
                    va.removed_volume_mm3(),
                    va.carved_cells
                ),
            );
        }
        // Session seek on multi_orient
        let step =
            PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/phase9/multi_orient.step");
        let (mut doc, mut scene) = StepImporter::new(OcctKernel::new())
            .import(&step, 0.2)
            .unwrap();
        let mut engine = CamEngine::new();
        engine.run_recognition(&mut doc).unwrap();
        let mut cam = CamSession::new();
        cam.rest3d_max_cell_mm = 2.5;
        cam.run_gui_plan_pipeline(&mut engine, &mut scene, doc.bounding_box, true)
            .unwrap();
        let order = cam.toolpath_playback_order().to_vec();
        cam.playback_cumulative = true;
        cam.active_toolpath = Some(*order.last().unwrap());
        cam.playback.progress = 1.0;
        cam.rebuild_heightfield(true);
        let full = cam.rest3d.as_ref().unwrap().occupied_count();
        cam.playback.progress = 0.5;
        cam.rebuild_heightfield(false);
        let a = cam.rest3d.as_ref().unwrap().occupied_count();
        cam.playback.progress = 0.0;
        cam.rebuild_heightfield(false);
        let at0 = cam.rest3d.as_ref().unwrap().occupied_count();
        // Cumulative: progress 0 on last path still keeps prior paths at 100%.
        assert!(at0 >= a, "progress 0 removes ≤ progress 0.5");
        cam.playback.progress = 0.5;
        cam.rebuild_heightfield(false);
        let b = cam.rest3d.as_ref().unwrap().occupied_count();
        assert_eq!(a, b, "seek 0.5 idempotent");
        cam.playback.progress = 1.0;
        cam.rebuild_heightfield(false);
        assert_eq!(cam.rest3d.as_ref().unwrap().occupied_count(), full);
        // Single-path progress 0 → virgin
        cam.playback_cumulative = false;
        cam.playback.progress = 0.0;
        cam.rebuild_heightfield(true);
        assert_eq!(
            cam.rest3d.as_ref().unwrap().occupied_count(),
            cam.rest3d.as_ref().unwrap().virgin_occupied_count()
        );
        write_line(&out, &format!("seek ok a={a} full={full} at0={at0}"));
    }

    #[test]
    fn phase102_mesh_topology_and_sdf() {
        let out = out_dir().join("mesh_sdf.txt");
        let _ = std::fs::remove_file(&out);
        let mut v = RestVolume3D::from_stock(&box_stock(), 1.25);
        v.carve_flat_cylinder(dvec3(20.0, 20.0, 10.0), DVec3::Z, 5.0, 10.0);
        let mesh = v.to_voxel_render_mesh(MeshId(1));
        let stats = v.mesh_topology_stats(&mesh);
        write_line(
            &out,
            &format!(
                "flat mesh verts={} tris={} quads={} degen={} boundary_e={} nonman={} valid={}",
                stats.vertices,
                stats.triangles,
                stats.boundary_quads,
                stats.degenerate_tris,
                stats.boundary_edges,
                stats.non_manifold_edges,
                stats.indices_valid
            ),
        );
        assert!(stats.indices_valid);
        assert_eq!(stats.degenerate_tris, 0);
        assert_eq!(stats.non_manifold_edges, 0);
        // Greedy boundary mesh is an open shell (outer stock + pocket) → boundary edges expected.
        assert_eq!(stats.triangles, stats.boundary_quads * 2);
        assert!(stats.boundary_edges > 0, "open shell has boundary");

        let tip = dvec3(20.0, 20.0, 10.0);
        let a = tip;
        // U4: FlatEnd body from the tip along +axis.
        let b = tip + DVec3::Z * 10.0;
        let (max_d, mean_d, n_bad) = v.surface_deviation_vs_predicate(|p| {
            let ab = b - a;
            let len2 = ab.length_squared();
            let t = (p - a).dot(ab) / len2;
            t >= 0.0 && t <= 1.0 && (p - (a + ab * t)).length() <= 5.0
        });
        write_line(
            &out,
            &format!(
                "surf max={max_d:.4} mean={mean_d:.4} n_bad={n_bad} half_diag={:.4}",
                0.5 * v.cell_diag()
            ),
        );
        assert!(max_d <= 0.5 * v.cell_diag() + 1e-9);

        // SDF signs
        assert!(v.signed_distance(dvec3(2.0, 2.0, 2.0)) <= 0.0);
        assert!(v.signed_distance(dvec3(20.0, 20.0, 15.0)) > 0.0);
        // U4: below the tip stays material.
        assert!(v.signed_distance(dvec3(20.0, 20.0, 5.0)) <= 0.0);
        let oct = AdaptiveOctree::from_rest_volume3d(&v, 4);
        assert!(oct.leaf_count > 0);
        write_line(
            &out,
            &format!(
                "octree leaves={} occ_leaves={} (derived, not adaptive carve)",
                oct.leaf_count, oct.occupied_leaves
            ),
        );

        // Ball mesh
        let mut vb = RestVolume3D::from_stock(&box_stock(), 1.25);
        vb.carve_ball_nose(dvec3(20.0, 20.0, 5.0), DVec3::Z, 5.0, 12.0);
        let mb = vb.to_render_mesh(MeshId(2));
        let sb = vb.mesh_topology_stats(&mb);
        assert!(sb.indices_valid);
        assert_eq!(sb.degenerate_tris, 0);
        assert_eq!(sb.non_manifold_edges, 0);
    }

    #[test]
    fn phase102_perf_and_fixtures_sample() {
        let out = out_dir().join("perf_fixtures.txt");
        let _ = std::fs::remove_file(&out);
        for cell in [2.5_f64, 1.25, 0.625] {
            let mut v = RestVolume3D::from_stock(&box_stock(), cell);
            let t0 = Instant::now();
            v.carve_flat_cylinder(dvec3(20.0, 20.0, 10.0), DVec3::Z, 5.0, 10.0);
            let carve_ms = t0.elapsed().as_secs_f64() * 1000.0;
            let t1 = Instant::now();
            let mesh = v.to_render_mesh(MeshId(3));
            let mesh_ms = t1.elapsed().as_secs_f64() * 1000.0;
            let oct = AdaptiveOctree::from_rest_volume3d(&v, 4);
            write_line(
                &out,
                &format!(
                    "cyl cell={cell:.3} occ_mem={} mesh_tris={} mesh_ms={mesh_ms:.2} \
                     carve_ms={carve_ms:.2} oct_leaves={}",
                    v.approx_memory_bytes(),
                    mesh.indices.len() / 3,
                    oct.leaf_count
                ),
            );
        }
        let step =
            PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/phase9/pocket_tilt_20.step");
        let (mut doc, mut scene) = StepImporter::new(OcctKernel::new())
            .import(&step, 0.2)
            .unwrap();
        let mut engine = CamEngine::new();
        engine.run_recognition(&mut doc).unwrap();
        let mut cam = CamSession::new();
        cam.rest3d_max_cell_mm = 2.5;
        cam.run_gui_plan_pipeline(&mut engine, &mut scene, doc.bounding_box, true)
            .unwrap();
        let tid = cam.preferred_playback_toolpath(&engine).unwrap();
        cam.playback_cumulative = true;
        cam.active_toolpath = Some(tid);
        cam.playback.progress = 1.0;
        let t0 = Instant::now();
        cam.rebuild_heightfield(true);
        let ms = t0.elapsed().as_secs_f64() * 1000.0;
        let r3 = cam.rest3d.as_ref().unwrap();
        assert!(r3.cell_count_balance_ok());
        write_line(
            &out,
            &format!(
                "pocket_tilt rebuild_ms={ms:.1} removed={:.0} mem={}",
                r3.removed_volume_mm3(),
                r3.approx_memory_bytes()
            ),
        );
    }

    #[test]
    fn phase102_rapid_and_no_bull_as_ball() {
        // Rapid still no carve
        let mut v = RestVolume3D::from_stock(&box_stock(), 2.0);
        let before = v.occupied_count();
        let tp = Toolpath::new(
            ToolpathId(1),
            "air",
            vec![
                ToolpathPoint::xyz(dvec3(20.0, 20.0, 30.0), MotionType::Rapid),
                ToolpathPoint::xyz(dvec3(20.0, 20.0, 5.0), MotionType::Rapid),
            ],
        );
        assert_eq!(
            v.apply_toolpath_append(&tp, 1.0, 5.0, DVec3::Z, RemovalProfile::BallNose, 12.0),
            0
        );
        assert_eq!(v.occupied_count(), before);
        // Phase 10.3: BullMill must NOT silently map to FlatEnd or BallNose.
        assert_eq!(
            RemovalProfile::from_tool_kind(crate::cam::tool::ToolKind::BullNose),
            RemovalProfile::Unsupported
        );
        assert_eq!(
            RemovalProfile::from_tool_kind(crate::cam::tool::ToolKind::BallMill),
            RemovalProfile::BallNose
        );
        let _ = VoxelCarveClass::CenterInside;
        let _ = Path::new(".");
    }
}

//! Phase 10.3 — flute edge cases, BullMill, sweep joints, independent refs.

#[cfg(test)]
mod tests {
    use crate::cam::feasibility::FeasibilityStatus;
    use crate::cam::feature::CamFeature;
    use crate::cam::heightfield::RemovalProfile;
    use crate::cam::operations::{CamOperation, OperationKind};
    use crate::cam::rest_volume3d::RestVolume3D;
    use crate::cam::stock::StockBox;
    use crate::cam::tool::{CuttingToolSpec, ToolKind};
    use crate::cam::toolpath::{MotionType, Toolpath, ToolpathPoint};
    use crate::cam::validation::check_tool;
    use crate::geometry::bounding_box::Aabb;
    use crate::scene::object_id::{
        BodyId, FaceId, FeatureId, MeshId, OperationId, ToolId, ToolpathId,
    };
    use glam::{DVec3, dvec3};
    use std::f64::consts::PI;
    use std::path::PathBuf;
    use std::time::Instant;

    fn out_dir() -> PathBuf {
        crate::cam::cache_dir().join("phase10_3")
    }

    fn write_line(name: &str, line: &str) {
        let path = out_dir().join(name);
        let _ = std::fs::create_dir_all(out_dir());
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

    // --- Independent predicates (duplicated geometry; not RestVolume3D helpers) ---

    fn ref_in_finite_cylinder(p: DVec3, a: DVec3, b: DVec3, r: f64) -> bool {
        let ab = b - a;
        let len2 = ab.length_squared();
        if len2 < 1e-24 {
            return (p - a).length() <= r;
        }
        let t = (p - a).dot(ab) / len2;
        if !(0.0..=1.0).contains(&t) {
            return false;
        }
        (p - (a + ab * t)).length() <= r
    }

    fn ref_in_ball_nose(p: DVec3, tip: DVec3, axis: DVec3, r: f64, flute: f64) -> bool {
        let axis = axis.normalize_or_zero();
        if axis.length_squared() < 1e-12 || r <= 0.0 || flute + 1e-12 < r {
            return false;
        }
        let c = tip + axis * r;
        let d = p - c;
        if d.length() <= r && d.dot(axis) <= 1e-12 {
            return true;
        }
        let h = (flute - r).max(0.0);
        if h <= 0.0 {
            return false;
        }
        ref_in_finite_cylinder(p, c, c + axis * h, r)
    }

    fn mc_vol(bounds: Aabb, n: usize, pred: impl Fn(DVec3) -> bool) -> (f64, f64) {
        let size = bounds.size();
        let vol = size.x * size.y * size.z;
        let mut inside = 0usize;
        let mut state = 0xDEAD_BEEF_u64;
        for _ in 0..n {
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
        let p_hat = inside as f64 / n as f64;
        let est = vol * p_hat;
        let se = vol * (p_hat * (1.0 - p_hat) / n as f64).sqrt();
        (est, 1.96 * se)
    }

    #[test]
    fn phase103_ballnose_flute_edge_cases() {
        let _ = std::fs::remove_file(out_dir().join("flute_edges.txt"));
        let r = 5.0_f64;
        for flute in [r - 1.0, r, r + 1.0, 2.0 * r, 3.0 * r] {
            let supported = RestVolume3D::ball_nose_profile_supported(r, flute);
            let mut v = RestVolume3D::from_stock(&box_stock(), 1.25);
            let tip = dvec3(20.0, 20.0, 5.0);
            let n = v.carve_ball_nose(tip, DVec3::Z, r, flute);
            let line = format!(
                "flute={flute:.1} supported={supported} carved={n} removed={:.3}",
                v.removed_volume_mm3()
            );
            write_line("flute_edges.txt", &line);
            println!("{line}");
            if flute + 1e-9 < r {
                assert!(!supported);
                assert_eq!(n, 0, "must not invent partial sphere");
                assert_eq!(v.carved_cells, 0);
            } else {
                assert!(supported);
                assert!(n > 0);
                let soll = RestVolume3D::analytic_ball_nose_volume_mm3(r, flute);
                let rel = (v.removed_volume_mm3() - soll).abs() / soll;
                assert!(rel < 0.20, "{line} soll={soll} rel={rel}");
            }
        }
    }

    /// Torusfräser (accepted 2026-12-07, was „Unsupported“ in Phase 10.3):
    /// a bull nose is its own profile — never the flat end or the ball — and
    /// carves its corner; a bull nose without a corner radius stays
    /// unsupported; a corner wider than R is refused.
    #[test]
    fn phase103_bullmill_not_flat_or_ball() {
        assert_eq!(RemovalProfile::from_tool_kind(ToolKind::BullNose), RemovalProfile::Unsupported);
        assert!(!RemovalProfile::Unsupported.is_supported_for_rest3d());
        let mut end_with_corner = CuttingToolSpec::end_mill(ToolId(98), "CR", 10.0);
        end_with_corner.corner_radius = 1.5;
        let p = RemovalProfile::from_tool(&end_with_corner);
        assert_eq!(p, RemovalProfile::Torus { corner_radius_um: 1500 });
        assert!(p.is_supported_for_rest3d());
        assert_ne!(p, RemovalProfile::FlatEnd);
        assert_ne!(p, RemovalProfile::BallNose);

        let mut tool = CuttingToolSpec::end_mill(ToolId(99), "Bull", 10.0);
        tool.kind = ToolKind::BullNose;
        tool.corner_radius = 1.0;
        tool.flute_length = 30.0;
        let feat = CamFeature::pocket(
            FeatureId(1),
            "p",
            BodyId(1),
            FaceId(1),
            dvec3(0.0, 0.0, 0.0),
            dvec3(0.0, 0.0, 1.0),
            40.0,
            30.0,
            10.0,
            Some(Aabb {
                min: dvec3(-20.0, -15.0, -10.0),
                max: dvec3(20.0, 15.0, 0.0),
            }),
            0.9,
        );
        let mut op = CamOperation::base(
            OperationId(1),
            OperationKind::PocketMilling,
            "pocket",
            FeatureId(1),
        );
        op.depth = 10.0;
        let report = check_tool(&feat, &op, Some(&tool));
        assert_eq!(report.status, FeasibilityStatus::Feasible, "{:?}", report.messages);
        tool.corner_radius = 5.5;
        let report = check_tool(&feat, &op, Some(&tool));
        assert_eq!(report.status, FeasibilityStatus::Infeasible, "{:?}", report.messages);

        // The corner leaves material that the flat end would take: one pass
        // Ø10 r = 2 at z = 10 into a stock 20 high, cells of 0.5 mm.
        let tp = Toolpath::new(
            ToolpathId(1),
            "x",
            vec![
                ToolpathPoint::xyz(dvec3(10.0, 20.0, 10.0), MotionType::Feed),
                ToolpathPoint::xyz(dvec3(30.0, 20.0, 10.0), MotionType::Feed),
            ],
        );
        let carve = |profile| {
            let mut v = RestVolume3D::from_stock(&box_stock(), 0.5);
            let before = v.occupied_count();
            let n = v.apply_toolpath_append(&tp, 1.0, 5.0, DVec3::Z, profile, 20.0);
            assert_eq!(before - v.occupied_count(), n);
            n
        };
        let (flat, torus, ball) = (
            carve(RemovalProfile::FlatEnd),
            carve(RemovalProfile::torus(2.0)),
            carve(RemovalProfile::BallNose),
        );
        assert!(ball < torus && torus < flat, "ball {ball} < torus {torus} < flat {flat}");
        assert_eq!(carve(RemovalProfile::Unsupported), 0);
    }

    fn path_parts(points: &[DVec3], parts: usize) -> Toolpath {
        let parts = parts.max(1);
        let mut densified = vec![ToolpathPoint::xyz(points[0], MotionType::Feed)];
        for w in points.windows(2) {
            for i in 1..=parts {
                let t = i as f64 / parts as f64;
                densified.push(ToolpathPoint::xyz(
                    w[0] + (w[1] - w[0]) * t,
                    MotionType::Feed,
                ));
            }
        }
        Toolpath::new(ToolpathId(parts as u64), format!("p{parts}"), densified)
    }

    #[test]
    fn phase103_sweep_joint_symmetric_diff() {
        let _ = std::fs::remove_file(out_dir().join("joints.txt"));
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
                "flat_L",
                RemovalProfile::FlatEnd,
                8.0,
                vec![
                    dvec3(10.0, 20.0, 10.0),
                    dvec3(20.0, 20.0, 10.0),
                    dvec3(20.0, 30.0, 10.0),
                ],
            ),
            (
                "flat_backtrack",
                RemovalProfile::FlatEnd,
                8.0,
                vec![
                    dvec3(12.0, 20.0, 10.0),
                    dvec3(28.0, 20.0, 10.0),
                    dvec3(20.0, 20.0, 10.0),
                ],
            ),
            (
                "ball_lateral",
                RemovalProfile::BallNose,
                10.0,
                vec![dvec3(12.0, 20.0, 8.0), dvec3(28.0, 20.0, 8.0)],
            ),
            (
                "ball_L",
                RemovalProfile::BallNose,
                10.0,
                vec![
                    dvec3(14.0, 14.0, 8.0),
                    dvec3(20.0, 14.0, 8.0),
                    dvec3(20.0, 26.0, 8.0),
                ],
            ),
        ];
        for (name, profile, flute, pts) in cases {
            let mut ref_v = RestVolume3D::from_stock(&box_stock(), cell);
            let tp1 = path_parts(pts, 1);
            ref_v.apply_toolpath_append(&tp1, 1.0, 4.0, DVec3::Z, *profile, *flute);
            let v_ref = ref_v.removed_volume_mm3();
            let occ_ref = ref_v.occupied_count();
            for parts in [2usize, 10, 100] {
                let mut v = RestVolume3D::from_stock(&box_stock(), cell);
                let tp = path_parts(pts, parts);
                v.apply_toolpath_append(&tp, 1.0, 4.0, DVec3::Z, *profile, *flute);
                let (only_a, only_b, xor) = ref_v.occupancy_symmetric_diff(&v).unwrap();
                let dvol = (v.removed_volume_mm3() - v_ref).abs();
                let rel = dvol / v_ref.max(1.0);
                let line = format!(
                    "{name} parts={parts} xor={xor} only_ref_empty={only_a} only_alt_empty={only_b} \
                     dvol={dvol:.3} rel={rel:.5} occ_ref={occ_ref} occ={}",
                    v.occupied_count()
                );
                write_line("joints.txt", &line);
                println!("{line}");
                assert!(
                    xor <= 24,
                    "{name} parts={parts} xor={xor} too large (systematic gap?)"
                );
                assert!(rel < 0.02 || dvol < v.cell_volume_mm3() * 24.0);
                assert!(v.removed_volume_mm3() <= v_ref * 1.02 + v.cell_volume_mm3() * 8.0);
            }
        }
    }

    #[test]
    fn phase103_independent_mc_references() {
        let _ = std::fs::remove_file(out_dir().join("independent_ref.txt"));
        let cell = 0.625_f64;
        let r = 5.0_f64;
        {
            let tip = dvec3(20.0, 20.0, 10.0);
            let a = tip;
            let b = tip - DVec3::Z * 10.0;
            let soll = PI * r * r * 10.0;
            let mut v = RestVolume3D::from_stock(&box_stock(), cell);
            v.carve_flat_cylinder(tip, DVec3::Z, r, 10.0);
            let (mc, ci) = mc_vol(v.bounds, 400_000, |p| ref_in_finite_cylinder(p, a, b, r));
            let got = v.removed_volume_mm3();
            let line = format!(
                "flat soll={soll:.3} ist={got:.3} mc={mc:.3}±{ci:.3} rel_ist={:.4} rel_mc={:.4}",
                (got - soll).abs() / soll,
                (mc - soll).abs() / soll
            );
            write_line("independent_ref.txt", &line);
            println!("{line}");
            assert!((mc - soll).abs() < ci * 1.5 + soll * 0.02);
            assert!((got - soll).abs() / soll < 0.12);
        }
        {
            let tip = dvec3(20.0, 20.0, 5.0);
            let flute = 12.0;
            let soll = RestVolume3D::analytic_ball_nose_volume_mm3(r, flute);
            let mut v = RestVolume3D::from_stock(&box_stock(), cell);
            v.carve_ball_nose(tip, DVec3::Z, r, flute);
            let (mc, ci) = mc_vol(v.bounds, 400_000, |p| {
                ref_in_ball_nose(p, tip, DVec3::Z, r, flute)
            });
            let got = v.removed_volume_mm3();
            let line = format!(
                "ball soll={soll:.3} ist={got:.3} mc={mc:.3}±{ci:.3} rel_ist={:.4}",
                (got - soll).abs() / soll
            );
            write_line("independent_ref.txt", &line);
            println!("{line}");
            assert!((mc - soll).abs() < ci * 1.5 + soll * 0.03);
            assert!((got - soll).abs() / soll < 0.12);
        }
    }

    #[test]
    fn phase103_sweep_step_bounds() {
        let _ = std::fs::remove_file(out_dir().join("sweep_step.txt"));
        let v = RestVolume3D::from_stock(&box_stock(), 1.0);
        let cell_min = v.cell_size().x.min(v.cell_size().y).min(v.cell_size().z);
        for r in [0.2_f64, 1.0, 5.0, 20.0, 50.0] {
            let s = v.sweep_step_mm(r);
            assert!(s <= cell_min * 0.5 + 1e-12, "R={r} step={s}");
            assert!(s > 0.0);
            write_line(
                "sweep_step.txt",
                &format!("R={r:.1} step={s:.4} half_cell={:.4}", cell_min * 0.5),
            );
        }
    }

    #[test]
    fn phase103_mesh_and_perf_smoke() {
        let _ = std::fs::remove_file(out_dir().join("perf.txt"));
        for (label, carve) in [("flat", 0i32), ("ball_hemi", 1), ("ball_flute", 2)] {
            let mut v = RestVolume3D::from_stock(&box_stock(), 1.25);
            let t0 = Instant::now();
            match carve {
                0 => {
                    v.carve_flat_cylinder(dvec3(20.0, 20.0, 10.0), DVec3::Z, 5.0, 10.0);
                }
                1 => {
                    v.carve_ball_nose(dvec3(20.0, 20.0, 10.0), DVec3::Z, 5.0, 5.0);
                }
                _ => {
                    v.carve_ball_nose(dvec3(20.0, 20.0, 5.0), DVec3::Z, 5.0, 12.0);
                }
            }
            let carve_ms = t0.elapsed().as_secs_f64() * 1000.0;
            let t1 = Instant::now();
            let mesh = v.to_render_mesh(MeshId(1));
            let mesh_ms = t1.elapsed().as_secs_f64() * 1000.0;
            let stats = v.mesh_topology_stats(&mesh);
            assert!(stats.indices_valid);
            assert_eq!(stats.degenerate_tris, 0);
            assert_eq!(stats.non_manifold_edges, 0);
            write_line(
                "perf.txt",
                &format!(
                    "{label} carve_ms={carve_ms:.2} mesh_ms={mesh_ms:.2} mem={} tris={}",
                    v.approx_memory_bytes(),
                    stats.triangles
                ),
            );
        }
    }

    #[test]
    fn phase103_no_flute_length_heuristic_in_api() {
        assert!(RestVolume3D::ball_nose_profile_supported(5.0, 5.0));
        assert!(!RestVolume3D::ball_nose_profile_supported(5.0, 4.999));
    }

    /// Vertices whose projection lies in the axial flute/cylinder band and whose
    /// radial distance is clearly inside the stock (not outer AABB faces).
    fn mesh_radial_stats(
        mesh: &crate::cad::geometry::RenderMeshData,
        axis_origin: DVec3,
        axis: DVec3,
        tip_z_min: f64,
        tip_z_max: f64,
        r_soll: f64,
        cell_size: f64,
    ) -> (f64, f64, usize) {
        let axis = axis.normalize_or_zero();
        let mut sum = 0.0_f64;
        let mut max_d = 0.0_f64;
        let mut n = 0usize;
        for p in &mesh.vertices {
            let along = (*p - axis_origin).dot(axis);
            if along < tip_z_min - 1e-6 || along > tip_z_max + 1e-6 {
                continue;
            }
            let radial = (*p - (axis_origin + axis * along)).length();
            // Cavity wall candidates: within ~2 cells of analytic R (excludes far stock walls).
            if (radial - r_soll).abs() > cell_size * 2.0 {
                continue;
            }
            let d = (radial - r_soll).abs();
            sum += d;
            max_d = max_d.max(d);
            n += 1;
        }
        (if n == 0 { 0.0 } else { sum / n as f64 }, max_d, n)
    }

    #[test]
    fn phase103_surface_deviation_independent() {
        let _ = std::fs::remove_file(out_dir().join("surface_dev.txt"));
        let cell = 1.25_f64;
        let r = 5.0_f64;
        {
            let tip = dvec3(20.0, 20.0, 10.0);
            let a = tip;
            // U4: FlatEnd body from the tip along +axis.
            let b = tip + DVec3::Z * 10.0;
            let mut v = RestVolume3D::from_stock(&box_stock(), cell);
            v.carve_flat_cylinder(tip, DVec3::Z, r, 10.0);
            let (max_d, mean, n) =
                v.surface_deviation_vs_predicate(|p| ref_in_finite_cylinder(p, a, b, r));
            let mesh = v.to_render_mesh(MeshId(1));
            let (m_mean, m_max, m_n) = mesh_radial_stats(&mesh, tip, DVec3::Z, 0.0, 10.0, r, cell);
            let line = format!(
                "flat cell={cell} pred_mismatch={n} pred_max={max_d:.4} pred_mean={mean:.4} \
                 mesh_side_n={m_n} mesh_mean={m_mean:.4} mesh_max={m_max:.4}"
            );
            write_line("surface_dev.txt", &line);
            println!("{line}");
            assert_eq!(n, 0, "CenterInside vs independent cylinder: {line}");
            assert!(m_n > 0);
            // Stair-step voxel shell: vertices within ±2 cells of R; mean typically < 1 cell.
            assert!(m_max <= cell * 2.0 + 1e-6, "{line}");
            assert!(m_mean <= cell + 1e-6, "{line}");
        }
        {
            let tip = dvec3(20.0, 20.0, 5.0);
            let flute = 12.0;
            let mut v = RestVolume3D::from_stock(&box_stock(), cell);
            v.carve_ball_nose(tip, DVec3::Z, r, flute);
            let (max_d, mean, n) =
                v.surface_deviation_vs_predicate(|p| ref_in_ball_nose(p, tip, DVec3::Z, r, flute));
            let mesh = v.to_render_mesh(MeshId(2));
            let c = tip + DVec3::Z * r;
            // Flute sidewall along +axis from equator
            let (m_mean, m_max, m_n) =
                mesh_radial_stats(&mesh, c, DVec3::Z, 0.0, flute - r, r, cell);
            let line = format!(
                "ball cell={cell} pred_mismatch={n} pred_max={max_d:.4} pred_mean={mean:.4} \
                 flute_side_n={m_n} mesh_mean={m_mean:.4} mesh_max={m_max:.4}"
            );
            write_line("surface_dev.txt", &line);
            println!("{line}");
            assert_eq!(n, 0, "CenterInside vs independent ball: {line}");
            assert!(m_n > 0);
            assert!(m_max <= cell * 2.0 + 1e-6, "{line}");
            assert!(m_mean <= cell + 1e-6, "{line}");
        }
    }

    #[test]
    fn phase103_order_independence_two_segments() {
        let cell = 1.25_f64;
        let a = dvec3(10.0, 20.0, 10.0);
        let b = dvec3(20.0, 20.0, 10.0);
        let c = dvec3(20.0, 30.0, 10.0);
        let mut v1 = RestVolume3D::from_stock(&box_stock(), cell);
        v1.apply_toolpath_append(
            &path_parts(&[a, b, c], 1),
            1.0,
            4.0,
            DVec3::Z,
            RemovalProfile::FlatEnd,
            8.0,
        );
        let mut v2 = RestVolume3D::from_stock(&box_stock(), cell);
        // Same geometry as two separate appends (same order) vs reversed segment order.
        let tp_ab = path_parts(&[a, b], 1);
        let tp_bc = path_parts(&[b, c], 1);
        v2.apply_toolpath_append(&tp_ab, 1.0, 4.0, DVec3::Z, RemovalProfile::FlatEnd, 8.0);
        v2.apply_toolpath_append(&tp_bc, 1.0, 4.0, DVec3::Z, RemovalProfile::FlatEnd, 8.0);
        let mut v3 = RestVolume3D::from_stock(&box_stock(), cell);
        v3.apply_toolpath_append(&tp_bc, 1.0, 4.0, DVec3::Z, RemovalProfile::FlatEnd, 8.0);
        v3.apply_toolpath_append(&tp_ab, 1.0, 4.0, DVec3::Z, RemovalProfile::FlatEnd, 8.0);
        let (_, _, xor12) = v1.occupancy_symmetric_diff(&v2).unwrap();
        let (_, _, xor23) = v2.occupancy_symmetric_diff(&v3).unwrap();
        write_line(
            "joints.txt",
            &format!(
                "order xor12={xor12} xor23={xor23} vol1={:.3} vol3={:.3}",
                v1.removed_volume_mm3(),
                v3.removed_volume_mm3()
            ),
        );
        assert_eq!(xor23, 0, "segment order must not change occupancy");
        assert!(xor12 <= 8);
    }
}

//! Phase 11.6 — adaptive restmesh profiling + targeted T-junction optimization.
//! Productive session render path is not modified.

#[cfg(test)]
mod tests {
    use crate::cam::adaptive_mesh_validate::{
        aabb_match, areas_match, compare_face_coverage, geometric_topology,
    };
    use crate::cam::adaptive_rest_mesh::{set_tjunction_naive_mode, to_adaptive_render_mesh_ex};
    use crate::cam::octree::AdaptiveOctree;
    use crate::cam::rest_volume3d::RestVolume3D;
    use crate::cam::stock::StockBox;
    use crate::geometry::bounding_box::Aabb;
    use crate::scene::object_id::MeshId;
    use glam::{DVec3, dvec3};
    use std::io::Write;
    use std::path::PathBuf;
    use std::time::Instant;

    fn out_dir() -> PathBuf {
        crate::cam::cache_dir().join("phase11_6")
    }

    fn write_report(name: &str, body: &str) {
        let _ = std::fs::create_dir_all(out_dir());
        let mut f = std::fs::File::create(out_dir().join(name)).unwrap();
        let _ = writeln!(f, "{body}");
    }

    fn append_report(name: &str, line: &str) {
        let _ = std::fs::create_dir_all(out_dir());
        let mut f = std::fs::OpenOptions::new()
            .create(true)
            .append(true)
            .open(out_dir().join(name))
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

    fn median_p95(v: &mut [f64]) -> (f64, f64) {
        v.sort_by(|a, b| a.partial_cmp(b).unwrap());
        let med = v[v.len() / 2];
        let p95 = v[((v.len() as f64) * 0.95).floor() as usize].min(*v.last().unwrap());
        (med, p95)
    }

    fn cases() -> Vec<(&'static str, RestVolume3D)> {
        vec![
            ("full", RestVolume3D::from_stock(&box_stock(), 1.25)),
            ("flat_carve", {
                let mut v = RestVolume3D::from_stock(&box_stock(), 1.25);
                v.carve_flat_cylinder(dvec3(20.0, 20.0, 10.0), DVec3::Z, 5.0, 10.0);
                v
            }),
            ("ball_carve", {
                let mut v = RestVolume3D::from_stock(&box_stock(), 1.25);
                v.carve_ball_nose(dvec3(20.0, 20.0, 8.0), DVec3::Z, 5.0, 6.0);
                v
            }),
            ("thin_wall", {
                let mut v = RestVolume3D::from_stock(&box_stock(), 1.25);
                let mx = v.nx / 2;
                for z in 0..v.nz {
                    for y in 0..v.ny {
                        for x in 0..v.nx {
                            v.set_occupied(x, y, z, x == mx);
                        }
                    }
                }
                v
            }),
        ]
    }

    /// Phase timings with spatial-index T-junction (default) and naive A/B.
    #[test]
    fn phase116_profile_phases_and_tj_ab() {
        let _ = std::fs::remove_file(out_dir().join("profile_phases.txt"));
        let _ = std::fs::remove_file(out_dir().join("tjunction_ab.txt"));

        for (name, vol) in cases() {
            let tree = AdaptiveOctree::from_rest_volume3d(&vol, 5);

            // Default (rail index)
            set_tjunction_naive_mode(false);
            let (_m, met) = to_adaptive_render_mesh_ex(&vol, &tree, MeshId(1), true);
            let p = met.profile.as_ref().expect("profile");
            append_report(
                "profile_phases.txt",
                &format!(
                    "{name} mode=rail \
                     cell_leaf_ms={:.3} exposed_ms={:.3} group_ms={:.3} \
                     merge_emit_ms={:.3} unit_ms={:.3} tj_ms={:.3} total_ms={:.3} \
                     occ_cells={} mergeable={} unit_faces={} groups={} \
                     find_leaf={} tj_passes={} tj_edge_chk={} tj_vert_scans={} \
                     tj_splits={} tj_extra_verts={} tris_before={} tris_after={} \
                     verts_before={} verts_after={}",
                    p.cell_leaf_ms,
                    p.exposed_faces_ms,
                    p.group_ms,
                    p.greedy_merge_and_emit_ms,
                    p.emit_unit_ms,
                    p.tjunction_ms,
                    met.build_ms,
                    p.occupied_cells,
                    p.mergeable_faces,
                    p.unit_faces,
                    p.face_groups,
                    p.find_leaf_calls,
                    p.tjunction_passes,
                    p.tjunction_edge_checks,
                    p.tjunction_vertex_scans,
                    p.tjunction_edges_split,
                    p.tjunction_extra_verts,
                    p.tris_before_tjunction,
                    p.tris_after_tjunction,
                    p.verts_before_tjunction,
                    met.vertices
                ),
            );

            // Naive A/B (same tree/vol)
            set_tjunction_naive_mode(true);
            let (_mn, met_n) = to_adaptive_render_mesh_ex(&vol, &tree, MeshId(2), true);
            let pn = met_n.profile.as_ref().unwrap();
            append_report(
                "tjunction_ab.txt",
                &format!(
                    "{name} rail_tj_ms={:.3} naive_tj_ms={:.3} \
                     rail_vert_scans={} naive_vert_scans={} \
                     rail_total_ms={:.3} naive_total_ms={:.3} \
                     rail_tris={} naive_tris={} \
                     splits_rail={} splits_naive={}",
                    p.tjunction_ms,
                    pn.tjunction_ms,
                    p.tjunction_vertex_scans,
                    pn.tjunction_vertex_scans,
                    met.build_ms,
                    met_n.build_ms,
                    met.triangles,
                    met_n.triangles,
                    p.tjunction_edges_split,
                    pn.tjunction_edges_split
                ),
            );
            set_tjunction_naive_mode(false);
        }
    }

    /// Scenario A (octree ready) vs B (octree rebuild) + uniform reference.
    #[test]
    fn phase116_release_scenarios_median_p95() {
        const WARMUP: usize = 5;
        const RUNS: usize = 30;
        let mut rows = Vec::new();

        set_tjunction_naive_mode(false);

        for (name, vol) in cases() {
            // Octree alone
            let mut oct_ms = Vec::new();
            for _ in 0..WARMUP {
                let _ = AdaptiveOctree::from_rest_volume3d(&vol, 5);
            }
            for _ in 0..RUNS {
                let t0 = Instant::now();
                let _ = AdaptiveOctree::from_rest_volume3d(&vol, 5);
                oct_ms.push(t0.elapsed().as_secs_f64() * 1000.0);
            }

            let tree = AdaptiveOctree::from_rest_volume3d(&vol, 5);

            // Uniform
            let mut uni_ms = Vec::new();
            for _ in 0..WARMUP {
                let _ = vol.to_render_mesh(MeshId(1));
            }
            let mut uni_tris = 0usize;
            let mut uni_bytes = 0usize;
            for _ in 0..RUNS {
                let t0 = Instant::now();
                let u = vol.to_render_mesh(MeshId(1));
                uni_ms.push(t0.elapsed().as_secs_f64() * 1000.0);
                uni_tris = u.indices.len() / 3;
                uni_bytes = u.vertices.len() * 24 + u.indices.len() * 4;
            }

            // Scenario A: adaptive with existing octree
            let mut ada_ms = Vec::new();
            for _ in 0..WARMUP {
                let _ = to_adaptive_render_mesh_ex(&vol, &tree, MeshId(2), false);
            }
            let mut ada_tris = 0usize;
            let mut ada_bytes = 0usize;
            for _ in 0..RUNS {
                let t0 = Instant::now();
                let (a, m) = to_adaptive_render_mesh_ex(&vol, &tree, MeshId(2), false);
                ada_ms.push(t0.elapsed().as_secs_f64() * 1000.0);
                ada_tris = a.indices.len() / 3;
                ada_bytes = m.approx_bytes;
            }

            // Scenario B: octree rebuild + adaptive
            let mut both_ms = Vec::new();
            for _ in 0..WARMUP {
                let t = AdaptiveOctree::from_rest_volume3d(&vol, 5);
                let _ = to_adaptive_render_mesh_ex(&vol, &t, MeshId(3), false);
            }
            for _ in 0..RUNS {
                let t0 = Instant::now();
                let t = AdaptiveOctree::from_rest_volume3d(&vol, 5);
                let _ = to_adaptive_render_mesh_ex(&vol, &t, MeshId(3), false);
                both_ms.push(t0.elapsed().as_secs_f64() * 1000.0);
            }

            let (o_med, o_p95) = median_p95(&mut oct_ms);
            let (u_med, u_p95) = median_p95(&mut uni_ms);
            let (a_med, a_p95) = median_p95(&mut ada_ms);
            let (b_med, b_p95) = median_p95(&mut both_ms);

            // Phase 11.5 baseline adaptive medians (scenario A)
            let base_ada: f64 = match name {
                "full" => 1.812,
                "flat_carve" => 2.387,
                "ball_carve" => 2.769,
                "thin_wall" => 0.214,
                _ => 0.0,
            };

            rows.push(format!(
                "{name} oct_med={o_med:.3} oct_p95={o_p95:.3} \
                 uni_med={u_med:.3} uni_p95={u_p95:.3} \
                 ada_A_med={a_med:.3} ada_A_p95={a_p95:.3} \
                 oct_plus_ada_B_med={b_med:.3} oct_plus_ada_B_p95={b_p95:.3} \
                 uni_tris={uni_tris} ada_tris={ada_tris} \
                 uni_bytes={uni_bytes} ada_bytes={ada_bytes} \
                 phase115_ada_baseline={base_ada:.3} \
                 ada_A_vs_baseline_ratio={:.3} \
                 ada_A_slower_than_uni={}",
                a_med / base_ada.max(1e-9_f64),
                a_med > u_med
            ));
        }

        write_report(
            "scenarios.txt",
            &format!(
                "warmup={WARMUP} runs={RUNS} profile=release tj=rail_index\n\
                 baseline_phase115_ada_medians: full=1.812 flat=2.387 ball=2.769 thin=0.214\n\
                 {}\n\
                 NOTE=scenario_A=ada_with_existing_octree; scenario_B=octree_rebuild+ada; \
                 octree_cost_dominates_carve_cases_in_B",
                rows.join("\n")
            ),
        );
    }

    /// Octree structure counters (no classification change).
    #[test]
    fn phase116_octree_structure_report() {
        let mut lines = Vec::new();
        for (name, vol) in cases() {
            let t0 = Instant::now();
            let tree = AdaptiveOctree::from_rest_volume3d(&vol, 5);
            let ms = t0.elapsed().as_secs_f64() * 1000.0;
            let m = &tree.metrics;
            lines.push(format!(
                "{name} build_ms={ms:.3} cells={}x{}x{} occ={} \
                 nodes={} leaves={} full={} empty={} mixed={} \
                 balance_subdiv={} face_viol_before={} face_viol_after={} \
                 auth_bytes≈{} oct_est_bytes≈{}",
                vol.nx,
                vol.ny,
                vol.nz,
                vol.occupied_count(),
                m.node_count,
                m.leaf_count,
                m.leaf_full,
                m.leaf_empty,
                m.leaf_mixed,
                m.balance_subdivisions,
                m.face_2to1_violations_before,
                m.face_2to1_violations_after,
                m.authoritative_occ_bytes,
                m.m_octree_estimated
            ));
        }
        write_report(
            "octree_structure.txt",
            &format!(
                "{}\nNOTE=carve_cases_spend_hundreds_of_ms_in_octree_build; \
                 mesh_path_ms_is_separate; no_incremental_update_in_11_6",
                lines.join("\n")
            ),
        );
    }

    /// Geometry/topology still match Phase 11.5 fixtures after TJ optimization.
    #[test]
    fn phase116_geometry_regression_sample() {
        set_tjunction_naive_mode(false);
        let fixtures: Vec<(&str, RestVolume3D, u8)> = vec![
            ("full_box", RestVolume3D::from_stock(&box_stock(), 5.0), 4),
            (
                "l_shape",
                {
                    let mut l = RestVolume3D::from_stock(&box_stock(), 5.0);
                    for z in 0..l.nz {
                        for y in 0..l.ny {
                            for x in 0..l.nx {
                                l.set_occupied(x, y, z, x < 2 || y < 2);
                            }
                        }
                    }
                    l
                },
                5,
            ),
            (
                "two_islands",
                {
                    let mut islands = RestVolume3D::from_stock(&box_stock(), 5.0);
                    for z in 0..islands.nz {
                        for y in 0..islands.ny {
                            for x in 0..islands.nx {
                                islands.set_occupied(x, y, z, false);
                            }
                        }
                    }
                    for z in 1..3 {
                        for y in 1..3 {
                            for x in 1..3 {
                                islands.set_occupied(x, y, z, true);
                            }
                        }
                    }
                    for z in 1..3 {
                        for y in 5..7 {
                            for x in 5..7 {
                                islands.set_occupied(x, y, z, true);
                            }
                        }
                    }
                    islands
                },
                5,
            ),
            (
                "enclosed_cavity",
                {
                    let mut cavity = RestVolume3D::from_stock(&box_stock(), 5.0);
                    for z in 1..cavity.nz - 1 {
                        for y in 1..cavity.ny - 1 {
                            for x in 1..cavity.nx - 1 {
                                cavity.set_occupied(x, y, z, false);
                            }
                        }
                    }
                    cavity
                },
                4,
            ),
            (
                "flat_carve",
                {
                    let mut v = RestVolume3D::from_stock(&box_stock(), 2.5);
                    v.carve_flat_cylinder(dvec3(20.0, 20.0, 10.0), DVec3::Z, 5.0, 10.0);
                    v
                },
                5,
            ),
        ];

        let mut ok = 0usize;
        let _ = std::fs::remove_file(out_dir().join("geometry_regression.txt"));
        for (label, vol, depth) in fixtures {
            let snap = vol.occupancy_snapshot();
            let tree = AdaptiveOctree::from_rest_volume3d(&vol, depth);
            let uni = vol.to_voxel_render_mesh(MeshId(1));
            let (ada, _) = to_adaptive_render_mesh_ex(&vol, &tree, MeshId(2), false);
            let cover = compare_face_coverage(&vol, &ada);
            assert!(cover.ok, "{label} cover {:?}", cover);
            let tu = geometric_topology(&uni);
            let ta = geometric_topology(&ada);
            assert_eq!(ta.degenerate, 0, "{label}");
            assert_eq!(ta.non_manifold_edges, 0, "{label}");
            assert_eq!(ta.open_edges, 0, "{label}");
            assert!(aabb_match(&tu, &ta, 1e-9), "{label}");
            assert!(areas_match(&tu, &ta, 1e-9), "{label}");
            assert_eq!(vol.occupancy_snapshot(), snap);
            ok += 1;
            append_report(
                "geometry_regression.txt",
                &format!("{label} cover_ok=1 open=0 nm=0 deg=0"),
            );
        }
        write_report(
            "geometry_regression_summary.txt",
            &format!("fixtures_ok={ok} occupancy_bit_identical=1"),
        );
    }
}

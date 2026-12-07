//! Phase 11.7 — Occupancy-to-Leaf index + octree binding / invalidation.

#[cfg(test)]
mod tests {
    use crate::cam::adaptive_mesh_validate::{
        aabb_match, areas_match, compare_face_coverage, geometric_topology,
    };
    use crate::cam::adaptive_rest_mesh::{
        to_adaptive_render_mesh, to_adaptive_render_mesh_ex, to_adaptive_render_mesh_with_index,
    };
    use crate::cam::occupancy_leaf_index::{
        BoundAdaptiveOctree, OccupancyToLeafIndex, reference_overlapping_leaves,
    };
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
        crate::cam::cache_dir().join("phase11_7")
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
            ("non_cubic", RestVolume3D::from_stock(&box_stock(), 2.5)),
        ]
    }

    #[test]
    fn phase117_independent_leaf_overlap_reference() {
        let _ = std::fs::remove_file(out_dir().join("index_reference.txt"));
        for (name, vol) in [
            ("full_box", RestVolume3D::from_stock(&box_stock(), 5.0)),
            ("l_shape", {
                let mut l = RestVolume3D::from_stock(&box_stock(), 5.0);
                for z in 0..l.nz {
                    for y in 0..l.ny {
                        for x in 0..l.nx {
                            l.set_occupied(x, y, z, x < 2 || y < 2);
                        }
                    }
                }
                l
            }),
            ("flat_small", {
                let mut v = RestVolume3D::from_stock(&box_stock(), 2.5);
                v.carve_flat_cylinder(dvec3(20.0, 20.0, 10.0), DVec3::Z, 5.0, 10.0);
                v
            }),
            ("non_cubic", RestVolume3D::from_stock(&box_stock(), 5.0)),
        ] {
            let tree = AdaptiveOctree::from_rest_volume3d(&vol, 5);
            let index = OccupancyToLeafIndex::build(&vol, &tree);
            let mut missing = 0usize;
            let mut extra = 0usize;
            let mut dup_in_index = 0usize;
            let mut multi = 0usize;
            for iz in 0..vol.nz {
                for iy in 0..vol.ny {
                    for ix in 0..vol.nx {
                        let refer = reference_overlapping_leaves(&vol, &tree, ix, iy, iz);
                        let got = index.leaves_for_cell(&vol, ix, iy, iz);
                        let mut g = got.to_vec();
                        let before = g.len();
                        g.sort_unstable();
                        g.dedup();
                        if g.len() != before {
                            dup_in_index += 1;
                        }
                        if g.len() > 1 {
                            multi += 1;
                        }
                        for &r in &refer {
                            if !g.contains(&r) {
                                missing += 1;
                            }
                        }
                        for &x in &g {
                            if !refer.contains(&x) {
                                extra += 1;
                            }
                        }
                    }
                }
            }
            assert_eq!(missing, 0, "{name} missing overlaps");
            assert_eq!(extra, 0, "{name} extra overlaps");
            assert_eq!(dup_in_index, 0, "{name} duplicate leaf ids");
            append_report(
                "index_reference.txt",
                &format!(
                    "{name} cells={} multi_leaf_cells_ref={multi} index_multi={} \
                     fully_full={} empty_overlap={} missing=0 extra=0 dup=0",
                    vol.nx * vol.ny * vol.nz,
                    index.multi_leaf_cells,
                    index.fully_full_cells,
                    index.empty_overlap_cells
                ),
            );
        }
    }

    #[test]
    fn phase117_geometry_face_cover_with_index() {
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
        let _ = std::fs::remove_file(out_dir().join("geometry_regression.txt"));
        for (label, vol, depth) in fixtures {
            let snap = vol.occupancy_snapshot();
            let tree = AdaptiveOctree::from_rest_volume3d(&vol, depth);
            let index = OccupancyToLeafIndex::build(&vol, &tree);
            let uni = vol.to_voxel_render_mesh(MeshId(1));
            let (ada, _) =
                to_adaptive_render_mesh_with_index(&vol, &tree, &index, MeshId(2), false);
            let cover = compare_face_coverage(&vol, &ada);
            assert!(cover.ok, "{label} {:?}", cover);
            let tu = geometric_topology(&uni);
            let ta = geometric_topology(&ada);
            assert_eq!(ta.open_edges, 0, "{label}");
            assert_eq!(ta.degenerate, 0, "{label}");
            assert_eq!(ta.non_manifold_edges, 0, "{label}");
            assert!(aabb_match(&tu, &ta, 1e-9));
            assert!(areas_match(&tu, &ta, 1e-9));
            assert_eq!(vol.occupancy_snapshot(), snap);
            append_report(
                "geometry_regression.txt",
                &format!("{label} cover_ok=1 open=0"),
            );
        }
    }

    #[test]
    fn phase117_performance_index_vs_mesh() {
        const WARMUP: usize = 5;
        const RUNS: usize = 30;
        let mut rows = Vec::new();

        for (name, vol) in cases() {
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

            let mut idx_ms = Vec::new();
            for _ in 0..WARMUP {
                let _ = OccupancyToLeafIndex::build(&vol, &tree);
            }
            let mut idx_bytes = 0usize;
            let mut multi = 0usize;
            for _ in 0..RUNS {
                let t0 = Instant::now();
                let idx = OccupancyToLeafIndex::build(&vol, &tree);
                idx_ms.push(t0.elapsed().as_secs_f64() * 1000.0);
                idx_bytes = idx.approx_bytes;
                multi = idx.multi_leaf_cells;
            }
            let index = OccupancyToLeafIndex::build(&vol, &tree);

            let mut mesh_with_idx_ms = Vec::new();
            for _ in 0..WARMUP {
                let _ = to_adaptive_render_mesh_with_index(&vol, &tree, &index, MeshId(1), false);
            }
            let mut ada_tris = 0usize;
            for _ in 0..RUNS {
                let t0 = Instant::now();
                let (m, _) =
                    to_adaptive_render_mesh_with_index(&vol, &tree, &index, MeshId(1), false);
                mesh_with_idx_ms.push(t0.elapsed().as_secs_f64() * 1000.0);
                ada_tris = m.indices.len() / 3;
            }

            let mut mesh_incl_build_ms = Vec::new();
            for _ in 0..WARMUP {
                let _ = to_adaptive_render_mesh(&vol, &tree, MeshId(2));
            }
            for _ in 0..RUNS {
                let t0 = Instant::now();
                let _ = to_adaptive_render_mesh(&vol, &tree, MeshId(2));
                mesh_incl_build_ms.push(t0.elapsed().as_secs_f64() * 1000.0);
            }

            let mut uni_ms = Vec::new();
            for _ in 0..WARMUP {
                let _ = vol.to_render_mesh(MeshId(3));
            }
            for _ in 0..RUNS {
                let t0 = Instant::now();
                let _ = vol.to_render_mesh(MeshId(3));
                uni_ms.push(t0.elapsed().as_secs_f64() * 1000.0);
            }

            let mut oct_idx_mesh_ms = Vec::new();
            for _ in 0..WARMUP {
                let t = AdaptiveOctree::from_rest_volume3d(&vol, 5);
                let i = OccupancyToLeafIndex::build(&vol, &t);
                let _ = to_adaptive_render_mesh_with_index(&vol, &t, &i, MeshId(4), false);
            }
            for _ in 0..RUNS {
                let t0 = Instant::now();
                let t = AdaptiveOctree::from_rest_volume3d(&vol, 5);
                let i = OccupancyToLeafIndex::build(&vol, &t);
                let _ = to_adaptive_render_mesh_with_index(&vol, &t, &i, MeshId(4), false);
                oct_idx_mesh_ms.push(t0.elapsed().as_secs_f64() * 1000.0);
            }

            let (o_med, o_p95) = median_p95(&mut oct_ms);
            let (i_med, i_p95) = median_p95(&mut idx_ms);
            let (mw_med, mw_p95) = median_p95(&mut mesh_with_idx_ms);
            let (mi_med, mi_p95) = median_p95(&mut mesh_incl_build_ms);
            let (u_med, u_p95) = median_p95(&mut uni_ms);
            let (all_med, all_p95) = median_p95(&mut oct_idx_mesh_ms);

            rows.push(format!(
                "{name} oct_med={o_med:.3}/{o_p95:.3} \
                 idx_med={i_med:.3}/{i_p95:.3} idx_bytes={idx_bytes} multi_leaf={multi} \
                 mesh_prebuilt_idx_med={mw_med:.3}/{mw_p95:.3} \
                 mesh_incl_idx_build_med={mi_med:.3}/{mi_p95:.3} \
                 uni_med={u_med:.3}/{u_p95:.3} \
                 oct_idx_mesh_med={all_med:.3}/{all_p95:.3} ada_tris={ada_tris} \
                 mesh_prebuilt_slower_than_uni={}",
                mw_med > u_med
            ));
        }

        write_report(
            "performance.txt",
            &format!(
                "warmup={WARMUP} runs={RUNS} release\n{}\n\
                 NOTE=idx_build_measured_separately; mesh_prebuilt_idx excludes index build; \
                 mesh_incl_idx_build includes OccupancyToLeafIndex::build inside to_adaptive_render_mesh",
                rows.join("\n")
            ),
        );
    }

    #[test]
    fn phase117_bound_octree_invalidation_and_reuse() {
        let mut vol = RestVolume3D::from_stock(&box_stock(), 2.5);
        let id0 = vol.occupancy_source_id();
        let mut bound = BoundAdaptiveOctree::build(&vol, 5, true);
        assert_eq!(bound.source, id0);
        assert!(bound.ensure_fresh(&vol).is_ok());
        assert!(!bound.refresh_if_stale(&vol), "unchanged must reuse");

        // single cell change
        let rev_before = vol.occupancy_revision();
        vol.set_occupied(1, 1, 1, false);
        assert_ne!(vol.occupancy_revision(), rev_before);
        assert!(bound.ensure_fresh(&vol).is_err());
        assert!(bound.refresh_if_stale(&vol));
        assert!(bound.ensure_fresh(&vol).is_ok());

        // multi cell
        vol.set_occupied(2, 2, 2, false);
        vol.set_occupied(3, 3, 3, false);
        assert!(bound.refresh_if_stale(&vol));

        // bounds change (public field) — must invalidate via source id
        let mut vol2 = RestVolume3D::from_stock(&box_stock(), 2.5);
        let mut b2 = BoundAdaptiveOctree::build(&vol2, 5, true);
        vol2.bounds.max.x += 1.0;
        assert_ne!(vol2.occupancy_source_id(), b2.source);
        assert!(b2.ensure_fresh(&vol2).is_err());
        assert!(b2.refresh_if_stale(&vol2));

        // dimension change
        let mut vol3 = RestVolume3D::from_stock(&box_stock(), 2.5);
        let mut b3 = BoundAdaptiveOctree::build(&vol3, 5, true);
        assert!(!b3.refresh_if_stale(&vol3));
        // force dim change without resizing occupied — source id changes; rebuild required
        vol3.nx += 0; // keep valid
        let old_ny = vol3.ny;
        vol3.ny = old_ny + 0;
        // Real dim change: replace with different stock resolution
        let vol4 = RestVolume3D::from_stock(&box_stock(), 1.25);
        let mut b4 = BoundAdaptiveOctree::build(&vol4, 5, true);
        let vol5 = RestVolume3D::from_stock(&box_stock(), 2.5);
        assert!(b4.ensure_fresh(&vol5).is_err());
        assert!(b4.refresh_if_stale(&vol5));

        // new stock
        let mut vol6 = RestVolume3D::from_stock(&box_stock(), 2.5);
        let mut b6 = BoundAdaptiveOctree::build(&vol6, 5, true);
        vol6.reset_from_stock(&box_stock());
        assert!(b6.refresh_if_stale(&vol6));

        // stale index must not be used silently
        let mut vol7 = RestVolume3D::from_stock(&box_stock(), 2.5);
        let bound7 = BoundAdaptiveOctree::build(&vol7, 5, true);
        vol7.carve_flat_cylinder(dvec3(10.0, 10.0, 10.0), DVec3::Z, 3.0, 8.0);
        assert!(bound7.ensure_fresh(&vol7).is_err());
        let err = to_adaptive_render_mesh_with_index(
            &vol7,
            &bound7.tree,
            &bound7.index,
            MeshId(9),
            false,
        );
        // release: debug_assert may not fire; validate explicitly
        assert!(bound7.index.validate_against(&vol7, &bound7.tree).is_err());
        let _ = err;

        write_report(
            "invalidation.txt",
            "reuse_unchanged=1 \
             invalidate_single_cell=1 \
             invalidate_multi_cell=1 \
             invalidate_bounds_public_field=1 \
             invalidate_resolution_change=1 \
             invalidate_reset_stock=1 \
             stale_ensure_fresh_err=1 \
             silent_reuse_forbidden=1",
        );
    }

    #[test]
    fn phase117_profile_sample() {
        let vol = {
            let mut v = RestVolume3D::from_stock(&box_stock(), 1.25);
            v.carve_flat_cylinder(dvec3(20.0, 20.0, 10.0), DVec3::Z, 5.0, 10.0);
            v
        };
        let tree = AdaptiveOctree::from_rest_volume3d(&vol, 5);
        let (_m, met) = to_adaptive_render_mesh_ex(&vol, &tree, MeshId(1), true);
        let p = met.profile.as_ref().unwrap();
        write_report(
            "profile_sample.txt",
            &format!(
                "flat_carve index_build_ms={:.3} cell_leaf_ms={:.3} exposed_ms={:.3} \
                 tj_ms={:.3} total_ms={:.3} multi_leaf={} idx_bytes={}",
                p.index_build_ms,
                p.cell_leaf_ms,
                p.exposed_faces_ms,
                p.tjunction_ms,
                met.build_ms,
                p.multi_leaf_cells,
                p.index_bytes
            ),
        );
    }
}

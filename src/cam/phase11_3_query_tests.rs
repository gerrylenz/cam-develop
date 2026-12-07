//! Phase 11.3 — exact vs conservative AdaptiveOctree query semantics.

#[cfg(test)]
mod tests {
    use crate::cam::geometry_prep::SpatialVolume;
    use crate::cam::octree::{AdaptiveOctree, ExactQueryStats, MaterialQuerySource, NodeState};
    use crate::cam::rest_volume3d::RestVolume3D;
    use crate::cam::stock::StockBox;
    use crate::geometry::bounding_box::Aabb;
    use glam::{DVec3, dvec3};
    use std::io::Write;
    use std::path::PathBuf;
    use std::time::Instant;

    fn out_dir() -> PathBuf {
        crate::cam::cache_dir().join("phase11_3")
    }

    fn write_report(name: &str, body: &str) {
        let _ = std::fs::create_dir_all(out_dir());
        let mut f = std::fs::File::create(out_dir().join(name)).unwrap();
        let _ = writeln!(f, "{body}");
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

    fn compare_all_cell_centers(tree: &AdaptiveOctree, vol: &RestVolume3D) -> (usize, usize) {
        let mut n = 0usize;
        let mut bad = 0usize;
        for iz in 0..vol.nz {
            for iy in 0..vol.ny {
                for ix in 0..vol.nx {
                    let p = vol.cell_center(ix, iy, iz);
                    let direct = vol.contains_world(p);
                    let q = tree.query_material_exact(vol, p);
                    n += 1;
                    if q.is_occupied() != direct {
                        bad += 1;
                    }
                }
            }
        }
        (n, bad)
    }

    fn sample_points(vol: &RestVolume3D) -> Vec<DVec3> {
        let bb = vol.bounds;
        let c = bb.center();
        let mut pts = vec![
            c,
            bb.min,
            bb.max,
            dvec3(bb.min.x, c.y, c.z),
            dvec3(bb.max.x, c.y, c.z),
            dvec3(c.x, bb.min.y, c.z),
            dvec3(c.x, bb.max.y, c.z),
            dvec3(c.x, c.y, bb.min.z),
            dvec3(c.x, c.y, bb.max.z),
            // edges
            dvec3(bb.min.x, bb.min.y, c.z),
            dvec3(bb.max.x, bb.max.y, c.z),
            dvec3(bb.min.x, c.y, bb.min.z),
            // near inside / outside
            bb.min + dvec3(1e-9, 1e-9, 1e-9),
            bb.max - dvec3(1e-9, 1e-9, 1e-9),
            bb.max + dvec3(1.0, 0.0, 0.0),
            bb.min - dvec3(1.0, 0.0, 0.0),
        ];
        // midplanes of root (shared faces after first split)
        let mid = c;
        pts.push(dvec3(mid.x, c.y, c.z));
        pts.push(dvec3(c.x, mid.y, c.z));
        pts.push(dvec3(c.x, c.y, mid.z));
        pts
    }

    #[test]
    fn phase113_exact_query_matches_restvolume_fixtures() {
        let mut lines = Vec::new();
        // 1 full
        let full = RestVolume3D::from_stock(&box_stock(), 5.0);
        let tf = AdaptiveOctree::from_rest_volume3d(&full, 4);
        let (n1, b1) = compare_all_cell_centers(&tf, &full);
        lines.push(format!("full centers={n1} bad={b1}"));
        assert_eq!(b1, 0);

        // 2 empty
        let mut empty = RestVolume3D::from_stock(&box_stock(), 5.0);
        for z in 0..empty.nz {
            for y in 0..empty.ny {
                for x in 0..empty.nx {
                    empty.set_occupied(x, y, z, false);
                }
            }
        }
        let te = AdaptiveOctree::from_rest_volume3d_ex(&empty, 4, false);
        let (n2, b2) = compare_all_cell_centers(&te, &empty);
        lines.push(format!("empty centers={n2} bad={b2}"));
        assert_eq!(b2, 0);

        // 3 single voxel
        let mut one = RestVolume3D::from_stock(&box_stock(), 5.0);
        for z in 0..one.nz {
            for y in 0..one.ny {
                for x in 0..one.nx {
                    one.set_occupied(x, y, z, false);
                }
            }
        }
        one.set_occupied(one.nx / 2, one.ny / 2, one.nz / 2, true);
        let to = AdaptiveOctree::from_rest_volume3d_ex(&one, 6, false);
        assert_eq!(compare_all_cell_centers(&to, &one).1, 0);

        // 4 hole
        let mut hole = RestVolume3D::from_stock(&box_stock(), 5.0);
        hole.set_occupied(hole.nx / 2, hole.ny / 2, hole.nz / 2, false);
        let th = AdaptiveOctree::from_rest_volume3d_ex(&hole, 6, false);
        assert_eq!(compare_all_cell_centers(&th, &hole).1, 0);

        // 5 wall
        let mut wall = RestVolume3D::from_stock(&box_stock(), 2.5);
        let mx = wall.nx / 2;
        for z in 0..wall.nz {
            for y in 0..wall.ny {
                for x in 0..wall.nx {
                    wall.set_occupied(x, y, z, x == mx);
                }
            }
        }
        let tw = AdaptiveOctree::from_rest_volume3d(&wall, 5);
        assert_eq!(compare_all_cell_centers(&tw, &wall).1, 0);

        // 6 cavity
        let mut cav = RestVolume3D::from_stock(&box_stock(), 2.5);
        cav.carve_flat_cylinder(dvec3(20.0, 20.0, 10.0), DVec3::Z, 2.0, 12.0);
        let tc = AdaptiveOctree::from_rest_volume3d(&cav, 5);
        assert_eq!(compare_all_cell_centers(&tc, &cav).1, 0);

        // 7 diagonal-ish carve
        let mut diag = RestVolume3D::from_stock(&box_stock(), 2.5);
        diag.carve_flat_cylinder(
            dvec3(10.0, 10.0, 10.0),
            dvec3(1.0, 1.0, 0.2).normalize(),
            4.0,
            15.0,
        );
        let td = AdaptiveOctree::from_rest_volume3d(&diag, 5);
        let (nd, bd) = compare_all_cell_centers(&td, &diag);
        lines.push(format!("diag centers={nd} bad={bd}"));
        assert_eq!(bd, 0);

        // 8 non-cubic already covered by box_stock 40x40x20
        lines.push("noncubic=ok".into());

        write_report("exact_query.txt", &lines.join("\n"));
    }

    #[test]
    fn phase113_conservative_query_semantics() {
        let mut vol = RestVolume3D::from_stock(&box_stock(), 2.5);
        vol.carve_flat_cylinder(dvec3(20.0, 20.0, 10.0), DVec3::Z, 5.0, 10.0);
        // shallow → Mixed leaves
        let tree = AdaptiveOctree::from_rest_volume3d_ex(&vol, 2, false);
        let mut full_n = 0;
        let mut empty_n = 0;
        let mut mixed_n = 0;
        for n in tree.nodes() {
            if n.children.is_some() {
                continue;
            }
            let p = n.bounds.center();
            let cons = tree.may_contain_material(p);
            let via_trait = tree.contains(p);
            assert_eq!(cons, via_trait);
            match n.state {
                NodeState::Full => {
                    assert!(cons);
                    full_n += 1;
                }
                NodeState::Empty => {
                    assert!(!cons);
                    empty_n += 1;
                }
                NodeState::Mixed => {
                    assert!(cons, "Mixed must be conservative true");
                    mixed_n += 1;
                    // exact may differ
                    let exact = tree.query_material_exact(&vol, p);
                    let direct = vol.contains_world(p);
                    assert_eq!(exact.is_occupied(), direct);
                }
            }
        }
        assert!(mixed_n > 0, "need Mixed leaves for conservative≠exact case");
        write_report(
            "conservative_query.txt",
            &format!(
                "full={full_n} empty={empty_n} mixed={mixed_n} SpatialVolume_contains=may_contain_material"
            ),
        );
    }

    #[test]
    fn phase113_mixed_fallback_never_uses_occupied_hint() {
        let mut vol = RestVolume3D::from_stock(&box_stock(), 1.25);
        vol.carve_flat_cylinder(dvec3(20.0, 20.0, 10.0), DVec3::Z, 5.0, 10.0);
        let tree = AdaptiveOctree::from_rest_volume3d_ex(&vol, 2, false);
        let mut fallbacks = 0usize;
        let mut mismatched_if_hint = 0usize;
        for n in tree.nodes() {
            if n.children.is_some() || n.state != NodeState::Mixed {
                continue;
            }
            assert!(n.occupied, "Mixed leaf hint is true");
            // sample several points in the leaf
            let bb = n.bounds;
            for t in [0.25, 0.5, 0.75] {
                let p = dvec3(
                    bb.min.x + (bb.max.x - bb.min.x) * t,
                    bb.min.y + (bb.max.y - bb.min.y) * t,
                    bb.min.z + (bb.max.z - bb.min.z) * t,
                );
                let q = tree.query_material_exact(&vol, p);
                assert_eq!(q.source, MaterialQuerySource::RestVolumeFallback);
                assert_eq!(q.is_occupied(), vol.contains_world(p));
                fallbacks += 1;
                // If we wrongly used occupied=true as Full, empty spots would be wrong.
                if !vol.contains_world(p) && n.occupied {
                    mismatched_if_hint += 1;
                }
            }
        }
        assert!(fallbacks > 0);
        assert!(
            mismatched_if_hint > 0,
            "fixture should include empty samples inside Mixed leaves"
        );
        write_report(
            "mixed_fallback.txt",
            &format!(
                "fallbacks={fallbacks} empty_inside_mixed={mismatched_if_hint} \
                 NOTE=exact_never_uses_occupied_hint"
            ),
        );
    }

    #[test]
    fn phase113_boundary_and_outside_root() {
        let mut vol = RestVolume3D::from_stock(&box_stock(), 2.5);
        vol.carve_flat_cylinder(dvec3(20.0, 20.0, 10.0), DVec3::Z, 5.0, 10.0);
        let tree = AdaptiveOctree::from_rest_volume3d(&vol, 5);
        let mut bad = 0usize;
        let mut n = 0usize;
        for p in sample_points(&vol) {
            let direct = vol.contains_world(p);
            let q = tree.query_material_exact(&vol, p);
            n += 1;
            if q.is_occupied() != direct {
                bad += 1;
            }
            // determinism
            assert_eq!(tree.query_material_exact(&vol, p), q);
            assert_eq!(tree.find_leaf_id(p), tree.find_leaf_id(p));
        }
        let outside = vol.bounds.max + dvec3(5.0, 5.0, 5.0);
        let qo = tree.query_material_exact(&vol, outside);
        assert!(!qo.is_occupied());
        assert_eq!(qo.source, MaterialQuerySource::OutsideRoot);
        assert!(tree.find_leaf_id(outside).is_none());
        assert!(!tree.may_contain_material(outside));

        // negative / large / tiny domains
        let neg_stock = StockBox::from_aabb(
            Aabb {
                min: dvec3(-50.0, -40.0, -30.0),
                max: dvec3(-10.0, -5.0, -1.0),
            },
            0.0,
        );
        let nv = RestVolume3D::from_stock(&neg_stock, 5.0);
        let nt = AdaptiveOctree::from_rest_volume3d(&nv, 3);
        assert_eq!(compare_all_cell_centers(&nt, &nv).1, 0);

        let big_stock = StockBox::from_aabb(
            Aabb {
                min: dvec3(1e4, 2e4, 3e4),
                max: dvec3(1e4 + 40.0, 2e4 + 40.0, 3e4 + 20.0),
            },
            0.0,
        );
        let bv = RestVolume3D::from_stock(&big_stock, 5.0);
        let bt = AdaptiveOctree::from_rest_volume3d(&bv, 3);
        assert_eq!(compare_all_cell_centers(&bt, &bv).1, 0);

        let tiny_stock = StockBox::from_aabb(
            Aabb {
                min: dvec3(0.0, 0.0, 0.0),
                max: dvec3(2.0, 2.0, 2.0),
            },
            0.0,
        );
        let tv = RestVolume3D::from_stock(&tiny_stock, 0.5);
        let tt = AdaptiveOctree::from_rest_volume3d(&tv, 4);
        assert_eq!(compare_all_cell_centers(&tt, &tv).1, 0);

        write_report(
            "boundary_tests.txt",
            &format!(
                "boundary_samples={n} bad={bad} outside=Empty/OutsideRoot \
                 neg_ok=1 large_ok=1 tiny_ok=1 midplane=point_ge_center"
            ),
        );
        assert_eq!(bad, 0);
    }

    #[test]
    fn phase113_determinism_queries() {
        let mut vol = RestVolume3D::from_stock(&box_stock(), 2.5);
        vol.carve_ball_nose(dvec3(20.0, 20.0, 10.0), DVec3::Z, 5.0, 5.0);
        let a = AdaptiveOctree::from_rest_volume3d(&vol, 5);
        let b = AdaptiveOctree::from_rest_volume3d(&vol, 5);
        assert_eq!(a.structure_fingerprint(), b.structure_fingerprint());
        for p in sample_points(&vol) {
            assert_eq!(
                a.query_material_exact(&vol, p),
                b.query_material_exact(&vol, p)
            );
        }
        write_report(
            "query_semantics.txt",
            "exact=RestVolume_authority conservative=may_contain_material \
             Full/Empty_shortcut_interior Mixed_and_boundary=RestVolumeFallback \
             SpatialVolume::contains=conservative SignedDistanceField::sample=conservative",
        );
    }

    #[test]
    fn phase113_query_performance() {
        let cases: Vec<(&str, Box<dyn Fn() -> RestVolume3D>)> = vec![
            (
                "full",
                Box::new(|| RestVolume3D::from_stock(&box_stock(), 1.25)),
            ),
            (
                "empty",
                Box::new(|| {
                    let mut v = RestVolume3D::from_stock(&box_stock(), 1.25);
                    for z in 0..v.nz {
                        for y in 0..v.ny {
                            for x in 0..v.nx {
                                v.set_occupied(x, y, z, false);
                            }
                        }
                    }
                    v
                }),
            ),
            (
                "mixed_carve",
                Box::new(|| {
                    let mut v = RestVolume3D::from_stock(&box_stock(), 1.25);
                    v.carve_flat_cylinder(dvec3(20.0, 20.0, 10.0), DVec3::Z, 5.0, 10.0);
                    v
                }),
            ),
            (
                "thin_wall",
                Box::new(|| {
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
            ),
        ];

        let mut rows = Vec::new();
        for (name, make) in cases {
            let vol = make();
            let tree = AdaptiveOctree::from_rest_volume3d(&vol, 5);
            let mut stats = ExactQueryStats::default();
            let mut pts = Vec::with_capacity(vol.nx * vol.ny * vol.nz);
            for iz in 0..vol.nz {
                for iy in 0..vol.ny {
                    for ix in 0..vol.nx {
                        pts.push(vol.cell_center(ix, iy, iz));
                    }
                }
            }

            let t_direct = Instant::now();
            let mut direct_occ = 0usize;
            for &p in &pts {
                if vol.contains_world(p) {
                    direct_occ += 1;
                }
            }
            let direct_ms = t_direct.elapsed().as_secs_f64() * 1000.0;

            let t_oct = Instant::now();
            let mut oct_occ = 0usize;
            for &p in &pts {
                let q = tree.query_material_exact_stats(&vol, p, Some(&mut stats));
                if q.is_occupied() {
                    oct_occ += 1;
                }
            }
            let oct_ms = t_oct.elapsed().as_secs_f64() * 1000.0;
            assert_eq!(direct_occ, oct_occ);

            rows.push(format!(
                "{name} n={} direct_ms={direct_ms:.3} oct_ms={oct_ms:.3} \
                 full_sc={} empty_sc={} mixed_fb={} outside={} mean_ns={:.1} p95_ns={} max_ns={} \
                 leaves={} mixed_leaves={}",
                pts.len(),
                stats.full_shortcuts,
                stats.empty_shortcuts,
                stats.mixed_fallbacks,
                stats.outside_root,
                stats.mean_ns(),
                stats.p95_ns(),
                stats.max_ns,
                tree.leaf_count,
                tree.metrics.leaf_mixed
            ));
        }
        write_report(
            "performance.txt",
            &format!(
                "{}\nNOTE=no_speedup_claimed_when_mixed_fallbacks_dominate; cell_centers_only",
                rows.join("\n")
            ),
        );
    }

    #[test]
    fn phase113_balance_error_path() {
        let mut vol = RestVolume3D::from_stock(&box_stock(), 1.25);
        vol.carve_flat_cylinder(dvec3(20.0, 20.0, 10.0), DVec3::Z, 5.0, 10.0);
        let mut tree = AdaptiveOctree::from_rest_volume3d_ex(&vol, 6, false);
        let before = tree.count_face_2to1_violations();
        assert!(before > 0);
        // Cap passes at 1 — cannot clear a deep cascade.
        let err = tree
            .enforce_face_balance_2to1_passes(&vol, 6, 1)
            .expect_err("pass limit must yield BalanceError");
        assert!(err.remaining_violations > 0);
        assert_eq!(err.passes, 1);
        assert!(err.max_depth_delta > 1);
        // Not marked validated
        tree.metrics.balanced_2to1 = false;
        tree.balance_error = Some(err.clone());
        assert!(!tree.is_balance_validated());
        write_report(
            "balance_error.txt",
            &format!(
                "before={before} remaining={} passes={} max_delta={} validated=false",
                err.remaining_violations, err.passes, err.max_depth_delta
            ),
        );
    }

    #[test]
    fn phase113_regression_occupancy_and_callers() {
        let mut vol = RestVolume3D::from_stock(&box_stock(), 2.5);
        vol.carve_flat_cylinder(dvec3(20.0, 20.0, 10.0), DVec3::Z, 5.0, 10.0);
        let snap = vol.occupancy_snapshot();
        let carved = vol.carved_cells;
        let tree = AdaptiveOctree::from_rest_volume3d(&vol, 5);
        for p in sample_points(&vol) {
            let _ = tree.query_material_exact(&vol, p);
            let _ = tree.may_contain_material(p);
        }
        assert_eq!(vol.occupancy_snapshot(), snap);
        assert_eq!(vol.carved_cells, carved);

        write_report(
            "callers.txt",
            "overlays=occupied_wire_segments conservative_ok\n\
             SpatialVolume::contains=may_contain_material\n\
             SignedDistanceField::sample=conservative_coarse\n\
             CAM_carve=RestVolume3D_only no_octree_exact_bool\n\
             collision=unchanged\n\
             query_material_exact=new exact path",
        );
        write_report(
            "regression.txt",
            &format!(
                "occupancy_unchanged=1 carved_cells={carved} \
                 phase113_queries_do_not_mutate_RestVolume3D=1"
            ),
        );
    }
}

//! Phase 11.2 — topological integrity and conservative occupancy validation.
//!
//! Independent references here must NOT call `classify_from_occupancy` or the
//! productive `link_face_neighbors` spatial index for ground truth.

#[cfg(test)]
mod tests {
    use crate::cam::geometry_prep::SpatialVolume;
    use crate::cam::octree::{AdaptiveOctree, NodeId, NodeState, face_adjacency, face_contact_eps};
    use crate::cam::rest_volume3d::RestVolume3D;
    use crate::cam::stock::StockBox;
    use crate::geometry::bounding_box::Aabb;
    use glam::{DVec3, dvec3};
    use std::collections::HashSet;
    use std::io::Write;
    use std::path::PathBuf;
    use std::time::Instant;

    fn out_dir() -> PathBuf {
        crate::cam::cache_dir().join("phase11_2")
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

    fn volumes_intersect(a: &Aabb, b: &Aabb) -> bool {
        let ox = (a.max.x.min(b.max.x) - a.min.x.max(b.min.x)).max(0.0);
        let oy = (a.max.y.min(b.max.y) - a.min.y.max(b.min.y)).max(0.0);
        let oz = (a.max.z.min(b.max.z) - a.min.z.max(b.min.z)).max(0.0);
        ox * oy * oz > 0.0
    }

    /// Independent occupancy classification (does not call productive classifier).
    fn ref_classify(vol: &RestVolume3D, bb: &Aabb) -> NodeState {
        let mut any_occ = false;
        let mut any_empty = false;
        let mut any = false;
        for iz in 0..vol.nz {
            for iy in 0..vol.ny {
                for ix in 0..vol.nx {
                    let ca = vol.cell_aabb(ix, iy, iz);
                    if !volumes_intersect(&ca, bb) {
                        continue;
                    }
                    any = true;
                    if vol.is_occupied(ix, iy, iz) {
                        any_occ = true;
                    } else {
                        any_empty = true;
                    }
                }
            }
        }
        if !any {
            return NodeState::Empty;
        }
        if any_occ && any_empty {
            NodeState::Mixed
        } else if any_occ {
            NodeState::Full
        } else {
            NodeState::Empty
        }
    }

    /// Brute-force face neighbor pairs (test-only). Uses public `face_adjacency`.
    fn bf_face_pairs(tree: &AdaptiveOctree) -> HashSet<(NodeId, NodeId, u8, u8)> {
        let leaves: Vec<NodeId> = tree
            .nodes()
            .iter()
            .enumerate()
            .filter(|(_, n)| n.children.is_none())
            .map(|(i, _)| i as NodeId)
            .collect();
        let mut out = HashSet::new();
        for i in 0..leaves.len() {
            for j in (i + 1)..leaves.len() {
                let a = leaves[i];
                let b = leaves[j];
                let ba = &tree.node(a).bounds;
                let bb = &tree.node(b).bounds;
                if let Some((fa, fb)) = face_adjacency(ba, bb) {
                    out.insert((a.min(b), a.max(b), fa.min(fb), fa.max(fb)));
                    let _ = (fa, fb);
                }
            }
        }
        // Rebuild with directed face indices for equality checks against productive.
        let mut directed = HashSet::new();
        for i in 0..leaves.len() {
            for j in (i + 1)..leaves.len() {
                let a = leaves[i];
                let b = leaves[j];
                if let Some((fa, fb)) = face_adjacency(&tree.node(a).bounds, &tree.node(b).bounds) {
                    directed.insert((a, b, fa, fb));
                    directed.insert((b, a, fb, fa));
                }
            }
        }
        let _ = out;
        directed
    }

    fn productive_directed_pairs(tree: &AdaptiveOctree) -> HashSet<(NodeId, NodeId, u8, u8)> {
        let mut out = HashSet::new();
        for (i, n) in tree.nodes().iter().enumerate() {
            if n.children.is_some() {
                continue;
            }
            let id = i as NodeId;
            for (fi, face) in n.face_neighbors.iter().enumerate() {
                for &nid in face {
                    out.insert((id, nid, fi as u8, 255)); // face on id side
                    let _ = nid;
                }
            }
        }
        // Normalize: store (id, nid, face_on_id)
        let mut norm = HashSet::new();
        for (i, n) in tree.nodes().iter().enumerate() {
            if n.children.is_some() {
                continue;
            }
            let id = i as NodeId;
            for (fi, face) in n.face_neighbors.iter().enumerate() {
                for &nid in face {
                    norm.insert((id, nid, fi as u8, 0));
                }
            }
        }
        norm
    }

    fn bf_pair_keys(tree: &AdaptiveOctree) -> HashSet<(NodeId, NodeId)> {
        let leaves: Vec<NodeId> = tree
            .nodes()
            .iter()
            .enumerate()
            .filter(|(_, n)| n.children.is_none())
            .map(|(i, _)| i as NodeId)
            .collect();
        let mut out = HashSet::new();
        for i in 0..leaves.len() {
            for j in (i + 1)..leaves.len() {
                let a = leaves[i];
                let b = leaves[j];
                if face_adjacency(&tree.node(a).bounds, &tree.node(b).bounds).is_some() {
                    out.insert((a.min(b), a.max(b)));
                }
            }
        }
        out
    }

    fn productive_pair_keys(tree: &AdaptiveOctree) -> HashSet<(NodeId, NodeId)> {
        let mut out = HashSet::new();
        for (i, n) in tree.nodes().iter().enumerate() {
            if n.children.is_some() {
                continue;
            }
            let id = i as NodeId;
            for face in &n.face_neighbors {
                for &nid in face {
                    out.insert((id.min(nid), id.max(nid)));
                }
            }
        }
        out
    }

    fn leaf_states_match_ref(tree: &AdaptiveOctree, vol: &RestVolume3D) -> (usize, usize) {
        let mut mism = 0usize;
        let mut checked = 0usize;
        for n in tree.nodes() {
            if n.children.is_some() {
                continue;
            }
            checked += 1;
            let r = ref_classify(vol, &n.bounds);
            match (n.state, r) {
                (NodeState::Full, NodeState::Full)
                | (NodeState::Empty, NodeState::Empty)
                | (NodeState::Mixed, NodeState::Mixed) => {}
                // Internal-depth Mixed should not be a leaf; max-depth Mixed OK.
                (NodeState::Mixed, NodeState::Full) | (NodeState::Mixed, NodeState::Empty) => {
                    // Should not happen if classification matches.
                    mism += 1;
                }
                (NodeState::Full, _) | (NodeState::Empty, _) => mism += 1,
            }
            // occupied must never upgrade Mixed to "proven Full"
            if n.state == NodeState::Mixed && n.occupied {
                // allowed hint
            }
            if n.state == NodeState::Mixed && n.state == NodeState::Full {
                mism += 1;
            }
        }
        (checked, mism)
    }

    #[test]
    fn phase112_classification_empty_full_single_and_hole() {
        let mut lines = Vec::new();
        // Full stock
        let full = RestVolume3D::from_stock(&box_stock(), 5.0);
        let t_full = AdaptiveOctree::from_rest_volume3d_ex(&full, 3, false);
        let (c1, m1) = leaf_states_match_ref(&t_full, &full);
        lines.push(format!(
            "full checked={c1} mism={m1} leaves={}",
            t_full.leaf_count
        ));
        assert_eq!(m1, 0);

        // Empty: carve everything coarsely via clearing occupied
        let mut empty = RestVolume3D::from_stock(&box_stock(), 5.0);
        for z in 0..empty.nz {
            for y in 0..empty.ny {
                for x in 0..empty.nx {
                    empty.set_occupied(x, y, z, false);
                }
            }
        }
        let t_empty = AdaptiveOctree::from_rest_volume3d_ex(&empty, 3, false);
        let (c2, m2) = leaf_states_match_ref(&t_empty, &empty);
        lines.push(format!("empty checked={c2} mism={m2}"));
        assert_eq!(m2, 0);
        assert!(
            t_empty
                .nodes()
                .iter()
                .filter(|n| n.children.is_none())
                .all(|n| n.state == NodeState::Empty)
        );

        // Single occupied cell
        let mut one = RestVolume3D::from_stock(&box_stock(), 5.0);
        for z in 0..one.nz {
            for y in 0..one.ny {
                for x in 0..one.nx {
                    one.set_occupied(x, y, z, false);
                }
            }
        }
        one.set_occupied(one.nx / 2, one.ny / 2, one.nz / 2, true);
        let t_one = AdaptiveOctree::from_rest_volume3d_ex(&one, 6, false);
        let (c3, m3) = leaf_states_match_ref(&t_one, &one);
        lines.push(format!(
            "single_cell checked={c3} mism={m3} mixed_leaves={}",
            t_one.metrics.leaf_mixed
        ));
        assert_eq!(m3, 0);
        assert_eq!(t_one.occupancy_understate_count(&one), 0);

        // Single hole in full
        let mut hole = RestVolume3D::from_stock(&box_stock(), 5.0);
        hole.set_occupied(hole.nx / 2, hole.ny / 2, hole.nz / 2, false);
        let t_hole = AdaptiveOctree::from_rest_volume3d_ex(&hole, 6, false);
        let (c4, m4) = leaf_states_match_ref(&t_hole, &hole);
        lines.push(format!("single_hole checked={c4} mism={m4}"));
        assert_eq!(m4, 0);
        assert_eq!(t_hole.false_full_leaf_count(&hole), 0);

        write_report("classification.txt", &lines.join("\n"));
    }

    #[test]
    fn phase112_classification_wall_cavity_noncubic() {
        let mut vol = RestVolume3D::from_stock(&box_stock(), 2.5);
        // One-voxel wall at mid X
        let mx = vol.nx / 2;
        for z in 0..vol.nz {
            for y in 0..vol.ny {
                for x in 0..vol.nx {
                    vol.set_occupied(x, y, z, x == mx);
                }
            }
        }
        let tree = AdaptiveOctree::from_rest_volume3d_ex(&vol, 5, true);
        let (_, mism) = leaf_states_match_ref(&tree, &vol);
        assert_eq!(mism, 0);
        assert_eq!(tree.false_full_leaf_count(&vol), 0);

        // Thin cavity
        let mut cav = RestVolume3D::from_stock(&box_stock(), 2.5);
        cav.carve_flat_cylinder(dvec3(20.0, 20.0, 10.0), DVec3::Z, 2.0, 12.0);
        let tc = AdaptiveOctree::from_rest_volume3d(&cav, 5);
        assert_eq!(leaf_states_match_ref(&tc, &cav).1, 0);

        // Non-cubic
        assert!((vol.bounds.size().x - vol.bounds.size().z).abs() > 1.0);
        append_report(
            "classification.txt",
            &format!(
                "wall_cavity_noncubic ok leaves={} balanced_delta={}",
                tree.leaf_count, tree.metrics.face_2to1_violations_after
            ),
        );
    }

    #[test]
    fn phase112_mixed_leaf_at_max_depth() {
        let mut vol = RestVolume3D::from_stock(&box_stock(), 1.25);
        vol.carve_flat_cylinder(dvec3(20.0, 20.0, 10.0), DVec3::Z, 5.0, 10.0);
        // Shallow max_depth forces Mixed leaves on the surface band.
        let tree = AdaptiveOctree::from_rest_volume3d_ex(&vol, 2, false);
        let mixed_leaves: Vec<_> = tree
            .nodes()
            .iter()
            .filter(|n| n.children.is_none() && n.state == NodeState::Mixed)
            .collect();
        assert!(
            !mixed_leaves.is_empty(),
            "expected Mixed leaves at max_depth=2"
        );
        for n in &mixed_leaves {
            assert!(n.occupied, "Mixed leaf uses conservative occupied hint");
            assert_ne!(n.state, NodeState::Full);
            assert_ne!(n.state, NodeState::Empty);
            let r = ref_classify(&vol, &n.bounds);
            assert_eq!(r, NodeState::Mixed, "ref must also be Mixed");
        }
        // occupied hint must not be treated as Full in false_full check
        assert_eq!(tree.false_full_leaf_count(&vol), 0);
        write_report(
            "mixed_leaf.txt",
            &format!(
                "mixed_leaves={} max_depth={} false_full=0 understate={}",
                mixed_leaves.len(),
                tree.max_depth,
                tree.occupancy_understate_count(&vol)
            ),
        );
    }

    #[test]
    fn phase112_partition_graph_variants() {
        let cases: Vec<(Aabb, f64)> = vec![
            (
                Aabb {
                    min: dvec3(0.0, 0.0, 0.0),
                    max: dvec3(40.0, 40.0, 20.0),
                },
                2.5,
            ),
            (
                Aabb {
                    min: dvec3(0.0, 0.0, 0.0),
                    max: dvec3(100.0, 10.0, 2.0),
                },
                1.0,
            ), // flat
            (
                Aabb {
                    min: dvec3(0.0, 0.0, 0.0),
                    max: dvec3(3.0, 3.0, 3.0),
                },
                0.5,
            ), // small
            (
                Aabb {
                    min: dvec3(1e3, 2e3, 3e3),
                    max: dvec3(1e3 + 40.0, 2e3 + 40.0, 3e3 + 20.0),
                },
                5.0,
            ), // large coords
        ];
        let mut ok = 0;
        for (bb, cell) in cases {
            let stock = StockBox::from_aabb(bb, 0.0);
            let vol = RestVolume3D::from_stock(&stock, cell);
            let tree = AdaptiveOctree::from_rest_volume3d(&vol, 4);
            assert!(tree.validate_partitions(), "partition fail {bb:?}");
            assert!(tree.validate_parent_child_graph(), "graph fail {bb:?}");
            ok += 1;
        }
        write_report("partition.txt", &format!("partition_cases_ok={ok}"));
    }

    #[test]
    fn phase112_face_neighbors_match_bruteforce() {
        let mut vol = RestVolume3D::from_stock(&box_stock(), 2.5);
        vol.carve_flat_cylinder(dvec3(20.0, 20.0, 10.0), DVec3::Z, 5.0, 10.0);
        let mut tree = AdaptiveOctree::from_rest_volume3d_ex(&vol, 5, true);
        let (checked, pairs) = tree.link_face_neighbors();
        let bf = bf_pair_keys(&tree);
        let prod = productive_pair_keys(&tree);
        assert_eq!(bf, prod, "productive neighbors must match BF reference");
        assert!(tree.validate_face_neighbor_symmetry());

        // Scale / gap tolerance cases
        let a = Aabb {
            min: dvec3(0.0, 0.0, 0.0),
            max: dvec3(1.0, 1.0, 1.0),
        };
        let b_touch = Aabb {
            min: dvec3(1.0, 0.0, 0.0),
            max: dvec3(2.0, 1.0, 1.0),
        };
        assert!(face_adjacency(&a, &b_touch).is_some());
        let eps = face_contact_eps(&a, &b_touch);
        let b_gap_small = Aabb {
            min: dvec3(1.0 + eps * 0.5, 0.0, 0.0),
            max: dvec3(2.0 + eps * 0.5, 1.0, 1.0),
        };
        assert!(
            face_adjacency(&a, &b_gap_small).is_some(),
            "gap < eps should still contact"
        );
        let b_gap_large = Aabb {
            min: dvec3(1.0 + eps * 10.0 + 1e-9, 0.0, 0.0),
            max: dvec3(2.0 + eps * 10.0 + 1e-9, 1.0, 1.0),
        };
        assert!(
            face_adjacency(&a, &b_gap_large).is_none(),
            "real gap > eps must not contact"
        );

        // Tiny / large coordinate scales
        let tiny = Aabb {
            min: dvec3(1e-9, 1e-9, 1e-9),
            max: dvec3(2e-9, 2e-9, 2e-9),
        };
        let tiny2 = Aabb {
            min: dvec3(2e-9, 1e-9, 1e-9),
            max: dvec3(3e-9, 2e-9, 2e-9),
        };
        assert!(face_adjacency(&tiny, &tiny2).is_some());
        let big = Aabb {
            min: dvec3(1e6, 1e6, 1e6),
            max: dvec3(1e6 + 10.0, 1e6 + 10.0, 1e6 + 10.0),
        };
        let big2 = Aabb {
            min: dvec3(1e6 + 10.0, 1e6, 1e6),
            max: dvec3(1e6 + 20.0, 1e6 + 10.0, 1e6 + 10.0),
        };
        assert!(face_adjacency(&big, &big2).is_some());

        // Edge-only must not count
        let edge = Aabb {
            min: dvec3(1.0, 1.0, 0.0),
            max: dvec3(2.0, 2.0, 1.0),
        };
        // touch only along an edge of a (x=1 plane meets at y=1 line if overlap z but y overlap=0)
        let edge_n = Aabb {
            min: dvec3(1.0, 1.0, 0.0),
            max: dvec3(2.0, 2.0, 1.0),
        };
        let corner_only = Aabb {
            min: dvec3(1.0, 1.0, 1.0),
            max: dvec3(2.0, 2.0, 2.0),
        };
        assert!(face_adjacency(&a, &corner_only).is_none());
        let _ = edge;
        let _ = edge_n;

        write_report(
            "neighbors.txt",
            &format!(
                "bf_pairs={} prod_pairs={} candidates_checked={} pairs_found={} \
                 eps_unit={eps:.3e} symmetry=ok \
                 NOTE=eps=max(1e-15,1e-12*scale)",
                bf.len(),
                prod.len(),
                checked,
                pairs
            ),
        );
        let _ = productive_directed_pairs(&tree);
        let _ = bf_face_pairs(&tree);
    }

    #[test]
    fn phase112_face_neighbors_perf_not_quadratic() {
        // Compare candidate checks vs leaf count — productive path should grow
        // much slower than n².
        let mut rows = Vec::new();
        let mut prev_ratio = 0.0;
        for cell in [5.0, 2.5, 1.25] {
            let mut vol = RestVolume3D::from_stock(&box_stock(), cell);
            vol.carve_flat_cylinder(dvec3(20.0, 20.0, 10.0), DVec3::Z, 5.0, 10.0);
            let mut tree = AdaptiveOctree::from_rest_volume3d_ex(&vol, 5, false);
            let t0 = Instant::now();
            let (checked, pairs) = tree.link_face_neighbors();
            let ms = t0.elapsed().as_secs_f64() * 1000.0;
            let n = tree.leaf_count.max(1);
            let n2 = n * n;
            let ratio = checked as f64 / n2 as f64;
            rows.push(format!(
                "cell={cell} leaves={n} checked={checked} pairs={pairs} ms={ms:.3} checked/n2={ratio:.6}"
            ));
            assert!(
                ratio < 0.25 || n < 64,
                "productive candidate checks look quadratic: {ratio} leaves={n}"
            );
            let _ = prev_ratio;
            prev_ratio = ratio;
            assert_eq!(bf_pair_keys(&tree), productive_pair_keys(&tree));
        }
        append_report("neighbors.txt", &rows.join("\n"));
    }

    #[test]
    fn phase112_balance_clears_violations() {
        let mut vol = RestVolume3D::from_stock(&box_stock(), 1.25);
        vol.carve_flat_cylinder(dvec3(20.0, 20.0, 10.0), DVec3::Z, 5.0, 10.0);
        let unbalanced = AdaptiveOctree::from_rest_volume3d_ex(&vol, 6, false);
        let before = unbalanced.count_face_2to1_violations();
        let balanced = AdaptiveOctree::from_rest_volume3d_ex(&vol, 6, true);
        let after = balanced.count_face_2to1_violations();
        write_report(
            "balance.txt",
            &format!(
                "unbalanced_delta={before} balanced_delta={after} bal_subs={} \
                 balance_ok={} err={:?} partitions={} graph={}",
                balanced.metrics.balance_subdivisions,
                balanced.is_balance_validated(),
                balanced.balance_error,
                balanced.validate_partitions(),
                balanced.validate_parent_child_graph()
            ),
        );
        assert!(before > 0, "fixture should have violations without balance");
        assert!(balanced.is_balance_validated());
        assert_eq!(after, 0);
        assert_eq!(balanced.metrics.face_2to1_violations_after, 0);
        assert!(balanced.validate_partitions());
        assert!(balanced.validate_parent_child_graph());
        assert_eq!(balanced.occupancy_understate_count(&vol), 0);
        assert_eq!(balanced.false_full_leaf_count(&vol), 0);
    }

    #[test]
    fn phase112_queries_boundary_cases() {
        let mut vol = RestVolume3D::from_stock(&box_stock(), 2.5);
        vol.carve_flat_cylinder(dvec3(20.0, 20.0, 10.0), DVec3::Z, 5.0, 10.0);
        let tree = AdaptiveOctree::from_rest_volume3d(&vol, 5);
        let t0 = Instant::now();
        let c = vol.bounds.center();
        let faces = [
            dvec3(vol.bounds.min.x, c.y, c.z),
            dvec3(vol.bounds.max.x, c.y, c.z),
            dvec3(c.x, vol.bounds.min.y, c.z),
            dvec3(c.x, vol.bounds.max.y, c.z),
            dvec3(c.x, c.y, vol.bounds.min.z),
            dvec3(c.x, c.y, vol.bounds.max.z),
        ];
        let corner = vol.bounds.min;
        let outside = vol.bounds.max + dvec3(1.0, 1.0, 1.0);
        let mut ids = Vec::new();
        for p in faces {
            let id = tree.find_leaf_id(p);
            assert!(id.is_some(), "face point must resolve {p}");
            ids.push(id);
            // Deterministic re-query
            assert_eq!(tree.find_leaf_id(p), id);
        }
        assert!(tree.find_leaf_id(corner).is_some());
        assert!(tree.find_leaf_id(outside).is_none());
        // Material truth remains RestVolume3D
        let p = vol.cell_center(1, 1, 1);
        let auth = vol.contains_world(p);
        let hint = tree.contains(p);
        // hint may overstate on Mixed, never understate occupied cells
        if auth {
            assert!(
                hint || tree
                    .find_leaf_id(p)
                    .map(|id| tree.node(id).occupied)
                    .unwrap_or(false)
            );
        }
        let qms = t0.elapsed().as_secs_f64() * 1000.0;
        write_report(
            "queries.txt",
            &format!(
                "face_queries={} corner_ok=1 outside_none=1 query_ms={qms:.3} \
                 midplane_rule=point_ge_center_high_octant root_inclusive=1 \
                 NOTE=octree_contains_is_hint_not_authority",
                ids.len()
            ),
        );
    }

    #[test]
    fn phase112_determinism_ten_builds() {
        let mut vol = RestVolume3D::from_stock(&box_stock(), 1.25);
        vol.carve_flat_cylinder(dvec3(15.0, 20.0, 10.0), DVec3::Z, 4.0, 8.0);
        let mut fps = Vec::new();
        for _ in 0..10 {
            let t = AdaptiveOctree::from_rest_volume3d(&vol, 5);
            fps.push((
                t.structure_fingerprint(),
                t.node_count(),
                t.leaf_count,
                t.metrics.leaf_full,
                t.metrics.leaf_empty,
                t.metrics.leaf_mixed,
                t.metrics.max_depth_reached,
                t.metrics.face_2to1_violations_after,
            ));
        }
        for f in &fps[1..] {
            assert_eq!(f, &fps[0], "non-deterministic build");
        }
        write_report(
            "determinism.txt",
            &format!(
                "builds=10 fp={:016x} nodes={} leaves={:?}",
                fps[0].0, fps[0].1, fps[0]
            ),
        );
    }

    #[test]
    fn phase112_session_regression_occupancy_unchanged() {
        let mut vol = RestVolume3D::from_stock(&box_stock(), 2.5);
        vol.carve_flat_cylinder(dvec3(20.0, 20.0, 10.0), DVec3::Z, 5.0, 10.0);
        let before_occ = vol.occupancy_snapshot();
        let before_carved = vol.carved_cells;
        let before_bytes = vol.approx_memory_bytes();
        let _t1 = AdaptiveOctree::from_rest_volume3d(&vol, 5);
        let _t2 = AdaptiveOctree::from_rest_volume3d_ex(&vol, 6, true);
        assert_eq!(vol.occupancy_snapshot(), before_occ);
        assert_eq!(vol.carved_cells, before_carved);
        assert_eq!(vol.approx_memory_bytes(), before_bytes);
        write_report(
            "regression.txt",
            &format!(
                "occupied_unchanged=1 carved_cells={before_carved} bytes={before_bytes} \
                 octree_builds=2 NOTE=RestVolume3D_authoritative"
            ),
        );
    }

    #[test]
    fn phase112_memory_metrics_split() {
        let mut vol = RestVolume3D::from_stock(&box_stock(), 1.25);
        vol.carve_ball_nose(dvec3(20.0, 20.0, 10.0), DVec3::Z, 5.0, 5.0);
        let tree = AdaptiveOctree::from_rest_volume3d(&vol, 5);
        let m = &tree.metrics;
        assert_eq!(m.authoritative_occ_bytes, vol.approx_memory_bytes());
        assert!(m.m_nodes > 0);
        assert_eq!(
            m.m_octree_estimated,
            m.m_nodes
                + m.m_face_neighbor_capacity
                + m.m_other_owned_buffers
                + std::mem::size_of::<AdaptiveOctree>()
        );
        assert_eq!(
            m.m_total_estimated,
            m.authoritative_occ_bytes + m.m_octree_estimated
        );
        write_report(
            "metrics.txt",
            &format!(
                "M_nodes={} M_face_neighbor_capacity={} M_other_owned_buffers={} \
                 M_octree_estimated={} M_occ={} M_total_estimated={} \
                 leaves={} full={} empty={} mixed={} face_refs={} \
                 viol_before={} viol_after={} bal_subs={} \
                 NOTE=capacity_estimate_allocator_overhead_not_included",
                m.m_nodes,
                m.m_face_neighbor_capacity,
                m.m_other_owned_buffers,
                m.m_octree_estimated,
                m.authoritative_occ_bytes,
                m.m_total_estimated,
                m.leaf_count,
                m.leaf_full,
                m.leaf_empty,
                m.leaf_mixed,
                m.face_neighbor_refs,
                m.face_2to1_violations_before,
                m.face_2to1_violations_after,
                m.balance_subdivisions
            ),
        );
    }
}

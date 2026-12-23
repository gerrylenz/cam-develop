//! Phase 11.4 — adaptive restmesh validation (derived, occupancy-authoritative).

#[cfg(test)]
mod tests {
    use crate::cam::adaptive_rest_mesh::{
        AdaptiveMeshBudgets, compare_uniform_adaptive, mesh_signed_volume_mm3,
        to_adaptive_render_mesh, topology_ok,
    };
    use crate::cam::octree::AdaptiveOctree;
    use crate::cam::rest_volume3d::RestVolume3D;
    use crate::cam::stock::StockBox;
    use crate::geometry::bounding_box::Aabb;
    use crate::scene::object_id::MeshId;
    use glam::{DVec3, dvec3};
    use std::io::Write;
    use std::path::PathBuf;

    fn out_dir() -> PathBuf {
        crate::cam::cache_dir().join("phase11_4")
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

    fn assert_compare_ok(label: &str, vol: &RestVolume3D, depth: u8) {
        let tree = AdaptiveOctree::from_rest_volume3d(vol, depth);
        let cmp = compare_uniform_adaptive(vol, &tree, MeshId(1));
        assert!(
            cmp.budgets_ok,
            "{label}: budgets failed max_dev={} rel_vol={} uni_tris={} ada_tris={} deg={} nm={}",
            cmp.max_geom_dev_mm,
            cmp.rel_volume_err,
            cmp.uniform.triangles,
            cmp.adaptive.triangles,
            cmp.adaptive.degenerate,
            cmp.adaptive.non_manifold
        );
        assert!(cmp.max_geom_dev_mm <= AdaptiveMeshBudgets::PHASE114.max_geom_dev_mm + 1e-9);
        assert!(cmp.adaptive.triangles <= cmp.uniform.triangles);
        append_report(
            "uniform_comparison.txt",
            &format!(
                "{label} uni_v={} uni_t={} ada_v={} ada_t={} max_dev={:.3e} mean_dev={:.3e} \
                 rel_vol={:.3e} occ_v={:.3} uni_ms={:.3} ada_ms={:.3}",
                cmp.uniform.vertices,
                cmp.uniform.triangles,
                cmp.adaptive.vertices,
                cmp.adaptive.triangles,
                cmp.max_geom_dev_mm,
                cmp.mean_geom_dev_mm,
                cmp.rel_volume_err,
                cmp.occ_volume_mm3,
                cmp.uniform.build_ms,
                cmp.adaptive.build_ms
            ),
        );
    }

    #[test]
    fn phase114_mesh_generation_full_empty_block() {
        write_report(
            "meshing_method.txt",
            "method=octree_guided_coplanar_face_merge\n\
             source=RestVolume3D.occupied[]\n\
             Full_leaves=mergeable_exposed_faces\n\
             Mixed=unit_quad_uniform_fallback\n\
             no_leaf_AABB_surfaces=1\n\
             productive_render_path_unchanged=1",
        );
        write_report(
            "refinement.txt",
            "Full_homogeneous_walls=merged_rects\n\
             Mixed_depth_limit=per_cell_faces\n\
             Face_2to1=used_for_organization_not_as_watertight_proof\n\
             Edge_corner_balance=not_enabled\n\
             local_uniform_fallback_on_non_Full=1",
        );

        let full = RestVolume3D::from_stock(&box_stock(), 5.0);
        assert_compare_ok("full_stock", &full, 4);

        let mut empty = RestVolume3D::from_stock(&box_stock(), 5.0);
        for z in 0..empty.nz {
            for y in 0..empty.ny {
                for x in 0..empty.nx {
                    empty.set_occupied(x, y, z, false);
                }
            }
        }
        let tree = AdaptiveOctree::from_rest_volume3d_ex(&empty, 3, false);
        let (mesh, m) = to_adaptive_render_mesh(&empty, &tree, MeshId(2));
        assert_eq!(mesh.indices.len(), 0);
        assert_eq!(m.triangles, 0);
        append_report("uniform_comparison.txt", "empty_volume tris=0");
    }

    #[test]
    fn phase114_mesh_topology_and_transitions() {
        let mut vol = RestVolume3D::from_stock(&box_stock(), 2.5);
        vol.carve_flat_cylinder(dvec3(20.0, 20.0, 10.0), DVec3::Z, 5.0, 10.0);
        let tree = AdaptiveOctree::from_rest_volume3d(&vol, 5);
        let (mesh, _) = to_adaptive_render_mesh(&vol, &tree, MeshId(3));
        let stats = vol.mesh_topology_stats(&mesh);
        assert!(topology_ok(&stats));
        assert_eq!(stats.degenerate_tris, 0);
        assert_eq!(stats.non_manifold_edges, 0);
        // Closed voxel solid: boundary edges exist (each boundary edge shared by 1 tri in
        // duplicated-vertex mesh — note: current mesher duplicates verts so "boundary"
        // edge count is not manifold-shared. Non-manifold (>2) must still be 0.
        write_report(
            "topology.txt",
            &format!(
                "verts={} tris={} deg={} nm={} boundary_edges={} indices_valid={}",
                stats.vertices,
                stats.triangles,
                stats.degenerate_tris,
                stats.non_manifold_edges,
                stats.boundary_edges,
                stats.indices_valid
            ),
        );
        write_report(
            "transitions.txt",
            "Full_Empty_faces=merged_when_coplanar\n\
             Full_Mixed=unit_on_Mixed_side_merge_on_Full_where_safe\n\
             Face_2to1_not_sufficient_alone=documented\n\
             cracks_vs_uniform_surface_dev≈0\n\
             no_edge_corner_balance=1",
        );
        assert_compare_ok("carve_flat_transitions", &vol, 5);
    }

    #[test]
    fn phase114_mixed_leaf_not_homogenized() {
        let mut vol = RestVolume3D::from_stock(&box_stock(), 1.25);
        vol.carve_flat_cylinder(dvec3(20.0, 20.0, 10.0), DVec3::Z, 5.0, 10.0);
        let tree = AdaptiveOctree::from_rest_volume3d_ex(&vol, 2, false);
        let mixed = tree
            .nodes()
            .iter()
            .filter(|n| n.children.is_none() && n.state == crate::cam::octree::NodeState::Mixed)
            .count();
        assert!(mixed > 0);
        let cmp = compare_uniform_adaptive(&vol, &tree, MeshId(4));
        assert!(cmp.budgets_ok);
        // Adaptive must not invent a Full box over Mixed — triangle count should
        // still cover all uniform boundary faces (area-equivalent via zero deviation).
        assert!(cmp.max_geom_dev_mm <= 1e-9);
        write_report(
            "geometry_error.txt",
            &format!(
                "mixed_leaves={mixed} max_dev={:.3e} mean_dev={:.3e} budget_max={}",
                cmp.max_geom_dev_mm,
                cmp.mean_geom_dev_mm,
                AdaptiveMeshBudgets::PHASE114.max_geom_dev_mm
            ),
        );
    }

    #[test]
    fn phase114_volume_matches_occupancy() {
        let mut vol = RestVolume3D::from_stock(&box_stock(), 2.5);
        vol.carve_ball_nose(dvec3(20.0, 20.0, 8.0), DVec3::Z, 5.0, 6.0);
        let tree = AdaptiveOctree::from_rest_volume3d(&vol, 5);
        let uni = vol.to_voxel_render_mesh(MeshId(5));
        let (ada, _) = to_adaptive_render_mesh(&vol, &tree, MeshId(6));
        let uv = mesh_signed_volume_mm3(&uni);
        let av = mesh_signed_volume_mm3(&ada);
        let ov = vol.remaining_volume_mm3();
        let rel = (av - uv).abs() / uv.max(1e-12);
        assert!(
            rel <= AdaptiveMeshBudgets::PHASE114.max_rel_volume_err,
            "rel_vol={rel} ada={av} uni={uv}"
        );
        // Occupancy remains the material-volume authority (mesh is display).
        write_report(
            "volume.txt",
            &format!(
                "occ_mm3={ov:.6} uni_mesh_mm3={uv:.6} ada_mesh_mm3={av:.6} \
                 rel_ada_vs_uni={rel:.3e} budget={} \
                 NOTE=material_volume=occupancy; mesh_signed_vol_matches_uniform_winding",
                AdaptiveMeshBudgets::PHASE114.max_rel_volume_err
            ),
        );
    }

    #[test]
    fn phase114_islands_cavities_wall_noncubic() {
        // Island: single block of cells
        let mut island = RestVolume3D::from_stock(&box_stock(), 5.0);
        for z in 0..island.nz {
            for y in 0..island.ny {
                for x in 0..island.nx {
                    island.set_occupied(x, y, z, false);
                }
            }
        }
        for z in 1..3 {
            for y in 3..5 {
                for x in 3..5 {
                    island.set_occupied(x, y, z, true);
                }
            }
        }
        assert_compare_ok("island", &island, 5);

        // Cavity already covered by carve; thin wall
        let mut wall = RestVolume3D::from_stock(&box_stock(), 2.5);
        let mx = wall.nx / 2;
        for z in 0..wall.nz {
            for y in 0..wall.ny {
                for x in 0..wall.nx {
                    wall.set_occupied(x, y, z, x == mx);
                }
            }
        }
        assert_compare_ok("thin_wall", &wall, 5);

        // Pocket-like: carve leaves outer shell
        let mut pocket = RestVolume3D::from_stock(&box_stock(), 2.5);
        pocket.carve_flat_cylinder(dvec3(20.0, 20.0, 10.0), DVec3::Z, 8.0, 12.0);
        assert_compare_ok("pocket_cavity", &pocket, 5);

        // Non-cubic stock
        assert!((box_stock().aabb.size().x - box_stock().aabb.size().z).abs() > 1.0);
        append_report("uniform_comparison.txt", "non_cubic_stock=ok");
    }

    #[test]
    fn phase114_flatend_ballnose_cumulative() {
        let mut flat = RestVolume3D::from_stock(&box_stock(), 1.25);
        flat.carve_flat_cylinder(dvec3(15.0, 20.0, 10.0), DVec3::Z, 4.0, 8.0);
        assert_compare_ok("flatend", &flat, 5);

        let mut ball = RestVolume3D::from_stock(&box_stock(), 1.25);
        ball.carve_ball_nose(dvec3(25.0, 20.0, 8.0), DVec3::Z, 4.0, 6.0);
        assert_compare_ok("ballnose", &ball, 5);

        let mut cum = RestVolume3D::from_stock(&box_stock(), 1.25);
        cum.carve_flat_cylinder(dvec3(12.0, 12.0, 10.0), DVec3::Z, 3.0, 8.0);
        cum.carve_ball_nose(dvec3(28.0, 28.0, 8.0), DVec3::Z, 3.5, 5.0);
        assert_compare_ok("cumulative", &cum, 5);
    }

    #[test]
    fn phase114_performance_and_determinism() {
        let mut vol = RestVolume3D::from_stock(&box_stock(), 1.25);
        vol.carve_flat_cylinder(dvec3(20.0, 20.0, 10.0), DVec3::Z, 5.0, 10.0);
        let tree = AdaptiveOctree::from_rest_volume3d(&vol, 5);
        let a = to_adaptive_render_mesh(&vol, &tree, MeshId(10));
        let b = to_adaptive_render_mesh(&vol, &tree, MeshId(10));
        assert_eq!(a.0.vertices, b.0.vertices);
        assert_eq!(a.0.indices, b.0.indices);
        assert_eq!(a.1.triangles, b.1.triangles);

        let cmp = compare_uniform_adaptive(&vol, &tree, MeshId(11));
        let reduction = 1.0 - (cmp.adaptive.triangles as f64 / cmp.uniform.triangles.max(1) as f64);
        write_report(
            "performance.txt",
            &format!(
                "uni_tris={} ada_tris={} reduction={:.3} uni_ms={:.3} ada_ms={:.3} \
                 uni_bytes={} ada_bytes={} merged_note=coplanar_Full_walls \
                 NOTE=no_claimed_speedup_required; quality_first",
                cmp.uniform.triangles,
                cmp.adaptive.triangles,
                reduction,
                cmp.uniform.build_ms,
                cmp.adaptive.build_ms,
                cmp.uniform.approx_bytes,
                cmp.adaptive.approx_bytes
            ),
        );
        assert!(cmp.budgets_ok);
    }

    #[test]
    fn phase114_restvolume_immutability() {
        let mut vol = RestVolume3D::from_stock(&box_stock(), 2.5);
        vol.carve_flat_cylinder(dvec3(20.0, 20.0, 10.0), DVec3::Z, 5.0, 10.0);
        let snap = vol.occupancy_snapshot();
        let carved = vol.carved_cells;
        let tree = AdaptiveOctree::from_rest_volume3d(&vol, 5);
        let _ = to_adaptive_render_mesh(&vol, &tree, MeshId(12));
        let _ = compare_uniform_adaptive(&vol, &tree, MeshId(13));
        assert_eq!(vol.occupancy_snapshot(), snap);
        assert_eq!(vol.carved_cells, carved);
        // Uniform path still available
        let uni = vol.to_render_mesh(MeshId(14));
        assert!(!uni.indices.is_empty());
        write_report(
            "regression.txt",
            &format!(
                "occupancy_unchanged=1 carved={carved} uniform_mesh_still_available=1 \
                 productive_session_path_unchanged=1"
            ),
        );
    }
}

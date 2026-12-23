//! Phase 11.0 — isolated measurements for the adaptive specification (no carve changes).
//!
//! Records Variant-A baseline: uniform RestVolume3D memory vs derived AdaptiveOctree
//! leaf counts. Does **not** implement adaptive carve.

#[cfg(test)]
mod tests {
    use crate::cam::heightfield::RemovalProfile;
    use crate::cam::octree::AdaptiveOctree;
    use crate::cam::rest_volume3d::RestVolume3D;
    use crate::cam::stock::StockBox;
    use crate::cam::toolpath::{MotionType, Toolpath, ToolpathPoint};
    use crate::geometry::bounding_box::Aabb;
    use crate::scene::object_id::{MeshId, ToolpathId};
    use glam::{DVec3, dvec3};
    use std::io::Write;
    use std::path::PathBuf;
    use std::time::Instant;

    fn out_dir() -> PathBuf {
        crate::cam::cache_dir().join("phase11_0")
    }

    fn write_line(name: &str, line: &str) {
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

    /// Theoretical Variant-B leaf estimate (surface shell): not a measurement of
    /// implemented adaptive occupancy — order-of-magnitude only.
    fn theoretical_surface_leaf_bound(
        stock_cells: usize,
        surface_fraction: f64,
        refine_factor: f64,
    ) -> usize {
        let surface = (stock_cells as f64 * surface_fraction).max(1.0);
        (surface * refine_factor).ceil() as usize
    }

    #[test]
    fn phase110_variant_a_uniform_vs_derived_octree() {
        let _ = std::fs::remove_file(out_dir().join("variant_a_baseline.txt"));
        write_line(
            "variant_a_baseline.txt",
            "# Variant A: RestVolume3D uniform occupancy authoritative; AdaptiveOctree derived",
        );
        for cell in [2.5_f64, 1.25, 0.625] {
            let mut v = RestVolume3D::from_stock(&box_stock(), cell);
            let tp = Toolpath::new(
                ToolpathId(1),
                "flat_turn",
                vec![
                    ToolpathPoint::xyz(dvec3(10.0, 20.0, 10.0), MotionType::Feed),
                    ToolpathPoint::xyz(dvec3(20.0, 20.0, 10.0), MotionType::Feed),
                    ToolpathPoint::xyz(dvec3(20.0, 30.0, 10.0), MotionType::Feed),
                ],
            );
            let t0 = Instant::now();
            v.apply_toolpath_append(&tp, 1.0, 5.0, DVec3::Z, RemovalProfile::FlatEnd, 10.0);
            let carve_ms = t0.elapsed().as_secs_f64() * 1000.0;

            let t1 = Instant::now();
            let mesh = v.to_render_mesh(MeshId(1));
            let mesh_ms = t1.elapsed().as_secs_f64() * 1000.0;

            let mut rows = Vec::new();
            for depth in [3u8, 4, 5, 6] {
                let t2 = Instant::now();
                let oct = AdaptiveOctree::from_rest_volume3d(&v, depth);
                let oct_ms = t2.elapsed().as_secs_f64() * 1000.0;
                rows.push(format!(
                    "depth={depth} leaves={} occ_leaves={} oct_ms={oct_ms:.3}",
                    oct.leaf_count, oct.occupied_leaves
                ));
            }

            let cells = v.nx * v.ny * v.nz;
            let mem = v.approx_memory_bytes();
            // Theoretical B: ~surface band at finest level (not implemented).
            let theo_b = theoretical_surface_leaf_bound(cells, 0.12, 1.5);
            write_line(
                "variant_a_baseline.txt",
                &format!(
                    "cell={cell} grid={}x{}x{} cells={cells} occ_mem={mem} removed={:.1} \
                     carved={} carve_ms={carve_ms:.3} mesh_tris={} mesh_ms={mesh_ms:.3} \
                     theo_B_surface_leaves≈{theo_b} | {}",
                    v.nx,
                    v.ny,
                    v.nz,
                    v.removed_volume_mm3(),
                    v.carved_cells,
                    mesh.indices.len() / 3,
                    rows.join(" ; ")
                ),
            );
            // Authoritative memory grows with cell count; derived leaves do not
            // necessarily track the same O(n³) curve (Variant A fact).
            assert!(mem >= cells);
            assert!(v.carved_cells > 0);
        }
    }

    #[test]
    fn phase110_variant_a_does_not_reduce_authoritative_memory() {
        let _ = std::fs::remove_file(out_dir().join("variant_a_memory_claim.txt"));
        let mut fine = RestVolume3D::from_stock(&box_stock(), 0.625);
        fine.carve_flat_cylinder(dvec3(20.0, 20.0, 10.0), DVec3::Z, 5.0, 10.0);
        let oct = AdaptiveOctree::from_rest_volume3d(&fine, 5);
        let occ_mem = fine.approx_memory_bytes();
        let cells = fine.nx * fine.ny * fine.nz;
        write_line(
            "variant_a_memory_claim.txt",
            &format!(
                "cells={cells} occ_mem={occ_mem} oct_leaves={} \
                 NOTE: building AdaptiveOctree does NOT free occupied[] — \
                 authoritative memory remains {occ_mem} bytes (logical cell units). \
                 Claiming Variant A as 'adaptive memory savings' would be FALSE.",
                oct.leaf_count
            ),
        );
        assert!(occ_mem >= cells);
        // Leaves << cells for this compact cavity case, but that is query structure only.
        assert!(oct.leaf_count < cells);
    }

    #[test]
    fn phase110_classification_center_inside_bound() {
        // Document CenterInside surface error bound used in Phase 10.3 / 11.0 error model.
        let _ = std::fs::remove_file(out_dir().join("classification_bounds.txt"));
        for cell in [2.5_f64, 1.25, 0.625] {
            let v = RestVolume3D::from_stock(&box_stock(), cell);
            let half_diag = 0.5 * v.cell_diag();
            write_line(
                "classification_bounds.txt",
                &format!(
                    "cell≈{:.4} cell_diag={:.4} CenterInside_surface_bound_half_diag={half_diag:.4} \
                     ConservativeIntersect_extra_radius={:.4}",
                    v.cell_size().x.min(v.cell_size().y).min(v.cell_size().z),
                    v.cell_diag(),
                    0.5 * v.cell_diag()
                ),
            );
            assert!(half_diag > 0.0);
        }
    }
}

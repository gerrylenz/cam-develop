//! U4 — FlatEnd cutting body: from the tool tip along +axis (approach, toward
//! the shank) up to the flute length. Material below the tip is never removed.
//! CenterInside: a cell is cleared ⇔ its centre lies in the cutting body.

#[cfg(test)]
mod tests {
    use crate::cad::kernel::OcctKernel;
    use crate::cad::step_importer::StepImporter;
    use crate::cam::engine::CamEngine;
    use crate::cam::heightfield::RemovalProfile;
    use crate::cam::reference::point_in_flat_end;
    use crate::cam::rest_volume3d::RestVolume3D;
    use crate::cam::session::CamSession;
    use crate::cam::stock::StockBox;
    use crate::cam::toolpath::MotionType;
    use crate::geometry::bounding_box::Aabb;
    use glam::{DVec3, dvec3};
    use std::path::PathBuf;

    fn stock() -> StockBox {
        StockBox::from_aabb(
            Aabb {
                min: dvec3(0.0, 0.0, 0.0),
                max: dvec3(40.0, 40.0, 20.0),
            },
            0.0,
        )
    }

    /// Every virgin cell: cleared ⇔ centre inside the FlatEnd body.
    fn assert_exact_body(v: &RestVolume3D, tip: DVec3, axis: DVec3, r: f64, flute: f64) -> usize {
        let mut cleared = 0usize;
        for iz in 0..v.nz {
            for iy in 0..v.ny {
                for ix in 0..v.nx {
                    let c = v.cell_center(ix, iy, iz);
                    let inside = point_in_flat_end(c, tip, axis, r, flute);
                    assert_eq!(
                        !v.is_occupied(ix, iy, iz),
                        inside,
                        "cell centre {c:?}: cleared must equal 'in body'"
                    );
                    if inside {
                        cleared += 1;
                        // In the body ⇒ on or above the tip along the axis.
                        assert!((c - tip).dot(axis.normalize()) >= -1e-9);
                    }
                }
            }
        }
        cleared
    }

    #[test]
    fn u4_flatend_body_is_above_the_tip_and_nothing_else_is_cut() {
        let mut v = RestVolume3D::from_stock(&stock(), 1.25);
        let tip = dvec3(20.0, 20.0, 10.0);
        v.carve_flat_cylinder(tip, DVec3::Z, 5.0, 6.0);
        let n = assert_exact_body(&v, tip, DVec3::Z, 5.0, 6.0);
        assert!(n > 0);
        assert_eq!(n, v.virgin_occupied_count() - v.occupied_count());
    }

    #[test]
    fn u4_tip_on_the_floor_keeps_everything_below() {
        // Tip exactly on a floor at z = 10 (a cell-face plane on 1.25 mm cells).
        let mut v = RestVolume3D::from_stock(&stock(), 1.25);
        let tip = dvec3(20.0, 20.0, 10.0);
        v.carve_flat_cylinder(tip, DVec3::Z, 8.0, 30.0);
        for iz in 0..v.nz {
            for iy in 0..v.ny {
                for ix in 0..v.nx {
                    let c = v.cell_center(ix, iy, iz);
                    if c.z < 10.0 {
                        assert!(v.is_occupied(ix, iy, iz), "below floor cut at {c:?}");
                    }
                }
            }
        }
        // Above the floor inside the radius everything up to the stock top is cut.
        let (ix, iy, iz) = v.world_to_cell(dvec3(20.0, 20.0, 19.5)).unwrap();
        assert!(!v.is_occupied(ix, iy, iz));
    }

    #[test]
    fn u4_tilted_axis_cuts_along_plus_axis_only() {
        let axis = dvec3(0.0, 0.6, 0.8);
        let tip = dvec3(20.0, 15.0, 8.0);
        let mut v = RestVolume3D::from_stock(&stock(), 1.0);
        v.carve_flat_cylinder(tip, axis, 4.0, 8.0);
        assert!(assert_exact_body(&v, tip, axis, 4.0, 8.0) > 0);
        let up = v.world_to_cell(tip + axis * 3.0).unwrap();
        assert!(
            !v.is_occupied(up.0, up.1, up.2),
            "+axis inside flute is cut"
        );
        let down = v.world_to_cell(tip - axis * 3.0).unwrap();
        assert!(
            v.is_occupied(down.0, down.1, down.2),
            "−axis below tip stays"
        );
    }

    #[test]
    fn u4_short_and_long_flutes() {
        let tip = dvec3(20.0, 20.0, 10.0);
        // Short flute 1 mm: 2 mm above the tip is shank, not cut.
        let mut s = RestVolume3D::from_stock(&stock(), 0.5);
        s.carve_flat_cylinder(tip, DVec3::Z, 5.0, 1.0);
        assert_exact_body(&s, tip, DVec3::Z, 5.0, 1.0);
        let above = s.world_to_cell(tip + DVec3::Z * 2.0).unwrap();
        assert!(s.is_occupied(above.0, above.1, above.2));
        // Long flute 30 mm (beyond the stock top): cut from the tip to the top
        // only — volume ≈ π r² (20 − 10), nothing below the tip.
        let mut l = RestVolume3D::from_stock(&stock(), 0.5);
        l.carve_flat_cylinder(tip, DVec3::Z, 5.0, 30.0);
        assert_exact_body(&l, tip, DVec3::Z, 5.0, 30.0);
        let analytic = std::f64::consts::PI * 25.0 * 10.0;
        let rel = (l.removed_volume_mm3() - analytic).abs() / analytic;
        assert!(rel < 0.05, "long flute volume rel={rel}");
    }

    #[test]
    fn u4_toolpath_sweep_never_cuts_below_its_lowest_tip() {
        use crate::cam::toolpath::{Toolpath, ToolpathPoint};
        use crate::scene::object_id::ToolpathId;
        let tp = Toolpath::new(
            ToolpathId(1),
            "u4",
            vec![
                ToolpathPoint::xyz(dvec3(10.0, 20.0, 25.0), MotionType::Rapid),
                ToolpathPoint::xyz(dvec3(10.0, 20.0, 12.0), MotionType::Feed),
                ToolpathPoint::xyz(dvec3(30.0, 20.0, 12.0), MotionType::Feed),
                ToolpathPoint::xyz(dvec3(30.0, 30.0, 12.0), MotionType::Feed),
            ],
        );
        let mut v = RestVolume3D::from_stock(&stock(), 1.0);
        v.apply_toolpath_append(&tp, 1.0, 4.0, DVec3::Z, RemovalProfile::FlatEnd, 24.0);
        assert!(v.carved_cells > 0);
        for iz in 0..v.nz {
            for iy in 0..v.ny {
                for ix in 0..v.nx {
                    let c = v.cell_center(ix, iy, iz);
                    if c.z < 12.0 {
                        assert!(v.is_occupied(ix, iy, iz), "cut below the tips at {c:?}");
                    }
                }
            }
        }
    }

    #[test]
    fn u4_slot_rounded_keeps_material_below_the_slot_floor() {
        let p = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/phase8/slot_rounded.step");
        let (mut doc, mut scene) = StepImporter::new(OcctKernel::new())
            .import(&p, 0.2)
            .unwrap();
        let mut engine = CamEngine::new();
        engine.run_recognition(&mut doc).unwrap();
        let mut cam = CamSession::new();
        cam.run_gui_plan_pipeline(&mut engine, &mut scene, doc.bounding_box, true)
            .unwrap();
        // The slot's own path (the preferred one may be a finishing pass of
        // the slot-end pockets, depending on the tool table).
        let tid = engine
            .operations
            .iter()
            .find(|o| o.kind == crate::cam::operations::OperationKind::SlotMilling)
            .and_then(|o| o.toolpath_id)
            .expect("slot path");
        let path = cam.toolpaths[&tid].clone();
        let r = cam.toolpath_radius(tid).unwrap();
        let flute = cam.toolpath_flute_length_of(tid).unwrap();
        let axis = cam.toolpath_cut_frame(tid).map(|f| f.z).unwrap_or(DVec3::Z);
        let floor = path
            .points
            .iter()
            .filter(|p| p.motion == MotionType::Feed)
            .map(|p| p.position.z)
            .fold(f64::INFINITY, f64::min);
        // The stock (2 mm allowance all round) is laid onto the table at Z 0:
        // the part stands that much higher than in the file (2026-12-12).
        let dz = engine.workpiece_z;
        let stock = cam.stock.clone().unwrap();
        assert!((dz - 2.0).abs() < 1e-6 && stock.aabb.min.z.abs() < 1e-9, "part moved by {dz}");
        assert!((floor - (12.8 + dz)).abs() < 1e-6, "slot floor {floor}");
        let mut v = RestVolume3D::from_stock(&stock, 1.0);
        v.apply_toolpath_append(&path, 1.0, r, axis, RemovalProfile::FlatEnd, flute);
        let (mut below_kept, mut above_cut) = (0usize, 0usize);
        for x in [40.5_f64, 55.5, 65.5, 89.5] {
            for y in [27.5_f64, 30.5, 32.5] {
                for iz in 0..v.nz {
                    let c = v.cell_center(0, 0, iz);
                    let Some((ix, iy, iz)) = v.world_to_cell(dvec3(x, y, c.z)) else {
                        continue;
                    };
                    let z = v.cell_center(ix, iy, iz).z;
                    if z < floor {
                        assert!(
                            v.is_occupied(ix, iy, iz),
                            "cut below slot floor at ({x},{y},{z})"
                        );
                        below_kept += 1;
                    } else if z > floor + 0.5 && z < 18.0 + dz {
                        assert!(!v.is_occupied(ix, iy, iz), "slot not cut at ({x},{y},{z})");
                        above_cut += 1;
                    }
                }
            }
        }
        assert!(
            below_kept > 100 && above_cut > 40,
            "{below_kept} / {above_cut}"
        );
    }
}

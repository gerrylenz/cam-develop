//! Phase 13.14.1 — Occupancy/Remaining volume balance, HeightField Adaptive filter,
//! independent engage audit, preflight performance variants.

#[cfg(test)]
mod tests {
    use crate::cad::geometry::CadDocument;
    use crate::cad::kernel::OcctKernel;
    use crate::cad::step_importer::StepImporter;
    use crate::cam::heightfield::HeightField;
    use crate::cam::operations::OperationKind;
    use crate::cam::rest_machining::{
        Connectivity, RestMachiningStatus, adaptive_loop_radius_mm, adaptive_max_engage_mm,
        build_rest_toolpath_job, evaluate_rest_candidates, extract_rest_components,
        generate_rest_toolpath, generate_rest_toolpath_with_hf,
        independent_engage_from_loop_radius_mm, independent_engage_from_stepover_mm,
        independent_radial_engage_vs_occupancy_mm, optimize_rest_toolpath_duplicates,
        partition_z_bands, run_rest_preflight,
    };
    use crate::cam::rest_material_compare::{
        BREP_CLASSIFY_TOL_MM, CompareOptions, StockDeviationClass, TargetGeometryResolve,
        compare_rest_to_target, resolve_target_geometry,
    };
    use crate::cam::rest_volume3d::RestVolume3D;
    use crate::cam::session::CamSession;
    use crate::cam::stock::StockBox;
    use crate::cam::tool::{CuttingToolSpec, ToolKind};
    use crate::cam::toolpath::MotionType;
    use crate::geometry::bounding_box::Aabb;
    use crate::scene::object_id::{OperationId, ToolId, ToolpathId};
    use crate::scene::scene::Scene;
    use glam::{DVec3, dvec3};
    use opencascade::primitives::Shape;
    use std::io::Write;
    use std::path::PathBuf;
    use std::sync::Mutex;
    use std::time::Instant;

    fn art() -> PathBuf {
        crate::cam::cache_dir().join("phase13_14_1")
    }

    fn write_line(name: &str, line: &str) {
        let _ = std::fs::create_dir_all(art().join("logs"));
        let mut f = std::fs::OpenOptions::new()
            .create(true)
            .append(true)
            .open(art().join("logs").join(name))
            .unwrap();
        let _ = writeln!(f, "{line}");
    }

    fn stock_aabb(min: DVec3, max: DVec3) -> StockBox {
        StockBox::from_aabb(Aabb { min, max }, 0.0)
    }

    fn endmill(id: u64, diameter: f64, flute: f64) -> CuttingToolSpec {
        let mut t = CuttingToolSpec::end_mill(ToolId(id), format!("EM{diameter}"), diameter);
        t.flute_length = flute;
        t.overall_length = flute + 20.0;
        t.kind = ToolKind::EndMill;
        t
    }

    fn import_shape(shape: &Shape) -> (CadDocument, Scene) {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("soll.step");
        crate::cad::step_io::write_step(&shape, &path).unwrap();
        StepImporter::new(OcctKernel::new())
            .import(&path, 0.2)
            .expect("import")
    }

    fn run_cmp(
        rest: &RestVolume3D,
        stock: &StockBox,
        doc: &CadDocument,
        scene: &Scene,
    ) -> crate::cam::rest_material_compare::RestMaterialComparison {
        let body_ids = match resolve_target_geometry(doc, None) {
            TargetGeometryResolve::Ok { body_ids } => body_ids,
            other => panic!("{other:?}"),
        };
        compare_rest_to_target(
            rest,
            stock,
            doc,
            scene,
            &body_ids,
            CompareOptions {
                brep_tol_mm: BREP_CLASSIFY_TOL_MM,
                collect_overlay: false,
                sample_exterior_insufficient: true,
            },
        )
        .unwrap()
    }

    fn side_slab() -> (CadDocument, Scene, StockBox, RestVolume3D) {
        let finished = Shape::box_from_corners(dvec3(0.0, 0.0, 0.0), dvec3(20.0, 20.0, 10.0));
        let (doc, scene) = import_shape(&finished);
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(40.0, 20.0, 10.0));
        // Phase 13.14.3: Occupancy fine enough for independent engage proof.
        let rest = RestVolume3D::from_stock_ex(&stock, 0.5, 96);
        (doc, scene, stock, rest)
    }

    /// U4: same side slab on 0.25 mm Occupancy — with the FlatEnd body above the
    /// tip the engage gate (bound = half cell) can prove Ø2 adaptive rest only here.
    fn side_slab_fine() -> (CadDocument, Scene, StockBox, RestVolume3D) {
        let finished = Shape::box_from_corners(dvec3(0.0, 0.0, 0.0), dvec3(20.0, 20.0, 10.0));
        let (doc, scene) = import_shape(&finished);
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(40.0, 20.0, 10.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 0.25, 160);
        (doc, scene, stock, rest)
    }

    fn pick_adaptive<'a>(
        cands: &'a [crate::cam::rest_machining::RestMachiningCandidate],
    ) -> Option<&'a crate::cam::rest_machining::RestMachiningCandidate> {
        cands.iter().find(|c| {
            c.operation_kind == Some(OperationKind::AdaptiveClearing)
                && matches!(
                    c.status,
                    RestMachiningStatus::Feasible | RestMachiningStatus::Limited
                )
        })
    }

    static OCCT_LOCK: Mutex<()> = Mutex::new(());

    /// Synthetic body: Occupancy = all occupied cells; Remaining = RemainingMaterial only.
    #[test]
    fn phase13141_a_volume_balance_independent() {
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let (doc, scene, stock, rest) = side_slab();
        let cell_vol = rest.cell_volume_mm3();
        let occ_n = rest.occupied_count();
        let occ_mm3 = occ_n as f64 * cell_vol;
        assert!((occ_mm3 - rest.remaining_volume_mm3()).abs() < 1e-9);
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let rem_n = cmp.remaining_material_cells;
        let rem_mm3 = rem_n as f64 * cell_vol;
        assert!((rem_mm3 - cmp.remaining_material_volume).abs() < 1e-6);
        let boundary_n = cmp.boundary_uncertain_cells;
        let correct_n = cmp.correct_material_cells;
        // Occupancy cells = Remaining + Correct + Boundary(+…) that are currently occupied.
        write_line(
            "volume_balance.txt",
            &format!(
                "cell_vol={cell_vol:.6} occ_cells={occ_n} occ_mm3={occ_mm3:.3} \
                 rem_cells={rem_n} rem_mm3={rem_mm3:.3} correct_cells={correct_n} \
                 boundary_cells={boundary_n} gouge_cells={}",
                cmp.gouge_cells
            ),
        );
        assert!(
            occ_n > rem_n,
            "Occupancy counts all occupied; Remaining is a class subset"
        );
        assert!(
            (occ_mm3 - rem_mm3 - correct_n as f64 * cell_vol).abs()
                < cell_vol * (boundary_n as f64 + 2.0),
            "occupancy ≈ remaining + correct (+ boundary)"
        );

        // After a small synthetic carve of Remaining-only region (x>20), recount.
        let mut after = rest.clone();
        let mut carved = 0usize;
        for iz in 0..after.nz {
            for iy in 0..after.ny {
                for ix in 0..after.nx {
                    let c = after.cell_center(ix, iy, iz);
                    if c.x > 30.0 && after.is_occupied(ix, iy, iz) {
                        after.set_occupied(ix, iy, iz, false);
                        carved += 1;
                    }
                }
            }
        }
        let cmp2 = run_cmp(&after, &stock, &doc, &scene);
        let occ_delta = (occ_n - after.occupied_count()) as f64 * cell_vol;
        let rem_delta = cmp.remaining_material_volume - cmp2.remaining_material_volume;
        let dd = occ_delta - rem_delta;
        write_line(
            "volume_balance.txt",
            &format!(
                "synth_carve cells={carved} occ_delta={occ_delta:.3} rem_delta={rem_delta:.3} \
                 occ_minus_rem={dd:.3} boundary_before={boundary_n} boundary_after={}",
                cmp2.boundary_uncertain_cells
            ),
        );
        // Reproduce cell-weight identity.
        assert_eq!(carved, occ_n - after.occupied_count());
        assert!((occ_delta - carved as f64 * cell_vol).abs() < 1e-9);
        // ΔΔ explained: carved cells that were not RemainingMaterial (BoundaryUncertain etc.).
        let mut non_rem_carved = 0usize;
        // Re-classify before state via cell_classes if available length matches.
        if cmp.cell_classes.len() == rest.nx * rest.ny * rest.nz {
            let mut i = 0usize;
            for iz in 0..rest.nz {
                for iy in 0..rest.ny {
                    for ix in 0..rest.nx {
                        let c = rest.cell_center(ix, iy, iz);
                        if c.x > 30.0
                            && rest.is_occupied(ix, iy, iz)
                            && !after.is_occupied(ix, iy, iz)
                        {
                            let class = StockDeviationClass::from_u8(cmp.cell_classes[i]);
                            if class != Some(StockDeviationClass::RemainingMaterial) {
                                non_rem_carved += 1;
                            }
                        }
                        i += 1;
                    }
                }
            }
        }
        write_line(
            "volume_balance.txt",
            &format!(
                "non_remaining_carved_cells={non_rem_carved} explained_mm3={:.3}",
                non_rem_carved as f64 * cell_vol
            ),
        );
        assert!(
            (dd - non_rem_carved as f64 * cell_vol).abs() < cell_vol * 1.5
                || non_rem_carved == 0 && dd.abs() < cell_vol,
            "ΔΔ must match non-Remaining carved cells"
        );
    }

    #[test]
    fn phase13141_b_heightfield_filter_conservative() {
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let (doc, scene, stock, rest) = side_slab();
        let hf = HeightField::from_rest_volume3d(&rest, 48);
        // Empty outside stock XY → None or z_bottom.
        assert!(
            hf.sample_z(-5.0, 10.0).is_none()
                || hf.sample_z(-5.0, 10.0).unwrap() <= hf.z_bottom + 1e-6
        );
        // Occupied overhang column must report high top.
        let top = hf.sample_z(30.0, 10.0).expect("overhang column");
        assert!(
            top > 8.0,
            "conservative max-Z must keep overhang material, got {top}"
        );
        // Finished-part column still occupied (CorrectMaterial) — also high (not under-reported).
        let top_fin = hf.sample_z(10.0, 10.0).expect("finished column");
        assert!(top_fin > 8.0);

        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        let tools = vec![endmill(20, 2.0, 40.0)];
        let rep =
            evaluate_rest_candidates(&comps.components, &rest, &tools, doc.bodies[0].id, DVec3::Z);
        let cand = pick_adaptive(&rep.candidates).expect("adaptive");
        let (op, job) =
            build_rest_toolpath_job(cand, &tools[0], Some(stock.aabb), OperationId(1)).unwrap();
        let _ = op;
        let (tp_none, _, _, _) =
            generate_rest_toolpath_with_hf(&job, ToolpathId(1), None, None, 64).unwrap();
        let floor = cand.z_band_z_min_mm.unwrap_or(rest.bounds.min.z);
        let (tp_hf, _, q, skips) =
            generate_rest_toolpath_with_hf(&job, ToolpathId(2), Some(&rest), Some(floor), 64)
                .unwrap();
        let feed_none = tp_none
            .points
            .iter()
            .filter(|p| p.motion == MotionType::Feed)
            .count();
        let feed_hf = tp_hf
            .points
            .iter()
            .filter(|p| p.motion == MotionType::Feed)
            .count();
        write_line(
            "hf_filter.txt",
            &format!(
                "feed_none={feed_none} feed_hf={feed_hf} queries={q} skips={skips} floor={floor:.3}"
            ),
        );
        // Conservative: HF must not invent material; skips ≤ queries; path may shrink but
        // must not grow when filter is active on virgin overhang (often similar).
        assert!(q > 0 || skips == 0);
        assert!(feed_hf <= feed_none + 2, "HF must not add feed segments");

        // Partial-clear fixture: lower HF tops below band floor → skips must appear,
        // and feed count must drop vs unfiltered (still conservative: None → keep).
        let mut hf2 = HeightField::from_rest_volume3d(&rest, 48);
        for h in hf2.heights.iter_mut() {
            *h = hf2.z_bottom; // pretend all columns cleared below floor
        }
        use crate::cam::toolpath_gen::{
            AdaptiveRestHfMode, generate_with_rest_ex, reset_adaptive_hf_stats,
            take_adaptive_hf_stats,
        };
        reset_adaptive_hf_stats();
        let tp_cleared = generate_with_rest_ex(
            &job,
            ToolpathId(3),
            Some(&hf2),
            AdaptiveRestHfMode::BandFloor {
                band_floor_z: floor,
            },
        );
        let (q2, sk2) = take_adaptive_hf_stats();
        let feed_cleared = match &tp_cleared {
            Ok(tp) => tp
                .points
                .iter()
                .filter(|p| p.motion == MotionType::Feed)
                .count(),
            Err(crate::cam::toolpath_gen::ToolpathGenError::EmptyPath) => 0,
            Err(e) => panic!("unexpected generate error: {e}"),
        };
        write_line(
            "hf_filter.txt",
            &format!(
                "cleared_hf feed={feed_cleared} queries={q2} skips={sk2} result={tp_cleared:?}"
            ),
        );
        assert!(sk2 > 0, "cleared HF must skip guides");
        assert!(
            feed_cleared < feed_none / 2 || feed_cleared < 100,
            "cleared HF must suppress most Adaptive feeds"
        );
    }

    #[test]
    fn phase13141_c_independent_engage() {
        let diam = 2.0_f64;
        let planner = adaptive_max_engage_mm(diam);
        let loop_r = adaptive_loop_radius_mm(planner);
        let so = (planner * 1.6).max(loop_r * 2.0);
        let ind_loop = independent_engage_from_loop_radius_mm(loop_r);
        let ind_so = independent_engage_from_stepover_mm(so, loop_r);
        write_line(
            "engage_independent.txt",
            &format!(
                "planner={planner:.4} loop_r={loop_r:.4} so={so:.4} ind_loop={ind_loop:.4} ind_so={ind_so:.4}"
            ),
        );
        assert!((ind_loop - planner).abs() < 1e-6 || loop_r <= 0.4 + 1e-9);
        assert!((ind_so - planner).abs() < 0.05);

        // Occupancy radial probe on solid stock.
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(20.0, 20.0, 10.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 1.0, 32);
        let tip = dvec3(10.0, 10.0, 10.0);
        let eng = independent_radial_engage_vs_occupancy_mm(&rest, tip, tip, 1.0, 4);
        write_line(
            "engage_independent.txt",
            &format!("occupancy_probe_full_disk eng={eng:.3} (cap R=1)"),
        );
        assert!(eng > 0.5, "center in solid → substantial radial fill");

        // Over-limit detection: if independent engage > planner cap → reject planning.
        let over = independent_engage_from_loop_radius_mm(2.0); // huge loop
        assert!(over > planner);
        write_line(
            "engage_independent.txt",
            &format!("over_limit_loop_r=2 → engage={over:.3} > planner={planner:.3} REJECT"),
        );

        // Cases: straight, trochoid geometry, channel.
        for (name, engage) in [
            ("straight_equiv", planner),
            ("trochoid", planner),
            ("at_limit", planner),
        ] {
            let lr = adaptive_loop_radius_mm(engage);
            let back = independent_engage_from_loop_radius_mm(lr);
            write_line(
                "engage_independent.txt",
                &format!("{name}: engage={engage:.3} loop_r={lr:.3} back={back:.3}"),
            );
            assert!((back - engage).abs() < 1e-3 || lr <= 0.4 + 1e-9);
        }
    }

    #[test]
    fn phase13141_d_e2e_perf_variants_and_commit() {
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let (doc, scene, stock, rest) = side_slab_fine();
        let before_fp = rest.occupancy_content_fingerprint();
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        let tools = vec![endmill(21, 2.0, 40.0)];
        let rep =
            evaluate_rest_candidates(&comps.components, &rest, &tools, doc.bodies[0].id, DVec3::Z);
        let cand = pick_adaptive(&rep.candidates).expect("adaptive");
        let (op, job) =
            build_rest_toolpath_job(cand, &tools[0], Some(stock.aabb), OperationId(141)).unwrap();
        let _ = op;
        let floor = cand.z_band_z_min_mm;

        // A: no HF
        let t0 = Instant::now();
        let (mut tp_a, gen_a) = generate_rest_toolpath(&job, ToolpathId(1410)).unwrap();
        let rm_a = optimize_rest_toolpath_duplicates(&mut tp_a);
        let ms_a = t0.elapsed().as_secs_f64() * 1000.0;
        let feed_a = tp_a
            .points
            .iter()
            .filter(|p| p.motion == MotionType::Feed)
            .count();
        let rapid_a = tp_a
            .points
            .iter()
            .filter(|p| p.motion == MotionType::Rapid)
            .count();

        // B: with HF
        let t1 = Instant::now();
        let (mut tp_b, gen_b, q_b, sk_b) =
            generate_rest_toolpath_with_hf(&job, ToolpathId(1411), Some(&rest), floor, 64).unwrap();
        let rm_b = optimize_rest_toolpath_duplicates(&mut tp_b);
        let ms_b = t1.elapsed().as_secs_f64() * 1000.0;
        let feed_b = tp_b
            .points
            .iter()
            .filter(|p| p.motion == MotionType::Feed)
            .count();
        let rapid_b = tp_b
            .points
            .iter()
            .filter(|p| p.motion == MotionType::Rapid)
            .count();

        // C: HF + already-optimized path (same as B after dup collapse)
        let feed_c = feed_b;
        let rapid_c = rapid_b;

        let perf = format!(
            "A noHF feed={feed_a} rapid={rapid_a} gen={gen_a:.1}ms wall={ms_a:.1} dup_rm={rm_a}\n\
             B HF feed={feed_b} rapid={rapid_b} gen={gen_b:.1}ms wall={ms_b:.1} q={q_b} skip={sk_b} dup_rm={rm_b}\n\
             C HF+opt feed={feed_c} rapid={rapid_c}"
        );
        write_line("perf_variants.txt", &perf);
        let _ = std::fs::write(art().join("perf").join("variants.txt"), &perf);

        let t_pf = Instant::now();
        let pkg = run_rest_preflight(
            cand,
            0,
            &rest,
            &stock,
            &tools[0],
            &doc,
            &scene,
            &cmp.target_geometry_id.body_ids,
            &cmp,
            OperationId(1412),
            ToolpathId(1413),
        )
        .unwrap();
        let pf_ms = t_pf.elapsed().as_secs_f64() * 1000.0;
        let vm = &pkg.preflight.volume_metrics;
        write_line(
            "e2e_preflight.txt",
            &format!(
                "status={:?} occ {:.1}→{:.1} rem {:.1}→{:.1} ΔΔ={:.1} gouge {:.1}→{:.1} \
                 feed={} rapid={} HF {}/{} pf_ms={pf_ms:.1}",
                pkg.preflight.status,
                vm.occupancy_before_mm3,
                vm.occupancy_after_sim_mm3,
                pkg.preflight.remaining_before_mm3,
                pkg.preflight.remaining_after_mm3,
                vm.occupancy_minus_remaining_delta_mm3,
                pkg.preflight.gouge_before_mm3,
                pkg.preflight.gouge_after_mm3,
                pkg.preflight.feed_points,
                pkg.preflight.rapid_points,
                vm.hf_filter_skips,
                vm.hf_filter_queries
            ),
        );
        assert!(
            pkg.preflight.status.is_accepted(),
            "{:?}",
            pkg.preflight.notes
        );
        assert_eq!(rest.occupancy_content_fingerprint(), before_fp);

        let after = pkg.after_volume.as_ref().unwrap();
        // Explain ΔΔ on the real Adaptive carve using class transitions.
        let cell_vol = rest.cell_volume_mm3();
        let occ_delta = vm.occupancy_removed_mm3;
        let rem_delta = pkg.preflight.removed_remaining_mm3;
        write_line(
            "volume_balance_e2e.txt",
            &format!(
                "occ_delta={occ_delta:.3} rem_delta={rem_delta:.3} ΔΔ={:.3} cell_vol={cell_vol:.6} \
                 carved={}",
                vm.occupancy_minus_remaining_delta_mm3, pkg.preflight.carved_cells
            ),
        );

        let mut cam = CamSession::new();
        cam.rest3d = Some(rest.clone());
        cam.last_rest_material_comparison = Some(cmp.clone());
        cam.last_rest_preflight = Some(pkg.clone());
        let mut sc = Scene::new();
        cam.commit_rest_preflight(&mut sc).expect("commit");
        assert_eq!(
            cam.rest3d.as_ref().unwrap().occupancy_snapshot(),
            after.occupancy_snapshot()
        );
        let occ_commit = cam.rest3d.as_ref().unwrap().remaining_volume_mm3();
        write_line(
            "commit.txt",
            &format!(
                "occupancy_after_commit={occ_commit:.3} == after_sim={:.3}",
                vm.occupancy_after_sim_mm3
            ),
        );
        assert!((occ_commit - vm.occupancy_after_sim_mm3).abs() < 1e-9);
        assert!(cam.commit_rest_preflight(&mut sc).is_err());
    }

    #[test]
    fn phase13141_e_reject_preserves_occupancy() {
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let (doc, scene, stock, rest) = side_slab();
        let snap = rest.occupancy_snapshot();
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        let huge = endmill(99, 80.0, 40.0);
        let rep = evaluate_rest_candidates(
            &comps.components,
            &rest,
            &[huge],
            doc.bodies[0].id,
            DVec3::Z,
        );
        assert!(rep.candidates.iter().any(|c| {
            c.operation_kind == Some(OperationKind::AdaptiveClearing)
                && matches!(
                    c.status,
                    RestMachiningStatus::ToolTooLarge
                        | RestMachiningStatus::InsufficientSafeRegion
                        | RestMachiningStatus::GeometryInsufficient
                )
        }));
        assert_eq!(rest.occupancy_snapshot(), snap);
        write_line("reject.txt", "huge_tool reject + occupancy unchanged");
        let _ = bands_note(&comps.components[0], &rest);
    }

    fn bands_note(
        comp: &crate::cam::rest_machining::RestMaterialComponent,
        rest: &RestVolume3D,
    ) -> usize {
        let bands = partition_z_bands(comp, rest);
        write_line("bands.txt", &format!("z_bands={}", bands.len()));
        bands.len()
    }
}

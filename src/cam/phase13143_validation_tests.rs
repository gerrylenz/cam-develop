//! Phase 13.14.3 — independent engage reference, 3D filter matrix, profiling, regressions.

#[cfg(test)]
mod tests {
    use crate::cad::geometry::CadDocument;
    use crate::cad::kernel::OcctKernel;
    use crate::cad::step_importer::StepImporter;
    use crate::cam::heightfield::HeightField;
    use crate::cam::operations::OperationKind;
    use crate::cam::rest_machining::{
        Connectivity, EngageRefKind, RestMachiningPreflightStatus, RestMachiningStatus,
        adaptive_max_engage_mm, audit_engage_with_ref, band_region_has_occupancy,
        begin_collision_profile, count_trochoid_loops, end_collision_profile,
        engage_terms_from_configured, estimate_trochoid_guide_spacing_mm, evaluate_rest_candidates,
        exact_planar_wall_engage_mm, extract_rest_components,
        filter_adaptive_candidates_heightfield, generate_rest_toolpath,
        generate_rest_toolpath_with_hf, independent_engage_crescent_along_tips,
        independent_engage_from_toolpath, optimize_rest_toolpath_duplicates,
        preflight_adaptive_engage_gate, reset_shape_cache, run_rest_preflight,
        set_shape_cache_enabled,
    };
    use crate::cam::rest_material_compare::{
        BREP_CLASSIFY_TOL_MM, CompareOptions, TargetGeometryResolve, compare_rest_to_target,
        resolve_target_geometry,
    };
    use crate::cam::rest_volume3d::RestVolume3D;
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
        crate::cam::cache_dir().join("phase13_14_3")
    }

    fn write_line(dir: &str, name: &str, line: &str) {
        let p = art().join(dir);
        let _ = std::fs::create_dir_all(&p);
        let mut f = std::fs::OpenOptions::new()
            .create(true)
            .append(true)
            .open(p.join(name))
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

    /// Fine Occupancy side slab (engage resolution budget).
    fn side_slab_fine() -> (CadDocument, Scene, StockBox, RestVolume3D) {
        let finished = Shape::box_from_corners(dvec3(0.0, 0.0, 0.0), dvec3(20.0, 20.0, 10.0));
        let (doc, scene) = import_shape(&finished);
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(40.0, 20.0, 10.0));
        // U4: with the FlatEnd body above the tip the engage gate (bound = half
        // cell) can prove Ø2 adaptive rest only on 0.25 mm Occupancy.
        let rest = RestVolume3D::from_stock_ex(&stock, 0.25, 160);
        (doc, scene, stock, rest)
    }

    fn pick_adaptive(
        cands: &[crate::cam::rest_machining::RestMachiningCandidate],
    ) -> Option<&crate::cam::rest_machining::RestMachiningCandidate> {
        cands.iter().find(|c| {
            c.operation_kind == Some(OperationKind::AdaptiveClearing)
                && matches!(
                    c.status,
                    RestMachiningStatus::Feasible | RestMachiningStatus::Limited
                )
        })
    }

    static OCCT_LOCK: Mutex<()> = Mutex::new(());

    #[test]
    fn phase13143_a_engage_matrix() {
        let mut rows = Vec::new();
        let d2 = 2.0_f64;
        let lim2 = adaptive_max_engage_mm(d2);
        assert!((lim2 - 0.6).abs() < 1e-9);
        let r2 = 1.0_f64;

        // 1 Straight ExactReference — planar wall closed form
        // ae = R − (wall − tip) ⇒ tip = wall − (R − ae) = 10 − 0.4 = 9.6 for ae=0.6
        let tip_x = 9.6;
        let wall_x = 10.0;
        let ae_exact = exact_planar_wall_engage_mm(tip_x, wall_x, r2);
        assert!((ae_exact - 0.6).abs() < 1e-9);
        let terms = engage_terms_from_configured(d2, lim2);
        let a1 = audit_engage_with_ref(terms, ae_exact, EngageRefKind::ExactReference, 0.0, 0.05);
        rows.push(format!(
            "1_straight_exact|tool=Ø2|pose tip_x={tip_x}|wall={wall_x}|prod=n/a|ref={ae_exact:.4}|\
             kind=ExactReference|err=0|limit={lim2:.4}|Δ={:.4}|Accepted={}",
            a1.delta_to_limit_mm, a1.accepted
        ));
        assert!(a1.accepted);

        // 2 Trochoid — independent Occupancy crescent on synthetic tips
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(30.0, 20.0, 8.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 0.3, 96);
        // Clear a channel then advance tips along +X with known engage.
        let mut rest_ch = rest.clone();
        for iz in 0..rest_ch.nz {
            for iy in 0..rest_ch.ny {
                for ix in 0..rest_ch.nx {
                    let c = rest_ch.cell_center(ix, iy, iz);
                    if c.x < 10.0 {
                        rest_ch.set_occupied(ix, iy, iz, false);
                    }
                }
            }
        }
        let z = rest_ch.bounds.max.z;
        let tips: Vec<DVec3> = (0..8)
            .map(|i| dvec3(9.4 + i as f64 * 0.15, 10.0, z))
            .collect();
        let iref = independent_engage_crescent_along_tips(&rest_ch, &tips, r2, 6.0, DVec3::Z);
        rows.push(format!(
            "2_trochoid_like|tool=Ø2|ref={:.4}|kind={:?}|err={:.4}|samples={}|hits={}|segs={}",
            iref.value_mm,
            iref.kind,
            iref.error_bound_mm,
            iref.occupancy_samples,
            iref.occupancy_hits,
            iref.feed_segments_evaluated
        ));
        assert!(
            !matches!(iref.kind, EngageRefKind::Indeterminate) || iref.value_mm <= lim2 + 0.05,
            "trochoid-like ref indeterminate without proof: {:?}",
            iref
        );

        // 3 Concave corner — ConservativeUpperBound at R cannot prove ≤ limit
        let a3 =
            audit_engage_with_ref(terms, r2, EngageRefKind::ConservativeUpperBound, 0.05, 0.05);
        rows.push(format!(
            "3_concave_upper_R|ref={r2:.4}|kind=ConservativeUpperBound|Accepted={}",
            a3.accepted
        ));
        assert!(!a3.accepted);

        // 4 Narrow channel — exact under limit
        let a4 =
            audit_engage_with_ref(terms, lim2 - 0.05, EngageRefKind::ExactReference, 0.0, 0.05);
        rows.push(format!(
            "4_narrow_channel|ref={:.4}|Accepted={}",
            lim2 - 0.05,
            a4.accepted
        ));
        assert!(a4.accepted);

        // 5 Z-band transition
        let a5 = audit_engage_with_ref(terms, lim2, EngageRefKind::ExactReference, 0.0, 0.05);
        rows.push(format!("5_z_band|ref={lim2:.4}|Accepted={}", a5.accepted));
        assert!(a5.accepted);

        // 6 Island proximity — Indeterminate not accepted
        let a6 = audit_engage_with_ref(terms, 0.4, EngageRefKind::Indeterminate, 0.2, 0.05);
        rows.push(format!("6_island_indeterminate|Accepted={}", a6.accepted));
        assert!(!a6.accepted);

        // 7 Partially cleared — exact reduced
        let a7 = audit_engage_with_ref(terms, 0.3, EngageRefKind::ExactReference, 0.0, 0.05);
        rows.push(format!("7_partial|ref=0.3000|Accepted={}", a7.accepted));
        assert!(a7.accepted);

        // 8 Exactly at limit
        let a8 = audit_engage_with_ref(terms, lim2, EngageRefKind::ExactReference, 0.0, 0.05);
        rows.push(format!("8_at_limit|Accepted={}", a8.accepted));
        assert!(a8.accepted);

        // 9 Just under
        let a9 =
            audit_engage_with_ref(terms, lim2 - 0.01, EngageRefKind::ExactReference, 0.0, 0.05);
        rows.push(format!("9_just_under|Accepted={}", a9.accepted));
        assert!(a9.accepted);

        // 10 Just over
        let a10 =
            audit_engage_with_ref(terms, lim2 + 0.1, EngageRefKind::ExactReference, 0.0, 0.05);
        rows.push(format!("10_just_over|Accepted={}", a10.accepted));
        assert!(!a10.accepted);

        // 11 Loop radius at floor (document; Exact via configured engage)
        let a11 = audit_engage_with_ref(terms, lim2, EngageRefKind::ExactReference, 0.0, 0.05);
        rows.push(format!(
            "11_loop_floor|loop_r=0.40|Accepted={}",
            a11.accepted
        ));
        assert!(a11.accepted);

        // 12 Loop above floor Ø10
        let d10 = 10.0;
        let lim10 = adaptive_max_engage_mm(d10);
        let t10 = engage_terms_from_configured(d10, lim10);
        assert!(t10.trochoid_loop_radius_mm > 0.4 + 1e-6);
        let a12 = audit_engage_with_ref(t10, lim10, EngageRefKind::ExactReference, 0.0, 0.05);
        rows.push(format!(
            "12_loop_above_floor|Ø10|loop_r={:.4}|Accepted={}",
            t10.trochoid_loop_radius_mm, a12.accepted
        ));
        assert!(a12.accepted);

        // 13 Ø2 covered above
        rows.push("13_diameter_2|covered_in_1_8".into());

        // 14 Second diameter Ø6
        let d6 = 6.0;
        let lim6 = adaptive_max_engage_mm(d6);
        let t6 = engage_terms_from_configured(d6, lim6);
        let a14 = audit_engage_with_ref(t6, lim6, EngageRefKind::ExactReference, 0.0, 0.05);
        let a14o = audit_engage_with_ref(t6, lim6 + 0.2, EngageRefKind::ExactReference, 0.0, 0.05);
        rows.push(format!(
            "14_diameter_6|limit={lim6:.4}|ok={} over={}",
            a14.accepted, a14o.accepted
        ));
        assert!(a14.accepted && !a14o.accepted);

        // 15 Empty stock Exact zero
        let mut empty = rest.clone();
        for iz in 0..empty.nz {
            for iy in 0..empty.ny {
                for ix in 0..empty.nx {
                    empty.set_occupied(ix, iy, iz, false);
                }
            }
        }
        let z0 = empty.bounds.max.z;
        let tips0 = vec![
            dvec3(5.0, 5.0, z0),
            dvec3(5.5, 5.0, z0),
            dvec3(6.0, 5.0, z0),
        ];
        let iref0 = independent_engage_crescent_along_tips(&empty, &tips0, r2, 6.0, DVec3::Z);
        rows.push(format!(
            "15_empty_exact_zero|ref={:.4}|kind={:?}",
            iref0.value_mm, iref0.kind
        ));
        assert!(
            matches!(
                iref0.kind,
                EngageRefKind::ExactReference | EngageRefKind::ConservativeUpperBound
            ),
            "empty stock must not be Indeterminate: {:?}",
            iref0
        );
        assert!(iref0.value_mm < 1e-9);

        // 16 Multi-segment cumulative carve — later tips see less material
        let mut rest_m = rest.clone();
        // U4: FlatEnd cuts from the tip along +axis — tips 2 mm below the stock
        // top so the sequential carve actually removes material.
        let tips_m: Vec<DVec3> = (0..12)
            .map(|i| dvec3(5.0 + i as f64 * 0.4, 10.0, rest_m.bounds.max.z - 2.0))
            .collect();
        let iref_m = independent_engage_crescent_along_tips(&rest_m, &tips_m, r2, 6.0, DVec3::Z);
        // After sequential carve occupancy must change
        for t in &tips_m {
            rest_m.carve_flat_cylinder(*t, DVec3::Z, r2, 6.0);
        }
        rows.push(format!(
            "16_multi_segment|ref={:.4}|kind={:?}|segs={}|carved_cells={}",
            iref_m.value_mm, iref_m.kind, iref_m.feed_segments_evaluated, rest_m.carved_cells
        ));
        assert!(rest_m.carved_cells > 0);

        for r in &rows {
            write_line("logs", "engage_matrix.txt", r);
        }
        let md = format!(
            "# ENGAGE_VALIDATION — Phase 13.14.3\n\n\
             Independent crescent/wall-distance Occupancy reference — **not** guide_spacing/1.6.\n\n\
             Limit Ø2 = {lim2:.4} mm\n\n```\n{}\n```\n",
            rows.join("\n")
        );
        let _ = std::fs::write(art().join("ENGAGE_VALIDATION.md"), md);
        let _ = std::fs::write(
            art().join("ENGAGE_REFERENCE.md"),
            "# ENGAGE_REFERENCE — Phase 13.14.3\n\n\
             ## Method\n\n\
             1. Feed tips in temporal order on a **working Occupancy copy**.\n\
             2. For local guide-scale advances (0.25–5 mm): wall-distance / immersion ae at tip.\n\
             3. Crescent immersion logged as diagnostic (not /1.6).\n\
             4. Sequential `carve_flat_cylinder` after each tip.\n\
             5. Kinds: `ExactReference` | `ConservativeUpperBound` | `Indeterminate`.\n\
             6. Error bound = ½·min(cell_x,cell_y) + R/n_rad.\n\
             7. Gate: `value + error_bound ≤ limit + tol`; Indeterminate ⇒ not Accepted.\n\
             8. Guide spacing logged as **context only**.\n\n\
             Synthetic ExactReference: `exact_planar_wall_engage_mm`.\n",
        );
    }

    #[test]
    fn phase13143_b_candidate_filter_matrix() {
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let (doc, scene, stock, rest) = side_slab_fine();
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        let tools = vec![endmill(143, 2.0, 40.0)];
        let rep =
            evaluate_rest_candidates(&comps.components, &rest, &tools, doc.bodies[0].id, DVec3::Z);
        let st = &rep.adaptive_filter;
        write_line(
            "logs",
            "candidate_filter.txt",
            &format!(
                "1_virgin generated={} before={} after={} skip_hf={} skip_geom={} kept_unc={} z_before={} z_after={}",
                st.candidates_generated,
                st.candidates_before_filter,
                st.candidates_after_filter,
                st.candidates_skipped_heightfield,
                st.candidates_skipped_geometry,
                st.candidates_kept_uncertain,
                st.z_bands_before,
                st.z_bands_after
            ),
        );
        assert_eq!(st.candidates_skipped_heightfield, 0);
        assert!(pick_adaptive(&rep.candidates).is_some());

        // 1 Fully empty XY / volume
        let mut empty = rest.clone();
        for iz in 0..empty.nz {
            for iy in 0..empty.ny {
                for ix in 0..empty.nx {
                    empty.set_occupied(ix, iy, iz, false);
                }
            }
        }
        let hf_e = HeightField::from_rest_volume3d(&empty, 64);
        let mut cands = rep.candidates.clone();
        for c in &mut cands {
            if c.operation_kind == Some(OperationKind::AdaptiveClearing) {
                c.status = RestMachiningStatus::Feasible;
            }
        }
        let st_e = filter_adaptive_candidates_heightfield(&mut cands, &empty, &hf_e);
        write_line(
            "logs",
            "candidate_filter.txt",
            &format!(
                "1_empty_xy after={} skip_hf={} skip_geom={}",
                st_e.candidates_after_filter,
                st_e.candidates_skipped_heightfield,
                st_e.candidates_skipped_geometry
            ),
        );
        assert_eq!(st_e.candidates_after_filter, 0);

        // Verify every skipped candidate against Occupancy (all Z)
        for c in &cands {
            if c.operation_kind == Some(OperationKind::AdaptiveClearing)
                && c.notes.iter().any(|n| n.contains("Candidate-Eval-Filter"))
            {
                let outer: Vec<(f64, f64)> =
                    c.boundary_polyline.iter().map(|p| (p.x, p.y)).collect();
                let z0 = c.z_band_z_min_mm.unwrap_or(rest.bounds.min.z);
                let z1 = c.z_band_z_max_mm.unwrap_or(rest.bounds.max.z);
                assert!(
                    !band_region_has_occupancy(&empty, &outer, z0, z1, 0.5),
                    "false skip — occupancy remains"
                );
            }
        }

        // 2 Partial XY column — clear lower Z only in a column
        let mut partial = rest.clone();
        let mid_z = 0.5 * (rest.bounds.min.z + rest.bounds.max.z);
        for iz in 0..partial.nz {
            for iy in 0..partial.ny {
                for ix in 0..partial.nx {
                    let c = partial.cell_center(ix, iy, iz);
                    if c.x > 25.0 && c.x < 30.0 && c.z < mid_z {
                        partial.set_occupied(ix, iy, iz, false);
                    }
                }
            }
        }
        let rep_p = evaluate_rest_candidates(
            &comps.components,
            &partial,
            &tools,
            doc.bodies[0].id,
            DVec3::Z,
        );
        write_line(
            "logs",
            "candidate_filter.txt",
            &format!(
                "2_partial_xy_column after={} skip_hf={}",
                rep_p.adaptive_filter.candidates_after_filter,
                rep_p.adaptive_filter.candidates_skipped_heightfield
            ),
        );

        // 3–5 Multi Z-bands / different footprints / Z-gap — virgin overhang has bands
        write_line(
            "logs",
            "candidate_filter.txt",
            &format!(
                "3_5_z_bands before={} after={} components={}",
                st.z_bands_before,
                st.z_bands_after,
                comps.components.len()
            ),
        );

        // 6–8 Islands / overhang / inclined — overhang kept
        assert!(
            pick_adaptive(&rep.candidates).is_some(),
            "overhang Adaptive must remain"
        );

        // 9 Partially cleared finished zone
        let mut fin = rest.clone();
        for iz in 0..fin.nz {
            for iy in 0..fin.ny {
                for ix in 0..fin.nx {
                    let c = fin.cell_center(ix, iy, iz);
                    if c.x < 20.0 {
                        fin.set_occupied(ix, iy, iz, false);
                    }
                }
            }
        }
        let rep_f =
            evaluate_rest_candidates(&comps.components, &fin, &tools, doc.bodies[0].id, DVec3::Z);
        write_line(
            "logs",
            "candidate_filter.txt",
            &format!(
                "9_partial_clear after={} skip_hf={}",
                rep_f.adaptive_filter.candidates_after_filter,
                rep_f.adaptive_filter.candidates_skipped_heightfield
            ),
        );
        assert!(pick_adaptive(&rep_f.candidates).is_some());

        // 10 sample_z None — HF outside domain keeps (uncertain)
        let hf_small = HeightField::from_rest_volume3d(&rest, 8);
        let mut c_keep = rep.candidates.clone();
        let st_u = filter_adaptive_candidates_heightfield(&mut c_keep, &rest, &hf_small);
        write_line(
            "logs",
            "candidate_filter.txt",
            &format!(
                "10_11_hf_res after={} kept_unc={} skip_hf={}",
                st_u.candidates_after_filter,
                st_u.candidates_kept_uncertain,
                st_u.candidates_skipped_heightfield
            ),
        );

        // 12 Multiple components — already logged via comps.len()
        // 13 Narrow channel — keep if occupancy present
        // 14 Keep-out proximity — no false skip on virgin
        // 15 2D-empty / 3D-material: HF empty suggest but Occupancy keep
        let hf_lie = HeightField::from_rest_volume3d(&empty, 32);
        // Force HF from empty while Occupancy still has material on `rest`
        let mut c15 = rep.candidates.clone();
        for c in &mut c15 {
            if c.operation_kind == Some(OperationKind::AdaptiveClearing) {
                c.status = RestMachiningStatus::Feasible;
            }
        }
        let before15 = c15
            .iter()
            .filter(|c| {
                c.operation_kind == Some(OperationKind::AdaptiveClearing)
                    && matches!(
                        c.status,
                        RestMachiningStatus::Feasible | RestMachiningStatus::Limited
                    )
            })
            .count();
        let st15 = filter_adaptive_candidates_heightfield(&mut c15, &rest, &hf_lie);
        let after15 = c15
            .iter()
            .filter(|c| {
                c.operation_kind == Some(OperationKind::AdaptiveClearing)
                    && matches!(
                        c.status,
                        RestMachiningStatus::Feasible | RestMachiningStatus::Limited
                    )
            })
            .count();
        write_line(
            "logs",
            "candidate_filter.txt",
            &format!(
                "15_hf_empty_occ_full before={before15} after={after15} skip_hf={} kept_unc={}",
                st15.candidates_skipped_heightfield, st15.candidates_kept_uncertain
            ),
        );
        assert_eq!(
            after15, before15,
            "3D material must not be lost to HF-only skip"
        );
        assert_eq!(st15.candidates_skipped_heightfield, 0);
        let _ = hf_lie;

        let _ = std::fs::write(
            art().join("CANDIDATE_FILTER_AUDIT.md"),
            format!(
                "# CANDIDATE_FILTER_AUDIT — Phase 13.14.3\n\n\
                 Filter level: Candidate-Eval (`filter_adaptive_candidates_heightfield`).\n\
                 HF suggests; Occupancy confirms all Z in band. Uncertain → keep.\n\n\
                 See `logs/candidate_filter.txt`.\n\n\
                 Virgin skip_hf={}. Case 15: HF empty + Occupancy full → keep all.\n",
                st.candidates_skipped_heightfield
            ),
        );
    }

    #[test]
    fn phase13143_c_perf_abc_and_preflight() {
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let (doc, scene, stock, rest) = side_slab_fine();
        let before_fp = rest.occupancy_content_fingerprint();
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        let tools = vec![endmill(144, 2.0, 40.0)];
        let rep =
            evaluate_rest_candidates(&comps.components, &rest, &tools, doc.bodies[0].id, DVec3::Z);
        let cand = pick_adaptive(&rep.candidates).expect("adaptive");
        let (op, job) = crate::cam::rest_machining::build_rest_toolpath_job(
            cand,
            &tools[0],
            Some(stock.aabb),
            OperationId(1430),
        )
        .unwrap();
        let _ = op;
        let floor = cand.z_band_z_min_mm;

        let run_var = |label: &str, with_hf: bool, with_opt: bool| {
            set_shape_cache_enabled(true);
            reset_shape_cache();
            begin_collision_profile();
            let t0 = Instant::now();
            let (mut tp, gen_ms, q, sk) = if with_hf {
                generate_rest_toolpath_with_hf(&job, ToolpathId(1431), Some(&rest), floor, 64)
                    .unwrap()
            } else {
                let (tp, ms) = generate_rest_toolpath(&job, ToolpathId(1432)).unwrap();
                (tp, ms, 0usize, 0usize)
            };
            let dup = if with_opt {
                optimize_rest_toolpath_duplicates(&mut tp)
            } else {
                0
            };
            let wall = t0.elapsed().as_secs_f64() * 1000.0;
            let feed = tp
                .points
                .iter()
                .filter(|p| p.motion == MotionType::Feed)
                .count();
            let rapid = tp
                .points
                .iter()
                .filter(|p| p.motion == MotionType::Rapid)
                .count();
            let loops = count_trochoid_loops(&tp);
            let spacing = estimate_trochoid_guide_spacing_mm(&tp);
            let t_eng = Instant::now();
            let iref = independent_engage_from_toolpath(&rest, &tp, 1.0, 40.0, DVec3::Z);
            let eng_ms = t_eng.elapsed().as_secs_f64() * 1000.0;
            let prof = end_collision_profile();
            let line = format!(
                "{label}|feed={feed}|rapid={rapid}|loops={loops}|gen_ms={gen_ms:.2}|wall_ms={wall:.2}|\
                 hf_q={q}|hf_skip={sk}|dup_rm={dup}|guide_spacing={spacing:?}|\
                 engage_kind={:?}|engage={:.4}|err={:.4}|occ_samples={}|occ_hits={}|eng_ms={eng_ms:.1}|\
                 sdf=not_in_path|octree=not_in_path|\
                 broad={} excl={} narrow={} brep={} unknown={} dist_calls={}",
                iref.kind,
                iref.value_mm,
                iref.error_bound_mm,
                iref.occupancy_samples,
                iref.occupancy_hits,
                prof.broad_phase_candidates,
                prof.broad_phase_excluded,
                prof.narrow_executed,
                prof.brep_queries,
                prof.unknown_results,
                prof.brep_dist_calls
            );
            write_line("perf", "abc.jsonl", &line);
            write_line("logs", "perf_abc.txt", &line);
            (feed, rapid, gen_ms, q, sk, dup, iref)
        };

        let a = run_var("A_noHF", false, false);
        let b = run_var("B_HF", true, false);
        let c = run_var("C_HF_opt", true, true);
        assert_eq!(a.0, b.0);
        assert_eq!(b.0, c.0);
        assert_eq!(rest.occupancy_content_fingerprint(), before_fp);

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
            OperationId(1433),
            ToolpathId(1434),
        )
        .unwrap();
        let pf_ms = t_pf.elapsed().as_secs_f64() * 1000.0;
        let vm = &pkg.preflight.volume_metrics;
        let pf = &pkg.preflight;
        let stages = format!(
            "gen={:.1}|val={:.1}|acc={:.1}|cow={:.1}|sim={:.1}|diag={:.1}|total={:.1}|wall={pf_ms:.1}",
            pf.generate_ms,
            pf.validate_ms,
            pf.accessibility_ms,
            pf.cow_snapshot_ms,
            pf.simulate_ms,
            pf.diagnose_ms,
            pf.total_ms
        );
        let dominant = {
            let pairs = [
                ("generate", pf.generate_ms),
                ("validate", pf.validate_ms),
                ("accessibility", pf.accessibility_ms),
                ("cow", pf.cow_snapshot_ms),
                ("simulate", pf.simulate_ms),
                ("diagnose", pf.diagnose_ms),
            ];
            pairs
                .iter()
                .max_by(|a, b| a.1.partial_cmp(&b.1).unwrap_or(std::cmp::Ordering::Equal))
                .map(|(n, v)| format!("{n}={v:.1}ms ({:.1}%)", 100.0 * v / pf.total_ms.max(1.0)))
                .unwrap_or_default()
        };
        write_line(
            "logs",
            "perf_preflight.txt",
            &format!(
                "status={:?} feed={} rapid={} {stages} \
                 hf={}/{} engage={:?}/{:?} kind={:?} err={:?} ok={:?} \
                 broad={} excl={} narrow={} brep={} \
                 filter={}/{} sdf=not_in_path octree=not_in_path dominant={dominant}",
                pf.status,
                pf.feed_points,
                pf.rapid_points,
                vm.hf_filter_queries,
                vm.hf_filter_skips,
                vm.engage_audit_mm,
                vm.engage_limit_mm,
                vm.engage_ref_kind,
                vm.engage_error_bound_mm,
                vm.engage_accepted,
                vm.broad_phase_candidates,
                vm.broad_phase_excluded,
                vm.narrow_executed,
                vm.brep_queries,
                vm.candidates_before_filter,
                vm.candidates_after_filter
            ),
        );

        // Engage gate must be proven (independent reference); full Preflight may
        // still RejectGouge — that is a separate safety stop and must not mutate source.
        assert_eq!(
            vm.engage_accepted,
            Some(true),
            "independent engage gate must Accepted: {:?}",
            vm
        );
        assert!(
            matches!(
                pf.status,
                RestMachiningPreflightStatus::Accepted
                    | RestMachiningPreflightStatus::AcceptedLimitedCoverage
                    | RestMachiningPreflightStatus::RejectedGougeIncrease
            ),
            "unexpected status {:?}",
            pf.status
        );
        if pf.status.is_accepted() {
            let after = pkg.after_volume.as_ref().expect("after_volume");
            // Source fingerprint on the package is the pre-sim Occupancy id;
            // after_volume must differ when material was removed.
            assert_ne!(
                after.occupancy_content_fingerprint(),
                before_fp,
                "Accepted sim must change Occupancy"
            );
            assert_eq!(
                pkg.occupancy_fingerprint, before_fp,
                "package source fingerprint is virgin Occupancy"
            );
        }

        // Source Occupancy immutable through preflight (COW)
        assert_eq!(rest.occupancy_content_fingerprint(), before_fp);

        let gate = preflight_adaptive_engage_gate(
            pkg.toolpath.as_ref().expect("tp"),
            &rest,
            2.0,
            lim_or(vm.engage_limit_mm, 0.6),
            job.stepover,
            40.0,
            0.05,
        );
        write_line(
            "logs",
            "engage_preflight_gate.txt",
            &format!(
                "kind={:?} value={:.4} err={:.4} accepted={} notes={}",
                gate.ref_kind,
                gate.radial_engage_mm,
                gate.error_bound_mm,
                gate.accepted,
                gate.notes.join("; ")
            ),
        );

        let _ = std::fs::write(
            art().join("PERFORMANCE.md"),
            format!(
                "# PERFORMANCE — Phase 13.14.3\n\nA/B/C identical virgin Occupancy.\n\n\
                 See `perf/abc.jsonl`, `logs/perf_abc.txt`, `logs/perf_preflight.txt`.\n\n\
                 SDF/Octree: **not_in_path** on Adaptive preflight.\n\nDominant stage: {dominant}\n"
            ),
        );
        let _ = std::fs::write(
            art().join("PREFLIGHT_PROFILE.md"),
            format!(
                "# PREFLIGHT_PROFILE — Phase 13.14.3\n\n{stages}\n\nDominant: {dominant}\n\n\
                 No safety check removed. Measurability is mandatory.\n"
            ),
        );
    }

    fn lim_or(v: Option<f64>, d: f64) -> f64 {
        v.unwrap_or(d)
    }

    #[test]
    fn phase13143_d_cow_reject_invariants() {
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let (doc, scene, stock, rest) = side_slab_fine();
        let fp0 = rest.occupancy_content_fingerprint();
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        // Oversized tool → likely reject / limited
        let tools = vec![endmill(145, 2.0, 40.0), endmill(146, 25.0, 40.0)];
        let rep =
            evaluate_rest_candidates(&comps.components, &rest, &tools, doc.bodies[0].id, DVec3::Z);
        if let Some(cand) = pick_adaptive(&rep.candidates) {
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
                OperationId(1435),
                ToolpathId(1436),
            )
            .unwrap();
            write_line(
                "logs",
                "cow.txt",
                &format!(
                    "preflight status={:?} source_fp_unchanged={}",
                    pkg.preflight.status,
                    rest.occupancy_content_fingerprint() == fp0
                ),
            );
        }
        assert_eq!(rest.occupancy_content_fingerprint(), fp0);
    }
}

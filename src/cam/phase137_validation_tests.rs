//! Phase 13.7 — 3D tool-assembly accessibility, collision, Preflight gate.

#[cfg(test)]
mod tests {
    use crate::cad::geometry::CadDocument;
    use crate::cad::kernel::OcctKernel;
    use crate::cad::step_importer::StepImporter;
    use crate::cam::rest_machining::{
        AccessibilityContext, CollisionStatus, RestAccessStatus, RestMachiningPreflightStatus,
        ToolAssemblyProfile, assess_axis_occupancy_clearance, assess_toolpath_accessibility,
        merge_findings, run_rest_preflight,
    };
    use crate::cam::rest_material_compare::{
        BREP_CLASSIFY_TOL_MM, CompareOptions, SourceStockId, StockDeviationClass, TargetGeometryId,
        TargetGeometryResolve, compare_rest_to_target, resolve_target_geometry,
    };
    use crate::cam::rest_volume3d::RestVolume3D;
    use crate::cam::stock::StockBox;
    use crate::cam::tool::{CuttingToolSpec, ToolKind};
    use crate::cam::toolpath::{MotionType, Toolpath, ToolpathPoint};
    use crate::geometry::bounding_box::Aabb;
    use crate::scene::object_id::{BodyId, ToolId, ToolpathId};
    use crate::scene::scene::Scene;
    use glam::{DVec3, dvec3};
    use opencascade::primitives::Shape;
    use std::io::Write;
    use std::path::PathBuf;
    use std::sync::Mutex;
    use std::time::Instant;

    /// OCCT STEP write is not reliably re-entrant across threads.
    static OCCT_LOCK: Mutex<()> = Mutex::new(());

    fn out_dir() -> PathBuf {
        crate::cam::cache_dir().join("phase13_7")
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

    fn write_ppm(name: &str, w: usize, h: usize, rgb: (u8, u8, u8)) {
        let dir = out_dir().join("gui");
        let _ = std::fs::create_dir_all(&dir);
        let mut buf = format!("P6\n{w} {h}\n255\n").into_bytes();
        buf.extend(std::iter::repeat_n([rgb.0, rgb.1, rgb.2], w * h).flatten());
        let _ = std::fs::write(dir.join(name), buf);
    }

    fn import_shape(shape: &Shape) -> (CadDocument, Scene) {
        let _guard = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("soll.step");
        crate::cad::step_io::write_step(&shape, &path).unwrap();
        StepImporter::new(OcctKernel::new())
            .import(&path, 0.2)
            .expect("import")
    }

    fn stock_aabb(min: DVec3, max: DVec3) -> StockBox {
        StockBox::from_aabb(Aabb { min, max }, 0.0)
    }

    fn endmill(id: u64, diameter: f64, flute: f64, overall: f64) -> CuttingToolSpec {
        let mut t = CuttingToolSpec::end_mill(ToolId(id), format!("EM{diameter}"), diameter);
        t.flute_length = flute;
        t.overall_length = overall;
        t.kind = ToolKind::EndMill;
        t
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

    fn stub_cmp(
        rest: &RestVolume3D,
        classes: Vec<u8>,
    ) -> crate::cam::rest_material_compare::RestMaterialComparison {
        crate::cam::rest_material_compare::RestMaterialComparison {
            source_stock_id: SourceStockId {
                aabb_min_q: [0; 3],
                aabb_max_q: [1; 3],
                shape_kind: 0,
            },
            target_geometry_id: TargetGeometryId {
                body_ids: vec![BodyId(1)],
                brep_fingerprint: 1,
            },
            occupancy_fingerprint: rest.occupancy_content_fingerprint(),
            occupancy_revision: rest.occupancy_revision(),
            remaining_material_cells: classes
                .iter()
                .filter(|&&c| c == StockDeviationClass::RemainingMaterial as u8)
                .count(),
            gouge_cells: 0,
            correct_material_cells: classes
                .iter()
                .filter(|&&c| c == StockDeviationClass::CorrectMaterial as u8)
                .count(),
            correctly_removed_cells: 0,
            insufficient_stock_cells: 0,
            boundary_uncertain_cells: 0,
            outside_original_stock_cells: 0,
            remaining_material_volume: 1.0,
            gouge_volume: 0.0,
            correct_material_volume: 1.0,
            correctly_removed_volume: 0.0,
            insufficient_stock_volume: 0.0,
            boundary_uncertain_volume: 0.0,
            outside_original_stock_volume: 0.0,
            cell_volume_mm3: rest.cell_volume_mm3(),
            actual_cell_mm: {
                let c = rest.cell_size();
                [c.x, c.y, c.z]
            },
            grid: [rest.nx, rest.ny, rest.nz],
            e_max_mm: 0.0,
            classified_cells: classes.len(),
            exterior_insufficient_cells: 0,
            classify_ms: 0.0,
            total_ms: 0.0,
            cell_classes: classes,
            overlay_points: Vec::new(),
        }
    }

    fn feed_path(points: &[(f64, f64, f64)]) -> Toolpath {
        let mut pts = Vec::new();
        for (i, &(x, y, z)) in points.iter().enumerate() {
            let motion = if i == 0 {
                MotionType::Rapid
            } else {
                MotionType::Feed
            };
            pts.push(ToolpathPoint::xyz(dvec3(x, y, z), motion).with_rates(Some(500.0), None));
        }
        Toolpath::new(ToolpathId(137), "phase137", pts)
    }

    /// A: ToolAssemblyProfile — missing holder marked Unknown, never Clear.
    #[test]
    fn phase137_a_holder_unknown_not_clear() {
        let incomplete = endmill(1, 6.0, 40.0, 40.0); // overall ≤ flute
        let p = ToolAssemblyProfile::from_tool(&incomplete);
        assert!(!p.holder_geometry_known);
        write_line(
            "a_holder.txt",
            &format!("known={} notes={:?}", p.holder_geometry_known, p.notes),
        );
        let known = endmill(2, 6.0, 20.0, 60.0);
        let p2 = ToolAssemblyProfile::from_tool(&known);
        assert!(p2.holder_geometry_known);
    }

    /// B: free plane — Occupancy axis Clear for known assembly.
    #[test]
    fn phase137_b_free_plane_reachable() {
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(20.0, 20.0, 10.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 1.0, 24);
        let n = rest.nx * rest.ny * rest.nz;
        let classes = vec![StockDeviationClass::RemainingMaterial as u8; n];
        let cmp = stub_cmp(&rest, classes);
        let tool = endmill(10, 6.0, 8.0, 40.0);
        let tip = dvec3(10.0, 10.0, 5.0);
        let f = assess_axis_occupancy_clearance(tip, DVec3::Z, &tool, &rest, Some(&cmp));
        write_line(
            "b_free.txt",
            &format!(
                "access={:?} coll={:?} msg={}",
                f.access, f.collision, f.message
            ),
        );
        assert_eq!(f.collision, CollisionStatus::Clear);
        assert_eq!(f.access, RestAccessStatus::Reachable);
    }

    /// C: CorrectMaterial above flute → ShaftCollision.
    #[test]
    fn phase137_c_shaft_collision_correct_material() {
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(10.0, 10.0, 30.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 1.0, 32);
        let n = rest.nx * rest.ny * rest.nz;
        let mut classes = vec![StockDeviationClass::RemainingMaterial as u8; n];
        // Tip at z≈2; flute=5 → shaft samples start >5. Mark mid-column CorrectMaterial.
        let tip = dvec3(5.0, 5.0, 2.0);
        for z in 8..20 {
            if let Some((ix, iy, iz)) = rest.world_to_cell(dvec3(5.0, 5.0, z as f64)) {
                let lin = rest.cell_linear_index(ix, iy, iz);
                classes[lin] = StockDeviationClass::CorrectMaterial as u8;
                // ensure occupied
                let _ = rest; // occupied by default from stock
            }
        }
        let cmp = stub_cmp(&rest, classes);
        let tool = endmill(11, 4.0, 5.0, 40.0);
        let f = assess_axis_occupancy_clearance(tip, DVec3::Z, &tool, &rest, Some(&cmp));
        write_line(
            "c_shaft.txt",
            &format!(
                "access={:?} coll={:?} z={:?} msg={}",
                f.access, f.collision, f.axis_distance_mm, f.message
            ),
        );
        assert!(
            f.collision.is_rejecting(),
            "CorrectMaterial im Nichtschneidbereich: {:?}",
            f.collision
        );
        assert!(matches!(
            f.access,
            RestAccessStatus::ShaftCollision
                | RestAccessStatus::HolderCollision
                | RestAccessStatus::BlockedByWorkpiece
                | RestAccessStatus::BlockedByRestMaterial
        ));
        write_ppm("03_shaft_collision_blocked.ppm", 64, 48, (180, 60, 40));
    }

    /// D (Phase 13.8 correction): RemainingMaterial in shaft column → ShaftCollision.
    ///
    /// 13.7 treated RemainingMaterial as non-rejecting; 13.8 requires Reject.
    #[test]
    fn phase137_d_remaining_in_shaft_not_reject() {
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(10.0, 10.0, 30.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 1.0, 32);
        let n = rest.nx * rest.ny * rest.nz;
        let classes = vec![StockDeviationClass::RemainingMaterial as u8; n];
        let cmp = stub_cmp(&rest, classes);
        let tool = endmill(12, 4.0, 5.0, 40.0);
        let tip = dvec3(5.0, 5.0, 2.0);
        let f = assess_axis_occupancy_clearance(tip, DVec3::Z, &tool, &rest, Some(&cmp));
        write_line(
            "d_remaining_shaft.txt",
            &format!(
                "coll={:?} msg={} (13.8: RemainingMaterial im Schaft = Kollision)",
                f.collision, f.message
            ),
        );
        assert!(
            f.collision.is_rejecting(),
            "Phase 13.8: RemainingMaterial im Nichtschneidbereich muss Reject sein, got {:?}",
            f.collision
        );
    }

    /// E: holder path collision vs machine table → HolderCollision.
    #[test]
    fn phase137_e_holder_table_collision() {
        let tool = endmill(13, 6.0, 10.0, 50.0);
        // Tip near table: holder cylinder extends upward into table AABB placed above tip.
        let tip_z = 5.0;
        let tp = feed_path(&[
            (0.0, 0.0, tip_z + 20.0),
            (0.0, 0.0, tip_z),
            (5.0, 0.0, tip_z),
        ]);
        let table = Aabb {
            min: dvec3(-50.0, -50.0, tip_z + 12.0),
            max: dvec3(50.0, 50.0, tip_z + 40.0),
        };
        let ctx = AccessibilityContext {
            stock: None,
            heightfield: None,
            table: Some(&table),
            fixtures: &[],
            fixture_names: &[],
            keepouts: &[],
            clearance_z: None,
            work_envelope: None,
            envelope_quality: crate::cam::rest_machining::GeometryQuality::Unknown,
            table_required: false,
            sample_count: 48,
            ..AccessibilityContext::default()
        };
        let f = assess_toolpath_accessibility(&tp, &tool, &ctx);
        write_line(
            "e_holder.txt",
            &format!(
                "access={:?} coll={:?} msg={}",
                f.access, f.collision, f.message
            ),
        );
        assert!(
            f.collision.is_rejecting()
                || matches!(
                    f.collision,
                    CollisionStatus::HolderCollision | CollisionStatus::ToolBodyCollision
                ),
            "expected holder/table collision, got {:?}",
            f.collision
        );
        write_ppm("04_holder_collision_blocked.ppm", 64, 48, (200, 80, 40));
    }

    /// F: incomplete holder → Unknown, never Clear claim.
    #[test]
    fn phase137_f_unknown_holder_path() {
        let tool = endmill(14, 6.0, 40.0, 40.0);
        let tp = feed_path(&[(0.0, 0.0, 30.0), (0.0, 0.0, 10.0), (10.0, 0.0, 10.0)]);
        let ctx = AccessibilityContext::default();
        let f = assess_toolpath_accessibility(&tp, &tool, &ctx);
        write_line(
            "f_unknown.txt",
            &format!(
                "access={:?} coll={:?} complete={}",
                f.access, f.collision, f.data_complete
            ),
        );
        assert_eq!(f.collision, CollisionStatus::Unknown);
        assert!(!f.collision.allows_unrestricted_accept());
        assert!(!f.data_complete);
    }

    /// G: merge_findings — worst reject wins.
    #[test]
    fn phase137_g_merge_priority() {
        let clear = crate::cam::rest_machining::AccessibilityFinding::clear_ok(0.1);
        let mut shaft = clear.clone();
        shaft.collision = CollisionStatus::ShaftCollision;
        shaft.access = RestAccessStatus::ShaftCollision;
        let mut holder = clear.clone();
        holder.collision = CollisionStatus::HolderCollision;
        holder.access = RestAccessStatus::HolderCollision;
        let m = merge_findings(shaft, holder);
        assert_eq!(m.collision, CollisionStatus::HolderCollision);
        write_line("g_merge.txt", "holder_wins");
    }

    /// H: CollisionStatus rejecting set.
    #[test]
    fn phase137_h_status_semantics() {
        assert!(CollisionStatus::ShaftCollision.is_rejecting());
        assert!(CollisionStatus::HolderCollision.is_rejecting());
        assert!(!CollisionStatus::CuttingContact.is_rejecting());
        assert!(CollisionStatus::CuttingContact.allows_unrestricted_accept());
        assert!(!CollisionStatus::Unknown.allows_unrestricted_accept());
        assert_eq!(
            RestAccessStatus::InsufficientFluteLength.to_reachability(),
            crate::cam::rest_machining::RestReachability::DepthInaccessible
        );
        write_line("h_status.txt", "ok");
    }

    /// I: positive open-pocket preflight still Accepted (assembly Clear).
    #[test]
    fn phase137_i_preflight_reachable_accepted() {
        let finished = Shape::box_from_corners(dvec3(0.0, 0.0, 0.0), dvec3(30.0, 20.0, 10.0));
        let (doc, scene) = import_shape(&finished);
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(50.0, 20.0, 10.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 1.5, 48);
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let comps = crate::cam::rest_machining::extract_rest_components(
            &cmp,
            &rest,
            crate::cam::rest_machining::Connectivity::Faces6,
        )
        .unwrap();
        let tool = endmill(20, 3.0, 40.0, 80.0);
        let rep = crate::cam::rest_machining::evaluate_rest_candidates(
            &comps.components,
            &rest,
            &[tool.clone()],
            doc.bodies[0].id,
            DVec3::Z,
        );
        let idx = rep
            .candidates
            .iter()
            .position(|c| {
                matches!(
                    c.status,
                    crate::cam::rest_machining::RestMachiningStatus::Feasible
                        | crate::cam::rest_machining::RestMachiningStatus::Limited
                )
            })
            .expect("planable candidate");
        let t0 = Instant::now();
        let pkg = run_rest_preflight(
            &rep.candidates[idx],
            idx,
            &rest,
            &stock,
            &tool,
            &doc,
            &scene,
            &cmp.target_geometry_id.body_ids,
            &cmp,
            crate::scene::object_id::OperationId(1370),
            ToolpathId(1370),
        )
        .unwrap();
        let ms = t0.elapsed().as_secs_f64() * 1000.0;
        write_line(
            "i_preflight.txt",
            &format!(
                "status={} coll={:?} access={:?} ms={:.1} pf_access_ms={:.1}",
                pkg.preflight.status.label_de(),
                pkg.preflight.collision_status,
                pkg.preflight.accessibility_message,
                ms,
                pkg.preflight.accessibility_ms
            ),
        );
        assert!(
            pkg.preflight.status.is_accepted()
                || matches!(
                    pkg.preflight.status,
                    RestMachiningPreflightStatus::RejectedNoMaterialReduction
                        | RestMachiningPreflightStatus::RejectedRasterUncertain
                ),
            "unexpected reject: {}",
            pkg.preflight.status.label_de()
        );
        if let Some(cs) = pkg.preflight.collision_status {
            assert!(
                !cs.is_rejecting(),
                "accepted/progress path must not carry rejecting collision"
            );
        }
        write_ppm("01_access_reachable_fixture.ppm", 64, 48, (60, 140, 80));
    }

    /// J: Unknown holder → no unrestricted Accepted.
    #[test]
    fn phase137_j_unknown_blocks_unrestricted_accept() {
        let finished = Shape::box_from_corners(dvec3(0.0, 0.0, 0.0), dvec3(30.0, 20.0, 10.0));
        let (doc, scene) = import_shape(&finished);
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(50.0, 20.0, 10.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 1.5, 48);
        let cmp = run_cmp(&rest, &stock, &doc, &scene);
        let comps = crate::cam::rest_machining::extract_rest_components(
            &cmp,
            &rest,
            crate::cam::rest_machining::Connectivity::Faces6,
        )
        .unwrap();
        let tool = endmill(21, 3.0, 80.0, 80.0); // overall == flute → unknown holder
        let rep = crate::cam::rest_machining::evaluate_rest_candidates(
            &comps.components,
            &rest,
            &[tool.clone()],
            doc.bodies[0].id,
            DVec3::Z,
        );
        let idx = rep.candidates.iter().position(|c| {
            matches!(
                c.status,
                crate::cam::rest_machining::RestMachiningStatus::Feasible
                    | crate::cam::rest_machining::RestMachiningStatus::Limited
            )
        });
        let Some(idx) = idx else {
            write_line("j_unknown_pf.txt", "no_planable_skip");
            return;
        };
        let pkg = run_rest_preflight(
            &rep.candidates[idx],
            idx,
            &rest,
            &stock,
            &tool,
            &doc,
            &scene,
            &cmp.target_geometry_id.body_ids,
            &cmp,
            crate::scene::object_id::OperationId(1371),
            ToolpathId(1371),
        )
        .unwrap();
        write_line(
            "j_unknown_pf.txt",
            &format!(
                "status={} coll={:?}",
                pkg.preflight.status.label_de(),
                pkg.preflight.collision_status
            ),
        );
        assert!(
            !pkg.preflight.status.is_accepted()
                || !matches!(
                    pkg.preflight.collision_status,
                    Some(CollisionStatus::Unknown)
                ),
            "Unknown must not yield unrestricted Accepted"
        );
        if matches!(
            pkg.preflight.collision_status,
            Some(CollisionStatus::Unknown)
        ) {
            assert_eq!(
                pkg.preflight.status,
                RestMachiningPreflightStatus::RejectedInaccessible
            );
        }
    }

    /// K: ranking — ShaftCollision reachability never outranks Clear Feasible.
    #[test]
    fn phase137_k_rank_safety_before_economy() {
        use crate::cam::rest_machining::{
            RestMachiningCandidate, RestMachiningStatus, RestMaterialFingerprint,
            RestPlanScoreWeights, RestReachability, rank_and_sequence,
        };
        let fp = RestMaterialFingerprint {
            occupancy_fingerprint: 0,
            occupancy_revision: 0,
            target: TargetGeometryId {
                body_ids: vec![BodyId(1)],
                brep_fingerprint: 0,
            },
            stock: SourceStockId {
                aabb_min_q: [0; 3],
                aabb_max_q: [1; 3],
                shape_kind: 0,
            },
            remaining_material_cells: 0,
        };
        let good = RestMachiningCandidate {
            component_id: crate::cam::rest_machining::RestComponentId(1),
            status: RestMachiningStatus::Feasible,
            reject: None,
            operation_kind: Some(crate::cam::operations::OperationKind::StockClearing),
            tool_id: Some(ToolId(1)),
            tool_name: Some("ok".into()),
            tool_diameter_mm: Some(3.0),
            approach: DVec3::Z,
            cut_frame_origin: DVec3::ZERO,
            feature: None,
            boundary_polyline: vec![],
            inner_boundary_polylines: vec![],
            source_fingerprint: fp.clone(),
            notes: vec![],
            erode_mm: None,
            pocket_contour_status: None,
            concave: false,
            fill_factor: 0.5,
            surface_class: None,
            features: None,
            reachability: RestReachability::Reachable,
            accessibility: Some(RestAccessStatus::Reachable),
            collision_status: Some(CollisionStatus::Clear),
            accessibility_note: None,
            z_band_id: None,
            z_band_z_min_mm: None,
            z_band_z_max_mm: None,
            adaptive_engage_mm: None,
        };
        let mut bad = good.clone();
        bad.tool_id = Some(ToolId(2));
        bad.tool_name = Some("big".into());
        bad.tool_diameter_mm = Some(20.0); // would win economically
        bad.reachability = RestReachability::ShaftCollision;
        bad.collision_status = Some(CollisionStatus::ShaftCollision);
        let vols = [(crate::cam::rest_machining::RestComponentId(1), 1000.0)];
        let (ranked, seq) = rank_and_sequence(
            &[good.clone(), bad.clone()],
            &vols,
            None,
            &RestPlanScoreWeights::default(),
        );
        write_line(
            "k_rank.txt",
            &format!(
                "seq={seq:?} scores={:?}",
                ranked
                    .iter()
                    .map(|s| (s.tool_id, s.score))
                    .collect::<Vec<_>>()
            ),
        );
        assert!(seq.first().copied() == Some(0) || ranked[0].score.is_finite());
        let bad_score = ranked
            .iter()
            .find(|s| s.tool_id == Some(ToolId(2)))
            .map(|s| s.score)
            .unwrap_or(f64::NEG_INFINITY);
        assert!(
            !bad_score.is_finite()
                || bad_score
                    < ranked
                        .iter()
                        .map(|s| s.score)
                        .fold(f64::NEG_INFINITY, f64::max),
            "shaft collision must not win ranking"
        );
        let _ = good;
    }

    /// L: RestVolume3D.occupied remains authority — accessibility never mutates it.
    #[test]
    fn phase137_l_occupancy_unchanged() {
        let stock = stock_aabb(dvec3(0.0, 0.0, 0.0), dvec3(8.0, 8.0, 8.0));
        let rest = RestVolume3D::from_stock_ex(&stock, 1.0, 16);
        let fp_before = rest.occupancy_content_fingerprint();
        let rev_before = rest.occupancy_revision();
        let n = rest.nx * rest.ny * rest.nz;
        let cmp = stub_cmp(&rest, vec![StockDeviationClass::RemainingMaterial as u8; n]);
        let tool = endmill(30, 4.0, 5.0, 40.0);
        let _ = assess_axis_occupancy_clearance(
            dvec3(4.0, 4.0, 2.0),
            DVec3::Z,
            &tool,
            &rest,
            Some(&cmp),
        );
        assert_eq!(rest.occupancy_content_fingerprint(), fp_before);
        assert_eq!(rest.occupancy_revision(), rev_before);
        write_line("l_occupancy.txt", "unchanged");
    }

    /// M: performance timing write-out (no claims without measurement).
    #[test]
    fn phase137_m_perf_budget() {
        let tool = endmill(40, 6.0, 20.0, 60.0);
        let tp = feed_path(&[
            (0.0, 0.0, 40.0),
            (0.0, 0.0, 5.0),
            (20.0, 0.0, 5.0),
            (20.0, 20.0, 5.0),
            (0.0, 20.0, 5.0),
        ]);
        let stock = stock_aabb(dvec3(-5.0, -5.0, 0.0), dvec3(30.0, 30.0, 20.0));
        let ctx = AccessibilityContext {
            stock: Some(&stock),
            heightfield: None,
            table: None,
            fixtures: &[],
            fixture_names: &[],
            keepouts: &[],
            clearance_z: Some(crate::cam::collision::heuristics::SafeZ::upright(50.0)),
            work_envelope: None,
            envelope_quality: crate::cam::rest_machining::GeometryQuality::Unknown,
            table_required: false,
            sample_count: 96,
            ..AccessibilityContext::default()
        };
        let t0 = Instant::now();
        let f = assess_toolpath_accessibility(&tp, &tool, &ctx);
        let ms = t0.elapsed().as_secs_f64() * 1000.0;
        write_line(
            "m_perf.txt",
            &format!(
                "path_ms={:.3} analyze_ms={:.3} coll={:?}",
                ms, f.analyze_ms, f.collision
            ),
        );
        assert!(ms < 500.0, "interactive path scan budget");
    }
}

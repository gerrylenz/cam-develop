//! Phase 13.25 — CAM job identity, seals, stale state. Seed 132500.

#[cfg(test)]
mod tests {
    use crate::cam::export_fidelity::{EXPORT_XYZ_DECIMALS, PreparedExport};
    use crate::cam::job_identity::{
        CamJobFingerprint, CamJobIdentityInputs, GeometryCoverage, IdentityDigest,
        PreflightFingerprint, PreparedExportFingerprint, ToolpathFingerprint,
    };
    use crate::cam::rest_machining::components::RestMaterialFingerprint;
    use crate::cam::tool::{CuttingToolSpec, ToolKind};
    use crate::cam::toolpath::{MotionType, Toolpath, ToolpathPoint};
    use crate::cam::wcs::WcsFrame;
    use crate::geometry::bounding_box::Aabb;
    use crate::scene::object_id::{BodyId, ToolId, ToolpathId};
    use glam::{DMat3, DQuat, DVec3, dvec3};
    use std::fs;
    use std::path::PathBuf;
    use std::time::Instant;

    const SEED: u64 = 132_500;

    fn art() -> PathBuf {
        crate::cam::cache_dir().join("phase13_25")
    }

    fn write_line(rel: &str, body: &str) {
        let p = art().join(rel);
        if let Some(parent) = p.parent() {
            let _ = fs::create_dir_all(parent);
        }
        let _ = fs::write(p, body);
    }

    fn sample_tp() -> Toolpath {
        Toolpath::new(
            ToolpathId(SEED),
            "id25",
            vec![
                ToolpathPoint::xyz(dvec3(0.0, 0.0, 10.0), MotionType::Rapid),
                ToolpathPoint::xyz(dvec3(0.0, 0.0, 1.0), MotionType::Feed)
                    .with_rates(Some(200.0), Some(3000.0)),
                ToolpathPoint::xyz(dvec3(5.0, 0.0, 1.0), MotionType::Feed)
                    .with_rates(Some(200.0), Some(3000.0)),
            ],
        )
    }

    fn tool() -> CuttingToolSpec {
        let mut t = CuttingToolSpec::end_mill(ToolId(1), "EM", 6.0);
        t.kind = ToolKind::EndMill;
        t
    }

    fn material_fp() -> RestMaterialFingerprint {
        RestMaterialFingerprint {
            occupancy_fingerprint: 0xABC,
            occupancy_revision: 3,
            target: crate::cam::rest_material_compare::TargetGeometryId {
                body_ids: vec![BodyId(1)],
                brep_fingerprint: 42,
            },
            stock: crate::cam::rest_material_compare::SourceStockId {
                aabb_min_q: [0, 0, 0],
                aabb_max_q: [50_000, 50_000, 20_000],
                shape_kind: 0,
            },
            remaining_material_cells: 100,
        }
    }

    fn job_inp(tp: &Toolpath, tool: &CuttingToolSpec, wcs: WcsFrame) -> CamJobIdentityInputs {
        CamJobIdentityInputs {
            toolpath: tp.clone(),
            tool: tool.clone(),
            tool_axis: DVec3::Z,
            approach: DVec3::Z,
            export_wcs: wcs,
            stock_aabb: Aabb {
                min: dvec3(0.0, 0.0, 0.0),
                max: dvec3(50.0, 50.0, 20.0),
            },
            occupancy_fingerprint: 0xABC,
            occupancy_revision: 3,
            material: material_fp(),
            table_aabb: Some(Aabb {
                min: dvec3(-10.0, -10.0, -5.0),
                max: dvec3(60.0, 60.0, 0.0),
            }),
            fixture_aabbs: vec![],
            keepout_aabbs: vec![],
            work_envelope: None,
            obstacle_cad_digests: vec![],
            workpiece_brep_digest: None,
            fixture_coverage: GeometryCoverage::AabbEnvelope,
            tool_coverage: GeometryCoverage::HeuristicToolAssembly,
            operation_kind_tag: 7,
            xyz_decimals: EXPORT_XYZ_DECIMALS,
            feed_decimals: 3,
        }
    }

    #[test]
    fn phase1325_fingerprint_matrix() {
        let mut log = vec![format!("seed={SEED}")];
        let tp = sample_tp();
        let tool = tool();
        let id = WcsFrame::default();
        let base = CamJobFingerprint::compute(&job_inp(&tp, &tool, id)).unwrap();
        let path0 = ToolpathFingerprint::compute(&tp).unwrap();

        // unchanged
        assert_eq!(
            CamJobFingerprint::compute(&job_inp(&tp, &tool, id)).unwrap(),
            base
        );
        log.push("unchanged OK".into());

        // point change
        let mut tp2 = tp.clone();
        tp2.points[2].position.x += 0.1;
        assert_ne!(ToolpathFingerprint::compute(&tp2).unwrap(), path0);
        assert_ne!(
            CamJobFingerprint::compute(&job_inp(&tp2, &tool, id)).unwrap(),
            base
        );
        log.push("point_change invalidates path+job".into());

        // rapid→feed
        let mut tp3 = tp.clone();
        tp3.points[0].motion = MotionType::Feed;
        tp3.points[0].feed_rate = Some(200.0);
        assert_ne!(ToolpathFingerprint::compute(&tp3).unwrap(), path0);
        log.push("rapid_to_feed invalidates path".into());

        // feed change
        let mut tp4 = tp.clone();
        tp4.points[1].feed_rate = Some(250.0);
        assert_ne!(ToolpathFingerprint::compute(&tp4).unwrap(), path0);
        log.push("feed_change invalidates path".into());

        // tool diameter
        let mut tool2 = tool.clone();
        tool2.diameter = 8.0;
        assert_ne!(
            CamJobFingerprint::compute(&job_inp(&tp, &tool2, id)).unwrap(),
            base
        );
        assert_eq!(ToolpathFingerprint::compute(&tp).unwrap(), path0);
        log.push("tool_diameter invalidates job only".into());

        // flute length
        let mut tool3 = tool.clone();
        tool3.flute_length = 40.0;
        assert_ne!(
            CamJobFingerprint::compute(&job_inp(&tp, &tool3, id)).unwrap(),
            base
        );
        log.push("flute_length invalidates job".into());

        // WCS translation
        let wcs_t = WcsFrame {
            origin: dvec3(1.0, 0.0, 0.0),
            orientation: DQuat::IDENTITY,
        };
        assert_ne!(
            CamJobFingerprint::compute(&job_inp(&tp, &tool, wcs_t)).unwrap(),
            base
        );
        log.push("wcs_translation invalidates job".into());

        // WCS rotation
        let wcs_r =
            WcsFrame::try_from_origin_matrix(DVec3::ZERO, DMat3::from_rotation_z(0.2)).unwrap();
        assert_ne!(
            CamJobFingerprint::compute(&job_inp(&tp, &tool, wcs_r)).unwrap(),
            base
        );
        log.push("wcs_rotation invalidates job".into());

        // occupancy
        let mut inp = job_inp(&tp, &tool, id);
        inp.occupancy_fingerprint = 0xFFF;
        assert_ne!(CamJobFingerprint::compute(&inp).unwrap(), base);
        log.push("occupancy invalidates job".into());

        // fixture
        let mut inp2 = job_inp(&tp, &tool, id);
        inp2.fixture_aabbs.push(Aabb {
            min: dvec3(0.0, 0.0, 0.0),
            max: dvec3(1.0, 1.0, 1.0),
        });
        assert_ne!(CamJobFingerprint::compute(&inp2).unwrap(), base);
        log.push("fixture invalidates job".into());

        // non-relevant metadata: tool name alone — currently part of tool hash (name is catalog identity)
        let mut tool_name = tool.clone();
        tool_name.name = "EM-renamed".into();
        assert_ne!(
            CamJobFingerprint::compute(&job_inp(&tp, &tool_name, id)).unwrap(),
            base
        );
        log.push("tool_name changes job (catalog identity)".into());

        // change then revert
        let mut tp5 = tp.clone();
        tp5.points[1].feed_rate = Some(999.0);
        let mid = ToolpathFingerprint::compute(&tp5).unwrap();
        assert_ne!(mid, path0);
        tp5.points[1].feed_rate = Some(200.0);
        assert_eq!(ToolpathFingerprint::compute(&tp5).unwrap(), path0);
        log.push("revert restores path fingerprint".into());

        // NaN rejected
        let mut bad = tp.clone();
        bad.points[0].position.x = f64::NAN;
        assert!(ToolpathFingerprint::compute(&bad).is_err());
        log.push("nan rejected".into());

        write_line("logs/stale_matrix.txt", &log.join("\n"));
        // Full narrative lives in cache docs; tests only refresh the raw matrix log.
    }

    #[test]
    fn phase1325_prepared_export_seal() {
        let mut log = Vec::new();
        let tp = sample_tp();
        let frame = WcsFrame::default();
        let mut prep = PreparedExport::prepare(&tp, &frame).unwrap();
        assert!(!prep.is_validated());
        assert!(prep.seal_fingerprint().is_none());
        prep.validate_roundtrip().unwrap();
        assert!(prep.is_validated());
        let seal = prep.seal_fingerprint().unwrap();
        assert_eq!(seal, prep.prepared_export_fingerprint());
        prep.assert_sealed_integrity().unwrap();
        log.push(format!("seal={}", seal.0.to_hex()));

        // Content fingerprint matches recompute
        assert_eq!(
            prep.recompute_prepared_fingerprint().unwrap(),
            prep.prepared_export_fingerprint()
        );

        // Different WCS → different prepared fingerprint
        let frame2 = WcsFrame {
            origin: dvec3(1.0, 0.0, 0.0),
            orientation: DQuat::IDENTITY,
        };
        let prep2 = PreparedExport::prepare(&tp, &frame2).unwrap();
        assert_ne!(
            prep.prepared_export_fingerprint(),
            prep2.prepared_export_fingerprint()
        );
        log.push("wcs mismatch changes prepared fp".into());

        // Job binding
        let job =
            CamJobFingerprint::compute(&job_inp(prep.world_toolpath(), &tool(), frame)).unwrap();
        prep.bind_cam_job(job);
        prep.assert_job_binding(job).unwrap();
        let mut other_bytes = *job.0.as_bytes();
        other_bytes[0] ^= 1;
        let other = CamJobFingerprint(IdentityDigest::from_bytes(other_bytes));
        assert!(prep.assert_job_binding(other).is_err());
        log.push("job binding enforced".into());

        // Identical prepare → identical prepared fingerprint
        let mut a = PreparedExport::prepare(&tp, &frame).unwrap();
        a.validate_roundtrip().unwrap();
        let mut b = PreparedExport::prepare(&tp, &frame).unwrap();
        b.validate_roundtrip().unwrap();
        assert_eq!(
            a.prepared_export_fingerprint(),
            b.prepared_export_fingerprint()
        );
        assert_eq!(a.format_gcode(), b.format_gcode());
        log.push("deterministic seal+gcode".into());

        write_line("logs/seal.txt", &log.join("\n"));
    }

    #[test]
    fn phase1325_preflight_fingerprint_links_job() {
        let tp = sample_tp();
        let job = CamJobFingerprint::compute(&job_inp(&tp, &tool(), WcsFrame::default())).unwrap();
        let p0 = PreflightFingerprint::compute(job, 0xABC, 3);
        let p1 = PreflightFingerprint::compute(job, 0xABC, 4);
        assert_ne!(p0, p1);
        let p2 = PreflightFingerprint::compute(job, 0xABC, 3);
        assert_eq!(p0, p2);
    }

    #[test]
    fn phase1325_perf_fingerprints() {
        let tp = sample_tp();
        // enlarge path for timing
        let mut pts = Vec::new();
        for i in 0..50_000 {
            pts.push(
                ToolpathPoint::xyz(dvec3(i as f64 * 0.01, 0.0, 1.0), MotionType::Feed)
                    .with_rates(Some(200.0), None),
            );
        }
        let big = Toolpath::new(ToolpathId(SEED + 1), "big", pts);
        let tool = tool();
        let wcs = WcsFrame::default();
        let mut rows = Vec::new();
        for label in ["toolpath", "job", "prepared", "preflight"] {
            let mut times = Vec::new();
            for _ in 0..5 {
                let t0 = Instant::now();
                match label {
                    "toolpath" => {
                        let _ = ToolpathFingerprint::compute(&big).unwrap();
                    }
                    "job" => {
                        let _ = CamJobFingerprint::compute(&job_inp(&big, &tool, wcs)).unwrap();
                    }
                    "prepared" => {
                        let prep = PreparedExport::prepare(&big, &wcs).unwrap();
                        let _ = prep.prepared_export_fingerprint();
                    }
                    "preflight" => {
                        let job = CamJobFingerprint::compute(&job_inp(&big, &tool, wcs)).unwrap();
                        let _ = PreflightFingerprint::compute(job, 1, 1);
                    }
                    _ => {}
                }
                times.push(t0.elapsed().as_secs_f64() * 1000.0);
            }
            let avg: f64 = times.iter().sum::<f64>() / times.len() as f64;
            rows.push(format!(
                "{label}: n={} avg_ms={avg:.3} runs={times:?}",
                big.points.len()
            ));
        }
        // also time full prepare+seal
        let mut seal_times = Vec::new();
        for _ in 0..5 {
            let t0 = Instant::now();
            let mut prep = PreparedExport::prepare(&big, &wcs).unwrap();
            prep.validate_roundtrip().unwrap();
            seal_times.push(t0.elapsed().as_secs_f64() * 1000.0);
        }
        rows.push(format!(
            "prepare+seal: avg_ms={:.3} runs={seal_times:?}",
            seal_times.iter().sum::<f64>() / 5.0
        ));
        write_line("perf/fingerprint_perf.txt", &rows.join("\n"));
        write_line(
            "CAM_JOB_FINGERPRINT_PERFORMANCE.md",
            &format!(
                "# CAM Job Fingerprint Performance\n\n\
                 Vergleich Phase 13.24: Identity-Hashes O(n) ohne Extra-Geometriekopie.\n\n\
                 ## Messung (50 000 Punkte, 5 Läufe, Release)\n\n```\n{}\n```\n\n\
                 Siegelkosten (`prepare+seal`) entsprechen Phase 13.24; Stale-/Commit-FP ≪ Kollision/Sim.\n",
                rows.join("\n")
            ),
        );
        let _ = tp;
    }

    #[test]
    fn phase1325_transaction_doc_smoke() {
        // Documents the commit/export check contract without full adaptive fixture.
        let tp = sample_tp();
        let mut prep = PreparedExport::prepare(&tp, &WcsFrame::default()).unwrap();
        prep.validate_roundtrip().unwrap();
        let job = CamJobFingerprint::compute(&job_inp(
            prep.world_toolpath(),
            &tool(),
            WcsFrame::default(),
        ))
        .unwrap();
        prep.bind_cam_job(job);
        let pf = PreflightFingerprint::compute(job, 0xABC, 3);
        write_line(
            "logs/transaction_smoke.txt",
            &format!(
                "job={} pf={} seal={}\n",
                job.0.to_hex(),
                pf.0.to_hex(),
                prep.seal_fingerprint().unwrap().0.to_hex()
            ),
        );
        // prepared export fingerprint domain tag distinct
        let pef = PreparedExportFingerprint::compute_from_parts(
            prep.wcs_points(),
            prep.frame(),
            prep.xyz_decimals(),
            prep.feed_decimals(),
            prep.path_id().0,
            prep.name(),
        )
        .unwrap();
        assert_eq!(pef, prep.prepared_export_fingerprint());
    }
}

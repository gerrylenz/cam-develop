//! Phase 12.4 — Octree lifecycle decoupling (lazy + content cache) and Seek performance.

#[cfg(test)]
mod tests {
    use crate::cad::kernel::OcctKernel;
    use crate::cad::step_importer::StepImporter;
    use crate::cam::engine::CamEngine;
    use crate::cam::heightfield::RemovalProfile;
    use crate::cam::octree::AdaptiveOctree;
    use crate::cam::reference::{point_in_flat_end, sweep_removed_volume_highres};
    use crate::cam::rest_volume3d::RestVolume3D;
    use crate::cam::session::CamSession;
    use crate::cam::stock::StockBox;
    use crate::cam::tool::ToolKind;
    use crate::cam::toolpath::{MotionType, Toolpath, ToolpathPoint};
    use crate::geometry::bounding_box::Aabb;
    use crate::scene::object_id::{MeshId, ToolpathId};
    use crate::scene::scene::Scene;
    use glam::{DVec3, dvec3};
    use std::io::Write;
    use std::path::{Path, PathBuf};

    fn out_dir() -> PathBuf {
        crate::cam::cache_dir().join("phase12_4")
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

    fn median(xs: &mut [f64]) -> f64 {
        xs.sort_by(|a, b| a.partial_cmp(b).unwrap());
        xs[xs.len() / 2]
    }

    fn stddev(xs: &[f64], mean: f64) -> f64 {
        if xs.len() < 2 {
            return 0.0;
        }
        let v = xs.iter().map(|x| (x - mean).powi(2)).sum::<f64>() / xs.len() as f64;
        v.sqrt()
    }

    fn run_pipeline(step: &Path, cell: f64) -> (CamSession, CamEngine, Scene) {
        let (mut doc, mut scene) = StepImporter::new(OcctKernel::new())
            .import(step, 0.2)
            .unwrap();
        let mut engine = CamEngine::new();
        engine.run_recognition(&mut doc).unwrap();
        let mut cam = CamSession::new();
        cam.show_remaining_mesh = true;
        cam.remaining_mesh_from_rest3d = true;
        cam.rest3d_max_cell_mm = cell;
        cam.show_octree = false;
        cam.run_gui_plan_pipeline(&mut engine, &mut scene, doc.bounding_box, true)
            .unwrap();
        (cam, engine, scene)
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

    // ── A) Consumer audit (documented artifact) ─────────────────────────────

    #[test]

    #[ignore = "Messstudie: schreibt nur einen Bericht, prüft nichts — gezielt mit --ignored starten"]
    fn phase124_consumer_audit() {
        let _ = std::fs::remove_file(out_dir().join("consumer_audit.txt"));
        write_line(
            "consumer_audit.txt",
            "Consumer | Datenbedarf | Octree zwingend? | Alternative",
        );
        write_line(
            "consumer_audit.txt",
            "GUI-Overlay (show_octree) | Wire-Blätter | ja für Overlay | Lazy ensure bei Checkbox",
        );
        write_line(
            "consumer_audit.txt",
            "tip_octree_clearance | SDF sample | nein (optional) | None wenn kein aktueller Octree",
        );
        write_line(
            "consumer_audit.txt",
            "Materialabfrage exact | RestVolume3D.occupied | nein | query_material_exact → Rest3D",
        );
        write_line(
            "consumer_audit.txt",
            "may_contain_material | Octree SpatialVolume | nur wenn Consumer Tree hat | konservativ",
        );
        write_line(
            "consumer_audit.txt",
            "Restmesh produktiv | RestVolume3D.to_render_mesh | nein | Occupancy-Autorität",
        );
        write_line(
            "consumer_audit.txt",
            "Adaptive Restmesh | Octree+Index | ja (optional API) | nicht produktiv",
        );
        write_line(
            "consumer_audit.txt",
            "CAM-Kollision | HeightField / Stock AABB | nein | check_tip_full_with_tool_ex",
        );
        write_line(
            "consumer_audit.txt",
            "OccupancyGrid Overlay | Voxel-Wire | nein für Octree | eigene Ableitung",
        );
        write_line(
            "consumer_audit.txt",
            "Debug/Diagnose BoundAdaptiveOctree | Tests | ja in Tests | OccupancySourceId",
        );
        write_line(
            "consumer_audit.txt",
            "FINDING: rebuild_octree ran on EVERY seek even with show_octree=false → Phase 12.3 gap.",
        );
        write_line(
            "consumer_audit.txt",
            "DECISION: Variant A Lazy + Variant B content-fingerprint Cache. No background (C).",
        );
    }

    // ── B) Lazy / cache behaviour ───────────────────────────────────────────

    #[test]
    fn phase124_lazy_and_cache() {
        let _ = std::fs::remove_file(out_dir().join("lazy_cache.txt"));
        let step = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/phase8/plan_rect.step");
        let (mut cam, engine, mut scene) = run_pipeline(&step, 2.5);
        let tid = cam.preferred_playback_toolpath(&engine).unwrap();
        cam.playback_cumulative = true;
        cam.active_toolpath = Some(tid);
        cam.show_octree = false;
        cam.octree_max_depth = 4;
        cam.playback.progress = 0.5;
        let p1 = cam.rebuild_rest_material_profiled(&mut scene, true);
        assert!(p1.octree_skipped, "seek without demand must skip octree");
        assert!(!p1.octree_built);
        assert!(cam.octree.is_none());
        write_line(
            "lazy_cache.txt",
            &format!(
                "seek_no_demand skipped={} built={} total={:.1} oct_build={:.1}",
                p1.octree_skipped, p1.octree_built, p1.total_ms, p1.octree_build_ms
            ),
        );

        // First consumer triggers build (blocking wait for tests).
        assert!(cam.ensure_octree_blocking());
        assert!(cam.octree.is_some());
        assert!(cam.octree_is_current());
        write_line("lazy_cache.txt", "first_ensure built=1 current=1");

        // Identical occupancy seek → cache hit, no rebuild even if demanded.
        cam.show_octree = true;
        let snap = cam.rest3d.as_ref().unwrap().occupancy_snapshot();
        let rem = cam.rest3d.as_ref().unwrap().removed_volume_mm3();
        let p2 = cam.rebuild_rest_material_profiled(&mut scene, false);
        let snap2 = cam.rest3d.as_ref().unwrap().occupancy_snapshot();
        assert_eq!(snap, snap2, "identical progress must keep occupancy bits");
        assert!((rem - cam.rest3d.as_ref().unwrap().removed_volume_mm3()).abs() < 1e-9);
        assert!(
            p2.octree_cache_hit,
            "identical content must cache-hit; miss={}",
            p2.octree_cache_miss
        );
        assert!(!p2.octree_built);
        write_line(
            "lazy_cache.txt",
            &format!(
                "seek_identical_demand hit={} built={} total={:.1} oct={:.1}",
                p2.octree_cache_hit, p2.octree_built, p2.total_ms, p2.octree_build_ms
            ),
        );

        // Explicit invalidate → next demanded seek is a cache miss; Phase 12.5 starts async.
        cam.invalidate_octree();
        assert!(cam.octree.is_none());
        let p3 = cam.rebuild_rest_material_profiled(&mut scene, false);
        assert!(p3.octree_cache_miss);
        assert!(
            cam.octree_lifecycle().is_building() || cam.octree_is_current(),
            "demand seek must start async build or already be ready"
        );
        assert!(cam.ensure_octree_blocking());
        assert!(cam.octree_is_current());
        write_line(
            "lazy_cache.txt",
            &format!(
                "after_invalidate miss={} async_then_ready=1 nodes={} leaves={}",
                p3.octree_cache_miss,
                cam.octree.as_ref().map(|t| t.node_count()).unwrap_or(0),
                cam.octree.as_ref().map(|t| t.leaf_count).unwrap_or(0)
            ),
        );

        // Content change (seek 0% after mid) → miss when fingerprints differ.
        let fp_mid = cam.rest3d.as_ref().unwrap().occupancy_content_fingerprint();
        cam.playback.progress = 0.0;
        let p3b = cam.rebuild_rest_material_profiled(&mut scene, false);
        let fp0 = cam.rest3d.as_ref().unwrap().occupancy_content_fingerprint();
        write_line(
            "lazy_cache.txt",
            &format!(
                "seek_0_vs_mid fp_changed={} miss={} built={} oct_build={:.1}",
                fp_mid != fp0,
                p3b.octree_cache_miss,
                p3b.octree_built,
                p3b.octree_build_ms
            ),
        );
        if fp_mid != fp0 {
            // Phase 12.5: a demanded seek builds asynchronously — a miss
            // starts the build (or finds it done), the tree follows.
            assert!(p3b.octree_cache_miss);
            assert!(
                cam.octree_lifecycle().is_building() || cam.octree_is_current(),
                "changed content must start an async build"
            );
            assert!(cam.ensure_octree_blocking());
            assert!(cam.octree_is_current());
        }

        // Depth change → miss (same occupancy content, different cache key).
        // Stay shallow (3) to keep CI time bounded.
        cam.octree_max_depth = 3;
        assert!(cam.ensure_octree_blocking(), "depth change must rebuild");
        assert!(cam.octree_is_current());
        write_line(
            "lazy_cache.txt",
            &format!("depth_change ensure_built=1 depth={}", cam.octree_max_depth),
        );

        // Switch to a tiny synthetic stock for raster miss (avoids huge STEP octrees).
        let stock = box_stock();
        cam.stock = Some(stock.clone());
        cam.rest3d = Some(RestVolume3D::from_stock(&stock, 2.5));
        cam.octree_max_depth = 4;
        cam.show_octree = true;
        cam.invalidate_octree();
        assert!(cam.ensure_octree_blocking());
        let fp_before = cam.rest3d.as_ref().unwrap().occupancy_content_fingerprint();
        cam.rest3d = Some(RestVolume3D::from_stock(&stock, 1.25));
        let fp_after = cam.rest3d.as_ref().unwrap().occupancy_content_fingerprint();
        assert_ne!(fp_before, fp_after);
        assert!(!cam.octree_is_current());
        assert!(cam.ensure_octree_blocking());
        assert!(cam.octree_is_current());
        write_line(
            "lazy_cache.txt",
            "raster_change_synthetic miss_then_rebuild=1",
        );

        cam.invalidate_octree();
        assert!(cam.octree.is_none());
        write_line("lazy_cache.txt", "invalidate clears tree");
        let _ = scene;
    }

    // ── C) Exact query without octree ───────────────────────────────────────

    #[test]
    fn phase124_exact_query_without_octree() {
        let stock = box_stock();
        let mut vol = RestVolume3D::from_stock(&stock, 2.0);
        let tip = dvec3(20.0, 20.0, 10.0);
        vol.carve_flat_cylinder(tip, DVec3::Z, 5.0, 8.0);
        // Exact authority is RestVolume3D — no tree required.
        // U4: FlatEnd body from the tip along +axis; below the tip stays.
        let cell = vol.world_to_cell(tip + DVec3::Z * 2.0).unwrap();
        assert!(!vol.is_occupied(cell.0, cell.1, cell.2));
        let below = vol.world_to_cell(tip - DVec3::Z * 3.0).unwrap();
        assert!(vol.is_occupied(below.0, below.1, below.2));
        let outside = vol.world_to_cell(dvec3(2.0, 2.0, 2.0)).unwrap();
        assert!(vol.is_occupied(outside.0, outside.1, outside.2));
        // Conservative octree query only when tree exists.
        let tree = AdaptiveOctree::from_rest_volume3d(&vol, 4);
        let p = tip + DVec3::Z * 2.0;
        let exact = tree.query_material_exact(&vol, p);
        assert_eq!(exact.material, crate::cam::octree::MaterialOccupancy::Empty);
        write_line("exact_query.txt", "exact_without_forcing_session_octree ok");
    }

    // ── D) Occupancy bit-equality before/after decoupling path ──────────────

    #[test]
    fn phase124_occupancy_bit_equality() {
        let _ = std::fs::remove_file(out_dir().join("occupancy_eq.txt"));
        let stock = box_stock();
        let tp = Toolpath::new(
            ToolpathId(1),
            "fe",
            vec![
                ToolpathPoint::xyz(dvec3(10.0, 20.0, 10.0), MotionType::Feed),
                ToolpathPoint::xyz(dvec3(30.0, 20.0, 10.0), MotionType::Feed),
                ToolpathPoint::xyz(dvec3(30.0, 30.0, 10.0), MotionType::Feed),
            ],
        );
        let mut a = RestVolume3D::from_stock(&stock, 1.25);
        a.apply_toolpath_append(&tp, 1.0, 4.0, DVec3::Z, RemovalProfile::FlatEnd, 8.0);
        let mut b = RestVolume3D::from_stock(&stock, 1.25);
        b.apply_toolpath_append(&tp, 1.0, 4.0, DVec3::Z, RemovalProfile::FlatEnd, 8.0);
        // Building octree must not mutate occupancy.
        let before = a.occupancy_snapshot();
        let rem = a.removed_volume_mm3();
        let mesh_a = a.to_render_mesh(MeshId(1));
        let _tree = AdaptiveOctree::from_rest_volume3d(&a, 5);
        assert_eq!(before, a.occupancy_snapshot());
        assert!((rem - a.removed_volume_mm3()).abs() < 1e-12);
        assert_eq!(before, b.occupancy_snapshot());
        let mesh_b = b.to_render_mesh(MeshId(2));
        // Geometric equality: same verts as sets (order may match too for deterministic mesher).
        assert_eq!(mesh_a.vertices.len(), mesh_b.vertices.len());
        assert_eq!(mesh_a.indices.len(), mesh_b.indices.len());
        write_line(
            "occupancy_eq.txt",
            &format!(
                "bits_eq=1 removed={rem:.3} verts={} tris={}",
                mesh_a.vertices.len(),
                mesh_a.indices.len() / 3
            ),
        );
    }

    // ── E) Seek A→B→A + geometric refs ──────────────────────────────────────

    #[test]
    fn phase124_seek_aba_and_geometry() {
        let _ = std::fs::remove_file(out_dir().join("aba_geom.txt"));
        let step =
            PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/phase8/pocket_island.step");
        let (mut cam, engine, mut scene) = run_pipeline(&step, 2.5);
        let tid = cam.preferred_playback_toolpath(&engine).unwrap();
        cam.active_toolpath = Some(tid);
        cam.playback_cumulative = true;
        cam.show_octree = false;

        cam.playback.progress = 0.0;
        let _ = cam.rebuild_rest_material_profiled(&mut scene, true);
        let snap_a = cam.rest3d.as_ref().unwrap().occupancy_snapshot();
        let rem_a = cam.rest3d.as_ref().unwrap().removed_volume_mm3();
        let fp_a = cam.rest3d.as_ref().unwrap().occupancy_content_fingerprint();

        cam.playback.progress = 1.0;
        let _ = cam.rebuild_rest_material_profiled(&mut scene, false);
        let snap_b = cam.rest3d.as_ref().unwrap().occupancy_snapshot();
        let rem_b = cam.rest3d.as_ref().unwrap().removed_volume_mm3();
        assert_ne!(
            snap_a, snap_b,
            "0% vs 100% must differ (rem_a={rem_a} rem_b={rem_b})"
        );

        cam.playback.progress = 0.0;
        let p = cam.rebuild_rest_material_profiled(&mut scene, false);
        let snap_a2 = cam.rest3d.as_ref().unwrap().occupancy_snapshot();
        let rem_a2 = cam.rest3d.as_ref().unwrap().removed_volume_mm3();
        let fp_a2 = cam.rest3d.as_ref().unwrap().occupancy_content_fingerprint();
        assert_eq!(snap_a, snap_a2);
        assert!((rem_a - rem_a2).abs() < 1e-9);
        assert_eq!(fp_a, fp_a2);
        assert!(p.octree_skipped);
        write_line(
            "aba_geom.txt",
            &format!(
                "aba_bits_eq=1 rem_a={rem_a:.1} rem_b={rem_b:.1} octree_skipped={}",
                p.octree_skipped
            ),
        );

        // Analytic FlatEnd + multi-seg + gates
        let stock = box_stock();
        let r = 5.0;
        let flute = 10.0;
        let analytic = std::f64::consts::PI * r * r * flute;
        let mut v = RestVolume3D::from_stock(&stock, 1.25);
        let before = v.remaining_volume_mm3();
        v.carve_flat_cylinder(dvec3(20.0, 20.0, 10.0), DVec3::Z, r, flute);
        let removed = before - v.remaining_volume_mm3();
        let rel = (removed - analytic).abs() / analytic;
        assert!(rel < 0.55);
        assert!(point_in_flat_end(
            dvec3(20.0, 20.0, 12.0),
            dvec3(20.0, 20.0, 10.0),
            DVec3::Z,
            r,
            flute
        ));
        assert!(!point_in_flat_end(
            dvec3(20.0, 20.0, 8.0),
            dvec3(20.0, 20.0, 10.0),
            DVec3::Z,
            r,
            flute
        ));
        assert_eq!(
            RemovalProfile::from_tool_kind(ToolKind::BullNose),
            RemovalProfile::Unsupported
        );
        write_line(
            "aba_geom.txt",
            &format!("analytic_flatend rel={rel:.4} bullmill=Unsupported"),
        );
    }

    // ── F) Performance matrix ───────────────────────────────────────────────

    #[test]
    fn phase124_seek_performance_matrix() {
        let _ = std::fs::remove_file(out_dir().join("seek_perf.txt"));
        let fixtures = [
            ("plan_rect", "testdata/phase8/plan_rect.step"),
            ("pocket_island", "testdata/phase8/pocket_island.step"),
            ("slot_rounded", "testdata/phase8/slot_rounded.step"),
            ("pocket_tilt_20", "testdata/phase9/pocket_tilt_20.step"),
            ("multi_orient", "testdata/phase9/multi_orient.step"),
        ];
        let root = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
        // Phase 12.3 median totals @50% (from seek_budget) for comparison notes.
        let p123_50 = [
            ("plan_rect", 20.86),
            ("pocket_island", 1951.79),
            ("slot_rounded", 2112.70),
            ("pocket_tilt_20", 690.02),
            ("multi_orient", 1408.27),
        ];

        for (name, rel) in fixtures {
            let step = root.join(rel);
            let (mut cam, engine, mut scene) = run_pipeline(&step, 2.5);
            let tid = cam
                .preferred_playback_toolpath(&engine)
                .or_else(|| cam.toolpaths.keys().next().copied());
            let Some(tid) = tid else {
                write_line("seek_perf.txt", &format!("{name} SKIP"));
                continue;
            };
            cam.playback_cumulative = true;
            cam.active_toolpath = Some(tid);
            let n_paths = cam.toolpaths.len();
            let n_segs = cam
                .toolpaths
                .get(&tid)
                .map(|p| p.points.windows(2).count())
                .unwrap_or(0);

            for &demand in &[false, true] {
                cam.show_octree = demand;
                cam.playback.progress = 0.5;
                let _ = cam.rebuild_rest_material_profiled(&mut scene, true); // warm
                if demand {
                    let _ = cam.ensure_octree_blocking();
                }
                for &p in &[0.0_f64, 0.25, 0.5, 0.75, 1.0] {
                    let mut totals = Vec::new();
                    let mut sample = None;
                    for run in 0..5 {
                        cam.playback.progress = p;
                        let prof = cam.rebuild_rest_material_profiled(&mut scene, false);
                        totals.push(prof.total_ms);
                        if run == 4 {
                            sample = Some(prof);
                        }
                    }
                    // Repeat identical occupancy seek (cache)
                    cam.playback.progress = p;
                    let rep = cam.rebuild_rest_material_profiled(&mut scene, false);

                    let med = median(&mut totals.clone());
                    let min = totals.iter().cloned().fold(f64::INFINITY, f64::min);
                    let max = totals.iter().cloned().fold(0.0_f64, f64::max);
                    let mean = totals.iter().sum::<f64>() / totals.len() as f64;
                    let sd = stddev(&totals, mean);
                    let s = sample.unwrap();
                    let p123 = p123_50
                        .iter()
                        .find(|(n, _)| *n == name)
                        .map(|(_, v)| *v)
                        .unwrap_or(0.0);
                    write_line(
                        "seek_perf.txt",
                        &format!(
                            "{name} demand_octree={demand} seek={p:.2} n_paths={n_paths} n_segs={n_segs} \
                             grid={}x{}x{} occ={} \
                             median={med:.2} min={min:.2} max={max:.2} std={sd:.2} \
                             rest3d_c={:.2} hf={:.2} occ_ms={:.2} \
                             oct_build={:.2} oct_lookup={:.3} hit={} miss={} built={} skipped={} \
                             nodes={} leaves={} mesh={:.2} accounted={:.2} unacc={:.2} \
                             p123_50_ref={p123:.1} repeat_hit={} repeat_total={:.2} \
                             gpu=NOT_MEASURED ui=NOT_MEASURED scene_sync=NOT_MEASURED",
                            s.grid[0],
                            s.grid[1],
                            s.grid[2],
                            s.occupied,
                            s.rest3d_carve_ms,
                            s.heightfield_ms,
                            s.occupancy_ms,
                            s.octree_build_ms,
                            s.octree_cache_lookup_ms,
                            s.octree_cache_hit,
                            s.octree_cache_miss,
                            s.octree_built,
                            s.octree_skipped,
                            s.octree_nodes,
                            s.octree_leaves,
                            s.mesh_ms,
                            s.accounted_ms,
                            s.unaccounted_ms,
                            rep.octree_cache_hit,
                            rep.total_ms
                        ),
                    );
                    assert!(s.unaccounted_ms < (5.0_f64).max(0.05 * s.total_ms));
                    if !demand {
                        assert!(
                            s.octree_skipped || (s.octree_cache_hit && !s.octree_built),
                            "no-demand seek must skip or reuse without build"
                        );
                        assert!(!s.octree_built);
                    }
                }
            }
        }

        // Assert measurable win on heavy fixtures without demand @50%.
        let heavy = std::fs::read_to_string(out_dir().join("seek_perf.txt")).unwrap();
        for (name, p123) in [("pocket_island", 1951.79), ("slot_rounded", 2112.70)] {
            let line = heavy
                .lines()
                .find(|l| l.starts_with(&format!("{name} demand_octree=false seek=0.50")))
                .expect(name);
            // parse median=
            let med: f64 = line
                .split_whitespace()
                .find_map(|t| t.strip_prefix("median=").and_then(|s| s.parse().ok()))
                .unwrap();
            assert!(
                med < p123 * 0.25,
                "{name}: expected seek without octree << phase12.3 ({med} vs {p123})"
            );
            write_line(
                "seek_perf.txt",
                &format!(
                    "{name}_SPEEDUP_no_octree median={med:.1} p123={p123:.1} ratio={:.3}",
                    med / p123
                ),
            );
        }
    }

    // ── G) Empty / near-empty ───────────────────────────────────────────────

    #[test]
    fn phase124_empty_near_empty() {
        let stock = box_stock();
        let empty = RestVolume3D::from_stock(&stock, 2.0);
        // force empty
        let mut e = empty.clone();
        for iz in 0..e.nz {
            for iy in 0..e.ny {
                for ix in 0..e.nx {
                    e.set_occupied(ix, iy, iz, false);
                }
            }
        }
        let tree = AdaptiveOctree::from_rest_volume3d_ex(&e, 3, false);
        assert_eq!(tree.leaf_count > 0 || tree.node_count() >= 1, true);
        let mesh = e.to_render_mesh(MeshId(9));
        assert!(mesh.vertices.is_empty());
        write_line("empty.txt", "empty_mesh_ok=1");
    }

    // ── H) slot_rounded / pocket refs still agree at sim grid ───────────────

    #[test]
    fn phase124_volume_refs_unchanged() {
        let stock = box_stock();
        let tp = Toolpath::new(
            ToolpathId(1),
            "fe",
            vec![
                ToolpathPoint::xyz(dvec3(10.0, 20.0, 10.0), MotionType::Feed),
                ToolpathPoint::xyz(dvec3(30.0, 20.0, 10.0), MotionType::Feed),
                ToolpathPoint::xyz(dvec3(30.0, 30.0, 10.0), MotionType::Feed),
            ],
        );
        let href = sweep_removed_volume_highres(
            &stock,
            &[(tp.clone(), 1.0, 4.0, DVec3::Z, RemovalProfile::FlatEnd, 8.0)],
            0.5,
        );
        let mut sim = RestVolume3D::from_stock(&stock, 1.25);
        sim.apply_toolpath_append(&tp, 1.0, 4.0, DVec3::Z, RemovalProfile::FlatEnd, 8.0);
        let rel = (sim.removed_volume_mm3() - href.removed_mm3).abs() / href.removed_mm3.max(1.0);
        // Same class as Phase 12.2/12.3 (~11%); must not regress into carve bug.
        assert!(rel > 0.05 && rel < 0.40, "rel={rel}");
        write_line(
            "volume_refs.txt",
            &format!(
                "flatend_multiseg sim={:.1} ref={:.1} rel={rel:.4}",
                sim.removed_volume_mm3(),
                href.removed_mm3
            ),
        );
    }
}

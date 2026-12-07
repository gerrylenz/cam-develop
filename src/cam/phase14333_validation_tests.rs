//! Phase 14.33.3 — Face coverage root-cause + keepout origin on feature_gallery.step.
#![cfg(test)]

mod phase14333 {
    use crate::cad::kernel::OcctKernel;
    use crate::cad::step_importer::StepImporter;
    use crate::cam::cut_frame::CutFrame;
    use crate::cam::engine::CamEngine;
    use crate::cam::feature::FeatureKind;
    use crate::cam::heightfield::HeightField;
    use crate::cam::material_side::facing_target_z;
    use crate::cam::operations::OperationKind;
    use crate::cam::safety_overlay::{CamSafetyOverlay, SafetyGeometry, SafetyVisibilityKind};
    use crate::cam::stock::StockBox;
    use crate::cam::tool::CuttingToolSpec;
    use crate::cam::toolpath::MotionType;
    use crate::cam::toolpath_gen::keepout::{KeepOut, keepouts_xy_frame};
    use crate::cam::toolpath_gen::{
        cut_frame_for_job, face_region_polygon, face_zigzag_unfiltered,
        face_zigzag_unfiltered_with_rest, filter_path_material_engagement, stock_overhang_local,
        tool_engages_material,
    };
    use crate::geometry::bounding_box::Aabb;
    use crate::scene::object_id::{ToolId, ToolpathId};
    use glam::DVec3;
    use std::collections::HashMap;
    use std::fs;
    use std::path::PathBuf;
    use std::sync::atomic::{AtomicU64, Ordering};

    static SEQ: AtomicU64 = AtomicU64::new(1);

    fn out_dir() -> PathBuf {
        let p = PathBuf::from(std::env::var("HOME").unwrap_or_else(|_| ".".into()))
            .join(".cache/cam-develop/phase14_33_3/tests");
        let _ = fs::create_dir_all(&p);
        p
    }

    fn gallery_step() -> PathBuf {
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/feature_gallery.step")
    }

    fn load_gallery() -> (CamEngine, PathBuf, tempfile::NamedTempFile, Aabb) {
        let path = gallery_step();
        assert!(path.exists(), "missing {}", path.display());
        let (mut doc, _) = StepImporter::new(OcctKernel::new())
            .import(&path, 0.2)
            .expect("import feature_gallery");
        let mut engine = CamEngine::new();
        let _ = engine.run_recognition(&mut doc).unwrap();
        let body = doc.bodies.first().expect("body");
        let tmp = tempfile::Builder::new()
            .prefix("p14333_gallery_")
            .suffix(".brep")
            .tempfile()
            .unwrap();
        fs::write(tmp.path(), body.occt_shape.brep_bytes()).unwrap();
        let bb = body.bounding_box.expect("body bounding_box");
        (engine, tmp.path().to_path_buf(), tmp, bb)
    }

    fn top_face<'a>(engine: &'a CamEngine) -> &'a crate::cam::feature::CamFeature {
        engine
            .features
            .iter()
            .filter(|f| f.kind == FeatureKind::PlanarFace)
            .filter(|f| f.orientation.z > 0.7)
            .max_by(|a, b| {
                a.inner_boundary_polylines
                    .len()
                    .cmp(&b.inner_boundary_polylines.len())
                    .then(
                        a.dimensions
                            .primary
                            .partial_cmp(&b.dimensions.primary)
                            .unwrap_or(std::cmp::Ordering::Equal),
                    )
            })
            .expect("top face")
    }

    /// Coverage from **tool contact disks along feed segments** (not waypoints only).
    fn coverage_raster(
        face: &crate::cam::feature::CamFeature,
        frame: &CutFrame,
        tp: &crate::cam::toolpath::Toolpath,
        kos: &[KeepOut],
        tool_r: f64,
        step: f64,
    ) -> (usize, usize, usize, usize, f64, f64) {
        // Dense tip samples along each Feed→Feed segment (≤ tool_r/2).
        let mut samples: Vec<(f64, f64)> = Vec::new();
        let mut prev: Option<(f64, f64)> = None;
        for p in &tp.points {
            if p.motion != MotionType::Feed {
                prev = None;
                continue;
            }
            let d = p.position - frame.origin;
            let x = d.dot(frame.x);
            let y = d.dot(frame.y);
            if let Some((px, py)) = prev {
                let len = (x - px).hypot(y - py);
                let n = ((len / (tool_r * 0.5).max(0.5)).ceil() as usize).max(1);
                for i in 0..=n {
                    let t = i as f64 / n as f64;
                    samples.push((px + (x - px) * t, py + (y - py) * t));
                }
            } else {
                samples.push((x, y));
            }
            prev = Some((x, y));
        }
        let hit_r = tool_r + step * 0.6;
        let bb = face.bounds.expect("bounds");
        let mut machinable = 0usize;
        let mut machined = 0usize;
        let mut obstacle = 0usize;
        let mut x = bb.min.x;
        while x <= bb.max.x {
            let mut y = bb.min.y;
            while y <= bb.max.y {
                let d = glam::dvec3(x, y, face.position.z) - frame.origin;
                let lx = d.dot(frame.x);
                let ly = d.dot(frame.y);
                let in_ko = kos.iter().any(|k| match k {
                    KeepOut::Circle { cx, cy, r } => {
                        (lx - *cx).hypot(ly - *cy) <= (*r - tool_r).max(0.0) + 1e-6
                    }
                    KeepOut::Polygon { pts } => point_in_poly(lx, ly, pts),
                });
                if in_ko {
                    obstacle += 1;
                } else {
                    machinable += 1;
                    let hit = samples
                        .iter()
                        .any(|(px, py)| (px - lx).hypot(py - ly) <= hit_r);
                    if hit {
                        machined += 1;
                    }
                }
                y += step;
            }
            x += step;
        }
        let missed = machinable.saturating_sub(machined);
        let cov = if machinable > 0 {
            machined as f64 / machinable as f64
        } else {
            0.0
        };
        let miss_r = if machinable > 0 {
            missed as f64 / machinable as f64
        } else {
            0.0
        };
        (machinable, machined, missed, obstacle, cov, miss_r)
    }

    fn point_in_poly(x: f64, y: f64, pts: &[(f64, f64)]) -> bool {
        let n = pts.len();
        if n < 3 {
            return false;
        }
        let mut inside = false;
        for i in 0..n {
            let (x1, y1) = pts[i];
            let (x2, y2) = pts[(i + 1) % n];
            let inter =
                ((y1 > y) != (y2 > y)) && (x < (x2 - x1) * (y - y1) / (y2 - y1 + 1e-30) + x1);
            if inter {
                inside = !inside;
            }
        }
        inside
    }

    fn count_feed_segments(pts: &[crate::cam::toolpath::ToolpathPoint]) -> usize {
        let mut n = 0usize;
        for i in 1..pts.len() {
            if pts[i].motion == MotionType::Feed && pts[i - 1].motion == MotionType::Feed {
                n += 1;
            }
        }
        n
    }

    #[test]
    fn a0_gallery_identity() {
        let path = gallery_step();
        let meta = fs::metadata(&path).unwrap();
        let o = std::process::Command::new("sha256sum")
            .arg(&path)
            .output()
            .unwrap();
        let sha = String::from_utf8_lossy(&o.stdout)
            .split_whitespace()
            .next()
            .unwrap()
            .to_string();
        let report = format!(
            "path={}\nsize={}\nsha256={}\n",
            path.display(),
            meta.len(),
            sha
        );
        fs::write(out_dir().join("a0_gallery_identity.txt"), &report).unwrap();
        assert_eq!(meta.len(), 142999);
        assert_eq!(
            sha,
            "21073cccba283ef772ca1e63e0cb7513193465702592aaa0b961d862e3ec8557"
        );
    }

    /// Diagnose: raw face_zigzag vs filter with stock-only vs rest-after-stock-clear.
    #[test]
    fn a1_coverage_pipeline_segment_loss() {
        let (mut engine, brep, _tmp, body_bb) = load_gallery();
        let tools = vec![
            CuttingToolSpec::end_mill(ToolId(1), "EM12", 12.0),
            CuttingToolSpec::face_mill(ToolId(4), "FM40", 40.0),
        ];
        let _ = engine.run_automatic_plan(&tools, DVec3::ZERO);
        let top = top_face(&engine).clone();
        let mut map = HashMap::new();
        map.insert(top.body_id, brep.clone());
        let stock_bb = Aabb {
            min: body_bb.min - DVec3::new(2.0, 2.0, 0.0),
            max: body_bb.max + DVec3::new(2.0, 2.0, 4.0),
        };
        let stock_box = StockBox::from_aabb(stock_bb, 0.0);
        let jobs = engine.toolpath_jobs_ex(&tools, Some(&stock_box), Some(&map));
        let job = jobs
            .into_iter()
            .find(|j| {
                j.operation_kind == OperationKind::FaceMilling && j.feature.feature_id == top.id
            })
            .expect("face job");
        let frame = cut_frame_for_job(&job);
        let region = face_region_polygon(&job, &frame);
        let z_top = stock_overhang_local(&job, &frame);
        let target_z = facing_target_z(&top, DVec3::Z);

        // Raw zigzag without engagement filter.
        let raw_pts = face_zigzag_unfiltered(&job).expect("zigzag");
        let raw_feed_seg = count_feed_segments(&raw_pts);
        let raw_feed_pts = raw_pts
            .iter()
            .filter(|p| p.motion == MotionType::Feed)
            .count();

        // Classify raw feed tips vs stock AABB.
        let mut tip_in_stock = 0usize;
        let mut tip_out_stock = 0usize;
        for p in raw_pts.iter().filter(|p| p.motion == MotionType::Feed) {
            if tool_engages_material(
                p.position,
                frame.z,
                &job.tool,
                job.stock_aabb.as_ref(),
                None,
            ) {
                tip_in_stock += 1;
            } else {
                tip_out_stock += 1;
            }
        }

        // Filter stock-only.
        let mut stock_only = raw_pts.clone();
        let rem_stock = filter_path_material_engagement(
            &mut stock_only,
            &frame,
            &job.tool,
            job.stock_aabb.as_ref(),
            None,
        );
        let stock_feed_seg = count_feed_segments(&stock_only);

        // Simulate rest after "stock already at face plane" (common after StockClearing).
        let mut hf = HeightField::from_stock_in_frame(&stock_box, 64, &frame);
        // Approximate: set all cells to 0 local (face plane).
        for slot in hf.heights.iter_mut() {
            *slot = 0.0;
        }
        let mut rest_face = raw_pts.clone();
        let rem_rest = filter_path_material_engagement(
            &mut rest_face,
            &frame,
            &job.tool,
            job.stock_aabb.as_ref(),
            Some(&hf),
        );
        let rest_feed_seg = count_feed_segments(&rest_face);

        // Full generate (stock filter, no rest) — baseline metric path.
        let tp = crate::cam::toolpath_gen::generate(
            &job,
            ToolpathId(SEQ.fetch_add(1, Ordering::Relaxed)),
        )
        .expect("generate");
        let kos = keepouts_xy_frame(&job, &frame);
        let tool_r = job.tool.diameter * 0.5;
        let step = 4.0;
        let (mach, done, missed, obst, cov, miss_r) =
            coverage_raster(&top, &frame, &tp, &kos, tool_r, step);

        let n_circle = kos
            .iter()
            .filter(|k| matches!(k, KeepOut::Circle { .. }))
            .count();
        let n_poly = kos
            .iter()
            .filter(|k| matches!(k, KeepOut::Polygon { .. }))
            .count();

        let mut md = String::new();
        md.push_str("# Coverage pipeline segment loss (feature_gallery top face)\n\n");
        md.push_str(&format!(
            "target_z={target_z:.3} stock_overhang_local={z_top:.3}\n"
        ));
        md.push_str(&format!(
            "tool={} D={:.1} depth={:.3} stepdown={:.3} stepover={:.3}\n",
            job.tool.name, job.tool.diameter, job.depth, job.stepdown, job.stepover
        ));
        md.push_str(&format!(
            "region_pts={} islands={} facing_polys={} void_mask_true={}\n",
            region.len(),
            job.islands.len(),
            job.facing_obstacle_polys.len(),
            job.inner_void_mask.iter().filter(|v| **v).count()
        ));
        md.push_str(&format!(
            "inners={} keepouts circle={} poly={}\n",
            job.feature.inner_boundary_polylines.len(),
            n_circle,
            n_poly
        ));
        md.push_str(&format!(
            "raw_feed_pts={raw_feed_pts} raw_feed_seg={raw_feed_seg}\n"
        ));
        md.push_str(&format!(
            "raw_tip_engage_stock={tip_in_stock} raw_tip_no_engage={tip_out_stock}\n"
        ));
        md.push_str(&format!(
            "filter_stock_only removed={rem_stock} feed_seg_after={stock_feed_seg}\n"
        ));
        md.push_str(&format!(
            "filter_rest_at_face removed={rem_rest} feed_seg_after={rest_feed_seg}\n"
        ));
        md.push_str(&format!(
            "generate_stock_only feed_pts={} feed_len={:.1}\n",
            tp.points
                .iter()
                .filter(|p| p.motion == MotionType::Feed)
                .count(),
            tp.length_of(MotionType::Feed)
        ));
        md.push_str(&format!(
            "coverage step={step}: machinable={mach} machined={done} missed={missed} obstacle={obst}\n"
        ));
        md.push_str(&format!(
            "coverage_ratio={cov:.3} missed_ratio={miss_r:.3}\n"
        ));
        // Feed vs face extents (local XY).
        let mut fx0 = f64::INFINITY;
        let mut fx1 = f64::NEG_INFINITY;
        let mut fy0 = f64::INFINITY;
        let mut fy1 = f64::NEG_INFINITY;
        for p in tp.points.iter().filter(|p| p.motion == MotionType::Feed) {
            let d = p.position - frame.origin;
            let x = d.dot(frame.x);
            let y = d.dot(frame.y);
            fx0 = fx0.min(x);
            fx1 = fx1.max(x);
            fy0 = fy0.min(y);
            fy1 = fy1.max(y);
        }
        let bb = top.bounds.unwrap();
        let mut bx0 = f64::INFINITY;
        let mut bx1 = f64::NEG_INFINITY;
        let mut by0 = f64::INFINITY;
        let mut by1 = f64::NEG_INFINITY;
        for (x, y) in [
            (bb.min.x, bb.min.y),
            (bb.max.x, bb.min.y),
            (bb.min.x, bb.max.y),
            (bb.max.x, bb.max.y),
        ] {
            let d = glam::dvec3(x, y, top.position.z) - frame.origin;
            bx0 = bx0.min(d.dot(frame.x));
            bx1 = bx1.max(d.dot(frame.x));
            by0 = by0.min(d.dot(frame.y));
            by1 = by1.max(d.dot(frame.y));
        }
        md.push_str(&format!(
            "feed_xy=[{fx0:.1},{fx1:.1}]x[{fy0:.1},{fy1:.1}] tool_r={tool_r:.1}\n"
        ));
        md.push_str(&format!(
            "face_bounds_xy=[{bx0:.1},{bx1:.1}]x[{by0:.1},{by1:.1}]\n"
        ));

        // Rest-aware planning (post-14.33.3): no air layers above cleared rest.
        let raw_rest = face_zigzag_unfiltered_with_rest(&job, Some(&hf)).expect("zigzag rest");
        let mut rest_plan = raw_rest.clone();
        let rem_rest_plan = filter_path_material_engagement(
            &mut rest_plan,
            &frame,
            &job.tool,
            job.stock_aabb.as_ref(),
            Some(&hf),
        );
        md.push_str(&format!(
            "rest_aware_raw_seg={} filter_removed={} feed_seg_after={}\n",
            count_feed_segments(&raw_rest),
            rem_rest_plan,
            count_feed_segments(&rest_plan)
        ));
        let tp_rest = crate::cam::toolpath_gen::generate_with_rest(
            &job,
            ToolpathId(SEQ.fetch_add(1, Ordering::Relaxed)),
            Some(&hf),
        )
        .expect("gen rest");
        let (m2, d2, mi2, o2, c2, mr2) =
            coverage_raster(&top, &frame, &tp_rest, &kos, tool_r, step);
        md.push_str(&format!(
            "coverage_rest_aware: mach={m2} done={d2} missed={mi2} obst={o2} cov={c2:.3} miss={mr2:.3}\n"
        ));
        md.push_str(&format!("brep={:?}\n", job.brep_path.is_some()));
        fs::write(out_dir().join("a1_segment_loss.md"), &md).unwrap();
        fs::write(
            out_dir().join("COVERAGE_BEFORE.md"),
            format!(
                "machinable={mach}\nmachined={done}\nmissed={missed}\nobstacle={obst}\n\
                 coverage_ratio={cov:.6}\nmissed_ratio={miss_r:.6}\n\
                 raw_feed_seg={raw_feed_seg}\nfilter_stock_removed={rem_stock}\n\
                 filter_rest_face_removed={rem_rest}\nrest_feed_seg_after={rest_feed_seg}\n"
            ),
        )
        .unwrap();
        fs::write(
            out_dir().join("COVERAGE_AFTER.md"),
            format!(
                "machinable={m2}\nmachined={d2}\nmissed={mi2}\nobstacle={o2}\n\
                 coverage_ratio={c2:.6}\nmissed_ratio={mr2:.6}\n\
                 rest_aware_raw_seg={}\nfilter_removed={rem_rest_plan}\n\
                 feed_seg_after={}\n",
                count_feed_segments(&raw_rest),
                count_feed_segments(&rest_plan),
            ),
        )
        .unwrap();

        assert!(raw_feed_seg > 50, "expected dense raw zigzag: {md}");
        // Rest-aware must not invent air layers then strip them: removals << naive rest filter.
        assert!(
            rem_rest_plan < rem_rest,
            "rest-aware should remove fewer air segments than naive: {md}"
        );
        // Segment-swept contact coverage (not waypoint-only) must cover the deck.
        assert!(
            cov >= 0.85,
            "stock-only Face segment coverage too low: {md}"
        );
        // M34: the top face ends exactly on its plane. With rest already AT the
        // plane nothing is left to cut — the old 0.5 mm skim below the finished
        // face is gone, so no feed may remain and none may go below the plane.
        assert!(
            job.face_floor_at_plane,
            "gallery top face is the outermost face"
        );
        // M36: ramp entries that start in air are kept whole by the engagement
        // filter; only cutting (non-descending) feeds count as machining here.
        let cutting = tp_rest
            .points
            .windows(2)
            .filter(|w| {
                w[1].motion == MotionType::Feed
                    && (w[1].position - w[0].position).dot(frame.z) > -1e-9
            })
            .count();
        assert_eq!(
            cutting, 0,
            "rest at face plane: nothing left to machine: {md}"
        );
        for t in [&tp, &tp_rest] {
            for p in t.points.iter() {
                let z = (p.position - frame.origin).dot(frame.z);
                assert!(z >= -1e-6, "top face feed below its plane: z={z}");
            }
        }
        // A real residual layer above the plane must still be fully covered.
        let mut hf_res = hf.clone();
        for slot in hf_res.heights.iter_mut() {
            *slot = 0.3;
        }
        let tp_res = crate::cam::toolpath_gen::generate_with_rest(
            &job,
            ToolpathId(SEQ.fetch_add(1, Ordering::Relaxed)),
            Some(&hf_res),
        )
        .expect("gen residual");
        let (_, _, _, _, c3, _) = coverage_raster(&top, &frame, &tp_res, &kos, tool_r, step);
        assert!(
            c3 >= 0.85,
            "rest-aware Face coverage of a 0.3 mm residual layer too low: {c3:.3} {md}"
        );
    }

    #[test]
    fn b1_keepout_overlay_origin() {
        let (mut engine, brep, _tmp, body_bb) = load_gallery();
        let tools = vec![
            CuttingToolSpec::end_mill(ToolId(1), "EM12", 12.0),
            CuttingToolSpec::face_mill(ToolId(4), "FM40", 40.0),
        ];
        let _ = engine.run_automatic_plan(&tools, DVec3::ZERO);
        let top = top_face(&engine).clone();
        let mut map = HashMap::new();
        map.insert(top.body_id, brep);
        let stock_bb = Aabb {
            min: body_bb.min - DVec3::new(2.0, 2.0, 0.0),
            max: body_bb.max + DVec3::new(2.0, 2.0, 4.0),
        };
        let stock_box = StockBox::from_aabb(stock_bb, 0.0);
        let jobs = engine.toolpath_jobs_ex(&tools, Some(&stock_box), Some(&map));

        let mut md = String::from("# Keepout overlay origin (feature_gallery)\n\n");
        // Prefer top-face job; else any job of that kind (StockClearing may differ).
        for kind in [OperationKind::FaceMilling, OperationKind::StockClearing] {
            let Some(job) = jobs
                .iter()
                .find(|j| j.operation_kind == kind && j.feature.feature_id == top.id)
                .or_else(|| jobs.iter().find(|j| j.operation_kind == kind))
            else {
                md.push_str(&format!("## {kind:?}\nmissing job\n\n"));
                continue;
            };
            md.push_str(&format!(
                "job feature_id={:?} kind={:?}\n",
                job.feature.feature_id, job.feature.kind
            ));
            let frame = cut_frame_for_job(job);
            let kos = keepouts_xy_frame(job, &frame);
            let overlay = CamSafetyOverlay::from_job(job, &engine.features);
            let mut circ_ko = 0usize;
            let mut poly_ko = 0usize;
            let mut circ_area = 0.0;
            for k in &kos {
                match k {
                    KeepOut::Circle { r, .. } => {
                        circ_ko += 1;
                        circ_area += std::f64::consts::PI * r * r;
                    }
                    KeepOut::Polygon { pts } => {
                        poly_ko += 1;
                        let _ = pts;
                    }
                }
            }
            let mut ov_circle = 0usize;
            let mut ov_poly = 0usize;
            let mut ov_keepout_circle = 0usize;
            let mut ov_island_circle = 0usize;
            for it in &overlay.items {
                match &it.geometry {
                    SafetyGeometry::Circle { radius, .. } => {
                        ov_circle += 1;
                        if it.kind == SafetyVisibilityKind::Keepout {
                            ov_keepout_circle += 1;
                        }
                        if it.kind == SafetyVisibilityKind::MaterialIsland
                            || it.kind == SafetyVisibilityKind::Uncertain
                        {
                            ov_island_circle += 1;
                        }
                        md.push_str(&format!(
                            "- overlay circle kind={:?} label={} r={:.2} class={:?}\n",
                            it.kind, it.label, radius, it.classification
                        ));
                    }
                    SafetyGeometry::Polygon { points } => {
                        ov_poly += 1;
                        md.push_str(&format!(
                            "- overlay poly kind={:?} label={} n={}\n",
                            it.kind,
                            it.label,
                            points.len()
                        ));
                    }
                }
            }
            md.push_str(&format!(
                "\n## {:?}\n islands={} facing_polys={} void_true={} inners={}\n\
                 keepouts: circle={} poly={} circle_area_sum={:.1}\n\
                 overlay: circles={} (keepout={} island/uncertain={}) polys={}\n\n",
                kind,
                job.islands.len(),
                job.facing_obstacle_polys.len(),
                job.inner_void_mask.iter().filter(|v| **v).count(),
                job.feature.inner_boundary_polylines.len(),
                circ_ko,
                poly_ko,
                circ_area,
                ov_circle,
                ov_keepout_circle,
                ov_island_circle,
                ov_poly
            ));
            for isl in &job.islands {
                md.push_str(&format!(
                    "  island name={} r={:.2} h={:.2}\n",
                    isl.name, isl.radius, isl.height
                ));
            }
        }
        fs::write(out_dir().join("b1_keepout_origin.md"), &md).unwrap();
        fs::write(out_dir().join("KEEPOUT_BEFORE.md"), &md).unwrap();
        assert!(!md.is_empty());
    }

    #[test]
    fn c1_engagement_at_face_plane_with_rest() {
        // tip at face local z=0 with HF top=0 must still count as finishing engagement
        // when tip is within eps of remaining top (skim cut), OR tip slightly below.
        let frame = CutFrame::from_approach(DVec3::new(0.0, 0.0, 25.0), DVec3::Z);
        let stock = StockBox::from_aabb(
            Aabb {
                min: DVec3::new(-50.0, -50.0, 0.0),
                max: DVec3::new(50.0, 50.0, 29.0),
            },
            0.0,
        );
        let mut hf = HeightField::from_stock_in_frame(&stock, 32, &frame);
        for z in hf.heights.iter_mut() {
            *z = 0.0; // remaining at face plane
        }
        let tool = CuttingToolSpec::end_mill(ToolId(1), "EM12", 12.0);
        let tip_on_plane = frame.world(DVec3::new(0.0, 0.0, 0.0));
        let tip_skim = frame.world(DVec3::new(0.0, 0.0, -0.2));
        let on_plane =
            tool_engages_material(tip_on_plane, DVec3::Z, &tool, Some(&stock.aabb), Some(&hf));
        let skim = tool_engages_material(tip_skim, DVec3::Z, &tool, Some(&stock.aabb), Some(&hf));
        fs::write(
            out_dir().join("c1_engagement_face_plane.txt"),
            format!("on_plane={on_plane} skim={skim}\n"),
        )
        .unwrap();
        // Document current behavior; fix will make skim true and preferably on_plane for Face.
        assert!(
            skim,
            "skim cut below face must engage remaining HF top=0: on_plane={on_plane}"
        );
    }
}

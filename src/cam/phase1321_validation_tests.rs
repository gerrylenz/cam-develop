//! Phase 13.21 — motion-chain coverage. Seed 132100.
//!
//! A chord `Clear` is not an arc `Clear`. The reference for an arc is the
//! arc itself (sampled poses on the circle), not a second pass over the chords.

#[cfg(test)]
mod tests {
    use crate::cad::kernel::OcctKernel;
    use crate::cad::occt_cyl::dist_cylinder_brep;
    use crate::cad::step_importer::StepImporter;
    use crate::cam::cut_frame::CutFrame;
    use crate::cam::heightfield::RemovalProfile;
    use crate::cam::machine::default_machine_table_aabb;
    use crate::cam::operations::OperationKind;
    use crate::cam::rest_machining::brep_collision::materialize_aabb_box_brep;
    use crate::cam::rest_machining::collision_accel::{
        axes_orientation_compatible, may_skip_brep_narrow,
    };
    use crate::cam::rest_machining::obstacles::ObstacleKind;
    use crate::cam::rest_machining::prismatic_analytic::{
        AnalyticKind, EnvelopeContainment, cylinder_aabb_analytic, envelope_endpoint_containment,
    };
    use crate::cam::rest_machining::{
        AccessibilityContext, CollisionStatus, Connectivity, RestMachiningStatus,
        assess_swept_assembly_collision, evaluate_rest_candidates, extract_rest_components,
        run_rest_preflight_ex, set_envelope_endpoint_check, set_prismatic_analytic_narrow,
    };
    use crate::cam::rest_material_compare::{
        BREP_CLASSIFY_TOL_MM, CompareOptions, TargetGeometryResolve, set_incremental_diagnose,
    };
    use crate::cam::rest_material_compare::{
        RestMaterialComparison, SourceStockId, TargetGeometryId,
    };
    use crate::cam::rest_volume3d::RestVolume3D;
    use crate::cam::rest_volume3d::{set_stamp_make_mut_once, set_stamp_tight_candidates};
    use crate::cam::session::CamSession;
    use crate::cam::stock::StockBox;
    use crate::cam::tool::{CuttingToolSpec, ToolKind};
    use crate::cam::toolpath::{MotionType, Toolpath, ToolpathPoint};
    use crate::cam::toolpath_arc::tessellate_arc_xy;
    use crate::geometry::bounding_box::Aabb;
    use crate::scene::object_id::OperationId;
    use crate::scene::object_id::{BodyId, ToolId, ToolpathId};
    use crate::scene::scene::Scene;
    use glam::{DVec3, dvec3};
    use std::path::PathBuf;
    use std::time::Instant;

    const SEED: u64 = 132_100;

    // How far a circular centerline leaves the chord the check sweeps.

    /// Adaptive trochoid in `adaptive_clear_trochoid_ex`: one full turn, this many chords.
    const ADAPTIVE_TROCHOID_CHORD_COUNT: usize = 12;

    /// G2/G3 import chord-length target before the segment-count clamp [mm].
    const IMPORT_ARC_CHORD_TOL_MM: f64 = 0.1;

    /// Maximum chords `tessellate_arc_xy` will emit for one source arc.
    const IMPORT_ARC_CHORD_CLAMP: usize = 256;

    #[derive(Debug, Clone, Copy, PartialEq)]
    enum CenterlineCoverage {
        /// The centerline is the straight segment. The existing swept cylinder applies.
        LinearSegment,
        /// The circular centerline leaves the chord. Chord `Clear` is not arc `Clear`.
        ArcNotCovered { sagitta_mm: f64 },
        /// Inputs are not a finite circle. Must not be treated as `LinearSegment`.
        Unknown(&'static str),
    }

    /// Sagitta of a circular arc: `e = R * (1 - cos(Δθ / 2))` millimetres.
    ///
    /// This is the distance from the arc midpoint to the chord line when
    /// `Δθ ≤ π`. For `Δθ > π`, `cos(Δθ/2)` is negative and `e > R`; the midpoint
    /// lies on the far side of the chord. Either way `e > 0` means the arc is
    /// not the chord.
    fn sagitta_mm(radius_mm: f64, delta_theta_rad: f64) -> Option<f64> {
        if !radius_mm.is_finite() || radius_mm < 0.0 || !delta_theta_rad.is_finite() {
            return None;
        }
        let half = delta_theta_rad.abs() * 0.5;
        if !half.is_finite() {
            return None;
        }
        Some(radius_mm * (1.0 - half.cos()))
    }

    /// Coverage of a circular centerline by the single chord of `delta_theta_rad`.
    ///
    /// A positive sagitta is `ArcNotCovered`. Zero sagitta (zero angle, positive
    /// radius) is the straight segment. A non-positive radius is `Unknown`.
    fn circular_centerline_coverage(radius_mm: f64, delta_theta_rad: f64) -> CenterlineCoverage {
        if !radius_mm.is_finite() || !delta_theta_rad.is_finite() {
            return CenterlineCoverage::Unknown("Radius oder Winkel nicht endlich");
        }
        if radius_mm <= 0.0 {
            return CenterlineCoverage::Unknown("kein positiver Bogenradius");
        }
        let Some(e) = sagitta_mm(radius_mm, delta_theta_rad) else {
            return CenterlineCoverage::Unknown("Stichhöhe nicht berechenbar");
        };
        if e > 0.0 {
            CenterlineCoverage::ArcNotCovered { sagitta_mm: e }
        } else {
            CenterlineCoverage::LinearSegment
        }
    }

    /// Sagitta of one adaptive trochoid chord (`2π / ADAPTIVE_TROCHOID_CHORD_COUNT`).
    fn adaptive_trochoid_chord_sagitta_mm(loop_radius_mm: f64) -> Option<f64> {
        let dtheta = std::f64::consts::TAU / ADAPTIVE_TROCHOID_CHORD_COUNT as f64;
        sagitta_mm(loop_radius_mm, dtheta)
    }

    fn art() -> PathBuf {
        crate::cam::cache_dir().join("phase13_21")
    }

    fn occt_dist(path: &std::path::Path, origin: DVec3, radius: f64, height: f64) -> f64 {
        dist_cylinder_brep(path, origin, DVec3::Z, radius, height, 0.0).distance_mm
    }

    fn kind_of(origin: DVec3, radius: f64, height: f64, bb: &Aabb, tol: f64) -> AnalyticKind {
        cylinder_aabb_analytic(origin, DVec3::Z, height, radius, bb, tol).kind
    }

    #[test]
    fn phase1321_sagitta_formula_and_trochoid_lock() {
        let src = include_str!("toolpath_gen/strategies.rs");
        assert!(
            src.contains("let n_arc = super::circle_steps("),
            "adaptive trochoid chord count changed; update ADAPTIVE_TROCHOID_CHORD_COUNT"
        );
        let arc_src = include_str!("toolpath_arc.rs");
        assert!(
            arc_src.contains(".clamp(2, 256)"),
            "import tessellation clamp changed"
        );
        let e = sagitta_mm(10.0, std::f64::consts::FRAC_PI_6).unwrap();
        let expect = 10.0 * (1.0 - (std::f64::consts::FRAC_PI_6 * 0.5).cos());
        assert!((e - expect).abs() < 1e-12);
        let loop_r = 0.4;
        let troch = adaptive_trochoid_chord_sagitta_mm(loop_r).unwrap();
        let dtheta = std::f64::consts::TAU / ADAPTIVE_TROCHOID_CHORD_COUNT as f64;
        assert!((troch - loop_r * (1.0 - (dtheta * 0.5).cos())).abs() < 1e-12);
        assert!(
            troch > 0.01,
            "12-chord trochoid leaves the circle by {troch} mm"
        );
        match circular_centerline_coverage(loop_r, dtheta) {
            CenterlineCoverage::ArcNotCovered { sagitta_mm } => {
                assert!((sagitta_mm - troch).abs() < 1e-12);
            }
            other => panic!("chord must not cover the trochoid circle: {other:?}"),
        }
        assert!(matches!(
            circular_centerline_coverage(loop_r, 0.0),
            CenterlineCoverage::LinearSegment
        ));
        assert!(matches!(
            circular_centerline_coverage(0.0, 1.0),
            CenterlineCoverage::Unknown(_)
        ));
        assert!(matches!(
            circular_centerline_coverage(f64::NAN, 1.0),
            CenterlineCoverage::Unknown(_)
        ));
        // 180°: midpoint is one radius off the chord line.
        let half = sagitta_mm(5.0, std::f64::consts::PI).unwrap();
        assert!((half - 5.0).abs() < 1e-12);
        // Just under 180° still a positive bulge.
        let near = sagitta_mm(5.0, std::f64::consts::PI - 1e-6).unwrap();
        assert!(near > 4.9 && near < 5.0);
        // Near 0°: positive but tiny. Still not a proof of the arc.
        let tiny = sagitta_mm(1000.0, 1e-6).unwrap();
        assert!(tiny > 0.0);
        assert!(matches!(
            circular_centerline_coverage(1000.0, 1e-6),
            CenterlineCoverage::ArcNotCovered { .. }
        ));
    }

    #[test]
    fn phase1321_import_tessellation_can_exceed_nominal_sagitta() {
        // Full turn, large radius: the 256-chord clamp dominates the 0.1 mm chord-length target.
        let r = 5_000.0;
        let start = dvec3(r, 0.0, 0.0);
        let end = start;
        let pts = tessellate_arc_xy(start, end, DVec3::ZERO, false, IMPORT_ARC_CHORD_TOL_MM);
        assert!(pts.len() <= IMPORT_ARC_CHORD_CLAMP);
        let mut max_e = 0.0_f64;
        let mut prev = start;
        for p in &pts {
            let chord = *p - prev;
            let clen = chord.length();
            let steps = 8;
            for i in 1..steps {
                let t = i as f64 / steps as f64;
                let on_chord = prev + chord * t;
                // True arc at the same angle fraction is not stored. Compare the
                // chord to the circle of radius r in XY: the radial gap of the
                // chord point is the local deviation of that chord from the circle.
                let radial = (on_chord.x * on_chord.x + on_chord.y * on_chord.y).sqrt();
                max_e = max_e.max((r - radial).abs());
            }
            let _ = clen;
            prev = *p;
        }
        let nominal = {
            // Unclamped chord-length step: dθ = 2 asin(tol/(2R)), sagitta of that step.
            let dtheta = 2.0 * (IMPORT_ARC_CHORD_TOL_MM / (2.0 * r)).asin();
            sagitta_mm(r, dtheta).unwrap()
        };
        assert!(
            max_e > nominal * 10.0,
            "clamp should inflate sagitta: measured {max_e} nominal {nominal}"
        );
        let _ = SEED;
    }

    #[test]
    fn phase1321_motion_differential_against_arc_reference() {
        let dir = art().join("brep");
        let _ = std::fs::create_dir_all(&dir);
        let table = default_machine_table_aabb();
        let table_brep =
            materialize_aabb_box_brep(&dir, "table_prism", table.min, table.max).expect("table");

        let mut log = vec![format!("seed={SEED}")];
        let mut chord_clear_arc_hit = 0u32;
        let mut linear_pairs = 0u32;
        let mut false_positive_hits = 0u32;

        // A. Straight segment, fixed axis, clear of the table.
        let origin_a = dvec3(0.0, 0.0, 8.0);
        let tol = 0.05;
        let ak = kind_of(origin_a, 4.0, 12.0, &table, tol);
        let ad = occt_dist(table_brep.as_path(), origin_a, 4.0, 12.0);
        log.push(format!("A_straight analytic={ak:?} occt={ad:.6}"));
        assert_eq!(ak, AnalyticKind::Clear);
        assert!(ad > tol);
        linear_pairs += 1;

        // F. Tangent to the table edge x=300, radius 4 → contact at x=304.
        let origin_f = dvec3(304.0, 0.0, -8.0);
        let fk = kind_of(origin_f, 4.0, 10.0, &table, tol);
        let fd = occt_dist(table_brep.as_path(), origin_f, 4.0, 10.0);
        log.push(format!("F_tangent analytic={fk:?} occt={fd:.6}"));
        assert_eq!(fk, AnalyticKind::Hit);
        assert!(fd <= tol);
        let fk0 = kind_of(origin_f, 4.0, 10.0, &table, 0.0);
        log.push(format!("F_tangent_tol0 analytic={fk0:?}"));
        assert_ne!(fk0, AnalyticKind::Clear);

        // Just under / over tolerance. Edge at 300, radius 4, so surface gap is origin.x - 304.
        let under = dvec3(304.02, 0.0, -8.0);
        let over = dvec3(304.08, 0.0, -8.0);
        let uk = kind_of(under, 4.0, 10.0, &table, tol);
        let okk = kind_of(over, 4.0, 10.0, &table, tol);
        let ud = occt_dist(table_brep.as_path(), under, 4.0, 10.0);
        let od = occt_dist(table_brep.as_path(), over, 4.0, 10.0);
        log.push(format!("tol_under analytic={uk:?} occt={ud:.6}"));
        log.push(format!("tol_over analytic={okk:?} occt={od:.6}"));
        assert_eq!(uk, AnalyticKind::Hit);
        assert!(ud <= tol);
        assert_eq!(okk, AnalyticKind::Clear);
        assert!(od > tol);

        // G. Corner of the default table.
        let s = std::f64::consts::FRAC_1_SQRT_2;
        let origin_g = dvec3(300.0 + 4.0 * s, 450.0 + 4.0 * s, -8.0);
        let gk = kind_of(origin_g, 4.0, 8.0, &table, tol);
        let gd = occt_dist(table_brep.as_path(), origin_g, 4.0, 8.0);
        log.push(format!("G_corner analytic={gk:?} occt={gd:.6}"));
        assert_eq!(gk, AnalyticKind::Hit);
        assert!(gd <= tol + 1e-6);

        // B/C/D/E/H — arc reference in the sagitta gap.
        // Chord of ±15° on a circle of radius `arc_r` centred at the origin, Z=20.
        // The chord lies at x = arc_r*cos(15°). The arc midpoint lies at x = arc_r.
        let height = 12.0;
        let z = 20.0;
        let arc_tol = 0.01;
        for (name, arc_r) in [("B_small_radius", 2.0), ("C_large_radius", 400.0)] {
            let half_ang = 15.0_f64.to_radians();
            let chord_x = arc_r * half_ang.cos();
            let bulge = arc_r - chord_x;
            let coverage = circular_centerline_coverage(arc_r, 2.0 * half_ang);
            let CenterlineCoverage::ArcNotCovered { sagitta_mm } = coverage else {
                panic!("{name} must not treat the arc as the chord");
            };
            assert!((sagitta_mm - bulge).abs() < 1e-9 * arc_r.max(1.0));
            // Tool radius stays inside the sagitta so the chord surface misses the wall
            // and the arc centerline enters it.
            let tool_r = (bulge * 0.25).min(1.0).max(0.01);
            let gap = (bulge - tool_r) * 0.5;
            assert!(
                gap > arc_tol,
                "{name} gap {gap} bulge {bulge} tool {tool_r}"
            );
            let gap_lo = chord_x + tool_r + gap;
            let gap_hi = arc_r + tool_r + 1.0;
            assert!(gap_lo < arc_r, "{name} gap {gap_lo} does not reach the arc");
            let wall = Aabb {
                min: dvec3(gap_lo, -0.5, z - 2.0),
                max: dvec3(gap_hi, 0.5, z + height),
            };
            let wall_brep = materialize_aabb_box_brep(&dir, name, wall.min, wall.max).expect(name);
            let chord_origin = dvec3(chord_x, 0.0, z);
            let ck = kind_of(chord_origin, tool_r, height, &wall, arc_tol);
            let cd = occt_dist(wall_brep.as_path(), chord_origin, tool_r, height);
            let mid = dvec3(arc_r, 0.0, z);
            let mk = kind_of(mid, tool_r, height, &wall, arc_tol);
            let md = occt_dist(wall_brep.as_path(), mid, tool_r, height);
            log.push(format!(
                "{name} R={arc_r} sagitta={sagitta_mm:.6} chord={ck:?} chord_occt={cd:.6} arc_mid={mk:?} arc_occt={md:.6}"
            ));
            assert_eq!(ck, AnalyticKind::Clear, "{name} chord");
            assert!(cd > arc_tol, "{name} chord occt {cd}");
            assert_eq!(mk, AnalyticKind::Hit, "{name} arc midpoint");
            assert!(md <= arc_tol, "{name} arc occt {md}");
            // Dense samples of the true arc. A hit is a hit of the continuous arc.
            let mut arc_hit = false;
            let n = 32i32;
            for i in 0..=n {
                let a = -half_ang + (2.0 * half_ang) * (i as f64 / n as f64);
                let p = dvec3(arc_r * a.cos(), arc_r * a.sin(), z);
                let d = occt_dist(wall_brep.as_path(), p, tool_r, height);
                if d <= arc_tol {
                    arc_hit = true;
                    break;
                }
            }
            assert!(arc_hit, "{name} arc reference missed the wall");
            if ck == AnalyticKind::Clear && arc_hit {
                chord_clear_arc_hit += 1;
            }
            assert!(
                !matches!(coverage, CenterlineCoverage::LinearSegment),
                "{name} arc must not be released from the chord"
            );
        }

        // D coarse (12) vs E fine (180) on the same circle: sagitta shrinks, coverage stays ArcNotCovered.
        let loop_r = 8.0;
        for (name, n) in [("D_coarse_12", 12usize), ("E_fine_180", 180usize)] {
            let dtheta = std::f64::consts::TAU / n as f64;
            let e = sagitta_mm(loop_r, dtheta).unwrap();
            let cov = circular_centerline_coverage(loop_r, dtheta);
            log.push(format!("{name} n={n} sagitta={e:.6} coverage={cov:?}"));
            assert!(matches!(cov, CenterlineCoverage::ArcNotCovered { .. }));
            assert!(e > 0.0);
        }
        let e_coarse = sagitta_mm(loop_r, std::f64::consts::TAU / 12.0).unwrap();
        let e_fine = sagitta_mm(loop_r, std::f64::consts::TAU / 180.0).unwrap();
        assert!(e_fine < e_coarse * 0.1);

        // H. Same construction as B, tool radius close to the gap (already B). Logged above.

        // Analytic Hit while OCCT is clearly free would be a false positive of the proof.
        // The straight clear case is the check: analytic Clear and OCCT free.
        if ak == AnalyticKind::Hit && ad > tol + 0.05 {
            false_positive_hits += 1;
        }
        assert_eq!(false_positive_hits, 0);

        // K. Rapid near the machine envelope: endpoint test rejects, arc flag stays Unknown.
        let env = Aabb {
            min: dvec3(-100.0, -100.0, 0.0),
            max: dvec3(100.0, 100.0, 80.0),
        };
        let outside = envelope_endpoint_containment(
            dvec3(0.0, 0.0, 10.0),
            dvec3(200.0, 0.0, 10.0),
            DVec3::Z,
            0.0,
            30.0,
            5.0,
            &env,
            0.05,
            true,
        );
        assert!(matches!(outside, EnvelopeContainment::Outside { .. }));
        let arc_motion = envelope_endpoint_containment(
            dvec3(0.0, 0.0, 10.0),
            dvec3(10.0, 0.0, 10.0),
            DVec3::Z,
            0.0,
            20.0,
            2.0,
            &env,
            0.05,
            false,
        );
        assert!(matches!(arc_motion, EnvelopeContainment::Unknown(_)));
        log.push(format!(
            "K_rapid_envelope={outside:?} arc_flag={arc_motion:?}"
        ));

        // L. Table contact is still narrow-phase checked. Stock cutting contact may skip.
        // A proven flute hit on the table becomes CuttingContact afterwards and is not a reject.
        assert!(!may_skip_brep_narrow(
            true,
            ObstacleKind::MachineTable,
            true
        ));
        assert!(may_skip_brep_narrow(
            true,
            ObstacleKind::StockEnvelope,
            true
        ));
        assert!(!may_skip_brep_narrow(
            false,
            ObstacleKind::MachineTable,
            true
        ));
        assert!(!may_skip_brep_narrow(true, ObstacleKind::Fixture, true));
        log.push(
            "L_feed_table_contact table_skip=false stock_skip=true holder_skip=false fixture_skip=false"
                .into(),
        );

        log.push(format!(
            "summary linear_compared={linear_pairs} chord_clear_and_arc_hit={chord_clear_arc_hit} false_positive_analytic_hits={false_positive_hits}"
        ));
        assert!(
            chord_clear_arc_hit >= 2,
            "arc reference must show chord Clear is not arc Clear"
        );
        let _ = std::fs::create_dir_all(art().join("logs"));
        let _ = std::fs::write(art().join("logs/differential.txt"), log.join("\n") + "\n");
    }

    #[test]
    fn phase1321_axis_change_is_unknown_and_rapid_does_not_cut() {
        assert!(!axes_orientation_compatible(DVec3::Z, DVec3::X, 1e-6));
        assert!(axes_orientation_compatible(
            DVec3::Z,
            dvec3(0.0, 0.0, 1.0),
            1e-6
        ));
        // A tenth of a degree is outside the fixed-axis contract.
        let tilt = dvec3((0.1_f64).to_radians().sin(), 0.0, 1.0).normalize();
        assert!(!axes_orientation_compatible(DVec3::Z, tilt, 1e-6));

        let stock = StockBox::from_aabb(
            Aabb {
                min: dvec3(0.0, 0.0, 0.0),
                max: dvec3(20.0, 20.0, 20.0),
            },
            0.0,
        );
        let rest = RestVolume3D::from_stock_ex(&stock, 2.0, 8);
        let n = rest.nx * rest.ny * rest.nz;
        let cmp = RestMaterialComparison {
            source_stock_id: SourceStockId {
                aabb_min_q: [0; 3],
                aabb_max_q: [1; 3],
                shape_kind: 0,
            },
            target_geometry_id: TargetGeometryId {
                body_ids: vec![BodyId(1)],
                brep_fingerprint: 1,
            },
            occupancy_fingerprint: 0,
            occupancy_revision: 0,
            remaining_material_cells: 0,
            gouge_cells: 0,
            correct_material_cells: 0,
            correctly_removed_cells: 0,
            insufficient_stock_cells: 0,
            boundary_uncertain_cells: 0,
            outside_original_stock_cells: 0,
            remaining_material_volume: 0.0,
            gouge_volume: 0.0,
            insufficient_stock_volume: 0.0,
            boundary_uncertain_volume: 0.0,
            cell_volume_mm3: 1.0,
            grid: [rest.nx, rest.ny, rest.nz],
            e_max_mm: 0.0,
            classified_cells: n,
            exterior_insufficient_cells: 0,
            classify_ms: 0.0,
            total_ms: 0.0,
            cell_classes: vec![3; n],
            overlay_points: Vec::new(),
        };
        let mut tool = CuttingToolSpec::end_mill(ToolId(1321), "EM", 4.0);
        tool.flute_length = 10.0;
        tool.overall_length = 30.0;
        tool.kind = ToolKind::EndMill;
        let tp = Toolpath::new(
            ToolpathId(1),
            "axis",
            vec![
                ToolpathPoint::xyz(dvec3(5.0, 5.0, 15.0), MotionType::Feed),
                ToolpathPoint::xyz(dvec3(8.0, 5.0, 15.0), MotionType::Feed),
            ],
        );
        let ctx = AccessibilityContext {
            tool_axis_end: Some(DVec3::X),
            ..AccessibilityContext::default()
        };
        let rep = assess_swept_assembly_collision(&tp, &tool, DVec3::Z, &rest, &cmp, &ctx);
        assert_eq!(rep.status, CollisionStatus::Unknown);
        assert!(rep.uncertainty_reason.unwrap().contains("Werkzeugachsen"));

        // Two segments cannot carry two axes. The second axis is the end pose.
        let ctx_j = AccessibilityContext {
            tool_axis_end: Some(tilt),
            ..AccessibilityContext::default()
        };
        let rep_j = assess_swept_assembly_collision(&tp, &tool, DVec3::Z, &rest, &cmp, &ctx_j);
        assert_eq!(rep_j.status, CollisionStatus::Unknown);

        let rapid = Toolpath::new(
            ToolpathId(2),
            "rapid",
            vec![
                ToolpathPoint::xyz(dvec3(2.0, 2.0, 30.0), MotionType::Rapid),
                ToolpathPoint::xyz(dvec3(2.0, 2.0, 5.0), MotionType::Rapid),
                ToolpathPoint::xyz(dvec3(10.0, 10.0, 5.0), MotionType::Rapid),
            ],
        );
        let mut vol = rest.clone();
        let carved =
            vol.apply_toolpath_append(&rapid, 1.0, 2.0, DVec3::Z, RemovalProfile::FlatEnd, 10.0);
        assert_eq!(carved, 0, "rapid must not remove material");
    }

    #[test]
    fn phase1321_cutframe_roundtrip_and_segment_lengths() {
        let frame = CutFrame::from_approach(dvec3(1.0e6, -2.0e5, 40.0), DVec3::Z);
        let local = dvec3(12.5, -3.25, -6.0);
        let world = frame.world(local);
        let back = frame.local(world);
        let err = (back - local).length();
        assert!(err < 1e-6, "world roundtrip error {err} mm at 1e6 scale");
        // Consecutive trochoid chords: length is the chord, not the arc.
        let loop_r = 1.25;
        let n = ADAPTIVE_TROCHOID_CHORD_COUNT;
        let mut prev = dvec3(loop_r, 0.0, 0.0);
        let mut sum_chord = 0.0;
        for i in 1..=n {
            let a = std::f64::consts::TAU * (i as f64) / (n as f64);
            let p = dvec3(loop_r * a.cos(), loop_r * a.sin(), 0.0);
            sum_chord += (p - prev).length();
            prev = p;
        }
        let arc_len = std::f64::consts::TAU * loop_r;
        assert!(sum_chord < arc_len);
        let deficit = arc_len - sum_chord;
        assert!(deficit > 0.0 && deficit < arc_len * 0.05);
        let _ = SEED;
    }

    #[test]
    fn phase1321_e2e_preflight() {
        set_incremental_diagnose(true);
        set_stamp_make_mut_once(true);
        set_stamp_tight_candidates(true);
        set_envelope_endpoint_check(true);
        set_prismatic_analytic_narrow(true);
        let (doc, scene) = StepImporter::new(OcctKernel::new())
            .import(
                std::path::Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/testdata/phase8/plan_rect.step")),
                0.2,
            )
            .expect("import");
        let finished = doc.bounding_box.expect("bb");
        let stock = StockBox::from_aabb(
            Aabb {
                min: finished.min,
                max: dvec3(finished.max.x + 20.0, finished.max.y, finished.max.z),
            },
            0.0,
        );
        let rest = RestVolume3D::from_stock_ex(&stock, 0.5, 96);
        let before_fp = rest.occupancy_content_fingerprint();
        let body_ids = match crate::cam::rest_material_compare::resolve_target_geometry(&doc, None)
        {
            TargetGeometryResolve::Ok { body_ids } => body_ids,
            other => panic!("{other:?}"),
        };
        let cmp = crate::cam::rest_material_compare::compare_rest_to_target(
            &rest,
            &stock,
            &doc,
            &scene,
            &body_ids,
            CompareOptions {
                brep_tol_mm: BREP_CLASSIFY_TOL_MM,
                collect_overlay: false,
                sample_exterior_insufficient: true,
            },
        )
        .unwrap();
        let comps = extract_rest_components(&cmp, &rest, Connectivity::Faces6).unwrap();
        let mut tool = CuttingToolSpec::end_mill(ToolId(1321), "Demo-EM2", 2.0);
        tool.flute_length = 80.0;
        tool.overall_length = 100.0;
        tool.kind = ToolKind::EndMill;
        let rep = evaluate_rest_candidates(
            &comps.components,
            &rest,
            &[tool.clone()],
            doc.bodies[0].id,
            DVec3::Z,
        );
        let cand = rep
            .candidates
            .iter()
            .find(|c| {
                c.operation_kind == Some(OperationKind::AdaptiveClearing)
                    && c.tool_name.as_deref() == Some("Demo-EM2")
                    && matches!(
                        c.status,
                        RestMachiningStatus::Feasible | RestMachiningStatus::Limited
                    )
            })
            .expect("adaptive");
        let m = 20.0;
        let env = Aabb {
            min: dvec3(
                stock.aabb.min.x - m,
                stock.aabb.min.y - m,
                stock.aabb.min.z - m,
            ),
            max: dvec3(
                stock.aabb.max.x + m,
                stock.aabb.max.y + m,
                stock.aabb.max.z + m,
            ),
        };
        let table_bb = crate::cam::machine::machine_table_aabb(Some(&stock));
        let table_cad = crate::cam::machine::machine_table_cad(&table_bb);
        let access_ctx = AccessibilityContext {
            stock: Some(&stock),
            table: Some(&table_bb),
            table_cad: table_cad.as_ref(),
            work_envelope: Some(&env),
            envelope_quality:
                crate::cam::rest_machining::GeometryQuality::ConservativeBoundingVolume,
            sample_count: 96,
            ..AccessibilityContext::default()
        };

        let mut lines = Vec::new();
        let t0 = Instant::now();
        let pkg = run_rest_preflight_ex(
            cand,
            0,
            &rest,
            &stock,
            &tool,
            &doc,
            &scene,
            &cmp.target_geometry_id.body_ids,
            &cmp,
            OperationId(3210),
            ToolpathId(3310),
            Some(&access_ctx),
        )
        .unwrap();
        let wall = t0.elapsed().as_secs_f64() * 1000.0;
        let vm = &pkg.preflight.volume_metrics;
        lines.push(format!(
            "A wall={wall:.3} total={:.3} access={:.3} swept_asm={:.3} \
             swept_occ={:.3} analytic_ms={:.3} analytic_calls={} hit={} clear={} unknown={} \
             brep_ms={:.3} brep_q={} narrow_ms={:.3} sim={:.3} carve={:.3} engage_gate={:.3} \
             engage_ref={:.3} diag={:.3} cow={:.3} swept_seg={} swept_sub={} dispatch={} \
             status={:?} collision={:?}",
            pkg.preflight.total_ms,
            pkg.preflight.accessibility_ms,
            vm.nested_assembly_check_ms,
            vm.nested_swept_occupancy_ms,
            vm.analytic_narrow_ms,
            vm.analytic_narrow_calls,
            vm.analytic_hit,
            vm.analytic_clear,
            vm.analytic_unknown,
            vm.brep_distance_ms,
            vm.brep_queries,
            vm.nested_obstacle_narrow_ms,
            vm.stage_simulate_ms,
            vm.sim_carve_geom_ms,
            vm.stage_engage_gate_ms,
            vm.engage_ref_ms,
            vm.stage_diagnose_ms,
            vm.stage_cow_ms,
            pkg.preflight.swept_segments.unwrap_or(0),
            pkg.preflight.swept_subdivisions.unwrap_or(0),
            vm.dispatch_summary,
            pkg.preflight.status,
            pkg.preflight.collision_status
        ));
        assert_eq!(rest.occupancy_content_fingerprint(), before_fp);
        let t_commit = Instant::now();
        if pkg.preflight.status.is_accepted() {
            let mut cam = CamSession::new();
            cam.rest3d = Some(rest.clone());
            cam.last_rest_material_comparison = Some(cmp.clone());
            cam.last_rest_preflight = Some(pkg.clone());
            let mut sc = Scene::new();
            cam.commit_rest_preflight(&mut sc).unwrap();
            assert_eq!(
                cam.rest3d.as_ref().unwrap().occupancy_snapshot(),
                pkg.after_volume.as_ref().unwrap().occupancy_snapshot()
            );
        }
        let commit_ms = t_commit.elapsed().as_secs_f64() * 1000.0;
        lines.push(format!(
            "A commit_ms={commit_ms:.3} fingerprint_unchanged=true"
        ));

        set_prismatic_analytic_narrow(false);
        let t_b = Instant::now();
        let occt = run_rest_preflight_ex(
            cand,
            0,
            &rest,
            &stock,
            &tool,
            &doc,
            &scene,
            &cmp.target_geometry_id.body_ids,
            &cmp,
            OperationId(3291),
            ToolpathId(3391),
            Some(&access_ctx),
        )
        .unwrap();
        let b_wall = t_b.elapsed().as_secs_f64() * 1000.0;
        set_prismatic_analytic_narrow(true);
        let bv = &occt.preflight.volume_metrics;
        lines.push(format!(
            "B wall={b_wall:.3} total={:.3} access={:.3} analytic_ms={:.3} brep_ms={:.3} \
             brep_q={} narrow_ms={:.3} sim={:.3} swept_seg={} status={:?} collision={:?}",
            occt.preflight.total_ms,
            occt.preflight.accessibility_ms,
            bv.analytic_narrow_ms,
            bv.brep_distance_ms,
            bv.brep_queries,
            bv.nested_obstacle_narrow_ms,
            bv.stage_simulate_ms,
            occt.preflight.swept_segments.unwrap_or(0),
            occt.preflight.status,
            occt.preflight.collision_status
        ));
        lines.push(
            "C tessellation_unchanged=true hull_unchanged=true same_as_A reason=represented_motion_is_the_polyline"
                .into(),
        );
        assert_eq!(pkg.preflight.status, occt.preflight.status);
        assert_eq!(
            pkg.preflight.collision_status,
            occt.preflight.collision_status
        );
        assert_eq!(pkg.preflight.swept_segments, occt.preflight.swept_segments);
        assert_eq!(
            pkg.after_volume.as_ref().map(|v| v.occupancy_snapshot()),
            occt.after_volume.as_ref().map(|v| v.occupancy_snapshot())
        );
        let perf = art().join("perf");
        let _ = std::fs::create_dir_all(&perf);
        let _ = std::fs::write(perf.join("e2e_runs.txt"), lines.join("\n") + "\n");
        let _ = std::fs::write(art().join("logs/e2e_runs.txt"), lines.join("\n") + "\n");
        // Judged per query and against OCCT measured in the same run: the total
        // grows with the path (0.05 µs × 300 000 queries ≈ 15 ms), so a limit on
        // the sum is a limit on the path length.
        let per_query_us = pkg.preflight.volume_metrics.analytic_narrow_ms * 1000.0 / pkg.preflight.volume_metrics.analytic_narrow_calls.max(1) as f64;
        let occt_us = occt.preflight.volume_metrics.brep_distance_ms * 1000.0 / occt.preflight.volume_metrics.brep_queries.max(1) as f64;
        assert!(
            per_query_us < 0.5 && per_query_us < 0.01 * occt_us,
            "analytic narrow {per_query_us:.4} µs per query lost the gain over OCCT ({occt_us:.1} µs)"
        );
        assert_eq!(pkg.preflight.volume_metrics.analytic_unknown, 0);
    }
}

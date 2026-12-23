//! Phase 13.20 — geometric hardening and OCCT differential validation.
//!
//! Fixed inputs (seed 132020 for the extra tilted batch). Analytic `Clear` while
//! OCCT reports a hit is a hard failure. `Unknown` is allowed.

#[cfg(test)]
mod tests {
    use crate::cad::kernel::OcctKernel;
    use crate::cad::occt_cyl::{BrepDistStatus, dist_cylinder_brep};
    use crate::cad::step_importer::StepImporter;
    use crate::cam::machine::default_machine_table_aabb;
    use crate::cam::operations::OperationKind;
    use crate::cam::rest_machining::ToolAssemblyProfile;
    use crate::cam::rest_machining::brep_collision::materialize_aabb_box_brep;
    use crate::cam::rest_machining::collision_accel::conservative_swept_cylinder_params;
    use crate::cam::rest_machining::obstacles::{
        CadObstacleGeometry, GeometryQuality, ObstacleKind,
    };
    use crate::cam::rest_machining::prismatic_analytic::{
        AnalyticKind, EnvelopeContainment, axis_aligned_cylinder_distance, cylinder_aabb_analytic,
        envelope_endpoint_containment, machine_table_prismatic_eligible, narrow_dispatch_label,
        numeric_abs_err_mm, point_cylinder_distance, segment_aabb_distance,
    };
    use crate::cam::rest_machining::{
        AccessibilityContext, Connectivity, RestMachiningStatus, evaluate_rest_candidates,
        extract_rest_components, run_rest_preflight_ex, set_envelope_endpoint_check,
        set_prismatic_analytic_narrow,
    };
    use crate::cam::rest_material_compare::{
        BREP_CLASSIFY_TOL_MM, CompareOptions, TargetGeometryResolve, set_incremental_diagnose,
    };
    use crate::cam::rest_volume3d::{
        RestVolume3D, set_stamp_make_mut_once, set_stamp_tight_candidates,
    };
    use crate::cam::session::CamSession;
    use crate::cam::stock::StockBox;
    use crate::cam::tool::{CuttingToolSpec, ToolKind};
    use crate::geometry::bounding_box::Aabb;
    use crate::scene::object_id::{OperationId, ToolId, ToolpathId};
    use crate::scene::scene::Scene;
    use glam::{DVec3, dvec3};
    use std::path::PathBuf;
    use std::sync::Mutex;
    use std::time::Instant;

    const SEED: u64 = 13_2020;

    fn art() -> PathBuf {
        crate::cam::cache_dir().join("phase13_20")
    }

    fn table() -> Aabb {
        default_machine_table_aabb()
    }

    fn shift(bb: &Aabb, d: DVec3) -> Aabb {
        Aabb {
            min: bb.min + d,
            max: bb.max + d,
        }
    }

    fn part(prism: bool, quality: GeometryQuality, bb: Aabb) -> CadObstacleGeometry {
        CadObstacleGeometry {
            brep_path: PathBuf::from("/tmp/phase1320-unused.brep"),
            local_origin_world: DVec3::ZERO,
            bounds_world: bb,
            geometry_quality: quality,
            geometry_version: 1,
            transform_version: 1,
            prismatic_aabb_solid: prism,
        }
    }

    fn nrm(v: DVec3) -> DVec3 {
        let n = v.length();
        assert!(n > 1e-15, "degenerate axis in test fixture");
        v / n
    }

    #[test]
    fn phase1320_segment_and_point_distance() {
        let bb = Aabb {
            min: dvec3(-1.0, -1.0, 0.0),
            max: dvec3(1.0, 1.0, 1.0),
        };
        let hover = segment_aabb_distance(dvec3(0.0, 0.0, 5.0), dvec3(2.0, 0.0, 5.0), &bb);
        assert!(
            (hover - 4.0).abs() < 1e-9,
            "segment above face, got {hover}"
        );
        let through = segment_aabb_distance(dvec3(0.0, 0.0, -1.0), dvec3(0.0, 0.0, 2.0), &bb);
        assert_eq!(through, 0.0, "segment through box");
        let beside = segment_aabb_distance(dvec3(3.0, 0.0, 0.5), dvec3(4.0, 0.0, 0.5), &bb);
        assert!(
            (beside - 2.0).abs() < 1e-9,
            "segment beside box, got {beside}"
        );

        let d_side = point_cylinder_distance(dvec3(5.0, 0.0, 2.0), DVec3::ZERO, DVec3::Z, 4.0, 2.0);
        assert!((d_side - 3.0).abs() < 1e-12, "lateral {d_side}");
        let d_cap = point_cylinder_distance(dvec3(0.0, 0.0, 6.0), DVec3::ZERO, DVec3::Z, 4.0, 2.0);
        assert!((d_cap - 2.0).abs() < 1e-12, "above cap {d_cap}");
        let d_in = point_cylinder_distance(dvec3(0.5, 0.0, 1.0), DVec3::ZERO, DVec3::Z, 4.0, 2.0);
        assert_eq!(d_in, 0.0);
        let d_rim = point_cylinder_distance(dvec3(3.0, 0.0, 6.0), DVec3::ZERO, DVec3::Z, 4.0, 2.0);
        assert!((d_rim - 5.0_f64.sqrt()).abs() < 1e-12, "cap rim {d_rim}");
    }

    #[test]
    fn phase1320_closed_form_cases() {
        let bb = table();
        let tol = 0.05;
        let cases = [
            (
                "center_above",
                dvec3(0.0, 0.0, 5.0),
                DVec3::Z,
                5.0,
                20.0,
                5.0,
            ),
            ("penetrate", dvec3(0.0, 0.0, -5.0), DVec3::Z, 5.0, 30.0, 0.0),
            (
                "just_above",
                dvec3(0.0, 0.0, 0.02),
                DVec3::Z,
                4.0,
                10.0,
                0.02,
            ),
            (
                "just_below",
                dvec3(0.0, 0.0, -0.02),
                DVec3::Z,
                4.0,
                10.0,
                0.0,
            ),
            (
                "edge_tangent",
                dvec3(304.0, 0.0, -10.0),
                DVec3::Z,
                4.0,
                10.0,
                0.0,
            ),
            (
                "edge_gap",
                dvec3(304.03, 0.0, -10.0),
                DVec3::Z,
                4.0,
                10.0,
                0.03,
            ),
            (
                "just_inside_edge",
                dvec3(303.8, 0.0, -10.0),
                DVec3::Z,
                4.0,
                10.0,
                0.0,
            ),
            (
                "outside_xy",
                dvec3(400.0, 0.0, 5.0),
                DVec3::Z,
                5.0,
                10.0,
                (95.0_f64.hypot(5.0)),
            ),
            ("along_x", dvec3(0.0, 0.0, -10.0), DVec3::X, 3.0, 20.0, 0.0),
            (
                "along_neg_z",
                dvec3(0.0, 0.0, 5.0),
                -DVec3::Z,
                3.0,
                10.0,
                0.0,
            ),
        ];
        for (name, origin, axis, r, h, expect) in cases {
            let got = axis_aligned_cylinder_distance(origin, axis, h, r, &bb).expect(name);
            assert!(
                (got - expect).abs() < 1e-9,
                "{name}: got {got} expect {expect}"
            );
            let v = cylinder_aabb_analytic(origin, axis, h, r, &bb, tol);
            if expect > tol + numeric_abs_err_mm(1.0e3) {
                assert_eq!(v.kind, AnalyticKind::Clear, "{name}");
            } else if expect + numeric_abs_err_mm(1.0e3) <= tol {
                assert_eq!(v.kind, AnalyticKind::Hit, "{name}");
            }
        }
        // Corner of the table top (300, 450, 0): disk tangent along the diagonal.
        let r = 5.0;
        let s = std::f64::consts::FRAC_1_SQRT_2;
        let tangent = dvec3(300.0 + r * s, 450.0 + r * s, -8.0);
        let d_tan = axis_aligned_cylinder_distance(tangent, DVec3::Z, 6.0, r, &bb).unwrap();
        assert!(d_tan < 1e-9, "corner tangent {d_tan}");
        let gap = dvec3(300.0 + (r + 0.04) * s, 450.0 + (r + 0.04) * s, -8.0);
        let d_gap = axis_aligned_cylinder_distance(gap, DVec3::Z, 6.0, r, &bb).unwrap();
        assert!((d_gap - 0.04).abs() < 1e-9, "corner gap {d_gap}");
    }

    #[test]
    fn phase1320_unknown_on_degenerate_input() {
        let bb = table();
        let bad = [
            cylinder_aabb_analytic(DVec3::ZERO, DVec3::ZERO, 10.0, 2.0, &bb, 0.05),
            cylinder_aabb_analytic(DVec3::ZERO, DVec3::Z, 10.0, 0.0, &bb, 0.05),
            cylinder_aabb_analytic(DVec3::ZERO, DVec3::Z, 0.0, 2.0, &bb, 0.05),
            cylinder_aabb_analytic(DVec3::ZERO, DVec3::Z, -1.0, 2.0, &bb, 0.05),
            cylinder_aabb_analytic(dvec3(f64::NAN, 0.0, 0.0), DVec3::Z, 10.0, 2.0, &bb, 0.05),
            cylinder_aabb_analytic(
                DVec3::ZERO,
                DVec3::Z,
                10.0,
                2.0,
                &Aabb {
                    min: dvec3(1.0, 0.0, 0.0),
                    max: dvec3(0.0, 1.0, 1.0),
                },
                0.05,
            ),
        ];
        for v in bad {
            assert_eq!(v.kind, AnalyticKind::Unknown, "{}", v.reason);
        }
        // Tiny cylinder that really intersects: tol above the numeric band → Hit.
        let tiny = cylinder_aabb_analytic(dvec3(0.0, 0.0, -1.0), DVec3::Z, 2.0, 1e-4, &bb, 1e-4);
        assert_eq!(tiny.kind, AnalyticKind::Hit, "{}", tiny.reason);
        // Exact contact with tol = 0 sits in the numeric band → Unknown, never Clear.
        let knife = cylinder_aabb_analytic(dvec3(304.0, 0.0, -10.0), DVec3::Z, 8.0, 4.0, &bb, 0.0);
        assert_eq!(knife.kind, AnalyticKind::Unknown, "{}", knife.reason);
        let long = cylinder_aabb_analytic(dvec3(0.0, 0.0, 1.0), DVec3::Z, 500.0, 0.05, &bb, 0.05);
        assert_eq!(long.kind, AnalyticKind::Clear, "{}", long.reason);
    }

    #[test]
    fn phase1320_dispatch_blocks_non_prismatic() {
        let bb = table();
        let prism = part(true, GeometryQuality::ExactKnown, bb);
        let step = part(false, GeometryQuality::ExactKnown, bb);
        let bad_bounds = part(
            true,
            GeometryQuality::ExactKnown,
            Aabb {
                min: dvec3(1.0, 0.0, 0.0),
                max: dvec3(-1.0, 1.0, 1.0),
            },
        );
        let unknown_q = part(true, GeometryQuality::Unknown, bb);
        let refs = [&prism];
        assert!(machine_table_prismatic_eligible(
            ObstacleKind::MachineTable,
            GeometryQuality::ExactKnown,
            &refs,
        ));
        assert!(!machine_table_prismatic_eligible(
            ObstacleKind::Fixture,
            GeometryQuality::ExactKnown,
            &refs,
        ));
        assert_eq!(
            narrow_dispatch_label(
                false,
                true,
                ObstacleKind::MachineTable,
                GeometryQuality::ExactKnown,
                &refs,
            ),
            "analytic:MachineTable:prismatic_aabb"
        );
        assert_eq!(
            narrow_dispatch_label(
                false,
                true,
                ObstacleKind::Fixture,
                GeometryQuality::ExactKnown,
                &[&prism],
            ),
            "occt:Fixture"
        );
        assert_eq!(
            narrow_dispatch_label(
                false,
                true,
                ObstacleKind::MachineTable,
                GeometryQuality::ExactKnown,
                &[&step],
            ),
            "occt:MachineTable:not_prismatic"
        );
        assert_eq!(
            narrow_dispatch_label(
                false,
                true,
                ObstacleKind::MachineTable,
                GeometryQuality::Unknown,
                &[&unknown_q],
            ),
            "occt:MachineTable:ineligible"
        );
        assert_eq!(
            narrow_dispatch_label(
                false,
                true,
                ObstacleKind::MachineTable,
                GeometryQuality::ExactKnown,
                &[&bad_bounds],
            ),
            "occt:MachineTable:ineligible"
        );
        assert_eq!(
            narrow_dispatch_label(
                true,
                true,
                ObstacleKind::MachineTable,
                GeometryQuality::ExactKnown,
                &refs,
            ),
            "occt:legacy_narrow"
        );
        assert_eq!(
            narrow_dispatch_label(
                false,
                false,
                ObstacleKind::MachineTable,
                GeometryQuality::ExactKnown,
                &refs,
            ),
            "occt:analytic_disabled"
        );
        assert_eq!(
            narrow_dispatch_label(
                false,
                true,
                ObstacleKind::KeepOut,
                GeometryQuality::ExactKnown,
                &refs,
            ),
            "occt:other"
        );
        assert!(!machine_table_prismatic_eligible(
            ObstacleKind::MachineTable,
            GeometryQuality::ExactKnown,
            &[],
        ));
    }

    #[test]
    fn phase1320_envelope_linear_only() {
        let env = Aabb {
            min: dvec3(0.0, 0.0, 0.0),
            max: dvec3(100.0, 100.0, 80.0),
        };
        let inside = envelope_endpoint_containment(
            dvec3(20.0, 20.0, 10.0),
            dvec3(40.0, 25.0, 12.0),
            DVec3::Z,
            0.0,
            30.0,
            4.0,
            &env,
            0.05,
            true,
        );
        assert_eq!(inside, EnvelopeContainment::Inside);
        let outside = envelope_endpoint_containment(
            dvec3(20.0, 20.0, 10.0),
            dvec3(120.0, 20.0, 10.0),
            DVec3::Z,
            0.0,
            10.0,
            2.0,
            &env,
            0.0,
            true,
        );
        assert!(matches!(outside, EnvelopeContainment::Outside { .. }));
        let arc = envelope_endpoint_containment(
            dvec3(1.0, 5.0, 5.0),
            dvec3(9.0, 5.0, 5.0),
            DVec3::Z,
            0.0,
            0.0,
            0.0,
            &Aabb {
                min: dvec3(0.0, 0.0, 0.0),
                max: dvec3(10.0, 10.0, 10.0),
            },
            0.0,
            false,
        );
        assert!(matches!(arc, EnvelopeContainment::Unknown(_)));
        // The chord would be inside; a semicircle bulge at y=12 would not.
        let chord = envelope_endpoint_containment(
            dvec3(1.0, 5.0, 5.0),
            dvec3(9.0, 5.0, 5.0),
            DVec3::Z,
            0.0,
            0.0,
            0.0,
            &Aabb {
                min: dvec3(0.0, 0.0, 0.0),
                max: dvec3(10.0, 10.0, 10.0),
            },
            0.0,
            true,
        );
        assert_eq!(chord, EnvelopeContainment::Inside);
        let bulge = dvec3(5.0, 12.0, 5.0);
        assert!(bulge.y > 10.0);
        let degenerate = envelope_endpoint_containment(
            dvec3(1.0, 1.0, 1.0),
            dvec3(2.0, 1.0, 1.0),
            DVec3::ZERO,
            0.0,
            5.0,
            1.0,
            &env,
            0.0,
            true,
        );
        assert!(matches!(degenerate, EnvelopeContainment::Unknown(_)));
        let too_fat = envelope_endpoint_containment(
            dvec3(5.0, 5.0, 5.0),
            dvec3(6.0, 5.0, 5.0),
            DVec3::Z,
            0.0,
            1.0,
            80.0,
            &Aabb {
                min: DVec3::ZERO,
                max: dvec3(10.0, 10.0, 10.0),
            },
            0.0,
            true,
        );
        assert!(matches!(too_fat, EnvelopeContainment::Unknown(_)));

        // Sub-poses of an Inside motion stay Inside (convexity).
        if let EnvelopeContainment::Inside = inside {
            for i in 0..=8 {
                let t = i as f64 / 8.0;
                let tip = dvec3(20.0, 20.0, 10.0).lerp(dvec3(40.0, 25.0, 12.0), t);
                let sub = envelope_endpoint_containment(
                    tip,
                    tip,
                    DVec3::Z,
                    0.0,
                    30.0,
                    4.0,
                    &env,
                    0.05,
                    true,
                );
                assert_eq!(sub, EnvelopeContainment::Inside, "sample {i}");
            }
        }
    }

    #[test]
    fn phase1320_supported_cylinders_only() {
        let mut tool = CuttingToolSpec::end_mill(ToolId(1320), "EM10", 10.0);
        tool.flute_length = 40.0;
        tool.overall_length = 80.0;
        tool.kind = ToolKind::EndMill;
        let profile = ToolAssemblyProfile::from_tool(&tool);
        let segs = profile.segments();
        assert!(segs.len() >= 2, "flute + holder cylinders");
        let bb = table();
        for seg in &segs {
            assert!(seg.radius_mm > 0.0, "{:?}", seg.component);
            let clear = cylinder_aabb_analytic(
                dvec3(0.0, 0.0, 30.0),
                DVec3::Z,
                (seg.z1_mm - seg.z0_mm).max(1.0),
                seg.radius_mm,
                &bb,
                0.05,
            );
            assert_eq!(clear.kind, AnalyticKind::Clear, "{:?}", seg.component);
            let hit = cylinder_aabb_analytic(
                dvec3(0.0, 0.0, -10.0),
                DVec3::Z,
                (seg.z1_mm - seg.z0_mm).max(1.0),
                seg.radius_mm,
                &bb,
                0.05,
            );
            assert_eq!(hit.kind, AnalyticKind::Hit, "{:?}", seg.component);
        }
    }

    struct DiffCase {
        name: &'static str,
        origin: DVec3,
        axis: DVec3,
        radius: f64,
        height: f64,
        tol: f64,
        bb: Aabb,
    }

    fn lcg(state: &mut u64) -> f64 {
        *state = state
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1);
        ((*state >> 33) as f64) / (1u64 << 31) as f64
    }

    fn compare_case(case: &DiffCase, brep: &std::path::Path, log: &mut Vec<String>) {
        let axis = nrm(case.axis);
        let v = cylinder_aabb_analytic(
            case.origin,
            axis,
            case.height,
            case.radius,
            &case.bb,
            case.tol,
        );
        let d = dist_cylinder_brep(brep, case.origin, axis, case.radius, case.height, 0.0);
        assert_eq!(
            d.status,
            BrepDistStatus::Ok,
            "{} OCCT status {:?}",
            case.name,
            d.status
        );
        let occt_hit = d.distance_mm <= case.tol.max(0.0);
        if occt_hit && v.kind == AnalyticKind::Clear {
            panic!(
                "{} OCCT hit dist={} tol={} but analytic Clear ({})",
                case.name, d.distance_mm, case.tol, v.reason
            );
        }
        if !occt_hit && d.distance_mm > case.tol + 0.05 && v.kind == AnalyticKind::Hit {
            panic!(
                "{} analytic Hit but OCCT dist={} ≫ tol={} ({})",
                case.name, d.distance_mm, case.tol, v.reason
            );
        }
        if v.kind == AnalyticKind::Clear {
            if let Some(lower) = v.distance_mm {
                if !v.distance_exact {
                    assert!(
                        lower <= d.distance_mm + 1e-3,
                        "{} lower bound {lower} > OCCT {}",
                        case.name,
                        d.distance_mm
                    );
                }
            }
        }
        if v.distance_exact {
            if let Some(ad) = v.distance_mm {
                let err = (ad - d.distance_mm).abs();
                assert!(
                    err < 1e-3,
                    "{} exact dist analytic {ad} OCCT {} err {err} ({})",
                    case.name,
                    d.distance_mm,
                    v.reason
                );
            }
        }
        log.push(format!(
            "{} analytic={:?} exact={} adist={:?} occt={:.6} tol={} reason={}",
            case.name, v.kind, v.distance_exact, v.distance_mm, d.distance_mm, case.tol, v.reason
        ));
    }

    #[test]
    fn phase1320_differential_against_occt() {
        let dir = art().join("brep");
        let _ = std::fs::create_dir_all(&dir);
        let bb = table();
        let brep =
            materialize_aabb_box_brep(&dir, "table_prism", bb.min, bb.max).expect("box brep");
        let shift_bb = shift(&bb, dvec3(50_000.0, -20_000.0, 1_000.0));
        let brep_shift = materialize_aabb_box_brep(&dir, "table_shift", shift_bb.min, shift_bb.max)
            .expect("shifted box");

        let r = 4.0;
        let s = std::f64::consts::FRAC_1_SQRT_2;
        let mut cases = vec![
            DiffCase {
                name: "A_parallel_z_center",
                origin: dvec3(0.0, 0.0, 5.0),
                axis: DVec3::Z,
                radius: 5.0,
                height: 20.0,
                tol: 0.05,
                bb,
            },
            DiffCase {
                name: "A_slight_tilt",
                origin: dvec3(0.0, 0.0, 8.0),
                axis: nrm(dvec3(0.02, 0.0, 1.0)),
                radius: 4.0,
                height: 15.0,
                tol: 0.05,
                bb,
            },
            DiffCase {
                name: "A_thirty_deg",
                origin: dvec3(0.0, 0.0, 12.0),
                axis: nrm(dvec3(1.0, 0.0, 1.0)),
                radius: 3.0,
                height: 20.0,
                tol: 0.05,
                bb,
            },
            DiffCase {
                name: "A_near_parallel",
                origin: dvec3(0.0, 0.0, 6.0),
                axis: nrm(dvec3(1e-8, 0.0, 1.0)),
                radius: 4.0,
                height: 12.0,
                tol: 0.05,
                bb,
            },
            DiffCase {
                name: "A_near_orthogonal",
                origin: dvec3(0.0, 0.0, -10.0),
                axis: nrm(dvec3(1.0, 0.0, 1e-8)),
                radius: 3.0,
                height: 20.0,
                tol: 0.05,
                bb,
            },
            DiffCase {
                name: "A_orthogonal_x",
                origin: dvec3(-20.0, 0.0, -10.0),
                axis: DVec3::X,
                radius: 3.0,
                height: 40.0,
                tol: 0.05,
                bb,
            },
            DiffCase {
                name: "A_snap_inside",
                origin: dvec3(0.0, 0.0, 4.0),
                axis: nrm(dvec3(1e-13, 0.0, 1.0)),
                radius: 2.0,
                height: 8.0,
                tol: 0.05,
                bb,
            },
            DiffCase {
                name: "A_snap_outside",
                origin: dvec3(0.0, 0.0, 4.0),
                axis: nrm(dvec3(1e-6, 0.0, 1.0)),
                radius: 2.0,
                height: 8.0,
                tol: 0.05,
                bb,
            },
            DiffCase {
                name: "B_center",
                origin: dvec3(0.0, 0.0, -8.0),
                axis: DVec3::Z,
                radius: 6.0,
                height: 10.0,
                tol: 0.05,
                bb,
            },
            DiffCase {
                name: "B_edge",
                origin: dvec3(304.0, 10.0, -10.0),
                axis: DVec3::Z,
                radius: r,
                height: 8.0,
                tol: 0.05,
                bb,
            },
            DiffCase {
                name: "B_corner",
                origin: dvec3(300.0 + r * s, 450.0 + r * s, -8.0),
                axis: DVec3::Z,
                radius: r,
                height: 6.0,
                tol: 0.05,
                bb,
            },
            DiffCase {
                name: "B_just_out",
                origin: dvec3(310.0, 0.0, -8.0),
                axis: DVec3::Z,
                radius: 4.0,
                height: 6.0,
                tol: 0.05,
                bb,
            },
            DiffCase {
                name: "B_just_in",
                origin: dvec3(303.7, 0.0, -8.0),
                axis: DVec3::Z,
                radius: 4.0,
                height: 6.0,
                tol: 0.05,
                bb,
            },
            DiffCase {
                name: "B_just_above",
                origin: dvec3(0.0, 0.0, 0.02),
                axis: DVec3::Z,
                radius: 5.0,
                height: 12.0,
                tol: 0.01,
                bb,
            },
            DiffCase {
                name: "B_just_above_as_hit",
                origin: dvec3(0.0, 0.0, 0.02),
                axis: DVec3::Z,
                radius: 5.0,
                height: 12.0,
                tol: 0.05,
                bb,
            },
            DiffCase {
                name: "B_just_below",
                origin: dvec3(0.0, 0.0, -0.02),
                axis: DVec3::Z,
                radius: 5.0,
                height: 12.0,
                tol: 0.05,
                bb,
            },
            DiffCase {
                name: "C_deep_hit",
                origin: dvec3(0.0, 0.0, -15.0),
                axis: DVec3::Z,
                radius: 8.0,
                height: 40.0,
                tol: 0.05,
                bb,
            },
            DiffCase {
                name: "C_deep_clear",
                origin: dvec3(0.0, 0.0, 25.0),
                axis: DVec3::Z,
                radius: 8.0,
                height: 10.0,
                tol: 0.05,
                bb,
            },
            DiffCase {
                name: "C_tangent_tol0",
                origin: dvec3(304.0, 0.0, -10.0),
                axis: DVec3::Z,
                radius: 4.0,
                height: 8.0,
                tol: 0.0,
                bb,
            },
            DiffCase {
                name: "C_tangent_tol",
                origin: dvec3(304.0, 0.0, -10.0),
                axis: DVec3::Z,
                radius: 4.0,
                height: 8.0,
                tol: 1e-4,
                bb,
            },
            DiffCase {
                name: "C_under_tol",
                origin: dvec3(304.02, 0.0, -10.0),
                axis: DVec3::Z,
                radius: 4.0,
                height: 8.0,
                tol: 0.05,
                bb,
            },
            DiffCase {
                name: "C_over_tol",
                origin: dvec3(304.08, 0.0, -10.0),
                axis: DVec3::Z,
                radius: 4.0,
                height: 8.0,
                tol: 0.05,
                bb,
            },
            DiffCase {
                name: "C_edge_contact",
                origin: dvec3(300.0, 0.0, -6.0),
                axis: DVec3::Z,
                radius: 0.0_f64.max(2.0),
                height: 4.0,
                tol: 0.05,
                bb,
            },
            DiffCase {
                name: "D_small_r",
                origin: dvec3(0.0, 0.0, 1.0),
                axis: DVec3::Z,
                radius: 0.05,
                height: 80.0,
                tol: 0.05,
                bb,
            },
            DiffCase {
                name: "D_long",
                origin: dvec3(10.0, 10.0, 2.0),
                axis: DVec3::Z,
                radius: 3.0,
                height: 400.0,
                tol: 0.05,
                bb,
            },
            DiffCase {
                name: "D_fat",
                origin: dvec3(0.0, 0.0, 50.0),
                axis: DVec3::Z,
                radius: 40.0,
                height: 10.0,
                tol: 0.05,
                bb,
            },
            DiffCase {
                name: "N_large_coord",
                origin: dvec3(50_000.0, -20_000.0, 1_006.0),
                axis: DVec3::Z,
                radius: 5.0,
                height: 12.0,
                tol: 0.05,
                bb: shift_bb,
            },
            DiffCase {
                name: "N_large_hit",
                origin: dvec3(50_000.0, -20_000.0, 990.0),
                axis: DVec3::Z,
                radius: 5.0,
                height: 20.0,
                tol: 0.05,
                bb: shift_bb,
            },
        ];

        // Seeded tilted batch. Parameters are fully determined by SEED.
        let mut state = SEED;
        for i in 0..16 {
            let ang = lcg(&mut state) * std::f64::consts::FRAC_PI_2;
            let axis = nrm(dvec3(
                ang.sin(),
                0.15 * lcg(&mut state),
                ang.cos().abs().max(0.05),
            ));
            let lift = 2.0 + lcg(&mut state) * 20.0;
            let radius = 1.0 + lcg(&mut state) * 8.0;
            let height = 5.0 + lcg(&mut state) * 40.0;
            let x = -80.0 + lcg(&mut state) * 160.0;
            let y = -80.0 + lcg(&mut state) * 160.0;
            let label: &'static str = Box::leak(
                format!("seed{i} o=({x:.4},{y:.4},{lift:.4}) R={radius:.4} H={height:.4}")
                    .into_boxed_str(),
            );
            cases.push(DiffCase {
                name: label,
                origin: dvec3(x, y, lift),
                axis,
                radius,
                height,
                tol: 0.05,
                bb,
            });
        }

        let mut log = Vec::new();
        log.push(format!("seed={SEED}"));
        for case in &cases {
            let path = if case.name.starts_with("N_large") {
                brep_shift.as_path()
            } else {
                brep.as_path()
            };
            let named = DiffCase {
                name: case.name,
                origin: case.origin,
                axis: case.axis,
                radius: case.radius,
                height: case.height,
                tol: case.tol,
                bb: case.bb,
            };
            compare_case(&named, path, &mut log);
        }

        // Motions: same swept cylinder into analytic and OCCT.
        let motions = [
            (
                "E_static",
                dvec3(0.0, 0.0, 8.0),
                dvec3(0.0, 0.0, 8.0),
                DVec3::Z,
                0.0,
                20.0,
                4.0,
            ),
            (
                "E_short",
                dvec3(0.0, 0.0, 8.0),
                dvec3(0.2, 0.0, 8.0),
                DVec3::Z,
                0.0,
                20.0,
                4.0,
            ),
            (
                "E_long",
                dvec3(-40.0, 0.0, 8.0),
                dvec3(40.0, 0.0, 8.0),
                DVec3::Z,
                0.0,
                15.0,
                3.0,
            ),
            (
                "E_parallel_edge",
                dvec3(306.0, -40.0, -8.0),
                dvec3(306.0, 40.0, -8.0),
                DVec3::Z,
                0.0,
                6.0,
                4.0,
            ),
            (
                "E_over_corner",
                dvec3(290.0, 440.0, -8.0),
                dvec3(320.0, 470.0, -8.0),
                DVec3::Z,
                0.0,
                6.0,
                3.0,
            ),
            (
                "E_tilted_move",
                dvec3(-10.0, 0.0, 15.0),
                dvec3(10.0, 0.0, 15.0),
                nrm(dvec3(0.3, 0.0, 1.0)),
                0.0,
                18.0,
                3.0,
            ),
            (
                "E_start_clear_end_hit",
                dvec3(0.0, 0.0, 10.0),
                dvec3(0.0, 0.0, -5.0),
                DVec3::Z,
                0.0,
                12.0,
                4.0,
            ),
            (
                "E_start_hit_end_clear",
                dvec3(0.0, 0.0, -5.0),
                dvec3(0.0, 0.0, 10.0),
                DVec3::Z,
                0.0,
                12.0,
                4.0,
            ),
        ];
        for (name, tip0, tip1, axis, z0, z1, radius) in motions {
            let cyl =
                conservative_swept_cylinder_params(tip0, tip1, axis, z0, z1, radius).expect(name);
            // Endpoint poses: a hit at either end must not become a swept Clear.
            for (tag, tip) in [("start", tip0), ("end", tip1)] {
                let origin = tip + axis * z0;
                let end_case = DiffCase {
                    name: "endpoint",
                    origin,
                    axis,
                    radius,
                    height: (z1 - z0).max(1e-6),
                    tol: 0.05,
                    bb,
                };
                let mut elog = Vec::new();
                compare_case(&end_case, brep.as_path(), &mut elog);
                let end_hit = elog[0].contains("occt=")
                    && dist_cylinder_brep(
                        brep.as_path(),
                        origin,
                        nrm(axis),
                        radius,
                        (z1 - z0).max(1e-6),
                        0.0,
                    )
                    .distance_mm
                        <= 0.05;
                let swept = cylinder_aabb_analytic(
                    cyl.origin,
                    cyl.axis,
                    cyl.height_mm,
                    cyl.radius_mm,
                    &bb,
                    0.05,
                );
                if end_hit {
                    assert_ne!(
                        swept.kind,
                        AnalyticKind::Clear,
                        "{name} {tag} endpoint hits but swept cylinder Clear"
                    );
                }
                let _ = tag;
            }
            compare_case(
                &DiffCase {
                    name,
                    origin: cyl.origin,
                    axis: cyl.axis,
                    radius: cyl.radius_mm,
                    height: cyl.height_mm,
                    tol: 0.05,
                    bb,
                },
                brep.as_path(),
                &mut log,
            );
        }

        let _ = std::fs::create_dir_all(art().join("logs"));
        let _ = std::fs::write(art().join("logs/differential.txt"), log.join("\n") + "\n");
        let hits = log
            .iter()
            .filter(|l| l.contains("OCCT") || l.contains("occt="))
            .count();
        assert!(hits > 10, "differential log empty");
    }

    static OCCT_LOCK: Mutex<()> = Mutex::new(());

    fn plan_rect_gui() -> (
        crate::cad::geometry::CadDocument,
        Scene,
        StockBox,
        RestVolume3D,
    ) {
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
        (doc, scene, stock, rest)
    }

    #[test]
    fn phase1320_gui_perf_cow_and_status() {
        let _g = OCCT_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        set_incremental_diagnose(true);
        set_stamp_make_mut_once(true);
        set_stamp_tight_candidates(true);
        set_envelope_endpoint_check(true);
        set_prismatic_analytic_narrow(true);
        let (doc, scene, stock, rest) = plan_rect_gui();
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
        let tools = vec![{
            let mut t = CuttingToolSpec::end_mill(ToolId(1320), "Demo-EM2", 2.0);
            t.flute_length = 80.0;
            t.overall_length = 100.0;
            t.kind = ToolKind::EndMill;
            t
        }];
        let rep =
            evaluate_rest_candidates(&comps.components, &rest, &tools, doc.bodies[0].id, DVec3::Z);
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
            .or_else(|| {
                rep.candidates.iter().find(|c| {
                    c.operation_kind == Some(OperationKind::AdaptiveClearing)
                        && matches!(
                            c.status,
                            RestMachiningStatus::Feasible | RestMachiningStatus::Limited
                        )
                })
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

        let mut rows = Vec::new();
        let mut last = None;
        for trial in 0..5 {
            let t0 = Instant::now();
            let pkg = run_rest_preflight_ex(
                cand,
                0,
                &rest,
                &stock,
                &tools[0],
                &doc,
                &scene,
                &cmp.target_geometry_id.body_ids,
                &cmp,
                OperationId(3200 + trial),
                ToolpathId(3300 + trial),
                Some(&access_ctx),
            )
            .unwrap();
            let wall = t0.elapsed().as_secs_f64() * 1000.0;
            let vm = &pkg.preflight.volume_metrics;
            rows.push((
                wall,
                pkg.preflight.total_ms,
                pkg.preflight.accessibility_ms,
                vm.analytic_narrow_ms,
                vm.brep_distance_ms,
                vm.nested_obstacle_narrow_ms,
                vm.analytic_narrow_calls,
                vm.analytic_hit,
                vm.analytic_clear,
                vm.analytic_unknown,
                vm.brep_queries,
                vm.dispatch_summary.clone(),
                pkg.preflight.status,
            ));
            last = Some(pkg);
        }
        let pkg = last.unwrap();
        assert_eq!(rest.occupancy_content_fingerprint(), before_fp);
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

        set_prismatic_analytic_narrow(false);
        let t_occt = Instant::now();
        let occt = run_rest_preflight_ex(
            cand,
            0,
            &rest,
            &stock,
            &tools[0],
            &doc,
            &scene,
            &cmp.target_geometry_id.body_ids,
            &cmp,
            OperationId(3290),
            ToolpathId(3390),
            Some(&access_ctx),
        )
        .unwrap();
        let occt_wall = t_occt.elapsed().as_secs_f64() * 1000.0;
        set_prismatic_analytic_narrow(true);
        set_envelope_endpoint_check(true);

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
        assert_eq!(rest.occupancy_content_fingerprint(), before_fp);

        let mut analytic_ms: Vec<f64> = rows.iter().map(|r| r.3).collect();
        analytic_ms.sort_by(|a, b| a.partial_cmp(b).unwrap());
        let median_analytic = analytic_ms[2];
        let mut walls: Vec<f64> = rows.iter().map(|r| r.0).collect();
        walls.sort_by(|a, b| a.partial_cmp(b).unwrap());
        let mut lines = vec![format!(
            "median_wall_ms={:.3} median_analytic_narrow_ms={:.3} occt_wall_ms={:.3} \
             occt_access_ms={:.3} occt_narrow_ms={:.3} status={:?} collision={:?}",
            walls[2],
            median_analytic,
            occt_wall,
            occt.preflight.accessibility_ms,
            occt.preflight.volume_metrics.nested_obstacle_narrow_ms,
            pkg.preflight.status,
            pkg.preflight.collision_status
        )];
        for (i, r) in rows.iter().enumerate() {
            lines.push(format!(
                "trial={i} wall={:.3} total={:.3} access={:.3} analytic_ms={:.3} \
                 brep_ms={:.3} narrow_ms={:.3} calls={} hit={} clear={} unknown={} \
                 brep_q={} dispatch={} status={:?}",
                r.0, r.1, r.2, r.3, r.4, r.5, r.6, r.7, r.8, r.9, r.10, r.11, r.12
            ));
        }
        let perf_dir = art().join("perf");
        let _ = std::fs::create_dir_all(&perf_dir);
        let _ = std::fs::write(perf_dir.join("gui_runs.txt"), lines.join("\n") + "\n");
        let _ = std::fs::write(art().join("logs/gui_runs.txt"), lines.join("\n") + "\n");
        // Judged per query and against OCCT measured in the same run: the total
        // grows with the path (0.05 µs × 300 000 queries ≈ 15 ms), so a limit on
        // the sum is a limit on the path length.
        let per_query_us = median_analytic * 1000.0 / rows[0].6.max(1) as f64;
        let occt_us = occt.preflight.volume_metrics.brep_distance_ms * 1000.0 / occt.preflight.volume_metrics.brep_queries.max(1) as f64;
        assert!(
            per_query_us < 0.5 && per_query_us < 0.01 * occt_us,
            "analytic narrow {per_query_us:.4} µs per query lost the gain over OCCT ({occt_us:.1} µs)"
        );
        assert!(
            rows.iter().all(|r| r.9 == 0),
            "analytic Unknown on the GUI path would fall back to OCCT: {lines:?}"
        );
        let _ = tools;
    }
}

//! Central 3+1 machine kinematics: strategy axis filter, orientation reach,
//! planner alternatives (positioned 3+1 setups) and export refusal.

#[cfg(test)]
mod tests {
    use crate::cad::kernel::OcctKernel;
    use crate::cad::step_importer::StepImporter;
    use crate::cam::engine::CamEngine;
    use crate::cam::feasibility::FeasibilityStatus;
    use crate::cam::feature::FeatureKind;
    use crate::cam::machine_kinematics::{
        AxisRequirement, MachineKinematics, OrientationReach, RotaryAxis, RotaryAxisName,
        RotaryConfig, check_strategy_axes, orientation_reach,
    };
    use crate::cam::operations::OperationKind;
    use crate::cam::session::CamSession;
    use crate::cam::strategy::{StrategyVerdict, evaluate_machine_capability};
    use crate::cam::toolpath_export::{
        assert_machine_executable_for_export, assert_setup_rotary_exportable,
    };
    use glam::{DQuat, DVec3, dvec3};
    use std::path::{Path, PathBuf};

    fn a_axis(limits: Option<(f64, f64)>) -> RotaryAxis {
        RotaryAxis {
            name: RotaryAxisName::A,
            axis_machine: DVec3::X,
            limits_deg: limits,
            center_wcs: None,
                reversed: false,
                chuck: None,
        }
    }

    fn kin_a(limits: Option<(f64, f64)>, post: bool) -> MachineKinematics {
        MachineKinematics::three_plus_one(a_axis(limits), post).unwrap()
    }

    const ALL_KINDS: [OperationKind; 8] = [
        OperationKind::FaceMilling,
        OperationKind::PocketMilling,
        OperationKind::ContourMilling,
        OperationKind::SlotMilling,
        OperationKind::Drilling,
        OperationKind::StockClearing,
        OperationKind::AdaptiveClearing,
        OperationKind::ThreeDFinishing,
    ];

    // ---- Strategy axis declarations -------------------------------------------

    #[test]
    fn mk_all_existing_strategies_are_three_axis_and_pass() {
        for k in ALL_KINDS {
            let req = k.axis_requirement();
            assert_eq!(req, AxisRequirement::THREE_AXIS, "{k:?}");
            for kin in [
                MachineKinematics::default(),
                MachineKinematics::three_axis_only(),
                kin_a(Some((-120.0, 120.0)), false),
            ] {
                assert!(check_strategy_axes(req, &kin).is_ok(), "{k:?} on {kin:?}");
            }
        }
    }

    #[test]
    fn mk_simultaneous_rotary_and_two_rotaries_are_excluded() {
        let kin = kin_a(Some((-120.0, 120.0)), true);
        let simul = AxisRequirement {
            simultaneous_linear: 3,
            rotary_axes: 1,
            rotary_simultaneous: true,
        };
        let e = check_strategy_axes(simul, &kin).unwrap_err();
        assert!(e.contains("simultane Rotationsbewegung"), "{e}");
        let two = AxisRequirement {
            simultaneous_linear: 3,
            rotary_axes: 2,
            rotary_simultaneous: false,
        };
        let e = check_strategy_axes(two, &kin).unwrap_err();
        assert!(e.contains("2 Rotationsachsen"), "{e}");
        let five = AxisRequirement {
            simultaneous_linear: 3,
            rotary_axes: 2,
            rotary_simultaneous: true,
        };
        assert!(check_strategy_axes(five, &kin).is_err());
        let four_lin = AxisRequirement {
            simultaneous_linear: 4,
            rotary_axes: 0,
            rotary_simultaneous: false,
        };
        assert!(check_strategy_axes(four_lin, &kin).is_err());
        // A positioned rotary requirement needs a rotary axis to exist.
        let one = AxisRequirement {
            simultaneous_linear: 3,
            rotary_axes: 1,
            rotary_simultaneous: false,
        };
        assert!(check_strategy_axes(one, &kin).is_ok());
        assert!(check_strategy_axes(one, &MachineKinematics::three_axis_only()).is_err());
    }

    #[test]
    fn mk_invalid_rotary_data_is_rejected() {
        let mut ax = a_axis(Some((-90.0, 90.0)));
        ax.axis_machine = dvec3(1.0, 1.0, 0.0);
        assert!(MachineKinematics::three_plus_one(ax, false).is_err());
        let ax = a_axis(Some((90.0, -90.0)));
        assert!(MachineKinematics::three_plus_one(ax, false).is_err());
    }

    // ---- Orientation reach -----------------------------------------------------

    fn tilted_yz(deg: f64) -> DVec3 {
        // Rotation about X: normal tilted from +Z toward +Y.
        dvec3(0.0, deg.to_radians().sin(), deg.to_radians().cos())
    }

    #[test]
    fn mk_aligned_is_three_axis_everywhere() {
        for kin in [
            MachineKinematics::default(),
            MachineKinematics::three_axis_only(),
            kin_a(None, false),
        ] {
            let r = orientation_reach(tilted_yz(3.0), DVec3::Z, Some(DQuat::IDENTITY), &kin);
            assert!(
                matches!(r, Some(OrientationReach::ThreeAxis { .. })),
                "{r:?}"
            );
        }
    }

    #[test]
    fn mk_missing_kinematics_is_never_a_proof() {
        let a = tilted_yz(45.0);
        let r = orientation_reach(
            a,
            DVec3::Z,
            Some(DQuat::IDENTITY),
            &MachineKinematics::default(),
        )
        .unwrap();
        assert!(matches!(r, OrientationReach::KinematicsMissing { .. }));
        assert!(!r.is_executable());
        // No limits: endless axis, the position is reachable.
        let r = orientation_reach(a, DVec3::Z, Some(DQuat::IDENTITY), &kin_a(None, true)).unwrap();
        assert!(
            matches!(r, OrientationReach::Positioned { angle_deg, .. } if angle_deg.abs() <= 180.0),
            "{r:?}"
        );
        // Machine frame unknown → not provable.
        let r = orientation_reach(a, DVec3::Z, None, &kin_a(Some((-120.0, 120.0)), true)).unwrap();
        assert!(
            matches!(r, OrientationReach::KinematicsMissing { .. }),
            "{r:?}"
        );
        // Pure 3-axis machine.
        let r = orientation_reach(
            a,
            DVec3::Z,
            Some(DQuat::IDENTITY),
            &MachineKinematics::three_axis_only(),
        )
        .unwrap();
        assert!(matches!(r, OrientationReach::NoRotaryAxis { .. }));
    }

    #[test]
    fn mk_positioned_a_axis_reaches_rotation_about_x() {
        let kin = kin_a(Some((-120.0, 120.0)), false);
        for deg in [15.0, 30.0, 45.0, 62.0, 90.0] {
            let a = tilted_yz(deg);
            let r = orientation_reach(a, DVec3::Z, Some(DQuat::IDENTITY), &kin).unwrap();
            let OrientationReach::Positioned {
                axis, angle_deg, ..
            } = r
            else {
                panic!("{deg}°: {r:?}");
            };
            assert_eq!(axis, RotaryAxisName::A);
            // R(X, θ)·a must be the spindle.
            let rot = DQuat::from_axis_angle(DVec3::X, angle_deg.to_radians()) * a;
            assert!(
                (rot - DVec3::Z).length() < 1e-9,
                "{deg}°: θ={angle_deg} → {rot:?}"
            );
            assert!((angle_deg.abs() - deg).abs() < 1e-9);
        }
        // Opposite (underside) needs 180° — outside ±120°.
        let r = orientation_reach(-DVec3::Z, DVec3::Z, Some(DQuat::IDENTITY), &kin).unwrap();
        assert!(matches!(r, OrientationReach::OutOfLimits { .. }), "{r:?}");
        let wide = kin_a(Some((-180.0, 180.0)), false);
        let r = orientation_reach(-DVec3::Z, DVec3::Z, Some(DQuat::IDENTITY), &wide).unwrap();
        assert!(matches!(r, OrientationReach::Positioned { .. }), "{r:?}");
    }

    /// A control that counts the other way: the limits hold for its angle, so
    /// exactly the other side of the part is in reach; the message names the
    /// angle and the limits as the control counts them.
    #[test]
    fn mk_limits_hold_for_the_angle_of_a_reversed_control() {
        let limits = Some((0.0, 120.0));
        let kin = |reversed| MachineKinematics::three_plus_one(RotaryAxis { reversed, ..a_axis(limits) }, true).unwrap();
        for a in [tilted_yz(90.0), tilted_yz(-90.0)] {
            let reach = |reversed| orientation_reach(a, DVec3::Z, Some(DQuat::IDENTITY), &kin(reversed)).unwrap();
            let (plain, other) = (reach(false), reach(true));
            assert_ne!(plain.is_executable(), other.is_executable(), "{plain:?} {other:?}");
            for (r, reversed) in [(plain, false), (other, true)] {
                match r {
                    OrientationReach::Positioned { angle_deg, .. } => {
                        let axis = RotaryAxis { reversed, ..a_axis(limits) };
                        assert!((axis.program_angle(angle_deg) - 90.0).abs() < 1e-9, "{r:?}");
                        assert!((DQuat::from_axis_angle(DVec3::X, angle_deg.to_radians()) * a - DVec3::Z).length() < 1e-9);
                    }
                    OrientationReach::OutOfLimits { angle_deg, limits_deg, .. } => {
                        assert!((angle_deg + 90.0).abs() < 1e-9 && limits_deg == (0.0, 120.0), "{r:?}");
                    }
                    _ => panic!("{r:?}"),
                }
            }
        }
    }

    #[test]
    fn mk_unreachable_orientations_are_detected() {
        let kin = kin_a(Some((-120.0, 120.0)), false);
        // Tilt about Y needs a B axis: not reachable with A.
        let about_y = dvec3(45f64.to_radians().sin(), 0.0, 45f64.to_radians().cos());
        let r = orientation_reach(about_y, DVec3::Z, Some(DQuat::IDENTITY), &kin).unwrap();
        assert!(
            matches!(r, OrientationReach::NeedsSecondRotary { .. }),
            "{r:?}"
        );
        assert!(r.reason_de().contains("zweite Rotationsachse"));
        // Compound tilt (X and Y) also needs two rotaries.
        let compound = dvec3(0.4, 0.5, 0.768_115).normalize();
        let r = orientation_reach(compound, DVec3::Z, Some(DQuat::IDENTITY), &kin).unwrap();
        assert!(
            matches!(r, OrientationReach::NeedsSecondRotary { .. }),
            "{r:?}"
        );
        // Within the rotary plane but outside the limits.
        let narrow = kin_a(Some((-30.0, 30.0)), false);
        let r =
            orientation_reach(tilted_yz(45.0), DVec3::Z, Some(DQuat::IDENTITY), &narrow).unwrap();
        assert!(matches!(r, OrientationReach::OutOfLimits { .. }), "{r:?}");
        assert!(!r.is_executable());
    }

    #[test]
    fn mk_default_machine_check_verdicts_are_unchanged() {
        // Default kinematics (rotary not configured): same verdicts as before.
        let ok = evaluate_machine_capability(DVec3::Z, DVec3::Z);
        assert_eq!(ok.verdict, StrategyVerdict::Suitable);
        let tilted = evaluate_machine_capability(tilted_yz(30.0), DVec3::Z);
        assert_eq!(tilted.verdict, StrategyVerdict::Limited);
        assert!(
            tilted
                .messages
                .iter()
                .any(|m| m.contains("nicht konfiguriert"))
        );
        let opp = evaluate_machine_capability(-DVec3::Z, DVec3::Z);
        assert_eq!(opp.verdict, StrategyVerdict::Unsuitable);
    }

    // ---- Planner / export on fixtures -----------------------------------------

    fn plan(path: &Path, kin: MachineKinematics) -> (CamEngine, CamSession) {
        plan_with(path, kin, false)
    }

    /// `keep_tilted`: no steps instead of the operation along the normal.
    fn plan_with(path: &Path, kin: MachineKinematics, keep_tilted: bool) -> (CamEngine, CamSession) {
        let (mut doc, mut scene) = StepImporter::new(OcctKernel::new())
            .import(path, 0.2)
            .unwrap_or_else(|e| panic!("import {}: {e}", path.display()));
        let mut engine = CamEngine::new();
        engine.machine_kinematics = kin;
        engine.keep_tilted = keep_tilted;
        engine.run_recognition(&mut doc).expect("recognize");
        let mut cam = CamSession::new();
        cam.run_gui_plan_pipeline(&mut engine, &mut scene, doc.bounding_box, true)
            .expect("pipeline");
        (engine, cam)
    }

    fn tilt45() -> PathBuf {
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/phase8/tilt_45.step")
    }

    fn f10_face_op(engine: &CamEngine) -> crate::cam::operations::CamOperation {
        let f = engine
            .features
            .iter()
            .find(|f| f.kind == FeatureKind::PlanarFace && f.name.ends_with("F10"))
            .expect("F10");
        engine
            .operations
            .iter()
            .find(|o| o.feature_id == f.id && o.kind == OperationKind::FaceMilling)
            .expect("facing op")
            .clone()
    }

    #[test]
    fn mk_tilt45_without_kinematics_stays_limited_and_reports_reason() {
        let (engine, _cam) = plan_with(&tilt45(), MachineKinematics::default(), true);
        let op = f10_face_op(&engine);
        assert_eq!(op.feasibility, FeasibilityStatus::Limited);
        let setup = engine.setup(op.setup_id.unwrap()).unwrap();
        assert!(
            setup.rotary_position.is_none(),
            "no 3+1 setup without kinematics"
        );
        assert!(assert_machine_executable_for_export(op.approach, setup.tool_axis()).is_err());
        let f = engine
            .machine_findings
            .iter()
            .find(|m| {
                m.feature_id == op.feature_id && m.operation == Some(OperationKind::FaceMilling)
            })
            .expect("finding for F10");
        assert!(f.blocked);
        assert!(f.reason.contains("nicht konfiguriert"), "{}", f.reason);
        assert!(f.alternatives.iter().any(|a| a.contains("konfigurieren")));
        // Underside face (table side) is reported with its reason, not dropped silently.
        assert!(
            engine
                .machine_findings
                .iter()
                .any(|m| m.reason.starts_with("Unterseite")),
            "{:?}",
            engine.machine_findings
        );
    }

    #[test]
    fn mk_tilt45_with_a_axis_plans_positioned_setup_but_export_needs_post() {
        let (engine, cam) = plan(&tilt45(), kin_a(Some((-120.0, 120.0)), false));
        let op = f10_face_op(&engine);
        let setup = engine.setup(op.setup_id.unwrap()).unwrap().clone();
        let pos = setup.rotary_position.expect("positioned 3+1 setup");
        assert_eq!(pos.axis, RotaryAxisName::A);
        assert!((pos.angle_deg.abs() - 45.0).abs() < 0.5, "{pos:?}");
        assert!((setup.tool_axis() - op.approach.normalize()).length() < 1e-6);
        // In its own setup the cut is plain 3-axis (X/Y/Z only) …
        assert!(assert_machine_executable_for_export(op.approach, setup.tool_axis()).is_ok());
        assert!(
            !op.strategy_notes
                .iter()
                .any(|n| n.contains("Setup-Spindel weicht")),
            "{:?}",
            op.strategy_notes
        );
        assert!(
            op.toolpath_id.is_some(),
            "path generated in the positioned setup: {:?}",
            op.strategy_notes
        );
        // … but the postprocessor cannot output the rotary position → refused.
        let e =
            assert_setup_rotary_exportable(Some(&setup), &engine.machine_kinematics).unwrap_err();
        assert!(e.to_string().contains("Rotationsachse"), "{e}");
        let with_post = kin_a(Some((-120.0, 120.0)), true);
        assert!(assert_setup_rotary_exportable(Some(&setup), &with_post).is_ok());
        let _ = cam;
    }

    #[test]
    fn mk_tilt45_with_b_axis_detects_unreachable_orientation() {
        // F10 is tilted about X; a B axis (about Y) cannot reach it.
        let kin = MachineKinematics::three_plus_one(
            RotaryAxis {
                name: RotaryAxisName::B,
                axis_machine: DVec3::Y,
                limits_deg: Some((-120.0, 120.0)),
                center_wcs: None,
                reversed: false,
                chuck: None,
            },
            true,
        )
        .unwrap();
        let (engine, _cam) = plan_with(&tilt45(), kin, true);
        let op = f10_face_op(&engine);
        assert!(
            engine
                .setup(op.setup_id.unwrap())
                .unwrap()
                .rotary_position
                .is_none()
        );
        assert_eq!(op.feasibility, FeasibilityStatus::Limited);
        let f = engine
            .machine_findings
            .iter()
            .find(|m| m.feature_id == op.feature_id)
            .expect("finding");
        assert!(f.reason.contains("zweite Rotationsachse"), "{}", f.reason);
    }

    #[test]
    fn mk_gallery_default_plan_unchanged_and_inclined_faces_reported() {
        let (engine, cam) = plan(
            Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/testdata/feature_gallery.step")),
            MachineKinematics::default(),
        );
        // M33: counterbores split into bore + Senkstufe (was 28 / 19).
        // M38: duplicate "Innenkontur 26" removed (was 30).
        // Planfräsen roughs to size itself (no Stock-Räumen ahead of it) and
        // the gallery's corner is one inclined face F12 (no undercut): 24.
        // Taschenfräsen in one operation (no separate finishing): 17.
        // The Ø8 blind hole owns its floor (2026-12-05): no Planfräsen for it — 16.
        // Its flat floor is milled after the drilling (2026-12-08) — 17.
        // The stairs of the Stufenfräsen on F12 are finished (2026-12-23) — 18.
        // The corners of four pockets are reworked (2027-01-01) — 22.
        assert_eq!(engine.operations.len(), 22);
        // M36: Innenkontur 26 is rejected by the engagement guard (its outward
        // offset cut 8 mm into the F10 pocket wall, below the floor) — 22 → 21.
        // M57: no end-mill plunge for the Ø6 bore under the Ø14 step — 20.
        // M70: +1 — the Ø10×25 bore is helix bored with an end mill — 21.
        // Adaptive at its planned stepover (core entry from outside fixed):
        // Stock-Räumen F5 cleared the face completely and Planfräsen F5 had
        // nothing left — 20. With the finishing allowance (0.3 mm) the
        // clearing stops above F5 and Planfräsen F5 takes the rest — 21.
        // Without a holder a milling cutter has no length limit: the Ø6 bore
        // under the Ø14 step is helix bored (or drilled to size) — 22.
        // The Ø12×4 step (one occupancy column) is no "unsichere Geometrie"
        // any more: its rough + finish and the bore under it — 25.
        // No Stock-Räumen ahead of Planfräsen; the outer contour is cut to the
        // bottom (its path is no longer refused); Planfräsen F5, F12 — 23.
        // Taschenfräsen in one operation: 7 finishing paths fewer — 16.
        // Bohrungsgrund planen of the Ø8 blind hole (2026-12-08) — 17.
        // The slanted F12 is step milled (2026-12-18); that needs the B-Rep,
        // which this headless pipeline has not: no path for it — 16.
        // Ecken nacharbeiten of four pockets (2027-01-01) — 20.
        assert_eq!(cam.toolpaths.len(), 20);
        assert!(engine.setups.iter().all(|s| s.rotary_position.is_none()));
        // The inclined corner face (28°) is not tilted silently: without a
        // configured rotary axis it is step milled (2026-12-18), its finding
        // dropped.
        let inclined = engine
            .features
            .iter()
            .find(|f| f.name.ends_with("F12"))
            .unwrap();
        assert!(
            engine
                .operations
                .iter()
                .any(|o| o.feature_id == inclined.id && o.kind == crate::cam::OperationKind::StepMilling),
            "F12 step milled"
        );
        assert!(!engine.machine_findings.iter().any(|m| m.feature_id == inclined.id && m.blocked));
        assert!(matches!(
            engine.machine_kinematics.rotary,
            RotaryConfig::Unconfigured
        ));
    }
}


#[cfg(test)]
mod axis_turn_tests {
    use crate::cam::machine_kinematics::RotaryAxisName;
    use glam::DVec3;
    /// The chuck's mounting direction turns in 90° steps about Z: ±X is A,
    /// ±Y is B; the model is turned in the table plane (−X not tipped over).
    #[test]
    fn rotary_axis_turns_in_90_degree_steps_on_the_table() {
        use crate::cam::machine_kinematics::{axis_dir_label, axis_name_for, axis_turned_90, chuck_model_turn};
        let seq: Vec<DVec3> = (0..5).map(|k| axis_turned_90(DVec3::X, k)).collect();
        assert_eq!(seq, vec![DVec3::X, DVec3::Y, -DVec3::X, -DVec3::Y, DVec3::X]);
        assert_eq!(axis_turned_90(DVec3::X, -1), -DVec3::Y);
        let labels: Vec<String> = seq.iter().map(|u| axis_dir_label(*u)).collect();
        assert_eq!(labels, ["+X", "+Y", "−X", "−Y", "+X"]);
        assert_eq!(axis_name_for(DVec3::X), RotaryAxisName::A);
        assert_eq!(axis_name_for(-DVec3::Y), RotaryAxisName::B);
        assert_eq!(axis_name_for(DVec3::Z), RotaryAxisName::C);
        for u in &seq[..4] {
            let q = chuck_model_turn(*u);
            assert!((q * DVec3::X).abs_diff_eq(*u, 1e-12), "model axis onto {u}");
            assert!((q * DVec3::Z).abs_diff_eq(DVec3::Z, 1e-12), "upright, not tipped: {u}");
        }
    }
}

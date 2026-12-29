use crate::cam::feasibility::{FeasibilityReport, FeasibilityStatus};
use crate::cam::feature::{CamFeature, FeatureKind};
use crate::cam::operations::{CamOperation, OperationKind};
use crate::cam::tool::{CuttingToolSpec, ToolKind};

/// A pocket or slot cutter wider than this share of the width is marked
/// limited (it cuts with its whole circumference, the width is not true).
pub(crate) const NEARLY_WIDE_SHARE: f64 = 0.95;

pub fn check_tool(
    feature: &CamFeature,
    op: &CamOperation,
    tool: Option<&CuttingToolSpec>,
) -> FeasibilityReport {
    let Some(tool) = tool else {
        return FeasibilityReport::unknown(t!("validation.no_tool"));
    };

    let mut report = FeasibilityReport::ok();
    // Zentrieren reaches only its spot depth.
    let depth = if op.kind == OperationKind::CenterDrilling {
        crate::cam::center_drilling::depth_of(op, feature, tool)
    } else {
        op.depth.max(feature.dimensions.depth)
    };

    // Does not fit, wanted all the same (asked before the paths).
    let anyway = crate::cam::tool_anyway::accepted(op, feature, tool);
    match op.kind {
        _ if anyway.is_some() => {
            if let Some(cut) = &anyway {
                report.push(FeasibilityStatus::Limited, crate::cam::tool_anyway::note(tool, cut));
            }
        }
        OperationKind::ThreadMilling => {
            if tool.kind != crate::cam::tool::ToolKind::ThreadMill {
                report.push(FeasibilityStatus::Infeasible, t!("validation.not_thread_mill", name = tool.name));
            } else {
                let site = crate::cam::thread::site_of(feature.kind, feature.dimensions.primary, depth, feature.hole_kind);
                let t = op.thread.resolve(&site);
                if let Err(e) = t.and_then(|t| crate::cam::thread::ride(&t, &site, &crate::cam::thread::tool_of(tool), 5.0).map(|_| ())) {
                    report.push(FeasibilityStatus::Infeasible, e);
                }
            }
        }
        OperationKind::Reaming => {
            // A reamer makes only its own size; it is never a drill.
            let d = feature.dimensions.primary;
            if tool.kind != ToolKind::Reamer {
                report.push(FeasibilityStatus::Infeasible, t!("validation.not_reamer", name = tool.name));
            } else if feature.kind != FeatureKind::Hole {
                report.push(FeasibilityStatus::Infeasible, t!("validation.ream_not_hole"));
            } else if d <= 0.0 {
                report.push(FeasibilityStatus::Unknown, t!("validation.helix_hole_missing"));
            } else if !crate::cam::reaming::reamer_fits(tool, d) {
                report.push(
                    FeasibilityStatus::Infeasible,
                    t!("validation.reamer_size", d = format!("{:.3}", tool.diameter), hole = format!("{d:.3}")),
                );
            }
        }
        OperationKind::CenterDrilling => {
            if let Some(e) = crate::cam::center_drilling::tool_problem(feature, tool) {
                report.push(FeasibilityStatus::Infeasible, e);
            }
        }
        OperationKind::Tapping => {
            if let Some(e) = crate::cam::tapping::tool_problem(op, feature, tool) {
                report.push(FeasibilityStatus::Infeasible, e);
            }
        }
        OperationKind::Chamfering => {
            if let Err(e) = crate::cam::chamfer::chamfer_cut(tool, &op.chamfer, feature.chamfer.as_ref()) {
                report.push(FeasibilityStatus::Infeasible, e);
            }
        }
        OperationKind::VCarving | OperationKind::WrappedVCarving => {
            let want = if op.depth > 1e-6 && feature.dimensions.depth > 1e-6 {
                op.depth.min(feature.dimensions.depth)
            } else {
                op.depth.max(feature.dimensions.depth)
            };
            match crate::cam::engraving_tool::vcarve_depth(tool, want) {
                Err(e) => report.push(FeasibilityStatus::Infeasible, e),
                Ok(d) if d < want - 1e-6 => report.push(
                    FeasibilityStatus::Limited,
                    t!("vcarve.tool_limits", depth = format!("{d:.2}"), want = format!("{want:.2}")),
                ),
                Ok(_) => {}
            }
        }
        OperationKind::WrappedEngraving => match feature.wrap.as_ref() {
            None => report.push(FeasibilityStatus::Unknown, t!("strategy.wrap.no_outline")),
            Some(g) => {
                let want = crate::cam::tool_anyway::vcarve_wanted(op.depth, g.outer_radius - g.floor_radius);
                match crate::cam::engraving_tool::wrapped_plan(tool, g, want) {
                    Err(e) => report.push(FeasibilityStatus::Infeasible, e),
                    Ok(p) if p.depth() < want - 1e-6 => report.push(
                        FeasibilityStatus::Limited,
                        t!("wrap.engrave_limits", depth = format!("{:.2}", p.depth()), want = format!("{want:.2}")),
                    ),
                    Ok(_) => {}
                }
            }
        },
        OperationKind::Engraving => {
            // Gravieren (accepted 2026-12-06): end mill Ø ≤ stroke width,
            // taper mill fitting at depth, or engraving point (V groove).
            match crate::cam::engraving_tool::plan_for(tool, feature.follow_lines, feature.dimensions.secondary, feature.dimensions.depth) {
                Err(e) => report.push(FeasibilityStatus::Infeasible, e),
                Ok(p) => {
                    if let Some(n) = p.note {
                        report.push(FeasibilityStatus::Limited, n);
                    }
                }
            }
            if tool.kind.normalize(tool.corner_radius) == crate::cam::tool::ToolKind::EndMill && tool.diameter < 2.0 {
                report.push(
                    FeasibilityStatus::Limited,
                    t!("validation.micro_cutter").to_string(),
                );
            }
        }
        // Nut mit rundem Grund (accepted 2026-12-08): the ball forms it — a
        // ball of the groove's Ø is the right tool; a smaller one leaves the
        // walls, any other cutter cuts into them.
        OperationKind::SlotMilling if feature.round_bottom_radius.is_some() => {
            let w = 2.0 * feature.round_bottom_radius.unwrap_or(0.0);
            if tool.kind.normalize(tool.corner_radius) != crate::cam::tool::ToolKind::BallMill {
                report.push(FeasibilityStatus::Infeasible, t!("validation.round_slot_needs_ball", w = format!("{w:.2}")));
            } else if tool.diameter > w + 1e-6 {
                report.push(
                    FeasibilityStatus::Infeasible,
                    t!("validation.tool_wider", d = format!("{:.2}", tool.diameter), w = format!("{w:.2}")),
                );
            } else if tool.diameter < w - 0.05 {
                report.push(
                    FeasibilityStatus::Limited,
                    t!("validation.round_slot_small_ball", d = format!("{:.2}", tool.diameter), w = format!("{w:.2}")),
                );
            }
        }
        OperationKind::PocketMilling | OperationKind::SlotMilling => {
            let width = feature.dimensions.secondary.min(feature.dimensions.primary);
            if width > 0.0 {
                if tool.diameter > width + 1e-6 {
                    report.push(
                        FeasibilityStatus::Infeasible,
                        t!("validation.tool_wider", d = format!("{:.2}", tool.diameter), w = format!("{width:.2}")),
                    );
                } else if tool.diameter > width * NEARLY_WIDE_SHARE {
                    report.push(
                        FeasibilityStatus::Limited,
                        t!("validation.tool_nearly_wide", d = format!("{:.2}", tool.diameter), w = format!("{width:.2}")),
                    );
                }
            } else {
                report.push(FeasibilityStatus::Unknown, t!("validation.width_for_check_missing"));
            }
        }
        OperationKind::Drilling if op.helix_bore => {
            // M70: helix boring — a milling cutter smaller than the hole; the
            // helix ring (hole radius − R) must stay outside the dead centre
            // of a cutter that does not cut over centre.
            let d = feature.dimensions.primary;
            if !matches!(tool.kind, ToolKind::EndMill | ToolKind::BallMill | ToolKind::BullNose) {
                report.push(
                    FeasibilityStatus::Infeasible,
                    t!("validation.helix_needs_mill", kind = tool.kind.label()),
                );
            } else if d <= 0.0 {
                report.push(FeasibilityStatus::Unknown, t!("validation.helix_hole_missing"));
            } else {
                let ring = 0.5 * d - 0.5 * tool.diameter;
                let min_ring = if tool.may_enter_axially() {
                    0.05
                } else {
                    crate::cam::toolpath_gen::HELIX_BORE_MIN_RING_SHARE * 0.5 * tool.diameter
                };
                if ring < min_ring {
                    report.push(
                        FeasibilityStatus::Infeasible,
                        t!(
                            "validation.helix_tool_too_big",
                            d = format!("{:.2}", tool.diameter),
                            hole = format!("{d:.2}"),
                            ring = format!("{:.2}", ring.max(0.0)),
                            min = format!("{min_ring:.2}")
                        ),
                    );
                }
            }
        }
        OperationKind::Drilling => {
            if feature.kind == FeatureKind::Hole && feature.dimensions.primary > 0.0 {
                let d = feature.dimensions.primary;
                let diff = (tool.diameter - d).abs();
                // Strict: oversized drill cannot make a smaller hole.
                if tool.diameter > d + 1e-6 {
                    report.push(
                        FeasibilityStatus::Infeasible,
                        t!("validation.drill_too_big", d = format!("{:.2}", tool.diameter), hole = format!("{d:.2}")),
                    );
                } else if diff > d * 0.05 + 0.05 {
                    report.push(
                        FeasibilityStatus::Limited,
                        t!("validation.drill_differs", d = format!("{:.2}", tool.diameter), hole = format!("{d:.2}")),
                    );
                }
            }
            if !matches!(tool.kind, ToolKind::Drill | ToolKind::EndMill) {
                report.push(
                    FeasibilityStatus::Limited,
                    t!("validation.unusual_drill_tool", kind = tool.kind.label()),
                );
            } else if matches!(tool.kind, ToolKind::EndMill) {
                report.push(
                    FeasibilityStatus::Limited,
                    t!("validation.end_mill_for_hole"),
                );
            }
        }
        OperationKind::FaceMilling
        | OperationKind::StockClearing
        | OperationKind::AdaptiveClearing => {
            if tool.diameter < 1.0 {
                report.push(FeasibilityStatus::Limited, t!("validation.tiny_face_mill"));
            }
        }
        OperationKind::ContourMilling => {}
        // Seitenplanen cuts with the flank down the whole stock height: an
        // end mill (or bull nose) whose reach covers it.
        // Abwickeln: an end mill whose flutes reach the depth into the mantle
        // (the width is checked by the path: no chain → too wide).
        OperationKind::Wrapping | OperationKind::MantleClearing => match tool.kind.normalize(tool.corner_radius) {
            ToolKind::EndMill => {
                let depth = feature.dimensions.depth;
                if depth > 1e-6 && tool.reach_depth() + 1e-6 < depth {
                    report.push(
                        FeasibilityStatus::Infeasible,
                        t!(
                            "validation.wrap_reach",
                            reach = format!("{:.1}", tool.reach_depth()),
                            depth = format!("{depth:.1}")
                        ),
                    );
                }
                // A mantle open at an end may be shorter than the tool is wide.
                let open = feature.wrap.as_ref().and_then(|w| w.mantle).is_some_and(|m| m.0 || m.1);
                if !open && tool.diameter > feature.dimensions.secondary.min(feature.dimensions.primary) + 1e-6 {
                    report.push(
                        FeasibilityStatus::Infeasible,
                        t!("validation.wrap_width", d = format!("{:.1}", tool.diameter)),
                    );
                }
            }
            other => report.push(FeasibilityStatus::Infeasible, t!("validation.wrap_tool", kind = other.label())),
        },
        // Profil drehfräsen: a cutter of revolution with a flat, round or
        // corner-radius end (the reach is the planner's: it depends on the
        // profile beside the tool).
        OperationKind::PlasmaCutting => {
            if tool.kind != ToolKind::PlasmaTorch {
                report.push(FeasibilityStatus::Infeasible, t!("plasma.not_torch", name = tool.name));
            }
        }
        OperationKind::ProfileTurning | OperationKind::RotaryMesh => match tool.kind.normalize(tool.corner_radius) {
            ToolKind::EndMill | ToolKind::BullNose | ToolKind::BallMill => {}
            other => report.push(FeasibilityStatus::Infeasible, t!("turning.tool", kind = other.label())),
        },
        OperationKind::SideFacing => match tool.kind.normalize(tool.corner_radius) {
            ToolKind::EndMill | ToolKind::BullNose => {
                if op.depth > 1e-6 && tool.reach_depth() + 1e-6 < op.depth {
                    report.push(
                        FeasibilityStatus::Infeasible,
                        t!(
                            "validation.side_face_reach",
                            reach = format!("{:.1}", tool.reach_depth()),
                            depth = format!("{:.1}", op.depth)
                        ),
                    );
                }
            }
            other => report.push(
                FeasibilityStatus::Infeasible,
                t!("validation.side_face_tool", kind = other.label()),
            ),
        },
        // 3D-Schruppen: flat levels — end mill, face mill or bull nose; a
        // ball nose works but leaves the levels' scallops.
        OperationKind::ThreeDRoughing | OperationKind::StepMilling => match tool.kind.normalize(tool.corner_radius) {
            ToolKind::EndMill | ToolKind::FaceMill | ToolKind::BullNose => {}
            ToolKind::BallMill => {
                report.push(FeasibilityStatus::Limited, t!("validation.rough3d_ball"));
            }
            other => {
                report.push(
                    FeasibilityStatus::Infeasible,
                    t!("validation.unsupported_rough3d", kind = other.label()),
                );
            }
        },
        OperationKind::ThreeDFinishing => match tool.kind.normalize(tool.corner_radius) {
            ToolKind::BallMill => {
                let r = tool.diameter * 0.5;
                if tool.flute_length + 1e-9 < r {
                    report.push(
                        FeasibilityStatus::Infeasible,
                        format!(
                            "BallNose flute_length {:.3} < R {:.3}",
                            tool.flute_length, r
                        ),
                    );
                }
            }
            // Bull nose: its corner follows the surface (tips from the corner).
            ToolKind::BullNose => {}
            ToolKind::EndMill | ToolKind::FaceMill => {
                report.push(
                    FeasibilityStatus::Limited,
                    t!("validation.flat_end_3d"),
                );
            }
            // On a mesh (a relief's, a surface's of the part) a cone is
            // calculated as it is.
            ToolKind::ChamferMill | ToolKind::TaperMill if matches!(feature.kind, FeatureKind::Freeform | FeatureKind::PlanarFace) => {
                if let Err(e) = crate::cam::toolpath_gen::finishing_cutter(tool) {
                    report.push(FeasibilityStatus::Infeasible, e);
                }
            }
            other => {
                report.push(
                    FeasibilityStatus::Infeasible,
                    t!("validation.unsupported_3d", kind = other.label()),
                );
            }
        },
    }

    // Phase 10.3 — 3D cutting-body support (RestVolume3D / RemovalProfile).
    match tool.kind.normalize(tool.corner_radius) {
        // Torusfräser (accepted 2026-12-07): its corner is modelled in the
        // material removal; a corner wider than the tool radius is no tool.
        ToolKind::BullNose if tool.corner_radius > tool.diameter * 0.5 + 1e-9 => {
            report.push(
                FeasibilityStatus::Infeasible,
                t!(
                    "validation.bull_corner_too_big",
                    r = format!("{:.3}", tool.corner_radius),
                    big_r = format!("{:.3}", tool.diameter * 0.5)
                ),
            );
        }
        ToolKind::BallMill => {
            let r = tool.diameter * 0.5;
            if tool.flute_length + 1e-9 < r {
                report.push(
                    FeasibilityStatus::Infeasible,
                    t!("validation.ball_flute_short", flute = format!("{:.3}", tool.flute_length), r = format!("{r:.3}")),
                );
            }
        }
        _ => {}
    }

    // Gewindebohren: the tap reaches the thread and its lead, not the hole
    // depth (`tapping::tool_problem`).
    if op.kind == OperationKind::Tapping {
    } else if op.kind == OperationKind::Chamfering {
        // Fasen: the tool goes down by the chamfer at the edge, not by the
        // height of the contour below it (`chamfer::chamfer_cut` checks its
        // flute).
    } else if op.kind == OperationKind::PlasmaCutting {
        // Plasma: the arc goes through whatever is under the torch (a plate,
        // the wall of a tube); no reach to the feature's depth.
    } else if depth > 0.0 {
        // Reach: milling cutters up to the holder (stick-out; without a holder
        // no limit) — shank and holder are the collision check's call; drills:
        // the flute length (l3 for a relieved neck).
        let axial = tool.kind.is_axial() || (op.kind == OperationKind::Drilling && !op.helix_bore);
        let reach = if axial { tool.usable_depth() } else { tool.reach_depth() };
        let what = if axial {
            if reach > tool.flute_length + 1e-9 { t!("validation.usable_l3") } else { t!("validation.flute_length") }
        } else {
            t!("validation.stick_out")
        };
        if reach + 1e-6 < depth {
            report.push(
                FeasibilityStatus::Infeasible,
                t!("validation.reach_short", what = what, reach = format!("{reach:.2}"), depth = format!("{depth:.2}")),
            );
        }
    } else if matches!(
        op.kind,
        OperationKind::PocketMilling | OperationKind::SlotMilling | OperationKind::Drilling | OperationKind::Reaming
    ) {
        report.push(FeasibilityStatus::Unknown, t!("validation.depth_for_reach_missing"));
    }

    report
}

use crate::cam::feasibility::{FeasibilityReport, FeasibilityStatus};
use crate::cam::feature::{CamFeature, FeatureKind};
use crate::cam::operations::{CamOperation, OperationKind};
use crate::cam::tool::{CuttingToolSpec, ToolKind};

pub fn check_tool(
    feature: &CamFeature,
    op: &CamOperation,
    tool: Option<&CuttingToolSpec>,
) -> FeasibilityReport {
    let Some(tool) = tool else {
        return FeasibilityReport::unknown("Kein Werkzeug zugewiesen");
    };

    let mut report = FeasibilityReport::ok();
    let depth = op.depth.max(feature.dimensions.depth);

    match op.kind {
        OperationKind::ThreadMilling => {
            if tool.kind != crate::cam::tool::ToolKind::ThreadMill {
                report.push(FeasibilityStatus::Infeasible, format!("{} ist kein Gewindefräser", tool.name));
            } else {
                let site = crate::cam::thread::site_of(feature.kind, feature.dimensions.primary, depth, feature.hole_kind);
                let t = op.thread.resolve(&site);
                if let Err(e) = t.and_then(|t| crate::cam::thread::ride(&t, &site, &crate::cam::thread::tool_of(tool), 5.0).map(|_| ())) {
                    report.push(FeasibilityStatus::Infeasible, e);
                }
            }
        }
        OperationKind::Chamfering => {
            if let Err(e) = crate::cam::chamfer::chamfer_cut(tool, &op.chamfer, feature.chamfer.as_ref()) {
                report.push(FeasibilityStatus::Infeasible, e);
            }
        }
        OperationKind::Engraving => {
            // Gravieren (accepted 2026-12-06): end mill Ø ≤ stroke width,
            // taper mill fitting at depth, or engraving point (V groove).
            match crate::cam::engraving_tool::engrave_plan(tool, feature.dimensions.secondary, feature.dimensions.depth) {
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
                    "Schnittwerte für Kleinstfräser (Ø < 2) grob — prüfen".to_string(),
                );
            }
        }
        OperationKind::PocketMilling | OperationKind::SlotMilling => {
            let width = feature.dimensions.secondary.min(feature.dimensions.primary);
            if width > 0.0 {
                if tool.diameter > width + 1e-6 {
                    report.push(
                        FeasibilityStatus::Infeasible,
                        format!("Werkzeug-Ø {:.2} > Breite {:.2}", tool.diameter, width),
                    );
                } else if tool.diameter > width * 0.95 {
                    report.push(
                        FeasibilityStatus::Limited,
                        format!(
                            "Werkzeug-Ø {:.2} fast so breit wie {:.2}",
                            tool.diameter, width
                        ),
                    );
                }
            } else {
                report.push(FeasibilityStatus::Unknown, "Breite für Ø-Prüfung fehlt");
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
                    format!("Helixbohren braucht einen Fräser ({} ungeeignet)", tool.kind.label()),
                );
            } else if d <= 0.0 {
                report.push(FeasibilityStatus::Unknown, "Loch-Ø für Helixbohren fehlt");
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
                        format!(
                            "Fräser-Ø {:.2} zu groß für Helixbohren Ø{:.2} (Helixkreis {:.2} < {:.2} mm)",
                            tool.diameter, d, ring.max(0.0), min_ring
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
                        format!("Bohrer-Ø {:.2} > Loch-Ø {:.2}", tool.diameter, d),
                    );
                } else if diff > d * 0.05 + 0.05 {
                    report.push(
                        FeasibilityStatus::Limited,
                        format!(
                            "Bohrer-Ø {:.2} weicht von Loch-Ø {:.2} ab",
                            tool.diameter, d
                        ),
                    );
                }
            }
            if !matches!(tool.kind, ToolKind::Drill | ToolKind::EndMill) {
                report.push(
                    FeasibilityStatus::Limited,
                    format!("Werkzeugtyp {} für Bohren unüblich", tool.kind.label()),
                );
            } else if matches!(tool.kind, ToolKind::EndMill) {
                report.push(
                    FeasibilityStatus::Limited,
                    "Schaftfräser statt Bohrer für Bohrung",
                );
            }
        }
        OperationKind::FaceMilling
        | OperationKind::StockClearing
        | OperationKind::AdaptiveClearing => {
            if tool.diameter < 1.0 {
                report.push(FeasibilityStatus::Limited, "Sehr kleiner Planfräser");
            }
        }
        OperationKind::ContourMilling => {}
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
            ToolKind::EndMill | ToolKind::FaceMill => {
                report.push(
                    FeasibilityStatus::Limited,
                    "FlatEnd nur auf flachen Bereichen fachlich korrekt",
                );
            }
            other => {
                report.push(
                    FeasibilityStatus::Infeasible,
                    format!(
                        "{} für 3D-Schlichten Unsupported — kein stiller Fallback",
                        other.label()
                    ),
                );
            }
        },
    }

    // Phase 10.3 — 3D cutting-body support (RestVolume3D / RemovalProfile).
    match tool.kind.normalize(tool.corner_radius) {
        ToolKind::BullNose => {
            report.push(
                FeasibilityStatus::Limited,
                "BullMill: Corner-Radius-Schneidgeometrie nicht in RestVolume3D modelliert — kein FlatEnd/BallNose-Ersatz",
            );
        }
        ToolKind::BallMill => {
            let r = tool.diameter * 0.5;
            if tool.flute_length + 1e-9 < r {
                report.push(
                    FeasibilityStatus::Infeasible,
                    format!(
                        "BallNose: Schneidlänge {:.3} < Kugelradius {:.3} — Halbkugel+Flute nicht definiert",
                        tool.flute_length, r
                    ),
                );
            }
        }
        _ => {}
    }

    if depth > 0.0 {
        // Reach: milling cutters up to the holder (stick-out; without a holder
        // no limit) — shank and holder are the collision check's call; drills:
        // the flute length (l3 for a relieved neck).
        let axial = tool.kind.is_drill() || (op.kind == OperationKind::Drilling && !op.helix_bore);
        let reach = if axial { tool.usable_depth() } else { tool.reach_depth() };
        let what = if axial {
            if reach > tool.flute_length + 1e-9 { "Nutzlänge l3" } else { "Schneidlänge" }
        } else {
            "Auskraglänge"
        };
        if reach + 1e-6 < depth {
            report.push(
                FeasibilityStatus::Infeasible,
                format!("{what} {:.2} < Tiefe {:.2}", reach, depth),
            );
        }
    } else if matches!(
        op.kind,
        OperationKind::PocketMilling | OperationKind::SlotMilling | OperationKind::Drilling
    ) {
        report.push(FeasibilityStatus::Unknown, "Tiefe für Längenprüfung fehlt");
    }

    report
}

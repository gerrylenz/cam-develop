//! Phase 14.31–14.32.1 — regional pocket with geometric clearance + cost selection.

use std::time::Instant;

use crate::cam::collision::{CollisionVerdict, ToolpathCollisionOptions, check_toolpath_3d};
use crate::cam::toolpath::Toolpath;
use crate::cam::toolpath_gen::generate;
use crate::scene::object_id::ToolpathId;

use super::classifier::{RegionSituation, classify_subregions};
use super::clearance::AccessClass;
use super::cost::{
    CandidateKind, MAX_CANDIDATE_COLLISION_CHECKS, MAX_DUAL_REGIONS, PLAN_TIMEOUT_MS,
    StrategyCostWeights, evaluate_region_strategies,
};
use super::planner::{RegionPlanKind, merge_regional_paths, plan_region_from_access};
use super::region::PocketRegion;
use super::request::PocketStrategyRequest;
use super::residual::ResidualLedger;
use super::result::{PocketPassRecord, PocketStrategyResult, RegionDecisionRecord};
use super::types::PocketMachiningVerdict;

pub(super) fn collision_opts(req: &PocketStrategyRequest) -> ToolpathCollisionOptions {
    ToolpathCollisionOptions {
        tolerances: req.tolerances,
        default_axis: req.axis,
        allow_cutting_engagement: true,
    }
}

fn plan_path(job: &crate::cam::toolpath_job::ToolpathJobSpec, id: u64) -> Result<Toolpath, String> {
    generate(job, ToolpathId(id)).map_err(|e| format!("toolpath_gen: {e}"))
}

fn early(
    verdict: PocketMachiningVerdict,
    region: PocketRegion,
    req: PocketStrategyRequest,
    message: impl Into<String>,
) -> PocketStrategyResult {
    PocketStrategyResult {
        verdict,
        region,
        passes: Vec::new(),
        final_coverage: None,
        stock: req.stock,
        revalidation: None,
        message: message.into(),
        exportable: false,
        region_decisions: Vec::new(),
        strategy_protocols: Vec::new(),
    }
}

/// Max deviation of |axis·Z| from 1 that still counts as a world-Z pocket axis.
const WORLD_Z_AXIS_TOL: f64 = 1e-6;

/// Whether `axis` is (anti)parallel to world Z (zero axis counts as Z: default).
fn axis_is_world_z(axis: glam::DVec3) -> bool {
    let n = axis.normalize_or_zero();
    n.length_squared() < 1e-12 || 1.0 - n.z.abs() <= WORLD_Z_AXIS_TOL
}

/// Classify → geometric clearance → Zigzag/Spiral candidates (cost) → merge →
/// final 14.28 → stock carve (14.31).
pub fn run_pocket_strategy(mut req: PocketStrategyRequest) -> PocketStrategyResult {
    let t0 = Instant::now();
    let ms = || t0.elapsed().as_secs_f64() * 1000.0;
    let region = PocketRegion::from_job(&req.job, req.derivation_seq);

    if !req.seq_fresh() {
        return early(
            PocketMachiningVerdict::Uncertain,
            region,
            req,
            t!("pocket.engine.epoch_outdated"),
        );
    }
    if !req.stock_fresh() {
        return early(
            PocketMachiningVerdict::Uncertain,
            region,
            req,
            t!("pocket.engine.stock_outdated"),
        );
    }
    if req.assembly.family.is_none() || !req.assembly.cutting_geometry_supported() {
        return early(
            PocketMachiningVerdict::Unsupported,
            region,
            req,
            t!("pocket.engine.tool_geometry"),
        );
    }
    // Subregion classification, sub-jobs (world-XY rectangles at a world Z) and
    // the stock heightfield are world-Z based. An inclined pocket axis would get
    // a horizontal sub-job boundary and a wrong floor origin, so the candidates
    // cut through stock. Report Unsupported explicitly → controlled classic
    // fallback (same collision gates) instead of a misleading Uncertain.
    if !axis_is_world_z(req.axis) || !axis_is_world_z(region.approach) {
        return early(
            PocketMachiningVerdict::Unsupported,
            region,
            req,
            t!("pocket.engine.tilted_axis"),
        );
    }

    let tool_d = req.job.tool.diameter.max(0.1);
    let mut ledger = ResidualLedger::new();
    // (Ecken nacharbeiten is one path along the walls, no regions to clear.)
    let subs = if req.job.corners.is_some() {
        Vec::new()
    } else {
        classify_subregions(&region, &req.stock, tool_d, req.budget.coverage_tolerance)
    };

    let weights = StrategyCostWeights::default();
    let mut decisions = Vec::new();
    let mut protocols = Vec::new();
    let mut regional_paths = Vec::new();
    let mut any_uncertain = false;
    let mut collision_checks = 0usize;
    let stock_ver = req.stock.version;
    let mut dual_regions = 0usize;

    for (i, sub) in subs.iter().enumerate() {
        if ms() > PLAN_TIMEOUT_MS {
            return early(
                PocketMachiningVerdict::Uncertain,
                region,
                req,
                t!("pocket.engine.plan_timeout"),
            );
        }

        let access = sub.access;
        let coarse = plan_region_from_access(sub, access);
        let mut dec = RegionDecisionRecord::from_sub_and_plan(sub, &coarse);

        if ledger.should_skip(sub.id, stock_ver) {
            ledger.mark_skip(sub.id, stock_ver);
            dec.plan = RegionPlanKind::Skip;
            dec.reason = "Residual skip".into();
            decisions.push(dec);
            continue;
        }

        if matches!(coarse.kind, RegionPlanKind::Skip) {
            ledger.mark_skip(sub.id, stock_ver);
            decisions.push(dec);
            continue;
        }

        if matches!(access, AccessClass::Inaccessible | AccessClass::Uncertain)
            || matches!(coarse.kind, RegionPlanKind::Uncertain)
            || sub.situation == RegionSituation::NarrowChannel
                && matches!(access, AccessClass::Inaccessible | AccessClass::Uncertain)
        {
            any_uncertain = true;
            dec.plan = RegionPlanKind::Uncertain;
            decisions.push(dec);
            continue;
        }

        if dual_regions >= MAX_DUAL_REGIONS {
            any_uncertain = true;
            dec.plan = RegionPlanKind::Uncertain;
            dec.reason = t!("pocket.engine.budget_dual").into();
            decisions.push(dec);
            continue;
        }
        dual_regions += 1;

        let proto = evaluate_region_strategies(
            &req,
            &region,
            sub,
            access,
            143_210 + (i as u64) * 10,
            &mut collision_checks,
            &weights,
        );

        match proto.selected {
            Some(CandidateKind::Zigzag) => {
                dec.plan = RegionPlanKind::Zigzag;
                dec.reason = proto.selection_reason.clone();
                if let Some(c) = proto.candidates.iter().find(|c| c.selected) {
                    if let Some(p) = &c.path {
                        regional_paths.push(p.clone());
                    }
                }
            }
            Some(CandidateKind::Spiral) => {
                dec.plan = RegionPlanKind::Spiral;
                dec.reason = proto.selection_reason.clone();
                if let Some(c) = proto.candidates.iter().find(|c| c.selected) {
                    if let Some(p) = &c.path {
                        regional_paths.push(p.clone());
                    }
                }
            }
            None => {
                any_uncertain = true;
                dec.plan = RegionPlanKind::Uncertain;
                dec.reason = proto.selection_reason.clone();
            }
        }
        decisions.push(dec);
        protocols.push(proto);

        if collision_checks > MAX_CANDIDATE_COLLISION_CHECKS {
            return early(
                PocketMachiningVerdict::Uncertain,
                region,
                req,
                t!("pocket.engine.collision_budget"),
            );
        }
    }

    let path_primary = if let Some(mut merged) = merge_regional_paths(
        &regional_paths,
        ToolpathId(14321),
        "Pocket regional 14.32.1",
    ) {
        // Taschenfräsen: the wall finishing passes of the whole pocket after
        // the clusters' clearing (checked with it below).
        let walls = req.job.rough_finish == crate::cam::operations::RoughFinish::Single
            && req.job.finish.wall_passes > 0
            && req.job.finish.wall_step > 1e-6;
        if walls {
            let mut wj = req.job.clone();
            wj.rough_finish = crate::cam::operations::RoughFinish::Finish;
            let walls = crate::cam::toolpath_gen::generate_pocket_walls_after(&wj, ToolpathId(14322), &merged.points)
                .map_err(|e| format!("toolpath_gen: {e}"));
            match walls {
                Ok(w) => {
                    merged.points.extend(w.points);
                    merged.notes.extend(w.notes);
                }
                Err(e) => {
                    return early(
                        PocketMachiningVerdict::Uncertain,
                        region,
                        req,
                        t!("pocket.engine.wall_passes", e = e),
                    );
                }
            }
        }
        Ok(merged)
    } else if any_uncertain && regional_paths.is_empty() {
        // Say why: the distinct rejection reasons of the candidates.
        let mut why: Vec<&str> = Vec::new();
        for c in protocols.iter().flat_map(|p| p.candidates.iter()) {
            if let Some(r) = c.reject_reason.as_deref() {
                if !why.contains(&r) {
                    why.push(r);
                }
            }
        }
        let message = if why.is_empty() {
            t!("pocket.engine.no_regional_path").to_string()
        } else {
            t!("pocket.engine.no_regional_path_why", why = why.join("; "))
        };
        return PocketStrategyResult {
            verdict: PocketMachiningVerdict::Uncertain,
            region,
            passes: Vec::new(),
            final_coverage: None,
            stock: req.stock,
            revalidation: None,
            message,
            exportable: false,
            region_decisions: decisions,
            strategy_protocols: protocols,
        };
    } else {
        plan_path(&req.job, 1431)
    };

    let mut passes = Vec::new();

    let path1 = match path_primary {
        Ok(p) => p,
        Err(e) => {
            return PocketStrategyResult {
                verdict: PocketMachiningVerdict::Unmachined,
                region,
                passes,
                final_coverage: None,
                stock: req.stock,
                revalidation: None,
                message: format!("Unmachined: {e}"),
                exportable: false,
                region_decisions: decisions,
                strategy_protocols: protocols,
            };
        }
    };

    // Final full-path collision (14.28) before any stock commit.
    if !req.seq_fresh() || !req.stock_fresh() {
        return early(
            PocketMachiningVerdict::Uncertain,
            region,
            req,
            t!("pocket.engine.outdated_before_commit"),
        );
    }

    let col1 = check_toolpath_3d(
        &path1,
        &req.assembly,
        &req.collision_geometry,
        &collision_opts(&req),
    );
    let mut last_reval = Some(col1.clone());

    if matches!(
        col1.verdict,
        CollisionVerdict::Uncertain | CollisionVerdict::Unsupported
    ) {
        passes.push(PocketPassRecord {
            path: path1,
            collision: col1.verdict,
            stock_version_after: None,
        });
        return PocketStrategyResult {
            verdict: if col1.verdict == CollisionVerdict::Unsupported {
                PocketMachiningVerdict::Unsupported
            } else {
                PocketMachiningVerdict::Uncertain
            },
            region,
            passes,
            final_coverage: None,
            stock: req.stock,
            revalidation: last_reval,
            message: format!("Fail-closed: {}", col1.message),
            exportable: false,
            region_decisions: decisions,
            strategy_protocols: protocols,
        };
    }

    // Phase 14.36.1: final coverage is measured against the material volume
    // above the floor *before* the first pass (rough + finish together).
    // Reach of the smallest tool used (rough / optional finish).
    let reach_r = req
        .finish_job
        .as_ref()
        .map(|f| f.tool.diameter)
        .unwrap_or(f64::INFINITY)
        .min(req.job.tool.diameter)
        * 0.5;
    let vol_initial = req
        .stock
        .pocket_volume_above_floor_reach(&region, Some(reach_r));
    let mut coverage;
    if matches!(
        col1.verdict,
        CollisionVerdict::Clear | CollisionVerdict::AllowedCut
    ) {
        match req.stock.apply_validated_carve(
            &path1,
            &req.job.tool,
            req.axis,
            &region,
            &req.budget,
            req.derivation_seq,
        ) {
            Ok(cov) => {
                let ver = req.stock.version;
                coverage = Some(cov);
                for d in &decisions {
                    if matches!(d.plan, RegionPlanKind::Zigzag | RegionPlanKind::Spiral) {
                        ledger.record_cleared(d.region_id, ver, cov);
                    }
                }
                passes.push(PocketPassRecord {
                    path: path1,
                    collision: col1.verdict,
                    stock_version_after: Some(ver),
                });
            }
            Err(e) => {
                passes.push(PocketPassRecord {
                    path: path1,
                    collision: col1.verdict,
                    stock_version_after: None,
                });
                return PocketStrategyResult {
                    verdict: PocketMachiningVerdict::Uncertain,
                    region,
                    passes,
                    final_coverage: None,
                    stock: req.stock,
                    revalidation: last_reval,
                    message: t!("pocket.engine.carve_rejected", e = e),
                    exportable: false,
                    region_decisions: decisions,
                    strategy_protocols: protocols,
                };
            }
        }
    } else {
        passes.push(PocketPassRecord {
            path: path1,
            collision: col1.verdict,
            stock_version_after: None,
        });
        return PocketStrategyResult {
            verdict: PocketMachiningVerdict::Unmachined,
            region,
            passes,
            final_coverage: None,
            stock: req.stock,
            revalidation: last_reval,
            message: t!("pocket.engine.collision", message = col1.message),
            exportable: false,
            region_decisions: decisions,
            strategy_protocols: protocols,
        };
    }

    // Optional finish pass (14.31 MVP).
    if let (Some(fjob), Some(fassembly)) = (req.finish_job.clone(), req.finish_assembly.clone()) {
        if passes.len() < req.budget.max_passes {
            if let Ok(path2) = plan_path(&fjob, 1432) {
                let col2 = check_toolpath_3d(
                    &path2,
                    &fassembly,
                    &req.collision_geometry,
                    &collision_opts(&req),
                );
                last_reval = Some(col2.clone());
                if matches!(
                    col2.verdict,
                    CollisionVerdict::Clear | CollisionVerdict::AllowedCut
                ) {
                    if let Ok(cov) = req.stock.apply_validated_carve(
                        &path2,
                        &fjob.tool,
                        req.axis,
                        &region,
                        &req.budget,
                        req.derivation_seq,
                    ) {
                        let ver = req.stock.version;
                        coverage = Some(cov);
                        passes.push(PocketPassRecord {
                            path: path2,
                            collision: col2.verdict,
                            stock_version_after: Some(ver),
                        });
                    }
                } else {
                    passes.push(PocketPassRecord {
                        path: path2,
                        collision: col2.verdict,
                        stock_version_after: None,
                    });
                }
            }
        }
    }

    if let (Some(cov), Some(v0), Some(v1)) = (
        coverage,
        vol_initial,
        req.stock
            .pocket_volume_above_floor_reach(&region, Some(reach_r)),
    ) {
        if matches!(
            cov.basis,
            crate::cam::pocket_strategy::CoverageBasis::VolumeAboveFloor
        ) {
            coverage = Some(
                crate::cam::pocket_strategy::OccupancyCoverage::from_volumes(
                    &v0,
                    &v1,
                    req.budget.coverage_tolerance,
                ),
            );
        }
    }

    let zig = decisions
        .iter()
        .filter(|d| d.plan == RegionPlanKind::Zigzag)
        .count();
    let spi = decisions
        .iter()
        .filter(|d| d.plan == RegionPlanKind::Spiral)
        .count();

    let (verdict, exportable, message) = match coverage {
        Some(cov) if cov.meets_full_tolerance() && !any_uncertain => (
            PocketMachiningVerdict::FullyMachined,
            true,
            t!(
                "pocket.engine.fully_machined",
                coverage = format!("{:.3}", cov.coverage_ratio),
                cleared = if cov.already_cleared {
                    t!("pocket.engine.already_cleared")
                } else {
                    ""
                },
                rest = format!("{:.1}", cov.rest_unreachable_mm3),
                zig = zig,
                spi = spi,
                basis = format!("{:?}", cov.basis),
                passes = passes.len()
            ),
        ),
        Some(cov) if cov.meets_full_tolerance() && any_uncertain => (
            PocketMachiningVerdict::PartiallyMachined,
            false,
            t!("pocket.engine.partial_uncertain").into(),
        ),
        Some(cov) if cov.cells_removed > 0 || cov.removal_ratio > 0.0 => (
            PocketMachiningVerdict::PartiallyMachined,
            false,
            format!(
                "PartiallyMachined: coverage={:.3} < tol={:.3} · residual={} · zig={zig}/spi={spi}",
                cov.coverage_ratio, cov.tolerance, cov.cells_residual
            ),
        ),
        Some(_) => (
            PocketMachiningVerdict::Unmachined,
            false,
            t!("pocket.engine.no_cells_removed").into(),
        ),
        None => (
            PocketMachiningVerdict::Unmachined,
            false,
            t!("pocket.engine.no_coverage").into(),
        ),
    };

    PocketStrategyResult {
        verdict,
        region,
        passes,
        final_coverage: coverage,
        stock: req.stock,
        revalidation: last_reval,
        message,
        exportable,
        region_decisions: decisions,
        strategy_protocols: protocols,
    }
}

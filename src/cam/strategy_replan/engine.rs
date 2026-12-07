//! Phase 14.30 — strategy replan orchestration.

use std::time::Instant;

use crate::cam::collision::{CollisionVerdict, ToolpathCollisionOptions, check_toolpath_3d};
use crate::cam::path_repair::RepairStrategyKind;

use super::contour::generate_contour_candidates;
use super::pocket::generate_pocket_candidates;
use super::region::FeedCollisionRegion;
use super::request::StrategyReplanRequest;
use super::result::StrategyReplanResult;
use super::types::{CoverageReport, ReplanVerdict};
use crate::cam::path_repair::CollisionAnalysis;

fn collision_opts(req: &StrategyReplanRequest) -> ToolpathCollisionOptions {
    ToolpathCollisionOptions {
        tolerances: req.tolerances,
        default_axis: req.axis,
        allow_cutting_engagement: req.allow_cutting_engagement,
    }
}

/// Main entry: localize feed collision → candidates → 14.28 full revalidation → verdict.
pub fn replan_strategy(req: &StrategyReplanRequest) -> StrategyReplanResult {
    let t0 = Instant::now();
    let ms = || t0.elapsed().as_secs_f64() * 1000.0;

    if !req.epoch_fresh() {
        let col = check_toolpath_3d(
            &req.original,
            &req.assembly,
            &req.geometry,
            &collision_opts(req),
        );
        let analysis = CollisionAnalysis::from_collision_result(&col, &req.original);
        return StrategyReplanResult::rejecting(
            ReplanVerdict::Uncertain,
            col.verdict,
            FeedCollisionRegion::from_analysis(&analysis, &req.original),
            analysis.segments.iter().map(|s| s.reason.clone()).collect(),
            "Uncertain: GeometryEpoch veraltet — Neuplanung verworfen",
            0,
            vec!["epoch_mismatch".into()],
            ms(),
        );
    }

    // Stale occupancy: if caller claimed authoritative but flag false path already set.
    // Explicit reject when strategy needs occupancy but none authoritative.
    let _ = req.occupancy_authoritative;

    let col = check_toolpath_3d(
        &req.original,
        &req.assembly,
        &req.geometry,
        &collision_opts(req),
    );
    let analysis = CollisionAnalysis::from_collision_result(&col, &req.original);
    let reasons: Vec<_> = analysis.segments.iter().map(|s| s.reason.clone()).collect();

    match col.verdict {
        CollisionVerdict::Clear | CollisionVerdict::AllowedCut => {
            let feed = crate::cam::strategy_replan::region::path_feed_length_mm(&req.original);
            let cov = CoverageReport::from_lengths(feed, feed);
            let cand =
                super::candidate::StrategyReplanCandidate::identity(req.original.clone(), cov);
            return StrategyReplanResult::from_candidate(
                ReplanVerdict::Replanned,
                col.verdict,
                None,
                cand,
                col,
                Vec::new(),
                1,
                1,
                Vec::new(),
                ms(),
            );
        }
        CollisionVerdict::Unsupported => {
            return StrategyReplanResult::rejecting(
                ReplanVerdict::Unsupported,
                col.verdict,
                FeedCollisionRegion::from_analysis(&analysis, &req.original),
                reasons,
                "Unsupported: keine Feed-Neuplanung",
                0,
                Vec::new(),
                ms(),
            );
        }
        CollisionVerdict::Uncertain => {
            return StrategyReplanResult::rejecting(
                ReplanVerdict::Uncertain,
                col.verdict,
                FeedCollisionRegion::from_analysis(&analysis, &req.original),
                reasons,
                "Uncertain: Originalbahn unsicher — keine Neuplanung",
                0,
                Vec::new(),
                ms(),
            );
        }
        CollisionVerdict::Collision => {}
    }

    let Some(region) = FeedCollisionRegion::from_analysis(&analysis, &req.original) else {
        return StrategyReplanResult::rejecting(
            ReplanVerdict::Uncertain,
            col.verdict,
            None,
            reasons,
            "Uncertain: Kollisionsbereich nicht lokalisierbar",
            0,
            Vec::new(),
            ms(),
        );
    };

    if !region.is_feed_collision() {
        // Rapid-only → defer to 14.29 path_repair; not a strategy replan.
        return StrategyReplanResult::rejecting(
            ReplanVerdict::Unreplanned,
            col.verdict,
            Some(region),
            reasons,
            "Unreplanned: keine Feed-Kollision — Phase 14.29 Luftreparatur nutzen",
            0,
            Vec::new(),
            ms(),
        );
    }

    // MaterialSide Uncertain partners → fail-closed
    if matches!(
        region.partner,
        crate::cam::collision::CollisionPartnerKind::UncertainGeometry
    ) {
        return StrategyReplanResult::rejecting(
            ReplanVerdict::Uncertain,
            col.verdict,
            Some(region),
            reasons,
            "Uncertain: MaterialSide/Partner unsicher",
            0,
            Vec::new(),
            ms(),
        );
    }

    let mut candidates = Vec::new();
    match req.strategy {
        RepairStrategyKind::Contour
        | RepairStrategyKind::Unknown
        | RepairStrategyKind::FaceMilling => {
            candidates.extend(generate_contour_candidates(req, &region));
        }
        RepairStrategyKind::Pocket => {
            candidates.extend(generate_pocket_candidates(req, &region));
            // Contour-style detour may still help pocket feed
            candidates.extend(generate_contour_candidates(req, &region));
        }
    }
    candidates.truncate(req.budget.max_candidates);

    if candidates.is_empty() {
        return StrategyReplanResult::rejecting(
            ReplanVerdict::Unreplanned,
            col.verdict,
            Some(region),
            reasons,
            "Unreplanned: keine Neuplanungskandidaten",
            0,
            Vec::new(),
            ms(),
        );
    }

    let mut rejected = Vec::new();
    let mut validated = Vec::new();
    for c in candidates {
        let reval = check_toolpath_3d(&c.path, &req.assembly, &req.geometry, &collision_opts(req));
        if matches!(
            reval.verdict,
            CollisionVerdict::Clear | CollisionVerdict::AllowedCut
        ) {
            validated.push((c, reval));
        } else {
            rejected.push(format!(
                "{} · reval={} · {}",
                c.strategy.label_de(),
                reval.verdict.label_de(),
                reval.message
            ));
        }
    }

    let tried = validated.len() + rejected.len();
    if validated.is_empty() {
        return StrategyReplanResult::rejecting(
            ReplanVerdict::Unreplanned,
            col.verdict,
            Some(region),
            reasons,
            "Unreplanned: alle Kandidaten scheitern an check_toolpath_3d",
            tried,
            rejected,
            ms(),
        );
    }

    // Prefer complete coverage among validated; then soft rank.
    validated.sort_by(|a, b| {
        let ac = a.0.coverage.is_complete(req.budget.coverage_eps);
        let bc = b.0.coverage.is_complete(req.budget.coverage_eps);
        bc.cmp(&ac)
            .then_with(|| a.0.score.rank_key().cmp(&b.0.score.rank_key()))
    });
    let validated_n = validated.len();
    let (best, reval) = validated.into_iter().next().unwrap();

    let verdict = if best.coverage.is_complete(req.budget.coverage_eps) {
        ReplanVerdict::Replanned
    } else {
        ReplanVerdict::PartiallyReplanned
    };

    StrategyReplanResult::from_candidate(
        verdict,
        col.verdict,
        Some(region),
        best,
        reval,
        reasons,
        tried,
        validated_n,
        rejected,
        ms(),
    )
}

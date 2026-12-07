//! Phase 14.29 — path repair orchestration.

use std::time::Instant;

use crate::cam::collision::{CollisionVerdict, ToolpathCollisionOptions, check_toolpath_3d};

use super::analysis::CollisionAnalysis;
use super::request::PathRepairRequest;
use super::result::PathRepairResult;
use super::strategies::{
    generate_alternative_approach, generate_go_around_candidates, generate_split_candidates,
};
use super::types::RepairVerdict;
use super::validator::{revalidate_full_path, revalidation_accepts};

/// Run collision analysis + candidate generation + full revalidation.
pub fn repair_toolpath(req: &PathRepairRequest) -> PathRepairResult {
    let t0 = Instant::now();

    if !req.epoch_is_fresh() {
        let opts = ToolpathCollisionOptions {
            tolerances: req.tolerances,
            default_axis: req.axis,
            allow_cutting_engagement: req.allow_cutting_engagement,
        };
        let col = check_toolpath_3d(&req.original, &req.assembly, &req.geometry, &opts);
        let analysis = CollisionAnalysis::from_collision_result(&col, &req.original);
        return PathRepairResult::rejecting(
            RepairVerdict::Uncertain,
            analysis,
            "Uncertain: GeometryEpoch veraltet — Reparatur verworfen",
            0,
            vec!["epoch_mismatch".into()],
            t0.elapsed().as_secs_f64() * 1000.0,
        );
    }

    let opts = ToolpathCollisionOptions {
        tolerances: req.tolerances,
        default_axis: req.axis,
        allow_cutting_engagement: req.allow_cutting_engagement,
    };
    let original_col = check_toolpath_3d(&req.original, &req.assembly, &req.geometry, &opts);
    let analysis = CollisionAnalysis::from_collision_result(&original_col, &req.original);

    match original_col.verdict {
        CollisionVerdict::Clear | CollisionVerdict::AllowedCut => {
            return PathRepairResult::identity_clear(
                analysis,
                req.original.clone(),
                t0.elapsed().as_secs_f64() * 1000.0,
            );
        }
        CollisionVerdict::Unsupported => {
            return PathRepairResult::rejecting(
                RepairVerdict::Unsupported,
                analysis,
                "Unsupported: Werkzeug-/Szenengeometrie — keine Reparatur",
                0,
                Vec::new(),
                t0.elapsed().as_secs_f64() * 1000.0,
            );
        }
        CollisionVerdict::Uncertain => {
            return PathRepairResult::rejecting(
                RepairVerdict::Uncertain,
                analysis,
                "Uncertain: Originalbahn unsicher — keine automatische Freigabe/Reparatur",
                0,
                Vec::new(),
                t0.elapsed().as_secs_f64() * 1000.0,
            );
        }
        CollisionVerdict::Collision => {}
    }

    // Orientation change on colliding segment → Unsupported for MVP.
    if let Some(info) = analysis.first_collision_segment() {
        if info.segment_index + 1 < req.original.points.len() {
            // 5-axis: if we ever store per-point axes, refuse. Fixed-axis MVP only.
            let _ = info;
        }
    }

    let mut candidates = Vec::new();
    candidates.extend(generate_go_around_candidates(req, &analysis));
    candidates.extend(generate_alternative_approach(req, &analysis));
    candidates.extend(generate_split_candidates(req, &analysis));

    if candidates.len() > req.budget.max_candidates {
        candidates.truncate(req.budget.max_candidates);
    }

    if candidates.is_empty() {
        return PathRepairResult::rejecting(
            RepairVerdict::Unrepairable,
            analysis,
            "Unrepairable: keine sicheren MVP-Kandidaten (Feed-Neuplanung/5-Achsen nicht freigegeben)",
            0,
            Vec::new(),
            t0.elapsed().as_secs_f64() * 1000.0,
        );
    }

    let mut rejected = Vec::new();
    let mut validated = Vec::new();

    for c in candidates {
        let reval = revalidate_full_path(&c.path, req);
        if revalidation_accepts(&reval) {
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
        // Check if any candidate introduced a *new* transition collision — still Unrepairable.
        let msg = if rejected
            .iter()
            .any(|r| r.contains("Übergang") || r.contains("Kollision"))
        {
            "Unrepairable: alle Kandidaten scheitern an vollständiger Revalidierung"
        } else {
            "Unrepairable: alle Reparaturkandidaten kollidieren oder sind unsicher"
        };
        return PathRepairResult::rejecting(
            RepairVerdict::Unrepairable,
            analysis,
            msg,
            tried,
            rejected,
            t0.elapsed().as_secs_f64() * 1000.0,
        );
    }

    // Soft rank among validated only (safety already gated).
    validated.sort_by(|a, b| a.0.score.rank_key().cmp(&b.0.score.rank_key()));
    let clear_n = validated.len();
    let (best, reval) = validated.into_iter().next().unwrap();

    PathRepairResult::repaired(
        analysis,
        best,
        reval,
        tried,
        clear_n,
        rejected,
        t0.elapsed().as_secs_f64() * 1000.0,
    )
}

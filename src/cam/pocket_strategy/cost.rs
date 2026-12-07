//! Phase 14.32.1 — measurable Zigzag/Spiral candidate costs + selection.

use std::time::Instant;

use crate::cam::collision::{CollisionVerdict, ToolpathCollisionOptions, check_toolpath_3d};
use crate::cam::toolpath::{MotionType, Toolpath};
use crate::cam::toolpath_gen::{PocketPathMode, generate_with_pocket_mode};
use crate::scene::object_id::ToolpathId;
use glam::DVec3;

use super::classifier::MachiningSubRegion;
use super::clearance::AccessClass;
use super::planner::subjob_for_region;
use super::region::PocketRegion;
use super::request::PocketStrategyRequest;
use super::types::OccupancyCoverage;

/// Fail-closed planning budgets (Phase 14.32.1).
pub const MAX_DUAL_REGIONS: usize = 8;
pub const MAX_CANDIDATE_COLLISION_CHECKS: usize = 16;
pub const PLAN_TIMEOUT_MS: f64 = 30_000.0;

/// Central, documented cost weights (not tuned to always prefer one strategy).
#[derive(Debug, Clone, Copy)]
pub struct StrategyCostWeights {
    pub feed_per_mm: f64,
    pub rapid_per_mm: f64,
    pub retract_each: f64,
    pub direction_change_each: f64,
    pub entry_exit_each: f64,
}

impl Default for StrategyCostWeights {
    fn default() -> Self {
        Self {
            feed_per_mm: 1.0,
            rapid_per_mm: 0.15,
            retract_each: 8.0,
            direction_change_each: 2.0,
            entry_exit_each: 4.0,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CandidateKind {
    Zigzag,
    Spiral,
}

impl CandidateKind {
    pub fn label(self) -> &'static str {
        match self {
            Self::Zigzag => "Zigzag",
            Self::Spiral => "Spiral",
        }
    }

    pub fn to_pocket_mode(self) -> PocketPathMode {
        match self {
            Self::Zigzag => PocketPathMode::ZigzagOnly,
            Self::Spiral => PocketPathMode::SpiralOnly,
        }
    }
}

#[derive(Debug, Clone)]
pub struct PathMetrics {
    pub feed_length_mm: f64,
    pub rapid_length_mm: f64,
    pub direction_changes: usize,
    pub entry_exits: usize,
    pub retracts: usize,
    pub segments: usize,
    pub plan_ms: f64,
}

impl PathMetrics {
    pub fn from_toolpath(tp: &Toolpath, plan_ms: f64) -> Self {
        let feed = tp.length_of(MotionType::Feed);
        let rapid = tp.length_of(MotionType::Rapid);
        let segments = tp.segment_count();
        let mut direction_changes = 0usize;
        let mut retracts = 0usize;
        let mut entry_exits = 0usize;
        let mut prev_dir: Option<DVec3> = None;
        for i in 1..tp.points.len() {
            let a = tp.points[i - 1].position;
            let b = tp.points[i].position;
            let d = b - a;
            if d.length_squared() < 1e-12 {
                continue;
            }
            let dir = d.normalize();
            if let Some(pd) = prev_dir {
                if pd.dot(dir) < 0.707 {
                    // >~45° turn
                    direction_changes += 1;
                }
            }
            prev_dir = Some(dir);
            if tp.points[i].motion == MotionType::Rapid {
                // Rapid after feed ≈ retract / reposition
                if tp.points[i - 1].motion == MotionType::Feed {
                    retracts += 1;
                    entry_exits += 1;
                }
            }
            if tp.points[i].motion == MotionType::Feed
                && tp.points[i - 1].motion == MotionType::Rapid
            {
                entry_exits += 1;
            }
        }
        Self {
            feed_length_mm: feed,
            rapid_length_mm: rapid,
            direction_changes,
            entry_exits,
            retracts,
            segments,
            plan_ms,
        }
    }

    pub fn strategy_cost(&self, w: &StrategyCostWeights) -> f64 {
        w.feed_per_mm * self.feed_length_mm
            + w.rapid_per_mm * self.rapid_length_mm
            + w.retract_each * self.retracts as f64
            + w.direction_change_each * self.direction_changes as f64
            + w.entry_exit_each * self.entry_exits as f64
    }
}

#[derive(Debug, Clone)]
pub struct StrategyCandidate {
    pub kind: CandidateKind,
    pub path: Option<Toolpath>,
    pub collision: Option<CollisionVerdict>,
    pub coverage: Option<OccupancyCoverage>,
    pub metrics: Option<PathMetrics>,
    pub cost: Option<f64>,
    pub reject_reason: Option<String>,
    pub selected: bool,
}

impl StrategyCandidate {
    pub fn rejected(kind: CandidateKind, reason: impl Into<String>) -> Self {
        Self {
            kind,
            path: None,
            collision: None,
            coverage: None,
            metrics: None,
            cost: None,
            reject_reason: Some(reason.into()),
            selected: false,
        }
    }

    pub fn is_selectable(&self) -> bool {
        self.reject_reason.is_none()
            && self.path.is_some()
            && matches!(
                self.collision,
                Some(CollisionVerdict::Clear) | Some(CollisionVerdict::AllowedCut)
            )
            && self.coverage.is_some()
    }
}

#[derive(Debug, Clone)]
pub struct RegionStrategyProtocol {
    pub region_id: u64,
    pub access: AccessClass,
    pub aspect_ratio: f64,
    pub candidates: Vec<StrategyCandidate>,
    pub selected: Option<CandidateKind>,
    pub selection_reason: String,
}

fn collision_opts(req: &PocketStrategyRequest) -> ToolpathCollisionOptions {
    ToolpathCollisionOptions {
        tolerances: req.tolerances,
        default_axis: req.axis,
        allow_cutting_engagement: true,
    }
}

fn center_blocked(sub: &MachiningSubRegion, pocket: &PocketRegion) -> bool {
    let c = (sub.bounds.min + sub.bounds.max) * 0.5;
    for isl in &pocket.islands {
        let dx = c.x - isl.center.x;
        let dy = c.y - isl.center.y;
        if dx * dx + dy * dy <= (isl.radius + 1e-6) * (isl.radius + 1e-6) {
            return true;
        }
    }
    false
}

/// Evaluate Zigzag and (if suitable) Spiral for one region; pick by coverage then cost.
pub fn evaluate_region_strategies(
    req: &PocketStrategyRequest,
    pocket: &PocketRegion,
    sub: &MachiningSubRegion,
    access: AccessClass,
    path_id_base: u64,
    collision_checks_used: &mut usize,
    weights: &StrategyCostWeights,
) -> RegionStrategyProtocol {
    let mut candidates = Vec::new();
    let selection_reason;

    if matches!(access, AccessClass::Inaccessible | AccessClass::Uncertain) {
        return RegionStrategyProtocol {
            region_id: sub.id,
            access,
            aspect_ratio: sub.aspect_ratio,
            candidates: vec![
                StrategyCandidate::rejected(CandidateKind::Zigzag, access.label_de()),
                StrategyCandidate::rejected(CandidateKind::Spiral, access.label_de()),
            ],
            selected: None,
            selection_reason: t!(
                "pocket.cost.no_candidates",
                access = access.label_de(),
                free = format!("{:.2}", sub.min_clearance_mm),
                req = format!("{:.2}", required_hint(req.job.tool.diameter))
            ),
        };
    }

    // Zigzag always attempted when access allows.
    candidates.push(build_candidate(
        req,
        pocket,
        sub,
        CandidateKind::Zigzag,
        path_id_base,
        collision_checks_used,
        weights,
    ));

    // Spiral only if centre not island-blocked (no fake candidate).
    if center_blocked(sub, pocket) {
        candidates.push(StrategyCandidate::rejected(
            CandidateKind::Spiral,
            t!("pocket.cost.center_blocked"),
        ));
    } else {
        candidates.push(build_candidate(
            req,
            pocket,
            sub,
            CandidateKind::Spiral,
            path_id_base + 1,
            collision_checks_used,
            weights,
        ));
    }

    // Select: coverage primary (Occupancy), cost secondary. Never compensate coverage with length.
    let mut best_i: Option<usize> = None;
    for (i, c) in candidates.iter().enumerate() {
        if !c.is_selectable() {
            continue;
        }
        let cov = c.coverage.map(|x| x.coverage_ratio).unwrap_or(0.0);
        let cost = c.cost.unwrap_or(f64::INFINITY);
        match best_i {
            None => best_i = Some(i),
            Some(j) => {
                let bc = &candidates[j];
                let bcov = bc.coverage.map(|x| x.coverage_ratio).unwrap_or(0.0);
                let bcost = bc.cost.unwrap_or(f64::INFINITY);
                if cov > bcov + 1e-9 {
                    best_i = Some(i);
                } else if (cov - bcov).abs() <= 1e-9 && cost + 1e-9 < bcost {
                    best_i = Some(i);
                }
            }
        }
    }

    let selected = if let Some(i) = best_i {
        candidates[i].selected = true;
        let kind = candidates[i].kind;
        selection_reason = t!(
            "pocket.cost.selected",
            kind = kind.label(),
            coverage = format!(
                "{:.3}",
                candidates[i]
                    .coverage
                    .map(|c| c.coverage_ratio)
                    .unwrap_or(0.0)
            ),
            cost = format!("{:.1}", candidates[i].cost.unwrap_or(0.0))
        );
        Some(kind)
    } else {
        selection_reason = t!("pocket.cost.no_valid").into();
        None
    };

    // Fill reject reasons for non-selected selectables
    for c in &mut candidates {
        if c.selected {
            continue;
        }
        if c.reject_reason.is_none() && c.is_selectable() {
            c.reject_reason = Some(t!(
                "pocket.cost.not_selected",
                coverage = format!("{:.3}", c.coverage.map(|x| x.coverage_ratio).unwrap_or(0.0)),
                cost = format!("{:.1}", c.cost.unwrap_or(0.0))
            ));
        }
    }

    RegionStrategyProtocol {
        region_id: sub.id,
        access,
        aspect_ratio: sub.aspect_ratio,
        candidates,
        selected,
        selection_reason,
    }
}

fn required_hint(tool_d: f64) -> f64 {
    super::clearance::required_free_width_mm(tool_d)
}

fn build_candidate(
    req: &PocketStrategyRequest,
    pocket: &PocketRegion,
    sub: &MachiningSubRegion,
    kind: CandidateKind,
    path_id: u64,
    collision_checks_used: &mut usize,
    weights: &StrategyCostWeights,
) -> StrategyCandidate {
    if *collision_checks_used >= MAX_CANDIDATE_COLLISION_CHECKS {
        return StrategyCandidate::rejected(kind, t!("pocket.cost.budget_checks"));
    }

    let job = subjob_for_region(&req.job, pocket, sub);
    let mode = kind.to_pocket_mode();

    let t0 = Instant::now();
    let path = match generate_with_pocket_mode(&job, ToolpathId(path_id), mode) {
        Ok(p) => p,
        Err(e) => {
            return StrategyCandidate::rejected(kind, format!("Generator: {e}"));
        }
    };
    let plan_ms = t0.elapsed().as_secs_f64() * 1000.0;
    let metrics = PathMetrics::from_toolpath(&path, plan_ms);
    let cost = metrics.strategy_cost(weights);

    *collision_checks_used += 1;
    let col = check_toolpath_3d(
        &path,
        &req.assembly,
        &req.collision_geometry,
        &collision_opts(req),
    );
    if !matches!(
        col.verdict,
        CollisionVerdict::Clear | CollisionVerdict::AllowedCut
    ) {
        return StrategyCandidate {
            kind,
            path: Some(path),
            collision: Some(col.verdict),
            coverage: None,
            metrics: Some(metrics),
            cost: Some(cost),
            reject_reason: Some(t!(
                "pocket.cost.collision",
                verdict = format!("{:?}", col.verdict),
                message = col.message
            )),
            selected: false,
        };
    }

    // Shadow carve — never mutate request stock.
    let mut shadow = req.stock.clone();
    let coverage = match shadow.apply_validated_carve(
        &path,
        &req.job.tool,
        req.axis,
        pocket,
        &req.budget,
        req.geometry_epoch,
    ) {
        Ok(c) => c,
        Err(e) => {
            return StrategyCandidate {
                kind,
                path: Some(path),
                collision: Some(col.verdict),
                coverage: None,
                metrics: Some(metrics),
                cost: Some(cost),
                reject_reason: Some(format!("Shadow-Carve: {e}")),
                selected: false,
            };
        }
    };

    StrategyCandidate {
        kind,
        path: Some(path),
        collision: Some(col.verdict),
        coverage: Some(coverage),
        metrics: Some(metrics),
        cost: Some(cost),
        reject_reason: None,
        selected: false,
    }
}

#[cfg(test)]
/// Helper used by tests / diagnostics.
pub fn measure_path_metrics(tp: &Toolpath, plan_ms: f64) -> PathMetrics {
    PathMetrics::from_toolpath(tp, plan_ms)
}

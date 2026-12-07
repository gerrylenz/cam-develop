//! Phase 14.30 — StrategyReplanCandidate.

use crate::cam::toolpath::Toolpath;

use super::types::{CoverageReport, ReplanScore, ReplanStrategyKind};

#[derive(Debug, Clone)]
pub struct StrategyReplanCandidate {
    pub strategy: ReplanStrategyKind,
    pub path: Toolpath,
    pub coverage: CoverageReport,
    pub score: ReplanScore,
    pub notes: Vec<String>,
    /// Feed length [mm] that was intentionally left uncut (residual).
    pub residual_region_mm: f64,
}

impl StrategyReplanCandidate {
    pub fn identity(path: Toolpath, coverage: CoverageReport) -> Self {
        Self {
            strategy: ReplanStrategyKind::Identity,
            path,
            coverage,
            score: ReplanScore::default(),
            notes: vec!["Unverändert — kollisionsfrei".into()],
            residual_region_mm: 0.0,
        }
    }
}

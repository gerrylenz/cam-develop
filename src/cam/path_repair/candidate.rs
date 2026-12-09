//! Phase 14.29 — PathRepairCandidate.

use crate::cam::toolpath::Toolpath;

use super::types::{CandidateScore, RepairStrategy};

#[derive(Debug, Clone)]
pub struct PathRepairCandidate {
    pub strategy: RepairStrategy,
    pub path: Toolpath,
    pub score: CandidateScore,
    pub notes: Vec<String>,
}

impl PathRepairCandidate {}

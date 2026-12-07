//! Phase 14.29 — PathRepairCandidate.

use crate::cam::toolpath::Toolpath;

use super::types::{CandidateScore, RepairStrategy};

#[derive(Debug, Clone)]
pub struct PathRepairCandidate {
    pub strategy: RepairStrategy,
    pub path: Toolpath,
    pub score: CandidateScore,
    pub notes: Vec<String>,
    /// Segment indices in the *original* path that were replaced.
    pub replaced_original_segments: Vec<usize>,
}

impl PathRepairCandidate {}

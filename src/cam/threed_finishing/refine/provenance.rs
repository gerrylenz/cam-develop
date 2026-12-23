//! Refinement provenance bound to existing identity digests (Phase 14.3).

use crate::cam::identity_hash::{CanonicalHasher, IdentityDigest};
use crate::cam::threed_finishing::quality::{CONTINUOUS_QUALITY_VERSION, FinishingQualityReport};
use crate::cam::toolpath::{FinishStrategyOrigin, MotionType, Toolpath};
use serde::{Deserialize, Serialize};

pub const REFINE_ALGORITHM_VERSION: &str = "finishing.refine.v1";

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RefinementProvenance {
    pub algorithm_version: String,
    pub quality_version: String,
    pub toolpath_fingerprint: String,
    pub quality_fingerprint: String,
    pub iteration: u32,
    pub face_index: i32,
    pub source_track_a: Option<u64>,
    pub source_track_b: Option<u64>,
    pub reason: String,
    pub created_track_note: String,
    pub local_stepover_mm: f64,
    pub strategy: String,
    pub tool_radius_mm: f64,
    pub recheck_ok: bool,
}

fn f64_bits(h: &mut CanonicalHasher, v: f64) {
    let v = if v.is_finite() { v } else { 0.0 };
    let _ = h.f64(v);
}

pub fn toolpath_content_fingerprint(tp: &Toolpath) -> IdentityDigest {
    let mut h = CanonicalHasher::new("threed_finishing/toolpath");
    h.u64(tp.id.0 as u64);
    h.u64(tp.points.len() as u64);
    for p in &tp.points {
        f64_bits(&mut h, p.position.x);
        f64_bits(&mut h, p.position.y);
        f64_bits(&mut h, p.position.z);
        h.tag_u8(match p.motion {
            MotionType::Feed => 1,
            MotionType::Rapid => 2,
        });
    }
    for s in &tp.segment_origins {
        h.u64(s.start_index as u64);
        h.u64(s.end_index as u64);
        h.tag_u8(match s.origin {
            FinishStrategyOrigin::ZLevel => 1,
            FinishStrategyOrigin::Parallel => 2,
        });
    }
    h.finalize()
}

pub fn quality_report_fingerprint(q: &FinishingQualityReport) -> IdentityDigest {
    let mut h = CanonicalHasher::new("threed_finishing/quality");
    h.update(CONTINUOUS_QUALITY_VERSION.as_bytes());
    h.bool(q.ok);
    f64_bits(&mut h, q.scallop.max_measured_mm);
    h.u64(q.scallop.n_exceeded as u64);
    h.u64(q.scallop.n_within as u64);
    h.u64(q.scallop.n_uncertain as u64);
    f64_bits(&mut h, q.coverage.machinable_coverage_pct);
    f64_bits(&mut h, q.coverage.min_gap_width_mm);
    h.u64(q.transition.gap_suspect_pairs as u64);
    if let Some(c) = &q.continuous {
        h.u64(c.n_tracks as u64);
        h.u64(c.n_verified_pairs as u64);
        h.u64(c.n_ambiguous_adjacency as u64);
    }
    h.finalize()
}

pub fn diagnosis_stale(
    expected: &IdentityDigest,
    current_quality: &FinishingQualityReport,
) -> bool {
    quality_report_fingerprint(current_quality) != *expected
}

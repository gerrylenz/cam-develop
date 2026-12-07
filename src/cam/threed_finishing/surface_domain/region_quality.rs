//! Per-region quality rollup — does not alter machinable_coverage_pct definition.

use super::partition::MachiningRegion;
use super::reachability::ReachabilityStatus;
use crate::cam::threed_finishing::quality::{CoverageClass, FinishingQualityReport};
use glam::DVec3;
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RegionQualityRow {
    pub region_id: u64,
    pub face_index: i32,
    pub strategy: String,
    pub reachability: String,
    pub n_tracks_nearby: usize,
    pub local_density_proxy: f64,
    pub max_scallop_mm: f64,
    pub n_scallop_exceeded: usize,
    pub n_covered: usize,
    pub n_uncovered: usize,
    pub n_unreachable: usize,
    pub n_uncertain: usize,
    pub max_gap_proxy: f64,
    pub area_mm2: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RegionQualitySummary {
    pub rows: Vec<RegionQualityRow>,
    pub total_unreachable_regions: usize,
    pub total_uncertain_regions: usize,
    pub total_unmachined_reachable_regions: usize,
    /// Global machinable_coverage_pct unchanged from Phase 14.1 report.
    pub machinable_coverage_pct: f64,
}

fn near_region(p: DVec3, r: &MachiningRegion, tol: f64) -> bool {
    r.sample_points.iter().any(|q| (*q - p).length() <= tol)
}

pub fn summarize_region_quality(
    regions: &[MachiningRegion],
    q: &FinishingQualityReport,
    sample_tol: f64,
) -> RegionQualitySummary {
    let mut rows = Vec::new();
    let mut total_unreach = 0usize;
    let mut total_unc = 0usize;
    let mut total_unmach = 0usize;

    for r in regions {
        if !r.reach.status.is_machinable()
            && !matches!(r.reach.status, ReachabilityStatus::UncertainAccessibility)
        {
            total_unreach += 1;
        }
        if r.uncertain || matches!(r.reach.status, ReachabilityStatus::UncertainAccessibility) {
            total_unc += 1;
        }

        let mut n_cov = 0usize;
        let mut n_uncov = 0usize;
        let mut n_tool = 0usize;
        let mut n_u = 0usize;
        let mut max_gap = 0.0_f64;
        for s in &q.coverage.samples {
            if s.face_index != r.face_index && !near_region(s.point, r, sample_tol) {
                continue;
            }
            match s.class {
                CoverageClass::FullyCovered => n_cov += 1,
                CoverageClass::MachinableUncovered => {
                    n_uncov += 1;
                    if let Some(c) = s.clearance_mm {
                        max_gap = max_gap.max(c.max(0.0));
                    }
                }
                CoverageClass::UnreachableByTool | CoverageClass::UnreachableKeepout => n_tool += 1,
                CoverageClass::Uncertain => n_u += 1,
            }
        }

        let mut max_h = 0.0_f64;
        let mut n_ex = 0usize;
        for s in &q.scallop.samples {
            if !near_region(s.surface, r, sample_tol * 1.5) {
                continue;
            }
            if s.measured_mm.is_finite() {
                max_h = max_h.max(s.measured_mm);
            }
            if matches!(
                s.status,
                crate::cam::threed_finishing::quality::ScallopStatus::ScallopExceeded
            ) {
                n_ex += 1;
            }
        }

        let n_tracks = q
            .continuous
            .as_ref()
            .map(|c| {
                // Proxy: share of tracks roughly proportional to region samples.
                if c.n_tracks == 0 {
                    0
                } else {
                    ((r.sample_points.len().max(1) as f64 / 8.0).ceil() as usize).min(c.n_tracks)
                }
            })
            .unwrap_or(0);
        let density = if r.area_mm2 > 1e-6 {
            n_tracks as f64 / r.area_mm2.sqrt()
        } else {
            0.0
        };

        if r.reach.status.is_machinable() && n_cov == 0 && n_uncov > 0 {
            total_unmach += 1;
        }

        rows.push(RegionQualityRow {
            region_id: r.id.0,
            face_index: r.face_index,
            strategy: r.strategy.label().into(),
            reachability: r.reach.status.label().into(),
            n_tracks_nearby: n_tracks,
            local_density_proxy: density,
            max_scallop_mm: max_h,
            n_scallop_exceeded: n_ex,
            n_covered: n_cov,
            n_uncovered: n_uncov,
            n_unreachable: n_tool,
            n_uncertain: n_u,
            max_gap_proxy: max_gap,
            area_mm2: r.area_mm2,
        });
    }

    RegionQualitySummary {
        rows,
        total_unreachable_regions: total_unreach,
        total_uncertain_regions: total_unc,
        total_unmachined_reachable_regions: total_unmach,
        machinable_coverage_pct: q.coverage.machinable_coverage_pct,
    }
}

//! Phase 14.31 — pocket strategy verdicts and coverage tolerances.

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum PocketMachiningVerdict {
    /// Region covered within tolerance + collision Clear + stock updated.
    FullyMachined,
    /// Some material removed; residual remains — **not exportable as complete**.
    PartiallyMachined,
    Unmachined,
    Uncertain,
    Unsupported,
}

impl PocketMachiningVerdict {
    pub fn label_de(self) -> &'static str {
        match self {
            Self::FullyMachined => "vollständig bearbeitet (exportierbar)",
            Self::PartiallyMachined => "teilweise bearbeitet (nicht exportierbar)",
            Self::Unmachined => "nicht bearbeitet",
            Self::Uncertain => "unsicher (keine Freigabe)",
            Self::Unsupported => "nicht unterstützt (keine Freigabe)",
        }
    }

    pub fn is_exportable(self) -> bool {
        matches!(self, Self::FullyMachined)
    }
}

/// Occupancy-cell coverage inside the pocket region (authoritative for MVP).
#[derive(Debug, Clone, Copy)]
pub struct OccupancyCoverage {
    pub cells_before: usize,
    pub cells_after: usize,
    pub cells_removed: usize,
    pub cells_residual: usize,
    /// removed / before (0 if before==0).
    pub removal_ratio: f64,
    /// 1 - residual/before after machining intent.
    pub coverage_ratio: f64,
    pub tolerance: f64,
    /// How the coverage was measured.
    pub basis: CoverageBasis,
    /// Phase 14.36.1: no material above the floor inside the outline before
    /// this measurement (e.g. finish pass after roughing) — reported
    /// explicitly, never inferred from an empty count.
    pub already_cleared: bool,
    /// Volume the tool cannot reach after this measurement [mm³] (rest
    /// material, reported; never counted as machined).
    pub rest_unreachable_mm3: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CoverageBasis {
    /// Rebuilt OccupancyGrid from HeightField after validated carve.
    OccupancyFromHeightField,
    /// Phase 14.36.1: HeightField volume above the pocket floor, inside the
    /// outer wire and outside islands (world-Z pockets with an outer wire).
    VolumeAboveFloor,
    /// Volume measurement attempted but the HeightField has fewer than
    /// `PocketVolumeSample::MIN_SAMPLES` cells inside the outline: no claim.
    VolumeAboveFloorInsufficient,
}

impl OccupancyCoverage {
    pub fn from_counts(before: usize, after: usize, tolerance: f64) -> Self {
        let removed = before.saturating_sub(after);
        let residual = after;
        let removal_ratio = if before == 0 {
            1.0
        } else {
            removed as f64 / before as f64
        };
        let coverage_ratio = if before == 0 {
            1.0
        } else {
            1.0 - (residual as f64 / before as f64)
        };
        Self {
            cells_before: before,
            cells_after: after,
            cells_removed: removed,
            cells_residual: residual,
            removal_ratio,
            coverage_ratio,
            tolerance,
            basis: CoverageBasis::OccupancyFromHeightField,
            already_cleared: false,
            rest_unreachable_mm3: 0.0,
        }
    }

    /// Volume-based coverage (Phase 14.36.1): `1 − after/before` of the material
    /// volume above the pocket floor. `before` without material is reported as
    /// `already_cleared` (coverage 1.0 by definition: nothing left to remove).
    pub fn from_volumes(
        before: &PocketVolumeSample,
        after: &PocketVolumeSample,
        tolerance: f64,
    ) -> Self {
        let insufficient = !before.resolution_sufficient() || !after.resolution_sufficient();
        let already_cleared = !insufficient && before.occupied_samples == 0;
        let (removal_ratio, coverage_ratio) = if insufficient {
            // Not provable on this grid: no coverage claim (fail-closed).
            (0.0, 0.0)
        } else if already_cleared {
            (1.0, 1.0)
        } else {
            let r = (1.0 - after.volume_mm3 / before.volume_mm3).clamp(0.0, 1.0);
            (r, r)
        };
        Self {
            cells_before: before.occupied_samples,
            cells_after: after.occupied_samples,
            cells_removed: before
                .occupied_samples
                .saturating_sub(after.occupied_samples),
            cells_residual: after.occupied_samples,
            removal_ratio,
            coverage_ratio,
            tolerance,
            basis: if insufficient {
                CoverageBasis::VolumeAboveFloorInsufficient
            } else {
                CoverageBasis::VolumeAboveFloor
            },
            already_cleared,
            rest_unreachable_mm3: after.unreachable_mm3,
        }
    }

    pub fn meets_full_tolerance(self) -> bool {
        self.coverage_ratio + 1e-12 >= self.tolerance
    }
}

/// Material volume above the pocket floor inside the outline (Phase 14.36.1).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PocketVolumeSample {
    pub volume_mm3: f64,
    /// Sample points inside outline and outside islands.
    pub samples: usize,
    /// Samples with material above the floor (> `MATERIAL_EPS_MM`).
    pub occupied_samples: usize,
    pub step_mm: f64,
    /// Material the tool cannot reach (inner corners < r, island margin) —
    /// rest material, excluded from `volume_mm3` / `occupied_samples`.
    pub unreachable_mm3: f64,
    pub unreachable_samples: usize,
}

impl PocketVolumeSample {
    /// Material thickness that counts as "material present" [mm].
    pub const MATERIAL_EPS_MM: f64 = 0.05;
    /// Minimum HeightField cells inside the outline for a coverage proof.
    pub const MIN_SAMPLES: usize = 8;

    pub fn resolution_sufficient(&self) -> bool {
        self.samples >= Self::MIN_SAMPLES
    }
}

#[derive(Debug, Clone, Copy)]
pub struct PocketBudget {
    pub max_passes: usize,
    pub occupancy_resolution: usize,
    /// Fraction of region cells that must be cleared for FullyMachined (e.g. 0.85).
    pub coverage_tolerance: f64,
}

impl Default for PocketBudget {
    fn default() -> Self {
        Self {
            max_passes: 2,
            occupancy_resolution: 16,
            coverage_tolerance: 0.85,
        }
    }
}

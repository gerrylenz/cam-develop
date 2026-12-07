//! Phase 14.30 — strategy replan verdicts, localization, coverage.

use glam::DVec3;

/// Exportable only when [`ReplanVerdict::Replanned`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum ReplanVerdict {
    Replanned,
    PartiallyReplanned,
    Unreplanned,
    Uncertain,
    Unsupported,
}

impl ReplanVerdict {
    pub fn label_de(self) -> &'static str {
        match self {
            Self::Replanned => "neu geplant (vollständig, exportierbar)",
            Self::PartiallyReplanned => "teilweise neu geplant (nicht exportierbar)",
            Self::Unreplanned => "nicht neu geplant",
            Self::Uncertain => "unsicher (keine Freigabe)",
            Self::Unsupported => "nicht unterstützt (keine Freigabe)",
        }
    }

    pub fn is_exportable(self) -> bool {
        matches!(self, Self::Replanned)
    }
}

/// How precisely the feed collision region was localized.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum RegionPrecision {
    /// Hit + segment indices from 14.28 diagnostics.
    Exact,
    /// Expanded / inferred span — must not claim higher accuracy.
    Conservative,
}

impl RegionPrecision {}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum ReplanStrategyKind {
    Identity,
    ContourReverse,
    ContourSplitSkipFeed,
    ContourFeedDetour,
    PocketSplitPartial,
}

impl ReplanStrategyKind {
    pub fn label_de(self) -> &'static str {
        match self {
            Self::Identity => "Identität",
            Self::ContourReverse => "Contour Richtungsumkehr",
            Self::ContourSplitSkipFeed => "Contour Split (Lücke = Rest)",
            Self::ContourFeedDetour => "Contour Feed-Umfahrung (außerhalb Hindernis)",
            Self::PocketSplitPartial => "Pocket Split (Teilabdeckung)",
        }
    }
}

/// Authoritative coverage metric (Phase 14.30).
///
/// `ratio = feed_mm_after_validated / feed_mm_original_in_region`
/// Air that replaced former feed does **not** count toward coverage.
#[derive(Debug, Clone, Copy)]
pub struct CoverageReport {
    pub original_feed_mm: f64,
    pub covered_feed_mm: f64,
    pub residual_feed_mm: f64,
    pub ratio: f64,
}

impl CoverageReport {
    pub fn from_lengths(original_feed_mm: f64, covered_feed_mm: f64) -> Self {
        let original_feed_mm = original_feed_mm.max(0.0);
        let covered_feed_mm = covered_feed_mm.clamp(0.0, original_feed_mm + 1e-9);
        let residual = (original_feed_mm - covered_feed_mm).max(0.0);
        let ratio = if original_feed_mm < 1e-9 {
            1.0
        } else {
            covered_feed_mm / original_feed_mm
        };
        Self {
            original_feed_mm,
            covered_feed_mm,
            residual_feed_mm: residual,
            ratio,
        }
    }

    /// Full coverage for exportable Replanned.
    pub fn is_complete(self, eps: f64) -> bool {
        self.ratio + eps >= 1.0
    }
}

#[derive(Debug, Clone, Copy)]
pub struct ReplanBudget {
    pub max_candidates: usize,
    pub coverage_eps: f64,
}

impl Default for ReplanBudget {
    fn default() -> Self {
        Self {
            max_candidates: 6,
            coverage_eps: 1e-6,
        }
    }
}

#[derive(Debug, Clone, Copy, Default)]
pub struct ReplanScore {
    pub residual_feed_mm: f64,
    pub extra_length_mm: f64,
    pub extra_retracts: u32,
    pub changed_segments: u32,
}

impl ReplanScore {
    pub fn rank_key(self) -> (i64, u32, i64, u32) {
        (
            (self.residual_feed_mm * 1000.0).round() as i64,
            self.extra_retracts,
            (self.extra_length_mm * 1000.0).round() as i64,
            self.changed_segments,
        )
    }
}

/// Soft endpoint of a localized region in world mm.
#[derive(Debug, Clone, Copy)]
pub struct RegionEndpoints {
    pub entry_mm: DVec3,
    pub exit_mm: DVec3,
}

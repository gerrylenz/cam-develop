//! Phase 14.32 — residual / skip ledger keyed by region ID + stock version.

use std::collections::HashMap;

use super::stock::StockVersion;
use super::types::OccupancyCoverage;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct ResidualKey {
    pub region_id: u64,
    pub stock_version: StockVersion,
}

#[derive(Debug, Clone)]
pub struct ResidualEntry {
    pub coverage: OccupancyCoverage,
    pub skipped: bool,
    pub note: String,
}

#[derive(Debug, Clone, Default)]
pub struct ResidualLedger {
    pub entries: HashMap<ResidualKey, ResidualEntry>,
}

impl ResidualLedger {
    pub fn new() -> Self {
        Self::default()
    }

    /// Skip only when same region ID + stock version already met coverage tolerance.
    pub fn should_skip(&self, region_id: u64, stock_version: StockVersion) -> bool {
        let key = ResidualKey {
            region_id,
            stock_version,
        };
        self.entries
            .get(&key)
            .map(|e| e.skipped || e.coverage.meets_full_tolerance())
            .unwrap_or(false)
    }

    pub fn record_cleared(
        &mut self,
        region_id: u64,
        stock_version: StockVersion,
        coverage: OccupancyCoverage,
        note: impl Into<String>,
    ) {
        let key = ResidualKey {
            region_id,
            stock_version,
        };
        let skipped = coverage.meets_full_tolerance();
        self.entries.insert(
            key,
            ResidualEntry {
                coverage,
                skipped,
                note: note.into(),
            },
        );
    }

    pub fn mark_skip(
        &mut self,
        region_id: u64,
        stock_version: StockVersion,
        note: impl Into<String>,
    ) {
        let key = ResidualKey {
            region_id,
            stock_version,
        };
        self.entries.insert(
            key,
            ResidualEntry {
                coverage: OccupancyCoverage::from_counts(0, 0, 0.85),
                skipped: true,
                note: note.into(),
            },
        );
    }
}

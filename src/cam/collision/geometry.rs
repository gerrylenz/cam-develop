//! Phase 14.28 — CollisionGeometry: workpiece / fixtures / machine partners.
//!
//! Only validated, present geometry is used. Missing partners are recorded;
//! absence is never interpreted as collision-free.

use crate::cam::stock::StockBox;
use crate::geometry::bounding_box::Aabb;

use super::types::CollisionPartnerKind;

/// One solid partner for broad/narrow collision tests.
#[derive(Debug, Clone)]
pub struct CollisionSolid {
    pub kind: CollisionPartnerKind,
    pub name: String,
    pub aabb: Aabb,
    /// When false, any contact involving this solid → Uncertain (not Clear).
    pub geometry_valid: bool,
}

impl CollisionSolid {
    pub fn fixture(name: impl Into<String>, aabb: Aabb) -> Self {
        Self {
            kind: CollisionPartnerKind::Fixture,
            name: name.into(),
            aabb,
            geometry_valid: aabb_valid(&aabb),
        }
    }

    pub fn table(name: impl Into<String>, aabb: Aabb) -> Self {
        Self {
            kind: CollisionPartnerKind::MachineTable,
            name: name.into(),
            aabb,
            geometry_valid: aabb_valid(&aabb),
        }
    }

    pub fn boss(name: impl Into<String>, aabb: Aabb) -> Self {
        Self {
            kind: CollisionPartnerKind::Boss,
            name: name.into(),
            aabb,
            geometry_valid: aabb_valid(&aabb),
        }
    }

    pub fn island(name: impl Into<String>, aabb: Aabb) -> Self {
        Self {
            kind: CollisionPartnerKind::MaterialIsland,
            name: name.into(),
            aabb,
            geometry_valid: aabb_valid(&aabb),
        }
    }

    pub fn workpiece(name: impl Into<String>, aabb: Aabb) -> Self {
        Self {
            kind: CollisionPartnerKind::Workpiece,
            name: name.into(),
            aabb,
            geometry_valid: aabb_valid(&aabb),
        }
    }

    pub fn stock_box(name: impl Into<String>, stock: &StockBox) -> Self {
        Self {
            kind: CollisionPartnerKind::Stock,
            name: name.into(),
            aabb: stock.aabb,
            geometry_valid: aabb_valid(&stock.aabb),
        }
    }

    pub fn uncertain(name: impl Into<String>, aabb: Aabb) -> Self {
        Self {
            kind: CollisionPartnerKind::UncertainGeometry,
            name: name.into(),
            aabb,
            geometry_valid: false,
        }
    }
}

fn aabb_valid(bb: &Aabb) -> bool {
    bb.max.x > bb.min.x
        && bb.max.y > bb.min.y
        && bb.max.z > bb.min.z
        && bb.min.x.is_finite()
        && bb.max.x.is_finite()
}

/// Bundle of partners available for a query.
#[derive(Debug, Clone, Default)]
pub struct CollisionGeometry {
    pub solids: Vec<CollisionSolid>,
    /// Stock required for Clear claims on workpiece engagement.
    pub stock_required: bool,
    pub stock_present: bool,
    /// Machine table required (e.g. fixture setup on table).
    pub table_required: bool,
    pub table_present: bool,
    /// Notes about missing / skipped partners (diagnostics).
    pub missing_notes: Vec<String>,
}

impl CollisionGeometry {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn push(&mut self, solid: CollisionSolid) {
        match solid.kind {
            CollisionPartnerKind::Stock => self.stock_present = true,
            CollisionPartnerKind::MachineTable => self.table_present = true,
            _ => {}
        }
        self.solids.push(solid);
    }

    pub fn with_fixture(mut self, name: impl Into<String>, aabb: Aabb) -> Self {
        self.push(CollisionSolid::fixture(name, aabb));
        self
    }

    pub fn with_table(mut self, name: impl Into<String>, aabb: Aabb) -> Self {
        self.push(CollisionSolid::table(name, aabb));
        self
    }

    pub fn with_boss(mut self, name: impl Into<String>, aabb: Aabb) -> Self {
        self.push(CollisionSolid::boss(name, aabb));
        self
    }

    pub fn with_island(mut self, name: impl Into<String>, aabb: Aabb) -> Self {
        self.push(CollisionSolid::island(name, aabb));
        self
    }

    pub fn with_workpiece(mut self, name: impl Into<String>, aabb: Aabb) -> Self {
        self.push(CollisionSolid::workpiece(name, aabb));
        self
    }

    pub fn with_stock(mut self, stock: &StockBox) -> Self {
        self.push(CollisionSolid::stock_box("Rohteil", stock));
        self
    }

    /// Fail-closed gate before claiming Clear for the full scene.
    pub fn clear_claim_blocked(&self) -> Option<&'static str> {
        if self.stock_required && !self.stock_present {
            return Some("Stock erforderlich, aber nicht vorhanden");
        }
        if self.table_required && !self.table_present {
            return Some("Maschinentisch erforderlich, aber nicht definiert");
        }
        if self
            .solids
            .iter()
            .any(|s| matches!(s.kind, CollisionPartnerKind::UncertainGeometry) || !s.geometry_valid)
        {
            return Some("Unsichere oder ungültige Kollisionsgeometrie vorhanden");
        }
        None
    }
}

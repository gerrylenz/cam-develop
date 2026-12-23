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
    /// The body as displayed (a fixture's mesh) or the stock in its real
    /// shape (columns, voxels): tested instead of `aabb`, which is then only
    /// its bounds.
    pub body: Option<std::sync::Arc<dyn super::fixture_body::Obstacle + Send + Sync>>,
}

impl CollisionSolid {
    pub fn fixture(name: impl Into<String>, aabb: Aabb) -> Self {
        Self {
            kind: CollisionPartnerKind::Fixture,
            name: name.into(),
            aabb,
            geometry_valid: aabb_valid(&aabb),
            body: None,
        }
    }

    pub fn table(name: impl Into<String>, aabb: Aabb) -> Self {
        Self {
            kind: CollisionPartnerKind::MachineTable,
            name: name.into(),
            aabb,
            geometry_valid: aabb_valid(&aabb),
            body: None,
        }
    }

    #[cfg(test)]
    pub fn boss(name: impl Into<String>, aabb: Aabb) -> Self {
        Self {
            kind: CollisionPartnerKind::Boss,
            name: name.into(),
            aabb,
            geometry_valid: aabb_valid(&aabb),
            body: None,
        }
    }

    #[cfg(test)]
    pub fn island(name: impl Into<String>, aabb: Aabb) -> Self {
        Self {
            kind: CollisionPartnerKind::MaterialIsland,
            name: name.into(),
            aabb,
            geometry_valid: aabb_valid(&aabb),
            body: None,
        }
    }

    #[cfg(test)]
    pub fn workpiece(name: impl Into<String>, aabb: Aabb) -> Self {
        Self {
            kind: CollisionPartnerKind::Workpiece,
            name: name.into(),
            aabb,
            geometry_valid: aabb_valid(&aabb),
            body: None,
        }
    }

    pub fn stock_box(name: impl Into<String>, stock: &StockBox) -> Self {
        Self {
            kind: CollisionPartnerKind::Stock,
            name: name.into(),
            aabb: stock.aabb,
            geometry_valid: aabb_valid(&stock.aabb),
            // The material as the setups before left it, not its box
            // (2026-12-23).
            body: super::stock_body::StockBody::of(stock).map(|b| std::sync::Arc::new(b) as _),
        }
    }

    #[cfg(test)]
    pub fn uncertain(name: impl Into<String>, aabb: Aabb) -> Self {
        Self {
            kind: CollisionPartnerKind::UncertainGeometry,
            name: name.into(),
            aabb,
            geometry_valid: false,
            body: None,
        }
    }
}

impl CollisionSolid {
    /// A fixture as it is displayed.
    pub fn fixture_body(name: impl Into<String>, body: std::sync::Arc<super::fixture_body::FixtureBody>) -> Self {
        let aabb = body.bounds();
        Self {
            kind: CollisionPartnerKind::Fixture,
            name: name.into(),
            aabb,
            geometry_valid: aabb_valid(&aabb),
            body: Some(body),
        }
    }

    /// A finite cylinder (flat caps) touches the solid: its body, else its box.
    pub fn cylinder_hits(&self, origin: glam::DVec3, axis: glam::DVec3, length: f64, radius: f64) -> bool {
        match &self.body {
            Some(b) => b.cylinder_contact(origin, axis, length, radius).is_some(),
            None => super::heuristics::cylinder_hits_aabb(origin, axis, length, radius, &self.aabb),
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

    /// A fixture as an obstacle of the checks (box or displayed body).
    pub fn with_fixture_shape(mut self, name: impl Into<String>, shape: &super::fixture_body::FixtureShape) -> Self {
        use super::fixture_body::FixtureShape;
        self.push(match shape {
            FixtureShape::Box(b) => CollisionSolid::fixture(name, *b),
            FixtureShape::Body(b) => CollisionSolid::fixture_body(name, b.clone()),
        });
        self
    }

    pub fn with_table(mut self, name: impl Into<String>, aabb: Aabb) -> Self {
        self.push(CollisionSolid::table(name, aabb));
        self
    }

    #[cfg(test)]
    pub fn with_boss(mut self, name: impl Into<String>, aabb: Aabb) -> Self {
        self.push(CollisionSolid::boss(name, aabb));
        self
    }

    #[cfg(test)]
    pub fn with_island(mut self, name: impl Into<String>, aabb: Aabb) -> Self {
        self.push(CollisionSolid::island(name, aabb));
        self
    }

    #[cfg(test)]
    pub fn with_workpiece(mut self, name: impl Into<String>, aabb: Aabb) -> Self {
        self.push(CollisionSolid::workpiece(name, aabb));
        self
    }

    pub fn with_stock(mut self, stock: &StockBox) -> Self {
        self.push(CollisionSolid::stock_box(t!("collision.stock"), stock));
        self
    }

    /// Fail-closed gate before claiming Clear for the full scene.
    pub fn clear_claim_blocked(&self) -> Option<&'static str> {
        if self.stock_required && !self.stock_present {
            return Some(t!("collision.stock_required"));
        }
        if self.table_required && !self.table_present {
            return Some(t!("collision.table_required"));
        }
        if self
            .solids
            .iter()
            .any(|s| matches!(s.kind, CollisionPartnerKind::UncertainGeometry) || !s.geometry_valid)
        {
            return Some(t!("collision.geometry_uncertain"));
        }
        None
    }
}

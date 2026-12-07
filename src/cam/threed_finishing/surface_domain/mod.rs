//! Phase 14.4 — B-Rep surface domain partitioning and region-driven planning.

mod analyze;
mod partition;
mod plan;
mod reachability;
mod region_quality;
mod strategy;

pub use analyze::analyze_brep_surfaces;
#[cfg(test)]
pub use analyze::SURFACE_DOMAIN_VERSION;
pub use partition::partition_regions;
pub use plan::{DomainPlanInput, SurfaceDomainPlan, plan_surface_domain};
#[cfg(test)]
pub use reachability::ReachabilityStatus;
#[cfg(test)]
pub use strategy::RegionStrategy;

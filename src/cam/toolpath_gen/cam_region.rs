//! One model for the region an operation clears: outer rings with their holes,
//! any number of parts, and where the region comes from. A region that cannot
//! be determined is no region (`Err`), it is never replaced by a guess.
//!
//! The heights an obstacle holds at stay with the obstacle (`KeepBand`): the
//! region is the same on every level, the obstacles are taken off it per band.

use super::adaptive as ad;
use crate::geometry::polygon::signed_area;

pub(crate) type Ring = Vec<(f64, f64)>;

/// Smaller pieces and holes are noise of the polygon operations (mm²).
const NOISE_AREA_MM2: f64 = 1.0;

/// What a region was made from.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum RegionOrigin {
    /// The face with its lead.
    Face,
    /// The whole stock as seen along the tool axis.
    Stock,
    /// The outline of a pocket less the tool radius and the wall allowance.
    Pocket,
}

/// Why there is no region.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum RegionUnknown {
    /// The feature has no closed outline.
    NoOutline,
    /// The stock is not known.
    NoStock,
}

#[derive(Debug, Clone, PartialEq)]
pub(crate) struct RegionPart {
    /// Counter-clockwise, not closed.
    pub outer: Ring,
    /// Clockwise, not closed.
    pub holes: Vec<Ring>,
}

impl RegionPart {
    pub fn rings(&self) -> Vec<Ring> {
        std::iter::once(self.outer.clone()).chain(self.holes.iter().cloned()).collect()
    }
}

/// A region (tool centres, cut XY).
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct CamRegion {
    pub parts: Vec<RegionPart>,
    pub origin: RegionOrigin,
}

/// `ring` without its closing point, counter-clockwise (`ccw`) or clockwise.
pub(crate) fn oriented(mut ring: Ring, ccw: bool) -> Ring {
    if ring.len() > 1 && ring.first() == ring.last() {
        ring.pop();
    }
    if (signed_area(&ring) > 0.0) != ccw {
        ring.reverse();
    }
    ring
}

/// Area of a ring set as the polygon operations return it (holes negative).
pub(crate) fn area(rings: &[Ring]) -> f64 {
    rings.iter().map(|r| signed_area(r)).sum()
}

impl CamRegion {
    /// One outline without holes.
    pub fn from_outline(outline: Ring, origin: RegionOrigin) -> Result<Self, RegionUnknown> {
        let outer = oriented(outline, true);
        if outer.len() < 3 {
            return Err(match origin {
                RegionOrigin::Face | RegionOrigin::Pocket => RegionUnknown::NoOutline,
                RegionOrigin::Stock => RegionUnknown::NoStock,
            });
        }
        Ok(Self { parts: vec![RegionPart { outer, holes: Vec::new() }], origin })
    }

    /// The result of a polygon operation: outer rings counter-clockwise,
    /// holes clockwise. Each hole goes to the smallest outer ring around it.
    pub fn from_rings(rings: Vec<Ring>, origin: RegionOrigin) -> Self {
        let (outers, holes): (Vec<Ring>, Vec<Ring>) =
            rings.into_iter().filter(|r| r.len() >= 3 && signed_area(r).abs() > NOISE_AREA_MM2).partition(|r| signed_area(r) > 0.0);
        let mut parts: Vec<RegionPart> = outers.into_iter().map(|outer| RegionPart { outer, holes: Vec::new() }).collect();
        for h in holes {
            // Rings of one result do not cross: the hole lies in an outer
            // ring as a whole.
            let held = |p: &RegionPart| {
                let turned = oriented(h.clone(), true);
                area(&ad::difference(&[turned], std::slice::from_ref(&p.outer))) < NOISE_AREA_MM2
            };
            if let Some(p) = parts.iter_mut().filter(|p| held(p)).min_by(|a, b| signed_area(&a.outer).total_cmp(&signed_area(&b.outer))) {
                p.holes.push(h);
            }
        }
        Self { parts, origin }
    }

    /// Separate outlines without holes, however small, largest first.
    pub fn from_outlines(outlines: Vec<Ring>, origin: RegionOrigin) -> Self {
        let mut parts: Vec<RegionPart> = outlines
            .into_iter()
            .map(|r| RegionPart { outer: oriented(r, true), holes: Vec::new() })
            .filter(|p| p.outer.len() >= 3)
            .collect();
        parts.sort_by(|a, b| signed_area(&b.outer).total_cmp(&signed_area(&a.outer)));
        Self { parts, origin }
    }

    pub fn is_empty(&self) -> bool {
        self.parts.is_empty()
    }

    /// All rings: outer ones counter-clockwise, holes clockwise.
    pub fn rings(&self) -> Vec<Ring> {
        self.parts.iter().flat_map(RegionPart::rings).collect()
    }

    pub fn holes(&self) -> impl Iterator<Item = &Ring> {
        self.parts.iter().flat_map(|p| p.holes.iter())
    }

    /// Outlines that cross themselves resolved into parts and holes.
    pub fn without_crossings(&self) -> Self {
        Self::from_rings(ad::difference(&self.rings(), &[]), self.origin)
    }

    /// The region without `taken`. All parts and holes stay.
    pub fn without(&self, taken: &[Ring]) -> Self {
        if taken.is_empty() {
            return self.clone();
        }
        Self::from_rings(ad::difference(&self.rings(), taken), self.origin)
    }

    /// Without the parts on which a tool of radius `r` reaches nothing of
    /// `target` that the larger parts do not reach: a splinter beside the
    /// stock would only cost an entry on every level.
    pub fn parts_reaching(mut self, target: &[Ring], r: f64) -> Self {
        if self.parts.len() < 2 {
            return self;
        }
        self.parts.sort_by(|a, b| area(&b.rings()).total_cmp(&area(&a.rings())));
        let mut left = target.to_vec();
        self.parts.retain(|p| {
            if left.is_empty() {
                return false;
            }
            let after = ad::difference(&left, &ad::offset(&p.rings(), r, true));
            let gain = area(&left) - area(&after);
            if gain <= NOISE_AREA_MM2 {
                return false;
            }
            left = after;
            true
        });
        self
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Ring {
        vec![(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
    }

    #[test]
    fn a_region_keeps_its_parts_and_holes() {
        let whole = CamRegion::from_outline(rect(0.0, 0.0, 100.0, 40.0), RegionOrigin::Face).unwrap();
        // A strip through the middle, a hole in the right part.
        let r = whole.without(&[rect(45.0, -1.0, 55.0, 41.0), rect(70.0, 10.0, 80.0, 20.0)]);
        assert_eq!(r.parts.len(), 2, "{r:?}");
        assert!((area(&r.rings()) - (100.0 * 40.0 - 10.0 * 40.0 - 100.0)).abs() < 0.1);
        let right = r.parts.iter().find(|p| p.outer.iter().all(|q| q.0 > 50.0)).unwrap();
        assert_eq!(right.holes.len(), 1);
        assert!(signed_area(&right.outer) > 0.0 && signed_area(&right.holes[0]) < 0.0);
        // Both parts reach face; a splinter off it does not.
        let face = [rect(0.0, 0.0, 100.0, 40.0)];
        assert_eq!(r.clone().parts_reaching(&face, 3.0).parts.len(), 2);
        let with_splinter = CamRegion::from_rings([r.rings(), vec![rect(120.0, 0.0, 122.0, 40.0)]].concat(), RegionOrigin::Face);
        assert_eq!(with_splinter.parts.len(), 3);
        assert_eq!(with_splinter.parts_reaching(&face, 3.0).parts.len(), 2);
    }

    /// An island in a hole is a part of its own, and its hole is its own.
    #[test]
    fn a_hole_belongs_to_the_ring_around_it() {
        let turned = |r: Ring| oriented(r, false);
        let r = CamRegion::from_rings(
            vec![
                rect(0.0, 0.0, 100.0, 100.0),
                turned(rect(10.0, 10.0, 90.0, 90.0)),
                rect(20.0, 20.0, 80.0, 80.0),
                turned(rect(40.0, 40.0, 60.0, 60.0)),
            ],
            RegionOrigin::Face,
        );
        assert_eq!(r.parts.iter().map(|p| p.holes.len()).collect::<Vec<_>>(), vec![1, 1]);
        assert!((signed_area(&r.parts[1].holes[0]).abs() - 400.0).abs() < 1e-6);
    }

    #[test]
    fn no_outline_is_no_region() {
        assert_eq!(CamRegion::from_outline(vec![(0.0, 0.0), (1.0, 0.0), (0.0, 0.0)], RegionOrigin::Face), Err(RegionUnknown::NoOutline));
        assert_eq!(CamRegion::from_outline(Vec::new(), RegionOrigin::Stock), Err(RegionUnknown::NoStock));
    }
}

//! Cached material-side index bound to a [`GeometryEpoch`] (Phase 14.26).

#[cfg(test)]
use super::classify::classify_face_inners;
use super::entry::MaterialSideEntry;
use super::identity::GeometryEpoch;
#[cfg(test)]
use crate::cam::feature::CamFeature;
#[cfg(test)]
use crate::scene::object_id::FeatureId;
#[cfg(test)]
use glam::DVec3;
use serde::{Deserialize, Serialize};
use std::collections::HashMap;

#[cfg(test)]
/// Approach quantized for cache keys (tool-axis direction).
fn approach_key(approach: DVec3) -> (i32, i32, i32) {
    let a = approach.normalize_or_zero();
    (
        (a.x * 1e4).round() as i32,
        (a.y * 1e4).round() as i32,
        (a.z * 1e4).round() as i32,
    )
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct MaterialSideIndex {
    pub epoch: GeometryEpoch,
    /// Cache: (parent FeatureId, approach_key) → entries for that face’s inners.
    #[serde(skip)]
    face_cache: HashMap<(u64, (i32, i32, i32)), Vec<MaterialSideEntry>>,
}

impl MaterialSideIndex {
    #[cfg(test)]
    pub fn new(epoch: GeometryEpoch) -> Self {
        Self {
            epoch,
            face_cache: HashMap::new(),
        }
    }

    #[cfg(test)]
    pub fn from_features(features: &[CamFeature]) -> Self {
        Self::new(GeometryEpoch::from_features(features))
    }

    #[cfg(test)]
    /// Invalidate when the document geometry epoch changes.
    pub fn ensure_epoch(&mut self, features: &[CamFeature]) {
        let e = GeometryEpoch::from_features(features);
        if !self.epoch.is_compatible(e) {
            self.epoch = e;
            self.face_cache.clear();
        }
    }

    #[cfg(test)]
    pub fn is_valid_for(&self, features: &[CamFeature]) -> bool {
        self.epoch
            .is_compatible(GeometryEpoch::from_features(features))
    }

    #[cfg(test)]
    /// Classify (or reuse) inners for one parent feature. Strategy-independent.
    pub fn classify_face(
        &mut self,
        feature: &CamFeature,
        approach: DVec3,
        all: &[CamFeature],
    ) -> &[MaterialSideEntry] {
        self.ensure_epoch(all);
        let key = (feature.id.0, approach_key(approach));
        if !self.face_cache.contains_key(&key) {
            let entries = classify_face_inners(feature, approach, all, self.epoch);
            self.face_cache.insert(key, entries);
        }
        self.face_cache
            .get(&key)
            .map(|v| v.as_slice())
            .unwrap_or(&[])
    }

    #[cfg(test)]
    pub fn classify_face_owned(
        &mut self,
        feature: &CamFeature,
        approach: DVec3,
        all: &[CamFeature],
    ) -> Vec<MaterialSideEntry> {
        self.classify_face(feature, approach, all).to_vec()
    }

    #[cfg(test)]
    pub fn entries_for_parent(&self, parent: FeatureId) -> Vec<&MaterialSideEntry> {
        self.face_cache
            .iter()
            .filter(|((fid, _), _)| *fid == parent.0)
            .flat_map(|(_, v)| v.iter())
            .collect()
    }
}

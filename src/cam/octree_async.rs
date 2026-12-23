//! Asynchronous AdaptiveOctree build (Phase 12.5 / 12.6).
//!
//! Worker builds from an immutable [`RestVolume3D`] snapshot (Arc-shared occupancy).
//! Results publish only when **request generation** and content identity are still valid.

use crate::cam::octree::AdaptiveOctree;
use crate::cam::rest_volume3d::RestVolume3D;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{self, Receiver, TryRecvError};
use std::time::Instant;

/// Content identity of an octree build / cache entry (Phase 12.4 fingerprint + depth).
#[derive(Debug, Clone, PartialEq, Eq, Hash)]
pub struct OctreeBuildIdentity {
    pub content_fingerprint: u64,
    pub nx: usize,
    pub ny: usize,
    pub nz: usize,
    pub bounds_min: [i64; 3],
    pub bounds_max: [i64; 3],
    pub max_depth: u8,
}

impl OctreeBuildIdentity {
    pub fn from_rest3d(vol: &RestVolume3D, max_depth: u8) -> Self {
        let id = vol.occupancy_source_id();
        Self {
            content_fingerprint: vol.occupancy_content_fingerprint(),
            nx: id.nx,
            ny: id.ny,
            nz: id.nz,
            bounds_min: id.bounds_min,
            bounds_max: id.bounds_max,
            max_depth,
        }
    }
}

/// Concrete build request: content identity + monotonic generation (Phase 12.6).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct OctreeBuildRequest {
    pub identity: OctreeBuildIdentity,
    pub request_generation: u64,
}

/// Public lifecycle for GUI / diagnostics.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum OctreeLifecycle {
    Missing,
    Building {
        identity: OctreeBuildIdentity,
        request_generation: u64,
    },
    Ready {
        identity: OctreeBuildIdentity,
        request_generation: u64,
    },
    Failed {
        identity: OctreeBuildIdentity,
        request_generation: u64,
        error: String,
    },
}

impl Default for OctreeLifecycle {
    fn default() -> Self {
        Self::Missing
    }
}

impl OctreeLifecycle {
    pub fn label(&self) -> &'static str {
        match self {
            Self::Missing => t!("octree_async.missing"),
            Self::Building { .. } => t!("octree_async.building"),
            Self::Ready { .. } => t!("octree_async.ready"),
            Self::Failed { .. } => t!("octree_async.failed"),
        }
    }

    #[cfg(test)]
    pub fn is_building(&self) -> bool {
        matches!(self, Self::Building { .. })
    }

    #[cfg(test)]
    pub fn is_ready(&self) -> bool {
        matches!(self, Self::Ready { .. })
    }
}

pub(crate) struct OctreeWorkerMsg {
    pub request: OctreeBuildRequest,
    pub result: Result<AdaptiveOctree, String>,
    pub build_ms: f64,
    pub cancelled: bool,
}

pub(crate) struct OctreePendingBuild {
    pub request: OctreeBuildRequest,
    pub rx: Receiver<OctreeWorkerMsg>,
    pub started: Instant,
    pub cancel: Arc<AtomicBool>,
}

impl std::fmt::Debug for OctreePendingBuild {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("OctreePendingBuild")
            .field("request", &self.request)
            .field("started", &self.started)
            .finish_non_exhaustive()
    }
}

/// Timings / counters for async octree (Phase 12.5 / 12.6).
#[derive(Debug, Clone, Default)]
pub struct OctreeAsyncTimings {
    pub request_ms: f64,
    pub cache_lookup_ms: f64,
    pub snapshot_ms: f64,
    pub snapshot_bytes: usize,
    /// True when RestVolume3D clone shared Arc occupancy (no deep copy).
    pub snapshot_shared: bool,
    pub worker_queue_and_build_wait_observed_ms: Option<f64>,
    pub build_ms: Option<f64>,
    pub result_transfer_ms: f64,
    pub result_validation_ms: f64,
    pub publish_ms: f64,
    pub discard_ms: f64,
    pub builds_started: u64,
    pub results_discarded: u64,
    pub workers_cancelled: u64,
    pub worker_active: u32,
    pub worker_peak: u32,
    pub request_generation: u64,
    pub stale_result_count: u64,
    pub last_discard_reason: Option<String>,
    pub cache_hit: bool,
    pub cache_miss: bool,
}

/// Spawn a detached worker. At most one pending listener should exist per session.
pub(crate) fn spawn_octree_worker(
    vol: Arc<RestVolume3D>,
    request: OctreeBuildRequest,
    cancel: Arc<AtomicBool>,
) -> OctreePendingBuild {
    let (tx, rx) = mpsc::channel();
    let req_worker = request.clone();
    let cancel_w = Arc::clone(&cancel);
    let started = Instant::now();
    let _ = std::thread::Builder::new()
        .name("cam-octree-build".into())
        .spawn(move || {
            if cancel_w.load(Ordering::Acquire) {
                let _ = tx.send(OctreeWorkerMsg {
                    request: req_worker,
                    result: Err("cancelled".into()),
                    build_ms: 0.0,
                    cancelled: true,
                });
                return;
            }
            let t0 = Instant::now();
            let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                AdaptiveOctree::from_rest_volume3d(&vol, req_worker.identity.max_depth)
            }))
            .map_err(|_| "octree worker panicked".to_string());
            let build_ms = t0.elapsed().as_secs_f64() * 1000.0;
            if cancel_w.load(Ordering::Acquire) {
                let _ = tx.send(OctreeWorkerMsg {
                    request: req_worker,
                    result: Err("cancelled".into()),
                    build_ms,
                    cancelled: true,
                });
                return;
            }
            let _ = tx.send(OctreeWorkerMsg {
                request: req_worker,
                result,
                build_ms,
                cancelled: false,
            });
        });
    OctreePendingBuild {
        request,
        rx,
        started,
        cancel,
    }
}

pub(crate) fn try_recv_pending(
    pending: &OctreePendingBuild,
) -> Result<OctreeWorkerMsg, TryRecvError> {
    pending.rx.try_recv()
}

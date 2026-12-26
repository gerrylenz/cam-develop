//! The rest material after each path of the plan, kept to start from: a jump
//! to another operation carves on from there instead of from the stock (on
//! the baluster the two turning paths before the flats take some 15 s, on
//! every switch). In the application the carving runs off the UI thread:
//! one worker goes through the whole plan, another carves up to the position
//! asked for. Both use [`RestVolume3D::apply_toolpath_append`] path by path,
//! exactly as the rebuild on the UI thread, and what they made is taken only
//! under the key of the stock, the paths and the tools it was made from.

use super::*;
use std::hash::{Hash, Hasher};
use std::sync::mpsc::{Receiver, TryRecvError};

/// Carving this long [ms] since the last kept state is worth another one.
const KEEP_AFTER_MS: f64 = 100.0;
/// Most memory for the kept states.
const KEEP_MAX_BYTES: usize = 512 << 20;
/// Most height fields kept (small ones).
const KEEP_MAX_FIELDS: usize = 64;
/// A new position is waited for this long before the material is hidden: most
/// jumps are done by then and nothing flickers.
const WAIT_BEFORE_HIDING_MS: u128 = 120;

/// Most states of the all-round display kept (up to some 40 MB each).
const KEEP_MAX_ROUND: usize = 4;
/// So few path points are cut into the all-round display at once.
const ROUND_AT_ONCE_POINTS: f64 = 2000.0;

type Round = Arc<crate::cam::rest_radial::RadialRest>;

/// What every kept state starts from.
#[derive(Debug, Clone, PartialEq)]
struct Basis {
    stock: StockBox,
    max_cell_mm: f64,
    max_cells: usize,
    rays: usize,
    field_resolution: usize,
}

#[derive(Debug)]
struct Kept {
    key: u64,
    vol: RestVolume3D,
    /// Carving from the state kept before it [ms].
    cost_ms: f64,
}

/// The height field after a path of the plan, as the rebuild carries it.
#[derive(Debug, Clone)]
pub(super) struct FieldState {
    pub built: Option<HeightField>,
    pub kept: Vec<HeightField>,
    pub frame: Option<CutFrame>,
}

/// One path with its tool, for a worker.
struct Cut {
    path: Toolpath,
    radius: f64,
    profile: RemovalProfile,
    axis: DVec3,
    flute: f64,
}

/// The worker through the whole plan.
#[derive(Debug)]
struct Chain {
    keys: Vec<u64>,
    /// Paths carved so far.
    at: usize,
    rx: Receiver<(usize, Option<(RestVolume3D, f64)>)>,
    cancel: Arc<AtomicBool>,
}

impl Drop for Chain {
    fn drop(&mut self) {
        self.cancel.store(true, AtomicOrdering::Relaxed);
    }
}

/// The worker up to the position asked for.
#[derive(Debug)]
struct Run {
    rx: Receiver<RestVolume3D>,
    cancel: Arc<AtomicBool>,
}

impl Drop for Run {
    fn drop(&mut self) {
        self.cancel.store(true, AtomicOrdering::Relaxed);
    }
}

/// The worker cutting the all-round display through the plan's first paths,
/// those turning about the rotary axis.
#[derive(Debug)]
struct RoundChain {
    keys: Vec<u64>,
    at: usize,
    rx: Receiver<(usize, Round)>,
    cancel: Arc<AtomicBool>,
}

impl Drop for RoundChain {
    fn drop(&mut self) {
        self.cancel.store(true, AtomicOrdering::Relaxed);
    }
}

/// The all-round display before the active path and at the position in it.
#[derive(Debug)]
struct RoundRun {
    rx: Receiver<(Round, Round)>,
    cancel: Arc<AtomicBool>,
}

impl Drop for RoundRun {
    fn drop(&mut self) {
        self.cancel.store(true, AtomicOrdering::Relaxed);
    }
}

/// The position the rest material is being carved to.
#[derive(Debug)]
struct Wait {
    path: ToolpathId,
    progress: f64,
    cumulative: bool,
    ids: Vec<ToolpathId>,
    keys: Vec<u64>,
    run: Option<Run>,
    /// The volume is there.
    carved: bool,
    round: Option<RoundRun>,
    /// The all-round display is there (or cannot be had).
    rounded: bool,
}

#[derive(Debug, Default)]
pub(super) struct RestCache {
    basis: Option<Basis>,
    kept: Vec<Kept>,
    fields: Vec<(u64, FieldState)>,
    /// The volume at a position inside a path, by [`position_key`].
    position: Option<(u64, RestVolume3D)>,
    chain: Option<Chain>,
    /// Last key of the plan a worker has gone through.
    chained: Option<u64>,
    wait: Option<Wait>,
    /// The all-round display after the paths of the plan, and at a position.
    rounds: Vec<(u64, Round)>,
    round_position: Option<(u64, Round)>,
    round_chain: Option<RoundChain>,
    rounds_made: Option<u64>,
    /// The rest material is behind the playback position.
    behind: bool,
}

/// Key of the volume after `keys.len() − 1` paths, the last one up to
/// `progress`.
fn position_key(keys: &[u64], progress: f64) -> u64 {
    let mut h = std::collections::hash_map::DefaultHasher::new();
    keys.last().hash(&mut h);
    progress.to_bits().hash(&mut h);
    h.finish()
}

/// Paths cut completely at `progress` of the last one.
fn whole_paths(n: usize, progress: f64) -> usize {
    if progress >= 1.0 { n } else { n.saturating_sub(1) }
}

impl RestCache {
    /// Everything kept belongs to `basis`; another one starts anew.
    fn set_basis(&mut self, basis: Basis) {
        if self.basis.as_ref() != Some(&basis) {
            *self = Self { basis: Some(basis), behind: self.behind, ..Self::default() };
        }
    }

    /// The most paths of `keys` (0: the stock) a kept state is after.
    fn best(&self, keys: &[u64]) -> Option<(usize, &RestVolume3D)> {
        (1..keys.len()).rev().find_map(|n| Some((n, &self.kept.iter().find(|k| k.key == keys[n])?.vol)))
    }

    fn keep(&mut self, key: u64, vol: RestVolume3D, cost_ms: f64) {
        if self.kept.iter().any(|k| k.key == key) {
            return;
        }
        self.kept.push(Kept { key, vol, cost_ms });
        while self.kept.len() > 1 && self.kept.iter().map(|k| k.vol.memory_estimate_bytes()).sum::<usize>() > KEEP_MAX_BYTES {
            // The one made again the fastest goes.
            let Some(i) = (0..self.kept.len()).min_by(|a, b| self.kept[*a].cost_ms.total_cmp(&self.kept[*b].cost_ms)) else { return };
            let gone = self.kept.remove(i);
            if let Some(next) = self.kept.get_mut(i) {
                next.cost_ms += gone.cost_ms;
            }
        }
    }

    fn keep_round(&mut self, key: u64, rest: Round) {
        if self.rounds.iter().any(|r| r.0 == key) {
            return;
        }
        if self.rounds.len() >= KEEP_MAX_ROUND {
            self.rounds.remove(0);
        }
        self.rounds.push((key, rest));
    }

    /// The all-round display after the most paths of `keys`, on `grid`.
    pub(super) fn round_best(&self, keys: &[u64], grid: &crate::cam::rest_radial::RadialGrid) -> Option<(usize, Round)> {
        let of = |key: u64| self.rounds.iter().find(|r| r.0 == key && r.1.grid == *grid).map(|r| r.1.clone());
        (1..keys.len()).rev().find_map(|n| Some((n, of(keys[n])?)))
    }

    /// The all-round display after `keys`' paths, the last one up to `progress`.
    pub(super) fn round_at(&self, keys: &[u64], progress: f64, grid: &crate::cam::rest_radial::RadialGrid) -> Option<Round> {
        let at = position_key(keys, progress);
        let whole = (progress >= 1.0).then(|| self.rounds.iter().find(|r| Some(&r.0) == keys.last())).flatten();
        whole.or(self.round_position.as_ref().filter(|r| r.0 == at)).filter(|r| r.1.grid == *grid).map(|r| r.1.clone())
    }

    fn drain_rounds(&mut self) {
        let Some(mut chain) = self.round_chain.take() else { return };
        loop {
            match chain.rx.try_recv() {
                Ok((at, rest)) => {
                    chain.at = at;
                    self.keep_round(chain.keys[at], rest);
                }
                Err(TryRecvError::Empty) => {
                    self.round_chain = Some(chain);
                    return;
                }
                Err(TryRecvError::Disconnected) => {
                    self.rounds_made = chain.keys.last().copied();
                    return;
                }
            }
        }
    }

    pub(super) fn field(&self, keys: &[u64]) -> Option<(usize, FieldState)> {
        (1..keys.len()).rev().find_map(|n| Some((n, self.fields.iter().find(|k| k.0 == keys[n])?.1.clone())))
    }

    pub(super) fn keep_field(&mut self, key: u64, state: FieldState) {
        if self.fields.iter().any(|k| k.0 == key) {
            return;
        }
        if self.fields.len() >= KEEP_MAX_FIELDS {
            self.fields.remove(0);
        }
        self.fields.push((key, state));
    }

    /// Take over what the workers through the plan have made.
    fn drain_chain(&mut self) {
        self.drain_rounds();
        let Some(mut chain) = self.chain.take() else { return };
        loop {
            match chain.rx.try_recv() {
                Ok((at, made)) => {
                    chain.at = at;
                    if let Some((vol, cost)) = made {
                        self.keep(chain.keys[at], vol, cost);
                    }
                }
                Err(TryRecvError::Empty) => {
                    self.chain = Some(chain);
                    return;
                }
                // Through, or given up: not started again for this plan.
                Err(TryRecvError::Disconnected) => {
                    self.chained = chain.keys.last().copied();
                    return;
                }
            }
        }
    }
}

/// Carve `cuts` one after the other, the last one up to `progress`; `made`
/// gets the volume after every whole path and the time since the last taken.
fn carve(vol: &mut RestVolume3D, cuts: &[Cut], progress: f64, mut made: impl FnMut(usize, &RestVolume3D)) {
    for (i, c) in cuts.iter().enumerate() {
        let p = if i + 1 == cuts.len() { progress } else { 1.0 };
        vol.apply_toolpath_append(&c.path, p, c.radius, c.axis, c.profile, c.flute);
        if p >= 1.0 {
            made(i, vol);
        }
    }
}

impl CamSession {
    /// The paths the rest material is after (the last one up to the playback
    /// position), and whether they are the plan's up to the active one.
    pub(super) fn rest_paths(&self) -> (Vec<ToolpathId>, bool) {
        let Some(active) = self.active_toolpath else { return (Vec::new(), false) };
        if !self.playback_cumulative || self.toolpath_playback_order.is_empty() {
            return (vec![active], false);
        }
        let end = self.toolpath_playback_order.iter().position(|id| *id == active).unwrap_or(0);
        (self.toolpath_playback_order[..=end].to_vec(), true)
    }

    /// Key of the state after 0, 1, … of the paths `ids`, by the content of
    /// each path, its tool and its frame.
    pub(super) fn rest_keys(&self, ids: &[ToolpathId]) -> Vec<u64> {
        let mut keys = vec![0u64];
        for id in ids {
            let mut h = std::collections::hash_map::DefaultHasher::new();
            keys.last().hash(&mut h);
            self.path_content(*id).hash(&mut h);
            let rotary = self.toolpaths.get(id).map(|p| p.rotary);
            format!("{:?} {:?} {:?}", self.toolpath_frames.get(id), self.toolpath_flute_length.get(id), rotary).hash(&mut h);
            keys.push(h.finish());
        }
        keys
    }

    /// Bind the kept states to the stock and raster of now.
    pub(super) fn bind_rest_cache(&mut self) {
        let Some(stock) = self.stock.clone() else { return };
        self.rest_cache.set_basis(Basis {
            stock,
            max_cell_mm: self.rest3d_max_cell_mm,
            max_cells: self.rest3d_max_cells_per_axis.max(8),
            rays: crate::cam::rest_volume3d::display_rays_setting(),
            field_resolution: self.heightfield_resolution,
        });
    }

    /// The rest volume after `ids`, the last one up to `progress`, from the
    /// nearest kept state. Returns it with the time to get the start and to
    /// carve on [ms]. The caller has called [`Self::bind_rest_cache`].
    pub(super) fn carve_rest(&mut self, stock: &StockBox, ids: &[ToolpathId], progress: f64) -> (RestVolume3D, f64, f64) {
        let keys = self.rest_keys(ids);
        let whole = whole_paths(ids.len(), progress);
        let t_v = Instant::now();
        let at = position_key(&keys, progress);
        if let Some((_, vol)) = self.rest_cache.position.as_ref().filter(|(k, _)| *k == at) {
            return (vol.with_new_revision(), t_v.elapsed().as_secs_f64() * 1000.0, 0.0);
        }
        let (start, mut vol) = match self.rest_cache.best(&keys[..=whole]) {
            Some((n, v)) => (n, v.with_new_revision()),
            None => (0, RestVolume3D::from_stock_ex(stock, self.rest3d_max_cell_mm, self.rest3d_max_cells_per_axis.max(8))),
        };
        let start_ms = t_v.elapsed().as_secs_f64() * 1000.0;
        let t_c = Instant::now();
        let mut since = Instant::now();
        for (i, tid) in ids.iter().enumerate().skip(start) {
            self.carve_path_into(&mut vol, *tid, if i + 1 == ids.len() { progress } else { 1.0 });
            let cost = since.elapsed().as_secs_f64() * 1000.0;
            if i < whole && cost >= KEEP_AFTER_MS {
                self.rest_cache.keep(keys[i + 1], vol.clone(), cost);
                since = Instant::now();
            }
        }
        (vol, start_ms, t_c.elapsed().as_secs_f64() * 1000.0)
    }

    /// The paths `ids` with their tools, for a worker.
    fn cuts(&self, ids: &[ToolpathId]) -> Vec<Cut> {
        ids.iter()
            .filter_map(|id| {
                let radius = self.toolpath_tool_radius.get(id).copied().unwrap_or(5.0);
                Some(Cut {
                    path: self.toolpaths.get(id)?.clone(),
                    radius,
                    profile: self.toolpath_removal_profile.get(id).copied().unwrap_or(RemovalProfile::FlatEnd),
                    axis: self.toolpath_frames.get(id).map(|f| f.z).unwrap_or(DVec3::Z),
                    flute: self.toolpath_flute_length.get(id).copied().unwrap_or_else(|| (radius * 4.0).max(8.0)),
                })
            })
            .collect()
    }

    /// The volume a worker starts from: the nearest kept state of `keys`, or
    /// the stock (made by the worker).
    fn rest_start(&self, keys: &[u64]) -> Option<(usize, impl FnOnce() -> RestVolume3D + Send + 'static)> {
        let stock = self.stock.clone()?;
        let (n, vol) = match self.rest_cache.best(keys) {
            Some((n, v)) => (n, Some(v.clone())),
            None => (0, None),
        };
        let (cell, cells) = (self.rest3d_max_cell_mm, self.rest3d_max_cells_per_axis.max(8));
        Some((n, move || vol.unwrap_or_else(|| RestVolume3D::from_stock_ex(&stock, cell, cells))))
    }

    /// Carve the plan path by path in the background, so that every
    /// operation can be switched to at once.
    pub fn warm_rest(&mut self) {
        if !self.background_rest || !self.playback_cumulative || self.is_plasma() {
            return;
        }
        self.bind_rest_cache();
        let ids: Vec<ToolpathId> = self.toolpath_playback_order.iter().copied().filter(|t| self.toolpaths.contains_key(t)).collect();
        // The keys follow the order with the missing paths (as a jump does).
        if ids.is_empty() || ids.len() != self.toolpath_playback_order.len() {
            return;
        }
        let keys = self.rest_keys(&ids);
        self.warm_rounds(&ids, &keys);
        let last = keys.last().copied();
        if self.rest_cache.chained == last || self.rest_cache.chain.as_ref().is_some_and(|c| c.keys.last().copied() == last) {
            return;
        }
        self.rest_cache.chain = None;
        // States of another plan are of no use any more.
        self.rest_cache.kept.retain(|k| keys.contains(&k.key));
        self.rest_cache.fields.retain(|k| keys.contains(&k.0));
        let Some((start, make)) = self.rest_start(&keys) else { return };
        if start == ids.len() {
            self.rest_cache.chained = last;
            return;
        }
        let cuts = self.cuts(&ids[start..]);
        let cancel = Arc::new(AtomicBool::new(false));
        let (tx, rx) = std::sync::mpsc::channel();
        let flag = Arc::clone(&cancel);
        let spawned = std::thread::Builder::new().name("rest-plan".into()).spawn(move || {
            let _scope = crate::cam::cancel::scope(Some(flag));
            let mut vol = make();
            let mut since = Instant::now();
            carve(&mut vol, &cuts, 1.0, |i, v| {
                let cost = since.elapsed().as_secs_f64() * 1000.0;
                let keep = cost >= KEEP_AFTER_MS;
                if keep {
                    since = Instant::now();
                }
                let _ = tx.send((start + i + 1, keep.then(|| (v.clone(), cost))));
            });
        });
        if spawned.is_ok() {
            self.rest_cache.chain = Some(Chain { keys, at: start, rx, cancel });
        }
    }

    /// The same for the all-round display of the first paths.
    fn warm_rounds(&mut self, ids: &[ToolpathId], keys: &[u64]) {
        use crate::cam::rest_radial as rr;
        if !self.remaining_mesh_from_rest3d || !self.show_remaining_mesh {
            return;
        }
        let Some(axis) = self.toolpaths.get(&ids[0]).and_then(rr::axis_of) else { return };
        let n = ids.iter().take_while(|t| self.toolpaths.get(t).and_then(rr::axis_of) == Some(axis)).count();
        let keys = keys[..=n].to_vec();
        let last = keys.last().copied();
        if self.rest_cache.rounds_made == last || self.rest_cache.round_chain.as_ref().is_some_and(|c| c.keys.last().copied() == last) {
            return;
        }
        self.rest_cache.round_chain = None;
        self.rest_cache.rounds.retain(|r| keys.contains(&r.0));
        let Some((cuts, make)) = self.round_cuts(&ids[..n], axis) else { return };
        let cancel = Arc::new(AtomicBool::new(false));
        let flag = Arc::clone(&cancel);
        let (tx, rx) = std::sync::mpsc::channel();
        let spawned = std::thread::Builder::new().name("rest-round".into()).spawn(move || {
            let _scope = crate::cam::cancel::scope(Some(flag));
            let Some(mut rest) = make() else { return };
            let mut touched = vec![false; rest.grid.patch_count()];
            for (i, (path, tool)) in cuts.iter().enumerate() {
                rest.carve(path, 0.0, 1.0, *tool, &mut touched);
                let _ = tx.send((i + 1, Arc::new(rest.clone())));
            }
        });
        if spawned.is_ok() {
            self.rest_cache.round_chain = Some(RoundChain { keys, at: 0, rx, cancel });
        }
    }

    /// The paths `ids` for the all-round display, and its untouched stock.
    #[allow(clippy::type_complexity)]
    fn round_cuts(
        &self,
        ids: &[ToolpathId],
        axis: crate::cam::wrap::WrapAxis,
    ) -> Option<(Vec<(Toolpath, crate::cam::rest_radial::RadialTool)>, impl FnOnce() -> Option<crate::cam::rest_radial::RadialRest> + Send + 'static)> {
        use crate::cam::rest_radial as rr;
        let stock = self.stock.clone()?;
        let cell = if self.rest_fine_display { rr::CELL_FINE_MM } else { rr::CELL_COARSE_MM };
        let cuts = ids.iter().filter_map(|t| Some((self.toolpaths.get(t)?.clone(), self.radial_tool(*t)))).collect();
        Some((cuts, move || rr::RadialRest::from_stock(&stock, axis, cell)))
    }

    /// One step towards the all-round display at the position; `true` once
    /// there is nothing long left to cut (or it is not shown).
    fn poll_round(&mut self, wait: &mut Wait) -> bool {
        if wait.rounded || !self.show_remaining_mesh {
            return true;
        }
        let Some((axis, ids)) = self.radial_paths() else { return true };
        if ids != wait.ids {
            return true;
        }
        let (n, at) = (ids.len(), position_key(&wait.keys, wait.progress));
        if let Some(run) = wait.round.as_ref() {
            match run.rx.try_recv() {
                Ok((before, here)) => {
                    if n > 1 {
                        self.rest_cache.keep_round(wait.keys[n - 1], before);
                    }
                    self.rest_cache.round_position = Some((at, here));
                }
                Err(TryRecvError::Empty) => return false,
                Err(TryRecvError::Disconnected) => {}
            }
            return true;
        }
        let whole = whole_paths(n, wait.progress);
        let has = |k: usize| k == 0 || self.rest_cache.rounds.iter().any(|r| r.0 == wait.keys[k]);
        let points = self.toolpaths.get(&wait.path).map_or(0, |p| p.points.len()) as f64;
        // Stepping on in the path shown.
        if let Some(v) = self.radial.as_ref().filter(|v| v.done.len() + 1 == n && v.progress <= wait.progress) {
            let same = v.active == self.path_content(wait.path) && v.done.iter().zip(&ids).all(|(c, t)| *c == self.path_content(*t));
            if same && (wait.progress - v.progress) * points <= ROUND_AT_ONCE_POINTS {
                return true;
            }
        }
        if has(n - 1) && (whole == n && has(n) || whole < n && wait.progress * points <= ROUND_AT_ONCE_POINTS) {
            return true;
        }
        if self.rest_cache.round_chain.as_ref().is_some_and(|c| c.at < whole && c.keys.get(whole) == wait.keys.get(whole)) {
            return false;
        }
        let start = (1..n).rev().find_map(|k| Some((k, self.rest_cache.rounds.iter().find(|r| r.0 == wait.keys[k])?.1.clone())));
        let from = start.as_ref().map_or(0, |s| s.0);
        let Some((cuts, make)) = self.round_cuts(&ids[from..], axis) else { return true };
        let progress = wait.progress;
        let cancel = Arc::new(AtomicBool::new(false));
        let flag = Arc::clone(&cancel);
        let (tx, rx) = std::sync::mpsc::channel();
        let spawned = std::thread::Builder::new().name("rest-round-at".into()).spawn(move || {
            let _scope = crate::cam::cancel::scope(Some(flag));
            let Some(mut rest) = start.map(|s| (*s.1).clone()).or_else(make) else { return };
            let mut touched = vec![false; rest.grid.patch_count()];
            let Some(((path, tool), first)) = cuts.split_last() else { return };
            for (p, t) in first {
                rest.carve(p, 0.0, 1.0, *t, &mut touched);
            }
            let before = Arc::new(rest.clone());
            rest.carve(path, 0.0, progress, *tool, &mut touched);
            let _ = tx.send((before, Arc::new(rest)));
        });
        if spawned.is_err() {
            return true;
        }
        wait.round = Some(RoundRun { rx, cancel });
        false
    }

    /// The playback position changed: the rest material follows, in the
    /// application in the background ([`Self::frame_rest`]), else at once.
    pub fn follow_playback(&mut self, force_new_grid: bool) {
        if self.background_rest && self.active_toolpath.is_some() && self.stock.is_some() {
            self.rest_cache.behind = true;
            if force_new_grid {
                self.rest_cache.wait = None;
            }
            // Nothing may take the old state for the material at the new
            // position.
            self.rest_material_stale = true;
            self.invalidate_rest_material_comparison();
        } else {
            self.rebuild_heightfield(force_new_grid);
        }
    }

    /// The rest material is behind the playback position (being carved).
    pub fn rest_is_behind(&self) -> bool {
        self.rest_cache.behind
    }

    /// Whoever needs the material at the playback position now (check,
    /// export) gets it before going on.
    pub fn settle_rest(&mut self, scene: &mut Scene) {
        if self.rest_cache.behind {
            self.publish_rest(scene);
        }
    }

    #[cfg(test)]
    /// Carving time of the last rebuild on this thread [ms].
    pub fn last_rest_carve_ms(&self) -> f64 {
        self.last_direct_rest3d_carve_ms
    }

    #[cfg(test)]
    /// Forget every kept state: the next rebuild starts from the stock.
    pub fn forget_kept_rest(&mut self) {
        self.rest_cache = RestCache { behind: self.rest_cache.behind, ..RestCache::default() };
    }

    /// The rebuild on the UI thread supersedes what was asked for.
    pub(super) fn rest_caught_up(&mut self) {
        self.rest_cache.wait = None;
        if std::mem::take(&mut self.rest_cache.behind) && self.pending_seek_progress.is_none() {
            self.rest_material_stale = false;
        }
    }

    fn publish_rest(&mut self, scene: &mut Scene) -> bool {
        self.live_rest = None;
        self.rebuild_heightfield(true);
        self.show_remaining_mesh && self.push_remaining_mesh(scene)
    }

    /// Every frame while the rest material is behind: ask for the position,
    /// take over what is ready. `None`: nothing to do; else whether the rest
    /// mesh changed.
    pub(super) fn frame_rest(&mut self, scene: &mut Scene) -> Option<bool> {
        self.rest_cache.drain_chain();
        if !self.rest_cache.behind {
            return None;
        }
        let Some(path) = self.active_toolpath else {
            return Some(self.publish_rest(scene));
        };
        let progress = self.playback.progress.clamp(0.0, 1.0);
        let asked =
            self.rest_cache.wait.as_ref().is_some_and(|w| w.path == path && w.cumulative == self.playback_cumulative && w.progress == progress);
        if !asked {
            self.warm_rest();
            self.bind_rest_cache();
            let (ids, _) = self.rest_paths();
            let keys = self.rest_keys(&ids);
            self.rest_cache.wait = Some(Wait { path, progress, cumulative: self.playback_cumulative, ids, keys, run: None, carved: false, round: None, rounded: false });
            let t = Instant::now();
            while !self.poll_rest() {
                if t.elapsed().as_millis() >= WAIT_BEFORE_HIDING_MS {
                    self.hide_old_rest(scene, path, progress);
                    return Some(true);
                }
                std::thread::sleep(std::time::Duration::from_millis(2));
                self.rest_cache.drain_chain();
            }
        } else if !self.poll_rest() {
            return Some(false);
        }
        Some(self.publish_rest(scene))
    }

    /// The material shown belongs to another position: hidden until the new
    /// one is there. After a pause the live removal is at this position.
    fn hide_old_rest(&mut self, scene: &mut Scene, path: ToolpathId, progress: f64) {
        let live = self.live_rest.as_ref().is_some_and(|l| l.path == path && l.cumulative == self.playback_cumulative && (l.progress - progress).abs() < 0.01);
        if let Some(oid) = self.remaining_object.filter(|_| !live) {
            let _ = scene.set_visible(oid, false);
        }
    }

    /// One step towards the position asked for; `true` once the rebuild has
    /// nothing long left to carve.
    fn poll_rest(&mut self) -> bool {
        let Some(mut wait) = self.rest_cache.wait.take() else { return true };
        let whole = whole_paths(wait.ids.len(), wait.progress);
        let mut ready = wait.carved;
        if ready {
        } else if let Some(run) = wait.run.as_ref() {
            match run.rx.try_recv() {
                Ok(vol) => {
                    self.rest_cache.position = Some((position_key(&wait.keys, wait.progress), vol));
                    ready = true;
                }
                Err(TryRecvError::Empty) => {}
                // The worker is gone: the rebuild carves itself.
                Err(TryRecvError::Disconnected) => ready = true,
            }
        } else {
            let from = self.rest_cache.best(&wait.keys[..=whole]).map_or(0, |b| b.0);
            // The worker through the plan is still on its way to it.
            let coming = self.rest_cache.chain.as_ref().is_some_and(|c| c.at < whole && c.keys.get(whole) == wait.keys.get(whole));
            if from == whole && (wait.progress <= 0.0 || wait.progress >= 1.0) {
                ready = true;
            } else if from == whole || !coming {
                match self.start_run(&wait, whole) {
                    Some(run) => wait.run = Some(run),
                    None => ready = true,
                }
            }
        }
        wait.run = wait.run.filter(|_| !ready);
        wait.carved = ready;
        wait.rounded = self.poll_round(&mut wait);
        ready &= wait.rounded;
        if ready {
            // What the rebuild finds must be made from what is there now.
            self.bind_rest_cache();
        }
        self.rest_cache.wait = Some(wait);
        ready
    }

    fn start_run(&self, wait: &Wait, whole: usize) -> Option<Run> {
        let (start, make) = self.rest_start(&wait.keys[..=whole])?;
        let cuts = self.cuts(&wait.ids[start..]);
        let progress = wait.progress;
        let cancel = Arc::new(AtomicBool::new(false));
        let flag = Arc::clone(&cancel);
        let (tx, rx) = std::sync::mpsc::channel();
        std::thread::Builder::new()
            .name("rest-position".into())
            .spawn(move || {
                let _scope = crate::cam::cancel::scope(Some(flag));
                let mut vol = make();
                carve(&mut vol, &cuts, progress, |_, _| {});
                let _ = tx.send(vol);
            })
            .ok()?;
        Some(Run { rx, cancel })
    }
}

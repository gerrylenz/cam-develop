//! A zero point per raw block: G54 for the first, G55 … for the others.
//!
//! The parts of an arrangement come from single blocks that are set up and
//! touched off one by one. The zero chosen once (a corner, the middle of the
//! top …) is taken to the same place of every block, one clicked on a block
//! counts for that block only; each block gets its own offset word. The scene, the paths and all checks stay as they are — only
//! the frame an operation is written in changes.

use crate::cam::engine::CamEngine;
use crate::cam::stock::{StockBlock, StockBox};
use crate::cam::wcs::{WcsFrame, WcsSlot};
use crate::geometry::bounding_box::Aabb;
use crate::scene::object_id::{BodyId, SetupId};
use glam::DVec3;

/// The zero of one block in one setup.
#[derive(Debug, Clone, Copy)]
pub struct BlockZero {
    /// Its place in the list of blocks.
    pub block: usize,
    /// `None`: operations without a setup.
    pub setup: Option<SetupId>,
    pub slot: WcsSlot,
    pub frame: WcsFrame,
}

/// A zero put on one block by hand: its place in the block's box, 0 … 1 per
/// axis from the lower corner. It moves with the block and follows its size.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct BlockPlace {
    /// The first body the block is for.
    pub body: BodyId,
    pub at: DVec3,
}

impl BlockPlace {
    fn new(block: &StockBlock, p: DVec3) -> Option<Self> {
        let (b, d) = (block.stock.aabb, block.stock.size());
        let at = DVec3::from_array([0, 1, 2].map(|i| if d[i] > 1e-9 { (p[i] - b.min[i]) / d[i] } else { 0.0 }));
        Some(Self { body: *block.bodies.first()?, at })
    }
}

/// Puts the zero of the block that has `p` as one of its nodes there; the
/// zeros of the other blocks stay where they are. Returns the place of the
/// block in the list and its offset; `None`: one zero for all, no such block,
/// or the zeros cannot be given.
pub fn put_on_block(engine: &mut CamEngine, stock: Option<&StockBox>, p: DVec3) -> Option<(usize, WcsSlot)> {
    let blocks = own_zeros(engine, stock)?;
    let k = blocks.iter().position(|b| crate::cam::CamSession::nodes_of(&b.stock).iter().any(|n| (*n - p).length() < 1e-6))?;
    let zeros = block_zeros(engine, stock).ok()?;
    // One place per block for all setups, as the zero of a setup is.
    let first = |i: usize| zeros.iter().find(|z| z.block == i);
    let places = blocks.iter().enumerate().map(|(i, b)| BlockPlace::new(b, if i == k { p } else { first(i)?.frame.origin })).collect::<Option<Vec<_>>>()?;
    let slot = first(k)?.slot;
    engine.block_places = places;
    Some((k, slot))
}

/// The blocks whose zeros are written one by one; `None`: one zero for all.
pub fn own_zeros<'a>(engine: &CamEngine, stock: Option<&'a StockBox>) -> Option<&'a [StockBlock]> {
    stock.filter(|_| engine.zero_per_block).and_then(|s| s.blocks()).filter(|b| b.len() > 1)
}

/// `p`, chosen on the stock, taken to block `k`: per axis the same edge or
/// middle where it lies on one (of the whole stock or of a block), else as
/// far from the block's lower corner as it is from that of the first.
fn on_block(p: DVec3, whole: &Aabb, blocks: &[StockBlock], k: usize) -> DVec3 {
    const NEAR: f64 = 0.01;
    let places = |b: &Aabb, i: usize| [b.min[i], b.max[i], 0.5 * (b.min[i] + b.max[i])];
    let to = &blocks[k].stock.aabb;
    let mut q = p;
    for i in 0..3 {
        let place = std::iter::once(whole)
            .chain(blocks.iter().map(|b| &b.stock.aabb))
            .find_map(|b| places(b, i).iter().position(|v| (v - p[i]).abs() < NEAR));
        q[i] = match place {
            Some(n) => places(to, i)[n],
            None => p[i] - blocks[0].stock.aabb.min[i] + to.min[i],
        };
    }
    q
}

/// The zeros of all blocks in every setup of the plan; empty with one zero
/// for all. The first block keeps the offset of the setup, the others take
/// the free ones. `Err`: more zeros than offsets, or a zero that turns with
/// a rotary axis.
pub fn block_zeros(engine: &CamEngine, stock: Option<&StockBox>) -> Result<Vec<BlockZero>, String> {
    let Some(blocks) = own_zeros(engine, stock) else { return Ok(Vec::new()) };
    let whole = stock.map(|s| s.aabb).unwrap_or(blocks[0].stock.aabb);
    let mut bases: Vec<(Option<SetupId>, WcsSlot, WcsFrame)> = Vec::new();
    for s in &engine.setups {
        if !engine.operations.iter().any(|o| o.enabled && o.setup_id == Some(s.id)) {
            continue;
        }
        if s.rotary_position.is_some() {
            return Err(t!("block_zero.rotary").into());
        }
        bases.push((Some(s.id), s.wcs_slot, s.frame));
    }
    if bases.is_empty() || engine.operations.iter().any(|o| o.enabled && o.setup_id.is_none_or(|id| engine.setup(id).is_none())) {
        bases.push((None, engine.wcs.active, *engine.wcs.active_frame()));
    }
    let all: Vec<WcsSlot> = (0..6).filter_map(WcsSlot::from_index).collect();
    let mut taken: Vec<WcsSlot> = Vec::new();
    for b in &bases {
        if taken.contains(&b.1) {
            return Err(t!("block_zero.shared", slot = b.1.label()));
        }
        taken.push(b.1);
    }
    let need = bases.len() * blocks.len();
    if need > all.len() {
        return Err(t!("block_zero.too_many", need = need, blocks = blocks.len(), setups = bases.len()));
    }
    let mut free = all.into_iter().filter(|s| !taken.contains(s));
    let mut out = Vec::new();
    for (setup, slot, frame) in bases {
        for block in 0..blocks.len() {
            let slot = if block == 0 { slot } else { free.next().ok_or_else(|| t!("block_zero.shared", slot = slot.label()))? };
            let put = engine.block_places.iter().find(|p| blocks[block].bodies.first() == Some(&p.body));
            let b = blocks[block].stock.aabb;
            let origin = put.map_or_else(|| on_block(frame.origin, &whole, blocks, block), |p| b.min + p.at * (b.max - b.min));
            let frame = WcsFrame { origin, ..frame };
            out.push(BlockZero { block, setup, slot, frame });
        }
    }
    Ok(out)
}

/// The zero the operation is written in; `Ok(None)`: that of its setup, as
/// ever. `Err`: the zeros cannot be given, or no block holds its part.
pub fn zero_of_op(
    engine: &CamEngine,
    stock: Option<&StockBox>,
    op: &crate::cam::operations::CamOperation,
) -> Result<Option<BlockZero>, String> {
    let Some(blocks) = own_zeros(engine, stock) else { return Ok(None) };
    let zeros = block_zeros(engine, stock)?;
    zero_among(engine, blocks, &zeros, op).map(Some).ok_or_else(|| t!("block_zero.no_block", name = &op.name))
}

/// That of the operation among `zeros`, the ones of all blocks.
pub fn zero_among(engine: &CamEngine, blocks: &[StockBlock], zeros: &[BlockZero], op: &crate::cam::operations::CamOperation) -> Option<BlockZero> {
    let body = engine.feature(op.feature_id).map(|f| f.body_id);
    let block = body.and_then(|b| blocks.iter().position(|x| x.bodies.contains(&b)));
    let setup = op.setup_id.filter(|id| engine.setup(*id).is_some());
    block.and_then(|k| zeros.iter().find(|z| z.block == k && z.setup == setup)).copied()
}

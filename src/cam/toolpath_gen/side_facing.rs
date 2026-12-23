//! Seitenplanen: a part face parallel to the tool axis (an end face along a
//! rotary axis, a side wall) faced with the cutter's flank.
//!
//! Local frame: +Z the tool axis, +X the face normal (out of the part, into
//! the stock beyond the face), +Y along the face. The stock beyond the face
//! is taken off in levels down the tool axis; in each level rows along Y,
//! from the outermost one (cutting width = stepover) in to the last, whose
//! flank lies on the face. Rows start and end beside the whole stock by the
//! tool radius plus the entry clearance, so every descent runs in the air
//! clear of the stock at every height the flank passes.

use glam::DVec3;

use super::{clearance, stepdown, stepover, tool_radius, CutFrame, PathBuilder, ToolpathGenError};
use crate::cam::stock::StockBox;
use crate::cam::toolpath_job::ToolpathJobSpec;

/// Height of the stock along the tool axis `axis` [mm]: what the flank has
/// to reach down at a face through `point` (the reach a tool needs).
pub(crate) fn stock_height(stock: &StockBox, _point: DVec3, axis: DVec3) -> f64 {
    let a = axis.normalize_or_zero();
    if a.length_squared() < 1e-12 {
        return 0.0;
    }
    (stock.extent_along(a) + stock.extent_along(-a)).max(0.0)
}

/// Local frame of the face: origin on the face plane, Z = tool axis, X =
/// face normal made square to it.
pub(crate) fn face_frame(job: &ToolpathJobSpec) -> Option<CutFrame> {
    let z = job.approach.normalize_or_zero();
    let n = job.feature.orientation.normalize_or_zero();
    let x = (n - z * n.dot(z)).normalize_or_zero();
    if z.length_squared() < 1e-12 || x.length_squared() < 1e-12 {
        return None;
    }
    let y = z.cross(x);
    Some(CutFrame { origin: job.feature.position, x, y, z })
}

/// Stock extent in the frame: (lo, hi) along each local axis.
fn local_extents(stock: &StockBox, f: &CutFrame) -> [(f64, f64); 3] {
    let o = f.origin;
    let ext = |d: DVec3| (-stock.extent_along(-d) - o.dot(d), stock.extent_along(d) - o.dot(d));
    [ext(f.x), ext(f.y), ext(f.z)]
}

/// Tool-centre X of the rows: from the outermost (cutting `ae` of the
/// `over` mm beyond the face) in to `r` (flank on the face).
fn row_offsets(over: f64, r: f64, ae: f64) -> Vec<f64> {
    let n = (over / ae).ceil().max(1.0) as usize;
    let step = over / n as f64;
    (1..=n).map(|k| r + over - k as f64 * step).collect()
}

/// Levels (tool tip, local Z) from below the stock top down to its bottom.
fn level_heights(top: f64, bottom: f64, sd: f64) -> Vec<f64> {
    let n = ((top - bottom) / sd - 1e-6).ceil().max(1.0) as usize;
    let step = (top - bottom) / n as f64;
    (1..=n).map(|k| top - k as f64 * step).collect()
}

pub(super) fn side_facing(job: &ToolpathJobSpec, id: crate::scene::object_id::ToolpathId) -> Result<crate::cam::toolpath::Toolpath, ToolpathGenError> {
    let frame = face_frame(job).ok_or(ToolpathGenError::InvalidGeometry)?;
    let stock = job.stock_solid.as_ref().ok_or_else(|| ToolpathGenError::KeepOutCollision(t!("side_face.no_stock").into()))?;
    let [(_, over), (y_lo, y_hi), (z_lo, z_top)] = local_extents(stock, &frame);
    if over <= 1e-3 {
        return Err(ToolpathGenError::KeepOutCollision(t!("side_face.no_overhang").into()));
    }
    let r = tool_radius(job);
    let ae = stepover(job).min(2.0 * r);
    let sd = stepdown(job);
    let reach = job.tool.reach_depth();
    if reach + 1e-6 < z_top - z_lo {
        return Err(ToolpathGenError::KeepOutCollision(
            t!("validation.side_face_reach", reach = format!("{reach:.1}"), depth = format!("{:.1}", z_top - z_lo)).into(),
        ));
    }
    // Descents beside the whole stock (its full width at every height the
    // flank passes), with a reserve on the entry clearance.
    let out = r + job.entry.outside_clearance_mm(job.tool.diameter) + 0.5;
    let (a, bnd) = (y_lo - out, y_hi + out);
    let z_clear = z_top + clearance(job);
    let rows = row_offsets(over, r, ae);
    let levels = level_heights(z_top, z_lo, sd);

    let mut b = PathBuilder::new(job, frame);
    // Row ends beside the stock on the side the row starts / ends.
    let mut at_lo = true;
    for (li, &z) in levels.iter().enumerate() {
        let y_start = if at_lo { a } else { bnd };
        if li == 0 {
            b.rapid_local(DVec3::new(rows[0], y_start, z_clear));
            b.rapid_local(DVec3::new(rows[0], y_start, z_top + 1.0));
        } else {
            // From the end of the last row (beside the stock): out to this
            // level's first row, in the air.
            if let Some(p) = b.last_local() {
                b.feed_local(DVec3::new(rows[0], p.y, p.z));
            }
        }
        b.feed_local(DVec3::new(rows[0], y_start, z));
        for (ri, &x) in rows.iter().enumerate() {
            if ri > 0 {
                let p = b.last_local().unwrap_or(DVec3::new(x, y_start, z));
                b.feed_local(DVec3::new(x, p.y, z));
            }
            let y_end = if at_lo { bnd } else { a };
            b.feed_local(DVec3::new(x, y_end, z));
            at_lo = !at_lo;
        }
    }
    if let Some(p) = b.last_local() {
        b.rapid_local(DVec3::new(p.x, p.y, z_clear));
    }
    b.notes.push(t!(
        "side_face.note",
        levels = levels.len(),
        rows = rows.len(),
        over = format!("{over:.2}"),
        depth = format!("{:.1}", z_top - z_lo)
    ));
    let name = format!("{} · {}", job.operation_kind.label(), job.feature.kind.label());
    b.finish(id, name)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rows_end_with_the_flank_on_the_face() {
        let r = row_offsets(3.0, 5.0, 4.0);
        assert_eq!(r.len(), 1);
        assert!((r[0] - 5.0).abs() < 1e-9);
        let r = row_offsets(10.0, 5.0, 4.0);
        assert_eq!(r.len(), 3);
        assert!((r[0] - (5.0 + 10.0 - 10.0 / 3.0)).abs() < 1e-9, "first row cuts at most ae");
        assert!((r[2] - 5.0).abs() < 1e-9);
    }

    #[test]
    fn levels_reach_the_stock_bottom_in_equal_steps() {
        let l = level_heights(25.0, -25.0, 2.0);
        assert_eq!(l.len(), 25);
        assert!((l[24] + 25.0).abs() < 1e-9);
        let l = level_heights(25.0, -25.0, 3.0);
        assert_eq!(l.len(), 17);
        assert!(l.windows(2).all(|w| w[0] - w[1] <= 3.0 + 1e-9));
    }
}

//! Abwickeln (4-axis simultaneous, accepted 2026-12-09): the job's wrapped
//! feature cut about the machine's rotary axis by [`crate::cam::wrap`].

use super::{ToolpathGenError, apply_entry_feed, clearance, stepdown, stepover, tool_radius};
use crate::cam::toolpath::{MotionType, SpindleState, Toolpath};
use crate::cam::toolpath_job::ToolpathJobSpec;
use crate::cam::wrap::{WrapCut, WrapError, mantle_toolpath, wrap_toolpath};

/// Sag of a chord against the true helix [mm] (well inside the export
/// path tolerance).
const CHORD_TOL_MM: f64 = 0.002;

pub(super) fn wrapping(job: &ToolpathJobSpec, id: crate::scene::object_id::ToolpathId) -> Result<Toolpath, ToolpathGenError> {
    let w = job.wrap.as_ref().ok_or_else(|| ToolpathGenError::InvalidContour(t!("wrap.no_axis").into()))?;
    let r = tool_radius(job);
    // Layers from the stock over the feature down (a round bar or a block
    // may stand over the part), rapids outside the whole stock.
    let safe = clearance(job);
    let cut = WrapCut {
        top_radius: w.layer_top(r),
        clear_radius: w.clear_radius(),
        tool_radius: r,
        stepover: stepover(job).min(1.6 * r),
        stepdown: stepdown(job),
        safe,
        feed: job.feed_rate.max(1.0),
        plunge_feed: job.feed_rate.max(1.0),
        ramp_slope: crate::cam::entry_calc::effective_entry_slope(job.entry.slope, &job.tool).0,
        chord_tol: CHORD_TOL_MM,
        phi_window: crate::cam::wrap::phi_window_of_limits(w.limits_deg),
    };
    let mantle = job.operation_kind == crate::cam::operations::OperationKind::MantleClearing;
    if mantle && cut.top_radius <= w.geom.floor_radius + 1e-6 {
        return Err(ToolpathGenError::InvalidContour(t!("mantle.no_stock").into()));
    }
    let path = if mantle { mantle_toolpath(w, &cut) } else { wrap_toolpath(&w.geom, &w.axis, &cut, w.material.as_ref()) };
    let mut pts = path.map_err(|e| {
        ToolpathGenError::InvalidContour(
            match e {
                WrapError::OtherAxis => t!("wrap.other_axis").to_string(),
                WrapError::ToolTooWide => t!("wrap.tool_too_wide").to_string(),
                WrapError::AxisTravel(deg) => t!("wrap.axis_travel", need = format!("{deg:.0}")),
                WrapError::InvalidGeometry => t!("toolpath_gen.err.invalid_geometry").to_string(),
            },
        )
    })?;
    let rpm = job.spindle_rpm.max(0.0);
    for p in &mut pts {
        p.spindle = SpindleState::Cw;
        p.spindle_rpm = Some(rpm);
        p.tool_number = job.tool.pocket;
        if p.motion == MotionType::Rapid {
            p.feed_rate = None;
        }
    }
    apply_entry_feed(&mut pts, job);
    if pts.len() < 2 {
        return Err(ToolpathGenError::EmptyPath);
    }
    let name = format!("{} · {}", job.operation_kind.label(), job.feature.kind.label());
    let mut tp = Toolpath::new(id, name, pts);
    tp.rotary = Some(w.axis);
    let top = cut.top_radius;
    let n = ((top - w.geom.floor_radius) / cut.stepdown - 1e-6).ceil().max(1.0) as usize;
    if mantle {
        tp.notes.push(t!(
            "mantle.note",
            levels = n,
            d = format!("{:.1}", 2.0 * w.geom.floor_radius),
            depth = format!("{:.2}", top - w.geom.floor_radius)
        ));
        return Ok(tp);
    }
    tp.notes.push(t!(
        "wrap.note",
        levels = n,
        d = format!("{:.1}", 2.0 * w.geom.outer_radius),
        depth = format!("{:.2}", top - w.geom.floor_radius)
    ));
    Ok(tp)
}

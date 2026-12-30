//! Rundum 3D (4-axis simultaneous, 2026-12-20): the job's triangles
//! machined all round about the machine's rotary axis by
//! [`crate::cam::rotary_mesh`].

use super::{ToolpathGenError, apply_entry_feed, clearance, stepdown, tool_radius};
use crate::cam::operations::RoughFinish;
use crate::cam::rotary_mesh::{MeshCut, RadialMap, mesh_toolpath};
use crate::cam::toolpath::{MotionType, SpindleState, Toolpath};
use crate::cam::toolpath_job::ToolpathJobSpec;
use crate::cam::turning::Cutter;
use crate::cam::wrap::{WrapCut, WrapError};

/// Sag of a chord against the true ring [mm].
pub const CHORD_TOL_MM: f64 = 0.01;
/// Ridge left between the finishing rings by default [mm].
pub const SCALLOP_MM: f64 = 0.02;
/// The map has at most this many cells (memory; finer on small parts).
const MAX_CELLS: f64 = 4.0e6;

/// Stretch of the tool's centre along the rotary axis `w` (its u): the
/// feature's band, off the jaws by the tool's radius `r`; a free end (no
/// jaws there) overrun by it, out to the stock's end.
fn u_range(w: &crate::cam::wrap::WrapJob, r: f64) -> Option<(f64, f64)> {
    let g = &w.geom;
    let s = g.axis_dir.dot(w.axis.dir).signum();
    let u0 = (g.axis_point - w.axis.point).dot(w.axis.dir);
    let us: Vec<f64> = g.rings.iter().flatten().map(|p| u0 + s * p.0).collect();
    let lo = us.iter().copied().fold(f64::INFINITY, f64::min);
    let hi = us.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    let free = g.mantle.map_or((false, false), |f| if s < 0.0 { (f.1, f.0) } else { f });
    let stock = w.stock_span.unwrap_or((lo, hi));
    let lo = if free.0 { lo.min(stock.0) - r } else { lo + r };
    let hi = if free.1 { hi.max(stock.1) + r } else { hi - r };
    (hi > lo).then_some((lo, hi))
}

/// What the path of a job is made with.
pub fn mesh_cut(job: &ToolpathJobSpec) -> Result<MeshCut, ToolpathGenError> {
    let w = job.wrap.as_ref().ok_or_else(|| ToolpathGenError::InvalidContour(t!("wrap.no_axis").into()))?;
    let cutter = Cutter::of(&job.tool).ok_or_else(|| ToolpathGenError::InvalidContour(t!("turning.tool", kind = job.tool.kind.label()).into()))?;
    let r = tool_radius(job);
    let finish = job.rough_finish == RoughFinish::Finish;
    let stepover = if job.stepover > 1e-6 {
        job.stepover
    } else if finish {
        // A ball's ridge of SCALLOP_MM between rings (flat ends: a third).
        if cutter.rc > 0.5 * cutter.r { (8.0 * cutter.rc * SCALLOP_MM).sqrt().min(r) } else { (2.0 / 3.0) * r }
    } else {
        1.2 * r
    };
    let u_range = u_range(w, r).ok_or_else(|| ToolpathGenError::InvalidContour(t!("strategy.round_mesh.no_stretch").into()))?;
    Ok(MeshCut {
        cutter,
        wrap: WrapCut {
            tool_radius: r,
            stepover,
            stepdown: stepdown(job),
            top_radius: w.clear_radius(),
            clear_radius: w.clear_radius(),
            safe: clearance(job),
            feed: job.feed_rate.max(1.0),
            plunge_feed: job.feed_rate.max(1.0),
            ramp_slope: crate::cam::entry_calc::effective_entry_slope(job.entry.slope, &job.tool).0,
            chord_tol: CHORD_TOL_MM,
            phi_window: crate::cam::wrap::phi_window_of_limits(w.limits_deg),
        },
        finish,
        allowance: if finish { 0.0 } else { job.floor_allowance.max(0.0) },
        u_range,
    })
}

/// The radial map of the job's triangles about its axis.
pub fn job_map(job: &ToolpathJobSpec) -> Result<RadialMap, ToolpathGenError> {
    let w = job.wrap.as_ref().ok_or_else(|| ToolpathGenError::InvalidContour(t!("wrap.no_axis").into()))?;
    let tris = job.relief.as_ref().ok_or_else(|| ToolpathGenError::InvalidContour(t!("round_mesh.no_mesh").into()))?;
    let (mut lo, mut hi, mut top) = (f64::INFINITY, f64::NEG_INFINITY, 0.0f64);
    for p in tris.iter().flatten() {
        let (u, _, r) = w.axis.cylindrical(*p);
        (lo, hi, top) = (lo.min(u), hi.max(u), top.max(r));
    }
    let area = (hi - lo).max(1.0) * std::f64::consts::TAU * top.max(1.0);
    let cell = (area / MAX_CELLS).sqrt().max(0.1);
    RadialMap::from_triangles(tris, &w.axis, cell).ok_or_else(|| ToolpathGenError::InvalidContour(t!("round_mesh.no_mesh").into()))
}

pub(super) fn rotary_mesh(job: &ToolpathJobSpec, id: crate::scene::object_id::ToolpathId) -> Result<Toolpath, ToolpathGenError> {
    let w = job.wrap.as_ref().ok_or_else(|| ToolpathGenError::InvalidContour(t!("wrap.no_axis").into()))?;
    let cut = mesh_cut(job)?;
    let map = job_map(job)?;
    let err = |e: WrapError| {
        ToolpathGenError::InvalidContour(match e {
            WrapError::OtherAxis => t!("wrap.other_axis").to_string(),
            WrapError::ToolTooWide => t!("round_mesh.too_wide").to_string(),
            WrapError::AxisTravel(_) => t!("round_mesh.axis_travel").to_string(),
            WrapError::InJaws => t!("tube_end.in_jaws").to_string(),
            WrapError::InvalidGeometry => t!("strategy.round_mesh.no_stretch").to_string(),
        })
    };
    let floor = |u: f64| w.room.as_ref().map_or(0.0, |o| crate::cam::holder_room::lowest_tip(o, &job.tool, u));
    let path = mesh_toolpath(&map, &w.axis, &cut, w.clear_radius(), &floor).map_err(err)?;
    let (mut pts, levels) = (path.points, path.levels);
    if pts.len() < 2 {
        return Err(ToolpathGenError::EmptyPath);
    }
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
    let name = format!("{} · {}", job.operation_kind.label(), job.feature.kind.label());
    let mut tp = Toolpath::new(id, name, pts);
    tp.rotary = Some(w.axis);
    tp.notes.push(if cut.finish {
        t!("round_mesh.note_finish", d = format!("{:.1}", job.tool.diameter), step = format!("{:.2}", cut.wrap.stepover))
    } else {
        t!("round_mesh.note_rough", levels = levels, allowance = format!("{:.2}", cut.allowance), step = format!("{:.1}", cut.wrap.stepover))
    });
    if path.held_off > 0.01 {
        tp.notes.push(t!("round_mesh.note_held_off", mm = format!("{:.1}", path.held_off)));
    }
    Ok(tp)
}

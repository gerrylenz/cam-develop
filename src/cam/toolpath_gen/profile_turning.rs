//! Profil drehfräsen (4-axis simultaneous, accepted 2026-12-10): the job's
//! turned profile cut about the machine's rotary axis by
//! [`crate::cam::turning`].

use super::{ToolpathGenError, apply_entry_feed, clearance, stepdown, tool_radius};
use crate::cam::operations::RoughFinish;
use crate::cam::toolpath::{MotionType, SpindleState, Toolpath};
use crate::cam::toolpath_job::ToolpathJobSpec;
use crate::cam::turning::{Cutter, Field, TurnCut, turning_toolpath};
use crate::cam::wrap::{WrapCut, WrapError};

/// Sag of a chord against the true ring [mm].
pub const CHORD_TOL_MM: f64 = 0.01;

/// What the path of a job is made with (also for its check).
pub fn turn_cut(job: &ToolpathJobSpec) -> Result<TurnCut, ToolpathGenError> {
    let w = job.wrap.as_ref().ok_or_else(|| ToolpathGenError::InvalidContour(t!("wrap.no_axis").into()))?;
    let cutter = Cutter::of(&job.tool).ok_or_else(|| ToolpathGenError::InvalidContour(t!("turning.tool", kind = job.tool.kind.label()).into()))?;
    let r = tool_radius(job);
    let finish = job.rough_finish == RoughFinish::Finish;
    let stepover = if !finish && job.stepover > 1e-6 { job.stepover } else { 1.2 * r };
    Ok(TurnCut {
        cutter,
        wrap: WrapCut {
            tool_radius: r,
            stepover,
            stepdown: stepdown(job),
            top_radius: w.layer_top(r),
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
        ring_step: if finish { job.stepover.max(0.0) } else { 0.0 },
    })
}

pub(super) fn profile_turning(job: &ToolpathJobSpec, id: crate::scene::object_id::ToolpathId) -> Result<Toolpath, ToolpathGenError> {
    let w = job.wrap.as_ref().ok_or_else(|| ToolpathGenError::InvalidContour(t!("wrap.no_axis").into()))?;
    let cut = turn_cut(job)?;
    let err = |e: WrapError| {
        ToolpathGenError::InvalidContour(match e {
            WrapError::OtherAxis => t!("wrap.other_axis").to_string(),
            WrapError::ToolTooWide => t!("turning.too_wide").to_string(),
            WrapError::AxisTravel(_) => t!("turning.axis_travel").to_string(),
            WrapError::InJaws => t!("tube_end.in_jaws").to_string(),
            WrapError::InvalidGeometry => t!("strategy.turning.no_profile").to_string(),
        })
    };
    let mut field = Field::new(w).map_err(err)?;
    let (mut pts, levels) = turning_toolpath(w, &cut, &mut field).map_err(err)?;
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
    let (lo, hi) = w.geom.profile.as_ref().map_or((0.0, 0.0), |p| p.min_max());
    tp.notes.push(if cut.finish {
        t!("turning.note_finish", d = format!("{:.1}", job.tool.diameter), levels = levels)
    } else {
        t!(
            "turning.note_rough",
            levels = levels,
            allowance = format!("{:.2}", cut.allowance),
            from = format!("{:.1}", 2.0 * lo),
            to = format!("{:.1}", 2.0 * hi)
        )
    });
    Ok(tp)
}

/// The path's rules ([`crate::cam::turning::check_turned_path`]) against
/// the material of `w` (its [`crate::cam::wrap::WrapJob::turned`] included).
pub fn check(w: &crate::cam::wrap::WrapJob, tool: &crate::cam::tool::CuttingToolSpec, finish: bool, stepdown: f64, slope: f64, tp: &Toolpath) -> Option<String> {
    let Some(c) = Cutter::of(tool) else {
        return Some(t!("turning.tool", kind = tool.kind.label()).into());
    };
    match Field::new(w) {
        Ok(mut f) => crate::cam::turning::check_turned_path(tp, c, stepdown, slope, finish, &mut f),
        Err(_) => Some(t!("strategy.turning.no_profile").into()),
    }
}

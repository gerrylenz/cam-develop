//! Abwickeln (4-axis simultaneous, accepted 2026-12-09): the job's wrapped
//! feature cut about the machine's rotary axis by [`crate::cam::wrap`].

use crate::geometry::portable::PlaneLength;
use super::{ToolpathGenError, apply_entry_feed, clearance, stepdown, stepover, tool_radius};
use crate::cam::toolpath::{MotionType, SpindleState, Toolpath};
use crate::cam::toolpath_job::ToolpathJobSpec;
use crate::cam::wrap::{WrapCut, WrapError, mantle_toolpath, wrap_toolpath};

/// Sag of a chord against the true helix [mm] (well inside the export
/// path tolerance).
const CHORD_TOL_MM: f64 = 0.002;

pub(super) fn wrapping(job: &ToolpathJobSpec, id: crate::scene::object_id::ToolpathId) -> Result<Toolpath, ToolpathGenError> {
    let w = job.wrap.as_ref().ok_or_else(|| ToolpathGenError::InvalidContour(t!("wrap.no_axis").into()))?;
    let cut = wrap_cut(job, w);
    let mantle = job.operation_kind == crate::cam::operations::OperationKind::MantleClearing;
    if mantle && cut.top_radius <= w.geom.floor_radius + 1e-6 {
        return Err(ToolpathGenError::InvalidContour(t!("mantle.no_stock").into()));
    }
    if job.operation_kind == crate::cam::operations::OperationKind::WrappedVCarving {
        return wrapped_vcarving(job, id, w, cut);
    }
    if job.operation_kind == crate::cam::operations::OperationKind::WrappedEngraving {
        return wrapped_engraving(job, id, w, cut);
    }
    let path = if mantle { mantle_toolpath(w, &cut) } else { wrap_toolpath(&w.geom, &w.axis, &cut, w.material.as_ref()) };
    let pts = path.map_err(wrap_error)?;
    let mut tp = finish(job, id, w, pts)?;
    let top = cut.top_radius;
    let n = ((top - w.geom.floor_radius) / cut.stepdown - 1e-6).ceil().max(1.0) as usize;
    if mantle {
        tp.mantle = crate::cam::mantle::MantleStretch::of(&w.geom, &w.axis);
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

/// The cutting data of the job about its axis.
fn wrap_cut(job: &ToolpathJobSpec, w: &crate::cam::wrap::WrapJob) -> WrapCut {
    let r = tool_radius(job);
    // Layers from the stock over the feature down (a round bar or a block
    // may stand over the part), rapids outside the whole stock.
    let safe = clearance(job);
    WrapCut {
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
    }
}

fn wrap_error(e: WrapError) -> ToolpathGenError {
    ToolpathGenError::InvalidContour(match e {
        WrapError::OtherAxis => t!("wrap.other_axis").to_string(),
        WrapError::ToolTooWide => t!("wrap.tool_too_wide").to_string(),
        WrapError::AxisTravel(deg) => t!("wrap.axis_travel", need = format!("{deg:.0}")),
        WrapError::InJaws => t!("tube_end.in_jaws").to_string(),
        WrapError::InvalidGeometry => t!("toolpath_gen.err.invalid_geometry").to_string(),
    })
}

/// Radius of the lowest cut an operation of `kind`, `depth` deep, may make on
/// the wrapped feature `w`: its floor, for an engraving wanted deeper that.
fn wrapped_floor(kind: crate::cam::operations::OperationKind, depth: f64, w: &crate::cam::wrap::WrapJob) -> f64 {
    use crate::cam::operations::OperationKind as K;
    let (outer, floor) = (w.geom.outer_radius, w.geom.floor_radius);
    match kind {
        K::WrappedEngraving | K::WrappedVCarving => floor.min(outer - crate::cam::tool_anyway::vcarve_wanted(depth, outer - floor)),
        _ => floor,
    }
}

/// [`wrapped_floor`] for the path `tp` of `tool`; Rohrende fräsen: below the
/// inner wall as far as the cutter asks, its flank checked against the part
/// first (`Err`: it takes the part).
pub(crate) fn wrapped_floor_for(
    kind: crate::cam::operations::OperationKind,
    depth: f64,
    w: &crate::cam::wrap::WrapJob,
    tool: &crate::cam::tool::CuttingToolSpec,
    tp: &Toolpath,
) -> Result<f64, String> {
    if kind != crate::cam::operations::OperationKind::TubeEnd {
        return Ok(wrapped_floor(kind, depth, w));
    }
    let plan = crate::cam::tube_end::TubePlan::new(w, (tool.diameter * 0.5).max(0.1)).map_err(|e| wrap_error(e).to_string())?;
    match crate::cam::tube_end::check_tube_end(tp, w, &plan) {
        Some(why) => Err(why),
        None => Ok(plan.floor),
    }
}

/// Rohrende fräsen: [`crate::cam::tube_end`].
pub(super) fn tube_end(job: &ToolpathJobSpec, id: crate::scene::object_id::ToolpathId) -> Result<Toolpath, ToolpathGenError> {
    use crate::cam::tube_end as te;
    let w = job.wrap.as_ref().ok_or_else(|| ToolpathGenError::InvalidContour(t!("wrap.no_axis").into()))?;
    let cut = wrap_cut(job, w);
    let plan = te::TubePlan::new(w, cut.tool_radius).map_err(wrap_error)?;
    let pts = te::tube_end_toolpath(w, &cut, &plan).map_err(wrap_error)?;
    let mut tp = finish(job, id, w, pts)?;
    let top = cut.top_radius.max(w.geom.outer_radius);
    tp.notes.push(t!("tube_end.note", levels = te::levels(top, w.geom.outer_radius, plan.floor, cut.stepdown).len() - 1, depth = format!("{:.2}", top - plan.floor)));
    let over = top - w.geom.outer_radius;
    if over > 0.5 {
        tp.notes.push(t!("tube_end.stock_over", over = format!("{over:.1}")));
    }
    if plan.left.0.max(plan.left.1) > 0.02 {
        tp.notes.push(t!("tube_end.stays", outside = format!("{:.2}", plan.left.0), inside = format!("{:.2}", plan.left.1)));
    }
    tp.notes.push(t!("tube_end.scrap").into());
    let wall = w.geom.tube_end.last().map_or(0.0, |e| e.radius) - w.geom.tube_end.first().map_or(0.0, |e| e.radius);
    if wall < te::THIN_WALL_MM {
        tp.notes.push(t!("tube_end.thin", wall = format!("{wall:.1}")));
    }
    Ok(tp)
}

/// The depth wanted of an engraving round a bar and how much of it is below
/// the model's floor. Err: it reaches the bar's middle (`r`: how near to it
/// the tool may come).
fn engraving_depth(job: &ToolpathJobSpec, w: &crate::cam::wrap::WrapJob, r: f64) -> Result<(f64, f64), ToolpathGenError> {
    let model = w.geom.outer_radius - w.geom.floor_radius;
    let wanted = crate::cam::tool_anyway::vcarve_wanted(job.depth, model);
    let most = w.geom.outer_radius - r;
    if wanted > model + 1e-6 && wanted >= most - 1e-3 {
        return Err(ToolpathGenError::InvalidContour(t!("wrap.engrave_middle", depth = format!("{wanted:.2}"), most = format!("{:.2}", most.max(0.0)))));
    }
    Ok((wanted, (wanted - model).max(0.0)))
}

/// V-Carving abgewickelt: the cone and depth as the flat V-Carving takes
/// them (the feature's depth is its mantle down to the floor; the
/// operation's counts, also a deeper one).
fn wrapped_vcarving(
    job: &ToolpathJobSpec,
    id: crate::scene::object_id::ToolpathId,
    w: &crate::cam::wrap::WrapJob,
    cut: WrapCut,
) -> Result<Toolpath, ToolpathGenError> {
    use super::vcarve::RIDGE_MM;
    let Some((tr, k)) = job.tool.engraving_cone().filter(|c| c.1 > 1e-6) else {
        return Err(ToolpathGenError::InvalidContour(t!("vcarve.need_cone", tool = job.tool.name)));
    };
    let (cone, narrow) = cone_in_groove(job, w, tr, k);
    let (wanted, deeper) = engraving_depth(job, w, tr)?;
    let by_tool = ((0.5 * job.tool.diameter - tr) / k).max(0.0);
    let max_depth = wanted.min(by_tool);
    if max_depth < 1e-3 {
        return Err(ToolpathGenError::InvalidGeometry);
    }
    let mut so = 2.0 * tr + 2.0 * k * RIDGE_MM;
    if job.stepover > 1e-6 {
        so = so.min(job.stepover);
    }
    // The mantle cut all round before: hop between the pieces just over it.
    let hop = w.cleared.map(|_| cut.top_radius + cut.safe.clamp(1.0, 2.0));
    let (mut pts, deepest) = crate::cam::wrap::wrap_vcarve_toolpath(&w.geom, &w.axis, &cut, cone, max_depth, so.max(0.02), hop).map_err(wrap_error)?;
    // Lettering read from a mesh: its outlines do not see a ridge the
    // mesh keeps inside a groove (two strokes meeting with a gap narrower
    // than its raster): no cut deeper than the cone may go on the mesh.
    if job.relief.is_some() {
        let map = super::rotary_mesh::job_map(job)?;
        keep_cone_on_mesh(&mut pts, &map, &w.axis, cone, 0.5 * job.tool.diameter, w.geom.outer_radius, deeper);
    }
    let mut tp = finish(job, id, w, pts)?;
    if by_tool < wanted - 1e-6 {
        tp.notes.push(t!("vcarve.tool_limits", depth = format!("{by_tool:.2}"), want = format!("{wanted:.2}")));
    }
    tp.notes.extend(narrow);
    tp.notes.push(t!("wrap.vcarve_note", d = format!("{:.1}", 2.0 * w.geom.outer_radius), depth = format!("{deepest:.2}")));
    tp.notes.extend(through_wall(w, deepest));
    Ok(tp)
}

/// A warning when an engraving `depth` deep goes through the wall of the tube
/// the stock is.
fn through_wall(w: &crate::cam::wrap::WrapJob, depth: f64) -> Option<String> {
    let wall = w.geom.outer_radius - w.bore;
    (w.bore > 0.0 && depth > wall - 1e-3).then(|| t!("wrap.engrave_through", depth = format!("{depth:.2}"), wall = format!("{:.2}", wall.max(0.0))))
}

/// The cone a pointed tool is planned with in a groove of `w`: its own, in a
/// V groove from a STEP part that is wider than the tool that of the groove
/// (the tool stands inside it): with its own it would go below the groove's
/// bottom. (Lettering read from a mesh is held on the mesh instead.) The
/// second value: a note that material stays beside the line.
fn cone_in_groove(job: &ToolpathJobSpec, w: &crate::cam::wrap::WrapJob, tr: f64, k: f64) -> (super::vcarve::VCone, Option<String>) {
    let groove = w.geom.flank_deg.filter(|_| w.geom.flanks && job.relief.is_none()).map_or(0.0, |a| (0.5 * a).to_radians().tan());
    let cone = super::vcarve::VCone { tr, k: k.max(groove) };
    let angle = |k: f64| format!("{:.0}", 2.0 * k.atan().to_degrees());
    // (The angle read from the part is a degree or two off.)
    let narrower = groove.atan().to_degrees() - k.atan().to_degrees() > 2.5;
    (cone, narrower.then(|| t!("wrap.vcarve_narrow", tool = angle(k), groove = angle(groove)).into()))
}

/// Gravieren abgewickelt: once along the centre lines at the operation's
/// depth ([`crate::cam::engraving_tool::wrapped_plan`]). A tool that does not
/// fit, wanted all the same: at the full depth where the line is at least as
/// far from the outline as [`crate::cam::wrap::anyway_line`] asks.
fn wrapped_engraving(
    job: &ToolpathJobSpec,
    id: crate::scene::object_id::ToolpathId,
    w: &crate::cam::wrap::WrapJob,
    cut: WrapCut,
) -> Result<Toolpath, ToolpathGenError> {
    use crate::cam::engraving_tool::{WrappedPlan, wrapped_plan_for};
    let g = &w.geom;
    let near = job.tool.engraving_cone().filter(|c| c.1 > 1e-6 && job.tool_anyway.is_none()).map_or(cut.tool_radius, |c| c.0);
    let (want, deeper) = engraving_depth(job, w, near)?;
    let plan = match job.tool_anyway {
        Some(c) => WrappedPlan::Line { depth: c.depth, line: crate::cam::wrap::anyway_line(g, c.groove) },
        None => wrapped_plan_for(&job.tool, g, job.feature.follow_lines, want).map_err(ToolpathGenError::InvalidContour)?,
    };
    let (pts, deepest) = match plan {
        WrappedPlan::Point { depth, tip, tan } => {
            let (cone, _) = cone_in_groove(job, w, tip, tan);
            let hop = w.cleared.map(|_| cut.top_radius + cut.safe.clamp(1.0, 2.0));
            let (mut pts, deepest) = crate::cam::wrap::wrap_point_toolpath(g, &w.axis, &cut, cone, depth, None, hop).map_err(wrap_error)?;
            if job.relief.is_some() {
                let map = super::rotary_mesh::job_map(job)?;
                keep_cone_on_mesh(&mut pts, &map, &w.axis, cone, 0.5 * job.tool.diameter, g.outer_radius, deeper);
            }
            (pts, deepest)
        }
        WrappedPlan::Line { depth, line } => {
            let pts = crate::cam::wrap::wrap_line_toolpath(g, &w.axis, &cut, line, depth, w.material.as_ref(), job.feature.follow_lines).map_err(wrap_error)?;
            (pts, depth)
        }
    };
    let mut tp = finish(job, id, w, pts)?;
    tp.notes.push(t!("wrap.engrave_note", d = format!("{:.1}", 2.0 * g.outer_radius), depth = format!("{deepest:.2}")));
    tp.notes.extend(through_wall(w, deepest));
    // One groove clears nothing beside it.
    let over = cut.top_radius - g.outer_radius;
    if over > 0.05 {
        tp.notes.push(t!("wrap.engrave_stock", over = format!("{over:.2}")));
    }
    Ok(tp)
}

/// Lift what [`wrapped_vcarving`] cuts below the mantle to where the cone
/// (tip radius `cone.tr`, radius `r` at its top) rests on the part's map,
/// within the map's half cell (its cells stand that much over the surface
/// and are taken that much nearer laterally). Between two points of a feed
/// move the same every [`ON_MESH_STEP_MM`]: points are put in where the
/// straight move would go too deep. `deeper`: so much below the map the
/// engraving is wanted.
fn keep_cone_on_mesh(
    pts: &mut Vec<crate::cam::toolpath::ToolpathPoint>,
    map: &crate::cam::rotary_mesh::RadialMap,
    axis: &crate::cam::wrap::WrapAxis,
    cone: super::vcarve::VCone,
    r: f64,
    outer: f64,
    deeper: f64,
) {
    let (_, du, _, _, _) = map.cells();
    let slack = map.raised_by() + 0.5 * du / cone.k.max(1e-6);
    // The radius to lift to, where one is needed.
    let lift = |u: f64, phi: f64, rho: f64| -> Option<f64> {
        if rho >= outer {
            return None;
        }
        let flank = map.cone_tip(u, phi, cone.tr, cone.k, r).map(|t| t - slack);
        // Under the flat of the tip a cell taken too near changes no height:
        // only the map's own raise comes off there.
        // (None on a tip as fine as a cell.)
        let flat = Some(cone.tr - 0.5 * du).filter(|f| *f > 0.0).and_then(|f| map.cone_tip(u, phi, r, cone.k, f)).map(|t| t - map.raised_by());
        flank.into_iter().chain(flat).reduce(f64::max).map(|t| t.min(outer) - deeper).filter(|low| rho < *low)
    };
    let tau = std::f64::consts::TAU;
    let mut out: Vec<crate::cam::toolpath::ToolpathPoint> = Vec::with_capacity(pts.len());
    // The point before as planned (the moves are judged as planned).
    let mut before: Option<((f64, f64, f64), Option<f64>)> = None;
    for p in pts.iter() {
        let c = axis.cylindrical(p.position);
        if p.motion != MotionType::Rapid {
            if let Some((a, deg)) = before {
                let dphi = (c.1 - a.1 + 0.5 * tau).rem_euclid(tau) - 0.5 * tau;
                let n = ((c.0 - a.0).plane_len(dphi * outer) / ON_MESH_STEP_MM).ceil().max(1.0) as usize;
                let at = |k: usize| {
                    let t = k as f64 / n as f64;
                    (a.0 + t * (c.0 - a.0), a.1 + t * dphi, a.2 + t * (c.2 - a.2), t)
                };
                let lifts: Vec<Option<f64>> = (0..=n).map(at).map(|q| lift(q.0, q.1, q.2)).collect();
                for k in 1..n {
                    // Lifted, or beside a lifted one (the move as planned up to there).
                    if lifts[k - 1].is_none() && lifts[k].is_none() && lifts[k + 1].is_none() {
                        continue;
                    }
                    let (u, phi, rho, t) = at(k);
                    let mut q = p.clone();
                    q.position = axis.point_at(u, phi, lifts[k].unwrap_or(rho));
                    q.rotary_deg = match (deg, p.rotary_deg) {
                        (Some(x), Some(y)) => Some(x + t * (y - x)),
                        (_, y) => y,
                    };
                    out.push(q);
                }
            }
        }
        let mut q = p.clone();
        if p.motion != MotionType::Rapid {
            if let Some(low) = lift(c.0, c.1, c.2) {
                q.position = axis.point_at(c.0, c.1, low);
            }
        }
        out.push(q);
        before = Some((c, p.rotary_deg));
    }
    *pts = out;
}

/// Pitch at which a feed move is held against the mesh [mm].
const ON_MESH_STEP_MM: f64 = 0.1;

/// Spindle, tool and entry feed on the points; the path about the axis.
fn finish(
    job: &ToolpathJobSpec,
    id: crate::scene::object_id::ToolpathId,
    w: &crate::cam::wrap::WrapJob,
    mut pts: Vec<crate::cam::toolpath::ToolpathPoint>,
) -> Result<Toolpath, ToolpathGenError> {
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
    Ok(tp)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cam::rotary_mesh::RadialMap;
    use crate::cam::rotary_mesh::tests::{axis, bar, v_groove};
    use crate::cam::toolpath::ToolpathPoint;

    /// Two V strokes meeting with a gap narrower than the mesh's raster
    /// leave a ridge below the mantle in the groove (2026-12-20): a cut
    /// the outline put deep there is lifted onto the ridge, one where the
    /// groove is as deep stays.
    #[test]
    fn a_ridge_left_in_a_groove_lifts_the_cone() {
        let ridge = |x: f64, th: f64| {
            let r = v_groove(x, th);
            let s = 10.0 * ((th + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU) - std::f64::consts::PI);
            if (14.0..16.0).contains(&x) { r.max(9.7 - s.abs()) } else { r }
        };
        let map = RadialMap::from_triangles(&bar(30.0, 720, 301, ridge), &axis(), 0.1).unwrap();
        let ax = axis();
        let g = ax.cylindrical(glam::DVec3::new(15.0, 10.0, 0.0)).1;
        let mut pts = vec![
            ToolpathPoint::xyz(ax.point_at(15.0, g, 9.1), MotionType::Feed),
            ToolpathPoint::xyz(ax.point_at(10.0, g, 9.1), MotionType::Feed),
            ToolpathPoint::xyz(ax.point_at(15.0, g, 12.0), MotionType::Rapid),
        ];
        let before = pts.clone();
        keep_cone_on_mesh(&mut pts, &map, &ax, super::super::vcarve::VCone { tr: 0.0, k: 1.0 }, 2.0, 10.0, 0.0);
        let rho = |p: &ToolpathPoint| ax.cylindrical(p.position).2;
        assert!(rho(&pts[0]) > 9.6 && rho(&pts[0]) < 9.75, "{}", rho(&pts[0]));
        let n = pts.len();
        assert_eq!(pts[n - 2].position, before[1].position);
        assert_eq!(pts[n - 1].position, before[2].position);
        // A straight move over the ridge, both ends beside it: lifted on
        // its way, as planned up to there.
        let at = |x: f64| ToolpathPoint::xyz(ax.point_at(x, g, 9.1), MotionType::Feed);
        let mut pts = vec![at(12.0), at(18.0)];
        keep_cone_on_mesh(&mut pts, &map, &ax, super::super::vcarve::VCone { tr: 0.0, k: 1.0 }, 2.0, 10.0, 0.0);
        let cyl: Vec<(f64, f64, f64)> = pts.iter().map(|p| ax.cylindrical(p.position)).collect();
        assert!((cyl[0].2 - 9.1).abs() < 1e-9 && (cyl[cyl.len() - 1].2 - 9.1).abs() < 1e-9);
        assert!(cyl.iter().filter(|c| (14.2..15.8).contains(&c.0)).count() > 10, "{}", cyl.len());
        assert!(cyl.iter().filter(|c| (14.2..15.8).contains(&c.0)).all(|c| c.2 > 9.6), "{cyl:?}");
        assert!(cyl.iter().filter(|c| c.0 < 12.9 || c.0 > 17.1).all(|c| (c.2 - 9.1).abs() < 1e-9), "{cyl:?}");
    }

    /// 2026-12-28 (reported: lettering refused with a larger chamfer mill,
    /// 0.07 mm into the part): a narrow ridge under the flat of the tip holds
    /// it at its own height, not up to the map's lateral slack below it.
    #[test]
    fn a_ridge_under_the_flat_of_the_tip_is_not_cut() {
        // A groove 3 wide, 1 deep; along its middle a ridge 0.3 wide, 0.5 high.
        let shape = |_: f64, th: f64| {
            let s = 10.0 * ((th + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU) - std::f64::consts::PI).abs();
            if s < 0.15 { 9.5 } else if s < 1.5 { 9.0 } else { 10.0 }
        };
        let map = RadialMap::from_triangles(&bar(30.0, 1440, 301, shape), &axis(), 0.1).unwrap();
        let ax = axis();
        let g = ax.cylindrical(glam::DVec3::new(15.0, 10.0, 0.0)).1;
        for tr in [0.15, 0.25, 0.3] {
            let mut pts = vec![ToolpathPoint::xyz(ax.point_at(15.0, g, 9.1), MotionType::Feed)];
            keep_cone_on_mesh(&mut pts, &map, &ax, super::super::vcarve::VCone { tr, k: 1.0 }, 4.0, 10.0, 0.0);
            let rho = ax.cylindrical(pts[0].position).2;
            assert!(rho > 9.49 && rho < 9.56, "tip {tr}: {rho}");
        }
    }
}

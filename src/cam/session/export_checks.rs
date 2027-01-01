//! Checks before a path or program is released: simultaneous motion, the part check, the roles of the bodies, the motion safety, collision scans.

use super::*;

impl CamSession {
    /// Real tool axis of a path: its operation, else the frame it was generated
    /// in, else +Z (imported / hand-placed path).
    pub(super) fn axis_of_path(&self, engine: Option<&CamEngine>, id: ToolpathId) -> DVec3 {
        let op = engine.and_then(|e| e.operations.iter().find(|o| o.toolpath_id == Some(id)));
        let axis = op
            .map(|o| o.approach)
            .or_else(|| self.toolpath_frames.get(&id).map(|f| f.z))
            .unwrap_or(DVec3::Z);
        axis.normalize_or_zero()
    }

    /// Live check of one position of a 4-axis simultaneous path: fixtures in
    /// the part frame (they turn with the part), table and work envelope on
    /// the machine, the part turned by the angle of this position. Rapids in
    /// the material are checked on the whole path (`wrap::check_wrapped_path`)
    /// and at export against the rest volume; the height field cannot hold
    /// this material.
    #[allow(clippy::too_many_arguments)]
    pub(super) fn simultaneous_hit(
        &self,
        engine: Option<&CamEngine>,
        scene: &Scene,
        pose: &ToolPose,
        fixtures: &[crate::cam::collision::FixtureShape],
        radius: f64,
        flute: f64,
        holder: &[crate::cam::collision::HolderStep],
    ) -> Option<CollisionHit> {
        use crate::cam::machine_kinematics::{MachinePlacement, RotaryConfig, RotaryPosition};
        let check = |p: &ToolPose, table: Option<&Aabb>, fix: &[crate::cam::collision::FixtureShape], env: Option<&Aabb>| {
            check_tip_full_with_tool_ex(p, None, None, table, fix, radius, flute, holder, None, DVec3::ZERO, env)
        };
        if let Some(hit) = check(pose, None, fixtures, None) {
            return Some(hit);
        }
        let engine = engine?;
        let RotaryConfig::Configured(a) = engine.machine_kinematics.rotary else {
            return None;
        };
        let base = engine.wcs.frame(crate::cam::wcs::WcsSlot::G54);
        let turn = pose.rotary_deg.map(|angle_deg| RotaryPosition { axis: a.name, angle_deg });
        let placement = MachinePlacement::of(turn, &engine.machine_kinematics, base);
        let mut on_machine = *pose;
        on_machine.position = placement.to_machine(pose.position)?;
        on_machine.axis = (base.orientation * DVec3::Z).normalize();
        let table = self.checked_table_object().and_then(|id| world_aabb_of(scene, id));
        let mut hit = check(&on_machine, table.as_ref(), &[], self.work_envelope_active())?;
        // Drawn with the part.
        hit.zone = machine_box_in_part(&placement, hit.zone)?;
        Some(hit)
    }

    /// The mesh calculations take of the scene object `id` (its coordinates):
    /// the calculation mesh of its body ([`crate::cad::calc_mesh`]), else — no
    /// body of the model — its scene mesh. `Ok(None)`: it has none; `Err`: its
    /// B-Rep cannot be meshed.
    pub(crate) fn body_mesh(&self, scene: &Scene, id: CadObjectId) -> Result<Option<std::sync::Arc<crate::cad::calc_mesh::CalcMesh>>, String> {
        let Some((o, shown)) = scene.get(id).and_then(|o| Some((o, scene.render_meshes.get(&o.mesh_id?)?))) else { return Ok(None) };
        // (A face of a body drawn on its own is no body.)
        if let Some(b) = o.cad_body_id.filter(|_| shown.cad_face_id.is_none()) {
            if let Some(m) = self.part_compare.mesh(b)? {
                return Ok(Some(m));
            }
        }
        Ok(Some(std::sync::Arc::new(crate::cad::calc_mesh::CalcMesh { vertices: shown.vertices.clone(), indices: shown.indices.clone(), faces: Vec::new(), sheets: Vec::new() })))
    }

    /// How far the bodies reach out from the rotary axis (part frame) [mm];
    /// `None` when the stock stands out of them across the axis.
    pub(super) fn part_circle(&self, scene: &Scene, ax: &crate::cam::wrap::WrapAxis) -> Option<f64> {
        let bodies = || scene.objects.iter().filter(|o| o.cad_body_id.is_some() && o.is_part());
        let mut reach: Option<f64> = None;
        for o in bodies() {
            let w = scene.world_matrix(o.id)?;
            for v in &self.body_mesh(scene, o.id).ok()??.vertices {
                let d = w.transform_point3(*v) - ax.point;
                reach = Some(reach.unwrap_or(0.0).max((d - ax.dir * d.dot(ax.dir)).length()));
            }
        }
        if let Some(stock) = self.stock.as_ref().map(|s| s.aabb) {
            let part = Self::union_cad_aabb(scene, &bodies().map(|o| o.id).collect::<Vec<_>>())?;
            let over = (part.min - stock.min).max(stock.max - part.max);
            // Along the axis it may be longer (clamped, cut off).
            let across = DVec3::ONE - ax.dir.abs().round();
            if (over * across).max_element() > 0.05 {
                return None;
            }
        }
        reach
    }

    /// [`Self::simultaneous_hit`] along the whole path. `part`: the box a
    /// rapid keeps out of and, about the rotary axis, the circle beyond
    /// which the part is nowhere.
    #[allow(clippy::too_many_arguments)]
    pub(super) fn scan_simultaneous(
        &self,
        engine: Option<&CamEngine>,
        scene: &Scene,
        path: &Toolpath,
        fixtures: &[crate::cam::collision::FixtureShape],
        radius: f64,
        flute: f64,
        holder: &[crate::cam::collision::HolderStep],
        part: Option<(Aabb, Option<(crate::cam::wrap::WrapAxis, f64)>)>,
    ) -> PathCollisionReport {
        const SAMPLES: usize = 512;
        let mut hits = Vec::new();
        let mut last = None;
        for i in 0..SAMPLES {
            let progress = i as f64 / (SAMPLES - 1) as f64;
            let Some(pose) = crate::cam::playback::sample_at_progress(path, progress) else {
                continue;
            };
            let hit = self
                .simultaneous_hit(engine, scene, &pose, fixtures, radius, flute, holder)
                .or_else(|| {
                    let (bb, circle) = part.as_ref()?;
                    // The whole torch beyond the circle: a round tube does
                    // not fill the corners of its box.
                    let up = pose.axis.try_normalize().unwrap_or(DVec3::Z);
                    if circle.is_some_and(|(ax, r)| (pose.position - ax.point).dot(up) > r + 0.1) {
                        return None;
                    }
                    rapid_into_part(path, &pose, bb, radius, flute, holder)
                });
            let kind = hit.map(|h| h.kind);
            if let Some(h) = hit.filter(|_| kind != last) {
                hits.push(crate::cam::path_check::PathCollisionEvent {
                    progress,
                    kind: h.kind,
                    holder_involved: h.holder_involved,
                    position: pose.position,
                    segment_index: Some(pose.segment_index),
                });
            }
            last = kind;
        }
        PathCollisionReport { samples: SAMPLES, hits, beside_stock: 0 }
    }

    /// Work envelope and table for a 4-axis simultaneous path: each point
    /// turned by its angle about the rotary axis (centre known), the tool
    /// vertical there. The plate does not apply (the part turns over it).
    pub(super) fn simultaneous_machine_checks(&self, engine: &CamEngine, path: &Toolpath, tool: &CuttingToolSpec) -> Result<(), String> {
        use crate::cam::collision as c;
        use crate::cam::machine_kinematics::{MachinePlacement, RotaryConfig, RotaryPosition};
        let kin = &engine.machine_kinematics;
        let RotaryConfig::Configured(a) = kin.rotary else {
            return Err(t!("wrap.no_rotary").into());
        };
        if a.center_wcs.is_none() {
            return Err(t!("wrap.no_centre").into());
        }
        let base = engine.wcs.frame(crate::cam::wcs::WcsSlot::G54);
        let up = (base.orientation * DVec3::Z).normalize();
        let mut turned = path.clone();
        turned.rotary = None;
        for p in &mut turned.points {
            let pos = p.rotary_deg.map(|deg| RotaryPosition { axis: a.name, angle_deg: deg });
            p.position = MachinePlacement::of(pos, kin, base)
                .to_machine(p.position)
                .ok_or_else(|| t!("wrap.no_centre").to_string())?;
            p.rotary_deg = None;
        }
        if let Some(env) = self.work_envelope_active() {
            const EPS: f64 = 0.01;
            if let Some(p) = turned.points.iter().map(|p| p.position).find(|p| {
                p.x < env.min.x - EPS || p.y < env.min.y - EPS || p.x > env.max.x + EPS || p.y > env.max.y + EPS || p.z > env.max.z + EPS
            }) {
                return Err(t!(
                    "session.export_outside_envelope",
                    x = format!("{:.2}", p.x),
                    y = format!("{:.2}", p.y),
                    z = format!("{:.2}", p.z)
                ));
            }
        }
        let r = c::check_toolpath_3d(
            &turned,
            &c::ToolAssembly::from_tool(tool),
            &c::CollisionGeometry::new().with_table(t!("session.machine_table"), self.table_aabb()),
            &c::ToolpathCollisionOptions {
                default_axis: up,
                tolerances: c::CollisionTolerances {
                    collision_tol_mm: crate::cam::linuxcnc_post::PATH_TOLERANCE_MM + 1e-3,
                    ..Default::default()
                },
                ..Default::default()
            },
        );
        if r.is_rejecting() {
            return Err(t!("session.export_blocked_turned", why = r.message));
        }
        Ok(())
    }


    /// Check `path` against the rest material left by the operations before it
    /// in `engine.operation_order`. Fail-closed: a path outside the plan meets
    /// the full stock; an outdated path is refused; an outdated earlier path,
    /// or one without a tool, removes nothing.
    pub fn check_path_against_rest(
        &self,
        engine: Option<&CamEngine>,
        path: &Toolpath,
        tool: &CuttingToolSpec,
        axis: DVec3,
    ) -> Result<crate::cam::collision::CollisionResult, String> {
        use crate::cam::rest_motion_check::RestMotionState;
        let stock = self
            .stock
            .as_ref()
            .ok_or_else(|| t!("session.rest_check_no_stock").to_string())?;
        let cells = self.rest3d_max_cells_per_axis.max(8);
        let fresh = || RestMotionState::new(RestVolume3D::from_stock_ex(stock, self.rest3d_max_cell_mm, cells));
        let current = engine.and_then(|e| {
            e.operations
                .iter()
                .find(|o| o.toolpath_id == Some(path.id))
                .map(|o| (e, o.id))
        });
        if let Some((engine, current)) = current {
            if self.outdated_ops.contains(&current) {
                return Err(t!("session.path_outdated").into());
            }
            // Only a position inside the order defines "before".
            let before: &[_] = engine
                .operation_order
                .iter()
                .position(|id| *id == current)
                .map(|n| &engine.operation_order[..n])
                .unwrap_or(&[]);
            let mut carve: Vec<(&Toolpath, &CuttingToolSpec, DVec3)> = Vec::new();
            for id in before {
                if self.outdated_ops.contains(id) {
                    continue;
                }
                let Some(op) = engine.operation(*id) else {
                    continue;
                };
                let (Some(tp), Some(tool)) = (
                    op.toolpath_id.and_then(|t| self.toolpaths.get(&t)),
                    op.tool_id.and_then(|t| self.tools.get(&t)),
                ) else {
                    continue;
                };
                carve.push((tp, tool, op.approach.normalize_or_zero()));
            }
            // The same paths before: the rest material carved once (the
            // scan and the export check every path after the long ones).
            let base = rest_base_key(stock, self.rest3d_max_cell_mm, cells);
            let mut state = self.rest_prefix.after(base, &carve, fresh);
            return Ok(state.check_path(path, tool, axis));
        }
        Ok(fresh().check_path(path, tool, axis))
    }

    /// Placement on the machine of the setup that runs `path_id`.
    pub fn machine_placement(
        &self,
        engine: &CamEngine,
        path_id: ToolpathId,
    ) -> crate::cam::machine_kinematics::MachinePlacement {
        let pos = engine
            .operations
            .iter()
            .find(|o| o.toolpath_id == Some(path_id))
            .and_then(|o| o.setup_id)
            .and_then(|sid| engine.setup(sid))
            .and_then(|s| s.rotary_position);
        crate::cam::machine_kinematics::MachinePlacement::of(
            pos,
            &engine.machine_kinematics,
            engine.wcs.frame(crate::cam::wcs::WcsSlot::G54),
        )
    }

    /// The finished part for the gouge check: every imported body over the
    /// stock. `Ok(None)`: there is no part; `Err`: why it cannot be checked.
    /// Kept until a body, its place or the stock changes.
    pub fn part_checker(
        &mut self,
        scene: &Scene,
        doc: Option<&CadDocument>,
    ) -> Result<Option<std::sync::Arc<crate::cam::part_gouge::PartGougeChecker>>, String> {
        use crate::cam::part_gouge::{PartGougeChecker, part_mesh, part_objects};
        use std::hash::{Hash, Hasher};
        let window = self.stock.as_ref().map(|s| s.aabb);
        let mut h = std::collections::hash_map::DefaultHasher::new();
        let bits = |v: DVec3| v.to_array().map(f64::to_bits);
        window.map(|w| (bits(w.min), bits(w.max))).hash(&mut h);
        for o in part_objects(scene) {
            (o.id, o.cad_body_id, o.mesh_id).hash(&mut h);
            scene.world_matrix(o.id).map(|m| m.to_cols_array().map(f64::to_bits)).hash(&mut h);
            // The mesh it is checked by, not the display's.
            let mesh = part_mesh(scene, doc, o);
            mesh.is_some().hash(&mut h);
            if let Some(m) = mesh {
                m.vertices.len().hash(&mut h);
                m.vertices.iter().for_each(|v| bits(*v).hash(&mut h));
                m.indices.hash(&mut h);
            }
        }
        for b in doc.iter().flat_map(|d| &d.bodies) {
            (b.id, b.relief.as_ref().map(|r| r.closed)).hash(&mut h);
            scene.objects.iter().any(|o| o.cad_body_id == Some(b.id)).hash(&mut h);
        }
        let key = h.finish();
        if let Some((_, c)) = self.part_check.as_ref().filter(|(k, _)| *k == key) {
            return Ok(Some(c.clone()));
        }
        self.part_check = None;
        let made = PartGougeChecker::of_parts(scene, doc, window.as_ref(), 2.0)?.map(std::sync::Arc::new);
        self.part_check = made.clone().map(|c| (key, c));
        Ok(made)
    }

    /// Export gate: what every body of the model is, is known. No program
    /// while one is unclassified, none without a finished part to check
    /// against, none for a path on a body that is not the part, and none
    /// while the stock the material check starts from leaves out a body that
    /// is raw stock (the tool would meet material nobody reckons with).
    pub fn assert_body_roles(&self, engine: &CamEngine, scene: &Scene, doc: Option<&CadDocument>, path: ToolpathId) -> Result<(), String> {
        let blocked = |why: String| Err(t!("session.export_blocked", why = why));
        let names = |ids: &[CadObjectId]| ids.iter().filter_map(|i| scene.get(*i)).map(|o| format!("„{}“", o.name)).collect::<Vec<_>>().join(", ");
        let open = scene.bodies_with_role(BodyRole::Unclassified);
        if !open.is_empty() {
            return blocked(t!("roles.why_unclassified", names = names(&open)));
        }
        let solid = |id: &CadObjectId| {
            let mesh = scene.get(*id).and_then(|o| o.mesh_id).and_then(|m| scene.render_meshes.get(&m));
            mesh.is_some_and(|m| m.indices.len() >= 3) && world_aabb_of(scene, *id).is_some()
        };
        let unseen: Vec<_> = scene.bodies_with_role(BodyRole::Fixture).into_iter().filter(|id| !solid(id)).collect();
        if !unseen.is_empty() {
            return blocked(t!("roles.why_fixture_unseen", names = names(&unseen)));
        }
        let any_part = scene.objects.iter().any(|o| o.cad_body_id.is_some() && o.is_finished_body());
        if !any_part && doc.is_some_and(|d| scene.objects.iter().any(|o| o.cad_body_id.is_some_and(|b| d.find_body(b).is_some()))) {
            return blocked(t!("roles.why_no_part").into());
        }
        let body = engine.operations.iter().find(|o| o.toolpath_id == Some(path)).and_then(|o| engine.feature(o.feature_id)).map(|f| f.body_id);
        if let Some(Err(why)) = body.map(|b| assert_machined_body(scene, b)) {
            return blocked(why);
        }
        let outside: Vec<_> = scene.bodies_with_role(BodyRole::Stock).into_iter().filter(|id| !self.stock_holds_body(scene, *id)).collect();
        if !outside.is_empty() {
            return blocked(t!("roles.why_stock_outside", names = names(&outside)));
        }
        Ok(())
    }

    /// The stock takes in the whole body `id`; `false` also when nobody can
    /// tell (no stock, no mesh). What an earlier clamping left is known
    /// better than the raw body.
    pub(super) fn stock_holds_body(&self, scene: &Scene, id: CadObjectId) -> bool {
        use crate::cam::stock::StockShape;
        const TOL_MM: f64 = 0.02;
        let Some(stock) = self.stock.as_ref() else { return false };
        if matches!(stock.shape, StockShape::Columns { .. }) {
            return true;
        }
        let Ok(Some(m)) = self.body_mesh(scene, id) else { return false };
        let Some(w) = scene.world_matrix(id) else { return false };
        // Voxels made of the body itself miss its skin by up to a cell.
        let cell = match &stock.shape {
            StockShape::Occupancy { bounds, nx, ny, nz, .. } => bounds.size() / DVec3::new(*nx as f64, *ny as f64, *nz as f64),
            _ => DVec3::ZERO,
        };
        let step = cell + DVec3::splat(TOL_MM);
        let holds = |p: DVec3| {
            p.is_finite()
                && (-1..=1).any(|i| (-1..=1).any(|j| (-1..=1).any(|k| stock.encloses(p + step * DVec3::new(i as f64, j as f64, k as f64)))))
        };
        let v = |i: u32| m.vertices.get(i as usize).map_or(DVec3::NAN, |v| w.transform_point3(*v));
        m.indices.len() >= 3
            && m.indices.chunks_exact(3).all(|t| {
                let [a, b, c] = [v(t[0]), v(t[1]), v(t[2])];
                holds(a) && holds(b) && holds(c) && holds((a + b + c) / 3.0) && stock.bore_clear_of([a, b, c], TOL_MM)
            })
    }

    /// Export gate: the released path does not cut into the finished part
    /// beyond what its operation is meant to cut there (the same check and
    /// exemptions as when it was made). It proves paths of an old project or
    /// from elsewhere, and a part changed since. A part that cannot be
    /// checked releases nothing.
    pub fn assert_part_intact(
        &mut self,
        engine: &CamEngine,
        scene: &Scene,
        doc: Option<&CadDocument>,
        path: &Toolpath,
        tool: &CuttingToolSpec,
        axis: DVec3,
    ) -> Result<(), String> {
        self.assert_body_roles(engine, scene, doc, path.id)?;
        let op = engine.operations.iter().find(|o| o.toolpath_id == Some(path.id));
        if op.is_some_and(|o| has_own_part_check(o.kind)) {
            return Ok(());
        }
        let blocked = |why: String| t!("session.export_blocked", why = why);
        let checker = self.part_checker(scene, doc).map_err(blocked)?.ok_or_else(|| blocked(t!("gouge.no_part").into()))?;
        let job = op.and_then(|op| self.job_as_planned(engine, scene, op));
        let own_zone = job.as_ref().and_then(|j| part_check_for_job(j, &checker));
        let axis = job.as_ref().map_or(axis, crate::cam::toolpath_gen::cut_approach_for_job);
        let hit = own_zone.as_ref().unwrap_or(&checker).check(
            path,
            tool.diameter * 0.5,
            axis,
            RemovalProfile::from_tool(tool),
            tool.flute_length,
        );
        hit.map_or(Ok(()), |h| Err(blocked(h.message_de())))
    }

    /// The job of `op` as the path generation has it, as far as the part
    /// check's exemptions need it (depth and place).
    pub(super) fn job_as_planned(&self, engine: &CamEngine, scene: &Scene, op: &crate::cam::operations::CamOperation) -> Option<crate::cam::toolpath_job::ToolpathJobSpec> {
        use crate::cam::operations::OperationKind as K;
        let tools: Vec<CuttingToolSpec> = op.tool_id.and_then(|t| self.tools.get(&t)).cloned().into_iter().collect();
        let mut job = engine.jobs_of(Some(op.id), &tools, self.stock.as_ref(), None).pop()?;
        self.drill_through_tube_wall(scene, &mut job);
        let _ = self.extend_into_plate(&mut job);
        // Down to the floor where the drill point was milled out before.
        let floored = engine.operations.iter().any(|o| {
            o.feature_id == op.feature_id && o.kind == K::Drilling && o.helix_bore && o.bore_floor && o.toolpath_id.is_some()
        });
        if floored && matches!(op.kind, K::Reaming | K::ThreadMilling | K::Tapping) {
            let full = job.feature.depth.max(0.0);
            job.depth = if op.depth > 1e-6 { op.depth.min(full) } else { full };
        }
        Some(job)
    }

    /// Export gate on top of the swept assessment: rest material (every rapid,
    /// and shaft / holder on feeds) and fixtures by the Phase 14.28 rules.
    pub fn assert_export_motion_safe(
        &self,
        engine: &CamEngine,
        path: &Toolpath,
        tool: &CuttingToolSpec,
        axis: DVec3,
        scene: &Scene,
    ) -> Result<(), String> {
        use crate::cam::collision as c;
        use crate::cam::machine_kinematics::MachinePlacement;
        // 4-axis simultaneous: every point stands in the machine as turned by
        // its own angle — there the tool is vertical (radial in the part,
        // turned to the spindle). Envelope and table in that pose.
        if path.is_simultaneous() {
            self.simultaneous_machine_checks(engine, path, tool)?;
        } else {
            // Where the part stands on the machine (3+1: turned by the rotary
            // position). Table, envelope and plate do not turn with it.
            let placement = self.machine_placement(engine, path.id);
            // Tip inside the work envelope sideways and above (a box is convex: the
            // path points decide). The floor stays with the swept check.
            if let Some(env) = self.work_envelope_active() {
                const EPS: f64 = 0.01;
                let outside = |p: &DVec3| {
                    p.x < env.min.x - EPS
                        || p.y < env.min.y - EPS
                        || p.x > env.max.x + EPS
                        || p.y > env.max.y + EPS
                        || p.z > env.max.z + EPS
                };
                let hit = match placement {
                    MachinePlacement::Turned { u, centre: None, .. } => {
                        // Centre unknown: only along the axis (a turn keeps p·u).
                        let (lo, hi) = (0..8)
                            .map(|i| {
                                DVec3::new(
                                    if i & 1 == 0 { env.min.x } else { env.max.x },
                                    if i & 2 == 0 { env.min.y } else { env.max.y },
                                    if i & 4 == 0 { env.min.z } else { env.max.z },
                                )
                                .dot(u)
                            })
                            .fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), v| (a.min(v), b.max(v)));
                        path.points.iter().map(|p| p.position).find(|p| {
                            let t = p.dot(u);
                            t < lo - EPS || t > hi + EPS
                        })
                    }
                    _ => path
                        .points
                        .iter()
                        .map(|p| p.position)
                        .find(|p| placement.to_machine(*p).is_some_and(|m| outside(&m))),
                };
                if let Some(p) = hit {
                    return Err(t!(
                        "session.export_outside_envelope",
                        x = format!("{:.2}", p.x),
                        y = format!("{:.2}", p.y),
                        z = format!("{:.2}", p.z)
                    ));
                }
            }
            // The plate lies on the table: only for parts standing upright.
            if !placement.is_turned() {
                if let Some(why) = self.plate_fixture_conflict(scene) {
                    return Err(t!("session.export_blocked", why = why));
                }
                if let (Some(plate), Some(stock)) = (self.plate, self.stock.as_ref()) {
                    if let Some((_, _, why)) = plate.violation(stock, path, tool, axis) {
                        return Err(t!("session.export_blocked", why = why));
                    }
                }
            }
            // Turned about a known centre: the path in machine coordinates
            // against the table (the swept assessment leaves the table out then).
            // Same table as the upright swept check (its CAD box follows the
            // stock and the plate, with or without the scene object).
            if let MachinePlacement::Turned { q, centre: Some(_), .. } = placement {
                let table = self.table_aabb();
                let mut turned = path.clone();
                for p in &mut turned.points {
                    p.position = placement.to_machine(p.position).unwrap_or(p.position);
                }
                let r = c::check_toolpath_3d(
                    &turned,
                    &c::ToolAssembly::from_tool(tool),
                    &c::CollisionGeometry::new().with_table(t!("session.machine_table"), table),
                    &c::ToolpathCollisionOptions {
                        default_axis: (q * axis).normalize(),
                        tolerances: c::CollisionTolerances {
                            collision_tol_mm: crate::cam::linuxcnc_post::PATH_TOLERANCE_MM + 1e-3,
                            ..Default::default()
                        },
                        ..Default::default()
                    },
                );
                if r.is_rejecting() {
                    return Err(t!("session.export_blocked_turned", why = r.message));
                }
            }
        }
        let rest = self.check_path_against_rest(Some(engine), path, tool, axis)?;
        if rest.is_rejecting() {
            return Err(t!("session.export_blocked", why = rest.message));
        }
        let mut geom = c::CollisionGeometry::new();
        for (i, oid) in self.fixture_ids(scene).iter().enumerate() {
            world_aabb_of(scene, *oid).ok_or_else(|| t!("session.export_fixture_no_geometry", n = i + 1))?;
        }
        // The fixtures as displayed (on the rotary axis the chuck and its jaws).
        for (i, f) in self.fixture_shapes(scene).iter().enumerate() {
            geom = geom.with_fixture_shape(t!("session.fixture_n", n = i + 1), f);
        }
        let r = c::check_toolpath_3d(
            path,
            &c::ToolAssembly::from_tool(tool),
            &geom,
            &c::ToolpathCollisionOptions {
                default_axis: axis,
                // The control may leave the path by the blending tolerance.
                tolerances: c::CollisionTolerances {
                    collision_tol_mm: crate::cam::linuxcnc_post::PATH_TOLERANCE_MM + 1e-3,
                    ..Default::default()
                },
                ..Default::default()
            },
        );
        if r.is_rejecting() {
            return Err(t!("session.export_blocked", why = r.message));
        }
        Ok(())
    }

    /// Height (program coordinates of `frame`) for the first XY move: above the
    /// stock, every fixture and the start point. The way down from there to the
    /// start point is checked; a frame tilted against the tool axis is refused.
    pub fn checked_approach_height(
        &self,
        engine: &CamEngine,
        path: &Toolpath,
        frame: &crate::cam::wcs::WcsFrame,
        tool: &CuttingToolSpec,
        axis: DVec3,
        scene: &Scene,
    ) -> Result<f64, String> {
        use crate::cam::toolpath::{MotionType, ToolpathPoint};
        use crate::cam::collision as c;
        let z_axis = frame.tool_axis();
        if z_axis.dot(axis) < 1.0 - 1e-9 {
            return Err(t!("session.export_z_not_tool_axis").into());
        }
        let start = path.points.first().ok_or(t!("session.export_empty_path"))?.position;
        let mut boxes = vec![self.stock.as_ref().ok_or(t!("session.export_no_stock"))?.aabb];
        let bodies = scene.bodies_with_role(BodyRole::Fixture).len();
        for (i, oid) in self.fixture_ids(scene).iter().enumerate() {
            boxes.push(world_aabb_of(scene, *oid).ok_or_else(|| {
                t!("session.export_fixture_no_geometry", n = i + 1)
            })?);
        }
        let mut top = frame.local_from_world(start).z;
        for b in &boxes {
            for i in 0..8 {
                let p = DVec3::new(
                    if i & 1 == 0 { b.min.x } else { b.max.x },
                    if i & 2 == 0 { b.min.y } else { b.max.y },
                    if i & 4 == 0 { b.min.z } else { b.max.z },
                );
                top = top.max(frame.local_from_world(p).z);
            }
        }
        let safe = crate::geometry::portable::round_up_to(top + crate::cam::linuxcnc_post::APPROACH_CLEARANCE_MM, 4);
        // Same id: the same earlier operations count as done.
        let down = Toolpath::new(
            path.id,
            t!("session.approach"),
            vec![
                ToolpathPoint::xyz(
                    start + z_axis * (safe - frame.local_from_world(start).z),
                    MotionType::Rapid,
                ),
                ToolpathPoint::xyz(start, MotionType::Rapid),
            ],
        );
        let rest = self.check_path_against_rest(Some(engine), &down, tool, axis)?;
        if rest.is_rejecting() {
            return Err(t!("session.export_blocked_approach", why = rest.message));
        }
        let mut geom = c::CollisionGeometry::new();
        // The jaws by their boxes, bodies of the file as they are (a vice in
        // one piece reaches round the part: its box would hold the start).
        let jaws = boxes.len() - 1 - bodies;
        for (i, bb) in boxes.iter().skip(1).take(jaws).enumerate() {
            geom = geom.with_fixture(t!("session.fixture_n", n = i + 1), *bb);
        }
        if bodies > 0 {
            let shapes = self.fixture_shapes(scene);
            let of_file = shapes.len().checked_sub(bodies).ok_or_else(|| t!("session.export_fixture_no_geometry", n = jaws + 1))?;
            for (i, f) in shapes[of_file..].iter().enumerate() {
                geom = geom.with_fixture_shape(t!("session.fixture_n", n = jaws + i + 1), f);
            }
        }
        let r = c::check_toolpath_3d(
            &down,
            &c::ToolAssembly::from_tool(tool),
            &geom,
            &c::ToolpathCollisionOptions {
                default_axis: axis,
                ..Default::default()
            },
        );
        if r.is_rejecting() {
            return Err(t!("session.export_blocked_approach", why = r.message));
        }
        Ok(safe)
    }

    /// The path of a part turned askew against what stands on the machine:
    /// path and tool turned with the part, table and work envelope as they
    /// are. Nothing about an unknown centre (as in the export check).
    #[allow(clippy::too_many_arguments)]
    fn scan_on_machine(
        &self,
        path: &Toolpath,
        placement: &crate::cam::machine_kinematics::MachinePlacement,
        table: Option<&Aabb>,
        axis: DVec3,
        radius: f64,
        flute: f64,
        holder: &[crate::cam::collision::HolderStep],
    ) -> Vec<crate::cam::path_check::PathCollisionEvent> {
        let crate::cam::machine_kinematics::MachinePlacement::Turned { q, centre: Some(c), .. } = *placement else { return Vec::new() };
        let mut moved = path.clone();
        for p in &mut moved.points {
            p.position = c + q * (p.position - c);
        }
        let mut hits = crate::cam::path_check::scan_toolpath_collisions_carved(
            &moved,
            None,
            None,
            table,
            &[] as &[Aabb],
            radius,
            flute,
            holder,
            None,
            self.work_envelope_active(),
            128,
            None,
            Some(q * axis),
        )
        .hits;
        for h in &mut hits {
            h.position = c + q.inverse() * (h.position - c);
        }
        hits
    }

    /// Sample the active toolpath and collect collision runs (Phase 25).
    /// Optionally jumps playback to the first hit. `engine` gives the plan order
    /// and tool axis; without it the path meets the full stock.
    pub fn scan_active_path_collisions(
        &mut self,
        engine: Option<&CamEngine>,
        scene: &Scene,
        jump_to_first: bool,
    ) -> Result<&PathCollisionReport, String> {
        let path = self
            .active_path()
            .cloned()
            .ok_or_else(|| t!("session.no_toolpath_loaded").to_string())?;

        let tool_spec = self.active_tool_spec().cloned();
        let (radius, flute) = tool_spec.as_ref().map(scan_dims).unwrap_or((5.0, 20.0));
        let holder = tool_spec.as_ref().map(holder_steps).unwrap_or_default();

        // Table and work envelope stay on the machine: in a turned setup they
        // are turned back into the part frame of the path.
        let placement = engine
            .map(|e| self.machine_placement(e, path.id))
            .unwrap_or(crate::cam::machine_kinematics::MachinePlacement::Upright);
        let askew = turned_askew(&placement);
        let table = self.checked_table_object().and_then(|id| world_aabb_of(scene, id));
        let table_bb = table.filter(|_| !askew).and_then(|bb| machine_box_in_part(&placement, bb));
        let envelope = self.work_envelope_active().copied().filter(|_| !askew).and_then(|bb| machine_box_in_part(&placement, bb));
        let fixture_bbs = self.fixture_shapes(scene);

        self.note_parts(scene);
        // The material before this path (prior paths of the plan carved), the
        // path's own feeds carved along the scan — not the playback state,
        // which is wherever the slider stands.
        let before = self.field_before_active_path();
        let carve = before.as_ref().map(|_| {
            let id = path.id;
            crate::cam::path_check::ScanCarve {
                radius: self.toolpath_tool_radius.get(&id).copied().unwrap_or(radius),
                step: self
                    .stock
                    .as_ref()
                    .map(|s| (s.size().x / self.plan_field_resolution() as f64).max(0.2))
                    .unwrap_or(1.0),
                profile: self.toolpath_removal_profile.get(&id).copied().unwrap_or(RemovalProfile::FlatEnd),
                axis: self.toolpath_frames.get(&id).map(|f| f.z),
            }
        });
        let field = before.as_ref();

        let mut report = if path.is_simultaneous() {
            // A plasma tube turns between its sides: the torch, off, must
            // keep out of the part and its stock (they turn with it).
            let part_box = tool_spec
                .as_ref()
                .filter(|t| t.kind == crate::cam::tool::ToolKind::PlasmaTorch)
                .and_then(|_| {
                    let ids: Vec<CadObjectId> = scene.objects.iter().filter(|o| o.cad_body_id.is_some() && o.is_part()).map(|o| o.id).collect();
                    let part = Self::union_cad_aabb(scene, &ids);
                    match (part, self.stock.as_ref().map(|s| s.aabb)) {
                        (Some(a), Some(b)) => Some(Aabb { min: a.min.min(b.min), max: a.max.max(b.max) }),
                        (a, b) => a.or(b),
                    }
                });
            let part = part_box.map(|bb| (bb, path.rotary.and_then(|ax| self.part_circle(scene, &ax).map(|r| (ax, r)))));
            self.scan_simultaneous(engine, scene, &path, &fixture_bbs, radius, flute, &holder, part)
        } else {
            crate::cam::path_check::scan_toolpath_collisions_carved(
                &path,
                self.stock.as_ref(),
                field,
                table_bb.as_ref(),
                &fixture_bbs,
                radius,
                flute,
                &holder,
                self.safe_z_for(path.id),
                envelope.as_ref(),
                128,
                carve,
                Some(self.axis_of_path(engine, path.id)),
            )
        };
        if askew && !path.is_simultaneous() {
            let hits = self.scan_on_machine(&path, &placement, table.as_ref(), self.axis_of_path(engine, path.id), radius, flute, &holder);
            report.hits.extend(hits);
            report.hits.sort_by(|a, b| a.progress.total_cmp(&b.progress));
        }

        if let (Some(stock), Some(depth)) =
            (self.stock.as_ref(), tool_spec.as_ref().and_then(|t| self.allowed_through(t)))
        {
            // Allowed break-through (into the plate, the plasma arc) is no finding.
            let low = stock.aabb.min.z - depth - 1e-6;
            report.hits.retain(|h| {
                h.kind != crate::cam::CollisionKind::TipBelowStock || h.position.z < low
            });
        }

        report.separate_overrun();
        self.path_scan_focus = 0;
        if jump_to_first {
            if let Some(first) = report.hits.first() {
                self.playback.progress = first.progress;
                self.playback.playing = false;
            }
        }

        self.last_path_scan = Some(report);
        let op_id = self.safety_overlay.operation_id;
        let tool_id = self.active_tool;
        let point_count = path.points.len();
        let path_id = path.id;
        self.last_path_scan_path = Some(path_id);
        let mut diag = CamCollisionDiagnostic::from_path_scan(
            self.last_path_scan.as_ref().unwrap(),
            path_id,
            op_id,
            tool_id,
            point_count,
        );

        if let Some(n) = self.last_path_scan.as_ref().and_then(|r| r.overrun_note()) {
            diag.source_summary = format!("{} · {n}", diag.source_summary);
        }
        // Phase 14.28 — authoritative continuous 3D assembly check (fixtures/table/stock).
        // Reuses the same obstacle AABBs; does not invent Clear when geometry is missing.
        if let Some(spec) = tool_spec.as_ref() {
            let assembly = crate::cam::collision::ToolAssembly::from_tool(spec);
            let axis = self.axis_of_path(engine, path_id);
            // Stock: rest material as of each motion (same check as the export).
            let rest_diag = match self.check_path_against_rest(engine, &path, spec, axis) {
                Ok(r) => Some((
                    r.is_rejecting(),
                    crate::cam::collision::diagnostic_from_collision_result(
                        &r,
                        path_id,
                        op_id,
                        tool_id,
                        point_count,
                    ),
                )),
                Err(e) => {
                    diag.source_summary = format!("{} · {e}", diag.source_summary);
                    // No rest statement possible: never reported as clear.
                    diag.check_status =
                        crate::cam::collision_diagnostic::CollisionCheckStatus::NotChecked;
                    None
                }
            };
            let mut geom = crate::cam::collision::CollisionGeometry::new();
            if let Some(bb) = table_bb.as_ref() {
                geom = geom.with_table("Maschinentisch", *bb);
            }
            for (i, f) in fixture_bbs.iter().enumerate() {
                geom = geom.with_fixture_shape(t!("session.fixture_n", n = i + 1), f);
            }
            let opts = crate::cam::collision::ToolpathCollisionOptions {
                allow_cutting_engagement: true,
                default_axis: axis,
                ..Default::default()
            };
            let result_3d =
                crate::cam::collision::check_toolpath_3d(&path, &assembly, &geom, &opts);
            let diag_3d = crate::cam::collision::diagnostic_from_collision_result(
                &result_3d,
                path_id,
                op_id,
                tool_id,
                point_count,
            );
            // Prefer rejecting 3D findings; merge items when both have findings.
            if result_3d.is_rejecting()
                || matches!(
                    result_3d.verdict,
                    crate::cam::collision::CollisionVerdict::AllowedCut
                )
                || !diag_3d.items.is_empty()
            {
                // Keep path-scan items, append 3D items (authoritative assembly).
                for item in diag_3d.items {
                    diag.items.push(item);
                }
                if result_3d.is_rejecting() {
                    diag.check_status =
                        crate::cam::collision_diagnostic::CollisionCheckStatus::CheckedWithFindings;
                } else if diag.items.is_empty() {
                    diag.check_status =
                        crate::cam::collision_diagnostic::CollisionCheckStatus::CheckedClear;
                }
                diag.source_summary =
                    format!("{} · {}", diag.source_summary, diag_3d.source_summary);
            }
            if let (Some(plate), Some(stock)) = (self.plate, self.stock.as_ref()) {
                if let Some((i, pos, why)) = plate.violation(stock, &path, spec, axis) {
                    let d = crate::cam::collision::diagnostic_from_collision_result(
                        &crate::cam::rest_motion_check::plate_finding(i, pos, axis, why),
                        path_id,
                        op_id,
                        tool_id,
                        point_count,
                    );
                    diag.items.extend(d.items);
                    diag.check_status =
                        crate::cam::collision_diagnostic::CollisionCheckStatus::CheckedWithFindings;
                }
            }
            if let Some((true, d)) = rest_diag {
                diag.items.extend(d.items);
                diag.check_status =
                    crate::cam::collision_diagnostic::CollisionCheckStatus::CheckedWithFindings;
                diag.source_summary = format!("{} · {}", diag.source_summary, d.source_summary);
            }
            self.safety_overlay.attach_collision_diagnostic(&diag);
        }

        self.publish_collision_diagnostic(diag);
        Ok(self.last_path_scan.as_ref().unwrap())
    }
}

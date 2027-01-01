//! The path generation pass: every planned job in plan order, its checks (engagement, part, plate, holder) and the material state it leaves.

use super::*;

/// The guard's fine field round an engraving goes this far beyond the tool [mm].
const ENGRAVING_FIELD_MARGIN_MM: f64 = 1.0;

/// Cells on which the balance of „Wand schlichten“ is drawn [mm].
const WALL_BALANCE_CELL_MM: f64 = 0.3;

impl CamSession {
    pub(super) fn generate_planned_toolpaths_pass(
        &mut self,
        engine: &mut CamEngine,
        scene: &mut Scene,
        doc: Option<&CadDocument>,
    ) -> Result<String, ToolpathGenError> {
        // M56: every path is rebuilt below — nothing stays outdated. (For one
        // operation only what is made again, see `redo`.)
        if self.only_path_of.is_none() {
            self.outdated_ops.clear();
        }
        self.pass_redone = self.only_path_of.map(|t| [t].into());
        self.pass_states.clear();
        self.note_parts(scene);
        self.pass_environment = None;
        // Refusals of the previous run are judged again below; findings of the
        // planner stay.
        if self.only_path_of.is_none() {
            engine.machine_findings.retain(|f| !f.is_from_path());
        }
        let tools: Vec<CuttingToolSpec> = self.tools.values().cloned().collect();
        // Phase 14.0 / 14.33.2 — materialize per-body B-Rep temps for FaceMilling
        // narrowphase and ThreeDFinishing (kept alive for the generate loop).
        let breps = body_breps(doc, scene);
        let (body_brep, unplaced) = (&breps.map, &breps.unplaced);
        let mut _brep_temps: Vec<tempfile::NamedTempFile> = Vec::new();
        let mut jobs = engine.toolpath_jobs_ex(
            &tools,
            self.stock.as_ref(),
            if body_brep.is_empty() {
                None
            } else {
                Some(body_brep)
            },
        );
        // ThreeDFinishing / ThreeDRoughing: ensure brep_path even if Face path already set it.
        if let Some(doc) = doc {
            // Relief: the mesh where the body stands (scene placement).
            let mut relief_world: std::collections::HashMap<crate::scene::object_id::BodyId, std::sync::Arc<Vec<[DVec3; 3]>>> =
                std::collections::HashMap::new();
            for job in jobs.iter_mut().filter(|j| {
                matches!(
                    j.operation_kind,
                    crate::cam::operations::OperationKind::ThreeDFinishing
                        | crate::cam::operations::OperationKind::ThreeDRoughing
                        | crate::cam::operations::OperationKind::RotaryMesh
                        | crate::cam::operations::OperationKind::WrappedVCarving
                        | crate::cam::operations::OperationKind::WrappedEngraving
                )
            }) {
                let Some(mesh) = doc.bodies.iter().find(|b| b.id == job.feature.body_id).and_then(|b| b.relief.as_ref()) else {
                    // Rundum 3D on a B-Rep: its tessellation (world, as placed).
                    if job.operation_kind == crate::cam::operations::OperationKind::RotaryMesh {
                        if let Some(path) = body_brep.get(&job.feature.body_id) {
                            job.relief = crate::cam::threed_finishing::top_map::brep_triangles(path)
                                .map(|f| std::sync::Arc::new(f.into_iter().flatten().collect()));
                        }
                    }
                    continue;
                };
                let tris = relief_world.entry(job.feature.body_id).or_insert_with(|| {
                    let world = scene
                        .objects
                        .iter()
                        .find(|o| o.cad_body_id == Some(job.feature.body_id))
                        .and_then(|o| scene.world_matrix(o.id))
                        .unwrap_or(glam::DMat4::IDENTITY);
                    std::sync::Arc::new(mesh.world_triangles(world))
                });
                job.relief = Some(tris.clone());
            }
            // Every plate on the plasma sheet: those a kerf apart share cuts.
            let plasma = jobs.iter().any(|j| j.operation_kind == crate::cam::operations::OperationKind::PlasmaCutting);
            let other = scene.unmachined_bodies();
            let plates = if plasma && self.rotary_mount.is_none() && doc.bodies.len() > 1 {
                doc.bodies.iter().filter(|b| !other.contains(&b.id)).filter_map(|b| body_brep.get(&b.id)).map(|p| crate::cam::plasma::plate_of(p)).collect()
            } else {
                Vec::new()
            };
            let plates = std::sync::Arc::new(plates);
            for job in &mut jobs {
                if job.operation_kind == crate::cam::operations::OperationKind::PlasmaCutting {
                    let mut settings = self.tool_library.machine.cutter().clone();
                    settings.plates = plates.clone();
                    // Clamped on the rotary axis: a tube, cut side by side.
                    settings.tube = self.plasma_tube(scene, doc);
                    settings.on_axis = self.rotary_mount.is_some();
                    settings.mount = self.rotary_place(scene);
                    // One operation per contour (none: the whole part).
                    settings.contour = engine.operation(job.operation_id).and_then(|o| o.plasma_contour);
                    settings.engrave = engine.operation(job.operation_id).is_some_and(|o| o.laser_engrave);
                    settings.wound = engine.feature(job.feature.feature_id).filter(|_| settings.engrave).and_then(|f| f.wrap.clone());
                    job.plasma = Some(settings);
                }
                if !matches!(
                    job.operation_kind,
                    crate::cam::operations::OperationKind::ThreeDFinishing
                        | crate::cam::operations::OperationKind::ThreeDRoughing
                        | crate::cam::operations::OperationKind::PlasmaCutting
                ) && !clears_over_planar_face(job)
                {
                    continue;
                }
                if job.brep_path.is_some() {
                    continue;
                }
                if let Some(path) = body_brep.get(&job.feature.body_id) {
                    job.brep_path = Some(path.clone());
                } else if unplaced.contains(&job.feature.body_id) {
                    // Moved body without a placed B-Rep: no finishing on a stale pose.
                } else if let Some(body) = doc.bodies.iter().find(|b| b.id == job.feature.body_id) {
                    if let Ok(tmp) = tempfile::Builder::new()
                        .prefix("threed_finish_")
                        .suffix(".brep")
                        .tempfile()
                    {
                        if std::fs::write(tmp.path(), body.occt_shape.brep_bytes()).is_ok() {
                            job.brep_path = Some(tmp.path().to_path_buf());
                            _brep_temps.push(tmp);
                        }
                    }
                }
            }
        }
        // 3D roughing: the area and the depth its operation asks for.
        for job in jobs.iter_mut().filter(|j| j.operation_kind == crate::cam::operations::OperationKind::ThreeDRoughing) {
            use crate::cam::operations::RoughRegion;
            let Some(op) = engine.operation(job.operation_id) else { continue };
            let part = job
                .brep_path
                .as_deref()
                .filter(|_| op.rough_region == RoughRegion::Part && job.relief.is_none())
                .and_then(crate::cam::toolpath_gen::rough3d::part_bounds);
            crate::cam::toolpath_gen::rough3d::set_region(job, op.rough_region, part, op.rough_depth);
        }
        // 3D finishing of a free-form feature: only its faces (accepted
        // 2026-12-08); of a planar face (after Stufenfräsen): that face. Face order of the B-Rep = the body's face order.
        if let Some(doc) = doc {
            let ridges: Vec<_> = jobs
                .iter()
                .filter(|j| j.operation_kind == crate::cam::operations::OperationKind::ThreeDFinishing && !j.rest_finish && !j.pencil)
                .map(|j| (j.feature.feature_id, row_ridge_mm(j)))
                .collect();
            for job in jobs.iter_mut().filter(|j| {
                j.operation_kind == crate::cam::operations::OperationKind::ThreeDFinishing
                    && (j.pencil || !j.rows.along_x() || matches!(j.feature.kind, crate::cam::feature::FeatureKind::Freeform | crate::cam::feature::FeatureKind::PlanarFace))
            }) {
                let locals: Vec<i32> = doc
                    .bodies
                    .iter()
                    .find(|b| b.id == job.feature.body_id)
                    .map(|b| {
                        b.faces
                            .iter()
                            .filter(|f| job.feature.face_ids.contains(&f.id))
                            .map(|f| f.local_index as i32)
                            .collect()
                    })
                    .unwrap_or_default();
                if !locals.is_empty() {
                    let mut p = job
                        .threed_finish
                        .clone()
                        .unwrap_or_else(|| crate::cam::toolpath_gen::threed_params_for_job(job));
                    // Facets of a mesh: the B-Rep passes fall into pieces on
                    // them, so rows over the part's triangles instead.
                    let faceted = doc.bodies.iter().find(|b| b.id == job.feature.body_id).is_some_and(|b| {
                        b.faces.iter().filter(|f| job.feature.face_ids.contains(&f.id)).all(|f| f.surface_kind.is_planar())
                    });
                    // So does a rest finishing (only where material is left)
                    // and a pointed tool (its cone), on any surface.
                    let pointed = job.tool.engraving_cone().is_some();
                    p.region_faces = locals;
                    // The ridges between the rows before are no rest.
                    if job.rest_finish && job.relief.is_none() {
                        p.rest_min_mm = ridges.iter().filter(|(f, _)| *f == job.feature.feature_id).map(|(_, h)| *h).reduce(f64::max);
                    }
                    job.threed_finish = Some(p);
                    // And rows in a chosen direction.
                    if faceted || job.rest_finish || job.pencil || pointed || !job.rows.along_x() {
                        finish_over_triangles(job);
                    }
                }
            }
        }
        // Free-form part material above a cleared planar face (no feature of
        // its own): polygonal obstacles like a boss's.
        // So are other parts that stand higher beside it.
        let unmachined = scene.unmachined_bodies();
        let parts: Vec<_> = doc
            .iter()
            .flat_map(|d| &d.bodies)
            .filter(|b| !unmachined.contains(&b.id))
            .filter_map(|b| Some((b.id, body_brep.get(&b.id)?.clone())))
            .collect();
        let mut silhouettes = Default::default();
        for job in jobs.iter_mut().filter(|j| clears_over_planar_face(j)) {
            let mut extra = crate::cam::toolpath_gen::rough3d::free_form_obstacles(job);
            if parts.len() > 1 {
                let mut own = job.clone();
                own.facing_obstacle_polys.extend(extra.iter().cloned());
                extra.extend(crate::cam::toolpath_gen::rough3d::neighbour_obstacles(&own, &parts, &mut silhouettes));
            }
            // Planfräsen roughs with its own job: the same obstacles.
            if let Some(rj) = job.face_rough_job.as_mut() {
                rj.facing_obstacle_polys.extend(extra.iter().cloned());
            }
            job.facing_obstacle_polys.extend(extra);
        }
        // 3D finishing after a 3D roughing: its steps (up to a stepdown) and
        // allowance stand on the part — the entry ramps start above them.
        let rough3d_left = jobs
            .iter()
            .filter(|j| j.operation_kind == crate::cam::operations::OperationKind::ThreeDRoughing)
            .map(|j| crate::cam::toolpath_gen::rough3d::left_on_part_mm(j, false))
            .fold(0.0_f64, f64::max);
        if rough3d_left > 0.0 {
            for job in jobs.iter_mut().filter(|j| j.operation_kind == crate::cam::operations::OperationKind::ThreeDFinishing) {
                let mut p = job.threed_finish.clone().unwrap_or_else(|| crate::cam::toolpath_gen::threed_params_for_job(job));
                p.rest_above_part_mm = Some(rough3d_left + 0.6);
                job.threed_finish = Some(p);
                // The finishing takes those steps and the allowance: that is
                // its engagement (the guard's stepdown), not its Z-level
                // step, which stays in the parameters above (2026-12-08).
                job.stepdown = job.stepdown.max(rough3d_left + crate::cam::engagement_guard::DEPTH_TOL_MM);
            }
        }
        // Plasma copies: drawn where they are cut (none without a plasma job).
        let copies = jobs
            .iter()
            .find(|j| j.operation_kind == crate::cam::operations::OperationKind::PlasmaCutting)
            .and_then(|j| Some((j.brep_path.clone()?, j.plasma.clone()?, j.tool.diameter)))
            .map(|(brep, s, d)| {
                // The engraving's tool is as wide as its line, not the kerf.
                let kerf = if s.engrave { s.material().map_or(d, |m| m.kerf) } else { d };
                crate::cam::plasma::copy_offsets(&brep, &s, kerf)
            })
            .unwrap_or_default();
        self.sync_part_copies(scene, &copies);
        if jobs.is_empty() {
            return Ok(t!("session.no_jobs").into());
        }
        let env = self.path_environment(engine, scene);
        // For one operation: from the material kept before it, and no further
        // than it. The others are not touched.
        let (start, end, mut resumed) = match self.only_path_of {
            Some(t) => self.resume_for(engine, env, &jobs, t),
            None => (0, jobs.len(), None),
        };
        let redo = self.only_path_of.map(|t| -> std::collections::HashSet<OperationId> { jobs[start..end].iter().map(|j| j.operation_id).chain([t]).collect() });
        let again = |id: OperationId| redo.as_ref().is_none_or(|r| r.contains(&id));
        if let Some(p) = &self.gen_progress {
            p.begin_pass(end - start);
        }
        // Replace previous paths so playback/order stay in sync with the plan.
        let mut take_over = self.only_path_of.map(|t| self.paths_to_take_over(engine, env, t)).unwrap_or_default();
        #[cfg(test)]
        {
            self.taken_over.clear();
            self.computed.clear();
        }
        if let Some(redo) = &redo {
            let gone: Vec<_> = engine.operations.iter().filter(|o| redo.contains(&o.id)).filter_map(|o| o.toolpath_id).collect();
            for id in gone {
                self.take_out(scene, id);
            }
            self.outdated_ops.retain(|id| !redo.contains(id));
            let made: Vec<_> = engine.operations.iter().filter(|o| redo.contains(&o.id)).map(|o| (o.feature_id, o.kind)).collect();
            engine.machine_findings.retain(|f| !f.is_from_path() || !made.iter().any(|(feature, kind)| *feature == f.feature_id && f.operation.is_none_or(|k| k == *kind)));
            self.playback.reset();
            self.clear_collision_diagnostic();
        } else {
            self.clear_toolpaths(scene);
            self.toolpath_playback_order.clear();
            self.toolpath_tool_radius.clear();
            self.toolpath_flute_length.clear();
            self.toolpath_removal_profile.clear();
        }
        self.pass_redone = redo.clone();
        self.making_paths = true;
        self.pass_environment = Some(env);
        self.last_finishing_quality = None;
        self.last_finishing_refinement = None;
        self.last_surface_domain_faces = None;
        self.last_surface_domain_regions = None;
        self.last_surface_domain_reachable = None;
        self.last_toolpath_gen_failed = 0;
        // Phase 14.32.5 — new plan = new epoch; invalidate prior pocket diagnoses.
        // Phase 14.34.1 — bump session derivation seq in lockstep; refresh feature epoch + snapshots.
        self.bump_session_derivation(engine, doc);
        // (What stays belongs to the new epoch: made from the same inputs. Its
        // release goes with its path, see `take_out`.)
        self.pocket_diagnoses.retain(|id, _| !again(*id));
        self.engagement_reports.retain(|id, _| !again(*id));
        for d in self.pocket_diagnoses.values_mut() {
            d.derivation_seq = self.session_derivation_seq.0;
        }
        if redo.is_none() {
            self.pocket_export_ok.clear();
        }
        // Adaptive entry side „Automatisch“: the stock side without clamping.
        let fixture_boxes: Vec<Aabb> = self
            .fixture_ids(scene)
            .iter()
            .filter_map(|id| world_aabb_of(scene, *id))
            .collect();
        for job in &mut jobs {
            // Safety distance for entries from outside: the session value.
            if job.entry.outside_clearance.is_none() {
                job.entry.outside_clearance = self.entry_outside_clearance;
            }
            if job.entry.side == crate::cam::operations::EntrySide::Auto {
                if let Some(st) = &job.stock_aabb {
                    job.entry.side = free_entry_side(st, &fixture_boxes);
                }
            }
        }
        // Attach additive GeometrySnapshot per job body (identity only).
        for job in &mut jobs {
            if let Some(snap) = self.body_geometry_snapshots.get(&job.feature.body_id) {
                job.geometry_snapshot = Some(snap.clone());
            }
        }
        for op in engine.operations.iter_mut().filter(|o| again(o.id)) {
            op.toolpath_id = None;
            // Undo the downgrade of the previous run (Limited only; Infeasible
            // stays until validated again) and remember the starting point.
            use crate::cam::feasibility::FeasibilityStatus;
            if let Some(before) = op.feasibility_before_paths {
                if op.feasibility == FeasibilityStatus::Limited {
                    op.feasibility = before;
                }
            }
            op.feasibility_before_paths = Some(op.feasibility);
            // Drop prior path-reject notes so a re-run does not accumulate duplicates.
            op.strategy_notes.retain(|n| {
                !crate::i18n::starts_with_key(n, PATH_REJECTED_NOTE)
                    && !crate::i18n::starts_with_key(n, "toolpath_gen.inner_edges_left_out")
                    && !crate::i18n::starts_with_key(n, "toolpath_gen.relief_rows")
                    && !crate::i18n::starts_with_key(n, "toolpath_gen.relief_even")
                    && !crate::i18n::starts_with_key(n, "toolpath_gen.relief_even_none")
                    && !crate::i18n::starts_with_key(n, "toolpath_gen.relief_even_ball")
                    && !crate::i18n::starts_with_key(n, NOTHING_TO_CUT_NOTE)
                    && !crate::i18n::starts_with_key(n, UNDERSIZED_NOTE)
                    && !crate::i18n::starts_with_key(n, FREE_PART_NOTE)
                    && !crate::i18n::starts_with_key(n, FREE_PIECE_NOTE)
                    && !crate::i18n::starts_with_key(n, OPEN_COUNTERSINK_NOTE)
                    && !crate::i18n::starts_with_key(n, OPEN_STEP_NOTE)
                    && !crate::i18n::starts_with_key(n, BORE_FINISH_NOTE)
                    && !crate::i18n::starts_with_key(n, "vcarve.note")
                    && !crate::i18n::starts_with_key(n, "vcarve.tool_limits")
                    && !crate::i18n::starts_with_key(n, "wrap.vcarve_note")
                    && !crate::i18n::starts_with_key(n, "wrap.engrave_note")
                    && !crate::i18n::starts_with_key(n, "pocket.gui.engine")
                    && !crate::i18n::starts_with_key(n, "pocket.balance.line")
                    && !crate::i18n::starts_with_key(n, "pocket.gui.balance_unproven")
                    && !n.starts_with("POCKET_")
                    && !crate::i18n::starts_with_key(n, crate::cam::entry_calc::KEY_FIGURE_PREFIX_KEY)
                    && !crate::i18n::starts_with_key(n, crate::cam::engagement_angle::NOTE_PREFIX_KEY)
            });
        }
        let mut ok = 0usize;
        let mut err = 0usize;
        let mut nothing = 0usize;
        // Stufenfräsen without a point: its cutter does not get to the face.
        let mut out_of_reach: Vec<(OperationId, crate::scene::object_id::FeatureId, String)> = Vec::new();
        let mut last_err = String::new();
        let mut first_id: Option<ToolpathId> = None;
        // Cumulative rest stock across Face / Stock / Adaptive / Pocket / Contour.
        // Remap HF when consecutive rest jobs use different CutFrames (F5-B / Phase 9).
        let mut rest_hf: Option<HeightField> = None;
        let mut current_rest_frame: Option<CutFrame> = None;
        // M36 — material for the entry / engagement guard: stock minus every
        // *accepted* milling path (all strategies, incl. slots and drills).
        let mut guard_hf: Option<HeightField> = None;
        // The guard's and the planning field's fields of the frames left
        // behind (setups in other rotary positions, see `switch_frame`).
        let mut guard_kept: Vec<HeightField> = Vec::new();
        let mut rest_kept: Vec<HeightField> = Vec::new();
        // Accepted paths in plan order: material state of the engagement measurement.
        let mut engagement_priors: Vec<crate::cam::engagement_angle::PriorCut> = Vec::new();
        // Accepted paths with their removal profile: replayed on the fine
        // guard field of a 3D finishing (accepted 2026-12-08).
        // The mantles cut so far (Mantel abtragen, the rotary axis turning):
        // everything after them starts at the finished mantle.
        let mut mantles: Vec<crate::cam::mantle::CutMantle> = Vec::new();
        let mut guard_priors: Vec<GuardPrior> = Vec::new();
        let mut kept_fine = KeptFineField::default();
        let mut engagement_warned = 0usize;
        // The plate is material for planning and guard: floors below the stock
        // underside exist, and the stepdown limit holds in it too.
        let plan_stock = self.stock.clone().map(|mut s| {
            s.lowered(self.plate.map_or(0.0, |p| p.thickness));
            s
        });
        // W1.2 — productive material state in plan order (`RestVolume3D`, same
        // grid and carve as `rebuild_rest3d_timed`). Pocket export release is
        // decided on this balance; the pocket HeightField is planning-only.
        // M48: carved with every accepted path of the plan.
        // M47 — part gouge check for every generated path (finished part mesh
        // along vertical rays over the stock window). A part that cannot be
        // checked: no path, the reason with every operation. No part at all
        // (neither document nor scene has one): nothing to check against here,
        // the release for export asks for it.
        let (gouge_checker, part_refusal) = match self.part_checker(scene, doc) {
            Ok(c) => (c, None),
            Err(why) => (None, Some(why)),
        };
        // Part bodies that touch: their features are found one body at a
        // time, a cut into the neighbour is told as such.
        let touching = if gouge_checker.is_some() {
            crate::cam::touching_bodies::TouchingBodies::of_parts(scene, doc)
        } else {
            Default::default()
        };
        let mut cuts_in_neighbour = 0usize;
        // M48 — the 3D rest volume follows the whole plan (was: only up to the
        // last pocket); Z-axis rest-top queries read its exact Z-dexels.
        let mut plan_rest3d: Option<RestVolume3D> = self.stock.as_ref().map(|stock| {
            RestVolume3D::from_stock_ex(
                stock,
                self.rest3d_max_cell_mm,
                self.rest3d_max_cells_per_axis.max(8),
            )
        });
        // The same without the paths along a normal the spindle cannot take
        // (shown, never milled); `None` as long as there are none: then
        // `plan_rest3d` is it.
        let mut spindle_rest3d: Option<RestVolume3D> = None;
        let mut spindle_cut = false;
        // A path was left out of it with no pocket to come that asks for it.
        let mut spindle_open = false;
        let spindle_tilt = crate::cam::machine_kinematics::MACHINE_PARALLEL_MAX_DEG.to_radians().cos();
        // Through features end in the plate, when there is one.
        let mut plate_refusals = HashMap::new();
        for job in &mut jobs {
            self.drill_through_tube_wall(scene, job);
            if let Err(why) = self.extend_into_plate(job) {
                plate_refusals.insert(job.operation_id, why);
            }
        }
        // An engraving goes as deep as wanted, but not through the stock.
        for job in &jobs {
            let (Some(stock), Some(op)) = (self.stock.as_ref(), engine.operation(job.operation_id)) else {
                continue;
            };
            let why = engine.feature(job.feature.feature_id).and_then(|f| crate::cam::engrave_template::through_stock(op, f, &stock.of_body(f.body_id).aabb));
            if let Some(why) = why {
                plate_refusals.entry(job.operation_id).or_insert(why);
            }
        }
        // A drawing laid on ends at the part's edge.
        if jobs.iter().any(crate::cam::part_edge::concerns) {
            let parts = parts_as_they_stand(scene, doc);
            for job in jobs.iter_mut().filter(|j| crate::cam::part_edge::concerns(j)) {
                let ended = match &parts {
                    Ok(Some(parts)) => crate::cam::part_edge::end_at(job, parts),
                    Ok(None) => Ok(()),
                    Err(why) => Err(why.clone()),
                };
                if let Err(why) = ended {
                    plate_refusals.entry(job.operation_id).or_insert(why);
                }
            }
        }
        // Nothing is machined on a fixture, a reference or the raw stock.
        for job in &jobs {
            if let Err(why) = assert_machined_body(scene, job.feature.body_id) {
                plate_refusals.entry(job.operation_id).or_insert(why);
            }
        }
        // 3D roughing paths accepted so far: what each left on the part.
        let mut rough3d_left_done: Vec<f64> = Vec::new();
        let mut finish_job;
        // Blind holes whose floor was milled flat (Bohrungsgrund planen,
        // path accepted) earlier in this run.
        let mut floored: std::collections::HashSet<crate::scene::object_id::FeatureId> = std::collections::HashSet::new();
        let mut bore_job;
        let mut turn_job;
        let mut mesh_job;
        let mut taken_job;
        if let Some(s) = resumed.take() {
            (rest_hf, current_rest_frame, guard_hf) = (s.rest_hf, s.rest_frame, s.guard_hf);
            (guard_kept, rest_kept, kept_fine) = (s.guard_kept, s.rest_kept, s.kept_fine);
            (engagement_priors, guard_priors, mantles) = (s.engagement_priors, s.guard_priors, s.mantles);
            (plan_rest3d, spindle_rest3d) = (s.rest3d, s.spindle_rest3d);
            (spindle_cut, spindle_open) = (s.spindle_cut, s.spindle_open);
            (rough3d_left_done, floored, ok) = (s.rough3d_left_done, s.floored, s.ok);
        }
        // The material as it stands, for a later pass of one operation.
        macro_rules! state_now {
            () => {
                parked::PassState {
                    rest_hf: rest_hf.clone(),
                    rest_frame: current_rest_frame,
                    guard_hf: guard_hf.clone(),
                    guard_kept: guard_kept.clone(),
                    rest_kept: rest_kept.clone(),
                    kept_fine: kept_fine.clone(),
                    engagement_priors: engagement_priors.clone(),
                    guard_priors: guard_priors.clone(),
                    mantles: mantles.clone(),
                    rest3d: plan_rest3d.clone(),
                    spindle_rest3d: spindle_rest3d.clone(),
                    spindle_cut,
                    spindle_open,
                    rough3d_left_done: rough3d_left_done.clone(),
                    floored: floored.clone(),
                    ok,
                }
            };
        }
        let mut stopped = false;
        for (job_i, job) in jobs.iter().enumerate().take(end).skip(start) {
            if job_i > start && jobs[job_i - 1].operation_id != job.operation_id {
                self.note_state(jobs[job_i - 1].operation_id, state_now!());
            }
            #[cfg(test)]
            self.computed.push(job.operation_id);
            // Finished in an earlier clamping (a bore drilled through): no
            // path again.
            if let Some(done) = engine
                .feature(job.feature.feature_id)
                .filter(|f| !f.stable_key.is_empty())
                .and_then(|f| self.done_in_earlier_clamping.get(&f.stable_key))
                .cloned()
            {
                nothing += 1;
                if let Some(op) = engine.operation_mut(job.operation_id) {
                    op.toolpath_id = None;
                    op.strategy_notes.push(t!("session.nothing_to_cut", reason = t!("session.done_in_clamping", what = done)).into());
                }
                continue;
            }
            // 3D finishing after 3D roughing whose paths all came before it:
            // the steps they really left (cleared → one intermediate level)
            // instead of a whole stepdown — entries start lower, the guard
            // allows only that engagement.
            let job = {
                use crate::cam::operations::OperationKind as K;
                let before = jobs[..job_i].iter().filter(|j| j.operation_kind == K::ThreeDRoughing).count();
                if job.operation_kind == K::ThreeDFinishing && before > 0 && rough3d_left_done.len() == before {
                    let left = rough3d_left_done.iter().copied().fold(0.0_f64, f64::max);
                    finish_job = job.clone();
                    let mut p = finish_job.threed_finish.clone().unwrap_or_else(|| crate::cam::toolpath_gen::threed_params_for_job(&finish_job));
                    p.rest_above_part_mm = Some(left + 0.6);
                    finish_job.threed_finish = Some(p);
                    let own = engine.operation(job.operation_id).map_or(finish_job.stepdown, |o| o.stepdown);
                    finish_job.stepdown = own.max(left + crate::cam::engagement_guard::DEPTH_TOL_MM);
                    #[cfg(test)]
                    {
                        self.last_finish_rest = Some((left, finish_job.stepdown));
                    }
                    &finish_job
                } else {
                    job
                }
            };
            // Reiben / Gewindefräsen / Gewindebohren in a blind hole whose
            // drill point was milled out before: down to the floor (the
            // engine stopped them where the drilled bore has its full Ø).
            let job = {
                use crate::cam::operations::OperationKind as K;
                let full = job.feature.depth.max(0.0);
                if matches!(job.operation_kind, K::Reaming | K::ThreadMilling | K::Tapping)
                    && floored.contains(&job.feature.feature_id)
                    && job.depth > 1e-6
                    && job.depth < full - 1e-6
                {
                    let own = engine.operation(job.operation_id).map_or(0.0, |o| o.depth);
                    bore_job = job.clone();
                    bore_job.depth = if own > 1e-6 { own.min(full) } else { full };
                    &bore_job
                } else {
                    job
                }
            };
            // Profil drehfräsen after the roughing of the same profile: the
            // material its path really left.
            let job = match job.wrap.as_ref() {
                Some(w) if job.operation_kind == crate::cam::operations::OperationKind::ProfileTurning => {
                    match self.turned_stock_before(engine, job.operation_id, w) {
                        Some(t) => {
                            turn_job = job.clone();
                            if let Some(w) = turn_job.wrap.as_mut() {
                                w.turned = Some(t);
                            }
                            &turn_job
                        }
                        None => job,
                    }
                }
                _ => job,
            };
            if let Some(p) = &self.gen_progress {
                // Cancelled: the paths made so far stay, the rest is not computed.
                if p.cancelled() {
                    stopped = true;
                    break;
                }
                let name = engine.operation(job.operation_id).map_or_else(String::new, |o| o.name.clone());
                p.at(job_i - start, name);
            }
            let unchecked = part_refusal.as_ref().filter(|_| !has_own_part_check(job.operation_kind));
            if let Some(reason) = plate_refusals.get(&job.operation_id).or(unchecked) {
                err += 1;
                last_err = reason.clone();
                if let Some(op) = engine.operation_mut(job.operation_id) {
                    use crate::cam::feasibility::FeasibilityStatus;
                    op.toolpath_id = None;
                    op.strategy_notes.push(t!("session.path_rejected", reason = reason));
                    if op.feasibility != FeasibilityStatus::Infeasible {
                        op.feasibility = FeasibilityStatus::Limited;
                    }
                }
                continue;
            }
            // M81 — key figures of the operation (assumed data sheet values,
            // capped entry slope, inconsistent limits, stepdown vs. flutes).
            // Not for the plasma torch (no flutes, no ramps).
            if job.operation_kind != crate::cam::operations::OperationKind::PlasmaCutting {
                let entries = !(matches!(
                    job.operation_kind,
                    crate::cam::operations::OperationKind::Drilling | crate::cam::operations::OperationKind::CenterDrilling
                ) && !job.helix_bore);
                let notes = crate::cam::entry_calc::key_figure_notes(
                    job.entry.slope,
                    job.stepdown,
                    &job.tool,
                    entries,
                );
                if let Some(op) = engine.operation_mut(job.operation_id) {
                    for n in notes {
                        if !op.strategy_notes.contains(&n) {
                            op.strategy_notes.push(n);
                        }
                    }
                }
            }
            // M33 — a bore under a counterbore is drilled only after its Senkstufe
            // has an exportable pocket path earlier in plan order. Otherwise the
            // drill would rapid into unmilled counterbore material (the finished-part
            // B-Rep does not contain it, so the classical swept check cannot see it).
            if let Some(reason) = counterbore_drill_block(engine, &self.pocket_export_ok, job) {
                err += 1;
                last_err = reason.clone();
                counterbore_drill_finding(engine, job, &reason);
                if let Some(op) = engine.operation_mut(job.operation_id) {
                    op.toolpath_id = None;
                    op.strategy_notes.push(t!("session.path_rejected", reason = reason));
                    use crate::cam::feasibility::FeasibilityStatus;
                    if matches!(
                        op.feasibility,
                        FeasibilityStatus::Feasible | FeasibilityStatus::Unknown
                    ) {
                        op.feasibility = FeasibilityStatus::Limited;
                    }
                }
                continue;
            }
            let mut pending_pocket_diag: Option<crate::cam::pocket_strategy::PocketGuiDiagnosis> =
                None;
            let id = ToolpathId(self.ids.next());
            // M46: slots and drilling also read the planning rest and record
            // their removal (previously later operations never saw it).
            let use_rest = matches!(
                job.operation_kind,
                crate::cam::operations::OperationKind::FaceMilling
                    | crate::cam::operations::OperationKind::StockClearing
                    | crate::cam::operations::OperationKind::AdaptiveClearing
                    | crate::cam::operations::OperationKind::PocketMilling
                    | crate::cam::operations::OperationKind::ContourMilling
                    | crate::cam::operations::OperationKind::ThreeDFinishing
                    | crate::cam::operations::OperationKind::ThreeDRoughing
                    | crate::cam::operations::OperationKind::SlotMilling
                    | crate::cam::operations::OperationKind::Drilling
                    | crate::cam::operations::OperationKind::CenterDrilling
                    | crate::cam::operations::OperationKind::Chamfering
            );
            let job_frame = crate::cam::toolpath_gen::cut_frame_for_job(job);
            if let Some(stock) = plan_stock.as_ref() {
                match guard_hf.as_mut() {
                    None => {
                        guard_hf = Some(HeightField::from_stock_in_frame(
                            stock,
                            self.plan_field_resolution(),
                            &job_frame,
                        ));
                    }
                    Some(hf) => {
                        if !hf.frame_matches(&job_frame) {
                            hf.switch_frame(stock, &job_frame, self.plan_field_resolution(), &mut guard_kept);
                        }
                    }
                }
            }
            if let Some(hf) = guard_hf.as_mut() {
                mantles.iter().for_each(|m| hf.limit_to_mantle(m));
            }
            // Taschen / Nut / Taschen-Kontur start below the material left in
            // their outline (accepted 2026-12-05): the cumulative material of
            // the guard, its highest point (M36 — no layer more than ap).
            let job_lowered;
            let sloped = engine.feature(job.feature.feature_id).is_some_and(|f| f.is_tube_window());
            let top = guard_hf.as_ref().and_then(|hf| outline_material_top(job, hf, &job_frame, sloped || job.corners.is_some()));
            // „Wand schlichten“: the allowance stands as high as the roughing
            // began, too thin for the field's cells to show it.
            let wall_allowance = self.allowance_top(engine, job, job_frame.z);
            let top = match wall_allowance {
                Some(h) => top.map(|s| s.max(h)),
                None => top,
            };
            let job = match top {
                Some(s) => {
                    let mut j = job.clone();
                    j.feature.material_top_axis = Some(s);
                    job_lowered = j;
                    &job_lowered
                }
                None => job,
            };
            // Ecken nacharbeiten: what stands there now, finely — no air cuts
            // on an open side or above a face milled before.
            let with_material;
            let job = if job.corners.is_some() {
                let mut j = job.clone();
                // (Layers from the highest material the fine field shows.)
                let fine = plan_stock.as_ref().and_then(|st| fine_guard_field(job.feature.bounds, &job.tool, st, &job_frame, &guard_priors, &mantles, &mut kept_fine));
                if let Some(h) = fine.as_ref().and_then(|f| outline_material_top(job, &f.field, &job_frame, true)) {
                    j.feature.material_top_axis = j.feature.material_top_axis.map(|t| t.max(h));
                }
                if let Some(c) = j.corners.as_mut() {
                    c.material = fine.map(|f| std::sync::Arc::new(f.field));
                }
                with_material = j;
                &with_material
            } else {
                job
            };
            // Gravieren / V-Carving start at the stock top, not at the coarse
            // field's; a mantle cut before is known exactly.
            let on_mantle;
            let job = match job.feature.bounds.and_then(|b| {
                let reach = job.tool.diameter * 0.5 + ENGRAVING_FIELD_MARGIN_MM;
                mantles.iter().filter_map(|m| m.top_over(&b, job_frame.z, reach)).min_by(f64::total_cmp)
            }) {
                Some(top) => {
                    let mut j = job.clone();
                    j.feature.cleared_top_axis = Some(top);
                    on_mantle = j;
                    &on_mantle
                }
                None => job,
            };
            // Restored when the guard rejects a path whose generation already
            // advanced the planning field (regional pocket stock).
            let rest_snapshot = rest_hf.clone();
            let rest_frame_snapshot = current_rest_frame;
            if use_rest {
                if let Some(stock) = plan_stock.as_ref() {
                    match rest_hf.as_mut() {
                        None => {
                            rest_hf = Some(HeightField::from_stock_in_frame(
                                stock,
                                self.plan_field_resolution(),
                                &job_frame,
                            ));
                            current_rest_frame = Some(job_frame);
                        }
                        Some(hf) => {
                            if !hf.frame_matches(&job_frame) {
                                hf.switch_frame(stock, &job_frame, self.plan_field_resolution(), &mut rest_kept);
                                current_rest_frame = Some(job_frame);
                            }
                        }
                    }
                }
            }
            if let Some(hf) = rest_hf.as_mut() {
                mantles.iter().for_each(|m| hf.limit_to_mantle(m));
            }
            // M48 — Z-axis face / slot / contour / drill jobs read the remaining
            // material top from the plan's 3D rest volume (exact Z per dexel,
            // max over each field cell); other jobs keep the planning field.
            let rest3d_field = if use_rest
                && matches!(
                    job.operation_kind,
                    crate::cam::operations::OperationKind::FaceMilling
                        | crate::cam::operations::OperationKind::SlotMilling
                        | crate::cam::operations::OperationKind::ContourMilling
                        | crate::cam::operations::OperationKind::Drilling
                        | crate::cam::operations::OperationKind::CenterDrilling
                )
                && job_frame.z.dot(DVec3::Z) > 0.999_999
            {
                match (plan_rest3d.as_ref(), self.stock.as_ref()) {
                    (Some(vol), Some(stock)) => {
                        let mut hf = rest3d_top_field(vol, stock, self.plan_field_resolution(), &job_frame);
                        // Its cells beside the turned cut stand over it.
                        mantles.iter().for_each(|m| hf.limit_to_mantle(m));
                        Some(hf)
                    }
                    _ => None,
                }
            } else {
                None
            };
            // 3D finishing of a part's surface: where the roughing left more
            // than one pass may take (a hollow narrower than its cutter), or
            // the B-Rep passes find no way or cut into the part (short
            // passes on small roundings, straight between their points), rows over the triangles go down in layers
            // instead (2026-12-27). Checked like every path.
            let mut brep_finish = None;
            let mut over_triangles = false;
            let mut job = job;
            // Made from the same inputs before: not made again. Everything
            // below judges it and takes its material as of a new one.
            let mut taken = take_over.remove(&job.operation_id);
            if taken.as_ref().is_some_and(|t| t.made.over_triangles) {
                taken_job = job.clone();
                if finish_over_triangles(&mut taken_job) {
                    job = &taken_job;
                    over_triangles = true;
                } else {
                    taken = None;
                }
            }
            if taken.is_none() && job.operation_kind == crate::cam::operations::OperationKind::ThreeDFinishing
                && job.relief.is_none()
                && !job.rest_finish
                && !job.pencil
                && use_rest
                && job.threed_finish.as_ref().is_some_and(|p| !p.region_faces.is_empty())
            {
                let made = crate::cam::toolpath_gen::generate_with_rest(job, id, rest_hf.as_ref());
                #[cfg(test)]
                let made = made.map(|mut tp| {
                    tp.points.iter_mut().for_each(|p| p.position.z -= self.sink_surface_finish_mm);
                    tp
                });
                let fine = plan_stock.as_ref().and_then(|st| fine_guard_field(job.feature.bounds, &job.tool, st, &job_frame, &guard_priors, &mantles, &mut kept_fine));
                let into_part = matches!(&made, Ok(tp) if gouge_checker.as_deref().is_some_and(|c| {
                    c.check(tp, job.tool.diameter * 0.5, crate::cam::toolpath_gen::cut_approach_for_job(job), RemovalProfile::from_tool(&job.tool), job.tool.flute_length).is_some()
                }));
                // (Judged on the field the guard below takes.)
                let one_axis = guard_priors.iter().all(|(_, _, _, a)| a.dot(job_frame.z) > 1.0 - 1e-9);
                use crate::cam::engagement_guard::{GuardRules, check_toolpath_engagement_rules, strip_depth_mm};
                let refused = into_part || match (&made, &fine) {
                    (Ok(tp), Some(_)) if !one_axis => {
                        guard_hf.as_ref().is_some_and(|ghf| check_toolpath_engagement_rules(tp, ghf, &self.guard_params(job, false), GuardRules::STEPDOWN).is_some())
                    }
                    (Ok(tp), Some(f)) => {
                        let mut params = self.guard_params(job, false);
                        params.removal_step = f.step;
                        params.strip_depth = Some(strip_depth_mm(&job.tool));
                        check_toolpath_engagement_rules(tp, &f.field, &params, GuardRules::STEPDOWN).is_some()
                    }
                    (Err(ToolpathGenError::EmptyPath), Some(_)) => true,
                    _ => false,
                };
                mesh_job = job.clone();
                if refused && finish_over_triangles(&mut mesh_job) {
                    job = &mesh_job;
                    over_triangles = true;
                    if let Some(op) = engine.operation_mut(job.operation_id) {
                        let note: String = if into_part { t!("session.finish_over_triangles_part") } else { t!("session.finish_over_triangles") }.into();
                        if !op.strategy_notes.contains(&note) {
                            op.strategy_notes.push(note);
                        }
                    }
                } else {
                    brep_finish = Some(made);
                }
            }
            // A relief: its fine field (generation and guard alike).
            let relief_fine = plan_stock
                .as_ref()
                .filter(|_| job.relief.is_some() && !matches!(job.operation_kind, crate::cam::operations::OperationKind::WrappedVCarving | crate::cam::operations::OperationKind::WrappedEngraving))
                .and_then(|st| fine_guard_field(job.feature.bounds, &job.tool, st, &job_frame, &guard_priors, &mantles, &mut kept_fine));
            let rest_arg = if use_rest {
                relief_fine.as_ref().map(|f| &f.field).or(rest3d_field.as_ref()).or(rest_hf.as_ref())
            } else {
                None
            };
            // Phase 14.32.5 — PocketMilling uses run_pocket_strategy (regional).
            // Classic generate_with_rest only on explicit Unsupported fallback.
            let mut pocket_rest_already_applied = false;
            // (A cutter wider than the pocket: one groove, no regions.)
            let is_taken = taken.is_some();
            let pocket_gen = if let Some(t) = taken {
                let mut tp = t.path;
                tp.id = id;
                if let (Some(rest), Some(mut d)) = (t.made.pocket_rest.clone(), t.diagnosis) {
                    // As after the regional engine: locked until the balance
                    // below decides.
                    (d.toolpath_id, d.derivation_seq) = (Some(id), self.session_derivation_seq.0);
                    self.pocket_export_ok.insert(id, false);
                    pending_pocket_diag = Some(d);
                    rest_hf = Some(rest);
                    current_rest_frame = Some(job_frame);
                    pocket_rest_already_applied = true;
                }
                #[cfg(test)]
                self.taken_over.push(job.operation_id);
                Ok(tp)
            } else if job.tool_anyway.is_none() && matches!(
                job.operation_kind,
                crate::cam::operations::OperationKind::PocketMilling
            ) {
                match plan_stock.as_ref() {
                    None => Err(ToolpathGenError::KeepOutCollision(
                        t!("session.pocket_no_stock").into(),
                    )),
                    Some(stock_box) => {
                        let table_bb = self
                            .checked_table_object()
                            .and_then(|oid| world_aabb_of(scene, oid));
                        let fixture_bbs = self.fixture_shapes(scene);
                        let epoch = self.session_derivation_seq;
                        // 3+1: a setup in a rotary position runs its pocket in
                        // the cut frame (accepted 2026-12-06).
                        let position = job.setup_id.and_then(|sid| engine.setup(sid)).and_then(|st| st.rotary_position);
                        let turned = position.is_some_and(|p| p.angle_deg.abs() >= 1e-9);
                        let placement = crate::cam::machine_kinematics::MachinePlacement::of(
                            position,
                            &engine.machine_kinematics,
                            engine.wcs.frame(crate::cam::wcs::WcsSlot::G54),
                        );
                        let attempt = |stock_box: &crate::cam::stock::StockBox| {
                            let pocket_gen_for = |j: &crate::cam::toolpath_job::ToolpathJobSpec| {
                                use crate::cam::pocket_strategy as ps;
                                let (op, table) = (j.operation_id, table_bb.as_ref());
                                if turned {
                                    ps::gui_bridge::generate_pocket_in_rotary_position(j, id, op, stock_box, rest_arg, epoch, table, &fixture_bbs, &placement)
                                } else {
                                    ps::generate_pocket_for_gui(j, id, op, stock_box, rest_arg, epoch, table, &fixture_bbs)
                                }
                            };
                            // Entry from outside through open sides (accepted
                            // 2026-12-05): entry points from the material state
                            // now; the path is kept only when the regional engine
                            // (collision incl. table / fixtures), the entry guard
                            // and the part check accept it — else the path as
                            // before (helix / ramp inside).
                            let outside = guard_hf
                                .as_ref()
                                .and_then(|ghf| open_side_entry_job(job, ghf))
                                .and_then(|je| match pocket_gen_for(&je) {
                                    o @ (crate::cam::pocket_strategy::PocketPathOutcome::Accepted { .. }
                                    | crate::cam::pocket_strategy::PocketPathOutcome::ClassicFallback { .. }) => {
                                        let tp = match &o {
                                            crate::cam::pocket_strategy::PocketPathOutcome::Accepted { toolpath, .. }
                                            | crate::cam::pocket_strategy::PocketPathOutcome::ClassicFallback { toolpath, .. } => toolpath,
                                            _ => unreachable!(),
                                        };
                                        let params = self.guard_params(&je, false);
                                        let guard_ok = guard_hf.as_ref().is_some_and(|ghf| {
                                            crate::cam::engagement_guard::check_toolpath_engagement(tp, ghf, &params).is_none()
                                        });
                                        let zones = crate::cam::toolpath_gen::dogbone_zones_world(&je);
                                        let part_ok = gouge_checker.as_ref().is_none_or(|c| {
                                            let check = |c: &crate::cam::part_gouge::PartGougeChecker| {
                                                c.check(
                                                    tp,
                                                    je.tool.diameter * 0.5,
                                                    crate::cam::toolpath_gen::cut_approach_for_job(&je),
                                                    RemovalProfile::from_tool(&je.tool),
                                                    je.tool.flute_length,
                                                )
                                                .is_none()
                                            };
                                            if zones.is_empty() { check(c) } else { check(&c.without_disks(&zones)) }
                                        });
                                        (guard_ok && part_ok).then_some(o)
                                    }
                                    _ => None,
                                });
                            outside.unwrap_or_else(|| pocket_gen_for(job))
                        };
                        let mut outcome = attempt(stock_box);
                        // Refused against the whole stock: once more against
                        // the material the operations before really left (a
                        // facing that took the stock above the pocket). Not
                        // known: the refusal stands.
                        if matches!(outcome, crate::cam::pocket_strategy::PocketPathOutcome::Rejected { .. })
                            && spindle_cut
                            && !turned
                            && self.rotary_mount.is_none()
                            && job_frame.z.dot(DVec3::Z) > 0.999_999
                        {
                            let plate = self.stock.as_ref().map(|s| [stock_box.aabb.min.z, s.aabb.min.z]);
                            let left = spindle_rest3d
                                .as_ref()
                                .or(plan_rest3d.as_ref())
                                .and_then(|vol| Self::stock_of_rest(vol, plate));
                            if let Some(left) = left {
                                outcome = attempt(&left);
                            }
                        }
                        match outcome {
                            crate::cam::pocket_strategy::PocketPathOutcome::Accepted {
                                toolpath: tp,
                                diagnosis,
                                stock,
                            }
                            | crate::cam::pocket_strategy::PocketPathOutcome::ClassicFallback {
                                toolpath: tp,
                                diagnosis,
                                stock,
                            } => {
                                // Export stays locked until the RestVolume3D
                                // balance below decides (W1.2, fail-closed).
                                self.pocket_export_ok.insert(id, false);
                                pending_pocket_diag = Some(diagnosis);
                                // Authoritative pocket stock HF → cumulative rest.
                                rest_hf = Some(stock.heightfield);
                                current_rest_frame = Some(job_frame);
                                pocket_rest_already_applied = true;
                                Ok(tp)
                            }
                            crate::cam::pocket_strategy::PocketPathOutcome::Rejected {
                                diagnosis,
                            } => {
                                self.pocket_diagnoses
                                    .insert(job.operation_id, diagnosis.clone());
                                if let Some(op) = engine.operation_mut(job.operation_id) {
                                    for line in diagnosis.lines_de() {
                                        op.strategy_notes.push(line);
                                    }
                                    op.toolpath_id = None;
                                    use crate::cam::feasibility::FeasibilityStatus;
                                    if matches!(
                                        op.feasibility,
                                        FeasibilityStatus::Feasible | FeasibilityStatus::Unknown
                                    ) {
                                        op.feasibility = FeasibilityStatus::Limited;
                                    }
                                }
                                Err(ToolpathGenError::KeepOutCollision(diagnosis.message))
                            }
                        }
                    }
                }
            } else if let Some(name) = finishing_without_path(engine, job.operation_id) {
                // Its rest is all the finishing had to take, far more than
                // one pass may: minutes for a path that is refused.
                Err(ToolpathGenError::InvalidContour(t!("session.rest_finish_without_finish", name = name)))
            } else {
                brep_finish.unwrap_or_else(|| crate::cam::toolpath_gen::generate_with_rest(job, id, rest_arg))
            };
            // A rest of an earlier clamping (2026-12-23): its path cuts
            // only where the stock that clamping left still is.
            let rest_op = engine.operation(job.operation_id).is_some_and(|o| o.rest_of.is_some()) && job.wcs.tool_axis().z > 1.0 - 1e-9;
            let after_cuts = job.operation_kind == crate::cam::operations::OperationKind::ThreeDRoughing
                && job.relief.is_none()
                && ok > 0
                && job.wcs.tool_axis().z > 1.0 - 1e-9;
            let pocket_gen = match pocket_gen {
                // (Trimmed when it was made.)
                Ok(tp) if is_taken => Ok(tp),
                Ok(mut tp) if rest_op => {
                    self.trim_to_taken_stock(plan_rest3d.as_ref(), &mut tp, &job.tool);
                    Ok(tp)
                }
                // 3D roughing plans its levels from the full stock: where the
                // operations before cleared it, it cut air (2026-12-28).
                Ok(mut tp) if after_cuts => {
                    if let (Some(rest), Some(ghf)) = (plan_rest3d.as_ref(), guard_hf.as_ref()) {
                        let full = tp.clone();
                        let (cx, cy) = ghf.cell_size_xy();
                        self.trim_to_rest(rest, &mut tp, &job.tool, job.entry.outside_clearance_mm(job.tool.diameter), cx.max(cy));
                        // An entry the guard does not take: as it was.
                        if tp.has_cutting_move()
                            && crate::cam::engagement_guard::check_toolpath_engagement(&tp, ghf, &self.guard_params(job, false)).is_some()
                        {
                            tp = full;
                        }
                    }
                    Ok(tp)
                }
                // A window in a tube: its flat layers only where the round
                // wall is.
                Ok(mut tp) if sloped => {
                    if let (Some(stock), Some(ghf)) = (self.stock.as_ref().filter(|s| s.bore() > 0.0), guard_hf.as_ref()) {
                        let full = tp.clone();
                        let cuts = crate::cam::stock::trim_path_to_wall(&mut tp, &job.tool, stock, &job_frame, crate::cam::toolpath_gen::stepdown(job));
                        if !cuts || crate::cam::engagement_guard::check_toolpath_engagement(&tp, ghf, &self.guard_params(job, false)).is_some() {
                            tp = full;
                        }
                    }
                    Ok(tp)
                }
                other => other,
            };
            match pocket_gen {
                Ok(tp) if rest_op && !tp.has_cutting_move() => {
                    nothing += 1;
                    self.pocket_export_ok.remove(&id);
                    self.pocket_diagnoses.remove(&job.operation_id);
                    rest_hf = rest_snapshot;
                    current_rest_frame = rest_frame_snapshot;
                    if let Some(op) = engine.operation_mut(job.operation_id) {
                        op.toolpath_id = None;
                        op.strategy_notes.push(t!("session.nothing_to_cut", reason = t!("session.rest_out_of_reach")).into());
                    }
                }
                // Pockets keep their own release (material balance).
                // On the stock an earlier clamping left: a path that touches
                // none of it was milled there already.
                Ok(tp)
                    if job.operation_kind != crate::cam::operations::OperationKind::PocketMilling
                        && tp.has_cutting_move()
                        && job.wcs.tool_axis().z > 1.0 - 1e-9
                        && self.taken_stock_misses(plan_rest3d.as_ref(), &tp, &job.tool) =>
                {
                    nothing += 1;
                    if let Some(op) = engine.operation_mut(job.operation_id) {
                        op.toolpath_id = None;
                        op.strategy_notes.push(t!("session.nothing_to_cut", reason = t!("session.nothing_to_cut_earlier_clamping")).into());
                    }
                }
                Ok(tp)
                    if !tp.has_cutting_move()
                        && job.operation_kind
                            != crate::cam::operations::OperationKind::PocketMilling =>
                {
                    nothing += 1;
                    // Earlier operations on the same feature that have a path.
                    let feature = engine.operation(job.operation_id).map(|o| o.feature_id);
                    let by: Vec<String> = engine
                        .operation_order
                        .iter()
                        .enumerate()
                        .take_while(|(_, o)| **o != job.operation_id)
                        .filter_map(|(i, o)| engine.operation(*o).map(|o| (i, o)))
                        .filter(|(_, o)| {
                            Some(o.feature_id) == feature && o.toolpath_id.is_some()
                        })
                        .map(|(i, o)| format!("{}. {}", i + 1, o.name))
                        .collect();
                    if let Some(op) = engine.operation_mut(job.operation_id) {
                        op.toolpath_id = None;
                        op.strategy_notes.push(if by.is_empty() {
                            t!("session.nothing_to_cut", reason = t!("session.nothing_to_cut_no_material"))
                        } else {
                            t!("session.nothing_to_cut", reason = t!("session.nothing_to_cut_removed_by", ops = by.join(", ")))
                        });
                    }
                }
                Ok(mut tp) => {
                    // The rapids at the setup's safe height, before the checks.
                    if let (Some(z), Some(stock)) = (self.clearance_z_active(), self.stock.as_ref()) {
                        if crate::cam::safe_height::applies(job.operation_kind, &tp) {
                            crate::cam::safe_height::lift(&mut tp, job_frame.z, crate::cam::safe_height::along(z, stock, job_frame.z));
                        }
                    }
                    // Read before the notes move to the operation (after it
                    // every 3D roughing counted as cleared, 2026-12-15).
                    let steps_cleared = crate::cam::toolpath_gen::rough3d::steps_cleared(&tp);
                    let made_notes = tp.notes.clone();
                    // Notes of the generator (material left standing, …).
                    if !tp.notes.is_empty() {
                        if let Some(op) = engine.operation_mut(job.operation_id) {
                            for n in std::mem::take(&mut tp.notes) {
                                if !op.strategy_notes.contains(&n) {
                                    op.strategy_notes.push(n);
                                }
                            }
                        }
                    }
                    // M36 — binding entry / engagement rules before anything else
                    // uses this path (fail-closed without a stock model).
                    // M70: helix boring is milling (helix entry) — no axial drill
                    // exemption, the entry guard applies in full.
                    let drilling = matches!(
                        job.operation_kind,
                        crate::cam::operations::OperationKind::Drilling | crate::cam::operations::OperationKind::CenterDrilling
                    ) && !job.helix_bore;
                    let verdict = match guard_hf.as_ref() {
                        // 4-axis simultaneous (Abwickeln): the height field
                        // cannot follow the turning axis — the wrapped path's
                        // own check (layers, ramps, rapids outside the stock).
                        // Profil drehfräsen: its own check on the profile and
                        // the material the roughing left.
                        // Plasma: the torch pierces and cuts the kerf — no
                        // milling engagement (its path runs half the kerf
                        // beside every contour by construction).
                        _ if job.operation_kind == crate::cam::operations::OperationKind::PlasmaCutting => None,
                        _ if job.operation_kind == crate::cam::operations::OperationKind::ProfileTurning => match job.wrap.as_ref() {
                            Some(w) => crate::cam::toolpath_gen::profile_turning::check(
                                w,
                                &job.tool,
                                job.rough_finish == crate::cam::operations::RoughFinish::Finish,
                                crate::cam::toolpath_gen::stepdown(job),
                                crate::cam::entry_calc::effective_entry_slope(job.entry.slope, &job.tool).0,
                                &tp,
                            ),
                            None => Some(t!("wrap.no_axis").to_string()),
                        },
                        // Rundum 3D: radial axis, rapids outside (the tips
                        // are dropped on the part by construction).
                        _ if job.operation_kind == crate::cam::operations::OperationKind::RotaryMesh => match job.wrap.as_ref() {
                            Some(w) => crate::cam::rotary_mesh::check_mesh_path(&tp, w.clear_radius()),
                            None => Some(t!("wrap.no_axis").to_string()),
                        },
                        _ if tp.is_simultaneous() => match job.wrap.as_ref() {
                            Some(w) => crate::cam::toolpath_gen::wrapped_floor_for(job.operation_kind, job.depth, w, &job.tool, &tp).map_or_else(Some, |floor| crate::cam::wrap::check_wrapped_path(
                                &tp,
                                floor,
                                w.layer_top(crate::cam::toolpath_gen::tool_radius(job)),
                                w.rapid_radius(job.operation_kind, crate::cam::toolpath_gen::tool_radius(job)),
                                crate::cam::toolpath_gen::stepdown(job),
                                // A point is fed in along the V.
                                if crate::cam::wrap::fed_along_the_v(job.operation_kind, &job.tool) {
                                    f64::INFINITY
                                } else {
                                    crate::cam::entry_calc::effective_entry_slope(job.entry.slope, &job.tool).0
                                },
                            )),
                            None => Some(t!("wrap.no_axis").to_string()),
                        },
                        None => Some(
                            t!("session.engagement_no_stock").to_string(),
                        ),
                        // The feature's depth says nothing about the stock
                        // still above it (a boss in a pocket nobody cleared).
                        Some(ghf) if buried_below_reach(job, &tp, ghf, &engine.features).is_some() => {
                            buried_below_reach(job, &tp, ghf, &engine.features)
                        }
                        // M57 — axial entry only with a tool that may cut axially.
                        Some(_) if drilling && !job.tool.may_enter_axially() => Some(t!(
                            "session.plunge_not_center_cutting",
                            tool = job.tool.name
                        )),
                        // Gravieren (accepted 2026-12-06): the shared field's
                        // cells (stock / resolution, ~1.6 mm) are wider than a
                        // Ø1 cutter, which then never clears a cell — the guard
                        // runs on a fine field of the full stock around the
                        // engraving (≤ 128 cells over it; full stock: safe side).
                        Some(_) if matches!(
                            job.operation_kind,
                            crate::cam::operations::OperationKind::Engraving | crate::cam::operations::OperationKind::VCarving
                        )
                            && plan_stock.is_some()
                            && job.feature.bounds.is_some() =>
                        {
                            let stock = plan_stock.as_ref().unwrap();
                            let fb = job.feature.bounds.unwrap();
                            let m = job.tool.diameter * 0.5 + ENGRAVING_FIELD_MARGIN_MM;
                            let axis = job_frame.z;
                            let mut sub = stock.aabb;
                            for k in 0..3 {
                                if axis[k].abs() > 0.5 {
                                    continue;
                                }
                                sub.min[k] = sub.min[k].max(fb.min[k] - m);
                                sub.max[k] = sub.max[k].min(fb.max[k] + m);
                            }
                            let local = stock.window(sub);
                            let mut fine = HeightField::from_stock_in_frame(&local, 128, &job_frame);
                            mantles.iter().for_each(|m| fine.limit_to_mantle(m));
                            let mut params = self.guard_params(job, drilling);
                            params.removal_step = (sub.size().max_element() / 128.0).max(0.02);
                            crate::cam::engagement_guard::check_toolpath_engagement(&tp, &fine, &params)
                                .map(|v| v.message_de())
                        }
                        // Relief (2026-12-14): the shared field's cells (the
                        // stock over 64, 6 mm on a 400 mm relief) are wider than
                        // the cutters — a cell a pass ran beside stayed as it was
                        // and the next ramp there counted as a plunge. Every rule
                        // on a fine field over the relief, every accepted path
                        // replayed on it.
                        Some(_) if relief_fine.is_some()
                            && matches!(
                                job.operation_kind,
                                crate::cam::operations::OperationKind::ThreeDRoughing
                                    | crate::cam::operations::OperationKind::ThreeDFinishing
                            ) =>
                        {
                            let FineGuardField { field: fine, step, .. } = relief_fine.as_ref().unwrap();
                            let mut params = self.guard_params(job, drilling);
                            params.removal_step = *step;
                            params.strip_depth = Some(crate::cam::engagement_guard::strip_depth_mm(&job.tool));
                            // The rows of a ball follow the surface down
                            // steeper than an entry may, never deeper than
                            // the finishing's limit (what stands higher they
                            // take back and forth, 2026-12-15).
                            if job.operation_kind == crate::cam::operations::OperationKind::ThreeDFinishing
                                && job.tool.kind == crate::cam::tool::ToolKind::BallMill
                            {
                                params.row_depth = Some(params.stepdown);
                            }
                            crate::cam::engagement_guard::check_toolpath_engagement(&tp, fine, &params).map(|v| v.message_de())
                        }
                        // 3D-Schlichten (accepted 2026-12-08): the shared
                        // field's cells (~1.3 mm) on a steep free-form wall
                        // stand for material up to a millimetre higher than
                        // the steps the roughing left — the stepdown is
                        // measured on a fine field around the feature, every
                        // accepted path replayed on it. Paths from another
                        // tool axis cannot be replayed: the shared field then.
                        Some(ghf) if job.operation_kind == crate::cam::operations::OperationKind::ThreeDFinishing
                            && plan_stock.is_some()
                            && job.feature.bounds.is_some()
                            && guard_priors.iter().all(|(_, _, _, a)| a.dot(job_frame.z) > 1.0 - 1e-9) =>
                        {
                            let stock = plan_stock.as_ref().unwrap();
                            let FineGuardField { field: fine, step, covers: sub } =
                                fine_guard_field(job.feature.bounds, &job.tool, stock, &job_frame, &guard_priors, &mantles, &mut kept_fine)
                                    .expect("bounds and axis checked above");
                            let mut params = self.guard_params(job, drilling);
                            params.removal_step = step;
                            // The field shows the narrow rest at the rim of
                            // the cutter too: judged as on a relief.
                            params.strip_depth = Some(crate::cam::engagement_guard::strip_depth_mm(&job.tool));
                            // Entries on the shared field (as every path);
                            // the stepdown on the fine one, beyond it on
                            // the shared one.
                            use crate::cam::engagement_guard::{GuardRules, check_toolpath_engagement_rules};
                            let shared = self.guard_params(job, drilling);
                            check_toolpath_engagement_rules(&tp, ghf, &shared, GuardRules::ENTRY)
                                .or_else(|| check_toolpath_engagement_rules(&tp, &fine, &params, GuardRules::STEPDOWN))
                                .or_else(|| {
                                    check_toolpath_engagement_rules(&tp, ghf, &shared, GuardRules::STEPDOWN).filter(|v| {
                                        let l = job_frame.local(v.at_world);
                                        let (lo, hi) = (job_frame.local(sub.min), job_frame.local(sub.max));
                                        let inside = |k: usize| l[k] >= lo[k].min(hi[k]) && l[k] <= lo[k].max(hi[k]);
                                        !(inside(0) && inside(1))
                                    })
                                })
                                .map(|v| v.message_de())
                        }
                        Some(ghf) => {
                            let params = self.guard_params(job, drilling);
                            crate::cam::engagement_guard::check_toolpath_engagement(
                                &tp, ghf, &params,
                            )
                            .and_then(|v| {
                                super::judged_on_fine_field(v, ghf.cell_size_xy(), &tp, job, &params, plan_stock.as_ref(), &job_frame, (&guard_priors, &mantles))
                            })
                            // What stands in a corner is narrower than the
                            // shared field's cells: nothing of it is seen
                            // there. Its layers are judged on the fine one,
                            // too.
                            .or_else(|| {
                                use crate::cam::engagement_guard::{GuardRules, check_toolpath_engagement_rules};
                                job.corners.as_ref()?;
                                let fine = plan_stock.as_ref().and_then(|st| fine_guard_field(job.feature.bounds, &job.tool, st, &job_frame, &guard_priors, &mantles, &mut kept_fine))?;
                                let params = crate::cam::engagement_guard::GuardParams { removal_step: fine.step, ..params };
                                check_toolpath_engagement_rules(&tp, &fine.field, &params, GuardRules::STEPDOWN)
                            })
                            .map(|v| v.message_de())
                            .map(|v| {
                                // A chamfer needs the opening or the outside
                                // beside its edge cleared.
                                if job.operation_kind == crate::cam::operations::OperationKind::Chamfering {
                                    t!("session.clear_beside_chamfer", v = v)
                                } else {
                                    v
                                }
                            })
                        }
                    };
                    // M47 — a path that cuts into the finished part is refused.
                    // Profil drehfräsen, plasma and Rundum 3D bring their own.
                    let own_zone = gouge_checker.as_deref().and_then(|c| part_check_for_job(job, c));
                    let verdict = verdict.or_else(|| {
                        own_zone.as_ref().or(gouge_checker.as_deref()).filter(|_| !has_own_part_check(job.operation_kind)).and_then(|c| {
                            c.check(
                                &tp,
                                job.tool.diameter * 0.5,
                                crate::cam::toolpath_gen::cut_approach_for_job(job),
                                RemovalProfile::from_tool(&job.tool),
                                job.tool.flute_length,
                            )
                            .map(|h| match touching.cut_in_neighbour(job.feature.body_id, h.at) {
                                Some((other, own)) if h.kind == crate::cam::part_gouge::GougeKind::Cut => {
                                    cuts_in_neighbour += 1;
                                    t!("session.cut_in_touching_body", other = other, own = own, gouge = h.message_de())
                                }
                                _ => h.message_de(),
                            })
                        })
                    });
                    // Around a boss: the usual cause is material nobody cleared.
                    let verdict = verdict.map(|v| {
                        if job.operation_kind
                            == crate::cam::operations::OperationKind::ContourMilling
                            && job.feature.kind == crate::cam::feature::FeatureKind::Boss
                        {
                            t!("session.clear_around_boss", v = v)
                        } else {
                            v
                        }
                    });
                    if let Some(reason) = verdict {
                        err += 1;
                        last_err = reason.clone();
                        engagement_guard_finding(engine, job, &reason);
                        self.pocket_export_ok.remove(&id);
                        self.pocket_diagnoses.remove(&job.operation_id);
                        rest_hf = rest_snapshot;
                        current_rest_frame = rest_frame_snapshot;
                        if let Some(op) = engine.operation_mut(job.operation_id) {
                            op.toolpath_id = None;
                            op.strategy_notes.push(t!("session.path_rejected", reason = reason));
                            use crate::cam::feasibility::FeasibilityStatus;
                            if matches!(
                                op.feasibility,
                                FeasibilityStatus::Feasible | FeasibilityStatus::Unknown
                            ) {
                                op.feasibility = FeasibilityStatus::Limited;
                            }
                        }
                        continue;
                    }
                    let guard_tp = std::sync::Arc::new(tp.clone());
                    let seq = engine
                        .operation_order
                        .iter()
                        .position(|oid| *oid == job.operation_id)
                        .map(|i| i + 1)
                        .unwrap_or(ok + 1);
                    let op_name = engine
                        .operation(job.operation_id)
                        .map(|o| o.name.as_str())
                        .unwrap_or(t!("session.path_default_name"));
                    tp.name = format!("{seq}. {op_name}");
                    // Thread: only inside the core hole (the crests stay material).
                    let radius = crate::cam::thread::removal_radius(job).unwrap_or(job.tool.diameter * 0.5);
                    let step = self
                        .stock
                        .as_ref()
                        .map(|s| (s.size().x / self.plan_field_resolution() as f64).max(0.2))
                        .unwrap_or(1.0);
                    // A turning tool axis (4-axis simultaneous) is no cut of
                    // the field's one axis: its material stays, as for the
                    // guard's prior cuts (else the next layers start below
                    // material the guard still counts).
                    if use_rest && !pocket_rest_already_applied && !tp.is_simultaneous() {
                        if let Some(hf) = rest_hf.as_mut() {
                            let profile =
                                crate::cam::heightfield::RemovalProfile::from_tool(&job.tool);
                            // Append only — no virgin-stock reset between ops.
                            // BallMill axis = cut approach (feature normal / CutFrame +Z).
                            let cut_z = crate::cam::toolpath_gen::cut_approach_for_job(job);
                            hf.apply_toolpath_append_with_profile_ex(
                                &tp,
                                1.0,
                                radius,
                                step,
                                profile,
                                Some(cut_z),
                            );
                        }
                    }
                    // Phase 14.1 — central quality for GUI (display only; no release/export).
                    // Must run before add_toolpath moves `tp`.
                    // Not for the faces of a free-form feature (accepted
                    // 2026-12-08): quality and refinement judge the whole
                    // part — every other face would count as unfinished.
                    if matches!(
                        job.operation_kind,
                        crate::cam::operations::OperationKind::ThreeDFinishing
                    ) && job.threed_finish.as_ref().is_none_or(|p| p.region_faces.is_empty())
                    {
                        if let Some(brep) = job.brep_path.as_ref() {
                            let params = job.threed_finish.clone().unwrap_or_else(|| {
                                let mut p =
                                    crate::cam::threed_finishing::ThreeDFinishingParams::default();
                                p.z_step_mm = job.stepdown.max(0.05);
                                p.stepover_mm = Some(job.stepover.max(0.05));
                                p.retract_clearance_mm = job.clearance.max(1.0);
                                p
                            });
                            let profile = RemovalProfile::from_tool(&job.tool);
                            // Phase 14.4 — domain summary for GUI (central analysis).
                            {
                                let analysis = crate::cam::threed_finishing::surface_domain::analyze_brep_surfaces(
                                    brep,
                                    params.classify_uv_frac,
                                    params.chord_tol_mm.max(0.1),
                                );
                                let part =
                                    crate::cam::threed_finishing::surface_domain::partition_regions(
                                        &analysis,
                                        &job_frame,
                                        &job.tool,
                                        profile,
                                        params.thresholds,
                                        &[],
                                    );
                                self.last_surface_domain_faces = Some(analysis.n_faces);
                                self.last_surface_domain_regions = Some(part.regions.len());
                                self.last_surface_domain_reachable = Some(part.n_reachable);
                            }
                            let q = crate::cam::threed_finishing::assess_finishing_quality(
                                crate::cam::threed_finishing::FinishingQualityInput {
                                    brep,
                                    toolpath: &tp,
                                    frame: &job_frame,
                                    params: &params,
                                    profile,
                                    tool_radius: radius,
                                    flute_length: job.tool.flute_length.max(0.0),
                                    stock: self.stock.as_ref(),
                                    keepouts: &[],
                                },
                            );
                            self.last_finishing_quality = Some(q);
                            if params.enable_quality_refine {
                                let mut limits =
                                    crate::cam::threed_finishing::RefinementLimits::default();
                                limits.enabled = true;
                                let rr = crate::cam::threed_finishing::refine_finishing(
                                    crate::cam::threed_finishing::RefineInput {
                                        brep,
                                        toolpath: &tp,
                                        frame: &job_frame,
                                        params: &params,
                                        limits: &limits,
                                        profile,
                                        tool_radius: radius,
                                        flute_length: job.tool.flute_length.max(0.0),
                                        feed: job.feed_rate,
                                        spindle_rpm: job.spindle_rpm,
                                        stock: self.stock.as_ref(),
                                        keepouts: &[],
                                    },
                                );
                                if matches!(
                                    rr.outcome,
                                    crate::cam::threed_finishing::RefineOutcome::TargetReached
                                        | crate::cam::threed_finishing::RefineOutcome::ImprovedButIncomplete
                                ) {
                                    tp = rr.refined_toolpath.clone();
                                    self.last_finishing_quality = Some(rr.final_quality.clone());
                                }
                                self.last_finishing_refinement = Some(rr);
                            }
                        }
                    }
                    // Refined afterwards it is another path than the generator's.
                    let refined = self.last_finishing_refinement.is_some();
                    if let Err(e) = self.add_toolpath(tp, scene) {
                        err += 1;
                        last_err = e.to_string();
                        if let Some(mut d) = pending_pocket_diag.take() {
                            d.apply_material_balance(None);
                            d.exportable = false;
                            if let Some(op) = engine.operation_mut(job.operation_id) {
                                op.strategy_notes.extend(d.lines_de());
                            }
                            self.pocket_diagnoses.insert(job.operation_id, d);
                        }
                        continue;
                    }
                    if !refined {
                        let pocket_rest = rest_hf.as_ref().filter(|_| pocket_rest_already_applied).cloned();
                        let made = parked::Made { notes: made_notes, over_triangles, pocket_rest };
                        self.path_made.insert(id, std::sync::Arc::new(made));
                    }
                    self.toolpath_frames.insert(id, job_frame);
                    self.toolpath_tool_radius.insert(id, radius);
                    // Actual flute length only — no radius heuristic inventing length.
                    self.toolpath_flute_length
                        .insert(id, job.tool.flute_length.max(0.0));
                    let profile = RemovalProfile::from_tool(&job.tool);
                    self.toolpath_removal_profile.insert(id, profile);
                    // W1.2 — advance the productive material state and decide
                    // the pocket release on it.
                    let mut balance = None;
                    if let Some(vol) = plan_rest3d.as_mut() {
                        {
                            let footprint = pending_pocket_diag.as_ref().and_then(|d| {
                                d.material_region
                                    .clone()
                                    // What stays for „Wand schlichten“ is
                                    // not this operation's to take.
                                    .map(|r| r.without_allowance(job.corners.as_ref().map_or(0.0, |c| c.leave)))
                                    .map(|r| (r, d.material_reach_radius_mm))
                            });
                            // 3+1: the region is in the job frame (pocket
                            // axis = its +Z, accepted 2026-12-06).
                            let turned = job_frame.z.z < 1.0 - 1e-6
                                && job
                                    .setup_id
                                    .and_then(|sid| engine.setup(sid))
                                    .and_then(|st| st.rotary_position)
                                    .is_some_and(|p| p.angle_deg.abs() >= 1e-9);
                            let sample = |vol: &crate::cam::rest_volume3d::RestVolume3D,
                                          r: &crate::cam::pocket_strategy::PocketRegion,
                                          reach: f64| {
                                if turned {
                                    crate::cam::pocket_strategy::material_balance::pocket_volume_above_floor_rest3d_in_frame(
                                        vol,
                                        r,
                                        Some(reach),
                                        &job_frame,
                                    )
                                } else {
                                    crate::cam::pocket_strategy::pocket_volume_above_floor_rest3d(vol, r, Some(reach))
                                }
                            };
                            // A stock an earlier setup left (2026-12-23): on
                            // the plan's coarse grid its walls hold cells the
                            // cutter never meets, and a rest of a few mm³
                            // drowns in them. The balance is then drawn on a
                            // fine grid around the pocket: the stock's own
                            // columns, less what this plan took before.
                            let mut fine = if turned && job.corners.is_none() && wall_allowance.is_none() { None } else { footprint.as_ref().and_then(|(r, _)| {
                                (!turned).then(|| self.fine_pocket_volume(vol, r)).flatten().or_else(|| {
                                    // (Likewise what only a corner or the
                                    // thin allowance on the walls holds.)
                                    let cell = match &job.corners {
                                        Some(c) => c.cell_mm(0.5 * job.tool.diameter),
                                        None => wall_allowance.map(|_| WALL_BALANCE_CELL_MM)?,
                                    };
                                    // (Turned, the region is in the job frame.)
                                    let ring: Vec<DVec3> = r.outer_polyline.iter().map(|p| if turned { job_frame.world(*p) } else { *p }).collect();
                                    self.fine_corner_volume(&ring, job_frame.z, cell, &guard_priors)
                                })
                            }) };
                            let before = match fine.as_ref() {
                                Some(f) => footprint.as_ref().and_then(|(r, reach)| sample(f, r, *reach)),
                                None => footprint.as_ref().and_then(|(r, reach)| sample(vol, r, *reach)),
                            };
                            // A turning tool axis (4-axis simultaneous): its
                            // material stays, as for the guard's prior cuts —
                            // the faces after it start at the material the
                            // guard counts. A mantle the guard knows
                            // (`mantles`): it is taken off here too.
                            if let Some(path) = self.toolpaths.get(&id).filter(|p| p.mantle.is_some() || !p.is_simultaneous()) {
                                let flute = job.tool.flute_length.max(0.0);
                                if turned || job_frame.z.dot(DVec3::Z) >= spindle_tilt {
                                    spindle_cut = true;
                                    if let Some(s) = spindle_rest3d.as_mut() {
                                        s.apply_toolpath_append(path, 1.0, radius, job_frame.z, profile, flute);
                                    }
                                } else if spindle_rest3d.is_none() {
                                    if jobs[job_i + 1..].iter().any(|j| j.operation_kind == crate::cam::operations::OperationKind::PocketMilling) {
                                        spindle_rest3d = Some(vol.clone());
                                    } else {
                                        spindle_open = true;
                                    }
                                }
                                vol.apply_toolpath_append(
                                    path,
                                    1.0,
                                    radius,
                                    job_frame.z,
                                    profile,
                                    job.tool.flute_length.max(0.0),
                                );
                                if let Some(f) = fine.as_mut() {
                                    let flute = job.tool.flute_length.max(0.0);
                                    if job.corners.is_some() || wall_allowance.is_some() {
                                        Self::carve_near(f, path, radius, job_frame.z, profile, flute);
                                    } else {
                                        f.apply_toolpath_append(path, 1.0, radius, job_frame.z, profile, flute);
                                    }
                                }
                            }
                            let after = match fine.as_ref() {
                                Some(f) => footprint.as_ref().and_then(|(r, reach)| sample(f, r, *reach)),
                                None => footprint.as_ref().and_then(|(r, reach)| sample(vol, r, *reach)),
                            };
                            if let (Some(b), Some(a)) = (before, after) {
                                let cs = fine.as_ref().unwrap_or(vol).cell_size();
                                balance = Some(
                                    crate::cam::pocket_strategy::PocketMaterialBalance::from_samples(
                                        b,
                                        a,
                                        crate::cam::pocket_strategy::PocketBudget::default()
                                            .coverage_tolerance,
                                        [cs.x, cs.y, cs.z],
                                    ),
                                );
                            }
                        }
                    }
                    // No region to balance: the user accepted what the cutter
                    // leaves and takes; motions are checked at the export.
                    if job.tool_anyway.is_some() && job.operation_kind == crate::cam::operations::OperationKind::PocketMilling {
                        self.pocket_diagnoses.remove(&job.operation_id);
                        self.pocket_export_ok.insert(id, true);
                    }
                    if let Some(mut d) = pending_pocket_diag.take() {
                        d.apply_material_balance(balance);
                        eprintln!(
                            "POCKET_RELEASE op={} toolpath={} engine={:?} release={:?} exportable={} balance={}",
                            job.operation_id.0,
                            id.0,
                            d.engine_verdict,
                            d.verdict,
                            d.exportable,
                            d.material_balance
                                .map(|b| format!(
                                    "{:.3}/{:.1}mm3->{:.1}mm3",
                                    b.coverage.coverage_ratio,
                                    b.before.volume_mm3,
                                    b.after.volume_mm3
                                ))
                                .unwrap_or_else(|| "none".into())
                        );
                        self.pocket_export_ok.insert(id, d.exportable);
                        if let Some(op) = engine.operation_mut(job.operation_id) {
                            op.strategy_notes.extend(d.lines_de());
                        }
                        self.pocket_diagnoses.insert(job.operation_id, d);
                    }
                    if matches!(profile, RemovalProfile::Unsupported) {
                        if let Some(op) = engine.operation_mut(job.operation_id) {
                            let note = t!("session.cut_geometry_unsupported");
                            if !op
                                .strategy_notes
                                .iter()
                                .any(|n| n.contains("BullMill") || n.contains("Unsupported"))
                            {
                                op.strategy_notes.push(note.into());
                            }
                            use crate::cam::feasibility::FeasibilityStatus;
                            if matches!(
                                op.feasibility,
                                FeasibilityStatus::Feasible | FeasibilityStatus::Unknown
                            ) {
                                op.feasibility = FeasibilityStatus::Limited;
                            }
                        }
                    }
                    if matches!(job.tool.kind, crate::cam::tool::ToolKind::BallMill) {
                        let r = radius;
                        if job.tool.flute_length + 1e-9 < r {
                            if let Some(op) = engine.operation_mut(job.operation_id) {
                                op.strategy_notes.push(t!(
                                    "session.ball_flute_too_short",
                                    flute = format!("{:.3}", job.tool.flute_length),
                                    r = format!("{r:.3}")
                                ));
                                use crate::cam::feasibility::FeasibilityStatus;
                                op.feasibility = FeasibilityStatus::Infeasible;
                            }
                        }
                    }
                    self.toolpath_playback_order.push(id);
                    // Radial engagement along the path (flat end mills, milling only):
                    // a warning for the cutting data, never a refusal.
                    let axis = crate::cam::toolpath_gen::cut_approach_for_job(job);
                    // A turning tool axis (4-axis simultaneous) is no case
                    // for this one-axis measure (it read the mantle's far
                    // side as depth): `check_wrapped_path` guards it.
                    if !drilling
                        && !guard_tp.is_simultaneous()
                        && job.operation_kind != crate::cam::operations::OperationKind::ThreeDFinishing
                        && job.operation_kind != crate::cam::operations::OperationKind::PlasmaCutting
                        && RemovalProfile::from_tool(&job.tool) == RemovalProfile::FlatEnd
                    {
                        if let Some(stock) = plan_stock.as_ref() {
                            // Cutting values laid out for a full slot (Nut,
                            // Tasche, Kontur, Stock-Räumen: ae = Dc in
                            // `formula_ae`): every engagement up to the slot is
                            // within them — no warning (2026-12-05; the
                            // „Vollnut … gelten dort nicht“ note was a false
                            // alarm there).
                            let full_slot_design = engine.operation(job.operation_id).is_some_and(|o| {
                                crate::cam::cutting_data::formula_ae(o, job.tool.diameter)
                                    .is_some_and(|(ae, _)| ae >= job.tool.diameter - 1e-9)
                            });
                            let stepover = if full_slot_design {
                                job.tool.diameter
                            } else {
                                engine
                                    .operation(job.operation_id)
                                    .map(|o| o.stepover)
                                    .unwrap_or(job.tool.diameter)
                            };
                            if let Some(r) = crate::cam::engagement_angle::measure(
                                &guard_tp,
                                &job_frame,
                                stock,
                                &engagement_priors,
                                guard_hf.as_ref(),
                                job.tool.diameter * 0.5,
                                stepover.min(job.tool.diameter),
                            ) {
                                if r.overloaded() && !full_slot_design {
                                    engagement_warned += 1;
                                    let fz = engine.operation(job.operation_id).and_then(|o| {
                                        crate::cam::cutting_data::cut_data(o, &job.tool).map(|d| d.fz)
                                    });
                                    if let Some(op) = engine.operation_mut(job.operation_id) {
                                        for w in r.warnings_de(fz) {
                                            op.strategy_notes.push(format!(
                                                "{}{}",
                                                crate::i18n::tr(crate::cam::engagement_angle::NOTE_PREFIX_KEY),
                                                w.trim_start_matches(t!("engagement.lead_word"))
                                            ));
                                        }
                                    }
                                }
                                self.engagement_reports.insert(job.operation_id, r);
                            }
                        }
                    }
                    if job.operation_kind == crate::cam::operations::OperationKind::Drilling && job.helix_bore && job.start_depth.is_some() {
                        floored.insert(job.feature.feature_id);
                    }
                    if job.operation_kind == crate::cam::operations::OperationKind::ThreeDRoughing {
                        rough3d_left_done.push(crate::cam::toolpath_gen::rough3d::left_on_part_mm(job, steps_cleared));
                    }
                    let removal_r = crate::cam::thread::removal_radius(job).unwrap_or(job.tool.diameter * 0.5);
                    // A turning tool axis (4-axis simultaneous) is no prior
                    // cut of one axis: its material stays for these (safe side).
                    if !guard_tp.is_simultaneous() {
                    engagement_priors.push(crate::cam::engagement_angle::PriorCut {
                        path: guard_tp.clone(),
                        radius: removal_r,
                        axis,
                    });
                    guard_priors.push((
                        guard_tp.clone(),
                        removal_r,
                        RemovalProfile::from_tool(&job.tool),
                        crate::cam::toolpath_gen::cut_approach_for_job(job),
                    ));
                    }
                    // M36 — accepted: its removal becomes material state for the guard.
                    if let Some(ghf) = guard_hf.as_mut() {
                        ghf.apply_toolpath_append_with_profile_ex(
                            &guard_tp,
                            1.0,
                            removal_r,
                            self.stock
                                .as_ref()
                                .map(|s| (s.size().x / self.plan_field_resolution() as f64).max(0.2))
                                .unwrap_or(1.0),
                            RemovalProfile::from_tool(&job.tool),
                            Some(crate::cam::toolpath_gen::cut_approach_for_job(job)),
                        );
                    }
                    mantles.extend(guard_tp.cut_mantle());
                    if let Some(op) = engine.operation_mut(job.operation_id) {
                        op.toolpath_id = Some(id);
                    }
                    if first_id.is_none() {
                        first_id = Some(id);
                    }
                    ok += 1;
                }
                Err(ToolpathGenError::EmptyPath) if job.steps => {
                    out_of_reach.push((job.operation_id, job.feature.feature_id, ToolpathGenError::EmptyPath.to_string()));
                    if let Some(op) = engine.operation_mut(job.operation_id) {
                        op.toolpath_id = None;
                    }
                }
                Err(e) => {
                    err += 1;
                    last_err = e.to_string();
                    // Keep-out / generation failure → op has no path; surface cause in GUI.
                    if let Some(op) = engine.operation_mut(job.operation_id) {
                        op.toolpath_id = None;
                        // Not machinable from the spindle (tilted face without a
                        // positioned setup): that is the cause, not the empty
                        // path it leads to (2026-12-05).
                        let kin = op
                            .strategy_notes
                            .iter()
                            .find(|n| crate::i18n::starts_with_key(n, "strategy.machine.kinematics") && (crate::i18n::contains_key(n, "kinematics.reach.kinematics_missing") || crate::i18n::contains_key(n, "kinematics.reach.no_rotary")))
                            .cloned();
                        let why = match kin {
                            Some(k) => format!("{} ({last_err})", k.split_once(": ").map_or(k.as_str(), |(_, r)| r).trim()),
                            None => last_err.clone(),
                        };
                        op.strategy_notes
                            .push(t!("session.path_rejected", reason = why));
                        use crate::cam::feasibility::FeasibilityStatus;
                        if matches!(
                            op.feasibility,
                            FeasibilityStatus::Feasible | FeasibilityStatus::Unknown
                        ) {
                            op.feasibility = FeasibilityStatus::Limited;
                        }
                    }
                }
            }
        }
        if end > start && !stopped {
            self.note_state(jobs[end - 1].operation_id, state_now!());
        }
        // A narrow slanted face the steps' cutter does not get to: the 3D
        // finishing after it took all of it (its path is checked for the depth
        // in the material) — nothing is missing. Without it the steps are.
        for (id, feature, e) in out_of_reach {
            use crate::cam::operations::OperationKind as K;
            let by = engine.operations.iter().find(|o| o.feature_id == feature && o.kind == K::ThreeDFinishing && !o.rest_finish && !o.pencil && o.toolpath_id.is_some()).map(|o| o.name.clone());
            let Some(op) = engine.operation_mut(id) else { continue };
            if let Some(by) = by {
                nothing += 1;
                op.strategy_notes.push(t!("session.nothing_to_cut", reason = t!("session.steps_out_of_reach", by = by)));
            } else {
                err += 1;
                op.strategy_notes.push(t!("session.path_rejected", reason = e));
                use crate::cam::feasibility::FeasibilityStatus;
                if matches!(op.feasibility, FeasibilityStatus::Feasible | FeasibilityStatus::Unknown) {
                    op.feasibility = FeasibilityStatus::Limited;
                }
                last_err = e;
            }
        }
        self.last_toolpath_gen_failed = err;
        // Keep session HF in sync with the cumulative generation state (for display).
        self.heightfield_frame = current_rest_frame;
        if let Some(hf) = rest_hf {
            self.heightfield = Some(hf);
            self.heightfield_progress_cached = -1.0;
            self.rebuild_occupancy();
            self.sync_octree_after_occupancy_change();
        }
        // Between the paths that stayed: playback in machining order.
        if redo.is_some() {
            let at = |t: &ToolpathId| engine.operation_order.iter().position(|id| engine.operation(*id).is_some_and(|o| o.toolpath_id == Some(*t))).unwrap_or(usize::MAX);
            self.toolpath_playback_order.sort_by_cached_key(at);
            first_id = self.toolpath_playback_order.first().copied();
        }
        // Activate first path in plan order; align HF frame to that path (Phase 9.2).
        if let Some(id) = first_id {
            self.active_toolpath = Some(id);
            self.playback.reset();
            if let Some(f) = self.toolpath_frames.get(&id).copied() {
                self.heightfield_frame = Some(f);
            }
            // Defer single-path rebuild until first seek/sync so the cumulative
            // rest mesh from generation remains until Home/End/scrub.
        }
        // The blocked regions of the jobs before: [`Self::sync_safety_overlay`]
        // takes the new ones.
        self.safety_overlay.clear();
        if ok == 0 && err > 0 && redo.is_none() {
            return Err(ToolpathGenError::EmptyPath);
        }
        let mut msg = t!("session.paths_generated", ok = ok, n = jobs.len());
        if nothing > 0 {
            msg.push_str(&t!("session.paths_nothing_to_cut", n = nothing));
        }
        if engagement_warned > 0 {
            msg.push_str(&t!("session.paths_engagement_warned", n = engagement_warned));
        }
        if err > 0 {
            msg.push_str(&t!("session.paths_errors", n = err, e = last_err));
        }
        if cuts_in_neighbour > 0 {
            let pairs: Vec<String> = touching.pairs().into_iter().map(|(a, b)| t!("session.touching_pair", a = a, b = b)).collect();
            msg.push_str(&t!("session.paths_touching_bodies", pairs = pairs.join(", ")));
        }
        Ok(msg)
    }
}

/// Material the rows of a 3D finishing leave between them, as it stands over
/// a tip on a slope up to about 45° [mm]; at most [`MAX_RIDGE_MM`].
fn row_ridge_mm(job: &crate::cam::toolpath_job::ToolpathJobSpec) -> f64 {
    let r = match job.tool.kind.normalize(job.tool.corner_radius) {
        crate::cam::tool::ToolKind::BallMill => 0.5 * job.tool.diameter,
        _ => job.tool.corner_radius,
    };
    let half = 0.5 * job.stepover.max(0.0);
    let ridge = if half < r { r - (r * r - half * half).sqrt() } else { MAX_RIDGE_MM };
    (1.5 * ridge).min(MAX_RIDGE_MM)
}

/// More than this is a rest, however far apart the rows were [mm].
const MAX_RIDGE_MM: f64 = 0.3;

/// Gives a 3D finishing the part's triangles and those of its faces: rows
/// over them, as on a relief, instead of the B-Rep passes. `false`: the part
/// or one of the faces could not be read, the job stays as it is.
fn finish_over_triangles(job: &mut crate::cam::toolpath_job::ToolpathJobSpec) -> bool {
    if job.relief.is_some() {
        return true;
    }
    let Some(p) = job.threed_finish.as_mut() else { return false };
    let Some(faces) = job.brep_path.as_deref().and_then(crate::cam::threed_finishing::top_map::brep_triangles) else { return false };
    let Some(region) = p.region_faces.iter().map(|&i| faces.get(i as usize)).collect::<Option<Vec<_>>>() else { return false };
    p.region_mesh = Some(std::sync::Arc::new(region.into_iter().flatten().copied().collect()));
    job.relief = Some(std::sync::Arc::new(faces.into_iter().flatten().collect()));
    true
}

/// The refused 3D finishing whose rest the 3D-Restschlichten `id` is for:
/// the ones before it on the same feature were all refused.
pub(super) fn finishing_without_path(engine: &CamEngine, id: crate::scene::object_id::OperationId) -> Option<String> {
    use crate::cam::operations::OperationKind as K;
    let rest = engine.operation(id).filter(|o| o.kind == K::ThreeDFinishing && o.rest_finish)?;
    let before: Vec<_> = engine
        .operation_order
        .iter()
        .take_while(|o| **o != id)
        .filter_map(|o| engine.operation(*o))
        .filter(|o| o.feature_id == rest.feature_id && o.kind == K::ThreeDFinishing && !o.rest_finish && !o.pencil && o.enabled)
        .collect();
    let refused = |o: &&crate::cam::operations::CamOperation| {
        o.toolpath_id.is_none() && o.strategy_notes.iter().any(|n| crate::i18n::starts_with_key(n, PATH_REJECTED_NOTE))
    };
    before.iter().all(refused).then(|| before.last().map(|o| o.name.clone()))?
}

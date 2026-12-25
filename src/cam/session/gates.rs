//! Export gates of holes and pockets: undersized bores, open steps, the pocket diagnosis.

use super::*;

impl CamSession {
    /// Bore that stays too small: the drill of `op` is thinner than the bore and
    /// no other current path on the same hole finishes it.
    pub fn undersized_hole(
        &self,
        engine: &CamEngine,
        op: &crate::cam::operations::CamOperation,
    ) -> Option<String> {
        let (d, bore) = self.unfinished_bore(engine, op)?;
        op.bore_finish.is_none().then(|| {
            t!("session.undersized_bore", d = format!("{d:.2}"), bore = format!("{bore:.2}"))
        })
    }

    /// M36 — parameters of the entry / engagement guard for `job`.
    pub(super) fn guard_params(&self, job: &crate::cam::toolpath_job::ToolpathJobSpec, drilling: bool) -> crate::cam::engagement_guard::GuardParams {
        crate::cam::engagement_guard::GuardParams {
            tool_radius: job.tool.diameter * 0.5,
            stepdown: job.stepdown,
            profile: RemovalProfile::from_tool(&job.tool),
            tool_axis_world: crate::cam::toolpath_gen::cut_approach_for_job(job),
            removal_step: self
                .stock
                .as_ref()
                .map(|s| (s.size().x / self.plan_field_resolution() as f64).max(0.2))
                .unwrap_or(1.0),
            // M57: operation Bohren AND an axially cutting tool. V-Carving
            // (accepted 2026-12-19): the point enters along the V and plunges
            // at each piece of centre line, as V-Carving does elsewhere; the
            // stepdown rule still holds.
            allow_plunge: (drilling && job.tool.may_enter_axially())
                || (job.operation_kind == crate::cam::operations::OperationKind::VCarving && job.tool.engraving_cone().is_some()),
            max_ramp_tan: 0.0,
            helix_min_ratio: 0.0,
            helix_max_ratio: None,
            outside_clearance: job.entry.outside_clearance_mm(job.tool.diameter),
            // Gewindefräsen: the thread ring is the cut.
            thread_ring: crate::cam::thread::ring_of(job)
                .map(|z| {
                    // A z-map has one height per column: the widest annulus.
                    let (r_in, r_out) = z.widest();
                    crate::cam::engagement_guard::ThreadRing { center_world: z.c, r_in, r_out }
                })
                // Reiben: the allowance ring is the cut, the core is judged.
                .or_else(|| crate::cam::reaming::ring_of(job)),
            row_depth: None,
            strip_depth: None,
        }
        .with_tool_limits(&job.tool)
    }

    /// Note on a bore that is brought to size elsewhere, with a plausibility
    /// warning.
    pub(super) fn bore_finish_note(
        &self,
        engine: &CamEngine,
        op: &crate::cam::operations::CamOperation,
    ) -> Option<String> {
        let (d, bore) = self.unfinished_bore(engine, op)?;
        let how = op.bore_finish?;
        let warn = how
            .warning(d, bore)
            .map_or(String::new(), |w| t!("session.bore_finish_warning", w = w));
        Some(t!(
            "session.bore_finish",
            how = how.label_de(),
            d = format!("{d:.2}"),
            bore = format!("{bore:.2}"),
            warn = warn
        ))
    }

    /// (drill Ø, bore Ø) of a drilled bore that stays too small.
    pub(super) fn unfinished_bore(
        &self,
        engine: &CamEngine,
        op: &crate::cam::operations::CamOperation,
    ) -> Option<(f64, f64)> {
        use crate::cam::operations::OperationKind as K;
        const TOL_MM: f64 = 0.05;
        if op.kind != K::Drilling || op.helix_bore {
            return None;
        }
        let f = engine.features.iter().find(|f| f.id == op.feature_id)?;
        if f.kind != crate::cam::feature::FeatureKind::Hole {
            return None;
        }
        // The bore itself is the narrowest step; wider ones are counterbores.
        let bore = f
            .hole_steps
            .iter()
            .map(|s| s.diameter)
            .filter(|d| *d > 1e-6)
            .reduce(f64::min)
            .unwrap_or(f.dimensions.primary);
        let drill = |o: &crate::cam::operations::CamOperation| {
            o.tool_id.and_then(|t| self.tools.get(&t)).map(|t| t.diameter)
        };
        let d = drill(op)?;
        if d >= bore - TOL_MM {
            return None;
        }
        let finished = engine.operations.iter().any(|o| {
            o.id != op.id
                && o.feature_id == op.feature_id
                && o.enabled
                && !self.outdated_ops.contains(&o.id)
                && o.toolpath_id.is_some_and(|t| self.toolpaths.contains_key(&t))
                && match o.kind {
                    K::Drilling => {
                        (o.helix_bore && !o.bore_floor) || drill(o).is_some_and(|d| (d - bore).abs() <= TOL_MM)
                    }
                    K::PocketMilling | K::ContourMilling => true,
                    // Reiben with a reamer of the bore's size.
                    K::Reaming => drill(o).is_some_and(|d| (d - bore).abs() <= TOL_MM),
                    _ => false,
                }
        });
        (!finished).then_some((d, bore))
    }

    /// Steps of the hole wider than its bore (counterbore, countersink) that no
    /// current operation machines, unless the operation says they are made
    /// elsewhere.
    pub fn open_hole_steps(
        &self,
        engine: &CamEngine,
        op: &crate::cam::operations::CamOperation,
    ) -> Option<String> {
        use crate::cam::operations::OperationKind as K;
        const TOL_MM: f64 = 0.05;
        if op.kind != K::Drilling || op.steps_elsewhere {
            return None;
        }
        let f = engine.features.iter().find(|f| f.id == op.feature_id)?;
        if f.kind != crate::cam::feature::FeatureKind::Hole {
            return None;
        }
        let bore = f
            .hole_steps
            .iter()
            .map(|s| s.diameter)
            .filter(|d| *d > 1e-6)
            .reduce(f64::min)?;
        let cone = f.taper_angle_deg.is_some();
        let made = |dia: f64| {
            engine.operations.iter().any(|o| {
                o.feature_id == op.feature_id
                    && o.enabled
                    && !self.outdated_ops.contains(&o.id)
                    && o.toolpath_id.is_some_and(|t| self.toolpaths.contains_key(&t))
                    && o.tool_id.and_then(|t| self.tools.get(&t)).is_some_and(|t| {
                        let chamfer = t.kind.normalize(t.corner_radius)
                            == crate::cam::tool::ToolKind::ChamferMill;
                        match o.kind {
                            _ if cone => chamfer,
                            K::Drilling => !o.helix_bore && (t.diameter - dia).abs() <= TOL_MM,
                            K::PocketMilling | K::ContourMilling => true,
                            _ => false,
                        }
                    })
            })
        };
        let open: Vec<String> = f
            .hole_steps
            .iter()
            .filter(|s| s.depth.abs() > 1e-6 && s.diameter > bore + TOL_MM && !made(s.diameter))
            .map(|s| format!("Ø{:.2}×{:.2}", s.diameter, s.depth.abs()))
            .collect();
        (!open.is_empty()).then(|| {
            if cone {
                t!("session.open_countersink", list = open.join(", "))
            } else {
                t!("session.open_step", list = open.join(", "))
            }
        })
    }

    /// Refuses the export of an undersized bore, see [`Self::undersized_hole`].
    pub fn assert_hole_export_allowed(
        &self,
        toolpath_id: ToolpathId,
        engine: &CamEngine,
    ) -> Result<(), String> {
        match engine
            .operations
            .iter()
            .find(|o| o.toolpath_id == Some(toolpath_id))
            .and_then(|o| {
                self.undersized_hole(engine, o)
                    .or_else(|| self.open_hole_steps(engine, o))
            })
        {
            Some(why) => Err(t!("session.export_blocked", why = why)),
            None => Ok(()),
        }
    }

    /// Phase 14.32.5 — refuse pocket NC export unless FullyMachined (+ diagnosis present).
    ///
    /// Non-pocket toolpaths return Ok(()). Missing diagnosis for a pocket-tagged
    /// toolpath is fail-closed.
    pub fn assert_pocket_export_allowed(
        &self,
        toolpath_id: ToolpathId,
        engine: Option<&CamEngine>,
    ) -> Result<(), String> {
        let is_pocket_op = engine
            .map(|e| {
                e.operations.iter().any(|op| {
                    op.toolpath_id == Some(toolpath_id)
                        && matches!(
                            op.kind,
                            crate::cam::operations::OperationKind::PocketMilling
                        )
                })
            })
            .unwrap_or(false);
        let has_diag = self
            .pocket_diagnoses
            .values()
            .any(|d| d.toolpath_id == Some(toolpath_id));
        if !is_pocket_op && !has_diag && !self.pocket_export_ok.contains_key(&toolpath_id) {
            return Ok(());
        }
        match self.pocket_export_ok.get(&toolpath_id).copied() {
            Some(true) => {
                if let Some(d) = self
                    .pocket_diagnoses
                    .values()
                    .find(|d| d.toolpath_id == Some(toolpath_id))
                {
                    if !d.exportable
                        || d.verdict
                            != crate::cam::pocket_strategy::PocketMachiningVerdict::FullyMachined
                    {
                        return Err(t!(
                            "session.pocket_export_blocked_verdict",
                            verdict = d.verdict.label_de(),
                            msg = d.message
                        ));
                    }
                }
                Ok(())
            }
            Some(false) => {
                let detail = self
                    .pocket_diagnoses
                    .values()
                    .find(|d| d.toolpath_id == Some(toolpath_id))
                    .map(|d| format!("{} — {}", d.verdict.label_de(), d.message))
                    .unwrap_or_else(|| t!("session.not_fully_machined").into());
                Err(t!("session.pocket_export_blocked", detail = detail))
            }
            None => {
                // E.g. after loading a project: the release lives with the
                // computed path (2026-12-05: say what to do).
                Err(t!("session.pocket_export_no_diagnosis").into())
            }
        }
    }

    /// Pocket diagnosis for the selected / active operation (GUI).
    pub fn pocket_diagnosis_for_op(
        &self,
        op: OperationId,
    ) -> Option<&crate::cam::pocket_strategy::PocketGuiDiagnosis> {
        self.pocket_diagnoses.get(&op)
    }
}

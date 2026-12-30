//! Rest material comparison and rest machining: candidates, preflight, the global rest plan.

use super::*;

impl CamSession {
    /// Occupancy-based Restmaterial display kind (Phase 12.1).
    pub fn rest_material_display(&self) -> RestMaterialDisplayKind {
        classify_rest_volume(self.rest3d.as_ref())
    }

    /// Remaining Occupancy fraction of virgin (0…1); `None` if no RestVolume3D.
    pub fn rest_material_remaining_fraction(&self) -> Option<f64> {
        self.rest3d.as_ref().map(remaining_fraction)
    }

    /// Drop a stale Phase 13.0 diagnosis (Occupancy / Seek / stock change).
    pub fn invalidate_rest_material_comparison(&mut self) {
        self.last_rest_material_comparison = None;
        self.surface.stale = true;
        self.invalidate_rest_machining();
    }

    /// Drop Phase 13.1/13.2/13.5 components / candidates / preflight / global plan.
    pub fn invalidate_rest_machining(&mut self) {
        self.rest_components.clear();
        self.rest_candidates.clear();
        self.last_rest_preflight = None;
        self.selected_rest_candidate = None;
        self.last_rest_component_extract_ms = 0.0;
        self.last_rest_candidate_eval_ms = 0.0;
        self.last_rest_preflight_ms = 0.0;
        self.rest_component_features.clear();
        self.last_rest_classify_ms = 0.0;
        // Keep abort reason on an existing plan for audit, but clear live ranking.
        if let Some(plan) = self.global_rest_plan.as_mut() {
            plan.ranked.clear();
            plan.sequence.clear();
        }
    }

    /// Resolve Sollgeometrie without inventing an assignment when ambiguous.
    /// Bodies that are stock, fixture or reference are never the target.
    pub fn resolve_sollgeometrie(&self, doc: &CadDocument, scene: &Scene) -> TargetGeometryResolve {
        let other = scene.unmachined_bodies();
        if other.is_empty() {
            return resolve_target_geometry(doc, self.target_geometry_body_ids.as_deref());
        }
        let asked = |b: &BodyId| self.target_geometry_body_ids.as_ref().is_none_or(|t| t.contains(b));
        let parts: Vec<BodyId> = doc.bodies.iter().map(|b| b.id).filter(|b| !other.contains(b) && asked(b)).collect();
        if parts.len() > 1 && self.target_geometry_body_ids.is_none() {
            return TargetGeometryResolve::Ambiguous { candidates: parts };
        }
        resolve_target_geometry(doc, Some(&parts))
    }

    /// Run Phase 13.0 Soll-/Ist-Vergleich for the current stable RestVolume3D.
    ///
    /// Does not mutate Occupancy. Refuses to publish when Restmaterial is stale
    /// (pending Seek) or Sollgeometrie is missing/ambiguous.
    pub fn run_rest_material_comparison(
        &mut self,
        doc: &CadDocument,
        scene: &Scene,
    ) -> Result<String, String> {
        if self.rest_material_stale || self.pending_seek_progress.is_some() {
            self.invalidate_rest_material_comparison();
            return Err(t!("session.rest_stale_seek_pending").into());
        }
        let rest = self
            .rest3d
            .as_ref()
            .ok_or_else(|| t!("session.no_rest_volume_seek").to_string())?;
        let stock = self
            .stock
            .as_ref()
            .ok_or_else(|| t!("session.no_stock_set").to_string())?;
        let resolve = self.resolve_sollgeometrie(doc, scene);
        let body_ids = match resolve {
            TargetGeometryResolve::Ok { body_ids } => body_ids,
            TargetGeometryResolve::Ambiguous { candidates } => {
                self.invalidate_rest_material_comparison();
                return Err(t!(
                    "session.target_ambiguous",
                    n = candidates.len(),
                    list = format!("{candidates:?}")
                ));
            }
            TargetGeometryResolve::Missing { reason } => {
                self.invalidate_rest_material_comparison();
                return Err(reason);
            }
        };
        let cmp = compare_rest_to_target(
            rest,
            stock,
            doc,
            scene,
            &body_ids,
            CompareOptions::default(),
        )?;
        let summary = cmp.summary_de();
        self.last_rest_material_comparison = Some(cmp);
        self.invalidate_rest_machining();
        Ok(summary)
    }

    /// Phase 13.1 — extract RemainingMaterial components from the current diagnosis.
    pub fn extract_rest_material_components(&mut self) -> Result<String, String> {
        if self.rest_material_stale || self.pending_seek_progress.is_some() {
            self.invalidate_rest_machining();
            return Err(t!("session.rest_stale_finish_seek").into());
        }
        let cmp = self
            .last_rest_material_comparison
            .as_ref()
            .ok_or_else(|| t!("session.no_diagnosis_compare").to_string())?;
        let rest = self
            .rest3d
            .as_ref()
            .ok_or_else(|| t!("session.no_rest_volume").to_string())?;
        let rep = extract_rest_components(cmp, rest, Connectivity::Faces6)?;
        let n = rep.components.len();
        let vol: f64 = rep.components.iter().map(|c| c.volume_mm3).sum();
        self.last_rest_component_extract_ms = rep.extract_ms;
        self.rest_components = rep.components;
        self.rest_candidates.clear();
        Ok(t!(
            "session.rest_components",
            n = n,
            vol = format!("{vol:.1}"),
            ms = format!("{:.1}", self.last_rest_component_extract_ms)
        ))
    }

    /// Phase 13.1 — evaluate tools/strategies for current rest components.
    pub fn evaluate_rest_machining_candidates(
        &mut self,
        doc: &CadDocument,
    ) -> Result<String, String> {
        if self.rest_components.is_empty() {
            return Err(t!("session.no_rest_components").into());
        }
        let rest = self
            .rest3d
            .as_ref()
            .ok_or_else(|| t!("session.no_rest_volume").to_string())?;
        let cmp = self
            .last_rest_material_comparison
            .as_ref()
            .ok_or_else(|| t!("session.diagnosis_missing").to_string())?;
        // Stale gate: component fingerprint must match current diagnosis.
        if let Some(c0) = self.rest_components.first() {
            if !c0.source_fingerprint.matches_comparison(cmp) {
                self.invalidate_rest_machining();
                return Err(t!("session.rest_components_stale").into());
            }
        }
        let body_id = cmp
            .target_geometry_id
            .body_ids
            .first()
            .copied()
            .or_else(|| doc.bodies.first().map(|b| b.id))
            .ok_or_else(|| t!("session.no_body_rest_feature").to_string())?;
        let tools: Vec<_> = self.tools.values().cloned().collect();
        let tools = if tools.is_empty() {
            self.tool_library.to_session_tools(self.library_material)
        } else {
            tools
        };
        let rep = evaluate_rest_candidates(&self.rest_components, rest, &tools, body_id, DVec3::Z);
        let feasible = rep
            .candidates
            .iter()
            .filter(|c| {
                matches!(
                    c.status,
                    crate::cam::rest_machining::RestMachiningStatus::Feasible
                        | crate::cam::rest_machining::RestMachiningStatus::Limited
                )
            })
            .count();
        self.last_rest_candidate_eval_ms = rep.eval_ms;
        self.last_rest_classify_ms = rep.classify_ms;
        self.rest_component_features = rep.component_features;
        let n = rep.candidates.len();
        self.rest_candidates = rep.candidates;
        let unreachable = self
            .rest_component_features
            .iter()
            .filter(|f| {
                let st: Vec<_> = self
                    .rest_candidates
                    .iter()
                    .filter(|c| c.component_id == f.component_id)
                    .map(|c| (c.status, c.reject.as_ref()))
                    .collect();
                component_reachability(&st).is_unsafe_or_blocked()
            })
            .count();
        Ok(t!(
            "session.rest_candidates",
            n = n,
            feasible = feasible,
            classify_ms = format!("{:.1}", self.last_rest_classify_ms),
            unreachable = unreachable,
            ms = format!("{:.1}", self.last_rest_candidate_eval_ms)
        ))
    }

    /// Phase 13.2 — isolated preflight for a rest candidate (does not mutate Occupancy).
    pub fn preflight_rest_candidate(
        &mut self,
        index: usize,
        doc: &CadDocument,
        scene: &Scene,
    ) -> Result<String, String> {
        self.preflight_rest_candidate_with_export_wcs(
            index,
            doc,
            scene,
            crate::cam::wcs::WcsFrame::default(),
        )
    }

    /// Phase 13.23 — preflight with an explicit export WCS (world→WCS→quantize).
    pub fn preflight_rest_candidate_with_export_wcs(
        &mut self,
        index: usize,
        doc: &CadDocument,
        scene: &Scene,
        export_wcs: crate::cam::wcs::WcsFrame,
    ) -> Result<String, String> {
        let t_gui = std::time::Instant::now();
        if self.rest_material_stale || self.pending_seek_progress.is_some() {
            self.last_rest_preflight = None;
            return Err(t!("session.rest_stale_preflight").into());
        }
        let t_setup = std::time::Instant::now();
        let cand = self
            .rest_candidates
            .get(index)
            .cloned()
            .ok_or_else(|| t!("session.candidate_index_invalid").to_string())?;
        let tool_id = cand
            .tool_id
            .ok_or_else(|| t!("session.candidate_no_tool").to_string())?;
        let tool = self
            .tools
            .get(&tool_id)
            .cloned()
            .or_else(|| {
                self.tool_library
                    .to_session_tools(self.library_material)
                    .into_iter()
                    .find(|t| t.id == tool_id)
            })
            .ok_or_else(|| t!("session.tool_not_found").to_string())?;
        let stock = self
            .stock
            .as_ref()
            .ok_or_else(|| t!("session.no_stock_short").to_string())?
            .clone();
        let rest = self
            .rest3d
            .as_ref()
            .ok_or_else(|| t!("session.no_rest_volume").to_string())?;
        let before = self
            .last_rest_material_comparison
            .as_ref()
            .ok_or_else(|| t!("session.no_diagnosis").to_string())?
            .clone();
        let body_ids = before.target_geometry_id.body_ids.clone();
        let op_id = crate::scene::object_id::OperationId(self.ids.next());
        let path_id = ToolpathId(self.ids.next());
        let table_bb = self
            .checked_table_object()
            .and_then(|id| world_aabb_of(scene, id));
        let fixture_bbs: Vec<_> = self
            .fixture_ids(scene)
            .iter()
            .filter_map(|id| world_aabb_of(scene, *id))
            .collect();
        // HeightField omitted: RapidGougeSurface vs HF is playback/path-quality.
        // Stock-derived work_envelope is passed with stickout expansion inside
        // collect_obstacles (GeometryQuality::ConservativeBoundingVolume).
        let table_cad = self.machine_table_cad_geometry();
        let (fixture_cads, _fixture_files) = self.fixture_cads(scene, &fixture_bbs);
        let access_ctx = AccessibilityContext {
            stock: Some(&stock),
            table: table_bb.as_ref(),
            fixtures: &fixture_bbs,
            clearance_z: self.clearance_z_active().map(|z| {
                crate::cam::collision::heuristics::SafeZ::for_tool_axis(z, cand.approach, None)
            }),
            work_envelope: self.work_envelope_active(),
            envelope_quality:
                crate::cam::rest_machining::GeometryQuality::ConservativeBoundingVolume,
            sample_count: 96,
            table_cad: table_cad.as_ref(),
            fixture_cads: &fixture_cads,
            part_features: &self.rest_part_features,
            ..AccessibilityContext::default()
        };
        let session_setup_ms = t_setup.elapsed().as_secs_f64() * 1000.0;
        let pkg = run_rest_preflight_with_export_wcs(
            &cand,
            index,
            rest,
            &stock,
            &tool,
            doc,
            scene,
            &body_ids,
            &before,
            op_id,
            path_id,
            Some(&access_ctx),
            export_wcs,
        )?;
        let t_apply = std::time::Instant::now();
        self.last_rest_preflight_ms = pkg.preflight.total_ms;
        self.selected_rest_candidate = Some(index);
        let status = pkg.preflight.status;
        let access = pkg
            .preflight
            .accessibility_message
            .as_deref()
            .unwrap_or("")
            .to_string();
        let session_apply_ms = t_apply.elapsed().as_secs_f64() * 1000.0;
        let gui_wall_ms = t_gui.elapsed().as_secs_f64() * 1000.0;
        let mut pkg = pkg;
        pkg.preflight.volume_metrics.session_setup_ms = session_setup_ms;
        pkg.preflight.volume_metrics.session_apply_ms = session_apply_ms;
        pkg.preflight.volume_metrics.gui_wall_ms = gui_wall_ms;
        let stages = pkg.preflight.volume_metrics.format_exclusive_stages();
        let msg = t!(
            "session.preflight_summary",
            status = status.label_de(),
            rest_before = format!("{:.1}", pkg.preflight.remaining_before_mm3),
            rest_after = format!("{:.1}", pkg.preflight.remaining_after_mm3),
            gouge_before = format!("{:.1}", pkg.preflight.gouge_before_mm3),
            gouge_after = format!("{:.1}", pkg.preflight.gouge_after_mm3),
            feed = pkg.preflight.feed_points,
            ms = format!("{:.1}", pkg.preflight.total_ms),
            stages = stages,
            access = if access.is_empty() {
                String::new()
            } else {
                format!(" · {access}")
            }
        );
        crate::cam::rest_machining::preflight::write_preflight_stage_profile(
            &pkg.preflight,
            "session",
        );
        self.last_rest_preflight = Some(pkg);
        Ok(msg)
    }

    /// Phase 13.30 — Swept + Coverage for classical export on a PreparedExport world path.
    ///
    /// Does **not** mutate Occupancy. Reuses [`assess_swept_assembly_collision`].
    pub fn assess_classical_export_prepared(
        &mut self,
        prep: &crate::cam::export_fidelity::PreparedExport,
        tool: &crate::cam::tool::CuttingToolSpec,
        axis: glam::DVec3,
        machine_axis_ok: bool,
        scene: &Scene,
        workpiece_brep_present: bool,
        setup: Option<&crate::cam::setup::CamSetup>,
    ) -> Result<crate::cam::export_safety::ClassicalExportDiagnosis, String> {
        use crate::cam::export_safety::{
            ClassicalExportAssessment, ClassicalGeometryInput, ClassicalToolCoverageKind,
            assess_classical_export_with_swept,
        };
        use crate::cam::rest_machining::accessibility::AccessibilityContext;
        use crate::cam::rest_material_compare::StockDeviationClass;
        use crate::cam::rest_volume3d::RestVolume3D;

        let stock = self.stock.as_ref().ok_or_else(|| {
            t!("session.classic_export_no_stock").to_string()
        })?;

        // Prefer live RestVolume3D; otherwise ephemeral stock grid (no session mutation).
        let owned_rest = if self.rest3d.is_none() {
            Some(RestVolume3D::from_stock_ex(
                stock,
                self.rest3d_max_cell_mm.max(1.0),
                16,
            ))
        } else {
            None
        };
        let rest_ref = self
            .rest3d
            .as_ref()
            .or(owned_rest.as_ref())
            .expect("rest present");

        let n = rest_ref.nx * rest_ref.ny * rest_ref.nz;
        let use_live_cmp = self
            .last_rest_material_comparison
            .as_ref()
            .map(|c| c.cell_classes.len() == n)
            .unwrap_or(false);
        let stub = if use_live_cmp {
            None
        } else {
            Some(classical_stub_cmp(
                rest_ref,
                vec![StockDeviationClass::CorrectlyRemoved as u8; n],
            ))
        };
        let cmp_ref = if use_live_cmp {
            self.last_rest_material_comparison.as_ref().unwrap()
        } else {
            stub.as_ref().unwrap()
        };

        // 3+1 in a rotary position: table and work envelope stand in machine
        // coordinates, the paths in the turned part's — both are checked by
        // `assert_export_motion_safe` in the machine pose, not here.
        // 4-axis simultaneous: every point turned (checked the same way).
        let turned = prep.world_toolpath().is_simultaneous()
            || setup
                .and_then(|s| s.rotary_position)
                .is_some_and(|p| p.angle_deg.abs() >= 1e-9);
        let table_bb = self
            .checked_table_object()
            .filter(|_| !turned)
            .and_then(|id| world_aabb_of(scene, id));
        let fixture_bbs: Vec<_> = self
            .fixture_ids(scene)
            .iter()
            .filter_map(|id| world_aabb_of(scene, *id))
            .collect();
        // The table's coverage stays (it is there); only the swept check
        // against the turned part leaves it out.
        let table_cad_full = self.machine_table_cad_geometry();
        let table_cad = if turned { None } else { table_cad_full.clone() };
        let (fixture_cads, _fixture_files) = self.fixture_cads(scene, &fixture_bbs);
        // The work envelope limits the tip (soft limits, as in the path scan); the
        // swept check contains the whole assembly, so widen it by the assembly
        // radius across and its length along the axis. Below stays the limit.
        let envelope = self
            .work_envelope_active()
            .filter(|_| !turned)
            .map(|env| tip_envelope_for_assembly(env, tool, axis));
        let access_ctx = AccessibilityContext {
            stock: Some(stock),
            table: table_bb.as_ref(),
            fixtures: &fixture_bbs,
            work_envelope: envelope.as_ref(),
            envelope_quality:
                crate::cam::rest_machining::GeometryQuality::ConservativeBoundingVolume,
            sample_count: 96,
            table_cad: table_cad.as_ref(),
            fixture_cads: &fixture_cads,
            table_required: self.checked_table_object().is_some() && !turned,
            stock_required: true,
            // The export runs the rest material check (shaft / holder against
            // the material left in plan order) before this assessment.
            stock_by_rest_material: true,
            ..AccessibilityContext::default()
        };

        let table_label = if turned {
            t!("session.machine_table_turned")
        } else {
            t!("session.machine_table")
        };
        let machine_table = match (table_bb.as_ref(), table_cad_full.as_ref()) {
            (_, Some(cad)) => Some(ClassicalGeometryInput {
                label: table_label.into(),
                geometry_class: "MachineTable".into(),
                enclosure_proven: matches!(
                    cad.geometry_quality,
                    crate::cam::rest_machining::GeometryQuality::ExactKnown
                        | crate::cam::rest_machining::GeometryQuality::ConservativeBoundingVolume
                ),
                has_cad: true,
                cad_quality: Some(cad.geometry_quality),
            }),
            (Some(_), None) => Some(ClassicalGeometryInput {
                label: t!("session.machine_table").into(),
                geometry_class: "MachineTable".into(),
                enclosure_proven: false,
                has_cad: false,
                cad_quality: None,
            }),
            (None, None) if turned && self.machine_table_object.is_some() => Some(ClassicalGeometryInput {
                label: table_label.into(),
                geometry_class: "MachineTable".into(),
                enclosure_proven: false,
                has_cad: false,
                cad_quality: None,
            }),
            _ => None,
        };
        let mut fixtures = Vec::new();
        let confirmed = self.confirmed_clamping(setup, scene);
        for (i, _) in fixture_bbs.iter().enumerate() {
            let cad = fixture_cads.get(i);
            fixtures.push(ClassicalGeometryInput {
                // The jaws are generated boxes: they count only as an envelope,
                // and only when the user confirmed the clamping.
                label: match confirmed {
                    Some(d) => t!("session.fixture_confirmed", n = i + 1, d = d),
                    None => t!("session.fixture_unconfirmed", n = i + 1),
                },
                geometry_class: "Fixture".into(),
                enclosure_proven: confirmed.is_some(),
                has_cad: false,
                cad_quality: cad.map(|c| c.geometry_quality),
            });
        }
        if let (true, Some(d)) = (fixture_bbs.is_empty(), confirmed) {
            fixtures.push(ClassicalGeometryInput {
                label: t!("session.no_fixtures_confirmed", d = d),
                geometry_class: "NoFixtureConfirmed".into(),
                enclosure_proven: true,
                has_cad: false,
                cad_quality: None,
            });
        }

        let tool_coverage = tool
            .assembly_cad
            .as_ref()
            .map(|a| a.classical_coverage_kind())
            .unwrap_or(ClassicalToolCoverageKind::HeuristicCatalogue);
        let assessment = ClassicalExportAssessment {
            tool: Some(tool.clone()),
            // Catalogue stays heuristic; CAD assembly may be Exact/Conservative (never silent upgrade).
            tool_coverage,
            workpiece_brep_present,
            machine_table,
            fixtures,
            collision: None,
            machine_axis_ok,
        };

        let diagnosis = assess_classical_export_with_swept(
            prep,
            tool,
            axis,
            rest_ref,
            cmp_ref,
            &access_ctx,
            assessment,
        );
        self.last_classical_export_diagnosis = Some(diagnosis.clone());
        Ok(diagnosis)
    }

    /// Phase 13.2 — commit a previously Accepted preflight into the active session.
    ///
    /// Re-checks Occupancy fingerprints immediately before mutation.
    /// Phase 13.11.2: installs `after_volume` bit-identically; does **not** call
    /// `simulate_rest_toolpath` / COW re-carve (flute/radius only registered for
    /// subsequent rebuilds, then Occupancy is overwritten from the package).
    pub fn commit_rest_preflight(&mut self, scene: &mut Scene) -> Result<String, String> {
        let pkg = self
            .last_rest_preflight
            .as_ref()
            .ok_or_else(|| t!("session.no_preflight").to_string())?
            .clone();
        // Phase 13.28 — central commit gate (limited OK, rejected not; not G-Code).
        crate::cam::geometry_coverage_policy::assert_commit_permitted(
            pkg.preflight.status,
            pkg.coverage_verdict.as_ref(),
        )
        .map_err(|e| {
            t!("session.preflight_not_released", status = pkg.preflight.status.label_de(), e = e)
        })?;
        let rest = self
            .rest3d
            .as_ref()
            .ok_or_else(|| t!("session.no_rest_volume").to_string())?;
        if rest.occupancy_content_fingerprint() != pkg.occupancy_fingerprint
            || rest.occupancy_revision() != pkg.occupancy_revision
        {
            self.last_rest_preflight = None;
            return Err(format!(
                "{} — {}",
                RestMachiningPreflightStatus::RejectedStaleInput.label_de(),
                crate::cam::job_identity::StaleReason::OccupancyChanged.label_de()
            ));
        }
        let cmp = self
            .last_rest_material_comparison
            .as_ref()
            .ok_or_else(|| t!("session.diagnosis_missing").to_string())?;
        if !pkg.preflight.source_fingerprint.matches_comparison(cmp) {
            self.last_rest_preflight = None;
            return Err(format!(
                "{} — {}",
                RestMachiningPreflightStatus::RejectedStaleInput.label_de(),
                crate::cam::job_identity::StaleReason::MaterialDiagnosisChanged.label_de()
            ));
        }
        // Phase 13.25 — full job / prepared-export identity before mutation.
        if let Some(prep) = pkg.prepared_export.as_ref() {
            if let Err(e) = prep.assert_sealed_integrity() {
                self.last_rest_preflight = None;
                return Err(t!("session.commit_refused", e = e));
            }
        }
        // Phase 13.28 — coverage digest / class re-checked (same gate as above, stale clears pkg).
        if let Err(e) = crate::cam::geometry_coverage_policy::assert_commit_permitted(
            pkg.preflight.status,
            pkg.coverage_verdict.as_ref(),
        ) {
            self.last_rest_preflight = None;
            return Err(e);
        }
        if let (Some(stored_job), Some(stored_pf)) =
            (pkg.cam_job_fingerprint, pkg.preflight_fingerprint)
        {
            let cap = pkg
                .identity_capture
                .as_ref()
                .ok_or_else(|| t!("session.preflight_no_identity").to_string())?;
            // Job identity was hashed on PreparedExport::world_toolpath (quantized tips).
            let tp_for_job = pkg
                .prepared_export
                .as_ref()
                .map(|p| p.world_toolpath())
                .or(pkg.toolpath.as_ref())
                .ok_or_else(|| t!("session.preflight_no_toolpath").to_string())?;
            // Live stock when session holds one; otherwise the captured Preflight stock.
            let stock_aabb = self
                .stock
                .as_ref()
                .map(|s| s.aabb)
                .unwrap_or(cap.stock_aabb);
            let using_session_machine =
                self.checked_table_object().is_some() || !self.fixture_ids(scene).is_empty();
            let (table_bb, fixture_bbs, work_envelope) = if using_session_machine {
                (
                    self.checked_table_object()
                        .and_then(|id| world_aabb_of(scene, id)),
                    self.fixture_ids(scene)
                        .iter()
                        .filter_map(|id| world_aabb_of(scene, *id))
                        .collect::<Vec<_>>(),
                    self.work_envelope_active().copied(),
                )
            } else {
                (cap.table_aabb, cap.fixture_aabbs.clone(), cap.work_envelope)
            };
            // Approach / axis / op-tag: prefer live candidate at package index, else capture.
            // Must match Preflight: raw `candidate.approach`, axis = normalize_or_zero (else Z).
            let (approach, tool_axis, op_tag) = self
                .rest_candidates
                .get(pkg.candidate_index)
                .map(|c| {
                    let a = c.approach.normalize_or_zero();
                    let axis = if a.length_squared() < 1e-12 {
                        DVec3::Z
                    } else {
                        a
                    };
                    let tag = match c.operation_kind {
                        Some(crate::cam::operations::OperationKind::FaceMilling) => 1,
                        Some(crate::cam::operations::OperationKind::PocketMilling) => 2,
                        Some(crate::cam::operations::OperationKind::ContourMilling) => 3,
                        Some(crate::cam::operations::OperationKind::SlotMilling) => 4,
                        Some(crate::cam::operations::OperationKind::Drilling) => 5,
                        Some(crate::cam::operations::OperationKind::StockClearing) => 6,
                        Some(crate::cam::operations::OperationKind::AdaptiveClearing) => 7,
                        Some(crate::cam::operations::OperationKind::ThreeDFinishing) => 8,
                        Some(crate::cam::operations::OperationKind::Chamfering) => 9,
                        Some(crate::cam::operations::OperationKind::ThreadMilling) => 10,
                        Some(crate::cam::operations::OperationKind::Engraving) => 11,
                        Some(crate::cam::operations::OperationKind::Reaming) => 12,
                        Some(crate::cam::operations::OperationKind::ThreeDRoughing) => 13,
                        Some(crate::cam::operations::OperationKind::Tapping) => 14,
                        Some(crate::cam::operations::OperationKind::SideFacing) => 15,
                        Some(crate::cam::operations::OperationKind::Wrapping) => 16,
                        Some(crate::cam::operations::OperationKind::MantleClearing) => 17,
                        Some(crate::cam::operations::OperationKind::ProfileTurning) => 18,
                        Some(crate::cam::operations::OperationKind::PlasmaCutting) => 19,
                        Some(crate::cam::operations::OperationKind::StepMilling) => 20,
                        Some(crate::cam::operations::OperationKind::VCarving) => 21,
                        Some(crate::cam::operations::OperationKind::RotaryMesh) => 22,
                        Some(crate::cam::operations::OperationKind::WrappedVCarving) => 23,
                        Some(crate::cam::operations::OperationKind::CenterDrilling) => 24,
                        Some(crate::cam::operations::OperationKind::WrappedEngraving) => 25,
                        Some(crate::cam::operations::OperationKind::TubeEnd) => 26,
                        None => 0,
                    };
                    (c.approach, axis, tag)
                })
                .unwrap_or((cap.approach, cap.tool_axis, cap.operation_kind_tag));
            let live_inp = crate::cam::job_identity::CamJobIdentityInputs {
                toolpath: tp_for_job.clone(),
                tool: pkg.tool.clone(),
                tool_axis,
                approach,
                export_wcs: pkg.export_wcs,
                stock_aabb,
                occupancy_fingerprint: rest.occupancy_content_fingerprint(),
                occupancy_revision: rest.occupancy_revision(),
                material:
                    crate::cam::rest_machining::components::RestMaterialFingerprint::from_comparison(
                        cmp,
                    ),
                table_aabb: table_bb,
                fixture_aabbs: fixture_bbs,
                keepout_aabbs: cap.keepout_aabbs.clone(),
                work_envelope,
                obstacle_cad_digests: cap.obstacle_cad_digests.clone(),
                workpiece_brep_digest: cap.workpiece_brep_digest,
                fixture_coverage: cap.fixture_coverage,
                tool_coverage: cap.tool_coverage,
                operation_kind_tag: op_tag,
                xyz_decimals: crate::cam::export_fidelity::EXPORT_XYZ_DECIMALS,
                feed_decimals: crate::cam::export_fidelity::EXPORT_FEED_DECIMALS,
            };
            let live_job = crate::cam::job_identity::CamJobFingerprint::compute(&live_inp)
                .map_err(|e| t!("session.commit_identity", e = e))?;
            let live_pf = crate::cam::job_identity::PreflightFingerprint::compute(
                live_job,
                rest.occupancy_content_fingerprint(),
                rest.occupancy_revision(),
            );
            if live_job != stored_job || live_pf != stored_pf {
                self.last_rest_preflight = None;
                return Err(format!(
                    "{} — {}",
                    RestMachiningPreflightStatus::RejectedStaleInput.label_de(),
                    crate::cam::job_identity::StaleReason::JobChanged.label_de()
                ));
            }
            if let Some(prep) = pkg.prepared_export.as_ref() {
                if let Err(e) = prep.assert_job_binding(live_job) {
                    self.last_rest_preflight = None;
                    return Err(t!("session.commit_refused", e = e));
                }
            }
        }
        let tp = pkg
            .toolpath
            .clone()
            .ok_or_else(|| t!("session.preflight_no_toolpath").to_string())?;
        let tool = pkg.tool.clone();
        let path_id = tp.id;
        let radius = tool.diameter * 0.5;
        let before_fp = rest.occupancy_content_fingerprint();
        // Same engagement as preflight simulate_rest_toolpath (not catalogue flute).
        // Must be registered BEFORE add_toolpath: rebuild_heightfield → rebuild_rest3d
        // carves every path using toolpath_flute_length (default would be ≫ cell).
        let flute = crate::cam::rest_machining::rest_simulation_flute_mm(rest, &tool);
        self.toolpath_tool_radius.insert(path_id, radius);
        self.toolpath_flute_length.insert(path_id, flute);
        self.toolpath_removal_profile
            .insert(path_id, RemovalProfile::from_tool(&tool));

        self.add_toolpath(tp.clone(), scene)
            .map_err(|e| e.to_string())?;
        self.playback.progress = 1.0;
        // Install the Accepted preflight Occupancy bit-identically. Do not trust
        // rebuild_rest3d here: it may use a different grid/flute path than the
        // isolated preflight simulation on the session RestVolume3D.
        if let Some(after) = pkg.after_volume.clone() {
            self.rest3d = Some(after);
        } else {
            return Err(t!("session.commit_no_after_volume").into());
        }
        let after_fp = self
            .rest3d
            .as_ref()
            .map(|r| r.occupancy_content_fingerprint())
            .unwrap_or(0);
        self.invalidate_rest_material_comparison();
        if self.show_remaining_mesh {
            let _ = self.push_remaining_mesh(scene);
        }
        self.last_rest_preflight = None;
        Ok(t!(
            "session.rest_path_committed",
            before = format!("{before_fp:#x}"),
            after = format!("{after_fp:#x}"),
            removed = format!("{:.1}", pkg.preflight.removed_remaining_mm3)
        ))
    }

    /// Phase 13.5 — build a global multi-strategy plan for the **current** Occupancy.
    ///
    /// Runs extract → evaluate → rank. Does **not** preflight or commit.
    pub fn plan_global_rest_machining(
        &mut self,
        doc: &CadDocument,
        weights: RestPlanScoreWeights,
        max_iterations: u32,
    ) -> Result<String, String> {
        let t_all = Instant::now();
        let mut plan = GlobalRestPlan::new(weights, max_iterations);
        let rem0 = self
            .last_rest_material_comparison
            .as_ref()
            .map(|c| c.remaining_material_volume)
            .unwrap_or(0.0);
        plan.audit.starting_remaining_mm3 = rem0;

        if rem0 <= 0.0
            && self
                .last_rest_material_comparison
                .as_ref()
                .map(|c| c.remaining_material_cells == 0)
                .unwrap_or(false)
        {
            plan.audit.abort = Some(GlobalRestAbortReason::NoRestMaterial);
            plan.audit.total_ms = t_all.elapsed().as_secs_f64() * 1000.0;
            let msg = plan.audit.abort.unwrap().label_de().to_string();
            self.global_rest_plan = Some(plan);
            return Ok(msg);
        }

        let t_diag = Instant::now();
        let comp_msg = self.extract_rest_material_components()?;
        plan.audit.diagnose_ms =
            t_diag.elapsed().as_secs_f64() * 1000.0 + self.last_rest_component_extract_ms;
        plan.audit.components_at_start = self.rest_components.len();
        let _ = comp_msg;

        if self.rest_components.is_empty() {
            plan.audit.abort = Some(GlobalRestAbortReason::NoRestMaterial);
            plan.audit.total_ms = t_all.elapsed().as_secs_f64() * 1000.0;
            let msg = t!("session.global_no_components", reason = GlobalRestAbortReason::NoRestMaterial.label_de());
            self.global_rest_plan = Some(plan);
            return Ok(msg);
        }

        let t_eval = Instant::now();
        let cand_msg = self.evaluate_rest_machining_candidates(doc)?;
        plan.audit.candidate_eval_ms = t_eval.elapsed().as_secs_f64() * 1000.0;
        plan.audit.classify_ms = self.last_rest_classify_ms;
        plan.audit.candidates_generated = self.rest_candidates.len();
        plan.audit.unreachable_components = self
            .rest_component_features
            .iter()
            .filter(|f| {
                let st: Vec<_> = self
                    .rest_candidates
                    .iter()
                    .filter(|c| c.component_id == f.component_id)
                    .map(|c| (c.status, c.reject.as_ref()))
                    .collect();
                component_reachability(&st).is_unsafe_or_blocked()
            })
            .count();
        let _ = cand_msg;

        let volumes: Vec<_> = self
            .rest_components
            .iter()
            .map(|c| (c.id, c.volume_mm3))
            .collect();
        let t_rank = Instant::now();
        let (ranked, sequence) = rank_and_sequence(
            &self.rest_candidates,
            &volumes,
            plan.last_tool,
            &plan.weights,
        );
        plan.audit.rank_ms = t_rank.elapsed().as_secs_f64() * 1000.0;
        plan.audit.candidates_planable = ranked.len();
        plan.ranked = ranked;
        plan.sequence = sequence;

        if plan.ranked.is_empty() {
            plan.audit.abort = Some(GlobalRestAbortReason::NoValidCandidates);
        }

        plan.audit.total_ms = t_all.elapsed().as_secs_f64() * 1000.0;
        let n_plan = plan.audit.candidates_planable;
        let n_seq = plan.sequence.len();
        let msg = t!(
            "session.global_plan",
            components = plan.audit.components_at_start,
            candidates = plan.audit.candidates_generated,
            plannable = n_plan,
            seq = n_seq,
            ms = format!("{:.1}", plan.audit.total_ms)
        );
        if let Some(first) = plan.sequence.first().copied() {
            self.selected_rest_candidate = Some(first);
        }
        self.global_rest_plan = Some(plan);
        Ok(msg)
    }

    /// Phase 13.5 — preflight the next ranked candidate (no commit).
    ///
    /// Tries candidates in ranked order within this call until one is Preflight Accepted
    /// or the pool is exhausted. Safety rejects never win and never block the search.
    pub fn prepare_global_rest_step(
        &mut self,
        doc: &CadDocument,
        scene: &Scene,
    ) -> Result<String, String> {
        {
            let plan = self
                .global_rest_plan
                .as_ref()
                .ok_or_else(|| t!("session.no_global_plan").to_string())?;
            if plan.audit.iterations >= plan.max_iterations {
                if let Some(p) = self.global_rest_plan.as_mut() {
                    p.audit.abort = Some(GlobalRestAbortReason::MaxIterations);
                }
                return Err(GlobalRestAbortReason::MaxIterations.label_de().into());
            }
            if let Some(abort) = plan.audit.abort {
                if !matches!(abort, GlobalRestAbortReason::Completed) {
                    return Err(abort.label_de().into());
                }
            }
        }

        let mut last_msg = String::new();
        let mut attempts = 0usize;
        loop {
            attempts += 1;
            if attempts > 64 {
                if let Some(p) = self.global_rest_plan.as_mut() {
                    p.audit.abort = Some(GlobalRestAbortReason::NoPreflightAccepted);
                }
                return Err(GlobalRestAbortReason::NoPreflightAccepted.label_de().into());
            }

            let (prefer, same_tool_slack, ranked, sequence, skip) = {
                let plan = self.global_rest_plan.as_ref().unwrap();
                let skip: std::collections::HashSet<usize> = plan
                    .audit
                    .steps
                    .iter()
                    .filter(|s| s.iteration == plan.audit.iterations && !s.committed)
                    .map(|s| s.candidate_index)
                    .collect();
                (
                    plan.last_tool,
                    plan.weights.same_tool_bonus,
                    plan.ranked.clone(),
                    plan.sequence.clone(),
                    skip,
                )
            };

            let idx = select_next_candidate_index(&ranked, prefer, same_tool_slack, &skip)
                .or_else(|| sequence.iter().copied().find(|i| !skip.contains(i)));
            let Some(idx) = idx else {
                if let Some(p) = self.global_rest_plan.as_mut() {
                    p.audit.abort = Some(GlobalRestAbortReason::NoPreflightAccepted);
                }
                return Err(t!(
                    "session.global_last",
                    reason = GlobalRestAbortReason::NoPreflightAccepted.label_de(),
                    last = last_msg
                ));
            };

            let t_pf = Instant::now();
            let msg = self.preflight_rest_candidate(idx, doc, scene)?;
            let pf_ms = t_pf.elapsed().as_secs_f64() * 1000.0;
            last_msg = msg.clone();

            let pkg = self.last_rest_preflight.clone();
            let accepted = pkg
                .as_ref()
                .map(|p| p.preflight.status.is_accepted())
                .unwrap_or(false);

            if let Some(p) = self.global_rest_plan.as_mut() {
                p.audit.preflight_ms += pf_ms;
                if let Some(s) = p.ranked.iter_mut().find(|s| s.candidate_index == idx) {
                    if let Some(ref pkg) = pkg {
                        s.stage = if accepted {
                            RestPlanCandidateStage::PreflightAccepted
                        } else {
                            RestPlanCandidateStage::Rejected
                        };
                        s.measured_removal_mm3 = Some(pkg.preflight.removed_remaining_mm3);
                        s.feed_points = Some(pkg.preflight.feed_points);
                        s.rapid_points = Some(pkg.preflight.rapid_points);
                        s.path_length_mm = pkg.preflight.feed_length_mm;
                        s.rapid_length_mm = pkg.preflight.rapid_length_mm;
                        s.feed_time_s = pkg.preflight.feed_time_s;
                        s.rapid_time_s = pkg.preflight.rapid_time_s;
                        s.gouge_before_mm3 = Some(pkg.preflight.gouge_before_mm3);
                        s.gouge_after_mm3 = Some(pkg.preflight.gouge_after_mm3);
                        s.preflight_status = Some(pkg.preflight.status);
                        if !accepted {
                            s.reject_note = Some(pkg.preflight.status.label_de().into());
                        }
                    }
                }
                if let Some(ref pkg) = pkg {
                    let safety = matches!(
                        pkg.preflight.status,
                        RestMachiningPreflightStatus::RejectedGougeIncrease
                    );
                    p.audit.steps.push(GlobalRestPlanStepAudit {
                        iteration: p.audit.iterations,
                        candidate_index: idx,
                        committed: false,
                        notes: if accepted {
                            t!("session.preflight_accepted_waiting").into()
                        } else if safety {
                            t!("session.safety_rejected", status = pkg.preflight.status.label_de())
                        } else {
                            t!("session.preflight_rejected", status = pkg.preflight.status.label_de())
                        },
                    });
                    if accepted && !preflight_has_progress(pkg, 1e-9) {
                        // Treat as non-progress: skip and continue searching.
                        p.audit.steps.last_mut().unwrap().notes =
                            t!("session.accepted_no_progress").into();
                        continue;
                    }
                }
            }

            if accepted {
                return Ok(t!("session.global_step_prepared", msg = msg));
            }
            // Rejected — try next candidate; never promote a Gouge winner.
        }
    }

    /// Phase 13.5 — commit Accepted preflight, then re-diagnose and rebuild the plan.
    ///
    /// Requires an explicit user/API call — never auto-chained without caller intent.
    pub fn commit_global_rest_step(
        &mut self,
        doc: &CadDocument,
        scene: &mut Scene,
    ) -> Result<String, String> {
        let before_tool = self.last_rest_preflight.as_ref().and_then(|_| {
            self.selected_rest_candidate
                .and_then(|i| self.rest_candidates.get(i))
                .and_then(|c| c.tool_id)
        });
        let cand_idx = self.selected_rest_candidate;

        let t_c = Instant::now();
        let commit_msg = self.commit_rest_preflight(scene)?;
        let commit_ms = t_c.elapsed().as_secs_f64() * 1000.0;

        // Re-diagnose on the installed after_volume.
        let diag = self.run_rest_material_comparison(doc, scene)?;
        let rem_after = self
            .last_rest_material_comparison
            .as_ref()
            .map(|c| c.remaining_material_volume)
            .unwrap_or(0.0);

        let weights = self
            .global_rest_plan
            .as_ref()
            .map(|p| p.weights)
            .unwrap_or_default();
        let max_it = self
            .global_rest_plan
            .as_ref()
            .map(|p| p.max_iterations)
            .unwrap_or(32);
        let mut last_tool = self.global_rest_plan.as_ref().and_then(|p| p.last_tool);
        let prev_iters = self
            .global_rest_plan
            .as_ref()
            .map(|p| p.audit.iterations)
            .unwrap_or(0);
        let mut prev_audit = self
            .global_rest_plan
            .as_ref()
            .map(|p| p.audit.clone())
            .unwrap_or_default();

        if let Some(bt) = before_tool {
            if last_tool.is_some() && last_tool != Some(bt) {
                prev_audit.tool_changes += 1;
            }
            last_tool = Some(bt);
        }
        prev_audit.commit_ms += commit_ms;
        prev_audit.iterations = prev_iters + 1;
        prev_audit.steps.push(GlobalRestPlanStepAudit {
            iteration: prev_audit.iterations,
            candidate_index: cand_idx.unwrap_or(0),
            committed: true,
            notes: t!("session.commit_rediagnose", diag = diag),
        });
        if let Some(s) = self.global_rest_plan.as_mut().and_then(|p| {
            p.ranked
                .iter_mut()
                .find(|s| Some(s.candidate_index) == cand_idx)
        }) {
            s.stage = RestPlanCandidateStage::Committed;
        }

        // Rebuild plan from current Occupancy (never reuse stale candidates).
        let rebuild = self.plan_global_rest_machining(doc, weights, max_it)?;
        if let Some(p) = self.global_rest_plan.as_mut() {
            p.last_tool = last_tool;
            // Preserve cumulative audit across rebuild.
            let new_gen = p.audit.candidates_generated;
            let new_planable = p.audit.candidates_planable;
            let new_comp = p.audit.components_at_start;
            let new_diag = p.audit.diagnose_ms;
            let new_eval = p.audit.candidate_eval_ms;
            let new_rank = p.audit.rank_ms;
            prev_audit.candidates_generated = new_gen;
            prev_audit.candidates_planable = new_planable;
            prev_audit.components_at_start = new_comp;
            prev_audit.diagnose_ms += new_diag;
            prev_audit.candidate_eval_ms += new_eval;
            prev_audit.rank_ms += new_rank;
            prev_audit.final_remaining_mm3 = Some(rem_after);
            if rem_after <= 1e-9
                || self
                    .last_rest_material_comparison
                    .as_ref()
                    .map(|c| c.remaining_material_cells == 0)
                    .unwrap_or(false)
            {
                prev_audit.abort = Some(GlobalRestAbortReason::NoRestMaterial);
            } else if p.ranked.is_empty() {
                prev_audit.abort = Some(GlobalRestAbortReason::NoValidCandidates);
            } else if prev_audit.iterations >= max_it {
                prev_audit.abort = Some(GlobalRestAbortReason::MaxIterations);
            } else {
                prev_audit.abort = Some(GlobalRestAbortReason::Completed);
                // Still have work — clear Completed so next prepare can run.
                if !p.ranked.is_empty() {
                    prev_audit.abort = None;
                }
            }
            p.audit = prev_audit;
            // Mark ranked as re-diagnosed snapshot.
            for s in &mut p.ranked {
                if s.stage == RestPlanCandidateStage::Planable {
                    s.stage = RestPlanCandidateStage::ReDiagnosed;
                }
            }
        }

        Ok(format!("{commit_msg} · {rebuild}"))
    }

    #[cfg(test)]
    /// Phase 13.5 — stop global planning and record abort reason.
    pub fn stop_global_rest_plan(&mut self, reason: GlobalRestAbortReason) {
        if let Some(p) = self.global_rest_plan.as_mut() {
            p.audit.abort = Some(reason);
        }
    }

    /// Returns the last diagnosis only if still bound to current Occupancy / stock / Soll.
    pub fn current_rest_material_comparison(
        &self,
        doc: &CadDocument,
    ) -> Option<&RestMaterialComparison> {
        let cmp = self.last_rest_material_comparison.as_ref()?;
        let rest = self.rest3d.as_ref()?;
        let stock = self.stock.as_ref()?;
        let bodies = self.target_geometry_body_ids.as_deref().or_else(|| {
            // Re-check unique resolve fingerprint via stored comparison bodies.
            Some(cmp.target_geometry_id.body_ids.as_slice())
        })?;
        let tid = target_geometry_id(doc, bodies)?;
        if cmp.is_current(rest, stock, &tid) {
            Some(cmp)
        } else {
            None
        }
    }
}

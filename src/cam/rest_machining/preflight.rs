//! Phase 13.2 — transactional rest-machining preflight on an isolated Occupancy copy.
//!
//! Raster-based safety check only — not a continuous B-Rep collision proof.

use crate::cad::geometry::CadDocument;
use crate::cam::export_fidelity::PreparedExport;
use crate::cam::geometry_coverage_policy::{
    CoverageVerdict, aabb_obstacle_entry, evaluate_coverage_policy, tool_assembly_coverage_entry,
    workpiece_brep_entry,
};
use crate::cam::job_identity::{
    CamJobFingerprint, CamJobIdentityCapture, CamJobIdentityInputs, GeometryCoverage,
    PreflightFingerprint, ToolpathFingerprint, digest_cad_obstacle,
};
use crate::cam::rest_machining::accessibility::{
    AccessibilityContext, CollisionStatus, assess_assembly_motion,
};
use crate::cam::rest_machining::candidate::{
    RestMachiningCandidate, RestMachiningStatus, adaptive_max_engage_mm,
};
use crate::cam::rest_machining::components::RestMaterialFingerprint;
use crate::cam::rest_machining::execute::{build_rest_toolpath_job, generate_rest_toolpath, generate_rest_toolpath_with_hf, optimize_rest_toolpath_duplicates, rest_simulation_flute_mm, simulate_rest_toolpath_profiled};
#[cfg(test)]
use crate::cam::rest_machining::execute::simulate_rest_toolpath;
use crate::cam::rest_machining::{
    begin_collision_profile, end_collision_profile, preflight_adaptive_engage_gate,
    reset_shape_cache, set_shape_cache_enabled,
};
use crate::cam::rest_material_compare::{
    BREP_CLASSIFY_TOL_MM, CompareOptions, RestMaterialComparison,
};
use crate::cam::rest_volume3d::RestVolume3D;
use crate::cam::stock::StockBox;
use crate::cam::tool::CuttingToolSpec;
use crate::cam::toolpath::{DEFAULT_RAPID_RATE, MotionType, Toolpath};
use crate::cam::wcs::WcsFrame;
use crate::scene::object_id::{OperationId, ToolpathId};
use crate::scene::scene::Scene;
use glam::DVec3;
use std::time::Instant;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RestMachiningPreflightStatus {
    Accepted,
    /// Phase 13.27 — Clear on heuristic/limited coverage; not a full ExactBRep safety claim.
    AcceptedLimitedCoverage,
    RejectedGougeIncrease,
    RejectedNoMaterialReduction,
    RejectedInsufficientStock,
    RejectedBoundaryUncertain,
    RejectedStaleInput,
    RejectedInvalidToolpath,
    RejectedSimulation,
    RejectedRasterUncertain,
    /// Phase 13.7 — shaft/holder/machine collision on the toolpath.
    RejectedCollision,
    /// Phase 13.7 — accessibility Unknown without unrestricted accept.
    RejectedInaccessible,
    /// Phase 13.27 — relevant geometry coverage incomplete / unsupported.
    RejectedIncompleteCoverage,
}

impl RestMachiningPreflightStatus {
    pub fn label_de(self) -> &'static str {
        match self {
            Self::Accepted => t!("rest.preflight.accepted"),
            Self::AcceptedLimitedCoverage => t!("rest.preflight.accepted_limited"),
            Self::RejectedGougeIncrease => t!("rest.preflight.rj_gouge"),
            Self::RejectedNoMaterialReduction => t!("rest.preflight.rj_no_reduction"),
            Self::RejectedInsufficientStock => t!("rest.preflight.rj_stock"),
            Self::RejectedBoundaryUncertain => t!("rest.preflight.rj_boundary"),
            Self::RejectedStaleInput => t!("rest.preflight.rj_stale"),
            Self::RejectedInvalidToolpath => t!("rest.preflight.rj_toolpath"),
            Self::RejectedSimulation => t!("rest.preflight.rj_simulation"),
            Self::RejectedRasterUncertain => t!("rest.preflight.rj_raster"),
            Self::RejectedCollision => t!("rest.preflight.rj_collision"),
            Self::RejectedInaccessible => t!("rest.preflight.rj_inaccessible"),
            Self::RejectedIncompleteCoverage => t!("rest.preflight.rj_coverage"),
        }
    }

    pub fn is_accepted(self) -> bool {
        matches!(self, Self::Accepted | Self::AcceptedLimitedCoverage)
    }

    #[cfg(test)]
    /// Full unrestricted safety claim (ExactBRep / proven conservative envelope).
    pub fn is_unrestricted(self) -> bool {
        matches!(self, Self::Accepted)
    }
}

#[derive(Debug, Clone)]
pub struct RestMachiningPreflight {
    pub status: RestMachiningPreflightStatus,
    pub remaining_before_mm3: f64,
    pub remaining_after_mm3: f64,
    pub gouge_before_mm3: f64,
    pub gouge_after_mm3: f64,
    pub insufficient_before_mm3: f64,
    pub insufficient_after_mm3: f64,
    pub boundary_before_mm3: f64,
    pub boundary_after_mm3: f64,
    pub removed_remaining_mm3: f64,
    pub source_fingerprint: RestMaterialFingerprint,
    pub feed_points: usize,
    pub rapid_points: usize,
    /// Measured from toolpath — `None` if no path.
    pub feed_length_mm: Option<f64>,
    pub rapid_length_mm: Option<f64>,
    /// Seconds from real path rates; `None` if no path.
    pub feed_time_s: Option<f64>,
    pub rapid_time_s: Option<f64>,
    /// True when cycle time used default F/rapid rates.
    pub cycle_time_used_defaults: Option<bool>,
    pub carved_cells: usize,
    pub generate_ms: f64,
    pub validate_ms: f64,
    pub cow_snapshot_ms: f64,
    pub simulate_ms: f64,
    pub diagnose_ms: f64,
    pub total_ms: f64,
    pub cow_shared_after_clone: bool,
    pub isolated_storage_bytes: usize,
    pub notes: Vec<String>,
    /// Phase 13.7 — assembly collision / accessibility summary (never invented Clear).
    pub collision_status: Option<CollisionStatus>,
    pub accessibility_message: Option<String>,
    pub accessibility_ms: f64,
    /// Phase 13.8 — swept diagnostics.
    pub swept_segments: Option<usize>,
    pub swept_subdivisions: Option<usize>,
    pub swept_component: Option<String>,
    pub swept_uncertainty: Option<String>,
    /// Phase 13.9 — machine-space obstacle diagnostics.
    pub obstacle_name: Option<String>,
    pub geometry_quality: Option<String>,
    /// Phase 13.14.1 — Occupancy vs Remaining-Diagnose (getrennte Messgrößen).
    pub volume_metrics: RestPreflightVolumeMetrics,
}

/// Phase 13.14.1 — Occupancy-Raster vs RemainingMaterial-Klasse und HF-Filter-Zähler.
#[derive(Debug, Clone, Default)]
pub struct RestPreflightVolumeMetrics {
    /// `RestVolume3D.remaining_volume_mm3()` = occupied×cell_vol (alle belegten Zellen).
    pub occupancy_before_mm3: f64,
    /// Occupancy nach COW-Simulation (nicht Commit).
    pub occupancy_after_sim_mm3: f64,
    pub occupancy_removed_mm3: f64,
    /// RemainingMaterial-Diagnose vorher/nachher (bereits in remaining_*_mm3).
    /// Differenz Occupancy-Abtrag − Remaining-Reduktion (z. B. BoundaryUncertain-Carve).
    pub occupancy_minus_remaining_delta_mm3: f64,
    pub hf_filter_queries: usize,
    pub hf_filter_skips: usize,
    pub path_segments_removed: usize,
    /// Phase 13.14.2 — candidate-eval filter (copied from eval when available).
    pub candidates_before_filter: usize,
    pub candidates_after_filter: usize,
    pub candidates_skipped_hf: usize,
    pub engage_audit_mm: Option<f64>,
    pub engage_limit_mm: Option<f64>,
    pub engage_accepted: Option<bool>,
    /// Phase 13.14.3 — `ExactReference` / `ConservativeUpperBound` / `Indeterminate`.
    pub engage_ref_kind: Option<String>,
    pub engage_error_bound_mm: Option<f64>,
    pub broad_phase_candidates: u64,
    pub broad_phase_excluded: u64,
    pub narrow_executed: u64,
    pub brep_queries: u64,
    /// Phase 13.16 — `incremental_reuse_brep` | `full_brep_classify`.
    pub diagnose_mode: Option<String>,
    pub diagnose_classify_ms: f64,
    /// Phase 13.17 — engage reference carve wall time [ms] (nested inside engage_gate_ms).
    pub engage_ref_ms: f64,
    pub sim_tip_stamps: u64,
    pub sim_cells_visited: u64,
    pub sim_cells_cleared: u64,
    pub sim_make_mut_calls: u64,
    pub sim_carve_geom_ms: f64,
    /// Phase 13.19 — exclusive stage wall times [ms] (do not nest-sum into total).
    pub stage_input_validate_ms: f64,
    pub stage_generate_ms: f64,
    pub stage_engage_gate_ms: f64,
    pub stage_path_validate_ms: f64,
    pub stage_accessibility_ms: f64,
    pub stage_cow_ms: f64,
    pub stage_simulate_ms: f64,
    pub stage_diagnose_ms: f64,
    pub stage_result_pack_ms: f64,
    /// `total_ms − Σ exclusive stages` (instrumentation / unaccounted work).
    pub stage_residual_ms: f64,
    pub stage_exclusive_sum_ms: f64,
    /// Nested CollisionProfile slices (inside accessibility; not exclusive extras).
    pub nested_assembly_check_ms: f64,
    pub nested_swept_occupancy_ms: f64,
    pub nested_obstacle_broad_ms: f64,
    pub nested_obstacle_narrow_ms: f64,
    /// Phase 13.20 — analytic prismatic narrow phase (nested in accessibility).
    pub analytic_narrow_ms: f64,
    pub analytic_narrow_calls: u64,
    pub analytic_hit: u64,
    pub analytic_clear: u64,
    pub analytic_unknown: u64,
    pub brep_distance_ms: f64,
    pub dispatch_summary: String,
    /// Session wrapper (GUI path): setup before / apply after `run_rest_preflight_ex`.
    pub session_setup_ms: f64,
    pub session_apply_ms: f64,
    pub gui_wall_ms: f64,
}

/// Append one JSON-ish stage profile line under phase13_19/perf (Phase 13.19).
pub fn write_preflight_stage_profile(pf: &RestMachiningPreflight, tag: &str) {
    let dir = crate::cam::cache_dir().join("phase13_19/perf");
    let _ = std::fs::create_dir_all(&dir);
    let vm = &pf.volume_metrics;
    let line = format!(
        "{{\"tag\":\"{tag}\",\"status\":\"{}\",\"total_ms\":{:.3},\"gui_wall_ms\":{:.3},\
         \"gen\":{:.3},\"engage_gate\":{:.3},\"engage_ref_nested\":{:.3},\"validate\":{:.3},\
         \"access\":{:.3},\"cow\":{:.3},\"sim\":{:.3},\"diag\":{:.3},\"pack\":{:.3},\
         \"exclusive_sum\":{:.3},\"residual\":{:.3},\"session_setup\":{:.3},\"session_apply\":{:.3},\
         \"tips\":{},\"visited\":{},\"cleared\":{},\"swept_seg\":{},\"swept_sub\":{},\
         \"nested_assembly\":{:.3},\"nested_swept_occ\":{:.3},\"nested_obst_broad\":{:.3},\
         \"nested_obst_narrow\":{:.3},\"feed\":{},\"rest_before\":{:.1},\"rest_after\":{:.1}}}",
        pf.status.label_de(),
        pf.total_ms,
        vm.gui_wall_ms,
        vm.stage_generate_ms,
        vm.stage_engage_gate_ms,
        vm.engage_ref_ms,
        vm.stage_path_validate_ms,
        vm.stage_accessibility_ms,
        vm.stage_cow_ms,
        vm.stage_simulate_ms,
        vm.stage_diagnose_ms,
        vm.stage_result_pack_ms,
        vm.stage_exclusive_sum_ms,
        vm.stage_residual_ms,
        vm.session_setup_ms,
        vm.session_apply_ms,
        vm.sim_tip_stamps,
        vm.sim_cells_visited,
        vm.sim_cells_cleared,
        pf.swept_segments.unwrap_or(0),
        pf.swept_subdivisions.unwrap_or(0),
        vm.nested_assembly_check_ms,
        vm.nested_swept_occupancy_ms,
        vm.nested_obstacle_broad_ms,
        vm.nested_obstacle_narrow_ms,
        pf.feed_points,
        pf.remaining_before_mm3,
        pf.remaining_after_mm3
    );
    if let Ok(mut f) = std::fs::OpenOptions::new()
        .create(true)
        .append(true)
        .open(dir.join("stage_profiles.jsonl"))
    {
        use std::io::Write;
        let _ = writeln!(f, "{line}");
    }
}

impl RestPreflightVolumeMetrics {
    /// One-line exclusive stage breakdown for logs.
    pub fn format_exclusive_stages(&self) -> String {
        format!(
            "exclusive gen={:.1} engage_gate={:.1} (ref_nested={:.1}) validate={:.1} \
             access={:.1} cow={:.1} sim={:.1} (carve_nested={:.1}) diag={:.1} pack={:.1} \
             sum={:.1} residual={:.1} session_setup={:.1} session_apply={:.1} gui_wall={:.1}",
            self.stage_generate_ms,
            self.stage_engage_gate_ms,
            self.engage_ref_ms,
            self.stage_path_validate_ms,
            self.stage_accessibility_ms,
            self.stage_cow_ms,
            self.stage_simulate_ms,
            self.sim_carve_geom_ms,
            self.stage_diagnose_ms,
            self.stage_result_pack_ms,
            self.stage_exclusive_sum_ms,
            self.stage_residual_ms,
            self.session_setup_ms,
            self.session_apply_ms,
            self.gui_wall_ms
        )
    }

    pub fn finalize_exclusive(&mut self, total_ms: f64) {
        self.stage_exclusive_sum_ms = self.stage_input_validate_ms
            + self.stage_generate_ms
            + self.stage_engage_gate_ms
            + self.stage_path_validate_ms
            + self.stage_accessibility_ms
            + self.stage_cow_ms
            + self.stage_simulate_ms
            + self.stage_diagnose_ms
            + self.stage_result_pack_ms;
        self.stage_residual_ms = (total_ms - self.stage_exclusive_sum_ms).max(0.0);
    }
}

/// Fill path length / time fields from a real toolpath (never invents lengths).
pub fn measure_toolpath_economics(
    tp: &Toolpath,
) -> (Option<f64>, Option<f64>, Option<f64>, Option<f64>, bool) {
    let feed_len = tp.length_of(MotionType::Feed);
    let rapid_len = tp.length_of(MotionType::Rapid);
    let est = tp.estimate_cycle_time(DEFAULT_RAPID_RATE);
    // Split feed vs rapid time from segment rates.
    let rapid = DEFAULT_RAPID_RATE.max(1e-6);
    let mut feed_t = 0.0;
    let mut rapid_t = 0.0;
    for w in tp.points.windows(2) {
        let len = (w[1].position - w[0].position).length();
        if len < 1e-12 {
            continue;
        }
        match w[1].motion {
            MotionType::Feed => {
                let rate = w[1]
                    .feed_rate
                    .unwrap_or(crate::cam::toolpath::DEFAULT_FEED_RATE)
                    .max(1e-6);
                feed_t += len / rate * 60.0;
            }
            MotionType::Rapid => {
                rapid_t += len / rapid * 60.0;
            }
        }
    }
    let _ = est;
    (
        Some(feed_len),
        Some(rapid_len),
        Some(feed_t),
        Some(rapid_t),
        est.used_defaults,
    )
}

/// Package produced by a successful or rejected preflight; commit only if Accepted.
#[derive(Debug, Clone)]
pub struct RestPreflightPackage {
    pub preflight: RestMachiningPreflight,
    pub toolpath: Option<Toolpath>,
    pub tool: CuttingToolSpec,
    pub candidate_index: usize,
    pub occupancy_fingerprint: u64,
    pub occupancy_revision: u64,
    /// Isolated post-sim Occupancy when Accepted — commit installs this bit-identically.
    pub after_volume: Option<RestVolume3D>,
    /// Export WCS used for feed contract + quantization (identity = world export).
    pub export_wcs: WcsFrame,
    /// Phase 13.24 — single prepared export shared with Toolbar (None if prep failed early).
    pub prepared_export: Option<std::sync::Arc<PreparedExport>>,
    /// Phase 13.25 — separated identities captured at successful prepare.
    pub toolpath_fingerprint: Option<ToolpathFingerprint>,
    pub cam_job_fingerprint: Option<CamJobFingerprint>,
    pub preflight_fingerprint: Option<PreflightFingerprint>,
    /// Phase 13.25 — stock/axis/fixtures as hashed at Preflight (Commit without full session).
    pub identity_capture: Option<crate::cam::job_identity::CamJobIdentityCapture>,
    /// Phase 13.27 — binding coverage verdict (collision ≠ coverage).
    pub coverage_verdict: Option<CoverageVerdict>,
}

/// Pure safety decision from before/after diagnosis (no session mutation).
pub fn evaluate_preflight_diagnosis(
    before: &RestMaterialComparison,
    after: &RestMaterialComparison,
    carved_cells: usize,
    source_fingerprint: RestMaterialFingerprint,
) -> (RestMachiningPreflightStatus, Vec<String>) {
    let mut notes = Vec::new();
    // Raster uncertainty: if e_max is large vs removed volume signal, refuse.
    let cell_v = before.cell_volume_mm3.max(1e-12);
    let rem_delta = before.remaining_material_volume - after.remaining_material_volume;
    if rem_delta > 0.0 && rem_delta < 0.5 * cell_v && carved_cells == 0 {
        notes.push(t!("rest.preflight.below_half_cell").into());
        return (RestMachiningPreflightStatus::RejectedRasterUncertain, notes);
    }
    if after.gouge_volume > before.gouge_volume + 0.5 * cell_v
        || after.gouge_cells > before.gouge_cells
    {
        notes.push(t!(
            "rest.preflight.gouge",
            cells_before = before.gouge_cells,
            cells_after = after.gouge_cells,
            vol_before = format!("{:.3}", before.gouge_volume),
            vol_after = format!("{:.3}", after.gouge_volume)
        ));
        return (RestMachiningPreflightStatus::RejectedGougeIncrease, notes);
    }
    if after.insufficient_stock_volume > before.insufficient_stock_volume + 0.5 * cell_v
        || after.insufficient_stock_cells > before.insufficient_stock_cells
    {
        notes.push(t!("rest.preflight.stock_worse").into());
        return (
            RestMachiningPreflightStatus::RejectedInsufficientStock,
            notes,
        );
    }
    // BoundaryUncertain must not silently pass when it grows into the cut region.
    if after.boundary_uncertain_cells > before.boundary_uncertain_cells && rem_delta <= 0.5 * cell_v
    {
        notes.push(t!("rest.preflight.boundary_grew").into());
        return (
            RestMachiningPreflightStatus::RejectedBoundaryUncertain,
            notes,
        );
    }
    if rem_delta <= 0.5 * cell_v {
        notes.push(t!(
            "rest.preflight.not_reduced",
            before = format!("{:.3}", before.remaining_material_volume),
            after = format!("{:.3}", after.remaining_material_volume)
        ));
        return (
            RestMachiningPreflightStatus::RejectedNoMaterialReduction,
            notes,
        );
    }
    let _ = source_fingerprint;
    notes.push(t!("rest.preflight.raster_only").into());
    (RestMachiningPreflightStatus::Accepted, notes)
}

fn count_motions(tp: &Toolpath) -> (usize, usize) {
    let mut feed = 0usize;
    let mut rapid = 0usize;
    for p in &tp.points {
        match p.motion {
            MotionType::Feed => feed += 1,
            MotionType::Rapid => rapid += 1,
        }
    }
    (feed, rapid)
}

#[cfg(test)]
/// Run isolated generate → validate → simulate → re-diagnose → safety gate.
///
/// Does **not** mutate `rest` or the caller session. Uses Arc/COW clone of Occupancy.
pub fn run_rest_preflight(
    candidate: &RestMachiningCandidate,
    candidate_index: usize,
    rest: &RestVolume3D,
    stock: &StockBox,
    tool: &CuttingToolSpec,
    doc: &CadDocument,
    scene: &Scene,
    body_ids: &[crate::scene::object_id::BodyId],
    before: &RestMaterialComparison,
    op_id: OperationId,
    path_id: ToolpathId,
) -> Result<RestPreflightPackage, String> {
    run_rest_preflight_ex(
        candidate,
        candidate_index,
        rest,
        stock,
        tool,
        doc,
        scene,
        body_ids,
        before,
        op_id,
        path_id,
        None,
    )
}

#[cfg(test)]
/// Like [`run_rest_preflight`] with optional Phase-13.7 accessibility context
/// (machine table / fixtures / envelope). Missing context → Unknown holder, never Clear invent.
/// Export WCS is identity (world).
pub fn run_rest_preflight_ex(
    candidate: &RestMachiningCandidate,
    candidate_index: usize,
    rest: &RestVolume3D,
    stock: &StockBox,
    tool: &CuttingToolSpec,
    doc: &CadDocument,
    scene: &Scene,
    body_ids: &[crate::scene::object_id::BodyId],
    before: &RestMaterialComparison,
    op_id: OperationId,
    path_id: ToolpathId,
    access_ctx: Option<&AccessibilityContext<'_>>,
) -> Result<RestPreflightPackage, String> {
    run_rest_preflight_with_export_wcs(
        candidate,
        candidate_index,
        rest,
        stock,
        tool,
        doc,
        scene,
        body_ids,
        before,
        op_id,
        path_id,
        access_ctx,
        WcsFrame::default(),
    )
}

/// Phase 13.23 — preflight with an explicit export WCS.
///
/// Order: CAM world → feed contract → `world_to_wcs` → quantize → engage /
/// collision / sim on the resulting quantized world tips.
pub fn run_rest_preflight_with_export_wcs(
    candidate: &RestMachiningCandidate,
    candidate_index: usize,
    rest: &RestVolume3D,
    stock: &StockBox,
    tool: &CuttingToolSpec,
    doc: &CadDocument,
    scene: &Scene,
    body_ids: &[crate::scene::object_id::BodyId],
    before: &RestMaterialComparison,
    op_id: OperationId,
    path_id: ToolpathId,
    access_ctx: Option<&AccessibilityContext<'_>>,
    export_wcs: WcsFrame,
) -> Result<RestPreflightPackage, String> {
    let t_all = Instant::now();
    let fp = RestMaterialFingerprint::from_comparison(before);
    if !candidate.source_fingerprint.matches_comparison(before) {
        return Ok(RestPreflightPackage {
            preflight: RestMachiningPreflight {
                status: RestMachiningPreflightStatus::RejectedStaleInput,
                remaining_before_mm3: before.remaining_material_volume,
                remaining_after_mm3: before.remaining_material_volume,
                gouge_before_mm3: before.gouge_volume,
                gouge_after_mm3: before.gouge_volume,
                insufficient_before_mm3: before.insufficient_stock_volume,
                insufficient_after_mm3: before.insufficient_stock_volume,
                boundary_before_mm3: before.boundary_uncertain_volume,
                boundary_after_mm3: before.boundary_uncertain_volume,
                removed_remaining_mm3: 0.0,
                source_fingerprint: fp,
                feed_points: 0,
                rapid_points: 0,
                feed_length_mm: None,
                rapid_length_mm: None,
                feed_time_s: None,
                rapid_time_s: None,
                cycle_time_used_defaults: None,
                carved_cells: 0,
                generate_ms: 0.0,
                validate_ms: 0.0,
                cow_snapshot_ms: 0.0,
                simulate_ms: 0.0,
                diagnose_ms: 0.0,
                total_ms: t_all.elapsed().as_secs_f64() * 1000.0,
                cow_shared_after_clone: false,
                isolated_storage_bytes: 0,
                notes: vec![t!("rest.preflight.fingerprint_stale").into()],
                collision_status: None,
                accessibility_message: None,
                accessibility_ms: 0.0,
                swept_segments: None,
                swept_subdivisions: None,
                swept_component: None,
                swept_uncertainty: None,
                obstacle_name: None,
                geometry_quality: None,
                volume_metrics: Default::default(),
            },
            toolpath: None,
            tool: tool.clone(),
            candidate_index,
            occupancy_fingerprint: rest.occupancy_content_fingerprint(),
            occupancy_revision: rest.occupancy_revision(),
            after_volume: None,
            export_wcs,
            prepared_export: None,
            toolpath_fingerprint: None,
            cam_job_fingerprint: None,
            preflight_fingerprint: None,
            identity_capture: None,
            coverage_verdict: None,
        });
    }
    if !matches!(
        candidate.status,
        RestMachiningStatus::Feasible | RestMachiningStatus::Limited
    ) {
        return Err(t!(
            "rest.preflight.not_executable",
            status = candidate.status.label_de()
        ));
    }

    let t_gen = Instant::now();
    let (op, job) = build_rest_toolpath_job(candidate, tool, Some(stock.aabb), op_id)?;
    let band_floor = candidate.z_band_z_min_mm;
    let use_hf = matches!(
        candidate.operation_kind,
        Some(crate::cam::operations::OperationKind::AdaptiveClearing)
    );
    // Cache identical immutable B-Rep queries within this preflight only.
    set_shape_cache_enabled(true);
    reset_shape_cache();
    begin_collision_profile();
    let (mut tp, _gen_inner_ms, hf_queries, hf_skips) = if use_hf {
        generate_rest_toolpath_with_hf(&job, path_id, Some(rest), band_floor, 64)
            .map_err(|e| e.to_string())
            .map(|(tp, ms, q, s)| (tp, ms, q, s))?
    } else {
        let (tp, ms) = generate_rest_toolpath(&job, path_id).map_err(|e| e.to_string())?;
        (tp, ms, 0usize, 0usize)
    };
    tp.name = op.name.clone();
    let path_removed = optimize_rest_toolpath_duplicates(&mut tp);
    // Phase 13.24/13.25 — PreparedExport + job/preflight fingerprints.
    let occ_fp_now = rest.occupancy_content_fingerprint();
    let occ_rev_now = rest.occupancy_revision();
    let mut coverage_verdict: Option<CoverageVerdict> = None;
    let (
        prepared_export,
        toolpath_fingerprint,
        cam_job_fingerprint,
        preflight_fingerprint,
        identity_capture,
    ) = match PreparedExport::prepare(&tp, &export_wcs) {
        Ok(mut prep) => match prep.validate_roundtrip() {
            Ok(()) => {
                let axis = {
                    let a = candidate.approach.normalize_or_zero();
                    if a.length_squared() < 1e-12 {
                        DVec3::Z
                    } else {
                        a
                    }
                };
                let op_tag = match candidate.operation_kind {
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
                    None => 0,
                };
                let mut obstacle_cad_digests = Vec::new();
                // AABB-only without proven enclosure → PartialCoverage (13.27).
                // Scene-derived AABBs that enclose meshes → AabbEnvelope (conservative).
                let mut fixture_coverage = if access_ctx
                    .map(|c| !c.fixtures.is_empty() || c.table.is_some() || !c.keepouts.is_empty())
                    .unwrap_or(false)
                {
                    GeometryCoverage::AabbEnvelope
                } else {
                    GeometryCoverage::AabbEnvelope
                };
                if let Some(ctx) = access_ctx {
                    if let Some(tc) = ctx.table_cad {
                        if let Ok(d) = digest_cad_obstacle(tc) {
                            obstacle_cad_digests.push(d);
                            fixture_coverage = GeometryCoverage::CadObstacleRef;
                        }
                    }
                    for fc in ctx.fixture_cads {
                        if let Ok(d) = digest_cad_obstacle(fc) {
                            obstacle_cad_digests.push(d);
                            fixture_coverage = GeometryCoverage::CadObstacleRef;
                        }
                    }
                    for kc in ctx.keepout_cads {
                        if let Ok(d) = digest_cad_obstacle(kc) {
                            obstacle_cad_digests.push(d);
                            fixture_coverage = GeometryCoverage::CadObstacleRef;
                        }
                    }
                }
                let workpiece_brep_digest = {
                    let bodies: Vec<&crate::cad::geometry::CadBody> = body_ids
                        .iter()
                        .filter_map(|id| doc.bodies.iter().find(|b| b.id == *id))
                        .collect();
                    if bodies.len() == body_ids.len() && !bodies.is_empty() {
                        Some(crate::cam::rest_material_compare::workpiece_brep_digest(
                            &bodies,
                        ))
                    } else {
                        None
                    }
                };
                let job_inp = CamJobIdentityInputs {
                    toolpath: prep.world_toolpath().clone(),
                    tool: tool.clone(),
                    tool_axis: axis,
                    approach: candidate.approach,
                    export_wcs,
                    stock_aabb: stock.aabb,
                    occupancy_fingerprint: occ_fp_now,
                    occupancy_revision: occ_rev_now,
                    material: fp.clone(),
                    table_aabb: access_ctx.and_then(|c| c.table.copied()),
                    fixture_aabbs: access_ctx.map(|c| c.fixtures.to_vec()).unwrap_or_default(),
                    keepout_aabbs: access_ctx.map(|c| c.keepouts.to_vec()).unwrap_or_default(),
                    work_envelope: access_ctx.and_then(|c| c.work_envelope.copied()),
                    obstacle_cad_digests,
                    workpiece_brep_digest,
                    fixture_coverage,
                    tool_coverage: GeometryCoverage::HeuristicToolAssembly,
                    operation_kind_tag: op_tag,
                    xyz_decimals: crate::cam::export_fidelity::EXPORT_XYZ_DECIMALS,
                    feed_decimals: crate::cam::export_fidelity::EXPORT_FEED_DECIMALS,
                };
                let capture = CamJobIdentityCapture::from_inputs(&job_inp);
                let job_fp = match CamJobFingerprint::compute(&job_inp) {
                    Ok(j) => j,
                    Err(e) => {
                        let _ = end_collision_profile();
                        let (feed_points, rapid_points) = count_motions(&tp);
                        let total_ms = t_all.elapsed().as_secs_f64() * 1000.0;
                        let pf = RestMachiningPreflight {
                            status: RestMachiningPreflightStatus::RejectedInvalidToolpath,
                            remaining_before_mm3: before.remaining_material_volume,
                            remaining_after_mm3: before.remaining_material_volume,
                            gouge_before_mm3: before.gouge_volume,
                            gouge_after_mm3: before.gouge_volume,
                            insufficient_before_mm3: before.insufficient_stock_volume,
                            insufficient_after_mm3: before.insufficient_stock_volume,
                            boundary_before_mm3: before.boundary_uncertain_volume,
                            boundary_after_mm3: before.boundary_uncertain_volume,
                            removed_remaining_mm3: 0.0,
                            source_fingerprint: fp,
                            feed_points,
                            rapid_points,
                            feed_length_mm: None,
                            rapid_length_mm: None,
                            feed_time_s: None,
                            rapid_time_s: None,
                            cycle_time_used_defaults: None,
                            carved_cells: 0,
                            generate_ms: t_gen.elapsed().as_secs_f64() * 1000.0,
                            validate_ms: 0.0,
                            cow_snapshot_ms: 0.0,
                            simulate_ms: 0.0,
                            diagnose_ms: 0.0,
                            total_ms,
                            cow_shared_after_clone: false,
                            isolated_storage_bytes: 0,
                            notes: vec![t!("rest.preflight.job_identity", e = e)],
                            collision_status: None,
                            accessibility_message: None,
                            accessibility_ms: 0.0,
                            swept_segments: None,
                            swept_subdivisions: None,
                            swept_component: None,
                            swept_uncertainty: None,
                            obstacle_name: None,
                            geometry_quality: None,
                            volume_metrics: Default::default(),
                        };
                        return Ok(RestPreflightPackage {
                            preflight: pf,
                            toolpath: Some(tp),
                            tool: tool.clone(),
                            candidate_index,
                            occupancy_fingerprint: occ_fp_now,
                            occupancy_revision: occ_rev_now,
                            after_volume: None,
                            export_wcs,
                            prepared_export: None,
                            toolpath_fingerprint: None,
                            cam_job_fingerprint: None,
                            preflight_fingerprint: None,
                            identity_capture: None,
                            coverage_verdict: None,
                        });
                    }
                };
                prep.bind_cam_job(job_fp);
                let tfp = prep.toolpath_fingerprint();
                let pfp = PreflightFingerprint::compute(job_fp, occ_fp_now, occ_rev_now);
                (
                    std::sync::Arc::new(prep),
                    Some(tfp),
                    Some(job_fp),
                    Some(pfp),
                    Some(capture),
                )
            }
            Err(e) => {
                let _ = end_collision_profile();
                let (feed_points, rapid_points) = count_motions(&tp);
                let total_ms = t_all.elapsed().as_secs_f64() * 1000.0;
                let pf = RestMachiningPreflight {
                    status: RestMachiningPreflightStatus::RejectedInvalidToolpath,
                    remaining_before_mm3: before.remaining_material_volume,
                    remaining_after_mm3: before.remaining_material_volume,
                    gouge_before_mm3: before.gouge_volume,
                    gouge_after_mm3: before.gouge_volume,
                    insufficient_before_mm3: before.insufficient_stock_volume,
                    insufficient_after_mm3: before.insufficient_stock_volume,
                    boundary_before_mm3: before.boundary_uncertain_volume,
                    boundary_after_mm3: before.boundary_uncertain_volume,
                    removed_remaining_mm3: 0.0,
                    source_fingerprint: fp,
                    feed_points,
                    rapid_points,
                    feed_length_mm: None,
                    rapid_length_mm: None,
                    feed_time_s: None,
                    rapid_time_s: None,
                    cycle_time_used_defaults: None,
                    carved_cells: 0,
                    generate_ms: t_gen.elapsed().as_secs_f64() * 1000.0,
                    validate_ms: 0.0,
                    cow_snapshot_ms: 0.0,
                    simulate_ms: 0.0,
                    diagnose_ms: 0.0,
                    total_ms,
                    cow_shared_after_clone: false,
                    isolated_storage_bytes: 0,
                    notes: vec![t!("rest.preflight.export_validation", e = e)],
                    collision_status: None,
                    accessibility_message: None,
                    accessibility_ms: 0.0,
                    swept_segments: None,
                    swept_subdivisions: None,
                    swept_component: None,
                    swept_uncertainty: None,
                    obstacle_name: None,
                    geometry_quality: None,
                    volume_metrics: Default::default(),
                };
                return Ok(RestPreflightPackage {
                    preflight: pf,
                    toolpath: Some(tp),
                    tool: tool.clone(),
                    candidate_index,
                    occupancy_fingerprint: rest.occupancy_content_fingerprint(),
                    occupancy_revision: rest.occupancy_revision(),
                    after_volume: None,
                    export_wcs,
                    prepared_export: None,
                    toolpath_fingerprint: None,
                    cam_job_fingerprint: None,
                    preflight_fingerprint: None,
                    identity_capture: None,
                    coverage_verdict: None,
                });
            }
        },
        Err(e) => {
            let _ = end_collision_profile();
            let (feed_points, rapid_points) = count_motions(&tp);
            let total_ms = t_all.elapsed().as_secs_f64() * 1000.0;
            let pf = RestMachiningPreflight {
                status: RestMachiningPreflightStatus::RejectedInvalidToolpath,
                remaining_before_mm3: before.remaining_material_volume,
                remaining_after_mm3: before.remaining_material_volume,
                gouge_before_mm3: before.gouge_volume,
                gouge_after_mm3: before.gouge_volume,
                insufficient_before_mm3: before.insufficient_stock_volume,
                insufficient_after_mm3: before.insufficient_stock_volume,
                boundary_before_mm3: before.boundary_uncertain_volume,
                boundary_after_mm3: before.boundary_uncertain_volume,
                removed_remaining_mm3: 0.0,
                source_fingerprint: fp,
                feed_points,
                rapid_points,
                feed_length_mm: None,
                rapid_length_mm: None,
                feed_time_s: None,
                rapid_time_s: None,
                cycle_time_used_defaults: None,
                carved_cells: 0,
                generate_ms: t_gen.elapsed().as_secs_f64() * 1000.0,
                validate_ms: 0.0,
                cow_snapshot_ms: 0.0,
                simulate_ms: 0.0,
                diagnose_ms: 0.0,
                total_ms,
                cow_shared_after_clone: false,
                isolated_storage_bytes: 0,
                notes: vec![t!("rest.preflight.feed_contract", e = e)],
                collision_status: None,
                accessibility_message: None,
                accessibility_ms: 0.0,
                swept_segments: None,
                swept_subdivisions: None,
                swept_component: None,
                swept_uncertainty: None,
                obstacle_name: None,
                geometry_quality: None,
                volume_metrics: Default::default(),
            };
            return Ok(RestPreflightPackage {
                preflight: pf,
                toolpath: Some(tp),
                tool: tool.clone(),
                candidate_index,
                occupancy_fingerprint: rest.occupancy_content_fingerprint(),
                occupancy_revision: rest.occupancy_revision(),
                after_volume: None,
                export_wcs,
                prepared_export: None,
                toolpath_fingerprint: None,
                cam_job_fingerprint: None,
                preflight_fingerprint: None,
                identity_capture: None,
                coverage_verdict: None,
            });
        }
    };
    tp = prepared_export.world_toolpath().clone();
    let generate_ms = t_gen.elapsed().as_secs_f64() * 1000.0;

    let mut engage_audit_mm = None;
    let mut engage_limit_mm = None;
    let mut engage_accepted = None;
    let mut engage_ref_kind: Option<String> = None;
    let mut engage_error_bound_mm: Option<f64> = None;
    let mut engage_ref_ms = 0.0f64;
    let mut engage_gate_ms = 0.0f64;
    let mut engage_notes: Vec<String> = Vec::new();
    if use_hf
        || matches!(
            candidate.operation_kind,
            Some(crate::cam::operations::OperationKind::AdaptiveClearing)
        )
    {
        let t_eng = Instant::now();
        let configured = adaptive_max_engage_mm(tool.diameter);
        // Engage reference clears the XY sampling plane; use real flute length so
        // temporal Occupancy removal matches cutting length (sim may use sub-cell FlatEnd).
        let flute = tool
            .flute_length
            .max(rest_simulation_flute_mm(rest, tool))
            .max(2.0 * rest.cell_size().z);
        let audit = preflight_adaptive_engage_gate(
            &tp,
            rest,
            tool.diameter,
            configured,
            job.stepover,
            flute,
            0.05,
        );
        engage_gate_ms = t_eng.elapsed().as_secs_f64() * 1000.0;
        engage_audit_mm = Some(audit.radial_engage_mm);
        engage_limit_mm = Some(audit.limit_mm);
        engage_accepted = Some(audit.accepted);
        engage_ref_kind = Some(format!("{:?}", audit.ref_kind));
        engage_error_bound_mm = Some(audit.error_bound_mm);
        engage_ref_ms = audit.reference_ms;
        engage_notes.extend(audit.notes.iter().cloned());
        engage_notes.push(format!(
            "EngageAudit radial={:.4} limit={:.4} accepted={} kind={:?} err={:.4} \
             ref_ms={:.1} gate_ms={engage_gate_ms:.1}",
            audit.radial_engage_mm,
            audit.limit_mm,
            audit.accepted,
            audit.ref_kind,
            audit.error_bound_mm,
            audit.reference_ms
        ));
        if !audit.accepted {
            let _ = end_collision_profile();
            let (feed_points, rapid_points) = count_motions(&tp);
            let total_ms = t_all.elapsed().as_secs_f64() * 1000.0;
            let mut volume_metrics = RestPreflightVolumeMetrics {
                occupancy_before_mm3: rest.remaining_volume_mm3(),
                occupancy_after_sim_mm3: rest.remaining_volume_mm3(),
                engage_audit_mm,
                engage_limit_mm,
                engage_accepted,
                engage_ref_kind: engage_ref_kind.clone(),
                engage_error_bound_mm,
                engage_ref_ms,
                hf_filter_queries: hf_queries,
                hf_filter_skips: hf_skips,
                path_segments_removed: path_removed,
                stage_generate_ms: generate_ms,
                stage_engage_gate_ms: engage_gate_ms,
                ..Default::default()
            };
            volume_metrics.finalize_exclusive(total_ms);
            let pf = RestMachiningPreflight {
                status: RestMachiningPreflightStatus::RejectedInvalidToolpath,
                remaining_before_mm3: before.remaining_material_volume,
                remaining_after_mm3: before.remaining_material_volume,
                gouge_before_mm3: before.gouge_volume,
                gouge_after_mm3: before.gouge_volume,
                insufficient_before_mm3: before.insufficient_stock_volume,
                insufficient_after_mm3: before.insufficient_stock_volume,
                boundary_before_mm3: before.boundary_uncertain_volume,
                boundary_after_mm3: before.boundary_uncertain_volume,
                removed_remaining_mm3: 0.0,
                source_fingerprint: fp,
                feed_points,
                rapid_points,
                feed_length_mm: None,
                rapid_length_mm: None,
                feed_time_s: None,
                rapid_time_s: None,
                cycle_time_used_defaults: None,
                carved_cells: 0,
                generate_ms,
                validate_ms: 0.0,
                cow_snapshot_ms: 0.0,
                simulate_ms: 0.0,
                diagnose_ms: 0.0,
                total_ms,
                cow_shared_after_clone: false,
                isolated_storage_bytes: 0,
                notes: engage_notes,
                collision_status: None,
                accessibility_message: None,
                accessibility_ms: 0.0,
                swept_segments: None,
                swept_subdivisions: None,
                swept_component: None,
                swept_uncertainty: None,
                obstacle_name: None,
                geometry_quality: None,
                volume_metrics,
            };
            return Ok(RestPreflightPackage {
                preflight: pf,
                toolpath: Some(tp),
                tool: tool.clone(),
                candidate_index,
                occupancy_fingerprint: rest.occupancy_content_fingerprint(),
                occupancy_revision: rest.occupancy_revision(),
                after_volume: None,
                export_wcs,
                prepared_export: Some(prepared_export.clone()),
                toolpath_fingerprint,
                cam_job_fingerprint,
                preflight_fingerprint,
                identity_capture,
                coverage_verdict,
            });
        }
    }

    let t_val = Instant::now();
    let (feed_points, rapid_points) = count_motions(&tp);
    let validate_ms = t_val.elapsed().as_secs_f64() * 1000.0;
    let occ_before = rest.remaining_volume_mm3();
    if feed_points == 0 {
        let _ = end_collision_profile();
        let pf = RestMachiningPreflight {
            status: RestMachiningPreflightStatus::RejectedInvalidToolpath,
            remaining_before_mm3: before.remaining_material_volume,
            remaining_after_mm3: before.remaining_material_volume,
            gouge_before_mm3: before.gouge_volume,
            gouge_after_mm3: before.gouge_volume,
            insufficient_before_mm3: before.insufficient_stock_volume,
            insufficient_after_mm3: before.insufficient_stock_volume,
            boundary_before_mm3: before.boundary_uncertain_volume,
            boundary_after_mm3: before.boundary_uncertain_volume,
            removed_remaining_mm3: 0.0,
            source_fingerprint: fp,
            feed_points,
            rapid_points,
            feed_length_mm: None,
            rapid_length_mm: None,
            feed_time_s: None,
            rapid_time_s: None,
            cycle_time_used_defaults: None,
            carved_cells: 0,
            generate_ms,
            validate_ms,
            cow_snapshot_ms: 0.0,
            simulate_ms: 0.0,
            diagnose_ms: 0.0,
            total_ms: t_all.elapsed().as_secs_f64() * 1000.0,
            cow_shared_after_clone: false,
            isolated_storage_bytes: 0,
            notes: vec![t!("rest.preflight.no_feed_points").into()],
            collision_status: None,
            accessibility_message: None,
            accessibility_ms: 0.0,
            swept_segments: None,
            swept_subdivisions: None,
            swept_component: None,
            swept_uncertainty: None,
            obstacle_name: None,
            geometry_quality: None,
            volume_metrics: RestPreflightVolumeMetrics {
                occupancy_before_mm3: occ_before,
                occupancy_after_sim_mm3: occ_before,
                occupancy_removed_mm3: 0.0,
                occupancy_minus_remaining_delta_mm3: 0.0,
                hf_filter_queries: hf_queries,
                hf_filter_skips: hf_skips,
                path_segments_removed: path_removed,
                ..Default::default()
            },
        };
        return Ok(RestPreflightPackage {
            preflight: pf,
            toolpath: Some(tp),
            tool: tool.clone(),
            candidate_index,
            occupancy_fingerprint: rest.occupancy_content_fingerprint(),
            occupancy_revision: rest.occupancy_revision(),
            after_volume: None,
            export_wcs,
            prepared_export: Some(prepared_export.clone()),
            toolpath_fingerprint,
            cam_job_fingerprint,
            preflight_fingerprint,
            identity_capture,
            coverage_verdict,
        });
    }
    // Approach gate: 3-axis only.
    if candidate.approach.normalize_or_zero().dot(DVec3::Z) < 0.9 {
        let _ = end_collision_profile();
        let pf = RestMachiningPreflight {
            status: RestMachiningPreflightStatus::RejectedInvalidToolpath,
            remaining_before_mm3: before.remaining_material_volume,
            remaining_after_mm3: before.remaining_material_volume,
            gouge_before_mm3: before.gouge_volume,
            gouge_after_mm3: before.gouge_volume,
            insufficient_before_mm3: before.insufficient_stock_volume,
            insufficient_after_mm3: before.insufficient_stock_volume,
            boundary_before_mm3: before.boundary_uncertain_volume,
            boundary_after_mm3: before.boundary_uncertain_volume,
            removed_remaining_mm3: 0.0,
            source_fingerprint: fp,
            feed_points,
            rapid_points,
            feed_length_mm: None,
            rapid_length_mm: None,
            feed_time_s: None,
            rapid_time_s: None,
            cycle_time_used_defaults: None,
            carved_cells: 0,
            generate_ms,
            validate_ms,
            cow_snapshot_ms: 0.0,
            simulate_ms: 0.0,
            diagnose_ms: 0.0,
            total_ms: t_all.elapsed().as_secs_f64() * 1000.0,
            cow_shared_after_clone: false,
            isolated_storage_bytes: 0,
            notes: vec![t!("rest.preflight.bad_orientation").into()],
            collision_status: None,
            accessibility_message: None,
            accessibility_ms: 0.0,
            swept_segments: None,
            swept_subdivisions: None,
            swept_component: None,
            swept_uncertainty: None,
            obstacle_name: None,
            geometry_quality: None,
            volume_metrics: RestPreflightVolumeMetrics {
                occupancy_before_mm3: occ_before,
                occupancy_after_sim_mm3: occ_before,
                occupancy_removed_mm3: 0.0,
                occupancy_minus_remaining_delta_mm3: 0.0,
                hf_filter_queries: hf_queries,
                hf_filter_skips: hf_skips,
                path_segments_removed: path_removed,
                ..Default::default()
            },
        };
        return Ok(RestPreflightPackage {
            preflight: pf,
            toolpath: Some(tp),
            tool: tool.clone(),
            candidate_index,
            occupancy_fingerprint: rest.occupancy_content_fingerprint(),
            occupancy_revision: rest.occupancy_revision(),
            after_volume: None,
            export_wcs,
            prepared_export: Some(prepared_export.clone()),
            toolpath_fingerprint,
            cam_job_fingerprint,
            preflight_fingerprint,
            identity_capture,
            coverage_verdict,
        });
    }

    // Phase 13.8 — swept assembly + Occupancy (before simulate).
    let axis = candidate.approach.normalize_or_zero();
    let axis = if axis.length_squared() < 1e-12 {
        DVec3::Z
    } else {
        axis
    };
    let default_ctx = AccessibilityContext {
        stock: Some(stock),
        ..AccessibilityContext::default()
    };
    let ctx = access_ctx.unwrap_or(&default_ctx);
    let t_access = Instant::now();
    let access = assess_assembly_motion(&tp, tool, axis, rest, before, ctx);
    let access_wall_ms = t_access.elapsed().as_secs_f64() * 1000.0;
    if access.collision.is_rejecting() {
        let status = RestMachiningPreflightStatus::RejectedCollision;
        let pf = RestMachiningPreflight {
            status,
            remaining_before_mm3: before.remaining_material_volume,
            remaining_after_mm3: before.remaining_material_volume,
            gouge_before_mm3: before.gouge_volume,
            gouge_after_mm3: before.gouge_volume,
            insufficient_before_mm3: before.insufficient_stock_volume,
            insufficient_after_mm3: before.insufficient_stock_volume,
            boundary_before_mm3: before.boundary_uncertain_volume,
            boundary_after_mm3: before.boundary_uncertain_volume,
            removed_remaining_mm3: 0.0,
            source_fingerprint: fp,
            feed_points,
            rapid_points,
            feed_length_mm: None,
            rapid_length_mm: None,
            feed_time_s: None,
            rapid_time_s: None,
            cycle_time_used_defaults: None,
            carved_cells: 0,
            generate_ms,
            validate_ms,
            cow_snapshot_ms: 0.0,
            simulate_ms: 0.0,
            diagnose_ms: 0.0,
            total_ms: t_all.elapsed().as_secs_f64() * 1000.0,
            cow_shared_after_clone: false,
            isolated_storage_bytes: 0,
            notes: vec![access.message.clone()],
            collision_status: Some(access.collision),
            accessibility_message: Some(access.message.clone()),
            accessibility_ms: access.analyze_ms,
            swept_segments: access.swept.as_ref().map(|s| s.checked_segments),
            swept_subdivisions: access.swept.as_ref().map(|s| s.checked_subdivisions),
            swept_component: access
                .swept
                .as_ref()
                .and_then(|s| s.collision_component.map(|c| c.label_de().to_string())),
            swept_uncertainty: access
                .swept
                .as_ref()
                .and_then(|s| s.uncertainty_reason.clone()),
            obstacle_name: access.swept.as_ref().and_then(|s| s.obstacle_name.clone()),
            geometry_quality: access
                .swept
                .as_ref()
                .and_then(|s| s.geometry_quality.map(|q| q.label_de().to_string())),
            volume_metrics: RestPreflightVolumeMetrics {
                occupancy_before_mm3: occ_before,
                occupancy_after_sim_mm3: occ_before,
                occupancy_removed_mm3: 0.0,
                occupancy_minus_remaining_delta_mm3: 0.0,
                hf_filter_queries: hf_queries,
                hf_filter_skips: hf_skips,
                path_segments_removed: path_removed,
                ..Default::default()
            },
        };
        let _ = end_collision_profile();
        return Ok(RestPreflightPackage {
            preflight: pf,
            toolpath: Some(tp),
            tool: tool.clone(),
            candidate_index,
            occupancy_fingerprint: rest.occupancy_content_fingerprint(),
            occupancy_revision: rest.occupancy_revision(),
            after_volume: None,
            export_wcs,
            prepared_export: Some(prepared_export.clone()),
            toolpath_fingerprint,
            cam_job_fingerprint,
            preflight_fingerprint,
            identity_capture,
            coverage_verdict,
        });
    }
    // Unknown → no unrestricted Accepted (safety: cannot invent Clear).
    let access_note = access.message.clone();
    let access_coll = access.collision;
    // Prefer outer wall timer as exclusive; analyze_ms is the report's internal clock.
    let access_ms = access_wall_ms.max(access.analyze_ms);
    let access_unknown = matches!(access.collision, CollisionStatus::Unknown);
    let swept_segments = access.swept.as_ref().map(|s| s.checked_segments);
    let swept_subdivisions = access.swept.as_ref().map(|s| s.checked_subdivisions);
    let swept_component = access
        .swept
        .as_ref()
        .and_then(|s| s.collision_component.map(|c| c.label_de().to_string()));
    let swept_uncertainty = access
        .swept
        .as_ref()
        .and_then(|s| s.uncertainty_reason.clone());
    let obstacle_name = access.swept.as_ref().and_then(|s| s.obstacle_name.clone());
    let geometry_quality = access
        .swept
        .as_ref()
        .and_then(|s| s.geometry_quality.map(|q| q.label_de().to_string()));

    let t_cow = Instant::now();
    // Arc clone — shares storage until first write (COW).
    let shared = {
        let probe = rest.clone();
        let shared = probe.shares_occupied_storage_with(rest);
        let _ = probe;
        shared
    };
    let cow_snapshot_ms = t_cow.elapsed().as_secs_f64() * 1000.0;

    let (after_vol, simulate_ms, carved, sim_prof) =
        simulate_rest_toolpath_profiled(rest, &tp, tool);
    let occ_after = after_vol.remaining_volume_mm3();
    let isolated_bytes = after_vol.occupied_storage_bytes();
    let cow_shared_after_sim = after_vol.shares_occupied_storage_with(rest);

    let t_diag = Instant::now();
    let (after_cmp, diagnose_mode) =
        crate::cam::rest_material_compare::compare_rest_to_target_for_preflight(
            before,
            &after_vol,
            stock,
            doc,
            scene,
            body_ids,
            CompareOptions {
                brep_tol_mm: BREP_CLASSIFY_TOL_MM,
                collect_overlay: false,
                sample_exterior_insufficient: true,
            },
        )
        .map_err(|e| t!("rest.preflight.diagnosis_failed", e = e))?;
    let diagnose_ms = t_diag.elapsed().as_secs_f64() * 1000.0;
    let diagnose_classify_ms = after_cmp.classify_ms;

    let t_pack = Instant::now();
    let (status, mut notes) = evaluate_preflight_diagnosis(before, &after_cmp, carved, fp.clone());
    notes.push(format!(
        "COW shared_after_clone={shared} shared_after_sim={cow_shared_after_sim} \
         isolated_bytes={isolated_bytes}"
    ));
    notes.push(format!(
        "Feed={feed_points} Rapid={rapid_points} carved={carved} gen={generate_ms:.2}ms \
         HF q={hf_queries} skip={hf_skips} path_dup_rm={path_removed}"
    ));
    notes.push(t!(
        "rest.preflight.volume_balance",
        occ_before = format!("{:.1}", occ_before),
        occ_after = format!("{:.1}", occ_after),
        occ_delta = format!("{:.1}", occ_before - occ_after),
        rem_before = format!("{:.1}", before.remaining_material_volume),
        rem_after = format!("{:.1}", after_cmp.remaining_material_volume),
        rem_delta = format!(
            "{:.1}",
            before.remaining_material_volume - after_cmp.remaining_material_volume
        ),
        dd = format!(
            "{:.1}",
            (occ_before - occ_after)
                - (before.remaining_material_volume - after_cmp.remaining_material_volume)
        )
    ));
    let (feed_length_mm, rapid_length_mm, feed_time_s, rapid_time_s, cycle_defs) =
        measure_toolpath_economics(&tp);
    notes.push(t!(
        "rest.preflight.path_economics",
        feed_len = format!("{:.1}", feed_length_mm.unwrap_or(0.0)),
        rapid_len = format!("{:.1}", rapid_length_mm.unwrap_or(0.0)),
        feed_s = format!("{:.2}", feed_time_s.unwrap_or(0.0)),
        rapid_s = format!("{:.2}", rapid_time_s.unwrap_or(0.0)),
        defaults = if cycle_defs { t!("rest.preflight.defaults") } else { "" }
    ));
    notes.push(access_note.clone());
    // Phase 13.27 — CoverageVerdict: collision status ≠ geometry coverage claim.
    let mut cov_entries = Vec::new();
    cov_entries.push(tool_assembly_coverage_entry(tool));
    let wp_present = !body_ids.is_empty()
        && body_ids.iter().all(|id| {
            doc.bodies
                .iter()
                .any(|b| b.id == *id && b.occt_shape.is_present())
        });
    cov_entries.push(workpiece_brep_entry(t!("rest.preflight.target_geometry"), wp_present));
    if let Some(ctx) = access_ctx {
        if ctx.table.is_some() {
            let has_cad = ctx.table_cad.is_some();
            let q = ctx.table_cad.map(|c| c.geometry_quality);
            cov_entries.push(aabb_obstacle_entry(
                t!("rest.preflight.machine_table"),
                "MachineTable",
                true,
                has_cad,
                q,
            ));
        }
        for (i, _) in ctx.fixtures.iter().enumerate() {
            let has_cad = ctx.fixture_cads.get(i).is_some();
            let q = ctx.fixture_cads.get(i).map(|c| c.geometry_quality);
            let name = ctx
                .fixture_names
                .get(i)
                .map(|s| (*s).to_string())
                .unwrap_or_else(|| format!("Fixture-{i}"));
            cov_entries.push(aabb_obstacle_entry(name, "Fixture", true, has_cad, q));
        }
        for (i, _) in ctx.keepouts.iter().enumerate() {
            let has_cad = ctx.keepout_cads.get(i).is_some();
            let q = ctx.keepout_cads.get(i).map(|c| c.geometry_quality);
            cov_entries.push(aabb_obstacle_entry(
                format!("KeepOut-{i}"),
                "KeepOut",
                true,
                has_cad,
                q,
            ));
        }
    }
    let verdict = evaluate_coverage_policy(cov_entries, access_coll);
    for n in &verdict.notes {
        notes.push(t!("rest.preflight.coverage_note", note = n));
    }
    notes.push(verdict.summary_de());
    coverage_verdict = Some(verdict.clone());

    let status = if !status.is_accepted() {
        status
    } else if access_unknown {
        notes.push(t!("rest.preflight.access_unknown").into());
        RestMachiningPreflightStatus::RejectedInaccessible
    } else if verdict.assessment.blocks_accept() {
        notes.push(t!("rest.preflight.coverage_refused").into());
        RestMachiningPreflightStatus::RejectedIncompleteCoverage
    } else if verdict.assessment.allows_unrestricted_accept() {
        RestMachiningPreflightStatus::Accepted
    } else if verdict.assessment.allows_limited_accept() {
        notes.push(t!("rest.preflight.coverage_limited").into());
        RestMachiningPreflightStatus::AcceptedLimitedCoverage
    } else {
        RestMachiningPreflightStatus::RejectedIncompleteCoverage
    };
    let coll_prof = end_collision_profile();
    notes.push(format!(
        "CollisionProfile broad_cand={} broad_excl={} narrow_exec={} cache_hits={} brep_q={} \
         assembly_ms={:.1} swept_occ_ms={:.1} obst_broad_ms={:.1} obst_narrow_ms={:.1}",
        coll_prof.broad_phase_candidates,
        coll_prof.broad_phase_excluded,
        coll_prof.narrow_executed,
        coll_prof.cache_hits,
        coll_prof.brep_queries,
        coll_prof.assembly_check_ms,
        coll_prof.swept_occupancy_ms,
        coll_prof.obstacle_broad_phase_ms,
        coll_prof.obstacle_narrow_phase_ms
    ));
    notes.push(format!(
        "Phase13.20 analytic_ms={:.3} calls={} hit={} clear={} unknown={} brep_dist_ms={:.3} \
         brep_q={} dispatch={:?}",
        coll_prof.analytic_narrow_ms,
        coll_prof.analytic_narrow_calls,
        coll_prof.analytic_hit,
        coll_prof.analytic_clear,
        coll_prof.analytic_unknown,
        coll_prof.brep_distance_ms,
        coll_prof.brep_queries,
        coll_prof.dispatch_counts
    ));
    notes.push(
        "Phase13.22 export fidelity: tips quantized to 4 decimals (identity WCS) before \
         engage/collision/sim — export polyline is the checked motion"
            .into(),
    );
    notes.push(format!(
        "Diagnose mode={diagnose_mode} classify_ms={diagnose_classify_ms:.2} wall_ms={diagnose_ms:.2} \
         sdf=not_in_path octree=not_in_path"
    ));
    notes.push(format!(
        "SimCarve {} engage_ref_ms={engage_ref_ms:.1} engage_gate_ms={engage_gate_ms:.1} \
         accessibility_ms={access_ms:.1} generate_ms={generate_ms:.1} simulate_ms={simulate_ms:.1} \
         diagnose_ms={diagnose_ms:.1}",
        sim_prof.format_line()
    ));
    notes.extend(engage_notes);
    reset_shape_cache();

    let t_fp = Instant::now();
    let occupancy_fingerprint = rest.occupancy_content_fingerprint();
    let occupancy_revision = rest.occupancy_revision();
    let fp_ms = t_fp.elapsed().as_secs_f64() * 1000.0;

    let mut volume_metrics = RestPreflightVolumeMetrics {
        occupancy_before_mm3: occ_before,
        occupancy_after_sim_mm3: occ_after,
        occupancy_removed_mm3: (occ_before - occ_after).max(0.0),
        occupancy_minus_remaining_delta_mm3: (occ_before - occ_after)
            - (before.remaining_material_volume - after_cmp.remaining_material_volume),
        hf_filter_queries: hf_queries,
        hf_filter_skips: hf_skips,
        path_segments_removed: path_removed,
        engage_audit_mm,
        engage_limit_mm,
        engage_accepted,
        engage_ref_kind,
        engage_error_bound_mm,
        broad_phase_candidates: coll_prof.broad_phase_candidates,
        broad_phase_excluded: coll_prof.broad_phase_excluded,
        narrow_executed: coll_prof.narrow_executed,
        brep_queries: coll_prof.brep_queries,
        diagnose_mode: Some(diagnose_mode.to_string()),
        diagnose_classify_ms,
        engage_ref_ms,
        sim_tip_stamps: sim_prof.tip_stamps,
        sim_cells_visited: sim_prof.cells_visited,
        sim_cells_cleared: sim_prof.cells_cleared,
        sim_make_mut_calls: sim_prof.make_mut_calls,
        sim_carve_geom_ms: sim_prof.carve_geom_ms,
        stage_generate_ms: generate_ms,
        stage_engage_gate_ms: engage_gate_ms,
        stage_path_validate_ms: validate_ms,
        stage_accessibility_ms: access_ms,
        stage_cow_ms: cow_snapshot_ms,
        stage_simulate_ms: simulate_ms,
        stage_diagnose_ms: diagnose_ms,
        nested_assembly_check_ms: coll_prof.assembly_check_ms,
        nested_swept_occupancy_ms: coll_prof.swept_occupancy_ms,
        nested_obstacle_broad_ms: coll_prof.obstacle_broad_phase_ms,
        nested_obstacle_narrow_ms: coll_prof.obstacle_narrow_phase_ms,
        analytic_narrow_ms: coll_prof.analytic_narrow_ms,
        analytic_narrow_calls: coll_prof.analytic_narrow_calls,
        analytic_hit: coll_prof.analytic_hit,
        analytic_clear: coll_prof.analytic_clear,
        analytic_unknown: coll_prof.analytic_unknown,
        brep_distance_ms: coll_prof.brep_distance_ms,
        dispatch_summary: format!("{:?}", coll_prof.dispatch_counts),
        ..Default::default()
    };
    let result_pack_ms = t_pack.elapsed().as_secs_f64() * 1000.0 + fp_ms;
    volume_metrics.stage_result_pack_ms = result_pack_ms;
    let total_ms = t_all.elapsed().as_secs_f64() * 1000.0;
    volume_metrics.finalize_exclusive(total_ms);
    notes.push(format!(
        "StageProfile {}",
        volume_metrics.format_exclusive_stages()
    ));

    let pf = RestMachiningPreflight {
        status,
        remaining_before_mm3: before.remaining_material_volume,
        remaining_after_mm3: after_cmp.remaining_material_volume,
        gouge_before_mm3: before.gouge_volume,
        gouge_after_mm3: after_cmp.gouge_volume,
        insufficient_before_mm3: before.insufficient_stock_volume,
        insufficient_after_mm3: after_cmp.insufficient_stock_volume,
        boundary_before_mm3: before.boundary_uncertain_volume,
        boundary_after_mm3: after_cmp.boundary_uncertain_volume,
        removed_remaining_mm3: before.remaining_material_volume
            - after_cmp.remaining_material_volume,
        source_fingerprint: fp,
        feed_points,
        rapid_points,
        feed_length_mm,
        rapid_length_mm,
        feed_time_s,
        rapid_time_s,
        cycle_time_used_defaults: Some(cycle_defs),
        carved_cells: carved,
        generate_ms,
        validate_ms,
        cow_snapshot_ms,
        simulate_ms,
        diagnose_ms,
        total_ms,
        cow_shared_after_clone: shared,
        isolated_storage_bytes: isolated_bytes,
        notes,
        collision_status: Some(access_coll),
        accessibility_message: Some(access_note),
        accessibility_ms: access_ms,
        swept_segments,
        swept_subdivisions,
        swept_component,
        swept_uncertainty,
        obstacle_name,
        geometry_quality,
        volume_metrics,
    };

    let after_volume = if status.is_accepted() {
        Some(after_vol)
    } else {
        None
    };
    Ok(RestPreflightPackage {
        preflight: pf,
        toolpath: Some(tp),
        tool: tool.clone(),
        candidate_index,
        occupancy_fingerprint,
        occupancy_revision,
        after_volume,
        export_wcs,
        prepared_export: Some(prepared_export.clone()),
        toolpath_fingerprint,
        cam_job_fingerprint,
        preflight_fingerprint,
        identity_capture,
        coverage_verdict,
    })
}

#[cfg(test)]
/// Diagnose-only preflight for an already generated toolpath (tests / intentional gouge).
pub fn preflight_existing_toolpath(
    rest: &RestVolume3D,
    stock: &StockBox,
    tool: &CuttingToolSpec,
    tp: &Toolpath,
    doc: &CadDocument,
    scene: &Scene,
    body_ids: &[crate::scene::object_id::BodyId],
    before: &RestMaterialComparison,
) -> Result<RestMachiningPreflight, String> {
    let t_all = Instant::now();
    let fp = RestMaterialFingerprint::from_comparison(before);
    let (feed_points, rapid_points) = count_motions(tp);
    if feed_points == 0 {
        return Ok(RestMachiningPreflight {
            status: RestMachiningPreflightStatus::RejectedInvalidToolpath,
            remaining_before_mm3: before.remaining_material_volume,
            remaining_after_mm3: before.remaining_material_volume,
            gouge_before_mm3: before.gouge_volume,
            gouge_after_mm3: before.gouge_volume,
            insufficient_before_mm3: before.insufficient_stock_volume,
            insufficient_after_mm3: before.insufficient_stock_volume,
            boundary_before_mm3: before.boundary_uncertain_volume,
            boundary_after_mm3: before.boundary_uncertain_volume,
            removed_remaining_mm3: 0.0,
            source_fingerprint: fp,
            feed_points,
            rapid_points,
            feed_length_mm: None,
            rapid_length_mm: None,
            feed_time_s: None,
            rapid_time_s: None,
            cycle_time_used_defaults: None,
            carved_cells: 0,
            generate_ms: 0.0,
            validate_ms: 0.0,
            cow_snapshot_ms: 0.0,
            simulate_ms: 0.0,
            diagnose_ms: 0.0,
            total_ms: t_all.elapsed().as_secs_f64() * 1000.0,
            cow_shared_after_clone: false,
            isolated_storage_bytes: 0,
            notes: vec!["Keine Feed-Punkte".into()],
            collision_status: None,
            accessibility_message: None,
            accessibility_ms: 0.0,
            swept_segments: None,
            swept_subdivisions: None,
            swept_component: None,
            swept_uncertainty: None,
            obstacle_name: None,
            geometry_quality: None,
            volume_metrics: Default::default(),
        });
    }
    let t_cow = Instant::now();
    let cow_shared_after_clone = rest.clone().shares_occupied_storage_with(rest);
    let cow_snapshot_ms = t_cow.elapsed().as_secs_f64() * 1000.0;
    let (after_vol, simulate_ms, carved) = simulate_rest_toolpath(rest, tp, tool);
    let t_diag = Instant::now();
    let (after_cmp, diagnose_mode) =
        crate::cam::rest_material_compare::compare_rest_to_target_for_preflight(
            before,
            &after_vol,
            stock,
            doc,
            scene,
            body_ids,
            CompareOptions {
                brep_tol_mm: BREP_CLASSIFY_TOL_MM,
                collect_overlay: false,
                sample_exterior_insufficient: true,
            },
        )?;
    let diagnose_ms = t_diag.elapsed().as_secs_f64() * 1000.0;
    let mut notes_diag = vec![format!(
        "Diagnose mode={diagnose_mode} classify_ms={:.2}",
        after_cmp.classify_ms
    )];
    let (status, mut notes) = evaluate_preflight_diagnosis(before, &after_cmp, carved, fp.clone());
    notes.append(&mut notes_diag);
    let (feed_length_mm, rapid_length_mm, feed_time_s, rapid_time_s, cycle_defs) =
        measure_toolpath_economics(tp);
    Ok(RestMachiningPreflight {
        status,
        remaining_before_mm3: before.remaining_material_volume,
        remaining_after_mm3: after_cmp.remaining_material_volume,
        gouge_before_mm3: before.gouge_volume,
        gouge_after_mm3: after_cmp.gouge_volume,
        insufficient_before_mm3: before.insufficient_stock_volume,
        insufficient_after_mm3: after_cmp.insufficient_stock_volume,
        boundary_before_mm3: before.boundary_uncertain_volume,
        boundary_after_mm3: after_cmp.boundary_uncertain_volume,
        removed_remaining_mm3: before.remaining_material_volume
            - after_cmp.remaining_material_volume,
        source_fingerprint: fp,
        feed_points,
        rapid_points,
        feed_length_mm,
        rapid_length_mm,
        feed_time_s,
        rapid_time_s,
        cycle_time_used_defaults: Some(cycle_defs),
        carved_cells: carved,
        generate_ms: 0.0,
        validate_ms: 0.0,
        cow_snapshot_ms,
        simulate_ms,
        diagnose_ms,
        total_ms: t_all.elapsed().as_secs_f64() * 1000.0,
        cow_shared_after_clone,
        isolated_storage_bytes: after_vol.occupied_storage_bytes(),
        notes,
        collision_status: None,
        accessibility_message: None,
        accessibility_ms: 0.0,
        swept_segments: None,
        swept_subdivisions: None,
        swept_component: None,
        swept_uncertainty: None,
        obstacle_name: None,
        geometry_quality: None,
        volume_metrics: Default::default(),
    })
}

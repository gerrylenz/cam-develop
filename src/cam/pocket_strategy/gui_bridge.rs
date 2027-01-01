//! Phase 14.32.5 — bridge from the productive GUI/session path into
//! [`run_pocket_strategy`]. Diagnostics and classic Unsupported fallback only.

use crate::cam::collision::{
    CollisionGeometry, CollisionTolerances, CollisionVerdict, ToolAssembly,
    ToolpathCollisionOptions, check_toolpath_3d,
};
use crate::cam::heightfield::HeightField;
use crate::cam::geometry_snapshot::SessionDerivationSeq;
use crate::cam::occupancy::OccupancyGrid;
use crate::cam::stock::StockBox;
use crate::cam::toolpath::Toolpath;
use crate::cam::toolpath_gen::generate_with_rest;
use crate::cam::toolpath_job::ToolpathJobSpec;
use crate::geometry::bounding_box::Aabb;
use crate::scene::object_id::{OperationId, ToolpathId};
use glam::DVec3;

use super::engine::run_pocket_strategy;
use super::material_balance::{PocketMaterialBalance, release_verdict};
use super::planner::RegionPlanKind;
use super::region::PocketRegion;
use super::request::PocketStrategyRequest;
use super::result::PocketStrategyResult;
use super::stock::{PocketStockModel, StockVersion};
use super::types::{OccupancyCoverage, PocketBudget, PocketMachiningVerdict};

/// Which pocket generator produced the path in the GUI pipeline.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PocketEngineMode {
    Regional,
    ClassicFallback,
}

impl PocketEngineMode {
    pub fn label_de(self) -> &'static str {
        match self {
            Self::Regional => t!("pocket.gui.mode_regional"),
            Self::ClassicFallback => t!("pocket.gui.mode_classic"),
        }
    }
}

/// Per-operation diagnosis sourced from the real engine result (not estimated).
#[derive(Debug, Clone)]
pub struct PocketGuiDiagnosis {
    pub toolpath_id: Option<ToolpathId>,
    pub engine_mode: PocketEngineMode,
    pub verdict: PocketMachiningVerdict,
    pub exportable: bool,
    pub message: String,
    pub fallback_reason: Option<String>,
    pub strategy_summary: String,
    pub regions_total: usize,
    pub regions_planned: usize,
    pub regions_fully: usize,
    pub regions_partial: usize,
    pub regions_uncertain: usize,
    pub coverage_ratio: Option<f64>,
    pub stock_version: u64,
    pub derivation_seq: u64,
    pub collision_status: String,
    /// Verdict of the pocket engine on its planning HeightField (planning aid;
    /// never the release authority since W1.2).
    pub engine_verdict: PocketMachiningVerdict,
    /// Everything except material coverage is proven by the engine: path,
    /// 14.28 Clear/AllowedCut, validated carve, no uncertain region.
    pub release_preconditions_ok: bool,
    /// Region + tool reach for the productive material balance.
    pub material_region: Option<PocketRegion>,
    pub material_reach_radius_mm: f64,
    /// W1.2: balance on `RestVolume3D.occupied[]` — the export authority.
    pub material_balance: Option<PocketMaterialBalance>,
}

impl PocketGuiDiagnosis {
    pub fn lines_de(&self) -> Vec<String> {
        let mut lines = vec![
            t!("pocket.gui.engine", mode = self.engine_mode.label_de()),
            t!("pocket.gui.strategy", strategy = self.strategy_summary),
            format!("Verdict: {}", self.verdict.label_de()),
            t!(
                "pocket.gui.regions",
                total = self.regions_total,
                planned = self.regions_planned,
                fully = self.regions_fully,
                partial = self.regions_partial,
                uncertain = self.regions_uncertain
            ),
            t!(
                "pocket.gui.planning_coverage",
                coverage = self
                    .coverage_ratio
                    .map(|c| format!("{:.1}%", c * 100.0))
                    .unwrap_or_else(|| "—".into())
            ),
            t!(
                "pocket.gui.stock_version",
                version = self.stock_version,
                epoch = self.derivation_seq,
                collision = self.collision_status
            ),
            if self.exportable {
                t!("pocket.gui.export_released").to_string()
            } else {
                t!("pocket.gui.export_blocked").to_string()
            },
            self.message.clone(),
        ];
        match &self.material_balance {
            Some(b) => lines.push(b.line_de()),
            None if self.release_preconditions_ok => {
                lines.push(t!("pocket.gui.balance_unproven").into())
            }
            None => {}
        }
        if let Some(r) = &self.fallback_reason {
            lines.push(t!("pocket.gui.fallback_reason", r = r));
        }
        lines
    }

    fn from_regional(
        tid: ToolpathId,
        result: &PocketStrategyResult,
        reach_r: f64,
    ) -> Self {
        let zig = result
            .region_decisions
            .iter()
            .filter(|d| d.plan == RegionPlanKind::Zigzag)
            .count();
        let spi = result
            .region_decisions
            .iter()
            .filter(|d| d.plan == RegionPlanKind::Spiral)
            .count();
        let planned = result
            .region_decisions
            .iter()
            .filter(|d| matches!(d.plan, RegionPlanKind::Zigzag | RegionPlanKind::Spiral))
            .count();
        let uncertain = result
            .region_decisions
            .iter()
            .filter(|d| d.plan == RegionPlanKind::Uncertain)
            .count();
        let strategy = if zig > 0 && spi > 0 {
            t!("pocket.gui.mixed", zig = zig, spi = spi)
        } else if spi > 0 {
            format!("Spiral ({spi})")
        } else if zig > 0 {
            format!("Zigzag ({zig})")
        } else {
            t!("pocket.gui.no_regional_path").into()
        };
        let collision_status = result
            .revalidation
            .as_ref()
            .map(|c| c.verdict.label_de().to_string())
            .or_else(|| {
                result
                    .passes
                    .last()
                    .map(|p| p.collision.label_de().to_string())
            })
            .unwrap_or_else(|| t!("pocket.gui.not_checked").into());
        let collision_ok = result.passes.last().is_some_and(|p| {
            matches!(
                p.collision,
                CollisionVerdict::Clear | CollisionVerdict::AllowedCut
            )
        });
        let preconditions_ok = collision_ok
            && result.final_coverage.is_some()
            && uncertain == 0
            && !matches!(
                result.verdict,
                PocketMachiningVerdict::Uncertain | PocketMachiningVerdict::Unsupported
            );
        Self {
            toolpath_id: Some(tid),
            engine_mode: PocketEngineMode::Regional,
            verdict: result.verdict,
            exportable: result.is_exportable(),
            message: result.message.clone(),
            fallback_reason: None,
            strategy_summary: strategy,
            regions_total: result.region_decisions.len(),
            regions_planned: planned,
            regions_fully: if result.verdict == PocketMachiningVerdict::FullyMachined {
                planned
            } else {
                0
            },
            regions_partial: if result.verdict == PocketMachiningVerdict::PartiallyMachined {
                planned
            } else {
                0
            },
            regions_uncertain: uncertain,
            coverage_ratio: result.final_coverage.map(|c| c.coverage_ratio),
            stock_version: result.stock.version.0,
            derivation_seq: result.region.derivation_seq.0,
            collision_status,
            engine_verdict: result.verdict,
            release_preconditions_ok: preconditions_ok,
            material_region: Some(result.region.clone()),
            material_reach_radius_mm: reach_r,
            material_balance: None,
        }
    }

    /// W1.2 — decide verdict and export from the productive material balance
    /// (`RestVolume3D`). The engine's HeightField verdict stays in
    /// `engine_verdict` for diagnosis only.
    pub fn apply_material_balance(&mut self, balance: Option<PocketMaterialBalance>) {
        let (verdict, exportable) = release_verdict(
            self.release_preconditions_ok,
            self.engine_verdict,
            balance.as_ref(),
        );
        self.material_balance = balance;
        self.verdict = verdict;
        self.exportable = exportable;
        if self.engine_mode == PocketEngineMode::Regional {
            self.regions_fully = if verdict == PocketMachiningVerdict::FullyMachined {
                self.regions_planned
            } else {
                0
            };
            self.regions_partial = if verdict == PocketMachiningVerdict::PartiallyMachined {
                self.regions_planned
            } else {
                0
            };
        } else {
            self.regions_fully = usize::from(exportable);
            self.regions_partial =
                usize::from(verdict == PocketMachiningVerdict::PartiallyMachined);
        }
    }
}

/// Outcome of the productive pocket path (GUI / session).
#[derive(Debug)]
pub enum PocketPathOutcome {
    /// Regional engine produced a path (may be non-exportable PartiallyMachined).
    Accepted {
        toolpath: Toolpath,
        diagnosis: PocketGuiDiagnosis,
        /// Authoritative pocket stock after validated carve (if any).
        stock: PocketStockModel,
    },
    /// Explicit Unsupported → classic generator, same collision/coverage gates.
    ClassicFallback {
        toolpath: Toolpath,
        diagnosis: PocketGuiDiagnosis,
        stock: PocketStockModel,
    },
    /// Fail-closed — no path for the operation.
    Rejected { diagnosis: PocketGuiDiagnosis },
}

fn stock_model_from_session(
    stock_box: &StockBox,
    rest_hf: Option<&HeightField>,
    seq: SessionDerivationSeq,
    budget: &PocketBudget,
) -> PocketStockModel {
    if let Some(hf) = rest_hf {
        let occupancy = OccupancyGrid::from_heightfield(hf, budget.occupancy_resolution);
        PocketStockModel {
            version: StockVersion(1),
            derivation_seq: seq,
            heightfield: hf.clone(),
            occupancy,
            notes: vec![t!("pocket.gui.occupancy_from_session").into()],
        }
    } else {
        PocketStockModel::from_stock_box(stock_box, seq, 64, budget.occupancy_resolution)
    }
}

fn collision_geometry(
    stock: Option<&StockBox>,
    table: Option<&Aabb>,
    fixtures: &[crate::cam::collision::FixtureShape],
) -> CollisionGeometry {
    let mut g = CollisionGeometry::new();
    if let Some(s) = stock {
        g = g.with_stock(s);
    }
    if let Some(bb) = table {
        g = g.with_table(t!("pocket.gui.machine_table"), *bb);
    }
    for (i, f) in fixtures.iter().enumerate() {
        g = g.with_fixture_shape(t!("pocket.gui.fixture", n = i + 1), f);
    }
    g
}

fn axis_from_job(job: &ToolpathJobSpec) -> DVec3 {
    let n = job.feature.orientation.normalize_or_zero();
    if n.length_squared() < 1e-12 {
        DVec3::Z
    } else {
        n
    }
}

fn diagnosis_rejected(
    mode: PocketEngineMode,
    verdict: PocketMachiningVerdict,
    message: impl Into<String>,
    fallback_reason: Option<String>,
    stock: &PocketStockModel,
    seq: SessionDerivationSeq,
) -> PocketGuiDiagnosis {
    PocketGuiDiagnosis {
        toolpath_id: None,
        engine_mode: mode,
        verdict,
        exportable: false,
        message: message.into(),
        fallback_reason,
        strategy_summary: "—".into(),
        regions_total: 0,
        regions_planned: 0,
        regions_fully: 0,
        regions_partial: 0,
        regions_uncertain: 0,
        coverage_ratio: None,
        stock_version: stock.version.0,
        derivation_seq: seq.0,
        collision_status: "—".into(),
        engine_verdict: verdict,
        release_preconditions_ok: false,
        material_region: None,
        material_reach_radius_mm: 0.0,
        material_balance: None,
    }
}

/// AABB of `bb`'s corners in the coordinates of `frame`.
fn local_aabb(bb: &Aabb, frame: &crate::cam::cut_frame::CutFrame) -> Aabb {
    box_of(bb, |p| frame.local(p))
}

/// Box round `bb`'s corners as `to` moves them.
fn box_of(bb: &Aabb, to: impl Fn(DVec3) -> DVec3) -> Aabb {
    let mut lo = DVec3::splat(f64::INFINITY);
    let mut hi = DVec3::splat(f64::NEG_INFINITY);
    for i in 0..8 {
        let p = to(DVec3::new(
            if i & 1 == 0 { bb.min.x } else { bb.max.x },
            if i & 2 == 0 { bb.min.y } else { bb.max.y },
            if i & 4 == 0 { bb.min.z } else { bb.max.z },
        ));
        lo = lo.min(p);
        hi = hi.max(p);
    }
    Aabb { min: lo, max: hi }
}

/// The box round the stock in the coordinates of `frame`. A round one's own
/// box stands out far beyond it when turned (Ø60 by 130°: 12 mm of stock
/// over the tube that is none): it is measured along the frame's axes.
fn stock_in_frame(stock: &StockBox, frame: &crate::cam::cut_frame::CutFrame) -> StockBox {
    let crate::cam::stock::StockShape::Cylinder { .. } = stock.shape else {
        return stock.boxed(|b| local_aabb(b, frame));
    };
    let axes = [frame.x, frame.y, frame.z];
    let (mut min, mut max) = (DVec3::ZERO, DVec3::ZERO);
    for (k, a) in axes.into_iter().enumerate() {
        max[k] = stock.extent_along(a) - frame.origin.dot(a);
        min[k] = -stock.extent_along(-a) - frame.origin.dot(a);
    }
    stock.boxed(|_| Aabb { min, max })
}

/// The pocket job in the coordinates of `frame` (its axis = +Z there).
fn job_in_frame(job: &ToolpathJobSpec, frame: &crate::cam::cut_frame::CutFrame) -> ToolpathJobSpec {
    let p = |v: DVec3| frame.local(v);
    let d = |v: DVec3| frame.local_dir(v);
    let mut j = job.clone();
    let f = &mut j.feature;
    f.bounds = f.bounds.map(|b| local_aabb(&b, frame));
    f.position = p(f.position);
    f.orientation = d(f.orientation);
    // (Measured along the axis from the world's origin: left as it was, the
    // layers began at the floor and the cutter went down through the wall.)
    f.material_top_axis = f.material_top_axis.map(|s| s - frame.origin.dot(frame.z));
    f.cleared_top_axis = f.cleared_top_axis.map(|s| s - frame.origin.dot(frame.z));
    f.boundary_polyline = f.boundary_polyline.iter().map(|v| p(*v)).collect();
    f.inner_boundary_polylines = f.inner_boundary_polylines.iter().map(|r| r.iter().map(|v| p(*v)).collect()).collect();
    for e in &mut f.open_side_entries {
        e.mid = p(e.mid);
        e.out = d(e.out);
    }
    j.wcs = crate::cam::wcs::WcsFrame {
        origin: p(job.wcs.origin),
        orientation: glam::DQuat::from_mat3(&glam::DMat3::from_cols(frame.x, frame.y, frame.z)).inverse() * job.wcs.orientation,
    };
    j.stock_aabb = job.stock_aabb.map(|b| local_aabb(&b, frame));
    // Round stock (axis world Z) turned: its enclosing box (more material).
    j.stock_round = None;
    j.approach = d(job.approach);
    for i in &mut j.islands {
        i.center_world = p(i.center_world);
    }
    for o in &mut j.facing_obstacle_polys {
        o.points_world = o.points_world.iter().map(|v| p(*v)).collect();
    }
    j
}

/// 3+1 (accepted 2026-12-06): a pocket of a setup in a rotary position runs
/// in its cut frame — job, stock box (its enclosing box there: exact for 90°
/// positions, more material otherwise), table and fixtures turned so the
/// axis is +Z; the remaining-material field of the job frame is used as it
/// is; path and field are turned back. `placement`: how the part stands on
/// the machine, whose table does not turn with it. The region of the diagnosis stays in
/// the frame (the session balances it with the same frame).
pub fn generate_pocket_in_rotary_position(
    job: &ToolpathJobSpec,
    id: ToolpathId,
    op_id: OperationId,
    stock_box: &StockBox,
    rest_hf: Option<&HeightField>,
    seq: SessionDerivationSeq,
    table: Option<&Aabb>,
    fixtures: &[crate::cam::collision::FixtureShape],
    placement: &crate::cam::machine_kinematics::MachinePlacement,
) -> PocketPathOutcome {
    let axis = axis_from_job(job);
    // (From straight below is turned too: by 180°.)
    if axis.z < 1.0 - 1e-6 {
        let frame = crate::cam::toolpath_gen::cut_frame_for_job(job);
        let local_job = job_in_frame(job, &frame);
        let local_stock = stock_in_frame(stock_box, &frame);
        let local_hf = rest_hf.filter(|h| h.frame_matches(&frame)).map(|h| {
            let mut h = h.clone();
            h.frame = None;
            h.stock_world_aabb = local_stock.aabb;
            h
        });
        // (Likewise the material the corners are looked at in: read in the
        // world's place nothing of it was found.)
        let mut local_job = local_job;
        if let Some(c) = local_job.corners.as_mut() {
            c.material = c.material.take().filter(|h| h.frame_matches(&frame)).map(|h| {
                let mut h = (*h).clone();
                h.frame = None;
                h.stock_world_aabb = local_stock.aabb;
                std::sync::Arc::new(h)
            });
        }
        // (Turned with the part as well it stood above a window cut from
        // below. About an unknown centre nobody knows better.)
        let local_table = table.map(|t| match *placement {
            crate::cam::machine_kinematics::MachinePlacement::Turned { q, centre: Some(c), .. } => {
                let inv = q.inverse();
                box_of(t, |m| frame.local(c + inv * (m - c)))
            }
            _ => local_aabb(t, &frame),
        });
        let local_fixtures: Vec<crate::cam::collision::FixtureShape> = fixtures
            .iter()
            .filter_map(|f| {
                use crate::cam::collision::FixtureShape;
                match f {
                    FixtureShape::Box(b) => Some(FixtureShape::Box(local_aabb(b, &frame))),
                    FixtureShape::Body(b) => b.mapped(|p| frame.local(p)).map(|b| FixtureShape::Body(std::sync::Arc::new(b))),
                }
            })
            .collect();
        let out = generate_pocket_for_gui(
            &local_job,
            id,
            op_id,
            &local_stock,
            local_hf.as_ref(),
            seq,
            local_table.as_ref(),
            &local_fixtures,
        );
        let back_path = |mut tp: Toolpath| {
            for pt in &mut tp.points {
                pt.position = frame.world(pt.position);
            }
            tp
        };
        let back_stock = |mut st: PocketStockModel| {
            st.heightfield.frame = Some(frame);
            st.heightfield.stock_world_aabb = stock_box.aabb;
            st
        };
        return match out {
            PocketPathOutcome::Accepted { toolpath, diagnosis, stock } => {
                PocketPathOutcome::Accepted { toolpath: back_path(toolpath), diagnosis, stock: back_stock(stock) }
            }
            PocketPathOutcome::ClassicFallback { toolpath, diagnosis, stock } => {
                PocketPathOutcome::ClassicFallback { toolpath: back_path(toolpath), diagnosis, stock: back_stock(stock) }
            }
            r @ PocketPathOutcome::Rejected { .. } => r,
        };
    }
    generate_pocket_for_gui(job, id, op_id, stock_box, rest_hf, seq, table, fixtures)
}

/// Productive GUI pocket path: regional engine first; classic only on Unsupported.
pub fn generate_pocket_for_gui(
    job: &ToolpathJobSpec,
    id: ToolpathId,
    op_id: OperationId,
    stock_box: &StockBox,
    rest_hf: Option<&HeightField>,
    seq: SessionDerivationSeq,
    table: Option<&Aabb>,
    fixtures: &[crate::cam::collision::FixtureShape],
) -> PocketPathOutcome {
    let budget = PocketBudget::default();
    let stock = stock_model_from_session(stock_box, rest_hf, seq, &budget);
    let assembly = ToolAssembly::from_tool(&job.tool);
    let geom = collision_geometry(Some(stock_box), table, fixtures);
    let axis = axis_from_job(job);

    let req = PocketStrategyRequest::new(job.clone(), stock.clone(), assembly.clone())
        .with_collision_geometry(geom.clone())
        .with_seqs(seq, seq);
    let mut req = req;
    req.axis = axis;
    req.tolerances = CollisionTolerances::default();
    req.budget = budget;

    eprintln!(
        "POCKET_ENGINE_CALL=run_pocket_strategy op={} toolpath={} epoch={} stock_v={}",
        op_id.0, id.0, seq.0, stock.version.0
    );

    let result = run_pocket_strategy(req);

    // Explicit Unsupported → controlled classic fallback (same gates).
    if result.verdict == PocketMachiningVerdict::Unsupported {
        return classic_fallback_with_gates(
            job,
            id,
            op_id,
            rest_hf,
            stock_box,
            seq,
            &assembly,
            &geom,
            axis,
            result.message.clone(),
        );
    }

    // Fail-closed for Collision / Uncertain / Unmachined without a usable path,
    // and for PartiallyMachined without a path. If a path exists after Clear/AllowedCut
    // carve, accept it into the session (export still gated by FullyMachined).
    let Some(pass) = result.passes.last() else {
        let mut diagnosis =
            PocketGuiDiagnosis::from_regional(id, &result, job.tool.diameter * 0.5);
        diagnosis.toolpath_id = None;
        eprintln!(
            "POCKET_ENGINE_MODE=Regional op={} verdict={:?} exportable=false (no path)",
            op_id.0, result.verdict
        );
        return PocketPathOutcome::Rejected { diagnosis };
    };

    // Rejecting collision already returned without carve — do not accept path.
    if matches!(
        pass.collision,
        CollisionVerdict::Collision | CollisionVerdict::Uncertain | CollisionVerdict::Unsupported
    ) {
        let diagnosis =
            PocketGuiDiagnosis::from_regional(id, &result, job.tool.diameter * 0.5);
        eprintln!(
            "POCKET_ENGINE_MODE=Regional op={} verdict={:?} collision={:?} rejected",
            op_id.0, result.verdict, pass.collision
        );
        return PocketPathOutcome::Rejected { diagnosis };
    }

    let mut tp = pass.path.clone();
    tp.id = id;
    let diagnosis = PocketGuiDiagnosis::from_regional(id, &result, job.tool.diameter * 0.5);
    eprintln!(
        "POCKET_ENGINE_MODE=Regional op={} verdict={:?} exportable={} strategy={}",
        op_id.0, result.verdict, diagnosis.exportable, diagnosis.strategy_summary
    );
    PocketPathOutcome::Accepted {
        toolpath: tp,
        diagnosis,
        stock: result.stock,
    }
}

fn classic_fallback_with_gates(
    job: &ToolpathJobSpec,
    id: ToolpathId,
    op_id: OperationId,
    rest_hf: Option<&HeightField>,
    stock_box: &StockBox,
    seq: SessionDerivationSeq,
    assembly: &ToolAssembly,
    geom: &CollisionGeometry,
    axis: DVec3,
    unsupported_msg: String,
) -> PocketPathOutcome {
    eprintln!(
        "POCKET_ENGINE_MODE=ClassicFallback op={} reason=Unsupported",
        op_id.0
    );
    let budget = PocketBudget::default();
    let mut stock = stock_model_from_session(stock_box, rest_hf, seq, &budget);

    let tp = match generate_with_rest(job, id, rest_hf) {
        Ok(t) => t,
        Err(e) => {
            return PocketPathOutcome::Rejected {
                diagnosis: diagnosis_rejected(
                    PocketEngineMode::ClassicFallback,
                    PocketMachiningVerdict::Unmachined,
                    t!("pocket.gui.classic_gen_failed", e = e),
                    Some(unsupported_msg),
                    &stock,
                    seq,
                ),
            };
        }
    };

    let opts = ToolpathCollisionOptions {
        allow_cutting_engagement: true,
        default_axis: axis,
        tolerances: CollisionTolerances::default(),
    };
    let col = check_toolpath_3d(&tp, assembly, geom, &opts);
    if !matches!(
        col.verdict,
        CollisionVerdict::Clear | CollisionVerdict::AllowedCut
    ) {
        return PocketPathOutcome::Rejected {
            diagnosis: PocketGuiDiagnosis {
                toolpath_id: Some(id),
                engine_mode: PocketEngineMode::ClassicFallback,
                verdict: if col.verdict == CollisionVerdict::Unsupported {
                    PocketMachiningVerdict::Unsupported
                } else if col.verdict == CollisionVerdict::Uncertain {
                    PocketMachiningVerdict::Uncertain
                } else {
                    PocketMachiningVerdict::Unmachined
                },
                exportable: false,
                message: t!("pocket.gui.classic_collision", message = col.message),
                fallback_reason: Some(unsupported_msg),
                strategy_summary: t!("pocket.gui.classic_auto").into(),
                regions_total: 1,
                regions_planned: 0,
                regions_fully: 0,
                regions_partial: 0,
                regions_uncertain: 0,
                coverage_ratio: None,
                stock_version: stock.version.0,
                derivation_seq: seq.0,
                collision_status: col.verdict.label_de().to_string(),
                engine_verdict: PocketMachiningVerdict::Unmachined,
                release_preconditions_ok: false,
                material_region: None,
                material_reach_radius_mm: 0.0,
                material_balance: None,
            },
        };
    }

    let region = super::region::PocketRegion::from_job(job, seq);
    let coverage = match stock.apply_validated_carve(&tp, &job.tool, axis, &region, &budget, seq)
    {
        Ok(c) => Some(c),
        Err(e) => {
            return PocketPathOutcome::Rejected {
                diagnosis: diagnosis_rejected(
                    PocketEngineMode::ClassicFallback,
                    PocketMachiningVerdict::Uncertain,
                    t!("pocket.gui.classic_carve_rejected", e = e),
                    Some(unsupported_msg),
                    &stock,
                    seq,
                ),
            };
        }
    };

    let (verdict, exportable, msg) = match coverage {
        Some(c) if c.meets_full_tolerance() => (
            PocketMachiningVerdict::FullyMachined,
            true,
            t!(
                "pocket.gui.classic_fully",
                coverage = format!("{:.3}", c.coverage_ratio),
                msg = unsupported_msg
            ),
        ),
        Some(c) => (
            PocketMachiningVerdict::PartiallyMachined,
            false,
            t!("pocket.gui.classic_partial", coverage = format!("{:.3}", c.coverage_ratio)),
        ),
        None => (
            PocketMachiningVerdict::Unmachined,
            false,
            t!("pocket.gui.classic_no_coverage").into(),
        ),
    };

    PocketPathOutcome::ClassicFallback {
        toolpath: tp,
        diagnosis: PocketGuiDiagnosis {
            toolpath_id: Some(id),
            engine_mode: PocketEngineMode::ClassicFallback,
            verdict,
            exportable,
            message: msg,
            fallback_reason: Some(unsupported_msg),
            strategy_summary: t!("pocket.gui.classic_rest_auto").into(),
            regions_total: 1,
            regions_planned: 1,
            regions_fully: if exportable { 1 } else { 0 },
            regions_partial: if matches!(verdict, PocketMachiningVerdict::PartiallyMachined) {
                1
            } else {
                0
            },
            regions_uncertain: 0,
            coverage_ratio: coverage.map(|c: OccupancyCoverage| c.coverage_ratio),
            stock_version: stock.version.0,
            derivation_seq: seq.0,
            collision_status: col.verdict.label_de().to_string(),
            engine_verdict: verdict,
            release_preconditions_ok: coverage.is_some(),
            material_region: Some(region.clone()),
            material_reach_radius_mm: job.tool.diameter * 0.5,
            material_balance: None,
        },
        stock,
    }
}

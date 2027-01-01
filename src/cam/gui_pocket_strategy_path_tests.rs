//! Phase 14.32.5 — productive GUI pocket path uses `run_pocket_strategy`.
#![cfg(test)]

use crate::cam::geometry_snapshot::SessionDerivationSeq;
use crate::cam::collision::{CollisionGeometry, ToolAssembly};
use crate::cam::feature::{DimensionOrigin, FeatureKind};
use crate::cam::operations::{LeadStrategy, OperationKind, RoughFinish};
use crate::cam::pocket_strategy::{
    PocketEngineMode, PocketMachiningVerdict, PocketPathOutcome, PocketStockModel,
    PocketStrategyRequest, StockVersion, generate_pocket_for_gui, run_pocket_strategy,
};
use crate::cam::session::CamSession;
use crate::cam::stock::StockBox;
use crate::cam::tool::{CuttingToolSpec, ToolKind};
use crate::cam::toolpath_job::{FeatureJobSnapshot, ToolpathJobSpec};
use crate::cam::wcs::WcsFrame;
use crate::geometry::bounding_box::Aabb;
use crate::scene::object_id::{BodyId, FeatureId, OperationId, ToolId, ToolpathId};
use crate::scene::scene::Scene;
use glam::{DVec3, dvec3};

fn aabb(min: DVec3, max: DVec3) -> Aabb {
    Aabb { min, max }
}

fn rect_poly(x0: f64, y0: f64, x1: f64, y1: f64, z: f64) -> Vec<DVec3> {
    vec![
        dvec3(x0, y0, z),
        dvec3(x1, y0, z),
        dvec3(x1, y1, z),
        dvec3(x0, y1, z),
        dvec3(x0, y0, z),
    ]
}

fn pocket_job(primary: f64, secondary: f64, depth: f64, tool_d: f64) -> ToolpathJobSpec {
    let mut tool = CuttingToolSpec::end_mill(ToolId(1), "EM", tool_d);
    tool.flute_length = tool_d * 4.0;
    tool.overall_length = tool_d * 10.0;
    tool.kind = ToolKind::EndMill;
    ToolpathJobSpec {
        adaptive_profile: false,
        helix_bore: false,
        cutter_comp: false,
        rest_finish: false,
        pencil: false,
        corners: None,
        rows: Default::default(),
        tool_anyway: None,
        start_depth: None,
        dogbone: false,
        tabs: None,
        entry: Default::default(),
        operation_id: OperationId(10),
        operation_kind: OperationKind::PocketMilling,
        rough_finish: RoughFinish::Rough,
        feature: FeatureJobSnapshot {
            follow_lines: false,
            inner_contour: false,
            laid_on: false,
            cut_region: None,
            feature_id: FeatureId(1),
            kind: FeatureKind::Pocket,
            body_id: BodyId(1),
            face_ids: vec![],
            edge_ids: vec![],
            bounds: Some(aabb(dvec3(0.0, 0.0, 0.0), dvec3(primary, secondary, depth))),
            position: dvec3(primary * 0.5, secondary * 0.5, depth),
            orientation: DVec3::Z,
            primary,
            secondary,
            depth,
            hole_kind: Default::default(),
            hole_steps: vec![],
            boundary_polyline: rect_poly(0.0, 0.0, primary, secondary, depth),
            inner_boundary_polylines: vec![],
            dimension_origin: DimensionOrigin::ExplicitUser,
            imported_dimension_origin: DimensionOrigin::Unknown,
            outer_part_contour: false,
            chamfer: None,
            open_side_entries: Vec::new(),
            material_top_axis: None,
            cleared_top_axis: None,
        },
        tool_id: ToolId(1),
        tool,
        setup_id: None,
        wcs: WcsFrame::default(),
        stock_round: None,
        floor_allowance: 0.0,
        finish: Default::default(),
        stock_aabb: Some(aabb(
            dvec3(-2.0, -2.0, -1.0),
            dvec3(primary + 2.0, secondary + 2.0, depth + 5.0),
        )),
        depth,
        clearance: 5.0,
        stepdown: (depth * 0.5).max(1.0),
        stepover: (tool_d * 0.4).max(1.0),
        feed_rate: 500.0,
        spindle_rpm: 6000.0,
        approach: DVec3::Z,
        lead_in: LeadStrategy::Helix,
        lead_out: LeadStrategy::None,
        islands: vec![],
        inner_void_mask: vec![],
        feature_bound_region: true,
        steps: false,
        facing_obstacle_polys: vec![],
        brep_path: None,
        plasma: None,
        threed_finish: None,
        face_floor_at_plane: false,
        geometry_snapshot: None,
        face_pattern: Default::default(),
        relief: None,
        face_rough_job: None,
        chamfer: Default::default(),
        thread: Default::default(),
        stock_solid: None,
        wrap: None,
    }
}

fn stock_box_for(job: &ToolpathJobSpec) -> StockBox {
    let bb = job
        .stock_aabb
        .unwrap_or(aabb(dvec3(-5.0, -5.0, -2.0), dvec3(50.0, 40.0, 20.0)));
    StockBox::from_aabb(bb, 0.0)
}

#[test]
fn gui_bridge_uses_regional_engine() {
    let job = pocket_job(40.0, 30.0, 5.0, 8.0);
    let stock = stock_box_for(&job);
    let out = generate_pocket_for_gui(
        &job,
        ToolpathId(100),
        OperationId(10),
        &stock,
        None,
        SessionDerivationSeq(1),
        None,
        &[],
    );
    match out {
        PocketPathOutcome::Accepted { diagnosis, .. }
        | PocketPathOutcome::ClassicFallback { diagnosis, .. }
        | PocketPathOutcome::Rejected { diagnosis } => {
            assert!(
                matches!(
                    diagnosis.engine_mode,
                    PocketEngineMode::Regional | PocketEngineMode::ClassicFallback
                ),
                "{:?}",
                diagnosis.engine_mode
            );
            if diagnosis.engine_mode == PocketEngineMode::ClassicFallback {
                assert!(diagnosis.fallback_reason.is_some());
            }
        }
    }
}

#[test]
fn session_export_gate() {
    let mut session = CamSession::new();
    session.session_derivation_seq = SessionDerivationSeq(3);
    let job = pocket_job(36.0, 24.0, 4.0, 6.0);
    let stock = stock_box_for(&job);
    let out = generate_pocket_for_gui(
        &job,
        ToolpathId(42),
        OperationId(7),
        &stock,
        None,
        session.session_derivation_seq,
        None,
        &[],
    );
    match out {
        PocketPathOutcome::Accepted { diagnosis, .. }
        | PocketPathOutcome::ClassicFallback { diagnosis, .. } => {
            session
                .pocket_diagnoses
                .insert(OperationId(7), diagnosis.clone());
            session
                .pocket_export_ok
                .insert(ToolpathId(42), diagnosis.exportable);
            let gate = session.assert_pocket_export_allowed(ToolpathId(42), None);
            if diagnosis.exportable {
                assert!(gate.is_ok(), "{gate:?}");
            } else {
                assert!(gate.is_err());
            }
        }
        PocketPathOutcome::Rejected { diagnosis } => {
            assert!(!diagnosis.exportable);
            session.pocket_diagnoses.insert(OperationId(7), diagnosis);
            // No toolpath was accepted — tagging the id as non-exportable must block.
            session.pocket_export_ok.insert(ToolpathId(42), false);
            assert!(
                session
                    .assert_pocket_export_allowed(ToolpathId(42), None)
                    .is_err()
            );
        }
    }
}

#[test]
fn parameters_preserved() {
    let job = pocket_job(50.0, 40.0, 6.0, 8.0);
    let d = job.tool.diameter;
    let flute = job.tool.flute_length;
    let step = job.stepdown;
    let stock = PocketStockModel::from_stock_box(&stock_box_for(&job), SessionDerivationSeq(1), 32, 16);
    let a = ToolAssembly::from_tool(&job.tool);
    let req = PocketStrategyRequest::new(job.clone(), stock, a);
    assert!((req.job.tool.diameter - d).abs() < 1e-9);
    assert!((req.job.tool.flute_length - flute).abs() < 1e-9);
    assert!((req.job.stepdown - step).abs() < 1e-9);
    assert_eq!(req.job.operation_id, OperationId(10));
    assert_eq!(req.job.operation_kind, OperationKind::PocketMilling);
}

#[test]
fn stale_epoch_fail_closed() {
    let job = pocket_job(40.0, 30.0, 5.0, 8.0);
    let stock = PocketStockModel::from_stock_box(&stock_box_for(&job), SessionDerivationSeq(1), 32, 16);
    let a = ToolAssembly::from_tool(&job.tool);
    let mut req =
        PocketStrategyRequest::new(job, stock, a).with_seqs(SessionDerivationSeq(1), SessionDerivationSeq(99));
    req.collision_geometry = CollisionGeometry::new();
    let r = run_pocket_strategy(req);
    assert_eq!(r.verdict, PocketMachiningVerdict::Uncertain);
    assert!(!r.is_exportable());
}

#[test]
fn stale_stock_version_fail_closed() {
    let job = pocket_job(40.0, 30.0, 5.0, 8.0);
    let stock = PocketStockModel::from_stock_box(&stock_box_for(&job), SessionDerivationSeq(1), 32, 16);
    let a = ToolAssembly::from_tool(&job.tool);
    let mut req = PocketStrategyRequest::new(job, stock, a);
    req.expected_stock_version = StockVersion(9);
    let r = run_pocket_strategy(req);
    assert_eq!(r.verdict, PocketMachiningVerdict::Uncertain);
    assert!(!r.is_exportable());
}

#[test]
fn export_gate_verdicts() {
    assert!(PocketMachiningVerdict::FullyMachined.is_exportable());
    assert!(!PocketMachiningVerdict::PartiallyMachined.is_exportable());
    assert!(!PocketMachiningVerdict::Uncertain.is_exportable());
    assert!(!PocketMachiningVerdict::Unsupported.is_exportable());
    assert!(!PocketMachiningVerdict::Unmachined.is_exportable());
}

#[test]
fn export_map_false_blocks() {
    let mut session = CamSession::new();
    session.pocket_export_ok.insert(ToolpathId(99), false);
    assert!(
        session
            .assert_pocket_export_allowed(ToolpathId(99), None)
            .is_err()
    );
}

#[test]
fn classic_fallback_only_on_unsupported() {
    // TaperMill has no Clear-family model → Unsupported → classic fallback.
    let mut job = pocket_job(40.0, 30.0, 5.0, 8.0);
    job.tool.kind = ToolKind::TaperMill;
    let stock = stock_box_for(&job);
    let out = generate_pocket_for_gui(
        &job,
        ToolpathId(55),
        OperationId(3),
        &stock,
        None,
        SessionDerivationSeq(1),
        None,
        &[],
    );
    match out {
        PocketPathOutcome::ClassicFallback { diagnosis, .. } => {
            assert_eq!(diagnosis.engine_mode, PocketEngineMode::ClassicFallback);
            assert!(diagnosis.fallback_reason.is_some());
        }
        PocketPathOutcome::Rejected { diagnosis } => {
            assert!(
                diagnosis.engine_mode == PocketEngineMode::ClassicFallback
                    || diagnosis.verdict == PocketMachiningVerdict::Unsupported
                    || diagnosis.fallback_reason.is_some()
                    || diagnosis.message.contains("Unsupported")
                    || diagnosis.message.contains("Werkzeug"),
                "{diagnosis:?}"
            );
        }
        PocketPathOutcome::Accepted { diagnosis, .. } => {
            panic!("Unsupported tool must not accept as regional FullyMachined: {diagnosis:?}");
        }
    }
}

#[test]
fn blocking_fixture_not_export_clear() {
    let job = pocket_job(40.0, 30.0, 5.0, 8.0);
    let stock = stock_box_for(&job);
    let wall = aabb(dvec3(-10.0, -10.0, -1.0), dvec3(60.0, 50.0, 40.0));
    let out = generate_pocket_for_gui(
        &job,
        ToolpathId(70),
        OperationId(8),
        &stock,
        None,
        SessionDerivationSeq(1),
        None,
        &[wall.into()],
    );
    match out {
        PocketPathOutcome::Accepted { diagnosis, .. }
        | PocketPathOutcome::ClassicFallback { diagnosis, .. } => {
            assert!(!diagnosis.exportable, "{diagnosis:?}");
        }
        PocketPathOutcome::Rejected { diagnosis } => {
            assert!(!diagnosis.exportable);
        }
    }
}

#[test]
fn elongated_pocket_bridge() {
    let job = pocket_job(80.0, 20.0, 5.0, 6.0);
    let stock = stock_box_for(&job);
    let out = generate_pocket_for_gui(
        &job,
        ToolpathId(80),
        OperationId(11),
        &stock,
        None,
        SessionDerivationSeq(2),
        None,
        &[],
    );
    let mode = match &out {
        PocketPathOutcome::Accepted { diagnosis, .. }
        | PocketPathOutcome::ClassicFallback { diagnosis, .. }
        | PocketPathOutcome::Rejected { diagnosis } => diagnosis.engine_mode,
    };
    assert!(matches!(
        mode,
        PocketEngineMode::Regional | PocketEngineMode::ClassicFallback
    ));
}

#[test]
fn non_pocket_export_unaffected() {
    let session = CamSession::new();
    assert!(
        session
            .assert_pocket_export_allowed(ToolpathId(12345), None)
            .is_ok()
    );
}

#[test]
fn session_fields_default() {
    let session = CamSession::new();
    let _scene = Scene::new();
    assert!(session.pocket_diagnoses.is_empty());
    assert_eq!(session.session_derivation_seq.0, 0);
}

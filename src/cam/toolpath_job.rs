//! Phase-9 contract: everything needed to generate a toolpath (no path yet).

use crate::cam::feature::{CamFeature, DimensionOrigin, FeatureKind, HoleKind, HoleStep};
use crate::cam::operations::{CamOperation, LeadStrategy, OperationKind, RoughFinish};
use crate::cam::tool::CuttingToolSpec;
use crate::cam::wcs::WcsFrame;
use crate::geometry::bounding_box::Aabb;
use crate::scene::object_id::{BodyId, EdgeId, FaceId, FeatureId, OperationId, SetupId, ToolId};
use glam::DVec3;
use serde::{Deserialize, Serialize};

/// Snapshot of feature geometry for toolpath generation.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct FeatureJobSnapshot {
    pub feature_id: FeatureId,
    pub kind: FeatureKind,
    pub body_id: BodyId,
    pub face_ids: Vec<FaceId>,
    pub edge_ids: Vec<EdgeId>,
    pub bounds: Option<Aabb>,
    pub position: DVec3,
    pub orientation: DVec3,
    pub primary: f64,
    pub secondary: f64,
    pub depth: f64,
    #[serde(default)]
    pub hole_kind: HoleKind,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub hole_steps: Vec<HoleStep>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub boundary_polyline: Vec<DVec3>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub inner_boundary_polylines: Vec<Vec<DVec3>>,
    /// Current size source. Pocket toolpaths without a wire require [`DimensionOrigin::ExplicitUser`].
    #[serde(default)]
    pub dimension_origin: DimensionOrigin,
    /// Recognition source. An AABB estimate must not become the pocket contour.
    #[serde(default)]
    pub imported_dimension_origin: DimensionOrigin,
    /// The outer contour of the part (recognised Außenkontur or a chain the
    /// user selected): outside it, above the contour depth, is only stock.
    /// Konturfräsen clears stock wider than one tool Ø there; never for rest
    /// or inner contours (outside them is part).
    #[serde(default)]
    pub outer_part_contour: bool,
    /// The contour of an opening: Konturfräsen runs inside the outline.
    #[serde(default)]
    pub inner_contour: bool,
    /// [`CamFeature::follow_lines`].
    #[serde(default)]
    pub follow_lines: bool,
    /// Laid on from a drawing: the model does not have it.
    #[serde(default)]
    pub laid_on: bool,
    /// A drawing that goes beyond the part, engraved along lines: where the
    /// lines run (outlines and holes; `cam::part_edge`, set by the session).
    /// `None`: everywhere.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cut_region: Option<Vec<Vec<DVec3>>>,
    /// [`FeatureKind::Chamfer`]: side, width and angle of the edge.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub chamfer: Option<crate::cam::feature::ChamferGeom>,
    /// Taschenfräsen: entries from outside through open sides (set by the
    /// engine / session, accepted 2026-12-05).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub open_side_entries: Vec<crate::cam::pocket_open_sides::OpenSideEntry>,
    /// Taschen / Nut / Taschen-Kontur: highest material left in the outline,
    /// as height along the cut axis (world point · axis), set by the session
    /// from the material state before the path (accepted 2026-12-05). The
    /// first layer starts below it. `None`: from the stock top.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub material_top_axis: Option<f64>,
    /// An operation before took the stock over the feature off down to
    /// here, exactly (a mantle cut all round; height as
    /// [`Self::material_top_axis`]). Engravings start here.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cleared_top_axis: Option<f64>,
}

impl FeatureJobSnapshot {
    pub fn from_feature(f: &CamFeature) -> Self {
        Self {
            feature_id: f.id,
            kind: f.kind,
            body_id: f.body_id,
            face_ids: f.face_ids.clone(),
            edge_ids: f.edge_ids.clone(),
            bounds: f.bounds,
            position: f.position,
            orientation: f.orientation,
            primary: f.dimensions.primary,
            secondary: f.dimensions.secondary,
            depth: f.dimensions.depth,
            hole_kind: f.hole_kind,
            hole_steps: f.hole_steps.clone(),
            boundary_polyline: f.boundary_polyline.clone(),
            inner_boundary_polylines: f.inner_boundary_polylines.clone(),
            dimension_origin: f.dimension_origin,
            imported_dimension_origin: f.imported_dimension_origin,
            outer_part_contour: f.is_outer_part_contour(),
            inner_contour: f.inner_contour,
            follow_lines: f.follow_lines,
            laid_on: crate::cam::engrave_template::is_template(f),
            cut_region: None,
            chamfer: f.chamfer,
            open_side_entries: Vec::new(),
            material_top_axis: None,
            cleared_top_axis: None,
        }
    }
}

/// Circular island (boss) to keep clear of during facing / contour.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct IslandObstacle {
    /// Boss axis point in CAD world [mm].
    pub center_world: DVec3,
    /// Keep-out radius [mm] (boss Ø/2, tool radius added at path time).
    pub radius: f64,
    /// Height above the cut plane toward the tool [mm] (boss protrusion).
    #[serde(default)]
    pub height: f64,
    #[serde(default)]
    pub name: String,
}

/// Phase 14.33.2 — local polygonal facing obstacle (world mm), preferred over Circumdisk.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct FacingObstaclePoly {
    pub name: String,
    /// Protrusion height above facing plane [mm] (for retract clearance).
    #[serde(default)]
    pub height: f64,
    /// Closed outline in CAD world [mm] (material footprint, tool grow applied later).
    pub points_world: Vec<DVec3>,
    /// Lower end of the obstacle's band [mm, same reference as `height`]:
    /// below it the obstacle does not hold (another one, standing there,
    /// does). `None`: down to the floor. The 3D roughing's terraces: each
    /// from its level up to the level above.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bottom: Option<f64>,
}

/// A cut along the same outline before this operation.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct EarlierCut {
    /// Radius of its cutter [mm].
    pub radius: f64,
    /// Wall allowance it left [mm].
    pub wall_left: f64,
}

/// Ecken nacharbeiten: what was cut before.
#[derive(Debug, Clone, Default, serde::Serialize, serde::Deserialize)]
pub struct CornerJob {
    pub earlier: Vec<EarlierCut>,
    /// Stays on the walls for a „Wand schlichten“ after it [mm].
    #[serde(default)]
    pub leave: f64,
    /// Holding tabs the contour before left.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tabs: Option<crate::cam::operations::HoldingTabs>,
    /// The material now, finely (set by the session): runs that meet none of
    /// it are left out. Not known: all are made.
    #[serde(skip)]
    pub material: Option<std::sync::Arc<crate::cam::heightfield::HeightField>>,
}

impl CornerJob {
    /// Cells [mm] that show what these cutters leave for one of radius `r`.
    pub fn cell_mm(&self, r: f64) -> f64 {
        let smallest = self.earlier.iter().map(|e| e.radius).fold(f64::INFINITY, f64::min);
        (0.15 * (smallest - r)).clamp(0.25, 0.6)
    }
}

/// Neutral job description consumed by Phase-9 path generation.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ToolpathJobSpec {
    pub operation_id: OperationId,
    pub operation_kind: OperationKind,
    pub rough_finish: RoughFinish,
    pub feature: FeatureJobSnapshot,
    pub tool_id: ToolId,
    pub tool: CuttingToolSpec,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub setup_id: Option<SetupId>,
    pub wcs: WcsFrame,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stock_aabb: Option<Aabb>,
    /// Round stock (axis world Z, inside `stock_aabb`): centre X, Y and radius.
    /// `None`: the envelope is the stock.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stock_round: Option<(f64, f64, f64)>,
    /// Clearing stops this far above the target plane [mm] (finishing
    /// allowance for a following Planfräsen).
    #[serde(default)]
    pub floor_allowance: f64,
    /// Adaptive clearing: allowance left on floor and walls and finished in
    /// the last passes of the same operation.
    #[serde(default)]
    pub finish: crate::cam::operations::FinishPasses,
    pub depth: f64,
    pub clearance: f64,
    pub stepdown: f64,
    pub stepover: f64,
    pub feed_rate: f64,
    pub spindle_rpm: f64,
    pub approach: DVec3,
    pub lead_in: LeadStrategy,
    pub lead_out: LeadStrategy,
    /// Bosses protruding into this facing/contour region.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub islands: Vec<IslandObstacle>,
    /// Phase 14.33.2 — polygonal facing obstacles (B-Rep / local footprint).
    /// Prefer these over Circumdisk circles when present.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub facing_obstacle_polys: Vec<FacingObstaclePoly>,
    /// Phase 14.21 — parallel to `feature.inner_boundary_polylines`:
    /// `true` = void / boss-foot (no facing keep-out). Empty = legacy fail-closed.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub inner_void_mask: Vec<bool>,
    /// StockClearing: XY = feature (+ lead) instead of full stock silhouette.
    #[serde(default)]
    pub feature_bound_region: bool,
    /// Stufenfräsen: the 3D roughing keeps only the operation's allowance
    /// (may be 0: the stairs reach the face).
    #[serde(default)]
    pub steps: bool,
    /// M69 — contour: adaptive profiling (engagement-controlled roughing of
    /// the stock outside the contour) instead of a plain contour pass.
    pub adaptive_profile: bool,
    /// M70 — Drilling: helix boring with a milling cutter.
    pub helix_bore: bool,
    /// Radius compensation at the control: the path has a straight way
    /// in above every cut, helical bores no corners.
    #[serde(default)]
    pub cutter_comp: bool,
    /// 3D-Restschlichten of a relief: only where the finishing before left
    /// material.
    #[serde(default)]
    pub rest_finish: bool,
    /// 3D finishing: only along the inner edges (pencil).
    pub pencil: bool,
    /// Ecken nacharbeiten: what the operations before on this feature left
    /// (set by the engine; without any the path is refused).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub corners: Option<CornerJob>,
    /// 3D finishing in rows: their direction.
    pub rows: crate::cam::operations::RowDirection,
    /// The tool does not fit the feature, its cut is wanted all the same.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tool_anyway: Option<crate::cam::tool_anyway::AnywayCut>,
    /// Depth below the feature top where cutting starts [mm]: above it the
    /// hole is already open (Bohrungsgrund planen: the drilled bore down to
    /// its drill point). `None`: from the top.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub start_depth: Option<f64>,
    /// M72 — pocket dogbone reliefs.
    pub dogbone: bool,
    /// Holding tabs of a contour that cuts the part free.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tabs: Option<crate::cam::operations::HoldingTabs>,
    /// M73 — entry slope / feed.
    pub entry: crate::cam::operations::EntryParams,
    /// Phase 14.0 — B-Rep path for ThreeDFinishing / FaceMilling narrowphase.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub brep_path: Option<std::path::PathBuf>,
    /// Plasma cutting: the machine's plasma settings (set by the session).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub plasma: Option<crate::cam::plasma::PlasmaSettings>,
    /// Phase 14.0 — finishing parameters (defaults when None).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub threed_finish: Option<crate::cam::threed_finishing::ThreeDFinishingParams>,
    /// M34 — Face Milling finishes exactly on the face plane (no skim below it).
    /// Set only for the outermost part face along the approach with known stock
    /// overhang; all other facing jobs keep their `depth` below the plane.
    #[serde(default)]
    pub face_floor_at_plane: bool,
    /// Planfräsen: path pattern.
    #[serde(default)]
    pub face_pattern: crate::cam::operations::FacePattern,
    /// Relief (3D roughing / finishing): the part's triangles in world
    /// coordinates — the height map is built from them, not from the B-Rep
    /// (a box round the mesh). Set by the session.
    #[serde(skip)]
    pub relief: Option<std::sync::Arc<Vec<[glam::DVec3; 3]>>>,
    /// Planfräsen: the job of its roughing layers — this job with the region
    /// Stock-Räumen bound to the face would clear (M35: hull of the body
    /// footprint on the outermost face) and kind Stock-Räumen (low islands
    /// stay keep-outs). Set by the engine; `None`: every layer uses this job.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub face_rough_job: Option<Box<ToolpathJobSpec>>,
    /// Fasen: chamfer width and tip offset.
    #[serde(default)]
    pub chamfer: crate::cam::operations::ChamferParams,
    /// Gewindefräsen: the thread.
    pub thread: crate::cam::thread::ThreadSpec,
    /// Phase 14.34.1 — additive geometry identity for this job's feature body.
    /// Does not affect path generation; missing ≠ B-Rep validated.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub geometry_snapshot: Option<crate::cam::geometry_snapshot::GeometrySnapshot>,
    /// Seitenplanen: the stock solid (its extent beyond the face, a round
    /// section). Set by the engine for that strategy only.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stock_solid: Option<crate::cam::stock::StockBox>,
    /// Abwickeln: feature unrolled and the rotary axis (set by the engine for
    /// that strategy only).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub wrap: Option<crate::cam::wrap::WrapJob>,
}

impl ToolpathJobSpec {
    pub fn from_parts(
        op: &CamOperation,
        feature: &CamFeature,
        tool: &CuttingToolSpec,
        wcs: WcsFrame,
        stock_aabb: Option<Aabb>,
        islands: Vec<IslandObstacle>,
    ) -> Option<Self> {
        Self::from_parts_ex(op, feature, tool, wcs, stock_aabb, islands, Vec::new())
    }

    /// Phase 14.21 — also attaches `inner_void_mask` for hole/pocket voids.
    pub fn from_parts_ex(
        op: &CamOperation,
        feature: &CamFeature,
        tool: &CuttingToolSpec,
        wcs: WcsFrame,
        stock_aabb: Option<Aabb>,
        islands: Vec<IslandObstacle>,
        inner_void_mask: Vec<bool>,
    ) -> Option<Self> {
        let tool_id = op.tool_id?;
        let feature = &*crate::cam::engrave_template::for_op(op, feature);
        Some(Self {
            operation_id: op.id,
            // Stufenfräsen is computed by the 3D roughing over the face.
            operation_kind: if op.kind == OperationKind::StepMilling { OperationKind::ThreeDRoughing } else { op.kind },
            rough_finish: op.rough_finish,
            feature: FeatureJobSnapshot::from_feature(feature),
            tool_id,
            tool: tool.clone(),
            setup_id: op.setup_id,
            wcs,
            stock_aabb,
            stock_round: None,
            floor_allowance: op.floor_allowance,
            finish: op.finish,
            depth: op.depth,
            clearance: op.clearance,
            // Zentrieren goes in at one plunge: its spot depth is the
            // stepdown the engagement guard allows.
            stepdown: if op.kind == OperationKind::CenterDrilling {
                crate::cam::center_drilling::depth_of(op, feature, tool) + 0.01
            } else {
                op.stepdown
            },
            stepover: op.stepover,
            feed_rate: op.feed_rate,
            spindle_rpm: op.spindle_rpm,
            approach: op.approach,
            lead_in: op.lead_in,
            lead_out: op.lead_out,
            islands,
            facing_obstacle_polys: Vec::new(),
            inner_void_mask,
            feature_bound_region: op.feature_bound_region || op.kind == OperationKind::StepMilling,
            steps: op.kind == OperationKind::StepMilling,
            adaptive_profile: op.adaptive_profile,
            helix_bore: op.helix_bore,
            cutter_comp: op.cutter_comp.is_some(),
            rest_finish: op.rest_finish,
            pencil: op.pencil,
            corners: op.corners.then(CornerJob::default),
            rows: op.rows,
            tool_anyway: crate::cam::tool_anyway::accepted(op, feature, tool).filter(|_| !op.corners),
            start_depth: None,
            dogbone: op.dogbone,
            tabs: op.tabs,
            entry: op.entry,
            brep_path: None,
            plasma: None,
            threed_finish: None,
            face_floor_at_plane: false,
            face_pattern: op.face_pattern,
            relief: None,
            face_rough_job: None,
            chamfer: op.chamfer,
            thread: op.thread,
            geometry_snapshot: None,
            stock_solid: None,
            wrap: None,
        })
    }
}

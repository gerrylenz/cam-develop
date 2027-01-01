//! CAM feature data model (Prompt 8 / Phase 47).

use crate::geometry::bounding_box::Aabb;
use crate::scene::object_id::{BodyId, EdgeId, FaceId, FeatureId};
use glam::DVec3;

#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum FeatureKind {
    PlanarFace,
    Pocket,
    Hole,
    Slot,
    Boss,
    Contour,
    /// Edge to be chamfered: a sharp edge chosen to be broken, or a chamfer
    /// face of the model (see [`ChamferGeom`]).
    Chamfer,
    /// Engraving: narrow flat-bottomed grooves (≤ 3 mm wide, ≤ 2 mm deep)
    /// grouped into characters and words; outlines in `engraving_outlines`.
    Engraving,
    /// Free-form surface (B-spline, sphere, torus …) no other feature takes:
    /// adjacent such faces form one feature, machined by 3D roughing and
    /// 3D finishing limited to these faces (accepted 2026-12-08).
    Freeform,
    /// Groove, pocket or stroke in the mantle of a shaft: its floor is a
    /// cylinder coaxial with the part's axis (below the mantle), its walls
    /// planes through the axis or square to it — machined with the rotary
    /// axis turning (4-axis simultaneous, wrapped); geometry in
    /// [`CamFeature::wrap`].
    Wrapped,
    /// An outer cylinder of a shaft on the rotary axis with stock over it
    /// (made by Mantel abtragen, not by the recognition); geometry in
    /// [`CamFeature::wrap`].
    Mantle,
    /// The outside of a turned part on the rotary axis (baluster, spindle):
    /// made by the auto-plan or the tile Profil drehfräsen, not by the
    /// recognition; its envelope in [`WrapGeom::profile`].
    Turned,
    /// A part machined all round on the rotary axis by Rundum 3D: its
    /// triangles (an STL relief or the tessellated B-Rep) seen from the axis
    /// (made by the auto-plan or the tile, not by the recognition); the
    /// stretch to machine in [`CamFeature::wrap`].
    RoundMesh,
    /// The free end of a round tube on the rotary axis (made by the auto-plan
    /// or the tile Rohrende fräsen, not by the recognition); its edge in
    /// [`WrapGeom::tube_end`].
    TubeEnd,
    Other,
}

/// Hole subtype (Prompt 8 / Phase 48).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
pub enum HoleKind {
    #[default]
    Unknown,
    Through,
    Blind,
}

impl HoleKind {
    pub fn label(self) -> &'static str {
        match self {
            Self::Unknown => t!("feature.hole.unknown"),
            Self::Through => t!("feature.hole.through"),
            Self::Blind => t!("feature.hole.blind"),
        }
    }
}

impl FeatureKind {
    pub fn label(self) -> &'static str {
        match self {
            Self::PlanarFace => t!("feature.kind.planar_face"),
            Self::Pocket => t!("feature.kind.pocket"),
            Self::Hole => t!("feature.kind.hole"),
            Self::Slot => t!("feature.kind.slot"),
            Self::Boss => t!("feature.kind.boss"),
            Self::Contour => t!("feature.kind.contour"),
            Self::Chamfer => t!("feature.kind.chamfer"),
            Self::Engraving => t!("feature.kind.engraving"),
            Self::Freeform => t!("feature.kind.freeform"),
            Self::Wrapped => t!("feature.kind.wrapped"),
            Self::Mantle => t!("feature.kind.mantle"),
            Self::Turned => t!("feature.kind.turned"),
            Self::RoundMesh => t!("feature.kind.round_mesh"),
            Self::TubeEnd => t!("feature.kind.tube_end"),
            Self::Other => t!("feature.kind.other"),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum RecognitionStatus {
    Auto,
    Manual,
    Edited,
    Excluded,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum MachiningStatus {
    Pending,
    Planned,
    Skipped,
}

/// Where lateral/depth numbers came from. Unknown is not a licence to plan.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
pub enum DimensionOrigin {
    /// Nobody recorded a source. Not explicit user input and not a measured wire.
    #[default]
    Unknown,
    /// Extents taken from a real outer wire polyline.
    Wire,
    /// Cylinder/cone (or similar) analytical parameters.
    Analytical,
    /// Bounding-box estimate used only as a recognition hint — not a contour.
    AabbEstimate,
    /// The user typed the numbers. Distinct from every automatic estimate.
    ExplicitUser,
}

impl DimensionOrigin {
    pub fn label(self) -> &'static str {
        match self {
            Self::Unknown => t!("feature.origin.unknown"),
            Self::Wire => t!("feature.origin.wire"),
            Self::Analytical => t!("feature.origin.analytical"),
            Self::AabbEstimate => t!("feature.origin.aabb"),
            Self::ExplicitUser => t!("feature.origin.explicit"),
        }
    }
}

#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub struct FeatureDimensions {
    /// Primary size (e.g. face extent X or diameter).
    pub primary: f64,
    /// Secondary size (e.g. face extent Y or width).
    pub secondary: f64,
    /// Depth when applicable (0 for pure planar faces).
    pub depth: f64,
}

impl Default for FeatureDimensions {
    fn default() -> Self {
        Self {
            primary: 0.0,
            secondary: 0.0,
            depth: 0.0,
        }
    }
}

/// Stable identity while the underlying CAD body topology is unchanged.
/// Format: `b{body}.f{local0,local1,…}` sorted face local indices.
pub fn feature_stable_key(body_id: BodyId, face_local_indices: &[u32]) -> String {
    let mut idxs: Vec<u32> = face_local_indices.to_vec();
    idxs.sort_unstable();
    idxs.dedup();
    let faces: String = idxs
        .iter()
        .map(|i| i.to_string())
        .collect::<Vec<_>>()
        .join(",");
    format!("b{}.f{{{}}}", body_id.0, faces)
}

#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub struct HoleStep {
    pub diameter: f64,
    pub depth: f64,
}

#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub struct CamFeature {
    pub id: FeatureId,
    pub kind: FeatureKind,
    pub name: String,
    pub body_id: BodyId,
    pub face_ids: Vec<FaceId>,
    pub edge_ids: Vec<EdgeId>,
    pub bounds: Option<Aabb>,
    pub position: DVec3,
    pub orientation: DVec3,
    pub dimensions: FeatureDimensions,
    /// 0…1 recognition confidence.
    pub confidence: f64,
    pub recognition: RecognitionStatus,
    pub machining: MachiningStatus,
    /// User can exclude from planning without deleting.
    pub enabled: bool,
    /// Hole subtype when `kind == Hole`.
    #[serde(default)]
    pub hole_kind: HoleKind,
    /// Deterministic key from body + face local indices (Prompt 8).
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub stable_key: String,
    /// Stepped / counterbored diameters (largest first) when known.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub hole_steps: Vec<HoleStep>,
    /// Island / boss face ids inside a pocket when known.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub island_face_ids: Vec<FaceId>,
    /// Ordered outer boundary polyline in world [mm] (closed loop: first≈last optional).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub boundary_polyline: Vec<DVec3>,
    /// Inner wire polylines (holes / pockets in the face), each closed. Not merged into outer.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub inner_boundary_polylines: Vec<Vec<DVec3>>,
    /// Last evaluated tilt [deg] of orientation vs active tool axis (Phase 14).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tilt_to_axis_deg: Option<f64>,
    /// Heuristic: multiple faces on pocket (walls / draft) — Phase 14.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub has_draft_walls: bool,
    /// Analytical cone semi-angle [deg] when known (Phase 7); never invented from AABB.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub taper_angle_deg: Option<f64>,
    /// M33: bore under a cylindrical counterbore — the Senkstufe pocket feature
    /// that must be milled (with an exportable path) before this hole is drilled.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub counterbore_step: Option<FeatureId>,
    /// True when analytical cone/ellipse params are incomplete — do not treat dims as exact.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub geometry_uncertain: bool,
    /// A face looking up that the part covers from above (2026-12-23): the
    /// wall of a cavity open to the side, out of the spindle's reach in this
    /// pose — not faced from above.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub covered_above: bool,
    /// An engraving laid on from a drawing whose lines themselves are
    /// engraved: the tool's middle runs on the outlines. Otherwise the
    /// areas between them are the strokes.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub follow_lines: bool,
    /// Source of the current [`Self::dimensions`].
    #[serde(default)]
    pub dimension_origin: DimensionOrigin,
    /// What recognition stored before any manual edit. `Unknown` means no import measurement.
    #[serde(default)]
    pub imported_dimension_origin: DimensionOrigin,
    /// Dimensions as recognition wrote them, when it wrote any.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub imported_dimensions: Option<FeatureDimensions>,
    /// [`FeatureKind::Chamfer`]: side and (from the model) width and angle.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub chamfer: Option<ChamferGeom>,
    /// Thread the STEP file specifies here (callout text or cosmetic thread
    /// cylinder), see [`crate::cad::step_threads`].
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub step_thread: Option<FeatureThread>,
    /// Nut mit rundem Grund (accepted 2026-12-08): a lying cylinder of this
    /// radius is the slot (a runner channel); cut by a ball mill of at most
    /// twice the radius along its bottom line (`position`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub round_bottom_radius: Option<f64>,
    /// Blind hole whose closed end is a flat floor (no drill point in the
    /// model): a drill leaves its point there, so the floor is milled flat
    /// after drilling (accepted 2026-12-08).
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub flat_floor: bool,
    /// [`FeatureKind::Wrapped`]: the shaft axis and the floor unrolled.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub wrap: Option<WrapGeom>,
    /// [`FeatureKind::Contour`] of an opening (a window or cut-out picked as
    /// an edge chain): the part lies outside the outline, Konturfräsen runs
    /// inside it.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub inner_contour: bool,
    /// Only clicked in the view (an edge chain): it stands in the browser's
    /// „Auswahl“ until the user takes it over or an operation is made for it
    /// ([`crate::cam::CamEngine::take_over_picks`]). The auto plan leaves it
    /// out.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub picked: bool,
    /// A drawing or text laid on: how it was, to be changed in its window.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub drawn: Option<crate::cam::engrave_template::Drawn>,
}

/// A feature in the mantle of a shaft, unrolled about the shaft's axis
/// (part frame, as modelled).
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct WrapGeom {
    /// A point on the shaft axis.
    pub axis_point: DVec3,
    /// Unit axis direction.
    pub axis_dir: DVec3,
    /// Unit, square to the axis: φ = 0 of [`Self::rings`].
    pub e1: DVec3,
    /// Radius of the floor (cylinder) [mm].
    pub floor_radius: f64,
    /// Radius of the mantle the feature is cut into [mm].
    pub outer_radius: f64,
    /// The floor goes all round (a ring groove): the rings repeat every 2π
    /// and their φ = 0 / 2π edges are no walls.
    pub full_round: bool,
    /// Floor outline unrolled: (u along `axis_dir` from `axis_point`,
    /// φ [rad] from `e1` towards `axis_dir × e1`); outer rings counter-
    /// clockwise, holes clockwise.
    pub rings: Vec<Vec<(f64, f64)>>,
    /// [`FeatureKind::Mantle`]: whether the part ends at the lower / upper u
    /// (the tool may run over it); else a shoulder or the jaws stand there.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mantle: Option<(bool, bool)>,
    /// [`FeatureKind::Turned`]: the part's outer envelope about the axis
    /// (u along `axis_dir` from `axis_point`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub profile: Option<crate::cam::turning::TurnProfile>,
    /// The walls slope from the outline down to the floor (V-carved
    /// lettering read from a mesh, [`crate::cam::relief_grooves`]): no
    /// pocket to clear to its floor; else they stand radial on it.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub flanks: bool,
    /// With `flanks`: the angle the flanks enclose [deg] (a V-bit of that
    /// angle cuts them as they are); `None`: unknown.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub flank_deg: Option<f64>,
    /// [`FeatureKind::TubeEnd`]: the edge of the tube's free end from the
    /// inner to the outer wall (u away from the jaws, `axis_point` where
    /// they end).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub tube_end: Vec<crate::cam::tube_end::TubeEdge>,
}

/// A thread read from the STEP file and assigned to this hole / boss.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct FeatureThread {
    pub series: crate::cam::thread::ThreadSeries,
    /// Nominal Ø [mm] (NPT: pipe OD).
    pub nominal_d: f64,
    pub pitch: f64,
    /// The file gives no pitch (thread cylinder without text): coarse / UNC.
    pub pitch_assumed: bool,
    pub internal: bool,
    /// Thread length [mm] from the thread cylinder; 0 = not in the file.
    pub length: f64,
    /// Callout text (empty: thread cylinder only).
    pub text: String,
    /// Tolerance class (`6H`), shown only.
    pub class: String,
    /// The hole is modelled at the nominal Ø (this value): the feature's Ø
    /// was set to the core hole that is drilled.
    pub modeled_d: Option<f64>,
    /// `false`: the callout names a left-hand thread (`LH`).
    #[serde(default = "yes", skip_serializing_if = "is_yes")]
    pub right_hand: bool,
}

fn yes() -> bool {
    true
}
fn is_yes(b: &bool) -> bool {
    *b
}

impl FeatureThread {
    /// „M12×1.75“, „M12×1.75 LH“.
    pub fn designation(&self) -> String {
        crate::cam::thread::designation_of(self.series, self.nominal_d, self.pitch, self.right_hand)
    }
}

/// Geometry of an edge to be chamfered. The feature's `boundary_polyline`
/// is the (virtual) sharp edge at the height of the face above it.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct ChamferGeom {
    /// The part lies inside the edge chain (outer edge) — else outside it
    /// (the edge of an opening).
    pub part_inside: bool,
    /// Chamfer face of the model: its horizontal width [mm]. `None` = a sharp
    /// edge that is broken (width from the operation).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub model_width: Option<f64>,
    /// Chamfer face of the model: its angle to the tool axis [deg] (45 for
    /// a 45° chamfer) — the tool's half angle must match.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub model_half_angle_deg: Option<f64>,
    /// An open edge chain (`part_inside` unused): `boundary_polyline` runs
    /// with the part on its right, the free side on its left (seen from
    /// above along the spindle axis). The cut runs past both ends by the
    /// tool's reach, into the air there.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub open: bool,
}

impl CamFeature {
    /// A window in the wall of a round tube ([`crate::cam::tube_window`]).
    pub fn is_tube_window(&self) -> bool {
        self.stable_key.starts_with(crate::cam::tube_window::KEY)
    }

    /// The outer contour of the part: recognised („Außenkontur …“) or a
    /// chain selected on the part's walls (rest contours are manual too, but
    /// have no faces: outside them is part).
    pub fn is_outer_part_contour(&self) -> bool {
        self.kind == FeatureKind::Contour
            && (crate::i18n::starts_with_key(&self.name, crate::cam::feature_recognition::OUTER_CONTOUR_KEY)
                || (self.recognition == RecognitionStatus::Manual && !self.face_ids.is_empty()))
            && !self.inner_contour
    }
}

impl CamFeature {
    pub fn planar_face(
        id: FeatureId,
        name: impl Into<String>,
        body_id: BodyId,
        face_id: FaceId,
        center: DVec3,
        normal: DVec3,
        area: f64,
        bounds: Option<Aabb>,
        confidence: f64,
    ) -> Self {
        let extent = area.sqrt();
        Self {
            inner_contour: false,
            picked: false,
            drawn: None,
            step_thread: None,
            round_bottom_radius: None,
            flat_floor: false,
            wrap: None,
            id,
            kind: FeatureKind::PlanarFace,
            name: name.into(),
            body_id,
            face_ids: vec![face_id],
            edge_ids: Vec::new(),
            bounds,
            position: center,
            orientation: normal.normalize_or_zero(),
            dimensions: FeatureDimensions {
                primary: extent,
                secondary: extent,
                depth: 0.0,
            },
            confidence: confidence.clamp(0.0, 1.0),
            recognition: RecognitionStatus::Auto,
            machining: MachiningStatus::Pending,
            enabled: true,
            hole_kind: HoleKind::Unknown,
            stable_key: String::new(),
            hole_steps: Vec::new(),
            island_face_ids: Vec::new(),
            boundary_polyline: Vec::new(),
            inner_boundary_polylines: Vec::new(),
            tilt_to_axis_deg: None,
            has_draft_walls: false,
            taper_angle_deg: None,
            counterbore_step: None,
            geometry_uncertain: false,
            covered_above: false,
            follow_lines: false,
            dimension_origin: DimensionOrigin::Unknown,
            imported_dimension_origin: DimensionOrigin::Unknown,
            imported_dimensions: None,
            chamfer: None,
        }
    }

    pub fn hole(
        id: FeatureId,
        name: impl Into<String>,
        body_id: BodyId,
        face_id: FaceId,
        center: DVec3,
        axis: DVec3,
        diameter: f64,
        depth: f64,
        bounds: Option<Aabb>,
        hole_kind: HoleKind,
        confidence: f64,
    ) -> Self {
        Self {
            inner_contour: false,
            picked: false,
            drawn: None,
            step_thread: None,
            round_bottom_radius: None,
            flat_floor: false,
            wrap: None,
            id,
            kind: FeatureKind::Hole,
            name: name.into(),
            body_id,
            face_ids: vec![face_id],
            edge_ids: Vec::new(),
            bounds,
            position: center,
            orientation: axis.normalize_or_zero(),
            dimensions: FeatureDimensions {
                primary: diameter,
                secondary: diameter,
                depth,
            },
            confidence: confidence.clamp(0.0, 1.0),
            recognition: RecognitionStatus::Auto,
            machining: MachiningStatus::Pending,
            enabled: true,
            hole_kind,
            stable_key: String::new(),
            hole_steps: Vec::new(),
            island_face_ids: Vec::new(),
            boundary_polyline: Vec::new(),
            inner_boundary_polylines: Vec::new(),
            tilt_to_axis_deg: None,
            has_draft_walls: false,
            taper_angle_deg: None,
            counterbore_step: None,
            geometry_uncertain: false,
            covered_above: false,
            follow_lines: false,
            dimension_origin: DimensionOrigin::Unknown,
            imported_dimension_origin: DimensionOrigin::Unknown,
            imported_dimensions: None,
            chamfer: None,
        }
    }

    pub fn pocket(
        id: FeatureId,
        name: impl Into<String>,
        body_id: BodyId,
        face_id: FaceId,
        center: DVec3,
        normal: DVec3,
        length: f64,
        width: f64,
        depth: f64,
        bounds: Option<Aabb>,
        confidence: f64,
    ) -> Self {
        Self {
            inner_contour: false,
            picked: false,
            drawn: None,
            step_thread: None,
            round_bottom_radius: None,
            flat_floor: false,
            wrap: None,
            id,
            kind: FeatureKind::Pocket,
            name: name.into(),
            body_id,
            face_ids: vec![face_id],
            edge_ids: Vec::new(),
            bounds,
            position: center,
            orientation: normal.normalize_or_zero(),
            dimensions: FeatureDimensions {
                primary: length,
                secondary: width,
                depth,
            },
            confidence: confidence.clamp(0.0, 1.0),
            recognition: RecognitionStatus::Auto,
            machining: MachiningStatus::Pending,
            enabled: true,
            hole_kind: HoleKind::Unknown,
            stable_key: String::new(),
            hole_steps: Vec::new(),
            island_face_ids: Vec::new(),
            boundary_polyline: Vec::new(),
            inner_boundary_polylines: Vec::new(),
            tilt_to_axis_deg: None,
            has_draft_walls: false,
            taper_angle_deg: None,
            counterbore_step: None,
            geometry_uncertain: false,
            covered_above: false,
            follow_lines: false,
            dimension_origin: DimensionOrigin::Unknown,
            imported_dimension_origin: DimensionOrigin::Unknown,
            imported_dimensions: None,
            chamfer: None,
        }
    }

    /// Straight / D-shaped slot (Prompt 8 §6.3).
    /// `orientation` = length direction; dimensions = L × B × Tiefe.
    pub fn slot(
        id: FeatureId,
        name: impl Into<String>,
        body_id: BodyId,
        face_ids: Vec<FaceId>,
        center: DVec3,
        length_dir: DVec3,
        length: f64,
        width: f64,
        depth: f64,
        bounds: Option<Aabb>,
        confidence: f64,
    ) -> Self {
        Self {
            inner_contour: false,
            picked: false,
            drawn: None,
            step_thread: None,
            round_bottom_radius: None,
            flat_floor: false,
            wrap: None,
            id,
            kind: FeatureKind::Slot,
            name: name.into(),
            body_id,
            face_ids,
            edge_ids: Vec::new(),
            bounds,
            position: center,
            orientation: length_dir.normalize_or_zero(),
            dimensions: FeatureDimensions {
                primary: length,
                secondary: width,
                depth,
            },
            confidence: confidence.clamp(0.0, 1.0),
            recognition: RecognitionStatus::Auto,
            machining: MachiningStatus::Pending,
            enabled: true,
            hole_kind: HoleKind::Unknown,
            stable_key: String::new(),
            hole_steps: Vec::new(),
            island_face_ids: Vec::new(),
            boundary_polyline: Vec::new(),
            inner_boundary_polylines: Vec::new(),
            tilt_to_axis_deg: None,
            has_draft_walls: false,
            taper_angle_deg: None,
            counterbore_step: None,
            geometry_uncertain: false,
            covered_above: false,
            follow_lines: false,
            dimension_origin: DimensionOrigin::Unknown,
            imported_dimension_origin: DimensionOrigin::Unknown,
            imported_dimensions: None,
            chamfer: None,
        }
    }

    /// Closed circle at the upper end of a cylindrical boss (from its exact
    /// cylinder: axis, radius, height; the axis points to the end cap).
    /// Vertices lie on the circle, chord deviation ≤ 0.002 mm.
    pub fn boss_outline(&self) -> Option<Vec<DVec3>> {
        let a = self.orientation.normalize_or_zero();
        let (d, h) = (self.dimensions.primary, self.dimensions.depth);
        if self.kind != FeatureKind::Boss
            || a.length_squared() < 0.5
            || d <= 1e-6
            || h <= 1e-6
            || (d - self.dimensions.secondary).abs() > 1e-6
        {
            return None;
        }
        let r = d * 0.5;
        let step = 2.0 * (1.0 - (0.002 / r).min(0.5)).acos();
        let n = ((std::f64::consts::TAU / step).ceil() as usize).clamp(48, 720);
        let u = a.any_orthonormal_vector();
        let v = a.cross(u);
        let c = self.position + a * (h * 0.5);
        Some(
            (0..=n)
                .map(|i| {
                    let t = std::f64::consts::TAU * (i % n) as f64 / n as f64;
                    c + u * (r * t.cos()) + v * (r * t.sin())
                })
                .collect(),
        )
    }

    /// Cylindrical or prismatic boss / island (Prompt 8 / Phase 51).
    pub fn boss(
        id: FeatureId,
        name: impl Into<String>,
        body_id: BodyId,
        face_ids: Vec<FaceId>,
        center: DVec3,
        axis: DVec3,
        primary: f64,
        secondary: f64,
        height: f64,
        bounds: Option<Aabb>,
        confidence: f64,
    ) -> Self {
        Self {
            inner_contour: false,
            picked: false,
            drawn: None,
            step_thread: None,
            round_bottom_radius: None,
            flat_floor: false,
            wrap: None,
            id,
            kind: FeatureKind::Boss,
            name: name.into(),
            body_id,
            face_ids,
            edge_ids: Vec::new(),
            bounds,
            position: center,
            orientation: axis.normalize_or_zero(),
            dimensions: FeatureDimensions {
                primary,
                secondary,
                depth: height,
            },
            confidence: confidence.clamp(0.0, 1.0),
            recognition: RecognitionStatus::Auto,
            machining: MachiningStatus::Pending,
            enabled: true,
            hole_kind: HoleKind::Unknown,
            stable_key: String::new(),
            hole_steps: Vec::new(),
            island_face_ids: Vec::new(),
            boundary_polyline: Vec::new(),
            inner_boundary_polylines: Vec::new(),
            tilt_to_axis_deg: None,
            has_draft_walls: false,
            taper_angle_deg: None,
            counterbore_step: None,
            geometry_uncertain: false,
            covered_above: false,
            follow_lines: false,
            dimension_origin: DimensionOrigin::Unknown,
            imported_dimension_origin: DimensionOrigin::Unknown,
            imported_dimensions: None,
            chamfer: None,
        }
    }

    pub fn contour(
        id: FeatureId,
        name: impl Into<String>,
        body_id: BodyId,
        face_ids: Vec<FaceId>,
        center: DVec3,
        normal: DVec3,
        length: f64,
        closed: bool,
        bounds: Option<Aabb>,
        confidence: f64,
    ) -> Self {
        let _ = closed;
        Self {
            inner_contour: false,
            picked: false,
            drawn: None,
            step_thread: None,
            round_bottom_radius: None,
            flat_floor: false,
            wrap: None,
            id,
            kind: FeatureKind::Contour,
            name: name.into(),
            body_id,
            face_ids,
            edge_ids: Vec::new(),
            bounds,
            position: center,
            orientation: normal.normalize_or_zero(),
            dimensions: FeatureDimensions {
                primary: length,
                secondary: length,
                depth: 0.0,
            },
            confidence: confidence.clamp(0.0, 1.0),
            recognition: RecognitionStatus::Auto,
            machining: MachiningStatus::Pending,
            enabled: true,
            hole_kind: HoleKind::Unknown,
            stable_key: String::new(),
            hole_steps: Vec::new(),
            island_face_ids: Vec::new(),
            boundary_polyline: Vec::new(),
            inner_boundary_polylines: Vec::new(),
            tilt_to_axis_deg: None,
            has_draft_walls: false,
            taper_angle_deg: None,
            counterbore_step: None,
            geometry_uncertain: false,
            covered_above: false,
            follow_lines: false,
            dimension_origin: DimensionOrigin::Unknown,
            imported_dimension_origin: DimensionOrigin::Unknown,
            imported_dimensions: None,
            chamfer: None,
        }
    }

    /// Record that `dimensions` were produced by recognition (not by the user).
    pub fn note_imported_dimensions(&mut self, origin: DimensionOrigin) {
        self.dimension_origin = origin;
        self.imported_dimension_origin = origin;
        self.imported_dimensions = Some(self.dimensions.clone());
    }

    /// Store pocket size the user typed. Refuses estimated or contradictory import data.
    pub fn set_explicit_dimensions(
        &mut self,
        primary: f64,
        secondary: f64,
        depth: f64,
    ) -> Result<(), String> {
        if self.boundary_polyline.len() >= 3 {
            return Err(
                t!("feature.explicit.wire_present").into(),
            );
        }
        if self.imported_dimension_origin == DimensionOrigin::AabbEstimate {
            return Err(
                t!("feature.explicit.aabb_no_contour").into(),
            );
        }
        if self.imported_dimension_origin != DimensionOrigin::Unknown || self.geometry_uncertain {
            return Err(
                t!("feature.explicit.import_present")
                    .into(),
            );
        }
        if let Some(imp) = &self.imported_dimensions {
            let clash = (imp.primary - primary).abs() > 0.5
                || (imp.secondary - secondary).abs() > 0.5
                || (imp.depth - depth).abs() > 0.5;
            if clash {
                return Err(t!("feature.explicit.contradict").into());
            }
        }
        if !explicit_dims_plausible(primary, secondary, depth) {
            return Err(t!("feature.explicit.implausible").into());
        }
        self.dimensions.primary = primary;
        self.dimensions.secondary = secondary;
        self.dimensions.depth = depth;
        self.dimension_origin = DimensionOrigin::ExplicitUser;
        if self.recognition == RecognitionStatus::Auto {
            self.recognition = RecognitionStatus::Edited;
        }
        Ok(())
    }

    /// Attach stable key from CAD face local indices.
    pub fn with_stable_key(mut self, face_local_indices: &[u32]) -> Self {
        self.stable_key = feature_stable_key(self.body_id, face_local_indices);
        self
    }
}

impl CamFeature {
    /// The local face indices of the stable key ([`feature_stable_key`]);
    /// `None` without any (made by hand) or for a key of another form.
    pub fn face_locals(&self) -> Option<Vec<u32>> {
        let list = self.stable_key.strip_prefix(&format!("b{}.f{{", self.body_id.0))?.strip_suffix('}')?;
        list.split(',').map(|i| i.parse().ok()).collect()
    }
}

/// Positive, finite, shop-floor sizes. Rejects empty and absurd values.
pub(crate) fn explicit_dims_plausible(primary: f64, secondary: f64, depth: f64) -> bool {
    let ok = |v: f64, lo: f64, hi: f64| v.is_finite() && v >= lo && v <= hi;
    if !ok(primary, 0.2, 2000.0) || !ok(secondary, 0.2, 2000.0) || !ok(depth, 0.05, 500.0) {
        return false;
    }
    let aspect = primary.max(secondary) / primary.min(secondary);
    aspect <= 40.0
}

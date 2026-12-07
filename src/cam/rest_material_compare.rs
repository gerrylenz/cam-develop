//! Phase 13.0 — Sollgeometrie vs. RestVolume3D geometric diagnosis.
//!
//! Does **not** mutate Occupancy, HeightField, Octree, SDF, or Restmesh.
//! Classification uses OCCT `BRepClass3d` on the explicit finished-part B-Rep
//! and the authoritative [`RestVolume3D`] cell centres.

use crate::cad::geometry::{CadBody, CadDocument, CadShapeKind, OcctShapeHandle};
use crate::cad::occt_cyl::{BrepPointClass, classify_brep_points};
use crate::cam::reference::center_inside_e_max;
use crate::cam::rest_volume3d::RestVolume3D;
use crate::cam::stock::StockBox;
use crate::geometry::bounding_box::Aabb;
use crate::scene::object::ObjectKind;
use crate::scene::object_id::BodyId;
use crate::scene::scene::Scene;
use glam::{DMat4, DVec3};
use std::hash::Hash;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::Instant;

/// Default OCCT solid-classifier tolerance [mm].
pub const BREP_CLASSIFY_TOL_MM: f64 = 1.0e-7;

/// Geometric deviation class for one Occupancy cell (or exterior sample).
///
/// Phase 13.1: [`Self::CorrectlyRemoved`] is only virgin stock that was cleared
/// outside the finished solid. Never-stock air is [`Self::OutsideOriginalStock`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[repr(u8)]
pub enum StockDeviationClass {
    RemainingMaterial = 0,
    Gouge = 1,
    CorrectMaterial = 2,
    /// Was virgin stock, now empty, outside Soll — true removal.
    CorrectlyRemoved = 3,
    InsufficientStock = 4,
    BoundaryUncertain = 5,
    /// Never in original stock and outside Soll (not “removed material”).
    OutsideOriginalStock = 6,
}

impl StockDeviationClass {
    pub fn from_u8(v: u8) -> Option<Self> {
        match v {
            0 => Some(Self::RemainingMaterial),
            1 => Some(Self::Gouge),
            2 => Some(Self::CorrectMaterial),
            3 => Some(Self::CorrectlyRemoved),
            4 => Some(Self::InsufficientStock),
            5 => Some(Self::BoundaryUncertain),
            6 => Some(Self::OutsideOriginalStock),
            _ => None,
        }
    }

    /// True only for cells that may form rest-machining components.
    pub fn is_rest_machining_source(self) -> bool {
        matches!(self, Self::RemainingMaterial)
    }
}

/// How the finished-part (Soll) geometry was resolved.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum TargetGeometryResolve {
    /// Explicit or unambiguous body list.
    Ok { body_ids: Vec<BodyId> },
    /// Multiple candidate solids — caller must pick explicitly.
    Ambiguous { candidates: Vec<BodyId> },
    /// No finished-part solid available.
    Missing { reason: String },
}

impl TargetGeometryResolve {
    #[cfg(test)]
    pub fn body_ids(&self) -> Option<&[BodyId]> {
        match self {
            Self::Ok { body_ids } => Some(body_ids),
            _ => None,
        }
    }
}

/// Identity of the Sollgeometrie used for a comparison.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TargetGeometryId {
    pub body_ids: Vec<BodyId>,
    /// Hash of BREP text lengths + body ids (not the full BREP).
    pub brep_fingerprint: u64,
}

/// Stable stock identity for invalidation (AABB + shape kind).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SourceStockId {
    pub aabb_min_q: [i64; 3],
    pub aabb_max_q: [i64; 3],
    pub shape_kind: u8,
}

/// Full diagnosis result — does not alter Occupancy.
#[derive(Debug, Clone)]
pub struct RestMaterialComparison {
    pub source_stock_id: SourceStockId,
    pub target_geometry_id: TargetGeometryId,
    pub occupancy_fingerprint: u64,
    pub occupancy_revision: u64,
    pub remaining_material_cells: usize,
    pub gouge_cells: usize,
    pub correct_material_cells: usize,
    pub correctly_removed_cells: usize,
    pub insufficient_stock_cells: usize,
    pub boundary_uncertain_cells: usize,
    pub outside_original_stock_cells: usize,
    pub remaining_material_volume: f64,
    pub gouge_volume: f64,
    pub correct_material_volume: f64,
    pub correctly_removed_volume: f64,
    pub insufficient_stock_volume: f64,
    pub boundary_uncertain_volume: f64,
    pub outside_original_stock_volume: f64,
    pub cell_volume_mm3: f64,
    pub actual_cell_mm: [f64; 3],
    pub grid: [usize; 3],
    pub e_max_mm: f64,
    pub classified_cells: usize,
    pub exterior_insufficient_cells: usize,
    pub classify_ms: f64,
    pub total_ms: f64,
    /// Per Occupancy cell class (`grid` product length); for overlay.
    pub cell_classes: Vec<u8>,
    /// Sparse world centres for overlay (non-correct classes preferred).
    pub overlay_points: Vec<(DVec3, StockDeviationClass)>,
}

impl RestMaterialComparison {
    pub fn is_current(
        &self,
        rest: &RestVolume3D,
        stock: &StockBox,
        target: &TargetGeometryId,
    ) -> bool {
        self.occupancy_fingerprint == rest.occupancy_content_fingerprint()
            && self.occupancy_revision == rest.occupancy_revision()
            && self.target_geometry_id == *target
            && self.source_stock_id == source_stock_id(stock)
    }

    pub fn summary_de(&self) -> String {
        format!(
            "Rest {:.1} mm³ ({} Z) · Gouge {:.1} mm³ ({} Z) · Rohteil fehlend {:.1} mm³ ({} Z) · \
             korrekt Mat. {} · korrekt weg {} · Grenze {} · e_max={:.3} mm · {:.1} ms",
            self.remaining_material_volume,
            self.remaining_material_cells,
            self.gouge_volume,
            self.gouge_cells,
            self.insufficient_stock_volume,
            self.insufficient_stock_cells,
            self.correct_material_cells,
            self.correctly_removed_cells,
            self.boundary_uncertain_cells,
            self.e_max_mm,
            self.total_ms,
        )
    }
}

fn quantize(v: f64) -> i64 {
    (v * 1e9).round() as i64
}

fn quantize_vec3(p: DVec3) -> [i64; 3] {
    [quantize(p.x), quantize(p.y), quantize(p.z)]
}

pub fn source_stock_id(stock: &StockBox) -> SourceStockId {
    SourceStockId {
        aabb_min_q: quantize_vec3(stock.aabb.min),
        aabb_max_q: quantize_vec3(stock.aabb.max),
        shape_kind: match stock.shape_kind_label() {
            "Aabb" => 0,
            "OrientedBox" => 1,
            "Occupancy" => 2,
            "Cylinder" => 3,
            _ => 255,
        },
    }
}

fn hash_brep_handles(bodies: &[&CadBody]) -> u64 {
    // Phase 13.26 — full B-Rep text via BLAKE3 (truncated to u64 for this field).
    // Object-ID alone is never sufficient; content changes under the same ID invalidate.
    let texts: Vec<String> = bodies
        .iter()
        .map(|b| {
            let mut s = String::new();
            s.push_str(&format!("id={}\n", b.id.0));
            s.push_str(b.occt_shape.brep_bytes());
            s
        })
        .collect();
    let refs: Vec<&str> = texts.iter().map(|s| s.as_str()).collect();
    let (_strong, trunc) = crate::cam::job_identity::digest_brep_handles_text(&refs);
    trunc
}

/// Full workpiece B-Rep identity digest (BLAKE3-256), sorted by body id.
pub fn workpiece_brep_digest(bodies: &[&CadBody]) -> crate::cam::identity_hash::IdentityDigest {
    let mut pairs: Vec<(u64, &str)> = bodies
        .iter()
        .map(|b| (b.id.0, b.occt_shape.brep_bytes()))
        .collect();
    pairs.sort_by_key(|(id, _)| *id);
    let mut h = crate::cam::identity_hash::CanonicalHasher::new("workpiece_brep");
    h.usize(pairs.len());
    for (id, text) in pairs {
        h.u64(id);
        h.bytes_len_prefixed(text.as_bytes());
    }
    h.finalize()
}

/// Bodies that may represent finished-part geometry (never Stock / machine).
fn is_finished_shape_kind(kind: CadShapeKind) -> bool {
    matches!(
        kind,
        CadShapeKind::Solid | CadShapeKind::CompoundSolid | CadShapeKind::Compound
    )
}

/// Scene kinds that may carry Sollgeometrie (imported STEP workpiece).
fn is_finished_object_kind(kind: ObjectKind) -> bool {
    matches!(
        kind,
        ObjectKind::Workpiece
            | ObjectKind::FinishedPart
            | ObjectKind::Solid
            | ObjectKind::Part
            | ObjectKind::Other
    )
}

/// Resolve Sollgeometrie without guessing when ambiguous.
///
/// - Prefer `explicit` body ids when provided and present in `doc`.
/// - Else: all solid bodies in the document. Exactly one → Ok; several → Ambiguous.
/// - Stock / RemainingStock scene objects are never treated as Soll.
pub fn resolve_target_geometry(
    doc: &CadDocument,
    explicit: Option<&[BodyId]>,
) -> TargetGeometryResolve {
    if let Some(ids) = explicit {
        if ids.is_empty() {
            return TargetGeometryResolve::Missing {
                reason: "Explizite Sollgeometrie-Liste ist leer".into(),
            };
        }
        let mut ok = Vec::new();
        for &id in ids {
            match doc.bodies.iter().find(|b| b.id == id) {
                Some(b) if b.occt_shape.is_present() && is_finished_shape_kind(b.shape_kind) => {
                    ok.push(id);
                }
                Some(_) => {
                    return TargetGeometryResolve::Missing {
                        reason: format!(
                            "Körper {:?} hat keine nutzbare Solid-B-Rep als Sollgeometrie",
                            id
                        ),
                    };
                }
                None => {
                    return TargetGeometryResolve::Missing {
                        reason: format!("Körper {:?} nicht im CAD-Dokument", id),
                    };
                }
            }
        }
        return TargetGeometryResolve::Ok { body_ids: ok };
    }

    let candidates: Vec<BodyId> = doc
        .bodies
        .iter()
        .filter(|b| b.occt_shape.is_present() && is_finished_shape_kind(b.shape_kind))
        .map(|b| b.id)
        .collect();

    match candidates.len() {
        0 => TargetGeometryResolve::Missing {
            reason: "Kein Solid mit B-Rep im CAD-Dokument (Sollgeometrie unbekannt)".into(),
        },
        1 => TargetGeometryResolve::Ok {
            body_ids: candidates,
        },
        _ => TargetGeometryResolve::Ambiguous { candidates },
    }
}

pub fn target_geometry_id(doc: &CadDocument, body_ids: &[BodyId]) -> Option<TargetGeometryId> {
    let bodies: Vec<&CadBody> = body_ids
        .iter()
        .filter_map(|id| doc.bodies.iter().find(|b| b.id == *id))
        .collect();
    if bodies.len() != body_ids.len() {
        return None;
    }
    Some(TargetGeometryId {
        body_ids: body_ids.to_vec(),
        brep_fingerprint: hash_brep_handles(&bodies),
    })
}

/// World matrix for a CAD body via its scene object (identity if missing).
pub fn body_world_matrix(scene: &Scene, body_id: BodyId) -> DMat4 {
    for obj in &scene.objects {
        if obj.cad_body_id == Some(body_id) && is_finished_object_kind(obj.kind) {
            return scene.world_matrix(obj.id).unwrap_or(DMat4::IDENTITY);
        }
    }
    // Fallback: any object with this body id (e.g. unmarked Solid).
    for obj in &scene.objects {
        if obj.cad_body_id == Some(body_id) {
            return scene.world_matrix(obj.id).unwrap_or(DMat4::IDENTITY);
        }
    }
    DMat4::IDENTITY
}

fn write_temp_brep(handle: &OcctShapeHandle) -> Result<tempfile::NamedTempFile, String> {
    let mut f = tempfile::Builder::new()
        .prefix("cam-soll-")
        .suffix(".brep")
        .tempfile()
        .map_err(|e| e.to_string())?;
    use std::io::Write;
    f.write_all(handle.brep_bytes().as_bytes())
        .map_err(|e| e.to_string())?;
    f.flush().map_err(|e| e.to_string())?;
    Ok(f)
}

/// Classify world points against one or more body B-Reps (local BREP + world xform).
pub fn classify_world_points_vs_bodies(
    doc: &CadDocument,
    scene: &Scene,
    body_ids: &[BodyId],
    world_points: &[DVec3],
    tol: f64,
) -> Result<Vec<BrepPointClass>, String> {
    if body_ids.is_empty() {
        return Err("Keine Sollgeometrie-Körper".into());
    }
    let n = world_points.len();
    let mut merged = vec![BrepPointClass::Outside; n];
    let mut any = false;

    for &bid in body_ids {
        let body = doc
            .bodies
            .iter()
            .find(|b| b.id == bid)
            .ok_or_else(|| format!("Körper {:?} fehlt", bid))?;
        if !body.occt_shape.is_present() {
            return Err(format!("Körper {:?} ohne B-Rep", bid));
        }
        let world = body_world_matrix(scene, bid);
        let inv = world.inverse();
        let local: Vec<DVec3> = world_points
            .iter()
            .map(|p| inv.transform_point3(*p))
            .collect();
        let tmp = write_temp_brep(&body.occt_shape)?;
        let classes = classify_brep_points(tmp.path(), &local, tol);
        if classes.len() != n {
            return Err("OCCT-Klassifikation lieferte falsche Anzahl".into());
        }
        any = true;
        for i in 0..n {
            merged[i] = merge_brep_class(merged[i], classes[i]);
        }
    }
    if !any {
        return Err("Keine B-Rep klassifiziert".into());
    }
    Ok(merged)
}

fn merge_brep_class(a: BrepPointClass, b: BrepPointClass) -> BrepPointClass {
    use BrepPointClass::*;
    match (a, b) {
        (Inside, _) | (_, Inside) => Inside,
        (OnBoundary, _) | (_, OnBoundary) => OnBoundary,
        (Unknown, other) | (other, Unknown) if other != Outside => other,
        (Unknown, Unknown) => Unknown,
        (Outside, Outside) => Outside,
        (Unknown, Outside) | (Outside, Unknown) => Unknown,
    }
}

/// Core cell classification from virgin / current / B-Rep state.
pub fn classify_cell(virgin: bool, current: bool, brep: BrepPointClass) -> StockDeviationClass {
    match brep {
        BrepPointClass::OnBoundary | BrepPointClass::Unknown => {
            StockDeviationClass::BoundaryUncertain
        }
        BrepPointClass::Inside => {
            if !virgin {
                StockDeviationClass::InsufficientStock
            } else if current {
                StockDeviationClass::CorrectMaterial
            } else {
                StockDeviationClass::Gouge
            }
        }
        BrepPointClass::Outside => {
            if virgin && current {
                StockDeviationClass::RemainingMaterial
            } else if virgin && !current {
                StockDeviationClass::CorrectlyRemoved
            } else {
                // ¬virgin ∧ ¬current (or ¬virgin ∧ current — should not occur):
                // never part of original stock → not “removed material”.
                StockDeviationClass::OutsideOriginalStock
            }
        }
    }
}

/// Invert [`classify_cell`] enough to recover the B-Rep side used for a prior class.
///
/// `BoundaryUncertain` maps to `OnBoundary` (same classify outcome as `Unknown`).
/// Classification is **per-cell** in (virgin, current, brep) — no neighbour dependency.
pub fn brep_class_implied_by_deviation(class: StockDeviationClass) -> BrepPointClass {
    match class {
        StockDeviationClass::RemainingMaterial
        | StockDeviationClass::CorrectlyRemoved
        | StockDeviationClass::OutsideOriginalStock => BrepPointClass::Outside,
        StockDeviationClass::CorrectMaterial
        | StockDeviationClass::Gouge
        | StockDeviationClass::InsufficientStock => BrepPointClass::Inside,
        StockDeviationClass::BoundaryUncertain => BrepPointClass::OnBoundary,
    }
}

/// True when `prior` may supply B-Rep/exterior for an occupancy-only reclassify.
pub fn prior_diagnose_reusable(
    prior: &RestMaterialComparison,
    rest: &RestVolume3D,
    stock: &StockBox,
    body_ids: &[BodyId],
    doc: &CadDocument,
) -> bool {
    let Some(tid) = target_geometry_id(doc, body_ids) else {
        return false;
    };
    prior.grid == [rest.nx, rest.ny, rest.nz]
        && prior.cell_classes.len() == rest.nx * rest.ny * rest.nz
        && (prior.cell_volume_mm3 - rest.cell_volume_mm3()).abs() < 1e-12
        && prior.source_stock_id == source_stock_id(stock)
        && prior.target_geometry_id == tid
}

/// Phase 13.16 — reuse prior B-Rep/exterior when only Occupancy changed (default on).
static INCREMENTAL_DIAGNOSE: AtomicBool = AtomicBool::new(true);

#[cfg(test)]
pub fn set_incremental_diagnose(on: bool) {
    INCREMENTAL_DIAGNOSE.store(on, Ordering::SeqCst);
}

pub fn incremental_diagnose_enabled() -> bool {
    INCREMENTAL_DIAGNOSE.load(Ordering::SeqCst)
}

/// Reclassify after Occupancy change without re-running B-Rep on cell centres.
///
/// Requires [`prior_diagnose_reusable`]. Exterior InsufficientStock is reused from
/// `prior` (independent of interior Occupancy). Bit-identical to full compare when
/// virgin/B-Rep/exterior are unchanged.
pub fn compare_rest_to_target_reuse_prior(
    prior: &RestMaterialComparison,
    rest: &RestVolume3D,
    stock: &StockBox,
    doc: &CadDocument,
    body_ids: &[BodyId],
    opts: CompareOptions,
) -> Result<RestMaterialComparison, String> {
    if !prior_diagnose_reusable(prior, rest, stock, body_ids, doc) {
        return Err(
            "Inkrementelle Diagnose: Prior passt nicht zu Grid/Stock/Soll — Fallback nötig".into(),
        );
    }
    let t0 = Instant::now();
    let target_id = prior.target_geometry_id.clone();
    let cell = rest.cell_size();
    let cell_vol = rest.cell_volume_mm3();
    let e_max = center_inside_e_max(cell.x, cell.y, cell.z);
    let n_cells = rest.nx * rest.ny * rest.nz;

    let mut cell_classes = vec![0u8; n_cells];
    let mut counts = [0usize; 7];
    let mut overlay_points = Vec::new();
    let mut cells_changed = 0usize;
    let t_clf = Instant::now();

    let mut i = 0usize;
    for iz in 0..rest.nz {
        for iy in 0..rest.ny {
            for ix in 0..rest.nx {
                let p = rest.cell_center(ix, iy, iz);
                let virgin = stock.contains_world(p);
                let current = rest.is_occupied(ix, iy, iz);
                let prior_u8 = prior.cell_classes[i];
                let prior_class = StockDeviationClass::from_u8(prior_u8)
                    .ok_or_else(|| format!("Ungültige Prior-Klasse {prior_u8} bei Zelle {i}"))?;
                let brep = brep_class_implied_by_deviation(prior_class);
                let class = classify_cell(virgin, current, brep);
                cell_classes[i] = class as u8;
                counts[class as usize] += 1;
                if class as u8 != prior_u8 {
                    cells_changed += 1;
                }
                if opts.collect_overlay
                    && !matches!(
                        class,
                        StockDeviationClass::CorrectMaterial
                            | StockDeviationClass::CorrectlyRemoved
                            | StockDeviationClass::OutsideOriginalStock
                    )
                {
                    overlay_points.push((p, class));
                }
                i += 1;
            }
        }
    }
    let classify_ms = t_clf.elapsed().as_secs_f64() * 1000.0;

    let exterior_insufficient = if opts.sample_exterior_insufficient {
        prior.exterior_insufficient_cells
    } else {
        0
    };
    counts[StockDeviationClass::InsufficientStock as usize] += exterior_insufficient;

    let vol = |c: usize| c as f64 * cell_vol;
    let total_ms = t0.elapsed().as_secs_f64() * 1000.0;
    let _ = cells_changed; // surfaced via notes by caller comparing classes if needed

    Ok(RestMaterialComparison {
        source_stock_id: prior.source_stock_id.clone(),
        target_geometry_id: target_id,
        occupancy_fingerprint: rest.occupancy_content_fingerprint(),
        occupancy_revision: rest.occupancy_revision(),
        remaining_material_cells: counts[0],
        gouge_cells: counts[1],
        correct_material_cells: counts[2],
        correctly_removed_cells: counts[3],
        insufficient_stock_cells: counts[4],
        boundary_uncertain_cells: counts[5],
        outside_original_stock_cells: counts[6],
        remaining_material_volume: vol(counts[0]),
        gouge_volume: vol(counts[1]),
        correct_material_volume: vol(counts[2]),
        correctly_removed_volume: vol(counts[3]),
        insufficient_stock_volume: vol(counts[4]),
        boundary_uncertain_volume: vol(counts[5]),
        outside_original_stock_volume: vol(counts[6]),
        cell_volume_mm3: cell_vol,
        actual_cell_mm: [cell.x, cell.y, cell.z],
        grid: [rest.nx, rest.ny, rest.nz],
        e_max_mm: e_max,
        classified_cells: n_cells,
        exterior_insufficient_cells: exterior_insufficient,
        classify_ms,
        total_ms,
        cell_classes,
        overlay_points,
    })
}

/// Full or incremental diagnose depending on flag + prior compatibility.
pub fn compare_rest_to_target_for_preflight(
    prior: &RestMaterialComparison,
    rest: &RestVolume3D,
    stock: &StockBox,
    doc: &CadDocument,
    scene: &Scene,
    body_ids: &[BodyId],
    opts: CompareOptions,
) -> Result<(RestMaterialComparison, &'static str), String> {
    if incremental_diagnose_enabled() && prior_diagnose_reusable(prior, rest, stock, body_ids, doc)
    {
        let cmp = compare_rest_to_target_reuse_prior(prior, rest, stock, doc, body_ids, opts)?;
        return Ok((cmp, "incremental_reuse_brep"));
    }
    let cmp = compare_rest_to_target(rest, stock, doc, scene, body_ids, opts)?;
    Ok((cmp, "full_brep_classify"))
}

/// Compare RestVolume3D Occupancy against explicit Sollgeometrie bodies.
pub fn compare_rest_to_target(
    rest: &RestVolume3D,
    stock: &StockBox,
    doc: &CadDocument,
    scene: &Scene,
    body_ids: &[BodyId],
    opts: CompareOptions,
) -> Result<RestMaterialComparison, String> {
    let t0 = Instant::now();
    let target_id = target_geometry_id(doc, body_ids)
        .ok_or_else(|| "Sollgeometrie-Identität konnte nicht gebildet werden".to_string())?;

    let cell = rest.cell_size();
    let cell_vol = rest.cell_volume_mm3();
    let e_max = center_inside_e_max(cell.x, cell.y, cell.z);
    let n_cells = rest.nx * rest.ny * rest.nz;

    let mut centres = Vec::with_capacity(n_cells);
    let mut virgin_flags = Vec::with_capacity(n_cells);
    let mut current_flags = Vec::with_capacity(n_cells);
    for iz in 0..rest.nz {
        for iy in 0..rest.ny {
            for ix in 0..rest.nx {
                let p = rest.cell_center(ix, iy, iz);
                centres.push(p);
                virgin_flags.push(stock.contains_world(p));
                current_flags.push(rest.is_occupied(ix, iy, iz));
            }
        }
    }

    let t_clf = Instant::now();
    let brep_classes =
        classify_world_points_vs_bodies(doc, scene, body_ids, &centres, opts.brep_tol_mm)?;
    let classify_ms = t_clf.elapsed().as_secs_f64() * 1000.0;

    let mut cell_classes = vec![0u8; n_cells];
    let mut counts = [0usize; 7];
    let mut overlay_points = Vec::new();

    for i in 0..n_cells {
        let class = classify_cell(virgin_flags[i], current_flags[i], brep_classes[i]);
        cell_classes[i] = class as u8;
        counts[class as usize] += 1;
        if opts.collect_overlay
            && !matches!(
                class,
                StockDeviationClass::CorrectMaterial
                    | StockDeviationClass::CorrectlyRemoved
                    | StockDeviationClass::OutsideOriginalStock
            )
        {
            overlay_points.push((centres[i], class));
        }
    }

    // Exterior insufficient stock: sample Soll AABB outside RestVolume3D bounds.
    let mut exterior_insufficient = 0usize;
    if opts.sample_exterior_insufficient {
        exterior_insufficient = sample_exterior_insufficient(
            rest,
            stock,
            doc,
            scene,
            body_ids,
            opts.brep_tol_mm,
            &mut overlay_points,
            opts.collect_overlay,
        )?;
        counts[StockDeviationClass::InsufficientStock as usize] += exterior_insufficient;
    }

    let vol = |c: usize| c as f64 * cell_vol;
    let total_ms = t0.elapsed().as_secs_f64() * 1000.0;

    Ok(RestMaterialComparison {
        source_stock_id: source_stock_id(stock),
        target_geometry_id: target_id,
        occupancy_fingerprint: rest.occupancy_content_fingerprint(),
        occupancy_revision: rest.occupancy_revision(),
        remaining_material_cells: counts[0],
        gouge_cells: counts[1],
        correct_material_cells: counts[2],
        correctly_removed_cells: counts[3],
        insufficient_stock_cells: counts[4],
        boundary_uncertain_cells: counts[5],
        outside_original_stock_cells: counts[6],
        remaining_material_volume: vol(counts[0]),
        gouge_volume: vol(counts[1]),
        correct_material_volume: vol(counts[2]),
        correctly_removed_volume: vol(counts[3]),
        insufficient_stock_volume: vol(counts[4]),
        boundary_uncertain_volume: vol(counts[5]),
        outside_original_stock_volume: vol(counts[6]),
        cell_volume_mm3: cell_vol,
        actual_cell_mm: [cell.x, cell.y, cell.z],
        grid: [rest.nx, rest.ny, rest.nz],
        e_max_mm: e_max,
        classified_cells: n_cells,
        exterior_insufficient_cells: exterior_insufficient,
        classify_ms,
        total_ms,
        cell_classes,
        overlay_points,
    })
}

/// Options for [`compare_rest_to_target`].
#[derive(Debug, Clone, Copy)]
pub struct CompareOptions {
    pub brep_tol_mm: f64,
    pub collect_overlay: bool,
    pub sample_exterior_insufficient: bool,
}

impl Default for CompareOptions {
    fn default() -> Self {
        Self {
            brep_tol_mm: BREP_CLASSIFY_TOL_MM,
            collect_overlay: true,
            sample_exterior_insufficient: true,
        }
    }
}

fn union_body_aabb(doc: &CadDocument, body_ids: &[BodyId], scene: &Scene) -> Option<Aabb> {
    let mut any = false;
    let mut min = DVec3::splat(f64::INFINITY);
    let mut max = DVec3::splat(f64::NEG_INFINITY);
    for &bid in body_ids {
        let body = doc.bodies.iter().find(|b| b.id == bid)?;
        let bb = body.bounding_box?;
        let world = body_world_matrix(scene, bid);
        for &c in &[
            DVec3::new(bb.min.x, bb.min.y, bb.min.z),
            DVec3::new(bb.min.x, bb.min.y, bb.max.z),
            DVec3::new(bb.min.x, bb.max.y, bb.min.z),
            DVec3::new(bb.min.x, bb.max.y, bb.max.z),
            DVec3::new(bb.max.x, bb.min.y, bb.min.z),
            DVec3::new(bb.max.x, bb.min.y, bb.max.z),
            DVec3::new(bb.max.x, bb.max.y, bb.min.z),
            DVec3::new(bb.max.x, bb.max.y, bb.max.z),
        ] {
            let w = world.transform_point3(c);
            min = min.min(w);
            max = max.max(w);
            any = true;
        }
    }
    any.then_some(Aabb { min, max })
}

fn sample_exterior_insufficient(
    rest: &RestVolume3D,
    stock: &StockBox,
    doc: &CadDocument,
    scene: &Scene,
    body_ids: &[BodyId],
    tol: f64,
    overlay: &mut Vec<(DVec3, StockDeviationClass)>,
    collect_overlay: bool,
) -> Result<usize, String> {
    let Some(soll_bb) = union_body_aabb(doc, body_ids, scene) else {
        return Ok(0);
    };
    let cell = rest.cell_size();
    // Expand slightly so boundary samples are included.
    let pad = DVec3::new(cell.x, cell.y, cell.z) * 0.5;
    let min = soll_bb.min - pad;
    let max = soll_bb.max + pad;
    let nx = ((max.x - min.x) / cell.x).ceil().max(1.0) as usize;
    let ny = ((max.y - min.y) / cell.y).ceil().max(1.0) as usize;
    let nz = ((max.z - min.z) / cell.z).ceil().max(1.0) as usize;
    // Cap exterior samples to keep diagnosis bounded.
    let cap = 96usize;
    let nx = nx.min(cap);
    let ny = ny.min(cap);
    let nz = nz.min(cap);

    let mut pts = Vec::new();
    for iz in 0..nz {
        for iy in 0..ny {
            for ix in 0..nx {
                let p = DVec3::new(
                    min.x + (ix as f64 + 0.5) * (max.x - min.x) / nx as f64,
                    min.y + (iy as f64 + 0.5) * (max.y - min.y) / ny as f64,
                    min.z + (iz as f64 + 0.5) * (max.z - min.z) / nz as f64,
                );
                // Only points outside the RestVolume3D search bounds matter here;
                // interior !virgin && Inside is already counted on the Occupancy grid.
                if point_in_aabb(p, &rest.bounds) {
                    continue;
                }
                pts.push(p);
            }
        }
    }
    if pts.is_empty() {
        return Ok(0);
    }
    let classes = classify_world_points_vs_bodies(doc, scene, body_ids, &pts, tol)?;
    let mut n = 0usize;
    for (p, c) in pts.into_iter().zip(classes) {
        if matches!(c, BrepPointClass::Inside) && !stock.contains_world(p) {
            n += 1;
            if collect_overlay {
                overlay.push((p, StockDeviationClass::InsufficientStock));
            }
        }
    }
    Ok(n)
}

fn point_in_aabb(p: DVec3, bb: &Aabb) -> bool {
    p.x >= bb.min.x
        && p.x <= bb.max.x
        && p.y >= bb.min.y
        && p.y <= bb.max.y
        && p.z >= bb.min.z
        && p.z <= bb.max.z
}

#[cfg(test)]
/// Analytic AABB classifier for independent validation (not productive Soll path).
pub fn analytic_box_class(p: DVec3, min: DVec3, max: DVec3, on_tol: f64) -> BrepPointClass {
    let inside = p.x > min.x + on_tol
        && p.x < max.x - on_tol
        && p.y > min.y + on_tol
        && p.y < max.y - on_tol
        && p.z > min.z + on_tol
        && p.z < max.z - on_tol;
    if inside {
        return BrepPointClass::Inside;
    }
    let outside = p.x < min.x - on_tol
        || p.x > max.x + on_tol
        || p.y < min.y - on_tol
        || p.y > max.y + on_tol
        || p.z < min.z - on_tol
        || p.z > max.z + on_tol;
    if outside {
        BrepPointClass::Outside
    } else {
        BrepPointClass::OnBoundary
    }
}

#[cfg(test)]
/// Analytic finite cylinder (axis +Z from `origin`, height `h`, radius `r`).
pub fn analytic_cylinder_class(
    p: DVec3,
    origin: DVec3,
    axis: DVec3,
    radius: f64,
    height: f64,
    on_tol: f64,
) -> BrepPointClass {
    let axis = axis.normalize_or_zero();
    if axis.length_squared() < 1e-12 {
        return BrepPointClass::Unknown;
    }
    let d = p - origin;
    let t = d.dot(axis);
    let radial = (d - axis * t).length();
    let on_side = (radial - radius).abs() <= on_tol;
    let on_cap =
        (t + on_tol >= 0.0 && t - on_tol <= 0.0) || (t + on_tol >= height && t - on_tol <= height);
    if t > on_tol && t < height - on_tol && radial < radius - on_tol {
        BrepPointClass::Inside
    } else if t < -on_tol || t > height + on_tol || radial > radius + on_tol {
        BrepPointClass::Outside
    } else if on_side || on_cap {
        BrepPointClass::OnBoundary
    } else {
        BrepPointClass::Outside
    }
}

#[cfg(test)]
mod unit_tests {
    use super::*;
    use glam::dvec3;

    #[test]
    fn classify_cell_truth_table() {
        use BrepPointClass::*;
        use StockDeviationClass::*;
        assert_eq!(classify_cell(true, true, Outside), RemainingMaterial);
        assert_eq!(classify_cell(true, false, Inside), Gouge);
        assert_eq!(classify_cell(true, true, Inside), CorrectMaterial);
        assert_eq!(classify_cell(true, false, Outside), CorrectlyRemoved);
        assert_eq!(classify_cell(false, false, Inside), InsufficientStock);
        assert_eq!(classify_cell(true, true, OnBoundary), BoundaryUncertain);
        assert_eq!(classify_cell(false, false, Outside), OutsideOriginalStock);
    }

    #[test]
    fn analytic_box_inside_outside() {
        let min = dvec3(0.0, 0.0, 0.0);
        let max = dvec3(10.0, 10.0, 10.0);
        assert_eq!(
            analytic_box_class(dvec3(5.0, 5.0, 5.0), min, max, 1e-6),
            BrepPointClass::Inside
        );
        assert_eq!(
            analytic_box_class(dvec3(15.0, 5.0, 5.0), min, max, 1e-6),
            BrepPointClass::Outside
        );
    }
}

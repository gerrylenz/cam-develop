//! Top-level feature recognition entry point (Phase 51 — unified AAG pipeline).

use crate::cad::geometry::CadDocument;
use crate::cad::surface_query::classify_document_surfaces;
use crate::cad::topology_query::enrich_document_topology;
use crate::cam::feature::{CamFeature, FeatureKind};
use crate::cam::feature_recognition::bosses::recognize_bosses;
use crate::cam::feature_recognition::contours::recognize_contours;
use crate::cam::feature_recognition::graph::{FaceGraph, build_face_graph};
use crate::cam::feature_recognition::holes::recognize_holes;
use crate::cam::feature_recognition::planar_faces::recognize_planar_faces;
use crate::cam::feature_recognition::pockets::recognize_pockets;
use crate::cam::feature_recognition::slots::recognize_slots;
use crate::scene::object_id::{FaceId, IdGenerator};
use std::collections::HashSet;

#[derive(Debug, Clone, Default)]
pub struct RecognitionReport {
    pub features: Vec<CamFeature>,
    pub planar_count: usize,
    pub hole_count: usize,
    pub pocket_count: usize,
    pub slot_count: usize,
    pub boss_count: usize,
    pub contour_count: usize,
    pub total_faces: usize,
    pub classified_faces: usize,
}

impl RecognitionReport {
    pub fn summary(&self) -> String {
        t!(
            "recognition.summary",
            features = self.features.len(),
            planar = self.planar_count,
            holes = self.hole_count,
            pockets = self.pocket_count,
            slots = self.slot_count,
            bosses = self.boss_count,
            contours = self.contour_count,
            classified = self.classified_faces,
            total = self.total_faces
        )
    }
}

/// Unified recognizer: classify surfaces, build AAG, run typed classifiers with
/// face ownership priority Hole → Slot → Pocket → Boss → Contour → Planar.
pub fn recognize_features(
    doc: &mut CadDocument,
    ids: &mut IdGenerator,
) -> Result<RecognitionReport, String> {
    let total_faces = doc.face_count();
    let _ = classify_document_surfaces(doc).map_err(|e| e.to_string())?;
    let _ = enrich_document_topology(doc).map_err(|e| e.to_string())?;

    // Build AAG per body and pass into classifiers that can use adjacency.
    let graphs: Vec<FaceGraph> = doc.bodies.iter().map(build_face_graph).collect();

    // Curved surfaces made of facets (STL): before everything that would take
    // a facet for a face of its own.
    let faceted = super::freeform::recognize_faceted(doc, ids, &graphs);
    let n_faceted = faceted.len();
    let mut holes = recognize_holes(doc, ids)?;
    let slots = recognize_slots(doc, ids, &graphs)?;
    let pockets = recognize_pockets(doc, ids, &graphs)?;
    let bosses = recognize_bosses(doc, ids)?;
    // A small cone on a bore rim (opening < 1.6 × bore) is an edge break:
    // offered to the chamfer recognition; the cones it takes as a Fase leave
    // the hole, which stays a plain bore (user 2026-12-03: "besser als fase").
    let rim_cones: HashSet<FaceId> = {
        let faces: std::collections::HashMap<FaceId, &crate::cad::geometry::CadFace> =
            doc.bodies.iter().flat_map(|b| b.faces.iter()).map(|f| (f.id, f)).collect();
        holes
            .iter()
            .flat_map(|h| h.face_ids.iter().copied())
            .filter(|id| faces.get(id).is_some_and(|f| crate::cam::feature_recognition::holes::is_bore_rim_chamfer_cone(f)))
            .collect()
    };
    // Fasen (Fall B): chamfer faces not taken by a hole (countersinks), slot,
    // pocket or boss — before contours and planar faces, which would take
    // them as inclined faces.
    let taken: HashSet<FaceId> = holes
        .iter()
        .chain(&slots)
        .chain(&pockets)
        .chain(&bosses)
        .chain(&faceted)
        .flat_map(|f| f.face_ids.iter().copied())
        .filter(|id| !rim_cones.contains(id))
        .collect();
    let chamfers = super::chamfers::recognize_chamfers(doc, ids, &graphs, &taken);
    // Rim cones open towards the table (−Z, the spindle is world +Z) are not
    // offered as Fasen (chamfer recognition reads +Z only); they still leave
    // the hole a plain bore instead of a „Senkung“ — the chamfer is made in
    // the other pose („Seite auf Tisch“).
    let faces_by_id: std::collections::HashMap<FaceId, &crate::cad::geometry::CadFace> =
        doc.bodies.iter().flat_map(|b| b.faces.iter()).map(|f| (f.id, f)).collect();
    let opens_down = |id: &FaceId| {
        faces_by_id.get(id).is_some_and(|f| {
            f.cone_apex.is_some_and(|apex| (f.center - apex).normalize_or_zero().z < -0.9)
        })
    };
    let chamfer_cones: HashSet<FaceId> = chamfers
        .iter()
        .flat_map(|f| f.face_ids.iter().copied())
        .filter(|id| rim_cones.contains(id))
        .chain(rim_cones.iter().copied().filter(|id| opens_down(id)))
        .collect();
    if !chamfer_cones.is_empty() {
        holes = crate::cam::feature_recognition::holes::recognize_holes_skipping(doc, ids, &chamfer_cones)?;
    }
    let contours = recognize_contours(doc, ids)?;
    let planars = recognize_planar_faces(doc, ids)?;
    // Engravings (accepted 2026-12-06): narrow shallow grooves, before slots
    // and pockets (a real slot / pocket is wider or deeper).
    let engravings = super::engravings::recognize_engravings(doc, ids, &graphs);
    // Wrapped features (4-axis, accepted 2026-12-09): grooves and pockets in
    // a shaft's mantle — before slots and pockets, which would read their
    // planar walls as floors.
    let wrapped = super::wrapped::recognize_wrapped(doc, ids, &graphs);

    let mut owned: HashSet<FaceId> = HashSet::new();
    let mut features = Vec::new();

    // Priority: Hole → Slot → Pocket → Boss → Contour → Planar.
    // Contour uses a planar carrier for wire/edges but must not exclusively
    // own that face — otherwise the flange top around a hub (Planfläche)
    // disappears behind "Außenkontur".
    for feat in faceted
        .into_iter()
        .chain(holes)
        .chain(wrapped)
        .chain(engravings)
        .chain(slots)
        .chain(pockets)
        .chain(bosses)
        .chain(chamfers)
        .chain(contours)
        .chain(planars)
    {
        let is_contour = feat.kind == FeatureKind::Contour;
        let conflict = if is_contour {
            // M38: a contour whose carrier faces all belong to a hole / slot /
            // pocket / boss duplicates that feature (e.g. the pocket floor taken
            // as "Innenkontur") — the owning feature machines it, drop the copy.
            !feat.face_ids.is_empty() && feat.face_ids.iter().all(|id| owned.contains(id))
        } else {
            feat.face_ids.iter().any(|id| owned.contains(id))
        };
        if conflict {
            continue;
        }
        if !is_contour {
            for id in &feat.face_ids {
                owned.insert(*id);
            }
        }
        features.push(feat);
    }

    // Runner channels: lying cylinders no feature took (accepted 2026-12-08).
    for feat in super::slots::recognize_round_slots(doc, ids, &owned) {
        owned.extend(feat.face_ids.iter().copied());
        features.push(feat);
    }
    // Free-form faces no feature took (accepted 2026-12-08).
    let freeform = super::freeform::recognize_freeform(doc, ids, &graphs, &owned, n_faceted);
    owned.extend(freeform.iter().flat_map(|f| f.face_ids.iter().copied()));
    features.extend(freeform);
    // Every face left: selectable, not planned (accepted 2026-12-11).
    features.extend(super::freeform::recognize_leftover(doc, ids, &graphs, &owned));

    // A bore on a pocket wall: its notch in the floor outline is bridged
    // (accepted 2026-12-06).
    super::pockets::bridge_hole_notches(&mut features);

    features.sort_by_key(|f| match f.kind {
        FeatureKind::Hole => 0,
        FeatureKind::Slot => 1,
        FeatureKind::Pocket => 2,
        FeatureKind::Boss => 3,
        FeatureKind::Contour => 4,
        FeatureKind::PlanarFace => 5,
        FeatureKind::Chamfer => 6,
        FeatureKind::Engraving => 7,
        FeatureKind::Freeform => 8,
        FeatureKind::Wrapped | FeatureKind::Mantle | FeatureKind::Turned | FeatureKind::RoundMesh | FeatureKind::TubeEnd => 9,
        FeatureKind::Other => 10,
    });

    let classified_faces = doc
        .bodies
        .iter()
        .flat_map(|b| b.faces.iter())
        .filter(|f| f.surface_kind != crate::cad::geometry::CadSurfaceKind::Unknown)
        .count();

    Ok(RecognitionReport {
        planar_count: count_kind(&features, FeatureKind::PlanarFace),
        hole_count: count_kind(&features, FeatureKind::Hole),
        pocket_count: count_kind(&features, FeatureKind::Pocket),
        slot_count: count_kind(&features, FeatureKind::Slot),
        boss_count: count_kind(&features, FeatureKind::Boss),
        contour_count: count_kind(&features, FeatureKind::Contour),
        features,
        total_faces,
        classified_faces,
    })
}

fn count_kind(features: &[CamFeature], kind: FeatureKind) -> usize {
    features.iter().filter(|f| f.kind == kind).count()
}

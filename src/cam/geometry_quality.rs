//! Operation-specific geometry reliability (Phase 7.1).
//!
//! `geometry_uncertain` is not a blanket CAM ban — each operation states which
//! properties it needs. Missing / unreliable required data → no auto planning.

use crate::cam::feature::{CamFeature, FeatureKind};
use crate::cam::operations::OperationKind;
use crate::cam::strategy::{StrategyDecision, StrategyVerdict};

/// How reliable a feature's geometry is for a concrete operation.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum GeometryReliability {
    /// Required properties are present and trusted.
    Reliable,
    /// Usable with caveats (auto create still allowed as Limited).
    Limited { reasons: Vec<String> },
    /// Required properties missing or marked uncertain — block auto create.
    Uncertain { reasons: Vec<String> },
}

impl GeometryReliability {
    #[cfg(test)]
    pub fn reasons(&self) -> &[String] {
        match self {
            Self::Reliable => &[],
            Self::Limited { reasons } | Self::Uncertain { reasons } => reasons,
        }
    }

    #[cfg(test)]
    pub fn blocks_auto(&self) -> bool {
        matches!(self, Self::Uncertain { .. })
    }
}

/// Evaluate whether `feature` has the geometry `kind` needs.
pub fn evaluate_geometry_for_operation(
    feature: &CamFeature,
    kind: OperationKind,
) -> GeometryReliability {
    let mut limited = Vec::new();
    let mut uncertain = Vec::new();

    match kind {
        OperationKind::FaceMilling
        | OperationKind::StockClearing
        | OperationKind::AdaptiveClearing => {
            eval_facing_geometry(feature, kind, &mut limited, &mut uncertain);
        }
        OperationKind::PocketMilling => {
            eval_pocket_geometry(feature, &mut limited, &mut uncertain);
        }
        OperationKind::ContourMilling => {
            eval_contour_geometry(feature, &mut limited, &mut uncertain);
        }
        OperationKind::SlotMilling => {
            eval_slot_geometry(feature, &mut limited, &mut uncertain);
        }
        OperationKind::Drilling => {
            eval_drill_geometry(feature, &mut limited, &mut uncertain);
        }
        OperationKind::ThreeDFinishing => {
            // B-Rep finishing: require boundary or face set; no AABB substitute.
            if feature.face_ids.is_empty() && feature.boundary_polyline.len() < 3 {
                uncertain.push("3D-Schlichten ohne Flächen/Wire — B-Rep-Anbindung unsicher".into());
            }
        }
        OperationKind::ThreadMilling => {
            if feature.dimensions.primary <= 0.0 {
                uncertain.push("Gewinde ohne Bohrungs-/Zapfen-Ø — keine Bahn".into());
            }
        }
        OperationKind::Engraving => {
            if feature.inner_boundary_polylines.iter().all(|r| r.len() < 4) {
                uncertain.push("Gravur ohne Strichumriss — keine Bahn".into());
            }
        }
        OperationKind::Chamfering => {
            let need = if feature.chamfer.is_some_and(|g| g.open) { 2 } else { 3 };
            if feature.boundary_polyline.len() < need || feature.chamfer.is_none() {
                uncertain.push("Fase ohne Kantenkette / Seite — keine Bahn".into());
            }
        }
    }

    if !uncertain.is_empty() {
        GeometryReliability::Uncertain { reasons: uncertain }
    } else if !limited.is_empty() {
        GeometryReliability::Limited { reasons: limited }
    } else {
        GeometryReliability::Reliable
    }
}

/// Merge operation-specific geometry checks into a strategy decision.
pub fn apply_geometry_quality(feature: &CamFeature, kind: OperationKind, d: &mut StrategyDecision) {
    match evaluate_geometry_for_operation(feature, kind) {
        GeometryReliability::Reliable => {}
        GeometryReliability::Limited { reasons } => {
            for r in reasons {
                d.push(StrategyVerdict::Limited, r);
            }
        }
        GeometryReliability::Uncertain { reasons } => {
            for r in &reasons {
                d.push(StrategyVerdict::InsufficientlyChecked, r);
            }
            if reasons.is_empty() {
                d.push(
                    StrategyVerdict::InsufficientlyChecked,
                    "Geometrie für diese Operation nicht ausreichend geprüft",
                );
            }
        }
    }
}

/// Pocket with no outer wire. `Ok` only for explicit user sizes with no import source.
pub fn pocket_without_wire_status(feature: &CamFeature) -> Result<(), &'static str> {
    use crate::cam::feature::{DimensionOrigin, explicit_dims_plausible};

    if feature.imported_dimension_origin == DimensionOrigin::AabbEstimate {
        return Err("Tasche ohne Wire: unzuverlässige AABB-Ersatzgeometrie — Auto-Plan gesperrt");
    }
    if feature.imported_dimension_origin != DimensionOrigin::Unknown {
        return Err("Tasche ohne Wire: Importdaten vorhanden — automatische Planung gesperrt");
    }
    if feature.geometry_uncertain {
        return Err("Tasche ohne Wire: geometry_uncertain widerspricht einer Planung aus Maßen");
    }
    if feature.dimension_origin != DimensionOrigin::ExplicitUser {
        return Err("Tasche ohne Wire: Herkunft der Maße nicht eindeutig — Auto-Plan gesperrt");
    }
    if !explicit_dims_plausible(
        feature.dimensions.primary,
        feature.dimensions.secondary,
        feature.dimensions.depth,
    ) {
        return Err("Tasche ohne Wire: Maße unvollständig oder unplausibel");
    }
    Ok(())
}

fn has_usable_boundary(feature: &CamFeature) -> bool {
    feature.boundary_polyline.len() >= 3
}

fn has_positive_lateral_dims(feature: &CamFeature) -> bool {
    feature.dimensions.primary > 1e-9 && feature.dimensions.secondary > 1e-9
}

fn eval_facing_geometry(
    feature: &CamFeature,
    kind: OperationKind,
    limited: &mut Vec<String>,
    uncertain: &mut Vec<String>,
) {
    if feature.kind != FeatureKind::PlanarFace {
        // Stock/adaptive may also run on pockets — defer kind check to strategy.
        if !matches!(
            feature.kind,
            FeatureKind::PlanarFace | FeatureKind::Pocket | FeatureKind::Contour
        ) {
            return;
        }
    }
    if feature.orientation.length_squared() < 1e-12 {
        uncertain.push(format!("{}: Feature-Normale fehlt", kind.label()));
    }
    if !has_usable_boundary(feature)
        && feature.bounds.is_none()
        && !has_positive_lateral_dims(feature)
    {
        uncertain.push(format!(
            "{}: weder Kontur noch Abmessungen/Bounds zuverlässig",
            kind.label()
        ));
    } else if feature.geometry_uncertain && !has_usable_boundary(feature) {
        // Uncertain dims without wire — do not invent path region from AABB alone.
        uncertain.push(format!(
            "{}: geometry_uncertain ohne zuverlässige Wire-Kontur",
            kind.label()
        ));
    } else if feature.geometry_uncertain {
        limited.push(format!(
            "{}: Geometrie teilweise unsicher — Kontur vorhanden, Maße prüfen",
            kind.label()
        ));
    }
}

fn eval_pocket_geometry(
    feature: &CamFeature,
    limited: &mut Vec<String>,
    uncertain: &mut Vec<String>,
) {
    if feature.kind != FeatureKind::Pocket {
        return;
    }
    if feature.dimensions.depth <= 1e-9 {
        uncertain.push("Taschenfräsen: Tiefe fehlt oder unzuverlässig".into());
    }
    if !has_usable_boundary(feature) {
        // Phase 7.1 exception, tightened in Phase 8: a missing wire is Limited
        // only when the user typed complete, plausible sizes and recognition
        // did not leave an AABB substitute or any other import measurement.
        match pocket_without_wire_status(feature) {
            Ok(()) => {
                limited.push("Taschenfräsen: keine Wire-Kontur — explizite Maße, Limited".into())
            }
            Err(msg) => uncertain.push(msg.to_string()),
        }
    } else if feature.geometry_uncertain {
        uncertain.push(
            "Taschenfräsen: geometry_uncertain — Kontur/Maße nicht für Auto-Plan freigegeben"
                .into(),
        );
    }
}

fn eval_contour_geometry(
    feature: &CamFeature,
    limited: &mut Vec<String>,
    uncertain: &mut Vec<String>,
) {
    // A cylindrical boss has its exact circle.
    if !has_usable_boundary(feature) && feature.boss_outline().is_none() {
        if feature.geometry_uncertain || !has_positive_lateral_dims(feature) {
            uncertain.push("Konturfräsen: keine zuverlässige Außenkontur".into());
        } else {
            limited.push("Konturfräsen: Konturpolyline fehlt".into());
        }
    } else if feature.geometry_uncertain {
        uncertain.push("Konturfräsen: geometry_uncertain — Auto-Plan gesperrt".into());
    }
    // M38: a contour carried by a flat recessed face (floor outline) has its
    // material OUTSIDE the loop (the recess walls). The contour strategy offsets
    // outward only — it would cut into those walls. No automatic strategy.
    if is_inner_floor_contour(feature) {
        uncertain.push(
            "Innenkontur (Bodenumriss einer Vertiefung): Material liegt außen — Konturfräsen versetzt nur nach außen; keine automatische Strategie".into(),
        );
    }
}

/// M38 — contour whose carrier is a flat face (bounds without extent along the
/// contour normal): the outline of a recess floor, i.e. an inner contour.
pub fn is_inner_floor_contour(feature: &CamFeature) -> bool {
    if feature.kind != FeatureKind::Contour {
        return false;
    }
    let n = feature.orientation.normalize_or_zero();
    let Some(b) = feature.bounds.as_ref() else {
        return false;
    };
    if n.length_squared() < 1e-12 {
        return false;
    }
    let mut lo = f64::INFINITY;
    let mut hi = f64::NEG_INFINITY;
    for &x in &[b.min.x, b.max.x] {
        for &y in &[b.min.y, b.max.y] {
            for &z in &[b.min.z, b.max.z] {
                let h = glam::DVec3::new(x, y, z).dot(n);
                lo = lo.min(h);
                hi = hi.max(h);
            }
        }
    }
    hi - lo < 1e-3
}

fn eval_slot_geometry(
    feature: &CamFeature,
    limited: &mut Vec<String>,
    uncertain: &mut Vec<String>,
) {
    if feature.kind != FeatureKind::Slot {
        return;
    }
    if feature.dimensions.depth <= 1e-9 {
        uncertain.push("Nutfräsen: Tiefe fehlt".into());
    }
    if !has_usable_boundary(feature) {
        if feature.geometry_uncertain || !has_positive_lateral_dims(feature) {
            uncertain.push("Nutfräsen: Kontur fehlt — keine AABB-Ersatzkontur".into());
        } else {
            limited.push("Nutfräsen: keine Wire-Kontur".into());
        }
    } else if feature.geometry_uncertain {
        uncertain.push("Nutfräsen: geometry_uncertain — Auto-Plan gesperrt".into());
    }
}

fn eval_drill_geometry(
    feature: &CamFeature,
    limited: &mut Vec<String>,
    uncertain: &mut Vec<String>,
) {
    if feature.kind != FeatureKind::Hole {
        return;
    }
    if feature.dimensions.primary <= 1e-9 {
        uncertain.push("Bohren: Durchmesser fehlt — kein AABB-Fallback".into());
    }
    // Only conical countersinks require a taper angle — not plain stepped holes.
    let is_countersink = feature.taper_angle_deg.is_some() || feature.name.contains("Senkung");
    // M32: cylindrical counterbore (B-Rep: coaxial cylinders, no cone) — a cone
    // angle does not apply. Still blocked: no flat-bottom counterbore strategy.
    let counterbore = crate::cam::finding_classification::Counterbore::from_feature(feature);
    if let Some(cb) = counterbore {
        uncertain.push(format!(
            "{}: zylindrische Senkstufe (B-Rep ohne Kegelfläche — kein Kegelwinkel erforderlich); \
             Senkstufe mit Planboden: keine automatische Strategie (Flachsenker/Zirkularfräsen)",
            cb.label_de()
        ));
        if feature.geometry_uncertain {
            uncertain.push("Flachsenkung: geometry_uncertain — Auto-Plan gesperrt".into());
        }
    } else if is_countersink {
        if feature
            .taper_angle_deg
            .filter(|a| a.is_finite() && *a > 1e-3)
            .is_none()
        {
            uncertain
                .push("Senkung: Kegelwinkel fehlt — keine automatische Senkungsplanung".into());
        }
        if feature.dimensions.depth <= 1e-9 {
            uncertain.push("Senkung: Kegeltiefe fehlt".into());
        }
        if feature.geometry_uncertain {
            uncertain.push("Senkung: geometry_uncertain — Auto-Plan gesperrt".into());
        }
    } else if feature.geometry_uncertain {
        // Plain hole with uncertain flag but known Ø from cylinder can still be Limited.
        if feature.dimensions.primary > 1e-9 {
            limited.push("Bohrung: geometry_uncertain — Ø vorhanden, übrige Maße prüfen".into());
        } else {
            uncertain.push("Bohrung: geometry_uncertain ohne Ø".into());
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cam::feature::CamFeature;
    use crate::scene::object_id::{BodyId, FaceId, FeatureId};
    use glam::{DVec3, dvec3};

    #[test]
    fn uncertain_pocket_without_contour_blocks_auto() {
        let mut f = CamFeature::pocket(
            FeatureId(1),
            "T",
            BodyId(1),
            FaceId(1),
            DVec3::ZERO,
            DVec3::Z,
            20.0,
            10.0,
            5.0,
            None,
            0.5,
        );
        f.geometry_uncertain = true;
        let r = evaluate_geometry_for_operation(&f, OperationKind::PocketMilling);
        assert!(r.blocks_auto(), "{r:?}");
    }

    #[test]
    fn reliable_circle_boundary_allows_facing_despite_unrelated_flag() {
        let mut f = CamFeature::planar_face(
            FeatureId(1),
            "P",
            BodyId(1),
            FaceId(1),
            DVec3::ZERO,
            DVec3::Z,
            100.0,
            None,
            0.9,
        );
        f.boundary_polyline = vec![
            dvec3(10.0, 0.0, 0.0),
            dvec3(0.0, 10.0, 0.0),
            dvec3(-10.0, 0.0, 0.0),
            dvec3(0.0, -10.0, 0.0),
            dvec3(10.0, 0.0, 0.0),
        ];
        f.geometry_uncertain = true; // e.g. secondary metadata unknown
        let r = evaluate_geometry_for_operation(&f, OperationKind::FaceMilling);
        assert!(
            matches!(r, GeometryReliability::Limited { .. }),
            "wire present → Limited not block: {r:?}"
        );
        assert!(!r.blocks_auto());
    }

    #[test]
    fn countersink_without_angle_blocks_drill_auto() {
        let mut f = CamFeature::hole(
            FeatureId(1),
            "Senkung Ø14",
            BodyId(1),
            FaceId(1),
            DVec3::ZERO,
            DVec3::Z,
            14.0,
            3.0,
            None,
            crate::cam::feature::HoleKind::Blind,
            0.7,
        );
        f.taper_angle_deg = None;
        let r = evaluate_geometry_for_operation(&f, OperationKind::Drilling);
        assert!(r.blocks_auto(), "{r:?}");
        assert!(r.reasons().iter().any(|s| s.contains("Kegelwinkel")));
    }
}

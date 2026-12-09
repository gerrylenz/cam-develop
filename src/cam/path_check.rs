//! Offline collision scan along a whole toolpath (Phase 25).
//!
//! Samples poses by arc-length progress and runs the same heuristics as live
//! playback — useful for rapid-only test paths without waiting for Play.

use crate::cam::collision::{CollisionHit, CollisionKind, check_tip_full_with_tool_ex};
use crate::cam::heightfield::{HeightField, RemovalProfile};
use crate::cam::playback::sample_at_progress;
use crate::cam::stock::StockBox;
use crate::cam::toolpath::Toolpath;
use crate::geometry::bounding_box::Aabb;
use glam::DVec3;

#[derive(Debug, Clone)]
pub struct PathCollisionEvent {
    /// Arc-length progress \[0, 1\] of the sample.
    pub progress: f64,
    pub kind: CollisionKind,
    pub holder_involved: bool,
    pub position: DVec3,
    /// Segment index from the sampled pose (authoritative; Phase 14.25).
    pub segment_index: Option<usize>,
}

#[derive(Debug, Clone, Default)]
pub struct PathCollisionReport {
    pub samples: usize,
    /// Collapsed runs of consecutive identical hit kinds.
    pub hits: Vec<PathCollisionEvent>,
    /// Stretches where the tool centre feeds beside the stock (overrun, entry
    /// from outside, outer contour): normal, no collision.
    pub beside_stock: usize,
}

impl PathCollisionReport {
    /// Moves the „beside the stock“ events out of the collision hits.
    pub fn separate_overrun(&mut self) {
        let before = self.hits.len();
        self.hits
            .retain(|h| h.kind != CollisionKind::FeedOutsideStockXy);
        self.beside_stock += before - self.hits.len();
    }

    /// Neutral note on overrun, if any.
    pub fn overrun_note(&self) -> Option<String> {
        (self.beside_stock > 0).then(|| {
            t!("path_check.beside_stock", n = self.beside_stock)
        })
    }

    pub fn summary(&self) -> String {
        if self.hits.is_empty() {
            t!("path_check.clear", n = self.samples)
        } else {
            let first = &self.hits[0];
            t!(
                "path_check.hits",
                n = self.hits.len(),
                pct = format!("{:.0}", first.progress * 100.0),
                kind = first.kind.label()
            )
        }
    }

    /// Human-readable report (Phase 29).
    pub fn to_text(&self, path_name: &str) -> String {
        let mut out = String::new();
        out.push_str(t!("path_check.report_title"));
        out.push('\n');
        out.push_str(&t!("path_check.report_path", name = path_name));
        out.push('\n');
        out.push_str(&t!("path_check.report_samples", n = self.samples));
        out.push('\n');
        out.push_str(&t!("path_check.report_hits", n = self.hits.len()));
        out.push('\n');
        out.push_str(&format!("{}\n\n", self.summary()));
        if self.hits.is_empty() {
            out.push_str(t!("path_check.report_none"));
            out.push('\n');
            if let Some(n) = self.overrun_note() {
                out.push_str(&format!("{n}\n"));
            }
            return out;
        }
        out.push_str(t!("path_check.report_header"));
        out.push('\n');
        for (i, hit) in self.hits.iter().enumerate() {
            out.push_str(&format!(
                "{}\t{:.2}\t{}\t{}\t{:.4}\t{:.4}\t{:.4}\n",
                i + 1,
                hit.progress * 100.0,
                hit.kind.label(),
                if hit.holder_involved { t!("path_check.report_yes") } else { t!("path_check.report_no") },
                hit.position.x,
                hit.position.y,
                hit.position.z,
            ));
        }
        out
    }

    /// CSV report (Phase 29).
    pub fn to_csv(&self) -> String {
        let mut out = String::from("index,progress_pct,kind,holder,x,y,z\n");
        for (i, hit) in self.hits.iter().enumerate() {
            out.push_str(&format!(
                "{},{:.4},{},{},{:.6},{:.6},{:.6}\n",
                i + 1,
                hit.progress * 100.0,
                hit.kind.label().replace(',', ";"),
                if hit.holder_involved { 1 } else { 0 },
                hit.position.x,
                hit.position.y,
                hit.position.z,
            ));
        }
        out
    }
}

pub fn save_collision_report(
    path: &std::path::Path,
    report: &PathCollisionReport,
    path_name: &str,
) -> Result<(), std::io::Error> {
    let text = if path
        .extension()
        .and_then(|e| e.to_str())
        .is_some_and(|e| e.eq_ignore_ascii_case("csv"))
    {
        report.to_csv()
    } else {
        report.to_text(path_name)
    };
    std::fs::write(path, text)
}

/// Scan `path` with a fixed sample count (clamped 16…512).
/// Removal of the scanned path itself: with it the field passed to the scan
/// is the material *before* the path, and every feed is carved before the
/// samples after it — each sample meets the material of its own moment (a
/// retract out of a pocket is not a rapid into the material the pocket held).
#[derive(Debug, Clone, Copy)]
pub struct ScanCarve {
    pub radius: f64,
    pub step: f64,
    pub profile: RemovalProfile,
    pub axis: Option<DVec3>,
}

pub fn scan_toolpath_collisions<F: crate::cam::collision::Obstacle>(
    path: &Toolpath,
    stock: Option<&StockBox>,
    field: Option<&HeightField>,
    table: Option<&Aabb>,
    fixtures: &[F],
    flute_radius: f64,
    flute_length: f64,
    holder: &[crate::cam::collision::HolderStep],
    safe_z: Option<crate::cam::collision::heuristics::SafeZ>,
    work_envelope: Option<&Aabb>,
    sample_count: usize,
) -> PathCollisionReport {
    scan_toolpath_collisions_carved(
        path,
        stock,
        field,
        table,
        fixtures,
        flute_radius,
        flute_length,
        holder,
        safe_z,
        work_envelope,
        sample_count,
        None,
        None,
    )
}

#[allow(clippy::too_many_arguments)]
pub fn scan_toolpath_collisions_carved<F: crate::cam::collision::Obstacle>(
    path: &Toolpath,
    stock: Option<&StockBox>,
    field: Option<&HeightField>,
    table: Option<&Aabb>,
    fixtures: &[F],
    flute_radius: f64,
    flute_length: f64,
    holder: &[crate::cam::collision::HolderStep],
    safe_z: Option<crate::cam::collision::heuristics::SafeZ>,
    work_envelope: Option<&Aabb>,
    sample_count: usize,
    carve: Option<ScanCarve>,
    tool_axis: Option<DVec3>,
) -> PathCollisionReport {
    let n = sample_count.clamp(16, 512);
    // Material at the moment of each sample (see `ScanCarve`).
    let mut live: Option<HeightField> = carve.and(field.cloned());
    let mut carved = 0usize;
    if path.points.is_empty() {
        return PathCollisionReport::default();
    }

    let mut hits = Vec::new();
    let mut last_kind = None::<CollisionKind>;

    for i in 0..n {
        let progress = if n <= 1 {
            0.0
        } else {
            i as f64 / (n - 1) as f64
        };
        let Some(mut pose) = sample_at_progress(path, progress) else {
            continue;
        };
        // The path lies in the part frame: in a turned setup the tool comes
        // along the setup's approach there, not along +Z.
        if let Some(a) = tool_axis.and_then(|a| a.try_normalize()) {
            pose.axis = a;
        }
        let travel = path.segment_travel(pose.segment_index);
        // Carve every move before this sample's segment (feeds only remove).
        if let (Some(hf), Some(c)) = (live.as_mut(), carve) {
            let upto = pose.segment_index.min(path.points.len());
            if upto > carved + 1 {
                let sub = Toolpath::new(path.id, "", path.points[carved..upto].to_vec());
                hf.apply_toolpath_append_with_profile_ex(&sub, 1.0, c.radius, c.step, c.profile, c.axis);
                carved = upto - 1;
            }
        }
        let hit = check_tip_full_with_tool_ex(
            &pose,
            stock,
            live.as_ref().or(field),
            table,
            fixtures,
            flute_radius,
            flute_length,
            holder,
            safe_z,
            travel,
            work_envelope,
        );
        match hit {
            Some(CollisionHit {
                kind,
                holder_involved,
                ..
            }) => {
                if last_kind != Some(kind) {
                    hits.push(PathCollisionEvent {
                        progress,
                        kind,
                        holder_involved,
                        position: pose.position,
                        segment_index: Some(pose.segment_index),
                    });
                    last_kind = Some(kind);
                }
            }
            None => last_kind = None,
        }
    }

    PathCollisionReport {
        samples: n,
        hits,
        beside_stock: 0,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cam::stock::StockBox;
    use crate::cam::toolpath::{MotionType, Toolpath, ToolpathPoint};
    use crate::scene::object_id::ToolpathId;
    use glam::dvec3;

    #[test]
    fn detects_rapid_through_fixture() {
        let path = Toolpath::new(
            ToolpathId(1),
            "probe",
            vec![
                ToolpathPoint::xyz(dvec3(0.0, 0.0, 20.0), MotionType::Rapid),
                ToolpathPoint::xyz(dvec3(0.0, 0.0, 1.0), MotionType::Rapid),
                ToolpathPoint::xyz(dvec3(0.0, 0.0, 20.0), MotionType::Rapid),
            ],
        );
        let fixture = Aabb {
            min: dvec3(-5.0, -5.0, 0.0),
            max: dvec3(5.0, 5.0, 5.0),
        };
        let report = scan_toolpath_collisions(
            &path,
            None,
            None,
            None,
            &[fixture],
            2.0,
            10.0,
            &[],
            None,
            None,
            64,
        );
        assert!(!report.hits.is_empty());
        assert!(matches!(
            report.hits[0].kind,
            CollisionKind::TipInFixture | CollisionKind::HolderInFixture
        ));
    }

    #[test]
    fn retract_out_of_its_own_cut_is_no_rapid_into_material() {
        let stock = StockBox::from_aabb(
            Aabb { min: dvec3(0.0, 0.0, 0.0), max: dvec3(40.0, 40.0, 10.0) },
            0.0,
        );
        let field = HeightField::from_stock(&stock, 80);
        // A slot from outside to the middle at Z 5, a rapid back along it,
        // then straight up.
        let path = Toolpath::new(
            ToolpathId(1),
            "slot",
            vec![
                ToolpathPoint::xyz(dvec3(20.0, -10.0, 5.0), MotionType::Rapid),
                ToolpathPoint::xyz(dvec3(20.0, 20.0, 5.0), MotionType::Feed),
                ToolpathPoint::xyz(dvec3(20.0, 8.0, 5.0), MotionType::Rapid),
                ToolpathPoint::xyz(dvec3(20.0, 8.0, 30.0), MotionType::Rapid),
            ],
        );
        let scan = |carve: Option<ScanCarve>| {
            scan_toolpath_collisions_carved(
                &path, Some(&stock), Some(&field), None, &[] as &[crate::geometry::bounding_box::Aabb], 3.0, 20.0, &[], None, None, 512, carve, None,
            )
            .hits
            .iter()
            .any(|h| h.kind == CollisionKind::RapidGougeSurface)
        };
        // Against the uncut field the rapid back looks like one into material …
        assert!(scan(None));
        // … the slot it runs in is cut by the path itself first.
        assert!(!scan(Some(ScanCarve { radius: 3.0, step: 0.5, profile: RemovalProfile::FlatEnd, axis: None })));
        // A rapid into material the path did not cut is still found.
        let mut bad = path.clone();
        bad.points.push(ToolpathPoint::xyz(dvec3(35.0, 35.0, 30.0), MotionType::Rapid));
        bad.points.push(ToolpathPoint::xyz(dvec3(35.0, 35.0, 2.0), MotionType::Rapid));
        let hit = scan_toolpath_collisions_carved(
            &bad, Some(&stock), Some(&field), None, &[] as &[crate::geometry::bounding_box::Aabb], 3.0, 20.0, &[], None, None, 512,
            Some(ScanCarve { radius: 3.0, step: 0.5, profile: RemovalProfile::FlatEnd, axis: None }),
            None,
        );
        assert!(hit.hits.iter().any(|h| h.kind == CollisionKind::RapidGougeSurface));
    }

    #[test]
    fn clear_path_above_stock() {
        let stock = StockBox::from_aabb(
            Aabb {
                min: dvec3(0.0, 0.0, 0.0),
                max: dvec3(20.0, 20.0, 10.0),
            },
            0.0,
        );
        let path = Toolpath::new(
            ToolpathId(1),
            "air",
            vec![
                ToolpathPoint::xyz(dvec3(5.0, 5.0, 30.0), MotionType::Rapid),
                ToolpathPoint::xyz(dvec3(15.0, 15.0, 30.0), MotionType::Rapid),
            ],
        );
        let report = scan_toolpath_collisions(
            &path,
            Some(&stock),
            None,
            None,
            &[] as &[crate::geometry::bounding_box::Aabb],
            5.0,
            20.0,
            &[],
            None,
            None,
            32,
        );
        assert!(report.hits.is_empty(), "{:?}", report.hits);
    }

    #[test]
    fn report_text_and_csv_roundtrip_shape() {
        let report = PathCollisionReport {
            samples: 32,
            beside_stock: 0,
            hits: vec![PathCollisionEvent {
                progress: 0.25,
                kind: CollisionKind::RapidBelowClearance,
                holder_involved: false,
                position: dvec3(1.0, 2.0, 3.0),
                segment_index: Some(0),
            }],
        };
        let text = report.to_text("demo");
        assert!(text.contains("Rapid unter Sicherheitsebene"));
        assert!(text.contains("25.00"));
        let csv = report.to_csv();
        assert!(csv.lines().count() >= 2);
        assert!(csv.contains("1.000000"));
        assert!(csv.contains("25"));
    }
}

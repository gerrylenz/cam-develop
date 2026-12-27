//! „Oberfläche messen“: the figures of [`crate::cam::surface_measure`] for
//! the surfaces the 3D finishing went over, at the playback position.

use super::*;
use crate::cam::operations::OperationKind;
use crate::cam::surface_measure::{self as sm, SurfaceFigures};

/// One measurement.
#[derive(Debug, Clone)]
pub struct SurfaceReport {
    /// Per surface its name and figures; `None`: it cannot be measured from
    /// the simulation's rays.
    pub rows: Vec<(String, Option<SurfaceFigures>)>,
    /// The operation the material was measured after, and how far into it.
    pub after: String,
    pub progress: f64,
    /// Distance of the rays [mm].
    pub ray_mm: f64,
}

/// The last measurement and the one before it, to compare two ways of
/// milling.
#[derive(Debug, Default)]
pub struct SurfaceMeasure {
    pub open: bool,
    pub now: Option<SurfaceReport>,
    pub before: Option<SurfaceReport>,
    /// The material has changed since `now`.
    pub stale: bool,
}

impl SurfaceMeasure {
    fn take(&mut self, r: SurfaceReport) {
        // Measured twice on the same material: no comparison.
        if std::mem::take(&mut self.stale) && self.now.is_some() {
            self.before = self.now.take();
        }
        self.now = Some(r);
    }
}

impl CamSession {
    /// Measure the finished surfaces at the playback position (up to there
    /// in the order played). Without a 3D finishing: the whole part from
    /// above.
    pub fn measure_surface(&mut self, scene: &mut Scene, engine: &crate::cam::CamEngine) -> Result<(), String> {
        self.settle_rest(scene);
        if self.playback.playing || self.rest_material_stale || self.pending_seek_progress.is_some() {
            return Err(t!("session.surface_wait").into());
        }
        let report = self.surface_report(scene, engine)?;
        self.surface.take(report);
        Ok(())
    }

    fn surface_report(&mut self, scene: &Scene, engine: &crate::cam::CamEngine) -> Result<SurfaceReport, String> {
        let active = self.active_toolpath.ok_or_else(|| t!("session.surface_no_path").to_string())?;
        let op_of = |t: ToolpathId| engine.operations.iter().find(|o| o.toolpath_id == Some(t));
        let after = op_of(active).map(|o| o.name.clone()).or_else(|| self.toolpaths.get(&active).map(|t| t.name.clone())).unwrap_or_default();
        let progress = self.playback.progress.clamp(0.0, 1.0);
        let parts = compare_parts(scene, &self.part_compare);
        if parts.is_empty() {
            return Err(t!("session.surface_no_part").into());
        }
        let (ids, _) = self.rest_paths();
        // Round the rotary axis: the mantle, as far as the paths went.
        if let (Some((axis, _)), Some(v)) = (self.radial_paths(), self.radial.as_ref()) {
            let tris = compare_triangles(scene, &parts);
            let part = match (&v.part, &v.shown_part) {
                (Some((_, p)), Some(_)) => p.clone(),
                _ => std::sync::Arc::new(crate::cam::rest_radial::RadialPart::from_triangles(&tris, &v.rest.grid)),
            };
            let along = ids
                .iter()
                .filter_map(|t| self.toolpaths.get(t))
                .flat_map(|t| &t.points)
                .filter(|p| p.motion == crate::cam::toolpath::MotionType::Feed)
                .map(|p| (p.position - axis.point).dot(axis.dir))
                .fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), u| (a.min(u), b.max(u)));
            let out = |p: DVec3| {
                let d = p - axis.point;
                (d - axis.dir * d.dot(axis.dir)).normalize_or_zero()
            };
            let reached: Vec<_> = tris.into_iter().filter(|t| (along.0..=along.1).contains(&((t[0] + t[1] + t[2]) / 3.0 - axis.point).dot(axis.dir))).collect();
            let f = SurfaceFigures::of(v.rest.samples(&part, along), sm::steep_area(&reached, out));
            return Ok(SurfaceReport { rows: vec![(t!("session.surface_mantle").into(), f)], after, progress, ray_mm: v.rest.grid.du });
        }
        // What was finished in 3D, each surface once per side it was milled
        // from.
        let mut wanted: Vec<(crate::scene::object_id::FeatureId, f64)> = Vec::new();
        for t in &ids {
            let Some(op) = op_of(*t).filter(|o| o.kind == OperationKind::ThreeDFinishing) else { continue };
            let up = self.toolpath_frames.get(t).map_or(1.0, |f| f.z.normalize_or_zero().z);
            let side = if up.abs() < sm::STEEP_COS { 0.0 } else { up.signum() };
            if !wanted.contains(&(op.feature_id, side)) {
                wanted.push((op.feature_id, side));
            }
        }
        let rest = self.rest3d.as_ref().ok_or_else(|| t!("session.no_rest_volume_seek").to_string())?;
        let part = rest_part_dexels(rest, scene, &mut self.part_dexels, &self.part_compare).ok_or_else(|| t!("session.surface_no_part").to_string())?;
        let mut rows = Vec::new();
        for (id, side) in wanted {
            let Some(feat) = engine.feature(id) else { continue };
            let figures = if side == 0.0 { None } else { sm::measure(rest, &part, &self.feature_triangles(scene, feat), side < 0.0) };
            rows.push((feat.name.clone(), figures));
        }
        if rows.is_empty() {
            rows.push((t!("session.surface_whole").into(), sm::measure(rest, &part, &compare_triangles(scene, &parts), false)));
        }
        let (dx, dy) = rest.dexel_cell_size();
        Ok(SurfaceReport { rows, after, progress, ray_mm: dx.max(dy) })
    }

    /// The faces of `feat` where its body stands: of a relief, and of a
    /// feature that does not name its faces, the whole body.
    fn feature_triangles(&self, scene: &Scene, feat: &crate::cam::feature::CamFeature) -> Vec<[DVec3; 3]> {
        let Ok(Some(mesh)) = self.part_compare.mesh(feat.body_id) else { return Vec::new() };
        let faces = feat.face_locals().filter(|_| !self.part_compare.reliefs.contains_key(&feat.body_id));
        let mut out = Vec::new();
        for o in scene.objects.iter().filter(|o| o.is_finished_body() && o.cad_body_id == Some(feat.body_id)) {
            let world = scene.world_matrix(o.id).unwrap_or(glam::DMat4::IDENTITY);
            match &faces {
                Some(f) => out.extend(f.iter().flat_map(|k| mesh.face_triangles(*k as usize)).map(|t| t.map(|p| world.transform_point3(p)))),
                None => out.extend(mesh.triangles(world)),
            }
        }
        out
    }
}

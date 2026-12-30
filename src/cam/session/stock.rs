//! The stock: made from the selection, an AABB or the spec, the plate under it and what reaches its underside.

use super::*;

impl CamSession {
    /// Mark a CAD object as workpiece (material) — does not create the stock box.
    pub fn mark_as_workpiece(scene: &mut Scene, id: CadObjectId) -> Result<(), SceneError> {
        {
            let obj = scene.get_mut(id).ok_or(SceneError::Missing(id))?;
            obj.kind = ObjectKind::Workpiece;
        }
        if scene.get(id).is_some_and(|o| o.is_part()) {
            scene.set_material(id, Scene::default_material_for(ObjectKind::Workpiece))?;
        }
        Ok(())
    }

    pub(super) fn is_stock_source_kind(kind: ObjectKind) -> bool {
        matches!(
            kind,
            ObjectKind::Solid
                | ObjectKind::Part
                | ObjectKind::Workpiece
                | ObjectKind::FinishedPart
                | ObjectKind::Assembly
                | ObjectKind::Other
        )
    }

    pub fn union_cad_aabb(scene: &Scene, ids: &[CadObjectId]) -> Option<Aabb> {
        let mut any = false;
        let mut min = glam::DVec3::splat(f64::INFINITY);
        let mut max = glam::DVec3::splat(f64::NEG_INFINITY);
        for &id in ids {
            let Some(obj) = scene.get(id) else {
                continue;
            };
            if !Self::is_stock_source_kind(obj.kind) {
                continue;
            }
            let Some(bb) = obj.bounding_box else {
                continue;
            };
            let world = scene.world_matrix(id).unwrap_or(glam::DMat4::IDENTITY);
            let wbb = transform_aabb_corners(bb, world);
            min = min.min(wbb.min);
            max = max.max(wbb.max);
            any = true;
        }
        any.then_some(Aabb { min, max })
    }

    /// Create stock from the current selection.
    ///
    /// **Preferred:** closed workpiece body meshes → [`StockShape::Occupancy`].
    /// **Fallback:** world AABB envelope → [`StockShape::Aabb`] (reason in
    /// [`Self::stock_aabb_fallback_reason`]).
    pub fn set_stock_from_selection(
        &mut self,
        scene: &mut Scene,
        margin: f64,
    ) -> Result<CadObjectId, String> {
        let selected = scene.selection.clone();
        if selected.is_empty() {
            return Err(t!("session.no_selection").into());
        }
        let mut ids = Vec::new();
        for &id in &selected {
            ids.push(id);
            ids.extend(crate::scene::descendants(scene, id));
        }
        // Of the bodies: those that are the raw stock when there are any, else
        // the part — never a fixture or a reference.
        let role = |id: &CadObjectId| scene.get(*id).filter(|o| o.cad_body_id.is_some()).and_then(|o| o.body_role());
        let raw = ids.iter().any(|id| role(id) == Some(BodyRole::Stock));
        let part = scene.part_object_ids();
        let mut ids: Vec<CadObjectId> = ids.into_iter().filter(|id| if raw { role(id) == Some(BodyRole::Stock) } else { part.contains(id) }).collect();
        ids.dedup();
        for id in selected.iter().filter(|id| ids.contains(id)) {
            let _ = Self::mark_as_workpiece(scene, *id);
        }
        let bb = Self::union_cad_aabb(scene, &ids).ok_or_else(|| {
            t!("session.selection_no_bbox").to_string()
        })?;
        let meshes = self.collect_workpiece_body_meshes_world(scene, &ids);
        let request = if self.stock_occupancy_max_cell_mm > 0.0 {
            OccupancyBuildRequest::MaxCellMm {
                max_cell_mm: self.stock_occupancy_max_cell_mm,
                max_cells_per_axis: self.stock_occupancy_resolution.clamp(8, 128),
            }
        } else {
            // Legacy: fixed isotropic grid from stock_occupancy_resolution.
            OccupancyBuildRequest::Fixed(self.stock_occupancy_resolution.clamp(4, 128))
        };
        match StockBox::try_from_world_meshes_ex(&meshes, margin, request) {
            Ok((stock, report)) => {
                self.stock_aabb_fallback_reason = None;
                self.last_occupancy_report = Some(report);
                // Align HF resolution with occupancy / max-cell target.
                self.sync_heightfield_resolution_from_stock(&stock);
                self.install_stock(scene, stock).map_err(|e| e.to_string())
            }
            Err(reject) => {
                self.stock_aabb_fallback_reason = Some(reject.label().into());
                self.last_occupancy_report = None;
                self.set_stock_from_aabb(scene, bb, margin)
                    .map_err(|e| e.to_string())
            }
        }
    }

    pub(super) fn note_parts(&mut self, scene: &Scene) {
        self.several_parts = scene.objects.iter().filter(|o| o.cad_body_id.is_some() && o.is_part()).count() > 1;
    }

    /// Cells per axis of the fields path generation and its checks work in:
    /// the display raster (Setup → Anzeige), but no cell wider than
    /// [`PLAN_FIELD_MAX_CELL_MM`] — a coarse display (16 cells, 14 mm on a
    /// 220 mm part) made the guard see material long milled away and reject
    /// paths (2026-12-23). Several parts: half of that.
    pub fn plan_field_resolution(&self) -> usize {
        let extent = self.stock.as_ref().map_or(0.0, |s| s.aabb.size().x.max(s.aabb.size().y));
        let (cell, most) = if self.several_parts { (SEVERAL_PARTS_MAX_CELL_MM, 256.0) } else { (PLAN_FIELD_MAX_CELL_MM, 128.0) };
        let fine = (extent / cell).ceil().clamp(0.0, most) as usize;
        self.heightfield_resolution.max(fine)
    }

    /// Derive `heightfield_resolution` from stock envelope and `heightfield_max_cell_mm`.
    pub fn sync_heightfield_resolution_from_stock(&mut self, stock: &StockBox) {
        if self.heightfield_max_cell_mm <= 0.0 {
            return;
        }
        let size = stock.aabb.size();
        let extent = size.x.max(size.y).max(1e-6);
        let want = (extent / self.heightfield_max_cell_mm).ceil() as usize;
        let cap = self.stock_occupancy_resolution.clamp(8, 128);
        self.heightfield_resolution = want.clamp(8, cap);
    }

    /// Body meshes (not face patches) in world coordinates for selected CAD
    /// ids; none when one of the bodies cannot be meshed (the stock is then
    /// the box of them all, not one without that body).
    pub fn collect_workpiece_body_meshes_world(
        &self,
        scene: &Scene,
        ids: &[CadObjectId],
    ) -> Vec<(Vec<glam::DVec3>, Vec<u32>)> {
        let mut out = Vec::new();
        for &id in ids {
            let Some(obj) = scene.get(id) else {
                continue;
            };
            if !Self::is_stock_source_kind(obj.kind) {
                continue;
            }
            let Some(mid) = obj.mesh_id else {
                continue;
            };
            let Some(mesh) = scene.render_meshes.get(&mid) else {
                continue;
            };
            // Face tessellations are open patches — unsuitable for volume occupancy.
            if mesh.cad_face_id.is_some() {
                continue;
            }
            let mesh = match self.body_mesh(scene, id) {
                Ok(Some(m)) => m,
                Ok(None) => continue,
                Err(_) => return Vec::new(),
            };
            if mesh.vertices.is_empty() || mesh.indices.len() < 12 {
                continue;
            }
            let world = scene.world_matrix(id).unwrap_or(glam::DMat4::IDENTITY);
            let verts: Vec<glam::DVec3> = mesh
                .vertices
                .iter()
                .map(|v| world.transform_point3(*v))
                .collect();
            out.push((verts, mesh.indices.clone()));
        }
        out
    }

    pub(super) fn install_stock(
        &mut self,
        scene: &mut Scene,
        stock: StockBox,
    ) -> Result<CadObjectId, SceneError> {
        // M59: the workpiece must lie inside the Rohteil — refuse otherwise
        // (nothing is installed, the previous Rohteil stays).
        let block_error = stock.blocks().and_then(|b| Self::part_outside_its_block(scene, b));
        if let Some(reason) = block_error.or_else(|| Self::stock_part_containment_error(scene, &stock.aabb)) {
            return Err(SceneError::Rejected(reason));
        }
        self.put_stock(scene, stock)
    }

    /// The stock with its object, table and rest material, unchecked.
    pub(super) fn put_stock(&mut self, scene: &mut Scene, stock: StockBox) -> Result<CadObjectId, SceneError> {
        if let Some(old) = self.stock_object.take() {
            let _ = scene.remove(old);
        }
        let scene_id = Self::alloc_scene_id(scene);
        let size = stock.size();
        let name = match stock.shape {
            crate::cam::stock::StockShape::Cylinder { radius, half_len, bore, .. } if bore > 0.0 => {
                t!("session.stock_name_tube", d = format!("{:.1}", 2.0 * radius), w = format!("{:.1}", radius - bore), l = format!("{:.1}", 2.0 * half_len))
            }
            crate::cam::stock::StockShape::Cylinder { radius, half_len, .. } => {
                t!("session.stock_name_round", d = format!("{:.1}", 2.0 * radius), l = format!("{:.1}", 2.0 * half_len))
            }
            _ => t!(
                "session.stock_name_box",
                x = format!("{:.1}", size.x),
                y = format!("{:.1}", size.y),
                z = format!("{:.1}", size.z),
                kind = match stock.blocks() {
                    Some(b) => t!("session.stock_blocks", n = b.len()),
                    None => stock.shape_kind_label().to_string(),
                }
            ),
        };
        scene.add(
            SceneObject::new(scene_id, name, ObjectKind::Stock)
                .with_bounds(Some(stock.aabb))
                .with_material(Scene::default_material_for(ObjectKind::Stock)),
        )?;
        self.stock = Some(stock);
        self.stock_object = Some(scene_id);
        let _ = scene.set_visible(scene_id, self.show_stock);
        self.sync_clearance_from_stock();
        self.sync_work_envelope();
        self.rebuild_heightfield(true);
        if self.show_remaining_mesh {
            let _ = self.push_remaining_mesh(scene);
        }
        // M59: (re)place the table so its top sits at the Rohteil underside.
        let _ = self.add_machine_table(scene);
        Ok(scene_id)
    }

    /// M59 — world AABB of the workpiece bodies in the scene (parts, solids,
    /// assemblies); `None` when the scene holds no workpiece.
    pub fn workpiece_world_aabb(scene: &Scene) -> Option<Aabb> {
        let ids: Vec<CadObjectId> = scene
            .part_object_ids()
            .into_iter()
            .filter(|id| scene.get(*id).is_some_and(|o| o.kind != ObjectKind::Other))
            .collect();
        Self::union_cad_aabb(scene, &ids)
    }

    /// M59 — reason why `stock` does not enclose the workpiece, per axis and
    /// side with the missing millimetres; `None` when it does (or no workpiece).
    pub fn stock_part_containment_error(scene: &Scene, stock: &Aabb) -> Option<String> {
        let part = Self::workpiece_world_aabb(scene)?;
        Self::missing_stock(&part, stock)
    }

    /// The same for raw blocks: every part inside its own one, and none
    /// without a block.
    fn part_outside_its_block(scene: &Scene, blocks: &[crate::cam::stock::StockBlock]) -> Option<String> {
        scene.part_body_ids().into_iter().find_map(|id| {
            let o = scene.get(id)?;
            let body = o.cad_body_id?;
            let why = match (blocks.iter().find(|b| b.bodies.contains(&body)), Self::union_cad_aabb(scene, &[id])) {
                (Some(b), Some(part)) => Self::missing_stock(&part, &b.stock.aabb)?,
                _ => t!("session.no_block_for_part").to_string(),
            };
            Some(format!("{}: {why}", o.name))
        })
    }

    fn missing_stock(part: &Aabb, stock: &Aabb) -> Option<String> {
        const TOL: f64 = 0.01;
        let mut miss = Vec::new();
        for (axis, i) in [("X", 0usize), ("Y", 1), ("Z", 2)] {
            let lo = stock.min[i] - part.min[i];
            if lo > TOL {
                miss.push(format!("{axis}− {lo:.2} mm"));
            }
            let hi = part.max[i] - stock.max[i];
            if hi > TOL {
                miss.push(format!("{axis}+ {hi:.2} mm"));
            }
        }
        (!miss.is_empty()).then(|| {
            t!("session.stock_rejected_part_outside", missing = miss.join(", "))
        })
    }

    /// World AABB union of the current selection (for zoom / multi UI).
    pub fn selection_world_aabb(scene: &Scene) -> Option<Aabb> {
        let mut any = false;
        let mut min = glam::DVec3::splat(f64::INFINITY);
        let mut max = glam::DVec3::splat(f64::NEG_INFINITY);
        for &id in &scene.selection {
            let Some(obj) = scene.get(id) else {
                continue;
            };
            let Some(bb) = obj.bounding_box else {
                continue;
            };
            let world = scene.world_matrix(id).unwrap_or(glam::DMat4::IDENTITY);
            let wbb = transform_aabb_corners(bb, world);
            min = min.min(wbb.min);
            max = max.max(wbb.max);
            any = true;
        }
        any.then_some(Aabb { min, max })
    }

    /// Create / replace stock as an explicit **AABB solid** (no mesh occupancy).
    ///
    /// Prefer [`Self::set_stock_from_selection`] when workpiece meshes are available.
    pub fn set_stock_from_aabb(
        &mut self,
        scene: &mut Scene,
        aabb: Aabb,
        margin: f64,
    ) -> Result<CadObjectId, SceneError> {
        // Explicit AABB path — only set fallback reason if not already explained
        // by a failed mesh attempt in `set_stock_from_selection`.
        if self.stock_aabb_fallback_reason.is_none() {
            self.stock_aabb_fallback_reason = Some(t!("session.stock_explicit_aabb").into());
        }
        let stock = StockBox::from_aabb(aabb, margin);
        self.install_stock(scene, stock)
    }

    /// World vertices of every workpiece mesh (bodies and face patches) —
    /// for the radius of a round stock.
    /// A body that cannot be meshed counts by the corners of its box.
    pub fn workpiece_vertices_world(&self, scene: &Scene) -> Vec<glam::DVec3> {
        let mut out = Vec::new();
        for obj in &scene.objects {
            out.extend(self.vertices_world_of(scene, obj.id));
        }
        out
    }

    fn vertices_world_of(&self, scene: &Scene, id: CadObjectId) -> Vec<glam::DVec3> {
        if !scene.get(id).is_some_and(|o| Self::is_stock_source_kind(o.kind)) {
            return Vec::new();
        }
        let mesh = match self.body_mesh(scene, id) {
            Ok(Some(m)) => m,
            Ok(None) => return Vec::new(),
            Err(_) => {
                return world_aabb_of(scene, id)
                    .iter()
                    .flat_map(|b| (0..8).map(|i| DVec3::new([b.min.x, b.max.x][i & 1], [b.min.y, b.max.y][i >> 1 & 1], [b.min.z, b.max.z][i >> 2])))
                    .collect();
            }
        };
        let world = scene.world_matrix(id).unwrap_or(glam::DMat4::IDENTITY);
        mesh.vertices.iter().map(|v| world.transform_point3(*v)).collect()
    }

    /// The parts that need a raw block each: the bodies a stock is made for,
    /// those whose outlines meet seen from above together (they lie in one
    /// another, no two blocks could hold them), in the order of the file.
    /// Parts that only lie close, one in the corner beside another, stay
    /// apart: blocks that do not fit there are refused, not made into one.
    /// With the box round each; `Err` names a body without one.
    pub fn stock_groups(&self, scene: &Scene) -> Result<Vec<(Vec<CadObjectId>, Aabb)>, String> {
        type Hulls = Vec<(Aabb, Vec<glam::DVec2>)>;
        let mut out: Vec<(Vec<CadObjectId>, Hulls)> = Vec::new();
        for id in scene.stock_source_ids() {
            let Some(o) = scene.get(id).filter(|o| o.cad_body_id.is_some()) else { continue };
            let bb = Self::union_cad_aabb(scene, &[id]).ok_or_else(|| format!("{}: {}", o.name, t!("session.selection_no_bbox")))?;
            let mut points: Vec<(f64, f64)> = self.vertices_world_of(scene, id).iter().map(|v| (v.x, v.y)).collect();
            if points.is_empty() {
                points = vec![(bb.min.x, bb.min.y), (bb.max.x, bb.min.y), (bb.max.x, bb.max.y), (bb.min.x, bb.max.y)];
            }
            let hull: Vec<glam::DVec2> = crate::geometry::polygon::convex_hull(&points).into_iter().map(glam::DVec2::from).collect();
            let meets = |(b, h): &(Aabb, Vec<glam::DVec2>)| {
                let over = bb.max.min(b.max) - bb.min.max(b.min);
                over.x > 1e-6 && over.y > 1e-6 && crate::cad::arrange::hull_distance(&hull, h) <= 0.0
            };
            // It may join several that were apart.
            let (joins, rest): (Vec<_>, Vec<_>) = out.into_iter().partition(|(_, of)| of.iter().any(meets));
            out = rest;
            let (mut ids, mut of) = (vec![id], vec![(bb, hull)]);
            for (more, h) in joins {
                ids.extend(more);
                of.extend(h);
            }
            out.push((ids, of));
        }
        let first = |ids: &[CadObjectId]| ids.iter().filter_map(|i| scene.get(*i)?.cad_body_id).map(|b| b.0).min();
        out.sort_by_key(|(ids, _)| first(ids));
        let whole = |of: Hulls| of.into_iter().map(|h| h.0).reduce(|a, b| Aabb { min: a.min.min(b.min), max: a.max.max(b.max) });
        Ok(out.into_iter().filter_map(|(ids, of)| Some((ids, whole(of)?))).collect())
    }

    /// A raw block of `spec` for every part. They all stand on the table:
    /// from the lowest underside up.
    pub fn blocks_from_spec(&self, scene: &Scene, spec: &crate::cam::stock_spec::StockSpec) -> Result<StockBox, String> {
        let groups = self.stock_groups(scene)?;
        let floor = groups.iter().map(|g| g.1.min.z).fold(f64::INFINITY, f64::min);
        let mut blocks = Vec::new();
        for (ids, mut part) in groups {
            part.min.z = floor;
            let verts: Vec<DVec3> = ids.iter().flat_map(|id| self.vertices_world_of(scene, *id)).collect();
            let name = || ids.iter().filter_map(|i| scene.get(*i)).map(|o| o.name.as_str()).collect::<Vec<_>>().join(", ");
            let stock = spec.build_ex(&part, &verts, None).and_then(|s| self.hollowed(scene, &ids, s, spec)).map_err(|e| format!("{}: {e}", name()))?;
            blocks.push(crate::cam::stock::StockBlock { bodies: ids.iter().filter_map(|i| scene.get(*i)?.cad_body_id).collect(), stock });
        }
        StockBox::from_blocks(blocks)
    }

    /// Whether `spec` gives a raw block per part here: asked for, more than
    /// one part, and not on the rotary axis (the chuck holds one piece).
    pub fn wants_blocks(&self, scene: &Scene, spec: &crate::cam::stock_spec::StockSpec) -> bool {
        spec.per_part && self.rotary_mount.is_none() && self.stock_groups(scene).map_or(true, |g| g.len() > 1)
    }

    /// Rohteil-Dialog: build the stock for the workpiece envelope `part`
    /// from `spec` (rectangular / round, allowances / exact) and install it.
    pub fn set_stock_from_spec(
        &mut self,
        scene: &mut Scene,
        part: Aabb,
        spec: &crate::cam::stock_spec::StockSpec,
    ) -> Result<CadObjectId, String> {
        let stock = self.stock_of_spec(scene, part, spec)?;
        let id = self.set_stock_box(scene, stock).map_err(|e| e.to_string())?;
        // Built as asked, not a fallback.
        self.stock_aabb_fallback_reason = None;
        Ok(id)
    }

    /// The stock [`Self::set_stock_from_spec`] installs.
    fn stock_of_spec(&self, scene: &Scene, part: Aabb, spec: &crate::cam::stock_spec::StockSpec) -> Result<StockBox, String> {
        if self.wants_blocks(scene, spec) {
            return self.blocks_from_spec(scene, spec);
        }
        let verts = self.workpiece_vertices_world(scene);
        // Round stock along the rotary axis when the part is clamped on it,
        // and centred on that axis (not on the box of the part's mesh).
        let mut part = part;
        if let Some(m) = self.rotary_mount.filter(|_| spec.form == crate::cam::stock_spec::StockForm::Round) {
            let (k, c) = (spec.resolved_axis(&part, Some(m.axis)), m.jaw_end());
            if m.axis[k].abs() > 1.0 - 1e-9 {
                for i in (0..3).filter(|i| *i != k) {
                    let half = (part.max[i] - c[i]).max(c[i] - part.min[i]);
                    (part.min[i], part.max[i]) = (c[i] - half, c[i] + half);
                }
            }
        }
        let stock = spec.build_ex(&part, &verts, self.rotary_mount.map(|m| m.axis))?;
        self.hollowed(scene, &scene.stock_source_ids(), stock, spec)
    }

    /// The round `stock` with the wall of `spec`, when the parts `ids` leave
    /// its bore free.
    fn hollowed(&self, scene: &Scene, ids: &[CadObjectId], stock: StockBox, spec: &crate::cam::stock_spec::StockSpec) -> Result<StockBox, String> {
        if spec.wall == 0.0 {
            return Ok(stock);
        }
        let crate::cam::stock::StockShape::Cylinder { center, axis, .. } = stock.shape else { return Ok(stock) };
        spec.hollow(stock, self.inner_radius(scene, ids, center, axis))
    }

    /// Radius about the line through `center` along `axis` within which the
    /// parts `ids` have no material (0 also where nobody can tell).
    pub fn inner_radius(&self, scene: &Scene, ids: &[CadObjectId], center: DVec3, axis: DVec3) -> f64 {
        let mut near = f64::INFINITY;
        for id in ids {
            let mesh = match self.body_mesh(scene, *id) {
                Ok(Some(m)) => m,
                Ok(None) => continue,
                Err(_) => return 0.0,
            };
            let world = scene.world_matrix(*id).unwrap_or(glam::DMat4::IDENTITY);
            for t in mesh.indices.chunks_exact(3) {
                let t = [t[0], t[1], t[2]].map(|i| mesh.vertices.get(i as usize).map_or(DVec3::NAN, |v| world.transform_point3(*v)));
                near = near.min(crate::cam::stock::inner_reach(center, axis, t));
            }
        }
        if near.is_finite() { near } else { 0.0 }
    }

    /// The dialog's values for the stock there is: `made` with, while they
    /// still give it, else read off its shape (a loaded project, a stock
    /// made without the dialog, a part laid another way since). `None`: it
    /// has a shape of its own, e.g. what an earlier clamping left.
    pub fn spec_of_stock(&self, scene: &Scene, part: Aabb, made: Option<&crate::cam::stock_spec::StockSpec>) -> Option<crate::cam::stock_spec::StockSpec> {
        use crate::cam::stock_spec::StockSpec;
        let now = self.stock.as_ref()?;
        let same = |b: &StockBox| {
            std::mem::discriminant(&b.shape) == std::mem::discriminant(&now.shape)
                && (b.aabb.min - now.aabb.min).length() < 1e-3
                && (b.aabb.max - now.aabb.max).length() < 1e-3
                && (b.bore() - now.bore()).abs() < 1e-3
        };
        if let Some(spec) = made.filter(|spec| self.stock_of_spec(scene, part, spec).is_ok_and(|b| same(&b))) {
            let mut spec = spec.clone();
            // The exact sizes start from the stock there is.
            if let Some(is) = self.spec_of_stock(scene, part, None).filter(|_| spec.sizing != crate::cam::stock_spec::StockSizing::Exact) {
                (spec.len_x, spec.len_y, spec.diameter, spec.height) = (is.len_x, is.len_y, is.diameter, is.height);
            }
            return Some(spec);
        }
        if let Some(blocks) = now.blocks() {
            let groups = self.stock_groups(scene).ok()?;
            let floor = groups.iter().map(|g| g.1.min.z).fold(f64::INFINITY, f64::min);
            let of = |b: &crate::cam::stock::StockBlock| {
                let (ids, mut part) = groups.iter().find(|g| g.0.iter().any(|i| scene.get(*i).and_then(|o| o.cad_body_id).is_some_and(|x| b.bodies.contains(&x)))).cloned()?;
                part.min.z = floor;
                let verts: Vec<DVec3> = ids.iter().flat_map(|id| self.vertices_world_of(scene, *id)).collect();
                StockSpec::of_stock(&b.stock, &part, &verts, None)
            };
            return blocks.first().and_then(of).map(|s| StockSpec { per_part: true, ..s });
        }
        StockSpec::of_stock(now, &part, &self.workpiece_vertices_world(scene), self.rotary_mount.map(|m| m.axis))
    }

    /// Install a pre-built stock solid (Occupancy / OrientedBox / Aabb) into the session.
    pub fn set_stock_box(
        &mut self,
        scene: &mut Scene,
        stock: StockBox,
    ) -> Result<CadObjectId, SceneError> {
        if stock.is_occupancy()
            || matches!(
                stock.shape,
                crate::cam::stock::StockShape::OrientedBox { .. }
            )
        {
            self.stock_aabb_fallback_reason = None;
        }
        self.bump_session_derivation_only();
        self.pocket_diagnoses.clear();
        self.pocket_export_ok.clear();
        self.install_stock(scene, stock)
    }

    pub fn clear_stock(&mut self, scene: &mut Scene) {
        self.bump_session_derivation_only();
        self.pocket_diagnoses.clear();
        self.pocket_export_ok.clear();
        self.heightfield_frame = None;
        self.stock_aabb_fallback_reason = None;
        self.last_occupancy_report = None;
        if let Some(id) = self.stock_object.take() {
            let _ = scene.remove(id);
        }
        self.stock = None;
        self.plate = None;
        self.clamping.clear();
        self.heightfield = None;
        self.occupancy = None;
        self.invalidate_octree();
        self.heightfield_progress_cached = -1.0;
        self.clear_remaining_mesh(scene);
        // Keep the T-slot table; only drop fixtures. Re-home table to the default pose.
        self.drop_fixtures(scene);
        let _ = self.add_machine_table(scene);
    }

    pub fn clear_machine(&mut self, scene: &mut Scene) {
        self.drop_table(scene);
        self.change_plate(None);
        self.sync_plate(scene);
        self.drop_fixtures(scene);
        // Without the table the chuck goes too.
        self.sync_chuck_object(scene);
    }

    pub fn plate(&self) -> Option<crate::cam::sacrificial_plate::SacrificialPlate> {
        self.plate
    }

    /// Insert / change / remove the sacrificial plate: plate and table follow,
    /// through features are extended on the next path generation.
    pub fn set_plate(
        &mut self,
        scene: &mut Scene,
        plate: Option<crate::cam::sacrificial_plate::SacrificialPlate>,
    ) -> Result<(), String> {
        if plate.is_some() && self.stock.is_none() {
            return Err(t!("session.plate_needs_stock").into());
        }
        if let Some(p) = plate {
            let min = 2.0;
            if !(p.thickness.is_finite() && p.thickness >= min && p.margin.is_finite()) {
                return Err(t!("session.plate_min_thickness", min = format!("{min:.0}")));
            }
        }
        self.change_plate(plate);
        self.clear_collision_diagnostic();
        // Jaws keep their place, their foot follows the table.
        self.refresh_fixtures(scene)?;
        self.add_machine_table(scene).map(|_| ())
    }

    /// A fixture and the plate claim the same space: cannot be set up.
    pub fn plate_fixture_conflict(&self, scene: &Scene) -> Option<String> {
        const TOL: f64 = 0.01;
        let p = self.plate?.aabb(self.stock.as_ref()?);
        self.fixture_ids(scene).iter().enumerate().find_map(|(i, oid)| {
            let f = world_aabb_of(scene, *oid)?;
            let overlap = f.max.min(p.max) - f.min.max(p.min);
            (overlap.min_element() > TOL).then(|| {
                t!(
                    "session.plate_fixture_overlap",
                    n = i + 1,
                    x = format!("{:.1}", overlap.x),
                    y = format!("{:.1}", overlap.y),
                    z = format!("{:.1}", overlap.z)
                )
            })
        })
    }

    /// The plate lowers the table; the work envelope sits on it.
    pub(super) fn change_plate(&mut self, plate: Option<crate::cam::sacrificial_plate::SacrificialPlate>) {
        self.plate = plate;
        // The table (and the envelope floor on it) moves down by the plate.
        self.sync_work_envelope();
    }

    /// Operations whose cutting reaches the stock underside (plan order).
    pub fn ops_reaching_underside(&self, engine: &CamEngine) -> Vec<String> {
        engine
            .operations
            .iter()
            .filter(|o| {
                o.enabled
                    && (self.reaches_underside(o)
                        || o.strategy_notes.iter().any(|n| crate::i18n::contains_key(n, NEEDS_PLATE)))
            })
            .map(|o| o.name.clone())
            .collect()
    }

    /// Operations that end at the part's underside while stock is left below it:
    /// they do not get through. Returns (names, allowance below [mm]).
    pub fn ops_stopped_by_bottom_stock(
        &self,
        engine: &CamEngine,
        scene: &Scene,
    ) -> Option<(Vec<String>, f64)> {
        use crate::cam::sacrificial_plate::REACH_TOL_MM;
        let stock = self.stock.as_ref()?;
        let part = Self::workpiece_world_aabb(scene)?;
        let left = part.min.z - stock.aabb.min.z;
        if left <= REACH_TOL_MM {
            return None;
        }
        let names: Vec<String> = engine
            .operations
            .iter()
            .filter(|o| o.enabled && o.approach.normalize_or_zero().z > 0.999_999)
            .filter(|o| {
                o.toolpath_id
                    .and_then(|t| self.toolpaths.get(&t))
                    .is_some_and(|p| {
                        let low = p
                            .points
                            .iter()
                            .filter(|p| p.motion == crate::cam::toolpath::MotionType::Feed)
                            .map(|p| p.position.z)
                            .fold(f64::INFINITY, f64::min);
                        low <= part.min.z + REACH_TOL_MM && low > stock.aabb.min.z + REACH_TOL_MM
                    })
                    // Through pocket / slot, with or without a path.
                    || engine.features.iter().any(|f| {
                        use crate::cam::feature::FeatureKind as K;
                        f.id == o.feature_id
                            && matches!(f.kind, K::Pocket | K::Slot)
                            && f.orientation.z.abs() > 0.999_999
                            && (f.position.z - part.min.z).abs() <= REACH_TOL_MM
                    })
            })
            .map(|o| o.name.clone())
            .collect();
        (!names.is_empty()).then_some((names, left))
    }

    /// Stock without allowance below; everything on the table follows.
    pub fn flush_stock_bottom(&mut self, scene: &mut Scene) -> Result<(), String> {
        let part = Self::workpiece_world_aabb(scene).ok_or(t!("session.no_part"))?;
        let mut stock = self.stock.clone().ok_or(t!("session.no_stock"))?;
        let boxes = |s: &StockBox| matches!(s.shape, crate::cam::stock::StockShape::Aabb);
        if !boxes(&stock) && !stock.blocks().is_some_and(|b| b.iter().all(|b| boxes(&b.stock))) {
            return Err(t!("session.box_stock_only").into());
        }
        // The blocks all stand on the table, at the same height.
        stock.lowered(stock.aabb.min.z - part.min.z);
        stock.bottom_flush = true;
        self.set_stock_box(scene, stock).map_err(|e| e.to_string())?;
        self.refresh_fixtures(scene)
    }
}

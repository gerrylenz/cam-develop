//! Machine table, chuck, vise jaws, the plate and the tube of the plasma: their scene objects, places and checks.

use super::*;

impl CamSession {
    /// Tip / pose position relative to the WCS origin.
    /// The part clamped on the rotary axis as a tube: the axis (part frame,
    /// A = 0) and its round wall or its flat sides, from the faces of the
    /// model. `None`: not clamped, or no tube.
    pub fn plasma_tube(&self, scene: &Scene, doc: &CadDocument) -> Option<crate::cam::plasma::PlasmaTube> {
        let m = self.rotary_mount?;
        let axis = crate::cam::wrap::WrapAxis::new(m.jaw_end(), m.axis, DVec3::Z)?;
        let mut faces = Vec::new();
        let mut cylinders = Vec::new();
        let mut reach: f64 = 0.0;
        let mut along = (f64::INFINITY, f64::NEG_INFINITY);
        for b in &doc.bodies {
            let object = scene.objects.iter().find(|o| o.cad_body_id == Some(b.id));
            let w = object.and_then(|o| scene.world_matrix(o.id)).unwrap_or(glam::DMat4::IDENTITY);
            // A body nobody can measure: no tube.
            let mesh = object.map_or(Ok(None), |o| self.body_mesh(scene, o.id)).ok()?;
            if let Some(mesh) = mesh {
                for v in &mesh.vertices {
                    let d = w.transform_point3(*v) - axis.point;
                    reach = reach.max((d - axis.dir * d.dot(axis.dir)).length());
                    along = (along.0.min(d.dot(axis.dir)), along.1.max(d.dot(axis.dir)));
                }
            }
            for f in &b.faces {
                if let (Some(a), Some(r)) = (f.cylinder_axis, f.cylinder_radius) {
                    cylinders.push((w.transform_point3(f.center), w.transform_vector3(a), r, f.area));
                }
            }
            for f in b.faces.iter().filter(|f| f.surface_kind == crate::cad::geometry::CadSurfaceKind::Plane) {
                faces.push((w.transform_point3(f.center), w.transform_vector3(f.normal), f.area));
            }
        }
        // Round first: a window's walls in a round tube are no sides of it.
        let round = crate::cam::plasma::round_part(&axis, &cylinders, reach);
        let sides = if round.is_some() { Vec::new() } else { crate::cam::plasma::tube_sides(&axis, &faces) };
        let round = round.flatten();
        let ends = match sides.iter().map(|t| t.outer).reduce(f64::min) {
            Some(r) if along.0 <= along.1 => crate::cam::plasma::tube_ends(&axis, &faces, 0.5 * (along.0 + along.1), 0.25 * r),
            _ => Vec::new(),
        };
        let limits_deg = match self.tool_library.machine.kinematics.rotary {
            crate::cam::machine_kinematics::RotaryConfig::Configured(a) => a.travel_theta(),
            _ => None,
        };
        (!sides.is_empty() || round.is_some()).then(|| crate::cam::plasma::PlasmaTube {
            axis,
            sides,
            round,
            limits_deg,
            clamp_len: m.clamp_len,
            jaw_r: self.jaw_reach(scene, &m),
            // The raw tube: the stock along the axis.
            stock_span: self.stock.as_ref().map(|st| {
                let (lo, hi) = (st.aabb.min, st.aabb.max);
                (0..8)
                    .map(|i| {
                        let c = DVec3::new(if i & 1 == 0 { lo.x } else { hi.x }, if i & 2 == 0 { lo.y } else { hi.y }, if i & 4 == 0 { lo.z } else { hi.z });
                        (c - axis.point).dot(axis.dir)
                    })
                    .fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), u| (a.min(u), b.max(u)))
            }),
            ends,
        })
    }

    /// The rotary axis with the chuck as it holds the part (`None`: not
    /// clamped on it).
    pub fn rotary_place(&self, scene: &Scene) -> Option<crate::cam::plasma::RotaryPlace> {
        let m = self.rotary_mount?;
        let limits_deg = match self.tool_library.machine.kinematics.rotary {
            crate::cam::machine_kinematics::RotaryConfig::Configured(a) => a.travel_theta(),
            _ => None,
        };
        let axis = crate::cam::wrap::WrapAxis::new(m.jaw_end(), m.axis, DVec3::Z)?;
        Some(crate::cam::plasma::RotaryPlace { axis, limits_deg, jaw_r: self.jaw_reach(scene, &m) })
    }

    /// How far the jaws reach out from the rotary axis [mm], in front of the
    /// chuck's face: from the chuck model as shown (closed onto what is
    /// clamped), else the chuck's Ø.
    pub(super) fn jaw_reach(&self, scene: &Scene, m: &crate::cam::machine_kinematics::RotaryMount) -> f64 {
        let end = m.jaw_end();
        let u = m.axis.normalize_or_zero();
        let len = m.chuck.jaw_len;
        self.chuck_mesh_id
            .and_then(|id| scene.render_meshes.get(&id))
            .and_then(|mesh| {
                mesh.vertices
                    .iter()
                    .filter(|v| {
                        let a = (**v - end).dot(u);
                        a > -len + 0.5 && a <= 1e-6
                    })
                    .map(|v| {
                        let d = *v - end;
                        (d - u * d.dot(u)).length()
                    })
                    .reduce(f64::max)
            })
            .unwrap_or(0.5 * m.chuck.chuck_d)
    }

    /// The chuck with its jaws as they stand about the rotary axis, when the
    /// part is clamped in it: the shown model and the boxes entered for body
    /// and jaws (the export checks both; a box counts with its corner, the
    /// tool goes round it).
    pub fn chuck_outline(&self, scene: &Scene) -> Option<crate::cam::holder_room::ChuckOutline> {
        use crate::cam::holder_room::ChuckOutline;
        let m = self.rotary_mount?;
        let tris = self.chuck_mesh_id.and_then(|id| scene.render_meshes.get(&id)).into_iter().flat_map(|mesh| {
            mesh.indices.chunks_exact(3).filter_map(|t| {
                let p = |i: u32| mesh.vertices.get(i as usize).copied();
                Some([p(t[0])?, p(t[1])?, p(t[2])?])
            })
        });
        let mut out = ChuckOutline::from_triangles(m.jaw_end(), m.axis, tris);
        let c = &m.chuck;
        out.steps.push((-c.jaw_len - c.body_len, 0.0, 0.5 * c.chuck_d * std::f64::consts::SQRT_2));
        // The fixtures' boxes (the export's swept check takes them as
        // such, grown by half a rest-volume cell): their stretch along the
        // axis, their farthest corner.
        let (o, d) = (out.origin, out.dir);
        let cell = self.stock.as_ref().map_or(self.rest3d_max_cell_mm, |s| {
            crate::cam::stock::StockBox::plan_occupancy_dims(&s.aabb, self.rest3d_max_cell_mm.max(0.25), self.rest3d_max_cells_per_axis.max(8)).3.max_element()
        });
        let grow = 0.5 * cell.max(0.25) + 0.25;
        for b in self.fixture_ids(scene).iter().filter_map(|id| world_aabb_of(scene, *id)) {
            let at = (0..8).map(|i| {
                let q = DVec3::new(
                    if i & 1 == 0 { b.min.x } else { b.max.x },
                    if i & 2 == 0 { b.min.y } else { b.max.y },
                    if i & 4 == 0 { b.min.z } else { b.max.z },
                ) - o;
                let u = q.dot(d);
                (u, (q - d * u).length())
            });
            let (lo, hi, r) = at.fold((f64::INFINITY, f64::NEG_INFINITY, 0.0f64), |a, (u, r)| (a.0.min(u), a.1.max(u), a.2.max(r)));
            out.steps.push((lo - grow, hi + grow, r + grow));
        }
        Some(out)
    }

    /// Under the plasma, a tube clamped so that an opening lies in (or too
    /// close to) the jaws: the warning with the clamping length to use.
    /// Returns the notice's title and the warning.
    pub fn tube_jaw_warning(&self, scene: &Scene, doc: &CadDocument) -> Option<(&'static str, String)> {
        if !self.is_plasma() {
            return None;
        }
        let tube = self.plasma_tube(scene, doc)?;
        let settings = self.tool_library.machine.cutter();
        let m = settings.material()?;
        let mut worst: Option<crate::cam::plasma::TubeJawConflict> = None;
        // Where the bodies are now: seated in the chuck with the stock.
        let breps = body_breps(Some(doc), scene);
        for path in breps.map.values() {
            if let Ok(Some(c)) = crate::cam::plasma::tube_jaw_conflict(path, &tube, settings, m) {
                if worst.is_none_or(|w| c.max_clamp < w.max_clamp) {
                    worst = Some(c);
                }
            }
        }
        worst.map(|c| (crate::cam::plasma::tube_jaw_title(&c), crate::cam::plasma::tube_jaw_note(&c, tube.clamp_len)))
    }

    /// Rebuild the jaws for the current stock / plate, keeping their placement.
    pub(super) fn refresh_fixtures(&mut self, scene: &mut Scene) -> Result<(), String> {
        if self.fixture_objects.is_empty() {
            return Ok(());
        }
        let placed: Vec<_> = self
            .fixture_objects
            .iter()
            .map(|id| scene.get(*id).map(|o| o.transform))
            .collect();
        self.add_fixtures(scene)?;
        for (oid, t) in self.fixture_objects.clone().into_iter().zip(placed) {
            if let Some(t) = t {
                scene.set_transform(oid, t).map_err(|e| e.to_string())?;
            }
        }
        Ok(())
    }

    pub(super) fn reaches_underside(&self, op: &crate::cam::operations::CamOperation) -> bool {
        let path = op.toolpath_id.and_then(|t| self.toolpaths.get(&t));
        self.stock.as_ref().zip(path).is_some_and(|(stock, p)| {
            crate::cam::sacrificial_plate::reaches_underside(
                stock,
                p,
                op.approach.normalize_or_zero(),
            )
        })
    }

    /// A hole through the wall of the tube on the rotary axis: the drill goes
    /// on until its full Ø is through, as far as it reaches, the tip well
    /// short of the wall on the other side.
    pub(super) fn drill_through_tube_wall(&self, scene: &Scene, job: &mut crate::cam::toolpath_job::ToolpathJobSpec) {
        use crate::cam::sacrificial_plate as sp;
        let Some(m) = self.rotary_mount else { return };
        if job.operation_kind != crate::cam::operations::OperationKind::Drilling || job.helix_bore || job.feature.kind != crate::cam::feature::FeatureKind::Hole || job.feature.hole_steps.len() > 1 {
            return;
        }
        let frame = crate::cam::toolpath_gen::cut_frame_for_job(job);
        let depth = job.depth.max(job.feature.depth);
        let end = (frame.origin - m.jaw_end()).dot(frame.z) - depth;
        let inner = self.inner_radius(scene, &scene.stock_source_ids(), m.jaw_end(), m.axis);
        // Only where the hole ends inside the tube, on the drill's side.
        if frame.z.dot(m.axis).abs() > 1e-6 || inner < 0.05 || end <= 0.0 || end >= inner {
            return;
        }
        let extra = sp::allowed_depth(&job.tool).min(job.tool.usable_depth() - depth).min(end);
        if extra > 0.0 {
            job.depth = depth + extra;
        }
    }

    /// With a plate: extend a through drilling / outer contour that ends at the
    /// stock underside. `Err` when the tool is too short for it.
    pub(super) fn extend_into_plate(
        &self,
        job: &mut crate::cam::toolpath_job::ToolpathJobSpec,
    ) -> Result<(), String> {
        use crate::cam::feature::FeatureKind;
        use crate::cam::operations::OperationKind as K;
        use crate::cam::sacrificial_plate as sp;
        let Some(stock) = self.stock.as_ref() else {
            return Ok(());
        };
        // Pocket / slot open at the underside (floor-origin frame).
        if matches!(job.operation_kind, K::PocketMilling | K::SlotMilling) {
            let frame = crate::cam::toolpath_gen::cut_frame_for_job(job);
            if frame.z.dot(DVec3::Z) < 0.999_999
                || (frame.origin.z - stock.aabb.min.z).abs() > sp::REACH_TOL_MM
            {
                return Ok(());
            }
            if self.plate.is_none() {
                return Err(t!("session.needs_plate_through", note = crate::i18n::tr(NEEDS_PLATE)));
            }
            let d = frame.origin.z - stock.aabb.min.z + sp::BREAK_THROUGH_MM;
            let down = DVec3::new(0.0, 0.0, -d);
            let depth = job.depth.max(job.feature.depth) + d;
            if job.tool.reach_depth() + 1e-6 < depth {
                return Err(t!(
                    "session.plate_breakthrough_reach",
                    need = format!("{depth:.2}"),
                    usable = format!("{:.2}", job.tool.reach_depth()),
                    tool = job.tool.name
                ));
            }
            job.feature.position += down;
            for p in job
                .feature
                .boundary_polyline
                .iter_mut()
                .chain(job.feature.inner_boundary_polylines.iter_mut().flatten())
            {
                *p += down;
            }
            job.feature.depth += d;
            job.depth = depth;
            return Ok(());
        }
        // A through hole ending above the underside (stock below the part):
        // the drill's point and a break-through below its bottom face, so the
        // full Ø comes out (its tip on the face left a cone ring), at most
        // down to the underside. At the underside itself only a plate allows
        // more (below).
        if job.operation_kind == K::Drilling
            && !job.helix_bore
            && job.feature.kind == FeatureKind::Hole
            && job.feature.hole_kind == crate::cam::feature::HoleKind::Through
        {
            let frame = crate::cam::toolpath_gen::cut_frame_for_job(job);
            if frame.z.dot(DVec3::Z) > 0.999_999 {
                let depth = job
                    .feature
                    .hole_steps
                    .iter()
                    .map(|s| s.depth.abs())
                    .fold(if job.depth > 1e-6 { job.depth } else { job.feature.depth }, f64::max);
                let room = frame.origin.z - depth - stock.aabb.min.z;
                if room > sp::REACH_TOL_MM {
                    // As far as the drill reaches (a short drill keeps the
                    // depth it had; the rest check shows the ring then).
                    let extra = sp::allowed_depth(&job.tool).min(room).min(job.tool.usable_depth() - depth);
                    if extra > 0.0 {
                        job.depth = depth + extra;
                    }
                    return Ok(());
                }
            }
        }
        if self.plate.is_none() {
            return Ok(());
        }
        let face_origin = match job.operation_kind {
            K::Drilling => true,
            K::ContourMilling => {
                !matches!(job.feature.kind, FeatureKind::Pocket | FeatureKind::Slot)
            }
            _ => false,
        };
        let frame = crate::cam::toolpath_gen::cut_frame_for_job(job);
        if !face_origin || frame.z.dot(DVec3::Z) < 0.999_999 {
            return Ok(());
        }
        let mut depth = if job.depth > 1e-6 { job.depth } else { job.feature.depth };
        if job.operation_kind == K::Drilling {
            depth = job
                .feature
                .hole_steps
                .iter()
                .map(|s| s.depth.abs())
                .fold(depth, f64::max);
        }
        if (frame.origin.z - depth - stock.aabb.min.z).abs() > sp::REACH_TOL_MM {
            return Ok(());
        }
        // Ends exactly at the allowed depth below the underside.
        let extra = if job.operation_kind == K::Drilling && !job.helix_bore {
            sp::allowed_depth(&job.tool)
        } else {
            sp::BREAK_THROUGH_MM
        };
        let extended = frame.origin.z - stock.aabb.min.z + extra;
        let reach = if job.operation_kind == K::Drilling && !job.helix_bore {
            job.tool.usable_depth()
        } else {
            job.tool.reach_depth()
        };
        if reach + 1e-6 < extended {
            return Err(t!(
                "session.plate_breakthrough_reach",
                need = format!("{extended:.2}"),
                usable = format!("{reach:.2}"),
                tool = job.tool.name
            ));
        }
        job.depth = extended;
        Ok(())
    }

    /// Size of the machine table as entered; one that cannot be (a damaged
    /// file) counts as the shipped table's.
    pub fn table_size(&self) -> DVec3 {
        let s = self.tool_library.machine.table_size;
        if s.iter().all(|v| v.is_finite() && *v > 0.0) { DVec3::from(s) } else { DVec3::from(crate::cam::machine::default_table_size()) }
    }

    /// Middle of the table's top (scene): parts are laid there, the chuck is
    /// measured from it. The plasma cutter has no table: its zero.
    pub fn table_top(&self) -> DVec3 {
        if self.is_plasma() || !self.table_at_zero {
            return DVec3::ZERO;
        }
        let s = self.table_size();
        DVec3::new(0.5 * s.x, 0.5 * s.y, s.z)
    }

    /// Table pose: fixed, its front left corner and its underside in the
    /// machine zero (X0 Y0 Z0, 2026-12-21). The stock is
    /// laid onto it (onto the plate when there is one), never the table
    /// moved to the stock — see `AppState::seat_on_table`.
    pub fn table_aabb(&self) -> Aabb {
        #[cfg(test)]
        if self.test_table_under_stock && self.rotary_mount.is_none() {
            let mut bb = crate::cam::machine::machine_table_aabb(self.stock.as_ref());
            let t = self.plate.map_or(0.0, |p| p.thickness);
            bb.min.z -= t;
            bb.max.z -= t;
            return bb;
        }
        if self.table_at_zero {
            crate::cam::machine::table_aabb_at_zero(self.table_size())
        } else {
            crate::cam::machine::table_aabb_of(self.table_size())
        }
    }

    /// Where the stock's underside belongs: the table top, or the top
    /// of the sacrificial plate lying on it.
    pub fn stock_floor_z(&self) -> f64 {
        self.table_top().z + self.plate.map_or(0.0, |p| p.thickness)
    }

    /// How far `tool` may cut below the stock without a finding [mm]: the
    /// plasma arc through the sheet, a mill into the sacrificial plate;
    /// `None` = not at all.
    pub(super) fn allowed_through(&self, tool: &CuttingToolSpec) -> Option<f64> {
        if tool.kind == crate::cam::tool::ToolKind::PlasmaTorch {
            return Some(crate::cam::plasma::THROUGH_MM);
        }
        self.plate.map(|_| crate::cam::sacrificial_plate::allowed_depth(tool))
    }

    /// The copies of the part on the plasma sheet: the part's bodies drawn
    /// again at `offsets` (display only — no body of the CAM, no feature).
    pub fn sync_part_copies(&mut self, scene: &mut Scene, offsets: &[glam::DVec2]) {
        for oid in std::mem::take(&mut self.part_copy_objects) {
            let _ = scene.remove(oid);
        }
        let parts: Vec<(CadObjectId, MeshId, Option<Aabb>, Option<crate::scene::object_id::MaterialId>, String)> = scene
            .objects
            .iter()
            .filter(|o| matches!(o.kind, ObjectKind::Solid | ObjectKind::Part | ObjectKind::Workpiece) && o.is_part() && o.cad_body_id.is_some())
            .filter_map(|o| Some((o.id, o.mesh_id?, o.bounding_box, o.material_id, o.name.clone())))
            .collect();
        for (i, d) in offsets.iter().enumerate() {
            for (pid, mesh, bb, material, name) in &parts {
                let Some(world) = scene.world_transform(*pid) else { continue };
                let shift = crate::scene::transform::Transform3::from_trs(
                    dvec3(d.x, d.y, 0.0),
                    glam::DQuat::IDENTITY,
                    glam::DVec3::ONE,
                );
                let oid = Self::alloc_scene_id(scene);
                let mut obj = SceneObject::new(oid, t!("session.part_copy", name = name.clone(), n = i + 2), ObjectKind::MachiningResult)
                    .with_mesh(*mesh)
                    .with_bounds(*bb);
                if let Some(m) = material {
                    obj = obj.with_material(*m);
                }
                obj.transform = shift.mul(&world);
                if scene.add(obj).is_ok() {
                    self.part_copy_objects.push(oid);
                }
            }
        }
    }

    /// The copies of the part on the plasma sheet (drawn only).
    pub fn part_copies(&self) -> &[CadObjectId] {
        &self.part_copy_objects
    }

    /// A copy of the part on the plasma sheet (drawn only).
    pub fn is_part_copy(&self, id: CadObjectId) -> bool {
        self.part_copy_objects.contains(&id)
    }

    /// The machine is a thermal cutter, plasma or laser (torch, no table
    /// shown).
    pub fn is_plasma(&self) -> bool {
        self.tool_library.machine.process.is_cutter()
    }

    /// The thermal cutter is the laser.
    pub fn is_laser(&self) -> bool {
        self.tool_library.machine.process == crate::cam::plasma::MachineProcess::Laser
    }

    /// The table the collision checks see: none on a plasma cutter (it has
    /// no table here; the arc leaves the sheet downwards), else the machine
    /// table, shown or not (visibility never changes a check).
    pub(super) fn checked_table_object(&self) -> Option<CadObjectId> {
        self.machine_table_object.filter(|_| !self.is_plasma())
    }

    /// The T-slot table is shown: switched on, and the machine mills (a
    /// plasma cutter shows no table — it only made the view restless).
    /// Where a part is centred in XY: the table middle, or the machine zero
    /// on the plasma cutter (it has no table).
    pub fn placement_centre(&self) -> DVec3 {
        if self.is_plasma() {
            DVec3::ZERO
        } else {
            self.table_top()
        }
    }

    pub(crate) fn table_shown(&self) -> bool {
        self.show_machine_table && !self.is_plasma()
    }

    /// The chuck of the rotary axis is shown whenever the machine data have
    /// one — milling or plasma, with the table plate hidden too (it is not
    /// part of the plate).
    pub(crate) fn chuck_shown(&self) -> bool {
        true
    }

    /// Redraw the machine table when it is in the scene (process changed:
    /// shown or hidden).
    pub fn refresh_machine_table(&mut self, scene: &mut Scene) {
        if self.machine_table_object.is_some_and(|oid| scene.get(oid).is_some()) {
            let _ = self.add_machine_table(scene);
        }
    }

    /// Plate object in the scene follows the stock.
    pub(super) fn sync_plate(&mut self, scene: &mut Scene) {
        if let Some(oid) = self.plate_object.take() {
            let _ = scene.remove(oid);
        }
        if let Some(mid) = self.plate_mesh_id.take() {
            scene.render_meshes.remove(&mid);
            self.machine_mesh_gpu_dirty = true;
        }
        let (Some(plate), Some(stock)) = (self.plate, self.stock.as_ref()) else {
            return;
        };
        let bb = plate.aabb(stock);
        let mesh_id = MeshId(9_300_000 + self.ids.next());
        scene.render_meshes.insert(mesh_id, box_mesh(mesh_id, &bb));
        let oid = Self::alloc_scene_id(scene);
        let name = t!("session.plate_name", t = format!("{:.1}", plate.thickness));
        let added = scene.add(
            SceneObject::new(oid, name, ObjectKind::Fixture)
                .with_mesh(mesh_id)
                .with_bounds(Some(bb))
                .with_material(Scene::default_material_for(ObjectKind::Fixture)),
        );
        if added.is_ok() {
            self.plate_object = Some(oid);
        }
        self.plate_mesh_id = Some(mesh_id);
        self.machine_mesh_gpu_dirty = true;
    }

    /// Place / refresh machine table from its model in the `fixtures` folder
    /// (without one: a plain plate of its size).
    /// Works without Rohteil (origin pose); with Rohteil the top sits under the stock.
    /// The machine table, and with it the chuck of the rotary axis (machine
    /// parts, accepted 2026-12-06).
    pub fn add_machine_table(&mut self, scene: &mut Scene) -> Result<CadObjectId, String> {
        let oid = self.add_table_object(scene)?;
        self.sync_chuck_object(scene);
        Ok(oid)
    }

    pub(super) fn add_table_object(&mut self, scene: &mut Scene) -> Result<CadObjectId, String> {
        scene.ensure_default_materials();
        self.sync_plate(scene);
        let bb = self.table_aabb();
        let mesh_id = self
            .machine_table_mesh_id
            .unwrap_or_else(|| MeshId(9_100_000 + self.ids.next()));
        self.machine_table_mesh_id = Some(mesh_id);
        // Stale object id after scene replace — drop and recreate.
        if let Some(oid) = self.machine_table_object {
            if scene.get(oid).is_none() {
                self.machine_table_object = None;
            }
        }
        let mesh = match crate::cam::machine::table_step_path(&self.tool_library.machine.table_step) {
            Some(p) => crate::cam::machine::table_mesh_at(&p, mesh_id, &bb).unwrap_or_else(|e| {
                eprintln!("cam-develop: {e}");
                box_mesh(mesh_id, &bb)
            }),
            None => box_mesh(mesh_id, &bb),
        };
        scene.render_meshes.insert(mesh_id, mesh);
        self.machine_mesh_gpu_dirty = true;

        if let Some(oid) = self.machine_table_object {
            if let Some(obj) = scene.get_mut(oid) {
                obj.name = t!("session.table").into();
                obj.mesh_id = Some(mesh_id);
                obj.bounding_box = Some(bb);
                obj.visible = self.table_shown();
                obj.material_id = Some(Scene::default_material_for(ObjectKind::MachineTable));
                return Ok(oid);
            }
            self.machine_table_object = None;
        }

        let oid = Self::alloc_scene_id(scene);
        scene
            .add(
                SceneObject::new(oid, t!("session.table"), ObjectKind::MachineTable)
                    .with_mesh(mesh_id)
                    .with_bounds(Some(bb))
                    .with_material(Scene::default_material_for(ObjectKind::MachineTable)),
            )
            .map_err(|e| e.to_string())?;
        if let Some(obj) = scene.get_mut(oid) {
            obj.visible = self.table_shown();
        }
        self.machine_table_object = Some(oid);
        Ok(oid)
    }

    /// Digest of the clamping of `setup`: setup, stock and every fixture where
    /// it stands now. `None` when a fixture has no geometry or there is no stock.
    pub(super) fn clamping_digest(
        &self,
        setup: Option<&crate::cam::setup::CamSetup>,
        scene: &Scene,
    ) -> Option<String> {
        use crate::cam::confirmation::mm;
        let mut t = setup.map_or("0".into(), |s| format!("{}|{}", s.id.0, s.name));
        let axis = setup.map_or(DVec3::Z, |s| s.tool_axis());
        let mut push = |v: DVec3| {
            for c in [v.x, v.y, v.z] {
                // +0.0 merges the two zeros.
                t.push('|');
                t.push_str(&mm((c * 1e6).round() / 1e6 + 0.0));
            }
        };
        push(axis);
        let s = self.stock.as_ref()?;
        push(s.aabb.min);
        push(s.aabb.max);
        for b in s.blocks().unwrap_or_default() {
            push(b.stock.aabb.min);
            push(b.stock.aabb.max);
        }
        for oid in &self.fixture_ids(scene) {
            let bb = world_aabb_of(scene, *oid)?;
            push(bb.min);
            push(bb.max);
        }
        if let Some(p) = self.plate {
            push(DVec3::new(p.thickness, p.margin, -1.0));
        }
        Some(crate::cam::confirmation::digest_of("clamping", &t))
    }

    /// User confirms the clamping of `setup` as it stands now: the fixtures
    /// shown, or — when there are none — that nothing but the table is in reach.
    pub fn confirm_clamping(
        &mut self,
        setup: Option<&crate::cam::setup::CamSetup>,
        scene: &Scene,
    ) -> Result<(), String> {
        if let Some(why) = self.plate_fixture_conflict(scene) {
            return Err(why);
        }
        let digest = self
            .clamping_digest(setup, scene)
            .ok_or(t!("session.clamping_incomplete"))?;
        self.clamping.insert(
            setup.map_or(0, |s| s.id.0),
            crate::cam::confirmation::ClampingConfirmation {
                no_fixtures: self.fixture_ids(scene).is_empty(),
                confirmation: crate::cam::confirmation::Confirmation::now(digest),
            },
        );
        Ok(())
    }

    pub fn revoke_clamping(&mut self, setup: Option<&crate::cam::setup::CamSetup>) {
        self.clamping.remove(&setup.map_or(0, |s| s.id.0));
    }

    /// Date of a confirmation that still matches the current clamping.
    pub fn confirmed_clamping(
        &self,
        setup: Option<&crate::cam::setup::CamSetup>,
        scene: &Scene,
    ) -> Option<&str> {
        let c = self.clamping.get(&setup.map_or(0, |s| s.id.0))?;
        (c.no_fixtures == self.fixture_ids(scene).is_empty()
            && self.clamping_digest(setup, scene)? == c.confirmation.digest)
            .then_some(c.confirmation.date.as_str())
    }

    /// Place / refresh two fixture jaws on ±X of the stock.
    pub fn add_fixtures(&mut self, scene: &mut Scene) -> Result<(), String> {
        // Part on the rotary axis: chuck body and jaws (turning with it).
        let boxes: Result<Vec<(Aabb, crate::cam::machine::JawSide)>, String> = match (self.rotary_mount, self.stock.clone()) {
            (Some(m), _) => {
                Ok(m.chuck.boxes(m.base, m.axis).iter().map(|(b, name)| (*b, crate::cam::machine::JawSide { name: *name, along_y: false, neg: false })).collect())
            }
            (None, Some(stock)) => crate::cam::machine::stock_jaws(&stock).map(|jaws| {
                jaws.into_iter()
                    .map(|(mut bb, side)| {
                        // The jaws stand on the table, beside the plate.
                        bb.min.z -= self.plate.map_or(0.0, |p| p.thickness);
                        (bb, side)
                    })
                    .collect()
            }),
            (None, None) => return Err(t!("session.no_stock_create_first").into()),
        };
        scene.ensure_default_materials();

        // Also where there is no room for them: the ones before clamp nothing.
        self.drop_fixtures(scene);
        let boxes = boxes?;

        // Part on the rotary axis: the chuck is shown as a machine part
        // (`sync_chuck_object`); its boxes here are collision geometry only.
        let mounted = self.rotary_mount.is_some();
        // The vise jaw model of the fixtures folder fitted into each box
        // (the first on −X); without it a plain box (2026-12-18).
        let jaw = if mounted { None } else { crate::cam::machine::jaw_mesh_template() };
        for (bb, side) in boxes {
            let mesh = (!mounted).then(|| {
                let id = MeshId(9_200_000 + self.ids.next());
                match jaw.clone() {
                    Some(mut m) => {
                        crate::cam::machine::fit_jaw_mesh_at(&mut m, &bb, side);
                        m.id = id;
                        m
                    }
                    None => box_mesh(id, &bb),
                }
            });
            let oid = Self::alloc_scene_id(scene);
            let mut obj = SceneObject::new(oid, side.name, ObjectKind::Fixture)
                .with_bounds(Some(bb))
                .with_material(Scene::default_material_for(ObjectKind::Fixture));
            if let Some(m) = mesh {
                let mesh_id = m.id;
                scene.render_meshes.insert(mesh_id, m);
                obj = obj.with_mesh(mesh_id);
                self.fixture_mesh_ids.push(mesh_id);
            }
            scene.add(obj).map_err(|e| e.to_string())?;
            if let Some(obj) = scene.get_mut(oid) {
                obj.visible = self.show_fixtures;
            }
            self.fixture_objects.push(oid);
            self.machine_mesh_gpu_dirty = true;
        }
        Ok(())
    }

    pub fn machine_table_mesh_id_public(&self) -> Option<MeshId> {
        self.machine_table_mesh_id
    }

    /// Mesh of the chuck (machine part), re-uploaded when it moves.
    pub fn chuck_mesh_id_public(&self) -> Option<MeshId> {
        self.chuck_mesh_id
    }

    /// The fixtures as the collision checks see them: the bodies as they are
    /// displayed — on the rotary axis the chuck with its jaws, else each jaw
    /// by its mesh; a fixture without a mesh by its box. Bodies are checked
    /// with their safety margin ([`crate::cam::collision::FixtureBody::margin`]).
    pub fn fixture_shapes(&self, scene: &Scene) -> Vec<crate::cam::collision::FixtureShape> {
        use crate::cam::collision::{FixtureBody, FixtureShape};
        use std::hash::{Hash, Hasher};
        // (object, mesh) of each displayed fixture body; boxes for the rest.
        let mut sources: Vec<(CadObjectId, Option<MeshId>)> = Vec::new();
        let chuck = self
            .rotary_mount
            .and(self.chuck_object)
            .and_then(|oid| scene.get(oid).and_then(|o| o.mesh_id).map(|m| (oid, m)))
            .filter(|(_, m)| scene.render_meshes.contains_key(m));
        match chuck {
            Some((oid, m)) => sources.push((oid, Some(m))),
            None => sources.extend(self.fixture_objects.iter().map(|oid| (*oid, scene.get(*oid).and_then(|o| o.mesh_id)))),
        }
        // Last (see `checked_approach_height`): the fixtures of the file.
        let of_file = scene.bodies_with_role(BodyRole::Fixture);
        sources.extend(of_file.iter().map(|oid| (*oid, scene.get(*oid).and_then(|o| o.mesh_id))));
        let mut h = std::collections::hash_map::DefaultHasher::new();
        // The jaws move, the chuck's first and last vertex do not.
        self.chuck_jaw_r.to_bits().hash(&mut h);
        for (oid, m) in &sources {
            (oid.0, *m).hash(&mut h);
            if let Some(mesh) = m.and_then(|m| scene.render_meshes.get(&m)) {
                mesh.vertices.len().hash(&mut h);
                for v in [mesh.vertices.first(), mesh.vertices.last()].into_iter().flatten() {
                    v.to_array().map(f64::to_bits).hash(&mut h);
                }
            }
            if let Some(w) = scene.world_matrix(*oid) {
                w.to_cols_array().map(f64::to_bits).hash(&mut h);
            }
            if let Some(bb) = scene.get(*oid).and_then(|o| o.bounding_box) {
                [bb.min.to_array(), bb.max.to_array()].map(|a| a.map(f64::to_bits)).hash(&mut h);
            }
        }
        let key = h.finish();
        let mut cache = self.fixture_shape_cache.lock().unwrap_or_else(|e| e.into_inner());
        if let Some((k, shapes)) = cache.as_ref() {
            if *k == key {
                return shapes.clone();
            }
        }
        let shapes: Vec<FixtureShape> = sources
            .iter()
            .filter_map(|(oid, m)| {
                // A body of the file by its calculation mesh; one that cannot
                // be meshed by its box.
                let mesh = self.body_mesh(scene, *oid).ok().flatten();
                let body = m.zip(mesh).and_then(|(mid, mesh)| {
                    let world = scene.world_matrix(*oid).unwrap_or(glam::DMat4::IDENTITY);
                    // How far the mesh may be off the body: the generated box
                    // jaws are exact, the chuck (and anything else) is
                    // tessellated.
                    let deflection = if self.fixture_mesh_ids.contains(&mid) { 0.0 } else { crate::cam::machine::CHUCK_MESH_TOL_MM };
                    FixtureBody::from_mesh(&mesh.vertices, &mesh.indices, world, deflection)
                });
                match body {
                    Some(b) => Some(FixtureShape::Body(std::sync::Arc::new(b))),
                    None => world_aabb_of(scene, *oid).map(FixtureShape::Box),
                }
            })
            .collect();
        *cache = Some((key, shapes.clone()));
        shapes
    }

    pub fn fixture_mesh_ids_public(&self) -> &[MeshId] {
        &self.fixture_mesh_ids
    }

    /// Every fixture in the scene: the jaws (or the chuck's boxes) the program
    /// put there, then the bodies of the file with that role.
    pub fn fixture_ids(&self, scene: &Scene) -> Vec<CadObjectId> {
        self.fixture_objects.iter().copied().chain(scene.bodies_with_role(BodyRole::Fixture)).collect()
    }

    /// The jaws (or the chuck's boxes) the program put there.
    pub fn fixture_object_ids(&self) -> &[CadObjectId] {
        &self.fixture_objects
    }

    pub fn machine_table_object_id(&self) -> Option<CadObjectId> {
        self.machine_table_object
    }

    /// Phase 13.10: ExactKnown table BREP (visibility never changes a check);
    /// none on a plasma cutter.
    pub fn machine_table_cad_geometry(&self) -> Option<CadObstacleGeometry> {
        if self.is_plasma() {
            return None;
        }
        machine_table_cad(&self.table_aabb())
    }

    /// Phase 13.10: ExactKnown box BREPs for fixture AABBs (prismatic solids).
    pub fn fixture_cad_geometries(&self, fixture_bbs: &[Aabb]) -> Vec<CadObstacleGeometry> {
        fixture_bbs
            .iter()
            .enumerate()
            .filter_map(|(i, bb)| fixture_cad_from_aabb(bb, &format!("jaw_{i}")))
            .collect()
    }

    /// [`Self::fixture_cad_geometries`] of every fixture, in the order of
    /// [`Self::fixture_ids`]: bodies of the file by their own B-Rep, or by
    /// their box where it cannot be placed. The files live with the result.
    pub(super) fn fixture_cads(&self, scene: &Scene, boxes: &[Aabb]) -> (Vec<CadObstacleGeometry>, Vec<tempfile::NamedTempFile>) {
        let mut out = self.fixture_cad_geometries(boxes);
        let mut files = Vec::new();
        let ids = self.fixture_ids(scene);
        if out.len() != ids.len() || boxes.len() != ids.len() {
            return (out, files);
        }
        for (k, id) in ids.iter().enumerate().skip(self.fixture_objects.len()) {
            let placed = scene.get(*id).and_then(|o| o.cad_body_id).and_then(|b| {
                let shape = self.part_compare.shapes.iter().find(|(x, _)| *x == b).map(|(_, h)| h).filter(|h| h.is_present())?;
                let local = tempfile::Builder::new().prefix("cam_fixture_").suffix(".brep").tempfile().ok()?;
                std::fs::write(local.path(), shape.brep_bytes()).ok()?;
                let world = tempfile::Builder::new().prefix("cam_fixture_world_").suffix(".brep").tempfile().ok()?;
                let w = scene.world_matrix(*id)?;
                crate::cad::occt_cyl::write_transformed_brep(local.path(), world.path(), w).then_some(world)
            });
            if let Some(f) = placed {
                out[k].brep_path = f.path().to_path_buf();
                out[k].prismatic_aabb_solid = false;
                files.push(f);
            }
        }
        (out, files)
    }

    pub fn sync_machine_visibility(&mut self, scene: &mut Scene) {
        // Table shown or not: the envelope's Z follows.
        self.sync_work_envelope();
        if let Some(oid) = self.machine_table_object {
            let _ = scene.set_visible(oid, self.table_shown());
        }
        if let Some(oid) = self.chuck_object {
            let _ = scene.set_visible(oid, self.chuck_shown());
        }
        for &oid in &self.fixture_objects {
            let _ = scene.set_visible(oid, self.show_fixtures);
        }
    }
}

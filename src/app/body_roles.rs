//! What each body of the STEP file is for the machining
//! ([`BodyRole`]): given by the user, kept over a re-import of the same file,
//! stored in the project.

use crate::app::state::AppState;
use crate::cam::project::{BodyRoleRecord, CAM_PROJECT_VERSION_ROLES, CamProjectFile};
use crate::scene::object::BodyRole;
use crate::scene::object_id::CadObjectId;

/// Largest difference of a body's box to the stored one [mm].
const BOX_TOL_MM: f64 = 0.05;

/// The same body as the one of the record. Its box only where both were
/// imported in the same pose.
fn is_the_body(now: &BodyRoleRecord, was: &BodyRoleRecord, same_pose: bool) -> bool {
    let volume = match (now.volume, was.volume) {
        (Some(a), Some(b)) => (a - b).abs() <= 1e-3 * a.abs().max(b.abs()).max(1.0),
        (a, b) => a.is_none() && b.is_none(),
    };
    let place = !same_pose
        || match (&now.bounds, &was.bounds) {
            (Some(a), Some(b)) => (a.min - b.min).abs().max_element().max((a.max - b.max).abs().max_element()) <= BOX_TOL_MM,
            (a, b) => a.is_none() && b.is_none(),
        };
    (now.body, &now.name, now.faces, now.edges) == (was.body, &was.name, was.faces, was.edges) && volume && place
}

impl AppState {
    /// The objects of the bodies of the file, in its order.
    fn body_objects(&self) -> Vec<(usize, CadObjectId)> {
        let Some(doc) = self.document.as_ref() else { return Vec::new() };
        let object = |b| self.scene.objects.iter().find(|o| o.cad_body_id == Some(b)).map(|o| o.id);
        doc.bodies.iter().enumerate().filter_map(|(k, b)| Some((k, object(b.id)?))).collect()
    }

    /// Every body with its role and what tells it apart.
    pub(crate) fn body_role_records(&self) -> Vec<BodyRoleRecord> {
        let Some(doc) = self.document.as_ref() else { return Vec::new() };
        self.body_objects()
            .into_iter()
            .filter_map(|(k, id)| {
                let b = &doc.bodies[k];
                Some(BodyRoleRecord {
                    body: k,
                    name: b.name.clone(),
                    role: self.scene.get(id)?.body_role()?,
                    faces: b.faces.len(),
                    edges: b.edges.len(),
                    volume: b.volume,
                    bounds: b.bounding_box,
                })
            })
            .collect()
    }

    /// Roles right after an import: those of the same bodies before
    /// (`kept`; all of them or none), a sheet the program laid out is parts
    /// only, so are arranged files of one body each, else what the import says.
    pub(crate) fn take_import_roles(&mut self, kept: &[BodyRoleRecord]) {
        let laid_out = self.document.as_ref().is_some_and(|d| self.pending_sheet.as_ref().is_some_and(|s| s.0 == d.source_path));
        let now = self.body_role_records();
        let arranged = self
            .document
            .as_ref()
            .and_then(|d| crate::cad::arrange::record_of(&d.source_path).filter(|r| r.bodies.len() == d.bodies.len()))
            .map_or(Vec::new(), |r| r.bodies);
        // Put together from the model before: its bodies keep their roles.
        let before = self.arrange.roles.take().filter(|r| self.document.as_ref().is_some_and(|d| d.source_path == r.0 && d.bodies.len() == r.1.len()));
        let same = now.len() == kept.len() && now.iter().zip(kept).all(|(n, w)| is_the_body(n, w, false));
        for (k, id) in self.body_objects() {
            let role = match kept.iter().find(|w| same && w.body == k) {
                _ if before.as_ref().is_some_and(|b| b.1[k].is_some()) => before.as_ref().and_then(|b| b.1[k]).unwrap(),
                Some(w) => w.role,
                None if laid_out || arranged.get(k).is_some_and(|b| b.part) => BodyRole::FinishedPart,
                None => continue,
            };
            self.scene.set_body_role(id, role);
        }
    }

    /// The roles a project file brings, onto the loaded model. Returns the
    /// ones before. Files from before the roles checked every body of their
    /// part as the finished part, and still do; where the STEP file is not
    /// the one they were made with (changed, or not named), nothing is known.
    pub(crate) fn take_project_roles(&mut self, project: &CamProjectFile) -> Vec<(CadObjectId, BodyRole)> {
        let bodies = self.body_objects();
        let before: Vec<_> = bodies.iter().filter_map(|(_, id)| Some((*id, self.scene.get(*id)?.body_role()?))).collect();
        // Without a record of its part the model is whatever is loaded.
        let Some(w) = &project.workpiece else { return before };
        let now = self.body_role_records();
        // (Version 3 with roles: written by this program, every body the part.)
        let old_file = project.version < CAM_PROJECT_VERSION_ROLES
            && project.body_roles.is_empty()
            && self.workpiece_placement(std::path::Path::new("")).is_some_and(|n| n.step_blake3 == w.step_blake3 && n.step_size == w.step_size);
        for (k, id) in &bodies {
            let stored = || {
                let n = now.iter().find(|n| n.body == *k)?;
                project.body_roles.iter().find(|w| is_the_body(n, w, true)).map(|w| w.role)
            };
            let role = if old_file { BodyRole::FinishedPart } else { stored().unwrap_or(BodyRole::of_import(bodies.len())) };
            self.scene.set_body_role(*id, role);
        }
        before
    }

    /// How many bodies still need a role before there is an NC program.
    pub(crate) fn unclassified_notice(&self) -> Option<String> {
        let n = self.scene.bodies_with_role(BodyRole::Unclassified).len();
        (n > 0).then(|| t!("roles.open", n = n))
    }

    /// Give bodies of the file (or all bodies below an assembly) a role. The
    /// paths were checked against the roles before: they are dropped, and a
    /// confirmed clamping is asked for again.
    pub fn set_body_role(&mut self, ids: &[CadObjectId], role: BodyRole) {
        let mut bodies: Vec<CadObjectId> = ids.iter().flat_map(|id| self.scene.subtree_ids(*id)).collect();
        bodies.retain(|id| self.scene.get(*id).is_some_and(|o| o.cad_body_id.is_some() && o.body_role() != Some(role)));
        bodies.sort_unstable_by_key(|id| id.0);
        bodies.dedup();
        if bodies.is_empty() {
            return;
        }
        self.undoable(t!("undo.what.body_role"), |s| {
            s.drop_paths();
            for id in &bodies {
                s.scene.set_body_role(*id, role);
            }
        });
        self.cam.clamping.clear();
        self.cam.invalidate_rest_material_comparison();
        self.cam_engine.unmachined = self.scene.unmachined_bodies();
        self.meshes_dirty = true;
        self.status = t!("roles.set", n = bodies.len(), role = role.label());
        if let Some(open) = self.unclassified_notice() {
            self.status.push_str(&format!(" · {open}"));
        }
    }
}

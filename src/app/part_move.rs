//! One of several arranged parts dragged on the table with the mouse. While
//! it is dragged it is only drawn at the new place; let go, the arrangement
//! is written anew and imported, as when a part is taken away
//! ([`crate::ui::arrange`]). Nothing in the scene, the features or the stock
//! ever stands half moved. With Shift, and for every other model, the whole
//! workpiece moves ([`AppState::drag_on_table`]).

use crate::app::state::{AppState, Question};
use crate::cad::arrange::{HULL_SLACK_MM, hull_distance};
use crate::scene::object_id::CadObjectId;
use glam::DVec2;

/// Less is no move [mm].
const LEAST_MM: f64 = 0.05;

/// A piece of the arrangement: the bodies of one file.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct TablePiece {
    /// By their place in the file.
    pub bodies: std::ops::Range<usize>,
    pub objects: Vec<CadObjectId>,
    /// Outline on the table, while one of the pieces is dragged.
    pub outline: Vec<DVec2>,
}

/// What a drag begun on a part moves.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub enum PartDrag {
    #[default]
    Workpiece,
    /// The piece grabbed (Shift: the workpiece).
    Piece,
    /// Nothing: the arrangement is being made.
    Nothing,
}

/// The piece being dragged and how far it is by now.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PieceDrag {
    pub piece: usize,
    pub by: DVec2,
    pub dropped: bool,
}

impl AppState {
    /// After an import: which bodies move together.
    pub(crate) fn find_pieces(&mut self) {
        (self.viewport.pieces, self.viewport.piece_drag) = Default::default();
        let (Some(doc), Some((file, pose))) = (self.document.as_ref(), self.arranged_model()) else { return };
        let bodies = crate::cad::arrange::bodies_of_pieces(&file, pose);
        if bodies.len() < 2 || bodies.last().is_none_or(|b| b.end != doc.bodies.len()) {
            return;
        }
        let ids: Vec<_> = doc.bodies.iter().map(|b| b.id).collect();
        let of = |b: &std::ops::Range<usize>| {
            let own = |o: &&crate::scene::object::SceneObject| o.kind != crate::scene::object::ObjectKind::Assembly && o.cad_body_id.is_some_and(|x| ids[b.clone()].contains(&x));
            self.scene.objects.iter().filter(own).map(|o| o.id).collect()
        };
        self.viewport.pieces = bodies.iter().map(|b| TablePiece { bodies: b.clone(), objects: of(b), outline: Vec::new() }).collect();
    }

    /// Before the view is drawn: what a drag on a part would move.
    pub(crate) fn part_drag(&self, importing: bool) -> PartDrag {
        if self.viewport.pieces.len() < 2 || self.cam.is_plasma() || self.cam.rotary_mount.is_some() {
            PartDrag::Workpiece
        } else if importing || self.arrange.busy() || self.question.is_some() {
            PartDrag::Nothing
        } else {
            PartDrag::Piece
        }
    }

    /// After the view was drawn: shows the piece dragged, and lets it lie
    /// where it is dropped.
    pub(crate) fn drag_piece(&mut self, importing: bool) {
        let Some(d) = self.viewport.piece_drag else {
            // Shown at its new place until it is there, or called off.
            let under_way = importing || self.arrange.busy() || matches!(self.question, Some(Question::MovePart { .. }));
            if !under_way {
                self.scene.shown_moved = None;
            }
            self.viewport.pieces.iter_mut().for_each(|p| p.outline.clear());
            return;
        };
        if self.viewport.pieces.iter().all(|p| p.outline.is_empty()) {
            let outlines: Vec<_> = self.viewport.pieces.iter().map(|p| self.piece_outline(&p.objects)).collect();
            self.viewport.pieces.iter_mut().zip(outlines).for_each(|(p, o)| p.outline = o);
        }
        let wrong = self.piece_lies_wrong(d.piece, d.by);
        self.scene.shown_moved = self.viewport.pieces.get(d.piece).map(|p| crate::scene::scene::ShownMoved { objects: p.objects.clone(), by: d.by.extend(0.0), wrong });
        if wrong {
            self.status = t!("arrange.move_wrong", gap = crate::i18n::units::shown(format!("{:.1} mm", self.arrange.gap())));
        } else if !d.dropped {
            self.status = t!("arrange.move_by", dx = format!("{:+.1}", d.by.x), dy = format!("{:+.1}", d.by.y));
        }
        if !d.dropped {
            // The button went to something else (turning the view).
            if self.viewport.orbit.table_move.is_none() {
                self.viewport.piece_drag = None;
                self.status = t!("arrange.move_aborted").into();
            }
            return;
        }
        self.viewport.piece_drag = None;
        if wrong || d.by.length() < LEAST_MM {
            self.scene.shown_moved = None;
            return;
        }
        let (Some(doc), Some((model, _)), Some(p)) = (self.document.as_ref(), self.arranged_model(), self.viewport.pieces.get(d.piece)) else { return };
        let bodies: Vec<usize> = p.bodies.clone().collect();
        let names = doc.bodies[p.bodies.clone()].iter().map(|b| b.name.as_str()).collect::<Vec<_>>().join(", ");
        if self.something_made() {
            self.question = Some(Question::MovePart { model, bodies, names, by: d.by });
        } else {
            self.arrange.move_bodies(bodies, model, d.by);
        }
    }

    /// Stock, plan or clampings there are: a change of the parts drops them.
    pub(crate) fn something_made(&self) -> bool {
        !self.cam_engine.operations.is_empty() || self.cam.stock.is_some() || !self.clampings.is_empty()
    }

    /// Outline of a piece on the table.
    fn piece_outline(&self, objects: &[CadObjectId]) -> Vec<DVec2> {
        let mut points = Vec::new();
        for o in objects.iter().filter_map(|id| self.scene.get(*id)) {
            let (Some(mesh), Some(world)) = (o.mesh_id.and_then(|m| self.scene.render_meshes.get(&m)), self.scene.world_matrix(o.id)) else { continue };
            points.extend(mesh.vertices.iter().map(|v| {
                let p = world.transform_point3(*v);
                (p.x, p.y)
            }));
        }
        crate::geometry::polygon::convex_hull(&points).into_iter().map(DVec2::from).collect()
    }

    /// Moved by `by` the piece lies too close to another one or not on the
    /// table. Only to show it at once: the arrangement checks again.
    fn piece_lies_wrong(&self, piece: usize, by: DVec2) -> bool {
        let clear = self.arrange.clear() - 1e-3;
        let pieces = &self.viewport.pieces;
        let Some(own) = pieces.get(piece).filter(|p| p.outline.len() > 2) else { return true };
        let own: Vec<DVec2> = own.outline.iter().map(|p| *p + by).collect();
        let table = self.cam.table_aabb();
        let on = |p: &DVec2| (*p - table.min.truncate()).min(table.max.truncate() - *p).min_element() >= HULL_SLACK_MM - 1e-3;
        !own.iter().all(on) || pieces.iter().enumerate().any(|(i, p)| i != piece && (p.outline.len() < 3 || hull_distance(&own, &p.outline) < clear))
    }

    /// After the import of an arrangement in which one part was moved: the
    /// others lie where they did, not in the middle of the table again.
    pub(crate) fn lay_as_moved(&mut self) {
        let Some((file, body, at)) = self.arrange.lies.take() else { return };
        if self.arranged_model().is_none_or(|m| m.0 != file) {
            return;
        }
        if let Some(now) = self.body_corner(body) {
            let d = at - now;
            self.move_model_xy(d.x, d.y);
            // The view stays as well.
            self.viewport.fitted_once = true;
        }
    }

    /// Lower left corner of a body (by its place in the file) on the table.
    pub(crate) fn body_corner(&self, body: usize) -> Option<DVec2> {
        let id = self.document.as_ref()?.bodies.get(body)?.id;
        let o = self.scene.objects.iter().find(|o| o.cad_body_id == Some(id) && o.kind != crate::scene::object::ObjectKind::Assembly)?;
        Some(crate::cam::CamSession::union_cad_aabb(&self.scene, &[o.id])?.min.truncate())
    }
}

use crate::renderer::camera::Camera;
use crate::scene::object_id::CadObjectId;
use glam::{DVec2, DVec3};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum DragMode {
    #[default]
    None,
    Orbit,
    Pan,
    /// Left-drag workpiece on the table XY plane.
    MoveOnTable,
}

#[derive(Debug, Clone, Copy)]
pub struct TableMoveDrag {
    pub object_id: CadObjectId,
    /// Last ray∩table hit (world XY at table top Z).
    pub last_hit: DVec3,
    /// Only this piece of the arrangement ([`crate::app::part_move`]).
    pub piece: Option<usize>,
}

#[derive(Debug, Default)]
pub struct OrbitController {
    pub drag: DragMode,
    pub table_move: Option<TableMoveDrag>,
}

impl OrbitController {
    pub fn begin_orbit(&mut self) {
        self.drag = DragMode::Orbit;
        self.table_move = None;
    }

    pub fn begin_pan(&mut self) {
        self.drag = DragMode::Pan;
        self.table_move = None;
    }

    pub fn begin_table_move(&mut self, object_id: CadObjectId, hit: DVec3, piece: Option<usize>) {
        self.drag = DragMode::MoveOnTable;
        self.table_move = Some(TableMoveDrag {
            object_id,
            last_hit: hit,
            piece,
        });
    }

    pub fn end(&mut self) {
        self.drag = DragMode::None;
        self.table_move = None;
    }

    pub fn on_drag(&mut self, camera: &mut Camera, delta: DVec2, viewport: DVec2) {
        match self.drag {
            DragMode::Orbit => {
                let sens = 0.005;
                camera.orbit(DVec2::new(delta.x * sens, delta.y * sens));
            }
            DragMode::Pan => camera.pan(delta, viewport),
            DragMode::MoveOnTable | DragMode::None => {}
        }
    }

    /// `scroll_y` > 0 zooms in (closer). Magnitude comes from egui scroll delta.
    /// Wheel zoom; `at`: the pointer (NDC, y up) and the view's aspect —
    /// the zoom goes towards it; `None`: towards the centre.
    pub fn on_scroll(camera: &mut Camera, scroll_y: f64, at: Option<(glam::DVec2, f64)>) {
        if scroll_y.abs() < 1e-6 {
            return;
        }
        // ~0.1% per egui scroll unit → roughly 2–4% per typical wheel notch.
        let factor = (1.0 - scroll_y * 0.001).clamp(0.94, 1.06);
        match at {
            Some((ndc, aspect)) => camera.zoom_at(factor, ndc, aspect),
            None => camera.zoom(factor),
        }
    }
}

//! Display switches of the Setup window: kept over restarts, and the same state
//! as the visibility boxes of the browser. Display only — no check reads them.

use crate::cam::session::CamSession;
use crate::scene::object_id::CadObjectId;
use crate::scene::scene::Scene;

macro_rules! display_settings {
    ($($name:ident),* $(,)?) => {
        /// A missing entry (older file) keeps the program default.
        #[derive(Debug, Clone, Default, PartialEq, serde::Serialize, serde::Deserialize)]
        #[serde(default)]
        pub struct DisplaySettings {
            $(pub $name: Option<bool>,)*
            /// Rest material raster while playing (rays per cell).
            pub live_rest_rays: Option<usize>,
        }

        impl DisplaySettings {
            pub fn of(cam: &CamSession) -> Self {
                Self { $($name: Some(cam.$name),)* live_rest_rays: Some(cam.live_rest_rays) }
            }

            pub fn apply(&self, cam: &mut CamSession) {
                $(if let Some(v) = self.$name { cam.$name = v; })*
                if let Some(v) = self.live_rest_rays { cam.live_rest_rays = v.clamp(1, 9); }
            }
        }
    };
}

display_settings!(
    show_tool_mesh,
    show_tool_holder,
    show_tool_preview,
    show_stock,
    show_stock_wire_reference,
    show_machine_table,
    show_fixtures,
    show_machining_progress,
    show_collision_zone,
    show_remaining_mesh,
    rest_fine_display,
    rest_compare_colors,
    show_heightfield_wire,
    show_occupancy,
    show_deviation_overlay,
    show_octree,
    show_path_scan_markers,
    show_collisions,
    show_clearance_warnings,
    show_uncertain_collisions,
    show_collision_segments,
    show_program_stops,
    show_tool_changes,
    show_feed_colors,
    show_wcs,
);

impl CamSession {
    /// Show / hide one scene object. Objects that have a switch in the Setup
    /// window move that switch, so the choice survives every rebuild. Returns
    /// `true` when the rest material was rebuilt (GPU sync needed).
    pub fn set_object_visible(&mut self, scene: &mut Scene, id: CadObjectId, vis: bool) -> bool {
        if self.remaining_object_id() == Some(id) {
            return self.set_remaining_visible(scene, vis);
        }
        if self.is_machine_table(id) {
            self.show_machine_table = vis;
            self.sync_machine_visibility(scene);
        } else if self.fixture_object_ids().contains(&id) {
            // All clamping elements share one switch.
            self.show_fixtures = vis;
            self.sync_machine_visibility(scene);
        } else if self.is_holder(id) {
            self.show_tool_holder = vis;
            // The holder is only drawn together with the tool.
            self.show_tool_mesh |= vis;
        } else if self
            .active_tool
            .is_some_and(|t| self.tool_objects.get(&t) == Some(&id))
        {
            self.show_tool_mesh = vis;
        } else if self.stock_object == Some(id) {
            self.show_stock = vis;
        }
        let _ = scene.set_visible(id, vis);
        false
    }

    /// Fine / coarse rest material display: the volume is built again (the
    /// material state is the same, only the display rays change).
    pub fn set_rest_fine_display(&mut self, scene: &mut Scene, fine: bool) -> bool {
        self.rest_fine_display = fine;
        crate::cam::rest_volume3d::set_fine_display(fine);
        self.rebuild_heightfield(true);
        self.show_remaining_mesh && self.push_remaining_mesh(scene)
    }

    /// Switch of the rest material: off hides it, on rebuilds it.
    pub fn set_remaining_visible(&mut self, scene: &mut Scene, vis: bool) -> bool {
        self.show_remaining_mesh = vis;
        if vis {
            self.rebuild_heightfield(false);
            return self.push_remaining_mesh(scene);
        }
        if let Some(oid) = self.remaining_object_id() {
            let _ = scene.set_visible(oid, false);
        }
        false
    }
}

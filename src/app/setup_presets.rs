//! Named setups: the settings of the setup window saved under a name of the
//! user's (`setups/<name>.json` in the data folder) and loaded when needed.
//!
//! Kept: the machine profile (machine, spindle, axes, control, tool change,
//! travel, chuck, tapping, arcs, plasma), the default holder, the safety
//! settings, the import placement, the rotary clamping of the part, the
//! display switches and the raster. Not kept: what belongs to the part or
//! the project (sacrificial plate, confirmed clamping, work offset origin)
//! and what belongs to the program (language, update check).

use crate::app::state::AppState;
use crate::cam::display_settings::DisplaySettings;
use crate::cam::tool_library::MachineProfile;
use serde::{Deserialize, Serialize};
use std::path::{Path, PathBuf};

/// Folder of the setups in the data folder.
pub const SETUPS: &str = "setups";

/// `setups` of the data folder.
pub fn dir() -> Option<PathBuf> {
    Some(crate::cam::tool_library::data_dir()?.join(SETUPS))
}

/// One saved setup. A missing entry (older file) leaves the setting as it is.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
#[serde(default)]
pub struct SetupPreset {
    pub machine: Option<MachineProfile>,
    pub default_holder: Option<String>,
    // Safety.
    pub clearance_enabled: Option<bool>,
    pub clearance_z: Option<f64>,
    pub clearance_offset: Option<f64>,
    pub show_clearance_plane: Option<bool>,
    /// `Some(None)`: one tool diameter.
    pub entry_outside_clearance: Option<Option<f64>>,
    pub show_keepouts: Option<bool>,
    pub show_material_islands: Option<bool>,
    pub show_uncertain: Option<bool>,
    // Travel limits.
    pub work_envelope_enabled: Option<bool>,
    pub show_work_envelope: Option<bool>,
    // Import and the part in the chuck.
    pub place_on_table_on_import: Option<bool>,
    pub mount_clamp_len: Option<f64>,
    pub mount_flip: Option<bool>,
    // Display and raster.
    pub display: Option<DisplaySettings>,
    pub heightfield_resolution: Option<usize>,
    pub occupancy_resolution: Option<usize>,
    pub octree_max_depth: Option<u8>,
}

impl SetupPreset {
    /// The settings of the setup window now.
    pub fn of(state: &AppState) -> Self {
        let c = &state.cam;
        Self {
            machine: Some(c.tool_library.machine.clone()),
            default_holder: Some(c.tool_library.default_holder.clone()),
            clearance_enabled: Some(c.clearance_enabled),
            clearance_z: Some(c.clearance_z),
            clearance_offset: Some(c.clearance_offset),
            show_clearance_plane: Some(c.show_clearance_plane),
            entry_outside_clearance: Some(c.entry_outside_clearance),
            show_keepouts: Some(c.show_keepouts),
            show_material_islands: Some(c.show_material_islands),
            show_uncertain: Some(c.show_uncertain),
            work_envelope_enabled: Some(c.work_envelope_enabled),
            show_work_envelope: Some(c.show_work_envelope),
            place_on_table_on_import: Some(state.place_on_table_on_import),
            mount_clamp_len: Some(state.mount_clamp_len),
            mount_flip: Some(state.mount_flip),
            display: Some(DisplaySettings::of(c)),
            heightfield_resolution: Some(c.heightfield_resolution),
            occupancy_resolution: Some(c.occupancy_resolution),
            octree_max_depth: Some(c.octree_max_depth),
        }
    }

    /// Takes the settings over: the machine, the tools of the session, the
    /// scene and the material raster follow. Returns notes (a default
    /// holder that is not in the library is left as it is).
    pub fn apply(&self, state: &mut AppState) -> Vec<String> {
        let mut notes = Vec::new();
        if let Some(h) = &self.default_holder {
            if h.is_empty() || state.cam.tool_library.holder(h).is_some() {
                state.cam.tool_library.default_holder = h.clone();
            } else {
                notes.push(t!("setup.preset.no_holder", name = h.as_str()));
            }
        }
        if let Some(m) = &self.machine {
            let kin_before = state.cam.tool_library.machine.kinematics;
            state.cam.tool_library.machine = m.clone();
            if state.cam_engine.outer_contour_order != m.outer_contour_order {
                state.cam_engine.outer_contour_order = m.outer_contour_order;
                state.cam_engine.recompute_order();
            }
            if m.kinematics != kin_before {
                state.cam_engine.machine_kinematics = m.kinematics;
                state.cam_engine.machine_kinematics.part_off_axis = state.cam.rotary_mount.is_none();
                notes.push(t!("setup.axes_changed").to_string());
            }
        }
        // Saves the library, refreshes the tools, the envelope, the torch and
        // the machine table.
        let status_before = std::mem::take(&mut state.status);
        crate::ui::setup_window::library_changed(state);
        if !state.status.is_empty() {
            notes.push(std::mem::take(&mut state.status));
        }
        state.status = status_before;
        self.apply_values(state);
        // The scene follows (as when a project is loaded).
        let c = &mut state.cam;
        c.sync_chuck_object(&mut state.scene);
        notes.extend(state.follow_chuck());
        let c = &mut state.cam;
        c.sync_work_envelope();
        c.clear_collision_diagnostic();
        crate::cam::rest_volume3d::set_fine_display(c.rest_fine_display);
        c.rebuild_heightfield(true);
        if c.show_remaining_mesh {
            let _ = c.push_remaining_mesh(&mut state.scene);
        } else if let Some(oid) = c.remaining_object_id() {
            let _ = state.scene.set_visible(oid, false);
        }
        if let Some(oid) = c.stock_object {
            let _ = state.scene.set_visible(oid, c.show_stock);
        }
        if c.show_occupancy {
            c.rebuild_occupancy();
        }
        if c.show_octree {
            let _ = c.request_octree_async();
        }
        c.sync_machine_visibility(&mut state.scene);
        c.remaining_mesh_gpu_dirty = true;
        c.tool_mesh_gpu_dirty = true;
        c.machine_mesh_gpu_dirty = true;
        state.meshes_dirty = true;
        notes
    }

    /// The settings of the setup window that neither the tool library nor
    /// the other program settings keep: safety, travel limits, raster
    /// (kept in the program settings, taken again at the next start).
    pub fn values(state: &AppState) -> Self {
        let all = Self::of(state);
        Self {
            clearance_enabled: all.clearance_enabled,
            clearance_z: all.clearance_z,
            clearance_offset: all.clearance_offset,
            show_clearance_plane: all.show_clearance_plane,
            show_keepouts: all.show_keepouts,
            show_material_islands: all.show_material_islands,
            show_uncertain: all.show_uncertain,
            work_envelope_enabled: all.work_envelope_enabled,
            show_work_envelope: all.show_work_envelope,
            heightfield_resolution: all.heightfield_resolution,
            occupancy_resolution: all.occupancy_resolution,
            octree_max_depth: all.octree_max_depth,
            ..Self::default()
        }
    }

    /// Sets the values it holds (no machine, no scene work).
    pub fn apply_values(&self, state: &mut AppState) {
        let c = &mut state.cam;
        let set = |v: &mut bool, from: Option<bool>| {
            if let Some(f) = from {
                *v = f;
            }
        };
        set(&mut c.clearance_enabled, self.clearance_enabled);
        if let Some(z) = self.clearance_z {
            c.clearance_z = z.clamp(-50.0, 500.0);
        }
        if let Some(o) = self.clearance_offset {
            c.clearance_offset = o.clamp(0.0, 500.0);
        }
        set(&mut c.show_clearance_plane, self.show_clearance_plane);
        if let Some(e) = self.entry_outside_clearance {
            c.entry_outside_clearance = e.map(|v| v.clamp(0.0, 100.0));
        }
        set(&mut c.show_keepouts, self.show_keepouts);
        set(&mut c.show_material_islands, self.show_material_islands);
        set(&mut c.show_uncertain, self.show_uncertain);
        set(&mut c.work_envelope_enabled, self.work_envelope_enabled);
        set(&mut c.show_work_envelope, self.show_work_envelope);
        if let Some(d) = &self.display {
            d.apply(c);
        }
        if let Some(r) = self.heightfield_resolution {
            c.heightfield_resolution = r.clamp(16, 96);
        }
        if let Some(r) = self.occupancy_resolution {
            c.occupancy_resolution = r.clamp(8, 32);
        }
        if let Some(d) = self.octree_max_depth {
            c.octree_max_depth = d.clamp(2, 7);
        }
        set(&mut state.place_on_table_on_import, self.place_on_table_on_import);
        if let Some(l) = self.mount_clamp_len {
            state.mount_clamp_len = l.clamp(0.0, 500.0);
        }
        set(&mut state.mount_flip, self.mount_flip);
    }
}

/// The one named setup in the data folder, if there is exactly one.
pub fn only_one() -> Option<(String, SetupPreset)> {
    let dir = dir()?;
    match list(&dir).as_slice() {
        [name] => load(&dir, name).ok().map(|p| (name.clone(), p)),
        _ => None,
    }
}

/// Why `name` cannot be the name of a setup, if so.
pub fn name_error(name: &str) -> Option<String> {
    let n = name.trim();
    if n.is_empty() {
        return Some(t!("setup.preset.name_empty").into());
    }
    if n.starts_with('.') || n.chars().any(|c| matches!(c, '/' | '\\' | ':' | '*' | '?' | '"' | '<' | '>' | '|') || c.is_control()) {
        return Some(t!("setup.preset.name_invalid").into());
    }
    None
}

fn file(dir: &Path, name: &str) -> PathBuf {
    dir.join(format!("{}.json", name.trim()))
}

/// The saved setups in `dir`, sorted by name.
pub fn list(dir: &Path) -> Vec<String> {
    let mut names: Vec<String> = std::fs::read_dir(dir)
        .into_iter()
        .flatten()
        .flatten()
        .filter_map(|e| e.file_name().to_str().and_then(|n| n.strip_suffix(".json")).map(String::from))
        .filter(|n| name_error(n).is_none())
        .collect();
    names.sort_by_key(|n| n.to_lowercase());
    names
}

pub fn exists(dir: &Path, name: &str) -> bool {
    file(dir, name).is_file()
}

/// Saves `preset` as `name` (an existing one is replaced).
pub fn save(dir: &Path, name: &str, preset: &SetupPreset) -> Result<(), String> {
    if let Some(e) = name_error(name) {
        return Err(e);
    }
    let fail = |e: &dyn std::fmt::Display| t!("setup.preset.save_error", name = name.trim(), e = e.to_string());
    std::fs::create_dir_all(dir).map_err(|e| fail(&e))?;
    let text = serde_json::to_string_pretty(preset).map_err(|e| fail(&e))?;
    // Written beside it, then moved: a failed write leaves the old file.
    let path = file(dir, name);
    let tmp = path.with_extension("json.tmp");
    std::fs::write(&tmp, text).map_err(|e| fail(&e))?;
    std::fs::rename(&tmp, &path).map_err(|e| fail(&e))
}

pub fn load(dir: &Path, name: &str) -> Result<SetupPreset, String> {
    let fail = |e: &dyn std::fmt::Display| t!("setup.preset.load_error", name = name.trim(), e = e.to_string());
    let text = std::fs::read_to_string(file(dir, name)).map_err(|e| fail(&e))?;
    serde_json::from_str(&text).map_err(|e| fail(&e))
}

pub fn delete(dir: &Path, name: &str) -> Result<(), String> {
    std::fs::remove_file(file(dir, name)).map_err(|e| t!("setup.preset.delete_error", name = name.trim(), e = e.to_string()))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn temp_dir(tag: &str) -> PathBuf {
        let d = std::env::temp_dir().join(format!("cam-setups-{tag}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        d
    }

    #[test]
    fn names_of_setups() {
        assert!(name_error("Fräse LinuxCNC 4-Achs").is_none());
        for bad in ["", "  ", ".versteckt", "a/b", "a\\b", "a:b", "x?"] {
            assert!(name_error(bad).is_some(), "{bad:?}");
        }
    }

    #[test]
    fn a_setup_is_saved_listed_loaded_and_deleted() {
        let dir = temp_dir("io");
        let mut state = AppState::default();
        state.cam.tool_library.machine.name = "Grbl-Fräse".into();
        state.cam.tool_library.machine.post = "grbl".into();
        state.cam.tool_library.machine.nc_unit = crate::cam::nc_post::NcUnit::Inch;
        state.cam.clearance_z = 42.0;
        state.cam.entry_outside_clearance = Some(7.5);
        state.cam.show_wcs = false;
        state.cam.heightfield_resolution = 40;
        state.mount_flip = true;
        save(&dir, " Grbl ", &SetupPreset::of(&state)).unwrap();
        save(&dir, "LinuxCNC", &SetupPreset::of(&AppState::default())).unwrap();
        assert_eq!(list(&dir), ["Grbl", "LinuxCNC"]);
        assert!(exists(&dir, "Grbl") && !exists(&dir, "Mach3"));
        assert!(save(&dir, "a/b", &SetupPreset::default()).is_err());

        // Loaded into another state: every setting comes back.
        let mut other = AppState::default();
        let notes = load(&dir, "Grbl").unwrap().apply(&mut other);
        assert!(notes.iter().all(|n| !n.contains("Halter")), "{notes:?}");
        let m = &other.cam.tool_library.machine;
        assert_eq!((m.name.as_str(), m.post.as_str()), ("Grbl-Fräse", "grbl"));
        assert_eq!(m.nc_unit, crate::cam::nc_post::NcUnit::Inch);
        assert_eq!(other.cam.clearance_z, 42.0);
        assert_eq!(other.cam.entry_outside_clearance, Some(7.5));
        assert!(!other.cam.show_wcs && other.mount_flip);
        assert_eq!(other.cam.heightfield_resolution, 40);

        // An older file without entries leaves the settings as they are.
        std::fs::write(dir.join("alt.json"), r#"{"clearance_z": 12.0}"#).unwrap();
        load(&dir, "alt").unwrap().apply(&mut other);
        assert_eq!(other.cam.clearance_z, 12.0);
        assert_eq!(other.cam.tool_library.machine.post, "grbl");
        assert!(load(&dir, "fehlt").is_err());

        delete(&dir, "Grbl").unwrap();
        assert_eq!(list(&dir), ["alt", "LinuxCNC"]);
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// 2026-12-20: what the program settings keep of the setup window over
    /// a restart — safety, travel limits, raster (the machine stays in the
    /// tool library) — comes back as it was left, through serde (the program settings
    /// write it as RON).
    #[test]
    fn the_setup_as_left_comes_back_at_the_next_start() {
        let mut state = AppState::default();
        state.cam.clearance_z = 75.0;
        state.cam.clearance_offset = 3.0;
        state.cam.show_work_envelope = false;
        state.cam.work_envelope_enabled = false;
        state.cam.octree_max_depth = 6;
        state.cam.tool_library.machine.name = "nicht hier".into();
        let kept = SetupPreset::values(&state);
        assert!(kept.machine.is_none() && kept.default_holder.is_none() && kept.display.is_none());
        let text = serde_json::to_string(&kept).unwrap();
        let back: SetupPreset = serde_json::from_str(&text).unwrap();
        let mut next = AppState::default();
        assert_eq!(next.cam.clearance_z, 20.0);
        back.apply_values(&mut next);
        assert_eq!((next.cam.clearance_z, next.cam.clearance_offset, next.cam.octree_max_depth), (75.0, 3.0, 6));
        assert!(!next.cam.show_work_envelope && !next.cam.work_envelope_enabled);
        assert_ne!(next.cam.tool_library.machine.name, "nicht hier");
    }

    /// 2026-12-30: a safe height set by hand is not lost with the next stock
    /// nor at the next start: its distance above the stock is kept.
    #[test]
    fn a_safe_height_set_by_hand_stays() {
        use glam::DVec3;
        let stock = |h: f64| crate::geometry::bounding_box::Aabb { min: DVec3::ZERO, max: DVec3::new(50.0, 40.0, h) };
        let mut state = AppState::default();
        state.cam.set_stock_from_aabb(&mut state.scene, stock(10.0), 0.0).unwrap();
        assert_eq!(state.cam.clearance_z, 15.0);
        state.cam.set_clearance_z(22.0);
        assert_eq!(state.cam.clearance_offset, 12.0);
        let mut next = AppState::default();
        SetupPreset::values(&state).apply_values(&mut next);
        next.cam.set_stock_from_aabb(&mut next.scene, stock(30.0), 0.0).unwrap();
        assert_eq!((next.cam.clearance_z, next.cam.clearance_offset), (42.0, 12.0));
        // The distance moves the height at once.
        next.cam.set_clearance_offset(3.0);
        assert_eq!(next.cam.clearance_z, 33.0);
    }

    /// A new installation shows neither keep-outs nor islands (2026-12-24);
    /// what the user switched on is kept over the next start.
    #[test]
    fn keepouts_and_islands_are_off_until_switched_on() {
        let mut s = AppState::new();
        assert!(!s.cam.show_keepouts && !s.cam.show_material_islands && s.cam.show_uncertain);
        s.cam.show_keepouts = true;
        let kept = SetupPreset::values(&s);
        let mut next = AppState::new();
        kept.apply_values(&mut next);
        assert!(next.cam.show_keepouts && !next.cam.show_material_islands);
    }
}

//! Analytic volumes, CenterInside uncertainty, OCCT feasibility notes.

#[cfg(test)]
use crate::cam::stock::StockBox;
#[cfg(test)]
use crate::geometry::bounding_box::Aabb;
#[cfg(test)]
use glam::DVec3;

use super::tool_sweep_reference::HighResResult;

/// Max distance from cell centre to a corner (CenterInside classification uncertainty).
///
/// Not a bound on absolute volume error.
pub fn center_inside_e_max(hx: f64, hy: f64, hz: f64) -> f64 {
    0.5 * (hx * hx + hy * hy + hz * hz).sqrt()
}

/// Documented actual raster vs requested cell (Phase 12.7).
#[derive(Debug, Clone)]
pub struct RasterResolutionInfo {
    pub requested_cell_mm: f64,
    pub max_cells_per_axis: usize,
    pub actual_hx_mm: f64,
    pub actual_hy_mm: f64,
    pub actual_hz_mm: f64,
    pub nx: usize,
    pub ny: usize,
    pub nz: usize,
    pub cell_count: usize,
    pub occupied_count: usize,
    pub occupied_bytes: usize,
    pub max_axis: usize,
    pub e_max_mm: f64,
    pub capped: bool,
}

impl RasterResolutionInfo {
    #[cfg(test)]
    pub fn from_plan(
        bounds: &Aabb,
        requested_cell_mm: f64,
        max_cells_per_axis: usize,
        occupied_count: usize,
    ) -> Self {
        let (nx, ny, nz, cell, capped) =
            StockBox::plan_occupancy_dims(bounds, requested_cell_mm.max(0.25), max_cells_per_axis);
        let cell_count = nx * ny * nz;
        Self {
            requested_cell_mm,
            max_cells_per_axis,
            actual_hx_mm: cell.x,
            actual_hy_mm: cell.y,
            actual_hz_mm: cell.z,
            nx,
            ny,
            nz,
            cell_count,
            occupied_count,
            occupied_bytes: cell_count, // bool ≈ 1 byte
            max_axis: nx.max(ny).max(nz),
            e_max_mm: center_inside_e_max(cell.x, cell.y, cell.z),
            capped,
        }
    }
}

#[derive(Debug, Clone)]
pub struct AnalyticRefReport {
    pub label: &'static str,
    pub analytic_removed_mm3: f64,
    pub sim_removed_mm3: f64,
    pub abs_err: f64,
    pub rel_err: f64,
    pub cell_mm: f64,
    pub method: &'static str,
}

impl AnalyticRefReport {
    #[cfg(test)]
    pub fn flat_end_cylinder(analytic: f64, sim_removed: f64, cell_mm: f64) -> Self {
        let abs_err = (sim_removed - analytic).abs();
        let rel_err = if analytic > 1e-12 {
            abs_err / analytic
        } else {
            0.0
        };
        Self {
            label: "FlatEnd_static_cylinder",
            analytic_removed_mm3: analytic,
            sim_removed_mm3: sim_removed,
            abs_err,
            rel_err,
            cell_mm,
            method: "analytic_pi_r2_flute",
        }
    }

    #[cfg(test)]
    pub fn ball_nose_solid(analytic: f64, sim_removed: f64, cell_mm: f64) -> Self {
        let abs_err = (sim_removed - analytic).abs();
        let rel_err = if analytic > 1e-12 {
            abs_err / analytic
        } else {
            0.0
        };
        Self {
            label: "BallNose_static_solid",
            analytic_removed_mm3: analytic,
            sim_removed_mm3: sim_removed,
            abs_err,
            rel_err,
            cell_mm,
            method: "analytic_hemi_plus_flute_cylinder",
        }
    }
}

#[derive(Debug, Clone)]
pub struct HighResSweepRefReport {
    pub label: String,
    pub reference: HighResResult,
    pub sim_removed_mm3: f64,
    pub abs_err: f64,
    pub rel_err: f64,
    pub sim_cell_mm: [f64; 3],
    pub sim_grid: [usize; 3],
    pub notes: String,
}

impl HighResSweepRefReport {
    #[cfg(test)]
    pub fn compare(
        label: impl Into<String>,
        reference: HighResResult,
        sim_removed: f64,
        sim_cell: DVec3,
        sim_grid: [usize; 3],
        notes: impl Into<String>,
    ) -> Self {
        let abs_err = (sim_removed - reference.removed_mm3).abs();
        let rel_err = if reference.removed_mm3 > 1e-9 {
            abs_err / reference.removed_mm3
        } else if sim_removed < 1e-9 {
            0.0
        } else {
            1.0
        };
        Self {
            label: label.into(),
            reference,
            sim_removed_mm3: sim_removed,
            abs_err,
            rel_err,
            sim_cell_mm: [sim_cell.x, sim_cell.y, sim_cell.z],
            sim_grid,
            notes: notes.into(),
        }
    }
}

/// Documented OCCT sweep / boolean readiness for this codebase.
#[derive(Debug, Clone)]
pub struct OcctFeasibility {
    pub has_brep_import: bool,
    pub has_prim_cylinder_cone: bool,
    pub has_boolean_cut_fuse: bool,
    pub has_pipe_sweep: bool,
    pub has_volume_props: bool,
    pub usable_for_toolpath_sweep_ref: bool,
    pub summary: &'static str,
}

impl OcctFeasibility {
    #[cfg(test)]
    /// Current cam-develop native bridge inventory (Phase 12.2).
    pub fn probe_static() -> Self {
        // Existing cxx bridge: BREP read, cylinder/cone queries, MakeCone/MakeCylinder writers.
        // No BRepAlgoAPI_Cut/Fuse, no BRepOffsetAPI_MakePipe, no GProp volume export in FFI.
        Self {
            has_brep_import: true,
            has_prim_cylinder_cone: true,
            has_boolean_cut_fuse: false,
            has_pipe_sweep: false,
            has_volume_props: false,
            usable_for_toolpath_sweep_ref: false,
            summary: "OCCT BREP import + prims available; no boolean/sweep/volume FFI — \
                      toolpath sweep reference uses independent high-res geometric sampling \
                      (not Occupancy carve). Do not claim OCCT-Boolean STEP verification.",
        }
    }
}

//! Baugruppen-/Solid-Extraktion aus STEP.
//!
//! Primary path: high-level `Shape::read_step`.
//! Multi-solid explode: BREP round-trip + `TopExp::MapShapes` (never
//! `STEPControl_Reader` a second time — that path aborted with
//! `Standard_OutOfRange` on many AP214/AP242 files).

use crate::cad::geometry::CadShapeKind;
use crate::cad::kernel::CadError;
use cxx::UniquePtr;
use opencascade::primitives::{Shape, ShapeType};
use opencascade_sys as ffi;
use std::path::Path;

/// Root shape plus one or more body shapes extracted from a STEP file.
pub struct StepAssemblyShapes {
    pub root: Shape,
    pub root_kind: CadShapeKind,
    pub bodies: Vec<Shape>,
}

#[cfg(test)]
pub fn load_step_assembly(path: &Path) -> Result<StepAssemblyShapes, CadError> {
    load_step_assembly_posed(path, None)
}

/// [`load_step_assembly`] with the whole model placed by `pose` (rotation +
/// translation, applied to the B-Rep right after reading — the part as if
/// modelled in that position).
pub fn load_step_assembly_posed(path: &Path, pose: Option<glam::DMat4>) -> Result<StepAssemblyShapes, CadError> {
    stage(path, "read_step");
    let mut root = crate::cad::step_io::read_step(path).map_err(|e| CadError::StepRead(e.to_string()))?;
    if let Some(m) = pose.filter(|m| *m != glam::DMat4::IDENTITY) {
        let dir = tempfile::tempdir().map_err(|e| CadError::Other(e.to_string()))?;
        let (a, b) = (dir.path().join("pose_in.brep"), dir.path().join("pose_out.brep"));
        root.write_brep_text(&a).map_err(|e| CadError::Other(e.to_string()))?;
        if !crate::cad::occt_cyl::write_transformed_brep(&a, &b, m) {
            return Err(CadError::Other(t!("cad.pose_transform_failed").into()));
        }
        root = Shape::read_brep_text(&b).map_err(|e| CadError::Other(e.to_string()))?;
        stage(path, "posed");
    }
    let root_kind = shape_kind_of(&root);
    stage(path, &format!("root_kind={root_kind:?}"));

    let bodies = match try_explode_solids_via_brep(&root) {
        Ok(bodies) if !bodies.is_empty() => {
            stage(path, &format!("exploded_solids={}", bodies.len()));
            bodies
        }
        Ok(_) | Err(_) => {
            stage(path, "fallback_single_body");
            vec![root_duplicate_via_brep(&root)?]
        }
    };

    stage(path, "assembly_ok");
    Ok(StepAssemblyShapes {
        root,
        root_kind,
        bodies,
    })
}

/// Explode solids from a BREP snapshot of `root` (no second STEP parse). A
/// single one comes with whatever else the root holds.
fn try_explode_solids_via_brep(root: &Shape) -> Result<Vec<Shape>, CadError> {
    let mut solids = solids_of(root)?;
    if solids.len() == 1 {
        solids = vec![root_duplicate_via_brep(root)?];
    }
    Ok(solids)
}

/// The solids of a shape alone, in the order of the import's bodies.
pub fn solids_of(root: &Shape) -> Result<Vec<Shape>, CadError> {
    if shape_kind_of(root) == CadShapeKind::Solid {
        return Ok(vec![root_duplicate_via_brep(root)?]);
    }

    let dir = tempfile::tempdir().map_err(|e| CadError::Other(e.to_string()))?;
    let brep_path = dir.path().join("explode_root.brep");
    root.write_brep_text(&brep_path)
        .map_err(|e| CadError::Other(e.to_string()))?;

    let raw = ffi::b_rep_tools::read(brep_path.to_string_lossy().to_string());
    if raw.is_null() {
        return Err(CadError::Other(
            t!("cad.brep_read_explode").into(),
        ));
    }
    let solids = collect_solid_ptrs(raw.as_ref().expect("brep root"));
    if solids.is_empty() {
        return Ok(vec![]);
    }

    solids
        .iter()
        .enumerate()
        .map(|(i, solid)| solid_to_shape(solid.as_ref().expect("solid"), i))
        .collect()
}

fn collect_solid_ptrs(
    root: &ffi::topo_ds::TopoDS_Shape,
) -> Vec<UniquePtr<ffi::topo_ds::TopoDS_Shape>> {
    let mut map = ffi::top_tools::new_indexed_map_of_shape();
    ffi::top_exp::TopExp::MapShapes(
        root,
        ffi::top_abs::TopAbs_ShapeEnum::TopAbs_SOLID,
        map.pin_mut(),
    );
    let n = map.Extent();
    let mut out = Vec::with_capacity(n.max(0) as usize);
    for i in 1..=n {
        let shape = map.FindKey(i);
        out.push(ffi::topo_ds::TopoDS_Shape_to_owned(shape));
    }
    out
}

fn solid_to_shape(solid: &ffi::topo_ds::TopoDS_Shape, index: usize) -> Result<Shape, CadError> {
    let dir = tempfile::tempdir().map_err(|e| CadError::Other(e.to_string()))?;
    let path = dir.path().join(format!("solid_{index}.brep"));
    let path_str = path.to_string_lossy().to_string();
    if !ffi::b_rep_tools::write(solid, path_str) {
        return Err(CadError::Other(t!("cad.brep_write_solid", index = index)));
    }
    Shape::read_brep_text(&path).map_err(|e| CadError::Other(e.to_string()))
}

fn stage(path: &Path, msg: &str) {
    let line = format!("cam-import: {} | {}\n", path.display(), msg);
    let _ = std::fs::OpenOptions::new()
        .create(true)
        .append(true)
        .open("/tmp/cam-import-stages.log")
        .and_then(|mut f| {
            use std::io::Write;
            f.write_all(line.as_bytes())
        });
}

fn root_duplicate_via_brep(root: &Shape) -> Result<Shape, CadError> {
    let dir = tempfile::tempdir().map_err(|e| CadError::Other(e.to_string()))?;
    let path = dir.path().join("root.brep");
    root.write_brep_text(&path)
        .map_err(|e| CadError::Other(e.to_string()))?;
    Shape::read_brep_text(&path).map_err(|e| CadError::Other(e.to_string()))
}

pub fn shape_kind_of(shape: &Shape) -> CadShapeKind {
    match shape.shape_type() {
        ShapeType::Solid => CadShapeKind::Solid,
        ShapeType::Compound => CadShapeKind::Compound,
        ShapeType::CompoundSolid => CadShapeKind::CompoundSolid,
        ShapeType::Shell => CadShapeKind::Shell,
        ShapeType::Face => CadShapeKind::Face,
        _ => CadShapeKind::Other,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::PathBuf;

    #[test]
    fn box_step_has_one_solid() {
        let path = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/box.step");
        if !path.exists() {
            return;
        }
        let asm = load_step_assembly(&path).expect("assembly");
        assert_eq!(asm.bodies.len(), 1);
        assert!(matches!(
            asm.root_kind,
            CadShapeKind::Solid | CadShapeKind::Compound | CadShapeKind::CompoundSolid
        ));
    }
}

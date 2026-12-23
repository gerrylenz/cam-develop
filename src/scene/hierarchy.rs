use crate::scene::object_id::CadObjectId;
use crate::scene::scene::Scene;

#[cfg(test)]
/// Depth-first walk of the scene hierarchy starting at `root`.
pub fn walk_depth_first(scene: &Scene, root: CadObjectId, visit: &mut dyn FnMut(CadObjectId)) {
    visit(root);
    if let Some(obj) = scene.get(root) {
        for child in &obj.children {
            walk_depth_first(scene, *child, visit);
        }
    }
}

/// Collect ancestors from parent up to the root (parent first).
/// Stops if a cycle is encountered (defensive).
pub fn ancestors(scene: &Scene, id: CadObjectId) -> Vec<CadObjectId> {
    let mut out = Vec::new();
    let mut current = scene.get(id).and_then(|o| o.parent);
    while let Some(pid) = current {
        if pid == id || out.contains(&pid) {
            break;
        }
        out.push(pid);
        current = scene.get(pid).and_then(|o| o.parent);
    }
    out
}

/// All descendants of `root` (not including root), depth-first.
pub fn descendants(scene: &Scene, root: CadObjectId) -> Vec<CadObjectId> {
    let mut out = Vec::new();
    if let Some(obj) = scene.get(root) {
        for child in &obj.children {
            out.push(*child);
            out.extend(descendants(scene, *child));
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scene::object::{ObjectKind, SceneObject};
    use crate::scene::object_id::CadObjectId;

    #[test]
    fn walk_and_ancestors() {
        let mut scene = Scene::new();
        let root = CadObjectId(1);
        let child = CadObjectId(2);
        let leaf = CadObjectId(3);
        scene
            .add(SceneObject::new(root, "A", ObjectKind::Assembly))
            .unwrap();
        scene
            .add(SceneObject::new(child, "B", ObjectKind::Part).with_parent(root))
            .unwrap();
        scene
            .add(SceneObject::new(leaf, "C", ObjectKind::Solid).with_parent(child))
            .unwrap();

        let mut order = Vec::new();
        walk_depth_first(&scene, root, &mut |id| order.push(id));
        assert_eq!(order, vec![root, child, leaf]);
        assert_eq!(ancestors(&scene, leaf), vec![child, root]);
        assert_eq!(descendants(&scene, root), vec![child, leaf]);
    }
}

//! Phase 14.35.2 — Bridge mesher with face mapping & angular/relative deflection.
//!
//! Primary test data: `testdata/feature_gallery.step` (SHA256 + size verified).
//! OCCT-heavy: run with `--test-threads=1`.
//! Raw output → `~/.cache/cam-develop/phase14_35_2/tests/raw/`.
#![cfg(test)]

mod phase14352 {
    use crate::cad::geometry::{CadDocument, OcctShapeHandle, RenderMeshData};
    use crate::cad::kernel::OcctKernel;
    use crate::cad::occt_cyl::{
        mesh_brep_faces_raw, mesh_local_refine_experiment_raw, query_brep_cylinders,
        write_box_solid_brep, write_compound_two_brep, write_located_box_brep,
    };
    use crate::cad::step_importer::StepImporter;
    use crate::cad::tessellation::{TessellationQuality, mesh_shape};
    use crate::cam::derived_mesh::{
        DeviationMethod, DeviationStatus, MeshValidity, TessellationProfile,
        derive_mesh_from_handle,
    };
    use crate::cam::engine::CamEngine;
    use crate::cam::face_deviation::{
        FaceDeviationConfig, FaceDeviationError, evaluate_face_mapped_deviation_checked,
    };
    use crate::cam::face_mapped_mesh::{
        FaceMappedDerivedMesh, FaceMeshError, FaceOrientation, TessellationParamError,
        TessellationParams, TessellationProfileV2, assemble, assemble_legacy_layout,
        compare_with_legacy, decode_bridge_mesh, derive_face_mapped_mesh,
        derive_face_mapped_mesh_impl, signed_volume, tessellate_handle_raw, welded_edge_topology,
    };
    use crate::cam::geometry_snapshot::{BrepContentId, GeometrySnapshot, SessionDerivationSeq};
    use crate::cam::material_side::identity::GeometryEpoch;
    use crate::cam::session::CamSession;
    use crate::scene::object_id::{BodyId, MeshId};
    use glam::DVec3;
    use std::fs;
    use std::path::PathBuf;
    use std::time::Instant;

    const GALLERY_SHA256: &str = "21073cccba283ef772ca1e63e0cb7513193465702592aaa0b961d862e3ec8557";
    const GALLERY_SIZE: u64 = 142999;

    fn raw_dir() -> PathBuf {
        let p = PathBuf::from(std::env::var("HOME").unwrap_or_else(|_| ".".into()))
            .join(".cache/cam-develop/phase14_35_2/tests/raw");
        let _ = fs::create_dir_all(&p);
        p
    }

    fn write_json(name: &str, v: &serde_json::Value) {
        fs::write(
            raw_dir().join(name),
            serde_json::to_string_pretty(v).unwrap(),
        )
        .unwrap();
    }

    fn gallery_step() -> PathBuf {
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/feature_gallery.step")
    }

    fn assert_gallery_identity() {
        let path = gallery_step();
        assert_eq!(fs::metadata(&path).unwrap().len(), GALLERY_SIZE);
        let o = std::process::Command::new("sha256sum")
            .arg(&path)
            .output()
            .unwrap();
        let sha = String::from_utf8_lossy(&o.stdout)
            .split_whitespace()
            .next()
            .unwrap()
            .to_string();
        assert_eq!(sha, GALLERY_SHA256);
    }

    fn load_gallery() -> (CamEngine, CadDocument) {
        assert_gallery_identity();
        let (mut doc, _) = StepImporter::new(OcctKernel::new())
            .import(&gallery_step(), 0.2)
            .expect("import");
        let mut engine = CamEngine::new();
        let _ = engine.run_recognition(&mut doc).unwrap();
        (engine, doc)
    }

    fn snapshot(engine: &CamEngine, doc: &CadDocument) -> GeometrySnapshot {
        let mut session = CamSession::new();
        session.refresh_geometry_snapshots(engine, Some(doc));
        session
            .body_geometry_snapshots
            .get(&doc.bodies[0].id)
            .cloned()
            .unwrap()
    }

    fn snap_for(handle: &OcctShapeHandle, body: BodyId) -> GeometrySnapshot {
        GeometrySnapshot {
            body_id: body,
            brep_content_id: BrepContentId::from_brep_text(handle.brep_bytes()),
            feature_epoch: GeometryEpoch::of_test(1),
            session_derivation_seq: SessionDerivationSeq(1),
            tolerance_profile_id: crate::cam::geometry_snapshot::ToleranceProfile::current()
                .profile_id,
        }
    }

    fn p(l: f64, a: f64, r: bool) -> TessellationParams {
        TessellationParams {
            linear_deflection: l,
            angular_deflection: a,
            relative: r,
        }
    }

    fn legacy(handle: &OcctShapeHandle, linear: f64, body: BodyId) -> RenderMeshData {
        mesh_shape(&handle.to_shape().unwrap(), linear, MeshId(1), body, None).unwrap()
    }

    fn handle_from_file(path: &std::path::Path) -> OcctShapeHandle {
        let text = fs::read_to_string(path).unwrap();
        serde_json::from_value(serde_json::json!({ "brep_text": text })).unwrap()
    }

    fn mapping_json(m: &FaceMappedDerivedMesh) -> serde_json::Value {
        let fwd = m
            .faces
            .iter()
            .filter(|f| f.orientation == FaceOrientation::Forward)
            .count();
        let rev = m
            .faces
            .iter()
            .filter(|f| f.orientation == FaceOrientation::Reversed)
            .count();
        let located = m.faces.iter().filter(|f| !f.location_identity).count();
        serde_json::json!({
            "profile": m.profile,
            "profile_id": m.profile.profile_id.0.to_hex(),
            "effective": m.effective,
            "fully_controlled": m.effective.fully_controlled(),
            "mapping": m.mapping,
            "faces_forward": fwd,
            "faces_reversed": rev,
            "faces_located": located,
            "vertices": m.geometry.vertices.len(),
            "triangles": m.geometry.indices.len() / 3,
            "mapping_bytes": m.mapping_bytes(),
            "welded_boundary_nonmanifold": welded_edge_topology(&m.geometry),
            "signed_volume": signed_volume(&m.geometry),
        })
    }

    #[test]
    fn a0_gallery_identity_and_legacy_reference_unchanged() {
        let (engine, doc) = load_gallery();
        let snap = snapshot(&engine, &doc);
        let h = &doc.bodies[0].occt_shape;
        let m =
            derive_mesh_from_handle(&snap, h, &TessellationProfile::medium(), MeshId(1)).unwrap();
        assert_eq!(
            (m.quality.vertex_count, m.quality.triangle_count),
            (1244, 1176)
        );
        assert_eq!(m.tessellation.angular_deflection, None);
        // v1 profile id unchanged vs 14.35.1 (raw/a0_identity.json there).
        assert_eq!(m.tessellation.profile_id.0, 2637958003304886377);
        assert_eq!(m.quality.deviation_status, DeviationStatus::Unknown);
        write_json(
            "a0_identity.json",
            &serde_json::json!({
                "gallery_sha256": GALLERY_SHA256, "gallery_size": GALLERY_SIZE,
                "bodies": doc.bodies.len(),
                "brep_content_id": snap.brep_content_id.map(|b| b.to_hex()),
                "legacy_medium_vertices": m.quality.vertex_count, "legacy_medium_triangles": m.quality.triangle_count,
                "v1_medium_profile_id": m.tessellation.profile_id.0,
            }),
        );
    }

    /// 12.1 — parameter cases 1–11.
    #[test]
    fn b1_tessellation_parameters() {
        let (engine, doc) = load_gallery();
        let snap = snapshot(&engine, &doc);
        let h = &doc.bodies[0].occt_shape;
        let body = doc.bodies[0].id;
        let mut rows = Vec::new();

        // (1) legacy Medium.
        let leg = legacy(h, 0.1, body);
        // (2)(3)(5) explicit 0.1 / 0.5 rad / relative=false.
        let prof = TessellationProfileV2::new(p(0.1, 0.5, false), true).unwrap();
        let m = derive_face_mapped_mesh(&snap, h, &prof, MeshId(2)).unwrap();
        let e = m.effective;
        assert_eq!((e.deflection, e.angle, e.relative), (0.1, 0.5, false));
        assert_eq!(e.deflection_interior, 0.1);
        assert_eq!(e.angle_interior, 1.0);
        assert!(!e.in_parallel && !e.clean_model && !e.allow_quality_decrease);
        assert!(e.clean_applied && e.is_done && e.fully_controlled());
        assert_eq!(
            e.occt_version,
            crate::cam::face_mapped_mesh::TessellatorIdentity::current().occt_version
        );
        assert_eq!(m.geometry.vertices.len(), leg.vertices.len());
        assert_eq!(m.geometry.indices.len(), leg.indices.len());
        rows.push(serde_json::json!({"case": "legacy_mesh_shape_medium", "vertices": leg.vertices.len(), "triangles": leg.indices.len()/3}));
        rows.push(serde_json::json!({"case": "explicit_0.1_0.5_false", "vertices": m.geometry.vertices.len(), "triangles": m.geometry.indices.len()/3, "effective": e}));

        // (4) different angular deflection → effective angle, different tessellation.
        let mut tri_by_angle = Vec::new();
        for a in [1.0, 0.5, 0.25, 0.1] {
            let pr = TessellationProfileV2::new(p(0.1, a, false), true).unwrap();
            let mm = derive_face_mapped_mesh(&snap, h, &pr, MeshId(3)).unwrap();
            assert_eq!(mm.effective.angle, a);
            assert_eq!(mm.effective.angle_interior, 2.0 * a);
            assert!(mm.mapping.complete);
            tri_by_angle.push((a, mm.geometry.indices.len() / 3));
            rows.push(serde_json::json!({"case": format!("angular_{a}"), "linear": 0.1, "vertices": mm.geometry.vertices.len(), "triangles": mm.geometry.indices.len()/3, "effective": mm.effective}));
        }
        // Finer angle never yields fewer triangles on this part (monotone check, measured).
        for w in tri_by_angle.windows(2) {
            assert!(w[1].1 >= w[0].1, "{tri_by_angle:?}");
        }
        assert!(
            tri_by_angle[3].1 > tri_by_angle[1].1,
            "0.1 rad must refine vs 0.5 rad: {tri_by_angle:?}"
        );

        // Coarse linear with/without angular dominance.
        for (l, a) in [(1.0, 0.5), (1.0, 3.0), (0.1, 3.0)] {
            let pr = TessellationProfileV2::new(p(l, a, false), true).unwrap();
            let mm = derive_face_mapped_mesh(&snap, h, &pr, MeshId(4)).unwrap();
            rows.push(serde_json::json!({"case": format!("linear_{l}_angular_{a}"), "vertices": mm.geometry.vertices.len(), "triangles": mm.geometry.indices.len()/3}));
        }

        // (6) relative = true.
        for l in [0.01, 0.001] {
            let pr = TessellationProfileV2::new(p(l, 0.5, true), true).unwrap();
            let mm = derive_face_mapped_mesh(&snap, h, &pr, MeshId(5)).unwrap();
            assert!(mm.effective.relative);
            assert_eq!(
                mm.effective.deflection, l,
                "OCCT keeps the relative factor; scaling happens per edge/face"
            );
            assert!(mm.mapping.complete);
            rows.push(serde_json::json!({"case": format!("relative_{l}"), "vertices": mm.geometry.vertices.len(), "triangles": mm.geometry.indices.len()/3, "effective": mm.effective,
                "face_triangulation_deflections": mm.faces.iter().map(|f| f.triangulation_deflection).collect::<Vec<_>>()}));
        }

        // (7)–(10) invalid parameters rejected before OCCT, values not corrected.
        for (bad, kind) in [
            (p(0.0, 0.5, false), "linear_zero"),
            (p(-0.1, 0.5, false), "linear_negative"),
            (p(1e-9, 0.5, false), "linear_below_confusion"),
            (p(0.1, 0.0, false), "angular_zero"),
            (p(0.1, -0.5, false), "angular_negative"),
            (p(0.1, 4.0, false), "angular_above_pi"),
            (p(f64::NAN, 0.5, false), "linear_nan"),
            (p(0.1, f64::NAN, false), "angular_nan"),
            (p(f64::INFINITY, 0.5, false), "linear_inf"),
            (p(0.1, f64::INFINITY, false), "angular_inf"),
        ] {
            let err = TessellationProfileV2::new(bad, true).unwrap_err();
            match kind {
                "linear_nan" | "linear_inf" => {
                    assert!(matches!(err, TessellationParamError::NonFiniteLinear(_)))
                }
                "angular_nan" | "angular_inf" => {
                    assert!(matches!(err, TessellationParamError::NonFiniteAngular(_)))
                }
                k if k.starts_with("linear") => assert!(matches!(
                    err,
                    TessellationParamError::LinearBelowOcctMinimum { .. }
                )),
                _ => assert!(matches!(
                    err,
                    TessellationParamError::AngularOutOfRange { .. }
                )),
            }
            rows.push(
                serde_json::json!({"case": format!("invalid_{kind}"), "error": format!("{err:?}")}),
            );
        }
        // Defence in depth: the C++ bridge also refuses (status 3) without calling OCCT.
        let tmp = tempfile::tempdir().unwrap();
        let bp = tmp.path().join("g.brep");
        fs::write(&bp, h.brep_bytes()).unwrap();
        for (l, a) in [
            (f64::NAN, 0.5),
            (0.1, f64::INFINITY),
            (0.0, 0.5),
            (0.1, 0.0),
        ] {
            let raw = decode_bridge_mesh(&mesh_brep_faces_raw(&bp, l, a, false, true, -1)).unwrap();
            assert_eq!(raw.status, 3);
            assert!(raw.faces.is_empty());
        }

        // (11) missing B-Rep identity / mismatching handle.
        let mut missing = snap.clone();
        missing.brep_content_id = None;
        assert_eq!(
            derive_face_mapped_mesh(&missing, h, &prof, MeshId(6)).unwrap_err(),
            FaceMeshError::MissingBrepIdentity
        );
        let other = OcctShapeHandle::from_shape(
            &opencascade::primitives::Shape::box_with_dimensions(1.0, 1.0, 1.0),
        )
        .unwrap();
        assert_eq!(
            derive_face_mapped_mesh(&snap, &other, &prof, MeshId(7)).unwrap_err(),
            FaceMeshError::HandleMismatch
        );

        write_json(
            "b1_parameters.json",
            &serde_json::json!({ "rows": rows, "tri_by_angle_linear_0.1": tri_by_angle }),
        );
    }

    /// 12.2 — face mapping on the gallery + orientation/location/winding/multi-body.
    #[test]
    fn c1_face_mapping() {
        let (engine, doc) = load_gallery();
        let snap = snapshot(&engine, &doc);
        let h = &doc.bodies[0].occt_shape;
        let prof = TessellationProfileV2::legacy_equivalent(TessellationQuality::Medium).unwrap();
        let m = derive_face_mapped_mesh(&snap, h, &prof, MeshId(10)).unwrap();
        let r = &m.mapping;
        assert_eq!(r.brep_face_count, 49);
        assert_eq!((r.triangulated_faces, r.untriangulated_faces), (49, 0));
        assert_eq!(r.triangle_count, 1176);
        assert_eq!(r.vertex_count, 1244);
        assert_eq!(r.mapped_triangles, 1176);
        assert_eq!(
            (
                r.unmapped_triangles,
                r.multiply_mapped_triangles,
                r.invalid_face_references,
                r.invalid_triangle_indices
            ),
            (0, 0, 0, 0)
        );
        assert_eq!(
            r.winding_normal_disagreements, 0,
            "oriented normals must agree with winding"
        );
        assert!(r.complete);
        for (k, f) in m.faces.iter().enumerate() {
            assert_eq!(f.face_index as usize, k, "explorer order");
            for t in f.triangle_start..f.triangle_start + f.triangle_count {
                assert_eq!(m.face_of_triangle(t), Some(f.face_index));
            }
        }
        // Closed, outward solid: exact-weld watertight and positive volume.
        let (boundary, nonmanifold) = welded_edge_topology(&m.geometry);
        assert_eq!((boundary, nonmanifold), (0, 0));
        assert!(signed_volume(&m.geometry) > 0.0);

        // Face without triangulation (test hook) → mapping incomplete, consumers refuse.
        let stripped = derive_face_mapped_mesh_impl(&snap, h, &prof, MeshId(11), Some(5)).unwrap();
        assert_eq!(stripped.mapping.untriangulated_faces, 1);
        assert!(!stripped.mapping.complete);
        assert!(!stripped.faces[5].triangulated);
        assert!(matches!(
            evaluate_face_mapped_deviation_checked(
                &stripped,
                &snap,
                h,
                &FaceDeviationConfig::default()
            ),
            Err(FaceDeviationError::MappingIncomplete(_))
        ));

        // Changed B-Rep identity → mapping not transferable.
        let mut changed = snap.clone();
        changed.brep_content_id = BrepContentId::from_brep_text("other brep");
        assert_eq!(m.assess_validity(&changed, &prof), MeshValidity::StaleBrep);
        assert!(matches!(
            evaluate_face_mapped_deviation_checked(
                &m,
                &changed,
                h,
                &FaceDeviationConfig::default()
            ),
            Err(FaceDeviationError::ProvenanceMismatch(
                MeshValidity::StaleBrep
            ))
        ));

        // TopLoc_Location + orientation: located box vs. plain box.
        let tmp = tempfile::tempdir().unwrap();
        let (plain_p, loc_p) = (tmp.path().join("plain.brep"), tmp.path().join("loc.brep"));
        let size = DVec3::new(10.0, 20.0, 30.0);
        let t = DVec3::new(100.0, -50.0, 7.0);
        let rot = 30.0f64;
        assert!(write_located_box_brep(&plain_p, size, DVec3::ZERO, 0.0));
        assert!(write_located_box_brep(&loc_p, size, t, rot));
        let (plain_h, loc_h) = (handle_from_file(&plain_p), handle_from_file(&loc_p));
        let bp = TessellationProfileV2::new(p(0.1, 0.5, false), true).unwrap();
        let pm =
            derive_face_mapped_mesh(&snap_for(&plain_h, BodyId(900)), &plain_h, &bp, MeshId(12))
                .unwrap();
        let lm = derive_face_mapped_mesh(&snap_for(&loc_h, BodyId(901)), &loc_h, &bp, MeshId(13))
            .unwrap();
        assert!(pm.faces.iter().all(|f| f.location_identity));
        assert!(
            lm.faces.iter().all(|f| !f.location_identity),
            "box faces carry the location"
        );
        assert_eq!(pm.geometry.vertices.len(), lm.geometry.vertices.len());
        let (c, s) = (rot.to_radians().cos(), rot.to_radians().sin());
        let xf = |v: DVec3| DVec3::new(c * v.x - s * v.y, s * v.x + c * v.y, v.z) + t;
        let max_pos_err = pm
            .geometry
            .vertices
            .iter()
            .zip(&lm.geometry.vertices)
            .map(|(a, b)| (xf(*a) - *b).length())
            .fold(0.0, f64::max);
        assert!(
            max_pos_err < 1e-9,
            "location applied exactly once: {max_pos_err}"
        );
        let xn = |v: DVec3| DVec3::new(c * v.x - s * v.y, s * v.x + c * v.y, v.z);
        let max_n_err = pm
            .geometry
            .normals
            .iter()
            .zip(&lm.geometry.normals)
            .map(|(a, b)| (xn(*a) - *b).length())
            .fold(0.0, f64::max);
        assert!(max_n_err < 1e-6, "normals rotated by location: {max_n_err}");
        let n_rev = lm
            .faces
            .iter()
            .filter(|f| f.orientation == FaceOrientation::Reversed)
            .count();
        assert!(n_rev > 0, "box has reversed faces");
        for mm in [&pm, &lm] {
            assert!(mm.mapping.complete);
            assert_eq!(mm.mapping.winding_normal_disagreements, 0);
            assert!((signed_volume(&mm.geometry) - 6000.0).abs() < 1e-6);
            // Outward oriented normals per face.
            let center = mm.geometry.vertices.iter().fold(DVec3::ZERO, |a, v| a + *v)
                / mm.geometry.vertices.len() as f64;
            for f in &mm.faces {
                let vs = f.vertex_start as usize..(f.vertex_start + f.vertex_count) as usize;
                let fc = mm.geometry.vertices[vs.clone()]
                    .iter()
                    .fold(DVec3::ZERO, |a, v| a + *v)
                    / f.vertex_count as f64;
                for n in &mm.geometry.normals[vs] {
                    assert!(
                        n.dot(fc - center) > 0.0,
                        "outward normal face {}",
                        f.face_index
                    );
                }
            }
        }
        // Legacy normals on the located box are neither rotated nor orientation-corrected.
        let leg_loc = legacy(&loc_h, 0.1, BodyId(901));
        assert_eq!(leg_loc.vertices, lm.geometry.vertices);
        assert_eq!(leg_loc.indices, lm.geometry.indices);
        let legacy_wrong_normals = leg_loc
            .normals
            .iter()
            .zip(&lm.geometry.normals)
            .filter(|(a, b)| (**a - **b).length() > 1e-6)
            .count();
        assert!(legacy_wrong_normals > 0);

        // Multi-solid compound: two boxes in one shape → 12 faces, complete, one BodyId.
        let (a_p, b_p, ab_p) = (
            tmp.path().join("a.brep"),
            tmp.path().join("b.brep"),
            tmp.path().join("ab.brep"),
        );
        assert!(write_box_solid_brep(&a_p, DVec3::ZERO, DVec3::splat(10.0)));
        assert!(write_box_solid_brep(
            &b_p,
            DVec3::new(20.0, 0.0, 0.0),
            DVec3::new(30.0, 10.0, 10.0)
        ));
        assert!(write_compound_two_brep(&ab_p, &a_p, &b_p));
        let ab_h = handle_from_file(&ab_p);
        let abm =
            derive_face_mapped_mesh(&snap_for(&ab_h, BodyId(902)), &ab_h, &bp, MeshId(14)).unwrap();
        assert_eq!(abm.mapping.brep_face_count, 12);
        assert!(abm.mapping.complete);
        assert_eq!(abm.geometry.cad_body_id, BodyId(902));
        let in_a = abm
            .faces
            .iter()
            .filter(|f| f.aabb_max.unwrap()[0] <= 10.0)
            .count();
        let in_b = abm
            .faces
            .iter()
            .filter(|f| f.aabb_min.unwrap()[0] >= 20.0)
            .count();
        assert_eq!(
            (in_a, in_b),
            (6, 6),
            "every face slice lies in exactly one solid"
        );

        let per_face: Vec<_> = m.faces.iter().map(|f| serde_json::json!({
            "face": f.face_index, "orientation": format!("{:?}", f.orientation), "location_identity": f.location_identity,
            "vertices": f.vertex_count, "triangles": f.triangle_count, "triangle_start": f.triangle_start,
            "deflection": f.triangulation_deflection, "aabb_min": f.aabb_min, "aabb_max": f.aabb_max,
        })).collect();
        write_json(
            "c1_face_mapping.json",
            &serde_json::json!({
                "gallery_medium": mapping_json(&m),
                "gallery_medium_faces": per_face,
                "stripped_face5": stripped.mapping,
                "located_box": { "plain": mapping_json(&pm), "located": mapping_json(&lm), "max_pos_err": max_pos_err, "max_normal_err": max_n_err, "reversed_faces": n_rev, "legacy_wrong_normals": legacy_wrong_normals, "vertices": lm.geometry.vertices.len() },
                "compound_two_boxes": mapping_json(&abm),
            }),
        );
    }

    /// 8 — legacy equivalence at identical effective parameters.
    #[test]
    fn d1_legacy_equivalence() {
        let (_engine, doc) = load_gallery();
        let h = &doc.bodies[0].occt_shape;
        let body = doc.bodies[0].id;
        let mut rows = Vec::new();
        for q in [
            TessellationQuality::Coarse,
            TessellationQuality::Medium,
            TessellationQuality::Fine,
        ] {
            let leg = legacy(h, q.linear_deflection(), body);
            for fresh in [false, true] {
                let mut prof = TessellationProfileV2::legacy_equivalent(q).unwrap();
                if fresh {
                    prof = TessellationProfileV2::new(prof.params, true).unwrap();
                }
                let raw = tessellate_handle_raw(h, &prof, None).unwrap();
                let ll = assemble_legacy_layout(&raw, body, MeshId(1));
                let (oriented, faces) = assemble(&raw, body, MeshId(1));
                let eq = compare_with_legacy(&leg, &ll, &oriented);
                assert!(eq.vertices_bitwise_equal, "{q:?} fresh={fresh}: {eq:?}");
                assert!(eq.indices_equal, "{q:?}");
                assert!(eq.raw_normals_bitwise_equal, "{q:?}");
                assert!(eq.aabb_equal && eq.vertex_multiset_equal);
                assert_eq!(eq.max_abs_vertex_diff, Some(0.0));
                assert_eq!(
                    raw.effective.pre_triangulated_faces, 0,
                    "body handle carries no triangulation"
                );
                let rev_vertices: usize = faces
                    .iter()
                    .filter(|f| f.orientation == FaceOrientation::Reversed)
                    .map(|f| f.vertex_count as usize)
                    .sum();
                // Oriented normals differ from legacy exactly on reversed faces (identity locations).
                assert_eq!(eq.oriented_normals_differing, rev_vertices, "{q:?}");
                rows.push(serde_json::json!({"quality": format!("{q:?}"), "fresh": fresh, "eq": eq, "reversed_face_vertices": rev_vertices,
                    "located_faces": faces.iter().filter(|f| !f.location_identity).count()}));
            }
        }
        // Root handle (written after body meshing at import) may carry triangulations.
        let root = &doc.occt_root;
        let leg_root_c = legacy(root, 1.0, body);
        let nofresh = tessellate_handle_raw(
            root,
            &TessellationProfileV2::legacy_equivalent(TessellationQuality::Coarse).unwrap(),
            None,
        )
        .unwrap();
        let fresh = tessellate_handle_raw(
            root,
            &TessellationProfileV2::new(p(1.0, 0.5, false), true).unwrap(),
            None,
        )
        .unwrap();
        let ll_nf = assemble_legacy_layout(&nofresh, body, MeshId(1));
        let ll_f = assemble_legacy_layout(&fresh, body, MeshId(1));
        let eq_nf = compare_with_legacy(&leg_root_c, &ll_nf, &ll_nf);
        let eq_f = compare_with_legacy(&leg_root_c, &ll_f, &ll_f);
        assert!(
            eq_nf.vertices_bitwise_equal && eq_nf.indices_equal,
            "no-clean bridge == legacy also on root"
        );
        rows.push(serde_json::json!({"root_handle_coarse": {
            "pre_triangulated_faces": nofresh.effective.pre_triangulated_faces,
            "fully_controlled_noclean": nofresh.effective.fully_controlled(),
            "legacy_triangles": leg_root_c.indices.len()/3,
            "bridge_noclean_triangles": ll_nf.indices.len()/3,
            "bridge_fresh_triangles": ll_f.indices.len()/3,
            "eq_noclean": eq_nf, "eq_fresh": eq_f }}));
        write_json(
            "d1_legacy_equivalence.json",
            &serde_json::json!({ "rows": rows }),
        );
    }

    /// 5.1 — reuse of triangulations stored in the B-Rep (CleanModel forced off by OCCT).
    #[test]
    fn d2_preexisting_triangulation_reuse() {
        let (_engine, doc) = load_gallery();
        let h = &doc.bodies[0].occt_shape;
        let body = doc.bodies[0].id;
        // Shape meshed in place (Fine) by the legacy path, then serialized → BREP with triangles.
        let shape = h.to_shape().unwrap();
        let _ = mesh_shape(&shape, 0.01, MeshId(1), body, None).unwrap();
        let meshed = OcctShapeHandle::from_shape(&shape).unwrap();
        assert_ne!(
            meshed.brep_bytes(),
            h.brep_bytes(),
            "serialized triangulation changes BREP text"
        );
        let coarse_nofresh =
            TessellationProfileV2::legacy_equivalent(TessellationQuality::Coarse).unwrap();
        let coarse_fresh = TessellationProfileV2::new(coarse_nofresh.params, true).unwrap();
        let nf = tessellate_handle_raw(&meshed, &coarse_nofresh, None).unwrap();
        let fr = tessellate_handle_raw(&meshed, &coarse_fresh, None).unwrap();
        let tri = |r: &crate::cam::face_mapped_mesh::BridgeMeshRaw| {
            r.faces.iter().map(|f| f.raw_triangles.len()).sum::<usize>()
        };
        let leg = legacy(&meshed, 1.0, body);
        let clean_coarse = tessellate_handle_raw(h, &coarse_fresh, None).unwrap();
        assert_eq!(nf.effective.pre_triangulated_faces, 49);
        assert!(!nf.effective.fully_controlled());
        assert!(fr.effective.fully_controlled());
        assert_eq!(
            tri(&fr),
            tri(&clean_coarse),
            "fresh result depends only on the profile"
        );
        assert_eq!(
            leg.indices.len() / 3,
            tri(&nf),
            "legacy reuses exactly like the no-clean bridge"
        );
        write_json(
            "d2_triangulation_reuse.json",
            &serde_json::json!({
                "pre_triangulated_faces": nf.effective.pre_triangulated_faces,
                "requested": coarse_nofresh.params,
                "noclean_triangles": tri(&nf), "fresh_triangles": tri(&fr),
                "legacy_triangles_on_meshed_brep": leg.indices.len()/3,
                "coarse_on_unmeshed_brep": tri(&clean_coarse),
                "fully_controlled_noclean": nf.effective.fully_controlled(),
            }),
        );
    }

    /// 12.3 / 12.4 — determinism and profile identity on the gallery.
    #[test]
    fn e1_determinism_and_identity() {
        let (engine, doc) = load_gallery();
        let snap = snapshot(&engine, &doc);
        let h = &doc.bodies[0].occt_shape;
        for pr in [p(0.1, 0.5, false), p(0.1, 0.25, false), p(0.01, 0.5, true)] {
            let prof = TessellationProfileV2::new(pr, true).unwrap();
            let a = derive_face_mapped_mesh(&snap, h, &prof, MeshId(20)).unwrap();
            let b = derive_face_mapped_mesh(&snap, h, &prof, MeshId(20)).unwrap();
            assert_eq!(
                serde_json::to_value(&a).unwrap(),
                serde_json::to_value(&b).unwrap(),
                "{pr:?}"
            );
            assert_eq!(
                a.profile.profile_id,
                TessellationProfileV2::new(pr, true).unwrap().profile_id
            );
            // Session seq alone: still current.
            let mut seq = snap.clone();
            seq.session_derivation_seq = SessionDerivationSeq(snap.session_derivation_seq.0 + 77);
            assert_eq!(a.assess_validity(&seq, &prof), MeshValidity::Current);
            // Other profile requested → StaleTessellationProfile (geometrically current).
            let other = TessellationProfileV2::new(p(0.2, 0.5, false), true).unwrap();
            let v = a.assess_validity(&snap, &other);
            assert_eq!(v, MeshValidity::StaleTessellationProfile);
            assert!(v.is_geometrically_current());
            // Feature epoch change → stale.
            let mut ep = snap.clone();
            ep.feature_epoch = GeometryEpoch::of_test(snap.feature_epoch.value() ^ 1);
            assert_eq!(
                a.assess_validity(&ep, &prof),
                MeshValidity::StaleFeatureEpoch
            );
            // B-Rep identity unchanged by re-tessellation.
            assert_eq!(a.source_brep_content_id, snap.brep_content_id.unwrap());
        }
        let ids: Vec<String> = [
            p(0.1, 0.5, false),
            p(0.2, 0.5, false),
            p(0.1, 0.25, false),
            p(0.1, 0.5, true),
        ]
        .into_iter()
        .map(|x| {
            TessellationProfileV2::new(x, true)
                .unwrap()
                .profile_id
                .0
                .to_hex()
        })
        .collect();
        let mut uniq = ids.clone();
        uniq.sort();
        uniq.dedup();
        assert_eq!(uniq.len(), ids.len());
        write_json(
            "e1_identity.json",
            &serde_json::json!({ "profile_ids": ids,
            "legacy_equivalent_medium": TessellationProfileV2::legacy_equivalent(TessellationQuality::Medium).unwrap().profile_id.0.to_hex() }),
        );
    }

    /// 9 — own-face deviation vs nearest-face (14.35.1) on the gallery.
    #[test]
    fn f1_face_deviation() {
        let (engine, doc) = load_gallery();
        let snap = snapshot(&engine, &doc);
        let h = &doc.bodies[0].occt_shape;
        let prof = TessellationProfileV2::legacy_equivalent(TessellationQuality::Medium).unwrap();
        let m = derive_face_mapped_mesh(&snap, h, &prof, MeshId(30)).unwrap();
        let cfg = FaceDeviationConfig::default();
        let a = evaluate_face_mapped_deviation_checked(&m, &snap, h, &cfg).unwrap();
        let b = evaluate_face_mapped_deviation_checked(&m, &snap, h, &cfg).unwrap();
        assert_eq!(a.without_timing(), b.without_timing(), "deterministic");
        let q = &a.quality;
        assert_eq!(q.deviation_status, DeviationStatus::Estimated);
        assert_eq!(q.deviation_method, DeviationMethod::OwnFaceSampling);
        assert_eq!((q.measured_deviation, q.bounded_deviation), (None, None));
        assert!(a.failure.is_none(), "{:?}", a.failure);
        assert_eq!(a.per_face.len(), 49);
        assert!(a.per_face_complete);
        assert_eq!(a.mesh_to_face.failed, 0);
        let vmax = a.vertex_to_face.unwrap().max.unwrap();
        assert!(vmax < 1e-6, "vertices lie on their own face: {vmax}");
        let cmp = a.nearest_comparison.unwrap();
        assert!(cmp.compared_samples > 0);
        assert!(
            cmp.min_own_minus_nearest.unwrap() >= -1e-7,
            "own ≥ nearest: {cmp:?}"
        );
        assert!(cmp.own_max.unwrap() >= cmp.nearest_max.unwrap() - 1e-7);
        let tmpc = tempfile::tempdir().unwrap();
        let cpath = tmpc.path().join("g.brep");
        fs::write(&cpath, h.brep_bytes()).unwrap();
        let cyls = query_brep_cylinders(&cpath);
        let cyl_of = |f: u32| {
            cyls.iter()
                .find(|c| c.face_index == f as i32)
                .map(|c| (c.is_cylinder, c.radius))
        };
        let per_face: Vec<_> = a.per_face.iter().map(|f| serde_json::json!({
            "face": f.face_index, "orientation": format!("{:?}", f.orientation), "triangles": f.triangle_count, "vertices": f.vertex_count, "is_cylinder": cyl_of(f.face_index).map(|c| c.0), "cyl_radius": cyl_of(f.face_index).filter(|c| c.0).map(|c| c.1),
            "m2f_count": f.mesh_to_face.count, "m2f_failed": f.mesh_to_face.failed, "m2f_max": f.mesh_to_face.max, "m2f_mean": f.mesh_to_face.mean,
            "f2m_count": f.face_to_mesh.map(|s| s.count), "f2m_max": f.face_to_mesh.and_then(|s| s.max),
            "v2f_max": f.vertex_to_face.and_then(|s| s.max), "status": format!("{:?}", f.deviation_status),
        })).collect();
        write_json(
            "f1_face_deviation.json",
            &serde_json::json!({
                "profile_id": m.profile.profile_id.0.to_hex(), "brep_content_id": m.source_brep_content_id.to_hex(),
                "quality": a.quality, "mesh_to_face": a.mesh_to_face, "face_to_mesh": a.face_to_mesh, "vertex_to_face": a.vertex_to_face,
                "nearest_comparison": cmp, "evaluated_triangles": a.evaluated_triangles, "total_triangles": a.total_triangles,
                "reverse_note": a.reverse_note, "elapsed_ms": a.elapsed_ms, "elapsed_ms_run2": b.elapsed_ms, "per_face": per_face,
            }),
        );
    }

    /// 10 — local single-face re-mesh experiment (feasibility only).
    #[test]
    fn g1_local_refinement_experiment() {
        let (_engine, doc) = load_gallery();
        let h = &doc.bodies[0].occt_shape;
        let body = doc.bodies[0].id;
        let tmp = tempfile::tempdir().unwrap();
        let bp = tmp.path().join("g.brep");
        fs::write(&bp, h.brep_bytes()).unwrap();
        let base_raw = tessellate_handle_raw(
            h,
            &TessellationProfileV2::new(p(0.1, 0.5, false), true).unwrap(),
            None,
        )
        .unwrap();
        let (base_geo, base_faces) = assemble(&base_raw, body, MeshId(1));
        let base_topo = welded_edge_topology(&base_geo);
        let mut rows = Vec::new();
        for face in [2u32, 33, 22] {
            let raw = decode_bridge_mesh(&mesh_local_refine_experiment_raw(
                &bp,
                0.1,
                0.5,
                0.01,
                0.1,
                face as i32,
            ))
            .unwrap();
            assert_eq!(raw.status, 0);
            let (geo, faces) = assemble(&raw, body, MeshId(2));
            let changed_other: Vec<u32> = base_raw
                .faces
                .iter()
                .zip(&raw.faces)
                .filter(|(b, e)| {
                    b.face_index != face as i64
                        && (b.nodes != e.nodes || b.raw_triangles != e.raw_triangles)
                })
                .map(|(b, _)| b.face_index as u32)
                .collect();
            let topo = welded_edge_topology(&geo);
            let mapping = crate::cam::face_mapped_mesh::validate_face_mapping(
                &faces,
                raw.faces.len(),
                geo.vertices.len(),
                &geo.indices,
            );
            let cyl = query_brep_cylinders(&bp)
                .into_iter()
                .find(|c| c.face_index == face as i32);
            rows.push(serde_json::json!({
                "face": face,
                "is_cylinder": cyl.as_ref().map(|c| c.is_cylinder),
                "cyl_radius": cyl.as_ref().filter(|c| c.is_cylinder).map(|c| c.radius),
                "orientation": format!("{:?}", base_faces[face as usize].orientation),
                "target_triangles_before": base_faces[face as usize].triangle_count,
                "target_triangles_after": faces[face as usize].triangle_count,
                "other_faces_changed": changed_other,
                "welded_boundary_nonmanifold_before": base_topo,
                "welded_boundary_nonmanifold_after": topo,
                "mapping_complete_after": mapping.complete,
                "total_triangles_before": base_geo.indices.len()/3, "total_triangles_after": geo.indices.len()/3,
            }));
        }
        write_json(
            "g1_local_refinement.json",
            &serde_json::json!({ "base": {"triangles": base_geo.indices.len()/3, "topology": base_topo}, "rows": rows }),
        );
        assert_eq!(base_topo, (0, 0));
    }

    /// 13 — performance: legacy vs bridge.
    #[test]
    fn h1_performance() {
        let (engine, doc) = load_gallery();
        let snap = snapshot(&engine, &doc);
        let h = &doc.bodies[0].occt_shape;
        let body = doc.bodies[0].id;
        let hwm = || -> Option<u64> {
            fs::read_to_string("/proc/self/status")
                .ok()?
                .lines()
                .find(|l| l.starts_with("VmHWM:"))?
                .split_whitespace()
                .nth(1)?
                .parse()
                .ok()
        };
        let mut rows = Vec::new();
        let time = |f: &mut dyn FnMut()| -> Vec<f64> {
            (0..3)
                .map(|_| {
                    let t = Instant::now();
                    f();
                    t.elapsed().as_secs_f64() * 1000.0
                })
                .collect()
        };
        for (label, pr) in [
            ("medium_equiv", p(0.1, 0.5, false)),
            ("coarse_equiv", p(1.0, 0.5, false)),
            ("fine_equiv", p(0.01, 0.5, false)),
            ("medium_angular_0.1", p(0.1, 0.1, false)),
            ("relative_0.001", p(0.001, 0.5, true)),
        ] {
            let prof = TessellationProfileV2::new(pr, true).unwrap();
            let before = hwm();
            let mut last = None;
            let t_bridge = time(&mut || {
                last = Some(derive_face_mapped_mesh(&snap, h, &prof, MeshId(40)).unwrap());
            });
            let m = last.unwrap();
            let t_legacy = if !pr.relative && pr.angular_deflection == 0.5 {
                Some(time(&mut || {
                    let _ = legacy(h, pr.linear_deflection, body);
                }))
            } else {
                None
            };
            rows.push(serde_json::json!({
                "label": label, "params": pr, "vertices": m.geometry.vertices.len(), "triangles": m.geometry.indices.len()/3,
                "triangulated_faces": m.mapping.triangulated_faces, "faces": m.faces.len(),
                "mapping_bytes": m.mapping_bytes(), "face_mesh_data_size": std::mem::size_of::<crate::cam::face_mapped_mesh::FaceMeshData>(),
                "buffer_bytes": m.geometry.vertices.len()*48 + m.geometry.indices.len()*4,
                "bridge_ms": t_bridge, "legacy_ms": t_legacy, "vm_hwm_kb_before": before, "vm_hwm_kb_after": hwm(),
            }));
        }
        write_json("h1_performance.json", &serde_json::json!(rows));
    }
}

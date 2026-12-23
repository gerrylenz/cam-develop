//! M45 — usable depth l3 (tip → end of the relieved neck) in tool data,
//! tool choice and the tool assembly profile.

use crate::cam::rest_machining::accessibility::ToolAssemblyProfile;
use crate::cam::tool::CuttingToolSpec;
use crate::scene::object_id::ToolId;

fn necked(d: f64, l2: f64, l3: f64, neck: Option<f64>) -> CuttingToolSpec {
    let mut t = CuttingToolSpec::end_mill(ToolId(7), "N", d);
    t.flute_length = l2;
    t.overall_length = 100.0;
    t.reach_length = l3;
    t.neck_diameter = neck;
    t
}

#[test]
fn m45_usable_depth_rules() {
    // Relieved neck thinner than Ø: l3 from the tip.
    assert_eq!(necked(10.0, 11.0, 30.0, Some(9.5)).usable_depth(), 30.0);
    // Neck as thick as the cutter (no relief): only l2.
    assert_eq!(necked(10.0, 11.0, 30.0, Some(10.0)).usable_depth(), 11.0);
    // No neck data: only l2.
    assert_eq!(necked(10.0, 11.0, 30.0, None).usable_depth(), 11.0);
    // l3 not beyond l2: l2.
    assert_eq!(necked(10.0, 11.0, 0.0, Some(9.5)).usable_depth(), 11.0);
}

#[test]
fn m45_fusion_import_reads_shoulder() {
    let json = serde_json::json!({"data": [{
        "type": "flat end mill",
        "description": "MFM-202-10",
        "geometry": {"DC": 10.0, "LCF": 11.0, "OAL": 100.0, "NOF": 2,
                     "shoulder-length": 30.0, "shoulder-diameter": 9.5}
    }]});
    let dir = tempfile::tempdir().unwrap();
    let p = dir.path().join("t.json");
    std::fs::write(&p, json.to_string()).unwrap();
    let mut lib = crate::cam::tool_library::ToolLibrary::default();
    lib.tools.clear();
    let n = lib.import_fusion_tools_json(&p).unwrap();
    assert_eq!(n, 1);
    let spec = lib.to_session_tools(crate::cam::tool_library::Material::Aluminum)[0].clone();
    assert_eq!(spec.flute_length, 11.0);
    assert_eq!(spec.reach_length, 30.0);
    assert_eq!(spec.neck_diameter, Some(9.5));
    assert_eq!(spec.usable_depth(), 30.0);
}

/// The tool's own unit counts: inch tools arrive in mm, with consistent cutting
/// data (n = vc / (π·D), vf = fz·z·n); an unknown unit is not guessed.
#[test]
fn fusion_import_converts_inch_tools() {
    let tool = |unit: serde_json::Value| {
        let mut t = serde_json::json!({
            "type": "flat end mill",
            "description": "A1-201-04",
            "geometry": {"DC": 0.125, "LCF": 0.1875, "OAL": 1.5, "NOF": 2, "RE": 0.01,
                         "shoulder-length": 0.5, "shoulder-diameter": 0.1},
            "start-values": {"presets": [{"v_c": 1965.0, "f_z": 0.0032, "n": 60000.0,
                "v_f": 384.0, "v_f_plunge": 128.0, "v_f_ramp": 128.0, "ramp-angle": 2.0}]}
        });
        if !unit.is_null() {
            t["unit"] = unit;
        }
        let dir = tempfile::tempdir().unwrap();
        let p = dir.path().join("t.json");
        std::fs::write(&p, serde_json::json!({"data": [t]}).to_string()).unwrap();
        let mut lib = crate::cam::tool_library::ToolLibrary::default();
        lib.tools.clear();
        lib.import_fusion_tools_json(&p).unwrap();
        lib.tools.first().cloned()
    };
    let near = |a: f64, b: f64| assert!((a - b).abs() < 1e-9, "{a} != {b}");
    let t = tool("inches".into()).unwrap();
    near(t.diameter, 3.175);
    near(t.flute_length, 4.7625);
    near(t.overall_length, 38.1);
    near(t.corner_radius, 0.254);
    near(t.shoulder_length, 12.7);
    near(t.shoulder_diameter, 2.54);
    let c = t.vendor_cuts.unwrap();
    near(c.vc, 1965.0 * 0.3048);
    near(c.fz, 0.08128);
    near(c.vf, 9753.6);
    near(c.vf_plunge, 3251.2);
    near(c.vf_ramp, 3251.2);
    near(c.ramp_angle_deg, 2.0);
    near(c.n, 60000.0);
    near(c.vf, c.fz * 2.0 * c.n);
    let n = c.vc * 1000.0 / (std::f64::consts::PI * t.diameter);
    assert!((n / c.n - 1.0).abs() < 0.01, "n from vc: {n}");
    // mm and missing unit: unchanged values.
    for u in ["millimeters".into(), serde_json::Value::Null] {
        let t = tool(u).unwrap();
        near(t.diameter, 0.125);
        near(t.vendor_cuts.unwrap().vc, 1965.0);
    }
    assert!(tool("furlongs".into()).is_none());
}

/// "bull nose end mill": a bull nose with its corner radius (in mm), a ball
/// mill at full radius (also when rounded a little above it); without a
/// corner radius it is named as unreadable, one far too large is refused.
#[test]
fn fusion_import_reads_bull_nose_mills() {
    use crate::cam::tool::ToolKind;
    use crate::cam::tool_library::{FusionFile, ToolLibrary};
    let tool = |name: &str, unit: &str, dc: f64, re: Option<f64>| {
        let mut t = serde_json::json!({
            "type": "bull nose end mill", "description": name, "unit": unit,
            "geometry": {"DC": dc, "LCF": dc, "OAL": 4.0 * dc, "NOF": 3}
        });
        if let Some(re) = re {
            t["geometry"]["RE"] = re.into();
        }
        t
    };
    let dir = tempfile::tempdir().unwrap();
    let p = dir.path().join("t.json");
    let data = [
        tool("bull", "inches", 0.125, Some(0.01)),
        tool("full", "millimeters", 10.0, Some(5.0)),
        tool("rounded", "millimeters", 24.9999, Some(12.5001)),
        tool("none", "millimeters", 10.0, None),
        tool("too large", "millimeters", 10.0, Some(7.0)),
    ];
    std::fs::write(&p, serde_json::json!({"data": data}).to_string()).unwrap();
    let file = FusionFile::read(&p).unwrap();
    assert_eq!(file.unreadable.values().sum::<usize>(), 1, "{:?}", file.unreadable);
    let mut lib = ToolLibrary::default();
    lib.tools.clear();
    let r = lib.import_tools(&file.tools);
    assert_eq!((r.added, r.refused.len()), (3, 1), "{:?}", r.refused);
    let get = |n: &str| lib.tools.iter().find(|t| t.name == n).unwrap();
    assert_eq!(get("bull").kind, ToolKind::BullNose);
    assert!((get("bull").corner_radius - 0.254).abs() < 1e-9);
    for (n, d) in [("full", 10.0), ("rounded", 24.9999)] {
        assert_eq!((get(n).kind, get(n).corner_radius), (ToolKind::BallMill, d * 0.5), "{n}");
    }
}

#[test]
fn m45_profile_uses_measured_neck_holder_from_l3() {
    let t = necked(10.0, 11.0, 30.0, Some(9.5));
    let p = ToolAssemblyProfile::from_tool_catalogue_only(&t);
    assert_eq!(p.neck_length_mm, Some(19.0));
    assert_eq!(p.neck_radius_mm, Some(4.75));
    // No holder given: the shank above the neck (l3) is the non-cutting body.
    let (_, holder_h, holder_z0) = crate::cam::tool_mesh::holder_dims(&t);
    assert_eq!(holder_z0, 30.0);
    assert!(holder_h > 0.0);
    // Segments tip → spindle are contiguous and the neck sits at 11..30.
    let segs = p.segments();
    let neck = segs
        .iter()
        .find(|s| matches!(s.component, crate::cam::rest_machining::accessibility::ToolComponent::Neck))
        .unwrap();
    assert!((neck.z0_mm - 11.0).abs() < 1e-9 && (neck.z1_mm - 30.0).abs() < 1e-9);
    // Without measured neck: unchanged heuristic (holder right above the flutes).
    let plain = necked(10.0, 11.0, 0.0, None);
    assert_eq!(crate::cam::tool_mesh::holder_dims(&plain).2, 11.0);
}

/// Holder library: import, mount, collision profile, save / load.
#[test]
fn holder_mount_feeds_the_collision_profile() {
    use crate::cam::rest_machining::accessibility::ToolComponent as C;
    use crate::cam::tool_library::{Material, ToolLibrary};
    let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("appdata/tools/holder.json");
    let mut lib = ToolLibrary::default();
    assert_eq!(lib.import_fusion_holders_json(&path).unwrap(), (6, 0));
    assert_eq!(lib.import_fusion_holders_json(&path).unwrap(), (6, 0));
    assert_eq!(lib.holders.len(), 6, "same name replaces");
    let er16 = lib.holders.iter().find(|h| h.name.contains("ER16")).unwrap().name.clone();

    let t = lib.tools.iter_mut().find(|t| t.diameter == 6.0 && t.kind.is_mill()).unwrap();
    let (n, fl) = (t.number, t.flute_length);
    t.holder = er16;
    t.shank_diameter = 6.0;
    t.overall_length = 80.0;
    // Incomplete / impossible data → no mount, and said so.
    for bad in [0.0, fl + 0.5, 80.0] {
        lib.find_mut(n).unwrap().stickout = bad;
        assert!(lib.mount_of(lib.find(n).unwrap()).is_err(), "stickout {bad}");
    }
    lib.find_mut(n).unwrap().stickout = fl + 10.0;
    let lib: ToolLibrary = serde_json::from_str(&serde_json::to_string(&lib).unwrap()).unwrap();
    let spec = lib
        .to_session_tools(Material::Aluminum)
        .into_iter()
        .find(|s| s.pocket == Some(n))
        .unwrap();
    // … and through the project file.
    let spec: crate::cam::tool::CuttingToolSpec =
        serde_json::from_str(&serde_json::to_string(&spec).unwrap()).unwrap();
    let segs = ToolAssemblyProfile::from_tool(&spec).segments();
    let by = |c| segs.iter().find(|s| s.component == c).unwrap();
    let near = |a: f64, b: f64| assert!((a - b).abs() < 1e-9, "{a} != {b}");
    near(by(C::Shaft).radius_mm, 3.0);
    near(by(C::Shaft).z0_mm, fl);
    near(by(C::Shaft).z1_mm, fl + 9.0);
    // The holder step by step, without a gap, up to its widest Ø.
    let holder: Vec<_> = segs.iter().filter(|s| s.component == C::Holder).collect();
    assert!(holder.len() > 1 && holder.iter().all(|h| h.geometry_known), "{holder:?}");
    near(holder[0].z0_mm, fl + 9.0);
    near(holder.iter().map(|h| h.z1_mm).fold(0.0, f64::max), fl + 10.0 + 35.0);
    // No gap: each step starts at or below where the ones before it end
    // (the slices of a cone overlap).
    holder.windows(2).for_each(|w| assert!(w[1].z0_mm <= w[0].z1_mm + 1e-9 && w[1].z0_mm >= w[0].z0_mm - 1e-9, "{holder:?}"));
    near(holder.iter().map(|h| h.radius_mm).fold(0.0, f64::max), 18.5);
    // A mount alone releases nothing.
    let e = crate::cam::geometry_coverage_policy::tool_assembly_coverage_entry(&spec);
    assert!(!e.enclosure_proven);
    // Digest follows the mount.
    let mut other = spec.clone();
    other.mount.as_mut().unwrap().stickout += 1.0;
    let d = |s| crate::cam::job_identity::hash_cutting_tool_digest(s).unwrap();
    assert_ne!(d(&spec).to_hex(), d(&other).to_hex());
}

/// Setup: the default holder is the holder of every tool, whatever is entered;
/// without a stickout it holds 15 mm of the shank (overall length − 15, user
/// 2026-12-03); impossible values put it right above the flutes; nothing is
/// confirmed by itself;
/// axes are saved, old files load.
#[test]
fn setup_default_holder_and_axes() {
    use crate::cam::machine_kinematics::RotaryConfig;
    use crate::cam::rest_machining::accessibility::ToolComponent as C;
    use crate::cam::tool_library::{Material, ToolLibrary};
    let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("appdata/tools/holder.json");
    let mut lib = ToolLibrary::default();
    lib.import_fusion_holders_json(&path).unwrap();
    let name = |lib: &ToolLibrary, k: &str| {
        lib.holders.iter().find(|h| h.name.contains(k)).unwrap().name.clone()
    };
    let er16 = name(&lib, "ER16");
    let sk40 = name(&lib, "SK40");
    let n = lib.tools.iter().find(|t| t.diameter == 6.0 && t.kind.is_mill()).unwrap().number;
    assert_eq!(lib.mount_of(lib.find(n).unwrap()), Ok(None));
    lib.default_holder = er16.clone();
    // No stickout entered: clamped with 15 mm of the shank, said so.
    for (t, s) in lib.tools.iter().zip(lib.to_session_tools(Material::Aluminum)) {
        let m = s.mount.as_ref().unwrap_or_else(|| panic!("{} without holder", s.name));
        assert_eq!(m.holder, er16);
        let want = t.overall_length - ToolLibrary::CLAMP_LENGTH_MM;
        // overall length − 15, or the shortest stickout when that would sit on the flutes
        assert!((m.stickout - want).abs() < 1e-6 || m.stickout > want, "{}: {} / {want}", s.name, m.stickout);
    }
    assert!(lib.mount_note(lib.find(n).unwrap()).unwrap().contains("nicht eingetragen"));
    // Stickout entered right above the flutes / neck (+1 mm).
    for t in &mut lib.tools {
        let spec = t.to_cutting_spec(&Default::default());
        t.stickout = spec.usable_depth().max(spec.flute_length.max(spec.diameter)) + 1.0;
    }
    for s in lib.to_session_tools(Material::Aluminum) {
        let m = s.mount.as_ref().unwrap_or_else(|| panic!("{} without holder", s.name));
        assert_eq!(m.holder, er16);
        // Holder right above the flutes / neck, no gap and no shaft below it.
        let segs = ToolAssemblyProfile::from_tool(&s).segments();
        let h = segs.iter().find(|x| x.component == C::Holder).unwrap();
        let below = segs
            .iter()
            .filter(|x| x.component != C::Holder)
            .map(|x| x.z1_mm)
            .fold(0.0, f64::max);
        assert!((h.z0_mm - below).abs() < 1e-6, "{}: {} / {below}", s.name, h.z0_mm);
        assert!(h.geometry_known);
    }
    let spec = |lib: &ToolLibrary| {
        lib.to_session_tools(Material::Aluminum)
            .into_iter()
            .find(|s| s.pocket == Some(n))
            .unwrap()
    };
    let auto = spec(&lib).mount.unwrap().stickout;
    assert_eq!(lib.mount_note(lib.find(n).unwrap()), None);
    // Own values count when possible …
    let t = lib.find_mut(n).unwrap();
    t.overall_length = 80.0;
    t.stickout = auto + 9.0;
    t.holder = sk40.clone();
    assert_eq!(spec(&lib).mount.as_ref().unwrap().stickout, auto + 9.0);
    assert_eq!(spec(&lib).mount.as_ref().unwrap().holder, er16, "default wins");
    assert_eq!(lib.mount_note(lib.find(n).unwrap()), None);
    // Clamped length: l1 − stickout; assumed: l1 − l2 − neck (l3 from the tip) − 1.
    assert_eq!(lib.clamp_length(lib.find(n).unwrap()), Some(80.0 - (auto + 9.0)));
    // Without a stickout 15 mm are clamped (less when the tool is too short).
    let mut necked = lib.find(n).unwrap().clone();
    necked.stickout = 0.0;
    assert!(
        lib.clamp_length(&necked).is_some_and(|c| c <= ToolLibrary::CLAMP_LENGTH_MM + 1e-6),
        "{:?}",
        lib.clamp_length(&necked)
    );
    // Impossible shank (as thick as the holder): not used, said.
    lib.find_mut(n).unwrap().shank_diameter = 22.0;
    let s = spec(&lib);
    assert_eq!(s.mount.as_ref().unwrap().stickout, auto);
    let note = lib.mount_note(lib.find(n).unwrap()).unwrap();
    assert!(note.contains("passt nicht in den Halter"), "{note}");

    lib.machine.kinematics.rotary = RotaryConfig::NotPresent;
    let back: ToolLibrary = serde_json::from_str(&serde_json::to_string(&lib).unwrap()).unwrap();
    assert_eq!(back, lib);
    let mut v = serde_json::to_value(&lib).unwrap();
    v.as_object_mut().unwrap().remove("default_holder");
    v["machine"].as_object_mut().unwrap().remove("kinematics");
    let old: ToolLibrary = serde_json::from_value(v).unwrap();
    assert!(old.default_holder.is_empty());
    assert_eq!(old.machine.kinematics, Default::default());
}

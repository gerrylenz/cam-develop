use super::*;

/// A checked program as `compose_program` writes it.
fn program(m6: bool) -> String {
    let change = if m6 { "(T3 Schaftfraeser 6)\nT3 M6\nG43 H3\n" } else { "(MSG, T3 Schaftfraeser 6: eingespannt und Z angetastet? Weiter mit Resume)\nM0\n" };
    format!(
        "(Datei: teil.step, Export 2026-12-19 10:00)\n\
         ( cam-develop program: 1 operations, LinuxCNC )\n\
         (cam-develop section 1: Tasche )\n\
         ( cam-develop export: Tasche )\n\
         ( order: world→WCS→quantize to 4 decimals→G-code; max tip error 0.000087 mm )\n\
         ( no G2/G3; path blending limited by G64 P )\n\
         G21 (mm)\nG90 (absolute)\nG17 (XY)\nG54\nG64 P0.0100 Q0\n{change}\
         G94 G40 G80\nS12000\nM3\nG4 P5.0\nM8\n\
         o100 if [#5422 LT 20.0000]\n  G0 Z20.0000\no100 endif\nG0 X10.0000 Y5.0000\n\
         G0 X10.0000 Y5.0000 Z20.0000\nG1 X10.0000 Y5.0000 Z-1.0000 F300.000\n\
         G3 X6.0000 Y5.0000 Z-1.0000 I-2.0000 J0.0000\nG0 X6.0000 Y5.0000 Z20.0000\n\
         F120.000\nG98 G81 X10.0000 Y5.0000 Z-8.0000 R0.5000\nG80\n\
         M5\nM9\nG53 G0 Z0.0000\nM2\n"
    )
}

fn info() -> ProgramInfo {
    ProgramInfo { machine: "Test".into(), retract_z: 0.0, rotary_axis: Some("A".into()), clamp: "M64 P0".into(), unclamp: "M65 P0".into(), sections: Vec::new() }
}

fn shipped(name: &str) -> Script {
    load(name).unwrap_or_else(|e| panic!("{e}"))
}

#[test]
fn every_shipped_script_loads_with_its_capabilities() {
    let names: Vec<String> = list().into_iter().map(|s| s.unwrap_or_else(|(n, e)| panic!("{n}: {e}")).name).collect();
    for n in ["fluidnc", "grbl", "grblhal", "linuxcnc", "mach3", "mach4"] {
        assert!(names.iter().any(|x| x == n), "{n} missing: {names:?}");
    }
    let l = shipped("linuxcnc");
    assert_eq!(l.description, "LinuxCNC");
    assert!(l.caps.m6 && l.caps.rigid_tapping && l.caps.simultaneous && l.caps.max_line_length == 0);
    let g = shipped("grbl");
    assert!(!g.caps.m6 && !g.caps.drill_cycles && !g.caps.rotary && g.caps.max_line_length == 79);
    assert!(shipped("grblhal").caps.m6 && !shipped("grblhal").caps.length_offset);
    assert!(shipped("mach3").caps.length_offset && shipped("mach4").caps.rotary);
}

#[test]
fn linuxcnc_writes_the_checked_program_unchanged() {
    for m6 in [false, true] {
        let p = program(m6);
        assert_eq!(post(&shipped("linuxcnc"), &p, &info()).unwrap(), p);
    }
    let turned = program(true).replace("M2\n", "M65 P0\nG0 A90.000\nM64 P0\nM2\n");
    assert_eq!(post(&shipped("linuxcnc"), &turned, &info()).unwrap(), turned);
}

#[test]
fn grbl_gets_a_plain_lift_no_blending_ascii_and_m30() {
    let p = program(false).replace("F120.000\nG98 G81 X10.0000 Y5.0000 Z-8.0000 R0.5000\nG80\n", "");
    let out = post(&shipped("grbl"), &p, &info()).unwrap();
    assert!(out.contains("G17 (XY)\nG91.1\nG54\n(MSG, T3"), "{out}");
    assert!(out.contains("G4 P5.0\nM8\nG0 Z20.0000\nG0 X10.0000 Y5.0000\n"), "{out}");
    assert!(!out.contains("G64") && !out.contains("#5422") && !out.contains("o100"), "{out}");
    assert!(out.ends_with("G53 G0 Z0.0000\nM30\n"), "{out}");
    assert!(out.contains("1 operations, Grbl 1.1 )") && out.contains("no path blending word"), "{out}");
    assert!(out.contains("world->WCS") && out.is_ascii() && out.lines().all(|l| l.len() <= 79), "{out}");
}

#[test]
fn mach_keeps_g43_writes_bare_g64_and_plain_messages() {
    for n in ["mach3", "mach4"] {
        let out = post(&shipped(n), &program(true), &info()).unwrap();
        assert!(out.contains("G54\nG64\n( T3 Schaftfraeser 6 )\nT3 M6\nG43 H3\n"), "{out}");
        let manual = post(&shipped(n), &program(false), &info()).unwrap();
        assert!(manual.contains("\n(T3 Schaftfraeser 6: eingespannt") && !manual.contains("MSG"), "{manual}");
        assert!(manual.contains("G98 G81 X10.0000 Y5.0000 Z-8.0000 R0.5000\n"), "{manual}");
    }
}

#[test]
fn a_script_that_changes_a_move_or_drops_a_block_is_refused() {
    let s = |src: &str| script_from("t", &format!("{}\n{src}", shipped("linuxcnc").source)).unwrap();
    let p = program(false);
    let moved = s("function onLinear(e) { writeln(e.raw.replace('Z-1.0000', 'Z-1.1000')); }");
    assert!(post(&moved, &p, &info()).unwrap_err().contains("Zeile"), "moved");
    let dropped = s("function onMachineRetract(e) {}");
    assert!(post(&dropped, &p, &info()).is_err(), "retract dropped");
    let no_coolant = s("function onCoolant(e) {}");
    assert!(post(&no_coolant, &p, &info()).is_err(), "coolant dropped");
    let early = s("function onSpindle(e) { if (e.on) writeln('M4'); else writeln(e.raw); }");
    assert!(post(&early, &p, &info()).is_err(), "wrong direction");
    // Rounded to 3 decimals and whole feeds: the same moves.
    let rounded = s(
        "function w(e){ writeln(e.raw.replace(/([XYZIJR])(-?[0-9]+\\.[0-9]+)/g, function(m,l,v){ return l + trim(fixed(Number(v),3)); }).replace(/F([0-9.]+)/, function(m,v){ return 'F' + Math.round(Number(v)); })); }\n\
         function onRapid(e){w(e);} function onLinear(e){w(e);} function onArc(e){w(e);} function onDrill(e){w(e);} function onFeed(e){w(e);}",
    );
    assert!(post(&rounded, &p, &info()).is_ok(), "{:?}", post(&rounded, &p, &info()));
}

#[test]
fn missing_handlers_refusals_errors_and_endless_loops_stop_the_export() {
    let p = program(false);
    let none = script_from("t", "var description = 'x'; function onComment(e) { writeln(e.raw); }").unwrap();
    assert!(post(&none, &p, &info()).unwrap_err().contains("section") || post(&none, &p, &info()).is_err());
    let refusing = script_from("t", "function onEvent(e) { refuse('nicht hier'); }").unwrap();
    assert!(post(&refusing, &p, &info()).unwrap_err().contains("nicht hier"));
    let broken = script_from("t", "function onEvent(e) { undefinedFunction(); }").unwrap();
    assert!(post(&broken, &p, &info()).is_err());
    let endless = script_from("t", "function onEvent(e) { while (true) {} }").unwrap();
    let t = std::time::Instant::now();
    assert!(post(&endless, &p, &info()).is_err());
    assert!(t.elapsed().as_secs() < 30, "{:?}", t.elapsed());
    assert!(script_from("t", "this is no javascript").is_err());
}

#[test]
fn the_reader_understands_other_spellings() {
    let a = reader::read("G21\nG90\nG0 X10 Y5 Z20\nG1 Z-1 F300\nG3 X6 Y5 I-2 J0\nM30\n", "", "", 'A').unwrap();
    let b = reader::read("%\nO1001\nN10 G00 X10. Y5. Z20.\nN20 G01 Z-1. F300.\nN30 G03 X6. Y5. R2.\nM30\n%\n", "", "", 'A').unwrap();
    assert_eq!(reader::compare(&a, &b), None, "{a:?}\n{b:?}");
    let inch = reader::read("G20\nG90\nG0 X1 Y1 Z1\n", "", "", 'A').unwrap();
    assert!(matches!(inch[0].kind, reader::Kind::Move { x: Some(x), .. } if (x - 25.4).abs() < 1e-9));
    assert!(reader::read("G28 Z0\n", "", "", 'A').is_err(), "unknown positions");
    assert!(reader::read("G41 D1\n", "", "", 'A').is_err(), "cutter compensation");
    // Parameters and expressions (QtPlasmaC) are compared as written.
    let a = reader::read("#<top>=5\nG0 Z[#<top>+3.8]\n", "", "", 'A').unwrap();
    let b = reader::read("#<top>=5\nG0 Z[#<top>+3.9]\n", "", "", 'A').unwrap();
    assert!(matches!(&a[0].kind, reader::Kind::Raw(t) if t == "#<TOP>=5"), "{a:?}");
    assert!(reader::compare(&a, &b).is_some());
    assert!(reader::read("G65 P9000\n", "", "", 'A').is_err(), "macro call");
}

/// A QtPlasmaC program as `qtplasmac_program` writes it (plate, a small
/// hole slower with the height control off).
fn plasma() -> String {
    "(Teil: platte.dxf  Datum: 2026-12-19 10:00)\n(cam-develop Plasma · QtPlasmaC · Baustahl 5 mm)\n\
     (o=0, nu=1000000, na=Baustahl 5 mm, ph=3.800, pd=0.500, ch=1.500, fr=2000.000, kw=1.500)\n\
     G21 G40 G49 G64 P0.1 G80 G90 G92.1 G94 G97\nM68 E3 Q0\nF#<_hal[plasmac.cut-feed-rate]>\n\
     G0 X10.000 Y10.000\nM67 E3 Q60\nM62 P2\nM3 $0 S1\nG1 X12.000 Y10.000\nM5 $0\nG1 X12.500 Y10.000\n\
     G0 X50.000 Y10.000\nM67 E3 Q0\nM63 P2\nM3 $0 S1\nG1 X60.000 Y10.000\nG1 X60.000 Y20.000\nM5 $0\n\
     M68 E3 Q0\nM5 $-1\nM2\n"
        .into()
}

#[test]
fn qtplasmac_writes_the_checked_plasma_program_unchanged() {
    let q = shipped("qtplasmac");
    assert!(q.caps.plasma && !shipped("linuxcnc").caps.plasma);
    let mut i = info();
    (i.clamp, i.unclamp) = (String::new(), String::new());
    assert_eq!(post(&q, &plasma(), &i).unwrap(), plasma());
    // The height control left on in the small hole, the torch lit late or
    // the velocity changed: refused.
    let s = |src: &str| script_from("t", &format!("{}\n{src}", q.source)).unwrap();
    assert!(post(&s("function onThc(e) {}"), &plasma(), &i).is_err(), "THC");
    assert!(post(&s("function onVelocity(e) { writeln(e.raw.replace('Q60', 'Q70')); }"), &plasma(), &i).is_err(), "velocity");
    assert!(post(&s("function onTorch(e) { writeln(e.raw.replace('$0', '$1')); }"), &plasma(), &i).is_err(), "torch");
    assert!(post(&s("function onCutFeed(e) { writeln('F2000'); }"), &plasma(), &i).is_err(), "feed");
}


/// 2026-12-19: profiles saved with the former built-in controls keep them.
#[test]
fn former_control_names_become_script_names() {
    use crate::cam::tool_library::MachineProfile;
    for (old, new) in [("linux_cnc", "linuxcnc"), ("grbl_hal", "grblhal"), ("fluid_nc", "fluidnc"), ("mach3", "mach3")] {
        let m: MachineProfile = serde_json::from_str(&format!("{{\"controller\": \"{old}\"}}")).unwrap();
        assert_eq!(m.post, new);
    }
    let m: MachineProfile = serde_json::from_str("{}").unwrap();
    assert_eq!((m.post.as_str(), m.plasma.post.as_str()), (DEFAULT, DEFAULT_PLASMA));
    let back: MachineProfile = serde_json::from_str(&serde_json::to_string(&MachineProfile { post: "mach4".into(), ..m }).unwrap()).unwrap();
    assert_eq!(back.post, "mach4");
}

use super::*;

/// A checked program as `compose_program` writes it.
fn program(m6: bool) -> String {
    let change = if m6 { "(T3 Schaftfraeser 6)\nT3 M6\nG43 H3\n" } else { "(MSG, T3 Schaftfraeser 6: eingespannt und Z angetastet? Weiter mit Resume)\nM0\n" };
    format!(
        "(Datei: teil.step, Export 2026-12-19 10:00)\n\
         ( CAMbene program: 1 operations, LinuxCNC )\n\
         (CAMbene section 1: Tasche )\n\
         ( CAMbene export: Tasche )\n\
         ( order: world->WCS->quantize to 4 decimals->G-code; max tip error 0.000087 mm )\n\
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
    ProgramInfo { machine: "Test".into(), name: "teil 1".into(), stock: None, unit: NcUnit::Mm, retract_z: 0.0, rotary_axis: Some("A".into()), clamp: "M64 P0".into(), unclamp: "M65 P0".into(), sections: Vec::new(), tool_change_code: "M6".into(), options: Default::default() }
}

fn shipped(name: &str) -> Script {
    load(name).unwrap_or_else(|e| panic!("{e}"))
}

#[test]
fn every_shipped_script_loads_with_its_capabilities() {
    let names: Vec<String> = list().into_iter().map(|s| s.unwrap_or_else(|(n, e)| panic!("{n}: {e}")).name).collect();
    for n in ["fanuc", "fluidnc", "grbl", "grblhal", "haas", "heidenhain", "linuxcnc", "mach3", "mach4", "uccnc"] {
        assert!(names.iter().any(|x| x == n), "{n} missing: {names:?}");
    }
    let l = shipped("linuxcnc");
    assert_eq!(l.description, "LinuxCNC");
    assert!(l.caps.m6 && l.caps.rigid_tapping && l.caps.simultaneous && l.caps.max_line_length == 0);
    let g = shipped("grbl");
    assert!(!g.caps.m6 && !g.caps.drill_cycles && !g.caps.rotary && g.caps.max_line_length == 79);
    assert!(shipped("grblhal").caps.m6 && !shipped("grblhal").caps.length_offset);
    assert!(shipped("mach3").caps.length_offset && shipped("mach4").caps.rotary);
    let f = shipped("fanuc");
    assert!(f.caps.decimal_point && f.caps.rigid_tapping && !f.caps.floating_tapping && !f.caps.simultaneous && f.caps.drill_cycles);
    assert!(!l.caps.decimal_point && !l.caps.dwell_milliseconds);
    let u = shipped("uccnc");
    assert!(u.caps.dwell_milliseconds && u.caps.rigid_tapping && u.caps.floating_tapping && u.caps.simultaneous && !u.caps.decimal_point);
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

/// For every milling control the program in inches does what the checked mm
/// program does: G20, positions with 5 decimals, feeds in inches/min; times,
/// speeds, angles, notes and clamp codes stay.
#[test]
fn every_control_writes_the_program_in_inches() {
    let inch = haas_plain(ProgramInfo { unit: NcUnit::Inch, ..info() });
    let turned = |p: String| p.replace("M2\n", "M65 P0\nG0 A90.000\nM64 P0\nM2\n");
    for name in ["linuxcnc", "mach3", "mach4", "grblhal", "grbl", "fluidnc", "fanuc", "haas", "uccnc"] {
        let s = shipped(name);
        let mut p = program(s.caps.length_offset);
        if !s.caps.drill_cycles {
            p = p.replace("F120.000\nG98 G81 X10.0000 Y5.0000 Z-8.0000 R0.5000\nG80\n", "");
        }
        if s.caps.rotary {
            p = turned(p);
        }
        // `post` compares with the mm program itself.
        let out = post(&s, &p, &inch).unwrap_or_else(|e| panic!("{name}: {e}"));
        assert!((out.contains("G20 (inch)\n") || out.contains("G20\n")) && !out.contains("G21"), "{name}: {out}");
        assert!(out.contains("G1 X0.39370 Y0.19685 Z-0.03937 F11.8110"), "{name}: {out}");
        assert!(out.contains("G3 X0.23622 Y0.19685 Z-0.03937 I-0.07874 J0.00000\n"), "{name}: {out}");
        let dwell = match name {
            "fanuc" => "G4 X5.00\n",
            "haas" | "uccnc" => "G4 P5000\n",
            _ => "G4 P5.0\n",
        };
        assert!(out.contains("Z0.78740\n") && out.contains("S12000\n") && out.contains(dwell), "{name}: {out}");
        assert_eq!(out.contains("G98 G81 X0.39370 Y0.19685 Z-0.31496 R0.01969\n"), s.caps.drill_cycles, "{name}: {out}");
        assert_eq!(out.contains("M65 P0\nG0 A90.000\nM64 P0\n"), s.caps.rotary, "{name}: {out}");
        assert!(out.contains("0.000087 mm") || out.contains("0.000087 MM"), "a note keeps its mm: {out}");
        assert!(s.caps.max_line_length == 0 || out.lines().all(|l| l.len() <= s.caps.max_line_length), "{name}");
    }
    let out = post(&shipped("linuxcnc"), &program(true), &inch).unwrap();
    // Blending rounded down, the first lift's condition with its height.
    assert!(out.contains("G64 P0.00039 Q0\n"), "{out}");
    assert!(out.contains("o100 if [#5422 LT 0.78740]\n  G0 Z0.78740\no100 endif\n"), "{out}");
}

/// Peck depth and thread pitch keep the digits they need; an inverse-time
/// feed is no length.
#[test]
fn pecks_pitch_and_inverse_time_in_inches() {
    let p = program(true).replace(
        "M5\nM9\n",
        "G98 G83 X10.0000 Y5.0000 Z-8.0000 R0.5000 Q1.7000\nG80\nG33.1 X10.0000 Y5.0000 Z-6.0000 K1.2500\n\
         G93\nG1 X11.0000 Y5.0000 Z20.0000 A10.000 F12.500\nG94\nG1 X12.0000 Y5.0000 Z20.0000 F254.000\nM5\nM9\n",
    );
    let out = post(&shipped("linuxcnc"), &p, &ProgramInfo { unit: NcUnit::Inch, ..info() }).unwrap();
    assert!(out.contains(" Q0.066929\n") && out.contains(" K0.04921260\n"), "{out}");
    assert!(out.contains("A10.000 F12.500\n") && out.contains("Z0.78740 F10.0000\n"), "{out}");
    // The same program with an own M-code for the change.
    let own = ProgramInfo { unit: NcUnit::Inch, tool_change_code: "M106".into(), ..info() };
    assert!(post(&shipped("linuxcnc"), &p, &own).unwrap().contains("T3 M106\n"));
    // Notes in the program's own unit say that they are in mm.
    let c = crate::cam::export_fidelity::export_contract_comment() + "( WCS origin X1.0000 Y2.0000 Z3.0000  toolZ 0.000,0.000,1.0000 )\n";
    let n = units::to_inches(&c, "", "").unwrap();
    assert!(n.contains("( checked in mm, written in G20 inch, G90") && n.contains("-> F200 mm/min;") && n.contains("( WCS origin in mm X1.0000"), "{n}");
    // What cannot be converted is refused, not written as it is.
    for bad in ["G1 Z[#<top>+1] F100\n", "#<top>=5\n", "G21 G40\n", "G1 Xabc\n"] {
        assert!(units::to_inches(bad, "", "").is_err(), "{bad}");
    }
}

/// A script sees inches throughout (events, retract height, tool); one that
/// leaves the units out, writes mm numbers or rounds too coarsely is refused.
#[test]
fn a_script_must_write_inches_right() {
    let base = shipped("linuxcnc").source;
    let s = |src: &str| script_from("t", &format!("{base}\n{src}")).unwrap();
    let p = program(false);
    let tool = ToolInfo { number: Some(3), name: "T".into(), kind: "EndMill".into(), diameter: 12.7 };
    let section = SectionInfo { title: "a".into(), tool: Some(tool), work_offset: 1, rotary: None };
    let inch = ProgramInfo { unit: NcUnit::Inch, retract_z: -25.4, sections: vec![section], ..info() };
    let seen = "function onOpen(p) { writeln('(' + p.unit + ' ' + p.retractZ + ' ' + p.sections[0].tool.diameter + ')'); }";
    assert!(post(&s(seen), &p, &inch).unwrap().starts_with("(inch -1 0.5)\n"));
    assert!(post(&s(seen), &p, &ProgramInfo { unit: NcUnit::Mm, ..inch.clone() }).unwrap().starts_with("(mm -25.4 12.7)\n"));
    assert!(post(&s("function onUnits(e) {}"), &p, &inch).is_err(), "G20 left out");
    assert!(post(&s("function onUnits(e) { writeln('G21'); }"), &p, &inch).is_err(), "G21 with inch numbers");
    let round = |d: usize| format!("function onRapid(e) {{ writeln(e.raw.replace(/([XYZ])(-?[0-9.]+)/g, function(m, l, v) {{ return l + Number(v).toFixed({d}); }})); }}");
    assert!(post(&s(&round(3)), &p, &inch).is_err(), "0.001 inch is too coarse");
    assert!(post(&s(&round(5)), &p, &inch).is_ok());
    // `fixed` with the decimals of a mm program is fine enough in inches.
    let fixed = "function onRapid(e) { writeln('G0' + (e.x === null ? '' : ' X' + fixed(e.x, 3)) + (e.y === null ? '' : ' Y' + fixed(e.y, 3)) + (e.z === null ? '' : ' Z' + fixed(e.z, 3))); }";
    assert!(post(&s(fixed), &p, &inch).is_ok(), "{:?}", post(&s(fixed), &p, &inch));
}

/// An arc so short that its ends round to one point would be run as a full
/// circle: never written.
#[test]
fn a_short_arc_never_becomes_a_full_circle() {
    let arc = |x: &str| program(false).replace("G3 X6.0000 Y5.0000 Z-1.0000 I-2.0000 J0.0000", &format!("G3 X10.0000 Y{x} Z-1.0000 I-2.0000 J0.0000"));
    let inch = ProgramInfo { unit: NcUnit::Inch, ..info() };
    let l = shipped("linuxcnc");
    assert!(post(&l, &arc("5.0001"), &info()).is_ok(), "in mm the ends differ");
    let e = post(&l, &arc("5.0001"), &inch).unwrap_err();
    assert!(e.contains("Zeile"), "{e}");
    assert!(post(&l, &arc("5.0100"), &inch).is_ok());
}

/// 2026-12-21: Fanuc: `%` and a program number, every length with its point,
/// comments in capitals, no o-words or G64 P, dwell in seconds as `G4 X`,
/// rigid tapping as `M29` + `G84` from where the tool stands.
#[test]
fn fanuc_writes_its_own_frame_points_and_g84() {
    let f = shipped("fanuc");
    let tap = |p: String| p.replace("M5\nM9\n", "F15000.000\nG33.1 X10.0000 Y5.0000 Z-6.0000 K1.2500\nM5\nM9\n");
    let p = tap(program(true));
    let out = post(&f, &p, &info()).unwrap_or_else(|e| panic!("{e}"));
    assert!(out.starts_with("%\nO1000 (TEST)\n( DATEI: TEIL.STEP, EXPORT 2026-12-19 10:00 )\n"), "{out}");
    assert!(out.ends_with("G53 G0 Z0.0000\nM30\n%\n"), "{out}");
    assert!(out.contains("( CAMBENE PROGRAM: 1 OPERATIONS, FANUC )"), "{out}");
    assert!(out.contains("G54\n( T3 SCHAFTFRAESER 6 )\nT3 M6\nG43 H3\n") && out.contains("M3\nG4 X5.00\nM8\nG0 Z20.0000\nG0 X10.0000 Y5.0000\n"), "{out}");
    assert!(out.contains("G98 G81 X10.0000 Y5.0000 Z-8.0000 R0.5000\nG80\n"), "{out}");
    assert!(out.contains("M29 S12000\nG98 G84 X10.0000 Y5.0000 Z-6.0000 R20.0000 F15000.000000\nG80\nM3\n"), "{out}");
    for no in ["#5422", "o100", "G64", "G91.1", "MSG", "G33.1", "G4 P"] {
        assert!(!out.contains(no), "{no}: {out}");
    }
    assert!(out.is_ascii() && out.lines().filter(|l| l.starts_with('(')).all(|l| l == l.to_uppercase()), "{out}");
    // A rotary program: the plain first lift reads back as LinuxCNC's.
    let turned = p.replace("G54\n", "G54\nM65 P0\nG0 A90.000\nM64 P0\n");
    assert!(post(&f, &turned, &info()).is_ok(), "{:?}", post(&f, &turned, &info()));
    assert!(post(&shipped("mach3"), &program(true).replace("G54\n", "G54\nM65 P0\nG0 A90.000\nM64 P0\n"), &info()).is_ok());
    // By hand: the message as a comment, then M0.
    let manual = post(&f, &tap(program(false)), &info()).unwrap();
    assert!(manual.contains("\n(T3 SCHAFTFRAESER 6: EINGESPANNT UND Z ANGETASTET? WEITER MIT RESUME)\nM0\n"), "{manual}");
    // In inches as well.
    let inch = post(&f, &p, &ProgramInfo { unit: NcUnit::Inch, ..info() }).unwrap_or_else(|e| panic!("{e}"));
    assert!(inch.contains("G98 G84 X0.39370 Y0.19685 Z-0.23622 R0.78740 F"), "{inch}");
    // A length without its point: refused, whatever the reader would make of it.
    let s = |src: &str| script_from("t", &format!("{}\n{src}", f.source)).unwrap();
    let bare = s("function onRapid(e) { writeln(e.raw.replace(/([XYZ]-?[0-9]+)\\.0000/g, '$1')); }");
    let e = post(&bare, &p, &info()).unwrap_err();
    assert!(e.contains("Dezimalpunkt") && e.contains("„X10“"), "{e}");
    // The tap moved off its start height, or without M29: refused.
    let low = s("function onSafeLift(e) { writeln('G0 Z' + fixed(e.z - 1, 4)); z = e.z - 1; }");
    assert!(post(&low, &p, &info()).is_err(), "R below the start height");
    let floating = s("function onRigidTap(e) { writeln('G98 G84 X' + fixed(e.x, 4) + ' Y' + fixed(e.y, 4) + ' Z' + fixed(e.z, 4) + ' R' + fixed(z, 4) + ' F' + fixed(e.pitch * rpm, 6)); writeln('G80'); }");
    assert!(post(&floating, &p, &info()).is_err(), "G84 without M29");
    // What a Fanuc here cannot do is refused by name.
    let sim = program(true).replace("M5\nM9\n", "G93\nG1 X11.0000 Y5.0000 Z20.0000 A10.000 F12.500\nG94\nM5\nM9\n");
    assert!(post(&f, &sim, &info()).unwrap_err().contains("Fanuc"));
}

/// 2026-12-22: Fanuc has settings of its own, as shipped a plain program;
/// every one of them is read back and compared with the checked program.
#[test]
fn every_fanuc_setting_writes_a_checked_program() {
    let f = shipped("fanuc");
    let (p, base) = two_tools();
    let run = |set: &[(&str, serde_json::Value)]| post(&f, &p, &haas_with(base.clone(), set)).unwrap_or_else(|e| panic!("{set:?}: {e}"));
    let d = run(&[]);
    for no in ["\nN", "\n/", "M1\n", "\nT5\n", "G28", "G05.1", "G08", "G95", "(T3  D="] {
        assert!(!d.contains(no), "{no}: {d}");
    }
    assert!(d.ends_with("G53 G0 Z0.0000\nM30\n%\n"), "{d}");
    let numbered = "\nN10 G21\nN15 G90\n";
    for (set, has) in [
        (vec![("programNumber", 7.into())], vec!["%\nO0007 ("]),
        (vec![("sequenceNumbers", "all".into())], vec![numbered]),
        (vec![("sequenceNumbers", "toolChange".into())], vec!["\nN10 T3 M6\n", "\nN15 T5 M6\n", "\nG21\n"]),
        (vec![("sequenceNumbers", "all".into()), ("sequenceStart", 100.into()), ("sequenceStep", 1.into())], vec!["\nN100 G21\nN101 G90\n"]),
        (vec![("spaces", false.into())], vec!["\nT3M6\n", "\nG43H3\n", "\nG1X10.0000Y5.0000Z-1.0000F300.000\n"]),
        (vec![("decimals", "3".into())], vec!["\nG1 X10.000 Y5.000 Z-1.000 F300.000\n", " R20.000 F1250.000000\n"]),
        (vec![("toolList", true.into())], vec!["(T3  D=6  FRAESER D3)\n(T5  D=10  FRAESER D5)\n"]),
        (vec![("optionalStop", true.into())], vec!["\nM1\nT5 M6\n"]),
        (vec![("preloadTool", true.into())], vec!["\nG43 H3\nT5\n", "\nG43 H5\nT3\n"]),
        (vec![("safeStart", true.into())], vec!["\n/T5 M6\n/G90 G94 G17 G54\n/G43 H5\n/S1000 M3\n/M8\nG0 Z20.0000\n"]),
        (vec![("retract", "G28".into())], vec!["\nG91 G28 Z0.0\nG90\n"]),
        (vec![("endPosition", "home".into())], vec!["\nG53 G0 Z0.0000\nG53 G0 X0.0 Y0.0\nM30\n"]),
        (vec![("endPosition", "center".into())], vec!["\nG0 X20.0000\nG53 G0 Y0.0\nM30\n"]),
        (vec![("endPosition", "home".into()), ("retract", "G28".into())], vec!["\nG91 G28 Z0.0\nG90\nG91 G28 X0.0 Y0.0\nG90\nM30\n"]),
        (vec![("contourControl", "G05.1".into())], vec!["\nG05.1 Q1\nG1 X10.0000", "\nG05.1 Q0\nM5\n"]),
        (vec![("contourControl", "G08".into())], vec!["\nG08 P1\nG1 X10.0000", "\nG08 P0\nM5\n"]),
        (vec![("radiusArcs", true.into())], vec!["\nG3 X20.0000 Y15.0000 Z-1.0000 R10.0000\n"]),
        (vec![("tapPerRev", true.into())], vec!["\nG95\nM29 S1000\nG98 G84 X12.0000 Y5.0000 Z-6.0000 R20.0000 F1.2500\nG80\nG94\nM3\n"]),
    ] {
        let out = run(&set);
        for t in has {
            assert!(out.contains(t), "{set:?}: {t:?} missing\n{out}");
        }
        post(&f, &p, &haas_with(ProgramInfo { unit: NcUnit::Inch, ..base.clone() }, &set)).unwrap_or_else(|e| panic!("{set:?} inch: {e}"));
    }
    assert!(!run(&[("notes", false.into())]).contains("CAMBENE PROGRAM"));
    // All of them at once, and with mist.
    let all: Vec<(&str, serde_json::Value)> = vec![
        ("sequenceNumbers", "all".into()), ("spaces", false.into()), ("decimals", "3".into()), ("toolList", true.into()), ("notes", false.into()),
        ("optionalStop", true.into()), ("preloadTool", true.into()), ("safeStart", true.into()), ("retract", "G28".into()), ("endPosition", "center".into()),
        ("contourControl", "G05.1".into()), ("radiusArcs", true.into()), ("tapPerRev", true.into()),
    ];
    run(&all);
    post(&f, &p.replace("M8\n", "M7\n"), &haas_with(base.clone(), &all)).unwrap_or_else(|e| panic!("mist: {e}"));
    // G28 is not the machine's own retract height.
    let low = haas_with(ProgramInfo { retract_z: -5.0, ..base.clone() }, &[("retract", "G28".into())]);
    assert!(post(&f, &p.replace("G53 G0 Z0.0000", "G53 G0 Z-5.0000"), &low).unwrap_err().contains("G28"));
    // A value that does not fit: the script's own.
    assert!(run(&[("programNumber", 12345.into()), ("contourControl", "x".into())]).starts_with("%\nO1000 ("));
}

/// A Fanuc whose G0 is not straight (parameter 1401 LRP = 0): a slanted rapid
/// below the safe height is a G1, the cutting feed is written again after it.
#[test]
fn fanuc_writes_slanted_rapids_straight() {
    let f = shipped("fanuc");
    let p = program(true).replace("G0 X6.0000 Y5.0000 Z20.0000\n", "G0 X6.0000 Y5.0000 Z1.0000\nG0 X8.0000 Y7.0000 Z1.0000\nG1 X8.0000 Y7.0000 Z-1.0000\nG0 X8.0000 Y7.0000 Z20.0000\n");
    let out = post(&f, &p, &info()).unwrap_or_else(|e| panic!("{e}"));
    assert!(out.contains("\nG0 X6.0000 Y5.0000 Z1.0000\nG1 X8.0000 Y7.0000 Z1.0000 F5000.000\nG1 X8.0000 Y7.0000 Z-1.0000 F300.000\nG0 X8.0000 Y7.0000 Z20.0000\n"), "{out}");
    let g0 = post(&f, &p, &haas_with(info(), &[("rapids", "G0".into())])).unwrap_or_else(|e| panic!("{e}"));
    assert!(g0.contains("\nG0 X8.0000 Y7.0000 Z1.0000\nG1 X8.0000 Y7.0000 Z-1.0000\n"), "{g0}");
}

/// The data folder's scripts are shared by every version: as shipped,
/// fanuc.js also works in one that does not know its words (0.4.989), and in
/// one without settings and without rapids at a feed (before).
#[test]
fn fanuc_as_shipped_works_in_older_versions() {
    let f = shipped("fanuc");
    let slanted = program(true).replace("G0 X6.0000 Y5.0000 Z20.0000\n", "G0 X8.0000 Y7.0000 Z2.0000\n");
    let mut known = f.clone();
    known.caps.fanuc_words = false;
    let mut before = script_from("t", &format!("{}\nproperty = undefined;", f.source)).unwrap();
    before.caps.fanuc_words = false;
    before.caps.rapid_feed = 0.0;
    for p in [slanted, two_tools().0] {
        for s in [&known, &before] {
            let out = post(s, &p, &info()).unwrap_or_else(|e| panic!("{e}"));
            assert!(out.starts_with("%\nO1000 (TEST)\n") && out.ends_with("M30\n%\n"), "{out}");
        }
    }
}

/// What a Fanuc script may add must not hide a change of the program.
#[test]
fn fanuc_additions_do_not_hide_a_difference() {
    let f = shipped("fanuc");
    let (p, base) = two_tools();
    let i = haas_with(base, &[("safeStart", true.into())]);
    assert!(post(&f, &p, &i).is_ok());
    for (what, src) in [
        ("only preselected, not changed in", "function onToolChange(e) { changedHere = true; tool = e.number; block('T' + e.number); }"),
        ("another tool in a / block", "function optional(t) { emit('/', t.replace('T5', 'T9'), false); }"),
        ("a move in a / block", "function onRapid(e) { optional('G0' + axes(e)); goTo(e, false); }"),
        ("home in X/Y with the tool down", "function onSpindle(e) { if (!e.on) { block('G91 G28 X0.0 Y0.0'); block('G90'); } code(e); }"),
        ("G53 in X/Y with the tool down", "function onSpindle(e) { if (!e.on) block('G53 G0 X0.0 Y0.0'); code(e); }"),
        ("no G90 after G28", "function onMachineRetract(e) { block('G91 G28 Z0.0'); z = null; }"),
        ("home through another point", "function onMachineRetract(e) { block('G91 G28 Z-5.0'); block('G90'); z = null; }"),
        ("a cut with the feed per turn", "function onLinear(e) { block('G95'); block('G1' + axes(e) + feedWord(e.f)); goTo(e, true); }"),
        ("a contour control line with a move", "function onLinear(e) { block('G05.1 Q1' + axes(e)); goTo(e, true); }"),
        ("G05 with high-speed data", "function onLinear(e) { block('G05 P10000'); block('G1' + axes(e) + feedWord(e.f)); goTo(e, true); }"),
        ("Haas's words", "function onSafeLift(e) { block('G187 P1'); block('G0 Z' + len(e.z)); z = e.z; }"),
        ("Haas's coolant", "function onCoolant(e) { block(e.mode === 'off' ? 'M89' : 'M88'); }"),
        ("G84 without M29", "function onRigidTap(e) { block('G98 G84' + axes(e) + word('R', z) + ' F' + fixed(e.pitch * rpm, 6)); block('G80'); block('M3'); }"),
        ("a stop left for an arc", "function onArc(e) { block('M1'); goTo(e, true); }"),
    ] {
        assert!(post(&script_from("t", &format!("{}\n{src}", f.source)).unwrap(), &p, &i).is_err(), "{what}");
    }
}

/// Haas or Fanuc with these settings (id, value), the rest as the script has it.
fn haas_with(base: ProgramInfo, set: &[(&str, serde_json::Value)]) -> ProgramInfo {
    ProgramInfo { options: set.iter().map(|(k, v)| (k.to_string(), v.clone())).collect(), ..base }
}

/// Without numbers, stops and unloading: the bare program.
fn haas_plain(base: ProgramInfo) -> ProgramInfo {
    haas_with(base, &[("sequenceNumbers", "none".into()), ("optionalStop", false.into()), ("preloadTool", false.into()), ("endPosition", "stay".into())])
}

/// Two tools, the second taps; a third section goes on with tool 5.
fn two_tools() -> (String, ProgramInfo) {
    let head = "(CAMbene section 1: Tasche )\nG21 (mm)\nG90 (absolute)\nG17 (XY)\nG54\nG64 P0.0100 Q0\n";
    let start = |n: u32| format!("G94 G40 G80\nS1000\nM3\nG4 P2.0\nM8\no{n} if [#5422 LT 20.0000]\n  G0 Z20.0000\no{n} endif\n");
    let text = format!(
        "{head}(T3 Fraeser)\nT3 M6\nG43 H3\n{}G0 X10.0000 Y5.0000\nG1 X10.0000 Y5.0000 Z-1.0000 F300.000\nG1 X30.0000 Y5.0000 Z-1.0000\n\
         G3 X20.0000 Y15.0000 Z-1.0000 I-10.0000 J0.0000\nG0 X20.0000 Y15.0000 Z20.0000\nM5\nM9\nG53 G0 Z0.0000\n\
         (CAMbene section 2: Gewinde )\n(T5 Bohrer)\nT5 M6\nG43 H5\n{}G0 X12.0000 Y5.0000\nF1250.000\nG33.1 X12.0000 Y5.0000 Z-6.0000 K1.2500\n\
         M5\nM9\nG53 G0 Z0.0000\n(CAMbene section 3: Rest )\n{}G0 X14.0000 Y5.0000\nG1 X14.0000 Y5.0000 Z-2.0000 F200.000\nG0 X14.0000 Y5.0000 Z20.0000\n\
         M5\nM9\nG53 G0 Z0.0000\nM2\n",
        start(100),
        start(101),
        start(102)
    );
    let section = |title: &str, n: u32, d: f64| SectionInfo {
        title: title.into(),
        tool: Some(ToolInfo { number: Some(n), name: format!("Fräser Ø{n}"), kind: "EndMill".into(), diameter: d }),
        work_offset: 1,
        rotary: None,
    };
    (text, ProgramInfo { sections: vec![section("Tasche", 3, 6.0), section("Gewinde", 5, 10.0), section("Rest", 5, 10.0)], ..info() })
}

/// 2026-12-22: Haas: a five-digit program number, 3 decimals, dwell in whole
/// milliseconds, `G84` without `M29`; a rapid that is not along one axis or
/// above everything is a straight `G1` with the rapid feed, and the cutting
/// feed is written again after it.
#[test]
fn haas_writes_its_frame_g84_and_straight_rapids() {
    let h = shipped("haas");
    assert!(h.caps.decimal_point && h.caps.dwell_milliseconds && h.caps.dialect == Control::Haas && h.caps.rapid_feed == 5000.0);
    let i = haas_plain(info());
    let tap = |p: String| p.replace("M5\nM9\n", "F15000.000\nG33.1 X10.0000 Y5.0000 Z-6.0000 K1.2500\nM5\nM9\n");
    let p = tap(program(true));
    let out = post(&h, &p, &i).unwrap_or_else(|e| panic!("{e}"));
    assert!(out.starts_with("%\nO01000 (TEST)\n") && out.ends_with("G53 G0 Z0.000\nM30\n%\n"), "{out}");
    assert!(out.contains("G21\nG90\nG17\nG54\n( T3 SCHAFTFRAESER 6 )\nT3 M6\nG43 H3\n"), "{out}");
    assert!(out.contains("M3\nG4 P5000\nM8\nG0 Z20.000\nG0 X10.000 Y5.000\n"), "{out}");
    assert!(out.contains("G98 G81 X10.000 Y5.000 Z-8.000 R0.500\nG80\n"), "{out}");
    assert!(out.contains("G98 G84 X10.000 Y5.000 Z-6.000 R20.000 F15000.0000\nG80\nM3\n"), "{out}");
    for no in ["#5422", "o100", "G64", "M29", "MSG", "G33.1", "G187", "/"] {
        assert!(!out.lines().filter(|l| !l.starts_with('(')).any(|l| l.contains(no)), "{no}: {out}");
    }
    assert!(out.is_ascii() && out.lines().all(|l| l.len() <= 80), "{out}");
    let manual = post(&h, &program(false), &info()).unwrap();
    assert!(manual.contains("WEITER MIT RESUME)\nN") && manual.contains(" M0\n"), "{manual}");

    // Down in the pocket across, and slanted: G1 with the rapid feed; then
    // the feed of the program again. One axis alone stays G0.
    let link = "G0 X6.0000 Y5.0000 Z20.0000\n";
    let deep = p.replace(link, "G0 X8.0000 Y9.0000 Z-1.0000\nG1 X9.0000 Y9.0000 Z-1.0000\nG0 X9.0000 Y12.0000 Z-1.0000\nG1 X9.5000 Y12.0000 Z-1.0000\nG0 X6.0000 Y5.0000 Z20.0000\n");
    assert_ne!(deep, p);
    let out = post(&h, &deep, &i).unwrap_or_else(|e| panic!("{e}"));
    assert!(
        out.contains(
            "G1 X8.000 Y9.000 Z-1.000 F5000.000\nG1 X9.000 Y9.000 Z-1.000 F300.000\nG0 X9.000 Y12.000 Z-1.000\nG1 X9.500 Y12.000 Z-1.000\nG1 X6.000 Y5.000 Z20.000 F5000.000\n"
        ),
        "{out}"
    );
    assert!(post(&h, &deep, &ProgramInfo { unit: NcUnit::Inch, ..info() }).is_ok());
    let g0 = post(&h, &deep, &haas_with(info(), &[("g0Always", true.into())])).unwrap();
    assert!(g0.contains(" G0 X8.000 Y9.000 Z-1.000\n") && !g0.contains("F5000"), "{g0}");
    let s = |src: &str| script_from("t", &format!("{}\n{src}", h.source)).unwrap();
    // The feed forgotten after such a rapid, another feed for it, or a cut
    // written as a rapid: refused.
    assert!(post(&s("function feedWord(f) { return given(f) ? ' F' + len(f) : ''; }"), &deep, &i).is_err(), "cut at the rapid feed");
    assert!(post(&s("RAPID_FEED = 3000;"), &deep, &i).is_err(), "another feed than declared");
    assert!(post(&s("function onLinear(e) { block('G0' + axes(e)); goTo(e, true); }"), &deep, &i).is_err(), "a cut at rapid");
    // Other controls get neither.
    let mut plain = h.clone();
    plain.caps.rapid_feed = 0.0;
    assert!(post(&plain, &deep, &i).is_err(), "G1 for G0 not declared");
    let mut common = h.clone();
    common.caps.dialect = Control::Common;
    assert!(post(&common, &p, &i).is_err(), "G84 without M29 not declared");
    // Refused by name.
    let short = program(true).replace("G3 X6.0000 Y5.0000 Z-1.0000 I-2.0000 J0.0000", "G3 X10.0000 Y5.0003 Z-1.0000 I-2.0000 J0.0000");
    assert!(post(&h, &short, &i).unwrap_err().contains("arc"));
    let full = program(true).replace("G3 X6.0000 Y5.0000 Z-1.0000 I-2.0000 J0.0000", "G3 X10.0000 Y5.0000 Z-1.0000 I-2.0000 J0.0000");
    assert!(post(&h, &full, &i).is_ok(), "a full circle stays one");
}

/// Haas, 4-axis simultaneous: inverse time with the rotary word, a slanted
/// rapid in between as G1 per minute.
#[test]
fn haas_runs_the_rotary_axis_with_the_others() {
    let h = shipped("haas");
    let sim = program(true).replace(
        "M5\nM9\n",
        "M65 P0\nG0 X10.0000 Y5.0000 Z20.0000 A0.000\nG93\nG1 X11.0000 Y5.0000 Z19.0000 A10.000 F12.500\nG0 X12.0000 Y6.0000 Z20.0000 A20.000\nG1 X11.0000 Y5.0000 Z19.0000 A30.000 F12.500\nG94\nG1 X11.0000 Y5.0000 Z20.0000 A30.000 F100.000\nM5\nM9\n",
    );
    let out = post(&h, &sim, &haas_plain(info())).unwrap_or_else(|e| panic!("{e}"));
    assert!(out.contains("G93\nG1 X11.000 Y5.000 Z19.000 A10.000 F12.500\nG94\nG1 X12.000 Y6.000 Z20.000 A20.000 F5000.000\nG93\nG1 X11.000 Y5.000 Z19.000 A30.000 F12.500\nG94\n"), "{out}");
    assert!(post(&h, &sim, &ProgramInfo { unit: NcUnit::Inch, ..info() }).is_ok());
    // Clamp codes stand alone, without a number.
    let numbered = post(&h, &sim, &info()).unwrap();
    assert!(numbered.contains("\nM65 P0\n"), "{numbered}");
}

/// Every setting of the Haas script, each value: the program still does what
/// the checked one does, and holds what was asked for.
#[test]
fn every_haas_setting_writes_a_checked_program() {
    let h = shipped("haas");
    let (p, base) = two_tools();
    let run = |set: &[(&str, serde_json::Value)]| post(&h, &p, &haas_with(base.clone(), set)).unwrap_or_else(|e| panic!("{set:?}: {e}"));
    let d = run(&[]);
    assert!(d.contains("(T3  D=6  FRAESER D3)\n(T5  D=10  FRAESER D5)\n"), "{d}");
    assert!(d.contains("\nN10 G21\nN15 G90\n") && d.contains(" T3 M6\n") && d.contains(" G43 H3\n"), "{d}");
    // Preselected ahead, back to the first at the end; M1 before the change.
    assert!(d.matches(" T5\n").count() == 1 && d.matches(" T3\n").count() == 1 && d.matches(" M1\n").count() == 1, "{d}");
    // The part (X 10 .. 30) in the middle, Y home, then the end.
    let tail: Vec<&str> = d.lines().rev().take(5).map(|l| l.split_once(' ').map_or(l, |x| x.1)).collect();
    assert_eq!(tail, ["%", "M30", "G53 G0 Y0.0", "G0 X20.000", "G53 G0 Z0.000"], "{d}");

    for (set, has) in [
        (vec![("programNumber", 7.into())], vec!["\nO00007 ("]),
        (vec![("sequenceNumbers", "toolChange".into())], vec!["\nN10 T3 M6\n", "\nN15 T5 M6\n", "\nG21\n"]),
        (vec![("sequenceStart", 100.into()), ("sequenceStep", 1.into())], vec!["\nN100 G21\nN101 G90\n"]),
        (vec![("spaces", false.into())], vec!["T3M6\n", "G43H3\n", "G1X10.000Y5.000Z-1.000F300.000\n"]),
        (vec![("cycleTools", true.into())], vec!["\n/N", " T3 M6\n/N", " M0\n/N", " T5 M6\n/N"]),
        (vec![("safeStart", true.into()), ("sequenceNumbers", "none".into())], vec!["\n/T5 M6\n/G90 G94 G17 G54\n/G43 H5\n/S1000 M3\n/M8\nG0 Z20.000\n"]),
        (vec![("retract", "G28".into())], vec![" G28 G91 Z0.0\n", " G90\n"]),
        (vec![("endPosition", "home".into())], vec![" G53 G0 X0.0 Y0.0\n"]),
        (vec![("smoothing", "3".into())], vec![" G187 P3\n", " G187\n"]),
        (vec![("chipConveyor", true.into())], vec![" M31\n", " M33\n"]),
        (vec![("floodCoolant", "through".into()), ("sequenceNumbers", "none".into())], vec!["M88\nS1000\nM3\nG4 P2000\nG0 Z20.000\n", "M5\nM89\n"]),
        (vec![("floodCoolant", "both".into()), ("sequenceNumbers", "none".into())], vec!["M88\nM8\nS1000\nM3\n", "M89\nM9\n"]),
        (vec![("radiusArcs", true.into())], vec![" G3 X20.000 Y15.000 Z-1.000 R10.000\n"]),
        (vec![("tapPerRev", true.into()), ("sequenceNumbers", "none".into())], vec!["G95\nG98 G84 X12.000 Y5.000 Z-6.000 R20.000 F1.2500\nG80\nG94\nM3\n"]),
    ] {
        let out = run(&set);
        for t in has {
            assert!(out.contains(t), "{set:?}: {t:?} missing\n{out}");
        }
        assert!(out.lines().all(|l| l.len() <= 80), "{set:?}");
        // In inches as well.
        post(&h, &p, &haas_with(ProgramInfo { unit: NcUnit::Inch, ..base.clone() }, &set)).unwrap_or_else(|e| panic!("{set:?} inch: {e}"));
    }
    for (id, gone) in [("optionalStop", " M1\n"), ("preloadTool", " T5\n"), ("toolList", "(T3  D=")] {
        assert!(!run(&[(id, false.into())]).contains(gone), "{id}");
    }
    // All of them at once.
    let all = run(&[
        ("safeStart", true.into()), ("cycleTools", true.into()), ("smoothing", "1".into()), ("chipConveyor", true.into()), ("retract", "G28".into()),
        ("floodCoolant", "both".into()), ("radiusArcs", true.into()), ("tapPerRev", true.into()), ("spaces", false.into()), ("notes", false.into()),
    ]);
    assert!(all.contains("M88\n"), "{all}");
    // Mist: refused until the machine says what it is.
    let mist = p.replace("M8\n", "M7\n");
    assert!(post(&h, &mist, &base).unwrap_err().contains("M7"));
    for (v, on, off) in [("air", " M83\n", " M84\n"), ("airThrough", " M73\n", " M74\n")] {
        let out = post(&h, &mist, &haas_with(base.clone(), &[("mistCoolant", v.into())])).unwrap_or_else(|e| panic!("{v}: {e}"));
        assert!(out.contains(on) && out.contains(off), "{out}");
    }
    // G28 is not the machine's own retract height.
    assert!(post(&h, &p.replace("G53 G0 Z0.0000", "G53 G0 Z-5.0000"), &haas_with(ProgramInfo { retract_z: -5.0, ..base.clone() }, &[("retract", "G28".into())])).is_err());
    // A value that does not fit: the script's own.
    assert!(run(&[("smoothing", "9".into()), ("programNumber", 123456.into()), ("spaces", "x".into())]).contains("O01000"));
}

/// The chosen settings of a script are kept in the machine profile, for each
/// control its own; a file without them has none.
#[test]
fn post_settings_are_kept_in_the_machine_profile() {
    use crate::cam::tool_library::MachineProfile;
    let mut m = MachineProfile { post: "haas".into(), ..Default::default() };
    assert!(!serde_json::to_string(&m).unwrap().contains("post_options"));
    m.post_options.insert("haas".into(), haas_with(info(), &[("smoothing", "2".into()), ("programNumber", 42.into())]).options);
    let back: MachineProfile = serde_json::from_str(&serde_json::to_string(&m).unwrap()).unwrap();
    assert_eq!(back.post_options, m.post_options);
}

/// What a Haas script may add must not hide a change of the program.
#[test]
fn haas_additions_do_not_hide_a_difference() {
    let h = shipped("haas");
    let (p, base) = two_tools();
    let s = |src: &str| script_from("t", &format!("{}\n{src}", h.source)).unwrap();
    let i = haas_with(base, &[("safeStart", true.into()), ("sequenceNumbers", "none".into())]);
    assert!(post(&h, &p, &i).is_ok());
    for (what, src) in [
        ("only preselected, not changed in", "function onToolChange(e) { changes++; changedHere = true; tool = e.number; block('T' + e.number); }"),
        ("the coolant stays on", "function onCoolant(e) { if (e.mode === 'off') block('M89'); else block('M8'); }"),
        ("another tool in a / block", "function optional(t) { flushStart(); emit('/', t.replace('T5', 'T9'), false); }"),
        ("a move in a / block", "function onRapid(e) { optional('G0' + axes(e)); goTo(e, false); }"),
        ("home in X/Y with the tool down", "function onSpindle(e) { if (!e.on) block('G53 G0 X0.0 Y0.0'); code(e); }"),
        ("a cut with the feed per turn", "function onFeed(e) { block('G95'); block(feedWord(e.f).trim()); }"),
        ("a smoothing line with a move", "function onLinear(e) { block('G187 P1' + axes(e)); goTo(e, true); }"),
        ("a stop left out", "function onArc(e) { block('M1'); goTo(e, true); }"),
        ("moved after the last retract with Z", "function onEnd(e) { block('G0 X0.0 Z0.0'); block('M30'); }"),
    ] {
        assert!(post(&s(src), &p, &i).is_err(), "{what}");
    }
}

/// The reader: Fanuc's dwell in seconds, its rigid tap.
/// Fanuc and Haas read `G41 D…` on the line of a straight move only; the
/// other side, a missing one and one that stays on are differences.
#[test]
fn the_reader_knows_g41_with_a_table() {
    let read = |t: &str, control: Control| reader::read_with(t, "", "", 'A', reader::Dialect { control, ..Default::default() });
    for c in [Control::Fanuc, Control::Haas] {
        let ok = "G90 G21\nG0 X0. Y0. Z5.\nG41 D55 G0 X2. Y0.\nG1 Z-1. F100.\nG1 X9.\nG0 Z5.\nG40\nG0 X0.\nM30\n";
        let want = read(ok, c).unwrap();
        assert_eq!(want.iter().map(|e| e.state.comp).collect::<Vec<_>>(), [0, 41, 41, 41, 41, 0, 0]);
        for other in [ok.replace("G41 D55 ", ""), ok.replace("G41", "G42"), ok.replace("G40\n", "")] {
            assert!(reader::compare(&want, &read(&other, c).unwrap()).is_some(), "{other}");
        }
        for bad in ["G41 G0 X2. Y0.", "G41 D55", "G41 D0 G0 X2. Y0.", "G41 D5.5 G0 X2. Y0.", "G41 D55 G0 X2. Z1.", "G41 D55 G2 X2. Y0. I1. J0.", "D55 G0 X2. Y0."] {
            assert!(read(&ok.replace("G41 D55 G0 X2. Y0.", bad), c).is_err(), "{bad}");
        }
        assert!(read(&ok.replace("G1 X9.", "G42 D55 G1 X9."), c).is_err());
    }
    assert!(read("G90 G21\nG0 X0 Y0\nG41 D55 G0 X2\nM2\n", Control::Common).is_err());
}

#[test]
fn the_reader_knows_fanucs_tap_and_dwell() {
    let a = reader::read("G21\nG90\nS500\nM3\nG0 X0 Y0 Z5\nF625\nG33.1 X0 Y0 Z-10 K1.25\nG4 P2\n", "", "", 'A').unwrap();
    let b = reader::read("G21\nG90\nS500\nM3\nG0 X0. Y0. Z5.\nF625.\nM29 S500\nG98 G84 X0. Y0. Z-10. R5. F625.\nG80\nG4 X2.\n", "", "", 'A').unwrap();
    assert_eq!(reader::compare(&a, &b), None, "{a:?}\n{b:?}");
    assert!(reader::read("S500\nM3\nG0 X0 Y0 Z5\nG98 G84 X0 Y0 Z-10 R5 F625\n", "", "", 'A').is_err(), "no M29");
    assert!(reader::read("S500\nM3\nG0 X0 Y0 Z5\nM29 S500\nG98 G84 X0 Y0 Z-10 R2 F625\n", "", "", 'A').is_err(), "R below");
    assert!(reader::read("G4 X2\n", "", "", 'A').is_err(), "a Fanuc X without point");
}

/// 2026-12-21: UCCNC (Stepcraft): dwell in milliseconds, plain G64, no
/// o-words, MSG or G91.1, one modal word per line, T apart from M6; tapping
/// rigid (G33.1) and floating, 4-axis simultaneous as LinuxCNC writes them.
#[test]
fn uccnc_writes_milliseconds_one_word_lines_and_keeps_the_taps() {
    let u = shipped("uccnc");
    let extra = "F15000.000\nG33.1 X10.0000 Y5.0000 Z-6.0000 K1.2500\n\
                 M49\nS300\nM3\nG1 X10.0000 Y5.0000 Z-6.0000 F375.000\nM4\nG1 X10.0000 Y5.0000 Z20.0000\nM5\nM48\n\
                 G93\nG1 X11.0000 Y5.0000 Z20.0000 A10.000 F12.500\nG94\nM5\nM9\n";
    let p = program(true).replace("G54\n", "G54\nM65 P0\nG0 A90.000\nM64 P0\n").replace("M5\nM9\n", extra);
    let out = post(&u, &p, &info()).unwrap_or_else(|e| panic!("{e}"));
    assert!(out.contains("( CAMbene program: 1 operations, UCCNC )") && out.contains("G64 from the UCCNC settings"), "{out}");
    assert!(out.contains("G54\nM65 P0\nG0 A90.000\nM64 P0\nG64\n( T3 Schaftfraeser 6 )\nT3\nM6\nG43 H3\nG94\nG40\nG80\nS12000\nM3\nG4 P5000\nM8\nG0 Z20.0000\n"), "{out}");
    assert!(out.contains("G98 G81 X10.0000 Y5.0000 Z-8.0000 R0.5000\nG80\n") && out.contains("G33.1 X10.0000 Y5.0000 Z-6.0000 K1.2500\nM49\n"), "{out}");
    assert!(out.contains("M48\nG93\nG1 X11.0000 Y5.0000 Z20.0000 A10.000 F12.500\nG94\n") && out.ends_with("G53 G0 Z0.0000\nM30\n"), "{out}");
    for no in ["#5422", "o100", "G64 P", "G91.1", "MSG", "G4 P5.0"] {
        assert!(!out.contains(no), "{no}: {out}");
    }
    let manual = post(&u, &program(false), &info()).unwrap();
    assert!(manual.contains("\n(T3 Schaftfraeser 6: eingespannt und Z angetastet? Weiter mit Resume)\nM0\n"), "{manual}");
    // A dwell in seconds is refused here: UCCNC would wait 5 ms.
    let s = |src: &str| script_from("t", &format!("{}\n{src}", u.source)).unwrap();
    assert!(post(&s("function onDwell(e) { writeln(e.raw); }"), &p, &info()).is_err(), "G4 P5.0 read as 5 ms");
    let half = program(true).replace("G4 P5.0\n", "G4 P0.25\n");
    assert!(post(&u, &half, &info()).unwrap().contains("\nG4 P250\n"));
}

/// A QtPlasmaC program as `qtplasmac_program` writes it (plate, a small
/// hole slower with the height control off).
fn plasma() -> String {
    "(Teil: platte.dxf  Datum: 2026-12-19 10:00)\n(CAMbene Plasma - QtPlasmaC - Baustahl 5 mm)\n\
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
    assert_eq!(m.nc_unit, NcUnit::Mm, "older profiles");
    let back: MachineProfile = serde_json::from_str(&serde_json::to_string(&MachineProfile { post: "mach4".into(), nc_unit: NcUnit::Inch, ..m }).unwrap()).unwrap();
    assert_eq!((back.post.as_str(), back.nc_unit), ("mach4", NcUnit::Inch));
}

/// 2026-12-19: an own M-code for the tool change (Setup → M6 Werkzeugwechsel
/// → Befehl): written instead of M6 after the T number, read back as the
/// change; a standard code or no M-code at all is refused.
#[test]
fn an_own_tool_change_code_replaces_m6() {
    let p = program(true);
    let own = ProgramInfo { tool_change_code: "m106".into(), ..info() };
    for script in ["linuxcnc", "mach3", "mach4"] {
        let out = post(&shipped(script), &p, &own).unwrap();
        assert!(out.contains("T3 M106\n") && !out.contains("M6\n"), "{script}: {out}");
    }
    // Manual change: nothing to replace.
    let manual = program(false);
    assert_eq!(post(&shipped("linuxcnc"), &manual, &own).unwrap(), manual);
    // Read back, M106 is a tool change; a dropped change is still noticed.
    let dropped = "function onToolChange(e) {}\n";
    let s = shipped("linuxcnc");
    let broken = Script { source: format!("{}\n{dropped}", s.source), ..s };
    assert!(post(&broken, &p, &own).is_err());
    for bad in ["M3", "M30", "M64", "X6", "M", "M6.5", "G43"] {
        let info = ProgramInfo { tool_change_code: bad.into(), ..info() };
        assert!(post(&shipped("linuxcnc"), &p, &info).is_err(), "{bad}");
    }
    assert_eq!(crate::cam::tool_library::m6_code_number(" M106 "), Ok(106));
    assert_eq!(crate::cam::tool_library::m6_code_number("M6"), Ok(6));
}

/// 2026-12-26: Heidenhain Klartext: its own frame, tool call with length and
/// speed, FMAX, pole and arc, cycles 200 and 207, the retract at the machine
/// datum; read back by a reader of its own and the same as the checked
/// program.
#[test]
fn heidenhain_writes_klartext_that_does_the_same() {
    let h = shipped("heidenhain");
    assert!(h.caps.m6 && h.caps.length_offset && !h.caps.manual_tool_change && !h.caps.rotary && !h.caps.floating_tapping);
    let info = ProgramInfo { stock: Some([[0.0, 0.0, -20.0], [100.0, 50.5, 0.0]]), ..info() };
    let p = program(true)
        .replace("M5\nM9\n", "G98 G83 X20.0000 Y5.0000 Z-8.0000 R0.5000 Q3.0000\nG80\nF15000.000\nG33.1 X20.0000 Y6.0000 Z-6.0000 K1.2500\nM5\nM9\n");
    let out = post(&h, &p, &info).unwrap_or_else(|e| panic!("{e}"));
    for t in [
        "0 BEGIN PGM TEIL_1 MM\n1 BLK FORM 0.1 Z X+0 Y+0 Z-20\n2 BLK FORM 0.2 X+100 Y+50.5 Z+0\n",
        " CYCL DEF 247 DATUM SETTING ~\n    Q339=+1 ;DATUM NUMBER\n",
        " TOOL CALL 3 Z S12000\n",
        " M3\n",
        " CYCL DEF 9.1 DWELL 5\n",
        " L Z+20 R0 FMAX\n",
        " L X+10 Y+5 Z-1 R0 F300\n",
        " CC X+8 Y+5\n",
        " C X+6 Y+5 DR+ R0\n",
        " Q200=+0.2 ;SET-UP CLEARANCE ~\n    Q201=-8.3 ;DEPTH ~\n    Q206=120 ;FEED RATE FOR PLNGNG ~\n    Q202=+8.3 ;PLUNGING DEPTH ~\n",
        " Q203=+0.3 ;SURFACE COORDINATE ~\n    Q204=+19.7 ;2ND SET-UP CLEARANCE ~\n",
        " L X+10 Y+5 R0 FMAX M99\n",
        // The peck from R: 0.2 of it above the surface the TNC counts from.
        " Q202=+2.8 ;PLUNGING DEPTH ~\n",
        " CYCL DEF 207 RIGID TAPPING NEW ~\n",
        " Q239=+1.25 ;THREAD PITCH ~\n",
        " L Z+0 R0 FMAX M91\n",
    ] {
        assert!(out.contains(t), "{t:?} missing\n{out}");
    }
    assert!(out.ends_with(" END PGM TEIL_1 MM\n") && out.is_ascii(), "{out}");
    assert!(!out.contains("G0") && !out.contains("LinuxCNC") && !out.contains("(MSG"), "{out}");
    // Every setting, with two tools and a section without a change.
    let (two, base) = two_tools();
    let run = |set: &[(&str, serde_json::Value)]| post(&h, &two, &haas_with(base.clone(), set)).unwrap_or_else(|e| panic!("{set:?}: {e}"));
    let d = run(&[]);
    assert!(d.contains(" TOOL CALL 5 Z S1000\n") && d.contains(" TOOL CALL S1000\n"), "{d}");
    // After the tap the spindle runs again.
    assert!(d.contains(" R0 FMAX M99\n") && d.split("CYCL DEF 207").nth(1).unwrap().split("M99\n").nth(1).unwrap().split_once(' ').unwrap().1.starts_with("M3\n"), "{d}");
    assert!(!d.contains("TOOL DEF") && !d.contains("CYCL DEF 32") && !d.contains(" M1\n"));
    assert!(run(&[("optionalStop", true.into())]).contains(" M1\n"));
    assert!(run(&[("preloadTool", true.into())]).contains(" TOOL DEF 5\n"));
    assert!(run(&[("tolerance", true.into())]).contains(" CYCL DEF 32.1 T0.01\n"));
    assert!(run(&[("toolList", true.into())]).contains(" ; T3 D=6 Fraeser D3\n"));
    assert!(!run(&[("notes", false.into())]).contains("CAMbene program"));
    // The approach before the speed, as the export writes it.
    let late = p.replace("S12000\nM3\n", "").replace("G0 X10.0000 Y5.0000\n", "G0 X10.0000 Y5.0000\nS12000\nM3\n");
    let l = post(&h, &late, &info).unwrap_or_else(|e| panic!("{e}"));
    assert!(l.contains(" TOOL CALL 3 Z\n") && l.contains(" TOOL CALL S12000\n"), "{l}");
    // What it cannot do is refused by name.
    let refused = |p: &str, i: &ProgramInfo, what: &str| {
        let e = post(&h, p, i).unwrap_err();
        assert!(e.contains(what), "{what}: {e}");
    };
    refused(&p, &ProgramInfo { unit: NcUnit::Inch, ..info.clone() }, "millimetres");
    refused(&program(false), &info, "M6");
    refused(&p.replace("G43 H3\n", ""), &info, "G43");
    refused(&p.replace("G43 H3\n", "G43 H4\n"), &info, "length");
    refused(&p, &ProgramInfo { tool_change_code: "M106".into(), ..info.clone() }, "TOOL CALL");
    refused(&p.replace("G54\n", "G54\nM65 P0\nG0 A90.000\nM64 P0\n"), &info, "rotary");
}

/// Helices (thread milling): the TNC reckons their end from the angle; over
/// many turns the end stays where the checked program has it.
#[test]
fn heidenhain_helices_keep_their_place() {
    let h = shipped("heidenhain");
    for (cw, r) in [(false, 3.217_f64), (true, 41.533)] {
        let at = |k: usize| {
            let a = k as f64 * if cw { -2.1 } else { 2.1 };
            (10.0 + r * a.cos(), 5.0 + r * a.sin(), -1.0 - 0.0373 * k as f64)
        };
        let mut moves = format!("G0 X{:.4} Y{:.4} Z20.0000\nG1 X{:.4} Y{:.4} Z-1.0000 F300.000\n", at(0).0, at(0).1, at(0).0, at(0).1);
        for k in 0..60 {
            let (a, b) = (at(k), at(k + 1));
            moves += &format!("{} X{:.4} Y{:.4} Z{:.4} I{:.4} J{:.4}\n", if cw { "G2" } else { "G3" }, b.0, b.1, b.2, 10.0 - a.0, 5.0 - a.1);
        }
        let p = program(true);
        let (head, rest) = p.split_once("G0 X10.0000 Y5.0000 Z20.0000\n").unwrap();
        let tail = rest.split_once("F120.000\n").unwrap().1;
        let end = at(60);
        let p = format!("{head}{moves}G0 X{:.4} Y{:.4} Z20.0000\nF120.000\n{tail}", end.0, end.1);
        let out = post(&h, &p, &info()).unwrap_or_else(|e| panic!("cw {cw}: {e}"));
        assert_eq!(out.matches(" CP IPA").count(), 60, "{out}");
        assert!(out.contains(if cw { " CP IPA-" } else { " CP IPA+" }) && out.contains(" IZ-0.0373 "), "{out}");
    }
}

/// The Klartext reader vouches for nothing it does not know, and a changed
/// program is found.
#[test]
fn heidenhain_reader_refuses_what_it_does_not_know() {
    let h = shipped("heidenhain");
    let p = program(true).replace("M5\nM9\n", "G98 G83 X20.0000 Y5.0000 Z-8.0000 R0.5000 Q3.0000\nG80\nF15000.000\nG33.1 X20.0000 Y6.0000 Z-6.0000 K1.2500\nM5\nM9\n");
    let good = post(&h, &p, &info()).unwrap();
    let want = klartext::read(&good).unwrap_or_else(|e| panic!("{e}"));
    let same = |t: &str| klartext::read(t).is_ok_and(|g| reader::compare(&want, &g).is_none());
    assert!(same(&good));
    for (a, b) in [
        ("Z-1 R0 F300", "Z-1.001 R0 F300"),
        ("Z-1 R0 F300", "Z-1 R0 F3000"),
        ("Z-1 R0 F300", "Z-1 R0"),
        ("Z-1 R0 F300", "Z-1 R0 FMAX"),
        ("Z-1 R0 F300", "Z-1 RL F300"),
        ("Z-1 R0 F300", "IZ-1 R0 F300"),
        ("DR+", "DR-"),
        ("CC X+8", "CC X+8.1"),
        ("S12000", "S1200"),
        ("TOOL CALL 3", "TOOL CALL 4"),
        ("FMAX M91", "FMAX"),
        ("FMAX M91", "FMAX M92"),
        ("FMAX M91", "F500 M91"),
        ("Q339=+1", "Q339=+2"),
        ("Q339=+1", "Q339=Q1"),
        ("Q201=-8.3", "Q201=+8.3"),
        ("Q202=+2.8", "Q202=+3.8"),
        ("Q203=+0.3", "Q203=+1.3"),
        ("Q204=+19.7", "Q204=+9.7"),
        ("Q239=+1.25", "Q239=-1.25"),
        ("Q239=+1.25", "Q239=+1.5"),
        ("DWELL 5", "DWELL 1"),
        ("BEGIN PGM TEIL_1 MM", "BEGIN PGM TEIL_1 INCH"),
        ("END PGM TEIL_1", "END PGM TEIL_2"),
        (" M8\n", " M7\n"),
        (" M3\n", " M4\n"),
        (" M5\n", " M136\n"),
        ("L Z+20 R0 FMAX", "FN 0: Q1 = +5"),
        ("L Z+20 R0 FMAX", "L Z+Q1 R0 FMAX"),
        ("L Z+20 R0 FMAX", "LP PR+3 PA+270"),
    ] {
        assert!(good.contains(a), "{a}");
        assert!(!same(&good.replacen(a, b, 1)), "{a} -> {b} not noticed");
    }
    // A block gone: the numbers tell; numbered anew: the moves do.
    let line = good.lines().find(|l| l.ends_with(" L X+10 Y+5 R0 FMAX")).unwrap();
    assert!(!same(&good.replace(&format!("{line}\n"), "")));
    let mut n = 0;
    let anew: String = good.lines().filter(|l| *l != line).map(|l| {
        if l.starts_with("    ") { return format!("{l}\n"); }
        n += 1;
        format!("{} {}\n", n - 1, l.split_once(' ').unwrap().1)
    }).collect();
    assert!(klartext::read(&anew).is_ok() && !same(&anew));
    // The spindle not started again after the tap.
    let tap = good.split("CYCL DEF 207").nth(1).unwrap().lines().find(|l| l.ends_with(" M3")).unwrap();
    let still = good.replace(tap, &tap.replace("M3", "; M3"));
    let after = |t: &str| klartext::read(t).unwrap().last().unwrap().state.spindle;
    assert_eq!((after(&good), after(&still)), (0, 0));
    assert!(klartext::read("0 BEGIN PGM A MM\n1 L X+1 R0 FMAX\n2 M30\n3 END PGM A MM\n").is_err(), "no datum chosen");
    // The end of an arc off its circle, a helix against its direction.
    let head = "0 BEGIN PGM A MM\n1 CYCL DEF 247 X ~\n Q339=1\n2 L X+0 Y+0 Z+0 FMAX\n3 CC X+5 Y+0\n";
    let end = "\n5 M30\n6 END PGM A MM\n";
    assert!(klartext::read(&format!("{head}4 C X+10 Y+0 DR+ F100{end}")).is_ok());
    assert!(klartext::read(&format!("{head}4 C X+10.1 Y+0 DR+ F100{end}")).is_err());
    assert!(klartext::read(&format!("{head}4 CP IPA-90 IZ+1 DR+ F100{end}")).is_err());
}

/// G59.1 to G59.3 are zeros of their own: read back as such, not as G59; six
/// for a script that does not say more.
#[test]
fn the_nine_zeros_are_told_apart() {
    let l = shipped("linuxcnc");
    assert_eq!((l.work_offsets(), shipped("grbl").work_offsets(), shipped("heidenhain").work_offsets()), (9, 6, 6));
    for g in ["G59", "G59.1", "G59.2", "G59.3"] {
        let p = program(true).replace("\nG54\n", &format!("\n{g}\n"));
        assert_eq!(post(&l, &p, &info()).unwrap(), p);
    }
    let p = program(true).replace("\nG54\n", "\nG59.1\n");
    let wrong = script_from("t", &format!("{}\nfunction onWorkOffset(e) {{ writeln('G59'); }}", shipped("linuxcnc").source)).unwrap();
    assert!(post(&wrong, &p, &info()).is_err());
}

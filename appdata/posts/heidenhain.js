// cam-develop post processor: Heidenhain TNC in Klartext (iTNC 530,
// TNC 320 / 620 / 640, TNC 7; milling with three axes).
//
// Klartext is no G-code: cam-develop reads the output back with a reader of
// its own (`dialect: "heidenhain"`), which refuses every block not named here.
// - `BEGIN PGM .. MM`, numbered blocks, `END PGM`; always in millimetres (an
//   inch program would count its feeds in 1/10 inch/min; every TNC runs a
//   program in mm);
// - G54 .. G59 are the rows 1 .. 6 of the preset table (`CYCL DEF 247`);
// - `TOOL CALL n Z` (with S, or the speed alone after it) changes the tool and applies its length from the tool
//   table: the setup must say M6 with G43 H;
// - rapids are `L .. FMAX`, a straight line;
// - arcs as `CC` and `C`, on a helix `CP IPA.. IZ..`;
// - the retract is `L Z.. FMAX M91` (machine datum; the tool length is not
//   taken into account there);
// - drilling as cycle 200, called with `M99`. The TNC counts the plunging
//   depth Q202 from the surface Q203, the checked program from R: the
//   surface is written Q200 below R and Q202 is less by Q200. So the first
//   peck ends where the checked one does and no later one is deeper;
// - rigid tapping as cycle 207, then `M3` again: an iTNC 530 leaves the
//   spindle standing after it.
// See linuxcnc.js for the events.

var description = "Heidenhain (Klartext)";

var capabilities = {
  manualToolChange: false,
  m6: true,
  lengthOffset: true,
  drillCycles: true,
  arcs: true,
  rigidTapping: true,
  floatingTapping: false,
  rotary: false,
  simultaneous: false,
  dialect: "heidenhain",
  maxLineLength: 0,
};

var properties = {
  notes: { title: { de: "Technische Hinweise als Kommentar", en: "Technical notes as comments" }, type: "boolean", value: true,
    description: { de: "Datei, Datum und Prüfhinweise von cam-develop. Die Namen der Operationen stehen immer im Programm.", en: "File, date and check notes of cam-develop. The names of the operations are always written." } },
  toolList: { title: { de: "Werkzeugliste im Kopf", en: "Tool list in the header" }, type: "boolean", value: false },
  optionalStop: { title: { de: "M1 vor jedem Werkzeugwechsel", en: "M1 before every tool change" }, type: "boolean", value: false },
  preloadTool: { title: { de: "Nächstes Werkzeug vorwählen (TOOL DEF)", en: "Preload the next tool (TOOL DEF)" }, type: "boolean", value: false },
  tolerance: { title: { de: "Bahntoleranz mit Zyklus 32", en: "Path tolerance with cycle 32" }, type: "boolean", value: false,
    description: { de: "Schreibt die Toleranz, mit der cam-develop geprüft hat. Aus: Es gilt die Einstellung der Maschine.", en: "Writes the tolerance cam-develop checked with. Off: the machine's own setting counts." } },
};

// Set-up clearance of the cycles [mm].
var CLEARANCE = 0.2;

var program = null, name = "";
var block = 0;
// Where the tool is (null: not known).
var x = null, y = null, z = null;
var tool = null, called = null, rpm = null;
var feed = null, written = null;
// The cycle defined last, as text.
var cycle = null;
var changes = 0, sections = -1;

// ---- text -----------------------------------------------------------------

function plain(text) {
  return ascii(String(text)
    .replace(/Ä/g, "Ae").replace(/Ö/g, "Oe").replace(/Ü/g, "Ue").replace(/[Øø]/g, "D")
    .replace(/ä/g, "ae").replace(/ö/g, "oe").replace(/ü/g, "ue").replace(/ß/g, "ss"))
    .replace(/[~;]/g, "-").replace(/\s+/g, " ").trim();
}
// One block; every line but the last goes on with "~".
function out(lines) {
  if (typeof lines === "string") lines = [lines];
  for (var i = 0; i < lines.length; i++) {
    writeln((i ? "    " : block + " ") + lines[i] + (i < lines.length - 1 ? " ~" : ""));
  }
  block++;
}
function note(text) { out("; " + plain(text)); }

function given(v) { return v !== null && v !== undefined; }
function r4(v) { return Number(fixed(v, 4)); }
// With its sign, as the control writes it: X+10, X-0.5.
function num(v) {
  var s = trim(fixed(v, 4));
  return s.charAt(0) === "-" ? s : "+" + s;
}
function word(letter, v) { return given(v) ? " " + letter + num(v) : ""; }
function axes(e) { return word("X", e.x) + word("Y", e.y) + word("Z", e.z); }
function goTo(e) {
  if (given(e.x)) x = r4(e.x);
  if (given(e.y)) y = r4(e.y);
  if (given(e.z)) z = r4(e.z);
}
function feedWord(f) {
  if (given(f)) feed = f;
  if (feed === null) refuse("Heidenhain: a cut without a feed");
  var t = trim(fixed(feed, 3));
  if (written === t) return "";
  written = t;
  return " F" + t;
}

// ---- program --------------------------------------------------------------

function onOpen(p) {
  program = p;
  if (p.unit !== "mm") refuse("Heidenhain: programs are written in millimetres only; set the unit of the NC program to mm (a TNC runs it whatever its display shows)");
  if (p.toolChangeCode && p.toolChangeCode.toUpperCase() !== "M6") refuse("Heidenhain: TOOL CALL changes the tool; set the code of the tool change back to M6");
  name = plain(p.name || "").replace(/[^A-Za-z0-9_-]/g, "_").toUpperCase() || "TOOLPATH";
  out("BEGIN PGM " + name + " MM");
  var s = p.stock;
  if (s) {
    out("BLK FORM 0.1 Z" + axes({ x: s[0][0], y: s[0][1], z: s[0][2] }));
    out("BLK FORM 0.2" + axes({ x: s[1][0], y: s[1][1], z: s[1][2] }));
  }
  note(p.machine);
  if (option("toolList")) toolList();
}
function option(id) { return property(id); }
function toolList() {
  var seen = {};
  for (var i = 0; i < program.sections.length; i++) {
    var t = program.sections[i].tool;
    if (!t || !given(t.number) || seen[t.number]) continue;
    seen[t.number] = true;
    note("T" + t.number + " D=" + trim(fixed(t.diameter, 3)) + " " + t.name);
  }
}
function onClose(p) { out("END PGM " + name + " MM"); }

function onComment(e) {
  if (!option("notes")) return;
  note(e.text.replace("LinuxCNC", description).replace("path blending limited by G64 P", "no path blending word"));
}
function onSection(e) { sections++; note(e.title); }
function onOperation(e) { if (option("notes")) note(e.name); }
function onMessage(e) { note(e.text); }

// The frame says it, or it is how a TNC reads every block.
function onUnits(e) {}
function onAbsolute(e) {}
function onPlane(e) {}
function onModes(e) {}
function onCycleOff(e) {}

function onWorkOffset(e) {
  ready();
  cycle = null;
  out(["CYCL DEF 247 DATUM SETTING", "Q339=+" + e.index + " ;DATUM NUMBER"]);
}
function onBlending(e) {
  if (!option("tolerance")) return;
  cycle = null;
  out("CYCL DEF 32.0 TOLERANCE");
  out("CYCL DEF 32.1 T" + trim(fixed(e.tolerance, 4)));
}

// ---- tool, spindle, coolant -----------------------------------------------

function nextTool(current) {
  var s = program.sections;
  for (var i = Math.max(sections, 0) + 1; i < s.length; i++) {
    if (s[i].tool && given(s[i].tool.number) && s[i].tool.number !== current) return s[i].tool.number;
  }
  return null;
}
// Written with its speed when that comes next in the checked program, else
// without: then the speed follows alone.
function onToolChange(e) {
  if (e.manual) refuse("Heidenhain: TOOL CALL needs M6 and the tool table");
  if (changes > 0 && option("optionalStop")) out("M1");
  changes++;
  called = e.number;
  tool = null;
}
function onLengthOffset(e) {
  if (e.h !== called) refuse("Heidenhain: TOOL CALL applies the length of its own tool, not of another");
  tool = called;
}
function onSpindleSpeed(e) { speed(e.rpm); }
function speed(s) {
  rpm = s;
  var t = " S" + trim(fixed(s, 0));
  if (called === null) out("TOOL CALL" + t);
  else call(t);
}
function call(t) {
  if (tool === null) refuse("Heidenhain: TOOL CALL always applies the tool length; switch on G43 H after M6 in the setup");
  out("TOOL CALL " + tool + " Z" + t);
  called = null;
  cycle = null;
  written = null;
  if (!option("preloadTool")) return;
  var n = nextTool(tool);
  if (n !== null) out("TOOL DEF " + n);
}
// The tool must be called before anything runs with it.
function ready() {
  if (called !== null) call("");
}

function onSpindle(e) { if (e.on) ready(); out(e.on ? (e.dir === "ccw" ? "M4" : "M3") : "M5"); }
function onDwell(e) {
  ready();
  cycle = null;
  out("CYCL DEF 9.0 DWELL TIME");
  out("CYCL DEF 9.1 DWELL " + trim(fixed(e.seconds, 3)));
}
function onCoolant(e) { ready(); out(e.mode === "off" ? "M9" : e.mode === "mist" ? "M7" : "M8"); }
function onOverrides(e) { refuse("Heidenhain: tapping only with a spindle encoder (cycle 207)"); }

// ---- moves ----------------------------------------------------------------

function onSafeLift(e) {
  ready();
  out("L" + word("Z", e.z) + " R0 FMAX");
  z = r4(e.z);
}
function onRapid(e) {
  if (given(e.a)) refuse("Heidenhain: no rotary axis here");
  if (given(e.s)) speed(e.s);
  ready();
  out("L" + axes(e) + " R0 FMAX");
  goTo(e);
}
function onLinear(e) {
  if (given(e.a)) refuse("Heidenhain: no rotary axis here");
  if (given(e.s)) speed(e.s);
  ready();
  out("L" + axes(e) + " R0" + feedWord(e.f));
  goTo(e);
}
function onArc(e) {
  ready();
  if (x === null || y === null || z === null) refuse("Heidenhain: an arc from an unknown point");
  var cx = r4(x + e.i), cy = r4(y + e.j);
  var ex = r4(e.x), ey = r4(e.y), dz = r4(r4(e.z) - z);
  var dir = e.cw ? " DR-" : " DR+";
  if (Math.abs(ex - x) < 1e-9 && Math.abs(ey - y) < 1e-9 && Math.sqrt(Math.pow(e.x - x, 2) + Math.pow(e.y - y, 2)) > 1e-9) {
    refuse("Heidenhain: an arc shorter than the decimals written");
  }
  out("CC" + word("X", cx) + word("Y", cy));
  if (dz === 0) {
    out("C" + word("X", ex) + word("Y", ey) + dir + " R0" + feedWord(e.f));
    x = ex; y = ey;
    return;
  }
  // The control reckons the end from the angle: go on from there.
  var a0 = Math.atan2(y - cy, x - cx), t = Math.atan2(ey - cy, ex - cx) - a0;
  if (e.cw) t = -t;
  while (t <= 1e-12) t += 2 * Math.PI;
  var deg = r4(t * 180 / Math.PI) * (e.cw ? -1 : 1);
  out("CP IPA" + num(deg) + " IZ" + num(dz) + dir + " R0" + feedWord(e.f));
  var r = Math.sqrt(Math.pow(x - cx, 2) + Math.pow(y - cy, 2)), a = a0 + deg * Math.PI / 180;
  x = cx + r * Math.cos(a);
  y = cy + r * Math.sin(a);
  z = r4(z + dz);
}
function onFeed(e) { feed = e.f; }

// Defines a cycle unless it is the one defined last, and calls it at x, y
// from the height where the tool stands.
function run(lines, e) {
  var text = lines.join("\n");
  if (cycle !== text) out(lines);
  cycle = text;
  out("L" + word("X", e.x) + word("Y", e.y) + " R0 FMAX M99");
  goTo({ x: e.x, y: e.y });
  // The feed is written again after a cycle.
  written = null;
}
function q(n, v, text) { return "Q" + n + "=" + num(v) + " ;" + text; }

function onDrill(e) {
  ready();
  if (z === null || z < r4(e.r)) refuse("Heidenhain: a drilling cycle that starts below its clearance height");
  if (feed === null) refuse("Heidenhain: a drilling cycle without a feed");
  var c = given(e.q) ? r4(Math.min(CLEARANCE, e.q / 4)) : CLEARANCE;
  var top = r4(r4(e.r) - c), depth = r4(top - r4(e.z));
  if (depth <= 0 || c <= 0) refuse("Heidenhain: a drilling cycle without a depth");
  run([
    "CYCL DEF 200 DRILLING",
    q(200, c, "SET-UP CLEARANCE"),
    q(201, -depth, "DEPTH"),
    "Q206=" + trim(fixed(feed, 3)) + " ;FEED RATE FOR PLNGNG",
    q(202, given(e.q) ? r4(e.q - c) : depth, "PLUNGING DEPTH"),
    q(210, 0, "DWELL TIME AT TOP"),
    q(203, top, "SURFACE COORDINATE"),
    q(204, r4(z - top), "2ND SET-UP CLEARANCE"),
    q(211, 0, "DWELL TIME AT DEPTH"),
  ], e);
}
// In from where the tool stands and back there, synchronised.
function onRigidTap(e) {
  ready();
  if (z === null) refuse("Heidenhain: rigid tapping without a known start height");
  if (!(rpm > 0)) refuse("Heidenhain: rigid tapping without a spindle speed");
  var top = r4(z - CLEARANCE), depth = r4(top - r4(e.z));
  if (depth <= 0) refuse("Heidenhain: a thread without a depth");
  run([
    "CYCL DEF 207 RIGID TAPPING NEW",
    q(200, CLEARANCE, "SET-UP CLEARANCE"),
    q(201, -depth, "DEPTH OF THREAD"),
    q(239, e.pitch, "THREAD PITCH"),
    q(203, top, "SURFACE COORDINATE"),
    q(204, CLEARANCE, "2ND SET-UP CLEARANCE"),
  ], e);
  out("M3");
}
function onFeedMode(e) { refuse("Heidenhain: no 4-axis simultaneous here"); }

// ---- retracts, end --------------------------------------------------------

function onMachineRetract(e) {
  ready();
  if (!given(e.z)) refuse("Heidenhain: a retract without a height");
  out("L" + word("Z", e.z) + " R0 FMAX M91");
  z = null;
}
function onRotary(e) { refuse("Heidenhain: no rotary axis here"); }
function onClamp(e) { refuse("Heidenhain: no rotary axis here"); }
function onUnclamp(e) { refuse("Heidenhain: no rotary axis here"); }

function onStop(e) { ready(); out(e.optional ? "M1" : "STOP"); }
function onEnd(e) { ready(); out("M30"); }

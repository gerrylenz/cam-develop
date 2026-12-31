// CAMbene post processor: Fanuc (0i, 30i and the like; milling).
//
// What it writes is set in Setup -> Machine below the control (`properties`);
// as shipped it is a plain program without numbers and extras.
// The checked program is ISO G-code already; for a Fanuc control:
// - `%`, a program number with four digits, and `M30`, `%` at the end;
// - every length with its decimal point (`X10.` — without it many Fanuc
//   controls read thousandths, 0.01 mm); CAMbene refuses any output
//   where one is missing (`decimalPoint`);
// - comments in capitals, ASCII only; no (MSG, ..): a tool change by hand is
//   a comment and M0;
// - rapids: with parameter 1401 bit 1 (LRP) = 0 a Fanuc runs G0 with each
//   axis on its own, not on the straight line CAMbene checked. Unless
//   the setting says that G0 runs straight, G0 is only written for one axis
//   alone and for X/Y above stock and fixtures; any other rapid is a G1
//   with RAPID_FEED, which is straight;
// - no o-word conditions: the first lift is a plain G0 Z (its height is above
//   stock and fixtures);
// - no G64 P: the blending of a Fanuc is set by the machine, or by its
//   contour control (setting: G05.1 Q1 or G08 P1, on for cutting only);
// - dwell as G4 X.. in seconds (G4 P.. would be milliseconds);
// - rigid tapping as M29 S.. and G98 G84 .. R.. F.. (F = S × pitch), G80;
// - a positioned rotary axis with the machine's clamp codes.
// Tool change, coolant and spindle M-codes are those of most Fanuc machines;
// a machine builder may use others: copy this file and adapt it.
// See linuxcnc.js for the events.

var description = "Fanuc";

// Feed of a rapid that must be straight [mm/min]; CAMbene recognises
// such a move by it (`rapidFeed` below).
var RAPID_FEED = 5000;

var capabilities = {
  manualToolChange: true,
  m6: true,
  lengthOffset: true,
  drillCycles: true,
  arcs: true,
  rigidTapping: true,
  floatingTapping: false,
  cutterCompensation: true, // G41 D.. / G42 D.. for the wear, in the table
  rotary: true,
  simultaneous: false,
  decimalPoint: true,
  fanucWords: true,
  rapidFeed: RAPID_FEED,
  maxLineLength: 0,
};

var properties = {
  programNumber: { title: { de: "Programmnummer", en: "Program number" }, type: "integer", min: 1, max: 9999, value: 1000,
    description: { de: "O-Nummer des Programms. 8000 bis 9999 sind an vielen Maschinen gesperrt.", en: "O number of the program. 8000 to 9999 are locked on many machines." } },
  sequenceNumbers: { title: { de: "Satznummern", en: "Sequence numbers" }, type: "enum", value: "none",
    values: [ { id: "all", title: { de: "in jeder Zeile", en: "on every line" } }, { id: "toolChange", title: { de: "nur am Werkzeugwechsel", en: "at tool changes only" } }, { id: "none", title: { de: "keine", en: "none" } } ] },
  sequenceStart: { title: { de: "Erste Satznummer", en: "First sequence number" }, type: "integer", min: 1, max: 9999, value: 10 },
  sequenceStep: { title: { de: "Schritt der Satznummern", en: "Sequence number step" }, type: "integer", min: 1, max: 1000, value: 5 },
  spaces: { title: { de: "Leerzeichen zwischen den Worten", en: "Spaces between words" }, type: "boolean", value: true },
  decimals: { title: { de: "Nachkommastellen (mm)", en: "Decimals (mm)" }, type: "enum", value: "4",
    values: [ { id: "4", title: "4" }, { id: "3", title: "3" } ],
    description: { de: "Steuerungen mit 0,001 mm Auflösung brauchen nur 3. In Zoll sind es immer 5.", en: "Controls with a resolution of 0.001 mm need 3 only. In inches it is always 5." } },
  toolList: { title: { de: "Werkzeugliste im Kopf", en: "Tool list in the header" }, type: "boolean", value: false },
  notes: { title: { de: "Technische Hinweise als Kommentar", en: "Technical notes as comments" }, type: "boolean", value: true,
    description: { de: "Datei, Datum und Prüfhinweise von CAMbene. Die Namen der Operationen stehen immer im Programm.", en: "File, date and check notes of CAMbene. The names of the operations are always written." } },
  optionalStop: { title: { de: "M1 vor jedem Werkzeugwechsel", en: "M1 before every tool change" }, type: "boolean", value: false },
  preloadTool: { title: { de: "Nächstes Werkzeug vorwählen", en: "Preload the next tool" }, type: "boolean", value: false,
    description: { de: "Schreibt nach dem Wechsel die T-Nummer des nächsten Werkzeugs. Nur für Wechsler mit Doppelgreifer.", en: "Writes the T number of the next tool after a change. Only for changers with a double arm." } },
  safeStart: { title: { de: "Wiederanlaufsätze (/)", en: "Safe start blocks (/)" }, type: "boolean", value: false,
    description: { de: "Schreibt auch vor Operationen ohne Werkzeugwechsel Werkzeug, Nullpunkt, Länge, Drehzahl und Kühlung als ausblendbare Sätze.", en: "Writes tool, offset, length, speed and coolant as optional blocks before operations without a tool change too." } },
  rapids: { title: { de: "Schräge Eilgänge", en: "Slanted rapids" }, type: "enum", value: "G1",
    values: [ { id: "G1", title: "G1 F5000" }, { id: "G0", title: { de: "G0 (Parameter 1401 Bit 1 = 1)", en: "G0 (parameter 1401 bit 1 = 1)" } } ],
    description: { de: "Vorsicht: Steht Parameter 1401 Bit 1 (LRP) auf 0, fährt G0 nicht geradlinig. Die Kollisionsprüfung rechnet mit geraden Wegen. G0 nur wählen, wenn das Bit auf 1 steht.", en: "Caution: with parameter 1401 bit 1 (LRP) at 0, G0 does not run straight, and the collision check assumes straight moves. Choose G0 only when the bit is 1." } },
  retract: { title: { de: "Rückzug in Z", en: "Retract in Z" }, type: "enum", value: "G53",
    values: [ { id: "G53", title: "G53" }, { id: "G28", title: "G28" } ] },
  endPosition: { title: { de: "Tisch am Programmende", en: "Table at the end" }, type: "enum", value: "stay",
    values: [ { id: "stay", title: { de: "stehen lassen", en: "stay" } }, { id: "center", title: { de: "Teil in X mittig, Y Referenzpunkt", en: "part centred in X, Y home" } }, { id: "home", title: { de: "X und Y Referenzpunkt", en: "X and Y home" } } ],
    description: { de: "Fährt nach dem letzten Rückzug zum Entladen. Mittig nur bei Maschinen mit fahrendem Tisch.", en: "Moves after the last retract for unloading. Centred only on machines with a moving table." } },
  contourControl: { title: { de: "Bahnsteuerung", en: "Contour control" }, type: "enum", value: "off",
    values: [ { id: "off", title: { de: "aus", en: "off" } }, { id: "G05.1", title: { de: "G05.1 Q1 (AI-Bahnsteuerung)", en: "G05.1 Q1 (AI contour control)" } }, { id: "G08", title: { de: "G08 P1 (Vorausschau)", en: "G08 P1 (look-ahead)" } } ],
    description: { de: "Nur wählen, wenn die Steuerung die Option hat. Vor Bohrzyklen, Gewinden und Rückzügen wird sie ausgeschaltet.", en: "Only when the control has the option. It is switched off before drilling cycles, threads and retracts." } },
  radiusArcs: { title: { de: "Bögen mit R", en: "Arcs with R" }, type: "boolean", value: false,
    description: { de: "Bögen bis 90° mit R, größere weiter mit I und J.", en: "Arcs up to 90° with R, larger ones still with I and J." } },
  compensationOffset: { title: { de: "D-Nummer der Radiuskorrektur: Werkzeugnummer plus", en: "D number of the radius compensation: tool number plus" }, type: "integer", min: 0, max: 900, value: 50,
    description: { de: "Aus T5 wird D55. In diesem D steht nur die Abweichung, nie der Fräserradius. Mit 0 ist D die Werkzeugnummer; dort kann der Radius oder, bei einer gemeinsamen Tabelle für H und D, die Werkzeuglänge stehen.", en: "T5 becomes D55. This D holds the deviation only, never the cutter radius. With 0, D is the tool number; the radius may stand there or, with one table for H and D, the tool length." } },
  tapPerRev: { title: { de: "Gewinde mit G95", en: "Tapping with G95" }, type: "boolean", value: false,
    description: { de: "F ist dann die Steigung je Umdrehung statt mm/min; eine Steigung mit mehr als 4 Nachkommastellen bleibt je Minute.", en: "F is then the pitch per turn instead of mm/min; a pitch that needs more than 4 decimals stays per minute." } },
};

// A cam-develop before 0.4.989 has no settings, and reads no G1 as a rapid.
function option(id) {
  if (typeof property === "function") return property(id);
  return id === "rapids" ? "G0" : properties[id].value;
}

var program = null;
// Where the tool is (null: not known), the height above stock and fixtures,
// the spindle speed, the feed of the program and the one written last.
var x = null, y = null, z = null;
var safe = null;
var rpm = null, spindleOn = false;
var feed = null, written = null;
var tool = null, length = null, offset = null, coolant = null;
var changes = 0, changedHere = false, sections = -1;
var contour = false;
var seq = null;
var minX = null, maxX = null;

// ---- text -----------------------------------------------------------------

function upper(text) {
  var s = String(text)
    .replace(/Ä/g, "AE").replace(/Ö/g, "OE").replace(/Ü/g, "UE").replace(/[Øø]/g, "D")
    .replace(/ä/g, "AE").replace(/ö/g, "OE").replace(/ü/g, "UE").replace(/ß/g, "SS");
  return ascii(s).toUpperCase();
}
function note(text) { writeln("(" + upper(text) + ")"); }

function number(atChange) {
  var mode = option("sequenceNumbers");
  if (mode === "none" || (mode === "toolChange" && !atChange)) return "";
  if (seq === null) seq = option("sequenceStart");
  var n = "N" + seq + " ";
  seq += option("sequenceStep");
  if (seq > 9999) seq = option("sequenceStart");
  return n;
}
function emit(prefix, text, atChange) {
  var s = number(atChange) + text;
  writeln(prefix + (option("spaces") ? s : s.replace(/ /g, "")));
}
function block(text) { emit("", text, false); }
function optional(text) { emit("/", text, false); }
function code(e) { block(e.raw.replace(/\(.*\)/, "").trim()); }

function len(v) { return fixed(v, Number(option("decimals"))); }
function given(v) { return v !== null && v !== undefined; }
function word(letter, v) { return given(v) ? " " + letter + len(v) : ""; }
function axes(e) { return word("X", e.x) + word("Y", e.y) + word("Z", e.z); }
// A new speed on the line of a move.
function speed(e) {
  if (!given(e.s)) return "";
  rpm = e.s;
  return " S" + trim(fixed(e.s, 0));
}
// Does `to` leave `from` (unknown: it does)?
function moves(from, to) { return given(to) && (from === null || len(from) !== len(to)); }
function goTo(e, cut) {
  if (given(e.x)) x = e.x;
  if (given(e.y)) y = e.y;
  if (given(e.z)) z = e.z;
  if (cut && x !== null) {
    minX = minX === null ? x : Math.min(minX, x);
    maxX = maxX === null ? x : Math.max(maxX, x);
  }
}
// The feed word: when given, and again after another feed was written.
function feedWord(f) {
  if (given(f)) feed = f;
  if (feed === null || (!given(f) && written === feed)) return "";
  written = feed;
  return " F" + fixed(feed, 3);
}

// ---- program --------------------------------------------------------------

function onOpen(p) {
  program = p;
  if (option("retract") === "G28" && Math.abs(p.retractZ) > 1e-9) {
    refuse("Fanuc: G28 goes to the reference position, the retract height of the machine is not 0; use G53");
  }
  writeln("%");
  var n = String(option("programNumber"));
  while (n.length < 4) n = "0" + n;
  writeln("O" + n + " (" + upper(p.machine) + ")");
  if (option("toolList")) toolList();
}
function toolList() {
  var seen = {};
  for (var i = 0; i < program.sections.length; i++) {
    var t = program.sections[i].tool;
    if (!t || !given(t.number) || seen[t.number]) continue;
    seen[t.number] = true;
    note("T" + t.number + "  D=" + trim(fixed(t.diameter, 3)) + "  " + t.name);
  }
}
function onClose(p) { writeln("%"); }

function onComment(e) {
  if (!option("notes")) return;
  if (e.text.indexOf("cam-develop program:") === 0 || e.text.indexOf("CAMbene program:") === 0) note(" " + e.text.replace("LinuxCNC", description) + " ");
  else note(" " + e.text.replace("path blending limited by G64 P", "no path blending word") + " ");
}
function onSection(e) { sections++; changedHere = false; note(e.raw.slice(1, -1)); }
function onOperation(e) { if (option("notes")) note(e.raw.slice(1, -1)); }
function onMessage(e) { note(e.text); }

function onUnits(e) { code(e); }
function onAbsolute(e) { code(e); }
function onPlane(e) { code(e); }
function onModes(e) { code(e); }
function onWorkOffset(e) { offset = e.code; code(e); }
function onBlending(e) {}

// ---- tool, spindle, coolant -----------------------------------------------

// The tool after this change: the next section with another one, at the last
// change the first tool of the program.
function nextTool(current) {
  var s = program.sections;
  for (var i = Math.max(sections, 0) + 1; i < s.length; i++) {
    if (s[i].tool && given(s[i].tool.number) && s[i].tool.number !== current) return s[i].tool.number;
  }
  var first = s.length && s[0].tool ? s[0].tool.number : null;
  return given(first) && first !== current ? first : null;
}
function onToolChange(e) {
  contourOff();
  changedHere = true;
  if (changes > 0 && option("optionalStop")) block("M1");
  changes++;
  if (e.manual) {
    note(e.message);
    block("M0");
    return;
  }
  tool = e.number;
  emit("", e.raw, true);
}
function onLengthOffset(e) {
  length = e.h;
  code(e);
  if (tool === null || !option("preloadTool")) return;
  var n = nextTool(tool);
  if (n !== null) block("T" + n);
}

function onSpindleSpeed(e) { rpm = e.rpm; code(e); }
function onSpindle(e) {
  if (!e.on) contourOff();
  spindleOn = e.on;
  code(e);
}
function onDwell(e) { block("G4 X" + fixed(e.seconds, 2)); }
function onCoolant(e) {
  coolant = e.mode === "off" ? null : e.raw;
  code(e);
}
function onOverrides(e) { refuse("Fanuc: tapping only with a spindle encoder (rigid, M29 G84)"); }

// ---- radius compensation --------------------------------------------------

// For the wear only: the path is the one of the tool's centre. On with the
// rapid across above the part (on its line), off above the part again.
var comp = null, compTold = -1;
function onCutterComp(e) {
  // The contour control is not switched while it is on.
  if (e.side) contourOn();
  if (!e.side) { block("G40"); return; }
  var s = program.sections[Math.max(sections, 0)];
  var t = tool !== null ? tool : s && s.tool ? s.tool.number : null;
  if (!given(t)) refuse("Fanuc: radius compensation needs a tool number");
  var d = t + option("compensationOffset");
  if (d < 1) refuse("Fanuc: radius compensation needs a D number");
  if (compTold !== sections) note("T" + t + ": D" + d);
  compTold = sections;
  comp = (e.side === "left" ? "G41" : "G42") + " D" + d + " ";
}
// The compensation waiting for the line of its move.
function compWord(e) {
  if (comp === null) return "";
  if (!(moves(x, e.x) || moves(y, e.y)) || moves(z, e.z)) refuse("Fanuc: radius compensation without a straight way in");
  var c = comp;
  comp = null;
  return c;
}

// ---- moves ----------------------------------------------------------------

// The contour control stands alone on its line and is on for cutting only.
function contourOn() {
  var c = option("contourControl");
  if (contour || c === "off") return;
  block(c === "G05.1" ? "G05.1 Q1" : "G08 P1");
  contour = true;
}
function contourOff() {
  if (!contour) return;
  block(option("contourControl") === "G05.1" ? "G05.1 Q0" : "G08 P0");
  contour = false;
}

function onSafeLift(e) {
  if (!changedHere && tool !== null && option("safeStart")) {
    optional("T" + tool + " M6");
    if (offset) optional("G90 G94 G17 " + offset);
    if (length !== null) optional("G43 H" + length);
    if (rpm !== null && spindleOn) optional("S" + trim(fixed(rpm, 0)) + " M3");
    if (coolant) optional(coolant);
  }
  changedHere = true;
  block("G0 Z" + len(e.z));
  z = e.z;
  safe = e.z;
}

function onRapid(e) {
  var mx = moves(x, e.x), my = moves(y, e.y), mz = moves(z, e.z);
  // At the machine's own retract height (z not known) or above stock and
  // fixtures any way in X/Y is free.
  var above = !mz && (z === null || (safe !== null && z >= safe - 1e-6));
  var straight = (mx ? 1 : 0) + (my ? 1 : 0) + (mz ? 1 : 0) <= 1;
  if (straight || above || option("rapids") === "G0") block(compWord(e) + "G0" + axes(e) + speed(e));
  else {
    written = program.unit === "inch" ? RAPID_FEED / 25.4 : RAPID_FEED;
    block(compWord(e) + "G1" + axes(e) + " F" + fixed(written, 3) + speed(e));
  }
  goTo(e, false);
}
function onLinear(e) {
  if (comp !== null) refuse("Fanuc: radius compensation without a rapid across");
  contourOn();
  block("G1" + axes(e) + feedWord(e.f) + speed(e));
  goTo(e, true);
}
function onArc(e) {
  contourOn();
  // An arc whose rounded end is its start would run as a full circle.
  var full = x !== null && y !== null && Math.abs(e.x - x) < 1e-9 && Math.abs(e.y - y) < 1e-9;
  if (!full && !moves(x, e.x) && !moves(y, e.y)) refuse("Fanuc: an arc shorter than the decimals written");
  var centre = " I" + len(e.i) + " J" + len(e.j);
  if (option("radiusArcs") && !full && x !== null && y !== null) {
    var a0 = Math.atan2(-e.j, -e.i), a1 = Math.atan2(e.y - y - e.j, e.x - x - e.i);
    var t = e.cw ? a0 - a1 : a1 - a0;
    while (t < 0) t += 2 * Math.PI;
    // A short arc's radius rounded moves its centre far: those keep I J.
    if (t <= Math.PI / 2 + 1e-9 && t >= Math.PI / 6) centre = " R" + len(Math.sqrt(e.i * e.i + e.j * e.j));
  }
  block((e.cw ? "G2" : "G3") + axes(e) + centre + feedWord(e.f));
  goTo(e, true);
}
function onFeed(e) { block(feedWord(e.f).trim()); }
// G98: back to the start height, where the tool stood.
function onDrill(e) {
  contourOff();
  block("G98 " + (given(e.q) ? "G83" : "G81") + axes(e) + word("R", e.r) + word("Q", e.q) + feedWord(null));
  goTo({ x: e.x, y: e.y }, true);
}
function onCycleOff(e) { code(e); }
// In from where the tool stands (R there) to z and back (G98).
function onRigidTap(e) {
  if (z === null) refuse("Fanuc: rigid tapping without a known start height");
  if (!(rpm > 0)) refuse("Fanuc: rigid tapping without a spindle speed");
  contourOff();
  // F per turn with 4 decimals at most: a pitch that needs more (a metric
  // one in inches) is written per minute.
  var pitch = Number(e.pitch).toFixed(4);
  var perRev = option("tapPerRev") && Math.abs(Number(pitch) - e.pitch) < 1e-8;
  if (perRev) block("G95");
  block("M29 S" + trim(fixed(rpm, 0)));
  block("G98 G84" + axes(e) + word("R", z) + " F" + (perRev ? pitch : fixed(e.pitch * rpm, 6)));
  block("G80");
  if (perRev) block("G94");
  // Another feed counts now; the spindle on again as before the tap.
  written = null;
  block("M3");
  goTo({ x: e.x, y: e.y }, true);
}
function onFeedMode(e) { refuse("Fanuc: no 4-axis simultaneous here"); }

// ---- retracts, rotary axis, end -------------------------------------------

function onMachineRetract(e) {
  contourOff();
  if (!given(e.z)) refuse("Fanuc: a retract without a height");
  if (option("retract") === "G28") {
    block("G91 G28 Z0.0");
    block("G90");
  } else block("G53 G0 Z" + len(e.z));
  z = null;
}
function onRotary(e) { contourOff(); code(e); }
// As set for the machine, without a number.
function onClamp(e) { contourOff(); writeln(e.raw); }
function onUnclamp(e) { contourOff(); writeln(e.raw); }

function onStop(e) { contourOff(); code(e); }
function home(words) {
  if (option("retract") === "G28") {
    block("G91 G28 " + words);
    block("G90");
  } else block("G53 G0 " + words);
}
function onEnd(e) {
  contourOff();
  var end = option("endPosition");
  // Only with the tool at the retract height.
  if (z === null && end === "home") home("X0.0 Y0.0");
  if (z === null && end === "center") {
    if (minX !== null) block("G0 X" + len((minX + maxX) / 2));
    home("Y0.0");
  }
  block("M30");
}

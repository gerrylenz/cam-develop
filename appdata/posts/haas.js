// CAMbene post processor: Haas mills (DM, VF, Mini Mill, Office Mill;
// classic control before the Next Generation Control, and that one too).
//
// What it writes is set in Setup -> Machine below the control (`properties`).
// What differs from the Fanuc script:
// - `%`, a program number with five digits, `M30`, `%`;
// - positions with 3 decimals in mm, always with their decimal point;
// - comments in capitals, ASCII only, lines of at most 80 characters;
// - rapids: a Haas may run G0 with each axis on its own (first diagonal, then
//   along one axis), not on the straight line CAMbene checked. Unless
//   "G0 for every rapid" is on, G0 is only written for one axis alone and
//   for X/Y above stock and fixtures; any other rapid is a G1 with
//   RAPID_FEED, which is straight;
// - dwell as G4 P.. in whole milliseconds;
// - rigid tapping as G84 without M29; the spindle on again after it;
// - 4-axis simultaneous in inverse time (G93);
// - no G64 P: how the control rounds corners is set by G187 or the machine;
// - the clamp codes of the 4th axis are those of the machine in CAMbene
//   (Haas: M10 clamps, M11 releases).
// The unit of the program must be the one of the control (setting 9).
// See linuxcnc.js for the events.

var description = "Haas";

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
  simultaneous: true,
  decimalPoint: true,
  dwellMilliseconds: true,
  dialect: "haas",
  rapidFeed: RAPID_FEED,
  maxLineLength: 80,
};

var properties = {
  programNumber: { title: { de: "Programmnummer", en: "Program number" }, type: "integer", min: 1, max: 99999, value: 1000,
    description: { de: "O-Nummer des Programms. Alte Maschinen kennen nur vier Stellen (bis 9999).", en: "O number of the program. Old machines know four digits only (up to 9999)." } },
  sequenceNumbers: { title: { de: "Satznummern", en: "Sequence numbers" }, type: "enum", value: "all",
    values: [ { id: "all", title: { de: "in jeder Zeile", en: "on every line" } }, { id: "toolChange", title: { de: "nur am Werkzeugwechsel", en: "at tool changes only" } }, { id: "none", title: { de: "keine", en: "none" } } ] },
  sequenceStart: { title: { de: "Erste Satznummer", en: "First sequence number" }, type: "integer", min: 1, max: 9999, value: 10 },
  sequenceStep: { title: { de: "Schritt der Satznummern", en: "Sequence number step" }, type: "integer", min: 1, max: 1000, value: 5 },
  spaces: { title: { de: "Leerzeichen zwischen den Worten", en: "Spaces between words" }, type: "boolean", value: true },
  toolList: { title: { de: "Werkzeugliste im Kopf", en: "Tool list in the header" }, type: "boolean", value: true },
  notes: { title: { de: "Technische Hinweise als Kommentar", en: "Technical notes as comments" }, type: "boolean", value: true,
    description: { de: "Datei, Datum und Prüfhinweise von CAMbene. Die Namen der Operationen stehen immer im Programm.", en: "File, date and check notes of CAMbene. The names of the operations are always written." } },
  optionalStop: { title: { de: "M1 vor jedem Werkzeugwechsel", en: "M1 before every tool change" }, type: "boolean", value: true },
  preloadTool: { title: { de: "Nächstes Werkzeug vorwählen", en: "Preload the next tool" }, type: "boolean", value: true,
    description: { de: "Schreibt nach dem Wechsel die T-Nummer des nächsten Werkzeugs, damit das Magazin schon dreht.", en: "Writes the T number of the next tool after a change, so the carousel turns ahead." } },
  cycleTools: { title: { de: "Werkzeuge am Anfang zeigen (/)", en: "Cycle through the tools at the start (/)" }, type: "boolean", value: false,
    description: { de: "Wechselt am Anfang jedes Werkzeug einmal ein und hält an. Läuft nur, wenn BLOCK DELETE aus ist.", en: "Changes in every tool once at the start and stops. Runs only with BLOCK DELETE off." } },
  safeStart: { title: { de: "Wiederanlaufsätze (/)", en: "Safe start blocks (/)" }, type: "boolean", value: false,
    description: { de: "Schreibt auch vor Operationen ohne Werkzeugwechsel Werkzeug, Nullpunkt, Länge, Drehzahl und Kühlung als ausblendbare Sätze.", en: "Writes tool, offset, length, speed and coolant as optional blocks before operations without a tool change too." } },
  g0Always: { title: { de: "G0 für jeden Eilgang", en: "G0 for every rapid" }, type: "boolean", value: false,
    description: { de: "Vorsicht: G0 fährt auf der Haas nicht unbedingt geradlinig. Die Kollisionsprüfung rechnet mit geraden Wegen. Aus: schräge Eilgänge als G1 F5000.", en: "Caution: G0 on a Haas may not run straight, and the collision check assumes straight moves. Off: slanted rapids as G1 F5000." } },
  retract: { title: { de: "Rückzug in Z", en: "Retract in Z" }, type: "enum", value: "G53",
    values: [ { id: "G53", title: "G53" }, { id: "G28", title: "G28" } ] },
  endPosition: { title: { de: "Tisch am Programmende", en: "Table at the end" }, type: "enum", value: "center",
    values: [ { id: "center", title: { de: "Teil in X mittig, Y Referenzpunkt", en: "part centred in X, Y home" } }, { id: "home", title: { de: "X und Y Referenzpunkt", en: "X and Y home" } }, { id: "stay", title: { de: "stehen lassen", en: "stay" } } ],
    description: { de: "Fährt nach dem letzten Rückzug zum Entladen. Mittig nur bei Maschinen mit fahrendem Tisch.", en: "Moves after the last retract for unloading. Centred only on machines with a moving table." } },
  smoothing: { title: { de: "Glättung G187", en: "Smoothing G187" }, type: "enum", value: "off",
    values: [ { id: "off", title: { de: "aus", en: "off" } }, { id: "1", title: { de: "P1 Schruppen", en: "P1 rough" } }, { id: "2", title: { de: "P2 mittel", en: "P2 medium" } }, { id: "3", title: { de: "P3 Schlichten", en: "P3 finish" } } ] },
  chipConveyor: { title: { de: "Späneförderer (M31/M33)", en: "Chip conveyor (M31/M33)" }, type: "boolean", value: false },
  floodCoolant: { title: { de: "Kühlmittel „Nass“ (M8)", en: "Coolant “flood” (M8)" }, type: "enum", value: "flood",
    values: [ { id: "flood", title: { de: "M8 Düsen", en: "M8 nozzles" } }, { id: "through", title: { de: "M88 durch die Spindel", en: "M88 through the spindle" } }, { id: "both", title: "M8 + M88" } ] },
  mistCoolant: { title: { de: "Kühlmittel „Nebel“ (M7)", en: "Coolant “mist” (M7)" }, type: "enum", value: "refuse",
    values: [ { id: "refuse", title: { de: "nicht vorhanden", en: "not there" } }, { id: "air", title: { de: "M83 Druckluft", en: "M83 air gun" } }, { id: "airThrough", title: { de: "M73 Luft durch das Werkzeug", en: "M73 air through the tool" } } ],
    description: { de: "Haas kennt kein M7. „Nicht vorhanden“ lehnt den Export mit Nebel ab.", en: "A Haas has no M7. “Not there” refuses an export with mist." } },
  radiusArcs: { title: { de: "Bögen mit R", en: "Arcs with R" }, type: "boolean", value: false,
    description: { de: "Bögen bis 90° mit R, größere weiter mit I und J.", en: "Arcs up to 90° with R, larger ones still with I and J." } },
  compensationOffset: { title: { de: "D-Nummer der Radiuskorrektur: Werkzeugnummer plus", en: "D number of the radius compensation: tool number plus" }, type: "integer", min: 0, max: 900, value: 50,
    description: { de: "Aus T5 wird D55. In diesem D steht nur die Abweichung, nie der Fräserradius. Mit 0 ist D die Werkzeugnummer; dort kann schon der Fräserradius stehen.", en: "T5 becomes D55. This D holds the deviation only, never the cutter radius. With 0, D is the tool number; the cutter radius may already stand there." } },
  tapPerRev: { title: { de: "Gewinde mit G95", en: "Tapping with G95" }, type: "boolean", value: false,
    description: { de: "F ist dann die Steigung je Umdrehung statt mm/min; eine Steigung mit mehr als 4 Nachkommastellen bleibt je Minute.", en: "F is then the pitch per turn instead of mm/min; a pitch that needs more than 4 decimals stays per minute." } },
};

var program = null;
var inch = false;
// Where the tool is (null: not known), the height above stock and fixtures,
// the spindle speed, the feed of the program and the one written last.
var x = null, y = null, z = null, a = null;
var safe = null;
var rpm = null, spindleOn = false;
var feed = null, written = null, inverse = false;
var tool = null, length = null, offset = null, coolant = "off";
var changes = 0, changedHere = false, sections = -1;
var seq = null;
var minX = null, maxX = null;
var starting = null; // spindle start held back until the coolant is known

// ---- text -----------------------------------------------------------------

function upper(text) {
  var s = String(text)
    .replace(/Ä/g, "AE").replace(/Ö/g, "OE").replace(/Ü/g, "UE")
    .replace(/[Øø]/g, "D").replace(/ä/g, "AE").replace(/ö/g, "OE").replace(/ü/g, "UE").replace(/ß/g, "SS");
  return ascii(s).toUpperCase();
}
function note(text) { writeln("(" + upper(text).substring(0, 78) + ")"); }

function number(atChange) {
  var mode = property("sequenceNumbers");
  if (mode === "none" || (mode === "toolChange" && !atChange)) return "";
  if (seq === null) seq = property("sequenceStart");
  var n = "N" + seq + " ";
  seq += property("sequenceStep");
  if (seq > 99999) seq = property("sequenceStart");
  return n;
}
function emit(prefix, text, atChange) {
  var s = number(atChange) + text;
  writeln(prefix + (property("spaces") ? s : s.replace(/ /g, "")));
}
function block(text) { flushStart(); emit("", text, false); }
function optional(text) { flushStart(); emit("/", text, false); }
function code(e) { block(e.raw.replace(/\(.*\)/, "").trim()); }
function flushStart() {
  if (!starting) return;
  var l = starting;
  starting = null;
  for (var i = 0; i < l.length; i++) emit("", l[i], false);
}

function len(v) { return fixed(v, 3); }
function plain(v) { var s = Number(v).toFixed(3); return s === "-0.000" ? "0.000" : s; }
function given(v) { return v !== null && v !== undefined; }
function word(letter, v) { return given(v) ? " " + letter + len(v) : ""; }
function turn(v) { return given(v) ? " " + (program.rotaryAxis || "A") + plain(v) : ""; }
function axes(e) { return word("X", e.x) + word("Y", e.y) + word("Z", e.z) + turn(e.a); }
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
  if (given(e.a)) a = e.a;
  if (cut && x !== null) {
    minX = minX === null ? x : Math.min(minX, x);
    maxX = maxX === null ? x : Math.max(maxX, x);
  }
}
// The feed word: when given, and again after another feed was written.
function feedWord(f) {
  if (inverse) return given(f) ? " F" + plain(f) : "";
  if (given(f)) feed = f;
  if (feed === null || (!given(f) && written === feed)) return "";
  written = feed;
  return " F" + len(feed);
}

// ---- program --------------------------------------------------------------

function onOpen(p) {
  program = p;
  inch = p.unit === "inch";
  if (property("retract") === "G28" && Math.abs(p.retractZ) > 1e-9) {
    refuse("Haas: G28 goes to the home position, the retract height of the machine is not 0; use G53");
  }
  writeln("%");
  var n = String(property("programNumber"));
  while (n.length < 5) n = "0" + n;
  writeln("O" + n + " (" + upper(p.machine).substring(0, 70) + ")");
  if (property("toolList")) toolList();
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
function onClose(p) { flushStart(); writeln("%"); }

function onComment(e) {
  if (!property("notes")) return;
  if (e.text.indexOf("cam-develop program:") === 0 || e.text.indexOf("CAMbene program:") === 0) note(" " + e.text.replace("LinuxCNC", description) + " ");
  else note(" " + e.text.replace("path blending limited by G64 P", "no path blending word") + " ");
}
function onSection(e) { flushStart(); sections++; changedHere = false; note(e.raw.slice(1, -1)); }
function onOperation(e) { flushStart(); if (property("notes")) note(e.raw.slice(1, -1)); }
function onMessage(e) { flushStart(); note(e.text); }

function onUnits(e) { code(e); }
function onAbsolute(e) {
  code(e);
  if (sections <= 0 && changes === 0 && property("chipConveyor")) block("M31");
}
function onPlane(e) { code(e); }
function onModes(e) { code(e); inverse = false; }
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
  flushStart();
  changedHere = true;
  if (changes > 0 && property("optionalStop")) block("M1");
  if (e.manual) {
    note(e.message);
    block("M0");
    changes++;
    return;
  }
  if (changes === 0 && property("cycleTools")) {
    var seen = {};
    for (var i = 0; i < program.sections.length; i++) {
      var t = program.sections[i].tool;
      if (!t || !given(t.number) || seen[t.number]) continue;
      seen[t.number] = true;
      optional("T" + t.number + " M6");
      optional("M0");
    }
  }
  changes++;
  tool = e.number;
  emit("", e.raw, true);
}
function onLengthOffset(e) {
  length = e.h;
  code(e);
  preload();
}
function preload() {
  if (tool === null || !property("preloadTool")) return;
  var n = nextTool(tool);
  if (n !== null) block("T" + n);
}

function through() { return property("floodCoolant") !== "flood" || property("mistCoolant") === "airThrough"; }
function onSpindleSpeed(e) {
  rpm = e.rpm;
  if (!spindleOn && through()) starting = ["S" + trim(fixed(e.rpm, 0))];
  else code(e);
}
function onSpindle(e) {
  if (e.on && starting) starting.push(e.raw);
  else code(e);
  spindleOn = e.on;
}
function onDwell(e) {
  var l = "G4 P" + Math.round(e.seconds * 1000);
  if (starting) starting.push(l);
  else block(l);
}
function coolantCodes(mode) {
  if (mode === "mist") {
    var m = property("mistCoolant");
    if (m === "refuse") refuse("Haas: no mist coolant (M7); set in Setup -> Machine what it is on this machine");
    return [m === "air" ? "M83" : "M73"];
  }
  var f = property("floodCoolant");
  return f === "flood" ? ["M8"] : f === "through" ? ["M88"] : ["M88", "M8"];
}
var running = [];
function onCoolant(e) {
  var i;
  if (e.mode === "off") {
    flushStart();
    var off = { M8: "M9", M88: "M89", M83: "M84", M73: "M74" };
    if (!running.length) { block("M9"); return; }
    for (i = 0; i < running.length; i++) block(off[running[i]]);
    running = [];
    return;
  }
  // Coolant through the spindle before the spindle turns.
  var c = coolantCodes(e.mode);
  for (i = 0; i < c.length; i++) {
    if (running.indexOf(c[i]) >= 0) continue;
    emit("", c[i], false);
    running.push(c[i]);
  }
}
function onOverrides(e) { refuse("Haas: tapping only rigid (G84), not in a floating holder"); }

// ---- radius compensation --------------------------------------------------

// For the wear only: the path is the one of the tool's centre. On with the
// rapid across above the part (on its line), off above the part again.
var comp = null, compTold = -1;
function onCutterComp(e) {
  flushStart();
  if (!e.side) { block("G40"); return; }
  var s = program.sections[Math.max(sections, 0)];
  var t = tool !== null ? tool : s && s.tool ? s.tool.number : null;
  if (!given(t)) refuse("Haas: radius compensation needs a tool number");
  var d = t + property("compensationOffset");
  if (d < 1) refuse("Haas: radius compensation needs a D number");
  if (compTold !== sections) note("T" + t + ": D" + d);
  compTold = sections;
  comp = (e.side === "left" ? "G41" : "G42") + " D" + d + " ";
}
// The compensation waiting for the line of its move.
function compWord(e) {
  if (comp === null) return "";
  if (!(moves(x, e.x) || moves(y, e.y)) || moves(z, e.z)) refuse("Haas: radius compensation without a straight way in");
  var c = comp;
  comp = null;
  return c;
}

// ---- moves ----------------------------------------------------------------

function onSafeLift(e) {
  if (!changedHere && tool !== null && property("safeStart")) {
    flushStart();
    optional("T" + tool + " M6");
    if (offset) optional("G90 G94 G17 " + offset);
    if (length !== null) optional("G43 H" + length);
    if (rpm !== null && spindleOn) optional("S" + trim(fixed(rpm, 0)) + " M3");
    for (var i = 0; i < running.length; i++) optional(running[i]);
  }
  changedHere = true;
  if (property("smoothing") !== "off") block("G187 P" + property("smoothing"));
  block("G0 Z" + len(e.z));
  z = e.z;
  safe = e.z;
}

function onRapid(e) {
  var mx = moves(x, e.x), my = moves(y, e.y), mz = moves(z, e.z), ma = moves(a, e.a);
  // At the machine's own retract height (z not known) or above stock and
  // fixtures any way in X/Y is free.
  var above = !mz && !ma && (z === null || (safe !== null && z >= safe - 1e-6));
  var straight = (mx ? 1 : 0) + (my ? 1 : 0) + (mz ? 1 : 0) + (ma ? 1 : 0) <= 1;
  if (straight || above || property("g0Always")) block(compWord(e) + "G0" + axes(e) + speed(e));
  else {
    // The feed is one per minute: not in inverse time.
    if (inverse) block("G94");
    written = inch ? RAPID_FEED / 25.4 : RAPID_FEED;
    block(compWord(e) + "G1" + axes(e) + " F" + len(written) + speed(e));
    if (inverse) block("G93");
  }
  goTo(e, false);
}
function onLinear(e) {
  if (comp !== null) refuse("Haas: radius compensation without a rapid across");
  block("G1" + axes(e) + feedWord(e.f) + speed(e));
  goTo(e, true);
}
function onArc(e) {
  // An arc whose rounded end is its start would run as a full circle.
  var full = x !== null && y !== null && Math.abs(e.x - x) < 1e-9 && Math.abs(e.y - y) < 1e-9;
  if (!full && !moves(x, e.x) && !moves(y, e.y)) refuse("Haas: an arc shorter than the control's resolution");
  var centre = " I" + len(e.i) + " J" + len(e.j);
  if (property("radiusArcs") && !full && x !== null && y !== null) {
    var a0 = Math.atan2(-e.j, -e.i), a1 = Math.atan2(e.y - y - e.j, e.x - x - e.i);
    var t = e.cw ? a0 - a1 : a1 - a0;
    while (t < 0) t += 2 * Math.PI;
    // A short arc's radius rounded moves its centre far: those keep I J.
    if (t <= Math.PI / 2 + 1e-9 && t >= Math.PI / 6) centre = " R" + len(Math.sqrt(e.i * e.i + e.j * e.j));
  }
  block((e.cw ? "G2" : "G3") + word("X", e.x) + word("Y", e.y) + word("Z", e.z) + centre + feedWord(e.f));
  goTo(e, true);
}
function onFeed(e) { block(feedWord(e.f).trim()); }
// G98: back to the start height, where the tool stood.
function onDrill(e) {
  block("G98 " + (given(e.q) ? "G83" : "G81") + word("X", e.x) + word("Y", e.y) + word("Z", e.z) + word("R", e.r) + word("Q", e.q) + feedWord(null));
  goTo({ x: e.x, y: e.y }, true);
}
function onCycleOff(e) { code(e); }
// In from where the tool stands (R there) to z and back (G98).
function onRigidTap(e) {
  if (z === null) refuse("Haas: rigid tapping without a known start height");
  if (!(rpm > 0)) refuse("Haas: rigid tapping without a spindle speed");
  var where = word("X", e.x) + word("Y", e.y) + word("Z", e.z) + word("R", z);
  // F with 4 decimals at most: a pitch that needs more (a metric one in
  // inches) is written per minute.
  var pitch = Number(e.pitch).toFixed(4);
  if (property("tapPerRev") && Math.abs(Number(pitch) - e.pitch) < 1e-8) {
    block("G95");
    block("G98 G84" + where + " F" + pitch);
    block("G80");
    block("G94");
  } else {
    block("G98 G84" + where + " F" + fixed(e.pitch * rpm, 4));
    block("G80");
  }
  // Another feed counts now; the spindle on again as before the tap.
  written = null;
  block("M3");
  goTo({ x: e.x, y: e.y }, true);
}
function onFeedMode(e) {
  inverse = e.inverse;
  written = null;
  block(e.inverse ? "G93" : "G94");
}

// ---- retracts, rotary axis, end -------------------------------------------

function onMachineRetract(e) {
  if (!given(e.z)) refuse("Haas: a retract without a height");
  if (property("retract") === "G28") {
    block("G28 G91 Z0.0");
    block("G90");
  } else block("G53 G0 Z" + len(e.z));
  z = null;
}
function onRotary(e) { a = e.angle; block("G0" + turn(e.angle)); }
// As set for the machine, without a number.
function onClamp(e) { flushStart(); writeln(e.raw); }
function onUnclamp(e) { flushStart(); writeln(e.raw); }

function onStop(e) { code(e); }
function onEnd(e) {
  if (property("smoothing") !== "off") block("G187");
  var end = property("endPosition");
  // Only with the tool at the retract height.
  if (z === null && end === "home") block("G53 G0 X0.0 Y0.0");
  if (z === null && end === "center") {
    if (minX !== null) block("G0 X" + len((minX + maxX) / 2));
    block("G53 G0 Y0.0");
  }
  if (property("chipConveyor")) block("M33");
  block("M30");
}
